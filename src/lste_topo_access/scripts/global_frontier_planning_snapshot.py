"""Creation of internally consistent map, route, and pose planning snapshots."""

import math
import time

import numpy as np
import rospy

from clock_provider import now_for
from global_frontier_models import (
    FrontierMapContext,
    FrontierPlanningSnapshot,
    FrontierRouteGraph,
)
from global_frontier_completion_gate import evaluate_completion
from global_frontier_grid import conservative_clearance_cells


class GlobalFrontierPlanningSnapshotMixin:

    def _build_frontier_map_context(self, message):
        """Interpret the latest occupancy grid once for a planning cycle."""
        data = np.asarray(message.data, dtype=np.int8).reshape(
            message.info.height, message.info.width,
        )
        unknown = data == -1
        known_free = data == 0
        occupied = data >= 50
        components = self.build_topology_components(
            known_free, occupied, message,
        )
        refreshed_region_ids = []
        if getattr(self, "place_memory_enabled", True):
            refreshed_region_ids = self.refresh_region_components(
                message, components, known_free,
            )
        if refreshed_region_ids:
            rospy.loginfo_throttle(
                5.0,
                "Global frontier rehydrated region topology ids=%s epoch=%d",
                refreshed_region_ids,
                components.epoch,
            )
        return FrontierMapContext(
            unknown=unknown,
            known_free=known_free,
            occupied=occupied,
            components=components,
        )

    def _build_frontier_route_graph(self, message, map_context, robot_map, now):
        """Build the planning masks and robot-rooted BFS fields for this map."""
        # The endpoint is a cell centre, but TEB's clearance is measured from
        # the robot footprint to the physical obstacle.  Do not subtract a
        # cell after rounding: that admits a frontier one cell inside the
        # controller's feasible set (the T-junction east-wall failure).
        clearance_cells = conservative_clearance_cells(
            self.clearance, message.info.resolution,
        )
        strict_free = map_context.known_free & ~self.inflate(
            map_context.occupied, clearance_cells,
        )
        frontier_cells = conservative_clearance_cells(
            self.frontier_clearance, message.info.resolution,
        )
        frontier_free = map_context.known_free & ~self.inflate(
            map_context.occupied, frontier_cells,
        )
        robot_col = int(
            (robot_map[0] - message.info.origin.position.x) / message.info.resolution
        )
        robot_row = int(
            (robot_map[1] - message.info.origin.position.y) / message.info.resolution
        )
        strict_seed = self.nearest_seed(
            strict_free,
            robot_row,
            robot_col,
            max(1, int(0.8 / message.info.resolution)),
        )
        strict_steps = (
            None
            if strict_seed is None
            else self.bfs(
                strict_free,
                strict_seed,
                getattr(self, "planning_should_preempt", None),
            )
        )
        seed = self.nearest_seed(
            frontier_free,
            robot_row,
            robot_col,
            max(1, int(0.8 / message.info.resolution)),
        )
        if seed is None:
            rospy.logwarn_throttle(
                3.0,
                "Global frontier has no known-free observation seed at odom=(%.2f,%.2f)",
                self.pose_odom.x,
                self.pose_odom.y,
            )
            return None
        route_steps = self.bfs(
            frontier_free,
            seed,
            getattr(self, "planning_should_preempt", None),
        )
        if route_steps is None:
            return None
        update_branches = getattr(self, "update_gp_branch_tree", None)
        if update_branches is not None:
            update_branches(message, map_context, robot_map, None, now)
        return FrontierRouteGraph(
            strict_free=strict_free,
            strict_steps=strict_steps,
            frontier_free=frontier_free,
            frontier=self.is_frontier(frontier_free, map_context.unknown),
            validation=self.cached_costmap_steps(robot_map, now),
            route_steps=route_steps,
            seed=seed,
        )

    def _choose_frontier_for_new_action(
        self, message, route_graph, map_context, now, robot_map, robot_yaw_map,
        allowed_region_tiers=None, include_semantic=True,
    ):
        """Select one Navfn-valid action, optionally limited to a region tier."""
        return self.choose_valid_frontier(
            message,
            route_graph.route_steps,
            route_graph.frontier,
            map_context.unknown,
            map_context.occupied,
            now,
            robot_map,
            validation=route_graph.validation,
            heading_reference=robot_yaw_map,
            max_heading_delta=(
                self.heading_hard_limit
                if getattr(self, "heading_policy_enabled", True)
                else None
            ),
            route_seed=route_graph.seed,
            preferred_steps=route_graph.strict_steps,
            preferred_mask=route_graph.strict_free,
            allow_observation_recovery=self.navfn_observation_recovery_enabled,
            semantic_hint=(
                self.pending_semantic_hint_map
                if (
                    include_semantic
                    and getattr(self, "semantic_hint_enabled", True)
                    and self.pending_replan_request_id > 0
                ) else None
            ),
            semantic_pursuit=(
                self.pending_semantic_pursuit
                if (
                    include_semantic
                    and getattr(self, "semantic_hint_enabled", True)
                    and self.pending_replan_request_id > 0
                ) else False
            ),
            components=map_context.components,
            allowed_region_tiers=allowed_region_tiers,
            allow_portal_transitions=allowed_region_tiers is None,
        )

    def _release_exhausted_target_region_claim(self):
        """Record the only normal transition out of a target-room claim."""
        target_work = getattr(self, "target_observation_work", None)
        current_place_id = getattr(self, "current_physical_place_id", None)
        if (
            target_work is not None
            and current_place_id is not None
            and target_work.has_pending(current_place_id)
        ):
            # A missing local endpoint is not negative target evidence. Keep
            # the room lease and let the completion gate request another
            # evidence/recovery cycle instead of opening an unrelated Portal.
            # That wait must still be bounded: when the observation obligation
            # has no executable viewpoint at all, keeping the claim only
            # rejects every other candidate and leaves the base standing.
            now_wall = time.monotonic()
            wait_since = getattr(
                self, "target_region_claim_wait_since_wall", None
            )
            if wait_since is None:
                # The clock starts at bind time, not at the first call that
                # happens to reach this helper: every early selector wait
                # (graph rehydration, Navfn, GP authentication) returns before
                # this point and used to freeze the wait forever.
                wait_since = getattr(
                    self, "target_region_claim_bound_wall", None
                )
            try:
                wait_timeout = max(
                    15.0,
                    float(
                        getattr(
                            self, "target_region_claim_wall_timeout", 60.0
                        )
                        or 60.0
                    ),
                )
            except (TypeError, ValueError):
                wait_timeout = 60.0
            if wait_since is None:
                self.target_region_claim_wait_since_wall = now_wall
            elif now_wall - float(wait_since) >= wait_timeout:
                self.target_region_claim_wait_since_wall = None
                self.publish_status(
                    "target_region_claim_wall_timeout",
                    place_id=int(current_place_id),
                    wall_seconds=round(now_wall - float(wait_since), 1),
                    timeout_seconds=wait_timeout,
                    reason="target_observation_obligation_not_materialized",
                )
                self.clear_target_region_claim(
                    "target_observation_wall_timeout"
                )
                return
            self.publish_status(
                "target_region_claim_waiting_for_obligation",
                place_id=int(current_place_id),
                pending_target_observation=True,
            )
            return
        self.target_region_claim_wait_since_wall = None
        claimed_component = self.target_region_claim_component
        self.publish_status(
            "target_region_claim_exhausted",
            request_id=int(self.target_region_claim_request_id),
            anchor=(
                None if self.target_region_claim_anchor_map is None
                else [
                    round(self.target_region_claim_anchor_map[0], 3),
                    round(self.target_region_claim_anchor_map[1], 3),
                ]
            ),
            component=(
                None if claimed_component is None else {
                    "epoch": int(claimed_component["epoch"]),
                    "label": int(claimed_component["label"]),
                }
            ),
            cross_region_candidates=int(self.target_region_claim_cross_region_skips),
        )
        self.clear_target_region_claim("no_executable_frontier_in_claimed_room")

    def _place_exit_activation_ready(self, place_id, now=None):
        """Return whether the entered Place has finished its own local work."""
        items = getattr(self, "place_work_items", None)
        if items is None:
            return False
        # Never walk away from an active target chase.
        if getattr(self, "target_region_claim_active", False):
            return False
        if getattr(self, "target_observation_work_pending", False):
            return False
        belief = getattr(self, "target_belief", None)
        evidence = getattr(belief, "evidence", None)
        if callable(evidence):
            record = evidence(place_id)
            if (isinstance(record, dict)
                    and str(record.get("state", "")) in (
                        "target_supported", "target_confirmed",
                    )
                    and self._target_belief_is_live(place_id, record, now)):
                # A weakly detected target is not a reason to abandon the room
                # before LOCKED, but only while the sighting is still alive.
                # env04 run 20261113_183353 kept one 340 s old hit with no
                # track, and that stale belief pinned the robot in the room.
                return False
        auth = getattr(self, "active_portal_authentication", lambda: None)()
        if auth is not None:
            return False
        task = getattr(self, "junction_portal_authentication", None)
        if task is not None and str(getattr(task, "phase", "")) in (
            "watching", "authenticating",
        ):
            return False
        count = getattr(items, "unresolved_observation_count", None)
        if callable(count):
            try:
                if int(count(
                    place_id,
                    portal_probe_ledger=getattr(
                        self, "portal_probe_ledger", None,
                    ),
                )) > 0:
                    return False
            except TypeError:
                if int(count(place_id)) > 0:
                    return False
        actionable = getattr(items, "actionable_frontier_observation_count", None)
        if callable(actionable):
            try:
                if int(actionable(place_id)) > 0:
                    return False
            except TypeError:
                pass
        # Raw/pending SLAM frontier cells are deliberately not consulted here.
        # They include cells the selector has already rejected (outside the
        # Place mask, covered, unreachable) and can stay non-zero forever in a
        # finished room: run 20261110_202831 ended with phase=exit,
        # unresolved_work_items=0 and pending_frontier_count=221.  Activation
        # only runs from the no-candidate path and needs two consecutive such
        # cycles, so "no candidate" is the authoritative signal.
        return True

    def _target_belief_is_live(self, place_id, record, now=None):
        """Return whether target evidence still belongs to an active chase."""
        if not isinstance(record, dict):
            return False
        if tuple(record.get("track_ids") or ()):
            return True
        try:
            timeout = float(
                getattr(self, "target_observation_timeout", 30.0) or 0.0
            )
        except (TypeError, ValueError):
            timeout = 30.0
        if timeout <= 0.0:
            return True
        last = record.get("last_observed_at")
        if last is None:
            # Without a timestamp we cannot prove the sighting is stale, so
            # keep the historical veto (synthetic/older belief records).
            return True
        try:
            now = now_for(self) if now is None else float(now)
            return (now - float(last)) < timeout
        except (TypeError, ValueError):
            return False

    def _ensure_exit_reverse_probe(self, place_id, item, now):
        """Give a ready reverse egress its own source-side durable probe.

        The entry probe belongs to the parent Place and is consumed by the
        crossing, so the entered Place has no pending probe for the reverse
        door.  The graph then reports ``durable_portal_probe_unavailable``
        with source_place_id=<this place> and the exit never materializes
        (env04 20261114_144747, place 6 / exit portal 5).
        """
        ledger = getattr(self, "portal_probe_ledger", None)
        observe = getattr(ledger, "observe", None)
        hypotheses = getattr(self, "portal_hypothesis_ledger", None)
        getter = getattr(hypotheses, "get", None)
        portal_id = item.get("portal_id")
        if (not callable(observe) or not callable(getter)
                or portal_id is None):
            return None
        try:
            portal_id = int(portal_id)
        except (TypeError, ValueError):
            return None
        pending = getattr(ledger, "pending_for_source", None)
        if callable(pending):
            try:
                if pending(int(place_id), include_source_arrived=True):
                    return None
            except TypeError:
                try:
                    if pending(int(place_id)):
                        return None
                except TypeError:
                    pass
        record = getter(portal_id)
        if not isinstance(record, dict):
            return None
        gate = record.get("physical_gate")
        inside = record.get("physical_destination")
        try:
            normal = (
                float(gate[0]) - float(inside[0]),
                float(gate[1]) - float(inside[1]),
            )
        except (IndexError, TypeError, ValueError):
            return None
        if normal[0] * normal[0] + normal[1] * normal[1] <= 1e-9:
            return None
        try:
            probe = observe(
                int(place_id),
                (float(gate[0]), float(gate[1])),
                normal,
                map_gate_xy=record.get("map_gate"),
                now=float(now),
                observation_source="exit_reverse",
            )
        except TypeError:
            probe = observe(
                int(place_id),
                (float(gate[0]), float(gate[1])),
                normal,
            )
        if isinstance(probe, dict):
            self.publish_status(
                "portal_exit_reverse_probe_registered",
                place_id=int(place_id),
                portal_id=int(portal_id),
                probe_id=int(probe.get("id", 0) or 0),
            )
        return probe

    def _activate_place_exit_if_ready(self):
        """Promote the door-owned exit obligation once the room is complete.

        This runs in the no-candidate reporting path, i.e. after ordinary
        local work, probe fallback and durable egress were all attempted for
        this cycle.  Activation therefore takes effect on the next cycle and
        never pre-empts a normal observation action.
        """
        items = getattr(self, "place_work_items", None)
        place_id = getattr(self, "current_physical_place_id", None)
        getter = getattr(items, "place_exit_item", None)
        if items is None or place_id is None or not callable(getter):
            return False
        try:
            place_id = int(place_id)
        except (TypeError, ValueError):
            return False
        item = getter(place_id)
        if not isinstance(item, dict):
            self._place_exit_ready_key = None
            self._place_exit_ready_cycles = 0
            return False
        state = str(item.get("exit_state", ""))
        now = now_for(self)
        if state == "returning":
            dispatched = item.get("dispatched_at")
            try:
                dispatched = (
                    None if dispatched is None else float(dispatched)
                )
            except (TypeError, ValueError):
                dispatched = None
            timeout = float(
                getattr(self, "place_exit_dispatch_timeout", 60.0) or 0.0
            )
            if dispatched is not None and now - dispatched >= timeout:
                try:
                    retries = int(item.get("dispatch_count", 0) or 0)
                except (TypeError, ValueError):
                    retries = 0
                limit = int(
                    getattr(self, "place_exit_max_dispatches", 3) or 3
                )
                if retries >= limit:
                    block = getattr(items, "block_place_exit", None)
                    if callable(block):
                        block(
                            int(item["id"]), now,
                            "reverse_egress_dispatch_timeout",
                        )
                    self.publish_status(
                        "place_exit_blocked",
                        work_item_id=int(item["id"]),
                        place_id=place_id,
                        portal_id=item.get("portal_id"),
                        dispatch_count=retries,
                        reason="reverse_egress_dispatch_timeout",
                    )
                else:
                    activate = getattr(items, "activate_place_exit", None)
                    if callable(activate):
                        activate(
                            int(item["id"]), now,
                            "reverse_egress_retry_after_timeout",
                        )
                    self.publish_status(
                        "place_exit_retry",
                        work_item_id=int(item["id"]),
                        place_id=place_id,
                        portal_id=item.get("portal_id"),
                        dispatch_count=retries,
                        reason="reverse_egress_retry_after_timeout",
                    )
            return False
        if state != "dormant":
            self._place_exit_ready_key = None
            self._place_exit_ready_cycles = 0
            if state == "ready":
                activated = item.get("activated_at")
                try:
                    activated = (
                        None if activated is None else float(activated)
                    )
                except (TypeError, ValueError):
                    activated = None
                ready_timeout = float(
                    getattr(self, "place_exit_ready_timeout", 120.0) or 0.0
                )
                if (
                    activated is not None
                    and ready_timeout > 0.0
                    and now - activated >= ready_timeout
                ):
                    try:
                        dispatch_count = int(
                            item.get("dispatch_count", 0) or 0
                        )
                    except (TypeError, ValueError):
                        dispatch_count = 0
                    if dispatch_count <= 0:
                        # The exit was never handed to the executor.  Keep it
                        # ready so the next egress cycle can try it instead of
                        # permanently retiring a door that was only queued.
                        retry = getattr(items, "retry_place_exit", None)
                        if callable(retry):
                            retry(
                                int(item["id"]), now,
                                "reverse_egress_waiting_after_timeout",
                            )
                        else:
                            item["activated_at"] = float(now)
                        self.publish_status(
                            "place_exit_waiting",
                            work_item_id=int(item["id"]),
                            place_id=place_id,
                            portal_id=item.get("portal_id"),
                            dispatch_count=dispatch_count,
                            reason="reverse_egress_waiting_after_timeout",
                        )
                    else:
                        block = getattr(items, "block_place_exit", None)
                        if callable(block):
                            block(
                                int(item["id"]), now,
                                "reverse_egress_not_materialized",
                            )
                        self.publish_status(
                            "place_exit_blocked",
                            work_item_id=int(item["id"]),
                            place_id=place_id,
                            portal_id=item.get("portal_id"),
                            dispatch_count=dispatch_count,
                            reason="reverse_egress_not_materialized",
                        )
            return False
        if not self._place_exit_activation_ready(place_id, now):
            self._place_exit_ready_key = None
            self._place_exit_ready_cycles = 0
            return False
        key = (place_id, int(item.get("id", 0) or 0))
        if getattr(self, "_place_exit_ready_key", None) != key:
            self._place_exit_ready_key = key
            self._place_exit_ready_cycles = 1
            return False
        self._place_exit_ready_cycles = int(
            getattr(self, "_place_exit_ready_cycles", 0)
        ) + 1
        # Two consecutive cycles avoid promoting the exit on a one-sample
        # frontier blip at the exact moment the room is being closed.
        if self._place_exit_ready_cycles < 2:
            return False
        activate = getattr(items, "activate_place_exit", None)
        if not callable(activate):
            return False
        ensure_probe = getattr(self, "_ensure_exit_reverse_probe", None)
        if callable(ensure_probe):
            ensure_probe(place_id, item, now)
        activate(
            int(item["id"]), now, "place_observation_complete",
        )
        self.publish_status(
            "place_exit_ready",
            work_item_id=int(item["id"]),
            place_id=place_id,
            portal_id=item.get("portal_id"),
            parent_place_id=item.get("parent_place_id"),
            reason="place_observation_complete",
        )
        return True

    def _report_no_frontier_selection(self):
        """Record why this cycle cannot create a new execution action."""
        # A completed room with no local work and no frontier is the one point
        # where the door-owned exit obligation becomes legal to dispatch.  The
        # next planning cycle will offer it through durable Portal egress.
        activate_exit = getattr(self, "_activate_place_exit_if_ready", None)
        if callable(activate_exit):
            activate_exit()
        # A policy-retired doorway is a bet on a better room.  Once that room
        # is covered, target-free, and this Place owns no other WorkItem or
        # uncrossed doorway, restore one retired side room instead of declaring
        # the mission stranded.  The next planning cycle will dispatch its
        # rebuilt Portal-entry WorkItem.
        restore_retired = getattr(
            self, "_restore_portal_entries_if_exhausted", None)
        if callable(restore_retired) and restore_retired():
            return
        if getattr(self, "gp_portal_assistance_enabled", False):
            tree = getattr(self, "gp_exploration_tree", None)
            pending = [] if tree is None else [
                b["id"] for b in tree.branches.values()
                if b["state"] in ("pending", "retry", "active")
                or (b["state"] == "entered" and b.get("destination_node_id") is None)
            ]
            if tree is not None and tree.branches:
                # Remember that the tree was actually built.  Run
                # 20261103_124742 finished every durable obligation, emptied
                # the branch list and then idled in the "no branch observed
                # yet" startup wait for 180 s until the watchdog killed a
                # completed mission.
                self._gp_branch_observed = True
            settled_tree = bool(
                getattr(self, "_gp_branch_observed", False)
                and not pending
                and tree is not None
                and not tree.branches
            )
            if (tree is None or not tree.branches or pending) and not settled_tree:
                # An unstable GP direction or map-admission wait is not
                # exploration exhaustion. Publishing frontier_exhausted here
                # cancels the persistent executor and strands its release
                # handshake before the next branch can dispatch.
                self.frontier_exhausted = False
                now = now_for(self)
                pose = getattr(self, "pose_odom", None)
                key = tuple(sorted(int(value) for value in pending))
                wait_ids = list(key)
                # The GP branch list is a set of speculative directions, not
                # the obligation ledger.  Run 20261103_141641 settled every
                # durable obligation at sim 2059 (``all_durable_graph_
                # obligations_settled``, repeated 959 times) but kept 48
                # "pending" branch ids that never got a projection; each small
                # change of that set reset the wait key, so the 30 s bound never
                # fired and the 180 s watchdog killed a finished mission.
                # Trust the planner's completion verdict and hold the key fixed
                # so the existing bounded wait can expire.
                graph_plan = getattr(self, "last_graph_route_plan", None)
                plan_complete = bool(
                    graph_plan is not None
                    and str(getattr(graph_plan, "status", "")) == "complete"
                    and str(getattr(graph_plan, "reason", ""))
                    == "all_durable_graph_obligations_settled")
                if plan_complete:
                    key = ("durable_obligations_settled",)
                if not key:
                    # No branch has been observed yet: this is the startup
                    # wait, not an exhausted mission.
                    self.publish_status(
                        "gp_branch_waiting", pending_branch_ids=[],
                        reason="awaiting_sensor_stability_or_safe_map_projection")
                    return
                timeout = float(getattr(self, "branch_wait_timeout", 3.0) or 0.0)
                if (getattr(self, "_branch_wait_key", None) != key
                        or getattr(self, "_branch_wait_since", 0.0) <= 0.0):
                    self._branch_wait_key = key
                    self._branch_wait_since = now
                    self._branch_wait_anchor = (
                        None if pose is None else (float(pose.x), float(pose.y))
                    )
                else:
                    anchor = getattr(self, "_branch_wait_anchor", None)
                    moved = bool(
                        anchor is not None and pose is not None
                        and math.hypot(
                            float(pose.x) - anchor[0],
                            float(pose.y) - anchor[1],
                        ) > 0.5
                    )
                    if moved:
                        self._branch_wait_since = now
                        self._branch_wait_anchor = (float(pose.x), float(pose.y))
                    elif timeout > 0.0 and now - self._branch_wait_since >= timeout:
                        # Runs 20261102_214754 and 20261103_001037 reached
                        # all_durable_graph_obligations_settled and then idled
                        # forever "awaiting sensor stability": the pending
                        # branches never got a valid projection, so the runner's
                        # completion checker (plan complete + DFS stack at the
                        # root) never ran and the 180 s watchdog killed a
                        # finished mission.  Bound the wait and declare
                        # exhaustion with evidence instead of hanging.
                        self.publish_status(
                            "gp_branch_wait_expired",
                            pending_branch_ids=wait_ids,
                            waited_seconds=round(float(now) - self._branch_wait_since, 1),
                            timeout_seconds=timeout,
                            reason="awaiting_sensor_stability_or_safe_map_projection",
                        )
                        rospy.logwarn(
                            "GP branch wait expired after %.1fs with %d pending "
                            "branches; declaring exploration exhausted",
                            float(now) - self._branch_wait_since, len(wait_ids),
                        )
                        # Every durable obligation is settled but these
                        # speculative GP directions never received an
                        # executable projection (T run 20261103_192943:
                        # 43 pending branches for the last 183 s, 42 of them at
                        # completed places).  They cannot be dispatched and they
                        # keep both the planner and the runtime audit gate
                        # (every_stable_candidate_started) waiting.  Bound the
                        # wait and record the decision on each branch.
                        superseded = []
                        if tree is not None:
                            for branch_id in wait_ids:
                                branch = tree.branches.get(int(branch_id))
                                if (branch is None
                                        or branch.get("state") != "pending"):
                                    continue
                                branch["state"] = "superseded"
                                branch["authentication_state"] = "superseded"
                                branch["authentication_failure_reason"] = (
                                    "no_executable_projection_after_timeout")
                                superseded.append(int(branch_id))
                            if superseded:
                                self.publish_status(
                                    "gp_branch_wait_superseded",
                                    branch_ids=superseded,
                                    waited_seconds=round(
                                        float(now) - self._branch_wait_since, 1),
                                    reason=(
                                        "no_executable_projection_after_timeout"),
                                )
                        self._branch_wait_since = 0.0
                        self._branch_wait_key = None
                        self.frontier_exhausted = True
                        return
                self.publish_status(
                    "gp_branch_waiting", pending_branch_ids=pending,
                    reason="awaiting_sensor_stability_or_safe_map_projection")
                return
        completion_gate = evaluate_completion(
            graph_ready=(
                not getattr(self, "place_memory_enabled", True)
                or getattr(self, "current_physical_place_id", None) is not None
            ),
            region_memory=getattr(self, "region_memory", None),
            work_item_ledger=getattr(self, "place_work_items", None),
            portal_probe_ledger=getattr(self, "portal_probe_ledger", None),
            portal_hypothesis_ledger=getattr(
                self, "portal_hypothesis_ledger", None,
            ),
            target_observation_work=getattr(
                self, "target_observation_work", None,
            ),
        )
        validation_pending = bool(
            self.frontier_validation_budget_exhausted
            or self.frontier_validation_pending
        )
        transaction = getattr(self, "portal_transaction", None)
        active_transaction = bool(
            transaction is not None and transaction.active
        )
        # A remote frontier or a durable unresolved ledger entry is a graph
        # obligation even when the ordinary candidate scorer returned no
        # endpoint. Keep these facts outside CompletionGate: the gate counts
        # durable obligations, while this flag represents a live snapshot
        # boundary that still needs a legal Portal conversion.
        structural_candidate_pending = bool(
            getattr(self, "last_place_graph_hop_skips", 0) > 0
        )
        local_reobserve_available = bool(
            getattr(self, "last_work_item_failed_viewpoint_skips", 0) > 0
            or getattr(self, "last_portal_probe_viewpoint_rejections", 0) > 0
            or getattr(self, "last_graph_policy_rejections", 0) > 0
        )
        graph_transit_available = bool(
            # ``last_portal_sources`` is only a structural candidate count.
            # Recovery may request transit only after portal selection has
            # proved at least one route executable through all admissions.
            getattr(self, "last_portal_executable_candidates", 0) > 0
            or getattr(self, "pending_local_egress", None) is not None
            or getattr(self, "pending_portal_retry", None) is not None
        )
        graph_plan = getattr(self, "last_graph_route_plan", None)
        if graph_plan is not None and getattr(graph_plan, "status", None) == "ready":
            graph_transit_available = graph_transit_available or getattr(
                graph_plan, "action", None
            ) in ("cross_portal", "probe_portal")
        evidence_signature = (
            getattr(self, "current_physical_place_id", None),
            getattr(self, "last_place_graph_hop_skips", 0),
            getattr(self, "last_portal_sources", 0),
            getattr(self, "last_portal_candidates_seen", 0),
            getattr(self, "last_portal_hard_rejected", 0),
            getattr(self, "last_portal_executable_candidates", 0),
            getattr(self, "last_portal_missing_transition_goals", 0),
            getattr(self, "last_portal_unbound_reprojection_skips", 0),
            getattr(self, "last_work_item_failed_viewpoint_skips", 0),
            getattr(self, "last_portal_probe_viewpoint_rejections", 0),
            getattr(self, "last_graph_policy_rejections", 0),
            (
                None
                if graph_plan is None
                else graph_plan.signature()
            ),
        )
        completion_state = getattr(self, "graph_completion_state", None)
        if completion_state is None:
            # Narrow injected fixtures may not construct runtime state. The
            # pure gate behavior remains available for those callers.
            completion_decision = None
        else:
            completion_decision = completion_state.decide(
                completion_gate,
                graph_ready=(
                    not getattr(self, "place_memory_enabled", True)
                    or getattr(self, "current_physical_place_id", None)
                    is not None
                ),
                active_transaction=active_transaction,
                validation_pending=validation_pending,
                has_executable_viewpoint=False,
                local_reobserve_available=local_reobserve_available,
                graph_transit_available=graph_transit_available,
                structural_candidate_pending=structural_candidate_pending,
                evidence_signature=evidence_signature,
            )

        if validation_pending:
            self.publish_status(
                "frontier_validation_pending",
                reason=(
                    "navfn_validation_budget_exhausted"
                    if self.frontier_validation_budget_exhausted
                    else "navfn_validation_unavailable"
                ),
                validation_state=self.navfn_last_validation_state,
            )
            rospy.logwarn_throttle(
                3.0,
                "Global frontier deferred exhaustion: Navfn validation "
                "is pending state=%s budget_exhausted=%s",
                self.navfn_last_validation_state,
                self.frontier_validation_budget_exhausted,
            )
            return
        if active_transaction:
            self.publish_status(
                "portal_transaction_selection_blocked",
                transaction_id=int(transaction.snapshot().transaction_id),
                route_id=int(transaction.snapshot().route_id),
                state=transaction.state,
                reason="portal_transaction_owned",
            )
            return

        if local_reobserve_available or structural_candidate_pending:
            self.publish_status(
                "no_successor_evidence",
                filtered={
                    "failed_viewpoint": getattr(self, "last_work_item_failed_viewpoint_skips", 0),
                    "portal_rejected": getattr(self, "last_portal_probe_viewpoint_rejections", 0),
                    "graph_policy": getattr(self, "last_graph_policy_rejections", 0),
                    "graph_hop": getattr(self, "last_place_graph_hop_skips", 0),
                },
            )
        if completion_decision is not None:
            if completion_decision.action == "complete_exploration":
                reopen_helper = getattr(self, "_reopen_pruned_observations_if_exhausted", None)
                cur_pid = getattr(self, "current_physical_place_id", None)
                if callable(reopen_helper) and cur_pid is not None:
                    now_fn = getattr(self, "_now_sec", None)
                    now_ts = (
                        float(now_fn())
                        if callable(now_fn)
                        else float(rospy.Time.now().to_sec())
                    )
                    if reopen_helper(cur_pid, now_ts, reason="graph_exhausted_reopen_pruned"):
                        return
                reopen_remaining = getattr(self, "_reopen_resolved_frontier_with_remaining_cells", None)
                if callable(reopen_remaining) and cur_pid is not None:
                    now_fn = getattr(self, "_now_sec", None)
                    now_ts = (
                        float(now_fn())
                        if callable(now_fn)
                        else float(rospy.Time.now().to_sec())
                    )
                    if reopen_remaining(cur_pid, now_ts, reason="graph_exhausted_remaining_frontier"):
                        return
                self.last_completion_gate_signature = None
                if not self.frontier_exhausted:
                    self.frontier_exhausted = True
                    self.publish_status(
                        "frontier_exhausted",
                        reason="no_safe_reachable_frontier",
                        route_clearance=round(float(self.clearance), 3),
                        frontier_clearance=round(float(self.frontier_clearance), 3),
                        observed_place_reentry_skips=int(
                            self.last_observed_place_reentry_skips
                        ),
                    )
                    rospy.logwarn(
                        "Global frontier exhausted: no safe reachable boundary; "
                        "releasing the current execution lease"
                    )
                return

            if completion_decision.action == "blocked_unresolved_obligations":
                if not local_reobserve_available and not graph_transit_available:
                    reopen_remaining = getattr(
                        self, "_reopen_resolved_frontier_with_remaining_cells", None
                    )
                    cur_pid = getattr(self, "current_physical_place_id", None)
                    if callable(reopen_remaining) and cur_pid is not None:
                        now_fn = getattr(self, "_now_sec", None)
                        now_ts = (
                            float(now_fn())
                            if callable(now_fn)
                            else float(rospy.Time.now().to_sec())
                        )
                        if reopen_remaining(cur_pid, now_ts, reason="graph_blocked_remaining_frontier"):
                            return
                # This is an explicit graph failure, not exploration success.
                # Do not set ``frontier_exhausted``: a future map/task event can
                # change the evidence signature and reopen recovery.
                if completion_decision.transition:
                    self.publish_status(
                        "graph_exploration_blocked",
                        reason=completion_decision.reason,
                        recovery_state=completion_decision.state,
                        obligation_counts=completion_decision.obligation_counts,
                        structural_candidate_pending=(
                            structural_candidate_pending
                        ),
                        local_reobserve_available=local_reobserve_available,
                        graph_transit_available=graph_transit_available,
                        graph_route_plan=(
                            None
                            if graph_plan is None
                            else (
                                graph_plan.as_dict()
                                if callable(getattr(graph_plan, "as_dict", None))
                                else graph_plan
                            )
                        ),
                        portal_candidates_seen=int(
                            getattr(self, "last_portal_candidates_seen", 0)
                        ),
                        portal_hard_rejected=int(
                            getattr(self, "last_portal_hard_rejected", 0)
                        ),
                        portal_executable_candidates=int(
                            getattr(self, "last_portal_executable_candidates", 0)
                        ),
                    )
                    rospy.logwarn(
                        "Global frontier graph blocked: unresolved obligations "
                        "have no executable viewpoint counts=%s",
                        completion_decision.obligation_counts,
                    )
                return

            if completion_decision.action in (
                "reobserve_current_place",
                "transit_to_pending_place",
            ):
                # Force the next planning cycle to rebuild the graph snapshot.
                # This is a logical recovery request; it never bypasses Navfn,
                # Portal certification, or the current collision checks.
                self.last_planning_wall = 0.0
                self.frontier_exhausted = False
                self.place_graph_waiting_for_portal = False
                if completion_decision.transition:
                    self.publish_status(
                        "graph_recovery_requested",
                        action=completion_decision.action,
                        reason=completion_decision.reason,
                        recovery_state=completion_decision.state,
                        obligation_counts=completion_decision.obligation_counts,
                        structural_candidate_pending=(
                            structural_candidate_pending
                        ),
                        local_reobserve_available=local_reobserve_available,
                        graph_transit_available=graph_transit_available,
                        graph_route_plan=(
                            None
                            if graph_plan is None
                            else (
                                graph_plan.as_dict()
                                if callable(getattr(graph_plan, "as_dict", None))
                                else graph_plan
                            )
                        ),
                        portal_candidates_seen=int(
                            getattr(self, "last_portal_candidates_seen", 0)
                        ),
                        portal_hard_rejected=int(
                            getattr(self, "last_portal_hard_rejected", 0)
                        ),
                        portal_executable_candidates=int(
                            getattr(self, "last_portal_executable_candidates", 0)
                        ),
                    )
                    rospy.logwarn(
                        "Global frontier requested graph recovery action=%s "
                        "reason=%s counts=%s",
                        completion_decision.action,
                        completion_decision.reason,
                        completion_decision.obligation_counts,
                    )
                return

            if completion_decision.action == "wait_for_evidence":
                if completion_decision.reason == "graph_not_ready":
                    return

        if self.last_place_graph_hop_skips > 0:
            # A remote frontier must wait for a future adjacent-place action;
            # bypassing that transition would reintroduce room reentry.
            if not self.place_graph_waiting_for_portal:
                self.place_graph_waiting_for_portal = True
                self.publish_status(
                    "place_graph_waiting_for_portal_frontier",
                    hop_limit=int(self.place_graph_hop_limit),
                    skipped_candidates=int(self.last_place_graph_hop_skips),
                    observed_place_reentry_skips=int(
                        self.last_observed_place_reentry_skips
                    ),
                    unresolved_candidates=int(
                        self.last_place_graph_unresolved_candidates
                    ),
                    uncertified_place_transition_skips=int(
                        self.last_uncertified_place_transition_skips
                    ),
                    portal_sources=int(self.last_portal_sources),
                    portal_candidates_seen=int(
                        getattr(self, "last_portal_candidates_seen", 0)
                    ),
                    portal_hard_rejected=int(
                        getattr(self, "last_portal_hard_rejected", 0)
                    ),
                    portal_executable_candidates=int(
                        getattr(self, "last_portal_executable_candidates", 0)
                    ),
                    portal_missing_transition_goals=int(
                        self.last_portal_missing_transition_goals
                    ),
                    portal_excluded=int(self.last_portal_excluded),
                    portal_rejected=int(self.last_portal_rejected),
                    portal_costmap_rejected=int(
                        self.last_portal_costmap_rejected
                    ),
                    portal_heading_rejected=int(
                        self.last_portal_heading_rejected
                    ),
                    portal_costmap_fallbacks=int(
                        self.last_portal_costmap_fallbacks
                    ),
                    portal_endpoint=self.last_portal_endpoint,
                )
            rospy.logwarn_throttle(
                3.0,
                "Global frontier holds exploration: all remaining "
                "candidates cross more than %d structural portal(s) "
                "(skipped=%d)",
                self.place_graph_hop_limit,
                self.last_place_graph_hop_skips,
            )
            return
        # Fixtures from before the recovery protocol may not expose its state
        # machine. Preserve the original strict gate semantics for them.
        if completion_decision is not None:
            return
        if not completion_gate.complete:
            signature = (
                completion_gate.reasons,
                tuple(sorted(completion_gate.counts.items())),
            )
            if signature != getattr(self, "last_completion_gate_signature", None):
                self.publish_status(
                    "frontier_waiting_for_durable_obligations",
                    reasons=list(completion_gate.reasons),
                    obligation_counts=completion_gate.counts,
                )
                self.last_completion_gate_signature = signature
            rospy.logwarn_throttle(
                3.0,
                "Global frontier waiting for durable obligations reasons=%s counts=%s",
                completion_gate.reasons,
                completion_gate.counts,
            )
            return
        self.last_completion_gate_signature = None
        if not self.frontier_exhausted:
            self.frontier_exhausted = True
            self.publish_status(
                "frontier_exhausted",
                reason="no_safe_reachable_frontier",
                route_clearance=round(float(self.clearance), 3),
                frontier_clearance=round(float(self.frontier_clearance), 3),
                observed_place_reentry_skips=int(
                    self.last_observed_place_reentry_skips
                ),
            )
            rospy.logwarn(
                "Global frontier exhausted: no safe reachable boundary; "
                "releasing the current execution lease"
            )
        rospy.logwarn_throttle(
            3.0,
            "Global frontier found no unknown boundary with a safe "
            "approach (route_clearance=%.2fm frontier_clearance=%.2fm)",
            self.clearance,
            self.frontier_clearance,
        )

    def planning_pose_snapshot(self):
        """Resolve the current map-frame robot pose for one planning cycle."""
        if not self._rehydration_inputs_ready_for_planning():
            return None
        if self.task_done or self.map_msg is None or self.pose_odom is None:
            return None
        message = self.map_msg
        map_frame = message.header.frame_id or "map"
        robot_map = self.transform_xy(
            map_frame,
            "odom",
            self.pose_odom.x,
            self.pose_odom.y,
        )
        if robot_map is None or message.info.resolution <= 0.0:
            return None
        now = now_for(self)
        if not self.navigation_stack_is_ready(robot_map, map_frame, now):
            return None
        robot_yaw_map = self.transform_yaw(
            map_frame,
            "odom",
            self.pose_odom.theta,
        )
        return message, robot_map, robot_yaw_map, now

    def record_current_place_visit(self, robot_map, now):
        """Append the measured pose to the current Place's visited path.

        Active doorway authentication is excluded: the robot is physically in
        the candidate room while the source Place is still current, so those
        poses must not become "prior exploration" of the source Place.
        """
        if not getattr(self, "place_memory_enabled", True):
            return
        place_id = getattr(self, "current_physical_place_id", None)
        memory = getattr(self, "region_memory", None)
        pose = getattr(self, "pose_odom", None)
        if place_id is None or memory is None or pose is None:
            return
        active_auth = getattr(
            self, "active_portal_authentication", lambda: None,
        )()
        if active_auth is not None:
            phase = str(getattr(active_auth, "phase", "") or "").strip().lower()
            state = str(getattr(active_auth, "state", "") or "").strip().lower()
            if phase in ("watching", "authenticating") or state in (
                "entering", "inside", "turning", "returning",
            ):
                return
        try:
            memory.record_visited_pose(
                int(place_id),
                map_xy=tuple(float(value) for value in robot_map[:2]),
                odom_xy=(float(pose.x), float(pose.y)),
                now=now,
            )
        except (AttributeError, TypeError, ValueError):
            pass

    def active_route_planning_is_deferred(self, robot_map, now):
        """Avoid rebuilding global grids while a stable route is progressing."""
        if self.active_frontier is None:
            return False
        active_distance = math.hypot(
            self.active_frontier[2] - robot_map[0],
            self.active_frontier[3] - robot_map[1],
        )
        command_distance = (
            float("inf")
            if self.active_last_waypoint_map is None
            else math.hypot(
                self.active_last_waypoint_map[0] - robot_map[0],
                self.active_last_waypoint_map[1] - robot_map[1],
            )
        )
        needs_planning = (
            self.recovery_pending_route_id == self.active_route_id
            or self.prefetched_frontier is not None
            or active_distance <= (
                self._b1_prefetch_horizon()
                if callable(getattr(self, "_b1_prefetch_horizon", None))
                else self.prefetch_distance
            )
            or command_distance <= self.waypoint_release_radius
            # In persistent mode the controller owns the failure terminal,
            # but that must not disable the stall clock itself: a controller
            # that never sends a terminal then defers this route forever.  Run
            # 20261102_054037 dispatched at sim 1362.9 and emitted nothing for
            # the remaining 180 s of the attempt.
            or (
                self.active_progress_time > 0.0
                and now - self.active_progress_time >= self.stall_timeout
            )
        )
        if not needs_planning:
            return now - self.last_planning_wall < self.planning_period
        _b2_fast = getattr(self, "newgen_b2", __import__("os").getenv("LSTE_NEWGEN_B2", "1") == "1")
        if (
            _b2_fast
            and self.recovery_pending_route_id != self.active_route_id
            and command_distance > self.waypoint_release_radius
            and active_distance > self.waypoint_release_radius
            and not (
                self.active_progress_time > 0.0
                and now - self.active_progress_time >= self.stall_timeout
            )
            and now - self.last_planning_wall < 0.35
        ):
            return True
        return False

    def build_frontier_planning_snapshot(
        self, message, robot_map, robot_yaw_map, now,
    ):
        """Build one internally consistent map, route graph, and pose snapshot."""
        map_context = self._build_frontier_map_context(message)
        # The terminal callback never invents a room identity when the final
        # scan has not yet produced a structural core. Resolve queued arrivals
        # from this complete map before selection consults place memory.
        if getattr(self, "place_memory_enabled", True):
            self.retry_pending_portal_arrivals(
                message,
                map_context.components,
                map_context.known_free,
                now,
            )
            bootstrap = getattr(self, "ensure_current_physical_place", None)
            if bootstrap is not None:
                bootstrap(
                    message,
                    map_context.components,
                    map_context.known_free,
                    robot_map,
                    now,
                )
        # A recovery action is explicitly inside its source place. Wait for a
        # structural component at the recovered pose before any selector pass;
        # otherwise a temporary SLAM split can mint a duplicate room node.
        if getattr(self, "place_memory_enabled", True) and not self.rebind_completed_local_egress_place(
            message,
            map_context.components,
            map_context.known_free,
            robot_map,
            now,
        ):
            return None
        self.record_current_place_visit(robot_map, now)
        # A target track can die without a completion event.  Release that
        # obligation before the claim refresh, otherwise it keeps the room
        # claim alive forever (runs 20261113_183353 / 20261112_220714).
        expire_target_work = getattr(
            self, "expire_stale_target_observation_work", None)
        if callable(expire_target_work):
            expire_target_work(now)
        # A visual target is a higher-level mission fact than an individual
        # frontier route. Do not select unrestricted exploration until its
        # current map-derived room identity is available.
        if getattr(self, "place_memory_enabled", True) and not self.refresh_target_region_claim(
            message,
            map_context.components,
            map_context.known_free,
            robot_map,
        ):
            return None
        route_graph = self._build_frontier_route_graph(
            message, map_context, robot_map, now,
        )
        if route_graph is None:
            return None
        return FrontierPlanningSnapshot(
            message=message,
            map_context=map_context,
            route_graph=route_graph,
            robot_map=robot_map,
            robot_yaw_map=robot_yaw_map,
            now=now,
        )
