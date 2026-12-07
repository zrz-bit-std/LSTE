"""Timer locking, error boundaries, and planning-cycle execution."""

import time
import traceback
from contextlib import nullcontext

import rospy

from global_frontier_planning_contract import PlanningProposal
from clock_provider import now_for


class GlobalFrontierPlanningRuntimeMixin:

    def _planning_context(self):
        """Use the lifecycle tick as the production serialization boundary."""
        lock = getattr(self, "planning_lock", None)
        return nullcontext() if lock is None else lock

    def sim_wall_ratio(self, now_wall=None):
        """Return the simulation-to-wall clock rate for diagnostics.

        The ratio is anchored at the first call in this process. It explains
        why a simulation-time budget can outlive a wall-clock mission bound;
        it never feeds back into any policy decision.
        """
        now_wall = time.monotonic() if now_wall is None else float(now_wall)
        now_sim = now_for(self)
        anchor = getattr(self, "_sim_wall_anchor", None)
        if anchor is None:
            self._sim_wall_anchor = (now_sim, now_wall)
            return None
        elapsed_wall = now_wall - float(anchor[1])
        if elapsed_wall < 5.0:
            return None
        return round((now_sim - float(anchor[0])) / elapsed_wall, 3)

    def _apply_place_wall_fallback(self):
        """Release one Place coverage gate that cannot progress in wall time.

        This mirrors the graph adapter's best-effort exit, but measures the
        dwell from the first timer tick that observed the uncovered Place.
        The adapter timer only starts when a graph route is materialized, so a
        held graph could otherwise wait for a budget that was never armed.
        """
        helper = getattr(self, "place_wall_fallback", None)
        report_method = getattr(self, "place_progress_report", None)
        pose = getattr(self, "pose_odom", None)
        now_wall = time.monotonic()
        ratio = self.sim_wall_ratio(now_wall)
        if helper is None or not callable(report_method) or pose is None:
            if helper is not None:
                helper.reset()
            return False
        report = report_method()
        place_id = report.get("place_id")
        ledger = getattr(self, "place_work_items", None)
        counter = getattr(
            ledger, "actionable_frontier_observation_count", None
        )
        actionable = (
            int(counter(place_id) or 0)
            if place_id is not None and callable(counter)
            else 0
        )
        waiting = (
            place_id is not None
            and not bool(report.get("observed"))
            and actionable == 0
        )
        due = helper.observe(
            place_id, waiting, (float(pose.x), float(pose.y)), now_wall,
        )
        if due is None:
            return False
        if not self._mark_place_observation_best_effort(due, now_for(self)):
            helper.reset()
            return False
        publish = getattr(self, "publish_status", None)
        if callable(publish):
            publish(
                "place_observation_wall_fallback",
                place_id=int(due),
                wall_seconds=round(float(helper.seconds), 1),
                sim_wall_ratio=ratio,
                reason="place_observation_no_wall_progress",
            )
        helper.reset()
        return True

    def planning_should_preempt(self):
        """Return whether the current snapshot has lost execution ownership."""
        if getattr(self, "planning_preempt_requested", False):
            return True
        due = getattr(self, "portal_authentication_physical_budget_due", None)
        return bool(callable(due) and due(now_for(self)))

    def request_planning_preempt(self, reason="execution_boundary"):
        """Invalidate the current snapshot from a callback-safe boundary.

        ROS callbacks may run while the lifecycle owner is inside an expensive
        map/candidate pass.  They cannot mutate route state there, but they can
        publish this one atomic invalidation fact so the pass stops at its next
        cooperative checkpoint.
        """
        self.planning_preempt_requested = True
        self.planning_preempt_requested_wall = time.monotonic()
        self.planning_preempt_reason = str(reason or "execution_boundary")

    def clear_planning_preempt(self):
        """Clear a callback invalidation after its queued fact is applied."""
        self.planning_preempt_requested = False
        self.planning_preempt_requested_wall = None
        self.planning_preempt_reason = ""

    def expire_stale_planning_preempt(self, now_wall=None):
        """Clear a preempt whose terminal never reached the lifecycle owner.

        ``request_planning_preempt`` only flips a flag; the lifecycle tick
        clears it after applying the terminal.  If that terminal is dropped the
        flag stays set, ``bfs`` aborts every snapshot and the planner goes
        silent (runs 20261112_220714, 20261113_154448, 20261113_183353 kept
        ``preempt_requested=true`` for 11-35 min).  A preempt only has to
        invalidate the pass that was running when the terminal arrived.
        """
        if not getattr(self, "planning_preempt_requested", False):
            return False
        started = getattr(self, "planning_preempt_requested_wall", None)
        if started is None:
            self.planning_preempt_requested_wall = time.monotonic()
            return False
        try:
            timeout = float(
                getattr(self, "planning_preempt_max_stale_seconds", 5.0) or 0.0
            )
        except (TypeError, ValueError):
            timeout = 5.0
        if timeout <= 0.0:
            return False
        now_wall = time.monotonic() if now_wall is None else float(now_wall)
        try:
            age = now_wall - float(started)
        except (TypeError, ValueError):
            return False
        if age < timeout:
            return False
        reason = str(getattr(self, "planning_preempt_reason", "") or "")
        self.clear_planning_preempt()
        publish = getattr(self, "publish_status", None)
        if callable(publish):
            publish(
                "planning_preempt_expired",
                reason=reason,
                age_seconds=round(age, 2),
                timeout_seconds=timeout,
            )
        return True

    def _clear_planning_preempt_if_drained(self):
        """Clear terminal invalidation only after its ingress batch is drained."""
        # In the production node LifecycleManager owns terminal ingress.  The
        # terminal callback sets the flag before enqueueing, and the lifecycle
        # handler clears it after applying that exact event.  Clearing here
        # would let the slow compute phase erase the invalidation before the
        # queued terminal is observed on the next tick.
        if getattr(self, "lifecycle_manager", None) is not None:
            return
        ingress_lock = getattr(self, "terminal_ingress_lock", None)
        pending = getattr(self, "pending_execution_terminals", None)
        if ingress_lock is None or pending is None:
            self.planning_preempt_requested = False
            self.planning_preempt_reason = ""
            return
        with ingress_lock:
            if not pending:
                self.planning_preempt_requested = False
                self.planning_preempt_reason = ""

    def _planning_proposal_is_current(self, proposal):
        """Check the optimistic proposal and the legacy terminal flag."""
        if proposal is None:
            return not self.planning_should_preempt()
        gate = getattr(self, "planning_proposal_gate", None)
        if gate is None:
            return not self.planning_should_preempt()
        decision = gate.check(
            proposal.token,
            getattr(self, "active_route_id", 0),
        )
        return bool(decision.accepted and not self.planning_should_preempt())

    def _finish_planning_cycle(self, token):
        """Drain queued execution facts after the slow pass releases state."""
        gate = getattr(self, "planning_proposal_gate", None)
        with self._planning_context():
            if gate is not None:
                gate.finish(token)
            drain_terminals = getattr(
                self, "_drain_execution_terminals_locked", None
            )
            if drain_terminals is not None:
                drain_terminals()
            self._clear_planning_preempt_if_drained()
            # Cooperative compute checkpoints only yield. Apply the same
            # physical failure/necessary return at this serialized owner edge,
            # after real terminal/arrival facts had their chance to settle.
            progress = getattr(self, "check_portal_authentication_physical_progress", None)
            if callable(progress):
                progress(now_for(self))
        self.planning_cycle_proposal = None

    def _prepare_planning_cycle(self):
        """Perform only short ingress work before the expensive selector."""
        with self._planning_context():
            drain_terminals = getattr(
                self, "_drain_execution_terminals_locked", None
            )
            if drain_terminals is not None:
                drain_terminals()
            self._clear_planning_preempt_if_drained()
            expire_preempt = getattr(
                self, "expire_stale_planning_preempt", None)
            if callable(expire_preempt):
                expire_preempt()
            # A pending predecessor ACK gates every successor cycle and no
            # policy timer reaches it. Bound that wait in wall time before the
            # block below is evaluated.
            expire_release = getattr(
                self, "expire_stale_controller_release_wait", None
            )
            if callable(expire_release):
                expire_release()
            pending_for_route = getattr(
                self, "_pending_controller_release_for_route", None
            )
            try:
                current_route_id = int(
                    getattr(self, "active_route_id", 0) or 0
                )
            except (TypeError, ValueError):
                current_route_id = 0
            release_blocks_current_route = bool(
                getattr(self, "awaiting_controller_lease_release_ack", False)
                and (
                    current_route_id <= 0
                    or not callable(pending_for_route)
                    or pending_for_route(current_route_id) is not None
                )
            )
            if release_blocks_current_route:
                now = time.monotonic()
                last_report = float(
                    getattr(self, "last_controller_lease_wait_report_wall", 0.0)
                    or 0.0
                )
                if now - last_report >= 1.0:
                    self.last_controller_lease_wait_report_wall = now
                    pending_release = (
                        pending_for_route(current_route_id)
                        if callable(pending_for_route) and current_route_id > 0
                        else getattr(self, "pending_controller_lease_release", None)
                    )
                    if isinstance(pending_release, dict):
                        self.publish_status(
                            "controller_lease_released",
                            **dict(pending_release),
                            released_route_id=int(pending_release.get("route_id", 0) or 0),
                            released_route_kind=str(pending_release.get("route_kind", "") or ""),
                            release_reason="controller_lease_release_retry",
                        )
                    self.publish_status(
                        "controller_lease_release_wait",
                        active_route_id=current_route_id,
                        pending_controller_lease_releases=getattr(
                            self, "pending_controller_lease_releases", None
                        ),
                        pending_controller_lease_release=getattr(
                            self, "pending_controller_lease_release", None
                        ),
                    )
                return None, True
            decision_wake = None
            decision_scheduler = getattr(self, "decision_wake_scheduler", None)
            event_driven = bool(
                getattr(self, "event_driven_deliberation_enabled", False)
            )
            if (
                event_driven
                and self.active_frontier is None
                and getattr(self, "lifecycle_manager", None) is None
            ):
                decision_wake = (
                    None
                    if decision_scheduler is None
                    else decision_scheduler.claim()
                )
                # Navfn workers enqueue a scheduler wake when a result is
                # committed.  Do not use the result ledger itself as a second
                # wake source: an unmatched/stale result would make every
                # timer tick re-enter the expensive planner indefinitely.
                # The fallback is retained only for narrow legacy fixtures
                # that do not expose a scheduler at all.
                navfn_result_ready = bool(
                    decision_scheduler is None
                    and getattr(self, "_navfn_validation_result_ready", lambda: False)()
                )
                if decision_wake is None and not navfn_result_ready:
                    return None, True
                if decision_wake is not None:
                    wake_payload = decision_wake.as_dict()
                else:
                    wake_payload = {
                        "sequence": None,
                        "reasons": ["navfn_validation_completed"],
                        "reason": "navfn_validation_completed",
                    }
                self.publish_status(
                    "graph_decision_wake",
                    decision_wake=wake_payload,
                )
            gate = getattr(self, "planning_proposal_gate", None)
            token = (
                None
                if gate is None
                else gate.begin(
                    active_route_id=getattr(self, "active_route_id", 0),
                    wake_sequence=(
                        None if decision_wake is None else decision_wake.sequence
                    ),
                )
            )
            self.planning_cycle_token = token
            return token, False

    def on_timer(self, _event):
        cycle_lock = getattr(self, "planning_cycle_lock", None)
        if cycle_lock is not None and not cycle_lock.acquire(False):
            self.planning_cycle_skipped = int(
                getattr(self, "planning_cycle_skipped", 0)
            ) + 1
            return
        started = time.monotonic()
        token = None
        self.planning_cycle_active = True
        self.planning_cycle_started_wall = started
        try:
            try:
                # A crossing_verified lease must be resolved even when no
                # frontier/selection cycle runs (controller lease release or
                # an idle planner).  This timer is the unconditional boundary.
                resolve_crossing = getattr(
                    self, "resolve_verified_portal_crossing", None
                )
                if callable(resolve_crossing):
                    resolve_crossing()
                # A held graph materializes no route, so the adapter's
                # simulation-time best-effort timer is never armed. Bound that
                # hold in wall time before the mission watchdog fires.
                self._apply_place_wall_fallback()
                recovery = getattr(self, "_update_place_execution_recovery", None)
                if callable(recovery) and recovery():
                    return
                auth_progress = getattr(self, "check_portal_authentication_physical_progress", None)
                if callable(auth_progress) and auth_progress(now_for(self)):
                    return
                token, skip = self._prepare_planning_cycle()
                if skip:
                    return
                self._on_timer(_event, token=token)
            except Exception:
                rospy.logerr(
                    "Global frontier timer failed; retaining the last goal: %s",
                    traceback.format_exc().strip(),
                )
        finally:
            self._finish_planning_cycle(token)
            self.planning_cycle_token = None
            self.planning_cycle_active = False
            elapsed = time.monotonic() - started
            # A timer can finish after rospy has torn down its clock during
            # tests or an operator stop.  Teardown is not a planning failure;
            # keep the final heartbeat best-effort and avoid a stray thread
            # traceback obscuring the actual run result.
            try:
                rospy.loginfo_throttle(
                    5.0,
                    "Global frontier heartbeat active=%s pending=%s map_ready=%s "
                    "costmap_ready=%s cycle=%.3fs lock_skips=%d",
                    self.active_frontier is not None,
                    self.prefetched_frontier is not None,
                    self.map_msg is not None,
                    self.fresh_costmap() is not None,
                    elapsed,
                    int(getattr(self, "planning_cycle_skipped", 0)),
                )
            except Exception:
                pass
            if elapsed > 1.5:
                try:
                    rospy.logwarn(
                        "Global frontier cycle slow: %.3fs active=%s pending=%s "
                        "proposal_generation=%s",
                        elapsed,
                        self.active_frontier is not None,
                        self.prefetched_frontier is not None,
                        getattr(
                            getattr(self, "planning_proposal_gate", None),
                            "generation",
                            None,
                        ),
                    )
                except Exception:
                    pass
            if cycle_lock is not None:
                cycle_lock.release()

    def _on_timer(self, _event, token=None):
        pose = self.planning_pose_snapshot()
        if pose is None:
            return
        message, robot_map, robot_yaw_map, now = pose
        if self.active_route_planning_is_deferred(robot_map, now):
            return
        self.last_planning_wall = now
        snapshot_started = time.monotonic()
        snapshot = self.build_frontier_planning_snapshot(
            message, robot_map, robot_yaw_map, now,
        )
        snapshot_elapsed = time.monotonic() - snapshot_started
        if snapshot_elapsed > 1.0:
            rospy.logwarn(
                "Global frontier planning phase=snapshot elapsed=%.3fs "
                "map=%dx%d active=%s",
                snapshot_elapsed,
                int(message.info.width),
                int(message.info.height),
                self.active_frontier is not None,
            )
        if snapshot is None:
            return
        self.last_map_epoch = getattr(
            getattr(snapshot.map_context, "components", None), "epoch", None
        )
        if self.planning_should_preempt() or (
            token is not None
            and not self._planning_proposal_is_current(
                PlanningProposal(token, None)
            )
        ):
            rospy.loginfo(
                "Global frontier planning preempted phase=post_snapshot reason=%s",
                getattr(self, "planning_preempt_reason", "unknown"),
            )
            return
        self.commit_departed_place_after_boundary_crossing(snapshot)
        replay = getattr(self, "replay_deferred_replan_if_ready", None)
        if replay is not None:
            replay()
        route_graph = snapshot.route_graph
        map_context = snapshot.map_context
        active_update_started = time.monotonic()
        active_cell, held_waypoint_map = self.update_active_frontier(snapshot)
        active_update_elapsed = time.monotonic() - active_update_started
        if active_update_elapsed > 1.0:
            rospy.logwarn(
                "Global frontier planning phase=active_update elapsed=%.3fs "
                "active=%s",
                active_update_elapsed,
                self.active_frontier is not None,
            )
        if self.planning_should_preempt() or (
            token is not None
            and not self._planning_proposal_is_current(
                PlanningProposal(token, None)
            )
        ):
            rospy.loginfo(
                "Global frontier planning preempted phase=active_update reason=%s",
                getattr(self, "planning_preempt_reason", "unknown"),
            )
            return
        if active_cell is None:
            selection_started = time.monotonic()
            active_cell, selection_mode, wait_for_validation = (
                self.select_next_active_frontier(snapshot)
            )
            if active_cell is None and getattr(self, "frontier_action_policy", "") == "bfs_fifo":
                wait_count = getattr(self, "_bfs_wait_none_count", 0) + 1 if wait_for_validation else 0
                self._bfs_wait_none_count = wait_count
                if not wait_for_validation or wait_count >= 15:
                    from global_frontier_bfs_policy import select_bfs_fallback_candidate
                    bfs_cand = select_bfs_fallback_candidate(self, snapshot)
                    if bfs_cand is not None:
                        active_cell = bfs_cand
                        selection_mode = "bfs_unresolved_fallback"
                        wait_for_validation = False
                        self._bfs_wait_none_count = 0
            else:
                self._bfs_wait_none_count = 0
            selection_elapsed = time.monotonic() - selection_started
            if selection_elapsed > 1.0:
                report = getattr(
                    self, "last_local_work_item_rehydration_report", {}
                ) or {}
                rospy.logwarn(
                    "Global frontier planning phase=selection elapsed=%.3fs "
                    "wait=%s work_candidates=%s frontier_candidates=%s",
                    selection_elapsed,
                    bool(wait_for_validation),
                    report.get("candidate_count"),
                    getattr(self, "last_frontier_candidates_seen", None),
                )
            if self.planning_should_preempt() or (
                token is not None
                and not self._planning_proposal_is_current(
                    PlanningProposal(token, None)
                )
            ):
                rospy.loginfo(
                    "Global frontier planning preempted phase=selection reason=%s",
                    getattr(self, "planning_preempt_reason", "unknown"),
                )
                return
            if wait_for_validation:
                return
            if active_cell is None:
                self._report_no_frontier_selection()
                return
            proposal = PlanningProposal(
                token=token,
                candidate=active_cell,
                selection_mode=selection_mode,
                wait_for_validation=bool(wait_for_validation),
            )
            self.planning_cycle_proposal = proposal

            def commit_selected_route():
                # The expensive proposal is computed outside this lock. The
                # caller owns the short ``planning_lock -> proposal_gate``
                # commit order; keeping the callback lock-free avoids a
                # reverse acquisition cycle with terminal ingress.
                if not self.activate_selected_frontier(
                    message,
                    proposal.candidate,
                    map_context.components,
                    map_context.known_free,
                    now,
                    robot_map,
                    robot_yaw_map,
                    route_graph.route_steps,
                    route_graph.seed,
                    proposal.selection_mode,
                ):
                    self.publish_status(
                        "route_activation_rejected",
                        selection_mode=str(proposal.selection_mode),
                        candidate=[
                            round(float(proposal.candidate[0]), 3),
                            round(float(proposal.candidate[1]), 3),
                        ],
                        route_kind=str(
                            getattr(self, "active_route_kind", "") or ""
                        ),
                    )
                    return False
                self.publish_active_route_command(
                    message,
                    proposal.candidate,
                    held_waypoint_map,
                    route_graph.route_steps,
                    route_graph.seed,
                    robot_map,
                    robot_yaw_map,
                )
                return True

            gate = getattr(self, "planning_proposal_gate", None)
            if gate is None:
                with self._planning_context():
                    commit_selected_route()
            else:
                with self._planning_context():
                    decision = gate.commit_if_current(
                        proposal.token,
                        getattr(self, "active_route_id", 0),
                        commit_selected_route,
                    )
                if not decision.accepted:
                    rospy.loginfo(
                        "Global frontier discarded stale route proposal reason=%s",
                        decision.reason,
                    )
                    self.publish_status(
                        "route_proposal_discarded",
                        reason=str(decision.reason),
                        selection_mode=str(proposal.selection_mode),
                        candidate=[
                            round(float(proposal.candidate[0]), 3),
                            round(float(proposal.candidate[1]), 3),
                        ],
                        active_route_id=int(
                            getattr(self, "active_route_id", 0) or 0
                        ),
                    )
            return

        proposal = PlanningProposal(
            token=token,
            candidate=active_cell,
            selection_mode="active_route_refresh",
        )
        self.planning_cycle_proposal = proposal
        gate = getattr(self, "planning_proposal_gate", None)

        def commit():
            self.publish_active_route_command(
                message,
                proposal.candidate,
                held_waypoint_map,
                route_graph.route_steps,
                route_graph.seed,
                robot_map,
                robot_yaw_map,
            )
            return True

        if gate is None:
            with self._planning_context():
                commit()
        else:
            with self._planning_context():
                decision = gate.commit_if_current(
                    proposal.token,
                    getattr(self, "active_route_id", 0),
                    commit,
                )
            if not decision.accepted:
                rospy.loginfo(
                    "Global frontier discarded stale route refresh reason=%s",
                    decision.reason,
                )
