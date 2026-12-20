"""Build and rank one frontier-selection snapshot."""

import math

import numpy as np

from global_frontier_action_policy import (
    ACTION_ADJACENT,
    ACTION_LOCAL,
    ACTION_PROBE,
    ACTION_TARGET_DIRECTION,
    ACTION_VIEWPOINT_RETRY,
    unique_action_tiers,
)
from global_frontier_frontier_decision import (
    FRONTIER_ACTION_ORDER,
    candidate_from_route,
    select_frontier_action,
)
from global_frontier_models import FrontierSelectionRequest
from global_frontier_portal_probe_adapter import (
    select_probe_route,
    selection_report,
)
from global_frontier_graph_route_gate import (
    candidate_matches_graph_plan,
    candidate_matches_tsp_work_item,
    candidate_refines_graph_plan,
    graph_plan_is_exclusive,
)
from global_frontier_graph_route_transaction import with_graph_action
from global_frontier_scoring import (
    initialise_score_pools,
    record_scored_candidate,
)


class GlobalFrontierSelectionPlannerMixin:
    """Convert map evidence into local endpoints or one portal action."""

    @staticmethod
    def _graph_snapshot_identity_sets(candidates):
        """Extract durable identities from candidates in one map snapshot."""
        work_item_ids = set()
        probe_ids = set()
        portal_ids = set()
        for candidate in candidates or ():
            try:
                work_item_id = int(getattr(candidate, "work_item_id", 0))
            except (TypeError, ValueError):
                work_item_id = 0
            route = getattr(candidate, "route", ()) or ()
            action = route[17] if len(route) > 17 else None
            local_action = action in (
                "bootstrap_observation", "observe_local_work", "retry_viewpoint", "reinspect_target")
            legacy_local = len(route) <= 17 and getattr(candidate, "portal_id", None) is None
            if work_item_id > 0 and (local_action or legacy_local):
                work_item_ids.add(work_item_id)
            try:
                probe_id = int(getattr(candidate, "portal_id", 0))
            except (TypeError, ValueError):
                probe_id = 0
            if probe_id > 0:
                probe_ids.add(probe_id)
            route = getattr(candidate, "route", ()) or ()
            if len(route) > 19:
                try:
                    portal_id = int(route[19])
                except (TypeError, ValueError):
                    portal_id = 0
                if portal_id > 0:
                    portal_ids.add(portal_id)
        return work_item_ids, probe_ids, portal_ids

    def choose_frontier(
        self, message, steps, frontier, unknown, occupied, now, excluded=None,
        validation=None, robot_map=None, heading_reference=None,
        max_heading_delta=None, route_seed=None, semantic_hint=None,
        semantic_pursuit=False,
        preferred_steps=None, preferred_mask=None,
        selection_tier="strict_clearance", route_anchor_xy=None,
        score_path_from_steps=False, components=None, allowed_region_tiers=None,
        allow_portal_transitions=False, graph_route_planning=True,
        prefetch_mode=False,
    ):
        """Select a local endpoint or one deliberate doorway transition."""
        self.last_frontier_decision = None
        # GP+SLAM owns the entire temporary Portal observation period. Hold
        # normal Place/WorkItem selection during the quiet deduplication window
        # as well as while a branch is being entered, viewed, and returned.
        if getattr(self, "gp_portal_assistance_enabled", False):
            auth = getattr(self, "active_portal_authentication", lambda: None)()
            task = getattr(self, "junction_portal_authentication", None)
            observation_active = bool(
                task is not None
                and getattr(task, "branches", None)
                and getattr(task, "phase", "") in ("watching", "authenticating")
                and not task.all_finished()
            )
            if auth is not None or observation_active:
                self._reset_frontier_selection_metrics()
                if auth is None:
                    return None
                auth_steps = preferred_steps if preferred_steps is not None else steps
                if preferred_mask is not None and steps is not None:
                    # The relaxed field is the existing observation/recovery
                    # topology, not permission for a relaxed endpoint. A narrow
                    # raster connection can split strict BFS components even
                    # when both endpoints satisfy strict clearance and native
                    # Navfn/TEB can route between them. Keep endpoint admission
                    # strict while preserving that already-supported topology.
                    auth_steps = np.where(preferred_mask, steps, -1)
                return self.choose_gp_branch_frontier(
                    message, auth_steps,
                    now, robot_map, semantic_hint, excluded)
        # Keep the named candidate alongside the legacy route tuple until the
        # outer lifecycle commits it.  The tuple is the public compatibility
        # boundary, but it cannot carry the candidate's physical Place ID;
        # dropping that identity would reject a valid same-Place refinement.
        self.last_graph_selected_candidate = None
        route_anchor_xy = robot_map if route_anchor_xy is None else route_anchor_xy
        header = getattr(message, "header", None)
        map_frame = getattr(header, "frame_id", "map") or "map"
        projector_factory = getattr(self, "planar_xy_projector", None)
        map_to_physical = (
            None
            if projector_factory is None
            else projector_factory("odom", map_frame)
        )
        request = FrontierSelectionRequest(
            message=message,
            steps=steps,
            unknown=unknown,
            occupied=occupied,
            now=now,
            excluded=excluded,
            validation=validation,
            robot_map=robot_map,
            heading_reference=heading_reference,
            max_heading_delta=max_heading_delta,
            route_seed=route_seed,
            semantic_hint=semantic_hint,
            semantic_pursuit=semantic_pursuit,
            preferred_steps=preferred_steps,
            preferred_mask=preferred_mask,
            selection_tier=selection_tier,
            route_anchor_xy=route_anchor_xy,
            score_path_from_steps=score_path_from_steps,
            components=components,
            allowed_region_tiers=allowed_region_tiers,
            allow_portal_transitions=allow_portal_transitions,
            map_to_physical_xy=map_to_physical,
        )
        minimum_steps = int(
            math.ceil(self.min_path_distance / message.info.resolution)
        )
        approach_cells = max(
            1,
            int(
                math.ceil(
                    self.frontier_approach_distance / message.info.resolution
                )
            ),
        )
        if (
            graph_route_planning
            and getattr(self, "graph_route_planner_enabled", False)
        ):
            snapshot_epoch = getattr(components, "epoch", None)
            self.last_graph_snapshot_projection_complete = False
            self.last_graph_snapshot_visible_work_item_ids = None
            self.last_graph_snapshot_visible_probe_ids = None
            self.last_graph_snapshot_visible_portal_ids = None
            self.last_graph_snapshot_candidate_count = 0
            self.last_graph_snapshot_epoch = snapshot_epoch
        rows, cols = np.nonzero(frontier)
        structural_boundary_path = bool(
            graph_route_planning
            and getattr(self, "graph_route_planner_enabled", False)
            and getattr(self, "branch_first_enabled", False)
            and getattr(self, "structural_boundary_probe_candidates", None)
            is not None
        )
        can_rehydrate_local_work = bool(
            graph_route_planning
            and getattr(self, "graph_route_planner_enabled", False)
            and getattr(self, "pending_local_work_item_candidates", None)
            is not None
        )
        place_entry_rehydration_pending = (
            getattr(self, "place_entry_rehydration_pending", None) is not None
        )
        if (
            rows.size == 0
            and not structural_boundary_path
            and not can_rehydrate_local_work
            and not place_entry_rehydration_pending
        ):
            return None
        # Reconcile the durable Place/WorkItem ledger before checking whether
        # this snapshot contains ordinary frontier cells. A Portal arrival
        # deliberately installs ``place_entry_rehydration_pending`` so that
        # the first post-arrival map owns this handoff. The previous order
        # returned early when ``frontier`` was empty, leaving that flag set
        # forever and making the event-driven planner wait for a map event
        # that could never be required again. Context construction is the
        # explicit one-snapshot reconciliation boundary.
        context = self._prepare_frontier_selection_context(
            message,
            steps,
            frontier,
            unknown,
            occupied,
            route_anchor_xy,
            components,
            now,
            map_to_physical,
        )
        self.last_selection_context = context
        if rows.size > self.candidate_limit:
            indices = np.linspace(
                0, rows.size - 1, self.candidate_limit, dtype=np.int64,
            )
            rows, cols = rows[indices], cols[indices]

        # Candidate projection is the first half of the graph boundary.  Do
        # not filter this pass through a stale local WorkItem lease: the
        # complete current snapshot must be allowed to rediscover the durable
        # identity before the graph planner is asked to reuse it.
        graph_plan = None
        graph_prepare = getattr(self, "_prepare_graph_route_action", None)
        if graph_route_planning and graph_prepare is not None and getattr(
            self, "graph_route_planner_enabled", False
        ):
            # A crossed Portal/probe can be reprojection-only and needs its
            # durable preference during portal collection. Local WorkItems
            # must remain unfiltered until their current viewpoint is scored.
            existing_plan = getattr(self, "last_graph_route_plan", None)
            lease_reusable = bool(
                getattr(self, "graph_route_plan_lease_active", False)
                and existing_plan is not None
                and (
                    not callable(
                        getattr(self, "_graph_route_plan_lease_matches_current", None)
                    )
                    or self._graph_route_plan_lease_matches_current(existing_plan)
                )
            )
            if lease_reusable and getattr(existing_plan, "action", None) in {
                "cross_portal", "probe_portal",
            }:
                install = getattr(self, "_install_graph_route_preference", None)
                if callable(install):
                    install(existing_plan)
            else:
                # Do not let a stale preference from the previous snapshot
                # suppress the complete current candidate projection.
                self.graph_route_work_item_id = None
                self.graph_route_work_item_filter = None
                self.graph_route_probe_id = None
                self.graph_route_portal_id = None
        # A failed physical viewpoint is retried only through another safe
        # endpoint tied to the same WorkItem support, never as a generic goal.
        ranking_action_tiers = unique_action_tiers(
            (
                ACTION_VIEWPOINT_RETRY,
                ACTION_TARGET_DIRECTION,
                *tuple(context.action_tiers),
            ),
            include_probe=True,
        )
        pools = initialise_score_pools(ranking_action_tiers)
        portal_sources = {}
        probe_candidates = []
        frontier_decision_candidates = []
        graph_obligation_candidates = []
        self._collect_frontier_score_pools(
            request,
            rows,
            cols,
            context,
            pools,
            portal_sources,
            minimum_steps,
            approach_cells,
            probe_candidates=probe_candidates,
            frontier_decision_candidates=frontier_decision_candidates,
            graph_obligation_candidates=graph_obligation_candidates,
        )
        if getattr(self, "planning_should_preempt", lambda: False)():
            return None
        rehydrated_candidates = []
        rehydrate_work = getattr(
            self, "pending_local_work_item_candidates", None,
        )
        if rehydrate_work is not None and (graph_route_planning or prefetch_mode):
            if prefetch_mode and not graph_route_planning:
                _saved_wi_id = getattr(self, "graph_route_work_item_id", None)
                _saved_wi_filter = getattr(self, "graph_route_work_item_filter", None)
                self.graph_route_work_item_id = None
                self.graph_route_work_item_filter = None
                try:
                    rehydrated_candidates.extend(
                        rehydrate_work(request, context, frontier, approach_cells)
                    )
                finally:
                    self.graph_route_work_item_id = _saved_wi_id
                    self.graph_route_work_item_filter = _saved_wi_filter
            else:
                rehydrated_candidates.extend(
                    rehydrate_work(request, context, frontier, approach_cells)
                )
        if getattr(self, "planning_should_preempt", lambda: False)():
            return None
        rehydrate_probes = getattr(self, "pending_portal_probe_candidates", None)
        if rehydrate_probes is not None:
            rehydrated_candidates.extend(
                rehydrate_probes(request, context, frontier, approach_cells)
            )
        if getattr(self, "planning_should_preempt", lambda: False)():
            return None
        # The full graph-first method also compiles a doorway when its far side
        # is already known free.  That opening is no longer a frontier, so it
        # cannot be found by the normal per-frontier loop above.  Keep this
        # capability behind the named branch-first method contract; baselines
        # and the strict ablation retain their historical frontier semantics.
        structural_boundary_probes = getattr(
            self, "structural_boundary_probe_candidates", None
        )
        if (
            structural_boundary_probes is not None
            and graph_route_planning
            and getattr(self, "graph_route_planner_enabled", False)
            and getattr(self, "branch_first_enabled", False)
        ):
            rehydrated_candidates.extend(
                structural_boundary_probes(request, context, approach_cells)
            )
        if getattr(self, "planning_should_preempt", lambda: False)():
            return None
        self._is_child_room_local_ordering = False
        self._preferred_local_wi_id = None
        _dfs = getattr(self, "place_dfs", None)
        _dfs_stack = () if _dfs is None else tuple(getattr(_dfs, "stack", ()) or ())
        if (
            len(_dfs_stack) > 1
            and getattr(self, "local_wi_tsp_ordering_enabled", True)
            and request.robot_map is not None
        ):
            from global_frontier_wi_ordering import order_local_work_items_open_tsp
            tsp_inputs = [
                (
                    cand.work_item_id,
                    cand.x,
                    cand.y,
                    0 if getattr(cand, "work_item_match", "") == "semantic_hotspot" else 1,
                )
                for _, _, cand in rehydrated_candidates
                if getattr(cand, "action_tier", None) == "local"
                and getattr(cand, "work_item_id", None) is not None
            ]
            ordered_ids = order_local_work_items_open_tsp(
                request.robot_map,
                request.heading_reference,
                tsp_inputs,
            )
            self._is_child_room_local_ordering = True
            self._preferred_local_wi_id = ordered_ids[0] if ordered_ids else None
        for frontier_row, frontier_col, candidate in rehydrated_candidates:
            scored = self._score_frontier_endpoint(
                request,
                frontier_row,
                frontier_col,
                candidate,
                context,
            )
            if scored is None:
                continue
            (
                scored_candidate,
                pool_name,
                pursuit_candidate,
                ranking_action_tier,
            ) = scored
            record_scored_candidate(
                pools,
                ranking_action_tier,
                scored_candidate,
                pool_name,
                pursuit_candidate,
                request.steps[candidate.row, candidate.col],
                minimum_steps,
                request.selection_tier,
                self.min_structure_cells,
            )
            route_steps = request.steps[candidate.row, candidate.col]
            route_is_executable = (
                route_steps >= minimum_steps
                or request.selection_tier == "navfn_observation_recovery"
            )
            # A rehydrated WorkItem has already passed its own reachable-cell,
            # costmap, and viewpoint-availability checks.  Keep its durable
            # identity in the graph projection even when the recovered
            # viewpoint is nearer than the generic frontier minimum.  That
            # minimum is a ranking guard for raw frontier geometry; applying
            # it here turns a valid durable local obligation into an empty
            # projection and leaves the predecessor in terminal hold.
            durable_work_item_projection = (
                getattr(candidate, "work_item_match", None)
                == "rehydrated_work_item"
            )
            if frontier_decision_candidates is not None and route_is_executable:
                frontier_decision_candidates.append(
                    candidate_from_route(
                        scored_candidate,
                        region_tier=pool_name,
                        ranking_category=ranking_action_tier,
                        map_epoch=getattr(request.components, "epoch", None),
                        place_id=context.source_place_id,
                    )
                )
            if graph_obligation_candidates is not None and (
                route_is_executable or durable_work_item_projection
            ):
                graph_obligation_candidates.append(
                    candidate_from_route(
                        scored_candidate,
                        region_tier=pool_name,
                        ranking_category=ranking_action_tier,
                        map_epoch=getattr(request.components, "epoch", None),
                        place_id=context.source_place_id,
                    )
                )
            if (
                len(scored_candidate) > 15
                and scored_candidate[15] is not None
            ):
                probe_candidates.append(
                    (scored_candidate, pool_name, ranking_action_tier)
                )

        # Candidate construction can rehydrate a probe and bind a WorkItem.
        # This event is the explicit barrier consumed by the graph planner:
        # every identity below has passed current-map reachability and
        # costmap/Navfn admission before graph materialization begins.
        if graph_route_planning and graph_prepare is not None and getattr(
            self, "graph_route_planner_enabled", False
        ):
            snapshot_epoch = getattr(request.components, "epoch", None)
            reuse_graph_plan_lease = bool(
                getattr(self, "graph_route_plan_lease_active", False)
            )
            visible_ids, visible_probe_ids, visible_portal_ids = (
                self._graph_snapshot_identity_sets(graph_obligation_candidates)
            )
            identity_keys = {
                ("work_item", value) for value in visible_ids
            }
            identity_keys.update(
                ("portal_probe", value) for value in visible_probe_ids
            )
            identity_keys.update(
                ("portal", value) for value in visible_portal_ids
            )
            self.last_graph_snapshot_projection_complete = True
            self.last_graph_snapshot_visible_work_item_ids = tuple(
                sorted(int(value) for value in visible_ids)
            )
            self.last_graph_snapshot_visible_probe_ids = tuple(
                sorted(int(value) for value in visible_probe_ids)
            )
            self.last_graph_snapshot_visible_portal_ids = tuple(
                sorted(int(value) for value in visible_portal_ids)
            )
            self.last_graph_snapshot_candidate_count = int(
                len(identity_keys)
            )
            self.last_graph_snapshot_epoch = snapshot_epoch
            projection_signature = (
                snapshot_epoch,
                tuple(sorted(identity_keys)),
            )
            if projection_signature != getattr(
                self, "last_graph_snapshot_projection_signature", None
            ):
                self.last_graph_snapshot_projection_signature = (
                    projection_signature
                )
                self.publish_status(
                    "graph_route_projection_complete",
                    map_epoch=snapshot_epoch,
                    visible_work_item_ids=sorted(visible_ids),
                    visible_probe_ids=sorted(visible_probe_ids),
                    visible_portal_ids=sorted(visible_portal_ids),
                    candidate_count=len(identity_keys),
                    projection_complete=True,
                    geometry_source="current_frontier_snapshot",
                )
            graph_plan, _unused_graph_candidate = graph_prepare(
                None,
                visible_work_item_ids=visible_ids,
                visible_probe_ids=visible_probe_ids,
                visible_portal_ids=visible_portal_ids,
                reuse_existing_plan=reuse_graph_plan_lease,
                map_epoch=getattr(request.components, "epoch", None),
            )
            plan_visible = getattr(
                self, "_graph_plan_identity_is_visible", None
            )
            graph_plan_identity_visible = bool(
                callable(plan_visible)
                and plan_visible(
                    graph_plan,
                    visible_work_item_ids=visible_ids,
                    visible_probe_ids=visible_probe_ids,
                    visible_portal_ids=visible_portal_ids,
                )
            )
            durable_egress = bool(getattr(
                self, "_graph_plan_requires_durable_egress", lambda _plan: False
            )(graph_plan))
            if durable_egress:
                rehydration_event = "graph_route_rehydration_deferred"
                rehydration_complete = False
                rehydration_reason = "reverse_portal_uses_physical_egress_materializer"
            elif graph_plan_identity_visible:
                rehydration_event = "graph_route_rehydration_ready"
                rehydration_complete = True
                rehydration_reason = "current_snapshot_identity_matches_plan"
            elif not identity_keys:
                rehydration_event = "graph_route_rehydration_unavailable"
                rehydration_complete = False
                rehydration_reason = (
                    "no_executable_identity_in_current_frontier_snapshot"
                )
            else:
                rehydration_event = "graph_route_rehydration_pending"
                rehydration_complete = False
                rehydration_reason = (
                    "selected_graph_obligation_not_in_current_frontier_snapshot"
                )
            rehydration_signature = (
                snapshot_epoch,
                tuple(sorted(identity_keys)),
                None if graph_plan is None else graph_plan.signature(),
                rehydration_event,
            )
            if rehydration_signature != getattr(
                self, "last_graph_rehydration_signature", None
            ):
                self.last_graph_rehydration_signature = rehydration_signature
                self.publish_status(
                    rehydration_event,
                    map_epoch=snapshot_epoch,
                    visible_work_item_ids=sorted(visible_ids),
                    visible_probe_ids=sorted(visible_probe_ids),
                    visible_portal_ids=sorted(visible_portal_ids),
                    candidate_count=len(identity_keys),
                    rehydration_complete=rehydration_complete,
                    graph_plan_identity_visible=graph_plan_identity_visible,
                    graph_action=(
                        None if graph_plan is None else str(graph_plan.action)
                    ),
                    graph_obligation_kind=(
                        None
                        if graph_plan is None
                        else str(graph_plan.obligation_kind)
                    ),
                    graph_obligation_id=(
                        None
                        if graph_plan is None
                        else graph_plan.obligation_id
                    ),
                    reason=rehydration_reason,
                    geometry_source="current_frontier_snapshot",
                )

            if durable_egress:
                # Ordinary frontier absence says nothing about a known return
                # edge. The existing egress materializer owns current-map
                # reachability and bounded failure/release for this Portal.
                retain = getattr(self, "_retain_graph_route_plan_lease", None)
                if callable(retain):
                    retain(graph_plan, rehydration_reason)
                return None

            # Projection completion is only a statement about the snapshot
            # pass.  A ready durable plan whose identity is absent is already
            # a materialization miss, including the empty-candidate case; do
            # not defer the first miss to a later generic Hold path.
            if (
                graph_plan is not None
                and getattr(graph_plan, "status", None) == "ready"
                and not graph_plan_identity_visible
            ):
                record_miss = getattr(
                    self, "_record_graph_route_materialization_miss", None
                )
                if callable(record_miss) and record_miss(
                    graph_plan,
                    snapshot_epoch,
                    rehydration_reason,
                ):
                    return None

        # ``hold`` is a graph decision, not an empty score pool. Once the
        # durable planner reports a blocked plan, stop this snapshot before
        # generic frontier ranking can manufacture a candidate and collide
        # with the blocked transaction on every timer tick.
        if (
            graph_plan is not None
            and getattr(graph_plan, "status", None) == "blocked"
        ):
            clear_lease = getattr(self, "_clear_graph_route_plan_lease", None)
            if clear_lease is not None:
                clear_lease("blocked_plan")
            signature = graph_plan.signature()
            if signature != getattr(self, "last_graph_blocked_signature", None):
                self.last_graph_blocked_signature = signature
                self.publish_status(
                    "graph_route_blocked",
                    action=str(graph_plan.action),
                    reason=str(graph_plan.reason),
                    current_place_id=graph_plan.current_place_id,
                    obligation_kind=str(graph_plan.obligation_kind),
                    obligation_id=graph_plan.obligation_id,
                )
            # A blocked identity still consumes the obligation's bounded
            # retry budget.  Without this the decision returns None on every
            # wake and no other action can ever be selected (sealed runs
            # 20261031_160157 / 20261101_172224 stalled 180 s this way).
            record_miss = getattr(
                self, "_record_graph_route_materialization_miss", None
            )
            if callable(record_miss):
                record_miss(
                    graph_plan,
                    snapshot_epoch,
                    "graph_route_blocked:%s" % str(graph_plan.reason),
                )
            return None
        if graph_plan is not None:
            self.last_graph_blocked_signature = None

        # The durable graph planner may have selected one particular Portal
        # edge as the next topological action. Materialize that identity before
        # any snapshot-local score pool can substitute a different doorway.
        if getattr(self, "graph_route_portal_id", None) is not None:
            selected = self._select_context_portal_transition(
                request, context, portal_sources,
            )
            if selected is not None:
                self.graph_route_portal_id = None
                return selected
        if graph_plan_is_exclusive(graph_plan):
            # A local intent may be promoted by a newly certified, outward
            # Portal only through the explicit branch-first policy.  The
            # transaction adapter records this as a plan reconciliation; it is
            # not a hidden score-based substitution.
            if (
                graph_plan.action in ("observe_local_work", "retry_viewpoint")
                and getattr(self, "branch_first_enabled", False)
            ):
                selected = self._select_context_portal_transition(
                    request, context, portal_sources,
                )
                if selected is not None:
                    # Candidate collection may have discovered and certified
                    # the doorway only after the durable planner's first
                    # pass. Commit that explicit branch-first promotion so the
                    # graph transaction changes from local WorkItem intent to
                    # the physical Portal edge before activation publishes it.
                    commit = getattr(
                        self, "_commit_graph_route_candidate", None,
                    )
                    if commit is None or commit(
                        graph_plan,
                        selected,
                        source="branch_first_portal_promotion",
                    ):
                        return selected
                    return None
            selected = self._select_graph_plan_candidate(
                graph_obligation_candidates, graph_plan, request,
            )
            if selected is not None:
                self.graph_route_probe_id = None
                self.graph_route_portal_id = None
                self.last_graph_candidate_unavailable_signature = None
                self.last_graph_materialization_wait_signature = None
                return selected
            # A ready graph obligation is not equivalent to an arbitrary
            # frontier.  Keep it pending until the same durable boundary is
            # reprojected by a later map snapshot or the dedicated probe/egress
            # adapter can materialize it.
            retain_lease = getattr(self, "_retain_graph_route_plan_lease", None)
            if retain_lease is not None:
                retain_lease(graph_plan, "durable_identity_not_in_current_frontier_snapshot")
            record_miss = getattr(
                self, "_record_graph_route_materialization_miss", None
            )
            if callable(record_miss) and record_miss(
                graph_plan,
                getattr(request.components, "epoch", None),
                "durable_identity_not_in_current_frontier_snapshot",
            ):
                return None
            signature = graph_plan.signature()
            if signature != getattr(
                self, "last_graph_candidate_unavailable_signature", None
            ):
                self.last_graph_candidate_unavailable_signature = signature
                self.publish_status(
                    "graph_route_candidate_unavailable",
                    action=str(graph_plan.action),
                    obligation_kind=str(graph_plan.obligation_kind),
                    obligation_id=graph_plan.obligation_id,
                    portal_path=list(graph_plan.portal_path),
                    first_portal_id=graph_plan.first_portal_id,
                    reason="durable_identity_not_in_current_frontier_snapshot",
                )
            # A durable identity missing from this projection is a retryable
            # planning context event.  ``frontier_route_unavailable`` is a
            # controller ownership boundary and must only be emitted by the
            # exhausted graph invalidation path.
            return None
        if prefetch_mode and getattr(self, "frontier_action_policy", "legacy_scalar") == "event_pareto":
            # B1 prefetch: select the next legal same-Place local/adjacent
            # successor (excluding the currently active WorkItem and endpoint)
            # without letting revisit memory-tier filters hide valid WorkItems.
            active_wi = getattr(self, "active_work_item_id", None)
            active_xy = getattr(self, "active_goal_map", None)
            if active_xy is None and getattr(self, "active_frontier", None) is not None:
                active_xy = (float(self.active_frontier[2]), float(self.active_frontier[3]))
            pool_cands = list(frontier_decision_candidates)
            seen_ids = {getattr(c, "candidate_id", None) for c in pool_cands}
            for c in graph_obligation_candidates:
                cid = getattr(c, "candidate_id", None)
                if cid not in seen_ids:
                    pool_cands.append(c)
                    seen_ids.add(cid)
            def _not_active(c):
                if active_wi is not None and getattr(c, "work_item_id", None) == active_wi:
                    return False
                r = getattr(c, "route", None)
                if active_xy is not None and r is not None and len(r) >= 4:
                    if math.hypot(float(r[2]) - float(active_xy[0]), float(r[3]) - float(active_xy[1])) < 0.75:
                        return False
                return True
            same_place_cands = [
                c for c in pool_cands
                if getattr(c, "place_hops", 0) in (None, 0) and _not_active(c)
            ]
            if not same_place_cands:
                same_place_cands = [c for c in pool_cands if _not_active(c)]
            if same_place_cands:
                selected = self._select_frontier_decision_candidate(
                    same_place_cands,
                    (ACTION_ADJACENT, ACTION_LOCAL, ACTION_PROBE),
                    request,
                    durable_work_item=True,
                )
                if selected is not None:
                    return selected
        if getattr(self, "frontier_action_policy", "legacy_scalar") == "event_pareto":
            selected = self._select_frontier_decision_candidate(
                frontier_decision_candidates, ("viewpoint_retry",), request,
            )
        else:
            selected = self._select_score_pool_candidate(
                pools, ("viewpoint_retry",), request,
            )
        if selected is not None:
            return selected

        # A target bearing is a directional information request, not a score
        # bonus. Prefer a legal WorkItem on that half-plane before generic
        # local/adjacent frontier work; absent such evidence this pool is
        # empty and the normal policy below is unchanged.
        if getattr(self, "frontier_action_policy", "legacy_scalar") == "event_pareto":
            selected = self._select_frontier_decision_candidate(
                frontier_decision_candidates, ("target_direction",), request,
            )
        else:
            selected = self._select_score_pool_candidate(
                pools, ("target_direction",), request,
            )
        if selected is not None:
            return selected

        # Once a physical Place has yielded a real observation but no task
        # evidence, expand the topological belief through a certified Portal
        # before spending another local frontier action.  The semantic layer
        # is a finite-state policy; it never bypasses portal admission or
        # creates a Place before a verified crossing.
        semantic_policy = getattr(self, "semantic_place_action", None)
        local_work_pending = self.context_has_pending_local_work(context)
        semantic_action = None
        if semantic_policy is not None:
            try:
                semantic_action = semantic_policy(
                    context.source_place_id,
                    True,
                    local_work_pending,
                )
            except TypeError:
                # Narrow test fixtures and older external callers may expose
                # the two-argument policy facade.
                semantic_action = semantic_policy(
                    context.source_place_id,
                    True,
                )
        if (
            getattr(self, "task_semantic_value_enabled", False)
            and
            semantic_policy is not None
            and context.source_place_id is not None
            and context.source_place_observed
            and semantic_action == "expand_unobserved_portal"
        ):
            self.last_frontier_decision = None
            selected = self._select_context_portal_transition(
                request, context, portal_sources,
            )
            if selected is not None:
                self.publish_status(
                    "semantic_topology_expansion_selected",
                    place_id=int(context.source_place_id),
                    policy="expand_unobserved_portal",
                    route_kind="portal_transition",
                    goal=[round(float(selected[2]), 3), round(float(selected[3]), 3)],
                    portal_gate=(
                        None
                        if len(selected) <= 11 or selected[11] is None
                        else [
                            round(float(selected[11][0]), 3),
                            round(float(selected[11][1]), 3),
                        ]
                    ),
                )
                return selected

        policy_action_tiers = unique_action_tiers(
            context.action_tiers,
            include_probe=True,
        )
        if context.action_tiers[:1] == (ACTION_ADJACENT,):
            # Branch-first is an explicit graph policy. Once the current Place
            # has one observation, prefer an already certified outward edge
            # before spending another action on a local frontier descendant.
            # This changes action legality/order, not a numeric frontier score.
            if getattr(self, "branch_first_enabled", False):
                self.last_frontier_decision = None
                selected = self._select_context_portal_transition(
                    request, context, portal_sources,
                )
                if selected is not None:
                    return selected
            if getattr(self, "frontier_action_policy", "legacy_scalar") == "event_pareto":
                selected = self._select_frontier_decision_candidate(
                    frontier_decision_candidates,
                    (ACTION_ADJACENT, ACTION_LOCAL, ACTION_PROBE),
                    request,
                )
                if selected is not None:
                    return selected
            if getattr(self, "frontier_action_policy", "legacy_scalar") != "event_pareto":
                selected = self._select_score_pool_candidate(
                    pools, (ACTION_ADJACENT,), request,
                )
                if selected is not None:
                    return selected
            # Ordinary ObservationWorkItems own the current Place's local
            # coverage phase.  Finish an executable local item before spending
            # the whole cycle on doorway viewpoints; otherwise a growing set
            # of Portal probes starves room coverage and the Place can never
            # reach its exit phase.
            if local_work_pending:
                if getattr(self, "frontier_action_policy", "legacy_scalar") != "event_pareto":
                    selected = self._select_score_pool_candidate(
                        pools, (ACTION_LOCAL,), request,
                    )
                    if selected is not None:
                        return selected
                selected = self._select_portal_probe_candidate(
                    request, context, probe_candidates,
                )
                if selected is not None:
                    return selected
            self.last_frontier_decision = None
            selected = self._select_context_portal_transition(
                request, context, portal_sources,
            )
            if selected is not None:
                return selected
            selected = self._select_portal_probe_candidate(
                request, context, probe_candidates,
            )
            if selected is not None:
                return selected
            if getattr(self, "frontier_action_policy", "legacy_scalar") != "event_pareto":
                return self._select_score_pool_candidate(
                    pools, (ACTION_PROBE, ACTION_LOCAL), request,
                )
            return None

        if ACTION_PROBE in policy_action_tiers:
            if getattr(self, "frontier_action_policy", "legacy_scalar") == "event_pareto":
                selected = self._select_frontier_decision_candidate(
                    frontier_decision_candidates,
                    policy_action_tiers,
                    request,
                )
                if selected is not None:
                    return selected
            selected = self._select_portal_probe_candidate(
                request, context, probe_candidates,
            )
            if selected is not None:
                return selected
        if getattr(self, "frontier_action_policy", "legacy_scalar") == "event_pareto":
            selected = self._select_frontier_decision_candidate(
                frontier_decision_candidates,
                policy_action_tiers,
                request,
            )
        else:
            selected = self._select_score_pool_candidate(
                pools, policy_action_tiers, request,
            )
        if selected is not None:
            return selected
        self.last_frontier_decision = None
        return self._select_context_portal_transition(
            request, context, portal_sources,
        )

    def _select_graph_plan_candidate(self, candidates, plan, request):
        """Select only a candidate carrying the planner's durable identity."""
        # Once a WorkItem has accumulated execution/materialization negative
        # evidence, the graph lease must not be silently refined to a
        # different WorkItem merely because it belongs to the same Place and
        # action class.  Keep the original durable key while its miss budget
        # is being evaluated; an alternate viewpoint of that same WorkItem is
        # still admitted by the exact matcher.  The adapter clears this state
        # on canonical invalidation, after which normal same-place refinement
        # may resume for a newly selected plan.
        exact_work_item_lease = False
        active_room = getattr(self, "active_semantic_room", None)
        if (
            isinstance(active_room, dict)
            and str(getattr(plan, "obligation_kind", "") or "") == "work_item"
        ):
            try:
                exact_work_item_lease = (
                    int(getattr(plan, "current_place_id", -1))
                    == int(active_room.get("place_id", -2))
                )
            except (TypeError, ValueError):
                exact_work_item_lease = False
        materialization_miss_count = getattr(
            self, "graph_route_materialization_miss_count", 0
        )
        try:
            materialization_miss_count = int(materialization_miss_count or 0)
        except (TypeError, ValueError):
            materialization_miss_count = 0
        if (
            not exact_work_item_lease
            and plan is not None
            and str(getattr(plan, "obligation_kind", "") or "")
            == "work_item"
            and materialization_miss_count > 0
            and not bool(
                getattr(self, "graph_route_materialization_invalidated", False)
            )
        ):
            key_method = getattr(plan, "durable_obligation_key", None)
            tracked_key = getattr(
                self, "graph_route_materialization_obligation_key", None
            )
            if callable(key_method) and tracked_key is not None:
                try:
                    exact_work_item_lease = tuple(key_method()) == tuple(
                        tracked_key
                    )
                except (TypeError, ValueError):
                    exact_work_item_lease = False
        tsp_work_item_order = bool(
            plan is not None
            and str(getattr(plan, "obligation_kind", "") or "") == "work_item"
            and tuple(getattr(plan, "work_item_tour", ()) or ())
        )
        matcher = (
            candidate_matches_tsp_work_item
            if tsp_work_item_order
            else (
                candidate_matches_graph_plan
                if exact_work_item_lease
                else candidate_refines_graph_plan
            )
        )
        matching = [
            candidate
            for candidate in (candidates or ())
            if matcher(plan, candidate)
        ]
        if not matching:
            report = dict(
                planned_action=getattr(plan, "action", None),
                planned_work_item_id=getattr(plan, "obligation_id", None),
                planned_place_id=getattr(plan, "current_place_id", None),
                candidates=[dict(work_item_id=getattr(c, "work_item_id", None),
                    place_id=getattr(c, "place_id", None),
                    action=(c.route[17] if len(c.route)>17 else None),
                    probe_id=getattr(c, "portal_id", None)) for c in (candidates or ())])
            if report != getattr(self, "last_graph_candidate_identity_report", None):
                self.last_graph_candidate_identity_report = report
                publish = getattr(self, "publish_status", None)
                if callable(publish):
                    publish("graph_candidate_identity_unavailable", **report)
            return None
        if getattr(self, "frontier_action_policy", "legacy_scalar") == "event_pareto":
            selected_route = self._select_frontier_decision_candidate(
                matching, FRONTIER_ACTION_ORDER, request,
                durable_work_item=bool(tsp_work_item_order
                    and getattr(self, "current_physical_place_id", None) is not None
                    and getattr(plan, "current_place_id", None)
                    == getattr(self, "current_physical_place_id", None)),
            )
            if selected_route is None:
                return None
            self.last_graph_selected_candidate = next(
                (
                    candidate for candidate in matching
                    if getattr(candidate, "route", None) == selected_route
                ),
                None,
            )
            if getattr(plan, "action", None) == "reinspect_target":
                selected_route = with_graph_action(
                    selected_route,
                    plan.action,
                    getattr(plan, "reason", None),
                )
            return selected_route
        # The legacy-rank ablation keeps its scalar tie-break, but it still
        # obeys the graph identity contract.  Only exact-identity routes are
        # in this pool, so this is not a second policy over unrelated actions.
        selected = max(
            matching,
            key=lambda candidate: (
                float(candidate.route[7]) if len(candidate.route) > 7 else -float("inf"),
                tuple(
                    getattr(candidate, "tie_break_key", None)
                    or (getattr(candidate, "candidate_id", ()),)
                ),
            ),
        )
        self.last_graph_selected_candidate = selected
        route = selected.route
        self.last_frontier_region_tier = selected.region_tier
        self.last_selected_place_hops = route[9] if len(route) > 9 else None
        self.last_selected_viewpoint_retry = bool(
            len(route) > 16 and route[16]
        )
        # The route tuple is the compatibility boundary consumed by
        # activation.  A target reinspection may reuse a normal local
        # WorkItem viewpoint, but its durable graph action must remain visible
        # after selection; otherwise the route is logged and lifecycle-owned as
        # ordinary local work even though the target lease owns it.
        if getattr(plan, "action", None) == "reinspect_target":
            route = with_graph_action(
                route,
                plan.action,
                getattr(plan, "reason", None),
            )
        return route

    def _select_frontier_decision_candidate(
        self, candidates, allowed_categories, request, durable_work_item=False,
    ):
        """Select one legal local action without reading the scalar score."""
        if not candidates:
            return None
        decision = select_frontier_action(
            candidates,
            allowed_categories=tuple(allowed_categories or FRONTIER_ACTION_ORDER),
            # Memory tiers rank raw frontiers, not an exact unresolved TSP
            # obligation in the current Place. Parent WI must remain executable
            # after its region becomes a revisit. All hard candidate ownership,
            # coverage and route checks still run in select_frontier_action.
            allowed_region_tiers=(None if durable_work_item else request.allowed_region_tiers),
            decision_epoch=(
                getattr(request.components, "epoch", None),
                getattr(self, "current_physical_place_id", None),
                getattr(self, "last_work_item_created", None),
                getattr(self, "last_portal_hypothesis_id", None),
            ),
        )
        self.last_frontier_decision = {
            "policy": "event_pareto",
            "category": decision.category,
            "candidate_count": len(decision.feasible) + len(decision.rejected),
            "feasible_count": len(decision.feasible),
            "pareto_front_count": len(decision.pareto_front),
            "selected_candidate_id": (
                None if decision.selected is None else decision.selected.candidate_id
            ),
            "decision_epoch": decision.decision_epoch,
        }
        if decision.selected is None:
            report = dict(rejected=[dict(
                work_item_id=getattr(item.candidate, "work_item_id", None),
                place_id=getattr(item.candidate, "place_id", None),
                action_category=getattr(item.candidate, "action_category", None),
                region_tier=getattr(item.candidate, "region_tier", None),
                reasons=list(item.reasons)) for item in decision.rejected])
            if report != getattr(self, "last_frontier_policy_rejection_report", None):
                self.last_frontier_policy_rejection_report = report
                publish = getattr(self, "publish_status", None)
                if callable(publish):
                    publish("frontier_policy_candidates_rejected", **report)
            return None
        selected = decision.selected.route
        self.last_frontier_region_tier = decision.selected.region_tier
        self.last_selected_place_hops = selected[9] if len(selected) > 9 else None
        self.last_selected_viewpoint_retry = bool(
            len(selected) > 16 and selected[16]
        )
        publish = getattr(self, "publish_status", None)
        if publish is not None:
            publish(
                "frontier_action_selected",
                policy="event_pareto",
                category=decision.category,
                candidate_count=self.last_frontier_decision["candidate_count"],
                feasible_count=self.last_frontier_decision["feasible_count"],
                pareto_front_count=self.last_frontier_decision["pareto_front_count"],
                candidate_id=decision.selected.candidate_id,
                decision_epoch=decision.decision_epoch,
            )
        return selected

    def _select_portal_probe_candidate(
        self, request, context, probe_candidates,
    ):
        """Choose one full-method probe before legacy score-pool fallback."""
        if not probe_candidates or not getattr(
            self, "task_semantic_value_enabled", False
        ):
            return None
        ledger = getattr(self, "portal_probe_ledger", None)
        rejected = getattr(self, "frontier_is_rejected", None)
        selected, result = select_probe_route(
            probe_candidates,
            request,
            context,
            ledger=ledger,
            allowed_region_tiers=request.allowed_region_tiers,
            route_rejected=(
                None
                if rejected is None
                else lambda x, y: rejected(x, y, request.now)
            ),
        )
        report = selection_report(result)
        self.last_portal_probe_value_selection = report
        if selected is None:
            return None
        probe = selected[15]
        publish_status = getattr(self, "publish_status", None)
        if publish_status is not None:
            publish_status(
                "portal_probe_value_selected",
                action_category=report["action_category"],
                candidate_count=report["candidate_count"],
                feasible_count=report["feasible_count"],
                pareto_front_count=report["pareto_front_count"],
                probe_id=getattr(probe, "probe_id", None),
                goal=[round(float(selected[2]), 3), round(float(selected[3]), 3)],
            )
        self.last_frontier_region_tier = next(
            (
                pool_name
                for route, pool_name, _category in probe_candidates
                if route is selected
            ),
            "revisit",
        )
        self.last_selected_place_hops = selected[9]
        self.last_selected_viewpoint_retry = bool(
            len(selected) > 16 and selected[16]
        )
        return selected
