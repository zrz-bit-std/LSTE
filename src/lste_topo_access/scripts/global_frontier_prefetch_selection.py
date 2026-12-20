"""Select and record one cacheable successor frontier."""

import math
import os
import time

import rospy

from global_frontier_models import SelectedFrontier
from global_frontier_topology import copy_component_evidence


class GlobalFrontierPrefetchSelectionMixin:
    def prefetch_next_frontier(
        self, message, steps, frontier, unknown, occupied, now, active_xy,
        robot_map, validation=None, heading_reference=None, route_seed=None,
        preferred_steps=None, preferred_mask=None, route_anchor_xy=None,
        transition_basis="robot_bfs_tangent", score_path_from_steps=False,
        max_heading_delta=None, allow_heading_fallback=True,
        transition_preference="unclassified", components=None,
    ):
        """Select a same-place successor and cache it for terminal promotion."""
        if self.prefetched_frontier is not None or self.active_frontier is None:
            return
        route_anchor_xy = active_xy if route_anchor_xy is None else route_anchor_xy
        b1_on = getattr(self, "newgen_b1", os.getenv("LSTE_NEWGEN_B1", "1") == "1")
        _t_sel = time.monotonic()
        candidate = self.choose_valid_frontier(
            message,
            steps,
            frontier,
            unknown,
            occupied,
            now,
            robot_map,
            excluded=[active_xy],
            validation=validation,
            heading_reference=heading_reference,
            max_heading_delta=(
                self.heading_hard_limit
                if max_heading_delta is None else max_heading_delta
            ),
            route_seed=route_seed,
            route_anchor_xy=route_anchor_xy,
            score_path_from_steps=score_path_from_steps,
            allow_heading_fallback=allow_heading_fallback,
            preferred_steps=preferred_steps,
            preferred_mask=preferred_mask,
            components=components,
            graph_route_planning=False,
            prefetch_mode=bool(b1_on),
        )
        self._last_b1_prefetch_plan_ms = round((time.monotonic() - _t_sel) * 1000.0, 2)
        if candidate is None:
            return False
        selected = SelectedFrontier.from_candidate(candidate)
        if selected.place_hops is not None and int(selected.place_hops) >= 1:
            # A prefetch precedes the endpoint's final scan. Cross-place work
            # may be precomputed for Navfn warmth, but actual crossing must
            # wait until that scan and portal authentication complete.
            if b1_on:
                self.precomputed_cross_place_frontier = {
                    "goal": (float(selected.x), float(selected.y)),
                    "place_hops": int(selected.place_hops),
                    "route_kind": selected.route_kind,
                    "map_epoch": getattr(self, "last_map_epoch", None),
                    "source_route_id": int(getattr(self, "active_route_id", 0) or 0),
                    "created_ros": float(now),
                    "expires_ros": float(now) + 8.0,
                    "plan_ms": self._last_b1_prefetch_plan_ms,
                }
                self.publish_status(
                    "newgen_b1_cross_place_precomputed",
                    route_id=int(getattr(self, "active_route_id", 0) or 0),
                    b_map_epoch=getattr(self, "last_map_epoch", None),
                    b_pending_goal=[round(float(selected.x), 3), round(float(selected.y), 3)],
                    b_place_hops=int(selected.place_hops),
                    b_plan_ms=self._last_b1_prefetch_plan_ms,
                )
            self.publish_status(
                "frontier_prefetch_deferred",
                reason="cross_place_action_requires_terminal",
                active_goal=[round(float(active_xy[0]), 3), round(float(active_xy[1]), 3)],
                pending_goal=[round(float(selected.x), 3), round(float(selected.y), 3)],
                pending_place_hops=int(selected.place_hops),
                pending_route_kind=selected.route_kind,
            )
            return False
        return self._cache_prefetched_frontier(
            message,
            steps,
            route_seed,
            route_anchor_xy,
            heading_reference,
            transition_basis,
            transition_preference,
            active_xy,
            selected,
            now=now,
        )

    def _cache_prefetched_frontier(
        self,
        message,
        steps,
        route_seed,
        route_anchor_xy,
        heading_reference,
        transition_basis,
        transition_preference,
        active_xy,
        selected,
        now=None,
    ):
        """Persist one selected candidate and publish its explicit contract."""
        if getattr(self, "place_memory_enabled", True):
            pending_region_tier, pending_region = self.region_memory.candidate_tier(
                selected.x,
                selected.y,
                selected.information,
                component=selected.component,
            )
        else:
            pending_region_tier, pending_region = "geometry", None
        pending_entry_heading = None
        if route_seed is not None:
            pending_entry_heading, _ = self.route_headings(
                message,
                steps,
                route_seed,
                (selected.row, selected.col),
                route_anchor_xy,
            )
        transition_distance = (
            None
            if steps is None or steps[selected.row, selected.col] < 0
            else float(steps[selected.row, selected.col])
            * float(message.info.resolution)
        )
        b1_on = getattr(self, "newgen_b1", os.getenv("LSTE_NEWGEN_B1", "1") == "1")
        b1_dispatch = getattr(self, "newgen_b1_dispatch", os.getenv("LSTE_NEWGEN_B1_DISPATCH", "1") == "1")
        if now is not None:
            now_s = float(now)
        else:
            try:
                now_s = float(rospy.Time.now().to_sec()) if hasattr(rospy, "Time") else 0.0
            except Exception:
                now_s = 0.0
        plan_ms = float(getattr(self, "_last_b1_prefetch_plan_ms", 0.0) or 0.0)
        if b1_on and plan_ms > 0.0:
            durs = list(getattr(self, "_b1_plan_durations", ()) or ())
            durs.append(plan_ms / 1000.0)
            self._b1_plan_durations = durs[-20:]
        if b1_on and not b1_dispatch:
            ev_graph = getattr(self, "event_graph", None)
            self._b1_last_shadow_key = (
                int(getattr(self, "active_route_id", 0) or 0),
                getattr(ev_graph, "structural_revision", None),
            )
            self.publish_status(
                "newgen_b1_prefetch_shadow",
                route_id=int(getattr(self, "active_route_id", 0) or 0),
                b_map_epoch=getattr(self, "last_map_epoch", None),
                b_place_id=getattr(self, "current_physical_place_id", None),
                b_pending_goal=[round(float(selected.x), 3), round(float(selected.y), 3)],
                b_path_distance=round(float(selected.path_distance), 3),
                b_plan_ms=plan_ms,
                b_created_ros=round(now_s, 3),
                b_expires_ros=round(now_s + 8.0, 3),
            )
            return False
        self.prefetched_map_epoch = getattr(self, "last_map_epoch", None)
        self.prefetched_place_id = getattr(self, "current_physical_place_id", None)
        self.prefetched_source_route_id = int(getattr(self, "active_route_id", 0) or 0)
        self.prefetched_created_ros = now_s
        self.prefetched_navfn_validated_ros = now_s
        self.prefetched_expires_ros = now_s + 8.0
        ev_graph = getattr(self, "event_graph", None)
        self.prefetched_structural_revision = getattr(ev_graph, "structural_revision", None)
        self.prefetched_branch_id = getattr(selected, "branch_id", None)
        self.prefetched_frontier = (
            selected.row, selected.col, selected.x, selected.y
        )
        self.prefetched_goal_map = (float(selected.x), float(selected.y))
        self.prefetched_frontier_information = float(selected.information)
        self.prefetched_frontier_component = copy_component_evidence(
            selected.component
        )
        self.prefetched_work_item_id = selected.work_item_id
        self.prefetched_work_item_match = selected.work_item_match
        self.prefetched_work_item_support_cells = int(
            selected.work_item_support_cells or 0
        )
        self.publish_status(
            "frontier_prefetched",
            active_goal=[round(float(active_xy[0]), 3), round(float(active_xy[1]), 3)],
            pending_goal=[round(float(selected.x), 3), round(float(selected.y), 3)],
            pending_route_id=int(self.active_route_id + 1),
            pending_entry_yaw=(
                None
                if pending_entry_heading is None
                else round(float(pending_entry_heading), 4)
            ),
            pending_entry_yaw_basis=(
                transition_basis if pending_entry_heading is not None else None
            ),
            transition_path_distance=(
                None if transition_distance is None
                else round(float(transition_distance), 3)
            ),
            transition_preference=transition_preference,
            pending_region_id=(
                None if pending_region is None else int(pending_region["id"])
            ),
            pending_region_tier=pending_region_tier,
            pending_component_cells=(
                None
                if selected.component is None
                else int(selected.component["cells"])
            ),
            pending_place_hops=selected.place_hops,
            pending_route_kind=selected.route_kind,
            pending_work_item_id=selected.work_item_id,
            pending_work_item_match=selected.work_item_match,
            pending_work_item_support_cells=int(selected.work_item_support_cells or 0),
            place_graph_hop_limit=int(self.place_graph_hop_limit),
        )
        if b1_on:
            self.publish_status(
                "newgen_b1_prefetch",
                route_id=int(getattr(self, "active_route_id", 0) or 0),
                b_map_epoch=getattr(self, "prefetched_map_epoch", None),
                b_place_id=getattr(self, "prefetched_place_id", None),
                b_horizon_m=round(float(self._b1_prefetch_horizon()), 2) if callable(getattr(self, "_b1_prefetch_horizon", None)) else None,
                b_pending_goal=[round(float(selected.x), 3), round(float(selected.y), 3)],
                b_plan_ms=plan_ms,
                b_created_ros=round(now_s, 3),
                b_expires_ros=round(now_s + 8.0, 3),
            )
        heading_delta = self._candidate_route_heading_delta(
            message,
            steps,
            route_seed,
            selected.row,
            selected.col,
            route_anchor_xy,
            heading_reference,
        )
        rospy.loginfo(
            "Global frontier prefetched next branch active=(%.2f,%.2f) "
            "pending=(%.2f,%.2f) robot_path=%.2fm transition_path=%.2fm "
            "information=%.0f structure=%.0f score=%.2f transition_delta=%.1fdeg",
            active_xy[0],
            active_xy[1],
            selected.x,
            selected.y,
            selected.path_distance,
            float("nan") if transition_distance is None else transition_distance,
            selected.information,
            selected.structure,
            selected.score,
            float("nan") if heading_delta is None else math.degrees(heading_delta),
        )
        return True
