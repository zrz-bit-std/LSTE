#!/usr/bin/env python3
"""One-recovery execution contract for an online structural portal edge."""

import math
import numpy as np

from global_frontier_models import PortalTransitionRetry


class GlobalFrontierPortalRecoveryMixin:
    """Retry a failed doorway only after egress through reached free space."""

    def _settle_exhausted_portal_entry_wi(self, reason="portal_crossing_retry_exhausted"):
        """Cooldown or settle the active portal_entry WI after retry exhaustion."""
        items = getattr(self, "place_work_items", None)
        if items is None:
            return False
        portal_id = getattr(self, "graph_route_portal_id", None)
        if portal_id is None:
            tx = getattr(self, "portal_transaction", None)
            portal_id = None if tx is None else getattr(tx, "portal_id", None)
        if portal_id is None:
            portal_id = getattr(self, "active_portal_id", None)
        try:
            portal_id = None if portal_id is None else int(portal_id)
        except (TypeError, ValueError):
            portal_id = None
        if portal_id is None or portal_id <= 0:
            return False
        now_fn = getattr(self, "current_ros_time", None)
        try:
            now = float(now_fn()) if callable(now_fn) else 0.0
        except Exception:
            now = 0.0
        retry_cooldown = float(getattr(self, "portal_crossing_retry_cooldown", 90.0) or 90.0)
        cd = getattr(items, "cooldown_portal_entry", None)
        if callable(cd):
            cd(portal_id, now, retry_cooldown, reason=str(reason))
            return True
        ab = getattr(items, "abandon_portal_entry", None)
        if callable(ab):
            ab(portal_id, now, str(reason))
            return True
        return False

    def prepare_portal_transition_retry(self, reason, crossing=None):
        """Reserve the current portal edge for one post-egress retry.

        A second failure of the retried edge is final for this traversal.  The
        selector may then inspect another graph edge, but it must not cycle
        through arbitrary goals while still trapped at the same doorway.
        """
        if (
            self.active_route_kind != "portal_transition"
            or self.active_frontier is None
            or getattr(self, "active_portal_crossing_observed", False)
            or getattr(self, "active_portal_crossing_rejected", False)
            or self.active_portal_retry
            or self.pending_portal_retry is not None
        ):
            return None
        gx = float(self.active_frontier[2])
        gy = float(self.active_frontier[3])
        gate_xy = getattr(self, "active_portal_gate_xy", None)
        if str(reason) == "physical_destination_side_not_reached" and gate_xy is not None:
            try:
                dx = gx - float(gate_xy[0])
                dy = gy - float(gate_xy[1])
                norm = math.hypot(dx, dy)
                if norm > 1e-6:
                    teb_tol = max(0.25, float(getattr(self, "teb_xy_goal_tolerance", 0.50) or 0.50))
                    deficit = 0.0
                    if (
                        crossing is not None
                        and getattr(crossing, "required_destination_depth", None) is not None
                        and getattr(crossing, "terminal_signed_distance", None) is not None
                    ):
                        deficit = max(
                            0.0,
                            float(crossing.required_destination_depth)
                            - float(crossing.terminal_signed_distance),
                        )
                    push = max(deficit + teb_tol + 0.20, teb_tol + 0.20)
                    gx += (dx / norm) * push
                    gy += (dy / norm) * push
            except (TypeError, ValueError):
                pass
        retry = PortalTransitionRetry(
            failed_route_id=int(self.active_route_id),
            source_region_id=self.place_departure.region_id,
            goal_xy=(gx, gy),
            failure_reason=str(reason),
            portal_gate_xy=gate_xy,
        )
        self.pending_portal_retry = retry
        self.publish_status(
            "portal_transition_recovery_prepared",
            failed_route_id=retry.failed_route_id,
            source_region_id=retry.source_region_id,
            portal_goal=[
                round(retry.goal_xy[0], 3),
                round(retry.goal_xy[1], 3),
            ],
            portal_gate=(
                None if retry.portal_gate_xy is None else [
                    round(float(retry.portal_gate_xy[0]), 3),
                    round(float(retry.portal_gate_xy[1]), 3),
                ]
            ),
            reason=retry.failure_reason,
        )
        return retry

    def discard_pending_portal_retry(self, reason):
        """Close a failed portal-recovery transaction without another retry."""
        retry = self.pending_portal_retry
        if retry is None:
            return None
        self.pending_portal_retry = None
        self._settle_exhausted_portal_entry_wi("portal_retry_abandoned:%s" % str(reason))
        transaction = getattr(self, "portal_transaction", None)
        if transaction is not None and transaction.active:
            transition = transaction.abort(
                "portal_retry_abandoned:%s" % str(reason)
            )
            if transition is not None:
                self.publish_status(
                    "portal_transaction_aborted",
                    transaction_id=int(transition.transaction_id),
                    route_id=int(transition.route_id),
                    state=transition.state,
                    reason=transition.last_reason,
                )
                transaction.finish("portal_transaction_aborted")
                downgrade = getattr(
                    self, "downgrade_departure_gate_requirement", None)
                if callable(downgrade):
                    downgrade("portal_transaction_aborted")
        self.publish_status(
            "portal_transition_recovery_abandoned",
            failed_route_id=int(retry.failed_route_id),
            source_region_id=retry.source_region_id,
            portal_goal=[
                round(retry.goal_xy[0], 3),
                round(retry.goal_xy[1], 3),
            ],
            portal_gate=(
                None if retry.portal_gate_xy is None else [
                    round(float(retry.portal_gate_xy[0]), 3),
                    round(float(retry.portal_gate_xy[1]), 3),
                ]
            ),
            reason=str(reason),
        )
        return retry

    def select_pending_portal_retry(self, snapshot):
        """Revalidate the reserved edge before sending its one retry action."""
        retry = self.pending_portal_retry
        if retry is None:
            return None, None, False
        route_graph = snapshot.route_graph
        x, y = retry.goal_xy
        teb_tol = max(0.25, float(getattr(self, "teb_xy_goal_tolerance", 0.50) or 0.50))
        robot_xy = getattr(snapshot, "robot_map", None)
        need_deepen_fallback = False
        if (
            retry.failure_reason == "physical_destination_side_not_reached"
            and robot_xy is not None
            and math.hypot(float(x) - float(robot_xy[0]), float(y) - float(robot_xy[1])) <= teb_tol + 0.15
        ):
            need_deepen_fallback = True
        reassociated = self.nearest_reachable_cell(
            snapshot.message, route_graph.route_steps, x, y,
        )
        costmap_distance = self.candidate_costmap_distance(
            route_graph.validation, x, y,
        )
        if (
            retry.failure_reason == "physical_destination_side_not_reached"
            and (
                need_deepen_fallback
                or reassociated is None
                or (route_graph.validation is not None and costmap_distance is None)
            )
            and retry.portal_gate_xy is not None
            and robot_xy is not None
        ):
            gx0, gy0 = float(retry.portal_gate_xy[0]), float(retry.portal_gate_xy[1])
            dx, dy = float(x) - gx0, float(y) - gy0
            norm = math.hypot(dx, dy)
            if norm > 1e-6:
                ux, uy = dx / norm, dy / norm
                cur_depth = (float(robot_xy[0]) - gx0) * ux + (float(robot_xy[1]) - gy0) * uy
                best_cand = None
                for r, c in np.argwhere(route_graph.route_steps >= 0):
                    cx, cy = self.cell_xy(snapshot.message, int(r), int(c))
                    if math.hypot(cx - float(robot_xy[0]), cy - float(robot_xy[1])) <= teb_tol + 0.15:
                        continue
                    depth = (cx - gx0) * ux + (cy - gy0) * uy
                    lateral = abs((cx - gx0) * (-uy) + (cy - gy0) * ux)
                    if depth <= cur_depth + max(0.25, teb_tol) or lateral > 1.0:
                        continue
                    cd = self.candidate_costmap_distance(route_graph.validation, cx, cy)
                    if route_graph.validation is not None and cd is None:
                        continue
                    key = (round(depth, 3), -round(lateral, 3))
                    if best_cand is None or key > best_cand[0]:
                        best_cand = (key, (int(r), int(c)), cx, cy, cd)
                if best_cand is not None:
                    _, reassociated, x, y, costmap_distance = best_cand
                    need_deepen_fallback = False
        if (
            retry.failure_reason == "physical_destination_side_not_reached"
            and robot_xy is not None
            and math.hypot(float(x) - float(robot_xy[0]), float(y) - float(robot_xy[1])) <= teb_tol + 0.15
        ):
            self.discard_pending_portal_retry("retry_goal_within_teb_tolerance")
            return None, None, False
        reachable = self.navfn_goal_reachable(
            snapshot.robot_map,
            (x, y),
            snapshot.message.header.frame_id or "map",
        )
        if reachable is None:
            return None, None, True
        if reassociated is None or reachable is False or (
            route_graph.validation is not None and costmap_distance is None
        ):
            self.discard_pending_portal_retry("post_egress_edge_not_reachable")
            return None, None, False
        row, col = reassociated
        path_distance = (
            float(costmap_distance)
            if costmap_distance is not None
            else float(route_graph.route_steps[row, col])
            * float(snapshot.message.info.resolution)
        )
        component = self.component_at_map_position(
            snapshot.message,
            snapshot.map_context.components,
            snapshot.map_context.known_free,
            x,
            y,
        )
        candidate = (
            row, col, float(x), float(y), path_distance, 0.0, 0.0, 0.0,
            component, 1, "portal_transition", retry.portal_gate_xy,
        )
        if getattr(self, "graph_route_planner_enabled", False):
            commit = getattr(self, "_commit_portal_recovery_retry", None)
            candidate = None if not callable(commit) else commit(snapshot, candidate)
            if candidate is None:
                self.discard_pending_portal_retry("portal_retry_graph_identity_unavailable")
                return None, None, False
        self.pending_portal_retry = None
        self.publish_status(
            "portal_transition_recovery_selected",
            failed_route_id=int(retry.failed_route_id),
            source_region_id=retry.source_region_id,
            portal_goal=[round(x, 3), round(y, 3)],
            portal_gate=(
                None if retry.portal_gate_xy is None else [
                    round(float(retry.portal_gate_xy[0]), 3),
                    round(float(retry.portal_gate_xy[1]), 3),
                ]
            ),
            path_distance=round(path_distance, 3),
        )
        return candidate, "portal_recovery_retry", False
