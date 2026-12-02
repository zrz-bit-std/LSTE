"""Rehydrate Place-owned observation WorkItems after a SLAM map change.

The frontier grid is a short-lived projection.  A durable WorkItem keeps its
physical boundary anchor and unknown-side normal, which is enough to compile a
new safe observation viewpoint when the original frontier arc disappears.
"""

import math

import numpy as np

from global_frontier_models import FrontierCandidateRoute


class GlobalFrontierCandidateWorkItemMixin:
    """Build current-map candidates for unresolved local WorkItems."""

    @staticmethod
    def _finite_xy(value):
        if value is None:
            return None
        try:
            point = float(value[0]), float(value[1])
        except (IndexError, TypeError, ValueError):
            return None
        return point if all(math.isfinite(item) for item in point) else None

    @staticmethod
    def _finite_normal(value):
        point = GlobalFrontierCandidateWorkItemMixin._finite_xy(value)
        if point is None:
            return None
        length = math.hypot(point[0], point[1])
        if not math.isfinite(length) or length <= 1e-9:
            return None
        return point[0] / length, point[1] / length

    @staticmethod
    def _viewpoint_ladder(anchor, normal, depth):
        """Return one normal and two lateral views of the same boundary."""
        tangent = -normal[1], normal[0]
        source = (
            anchor[0] - depth * normal[0],
            anchor[1] - depth * normal[1],
        )
        return (
            ("normal", source),
            (
                "lateral_left",
                (source[0] + depth * tangent[0], source[1] + depth * tangent[1]),
            ),
            (
                "lateral_right",
                (source[0] - depth * tangent[0], source[1] - depth * tangent[1]),
            ),
            (
                "lateral_left_far",
                (source[0] + 2.0 * depth * tangent[0],
                 source[1] + 2.0 * depth * tangent[1]),
            ),
            (
                "lateral_right_far",
                (source[0] - 2.0 * depth * tangent[0],
                 source[1] - 2.0 * depth * tangent[1]),
            ),
            (
                "normal_far",
                (anchor[0] - 1.7 * depth * normal[0],
                 anchor[1] - 1.7 * depth * normal[1]),
            ),
        )

    def _work_item_map_anchor(self, request, item):
        """Project a durable physical anchor into the current map frame."""
        physical_anchor = self._finite_xy(item.get("anchor_xy"))
        map_anchor = self._finite_xy((item.get("x"), item.get("y")))
        anchor = physical_anchor or map_anchor
        if anchor is None:
            return None
        header = getattr(request.message, "header", None)
        map_frame = getattr(header, "frame_id", "map") or "map"
        projector_factory = getattr(self, "planar_xy_projector", None)
        if projector_factory is not None:
            projector = projector_factory(map_frame, "odom")
            if projector is not None:
                projected = self._finite_xy(projector(anchor[0], anchor[1]))
                if projected is not None:
                    return projected
            # A durable ``anchor_xy`` is physical-frame data. Do not silently
            # reinterpret it as map coordinates when the inverse TF is missing.
            return map_anchor
        # Geometry-only fixtures may intentionally use one frame for both map
        # and physical coordinates. Production callers keep the physical frame
        # contract by providing the inverse TF projector above.
        return anchor if request.map_to_physical_xy is None else None

    def _work_item_map_normal(self, request, item):
        """Rotate a durable odom-frame boundary normal into the map frame."""
        normal = self._finite_normal(item.get("normal_xy"))
        anchor = self._finite_xy(item.get("anchor_xy"))
        if normal is None or anchor is None:
            return normal
        header = getattr(request.message, "header", None)
        map_frame = getattr(header, "frame_id", "map") or "map"
        projector_factory = getattr(self, "planar_xy_projector", None)
        if projector_factory is None:
            # Geometry-only fixtures may deliberately share both frames.
            return normal if request.map_to_physical_xy is None else None
        projector = projector_factory(map_frame, "odom")
        if projector is None:
            # The anchor may have a map-local fallback, but its physical normal
            # cannot be used safely without the matching frame rotation.
            return None
        base = self._finite_xy(projector(anchor[0], anchor[1]))
        tip = self._finite_xy(projector(
            anchor[0] + normal[0], anchor[1] + normal[1],
        ))
        if base is None or tip is None:
            return None
        return self._finite_normal((tip[0] - base[0], tip[1] - base[1]))

    def pending_local_work_item_candidates(
        self, request, context, frontier, approach_cells,
    ):
        """Return one safe current-map viewpoint for each unresolved item.

        Doorway-owned WorkItems are excluded because their PortalProbe ledger
        is the sole owner of source/destination evidence.  A candidate is still
        validated by the current BFS and costmap; durable geometry only supplies
        the identity and the desired side of the observation.
        """
        ledger = getattr(self, "place_work_items", None)
        place_id = getattr(context, "source_place_id", None)
        del frontier, approach_cells
        if ledger is None or place_id is None:
            return []
        snapshot = getattr(ledger, "snapshot", None)
        records = () if snapshot is None else snapshot()
        work_item_filter = getattr(self, "graph_route_work_item_filter", None)
        selected_work_item_id = getattr(self, "graph_route_work_item_id", None)
        if work_item_filter == "none":
            return []
        if work_item_filter == "selected":
            try:
                selected_work_item_id = int(selected_work_item_id)
            except (TypeError, ValueError):
                return []
            if selected_work_item_id <= 0:
                return []
        probe_ledger = getattr(self, "portal_probe_ledger", None)
        probe_for_work = (
            None if probe_ledger is None
            else getattr(probe_ledger, "probe_for_work_item", None)
        )
        active_room = getattr(self, "active_semantic_room", None)
        room_work_item_only = False
        if isinstance(active_room, dict):
            try:
                room_work_item_only = (
                    int(active_room.get("place_id", -1)) == int(place_id)
                    and int(active_room.get("source_place_id", -2))
                    != int(place_id)
                )
            except (TypeError, ValueError):
                room_work_item_only = False
        message = request.message
        steps = request.steps
        mask = getattr(self, "current_place_scope_mask", None)
        if (mask is not None and getattr(self, "current_place_scope_id", None) == place_id
                and steps is not None and getattr(steps, "shape", None) == mask.shape):
            steps = np.where(mask, steps, -1)
        if steps is None or not hasattr(steps, "shape"):
            return []
        reassociate = getattr(self, "nearest_reachable_cell", None)
        if not callable(reassociate):
            return []
        resolution = max(1e-6, float(message.info.resolution))
        map_epoch = getattr(
            getattr(request, "components", None), "epoch", None
        )
        depth = max(
            float(getattr(self, "frontier_approach_distance", resolution)),
            float(getattr(self, "completed_radius", resolution)) * 0.5,
        )
        report = {
            "place_id": int(place_id),
            "map_epoch": getattr(
                getattr(request, "components", None), "epoch", None,
            ),
            "candidate_count": 0,
            "rejection_reasons": {},
            "items_seen": 0,
            "item_audit": [],
        }
        candidates = []

        def reject(reason):
            report["rejection_reasons"][reason] = (
                report["rejection_reasons"].get(reason, 0) + 1
            )

        for item in records:
            if getattr(self, "planning_should_preempt", lambda: False)():
                return []
            try:
                item_id = int(item.get("id"))
                item_place = int(item.get("place_id"))
            except (TypeError, ValueError):
                continue
            if item_place != int(place_id):
                continue
            if (
                work_item_filter == "selected"
                and item_id != selected_work_item_id
            ):
                continue
            if str(item.get("state", "")).strip().lower() != "unresolved":
                continue
            report["items_seen"] += 1
            audit = {"work_item_id": item_id}
            item_kind = str(item.get("kind", "")).strip().lower()
            if item_kind == "portal_entry":
                # The doorway-entry obligation is executed by the Portal
                # transition and settled when that crossing commits.  A local
                # observation route here only reaches a gate-side viewpoint
                # that is already covered: the attempt terminates immediately,
                # the item stays unresolved, and it blocks the crossing again
                # on the next cycle.
                audit["reason"] = "portal_entry_owned_by_portal_transition"
                report["item_audit"].append(audit)
                reject("portal_entry_owned_by_portal_transition")
                continue
            if item_kind == "portal_exit":
                # The reverse obligation is executed by the durable Portal
                # egress, not by a local observation viewpoint.
                audit["reason"] = "portal_exit_owned_by_portal_egress"
                report["item_audit"].append(audit)
                reject("portal_exit_owned_by_portal_egress")
                continue
            if item.get("active_attempt_id") is not None:
                audit["reason"] = "attempt_active"
                report["item_audit"].append(audit)
                reject("attempt_active")
                continue
            if (
                callable(probe_for_work)
                and probe_for_work(item_id) is not None
                and not room_work_item_only
                and not getattr(self, "gp_portal_assistance_enabled", False)
            ):
                # During ordinary graph exploration, PortalProbe owns source
                # doorway evidence. During a semantic-room visit, the room's
                # WorkItems are the only executable goals; keep a probe-bound
                # boundary WorkItem in the local queue so it cannot pin egress.
                audit["reason"] = "owned_by_portal_probe"
                report["item_audit"].append(audit)
                reject("owned_by_portal_probe")
                continue
            anchor = self._work_item_map_anchor(request, item)
            normal = self._work_item_map_normal(request, item)
            normal_source = "durable_unknown_side"
            if anchor is None:
                audit["reason"] = "physical_anchor_projection_unavailable"
                report["item_audit"].append(audit)
                reject("physical_anchor_projection_unavailable")
                continue
            if normal is None:
                # A one-cell or symmetric frontier arc can have a valid
                # physical anchor but no unique unknown-side normal.  That is
                # insufficient for a durable *identity* update, but it is
                # still enough for this snapshot to choose the known-side
                # approach from the robot toward the anchor.  Keep this
                # fallback map-local; never persist it as the item's normal.
                robot_anchor = self._finite_xy(
                    getattr(request, "robot_map", None)
                )
                if robot_anchor is None:
                    robot_anchor = self._finite_xy(
                        getattr(request, "route_anchor_xy", None)
                    )
                if robot_anchor is not None:
                    direction = (
                        anchor[0] - robot_anchor[0],
                        anchor[1] - robot_anchor[1],
                    )
                    normal = self._finite_normal(direction)
                    if normal is not None:
                        normal_source = "current_robot_approach"
            if normal is None:
                audit["anchor_map"] = [round(float(value), 3) for value in anchor]
                audit["reason"] = "unknown_side_normal_missing"
                report["item_audit"].append(audit)
                reject("unknown_side_normal_missing")
                continue
            audit["anchor_map"] = [round(float(value), 3) for value in anchor]
            audit["normal"] = [round(float(value), 3) for value in normal]
            audit["normal_source"] = normal_source
            selected = None
            relocate_open_space = bool(
                getattr(self, "wi_open_space_relocation_enabled", False)
            )
            ladder_candidates = []
            occupied_grid = getattr(request, "occupied", None)
            known_free_grid = getattr(request, "known_free", None)
            pose_odom = getattr(self, "pose_odom", None)
            anchor_cell = None
            if relocate_open_space and known_free_grid is not None:
                origin_pos = getattr(getattr(message, "info", None), "origin", None)
                origin_xy = getattr(origin_pos, "position", None)
                if origin_xy is not None:
                    anchor_cell = (
                        int(math.floor((anchor[1] - float(origin_xy.y)) / resolution)),
                        int(math.floor((anchor[0] - float(origin_xy.x)) / resolution)),
                    )
            for strategy, desired in self._viewpoint_ladder(anchor, normal, depth):
                view_audit = dict(audit)
                view_audit["strategy"] = strategy
                view_audit["desired_viewpoint"] = [
                    round(float(desired[0]), 3), round(float(desired[1]), 3),
                ]
                cell = reassociate(message, steps, desired[0], desired[1])
                if cell is None or steps[cell] < 0:
                    view_audit["reason"] = "no_reachable_observation_viewpoint"
                    report["item_audit"].append(view_audit)
                    reject("no_reachable_observation_viewpoint")
                    continue
                row, col = cell
                x, y = self.cell_xy(message, row, col)
                costmap_distance = self.candidate_costmap_distance(
                    request.validation, x, y,
                )
                if request.validation is not None and costmap_distance is None:
                    view_audit["cell"] = [int(row), int(col)]
                    view_audit["reason"] = "costmap_route_unreachable"
                    report["item_audit"].append(view_audit)
                    reject("costmap_route_unreachable")
                    continue
                physical = (
                    (x, y)
                    if request.map_to_physical_xy is None
                    else request.map_to_physical_xy(x, y)
                )
                if not ledger.viewpoint_is_available(
                    item_id, physical, map_epoch=map_epoch,
                ):
                    view_audit["cell"] = [int(row), int(col)]
                    route_rejection = getattr(
                        ledger, "route_rejection_for_viewpoint", None
                    )
                    view_audit["reason"] = (
                        "route_rejected_in_map_epoch"
                        if callable(route_rejection)
                        and route_rejection(
                            item_id, physical, map_epoch=map_epoch,
                        ) is not None
                        else "viewpoint_already_attempted"
                    )
                    report["item_audit"].append(view_audit)
                    reject(view_audit["reason"])
                    continue
                path_distance = (
                    float(costmap_distance)
                    if costmap_distance is not None
                    else float(steps[row, col]) * resolution
                )
                retry = bool(
                    ledger.has_failed_viewpoint(item_id, map_epoch=map_epoch)
                )
                candidate = FrontierCandidateRoute(
                    row=int(row),
                    col=int(col),
                    action_tier="local",
                    place_hops=0,
                    x=float(x),
                    y=float(y),
                    path_distance=path_distance,
                    score_path_distance=path_distance,
                    work_item_id=item_id,
                    work_item_match=("semantic_hotspot" if item_kind == "semantic_hotspot" else "rehydrated_work_item"),
                    work_item_support_cells=int(item.get("support_cell_count", 0)),
                    work_item_normal_xy=normal,
                    viewpoint_retry=retry,
                    graph_action="retry_viewpoint" if retry else "observe_local_work",
                    graph_action_reason="durable_work_item_rehydrated_%s" % strategy,
                )
                admit = getattr(self, "_candidate_region_pool", None)
                if callable(admit):
                    information = self.frontier_information(request.unknown, row, col)
                    if admit(request, candidate, context, information) is None:
                        view_audit["cell"] = [int(row), int(col)]
                        view_audit["reason"] = "place_lifecycle_admission_failed"
                        report["item_audit"].append(view_audit)
                        reject(view_audit["reason"])
                        continue
                cand_tuple = (
                    row, col, x, y, costmap_distance, path_distance, physical,
                    strategy, retry, candidate,
                )
                if not relocate_open_space:
                    selected = cand_tuple
                    break
                # Score open-space clearance, line-of-sight, and heading alignment
                clearance_m = 0.0
                if occupied_grid is not None:
                    occ_arr = np.asarray(occupied_grid, dtype=bool)
                    r_win = max(2, int(math.ceil(1.2 / resolution)))
                    r0 = max(0, int(row) - r_win)
                    r1 = min(occ_arr.shape[0], int(row) + r_win + 1)
                    c0 = max(0, int(col) - r_win)
                    c1 = min(occ_arr.shape[1], int(col) + r_win + 1)
                    occ_rc = np.argwhere(occ_arr[r0:r1, c0:c1])
                    if occ_rc.size == 0:
                        clearance_m = 1.2
                    else:
                        d2 = (occ_rc[:, 0] + r0 - int(row)) ** 2 + (occ_rc[:, 1] + c0 - int(col)) ** 2
                        clearance_m = math.sqrt(float(np.min(d2))) * resolution
                los_ok = True
                if known_free_grid is not None and anchor_cell is not None:
                    from global_frontier_topology import grid_line_is_known_free
                    if (0 <= anchor_cell[0] < known_free_grid.shape[0]
                            and 0 <= anchor_cell[1] < known_free_grid.shape[1]):
                        los_ok = bool(grid_line_is_known_free(
                            known_free_grid, int(row), int(col), int(anchor_cell[0]), int(anchor_cell[1]),
                        ))
                heading_pen = 0.0
                if pose_odom is not None:
                    try:
                        ang = math.atan2(y - float(pose_odom.y), x - float(pose_odom.x))
                        heading_pen = abs(math.atan2(
                            math.sin(ang - float(pose_odom.theta)),
                            math.cos(ang - float(pose_odom.theta)),
                        ))
                    except (AttributeError, TypeError, ValueError):
                        heading_pen = 0.0
                ladder_candidates.append((
                    (1 if los_ok else 0, round(clearance_m, 2), -round(heading_pen, 2), -path_distance),
                    cand_tuple,
                ))
            if relocate_open_space and ladder_candidates:
                selected = max(ladder_candidates, key=lambda pair: pair[0])[1]
            if selected is None:
                # The fixed six-point ladder can collapse several desired
                # viewpoints onto one reachable grid cell. If that cell has
                # already failed, search nearby reachable cells in this same
                # Place instead of retrying the identical physical viewpoint
                # forever or dropping the durable WorkItem.
                info = getattr(message, "info", None)
                origin = getattr(info, "origin", None)
                origin_position = getattr(origin, "position", None)
                try:
                    origin_x = float(origin_position.x)
                    origin_y = float(origin_position.y)
                except (AttributeError, TypeError, ValueError):
                    origin_x = origin_y = None
                # A failed local path may be caused by a nearby inflated obstacle.
                # Search farther inside the same Place for a distinct view of this
                # boundary; the Place-limited Navfn steps still forbid crossing
                # another Portal or leaving the current spatial owner.
                radius = max(5.0, 5.0 * depth)
                robot_map = self._finite_xy(
                    getattr(request, "robot_map", None)
                )
                if robot_map is None:
                    robot_map = self._finite_xy(
                        getattr(request, "route_anchor_xy", None)
                    )
                if robot_map is not None:
                    # A Place can be a long connected space. A durable WI may
                    # be several metres from the entry seed after SLAM has
                    # expanded the same Place; keep an alternate view within
                    # robot-to-WI range instead of silently ending the local
                    # search at an arbitrary 5 m radius. The Place-masked Navfn
                    # field remains the hard spatial boundary.
                    radius = max(
                        radius,
                        math.hypot(
                            float(anchor[0]) - robot_map[0],
                            float(anchor[1]) - robot_map[1],
                        ) + max(1.0, 2.0 * depth),
                    )
                if origin_x is not None and origin_y is not None:
                    center_col = int(math.floor(
                        (anchor[0] - origin_x) / resolution
                    ))
                    center_row = int(math.floor(
                        (anchor[1] - origin_y) / resolution
                    ))
                    radius_cells = int(math.ceil(radius / resolution))
                    row_start = max(0, center_row - radius_cells)
                    row_end = min(steps.shape[0], center_row + radius_cells + 1)
                    col_start = max(0, center_col - radius_cells)
                    col_end = min(steps.shape[1], center_col + radius_cells + 1)
                    local_steps = steps[row_start:row_end, col_start:col_end]
                    reachable = np.argwhere(local_steps >= 0)
                    fallback_cells = []
                    for local_row, local_col in reachable:
                        row = row_start + int(local_row)
                        col = col_start + int(local_col)
                        x, y = self.cell_xy(message, row, col)
                        dx = float(anchor[0]) - float(x)
                        dy = float(anchor[1]) - float(y)
                        distance = math.hypot(dx, dy)
                        known_side = dx * normal[0] + dy * normal[1]
                        if (
                            distance < max(0.20, 1.5 * resolution)
                            or distance > radius
                            or known_side < max(0.10, resolution)
                        ):
                            continue
                        # Prefer the normal observation range, then views
                        # with more clearance into the known side.
                        score = abs(distance - depth) + 0.25 * abs(
                            known_side - depth
                        )
                        fallback_cells.append((score, row, col, x, y))
                    fallback_cells.sort(key=lambda value: (
                        value[0], value[1], value[2]
                    ))
                    for _score, row, col, x, y in fallback_cells[:256]:
                        costmap_distance = self.candidate_costmap_distance(
                            request.validation, x, y,
                        )
                        if (
                            request.validation is not None
                            and costmap_distance is None
                        ):
                            reject("fallback_costmap_route_unreachable")
                            continue
                        physical = (
                            (x, y)
                            if request.map_to_physical_xy is None
                            else request.map_to_physical_xy(x, y)
                        )
                        if not ledger.viewpoint_is_available(
                            item_id, physical, map_epoch=map_epoch,
                        ):
                            reject("fallback_viewpoint_already_attempted")
                            continue
                        path_distance = (
                            float(costmap_distance)
                            if costmap_distance is not None
                            else float(steps[row, col]) * resolution
                        )
                        retry = bool(
                            ledger.has_failed_viewpoint(
                                item_id, map_epoch=map_epoch,
                            )
                        )
                        candidate = FrontierCandidateRoute(
                            row=int(row),
                            col=int(col),
                            action_tier="local",
                            place_hops=0,
                            x=float(x),
                            y=float(y),
                            path_distance=path_distance,
                            score_path_distance=path_distance,
                            work_item_id=item_id,
                            work_item_match=("semantic_hotspot" if item_kind == "semantic_hotspot" else "rehydrated_work_item"),
                            work_item_support_cells=int(
                                item.get("support_cell_count", 0)
                            ),
                            work_item_normal_xy=normal,
                            viewpoint_retry=retry,
                            graph_action=(
                                "retry_viewpoint" if retry else "observe_local_work"
                            ),
                            graph_action_reason=("sus_place_semantic_hotspot_inspection" if item_kind == "semantic_hotspot" else "durable_work_item_rehydrated_reachable_same_place"),
                        )
                        admit = getattr(self, "_candidate_region_pool", None)
                        if callable(admit):
                            information = self.frontier_information(
                                request.unknown, row, col,
                            )
                            if admit(request, candidate, context, information) is None:
                                reject("fallback_place_lifecycle_admission_failed")
                                continue
                        strategy = "reachable_same_place_fallback"
                        selected = (
                            row, col, x, y, costmap_distance, path_distance,
                            physical, strategy, retry, candidate,
                        )
                        report["item_audit"].append({
                            "work_item_id": item_id,
                            "strategy": strategy,
                            "cell": [int(row), int(col)],
                            "viewpoint_map": [
                                round(float(x), 3), round(float(y), 3),
                            ],
                            "reason": "executable",
                        })
                        report["candidate_count"] += 1
                        break
            if selected is None and robot_map is not None and origin_x is not None and origin_y is not None:
                # SLAM may later establish free cells on the former unknown
                # side of a durable frontier. If no source-side view remains,
                # reobserve from that side only when the current Place-masked
                # Navfn field says the cell is reachable.
                for local_row, local_col in reachable:
                    row = row_start + int(local_row)
                    col = col_start + int(local_col)
                    x, y = self.cell_xy(message, row, col)
                    dx = float(anchor[0]) - float(x)
                    dy = float(anchor[1]) - float(y)
                    distance = math.hypot(dx, dy)
                    side = dx * normal[0] + dy * normal[1]
                    if (
                        distance < max(0.20, 1.5 * resolution)
                        or distance > radius
                        or side >= -max(0.10, resolution)
                    ):
                        continue
                    physical = (
                        (x, y) if request.map_to_physical_xy is None
                        else request.map_to_physical_xy(x, y)
                    )
                    if not ledger.viewpoint_is_available(
                        item_id, physical, map_epoch=map_epoch,
                    ):
                        reject("opposite_side_fallback_viewpoint_already_attempted")
                        continue
                    costmap_distance = self.candidate_costmap_distance(
                        request.validation, x, y,
                    )
                    if request.validation is not None and costmap_distance is None:
                        reject("opposite_side_fallback_costmap_route_unreachable")
                        continue
                    path_distance = (
                        float(costmap_distance) if costmap_distance is not None
                        else float(steps[row, col]) * resolution
                    )
                    retry = bool(ledger.has_failed_viewpoint(
                        item_id, map_epoch=map_epoch,
                    ))
                    candidate = FrontierCandidateRoute(
                        row=int(row), col=int(col), action_tier="local",
                        place_hops=0, x=float(x), y=float(y),
                        path_distance=path_distance,
                        score_path_distance=path_distance,
                        work_item_id=item_id,
                        work_item_match=("semantic_hotspot" if item_kind == "semantic_hotspot" else "rehydrated_work_item"),
                        work_item_support_cells=int(item.get("support_cell_count", 0)),
                        work_item_normal_xy=normal,
                        viewpoint_retry=retry,
                        graph_action=("retry_viewpoint" if retry else "observe_local_work"),
                        graph_action_reason="durable_work_item_rehydrated_opposite_side_same_place",
                    )
                    admit = getattr(self, "_candidate_region_pool", None)
                    if callable(admit):
                        information = self.frontier_information(
                            request.unknown, row, col,
                        )
                        if admit(request, candidate, context, information) is None:
                            reject("opposite_side_fallback_place_lifecycle_admission_failed")
                            continue
                    selected = (
                        row, col, x, y, costmap_distance, path_distance,
                        physical, "reachable_same_place_opposite_side_fallback",
                        retry, candidate,
                    )
                    report["item_audit"].append({
                        "work_item_id": item_id,
                        "strategy": "reachable_same_place_opposite_side_fallback",
                        "cell": [int(row), int(col)],
                        "viewpoint_map": [round(float(x), 3), round(float(y), 3)],
                        "reason": "executable",
                    })
                    report["candidate_count"] += 1
                    break
            hs_unreach = getattr(self, "_semantic_hotspot_unreachable_counts", None)
            if hs_unreach is None:
                hs_unreach = self._semantic_hotspot_unreachable_counts = {}
            if selected is None:
                if item_kind == "semantic_hotspot":
                    cnt = int(hs_unreach.get(item_id, 0)) + 1
                    hs_unreach[item_id] = cnt
                    threshold = max(
                        1,
                        int(getattr(self, "semantic_hotspot_unreachable_resolve_cycles", 3)),
                    )
                    if cnt >= threshold:
                        cid = item.get("hotspot_cluster_id")
                        stamp = getattr(getattr(message, "header", None), "stamp", None)
                        now_ts = (
                            float(stamp.to_sec())
                            if hasattr(stamp, "to_sec")
                            else float(stamp or 0.0)
                        )
                        mark_ex = getattr(
                            getattr(self, "semantic_hotspots", None),
                            "mark_cluster_exhausted",
                            None,
                        )
                        if callable(mark_ex) and cid is not None:
                            mark_ex(int(place_id), cid)
                        res_hs = getattr(ledger, "resolve_semantic_hotspot", None)
                        if callable(res_hs) and cid is not None:
                            res_hs(
                                int(place_id),
                                cid,
                                now_ts,
                                reason="hotspot_unreachable_in_place",
                            )
                        hs_unreach.pop(item_id, None)
                continue
            if item_kind == "semantic_hotspot":
                hs_unreach.pop(item_id, None)
            row, col, x, y, costmap_distance, path_distance, physical, strategy, retry, candidate = selected
            candidates.append((int(row), int(col), candidate))
            report["candidate_count"] += 1
            audit["strategy"] = strategy
            audit["cell"] = [int(row), int(col)]
            audit["viewpoint_map"] = [round(float(x), 3), round(float(y), 3)]
            audit["reason"] = "executable"
            report["item_audit"].append(audit)

        report["rejection_reasons"] = dict(sorted(report["rejection_reasons"].items()))
        if report != getattr(self, "last_local_work_item_rehydration_report", None):
            self.last_local_work_item_rehydration_report = report
            publish = getattr(self, "publish_status", None)
            if callable(publish):
                publish("local_work_item_rehydration", **report)
        return candidates


__all__ = ["GlobalFrontierCandidateWorkItemMixin"]
