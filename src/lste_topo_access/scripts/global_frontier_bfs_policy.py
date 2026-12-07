"""Pure-Python breadth-first (FIFO) no-semantic exploration policy.

This module implements the ``bfs_no_semantic`` benchmark arm
(``frontier_action_policy == "bfs_fifo"``).  It reuses the exact hard admission
checks from ``global_frontier_frontier_decision.decision_violations`` while
removing all semantic hints, semantic room scores, target-direction overrides,
and branch-first depth-first commitments.
"""

from global_frontier_frontier_decision import (
    FRONTIER_ACTION_ORDER,
    FrontierActionDecision,
    FrontierDecisionRejection,
    decision_violations,
)


def _normalize_bfs_category(category):
    cat = str(category or "").strip().lower()
    if cat == "target_direction":
        return "local"
    return cat


def _candidate_place_hops(candidate):
    hops = getattr(candidate, "place_hops", None)
    if hops is None:
        route = getattr(candidate, "route", None)
        if isinstance(route, (tuple, list)) and len(route) > 9:
            hops = route[9]
    return hops


def _bfs_sort_key(candidate, discovery_order=None):
    """Order by shallowest topological depth first, then discovery FIFO."""
    hops = _candidate_place_hops(candidate)
    if hops is None:
        cat = _normalize_bfs_category(getattr(candidate, "action_category", ""))
        depth_key = 0 if cat in ("local", "viewpoint_retry") else 999999
    else:
        try:
            depth_key = int(hops)
        except (TypeError, ValueError):
            depth_key = 999999

    wi_id = getattr(candidate, "work_item_id", None)
    if wi_id is not None:
        if isinstance(discovery_order, dict) and wi_id in discovery_order:
            fifo_key = (0, int(discovery_order[wi_id]))
        else:
            try:
                fifo_key = (0, int(wi_id))
            except (TypeError, ValueError):
                fifo_key = (0, 0)
    else:
        fifo_key = (1, 0)

    ev = getattr(candidate, "evidence", None)
    try:
        path_cost = float(getattr(ev, "path_cost", float("inf")))
    except (TypeError, ValueError):
        path_cost = float("inf")
    cand_id = str(getattr(candidate, "candidate_id", ""))
    return (depth_key, fifo_key, path_cost, cand_id)


def select_bfs_frontier_action(
    candidates,
    *,
    allowed_categories=None,
    allowed_region_tiers=None,
    decision_epoch=None,
    discovery_order=None,
):
    """Select one legal action strictly by shallow-first FIFO BFS order."""
    allowed_cats = (
        tuple(FRONTIER_ACTION_ORDER)
        if allowed_categories is None
        else tuple(allowed_categories)
    )
    allowed_cats_norm = set(_normalize_bfs_category(c) for c in allowed_cats)
    allowed_tiers = None if allowed_region_tiers is None else set(allowed_region_tiers)

    feasible = []
    rejected = []
    for candidate in candidates or ():
        norm_cat = _normalize_bfs_category(getattr(candidate, "action_category", ""))
        if norm_cat not in allowed_cats_norm:
            rejected.append(
                FrontierDecisionRejection(
                    candidate=candidate,
                    reasons=("category_not_allowed",),
                )
            )
            continue
        if allowed_tiers is not None and getattr(candidate, "region_tier", None) not in allowed_tiers:
            rejected.append(
                FrontierDecisionRejection(
                    candidate=candidate,
                    reasons=("region_tier_not_allowed",),
                )
            )
            continue
        reasons = decision_violations(candidate)
        if reasons:
            rejected.append(
                FrontierDecisionRejection(
                    candidate=candidate,
                    reasons=reasons,
                )
            )
            continue
        feasible.append(candidate)

    if not feasible:
        return FrontierActionDecision(
            selected=None,
            category=None,
            feasible=(),
            pareto_front=(),
            rejected=tuple(rejected),
            decision_epoch=decision_epoch,
        )

    ordered = sorted(
        feasible,
        key=lambda cand: _bfs_sort_key(cand, discovery_order=discovery_order),
    )
    selected = ordered[0]
    return FrontierActionDecision(
        selected=selected,
        category=_normalize_bfs_category(getattr(selected, "action_category", None)),
        feasible=tuple(feasible),
        pareto_front=(selected,),
        rejected=tuple(rejected),
        decision_epoch=decision_epoch,
    )


def rank_bfs_junction_rooms(rooms):
    """Neutralize semantic scores and order valid junction rooms by FIFO branch_id."""
    valid_rooms = []
    invalid_rooms = []
    for room in rooms or ():
        if not isinstance(room, dict):
            continue
        if room.get("invalidated") or room.get("state") == "pruned":
            room["exploration_suppressed"] = True
            invalid_rooms.append(room)
        else:
            room["exploration_suppressed"] = False
            room["semantic_score"] = 0.0
            room["semantic_score_source"] = "bfs_neutral"
            valid_rooms.append(room)

    valid_rooms.sort(key=lambda r: int(r.get("branch_id", 0)))
    invalid_rooms.sort(key=lambda r: int(r.get("branch_id", 0)))
    ordered = valid_rooms + invalid_rooms
    for rank, room in enumerate(ordered, start=1):
        room["priority"] = rank
    return ordered


def select_bfs_fallback_candidate(planner, snapshot):
    """Fallback for bfs_no_semantic when current-place pools are empty.

    Iterates unresolved WorkItems and uncrossed Portals in FIFO order across
    known topology so BFS traversal does not deadlock with active=False after
    completing one wing of a cyclic environment.
    """
    import math

    message = getattr(snapshot, "message", None)
    route_graph = getattr(snapshot, "route_graph", None)
    route_steps = None if route_graph is None else getattr(route_graph, "route_steps", None)
    robot = getattr(snapshot, "robot_map", None)
    if message is None or route_steps is None or robot is None:
        return None
    resolution = max(1e-6, float(getattr(getattr(message, "info", None), "resolution", 0.05) or 0.05))
    nearest_fn = getattr(planner, "nearest_reachable_cell", None)
    cell_xy_fn = getattr(planner, "cell_xy", None)
    if not callable(nearest_fn) or not callable(cell_xy_fn):
        return None

    candidates = []
    items_mgr = getattr(planner, "place_work_items", None)
    snap_fn = None if items_mgr is None else getattr(items_mgr, "snapshot", None)
    work_records = (snap_fn() if callable(snap_fn) else ()) or ()
    for item in work_records:
        if not isinstance(item, dict):
            continue
        if str(item.get("state", "")) != "unresolved":
            continue
        if bool(item.get("exploration_suppressed", False)):
            continue
        kind = str(item.get("kind", ""))
        if kind == "portal_exit" and str(item.get("exit_state", "")).strip().lower() == "dormant":
            continue
        xy = item.get("anchor_xy")
        if not (isinstance(xy, (list, tuple)) and len(xy) >= 2):
            if item.get("x") is not None and item.get("y") is not None:
                xy = (float(item["x"]), float(item["y"]))
            else:
                continue
        item_id = int(item.get("id") or 0)
        candidates.append(("work_item", item_id, (float(xy[0]), float(xy[1]))))

    ledger = getattr(planner, "portal_hypothesis_ledger", None)
    p_snap_fn = None if ledger is None else getattr(ledger, "snapshot", None)
    portal_records = (
        sorted(ledger.items()) if isinstance(ledger, dict)
        else [(int(r.get("id") or 0), r) for r in (p_snap_fn() if callable(p_snap_fn) else ()) if isinstance(r, dict)]
    )
    if portal_records:
        for pid, prec in portal_records:
            if not isinstance(prec, dict):
                continue
            if int(prec.get("crossing_count", 0) or 0) > 0:
                continue
            if bool(prec.get("exploration_suppressed", False)):
                continue
            xy = prec.get("destination") or prec.get("gate")
            if isinstance(xy, (list, tuple)) and len(xy) >= 2:
                candidates.append(("portal", int(pid), (float(xy[0]), float(xy[1]))))

    if not candidates:
        return None

    tried = getattr(planner, "_bfs_fallback_counts", None)
    if not isinstance(tried, dict):
        tried = {}
        planner._bfs_fallback_counts = tried

    candidates.sort(key=lambda c: (tried.get((c[0], c[1]), 0), 0 if c[0] == "work_item" else 1, c[1]))
    for kind, item_id, xy in candidates:
        key = (kind, item_id)
        if tried.get(key, 0) >= 3:
            continue
        cell = nearest_fn(message, route_steps, xy[0], xy[1])
        if cell is None:
            continue
        row, col = int(cell[0]), int(cell[1])
        steps = route_steps[row, col]
        if steps < 0:
            continue
        goal = cell_xy_fn(message, row, col)
        if math.hypot(float(goal[0]) - float(robot[0]), float(goal[1]) - float(robot[1])) < 0.6:
            continue
        validation = getattr(route_graph, "validation", None)
        costmap_dist_fn = getattr(planner, "candidate_costmap_distance", None)
        cm_dist = None
        if validation is not None and callable(costmap_dist_fn):
            cm_dist = costmap_dist_fn(validation, float(goal[0]), float(goal[1]))
            if cm_dist is None:
                continue
        tried[key] = tried.get(key, 0) + 1
        path_distance = float(cm_dist) if cm_dist is not None else max(0.6, float(steps) * resolution)
        pub = getattr(planner, "publish_status", None)
        if callable(pub):
            pub("bfs_unresolved_fallback", kind=kind, item_id=item_id, goal=[round(float(goal[0]), 3), round(float(goal[1]), 3)])
        return (
            row,
            col,
            float(goal[0]),
            float(goal[1]),
            float(path_distance),
            0.0,
            0.0,
            -float(path_distance),
            None,
            1,
            "frontier_endpoint",
            None,
            None,
            None,
            0,
            None,
            False,
            "observe_local_work",
            "bfs_unresolved_fallback",
            None,
        )
    return None
