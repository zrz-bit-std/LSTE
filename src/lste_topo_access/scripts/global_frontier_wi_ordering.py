#!/usr/bin/env python3
"""ROS-free Open-TSP ordering for local WorkItems inside child rooms."""

import math


def _wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _tour_cost(robot_xy, robot_yaw, tour, turn_weight):
    if not tour:
        return 0.0
    rx, ry = float(robot_xy[0]), float(robot_xy[1])
    _, x0, y0 = tour[0]
    d0 = math.hypot(x0 - rx, y0 - ry)
    cost = d0
    if robot_yaw is not None and d0 > 1e-6 and turn_weight > 0.0:
        hdg = math.atan2(y0 - ry, x0 - rx)
        cost += float(turn_weight) * (1.0 - math.cos(_wrap_angle(hdg - float(robot_yaw))))
    for idx in range(len(tour) - 1):
        _, x1, y1 = tour[idx]
        _, x2, y2 = tour[idx + 1]
        cost += math.hypot(x2 - x1, y2 - y1)
    return cost


def order_local_work_items_open_tsp(
    robot_xy, robot_yaw, candidates, turn_weight=0.6,
):
    """Return WorkItem IDs ordered by shortest open tour inside a Place.

    ``candidates`` is an iterable of ``(work_item_id, x, y, priority_group)``.
    Only the highest-priority non-empty group (lowest ``priority_group``) is
    ordered so semantic hotspots remain prioritized over bare corners while
    eliminating back-and-forth zigzags within the active group.
    """
    if robot_xy is None:
        return []
    grouped = {}
    for entry in candidates or ():
        wid, x, y, group = entry
        if wid is None:
            continue
        try:
            wid_i = int(wid)
            fx, fy = float(x), float(y)
            grp = int(group)
        except (TypeError, ValueError):
            continue
        if not (math.isfinite(fx) and math.isfinite(fy)):
            continue
        grouped.setdefault(grp, {})
        if wid_i not in grouped[grp]:
            grouped[grp][wid_i] = (wid_i, fx, fy)
    if not grouped:
        return []
    best_group = min(grouped)
    pts = list(grouped[best_group].values())
    if len(pts) < 2:
        return [pts[0][0]] if pts else []

    # Nearest-neighbor initial open tour from robot_xy
    remaining = list(pts)
    tour = []
    cur_xy = (float(robot_xy[0]), float(robot_xy[1]))
    first_step = True
    while remaining:
        best_idx = 0
        best_cost = float("inf")
        for idx, (_, px, py) in enumerate(remaining):
            d = math.hypot(px - cur_xy[0], py - cur_xy[1])
            c = d
            if first_step and robot_yaw is not None and d > 1e-6 and turn_weight > 0.0:
                hdg = math.atan2(py - cur_xy[1], px - cur_xy[0])
                c += float(turn_weight) * (1.0 - math.cos(_wrap_angle(hdg - float(robot_yaw))))
            if c < best_cost:
                best_cost = c
                best_idx = idx
        chosen = remaining.pop(best_idx)
        tour.append(chosen)
        cur_xy = (chosen[1], chosen[2])
        first_step = False

    # 2-opt refinement (bounded O(N^2) for small per-room WI counts)
    improved = True
    best_total = _tour_cost(robot_xy, robot_yaw, tour, turn_weight)
    n = len(tour)
    while improved:
        improved = False
        for i in range(n - 1):
            for j in range(i + 2, n + 1):
                if i == 0 and j == n:
                    continue
                cand_tour = tour[:i] + list(reversed(tour[i:j])) + tour[j:]
                cand_cost = _tour_cost(robot_xy, robot_yaw, cand_tour, turn_weight)
                if cand_cost + 1e-6 < best_total:
                    tour = cand_tour
                    best_total = cand_cost
                    improved = True
                    break
            if improved:
                break
    return [item[0] for item in tour]
