#!/usr/bin/env python3
"""Unified PASS/SUS policy, wall-backed occlusion detection, and WI quality filter.

This module is deliberately ROS-free so fragment filtering, wall-backed
furniture shadow detection, corridor-extension protection, and dead-end room
PASS fast-exit can be unit-tested deterministically.
"""

import math
import numpy as np


def _frontier_centroid_rc(frontier_cells):
    if not frontier_cells:
        return None
    n = float(len(frontier_cells))
    return (
        sum(float(c[0]) for c in frontier_cells) / n,
        sum(float(c[1]) for c in frontier_cells) / n,
    )


def _grid_normal_rc(support):
    """Compute unit direction (dr, dc) from frontier arc into its unknown patch."""
    fc = _frontier_centroid_rc(getattr(support, "frontier_cells", ()))
    sc = _frontier_centroid_rc(getattr(support, "support_cells", ()))
    if fc is not None and sc is not None:
        dr = sc[0] - fc[0]
        dc = sc[1] - fc[1]
        norm = math.hypot(dr, dc)
        if norm > 1e-6:
            return (dr / norm, dc / norm)
    normal_xy = getattr(support, "normal_xy", None)
    if normal_xy is not None:
        try:
            nx, ny = float(normal_xy[0]), float(normal_xy[1])
            norm = math.hypot(nx, ny)
            if norm > 1e-6:
                # Grid row corresponds to +y, col corresponds to +x in ROS OccupancyGrid
                return (ny / norm, nx / norm)
        except (IndexError, TypeError, ValueError):
            pass
    return None


def _local_gap_width_m(support, occupied, resolution, max_scan_m=1.5):
    """Measure free-space throat width perpendicular to frontier normal."""
    if occupied is None or not getattr(support, "frontier_cells", None):
        return float("inf")
    occ = np.asarray(occupied, dtype=bool)
    rows, cols = occ.shape
    center = _frontier_centroid_rc(support.frontier_cells)
    normal_rc = _grid_normal_rc(support)
    if center is None or normal_rc is None:
        return float("inf")
    tr, tc = -normal_rc[1], normal_rc[0]
    res = max(1e-6, float(resolution))
    step = 0.5
    max_steps = int(math.ceil((max_scan_m / res) / step))
    dists = []
    for sign in (1.0, -1.0):
        hit = None
        for k in range(1, max_steps + 1):
            r = int(round(center[0] + sign * k * step * tr))
            c = int(round(center[1] + sign * k * step * tc))
            if not (0 <= r < rows and 0 <= c < cols):
                hit = k * step * res
                break
            if occ[r, c]:
                hit = k * step * res
                break
        if hit is None:
            return float("inf")
        dists.append(hit)
    return float(dists[0] + dists[1])


def filter_frontier_supports(
    supports,
    occupied,
    resolution,
    *,
    min_arc_cells=3,
    min_support_cells=6,
    min_gap_width_m=0.70,
):
    """Filter tiny noise frontier arcs and narrow non-portal furniture gaps."""
    kept = []
    dropped = []
    for idx, support in enumerate(supports or ()):
        arc_n = len(getattr(support, "frontier_cells", ()) or ())
        sup_n = len(getattr(support, "support_cells", ()) or ())
        if arc_n < int(min_arc_cells) or sup_n < int(min_support_cells):
            dropped.append((idx, "fragment_too_small"))
            continue
        if float(min_gap_width_m) > 0.0 and occupied is not None:
            width = _local_gap_width_m(support, occupied, resolution)
            if width < float(min_gap_width_m):
                dropped.append((idx, "narrow_furniture_gap"))
                continue
        kept.append(support)
    return tuple(kept), tuple(dropped)


def support_is_wall_backed(
    support,
    known_free,
    unknown,
    occupied,
    resolution,
    *,
    max_ray_m=2.2,
):
    """Return True if unknown patch behind frontier is backed by an observed wall.

    Desks, cabinets, and shelves inside a room cast an unknown shadow against
    the room's already-observed outer wall.  Casting rays along the unknown
    normal hits ``occupied`` within ``max_ray_m`` without opening into known-free
    corridor space.
    """
    if occupied is None or unknown is None or known_free is None:
        return False
    occ = np.asarray(occupied, dtype=bool)
    unk = np.asarray(unknown, dtype=bool)
    free = np.asarray(known_free, dtype=bool)
    rows, cols = occ.shape
    center = _frontier_centroid_rc(getattr(support, "frontier_cells", ()))
    normal_rc = _grid_normal_rc(support)
    if center is None or normal_rc is None:
        return False
    res = max(1e-6, float(resolution))
    max_steps = max(2, int(math.ceil(float(max_ray_m) / (res * 0.5))))
    base_angle = math.atan2(normal_rc[0], normal_rc[1])
    wall_hits = 0
    for offset_deg in (0.0, -15.0, 15.0):
        ang = base_angle + math.radians(offset_deg)
        dr, dc = math.sin(ang), math.cos(ang)
        saw_unknown = False
        hit_wall = False
        for k in range(2, max_steps + 1):
            r = int(round(center[0] + k * 0.5 * dr))
            c = int(round(center[1] + k * 0.5 * dc))
            if not (0 <= r < rows and 0 <= c < cols):
                break
            if unk[r, c]:
                saw_unknown = True
                continue
            if occ[r, c]:
                if saw_unknown or k <= 4:
                    hit_wall = True
                break
            if free[r, c] and saw_unknown:
                # Re-entered known free space after unknown -> not a dead-end shadow
                hit_wall = False
                break
        if hit_wall:
            wall_hits += 1
    return wall_hits >= 2


def place_is_corridor_extending(
    dfs_stack,
    supports,
    *,
    known_free,
    unknown,
    occupied,
    resolution,
    uncrossed_child_portals=(),
    pending_gp_branches=(),
    corridor_min_unknown_cells=30,
    max_ray_m=2.2,
):
    """Protect root Places, sub-corridors with parents, and open continuations."""
    if len(dfs_stack or ()) <= 1:
        return True
    if uncrossed_child_portals or pending_gp_branches:
        return True
    for support in supports or ():
        sup_n = len(getattr(support, "support_cells", ()) or ())
        if sup_n < int(corridor_min_unknown_cells):
            continue
        if not support_is_wall_backed(
            support, known_free, unknown, occupied, resolution,
            max_ray_m=max_ray_m,
        ):
            return True
    return False


def evaluate_place_pass_policy(
    *,
    lste_state,
    pass_duration_s,
    min_pass_seconds,
    max_pass_seconds,
    dfs_stack,
    place_evidence,
    supports,
    known_free,
    unknown,
    occupied,
    resolution,
    uncrossed_child_portals=(),
    pending_gp_branches=(),
    occluded_check_done=False,
    place_sus_locked=False,
    max_ray_m=2.2,
    corridor_min_unknown_cells=30,
    evidence_driven=False,
    min_evidence_seconds=1.2,
    min_evidence_observations=2,
    has_uninspected_child_portals=False,
    high_semantic=False,
    small_or_flicker_target=False,
    occluded_stagnant=False,
    max_extend_seconds=3.0,
):
    """Unified PASS/SUS corridor-push vs dead-end-room fast-exit policy."""
    if place_sus_locked:
        return {
            "mode": "sus_place_locked",
            "prune_indices": (),
            "fast_exit": False,
            "corridor_extending": False,
            "wall_backed_indices": (),
        }
    state_name = str(lste_state or "").strip().upper()
    if state_name != "PASS":
        return {
            "mode": "explore_all",
            "prune_indices": (),
            "fast_exit": False,
            "corridor_extending": False,
            "wall_backed_indices": (),
        }
    evidence = place_evidence or {}
    if (
        int(evidence.get("target_hits", 0) or 0) > 0
        or int(evidence.get("context_hits", 0) or 0) > 0
    ):
        return {
            "mode": "explore_all",
            "prune_indices": (),
            "fast_exit": False,
            "corridor_extending": False,
            "wall_backed_indices": (),
        }
    supports = tuple(supports or ())
    wall_backed = tuple(
        idx for idx, s in enumerate(supports)
        if support_is_wall_backed(
            s, known_free, unknown, occupied, resolution, max_ray_m=max_ray_m,
        )
    )
    corridor_ext = place_is_corridor_extending(
        dfs_stack,
        supports,
        known_free=known_free,
        unknown=unknown,
        occupied=occupied,
        resolution=resolution,
        uncrossed_child_portals=uncrossed_child_portals,
        pending_gp_branches=pending_gp_branches,
        corridor_min_unknown_cells=corridor_min_unknown_cells,
        max_ray_m=max_ray_m,
    )
    if corridor_ext:
        return {
            "mode": "corridor_fast_push",
            "prune_indices": wall_backed,
            "fast_exit": False,
            "corridor_extending": True,
            "wall_backed_indices": wall_backed,
        }
    dur = max(0.0, float(pass_duration_s or 0.0))
    obs_count = int(evidence.get("observations", 0) or 0)
    if evidence_driven:
        if (high_semantic or small_or_flicker_target) and obs_count < 3 and dur < float(max_extend_seconds):
            return {
                "mode": "room_pass_evidence_extend",
                "prune_indices": (),
                "fast_exit": False,
                "corridor_extending": False,
                "wall_backed_indices": wall_backed,
            }
        if (
            occluded_stagnant
            and len(wall_backed) < len(supports)
            and obs_count >= int(min_evidence_observations)
            and dur >= float(min_evidence_seconds)
        ):
            return {
                "mode": "room_pass_change_viewpoint",
                "prune_indices": (),
                "fast_exit": False,
                "corridor_extending": False,
                "wall_backed_indices": wall_backed,
            }
        if (
            len(tuple(dfs_stack or ())) > 1
            and len(supports) > 0
            and not has_uninspected_child_portals
            and len(wall_backed) == len(supports)
            and obs_count >= int(min_evidence_observations)
            and dur >= float(min_evidence_seconds)
        ):
            return {
                "mode": "room_pass_evidence_exit",
                "prune_indices": tuple(range(len(supports))),
                "fast_exit": True,
                "corridor_extending": False,
                "wall_backed_indices": wall_backed,
            }
    if dur < float(min_pass_seconds):
        return {
            "mode": "room_pass_observing",
            "prune_indices": wall_backed,
            "fast_exit": False,
            "corridor_extending": False,
            "wall_backed_indices": wall_backed,
        }
    # Bounded 1-step incremental check if a large non-wall-backed shelf shadow
    # remains and we have not yet exceeded max_pass_seconds.
    wall_backed_set = set(wall_backed)
    non_wall_large = [
        (len(getattr(s, "support_cells", ()) or ()), idx)
        for idx, s in enumerate(supports)
        if idx not in wall_backed_set
        and len(getattr(s, "support_cells", ()) or ()) >= max(8, int(corridor_min_unknown_cells) // 2)
    ]
    if non_wall_large and not occluded_check_done and dur < float(max_pass_seconds):
        best_idx = max(non_wall_large)[1]
        prune = tuple(idx for idx in range(len(supports)) if idx != best_idx)
        return {
            "mode": "room_pass_occluded_check",
            "prune_indices": prune,
            "fast_exit": False,
            "corridor_extending": False,
            "wall_backed_indices": wall_backed,
        }
    return {
        "mode": "room_pass_fast_exit",
        "prune_indices": tuple(range(len(supports))),
        "fast_exit": True,
        "corridor_extending": False,
        "wall_backed_indices": wall_backed,
    }
