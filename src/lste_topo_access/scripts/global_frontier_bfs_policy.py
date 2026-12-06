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
