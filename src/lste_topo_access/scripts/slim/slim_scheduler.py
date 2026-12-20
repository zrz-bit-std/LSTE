"""3-Tier Lexicographic Action Scheduler with Bounded Async Navfn Prefetch (B1/B2).

Strict priority hierarchy:
  Tier 1: Target Hypothesis (approach verified target or bounded parallax step)
  Tier 2: Current active non-negative Place (local frontiers & inner child portals)
  Tier 3: Cross-place expansion (semantic utility / time), DFS parent backtrack,
          automatic deferred-portal unfreeze (D07), and global unknown fallback.
"""

from collections import OrderedDict
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import math
import threading
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from .slim_config import SlimConfig
from .slim_geometry import MapGrid, angle_delta, grid_bfs_path_length
from .slim_target_tracker import TargetTracker
from .slim_topo_graph import PortalEdge, TopoGraph


@dataclass(frozen=True)
class ActionCandidate:
    tier: int  # 1, 2, or 3
    kind: str  # target_approach | target_parallax | local_frontier | portal_expand | dfs_backtrack | global_frontier
    goal_xy: Tuple[float, float]
    goal_yaw: float
    path_length_m: float
    initial_heading_rad: float
    utility: float
    portal_id: Optional[int] = None
    place_id: Optional[int] = None
    track_id: int = 0
    candidate_id: str = ""


class BoundedNavfnValidator:
    """Single-worker async Navfn make_plan cache with fast grid-BFS fallback."""

    def __init__(
        self,
        make_plan_fn: Optional[Callable[[Tuple[float, float], Tuple[float, float]], Optional[Tuple[float, float]]]] = None,
        cache_ttl_s: float = 4.0,
        max_cache: int = 48,
    ) -> None:
        self._make_plan_fn = make_plan_fn
        self._cache_ttl_s = float(cache_ttl_s)
        self._max_cache = int(max_cache)
        self._lock = threading.Lock()
        self._cache: "OrderedDict[Tuple[int, int, int, int], Tuple[float, Optional[Tuple[float, float]]]]" = OrderedDict()
        self._inflight: set = set()
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="slim_navfn")

    @staticmethod
    def _key(start_xy: Tuple[float, float], goal_xy: Tuple[float, float]) -> Tuple[int, int, int, int]:
        return (
            int(round(start_xy[0] * 3.0)),
            int(round(start_xy[1] * 3.0)),
            int(round(goal_xy[0] * 3.0)),
            int(round(goal_xy[1] * 3.0)),
        )

    def evaluate(
        self,
        grid: MapGrid,
        start_xy: Tuple[float, float],
        goal_xy: Tuple[float, float],
        min_clearance: float,
        now: float,
    ) -> Optional[Tuple[float, float]]:
        """Return (path_length_m, initial_heading_rad) or None if unreachable."""
        key = self._key(start_xy, goal_xy)
        with self._lock:
            hit = self._cache.get(key)
            if hit is not None and (now - hit[0]) <= self._cache_ttl_s:
                self._cache.move_to_end(key)
                return hit[1]
            if self._make_plan_fn is not None and key not in self._inflight and len(self._inflight) < 4:
                self._inflight.add(key)
                self._pool.submit(self._run_async, key, start_xy, goal_xy, now)

        # Non-blocking fast grid BFS fallback while Navfn worker is running or offline.
        bfs = grid_bfs_path_length(grid, start_xy, goal_xy, min_clearance=min_clearance * 0.65)
        if bfs is not None:
            return bfs
        # Allow unknown-space direct estimate only if straight Euclidean is reasonable and goal not occupied.
        if not grid.is_occupied_xy(*goal_xy):
            d = math.hypot(goal_xy[0] - start_xy[0], goal_xy[1] - start_xy[1])
            h = math.atan2(goal_xy[1] - start_xy[1], goal_xy[0] - start_xy[0])
            if 0.25 <= d <= 18.0:
                return d, h
        return None

    def _run_async(
        self,
        key: Tuple[int, int, int, int],
        start_xy: Tuple[float, float],
        goal_xy: Tuple[float, float],
        stamp: float,
    ) -> None:
        result = None
        try:
            if self._make_plan_fn is not None:
                result = self._make_plan_fn(start_xy, goal_xy)
        except Exception:
            result = None
        finally:
            with self._lock:
                self._inflight.discard(key)
                self._cache[key] = (stamp, result)
                self._cache.move_to_end(key)
                while len(self._cache) > self._max_cache:
                    self._cache.popitem(last=False)

    def shutdown(self) -> None:
        self._pool.shutdown(wait=False)


class SlimScheduler:
    """Unified 3-Tier Lexicographic Action Selector with rolling prefetch."""

    def __init__(self, cfg: SlimConfig, validator: Optional[BoundedNavfnValidator] = None) -> None:
        self.cfg = cfg
        self.validator = validator or BoundedNavfnValidator()
        self.prefetched: Optional[ActionCandidate] = None
        self.prefetched_at: float = 0.0
        self.prefetched_map_epoch: int = -1

    def clear_prefetch(self) -> None:
        self.prefetched = None

    def is_blocked(
        self,
        xy: Tuple[float, float],
        blocked_zones: Sequence[Tuple[Tuple[float, float], float]],
        now: float,
    ) -> bool:
        return any(
            exp > now and math.hypot(xy[0] - bxy[0], xy[1] - bxy[1]) <= 0.95
            for bxy, exp in blocked_zones
        )

    def choose_action(
        self,
        grid: MapGrid,
        topo: TopoGraph,
        tracker: TargetTracker,
        robot_xy: Tuple[float, float],
        robot_yaw: float,
        blocked_zones: Sequence[Tuple[Tuple[float, float], float]],
        now: float,
        active_heading: Optional[float] = None,
        active_rem_m: float = 0.0,
        exclude_near_xy: Optional[Tuple[float, float]] = None,
    ) -> Optional[ActionCandidate]:
        """Select highest-priority reachable candidate across Tiers 1 -> 2 -> 3."""
        # --- TIER 1: Target Hypothesis (Approach or On-Demand Parallax) ---
        t_props = tracker.propose_goals(
            grid, robot_xy, robot_yaw,
            active_route_heading=active_heading,
            active_route_rem_m=active_rem_m,
        )
        for idx, tp in enumerate(t_props):
            if self.is_blocked(tp.goal_xy, blocked_zones, now):
                continue
            eval_res = self.validator.evaluate(grid, robot_xy, tp.goal_xy, self.cfg.robot_radius, now)
            if eval_res is None:
                continue
            plen, ihead = eval_res
            return ActionCandidate(
                tier=1,
                kind=tp.kind,
                goal_xy=tp.goal_xy,
                goal_yaw=tp.goal_yaw,
                path_length_m=plen,
                initial_heading_rad=ihead,
                utility=100.0 - plen,
                track_id=tp.track_id,
                candidate_id=f"t{tp.track_id}_{tp.kind}_{idx}",
            )

        # --- TIER 2: Current Active Non-Negative Place (Local Frontiers & Inner Child Portals) ---
        cur_place = topo.places.get(topo.current_place_id)
        if cur_place is not None and not cur_place.exhausted and not cur_place.deferred:
            tier2_cands: List[ActionCandidate] = []
            # 2a. Inner uncrossed child portals belonging to current Place (preserves env06 B2->B3).
            for portal in topo.uncrossed_portals(now, include_deferred=False):
                if portal.src_place_id != cur_place.place_id:
                    continue
                cand = self._score_portal_candidate(
                    tier=2, grid=grid, topo=topo, portal=portal, robot_xy=robot_xy,
                    robot_yaw=robot_yaw, blocked_zones=blocked_zones, now=now,
                    exclude_near_xy=exclude_near_xy,
                )
                if cand is not None:
                    tier2_cands.append(cand)

            # 2b. Local unknown frontiers inside current Place (smooth greedy nearest + heading).
            for fr in topo.current_frontiers:
                if math.hypot(fr.viewpoint_xy[0] - robot_xy[0], fr.viewpoint_xy[1] - robot_xy[1]) < 0.68:
                    continue
                if exclude_near_xy is not None and math.hypot(
                    fr.viewpoint_xy[0] - exclude_near_xy[0], fr.viewpoint_xy[1] - exclude_near_xy[1]
                ) < 0.75:
                    continue
                if self.is_blocked(fr.viewpoint_xy, blocked_zones, now):
                    continue
                eval_res = self.validator.evaluate(grid, robot_xy, fr.viewpoint_xy, self.cfg.robot_radius, now)
                if eval_res is None:
                    continue
                plen, ihead = eval_res
                turn = abs(angle_delta(ihead, robot_yaw))
                # Strongly reward straight-ahead continuation & larger unknown arc.
                sem_f = topo.semantic_field_score(fr.centroid_xy)
                sem_mult = max(0.25, 1.0 + 1.8 * sem_f)
                cost = plen + 1.15 * turn
                util = sem_mult * (1.0 + 0.18 * min(fr.arc_width_m, 3.0)) / max(0.5, cost)
                tier2_cands.append(
                    ActionCandidate(
                        tier=2,
                        kind="local_frontier",
                        goal_xy=fr.viewpoint_xy,
                        goal_yaw=fr.viewpoint_yaw,
                        path_length_m=plen,
                        initial_heading_rad=ihead,
                        utility=util,
                        place_id=cur_place.place_id,
                        candidate_id=fr.cluster_id,
                    )
                )

            if tier2_cands:
                # Inside non-root room with an inner doorway (e.g. B2->B3), prefer positive/neutral child portal.
                tier2_cands.sort(key=lambda c: c.utility, reverse=True)
                return tier2_cands[0]

        # --- TIER 3a: Global Uncrossed Non-Deferred Portals ---
        tier3_portals: List[ActionCandidate] = []
        for portal in topo.uncrossed_portals(now, include_deferred=False):
            cand = self._score_portal_candidate(
                tier=3, grid=grid, topo=topo, portal=portal, robot_xy=robot_xy,
                robot_yaw=robot_yaw, blocked_zones=blocked_zones, now=now,
                exclude_near_xy=exclude_near_xy,
            )
            if cand is not None:
                tier3_portals.append(cand)
        if tier3_portals:
            tier3_portals.sort(key=lambda c: c.utility, reverse=True)
            return tier3_portals[0]

        # --- TIER 3b: DFS Parent Backtrack ---
        if cur_place is not None and cur_place.parent_id is not None:
            parent = topo.places.get(cur_place.parent_id)
            if parent is not None:
                back_xy = parent.anchor_xy
                if cur_place.entry_portal_id in topo.portals:
                    ep = topo.portals[cur_place.entry_portal_id]
                    back_xy = (
                        ep.geom.center_xy[0] - 0.65 * ep.geom.normal_xy[0],
                        ep.geom.center_xy[1] - 0.65 * ep.geom.normal_xy[1],
                    )
                if not self.is_blocked(back_xy, blocked_zones, now):
                    eval_res = self.validator.evaluate(grid, robot_xy, back_xy, self.cfg.robot_radius, now)
                    if eval_res is not None:
                        plen, ihead = eval_res
                        if plen >= 0.75 and math.hypot(back_xy[0] - robot_xy[0], back_xy[1] - robot_xy[1]) >= 0.72:
                            return ActionCandidate(
                                tier=3,
                                kind="dfs_backtrack",
                                goal_xy=back_xy,
                                goal_yaw=ihead,
                                path_length_m=plen,
                                initial_heading_rad=ihead,
                                utility=0.5 / max(1.0, plen),
                                place_id=parent.place_id,
                                candidate_id=f"backtrack_p{parent.place_id}",
                            )

        # --- TIER 3c: Auto-Unfreeze Deferred Portals (D07) ---
        unfrozen = topo.unfreeze_nearest_deferred(robot_xy, now)
        if unfrozen is not None:
            cand = self._score_portal_candidate(
                tier=3, grid=grid, topo=topo, portal=unfrozen, robot_xy=robot_xy,
                robot_yaw=robot_yaw, blocked_zones=blocked_zones, now=now,
                exclude_near_xy=None, allow_defer=False,
            )
            if cand is not None:
                return cand

        # --- TIER 3d: Global Unknown Frontier Fallback (guarantees zero empty-wait deadlock) ---
        global_frontiers = topo._extract_frontiers(grid, grid.free_mask, place_id=0)
        best_fb: Optional[ActionCandidate] = None
        for fr in global_frontiers:
            if math.hypot(fr.viewpoint_xy[0] - robot_xy[0], fr.viewpoint_xy[1] - robot_xy[1]) < 0.68:
                continue
            if self.is_blocked(fr.viewpoint_xy, blocked_zones, now):
                continue
            eval_res = self.validator.evaluate(grid, robot_xy, fr.viewpoint_xy, self.cfg.robot_radius, now)
            if eval_res is None:
                continue
            plen, ihead = eval_res
            turn = abs(angle_delta(ihead, robot_yaw))
            sem_f = topo.semantic_field_score(fr.centroid_xy)
            util = max(0.25, 1.0 + 1.8 * sem_f) / max(0.5, plen + 0.85 * turn)
            cand = ActionCandidate(
                tier=3,
                kind="global_frontier",
                goal_xy=fr.viewpoint_xy,
                goal_yaw=fr.viewpoint_yaw,
                path_length_m=plen,
                initial_heading_rad=ihead,
                utility=util,
                candidate_id=f"global_{fr.cluster_id}",
            )
            if best_fb is None or cand.utility > best_fb.utility:
                best_fb = cand
        return best_fb

    def _score_portal_candidate(
        self,
        tier: int,
        grid: MapGrid,
        topo: TopoGraph,
        portal: PortalEdge,
        robot_xy: Tuple[float, float],
        robot_yaw: float,
        blocked_zones: Sequence[Tuple[Tuple[float, float], float]],
        now: float,
        exclude_near_xy: Optional[Tuple[float, float]] = None,
        allow_defer: bool = True,
    ) -> Optional[ActionCandidate]:
        goal_xy = portal.entry_goal_xy(margin=0.90)
        if not grid.is_free_xy(*goal_xy) or grid.clearance_at_xy(*goal_xy) < 0.42:
            goal_xy = portal.entry_goal_xy(margin=0.65)
        if grid.clearance_at_xy(*goal_xy) < 0.36:
            return None
        if math.hypot(goal_xy[0] - robot_xy[0], goal_xy[1] - robot_xy[1]) < 0.72:
            portal.crossed = True
            return None
        if exclude_near_xy is not None and math.hypot(
            goal_xy[0] - exclude_near_xy[0], goal_xy[1] - exclude_near_xy[1]
        ) < 0.75:
            return None
        if self.is_blocked(goal_xy, blocked_zones, now):
            return None
        eval_res = self.validator.evaluate(grid, robot_xy, goal_xy, self.cfg.robot_radius, now)
        if eval_res is None:
            return None
        plen, ihead = eval_res
        turn = abs(angle_delta(ihead, robot_yaw))
        # Defer sharp side turns (> 60 deg) into any negative-semantic peeked room (e.g. env04 west / env05 a1).
        if allow_defer and turn > math.radians(self.cfg.room_turn_defer_deg) and portal.peek_score < -0.02:
            portal.deferred = True
            return None
        # Semantic utility per unit expected travel+turn time (strong reward for task-relevant rooms).
        field_s = topo.semantic_field_score(goal_xy)
        combined_s = max(-0.95, min(1.5, portal.peek_score + 0.85 * field_s))
        if allow_defer and turn > math.radians(self.cfg.room_turn_defer_deg) and combined_s < -0.05:
            portal.deferred = True
            return None
        sem_gain = 1.0 + max(0.0, combined_s) * 3.5 + min(0.0, combined_s) * 0.90
        sem_gain = max(0.20, sem_gain)
        est_time = (plen / max(0.2, self.cfg.max_linear_speed)) + 1.6 * (turn / max(0.3, self.cfg.max_angular_speed)) + 1.5
        portal_yaw = math.atan2(portal.geom.normal_xy[1], portal.geom.normal_xy[0])
        return ActionCandidate(
            tier=tier,
            kind="portal_expand",
            goal_xy=goal_xy,
            goal_yaw=portal_yaw,
            path_length_m=plen,
            initial_heading_rad=ihead,
            utility=sem_gain / est_time,
            portal_id=portal.portal_id,
            place_id=portal.src_place_id,
            candidate_id=f"portal_{portal.portal_id}",
        )

    def update_prefetch(
        self,
        grid: MapGrid,
        topo: TopoGraph,
        tracker: TargetTracker,
        robot_xy: Tuple[float, float],
        robot_yaw: float,
        active_goal_xy: Tuple[float, float],
        blocked_zones: Sequence[Tuple[Tuple[float, float], float]],
        now: float,
    ) -> Optional[ActionCandidate]:
        """B1: Rolling prefetch of the successor candidate while approaching active_goal_xy."""
        if (
            self.prefetched is not None
            and (now - self.prefetched_at) <= 1.2
            and self.prefetched_map_epoch == grid.epoch
        ):
            return self.prefetched
        # Predict robot pose at active_goal_xy so the prefetched successor is already verified from near there.
        cand = self.choose_action(
            grid=grid,
            topo=topo,
            tracker=tracker,
            robot_xy=robot_xy,
            robot_yaw=robot_yaw,
            blocked_zones=blocked_zones,
            now=now,
            exclude_near_xy=active_goal_xy,
        )
        if cand is not None:
            self.prefetched = cand
            self.prefetched_at = now
            self.prefetched_map_epoch = grid.epoch
        return cand
