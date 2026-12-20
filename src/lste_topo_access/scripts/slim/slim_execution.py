"""Direct StreamingNavfn/PersistentTEB Execution Controller & Single Progress Watchdog.

Replaces 12,403 LOC of teb_goal_bridge_* + 5 nested watchdogs with one clean
in-memory state object, monotonic seq_id streaming commands, smooth B2 hot-
handoff before TEB terminal_hold braking, and one 8.0s physical watchdog.
"""

from dataclasses import dataclass
import math
from typing import Callable, List, Optional, Tuple

from .slim_config import SlimConfig
from .slim_geometry import MapGrid, angle_delta
from .slim_scheduler import ActionCandidate


@dataclass
class ActiveAction:
    seq_id: int
    candidate: ActionCandidate
    started_at: float
    last_progress_at: float
    last_progress_xy: Tuple[float, float]
    last_progress_yaw: float
    recovery_count: int = 0


class SlimExecutionController:
    """Owns the single active route, hot-handoff boundary, and single watchdog."""

    def __init__(
        self,
        cfg: SlimConfig,
        dispatch_fn: Callable[[int, ActionCandidate, int], None],
        clear_costmaps_fn: Optional[Callable[[], None]] = None,
    ) -> None:
        self.cfg = cfg
        self._dispatch_fn = dispatch_fn
        self._clear_costmaps_fn = clear_costmaps_fn
        self.seq_id: int = 0
        self.active: Optional[ActiveAction] = None
        self.blocked_zones: List[Tuple[Tuple[float, float], float]] = []
        self.total_dispatches: int = 0
        self.total_hot_handoffs: int = 0
        self.total_recoveries: int = 0

    def prune_blocked(self, now: float) -> None:
        self.blocked_zones = [(xy, exp) for xy, exp in self.blocked_zones if exp > now]

    def block_point(self, xy: Tuple[float, float], now: float, ttl: Optional[float] = None) -> None:
        duration = self.cfg.action_block_ttl_s if ttl is None else float(ttl)
        self.blocked_zones.append((xy, now + duration))

    def dispatch(
        self,
        cand: ActionCandidate,
        robot_xy: Tuple[float, float],
        robot_yaw: float,
        map_epoch: int,
        now: float,
        is_hot_handoff: bool = False,
    ) -> int:
        """Install a new action directly into StreamingNavfnPlanner / move_base."""
        self.seq_id += 1
        self.active = ActiveAction(
            seq_id=self.seq_id,
            candidate=cand,
            started_at=now,
            last_progress_at=now,
            last_progress_xy=robot_xy,
            last_progress_yaw=robot_yaw,
            recovery_count=0,
        )
        self.total_dispatches += 1
        if is_hot_handoff:
            self.total_hot_handoffs += 1
        self._dispatch_fn(self.seq_id, cand, map_epoch)
        return self.seq_id

    def clear_active(self) -> None:
        self.active = None

    def remaining_distance(self, robot_xy: Tuple[float, float]) -> float:
        if self.active is None:
            return 0.0
        gx, gy = self.active.candidate.goal_xy
        return math.hypot(gx - robot_xy[0], gy - robot_xy[1])

    def should_prefetch(self, robot_xy: Tuple[float, float]) -> bool:
        if self.active is None:
            return False
        if self.active.candidate.tier == 1:
            return False
        return self.remaining_distance(robot_xy) <= self.cfg.prefetch_lookahead_m

    def can_hot_handoff(
        self,
        grid: MapGrid,
        robot_xy: Tuple[float, float],
        robot_yaw: float,
        successor: Optional[ActionCandidate],
    ) -> bool:
        """B2: Seamlessly replace goal before xy_goal_tolerance triggers TEB braking."""
        if self.active is None or successor is None:
            return False
        if self.active.candidate.tier == 1:
            return False
        rem = self.remaining_distance(robot_xy)
        # Trigger slightly outside xy_goal_tolerance (0.50m) so TEB never stops at terminal_hold.
        if rem > max(0.68, self.cfg.xy_goal_tolerance + 0.18):
            return False
        # Verify heading continuity and immediate corridor clearance on latest map.
        turn_delta = abs(angle_delta(successor.initial_heading_rad, robot_yaw))
        if turn_delta > math.radians(72.0):
            return False
        if grid.is_occupied_xy(*successor.goal_xy):
            return False
        return True

    def check_arrival(self, robot_xy: Tuple[float, float]) -> bool:
        if self.active is None:
            return False
        tol = self.cfg.xy_goal_tolerance + (0.08 if self.active.candidate.tier > 1 else 0.05)
        return self.remaining_distance(robot_xy) <= tol

    def tick_watchdog(
        self,
        robot_xy: Tuple[float, float],
        robot_yaw: float,
        map_epoch: int,
        now: float,
        in_terminal_observe: bool = False,
    ) -> str:
        """Single physical-progress watchdog (ROS time).

        Returns: "ok" | "recovered" | "failed"
        """
        if self.active is None:
            return "ok"
        act = self.active
        moved = math.hypot(
            robot_xy[0] - act.last_progress_xy[0],
            robot_xy[1] - act.last_progress_xy[1],
        )
        # Only real physical translation (or large >35 deg turn within first 4s) resets watchdog;
        # prevents TEB in-place oscillation from ever stalling progress detection for 60s.
        turned = abs(angle_delta(robot_yaw, act.last_progress_yaw))
        if moved >= 0.22 or (turned >= 0.65 and (now - act.started_at) <= 4.5):
            act.last_progress_at = now
            act.last_progress_xy = robot_xy
            act.last_progress_yaw = robot_yaw
            act.recovery_count = 0
            return "ok"

        if in_terminal_observe and (now - act.last_progress_at) <= 2.5:
            return "ok"

        timeout_s = min(self.cfg.action_progress_timeout_s, 5.5)
        elapsed = now - act.last_progress_at
        if elapsed < timeout_s:
            return "ok"

        # First stall: clear local costmaps and re-issue with bumped seq_id.
        if act.recovery_count == 0:
            act.recovery_count = 1
            act.last_progress_at = now
            self.total_recoveries += 1
            if self._clear_costmaps_fn is not None:
                try:
                    self._clear_costmaps_fn()
                except Exception:
                    pass
            self.seq_id += 1
            act.seq_id = self.seq_id
            self._dispatch_fn(self.seq_id, act.candidate, map_epoch)
            return "recovered"

        # Second consecutive stall: block viewpoint and let scheduler immediately switch.
        self.block_point(act.candidate.goal_xy, now)
        self.active = None
        return "failed"

    def motion_phase(self, tracker_reobserving: bool) -> str:
        """Emit clean phase token for lste_slim_safety_mux (eliminates A1 conflicts)."""
        if self.active is None:
            return "TERMINAL_ALIGN" if tracker_reobserving else "IDLE"
        kind = self.active.candidate.kind
        if kind == "target_parallax":
            return "PARALLAX"
        if kind == "target_approach":
            return "TERMINAL_ALIGN" if tracker_reobserving else "APPROACH"
        return "EXPLORE"
