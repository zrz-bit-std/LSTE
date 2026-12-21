"""Single-track Target Hypothesis Tracker (replaces PASS/SUS/LOCKED + GoalManager).

Lifecycle: IDLE -> SIGHTED -> LOCATED -> APPROACH_VERIFY -> DONE
Includes:
  - Strict exposure-time TF camera-ray alignment (D01)
  - Natural along-route parallax triangulation before special maneuvers (B4/D02)
  - Multi-view negative-evidence 3D false-positive suppression (zero loop)
  - Sidecar A6 semantic event emission (DETECTED / LOCKED / VERIFIED / REACHED)
"""

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Sequence, Tuple

from .slim_config import SlimConfig
from .slim_geometry import (
    MapGrid,
    RayObservation,
    TargetRayEstimate,
    angle_delta,
    estimate_target_point,
    wrap_angle,
)
from .slim_topo_graph import TaskSemantics, matches_target_label, semantic_tokens


@dataclass
class DetectionItem:
    label: str
    score: float
    cx: float
    cy: float
    w: float
    h: float


@dataclass
class FalsePositiveZone:
    xy_map: Tuple[float, float]
    expires_at: float


@dataclass
class TargetProposal:
    kind: str  # "target_approach" | "target_parallax"
    goal_xy: Tuple[float, float]
    goal_yaw: float
    track_id: int


class TargetTracker:
    """Single-track visual target hypothesis manager."""

    STATE_IDLE = "IDLE"
    STATE_SIGHTED = "SIGHTED"
    STATE_LOCATED = "LOCATED"
    STATE_APPROACH = "APPROACH_VERIFY"
    STATE_DONE = "DONE"

    def __init__(self, cfg: SlimConfig) -> None:
        self.cfg = cfg
        self.state: str = self.STATE_IDLE
        self.track_id: int = 0
        self.rays_odom: List[RayObservation] = []
        self.estimate_odom: Optional[TargetRayEstimate] = None
        self.estimate_map_xy: Optional[Tuple[float, float]] = None
        self.last_bearing_map: Optional[float] = None
        self.last_box_cx: float = 0.5
        self.last_box_max_dim: float = 0.0
        self.last_score: float = 0.0
        self.peak_score: float = 0.0
        self.last_det_stamp: float = -1.0
        self.last_seen_time: float = -1.0
        self.sight_hits: int = 0
        self.parallax_attempts: int = 0

        # Independent fresh-frame completion counters
        self.confirm_stamps: List[float] = []
        self.confirm_first_time: Optional[float] = None

        # Terminal negative-evidence false-positive suppression
        self.reobserving: bool = False
        self.reobserve_started_at: Optional[float] = None
        self.close_large_stamps: List[float] = []
        self.empty_frames: int = 0
        self.empty_viewpoints: List[Tuple[float, float, float]] = []
        self.false_positive_zones: List[FalsePositiveZone] = []

        # A6 sidecar event queue (drained by navigator onto /lste/goal_arbitration)
        self.pending_events: List[Dict[str, object]] = []
        self._a6_detected_emitted: bool = False
        self._a6_locked_emitted: bool = False
        self._a6_verified_emitted: bool = False

        # Compatible summary scores for referee topics (/lste/scores, /lste/state)
        self.last_scores_summary: Dict[str, float] = {
            "s_target": 0.0, "s_env": 0.0, "s_ctx": 0.0, "s_total": 0.0, "detected": 0.0
        }

    def is_done(self) -> bool:
        return self.state == self.STATE_DONE

    def is_active(self) -> bool:
        return self.state in (self.STATE_SIGHTED, self.STATE_LOCATED, self.STATE_APPROACH)

    def referee_state_code(self) -> int:
        """Map single-track state to legacy LsteState enum (PASS=0, SUS=1, LOCKED=2)."""
        if self.state in (self.STATE_LOCATED, self.STATE_APPROACH, self.STATE_DONE):
            return 2
        if self.state == self.STATE_SIGHTED:
            return 1
        return 0

    def begin_terminal_reobserve(self, now: float = 0.0) -> None:
        if self.state in (self.STATE_LOCATED, self.STATE_APPROACH) and not self.reobserving:
            self.reobserving = True
            self.reobserve_started_at = now if now > 0.0 else None
            self.empty_frames = 0
            self.empty_viewpoints.clear()

    def tick_reobserve_timeout(self, now: float) -> bool:
        """Hard 4.5s upper bound on TERMINAL_ALIGN stare; returns True if exited."""
        if not self.reobserving:
            return False
        if self.reobserve_started_at is None:
            self.reobserve_started_at = now
            return False
        if (now - self.reobserve_started_at) >= 4.5:
            self.reobserving = False
            self.reobserve_started_at = None
            return True
        return False

    def is_within_observe_ring(self, robot_xy: Tuple[float, float]) -> bool:
        if self.estimate_map_xy is None:
            return False
        # Guard against far-target under-estimated triangulation: never stop & stare while bbox is still far too small.
        if self.last_box_max_dim < self.cfg.done_min_box_size * 0.85:
            return False
        d = math.hypot(robot_xy[0] - self.estimate_map_xy[0], robot_xy[1] - self.estimate_map_xy[1])
        return d <= self.cfg.observe_dist_max_m + 0.35

    def target_bearing_from(self, robot_xy: Tuple[float, float]) -> Optional[float]:
        if self.estimate_map_xy is not None:
            return math.atan2(self.estimate_map_xy[1] - robot_xy[1], self.estimate_map_xy[0] - robot_xy[0])
        return self.last_bearing_map

    def _is_suppressed(self, point_map: Tuple[float, float], now: float) -> bool:
        self.false_positive_zones = [z for z in self.false_positive_zones if z.expires_at > now]
        return any(math.hypot(point_map[0] - z.xy_map[0], point_map[1] - z.xy_map[1]) <= 0.65 for z in self.false_positive_zones)

    def _ray_hits_suppressed(
        self, origin_map: Tuple[float, float], dir_map: Tuple[float, float], now: float
    ) -> bool:
        self.false_positive_zones = [z for z in self.false_positive_zones if z.expires_at > now]
        for z in self.false_positive_zones:
            vx, vy = z.xy_map[0] - origin_map[0], z.xy_map[1] - origin_map[1]
            proj = vx * dir_map[0] + vy * dir_map[1]
            if 0.2 <= proj <= 4.0:
                perp = abs(vx * dir_map[1] - vy * dir_map[0])
                if perp <= 0.55:
                    return True
        return False

    def _reset_track(self) -> None:
        self.state = self.STATE_IDLE
        self.rays_odom.clear()
        self.estimate_odom = None
        self.estimate_map_xy = None
        self.last_bearing_map = None
        self.sight_hits = 0
        self.parallax_attempts = 0
        self.confirm_stamps.clear()
        self.confirm_first_time = None
        self.peak_score = 0.0
        self.reobserving = False
        self.reobserve_started_at = None
        self.close_large_stamps.clear()
        self.empty_frames = 0
        self.empty_viewpoints.clear()
        self._a6_detected_emitted = False
        self._a6_locked_emitted = False
        self._a6_verified_emitted = False

    def _emit_a6(self, event_name: str, now: float, extra: Optional[Dict[str, object]] = None) -> None:
        payload: Dict[str, object] = {
            "goal_event": event_name,
            "ros_time": round(now, 3),
            "track_id": self.track_id,
            "state": self.state,
            "score": round(self.last_score, 3),
        }
        if self.estimate_map_xy is not None:
            payload["estimate_map"] = [round(self.estimate_map_xy[0], 3), round(self.estimate_map_xy[1], 3)]
        if extra:
            payload.update(extra)
        self.pending_events.append(payload)

    def ingest_frame(
        self,
        det_stamp: float,
        now: float,
        target_dets: Sequence[DetectionItem],
        env_dets: Sequence[DetectionItem],
        sem: Optional[TaskSemantics],
        ray_projector_odom,
        odom_to_map,
        robot_map_xy: Tuple[float, float],
        robot_map_yaw: float,
        scan_range_at_bearing=None,
    ) -> None:
        """Process one detection frame with strict exposure-time and dedup guards."""
        if self.state == self.STATE_DONE:
            return
        # Drop duplicate or stale frames (never double-count the same image).
        if det_stamp <= self.last_det_stamp + 1e-6:
            return
        if (now - det_stamp) > self.cfg.max_image_age_s:
            return
        self.last_det_stamp = det_stamp

        # Select highest-confidence matching target detection above floor.
        best_det: Optional[DetectionItem] = None
        for d in target_dets or ():
            if sem is not None and not matches_target_label(d.label, sem):
                continue
            if d.score < self.cfg.sight_min_score or max(d.w, d.h) < 0.01:
                continue
            if best_det is None or d.score > best_det.score:
                best_det = d

        # Compute referee-compatible summary scores.
        s_t = best_det.score if best_det is not None else 0.0
        s_ctx = _compute_ctx_score(best_det, env_dets, sem) if best_det is not None else 0.0
        self.last_scores_summary = {
            "s_target": float(s_t),
            "s_env": 0.0,
            "s_ctx": float(s_ctx),
            "s_total": max(0.0, min(1.0, 0.45 * s_t + 0.55 * max(0.0, s_ctx))),
            "detected": 1.0 if best_det is not None else 0.0,
        }

        if best_det is None:
            self._handle_empty_frame(now, robot_map_xy, robot_map_yaw)
            return

        # Project detection at exact exposure timestamp (D01).
        ray_odom = ray_projector_odom(best_det, det_stamp)
        if ray_odom is None:
            return
        origin_o, dir_o = ray_odom
        origin_m = odom_to_map(origin_o)
        tip_m = odom_to_map((origin_o[0] + dir_o[0], origin_o[1] + dir_o[1]))
        if origin_m is None or tip_m is None:
            return
        dx_m, dy_m = tip_m[0] - origin_m[0], tip_m[1] - origin_m[1]
        dn = math.hypot(dx_m, dy_m)
        if dn <= 1e-9:
            return
        dir_m = (dx_m / dn, dy_m / dn)
        bearing_m = math.atan2(dir_m[1], dir_m[0])

        # Ignore detections pointing directly into a recently certified false-positive zone.
        if self.state == self.STATE_IDLE and self._ray_hits_suppressed(origin_m, dir_m, now):
            return

        # Start a new hypothesis if idle or bearing jumped > 55 deg without spatial consistency.
        if self.state == self.STATE_IDLE:
            self.track_id += 1
            self.state = self.STATE_SIGHTED
            self._emit_a6("target_semantic_detected", now, {"recheck": False})
            self._a6_detected_emitted = True
        elif (
            self.last_bearing_map is not None
            and self.estimate_map_xy is None
            and abs(angle_delta(bearing_m, self.last_bearing_map)) > math.radians(55.0)
        ):
            self._reset_track()
            self.track_id += 1
            self.state = self.STATE_SIGHTED
            self._emit_a6("target_semantic_detected", now, {"recheck": True})
            self._a6_detected_emitted = True

        prev_seen = self.last_seen_time
        self.last_bearing_map = bearing_m
        self.last_box_cx = float(best_det.cx)
        self.last_box_max_dim = max(float(best_det.w), float(best_det.h))
        self.last_score = float(best_det.score)
        if self.last_score > self.peak_score:
            self.peak_score = self.last_score
        self.last_seen_time = now
        self.sight_hits += 1
        self.empty_frames = 0

        # Prune stale unlocated rays (> 3.0s gap) so old sightings cannot poison new parallax geometry.
        if self.state == self.STATE_SIGHTED and prev_seen > 0 and (now - prev_seen) > 3.0:
            self.rays_odom.clear()
        self.rays_odom = [r for r in self.rays_odom if (det_stamp - r.stamp) <= 6.0]
        # Append ray if robot moved >= 0.04m since last ray (or first ray) to preserve baseline diversity.
        if not self.rays_odom or math.hypot(
            origin_o[0] - self.rays_odom[-1].origin_xy[0],
            origin_o[1] - self.rays_odom[-1].origin_xy[1],
        ) >= 0.04:
            self.rays_odom.append(RayObservation(origin_o, dir_o, best_det.score, det_stamp))
            if len(self.rays_odom) > 8:
                self.rays_odom = self.rays_odom[-8:]

        # B4: Attempt natural along-route triangulation on every fresh ray.
        est = estimate_target_point(
            self.rays_odom,
            min_baseline_m=self.cfg.parallax_min_baseline_m,
            max_rms_m=self.cfg.triangulation_max_rms_m,
            min_angle_deg=1.8,
        )
        if est is not None:
            est_m = odom_to_map(est.point_xy)
            if est_m is not None and not self._is_suppressed(est_m, now):
                self.estimate_odom = est
                self.estimate_map_xy = est_m
                if self.state == self.STATE_SIGHTED:
                    self.state = self.STATE_LOCATED
                if not self._a6_locked_emitted:
                    self._emit_a6("target_semantic_locked", now)
                    self._a6_locked_emitted = True
                if not self._a6_verified_emitted:
                    self._emit_a6(
                        "found_verified",
                        now,
                        {"baseline_m": round(est.baseline_m, 3), "rms_m": round(est.residual, 3)},
                    )
                    self._a6_verified_emitted = True

        # Close-range laser-assisted fallback when robot is already right in front of a large clear target.
        elif (
            self.sight_hits >= 2
            and self.last_box_max_dim >= 0.075
            and self.last_score >= self.cfg.done_min_score
            and scan_range_at_bearing is not None
        ):
            r_scan = scan_range_at_bearing(bearing_m)
            if r_scan is not None and 0.35 <= r_scan <= 2.60:
                est_m = (origin_m[0] + r_scan * dir_m[0], origin_m[1] + r_scan * dir_m[1])
                if not self._is_suppressed(est_m, now):
                    self.estimate_map_xy = est_m
                    if self.state == self.STATE_SIGHTED:
                        self.state = self.STATE_APPROACH
                    if not self._a6_locked_emitted:
                        self._emit_a6("target_semantic_locked", now)
                        self._a6_locked_emitted = True

        # Check strict independent fresh-frame completion gate.
        self._check_completion(det_stamp, now, robot_map_xy)

    def _check_completion(self, det_stamp: float, now: float, robot_map_xy: Tuple[float, float]) -> None:
        if self.state not in (self.STATE_LOCATED, self.STATE_APPROACH):
            return
        if self.estimate_map_xy is None:
            return
        dist_to_target = math.hypot(
            robot_map_xy[0] - self.estimate_map_xy[0],
            robot_map_xy[1] - self.estimate_map_xy[1],
        )
        # Require multi-view triangulation (or close laser lock) + physical observation ring proximity.
        has_triangulation = self.estimate_odom is not None
        close_enough = (dist_to_target <= self.cfg.observe_dist_max_m + 0.65) or (
            has_triangulation and self.last_score >= 0.55 and dist_to_target <= 3.0
        )
        qualifies = (
            close_enough
            and self.last_score >= self.cfg.done_min_score
            and self.last_box_max_dim >= self.cfg.done_min_box_size
            and (now - det_stamp) <= 0.75
        )
        # Secondary confirmation for large close objects (e.g. plant/ladder) whose score dips slightly
        # when stationary up-close despite prior high-confidence (>=0.50) multi-view triangulation.
        if (
            has_triangulation
            and self.peak_score >= 0.50
            and close_enough
            and self.last_box_max_dim >= 0.08
            and self.last_score >= self.cfg.sight_min_score
            and (now - det_stamp) <= 0.75
        ):
            if not self.close_large_stamps or det_stamp > self.close_large_stamps[-1]:
                self.close_large_stamps.append(det_stamp)
            self.close_large_stamps = [t for t in self.close_large_stamps if (det_stamp - t) <= 4.0]
            if len(self.close_large_stamps) >= 5 and (self.close_large_stamps[-1] - self.close_large_stamps[0]) >= 0.40:
                self.state = self.STATE_DONE
                if self._a6_verified_emitted:
                    self._emit_a6("target_semantic_reached", now, {"dist_m": round(dist_to_target, 3), "mode": "triangulated_large_close"})
                return

        if not qualifies:
            return
        if not self.confirm_stamps or det_stamp > self.confirm_stamps[-1]:
            self.confirm_stamps.append(det_stamp)
            if self.confirm_first_time is None:
                self.confirm_first_time = now
        # Prune stale confirmation frames (> 4.0s old).
        self.confirm_stamps = [t for t in self.confirm_stamps if (det_stamp - t) <= 4.0]
        hold_s = (now - self.confirm_first_time) if self.confirm_first_time is not None else 0.0
        if len(self.confirm_stamps) >= self.cfg.done_min_fresh_hits and hold_s >= self.cfg.done_min_hold_s:
            self.state = self.STATE_DONE
            if self._a6_verified_emitted:
                self._emit_a6("target_semantic_reached", now, {"dist_m": round(dist_to_target, 3)})

    def _handle_empty_frame(self, now: float, robot_xy: Tuple[float, float], robot_yaw: float) -> None:
        if self.state == self.STATE_IDLE:
            return
        # Unlocated weak sighting expires quickly if not re-seen.
        if self.state == self.STATE_SIGHTED and (now - self.last_seen_time) > 3.5:
            self._reset_track()
            return
        if self.reobserving:
            t_bear = self.target_bearing_from(robot_xy)
            if t_bear is not None and abs(angle_delta(t_bear, robot_yaw)) > math.radians(28.0):
                # Still turning toward target; do not falsely count off-axis frames as negative evidence.
                return
            self.empty_frames += 1
            vp = (round(robot_xy[0], 1), round(robot_xy[1], 1), round(robot_yaw * 4.0))
            if vp not in self.empty_viewpoints:
                self.empty_viewpoints.append(vp)
            if self.empty_frames >= self.cfg.false_pos_empty_frames:
                if self.estimate_map_xy is not None:
                    self.false_positive_zones.append(
                        FalsePositiveZone(self.estimate_map_xy, now + 45.0)
                    )
                self._emit_a6("target_false_positive_suppressed", now)
                self._reset_track()
        elif (now - self.last_seen_time) > 12.0:
            # Long inactivity safety release without falsely claiming completion.
            if self.estimate_map_xy is not None:
                self.false_positive_zones.append(FalsePositiveZone(self.estimate_map_xy, now + 60.0))
            self._reset_track()

    def propose_goals(
        self,
        grid: MapGrid,
        robot_xy: Tuple[float, float],
        robot_yaw: float,
        active_route_heading: Optional[float] = None,
        active_route_rem_m: float = 0.0,
    ) -> List[TargetProposal]:
        """Generate ordered reachable approach or parallax viewpoints for Tier 1."""
        if self.state in (self.STATE_IDLE, self.STATE_DONE):
            return []

        # Case 1: Located target -> if triangulation under-estimated distance (robot close to est yet bbox tiny),
        # keep advancing along the true camera bearing rather than stalling at 4m!
        if self.estimate_map_xy is not None:
            self.state = self.STATE_APPROACH
            tx, ty = self.estimate_map_xy
            dist_est = math.hypot(tx - robot_xy[0], ty - robot_xy[1])
            if dist_est <= self.cfg.observe_dist_max_m + 0.45 and self.last_box_max_dim < self.cfg.done_min_box_size and self.last_bearing_map is not None:
                adv: List[TargetProposal] = []
                for deg_off in (0.0, 18.0, -18.0, 35.0, -35.0):
                    ang = wrap_angle(self.last_bearing_map + math.radians(deg_off))
                    for step in (1.50, 1.10, 0.75):
                        gx = robot_xy[0] + step * math.cos(ang)
                        gy = robot_xy[1] + step * math.sin(ang)
                        if grid.is_free_xy(gx, gy) and grid.clearance_at_xy(gx, gy) >= self.cfg.robot_radius + 0.12:
                            adv.append(TargetProposal("target_approach", (gx, gy), self.last_bearing_map, self.track_id))
                            break
                    if len(adv) >= 3:
                        break
                if adv:
                    return adv
            ring_r = 0.5 * (self.cfg.observe_dist_min_m + self.cfg.observe_dist_max_m)
            cands: List[Tuple[float, TargetProposal]] = []
            for r_try in (ring_r, self.cfg.observe_dist_min_m, self.cfg.observe_dist_max_m, 2.30):
                for k in range(12):
                    ang = (2.0 * math.pi * k) / 12.0
                    gx = tx + r_try * math.cos(ang)
                    gy = ty + r_try * math.sin(ang)
                    if not grid.is_free_xy(gx, gy):
                        continue
                    if grid.clearance_at_xy(gx, gy) < self.cfg.robot_radius + 0.14:
                        continue
                    if not grid.line_of_sight_clear((gx, gy), (tx, ty), allow_unknown=True):
                        continue
                    gyaw = math.atan2(ty - gy, tx - gx)
                    dist = math.hypot(gx - robot_xy[0], gy - robot_xy[1])
                    turn = abs(angle_delta(math.atan2(gy - robot_xy[1], gx - robot_xy[0]), robot_yaw))
                    cands.append((dist + 0.4 * turn, TargetProposal("target_approach", (gx, gy), gyaw, self.track_id)))
                if cands:
                    break
            cands.sort(key=lambda item: item[0])
            filtered = [p for _, p in cands if math.hypot(p.goal_xy[0] - robot_xy[0], p.goal_xy[1] - robot_xy[1]) >= 0.45]
            return (filtered or [p for _, p in cands])[:4]

        # Case 2: Sighted but not yet triangulated -> close in obliquely to keep target in FOV & build parallax.
        if self.sight_hits < 2 and self.last_score < 0.35:
            return []
        if self.last_bearing_map is None:
            return []
        # Only ride existing exploration route if it moves roughly toward the target (keeps it in FOV) AND builds lateral baseline.
        if (
            active_route_heading is not None
            and active_route_rem_m >= 0.45
            and math.radians(15.0) <= abs(angle_delta(active_route_heading, self.last_bearing_map)) <= math.radians(45.0)
        ):
            return []
        if self.parallax_attempts >= 8:
            return []

        proposals: List[TargetProposal] = []
        # Oblique approach (+-22 deg) builds parallax while closing distance; +-45 deg & straight 0 deg as fallbacks.
        for deg_off in (22.0, -22.0, 0.0, 42.0, -42.0):
            ang = wrap_angle(self.last_bearing_map + math.radians(deg_off))
            for step in (1.50, 1.05, 0.75):
                gx = robot_xy[0] + step * math.cos(ang)
                gy = robot_xy[1] + step * math.sin(ang)
                if grid.is_free_xy(gx, gy) and grid.clearance_at_xy(gx, gy) >= self.cfg.robot_radius + 0.12:
                    proposals.append(
                        TargetProposal("target_parallax", (gx, gy), self.last_bearing_map, self.track_id)
                    )
                    break
            if len(proposals) >= 3:
                break
        return proposals


def _compute_ctx_score(
    target_det: DetectionItem,
    env_dets: Sequence[DetectionItem],
    sem: Optional[TaskSemantics],
) -> float:
    if sem is None or (not sem.ctx_left and not sem.ctx_right):
        return 0.0
    hits = 0
    needed = (1 if sem.ctx_left else 0) + (1 if sem.ctx_right else 0)
    for ctx_set in (sem.ctx_left, sem.ctx_right):
        if not ctx_set:
            continue
        for ed in env_dets or ():
            if ctx_set & semantic_tokens(ed.label):
                dist = math.hypot(ed.cx - target_det.cx, ed.cy - target_det.cy)
                if dist <= 0.55:
                    hits += 1
                    break
    return (hits / float(needed)) if needed > 0 else 0.0
