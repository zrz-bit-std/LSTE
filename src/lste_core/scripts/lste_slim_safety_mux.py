#!/usr/bin/env python3
"""Minimal Physical Safety Mux & Pre-Align Gateway (~230 LOC).

Replaces 1,194 LOC cmd_vel_mux + 4,601 LOC teb_turn_supervisor with 5 crystal-
clear physical invariants:
  1. Hard zero-lock on /lste/task_done == true
  2. Bounded in-place pre-alignment only when initial path tangent > 80 deg
     and 360-deg LiDAR clearance > robot_radius + 0.02 m
  3. Forward-only reverse clamp (preserving angular velocity to avoid stall)
  4. Kinematic forward braking governor v <= sqrt(2 * a * max(0, d - gap))
     with smooth curvature/visibility modulation (B5)
  5. Visual centering angular nudge ONLY in TERMINAL_ALIGN phase (zero A1 race)
"""

from dataclasses import dataclass
import json
import math
import os
import sys
import threading
from typing import Optional, Sequence, Tuple

_REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../.."))
_SLIM_PARENT = os.path.join(_REPO_ROOT, "src/lste_topo_access/scripts")
if _SLIM_PARENT not in sys.path:
    sys.path.insert(0, _SLIM_PARENT)

from slim.slim_config import SlimConfig, load_from_ros_params


def _angle_delta(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


@dataclass
class MotionIntent:
    seq_id: int = 0
    phase: str = "IDLE"
    robot_yaw: float = 0.0
    route_initial_yaw: float = 0.0
    target_box_cx: float = 0.5
    speed_scale: float = 1.0
    task_done: bool = False


class SafetyMuxCore:
    """ROS-free safety and pre-alignment core for deterministic unit testing."""

    def __init__(self, cfg: SlimConfig) -> None:
        self.cfg = cfg
        self.pre_align_active: bool = False
        self.pre_align_seq_id: int = -1
        self.pre_align_started_at: float = 0.0
        self.last_smoothed_lin: float = 0.0

    def compute_scan_clearances(
        self,
        ranges: Sequence[float],
        angle_min: float,
        angle_increment: float,
        range_min: float,
        range_max: float,
        scan_yaw_offset: float = 0.0,
    ) -> Tuple[float, float]:
        """Return (forward_sector_min_m, full_360_min_m)."""
        fwd_min = range_max
        all_min = range_max
        if angle_increment <= 0.0 or not ranges:
            return fwd_min, all_min
        half_cone = math.radians(35.0)
        for i, r in enumerate(ranges):
            if not math.isfinite(r) or r <= range_min or r > range_max:
                continue
            if r < all_min:
                all_min = r
            ang = _angle_delta(angle_min + i * angle_increment + scan_yaw_offset, 0.0)
            if abs(ang) <= half_cone and r < fwd_min:
                fwd_min = r
        return float(fwd_min), float(all_min)

    def filter_velocity(
        self,
        raw_lin: float,
        raw_ang: float,
        intent: MotionIntent,
        fwd_clearance_m: float,
        all_clearance_m: float,
        now: float,
        teb_fresh: bool = True,
    ) -> Tuple[float, float, str]:
        """Return safe (linear_x, angular_z, reason)."""
        # 1. Hard stop on task_done.
        if intent.task_done or intent.phase == "DONE":
            self.pre_align_active = False
            self.last_smoothed_lin = 0.0
            return 0.0, 0.0, "task_done"

        # 2. Bounded pre-alignment for sharp rear-facing route starts (> 80 deg).
        yaw_err = _angle_delta(intent.route_initial_yaw, intent.robot_yaw)
        enter_rad = math.radians(self.cfg.pre_align_enter_deg)
        exit_rad = math.radians(self.cfg.pre_align_exit_deg)
        turn_min_clr = self.cfg.robot_radius + 0.02

        if (
            not self.pre_align_active
            and intent.seq_id > 0
            and intent.seq_id != self.pre_align_seq_id
            and intent.phase in ("EXPLORE", "APPROACH", "PARALLAX")
            and abs(yaw_err) > enter_rad
            and all_clearance_m >= turn_min_clr
        ):
            self.pre_align_active = True
            self.pre_align_seq_id = intent.seq_id
            self.pre_align_started_at = now

        if self.pre_align_active:
            timed_out = (now - self.pre_align_started_at) >= 3.2
            if abs(yaw_err) <= exit_rad or all_clearance_m < turn_min_clr or timed_out:
                self.pre_align_active = False
            else:
                w = max(-self.cfg.max_angular_speed, min(self.cfg.max_angular_speed, 1.45 * yaw_err))
                if abs(w) < 0.25:
                    w = math.copysign(0.25, yaw_err)
                self.last_smoothed_lin = 0.0
                return 0.0, float(w), "pre_align"

        # 3. Terminal target alignment (ONLY when explicitly authorized in TERMINAL_ALIGN).
        if intent.phase == "TERMINAL_ALIGN":
            if abs(yaw_err) > math.radians(12.0) and all_clearance_m >= turn_min_clr:
                w = max(-0.55, min(0.55, 1.2 * yaw_err))
                if abs(w) < 0.18:
                    w = math.copysign(0.18, yaw_err)
                self.last_smoothed_lin = 0.0
                return 0.0, float(w), "terminal_bearing_align"
            err_cx = 0.5 - intent.target_box_cx
            if abs(err_cx) > 0.16 and all_clearance_m >= turn_min_clr:
                w = max(-0.40, min(0.40, 1.1 * err_cx))
                self.last_smoothed_lin = 0.0
                return 0.0, float(w), "terminal_visual_align"
            self.last_smoothed_lin = 0.0
            return 0.0, 0.0, "terminal_hold"

        if not teb_fresh:
            self.last_smoothed_lin = 0.0
            return 0.0, 0.0, "teb_stale"

        # 4. Forward-only clamp + angular deadband.
        lin = float(raw_lin)
        ang = float(raw_ang)
        reason = "pass_through"
        if self.cfg.forward_only and lin < 0.0:
            lin = 0.0
            reason = "forward_clamp"
        if abs(ang) < self.cfg.angular_deadband:
            ang = 0.0
        ang = max(-self.cfg.max_angular_speed, min(self.cfg.max_angular_speed, ang))

        # 5. Kinematic forward braking governor + smooth curvature/visibility speed modulation (B5).
        gap = max(0.0, fwd_clearance_m - self.cfg.brake_min_gap)
        v_brake = math.sqrt(2.0 * self.cfg.brake_decel * gap)
        curv_factor = max(0.45, 1.0 - 0.50 * (abs(ang) / max(0.2, self.cfg.max_angular_speed)))
        v_cap = min(self.cfg.max_linear_speed * intent.speed_scale * curv_factor, v_brake)
        if lin > v_cap:
            lin = v_cap
            reason = "kinematic_brake" if v_brake < self.cfg.max_linear_speed else "b5_speed_cap"

        # Gentle acceleration smoothing (never delays emergency braking).
        if lin < self.last_smoothed_lin:
            self.last_smoothed_lin = lin
        else:
            self.last_smoothed_lin = min(lin, self.last_smoothed_lin + 0.08)
        return float(self.last_smoothed_lin), float(ang), reason


class SlimSafetyMuxNode:
    """Thin ROS 20 Hz wrapper around SafetyMuxCore."""

    def __init__(self) -> None:
        import rospy
        from geometry_msgs.msg import Twist
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import Bool, String

        ws = os.environ.get("LSTE_WS", _REPO_ROOT)
        default_yaml = os.path.join(ws, "scripts/config/slim_defaults.yaml")
        self.cfg = load_from_ros_params(default_yaml=default_yaml)
        self.core = SafetyMuxCore(self.cfg)
        self._lock = threading.Lock()

        self.latest_teb = Twist()
        self.latest_teb_time = 0.0
        self.latest_scan: Optional[LaserScan] = None
        self.intent = MotionIntent()
        self.task_done = False

        self.pub_cmd = rospy.Publisher("/cmd_vel", Twist, queue_size=10)
        self.pub_teb_mirror = rospy.Publisher("/lste/cmd_vel/teb", Twist, queue_size=10)

        rospy.Subscriber("/lste/cmd_vel/teb_planner", Twist, self._on_teb, queue_size=5)
        rospy.Subscriber("/pro3/rlscan", LaserScan, self._on_scan, queue_size=1)
        rospy.Subscriber("/lste/task_done", Bool, self._on_done, queue_size=1)
        rospy.Subscriber("/lste/slim/motion_intent", String, self._on_intent, queue_size=5)
        rospy.loginfo("lste_slim_safety_mux initialized (max_v=%.2f, brake_gap=%.2f)",
                      self.cfg.max_linear_speed, self.cfg.brake_min_gap)

    def _on_teb(self, msg) -> None:
        import rospy
        with self._lock:
            self.latest_teb = msg
            self.latest_teb_time = rospy.Time.now().to_sec()

    def _on_scan(self, msg) -> None:
        with self._lock:
            self.latest_scan = msg

    def _on_done(self, msg) -> None:
        with self._lock:
            self.task_done = bool(msg.data)

    def _on_intent(self, msg) -> None:
        try:
            d = json.loads(msg.data)
            with self._lock:
                self.intent = MotionIntent(
                    seq_id=int(d.get("seq_id", 0)),
                    phase=str(d.get("phase", "IDLE")),
                    robot_yaw=float(d.get("robot_yaw", 0.0)),
                    route_initial_yaw=float(d.get("route_initial_yaw", 0.0)),
                    target_box_cx=float(d.get("target_box_cx", 0.5)),
                    speed_scale=float(d.get("speed_scale", 1.0)),
                    task_done=bool(d.get("task_done", False)),
                )
        except Exception:
            pass

    def spin(self) -> None:
        import rospy
        from geometry_msgs.msg import Twist

        rate = rospy.Rate(20.0)
        while not rospy.is_shutdown():
            now = rospy.Time.now().to_sec()
            with self._lock:
                teb = self.latest_teb
                teb_fresh = (now - self.latest_teb_time) <= 0.60 if self.latest_teb_time > 0 else False
                scan = self.latest_scan
                intent = self.intent
                if self.task_done:
                    intent.task_done = True

            if scan is not None:
                fwd_clr, all_clr = self.core.compute_scan_clearances(
                    scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max
                )
            else:
                fwd_clr, all_clr = 10.0, 10.0

            lin, ang, _ = self.core.filter_velocity(
                teb.linear.x, teb.angular.z, intent, fwd_clr, all_clr, now, teb_fresh=teb_fresh
            )
            out = Twist()
            out.linear.x = lin
            out.angular.z = ang
            self.pub_cmd.publish(out)
            self.pub_teb_mirror.publish(out)
            rate.sleep()


def main() -> None:
    import rospy
    rospy.init_node("lste_slim_safety_mux", anonymous=False)
    SlimSafetyMuxNode().spin()


if __name__ == "__main__":
    main()
