#!/usr/bin/env python3
"""ROS-free state-aware speed ceiling and LOCKED visual-centering servo."""

import math


def wrap_angle(rad):
    """Wrap angle in radians to [-pi, pi]."""
    return math.atan2(math.sin(rad), math.cos(rad))


def state_speed_ceiling(
    lste_state,
    base_max_speed,
    sus_max_speed=0.58,
    locked_max_speed=0.40,
    junction_opening=False,
    junction_max_speed=0.42,
):
    """Return forward speed cap by LSTE state (0=PASS, 1=SUS, 2=LOCKED)."""
    base = max(0.0, float(base_max_speed))
    try:
        st = int(lste_state)
    except (TypeError, ValueError):
        return base
    if st == 2:
        return min(base, max(0.0, float(locked_max_speed)))
    if st == 1:
        return min(base, max(0.0, float(sus_max_speed)))
    if junction_opening:
        return min(base, max(0.0, float(junction_max_speed)))
    return base


class TargetVisualAlignController:
    """Closed-loop yaw centering on LOCKED target detections with odom lead."""

    def __init__(
        self,
        hfov_rad=math.radians(62.0),
        deadband_rad=math.radians(5.0),
        kp=1.35,
        max_angular_speed=0.45,
        min_angular_speed=0.10,
        max_detection_age_s=0.65,
    ):
        self.hfov_rad = float(hfov_rad)
        self.deadband_rad = float(deadband_rad)
        self.kp = float(kp)
        self.max_angular_speed = max(0.05, float(max_angular_speed))
        self.min_angular_speed = max(0.0, float(min_angular_speed))
        self.max_detection_age_s = max(0.05, float(max_detection_age_s))
        self.det_cx = None
        self.det_time = None
        self.det_yaw = None
        self.was_aligning = False

    def record_detection(self, cx, now_s, odom_yaw=None):
        try:
            cx_val = float(cx)
            t_val = float(now_s)
        except (TypeError, ValueError):
            return
        if not (math.isfinite(cx_val) and math.isfinite(t_val)):
            return
        self.det_cx = max(0.0, min(1.0, cx_val))
        self.det_time = t_val
        self.det_yaw = None if odom_yaw is None else float(odom_yaw)

    def clear(self):
        self.det_cx = None
        self.det_time = None
        self.det_yaw = None
        self.was_aligning = False

    def compute_command(
        self,
        lste_state,
        now_s,
        current_yaw,
        incoming_linear_x,
        incoming_angular_z,
    ):
        """Return (override, linear_x, angular_z, reason)."""
        try:
            st = int(lste_state)
        except (TypeError, ValueError):
            st = 0
        if (
            st != 2
            or self.det_cx is None
            or self.det_time is None
            or now_s is None
        ):
            self.was_aligning = False
            return False, float(incoming_linear_x), float(incoming_angular_z), None
        age = float(now_s) - float(self.det_time)
        if age < 0.0 or age > self.max_detection_age_s:
            self.was_aligning = False
            return False, float(incoming_linear_x), float(incoming_angular_z), None

        e_yaw_0 = (0.5 - float(self.det_cx)) * self.hfov_rad
        if current_yaw is not None and self.det_yaw is not None:
            e_yaw_rem = wrap_angle(
                e_yaw_0 - wrap_angle(float(current_yaw) - float(self.det_yaw))
            )
        else:
            e_yaw_rem = e_yaw_0

        if abs(e_yaw_rem) > self.deadband_rad:
            raw_w = self.kp * e_yaw_rem
            mag = max(self.min_angular_speed, min(self.max_angular_speed, abs(raw_w)))
            wz = mag if e_yaw_rem > 0.0 else -mag
            self.was_aligning = True
            return True, 0.0, float(wz), "target_visual_align_rotate"

        # Within deadband: immediately stop residual rotation to prevent overshoot
        # while allowing positive forward approach toward close_box.
        self.was_aligning = False
        vx = max(0.0, float(incoming_linear_x))
        return True, float(vx), 0.0, "target_visual_align_centered"


def alignment_authorized(grant, command, now, vx, wz):
    """Require a fresh exact grant. A stop or supervised turn remains authoritative."""
    if (not grant or not command or grant.get("authorized") is not True
            or not command.get("active_action") or command.get("decision") != "pass_through"
            or command.get("active_intent_source") not in ("target_follow", "target_terminal_advance")
            or not grant.get("track") or grant["track"] != command.get("active_target_track_id")
            or max(abs(vx), abs(wz)) <= .001):
        return False
    try:
        if not (0 <= now-float(grant["stamp"]) <= .65 and now < float(grant["expires"])):
            return False
    except (KeyError, ValueError, TypeError):
        return False
    fields = (
        ("active_action_generation", "active_action_generation"),
        ("active_route_id", "active_action_route_id"),
        ("active_goal_transaction_id", "active_goal_transaction_id"),
        ("active_action_lifecycle_transaction_id", "active_action_transaction_id"),
        ("active_route_map_epoch", "active_action_map_epoch"),
    )
    return all(grant.get(a) and grant[a] == command.get(b) for a, b in fields)
