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


def compute_swept_scan_metrics(
    ranges,
    angle_min,
    angle_increment,
    half_width=0.38,
    turn_margin=0.06,
    nose_cone_rad=math.radians(32.0),
    nose_limit=0.72,
):
    """Return swept-corridor forward clearances and lateral ranges in one pass.

    Parallel corridor walls beyond ``half_width`` no longer trigger false
    braking on a straight run, while the close nose cone remains a hard backup.
    """
    corridor_straight = float("inf")
    corridor_turn = float("inf")
    nose_min = float("inf")
    left_min = float("inf")
    right_min = float("inf")
    side_max = 0.0
    w_turn = float(half_width) + float(turn_margin)
    angle = float(angle_min)
    inc = float(angle_increment)
    side_lo = math.radians(65.0)
    side_hi = math.radians(105.0)
    for value in ranges:
        if math.isfinite(value) and value > 0.01:
            r = float(value)
            abs_a = abs(angle)
            if abs_a <= math.radians(90.0):
                x = r * math.cos(angle)
                y = abs(r * math.sin(angle))
                if x > 0.0:
                    if y <= float(half_width) and x < corridor_straight:
                        corridor_straight = x
                    if y <= w_turn and x < corridor_turn:
                        corridor_turn = x
            if abs_a <= nose_cone_rad and r <= nose_limit and r < nose_min:
                nose_min = r
            if side_lo <= abs_a <= side_hi and r < 15.0:
                if r > side_max:
                    side_max = r
                if angle >= 0.0 and r < left_min:
                    left_min = r
                elif angle < 0.0 and r < right_min:
                    right_min = r
        angle += inc
    return {
        "corridor_straight": corridor_straight,
        "corridor_turn": corridor_turn,
        "nose_min": nose_min,
        "left_min": left_min,
        "right_min": right_min,
        "side_max": side_max,
    }


class SmoothSpeedGovernor:
    """Visibility-, curvature-, and phase-aware advisory cap with hysteresis.

    Advisory caps never exceed the caller's hard kinematic braking bound or
    configured ``base_max_speed``; braking drops bypass slew smoothing.
    """

    def __init__(
        self,
        narrow_enter_m=1.05,
        narrow_exit_m=1.28,
        narrow_single_enter_m=0.58,
        narrow_single_exit_m=0.70,
        narrow_max_speed=0.52,
        blind_side_range_m=2.80,
        blind_forward_trigger_m=2.35,
        blind_max_speed=0.62,
        curve_start_w=0.25,
        curve_full_w=1.05,
        curve_min_speed=0.48,
        hold_seconds=0.45,
        sus_hold_seconds=0.60,
        rise_accel=0.65,
    ):
        self.narrow_enter_m = float(narrow_enter_m)
        self.narrow_exit_m = float(narrow_exit_m)
        self.narrow_single_enter_m = float(narrow_single_enter_m)
        self.narrow_single_exit_m = float(narrow_single_exit_m)
        self.narrow_max_speed = float(narrow_max_speed)
        self.blind_side_range_m = float(blind_side_range_m)
        self.blind_forward_trigger_m = float(blind_forward_trigger_m)
        self.blind_max_speed = float(blind_max_speed)
        self.curve_start_w = float(curve_start_w)
        self.curve_full_w = float(curve_full_w)
        self.curve_min_speed = float(curve_min_speed)
        self.hold_seconds = float(hold_seconds)
        self.sus_hold_seconds = float(sus_hold_seconds)
        self.rise_accel = float(rise_accel)
        self.narrow_active = False
        self.narrow_clear_since = None
        self.blind_active = False
        self.blind_clear_since = None
        self.sus_until = -1.0
        self.last_advisory = None
        self.last_time = None

    def evaluate(
        self,
        now_s,
        lste_state,
        base_max_speed,
        sus_max_speed,
        locked_max_speed,
        forward_clearance,
        left_min,
        right_min,
        side_max,
        angular_z=0.0,
        det_age_s=None,
        valid_det_hits=0,
        est_visible_window_s=None,
    ):
        base = max(0.0, float(base_max_speed))
        try:
            st = int(lste_state)
        except (TypeError, ValueError):
            st = 0
        t = 0.0 if now_s is None else float(now_s)
        abs_w = abs(float(angular_z or 0.0))
        fwd = float(forward_clearance) if forward_clearance is not None else float("inf")
        lmin = float(left_min) if left_min is not None else float("inf")
        rmin = float(right_min) if right_min is not None else float("inf")
        smax = float(side_max or 0.0)

        if st == 1:
            self.sus_until = max(self.sus_until, t + self.sus_hold_seconds)
        eff_state = 2 if st == 2 else (1 if (st == 1 or t < self.sus_until) else 0)

        narrow_in = ((lmin < self.narrow_enter_m and rmin < self.narrow_enter_m)
                     or min(lmin, rmin) < self.narrow_single_enter_m)
        narrow_out = (lmin > self.narrow_exit_m and rmin > self.narrow_exit_m
                      and min(lmin, rmin) > self.narrow_single_exit_m)
        if narrow_in:
            self.narrow_active = True
            self.narrow_clear_since = None
        elif self.narrow_active and narrow_out:
            if self.narrow_clear_since is None:
                self.narrow_clear_since = t
            elif t - self.narrow_clear_since >= self.hold_seconds:
                self.narrow_active = False
                self.narrow_clear_since = None
        else:
            self.narrow_clear_since = None

        blind_in = (smax >= self.blind_side_range_m
                    and (fwd < self.blind_forward_trigger_m or abs_w > self.curve_start_w))
        if blind_in:
            self.blind_active = True
            self.blind_clear_since = None
        elif self.blind_active:
            if self.blind_clear_since is None:
                self.blind_clear_since = t
            elif t - self.blind_clear_since >= self.hold_seconds:
                self.blind_active = False
                self.blind_clear_since = None

        hits = int(valid_det_hits or 0)
        stale_det = det_age_s is not None and float(det_age_s) > 0.35
        short_window = est_visible_window_s is not None and float(est_visible_window_s) < 1.20
        cap = base
        reason = "pass_cruise"
        if eff_state == 2:
            cap = min(cap, max(0.0, float(locked_max_speed)))
            reason = "locked"
        elif eff_state == 1 or hits > 0:
            if hits > 0 and st != 1:
                self.sus_until = max(self.sus_until, t + self.sus_hold_seconds)
            sus_cap = max(0.0, float(sus_max_speed))
            if stale_det or short_window:
                sus_cap = min(sus_cap, max(0.32, sus_cap * 0.85))
            elif hits >= 3:
                sus_cap = min(base, sus_cap * 1.08)
            cap = min(cap, sus_cap)
            if stale_det or short_window:
                reason = "sus_visibility"
            else:
                reason = "sus_hold" if (st != 1 and hits == 0) else "sus"
        if self.narrow_active:
            ncap = min(cap, self.narrow_max_speed)
            if ncap < cap:
                cap = ncap
                reason = "narrow_door"
        if self.blind_active:
            bcap = min(cap, self.blind_max_speed)
            if bcap < cap:
                cap = bcap
                reason = "blind_opening"
        if abs_w > self.curve_start_w:
            span = max(1e-6, self.curve_full_w - self.curve_start_w)
            frac = min(1.0, (abs_w - self.curve_start_w) / span)
            ccap = base - frac * max(0.0, base - self.curve_min_speed)
            if ccap < cap:
                cap = ccap
                reason = "curve"

        if self.last_advisory is not None and self.last_time is not None and t >= self.last_time:
            dt = min(0.5, t - self.last_time)
            if cap > self.last_advisory:
                cap = min(cap, self.last_advisory + self.rise_accel * dt)
        self.last_advisory = cap
        self.last_time = t
        return cap, {
            "reason": reason,
            "cap": round(cap, 3),
            "narrow": bool(self.narrow_active),
            "blind": bool(self.blind_active),
            "state": eff_state,
            "fwd": None if not math.isfinite(fwd) else round(fwd, 3),
        }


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
        yield_on_turn=False,
    ):
        self.hfov_rad = float(hfov_rad)
        self.deadband_rad = float(deadband_rad)
        self.kp = float(kp)
        self.max_angular_speed = max(0.05, float(max_angular_speed))
        self.min_angular_speed = max(0.0, float(min_angular_speed))
        self.max_detection_age_s = max(0.05, float(max_detection_age_s))
        self.yield_on_turn = bool(yield_on_turn)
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

        # Within deadband: stop residual rotation for straight forward approach,
        # but yield to TEB when it needs to turn or back up instead of stalling.
        self.was_aligning = False
        if self.yield_on_turn and (
            (float(incoming_linear_x) <= 0.05 and abs(float(incoming_angular_z)) > 0.05)
            or abs(float(incoming_angular_z)) > 0.25
        ):
            return False, float(incoming_linear_x), float(incoming_angular_z), None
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
