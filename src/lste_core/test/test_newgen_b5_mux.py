#!/usr/bin/env python3
"""Unit tests for Stage B5 swept-corridor clearance and SmoothSpeedGovernor."""
import math
import unittest

from lste_cmd_vel_visual_align import (
    SmoothSpeedGovernor,
    compute_swept_scan_metrics,
)


def make_scan(default_r=6.0, overrides=(), n=360):
    angle_min = -math.pi
    inc = (2.0 * math.pi) / n
    ranges = [default_r] * n
    for deg, r in overrides:
        idx = int(round((math.radians(deg) - angle_min) / inc)) % n
        ranges[idx] = r
    return ranges, angle_min, inc


class NewgenB5MuxTest(unittest.TestCase):
    def test_parallel_corridor_walls_do_not_trigger_straight_braking(self):
        # Corridor walls at +/-0.55 m lateral offset -> polar range ~1.5 m at +/-21.5 deg
        r_wall = 0.55 / math.sin(math.radians(21.5))
        ranges, amin, inc = make_scan(6.0, overrides=[(21.5, r_wall), (-21.5, r_wall)])
        m = compute_swept_scan_metrics(ranges, amin, inc)
        self.assertGreater(m["corridor_straight"], 5.0)

    def test_front_obstacle_and_nose_cone_enforce_braking(self):
        ranges, amin, inc = make_scan(6.0, overrides=[(10.0, 0.90)])
        m = compute_swept_scan_metrics(ranges, amin, inc)
        self.assertLess(m["corridor_straight"], 0.92)
        # Close angled obstacle inside nose cone
        ranges2, amin2, inc2 = make_scan(6.0, overrides=[(30.0, 0.65)])
        m2 = compute_swept_scan_metrics(ranges2, amin2, inc2)
        self.assertAlmostEqual(min(m2["corridor_straight"], m2["nose_min"]), 0.65 * math.cos(math.radians(30.0)), places=2)

    def test_smooth_governor_open_room_vs_narrow_door_and_sus_hysteresis(self):
        gov = SmoothSpeedGovernor(hold_seconds=0.45, sus_hold_seconds=0.60, rise_accel=0.65)
        # Open corridor with far side opening (side_max=5.0) and open front (fwd=5.0) stays at cruise 0.72!
        cap0, info0 = gov.evaluate(0.0, 0, 0.72, 0.58, 0.40, 5.0, 5.0, 5.0, 5.0, angular_z=0.0)
        self.assertAlmostEqual(cap0, 0.72)
        self.assertEqual(info0["reason"], "pass_cruise")

        # Narrow doorway slows smoothly to <=0.52 and holds through brief blip
        cap1, info1 = gov.evaluate(0.1, 0, 0.72, 0.58, 0.40, 4.0, 0.90, 0.90, 0.90, angular_z=0.0)
        self.assertAlmostEqual(cap1, 0.52)
        self.assertTrue(info1["narrow"])
        cap2, info2 = gov.evaluate(0.2, 0, 0.72, 0.58, 0.40, 4.0, 3.0, 3.0, 3.0, angular_z=0.0)
        self.assertTrue(info2["narrow"])
        self.assertAlmostEqual(cap2, 0.52)
        # After hold expires, ramps up smoothly (slew limited, not instantaneous jump)
        cap3, info3 = gov.evaluate(0.7, 0, 0.72, 0.58, 0.40, 4.0, 3.0, 3.0, 3.0, angular_z=0.0)
        self.assertFalse(info3["narrow"])
        self.assertGreater(cap3, 0.52)
        self.assertLessEqual(cap3, 0.72)

        # Single-frame SUS drops immediately and holds
        cap4, info4 = gov.evaluate(1.0, 1, 0.72, 0.58, 0.40, 5.0, 3.0, 3.0, 3.0, angular_z=0.0)
        self.assertAlmostEqual(cap4, 0.58)
        self.assertEqual(info4["reason"], "sus")
        cap5, info5 = gov.evaluate(1.2, 0, 0.72, 0.58, 0.40, 5.0, 3.0, 3.0, 3.0, angular_z=0.0)
        self.assertAlmostEqual(cap5, 0.58)
        self.assertEqual(info5["reason"], "sus_hold")

        # LOCKED always drops immediately to 0.40
        cap6, info6 = gov.evaluate(1.25, 2, 0.72, 0.58, 0.40, 5.0, 3.0, 3.0, 3.0, angular_z=0.0)
        self.assertAlmostEqual(cap6, 0.40)
        self.assertEqual(info6["reason"], "locked")

    def test_curve_scaling_caps_high_angular_speed(self):
        gov = SmoothSpeedGovernor()
        cap, info = gov.evaluate(0.0, 0, 0.72, 0.58, 0.40, 5.0, 2.0, 2.0, 2.0, angular_z=1.05)
        self.assertAlmostEqual(cap, 0.48, places=2)
        self.assertEqual(info["reason"], "curve")



    def test_visual_align_yield_on_turn_avoids_deadlock(self):
        from lste_cmd_vel_visual_align import TargetVisualAlignController
        ctrl = TargetVisualAlignController(yield_on_turn=True)
        ctrl.record_detection(cx=0.52, now_s=10.0, odom_yaw=0.0)
        ovr, vx, wz, reason = ctrl.compute_command(2, 10.1, 0.0, -0.001, -0.85)
        self.assertFalse(ovr)
        self.assertAlmostEqual(wz, -0.85)
        self.assertIsNone(reason)
        ovr2, vx2, wz2, reason2 = ctrl.compute_command(2, 10.1, 0.0, 0.40, 0.40)
        self.assertFalse(ovr2)
        self.assertIsNone(reason2)
        ovr3, vx3, wz3, reason3 = ctrl.compute_command(2, 10.1, 0.0, 0.35, 0.08)
        self.assertTrue(ovr3)
        self.assertAlmostEqual(vx3, 0.35)
        self.assertEqual(wz3, 0.0)
        self.assertEqual(reason3, "target_visual_align_centered")



    def test_smooth_governor_image_freshness_hits_and_visibility_window(self):
        gov = SmoothSpeedGovernor()
        cap_stale, info_stale = gov.evaluate(
            1.0, 1, 0.72, 0.48, 0.40, 4.0, 2.0, 2.0, 2.0,
            angular_z=0.0, det_age_s=0.60, valid_det_hits=1, est_visible_window_s=2.0,
        )
        self.assertEqual(info_stale["reason"], "sus_visibility")
        self.assertLessEqual(cap_stale, 0.42)
        cap_short, info_short = gov.evaluate(
            1.2, 1, 0.72, 0.48, 0.40, 4.0, 2.0, 2.0, 2.0,
            angular_z=0.0, det_age_s=0.05, valid_det_hits=2, est_visible_window_s=0.80,
        )
        self.assertEqual(info_short["reason"], "sus_visibility")
        self.assertLessEqual(cap_short, 0.42)
        cap_fresh, info_fresh = gov.evaluate(
            2.5, 1, 0.72, 0.48, 0.40, 4.0, 2.0, 2.0, 2.0,
            angular_z=0.0, det_age_s=0.05, valid_det_hits=4, est_visible_window_s=3.0,
        )
        self.assertGreater(cap_fresh, cap_stale)
        self.assertLessEqual(cap_fresh, 0.72)


if __name__ == "__main__":
    unittest.main()
