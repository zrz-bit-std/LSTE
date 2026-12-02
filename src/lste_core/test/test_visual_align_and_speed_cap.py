#!/usr/bin/env python3
"""Unit tests for Q4 (state-aware speed cap) and Q5 (LOCKED visual centering)."""

import math
import unittest

from lste_cmd_vel_visual_align import (
    TargetVisualAlignController,
    state_speed_ceiling,
)


class SpeedCeilingAndVisualAlignTest(unittest.TestCase):
    def test_state_speed_ceiling(self):
        self.assertAlmostEqual(state_speed_ceiling(0, 0.85), 0.85)
        self.assertAlmostEqual(state_speed_ceiling(1, 0.85), 0.58)
        self.assertAlmostEqual(state_speed_ceiling(2, 0.85), 0.40)
        self.assertAlmostEqual(state_speed_ceiling(0, 0.72, junction_opening=False), 0.72)
        self.assertAlmostEqual(state_speed_ceiling(0, 0.72, junction_opening=True, junction_max_speed=0.42), 0.42)

    def test_locked_visual_align_rotates_toward_target_and_stops_at_center(self):
        ctrl = TargetVisualAlignController(
            hfov_rad=math.radians(62.0),
            deadband_rad=math.radians(5.0),
            kp=1.35,
            max_angular_speed=0.45,
            min_angular_speed=0.10,
            max_detection_age_s=0.65,
        )
        # Target at left edge cx=0.12 -> e_yaw ~ +23.5 deg (+0.41 rad)
        ctrl.record_detection(cx=0.12, now_s=10.0, odom_yaw=0.50)

        # Immediately: rotate left (+w), v=0.0
        ovr, vx, wz, reason = ctrl.compute_command(2, 10.05, 0.50, 0.50, -0.40)
        self.assertTrue(ovr)
        self.assertEqual(vx, 0.0)
        self.assertGreater(wz, 0.0)
        self.assertLessEqual(wz, 0.45)
        self.assertEqual(reason, "target_visual_align_rotate")

        # Robot rotates +0.36 rad between frames -> remaining error ~ 2.9 deg <= 5 deg deadband
        ovr2, vx2, wz2, reason2 = ctrl.compute_command(2, 10.20, 0.86, 0.35, 0.80)
        self.assertTrue(ovr2)
        self.assertAlmostEqual(vx2, 0.35)
        self.assertEqual(wz2, 0.0)  # Immediately brake rotation to prevent overshoot!
        self.assertEqual(reason2, "target_visual_align_centered")

    def test_stale_detection_or_non_locked_releases_override(self):
        ctrl = TargetVisualAlignController(max_detection_age_s=0.65)
        ctrl.record_detection(cx=0.15, now_s=10.0, odom_yaw=0.0)
        # Non-locked state -> pass-through
        ovr, vx, wz, reason = ctrl.compute_command(1, 10.1, 0.0, 0.4, -0.2)
        self.assertFalse(ovr)
        self.assertIsNone(reason)
        # Stale detection -> pass-through
        ovr2, vx2, wz2, reason2 = ctrl.compute_command(2, 11.0, 0.0, 0.4, -0.2)
        self.assertFalse(ovr2)
        self.assertIsNone(reason2)


if __name__ == "__main__":
    unittest.main()
