"""Regression tests for the detector-to-target-track confirmation boundary."""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

# The policy module imports ROS only for logging/time. Keep this test pure.
sys.modules.setdefault(
    "rospy",
    SimpleNamespace(
        loginfo=lambda *args, **kwargs: None,
        loginfo_throttle=lambda *args, **kwargs: None,
        logwarn=lambda *args, **kwargs: None,
        logwarn_throttle=lambda *args, **kwargs: None,
    ),
)

import goal_manager_detection as detection_policy  # noqa: E402

_apply_confirmation_policy = detection_policy._apply_confirmation_policy


class ConfirmationManager:
    def __init__(self):
        self.target_candidate_hits = 2
        self.target_follow_confirm_hits = 2
        self.target_follow_weak_confirm_hits = 5
        self.target_follow_weak_min_average_score = 0.24
        self.target_candidate_viewpoint_diverse = True
        self.target_candidate_viewpoint_translation = 0.3
        self.target_candidate_viewpoint_yaw_delta = 0.0
        self.target_ray_history = [
            ((0.0, 0.0), (1.0, 0.0)),
            ((0.0, 1.0), (1.0, -0.2)),
            ((0.3, 0.0), (0.98, 0.20)),
        ]
        self.target_done_min_score = 0.4
        self.target_bbox_alpha = 0.35
        self.target_heading_alpha = 0.3
        self.target_max_heading_step = 0.4
        self.target_track_id = "yellow_cup:yellow cup:1"
        self.target_follow_confirmed = False
        self.target_reinspection_pending = False
        self.target_last_seen = None
        self.target_execution_state = "TARGET_CANDIDATE"
        self.target_direct_close_hold_reported = False
        self.target_completed_segments = 0
        self.navigation_hold_active = False
        self.target_terminal_reobserve_pending = False
        self.target_observation_hold_until = 0.0
        self.target_follow_confirm_window = 20.0
        self.events = []

    def publish_goal_arbitration(self, event, **fields):
        self.events.append((event, fields))

    def set_navigation_hold(self, active, _reason):
        self.navigation_hold_active = bool(active)

    def target_detection_is_close(self, _det):
        return False


class TargetConfirmationPolicyTest(unittest.TestCase):
    def setUp(self):
        # The policy is ROS-free apart from diagnostic logging. Keep these
        # unit tests independent of a running roscore and test ordering.
        detection_policy.rospy = SimpleNamespace(
            loginfo=lambda *args, **kwargs: None,
            loginfo_throttle=lambda *args, **kwargs: None,
            logwarn=lambda *args, **kwargs: None,
            logwarn_throttle=lambda *args, **kwargs: None,
        )

    def test_weak_candidate_waits_for_redundant_evidence(self):
        manager = ConfirmationManager()
        detection = SimpleNamespace(
            score=0.31,
            w=0.025,
            h=0.024,
            cx=0.5,
            cy=0.5,
        )
        evidence = SimpleNamespace(
            det=detection,
            score=0.31,
            box_size=0.025,
            now=4.0,
            image_stamp_seconds=3.9,
            center_delta=0.1,
            candidate_average_score=0.30,
        )

        _apply_confirmation_policy(manager, evidence)

        self.assertFalse(manager.target_follow_confirmed)
        self.assertEqual(manager.events, [])

    def test_consistent_weak_candidate_confirms_after_translation_and_five_hits(self):
        manager = ConfirmationManager()
        manager.target_candidate_hits = 5
        detection = SimpleNamespace(
            score=0.31,
            w=0.025,
            h=0.024,
            cx=0.5,
            cy=0.5,
        )
        evidence = SimpleNamespace(
            det=detection,
            score=0.31,
            box_size=0.025,
            now=4.0,
            image_stamp_seconds=3.9,
            center_delta=0.1,
            candidate_average_score=0.30,
        )

        _apply_confirmation_policy(manager, evidence)

        self.assertTrue(manager.target_follow_confirmed)
        self.assertEqual(
            [event for event, _fields in manager.events],
            ["target_follow_confirmed"],
        )


    def test_close_pass_confirms_with_unlagged_camera_rays(self):
        import math
        from target_ray_hypothesis import estimate_target_point

        target_xy = (45.88, 23.66)
        poses = [
            (43.78, 21.37),
            (44.00, 21.42),
            (44.35, 21.49),
            (44.48, 21.53),
            (44.82, 21.63),
            (44.93, 21.67),
        ]
        scores = [0.72, 0.25, 0.36, 0.90, 0.44, 0.78]

        class PassManager(ConfirmationManager):
            def __init__(self):
                super().__init__()
                self.target_candidate_hits = 0
                self.target_ray_history = []
                self.target_follow_confirm_hits = 2
                self.target_follow_min_score = 0.20
                self.target_follow_min_box_size = 0.01
                self.target_done_min_score = 0.40
                self.target_candidate_last_seen = None
                self.target_last_seen = None
                self.target_last_detection_stamp = None
                self.target_candidate_source_stamp = None
                self.target_candidate_anchor_cx = None
                self.target_candidate_anchor_cy = None
                self.target_candidate_viewpoint_anchor_odom = None
                self.target_candidate_viewpoint_anchor_yaw = None
                self.target_candidate_viewpoint_translation = 0.0
                self.target_candidate_viewpoint_yaw_delta = 0.0
                self.target_candidate_viewpoint_diverse = False
                self.target_candidate_score_sum = 0.0
                self.target_observation_epoch = 0
                self.target_blocked = False
                self.target_track_label = ""
                self.target_track_sequence = 0
                self.target_track_id = ""
                self.current_task_id = "real_lab"
                self.target_candidate_room_claim_requested = False
                self.target_observation_gate = None
                self.target_approach_transaction = None
                self.target_filtered_cx = None
                self.target_filtered_cy = None
                self.target_filtered_heading = None
                self.target_last_heading = None
                self.target_last_heading_source_stamp = None
                self.target_last_observation_odom = None
                self.target_hypothesis_xy = None
                self.target_hypothesis_residual = None
                self.target_hypothesis_ray_count = 0
                self.latest_pose = SimpleNamespace(x=poses[0][0], y=poses[0][1], theta=0.2)

            @staticmethod
            def clone_detection(det):
                return SimpleNamespace(**vars(det))

            def det_origin_world(self, _stamp=None):
                return (float(self.latest_pose.x), float(self.latest_pose.y))

            def det_heading_world(self, det, _stamp=None):
                base_angle = math.atan2(
                    target_xy[1] - float(self.latest_pose.y),
                    target_xy[0] - float(self.latest_pose.x),
                )
                return base_angle + (0.5 - float(det.cx)) * 0.8

        manager = PassManager()
        for idx, ((px, py), sc) in enumerate(zip(poses, scores), start=1):
            manager.latest_pose = SimpleNamespace(x=px, y=py, theta=0.25)
            det = SimpleNamespace(
                label="yellow cup", score=sc, w=0.03, h=0.03, cx=0.5, cy=0.5,
            )
            msg = SimpleNamespace(
                header=SimpleNamespace(
                    stamp=SimpleNamespace(secs=1510 + idx, nsecs=0, to_sec=lambda s=1510 + idx: float(s)), seq=idx
                )
            )
            ev = detection_policy._record_candidate(
                manager, msg, det, sc, 0.03, float(idx) * 0.5,
            )
            self.assertIsNotNone(ev)
            self.assertTrue(detection_policy._update_target_heading(manager, ev))
            _apply_confirmation_policy(manager, ev)

        estimate = estimate_target_point(manager.target_ray_history)
        self.assertIsNotNone(estimate)
        self.assertLess(math.hypot(estimate.point_xy[0] - target_xy[0],
                                   estimate.point_xy[1] - target_xy[1]), 0.1)
        self.assertTrue(manager.target_follow_confirmed)

if __name__ == "__main__":
    unittest.main()
