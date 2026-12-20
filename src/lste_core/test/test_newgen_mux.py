"""Run with ROS Noetic sourced. Exercises the actual contract + filter chain."""
import json
import threading
import unittest
from unittest.mock import Mock, patch

from std_msgs.msg import String
import lste_cmd_vel_mux_node as mux
from lste_cmd_vel_visual_align import TargetVisualAlignController


def fixture():
    m = mux.CmdVelMuxNode.__new__(mux.CmdVelMuxNode)
    m.lock = threading.Lock()
    m.mode, m.lste_state = "teb", 2
    m.teb_forward_only = m.target_visual_align_enabled = True
    m.parallax_direction = m.check_ownership = True
    m.task_done = m.navigation_hold = m.hard_reset_hold = False
    m.teb_contract_last_transaction_id = m.teb_contract_last_sequence = 0
    m.teb_contract_rejection_count = m.teb_reverse_clamp_count = 0
    m.teb_angular_deadband, m.teb_angular_sign_switch_threshold = .02, .12
    m.teb_filter_events, m.teb_micro_hold_limit = 0, 4
    m.reset_teb_filter()
    m.visual_align = TargetVisualAlignController()
    m.visual_align.record_detection(.5, 1.)
    m.scan_forward_min, m.governor_min_gap = .15, .30
    m.governor_max_speed, m.governor_decel = .6, 1.
    m.publish_status = Mock()
    m.output_pub = Mock()
    return m


def replay(m, payload):
    with patch.object(mux.rospy, "get_time", return_value=1.2), patch.object(
            mux.rospy, "logwarn_throttle"), patch.object(mux.rospy, "loginfo_throttle"):
        m.on_teb_command_contract(String(data=json.dumps(payload)))
    return m.publish_status.call_args.kwargs


class CommandTest(unittest.TestCase):
    def setUp(self):
        self.m = fixture()
        self.data = dict(event="teb_command", command_sequence=2836, active_action=True,
                         active_intent_source="target_parallax", route_ownership="observation",
                         linear_x=-.00103, angular_z=.9461, planner_action_generation=35,
                         active_action_generation=35, work_item_id=5, attempt_id=8)
        for prefix in ("", "active_action_", "planner_"):
            for k, v in dict(route_id=18, transaction_id=84, map_epoch=212).items():
                self.data[prefix+k] = v

    def test_103800(self):
        status = replay(self.m, self.data)
        self.assertEqual(status["filter_reason"], "forward_only_reverse_clamp")
        self.assertEqual(status["command_identity"]["visual_request"][1], 0)
        self.assertEqual(status["output_command"].linear.x, 0.)
        self.assertEqual(status["output_command"].angular.z, .9461)

    def test_incoming_other_box(self):
        self.m.visual_align.record_detection(.95, 1.)
        self.assertEqual(replay(self.m, self.data)["output_command"].angular.z, .9461)

    def test_040327_translation_with_off_axis_detection(self):
        self.m.visual_align.record_detection(.90, 1.)
        self.m.scan_forward_min = 2.
        result = replay(self.m, dict(self.data, linear_x=.7, angular_z=-.018))
        self.assertAlmostEqual(result["output_command"].linear.x, .40)
        self.assertEqual(result["command_identity"]["visual_request"][0], 0.)
        self.assertEqual(result["governor_reason"], "governor_limited")

    def test_replay_angular_only_and_disabled(self):
        for enabled, linear, heading in ((False, True, 0.), (True, False, .9461)):
            m = fixture()
            m.parallax_direction, m.parallax_linear = enabled, linear
            self.assertEqual(replay(m, self.data)["output_command"].angular.z, heading)
        m = fixture()
        m.parallax_linear = False
        m.scan_forward_min = 2.
        m.visual_align.record_detection(.9, 1.)
        s = replay(m, dict(self.data, linear_x=.7, angular_z=-.018))
        self.assertEqual(s["output_command"].linear.x, 0.)

    def test_generation_regression_with_higher_sequence(self):
        replay(self.m, self.data)
        s = replay(self.m, dict(self.data, command_sequence=2837,
                                active_action_generation=34, planner_action_generation=34))
        self.assertEqual(s["block_reason"], "stale_action_generation")

    def test_uninstalled_stop_cannot_be_turned_into_visual_rotation(self):
        self.m.visual_align.record_detection(.9, 1.)
        s = replay(self.m, dict(self.data, active_action=False, angular_z=0., linear_x=0.))
        self.assertEqual(s["output_command"].angular.z, 0.)
        self.assertEqual(self.m.teb_contract_last_transaction_id, 0)

    def test_old_frame(self):
        self.m.visual_align.record_detection(.95, 0.)
        s = replay(self.m, self.data)
        self.assertNotIn("visual_request", s["command_identity"])
        self.assertEqual(s["output_command"].angular.z, .9461)

    def test_near_obstacle(self):
        self.data["linear_x"] = .3
        self.assertEqual(replay(self.m, self.data)["output_command"].linear.x, 0.)

    def test_stop(self):
        for gate in ("task_done", "navigation_hold", "hard_reset_hold"):
            m = fixture()
            setattr(m, gate, True)
            self.assertFalse(replay(m, self.data)["active"])
            m.output_pub.publish.assert_not_called()

    def test_wrong_owner(self):
        for invalid, reason in [
                (dict(attempt_id=0), "missing_observation_attempt_id"),
                (dict(route_ownership="graph", active_intent_source="global_slam_frontier"),
                 "missing_graph_transaction_id"),
                (dict(planner_action_generation=34), "action_generation_mismatch")]:
            s = replay(self.m, dict(self.data, **invalid))
            self.assertEqual(s["block_reason"], reason)
            self.assertEqual(s["output_command"].angular.z, 0.)

    def test_084008_old_and_uninstalled(self):
        replay(self.m, self.data)
        s = replay(self.m, self.data)
        self.assertEqual(s["block_reason"], "stale_command_transaction")
        self.assertEqual(s["command_identity"]["last_valid_output"]["angular_z"], .9461)
        replay(self.m, dict(self.data, planner_transaction_id=0, transaction_id=85,
                            angular_z=0., linear_x=0.))
        self.assertTrue(replay(self.m, dict(self.data, command_sequence=2837))["active"])

    def test_terminal_grant_exact_match_and_expiry(self):
        from types import SimpleNamespace as NS
        from newgen_alignment import terminal_grant
        from lste_cmd_vel_visual_align import alignment_authorized
        b = dict(active=True, active_target_track_id="cup", active_route_id=18,
                 active_intent_source="target_follow", active_action_generation=35,
                 active_action_lifecycle_transaction_id=84, active_route_map_epoch=212,
                 active_goal_transaction_id=5)
        manager = NS(successor=NS(bridge=b), target_track_id="cup", goal_command_id=5,
                     target_terminal_observation_bridge_ready=lambda: True,
                     target_follow_confirmed=True, task_done_published=False,
                     navigation_hold_active=False, target_detection_is_close=lambda d: True,
                     target_detection_for_track=lambda msg: msg.target_dets[0])
        msg = NS(header=NS(stamp=NS(to_sec=lambda: 1.)), target_dets=[NS(cx=.85)])
        g = terminal_grant(manager, msg, 1.1)
        self.assertTrue(g["authorized"])
        data = dict(self.data, decision="pass_through", active_intent_source="target_follow",
                    active_goal_transaction_id=5, active_target_track_id="cup", linear_x=.2)
        self.assertFalse(alignment_authorized(g, data, 1.8, .2, .1))
        self.assertFalse(alignment_authorized(g, data, 1.2, 0., 0.))
        for field in ("active_action_generation", "active_goal_transaction_id",
                      "active_action_route_id", "active_action_transaction_id",
                      "active_action_map_epoch", "active_target_track_id"):
            self.assertFalse(alignment_authorized(g, dict(data, **{field: 99}), 1.2, .2, .1))
        self.m.alignment_grant, self.m.explicit_alignment, self.m.odom_yaw = {}, True, 0.
        self.m.on_alignment_grant(String(data=json.dumps(g)))
        result = replay(self.m, data)
        self.assertEqual(result["command_identity"]["direction_owner"], "terminal")
        self.assertLess(result["output_command"].angular.z, 0.)
        msg.target_dets.append(NS(cx=.05))
        self.assertFalse(terminal_grant(manager, msg, 1.2)["authorized"])
        msg.target_dets.pop()
        msg.header.stamp.to_sec = lambda: 3.15
        self.assertFalse(terminal_grant(manager, msg, 3.2)["authorized"])

    def test_exploration_and_approach_keep_navigation_authority(self):
        for action in ("global_slam_frontier", "target_follow", "target_parallax"):
            m = fixture()
            m.explicit_alignment, m.alignment_grant = True, {}
            result = replay(m, dict(self.data, active_intent_source=action))
            self.assertEqual(result["output_command"].angular.z, .9461)
