"""Deterministic ROS-clock tests for A2-A5. No ROS master needed."""
import math
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

from newgen_progress import Progress
from newgen_successor import Successor
from newgen_resync import Resync
from newgen_parallax import geometry, start_view, exit_view, finish_view


def ray(x, y):
    length = math.hypot(3.-x, y)
    return ((x, y), ((3.-x)/length, -y/length))


class RecoveryTest(unittest.TestCase):
    def test_geometry(self):
        a = ray(0, 0)
        self.assertFalse(geometry(a, [a]*12)["stable"])
        self.assertFalse(geometry(a, [((0, 0), (0, 1))])["stable"])
        self.assertTrue(geometry(a, [ray(.2, .2), ray(.4, .4)])["stable"])

    def test_revisiting_two_origins_is_not_a_third_measurement(self):
        a, b = ray(0., 0.), ray(.3, .4)
        self.assertFalse(geometry(a, [b, a, b, a, b])["stable"])

    def test_reset_forgets_receipts_votes_and_work_item_retries(self):
        from goal_manager_runtime_state import reset_search_monitors
        from teb_goal_bridge_state import _initialize_action_state
        m = NS()
        reset_search_monitors(m)
        m.successor.receipt = 302
        m.mission_progress.permit(5)
        m.certified_portals.add(3)
        m.resolved_places.add((1, 7))
        reset_search_monitors(m)
        self.assertFalse(m.certified_portals or m.resolved_places or m.mission_progress.retries)
        self.assertIsNone(m.successor.receipt)
        b = NS()
        _initialize_action_state(b)
        b.motion_progress.permit(5)
        b.resync.cancelled = (17, 2)
        _initialize_action_state(b)
        self.assertFalse(b.motion_progress.retries)
        self.assertIsNone(b.resync.cancelled)

    def test_occlusion_waits_for_release(self):
        m = NS(target_ray_history=[ray(0, 0)], target_track_id="cup",
               target_observation_epoch=3, target_parallax_active_side="left",
               target_last_seen=0., target_goal_reached_radius=.4,
               target_parallax_goal=object(), goal_robot_distance=lambda _: .2,
               target_parallax_attempts=1, target_parallax_failed_sides=[],
               publish_goal_arbitration=Mock(), publish_target_terminal_observation_intent=Mock(return_value=True))
        start_view(m, 0.)
        self.assertFalse(exit_view(m, .1))
        self.assertFalse(exit_view(m, 1.))
        self.assertTrue(exit_view(m, 2.))
        self.assertIsNotNone(m.target_parallax_goal)
        self.assertTrue(exit_view(m, 3.))
        m.publish_target_terminal_observation_intent.assert_called_once()
        finish_view(m)
        self.assertEqual(m.target_parallax_failed_sides, ["left"])
        self.assertFalse(m.target_parallax_completed)

    def test_repeated_inputs(self):
        w = Successor()
        stages = []
        for t in range(61):
            w.observe_frontier(dict(event="gp_branch_wait_superseded"))
            stages.append(w.due(t))
        self.assertEqual([i for i, v in enumerate(stages) if v], [2, 5, 10, 20, 40])

    def test_000917_011015(self):
        w = Successor()
        w.observe_frontier(dict(event="gp_branch_wait_superseded"))
        m = NS(target_terminal_observation_bridge_ready=lambda: True, latest_state_msg=NS(state=0),
               frontier_replan_pending_id=0, latest_global_frontier_goal=None)
        self.assertEqual(w.classify(m)[0], "no_safe_projection")
        m.latest_state_msg.state, m.target_track_id = 2, "cup"
        self.assertEqual(w.classify(m)[0], "locked_without_execution")
        w.bridge = {"active": True}
        self.assertIsNone(w.classify(m)[0])

    def test_progress(self):
        p = Progress()
        def update(t, score, hold=False):
            return p.update(t, 73, "turn", dict(angle=(score, .05)), paused=hold)
        for i in range(31):
            self.assertIsNone(update(i, -.1*(31-i)))
        self.assertIsNone(update(50, 0., True))
        self.assertIsNone(update(51, -.1))
        self.assertEqual(update(52, -.15)["stage"], 1)
        self.assertEqual(update(55, -.1)["stage"], 2)
        self.assertEqual([p.permit(73) for _ in range(4)], [True, True, False, False])

    def test_resync(self):
        c = dict(lifecycle_transaction_id=80, route_id=26, generation=53,
                 transaction_id=34, map_epoch=308, priority=2)
        b = NS(active_action_contract=c, action_active=True, navigation_hold=False,
               latest_route_id=26, action_generation=53, latest_route_map_epoch=308,
               latest_goal_transaction_id=34, latest_graph_transaction_id=0,
               _canonical_lifecycle_transaction_id=lambda: 80,
               active_intent_priority=2, _request_persistent_target_locked=Mock(),
               publish_bridge_status=Mock(), _latch_target_failure_locked=Mock(return_value=True))
        r = Resync()
        for i in range(12):
            r.latest = dict(command_identity=dict(active_action_transaction_id=80,
                active_action_route_id=26, active_action_generation=53 if i else 52,
                active_action_map_epoch=308, active_goal_transaction_id=34, identity_mismatch=True))
            r.tick(b, i)
        self.assertEqual(b._request_persistent_target_locked.call_count, 2)
        b._latch_target_failure_locked.assert_called_once()

    def test_old_and_repeated_release(self):
        from test_target_terminal_bridge_handoff import BridgeAckFixture, message
        m = BridgeAckFixture()
        m.successor = Successor()
        m.release_intent = dict(lifecycle_transaction_id=81, target_epoch=4, target_track_id="cup:2")
        ack = dict(m.release_intent, transaction_id=7, controller_lease="released",
                   event="target_terminal_observation_released")
        for bad in (dict(transaction_id=6), dict(target_epoch=3), dict(target_track_id="cup:1"),
                    dict(lifecycle_transaction_id=80), dict(controller_lease="pending")):
            m.apply_teb_bridge_status(message(dict(ack, **bad)))
        self.assertEqual(m.target_terminal_observation_ack_transaction, 0)
        m.apply_teb_bridge_status(message(ack))
        m.apply_teb_bridge_status(message(ack))
        self.assertEqual(m.target_terminal_observation_ack_transaction, 7)
        self.assertEqual(len(m.events), 1)

    def test_two_unreachable_viewpoints(self):
        from test_target_parallax_policy import ParallaxFixture
        m = ParallaxFixture()
        m.newgen_a2 = True
        m.validate_target_route = Mock(return_value=False)
        for t in range(10):
            self.assertIsNone(m._target_parallax_observation_goal(t))
        self.assertEqual(m.validate_target_route.call_count, 2)
        self.assertEqual(m.target_parallax_failed_sides, ["left", "right"])
        self.assertTrue(m.target_parallax_completed)

    def test_early_geometry_exit(self):
        m = NS(target_ray_history=[ray(0, 0)], target_track_id="cup",
               target_observation_epoch=3, target_parallax_active_side="left",
               target_last_seen=0., target_goal_reached_radius=.4,
               target_parallax_goal=object(), goal_robot_distance=lambda _: .75,
               target_parallax_attempts=1, target_parallax_failed_sides=[],
               target_follow_confirmed=True, publish_goal_arbitration=Mock(),
               publish_target_terminal_observation_intent=Mock(return_value=True))
        start_view(m, 0.)
        self.assertFalse(exit_view(m, .2))
        m.target_observation_epoch = 4
        m.target_ray_history = [ray(.2, .2)]
        self.assertFalse(exit_view(m, .5))
        m.target_observation_epoch = 5
        m.target_ray_history = [ray(.4, .4)] * 6
        self.assertFalse(exit_view(m, 2.))
        m.target_last_seen = 2.
        self.assertTrue(exit_view(m, 2.2))
        self.assertEqual(m.parallax_view["release"], "geometry_ready")
        self.assertIsNotNone(m.target_parallax_goal)
        finish_view(m)
        self.assertTrue(m.target_parallax_completed)

    def test_release_timeout_no_dual_dispatch(self):
        w = Successor()
        intent = dict(event="target_terminal_observation", transaction_id=44,
                      lifecycle_transaction_id=76)
        m = NS(latest_pose=NS(x=0, y=0), controller_mode="teb", goal_command_id=44,
               target_terminal_observation_bridge_ready=lambda: False, release_intent=intent,
               _canonical_lifecycle_transaction_id=lambda: 76, target_follow_confirmed=False,
               parallax_view=None, pub_goal_command=Mock(), frontier_replan_pending_id=0,
               global_frontier_enabled=True, navigation_hold_active=False,
               publish_goal_arbitration=Mock(), request_global_frontier_replan=Mock(),
               set_navigation_hold=Mock())
        for t in (0., 2., 5., 10., 20., 40.):
            w.tick(m, t)
        m.pub_goal_command.publish.assert_called_once()
        m.request_global_frontier_replan.assert_not_called()
        m.set_navigation_hold.assert_called_once_with(True, "unconfirmed_controller_release")

    def test_exhaustion_is_not_success(self):
        w = Successor()
        w.observe_frontier(dict(event="frontier_exhausted"))
        m = NS(latest_pose=NS(x=0, y=0), controller_mode="teb", goal_command_id=2,
               latest_state_msg=NS(state=0), target_terminal_observation_bridge_ready=lambda: True,
               target_follow_confirmed=False, parallax_view=None, frontier_replan_pending_id=0,
               global_frontier_enabled=True, navigation_hold_active=False,
               publish_goal_arbitration=Mock(), request_global_frontier_replan=Mock())
        for t in range(60):
            w.tick(m, t)
        self.assertEqual(m.publish_goal_arbitration.call_args.kwargs["recovery"], "report_exhaustion")
        m.request_global_frontier_replan.assert_not_called()

    def test_return_to_source_does_not_trigger_gm_replan(self):
        w = Successor()
        w.observe_frontier(dict(event="gp_branch_waiting",
            portal_authentication=dict(active_branch_id=15, branches=[
                dict(branch_id=15, state="returning", gate_xy=[11.438, -6.395],
                     destination_xy=[9.039, -6.451])])))
        w.bridge = {"active": False}
        m = NS(latest_pose=NS(x=9.925, y=-6.527), controller_mode="teb", goal_command_id=20,
               target_terminal_observation_bridge_ready=lambda: True, target_follow_confirmed=False,
               parallax_view=None, frontier_replan_pending_id=0, global_frontier_enabled=True,
               navigation_hold_active=False, publish_goal_arbitration=Mock(),
               request_global_frontier_replan=Mock())
        for t in (0., 2., 5., 10., 20., 40.):
            w.tick(m, t)
        m.request_global_frontier_replan.assert_not_called()
        self.assertEqual(w.classify(m)[0], "portal_returning")

    def test_idle_retry_requires_current_planner_receipt(self):
        w = Successor()
        w.bridge = dict(active=False)
        w.observe_frontier(dict(event="gp_branch_wait_superseded"))
        m = NS(latest_pose=NS(x=7.18, y=1.87), controller_mode="teb", goal_command_id=19,
               target_terminal_observation_bridge_ready=lambda: True, target_follow_confirmed=False,
               parallax_view=None, frontier_replan_pending_id=0, global_frontier_enabled=True,
               latest_state_msg=None, navigation_hold_active=False, latest_global_frontier_goal=None,
               publish_goal_arbitration=Mock(), request_global_frontier_replan=Mock(side_effect=[1, 2]))
        for t in (0., 2., 5.):
            w.tick(m, t)
        m.frontier_replan_pending_id, m.frontier_replan_ready_id = 1, 0
        ack = dict(event="replan_acknowledged", reason="successor_no_safe_projection",
                   replan_request_id=1, lifecycle_transaction_id=302)
        w.observe_frontier(dict(ack, replan_request_id=7))
        self.assertIsNone(w.receipt)
        w.observe_frontier(ack)
        w.observe_frontier(dict(ack, lifecycle_transaction_id=301))
        for t in (10., 20., 40., 120.):
            w.tick(m, t)
        self.assertEqual(m.request_global_frontier_replan.call_count, 2)
        m.request_global_frontier_replan.assert_called_with(
            "successor_replan_pending", force_region_recovery=True,
            retry_of_replan=1, retry_planner_lifecycle=302)

    def test_idle_retry_cannot_promote_stale_or_future_lifecycle(self):
        import json
        from unittest.mock import patch
        from global_frontier_lifecycle import GlobalFrontierLifecycleMixin as GF
        from lifecycle_manager import EventType
        node = GF()
        node.pending_replan_request_id = 1
        node.pending_replan_reason = "successor_no_safe_projection"
        node.lifecycle_manager = Mock(current_transaction_id=302)
        node.publish_status = Mock()
        data = dict(event="replan_request", request_id=2, retry_of_replan=1,
                    reason="successor_replan_pending", lifecycle_transaction_id=301,
                    force_region_recovery=True, retry_planner_lifecycle=302)
        with patch("global_frontier_lifecycle.GlobalFrontierEventCallbacksMixin.apply_replan_request") as apply:
            for wrong in ({"retry_planner_lifecycle": 301}, {"retry_planner_lifecycle": 303},
                          {"retry_of_replan": 0}, {"request_id": 1}):
                msg = NS(data=json.dumps(dict(data, **wrong)))
                node._apply_replan_request_event(msg)
            apply.assert_not_called()
            node.lifecycle_manager.begin_transaction.assert_not_called()
            msg = NS(data=json.dumps(data))
            self.assertIsNone(node._transaction_id_from_message(msg, EventType.REPLAN_REQUESTED))
            node._apply_replan_request_event(msg)
            apply.assert_called_once_with(node, msg)
            node.lifecycle_manager.current_transaction_id = 303
            node._apply_replan_request_event(msg)
            self.assertEqual(apply.call_count, 1)
            node.lifecycle_manager.begin_transaction.assert_called_once()

    def test_replan_rechecked_at_lifecycle_boundary(self):
        import json
        from global_frontier_lifecycle import GlobalFrontierLifecycleMixin
        node = NS(active_portal_authentication=lambda: object(), lifecycle_manager=Mock(),
                  publish_status=Mock())
        message = NS(data=json.dumps(dict(event="replan_request", request_id=7,
                                         reason="successor_projection_pending")))
        GlobalFrontierLifecycleMixin._apply_replan_request_event(node, message)
        node.lifecycle_manager.begin_transaction.assert_not_called()
        self.assertEqual(node.publish_status.call_args.args[0], "successor_replan_deferred")
