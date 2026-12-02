#!/usr/bin/env python3
"""Unit tests for Q1 (origin return), Q2 (early commit), Q3 (WI Open-TSP), and Q5 (LOCKED preempt)."""

import math
import types
import unittest

from global_frontier_wi_ordering import order_local_work_items_open_tsp
from goal_manager_target_follow import GoalManagerTargetFollowMixin
from gp_branch_frontier import GPBranchFrontierMixin
from gp_exploration_tree import ExplorationTree


class Q1OriginReturnBranchTest(unittest.TestCase):
    def test_initial_t_junction_marks_south_incoming_branch_as_return(self):
        tree = ExplorationTree(node_radius=2.0, heading_tolerance=0.70, stable_seconds=0.5)
        tree.start_physical_xy = (3.4, 0.0)
        proposals = [
            {"heading": 0.0, "physical_gate": (9.0, 0.0)},         # North (ahead)
            {"heading": math.pi / 2.0, "physical_gate": (7.2, 2.0)},  # West (room)
            {"heading": math.pi, "physical_gate": (5.5, 0.0)},     # South (incoming!)
        ]
        nid = tree.observe((7.2, 0.0), (7.2, 0.0), proposals, now=10.0, stamp=10.0, map_epoch=1)
        by_dir = {round(b["heading"], 2): b for b in tree.branches.values() if b["node_id"] == nid}
        self.assertEqual(by_dir[round(math.pi, 2)]["state"], "return")
        self.assertEqual(by_dir[round(math.pi, 2)]["connection"], "origin_return")
        self.assertEqual(by_dir[0.0]["state"], "pending")
        self.assertEqual(by_dir[round(math.pi / 2.0, 2)]["state"], "pending")

    def test_spawn_at_junction_center_does_not_suppress_south_branch(self):
        tree = ExplorationTree(node_radius=2.0, heading_tolerance=0.70, stable_seconds=0.5)
        proposals = [
            {"heading": 0.0, "physical_gate": (9.0, 0.0)},
            {"heading": math.pi / 2.0, "physical_gate": (7.2, 2.0)},
            {"heading": math.pi, "physical_gate": (5.5, 0.0)},
        ]
        nid = tree.observe((7.2, 0.0), (7.2, 0.0), proposals, now=10.0, stamp=10.0, map_epoch=1)
        for b in tree.branches.values():
            if b["node_id"] == nid:
                self.assertEqual(b["state"], "pending")


class Q2EarlyCommitTest(unittest.TestCase):
    def _make_host(self, score=0.1824, det_conf=0.88, stable_frames=2, neg_count=0, state_name="PASS", subtype=""):
        host = types.SimpleNamespace()
        host.portal_auth_commit_in_place_enabled = True
        host.portal_auth_early_commit_min_score = 0.16
        host.portal_auth_early_commit_min_margin = 0.15
        host.portal_auth_early_commit_min_stable_frames = 2
        host.portal_auth_early_commit_min_detector_conf = 0.60
        host.lste_state_name = state_name
        host.lste_state_subtype = subtype
        room = {
            "semantic_evidence": "stable_detections",
            "stable_frame_count": stable_frames,
            "detector_confidence_score": det_conf,
            "semantic_score": score,
            "negative_instance_count": neg_count,
        }
        host.gp_observation_tree = types.SimpleNamespace(
            junctions={2: {"rooms": {4: room}}},
            evaluate_room=lambda r: dict(r),
        )
        host._should_commit_in_place = GPBranchFrontierMixin._should_commit_in_place.__get__(host)
        task = types.SimpleNamespace(has_pending_other_than=lambda bid: True)
        auth = types.SimpleNamespace(node_id=2, branch_id=4, state="inside")
        return host, task, auth

    def test_calibrated_positive_score_triggers_early_commit(self):
        host, task, auth = self._make_host(score=0.1824, det_conf=0.88, stable_frames=2, neg_count=0)
        ok, reason, _ = host._should_commit_in_place(task, auth)
        self.assertTrue(ok)
        self.assertEqual(reason, "high_positive_early_commit")

    def test_negative_cue_blocks_early_commit(self):
        host, task, auth = self._make_host(score=0.35, det_conf=0.90, stable_frames=3, neg_count=1, state_name="SUSPICIOUS", subtype="Sus-B")
        ok, reason, _ = host._should_commit_in_place(task, auth)
        self.assertFalse(ok)
        self.assertIsNone(reason)

    def test_sus_b_with_positive_score_triggers_early_commit(self):
        host, task, auth = self._make_host(score=0.08, det_conf=0.55, stable_frames=1, neg_count=0, state_name="SUSPICIOUS", subtype="Sus-B")
        ok, reason, _ = host._should_commit_in_place(task, auth)
        self.assertTrue(ok)
        self.assertEqual(reason, "high_positive_early_commit")


class Q3OpenTspOrderingTest(unittest.TestCase):
    def test_sw_room_wi_ordering_eliminates_cross_room_zigzag(self):
        # Robot enters near (6.45, 3.47) facing north-west; corners around the 5m room
        robot_xy = (6.45, 3.47)
        robot_yaw = math.radians(100.0)
        cands = [
            (101, 2.20, 5.19, 1),  # NW far
            (102, 6.77, 4.20, 1),  # NE near
            (103, 5.65, 2.05, 1),  # SE near
            (104, 2.25, 3.45, 1),  # SW far
        ]
        ordered = order_local_work_items_open_tsp(robot_xy, robot_yaw, cands)
        # First point must be one of the near east-side WIs (102 or 103), not far NW (101)
        self.assertIn(ordered[0], (102, 103))
        self.assertEqual(len(ordered), 4)
        # Total tour length must be strictly shorter than the zigzag 101->102->103->104
        by_id = {c[0]: (c[1], c[2]) for c in cands}
        def tour_len(seq):
            pts = [robot_xy] + [by_id[i] for i in seq]
            return sum(math.hypot(pts[k+1][0]-pts[k][0], pts[k+1][1]-pts[k][1]) for k in range(len(pts)-1))
        self.assertLess(tour_len(ordered), tour_len([101, 102, 103, 104]))


class Q5LockedPreemptTest(unittest.TestCase):
    def test_locked_state_preempts_residual_parallax_goal(self):
        host = types.SimpleNamespace()
        host.target_blocked = False
        host.target_follow_confirmed = False
        host.target_parallax_goal = object()
        host.target_parallax_active_side = "left"
        host.target_parallax_completed = False
        host.target_reacquire_goal = object()
        host.target_reacquire_started = 100.0
        host.target_route_continuity_deferred = False
        host.target_track_id = "cup_1"
        host.target_last_seen = 200.0
        host.latest_state_msg = types.SimpleNamespace(state=2)
        events = []
        host.publish_goal_arbitration = lambda ev, **kw: events.append(ev)
        host._resolve_target_follow_preconditions = GoalManagerTargetFollowMixin._resolve_target_follow_preconditions.__get__(host)
        handled, goal = host._resolve_target_follow_preconditions(200.2)
        self.assertFalse(handled)
        self.assertIsNone(goal)
        self.assertTrue(host.target_follow_confirmed)
        self.assertIsNone(host.target_parallax_goal)
        self.assertIsNone(host.target_reacquire_goal)
        self.assertIn("target_locked_preempted_auxiliary_route", events)


if __name__ == "__main__":
    unittest.main()
