#!/usr/bin/env python3
"""Unit tests for Stage B1-B4 (prefetch, arc turns, evidence dwell, along-route parallax)."""
import math
import os
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from global_frontier_pass_policy import evaluate_place_pass_policy
import newgen_parallax
from teb_turn_supervisor_control import TebTurnSupervisorControlMixin
from geometry_msgs.msg import Twist


def _wall_backed_support():
    # Occupied wall at row 12 behind unknown patch at rows 9..11, free at rows 0..7
    known_free = np.zeros((16, 16), dtype=bool)
    known_free[:8, :] = True
    unknown = np.zeros((16, 16), dtype=bool)
    unknown[8:12, :] = True
    occupied = np.zeros((16, 16), dtype=bool)
    occupied[12:, :] = True
    sup = NS(
        frontier_cells=[(7, c) for c in range(6, 10)],
        support_cells=[(9, c) for c in range(6, 10)],
        normal_xy=(0.0, 1.0),
    )
    return sup, known_free, unknown, occupied


class NewgenBTests(unittest.TestCase):
    def test_b3_evidence_driven_exit_only_when_observed_and_wall_backed(self):
        sup, free, unk, occ = _wall_backed_support()
        # With evidence_driven=False -> stays observing until 6.0 s
        p_off = evaluate_place_pass_policy(
            lste_state="PASS", pass_duration_s=1.5, min_pass_seconds=6.0, max_pass_seconds=8.0,
            dfs_stack=(1, 2), place_evidence={"observations": 4, "target_hits": 0, "context_hits": 0},
            supports=[sup], known_free=free, unknown=unk, occupied=occ, resolution=0.1,
            evidence_driven=False,
        )
        self.assertFalse(p_off["fast_exit"])
        self.assertEqual(p_off["mode"], "room_pass_observing")

        # With evidence_driven=True and >=2 obs & >=1.2s & all wall-backed -> exits early
        p_on = evaluate_place_pass_policy(
            lste_state="PASS", pass_duration_s=1.5, min_pass_seconds=6.0, max_pass_seconds=8.0,
            dfs_stack=(1, 2), place_evidence={"observations": 4, "target_hits": 0, "context_hits": 0},
            supports=[sup], known_free=free, unknown=unk, occupied=occ, resolution=0.1,
            evidence_driven=True,
        )
        self.assertTrue(p_on["fast_exit"])
        self.assertEqual(p_on["mode"], "room_pass_evidence_exit")

        # Uncrossed child portal MUST block early exit (nested doorway safety, e.g. env06 B2->B3)
        p_portal = evaluate_place_pass_policy(
            lste_state="PASS", pass_duration_s=2.0, min_pass_seconds=6.0, max_pass_seconds=8.0,
            dfs_stack=(1, 2), place_evidence={"observations": 5, "target_hits": 0, "context_hits": 0},
            supports=[sup], known_free=free, unknown=unk, occupied=occ, resolution=0.1,
            uncrossed_child_portals=[7], evidence_driven=True,
        )
        self.assertFalse(p_portal["fast_exit"])
        self.assertEqual(p_portal["mode"], "corridor_fast_push")

        # Insufficient detector frames must NOT exit early
        p_no_obs = evaluate_place_pass_policy(
            lste_state="PASS", pass_duration_s=2.0, min_pass_seconds=6.0, max_pass_seconds=8.0,
            dfs_stack=(1, 2), place_evidence={"observations": 1, "target_hits": 0, "context_hits": 0},
            supports=[sup], known_free=free, unknown=unk, occupied=occ, resolution=0.1,
            evidence_driven=True,
        )
        self.assertFalse(p_no_obs["fast_exit"])

        # Empty supports or root place (len(dfs_stack) <= 1) must NOT trigger vacuous evidence exit
        p_empty = evaluate_place_pass_policy(
            lste_state="PASS", pass_duration_s=2.0, min_pass_seconds=6.0, max_pass_seconds=8.0,
            dfs_stack=(1, 2), place_evidence={"observations": 5, "target_hits": 0, "context_hits": 0},
            supports=[], known_free=free, unknown=unk, occupied=occ, resolution=0.1,
            evidence_driven=True,
        )
        self.assertFalse(p_empty["fast_exit"])
        p_root = evaluate_place_pass_policy(
            lste_state="PASS", pass_duration_s=2.0, min_pass_seconds=6.0, max_pass_seconds=8.0,
            dfs_stack=(1,), place_evidence={"observations": 5, "target_hits": 0, "context_hits": 0},
            supports=[sup], known_free=free, unknown=unk, occupied=occ, resolution=0.1,
            evidence_driven=True,
        )
        self.assertFalse(p_root["fast_exit"])

    def test_b4_along_route_parallax_accepts_good_baseline_rejects_rotation_and_mismatch(self):
        # Target at (2.0, 0.0), robot translating laterally along y = -0.3..+0.3
        def ray(ox, oy, tx=2.0, ty=0.0):
            ang = math.atan2(ty - oy, tx - ox)
            return ((ox, oy), (math.cos(ang), math.sin(ang)))

        m_good = NS(
            target_track_id="t1",
            target_along_route_rays=[
                {"track": "t1", "from_tf": True, "ray": ray(0.0, -0.25)},
                {"track": "t1", "from_tf": True, "ray": ray(0.0, 0.0)},
                {"track": "t1", "from_tf": True, "ray": ray(0.0, 0.25)},
            ],
        )
        ev = newgen_parallax.along_route_geometry(m_good)
        self.assertTrue(ev["stable"])
        self.assertGreaterEqual(ev["lateral"], 0.20)

        # Pure rotation (same origin) rejected
        m_rot = NS(
            target_track_id="t1",
            target_along_route_rays=[
                {"track": "t1", "from_tf": True, "ray": ((0.0, 0.0), (1.0, 0.0))},
                {"track": "t1", "from_tf": True, "ray": ((0.0, 0.0), (0.98, 0.19))},
                {"track": "t1", "from_tf": True, "ray": ((0.0, 0.0), (0.95, 0.31))},
            ],
        )
        self.assertFalse(newgen_parallax.along_route_geometry(m_rot)["stable"])

        # Track mismatch / non-TF rays rejected
        m_bad = NS(
            target_track_id="t2",
            target_along_route_rays=m_good.target_along_route_rays,
        )
        self.assertFalse(newgen_parallax.along_route_geometry(m_bad)["stable"])

        m_notf = NS(
            target_track_id="t1",
            target_along_route_rays=[dict(x, from_tf=False) for x in m_good.target_along_route_rays],
        )
        self.assertFalse(newgen_parallax.along_route_geometry(m_notf)["stable"])

    def test_b2_supervisor_arc_motion_on_non_auth_turn_and_in_place_on_auth_turn(self):
        class Dummy(TebTurnSupervisorControlMixin):
            def __init__(self, phase, yaw_err, fwd):
                self.pose = NS(theta=0.0)
                self.turn_target_yaw = yaw_err
                self.yaw_goal_tolerance = 0.35
                self.turn_phase = phase
                self.turn_rotation_cap = 0.0
                self.turn_abs_rotation = 0.0
                self.turn_last_odom_progress_wall = 0.0
                self.turn_no_progress_timeout = 0.0
                self.max_vel_theta = 1.05
                self.acc_lim_theta = 1.75
                self.turn_velocity = 0.3
                from clock_provider import now_for
                self.scan_monotonic = now_for(self)
                self.turn_scan_timeout = 0.5
                self.scan_forward_min = fwd
                self.latest_planner_command = Twist()
                self.released = []

            def _release_turn_locked(self, reason, completed=False):
                self.released.append((reason, completed))
                self.turn_velocity = 0.0

        with patch.dict(os.environ, {"LSTE_NEWGEN_B2": "1"}):
            # Non-auth 65 deg turn with open front -> simultaneous arc (v > 0 and w > 0)!
            d_arc = Dummy("pre_route_alignment", math.radians(65.0), 3.0)
            cmd = d_arc._turn_command_locked(0.05)
            self.assertGreater(cmd.linear.x, 0.05)
            self.assertGreater(cmd.angular.z, 0.1)
            self.assertEqual(d_arc.released, [])

            # Non-auth 40 deg turn with open front -> early release while preserving w_cur > 0!
            d_rel = Dummy("pre_route_alignment", math.radians(40.0), 3.0)
            cmd2 = d_rel._turn_command_locked(0.05)
            self.assertEqual(d_rel.released, [("arc_heading_ready", True)])
            self.assertGreater(cmd2.linear.x, 0.05)
            self.assertGreater(cmd2.angular.z, 0.1)

            # Doorway authentication turn stays strictly in-place (v == 0)
            d_auth = Dummy("portal_authentication_turn", math.radians(65.0), 3.0)
            d_auth.turn_authentication_contract = {"direction": "counterclockwise"}
            with patch("portal_authentication_turn_contract.active_authentication_turn", return_value=d_auth.turn_authentication_contract):
                cmd3 = d_auth._turn_command_locked(0.05)
            self.assertEqual(cmd3.linear.x, 0.0)
            self.assertGreater(cmd3.angular.z, 0.1)

            # Blocked forward clearance -> strictly in-place (v == 0)
            d_blk = Dummy("pre_route_alignment", math.radians(65.0), 0.60)
            cmd4 = d_blk._turn_command_locked(0.05)
            self.assertEqual(cmd4.linear.x, 0.0)



    def test_duplicate_installed_target_ack_is_quiet(self):
        from types import SimpleNamespace
        from teb_goal_bridge_persistent_target import TebGoalBridgePersistentTargetMixin
        events = []
        class Dummy(TebGoalBridgePersistentTargetMixin):
            persistent_execution = True
            latest_goal = object()
            latest_intent_priority = 2
            latest_goal_transaction_id = 26
            persistent_target_pending_transaction = 0
            persistent_installed_target_transaction = 26
            target_failure_latched = False
            def _goal_in_global_frame(self, g): return g
            def _same_goal(self, a, b): return a is b
            def publish_bridge_status(self, ev, **kw): events.append((ev, kw))
        d = Dummy()
        d._install_persistent_target_locked(26, d.latest_goal)
        self.assertEqual(events, [])
        d._install_persistent_target_locked(25, d.latest_goal)
        self.assertEqual(len(events), 1)
        self.assertEqual(events[0][0], "persistent_target_install_ignored")



    def test_b3_child_portal_high_semantic_and_occlusion_branches(self):
        import numpy as np
        sup, free, unk, occ = _wall_backed_support()
        kw = dict(
            lste_state="PASS",
            pass_duration_s=1.5,
            min_pass_seconds=6.0,
            max_pass_seconds=8.0,
            dfs_stack=(1, 2),
            place_evidence={"observations": 2, "target_hits": 0, "context_hits": 0},
            supports=[sup],
            known_free=free,
            unknown=unk,
            occupied=occ,
            resolution=0.1,
            evidence_driven=True,
        )
        p_child = evaluate_place_pass_policy(**kw, has_uninspected_child_portals=True)
        self.assertFalse(p_child["fast_exit"])
        p_sem = evaluate_place_pass_policy(**kw, high_semantic=True)
        self.assertEqual(p_sem["mode"], "room_pass_evidence_extend")
        self.assertFalse(p_sem["fast_exit"])
        kw_open = dict(kw, occupied=np.zeros_like(occ))
        p_occ = evaluate_place_pass_policy(**kw_open, occluded_stagnant=True)
        self.assertEqual(p_occ["mode"], "room_pass_change_viewpoint")

    def test_b2_map_mutation_invalidates_cached_prefetch(self):
        from global_frontier_prefetch_validation import GlobalFrontierPrefetchValidationMixin

        class Host(GlobalFrontierPrefetchValidationMixin):
            def __init__(self):
                self.prefetched_frontier = (5, 5, 0.55, 0.55)
                self.cleared = False
            def candidate_costmap_distance(self, validation, x, y):
                return 1.0
            def navfn_goal_reachable(self, robot_map, goal, frame):
                return True
            def nearest_reachable_cell(self, message, steps, x, y):
                return (5, 5)
            def clear_prefetched_frontier(self):
                self.prefetched_frontier = None
                self.cleared = True

        h = Host()
        data = [0] * 100
        data[5 * 10 + 6] = 100
        msg = NS(header=NS(frame_id="map"), info=NS(width=10, height=10), data=data)
        res = h.validated_prefetched_frontier(msg, None, (0.0, 0.0), validation=None)
        self.assertIsNone(res)
        self.assertTrue(h.cleared)



    def test_b2_handoff_latency_metrics_hooks(self):
        import json, threading, rospy
        from navigation_metrics_execution_events import NavigationMetricsExecutionEventsMixin
        from navigation_metrics_command_stream import NavigationMetricsCommandStreamMixin

        class StubMetrics(NavigationMetricsExecutionEventsMixin, NavigationMetricsCommandStreamMixin):
            def __init__(self):
                self.lock = threading.Lock()
                self.execution_architecture = "persistent_stream"
                self.b2_handoff_tracker = {
                    "last_prefetch_created_ros": None,
                    "last_navfn_validated_ros": None,
                    "last_release_ros": None,
                    "last_release_route_id": None,
                    "pending_route_id": None,
                    "pending_dispatch_ros": None,
                    "pending_promoted": False,
                    "count": 0,
                    "promoted_count": 0,
                    "latencies_release_to_vel": [],
                }
                self.written = []
                self.cmd_vel_mux_status = None
                self.cmd_vel_mux_status_wall = 0.0
                self.mux_forced_zero_events = 0
                self.lifecycle_event_wall = {}
                self.mux_governor_interventions = 0
                self.mux_visual_align_interventions = 0
                self.mux_angular_interventions = 0
                self.mux_reverse_clamps = 0
                self.mux_turn_transitions = 0
                self.mux_interventions = 0
                self.mux_last_block_reason = "none"
                self.mux_last_filter_reason = "none"
                self.mux_last_governor_reason = "none"
                self.mux_last_governor_limit = None
                self.mux_last_source = "teb"
                self.mux_last_command_identity = {}
                self.mux_event_history = []
                self.cmd_vel_history = []
            def _write(self, level, event, **fields):
                self.written.append((event, fields))
            def _failure_record_context_locked(self, *args, **kwargs):
                pass
            def _increment_reason(self, mapping, key):
                mapping[key] = mapping.get(key, 0) + 1
            def _reclassify_recent_discontinuities_locked(self, *args, **kwargs):
                pass
            mux_status_reason_counts = {}
            mux_intervention_count = 0
            mux_last_event_wall = 0.0
            task_done = False
            global_frontier_event_counts = {}
            frontier_status_history = []
            def _extract_failure_materialization_trigger_locked(self, *args, **kwargs):
                return None
            def _record_controller_lease_boundary_locked(self, *args, **kwargs):
                pass
            def _record_frontier_status_locked(self, *args, **kwargs):
                pass

        m = StubMetrics()
        orig_now = rospy.Time.now
        now_box = [100.0]
        rospy.Time.now = lambda: NS(to_sec=lambda: now_box[0])
        try:
            m.global_frontier_events = 0
            m.global_frontier_last_event = ""
            m.global_frontier_status = None
            m.global_frontier_status_wall = 0.0
            m.teb_bridge_events = 0
            m.teb_bridge_last_event = ""
            m.teb_bridge_status = None
            m.teb_bridge_status_wall = 0.0
            m.teb_bridge_active = False
            m.teb_bridge_active_route_id = 0
            m.teb_bridge_active_route_kind = ""
            m.teb_bridge_active_intent_source = ""
            m.teb_bridge_active_action_generation = 0
            m.teb_bridge_active_goal_transaction_id = 0
            m.teb_bridge_active_lifecycle_transaction_id = 0
            m.teb_bridge_active_graph_transaction_id = 0
            m.teb_bridge_active_map_epoch = None
            m.teb_bridge_active_origin_epoch = None
            m.teb_bridge_active_projection_epoch = None
            m.teb_bridge_target_retries = 0
            m.teb_bridge_priority_handoffs = 0
            m.teb_bridge_target_segment_handoffs = 0
            m.teb_bridge_priority_goal_replacements = 0
            m.teb_bridge_target_goal_replacements = 0
            m.teb_bridge_successor_dispatches = 0
            m.teb_bridge_terminal_events = 0
            m.teb_bridge_persistent_lookahead_handoffs = 0
            m.teb_bridge_event_counts = {}
            m.frontier_event_counts = {}
            m.frontier_last_goal = None
            m.frontier_last_route_id = 0
            m.frontier_last_route_kind = ""
            m.frontier_last_lifecycle_transaction_id = 0
            m.frontier_last_graph_transaction_id = 0
            m.frontier_last_map_epoch = None
            m.frontier_last_origin_epoch = None
            m.frontier_last_projection_epoch = None
            # 1. Prefetch created & promoted via real on_global_frontier_status
            now_box[0] = 99.0
            m.on_global_frontier_status(NS(data=json.dumps({"event": "newgen_b1_prefetch", "route_id": 4, "b_created_ros": 99.0})))
            now_box[0] = 100.0
            m.b2_handoff_tracker["last_release_ros"] = 100.0
            m.b2_handoff_tracker["last_release_route_id"] = 4
            m.on_global_frontier_status(NS(data=json.dumps({"event": "newgen_b2_handoff_promoted", "route_id": 4, "b_prefetch_created_ros": 99.0, "b_navfn_validated_ros": 99.05})))
            m.b2_handoff_tracker["pending_route_id"] = 5
            m.b2_handoff_tracker["pending_dispatch_ros"] = 100.12
            # 3. First valid velocity on route 5 via on_cmd_vel_mux_status
            now_box[0] = 100.25
            msg = NS(data=json.dumps({
                "block_reason": "none",
                "governor_reason": "within_governor_limit",
                "filter_reason": "none",
                "output": {"linear_x": 0.45, "angular_z": 0.1},
                "input": {"linear_x": 0.45, "angular_z": 0.1},
                "command_identity": {"active_action_route_id": 5},
            }))
            m.on_cmd_vel_mux_status(msg)
        finally:
            rospy.Time.now = orig_now
        lat_events = [f for e, f in m.written if e == "b2_handoff_latency"]
        self.assertEqual(len(lat_events), 1)
        self.assertTrue(lat_events[0]["promoted_from_prefetch"])
        self.assertAlmostEqual(lat_events[0]["release_to_vel_s"], 0.25, places=3)
        self.assertAlmostEqual(lat_events[0]["release_to_dispatch_s"], 0.12, places=3)



class TestB1ShadowAndB2FastPromotion(unittest.TestCase):
    def test_b1_dispatch_zero_shadows_under_gp_branch_tree_without_miss_spam(self):
        from global_frontier_prefetch_selection import GlobalFrontierPrefetchSelectionMixin
        from global_frontier_execution_prefetch import GlobalFrontierExecutionPrefetchMixin

        class StubPlanner(GlobalFrontierPrefetchSelectionMixin, GlobalFrontierExecutionPrefetchMixin):
            def __init__(self):
                self.newgen_b1 = True
                self.newgen_b1_dispatch = False
                self.graph_route_planner_enabled = False
                self.place_memory_enabled = False
                self.persistent_execution = False
                self.active_route_id = 7
                self.active_frontier = (1, 1, 1.0, 1.0)
                self.prefetched_frontier = None
                self.last_map_epoch = 42
                self.current_physical_place_id = 3
                self.event_graph = NS(structural_revision=9)
                self.heading_hard_limit = 1.5
                self.frontier_validation_pending = False
                self.events = []
                self.choose_calls = 0

            def publish_status(self, event, **kwargs):
                self.events.append((event, kwargs))

            def route_headings(self, *args, **kwargs):
                return 0.0, 0.0

            def successor_transition_envelopes(self, score_from_transition):
                return [(0.7, "smooth"), (1.5, "curve")]

            def choose_valid_frontier(self, *args, **kwargs):
                self.choose_calls += 1
                # (row, col, x, y, path_distance, information, structure, score, component, place_hops, route_kind)
                return (
                    4, 2, 4.5, 2.5, 3.2, 12.0, 1.0, 10.0,
                    None, 0, "frontier_endpoint",
                )

        import rospy
        node = StubPlanner()
        msg = NS(info=NS(resolution=0.1))
        steps = np.zeros((10, 10), dtype=np.int32)
        with patch.object(rospy, "logwarn_throttle", lambda *a, **kw: None):
            node.prefetch_active_route_successor(
                msg, steps, np.ones((10, 10), dtype=bool),
                np.ones((10, 10), dtype=bool), np.ones((10, 10), dtype=bool),
                np.zeros((10, 10), dtype=bool), np.zeros((10, 10), dtype=bool),
                None, None, steps, (0, 0), (0.0, 0.0), 0.0, 100.0,
                1, 1, 1.0, 1.0, 1.5,
            )
            # Second tick at same (route_id, structural_revision) must short-circuit
            node.prefetch_active_route_successor(
                msg, steps, np.ones((10, 10), dtype=bool),
                np.ones((10, 10), dtype=bool), np.ones((10, 10), dtype=bool),
                np.zeros((10, 10), dtype=bool), np.zeros((10, 10), dtype=bool),
                None, None, steps, (0, 0), (0.0, 0.0), 0.0, 100.2,
                1, 1, 1.0, 1.0, 1.4,
            )
        ev_names = [e for e, _ in node.events]
        self.assertEqual(ev_names, ["newgen_b1_prefetch_shadow"])
        self.assertIsNone(node.prefetched_frontier)
        self.assertEqual(node.choose_calls, 1)

    def test_prefetch_active_route_successor_skips_when_already_cached(self):
        from global_frontier_execution_prefetch import GlobalFrontierExecutionPrefetchMixin

        class StubNode(GlobalFrontierExecutionPrefetchMixin):
            def __init__(self):
                self.prefetched_frontier = (2, 3, 2.0, 3.0)
                self.events = []

            def publish_status(self, event, **kwargs):
                self.events.append((event, kwargs))

            def prefetch_next_frontier(self, *args, **kwargs):
                raise AssertionError("should not re-run prefetch when already cached")

        node = StubNode()
        node.prefetch_active_route_successor(
            None, None, None, None, None, None, None,
            None, None, None, None, (0.0, 0.0), 0.0, 50.0,
            1, 1, 1.0, 1.0, 1.0,
        )
        self.assertEqual(node.events, [])

    def test_b2_fast_promote_bypasses_novelty_stall_in_gp_branch_tree(self):
        from global_frontier_planning_selection import GlobalFrontierPlanningSelectionMixin

        class StubRegionMem:
            def __init__(self, tier="revisit"):
                self.tier = tier
            def candidate_tier(self, x, y, info, component=None):
                return self.tier, {"id": 4}

        class StubSel(GlobalFrontierPlanningSelectionMixin):
            def __init__(self, b2=True, tier="revisit", exp_ros=208.0, src_ep=100):
                self.newgen_b2 = b2
                self.graph_route_planner_enabled = False
                self.place_memory_enabled = True
                self.region_memory = StubRegionMem(tier=tier)
                self.active_route_id = 13
                self.current_physical_place_id = 4
                self.prefetched_place_id = 4
                self.prefetched_branch_id = None
                self.place_entry_rehydration_pending = None
                self.target_region_claim_active = False
                self.prefetched_frontier = (5, 6, 11.55, -0.05)
                self.prefetched_goal_map = (11.55, -0.05)
                self.prefetched_frontier_information = 10.0
                self.prefetched_frontier_component = None
                self.prefetched_map_epoch = src_ep
                self.prefetched_created_ros = 200.0
                self.prefetched_navfn_validated_ros = 200.01
                self.prefetched_expires_ros = exp_ros
                self.events = []
                self.cleared = False
                self.novelty_called = False
                self.last_frontier_selection_mode = None

            def publish_status(self, event, **kwargs):
                self.events.append((event, kwargs))

            def clear_prefetched_frontier(self):
                self.prefetched_frontier = None
                self.cleared = True

            def select_pending_local_egress(self, snapshot):
                return None, None, False

            def select_pending_portal_retry(self, snapshot):
                return None, None, False

            def terminal_prefetch_novelty_decision(self, snapshot):
                self.novelty_called = True
                return None, None, True

            def promote_prefetched_frontier(self, message, steps, robot_map, now, validation=None):
                self.active_route_id += 1
                self.prefetched_frontier = None
                return (5, 6, 11.55, -0.05)

            def active_cell_from_promoted_frontier(self, validation, steps, res, promoted):
                return (promoted[2], promoted[3])

        snap = NS(
            message=NS(info=NS(resolution=0.1)),
            map_context=NS(components=NS(epoch=105)),
            route_graph=NS(route_steps=None, validation=None),
            robot_map=(10.0, 0.0),
            robot_yaw_map=0.0,
            now=202.0,
        )

        # 1. Valid B2 promotion under gp_branch_tree bypasses novelty wait
        s = StubSel(b2=True, tier="revisit")
        cand, mode, wait = s.select_next_active_frontier(snap)
        self.assertEqual(cand, (11.55, -0.05))
        self.assertEqual(mode, "prefetched_successor")
        self.assertFalse(wait)
        self.assertFalse(s.novelty_called)
        self.assertTrue(any(e == "newgen_b2_handoff_promoted" and kw["route_id"] == 14 for e, kw in s.events))

        # 2. Dormant region is rejected cleanly
        s_dorm = StubSel(b2=True, tier="dormant")
        self.assertIsNone(s_dorm._try_b2_promote_prefetched(snap, 105))
        self.assertTrue(s_dorm.cleared)
        self.assertTrue(any(e == "newgen_b2_handoff_rejected" and kw["reason"] == "prefetched_region_dormant" for e, kw in s_dorm.events))

        # 3. Expired TTL is rejected cleanly
        s_exp = StubSel(b2=True, exp_ros=201.0)
        self.assertIsNone(s_exp._try_b2_promote_prefetched(snap, 105))
        self.assertTrue(s_exp.cleared)
        self.assertTrue(any(e == "newgen_b2_handoff_rejected" and kw["reason"] == "prefetch_ttl_expired" for e, kw in s_exp.events))

        # 4. B2=0 preserves original novelty path
        s_off = StubSel(b2=False)
        cand, mode, wait = s_off.select_next_active_frontier(snap)
        self.assertTrue(s_off.novelty_called)
        self.assertTrue(wait)


    def test_delayed_frontier_lease_release_preserves_newer_live_ctx_or_target_action(self):
        from teb_goal_bridge_action_health import TebGoalBridgeActionHealthMixin

        class StubBridge(TebGoalBridgeActionHealthMixin):
            def __init__(self):
                self.action_active = True
                self.active_route_id = 20
                self.latest_route_id = 20
                self.active_intent_source = "ctx_pair_follow"
                self.active_route_kind = "direct_goal"
                self.active_action_generation = 41
                self.action_generation = 41
                self.active_goal_transaction_id = 21
                self.frontier_lease_released_route_id = 0
                self.frontier_lease_released_reason = ""
                self.pending_lease_release_contract = {"route_id": 20, "action_generation": 39}
                self.handoff_requested = False
                self.frontier_observation_completion_pending = None
                self.frontier_continuous_prefetch_handoff_pending = None
                self.cleared_health = False
                self.remembered = []
                self.events = []

            def _watchdog_int(self, v):
                return int(v or 0)

            def _action_identity_key_locked(self, c):
                return (int(c.get("route_id", 0)), int(c.get("action_generation", c.get("generation", 0))))

            def _released_action_key_seen_locked(self, k):
                return False

            def _route_lease_watchdog_identity_locked(self, c):
                return {
                    "route_id": int(c.get("route_id", 0)),
                    "transaction_id": int(c.get("transaction_id", 20)),
                    "lifecycle_transaction_id": 5,
                    "action_generation": int(c.get("action_generation", 39)),
                    "graph_transaction_id": 0,
                    "route_kind": "frontier_endpoint",
                }

            def _commit_termination(self, *args, **kwargs):
                # Predecessor gen=39 was already terminated earlier
                return {"committed": False, "reason": "termination_duplicate_ignored"}

            def _clear_target_failure_locked(self, reason):
                self.cleared_health = True

            def _clear_action_health_locked(self):
                self.cleared_health = True

            def _clear_failed_route_lease_locked(self):
                self.cleared_health = True

            def _remember_released_action_key_locked(self, key, reason):
                self.remembered.append((key, reason))

            def publish_bridge_status(self, event, **kwargs):
                self.events.append((event, kwargs))

        b = StubBridge()
        ok = b._release_frontier_controller_lease_locked(
            20, "terminal_boundary",
            release_contract={"route_id": 20, "action_generation": 39, "transaction_id": 20},
        )
        self.assertTrue(ok)
        self.assertFalse(b.cleared_health)
        self.assertEqual(b.active_intent_source, "ctx_pair_follow")
        self.assertEqual(b.active_action_generation, 41)
        self.assertEqual(b.active_goal_transaction_id, 21)
        self.assertIsNone(b.pending_lease_release_contract)
        self.assertEqual(b.remembered, [((20, 39), "terminal_boundary")])


    def test_goal_manager_publishes_resumed_frontier_with_same_xy_and_newer_route_id(self):
        from geometry_msgs.msg import PoseStamped
        from goal_manager_goal_output import GoalManagerGoalOutputMixin

        class StubGM(GoalManagerGoalOutputMixin):
            def __init__(self):
                self.controller_mode = "teb"
                self.goal_source = "global_slam_frontier"
                self.last_goal_source = "global_slam_frontier"
                self.teb_terminal_goal = None
                self.latest_pose = None
                self.global_frontier_route_id = 5
                self.last_published_frontier_route_id = 4
                self.global_frontier_update_radius = 0.75
                self.global_frontier_early_handoff_radius = 2.0
                self.last_goal = PoseStamped()
                self.last_goal.header.frame_id = "map"
                self.last_goal.pose.position.x = 5.05
                self.last_goal.pose.position.y = 4.35
                self.last_goal.pose.orientation.w = 1.0
                self.identity_checked = False

            def frontier_mission_goal_context(self):
                return {"role": "same"}

            def frontier_goal_context_changed(self):
                return False

            def _canonical_goal_identity_ready(self, source):
                # Reached past the 0.03m dedup guard! Return False to stop before ROS pubs.
                self.identity_checked = True
                return False

        gm = StubGM()
        resumed = PoseStamped()
        resumed.header.frame_id = "map"
        resumed.pose.position.x = 5.05
        resumed.pose.position.y = 4.35
        resumed.pose.orientation.w = 1.0
        gm.publish_goal(resumed)
        self.assertTrue(gm.identity_checked)

        # Same route_id AND same xy still deduplicates cleanly
        gm.identity_checked = False
        gm.global_frontier_route_id = 4
        gm.publish_goal(resumed)
        self.assertFalse(gm.identity_checked)

if __name__ == "__main__":
    unittest.main()
