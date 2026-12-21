#!/usr/bin/env python3
"""Comprehensive offline unit & regression test suite for the cut50try slim kernel."""

import math
import os
import sys
import unittest

import numpy as np

_TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
_TOPO_SCRIPTS = os.path.abspath(os.path.join(_TESTS_DIR, "../scripts"))
_CORE_SCRIPTS = os.path.abspath(os.path.join(_TESTS_DIR, "../../lste_core/scripts"))
_REPO_ROOT = os.path.abspath(os.path.join(_TESTS_DIR, "../../.."))
for p in (_TOPO_SCRIPTS, _CORE_SCRIPTS):
    if p not in sys.path:
        sys.path.insert(0, p)

from slim.slim_config import SlimConfig, load_slim_config
from slim.slim_execution import SlimExecutionController
from slim.slim_geometry import (
    MapGrid,
    RayObservation,
    estimate_target_point,
    project_pixel_to_world_ray,
    rot_matrix_from_quat,
)
from slim.slim_gp_portals import PolarGaussianProcess, measure_portal_cross_section
from slim.slim_scheduler import ActionCandidate, SlimScheduler
from slim.slim_target_tracker import DetectionItem, TargetTracker
from slim.slim_topo_graph import TaskSemantics, TopoGraph, compute_semantic_score
from lste_slim_safety_mux import MotionIntent, SafetyMuxCore


def _make_corridor_with_side_room() -> MapGrid:
    """Create a 12m x 12m (120x120 @ 0.1m) synthetic map: corridor + doorway into room."""
    arr = np.full((120, 120), -1, dtype=np.int8)
    # Main horizontal corridor: y in [4.5, 7.5], x in [1.0, 10.0]
    arr[45:75, 10:100] = 0
    arr[44, 10:100] = 100
    arr[75, 10:100] = 100
    arr[44:76, 9] = 100
    # Side room to the north: y in [7.6, 11.0], x in [4.0, 7.5], doorway at x in [5.2, 6.2]
    arr[75, 52:62] = 0
    arr[76:105, 42:75] = 0
    arr[105, 42:76] = 100
    arr[75:106, 41] = 100
    arr[75:106, 75] = 100
    # Leave an unknown patch at east end of corridor and deep in north room.
    arr[46:74, 96:100] = -1
    arr[98:105, 43:74] = -1
    return MapGrid(arr, resolution=0.1, origin_x=0.0, origin_y=0.0, epoch=1)


class TestSlimConfig(unittest.TestCase):
    def test_load_48_params(self):
        yaml_path = os.path.join(_REPO_ROOT, "scripts/config/slim_defaults.yaml")
        cfg = load_slim_config(yaml_path)
        self.assertEqual(SlimConfig.field_count(), 48)
        self.assertAlmostEqual(cfg.robot_radius, 0.30)
        self.assertEqual(cfg.gp_angle_bins, 120)


class TestSlimGeometryAndParallax(unittest.TestCase):
    def test_pure_rotation_rejected(self):
        # Rays from virtually identical origins must NOT produce fake depth.
        rays = [
            RayObservation((1.00, 1.00), (1.0, 0.0)),
            RayObservation((1.01, 1.00), (math.cos(0.2), math.sin(0.2))),
        ]
        self.assertIsNone(estimate_target_point(rays, min_baseline_m=0.20))

    def test_along_route_parallax_triangulates_accurately(self):
        target = (4.0, 2.5)
        rays = []
        for ox, oy in ((1.0, 1.0), (1.4, 1.0), (1.8, 1.0)):
            dx, dy = target[0] - ox, target[1] - oy
            n = math.hypot(dx, dy)
            rays.append(RayObservation((ox, oy), (dx / n, dy / n)))
        est = estimate_target_point(rays, min_baseline_m=0.20, max_rms_m=0.15)
        self.assertIsNotNone(est)
        self.assertLess(math.hypot(est.point_xy[0] - target[0], est.point_xy[1] - target[1]), 0.02)
        self.assertGreaterEqual(est.baseline_m, 0.79)

    def test_pixel_projection_identity(self):
        rot = rot_matrix_from_quat(0.0, 0.0, 0.0, 1.0)
        # Camera frame rotated to point +Z forward -> swap axis to align with world +X
        rot_cam_to_world = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
        res = project_pixel_to_world_ray(0.5, 0.5, 640, 480, 500.0, 500.0, 320.0, 240.0, rot_cam_to_world, (1.0, 2.0, 0.5))
        self.assertIsNotNone(res)
        origin, d = res
        self.assertEqual(origin, (1.0, 2.0))
        self.assertAlmostEqual(d[0], 1.0, places=3)
        self.assertAlmostEqual(d[1], 0.0, places=3)


class TestGPAndStreamingTopology(unittest.TestCase):
    def test_gp_proposes_corridor_and_doorway(self):
        gp = PolarGaussianProcess(bins=120, length_scale=0.14)
        # Synthetic 360-deg scan: open east (0), open west (pi), open north doorway (pi/2), wall south (-pi/2)
        n = 360
        angles = np.linspace(-math.pi, math.pi, n, endpoint=False)
        ranges = np.full(n, 1.0, dtype=float)
        for i, a in enumerate(angles):
            if abs(a) < 0.35 or abs(abs(a) - math.pi) < 0.35:
                ranges[i] = 5.0
            elif abs(a - math.pi / 2.0) < 0.25:
                ranges[i] = 3.2
        props = gp.propose(ranges, -math.pi, 2.0 * math.pi / n, 0.1, 8.0, scan_yaw_world=0.0)
        headings = [p.heading_world for p in props]
        self.assertGreaterEqual(len(headings), 2)
        self.assertTrue(any(abs(h - math.pi / 2.0) < 0.35 for h in headings))

    def test_doorway_measurement_and_anti_bleed(self):
        grid = _make_corridor_with_side_room()
        cfg = SlimConfig()
        geom = measure_portal_cross_section(grid, (5.7, 6.0), math.pi / 2.0, width_min=0.65, width_max=2.5)
        self.assertIsNotNone(geom)
        self.assertAlmostEqual(geom.width_m, 1.0, delta=0.35)

        topo = TopoGraph(cfg)
        sem = TaskSemantics.from_fields(
            "yellow_cup", "yellow cup",
            obj_key_objects=["desk", "monitor", "chair", "keyboard"],
            obj_negative_clues=["cardboard box", "fire extinguisher"],
        )
        topo.set_semantics(sem)
        from slim.slim_gp_portals import DirectionProposal
        topo.update(grid, (5.7, 6.0), 0.0, [DirectionProposal(math.pi / 2.0, 0.5, 3.0, 0.1, 8)], now=1.0)
        self.assertGreaterEqual(len(topo.portals), 1)

        # Looking INTO north doorway attributes peek semantics to portal.
        topo.ingest_env_detections(["desk", "monitor"], (5.7, 6.5), cam_yaw_world=math.pi / 2.0)
        portal = next(iter(topo.portals.values()))
        self.assertGreater(portal.peek_score, 0.0)

        # Cross into north room -> streaming commit creates Place #2.
        topo.update(grid, (5.7, 7.2), math.pi / 2.0, [], now=2.0)
        topo.update(grid, (5.7, 8.1), math.pi / 2.0, [], now=3.0)
        self.assertEqual(topo.current_place_id, 2)
        self.assertTrue(portal.crossed)

        # Looking OUTWARD back toward corridor must NOT pollute Place #2 with corridor negative clues.
        prev_score = topo.places[2].semantic_score
        topo.ingest_env_detections(["cardboard box", "fire extinguisher"], (5.7, 7.9), cam_yaw_world=-math.pi / 2.0)
        self.assertAlmostEqual(topo.places[2].semantic_score, prev_score, places=5)

    def test_b3_preserves_nested_child_doorway_and_defers_negative_turn(self):
        grid = _make_corridor_with_side_room()
        cfg = SlimConfig()
        topo = TopoGraph(cfg)
        sem = TaskSemantics.from_fields("ladder", "ladder", obj_key_objects=["shelf"], obj_negative_clues=["cardboard box"])
        topo.set_semantics(sem)
        from slim.slim_gp_portals import DirectionProposal
        topo.update(grid, (5.7, 6.0), 0.0, [DirectionProposal(math.pi / 2.0, 0.5, 3.0, 0.1, 8)], now=1.0)
        portal = next(iter(topo.portals.values()))
        # Peek negative clues in side room -> sharp > 60 deg side turn gets deferred by scheduler.
        portal.peek_labels["cardboard box"] = 3
        portal.peek_score = compute_semantic_score(portal.peek_labels, sem, cfg)
        self.assertLess(portal.peek_score, -0.10)
        sched = SlimScheduler(cfg)
        tracker = TargetTracker(cfg)
        cand = sched.choose_action(grid, topo, tracker, (5.7, 6.0), 0.0, [], now=2.0)
        self.assertIsNotNone(cand)
        self.assertNotEqual(cand.portal_id, portal.portal_id)
        self.assertTrue(portal.deferred)


class TestTargetTrackerAndSafetyMux(unittest.TestCase):
    def test_false_positive_071312_rejected_and_suppressed(self):
        cfg = SlimConfig()
        tracker = TargetTracker(cfg)
        sem = TaskSemantics.from_fields("yellow_cup", "yellow cup")
        # Simulate 071312: detections arrive only from stationary origin -> no triangulation, MUST NOT complete.
        for i in range(6):
            t = 10.0 + i * 0.2
            tracker.ingest_frame(
                det_stamp=t, now=t + 0.05,
                target_dets=[DetectionItem("yellow cup", 0.50, 0.5, 0.5, 0.04, 0.04)],
                env_dets=[], sem=sem,
                ray_projector_odom=lambda d, s: ((0.0, 0.0), (1.0, 0.0)),
                odom_to_map=lambda xy: xy,
                robot_map_xy=(0.0, 0.0), robot_map_yaw=0.0,
            )
        self.assertFalse(tracker.is_done())

        # Now provide valid parallax -> locates target -> arrive & see 4 empty frames -> false positive suppressed.
        target = (3.0, 1.0)
        for i, ox in enumerate((0.0, 0.4, 0.8)):
            t = 15.0 + i * 0.25
            dx, dy = target[0] - ox, target[1] - 0.0
            n = math.hypot(dx, dy)
            tracker.ingest_frame(
                det_stamp=t, now=t + 0.05,
                target_dets=[DetectionItem("yellow cup", 0.55, 0.5, 0.5, 0.04, 0.04)],
                env_dets=[], sem=sem,
                ray_projector_odom=lambda d, s, ox=ox, dx=dx, dy=dy, n=n: ((ox, 0.0), (dx / n, dy / n)),
                odom_to_map=lambda xy: xy,
                robot_map_xy=(ox, 0.0), robot_map_yaw=0.0,
            )
        self.assertEqual(tracker.state, TargetTracker.STATE_LOCATED)
        tracker.begin_terminal_reobserve()
        for i in range(cfg.false_pos_empty_frames):
            t = 17.0 + i * 0.2
            tracker.ingest_frame(
                det_stamp=t, now=t + 0.05, target_dets=[], env_dets=[], sem=sem,
                ray_projector_odom=lambda d, s: None, odom_to_map=lambda xy: xy,
                robot_map_xy=(2.0, 1.0), robot_map_yaw=0.0,
            )
        self.assertEqual(tracker.state, TargetTracker.STATE_IDLE)
        self.assertEqual(len(tracker.false_positive_zones), 1)

    def test_valid_parallax_and_close_fresh_hits_complete(self):
        cfg = SlimConfig()
        tracker = TargetTracker(cfg)
        sem = TaskSemantics.from_fields("yellow_cup", "yellow cup")
        target = (2.0, 0.5)
        for i, ox in enumerate((0.5, 0.8, 1.1, 1.2, 1.3)):
            t = 20.0 + i * 0.2
            dx, dy = target[0] - ox, target[1] - 0.0
            n = math.hypot(dx, dy)
            tracker.ingest_frame(
                det_stamp=t, now=t + 0.05,
                target_dets=[DetectionItem("yellow cup", 0.62, 0.5, 0.5, 0.08, 0.08)],
                env_dets=[], sem=sem,
                ray_projector_odom=lambda d, s, ox=ox, dx=dx, dy=dy, n=n: ((ox, 0.0), (dx / n, dy / n)),
                odom_to_map=lambda xy: xy,
                robot_map_xy=(ox, 0.0), robot_map_yaw=0.0,
            )
        self.assertTrue(tracker.is_done())

    def test_safety_mux_a1_no_visual_override_during_parallax_and_braking(self):
        cfg = SlimConfig()
        mux = SafetyMuxCore(cfg)
        # A1 regression: during PARALLAX, even if target_box_cx is centered (0.5), TEB turn must pass through.
        intent = MotionIntent(seq_id=1, phase="PARALLAX", robot_yaw=0.0, route_initial_yaw=0.5, target_box_cx=0.5)
        lin, ang, reason = mux.filter_velocity(0.25, 0.70, intent, fwd_clearance_m=2.0, all_clearance_m=1.5, now=1.0)
        self.assertGreater(ang, 0.60)
        self.assertNotEqual(reason, "terminal_visual_align")

        # Rear-facing route (> 80 deg) triggers bounded pre-align in place.
        intent_rear = MotionIntent(seq_id=2, phase="EXPLORE", robot_yaw=0.0, route_initial_yaw=2.6)
        lin, ang, reason = mux.filter_velocity(0.0, 0.0, intent_rear, fwd_clearance_m=2.0, all_clearance_m=0.8, now=2.0)
        self.assertEqual(reason, "pre_align")
        self.assertEqual(lin, 0.0)
        self.assertGreater(ang, 0.2)

        # Forward kinematic braking enforces zero velocity at brake_min_gap.
        intent_fwd = MotionIntent(seq_id=3, phase="EXPLORE", robot_yaw=0.0, route_initial_yaw=0.0)
        lin, ang, reason = mux.filter_velocity(0.50, 0.0, intent_fwd, fwd_clearance_m=0.40, all_clearance_m=0.40, now=6.0)
        self.assertEqual(lin, 0.0)

        # Hard zero lock on task_done.
        intent_done = MotionIntent(seq_id=3, phase="DONE", task_done=True)
        lin, ang, reason = mux.filter_velocity(0.40, 0.50, intent_done, fwd_clearance_m=5.0, all_clearance_m=5.0, now=7.0)
        self.assertEqual((lin, ang, reason), (0.0, 0.0, "task_done"))

    def test_single_watchdog_recovery_then_block(self):
        cfg = SlimConfig()
        dispatched = []
        clears = []
        exe = SlimExecutionController(cfg, dispatch_fn=lambda s, c, e: dispatched.append(s), clear_costmaps_fn=lambda: clears.append(1))
        cand = ActionCandidate(2, "local_frontier", (4.0, 0.0), 0.0, 4.0, 0.0, 1.0)
        exe.dispatch(cand, (0.0, 0.0), 0.0, map_epoch=1, now=0.0)
        self.assertEqual(exe.tick_watchdog((0.0, 0.0), 0.0, 1, now=4.0), "ok")
        # Tiny in-place oscillation (0.15 rad) must NOT reset stall timer
        self.assertEqual(exe.tick_watchdog((0.01, 0.0), 0.15, 1, now=4.5), "ok")
        self.assertEqual(exe.tick_watchdog((0.01, 0.0), 0.15, 1, now=6.0), "recovered")
        self.assertEqual(len(clears), 1)
        self.assertEqual(exe.tick_watchdog((0.01, 0.0), 0.15, 1, now=12.0), "failed")
        self.assertIsNone(exe.active)
        self.assertEqual(len(exe.blocked_zones), 1)


    def test_near_portal_never_re_dispatches(self):
        grid = _make_corridor_with_side_room()
        cfg = SlimConfig()
        topo = TopoGraph(cfg)
        from slim.slim_gp_portals import DirectionProposal
        topo.update(grid, (5.7, 6.0), 0.0, [DirectionProposal(math.pi / 2.0, 0.5, 3.0, 0.1, 8)], now=1.0)
        portal = next(iter(topo.portals.values()))
        # Place robot 0.30m from portal entry goal -> scheduler MUST mark crossed & never re-dispatch it!
        gx, gy = portal.entry_goal_xy(margin=0.90)
        sched = SlimScheduler(cfg)
        tracker = TargetTracker(cfg)
        cand = sched.choose_action(grid, topo, tracker, (gx, gy - 0.30), math.pi / 2.0, [], now=2.0)
        self.assertTrue(portal.crossed)
        if cand is not None:
            self.assertGreaterEqual(math.hypot(cand.goal_xy[0] - gx, cand.goal_xy[1] - (gy - 0.30)), 0.65)


    def test_terminal_reobserve_timeout_and_large_close_confirm(self):
        cfg = SlimConfig()
        tracker = TargetTracker(cfg)
        sem = TaskSemantics.from_fields("plant", "plant")
        target = (2.2, 0.0)
        # First triangulate with strong peak score (0.72)
        for i, (ox, oy) in enumerate(((0.0, 0.0), (0.0, 0.3), (0.0, 0.6))):
            t = 30.0 + i * 0.2
            dx, dy = target[0] - ox, target[1] - oy
            n = math.hypot(dx, dy)
            tracker.ingest_frame(
                det_stamp=t, now=t + 0.05,
                target_dets=[DetectionItem("plant", 0.72, 0.5, 0.4, 0.10, 0.10)],
                env_dets=[], sem=sem,
                ray_projector_odom=lambda d, s, ox=ox, oy=oy, dx=dx, dy=dy, n=n: ((ox, oy), (dx / n, dy / n)),
                odom_to_map=lambda xy: xy,
                robot_map_xy=(ox, oy), robot_map_yaw=0.0,
            )
        self.assertEqual(tracker.state, TargetTracker.STATE_LOCATED)
        tracker.begin_terminal_reobserve(now=31.0)
        # Stationary close-up with large 16% box and slightly dipped score (0.23) confirms after 5 fresh frames
        for i in range(5):
            t = 31.2 + i * 0.15
            tracker.ingest_frame(
                det_stamp=t, now=t + 0.05,
                target_dets=[DetectionItem("plant", 0.23, 0.55, 0.36, 0.13, 0.16)],
                env_dets=[], sem=sem,
                ray_projector_odom=lambda d, s: ((0.0, 0.6), (1.0, 0.0)),
                odom_to_map=lambda xy: xy,
                robot_map_xy=(0.0, 0.6), robot_map_yaw=0.0,
            )
        self.assertTrue(tracker.is_done())

        # Verify bounded 4.5s timeout exits reobserving cleanly even without empty frames
        tr2 = TargetTracker(cfg)
        tr2.state = TargetTracker.STATE_APPROACH
        tr2.begin_terminal_reobserve(now=50.0)
        self.assertFalse(tr2.tick_reobserve_timeout(53.0))
        self.assertTrue(tr2.tick_reobserve_timeout(55.0))
        self.assertFalse(tr2.reobserving)


    def test_far_tiny_box_advances_instead_of_staring(self):
        grid = _make_corridor_with_side_room()
        cfg = SlimConfig()
        tr = TargetTracker(cfg)
        tr.state = TargetTracker.STATE_LOCATED
        tr.estimate_map_xy = (4.5, 6.0)
        tr.last_bearing_map = 0.0
        tr.last_box_max_dim = 0.015  # still far away (~4.3m)
        # Must NOT trigger observe-ring brake even though estimate_map_xy is 1.5m away!
        self.assertFalse(tr.is_within_observe_ring((3.0, 6.0)))
        goals = tr.propose_goals(grid, (3.0, 6.0), 0.0)
        self.assertTrue(len(goals) >= 1)
        self.assertGreater(goals[0].goal_xy[0], 3.7)


if __name__ == "__main__":
    unittest.main()
