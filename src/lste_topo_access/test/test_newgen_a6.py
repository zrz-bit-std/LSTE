"""Unit tests for A6 semantic target events (DETECTED/LOCKED/VERIFIED/REACHED)."""

from collections import deque
import json
import math
import struct
import threading
import unittest
from types import SimpleNamespace as NS

from newgen_a6_events import TargetSemanticEventTracker, validate_depth_support
from navigation_metrics_callbacks import NavigationMetricsCallbacksMixin
from navigation_metrics_logging import NavigationMetricsLoggingMixin


def _ray_from(origin, target=(4.0, 2.0)):
    dx = target[0] - origin[0]
    dy = target[1] - origin[1]
    norm = math.hypot(dx, dy)
    return (origin, (dx / norm, dy / norm))


def _make_depth_msg(width, height, depth_m, encoding="16UC1", noise_row=None):
    if encoding == "16UC1":
        vals = []
        for r in range(height):
            for _c in range(width):
                z = noise_row if (noise_row is not None and r % 2 == 0) else depth_m
                vals.append(int(round(z * 1000.0)) if z > 0 else 0)
        data = struct.pack("<%dH" % len(vals), *vals)
        step = width * 2
    else:
        vals = []
        for r in range(height):
            for _c in range(width):
                z = noise_row if (noise_row is not None and r % 2 == 0) else depth_m
                vals.append(float(z))
        data = struct.pack("<%df" % len(vals), *vals)
        step = width * 4
    return NS(width=width, height=height, step=step, encoding=encoding, data=data)


def _make_msg(stamp_s, seq):
    secs = int(stamp_s)
    nsecs = int(round((stamp_s - secs) * 1e9))
    return NS(task_id="yellow_cup", header=NS(seq=seq, stamp=NS(secs=secs, nsecs=nsecs)))


def _make_manager(a6=True, find_only=False):
    events = []
    mgr = NS(
        newgen_a6=a6,
        newgen_a6_find_only=find_only,
        current_task_id="yellow_cup",
        latest_task=NS(target_name="yellow cup"),
        target_track_id="yellow_cup:yellow cup:1",
        target_track_label="yellow cup",
        target_follow_min_score=0.20,
        target_done_max_detection_age=1.0,
        target_candidate_hits=3,
        target_completed_segments=0,
        target_approach_track_id="",
        target_last_heading_source_stamp=100.2,
        latest_pose=NS(x=0.0, y=0.0, theta=0.0),
        depth_image=None,
        depth_stamp=None,
        camera_info=NS(width=100, height=100, K=[100.0, 0.0, 50.0, 0.0, 100.0, 50.0, 0.0, 0.0, 1.0]),
        task_done_published=False,
        target_hypothesis_at_safe_standoff=lambda: False,
        publish_goal_arbitration=lambda name, **kw: events.append((name, kw)),
    )
    return mgr, events


class TestNewgenA6Events(unittest.TestCase):
    def test_real_target_multiview_emits_detected_locked_verified_and_reached(self):
        tracker = TargetSemanticEventTracker()
        mgr, events = _make_manager()
        det = NS(label="yellow cup", score=0.72, cx=0.5, cy=0.5, w=0.06, h=0.08)
        origins = [(0.0, 0.0), (0.0, 0.35), (0.0, 0.70)]
        for i, orig in enumerate(origins, 1):
            t = 100.0 + 0.1 * i
            mgr.latest_pose = NS(x=orig[0], y=orig[1], theta=0.0)
            tracker.on_detection(
                mgr, _make_msg(t, i), det, t + 0.02, t,
                ray=_ray_from(orig, (3.5, 1.2)), origin_from_tf=True,
            )
            if i == 2:
                tracker.on_locked(mgr, source="follow_confirmed", now=t + 0.02)
        names = [n for n, _ in events]
        self.assertEqual(names, ["target_semantic_detected", "target_semantic_locked", "found_verified"])
        ver = events[2][1]
        self.assertEqual(ver["semantic_event"], "VERIFIED")
        self.assertEqual(ver["basis"], "multiview_geometry")
        self.assertEqual(ver["target_track_id"], "yellow_cup:yellow cup:1")
        self.assertEqual(ver["independent_frames"], 3)
        self.assertIsNotNone(ver["pose"])
        # Task done is untouched by default sidecar mode.
        self.assertFalse(mgr.task_done_published)

        # Reaching safe viewpoint after VERIFIED emits REACHED.
        rec = tracker.maybe_record_reached(mgr, 101.0, det=det, close_box=True, completion_evidence="close_box")
        self.assertIsNotNone(rec)
        self.assertEqual(events[-1][0], "target_semantic_reached")
        self.assertEqual(events[-1][1]["semantic_event"], "REACHED")
        self.assertEqual(events[-1][1]["verified_basis"], "multiview_geometry")

    def test_validated_depth_16uc1_and_32fc1_and_rejections(self):
        det = NS(label="yellow cup", score=0.65, cx=0.5, cy=0.5, w=0.10, h=0.10)
        cam = NS(width=40, height=40, K=[100.0, 0.0, 20.0, 0.0, 100.0, 20.0, 0.0, 0.0, 1.0])
        pose = NS(x=1.0, y=2.0, theta=0.0)

        # Valid 16UC1 and 32FC1 frames pass.
        res16 = validate_depth_support(_make_depth_msg(40, 40, 2.2, "16UC1"), 50.05, 50.0, det, cam, pose)
        self.assertTrue(res16["valid"])
        self.assertAlmostEqual(res16["median_m"], 2.2, places=2)
        res32 = validate_depth_support(_make_depth_msg(40, 40, 2.2, "32FC1"), 50.05, 50.0, det, cam, pose)
        self.assertTrue(res32["valid"])

        # Timestamp mismatch, unsupported encoding, and high depth spread (occlusion/edge) reject.
        bad_ts = validate_depth_support(_make_depth_msg(40, 40, 2.2, "16UC1"), 51.0, 50.0, det, cam, pose)
        self.assertFalse(bad_ts["valid"])
        self.assertEqual(bad_ts["reason"], "depth_timestamp_mismatch")
        bad_enc = validate_depth_support(_make_depth_msg(40, 40, 2.2, "rgb8"), 50.0, 50.0, det, cam, pose)
        self.assertFalse(bad_enc["valid"])
        bad_iqr = validate_depth_support(_make_depth_msg(40, 40, 2.2, "16UC1", noise_row=0.8), 50.0, 50.0, det, cam, pose)
        self.assertFalse(bad_iqr["valid"])
        self.assertEqual(bad_iqr["reason"], "depth_spread_excessive")

        # Two consistent fresh depth frames verify even without multi-view rays.
        tracker = TargetSemanticEventTracker()
        mgr, events = _make_manager()
        mgr.camera_info = cam
        mgr.latest_pose = pose
        for i in (1, 2):
            t = 200.0 + 0.2 * i
            mgr.depth_image = _make_depth_msg(40, 40, 2.2, "16UC1")
            mgr.depth_stamp = NS(to_sec=lambda ts=t: ts)
            tracker.on_detection(mgr, _make_msg(t, i), det, t + 0.02, t, ray=None, origin_from_tf=False)
        self.assertTrue(tracker.verified_emitted)
        self.assertEqual(tracker.verified_record["basis"], "validated_depth")
        self.assertEqual([n for n, _ in events], ["target_semantic_detected", "found_verified"])

    def test_distractor_absent_rotation_parallel_duplicate_and_stale_rejected(self):
        tracker = TargetSemanticEventTracker()
        mgr, events = _make_manager()

        # Distractor / label mismatch -> no events.
        distractor = NS(label="orange bowl", score=0.85, cx=0.5, cy=0.5, w=0.08, h=0.08)
        tracker.on_detection(mgr, _make_msg(10.0, 1), distractor, 10.05, 10.0, ray=_ray_from((0.0, 0.0)), origin_from_tf=True)
        self.assertEqual(events, [])

        # Target absent -> None -> no events.
        tracker.on_detection(mgr, _make_msg(10.2, 2), None, 10.25, 10.2)
        self.assertEqual(events, [])

        # Pure in-place rotation (same camera origin) across 4 fresh frames -> DETECTED only, never VERIFIED.
        det = NS(label="yellow cup", score=0.75, cx=0.5, cy=0.5, w=0.07, h=0.07)
        for i in range(1, 5):
            t = 20.0 + 0.1 * i
            ray = ((0.0, 0.0), (math.cos(0.1 * i), math.sin(0.1 * i)))
            tracker.on_detection(mgr, _make_msg(t, i), det, t + 0.02, t, ray=ray, origin_from_tf=True)
        self.assertFalse(tracker.verified_emitted)

        # Duplicate stamp read repeatedly -> does not count as independent frames.
        tracker2 = TargetSemanticEventTracker()
        mgr2, _ = _make_manager()
        for _ in range(5):
            tracker2.on_detection(mgr2, _make_msg(30.0, 7), det, 30.02, 30.0, ray=_ray_from((0.0, 0.0)), origin_from_tf=True)
        self.assertEqual(len(tracker2.distinct_stamps), 1)
        self.assertFalse(tracker2.verified_emitted)

        # Stale detection -> never verifies even with good rays.
        tracker3 = TargetSemanticEventTracker()
        mgr3, _ = _make_manager()
        for i, orig in enumerate([(0.0, 0.0), (0.0, 0.35), (0.0, 0.70)], 1):
            t = 40.0 + 0.1 * i
            tracker3.on_detection(mgr3, _make_msg(t, i), det, t + 3.0, t, ray=_ray_from(orig), origin_from_tf=True)
        self.assertFalse(tracker3.verified_emitted)
        self.assertIn("stale_or_missing_image_stamp", tracker3.last_missing_reasons)

    def test_track_switch_never_merges_rays_and_short_occlusion_preserves_track(self):
        tracker = TargetSemanticEventTracker()
        mgr, events = _make_manager()
        det = NS(label="yellow cup", score=0.70, cx=0.5, cy=0.5, w=0.06, h=0.06)

        # Track 1 collects 2 rays, then switches to track 2 for 1 ray -> must NOT verify by merging.
        for i, orig in enumerate([(0.0, 0.0), (0.0, 0.35)], 1):
            t = 50.0 + 0.1 * i
            tracker.on_detection(mgr, _make_msg(t, i), det, t + 0.02, t, ray=_ray_from(orig, (3.5, 1.0)), origin_from_tf=True)
        mgr.target_track_id = "yellow_cup:yellow cup:2"
        tracker.on_detection(mgr, _make_msg(50.3, 3), det, 50.32, 50.3, ray=_ray_from((0.0, 0.70), (3.5, 1.0)), origin_from_tf=True)
        self.assertFalse(tracker.verified_emitted)
        self.assertEqual(len(tracker.track_rays), 1)
        # Re-detect on new track marks recheck=True.
        det_events = [kw for n, kw in events if n == "target_semantic_detected"]
        self.assertEqual(len(det_events), 2)
        self.assertTrue(det_events[1]["recheck"])

        # Short occlusion (0.6 s gap on same track 2) followed by fresh rays -> verifies cleanly.
        for i, orig in enumerate([(0.0, 1.05), (0.0, 1.40)], 4):
            t = 50.9 + 0.1 * i
            tracker.on_detection(mgr, _make_msg(t, i), det, t + 0.02, t, ray=_ray_from(orig, (3.5, 1.0)), origin_from_tf=True)
        self.assertTrue(tracker.verified_emitted)

    def test_unverified_task_done_never_emits_reached_and_a6_off_is_silent(self):
        tracker = TargetSemanticEventTracker()
        mgr, events = _make_manager()
        det = NS(label="yellow cup", score=0.80, cx=0.5, cy=0.5, w=0.10, h=0.10)
        tracker.on_detection(mgr, _make_msg(60.0, 1), det, 60.02, 60.0, ray=None, origin_from_tf=False)
        mgr.task_done_published = True
        rec = tracker.maybe_record_reached(mgr, 60.5, det=det, close_box=True, completion_evidence="close_box")
        self.assertIsNone(rec)
        self.assertNotIn("target_semantic_reached", [n for n, _ in events])

        # A6=0 emits zero events.
        tracker_off = TargetSemanticEventTracker()
        mgr_off, events_off = _make_manager(a6=False)
        for i, orig in enumerate([(0.0, 0.0), (0.0, 0.35), (0.0, 0.70)], 1):
            t = 70.0 + 0.1 * i
            tracker_off.on_detection(mgr_off, _make_msg(t, i), det, t + 0.02, t, ray=_ray_from(orig), origin_from_tf=True)
        tracker_off.on_locked(mgr_off)
        tracker_off.maybe_record_reached(mgr_off, 70.5, det=det, close_box=True)
        self.assertEqual(events_off, [])

    def test_metrics_sidecar_records_a6_audit_and_missing_depth_status(self):
        class DummyMetrics(NavigationMetricsLoggingMixin, NavigationMetricsCallbacksMixin):
            def __init__(self):
                self.lock = threading.Lock()
                self.start_ros = 100.0
                self.start_wall = 0.0
                self.task_done = False
                self.task_done_ros = None
                self.task_done_completion_evidence = None
                self.target_first_seen_ros = None
                self.target_lock_ros = None
                self.target_follow_confirmed_ros = None
                self.target_close_confirmation_started_ros = None
                self.target_close_confirmed_ros = None
                self.target_segments_committed = 0
                self.target_continuous_handoffs_prepared = 0
                self.target_route_accepts = 0
                self.target_route_rejections = 0
                self.target_lifecycle_sessions = {}
                self.target_lifecycle_last_completed_key = None
                self.target_eval_enabled = True
                self.target_eval_depth_enabled = True
                self.target_eval_depth_frames_received = 0
                self.target_eval_recent_frames = deque([
                    {"source_stamp": 110.0, "exposed": True, "matched": True, "best_iou": 0.42, "depth_state": "unavailable", "depth_confirmed_matched": False, "candidate_count": 1}
                ], maxlen=48)
                self.a6_events_state = {
                    "detected_count": 0, "first_detected_ros": None,
                    "locked_count": 0, "first_locked_ros": None,
                    "verified": False, "verified_count": 0, "first_verified_ros": None,
                    "verified_evidence": None, "verified_sidecar_audit": None,
                    "reached": False, "reached_count": 0, "first_reached_ros": None,
                    "reached_evidence": None, "task_done_without_verified": False,
                }
                self.written = []
            def _write(self, level, event, **fields):
                self.written.append((event, fields))
            def _failure_record_context_locked(self, *args, **kwargs):
                pass
            def _snapshot(self):
                return {"a6_target_events": dict(self.a6_events_state)}

        m = DummyMetrics()
        import rospy
        orig_now = rospy.Time.now
        rospy.Time.now = lambda: NS(to_sec=lambda: 110.5)
        try:
            for payload in (
                {"event": "target_semantic_detected", "task_id": "yellow_cup", "target_track_id": "t:1"},
                {"event": "target_semantic_locked", "task_id": "yellow_cup", "target_track_id": "t:1"},
                {"event": "found_verified", "task_id": "yellow_cup", "target_track_id": "t:1", "label": "yellow cup", "basis": "multiview_geometry", "image_stamp": 110.0, "pose": [1.0, 2.0, 0.0], "independent_frames": 3},
                {"event": "target_semantic_reached", "task_id": "yellow_cup", "target_track_id": "t:1", "verified_basis": "multiview_geometry", "image_stamp": 110.2, "pose": [1.5, 2.0, 0.0], "completion_evidence": "close_box"},
            ):
                m.on_goal_arbitration(NS(data=json.dumps(payload)))
            m.on_task_done(NS(data=True))
        finally:
            rospy.Time.now = orig_now

        self.assertTrue(m.a6_events_state["verified"])
        self.assertTrue(m.a6_events_state["reached"])
        self.assertFalse(m.a6_events_state["task_done_without_verified"])
        audit = m.a6_events_state["verified_sidecar_audit"]
        self.assertEqual(audit["truth_match"], "matched")
        self.assertEqual(audit["depth_status"], "no_depth_frames_received")
        top_events = [e for e, _ in m.written]
        self.assertIn("found_verified", top_events)
        self.assertIn("target_semantic_reached", top_events)
        # Unverified task_done must flag task_done_without_verified inside completion_snapshot too.
        m2 = DummyMetrics()
        rospy.Time.now = lambda: NS(to_sec=lambda: 112.0)
        try:
            m2.on_task_done(NS(data=True))
        finally:
            rospy.Time.now = orig_now
        self.assertTrue(m2.a6_events_state["task_done_without_verified"])
        tc = [f for e, f in m2.written if e == "task_completed"][-1]
        self.assertTrue(tc["completion_snapshot"]["metrics"]["a6_target_events"]["task_done_without_verified"])



    def test_find_only_mode_is_off_by_default_and_gated_when_enabled(self):
        from goal_manager_goal_arbitration import GoalManagerGoalArbitrationMixin

        class StubGM(GoalManagerGoalArbitrationMixin):
            def __init__(self, find_only):
                self.newgen_a6 = True
                self.newgen_a6_find_only = find_only
                self.task_done_published = False
                self.target_done_policy = "visual_target"
                self.target_done_require_locked = True
                self.current_state = 0
                self.target_follow_min_score = 0.20
                self.target_track_id = "yellow_cup:yellow cup:1"
                self.target_approach_track_id = ""
                self.target_close_hits = 0
                self.target_close_since = None
                self.target_completed_segments = 0
                self.target_last_heading_source_stamp = 100.3
                self.latest_pose = NS(x=0.0, y=0.7, theta=0.0)
                self.latest_dets = NS(target_dets=[NS(label="yellow cup", score=0.75, cx=0.5, cy=0.5, w=0.04, h=0.04)])
                self.pub_task_done = NS(publish=lambda msg: setattr(self, "_published_done", bool(msg.data)))
                self._published_done = False
                self.events = []
                self.a6_events = TargetSemanticEventTracker()
                self.a6_events.active_track_id = self.target_track_id
                self.a6_events.label = "yellow cup"
                self.a6_events.task_id = "yellow_cup"
                self.a6_events.verified_emitted = True
                self.a6_events.verified_record = {"basis": "multiview_geometry"}

            def target_detection_for_track(self, msg):
                return msg.target_dets[0] if msg and msg.target_dets else None

            def reset_target_close_confirmation(self):
                pass

            def publish_goal_arbitration(self, name, **kw):
                self.events.append((name, kw))

        gm_default = StubGM(find_only=False)
        gm_default.maybe_publish_task_done(100.5)
        self.assertFalse(gm_default.task_done_published)
        self.assertFalse(gm_default._published_done)

        gm_find = StubGM(find_only=True)
        gm_find.maybe_publish_task_done(100.5)
        self.assertTrue(gm_find.task_done_published)
        self.assertTrue(gm_find._published_done)
        self.assertTrue(any(n == "target_task_completed" and kw.get("completion_evidence") == "found_verified_find_only" for n, kw in gm_find.events))


if __name__ == "__main__":
    unittest.main()
