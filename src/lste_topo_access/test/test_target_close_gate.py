"""Regression for fresh negative close evidence releasing a navigation hold."""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from goal_manager_goal_arbitration import GoalManagerGoalArbitrationMixin  # noqa: E402
from goal_manager_target_completion import GoalManagerTargetCompletionMixin  # noqa: E402


class Stamp:
    def __init__(self, secs, nsecs=0, seq=0):
        self.secs = int(secs)
        self.nsecs = int(nsecs)
        self.seq = int(seq)

    def to_sec(self):
        return self.secs + self.nsecs / 1e9


class CloseGateFixture(GoalManagerGoalArbitrationMixin):
    maybe_publish_task_done = GoalManagerGoalArbitrationMixin.maybe_publish_task_done

    def __init__(self):
        self.task_done_published = False
        self.target_done_require_locked = False
        self.current_state = 0
        self.target_close_completion_eligible = lambda: True
        self.latest_dets = SimpleNamespace(
            header=SimpleNamespace(stamp=Stamp(19, seq=2))
        )
        self.target_done_max_detection_age = 2.0
        self.target_detection_for_track = lambda _message: SimpleNamespace(
            score=0.8, w=0.02, h=0.02
        )
        self.target_close_score_threshold = lambda: 0.2
        self.target_detection_is_close = lambda _det: False
        self.target_close_last_stamp = (18, 0, 1)
        self.target_close_since = 10.0
        self.target_close_last_seen = 18.0
        self.target_close_hits = 1
        self.target_close_last_stamp_before = self.target_close_last_stamp
        self.target_close_wait_reported = True
        self.navigation_hold_active = True
        self.target_close_confirmation_grace = lambda: 20.0
        self.hold_events = []
        self.events = []

    def reset_target_close_confirmation(self):
        self.target_close_since = None
        self.target_close_hits = 0
        self.target_close_last_stamp = None
        self.target_close_last_seen = None
        self.target_close_wait_reported = False

    def set_navigation_hold(self, active, reason):
        self.navigation_hold_active = bool(active)
        self.hold_events.append((bool(active), str(reason)))

    def publish_goal_arbitration(self, event, **fields):
        self.events.append((event, fields))


class TargetCloseGateTest(unittest.TestCase):
    def test_fresh_negative_frame_releases_hold_immediately(self):
        fixture = CloseGateFixture()
        fixture.maybe_publish_task_done(20.0)

        self.assertFalse(fixture.navigation_hold_active)
        self.assertEqual(fixture.target_close_hits, 0)
        self.assertEqual(
            fixture.hold_events[-1],
            (False, "fresh_close_evidence_rejected"),
        )

    def test_terminal_track_continuity_bridges_box_size_dip(self):
        fixture = CloseGateFixture()
        fixture.target_completed_segments = 1
        fixture.target_follow_confirmed = True
        fixture.target_track_id = "yellow_cup:yellow cup:1"
        fixture.target_approach_track_id = fixture.target_track_id
        fixture.target_segment_terminal_ready = True
        fixture.target_terminal_close_candidate_seen = True
        fixture.target_close_since = None
        fixture.target_close_last_seen = None
        fixture.target_close_hits = 0
        fixture.target_close_last_stamp = None
        fixture.target_done_min_fresh_hits = 3
        fixture.target_done_min_hold_time = 0.3
        fixture.target_terminal_observation_eligible = lambda _det: True
        fixture.pub_task_done = SimpleNamespace(publish=lambda _msg: None)
        fixture.target_detection_is_close = lambda _det: False

        for stamp, now in (
            (Stamp(20, 0, 3), 20.0),
            (Stamp(20, 200000000, 4), 20.2),
            (Stamp(20, 400000000, 5), 20.4),
        ):
            fixture.latest_dets.header.stamp = stamp
            fixture.latest_dets.header.seq = stamp.seq
            fixture.maybe_publish_task_done(now)

        self.assertTrue(fixture.task_done_published)
        self.assertIn(
            "target_terminal_observation_started",
            [event for event, _fields in fixture.events],
        )
        self.assertIn(
            "target_terminal_observation_confirmed",
            [event for event, _fields in fixture.events],
        )


class LockedCloseCompletionTest(unittest.TestCase):
    def manager(self):
        fixture = CloseGateFixture()
        fixture.current_state = 2
        fixture.target_done_require_locked = True
        fixture.target_done_require_close_evidence = True
        fixture.target_done_require_confirmed_track = True
        fixture.target_done_require_approach_terminal = False
        fixture.target_follow_confirmed = False
        fixture.target_completed_segments = 0
        fixture.target_track_id = "plant:green plant:1"
        fixture.target_approach_track_id = ""
        fixture.target_done_min_fresh_hits = 3
        fixture.target_done_min_hold_time = 0.3
        fixture.target_done_max_detection_age = 0.75
        fixture.target_done_min_score = 0.4
        fixture.target_done_min_box_width = 0.05
        fixture.target_done_min_box_height = 0.05
        fixture.target_follow_min_score = 0.2
        fixture.target_follow_min_box_size = 0.01
        fixture.target_close_score_threshold = lambda: 0.4
        fixture.target_detection_is_close = (
            GoalManagerTargetCompletionMixin.target_detection_is_close.__get__(fixture)
        )
        fixture.target_hypothesis_at_safe_standoff = lambda: False
        fixture.target_close_completion_eligible = lambda: False
        fixture.detection = SimpleNamespace(score=0.55, w=0.092, h=0.094)
        fixture.target_detection_for_track = lambda _msg: fixture.detection
        fixture.published = []
        fixture.pub_task_done = SimpleNamespace(
            publish=lambda message: fixture.published.append(message.data)
        )
        fixture.reset_target_close_confirmation()
        return fixture

    def frame(self, fixture, sequence, now=None, age=0.0):
        now = 20.0 + sequence * 0.2 if now is None else now
        source = now - age
        seconds = int(source)
        fixture.latest_dets.header.stamp = Stamp(
            seconds, int(round((source - seconds) * 1e9)), sequence
        )
        fixture.latest_dets.header.seq = sequence
        fixture.maybe_publish_task_done(now)

    def test_stationary_locked_close_track_completes_after_three_fresh_frames(self):
        fixture = self.manager()
        self.frame(fixture, 0)
        self.assertFalse(fixture.task_done_published)
        self.frame(fixture, 1)
        self.assertFalse(fixture.task_done_published)
        self.frame(fixture, 2)
        self.assertEqual(fixture.published, [True])
        self.assertEqual(fixture.target_close_hits, 3)
        # Completion evidence must not authorize geometry-free navigation.
        self.assertFalse(fixture.target_follow_confirmed)

    def test_repeated_timer_ticks_do_not_turn_one_frame_into_three_votes(self):
        fixture = self.manager()
        self.frame(fixture, 0)
        for now in [20.1, 20.2, 20.4]:
            fixture.maybe_publish_task_done(now)
        self.assertEqual(fixture.target_close_hits, 1)
        self.assertFalse(fixture.task_done_published)

    def test_unlocked_states_and_strict_terminal_policy_remain_blocked(self):
        for state, terminal in [(0, False), (1, False), (3, False), (2, True)]:
            with self.subTest(state=state, terminal=terminal):
                fixture = self.manager()
                fixture.target_done_require_locked = False
                fixture.current_state = state
                fixture.target_done_require_approach_terminal = terminal
                for index in range(3):
                    self.frame(fixture, index)
                self.assertFalse(fixture.task_done_published)

    def test_low_score_small_missing_stale_and_untracked_evidence_cannot_complete(self):
        for case in ["low_score", "small", "missing", "stale", "untracked", "no_close_policy"]:
            with self.subTest(case=case):
                fixture = self.manager()
                if case == "low_score":
                    fixture.detection.score = 0.39
                elif case == "small":
                    fixture.detection.w = fixture.detection.h = 0.049
                elif case == "missing":
                    fixture.detection = None
                elif case == "untracked":
                    fixture.target_track_id = ""
                elif case == "no_close_policy":
                    fixture.target_done_require_close_evidence = False
                for index in range(3):
                    self.frame(fixture, index, age=2.0 if case == "stale" else 0.0)
                self.assertFalse(fixture.task_done_published)

    def test_fresh_negative_resets_the_partial_close_vote(self):
        fixture = self.manager()
        self.frame(fixture, 0)
        self.frame(fixture, 1)
        detection = fixture.detection
        fixture.detection = None
        self.frame(fixture, 2)
        self.assertEqual(fixture.target_close_hits, 0)
        fixture.detection = detection
        self.frame(fixture, 3)
        self.frame(fixture, 4)
        self.assertFalse(fixture.task_done_published)
        self.frame(fixture, 5)
        self.assertEqual(fixture.published, [True])

    def test_three_frames_still_need_the_configured_hold_time(self):
        fixture = self.manager()
        for index, now in enumerate([20.0, 20.1, 20.2]):
            self.frame(fixture, index, now=now)
        self.assertEqual(fixture.target_close_hits, 3)
        self.assertFalse(fixture.task_done_published)
        self.frame(fixture, 3, now=20.4)
        self.assertEqual(fixture.published, [True])


if __name__ == "__main__":
    unittest.main()
