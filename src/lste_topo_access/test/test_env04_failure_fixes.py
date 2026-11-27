"""Unit tests for the four minimal-regression env04 failure fixes.

Covers:
1. GP portal authentication entry_approach dedupe (no infinite redispatch).
2. Bound portal source_place_id alignment (no spurious hypothesis_missing)
   and single-shot cross-Place restore under global frontier starvation.
3. GoalManager context_state_hold_time must not swallow CATCH_TARGET_MODE
   (STATE_LOCKED / Sus-A), while preserving PASS / Sus-C anti-flicker hold.
4. run_ten_attempts waits for task_done=true by default instead of stopping
   immediately on perception LOCKED (opt-in via --stop-on-locked).
"""

import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
TOOLS = Path(__file__).resolve().parents[3] / "scripts" / "tools"
for entry in (str(SCRIPTS), str(TOOLS)):
    if entry not in sys.path:
        sys.path.insert(0, entry)

import goal_manager_input_callbacks as gm_cb  # noqa: E402
from global_frontier_event_callbacks import GlobalFrontierEventCallbacksMixin  # noqa: E402
from global_frontier_execution_resolution import GlobalFrontierExecutionResolutionMixin  # noqa: E402
from global_frontier_models import PortalSource  # noqa: E402
from global_frontier_portal_authentication import DoorwayAuthentication  # noqa: E402
from global_frontier_portal_selection import GlobalFrontierPortalSelectionMixin  # noqa: E402
from gp_branch_frontier import GPBranchFrontierMixin  # noqa: E402
import run_ten_attempts as campaign  # noqa: E402


class _FakeMsg:
    def __init__(self, width=40, height=40, res=0.1, ox=0.0, oy=0.0):
        self.header = SimpleNamespace(frame_id="map", stamp=SimpleNamespace(to_sec=lambda: 100.0))
        self.info = SimpleNamespace(
            width=width,
            height=height,
            resolution=res,
            origin=SimpleNamespace(position=SimpleNamespace(x=ox, y=oy)),
        )


class EntryApproachLoopFixTest(unittest.TestCase):
    class _RouteHost(GPBranchFrontierMixin):
        def __init__(self, pose_xy, res=0.1):
            self.pose_odom = SimpleNamespace(x=pose_xy[0], y=pose_xy[1], theta=0.0)
            self.endpoint_terminal_wait_radius = 0.45
            self.active_portal_authentication_entry_approach = False
            self.active_portal_authentication_phase = "entering"
            self.last_map_epoch = 10
            self.clearance = 0.35
            self.gp_exploration_tree = SimpleNamespace(branches={20: {"id": 20, "opening_width": 1.4}})
            self.events = []
            self.finished = []
            self._res = res

        def transform_xy(self, _dst, _src, x, y):
            return (float(x), float(y))

        def xy_to_grid_cell(self, msg, x, y):
            col = int(math.floor((x - msg.info.origin.position.x) / msg.info.resolution))
            row = int(math.floor((y - msg.info.origin.position.y) / msg.info.resolution))
            if 0 <= row < msg.info.height and 0 <= col < msg.info.width:
                return (row, col)
            return None

        def cell_xy(self, msg, row, col):
            return (
                msg.info.origin.position.x + (col + 0.5) * msg.info.resolution,
                msg.info.origin.position.y + (row + 0.5) * msg.info.resolution,
            )

        def publish_status(self, name, **fields):
            self.events.append((name, fields))

        def finish_portal_authentication_branch(self, now=None):
            self.finished.append(now)

    def _steps_blocked_after(self, msg, max_x):
        steps = np.full((msg.info.height, msg.info.width), -1, dtype=int)
        for r in range(msg.info.height):
            for c in range(msg.info.width):
                x = msg.info.origin.position.x + (c + 0.5) * msg.info.resolution
                if x <= max_x:
                    steps[r, c] = int(round(x / msg.info.resolution))
        return steps

    def _auth(self):
        auth = DoorwayAuthentication(
            branch_id=20,
            node_id=8,
            gate_xy=(1.5, 2.0),
            destination_xy=(3.5, 2.0),
            required_depth=1.3,
        )
        auth.state = "entering"
        auth.source_xy = (0.5, 2.0)
        return auth

    def test_first_approach_allowed_then_duplicate_aborts_to_failure_return(self):
        msg = _FakeMsg(width=45, height=40, res=0.1, ox=0.0, oy=0.0)
        # Reachable up to x=2.2 (depth=0.7m past gate x=1.5, < required_depth 1.3m)
        steps = self._steps_blocked_after(msg, max_x=2.2)
        auth = self._auth()

        # Cycle 1: robot at (1.5, 2.0) -> first entry_approach should be selected
        host = self._RouteHost(pose_xy=(1.5, 2.0))
        cand1 = host._portal_authentication_route_candidate(msg, steps, auth)
        self.assertIsNotNone(cand1)
        self.assertTrue(host.active_portal_authentication_entry_approach)
        self.assertIsNotNone(auth.entry_approach_goal_odom)
        self.assertEqual(auth.state, "entering")

        # Terminal resolution at (2.05, 2.0): still not fully inside (depth 0.55 < 1.3).
        # Must NOT fail yet, but MUST record last_completed_entry_approach_odom.
        resolver = GlobalFrontierExecutionResolutionMixin()
        resolver.active_portal_authentication_phase = "entering"
        resolver.active_portal_authentication_entry_approach = True
        resolver.endpoint_terminal_wait_radius = 0.45
        resolver.mission_endpoint_only = True
        resolver.persistent_execution = True
        resolver.active_terminal_received = True
        resolver.active_route_id = 81
        resolver.active_route_kind = "frontier_endpoint"
        resolver.active_last_progress_signal = "terminal"
        resolver.place_departure = SimpleNamespace(active=False)
        resolver.pose_odom = SimpleNamespace(x=2.05, y=2.0, theta=0.0)
        resolver.active_portal_authentication = lambda: auth
        resolver.events = []
        resolver.publish_status = lambda name, **kw: resolver.events.append((name, kw))
        resolver.record_frontier_endpoint_observation = lambda *_a, **_kw: None
        resolver.release_active_frontier = lambda **_kw: None
        resolver.complete_portal_transition_arrival = lambda *_a, **_kw: None
        resolver.portal_auth_watchdog_stage_key = None
        resolver.portal_auth_watchdog_turn_started_at = None

        watchdog = SimpleNamespace(recovery_pending=False, stalled=False, post_turn_stalled=False, expired=False)
        resolver.resolve_active_route_terminal_or_failure(
            row=20, col=22, x=2.25, y=2.0, distance=0.20, waypoint_reached=True,
            route_steps=steps, resolution=0.1, now=101.0, portal_transition=False,
            active_component=None, route_distance=0.20, watchdog=watchdog,
        )
        self.assertEqual(auth.state, "entering")
        self.assertFalse(resolver.active_portal_authentication_entry_approach)
        self.assertIsNone(auth.entry_approach_goal_odom)
        self.assertIsNotNone(auth.last_completed_entry_approach_odom)

        # Cycle 2: interior still blocked at x<=2.2, robot at (2.05, 2.0).
        # Same approach point (~2.45) is within repeat_radius (0.55m) -> must abort to returning!
        host2 = self._RouteHost(pose_xy=(2.05, 2.0))
        cand2 = host2._portal_authentication_route_candidate(msg, steps, auth)
        self.assertEqual(auth.state, "returning")
        self.assertEqual(auth.failure_reason, "no_reachable_interior_entry_goal")
        self.assertFalse(host2.active_portal_authentication_entry_approach)
        self.assertIn(
            "portal_authentication_no_reachable_interior_goal",
            [name for name, _ in host2.events],
        )
        self.assertIsNotNone(cand2)

    def test_genuine_deeper_approach_still_allowed(self):
        msg = _FakeMsg(width=55, height=40, res=0.1, ox=0.0, oy=0.0)
        # Suppose step 1 finished at x=1.7, and new SLAM scan opened corridor to x=2.5 (still < required_depth 1.3+0.55=1.85 -> x=3.35)
        steps = self._steps_blocked_after(msg, max_x=2.5)
        auth = self._auth()
        auth.last_completed_entry_approach_odom = (1.7, 2.0)

        host = self._RouteHost(pose_xy=(1.7, 2.0))
        cand = host._portal_authentication_route_candidate(msg, steps, auth)
        self.assertIsNotNone(cand)
        self.assertEqual(auth.state, "entering")
        self.assertTrue(host.active_portal_authentication_entry_approach)

    def test_reset_for_retry_clears_completed_entry_approach(self):
        auth = self._auth()
        auth.entry_approach_goal_odom = (2.2, 2.0)
        auth.last_completed_entry_approach_odom = (2.2, 2.0)
        auth.reset_for_retry(now=50.0)
        self.assertIsNone(auth.entry_approach_goal_odom)
        self.assertIsNone(auth.last_completed_entry_approach_odom)


class BoundPortalAndStarvationRestoreTest(unittest.TestCase):
    class _Ledger:
        def __init__(self, records):
            self._records = {int(k): dict(v) for k, v in records.items()}

        def get(self, pid):
            return self._records.get(int(pid))

        def snapshot(self):
            return [dict(v) for v in self._records.values()]

        def refresh_projection(self, *_a, **_kw):
            return True

        @staticmethod
        def place_is_covered(region):
            if not isinstance(region, dict):
                return False
            return region.get("state") == "dormant" or int(region.get("endpoint_observations", 0) or 0) > 0

    class _WorkItems:
        def __init__(self, items=None):
            self._items = list(items or [])
            self.ensured = []
            self.reopened = []

        def snapshot(self):
            return list(self._items)

        def ensure_portal_entry(self, portal_id, place_id, gate_xy, priority, score, now):
            self.ensured.append((portal_id, place_id, gate_xy, priority, score, now))
            return 18

        def reopen_portal_entry(self, portal_id, now, reason):
            self.reopened.append((portal_id, now, reason))
            return 18

    def test_bound_portal_reused_when_physical_place_drifted_across_gate(self):
        host = GlobalFrontierPortalSelectionMixin()
        portal4 = {
            "id": 4,
            "source_place_id": 3,
            "destination_place_id": 4,
            "state": "selected",
            "physical_gate": [12.55, -1.40],
        }
        host.portal_hypothesis_ledger = self._Ledger({4: portal4})
        host.current_physical_place_id = 4  # Robot drifted across gate into Place 4
        host._bound_portal_source_ids = {4}
        host._bound_portal_source_places = {4: 3}  # Snapshot context was Place 3
        host._ensure_portal_hypothesis_probe = lambda *_a, **_kw: None

        req = SimpleNamespace(map_to_physical_xy=lambda x, y: (x, y), now=2315.0)
        src = PortalSource(0, 0, 0, 0, 0, 0, 0, 0, hypothesis_id=4)
        res = host._refresh_or_certify_portal_hypothesis(req, src, (12.55, -1.40), (12.41, -2.86), create=False)
        self.assertIsNotNone(res)
        self.assertEqual(res["id"], 4)

        # Unrelated portal not in _bound_portal_source_ids still rejected
        src_other = PortalSource(0, 0, 0, 0, 0, 0, 0, 0, hypothesis_id=9)
        host.portal_hypothesis_ledger._records[9] = {
            "id": 9, "source_place_id": 2, "destination_place_id": 5, "state": "selected",
        }
        res_other = host._refresh_or_certify_portal_hypothesis(req, src_other, (1.0, 1.0), (2.0, 2.0), create=False)
        self.assertIsNone(res_other)

    def _starvation_host(self, records, work_items=None, regions=None):
        host = GlobalFrontierPortalSelectionMixin()
        host.current_physical_place_id = 1
        host.portal_hypothesis_ledger = self._Ledger(records)
        host.place_work_items = self._WorkItems(work_items)
        regions = regions or {
            1: {"id": 1, "state": "dormant", "endpoint_observations": 2},
            2: {"id": 2, "state": "dormant", "endpoint_observations": 2},
            3: {"id": 3, "state": "dormant", "endpoint_observations": 2},
            4: {"id": 4, "state": "open", "endpoint_observations": 0},
        }
        host.region_memory = SimpleNamespace(by_id=lambda pid: regions.get(int(pid)))
        host.semantic_place_belief = SimpleNamespace(evidence=lambda _pid: None)
        host.target_belief = None
        host.target_region_claim_active = False
        host.pose_odom = SimpleNamespace(x=6.59, y=-0.69)
        host.events = []
        host.publish_status = lambda name, **kw: host.events.append((name, kw))
        return host

    def test_global_starvation_restores_cross_place_covered_exit_priority_once(self):
        portal4 = {
            "id": 4,
            "source_place_id": 3,
            "destination_place_id": 4,
            "state": "selected",
            "exploration_suppressed": True,
            "policy_skip_reason": "covered_place_exit_priority",
            "crossing_count": 0,
            "policy_restore_count": 0,
            "semantic_score": -1.0,
            "semantic_priority": 1,
            "physical_gate": [12.55, -1.40],
        }
        host = self._starvation_host({4: portal4})

        # Normal per-Place restore must remain False (preserves Smooth-DFS 42c9c50!)
        self.assertFalse(host._restore_portal_entries_if_exhausted(now=2372.0))

        # Global starvation restore recovers Portal 4 across Places once
        self.assertTrue(host._restore_suppressed_portal_on_global_starvation(now=2372.0))
        live = host.portal_hypothesis_ledger.get(4)
        self.assertFalse(live["exploration_suppressed"])
        self.assertEqual(live["policy_restore_count"], 1)
        self.assertEqual(live["policy_restore_reason"], "global_starvation_recovery")
        self.assertEqual(host.place_work_items.ensured[0][:2], (4, 3))

        # Strict 1-shot budget: even if re-suppressed, cannot restore a second time
        live["exploration_suppressed"] = True
        live["policy_skip_reason"] = "covered_place_exit_priority"
        self.assertFalse(host._restore_suppressed_portal_on_global_starvation(now=2402.0))

    def test_global_starvation_blocked_when_open_work_or_portal_exists(self):
        portal4 = {
            "id": 4, "source_place_id": 3, "destination_place_id": 4,
            "state": "selected", "exploration_suppressed": True,
            "policy_skip_reason": "covered_place_exit_priority",
            "crossing_count": 0, "policy_restore_count": 0,
            "physical_gate": [12.55, -1.40],
        }
        host_work = self._starvation_host(
            {4: portal4},
            work_items=[{"place_id": 2, "state": "unresolved", "kind": "frontier_observation"}],
        )
        self.assertFalse(host_work._restore_suppressed_portal_on_global_starvation(now=2372.0))

        live_portal = {
            "id": 5, "source_place_id": 2, "destination_place_id": 4,
            "state": "certified", "exploration_suppressed": False,
            "crossing_count": 0, "physical_gate": [1.0, 2.0],
        }
        host_portal = self._starvation_host({4: portal4, 5: live_portal})
        self.assertFalse(host_portal._restore_suppressed_portal_on_global_starvation(now=2372.0))

    def test_force_region_recovery_replan_triggers_global_starvation_restore(self):
        class _CallbackHost(GlobalFrontierEventCallbacksMixin):
            pass

        host = _CallbackHost()
        host.task_done = False
        host.active_frontier = None
        host.active_route_id = 0
        host.active_goal_transaction_id = 0
        host.active_graph_transaction_id = 0
        host.active_route_kind = ""
        host.active_portal_authentication_phase = ""
        host.active_portal_authentication_entry_approach = False
        host.deferred_replan_request = None
        host.place_departure = SimpleNamespace(active=False)
        host.decision_wake_scheduler = None
        host.region_memory = SimpleNamespace(reactivate_dormant=lambda *_a, **_kw: 0)
        host.events = []
        host.publish_status = lambda name, **kw: host.events.append((name, kw))
        called = []
        host._restore_suppressed_portal_on_global_starvation = lambda now=None: called.append(now) or True
        host.release_active_frontier = lambda **_kw: None
        host.clear_active_route_history = lambda: None
        host.active_visited_odom_cells = set()
        host._clear_active_post_turn_watchdog = lambda: None
        host.clear_prefetched_frontier = lambda: None
        host.local_egress_place_lease = SimpleNamespace(clear=lambda: None)
        host.trigger_planning_wake = lambda *_a, **_kw: None
        host.pending_replan_request_id = None
        host.pending_replan_reason = ""
        host.semantic_hint_map = None
        host.semantic_hint_until = 0.0
        host.semantic_hint_pursuit = False
        host.target_region_claim_active = False
        host.target_region_claim_place_id = None
        host.target_reinspection_pending = False
        host.target_reinspection_hint_map = None
        host.target_reinspection_until = 0.0

        import global_frontier_event_callbacks as ev_mod
        old_rospy = ev_mod.rospy
        ev_mod.rospy = SimpleNamespace(
            Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=lambda: 2372.0)),
            loginfo=lambda *_a, **_kw: None,
            logwarn=lambda *_a, **_kw: None,
        )
        try:
            msg = SimpleNamespace(data=json.dumps({
                "event": "replan_request",
                "request_id": 1,
                "reason": "frontier_successor_starvation",
                "force_region_recovery": True,
            }))
            host.on_replan_request(msg)
        finally:
            ev_mod.rospy = old_rospy
        self.assertEqual(len(called), 1)


class GoalManagerContextHoldFixTest(unittest.TestCase):
    def _gm(self, now_val=100.0):
        class _GM(gm_cb.GoalManagerInputCallbacksMixin):
            def mode_from_state(self, state, subtype):
                if state == gm_cb.STATE_LOCKED:
                    return gm_cb.CATCH_TARGET_MODE
                if state == 1:
                    if subtype == "Sus-A":
                        return gm_cb.CATCH_TARGET_MODE
                    if subtype == "Sus-B":
                        return gm_cb.CATCH_CTX_MODE
                return "explore_pass_mode"

            def target_tracking_active(self, _now):
                return False

            def reset_target_close_confirmation(self):
                self.reset_called = True

        gm = _GM()
        gm.current_state = 1
        gm.current_subtype = "Sus-B"
        gm.last_state = 1
        gm.latest_state_msg = None
        gm.locked_enter_time = None
        gm.target_done_require_locked = False
        gm.base_mode = gm_cb.CATCH_CTX_MODE
        gm.effective_mode = gm_cb.CATCH_CTX_MODE
        gm.context_state_hold_time = 4.0
        gm.ctx_state_hold_until = now_val + 3.8
        gm.next_update_time = 999.0
        gm.reset_called = False
        return gm

    def test_state_locked_and_sus_a_bypass_context_hold(self):
        old_rospy = gm_cb.rospy
        gm_cb.rospy = SimpleNamespace(
            Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=lambda: 100.0)),
            loginfo=lambda *_a, **_kw: None,
            loginfo_throttle=lambda *_a, **_kw: None,
        )
        try:
            gm_lock = self._gm(100.0)
            gm_lock.apply_state(SimpleNamespace(state=gm_cb.STATE_LOCKED, subtype=""))
            self.assertEqual(gm_lock.base_mode, gm_cb.CATCH_TARGET_MODE)
            self.assertEqual(gm_lock.effective_mode, gm_cb.CATCH_TARGET_MODE)

            gm_susa = self._gm(100.0)
            gm_susa.apply_state(SimpleNamespace(state=1, subtype="Sus-A"))
            self.assertEqual(gm_susa.base_mode, gm_cb.CATCH_TARGET_MODE)
            self.assertEqual(gm_susa.effective_mode, gm_cb.CATCH_TARGET_MODE)
        finally:
            gm_cb.rospy = old_rospy

    def test_transient_pass_still_held_in_context_mode(self):
        old_rospy = gm_cb.rospy
        gm_cb.rospy = SimpleNamespace(
            Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=lambda: 100.0)),
            loginfo=lambda *_a, **_kw: None,
            loginfo_throttle=lambda *_a, **_kw: None,
        )
        try:
            gm_pass = self._gm(100.0)
            gm_pass.apply_state(SimpleNamespace(state=0, subtype=""))
            self.assertEqual(gm_pass.base_mode, gm_cb.CATCH_CTX_MODE)
            self.assertEqual(gm_pass.effective_mode, gm_cb.CATCH_CTX_MODE)
        finally:
            gm_cb.rospy = old_rospy


class RunTenAttemptsCompletionPolicyTest(unittest.TestCase):
    def test_default_records_locked_without_stopping_attempt(self):
        result = {"status": "running", "reason": None}
        ev = {"kind": "state", "state": 2, "ros": 2860.0}
        ended = campaign.apply_locked_observation(
            result, ev, source="state_recorder", stop_on_locked=False,
        )
        self.assertFalse(ended)
        self.assertEqual(result["status"], "running")
        self.assertTrue(result["locked_seen"])
        self.assertEqual(result["locked_event"], ev)
        self.assertEqual(result["locked_source"], "state_recorder")

    def test_opt_in_stop_on_locked_marks_success(self):
        result = {"status": "running", "reason": None}
        ev = {"kind": "state", "state": 2, "ros": 2860.0}
        ended = campaign.apply_locked_observation(
            result, ev, source="state_recorder", stop_on_locked=True,
        )
        self.assertTrue(ended)
        self.assertEqual(result["status"], "success")
        self.assertEqual(result["reason"], "target_locked")
        self.assertEqual(result["completion_event"], ev)




class DurableEgressCostmapResnapTest(unittest.TestCase):
    def _make_explorer(self, invalid_points):
        import numpy as np
        from global_frontier_portal_egress import GlobalFrontierPortalEgressMixin

        class DummyExplorer(GlobalFrontierPortalEgressMixin):
            clearance = 0.0
            teb_xy_goal_tolerance = 0.35

            @staticmethod
            def cell_xy(message, row, col):
                res = float(message.info.resolution)
                ox = float(message.info.origin.position.x)
                oy = float(message.info.origin.position.y)
                return (ox + (col + 0.5) * res, oy + (row + 0.5) * res)

            @staticmethod
            def nearest_reachable_cell(message, route_steps, x, y):
                res = float(message.info.resolution)
                ox = float(message.info.origin.position.x)
                oy = float(message.info.origin.position.y)
                col = max(0, min(route_steps.shape[1] - 1, int((x - ox) / res)))
                row = max(0, min(route_steps.shape[0] - 1, int((y - oy) / res)))
                return row, col

            @staticmethod
            def candidate_costmap_distance(validation, x, y):
                if validation is None:
                    return None
                for ix, iy in invalid_points:
                    if abs(x - ix) < 0.06 and abs(y - iy) < 0.06:
                        return None
                return 1.0

        msg = SimpleNamespace(
            info=SimpleNamespace(
                resolution=0.1,
                origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0)),
            )
        )
        route_steps = np.ones((20, 40), dtype=np.int32)
        return DummyExplorer(), msg, route_steps

    def test_resnaps_when_initial_endpoint_fails_costmap_margin(self):
        # gate at (1.0, 1.0), inside at (0.0, 1.0) -> target around (1.85, 1.0) -> cell (10, 18) -> (1.85, 1.05)
        explorer, msg, route_steps = self._make_explorer(invalid_points=[(2.05, 1.05)])
        endpoint = explorer._durable_egress_endpoint(
            msg,
            route_steps,
            gate_xy=(1.0, 1.0),
            inside_xy=(0.0, 1.0),
            minimum_depth=0.45,
            costmap_validation=("val",),
        )
        self.assertIsNotNone(endpoint)
        row, col, goal = endpoint
        self.assertNotEqual((row, col), (10, 20))
        self.assertIsNotNone(
            explorer.candidate_costmap_distance(("val",), goal[0], goal[1])
        )

    def test_keeps_original_endpoint_when_costmap_valid(self):
        explorer, msg, route_steps = self._make_explorer(invalid_points=[])
        endpoint = explorer._durable_egress_endpoint(
            msg,
            route_steps,
            gate_xy=(1.0, 1.0),
            inside_xy=(0.0, 1.0),
            minimum_depth=0.45,
            costmap_validation=("val",),
        )
        self.assertEqual(endpoint[:2], (10, 20))




class ReleaseObservedAuthPhaseGuardTest(unittest.TestCase):
    def test_release_if_active_frontier_observed_skips_portal_authentication_phase(self):
        from global_frontier_execution_resolution import GlobalFrontierExecutionResolutionMixin

        class DummyResolver(GlobalFrontierExecutionResolutionMixin):
            active_portal_authentication_phase = "entering"
            dead_end_check_distance = 1.0

            def active_endpoint_observed_from_map(self, *args, **kwargs):
                raise AssertionError("should not inspect map observation during portal auth")

        resolver = DummyResolver()
        self.assertFalse(
            resolver.release_if_active_frontier_observed(
                None, None, None, 0, 0, 1.0, 2.0, (1.0, 2.0), 0.3, 0.3, None,
            )
        )




class TerminalRecordingAuthEntryApproachTest(unittest.TestCase):
    def test_record_execution_terminal_records_entry_approach_and_skips_mark_observed(self):
        from global_frontier_terminal_recording import GlobalFrontierTerminalRecordingMixin

        published = []
        observed_calls = []

        class DummyAuth:
            node_id = 9
            branch_id = 26
            state = "entering"
            entry_approach_goal_odom = (22.68, -12.64)
            last_completed_entry_approach_odom = None

            def update_entry(self, pose_xy):
                pass

            def request_failure_return(self, reason, pose_xy=None):
                raise AssertionError("should not request_failure_return on entry_approach")

        auth = DummyAuth()

        class DummyRecorder(GlobalFrontierTerminalRecordingMixin):
            active_terminal_received = False
            active_route_kind = "frontier_endpoint"
            active_portal_gate_xy = None
            active_place_hops = 0
            active_frontier_component = None
            active_frontier_region_id = None
            active_portal_authentication_phase = "entering"
            active_portal_authentication_entry_approach = True
            pose_odom = SimpleNamespace(x=22.47, y=-12.07)
            place_departure = SimpleNamespace(active=False)

            def active_portal_authentication(self):
                return auth

            def publish_status(self, event, **kwargs):
                published.append((event, kwargs))

            def close_stagnant_place_after_terminal(self, completed):
                raise AssertionError("should not close place during portal auth")

            def mark_frontier_observed(self, *args, **kwargs):
                observed_calls.append(args)
                return None

            def remember_completed_observation_source(self, region):
                pass

        rec = DummyRecorder()
        rec.record_execution_terminal((0, 0, 22.68, -12.64))
        self.assertEqual(auth.last_completed_entry_approach_odom, (22.68, -12.64))
        self.assertFalse(rec.active_portal_authentication_entry_approach)
        self.assertIsNone(auth.entry_approach_goal_odom)
        self.assertEqual(observed_calls, [])
        self.assertEqual(
            [e for e, _ in published],
            ["portal_authentication_entry_approach_terminal"],
        )




class PortalRetryDeepeningTest(unittest.TestCase):
    def test_select_pending_portal_retry_deepens_goal_when_robot_already_within_tolerance(self):
        import numpy as np
        from global_frontier_portal_recovery import GlobalFrontierPortalRecoveryMixin

        class DummyRecovery(GlobalFrontierPortalRecoveryMixin):
            teb_xy_goal_tolerance = 0.5
            graph_route_planner_enabled = False
            pending_portal_retry = SimpleNamespace(
                failed_route_id=55,
                source_region_id=4,
                goal_xy=(1.55, 0.55),
                failure_reason="physical_destination_side_not_reached",
                portal_gate_xy=(0.55, 0.55),
            )

            @staticmethod
            def nearest_reachable_cell(message, route_steps, x, y):
                col = max(0, min(route_steps.shape[1] - 1, int(x / 0.1)))
                row = max(0, min(route_steps.shape[0] - 1, int(y / 0.1)))
                return row, col

            @staticmethod
            def cell_xy(message, row, col):
                return ((col + 0.5) * 0.1, (row + 0.5) * 0.1)

            @staticmethod
            def candidate_costmap_distance(validation, x, y):
                return 1.0

            @staticmethod
            def navfn_goal_reachable(robot_map, goal, frame):
                return True

            @staticmethod
            def component_at_map_position(*args):
                return None

            def publish_status(self, *args, **kwargs):
                pass

        rec = DummyRecovery()
        snap = SimpleNamespace(
            message=SimpleNamespace(
                header=SimpleNamespace(frame_id="map"),
                info=SimpleNamespace(resolution=0.1),
            ),
            route_graph=SimpleNamespace(
                route_steps=np.ones((12, 30), dtype=np.int32),
                validation=None,
            ),
            map_context=SimpleNamespace(components=None, known_free=None),
            robot_map=(1.25, 0.55),
        )
        cand, mode, wait = rec.select_pending_portal_retry(snap)
        self.assertIsNotNone(cand)
        self.assertFalse(wait)
        self.assertGreater(cand[2], 1.8)




class CommittedEdgeSelectedAdjacencyTest(unittest.TestCase):
    def test_committed_crossed_edge_in_selected_state_keeps_unresolved_path(self):
        from global_frontier_portal_belief import PortalHypothesisLedger

        ledger = PortalHypothesisLedger()
        p2, _ = ledger.certify(1, (8.0, 0.0), (9.5, 0.0), now=1.0)
        ledger.crossed(p2["id"], now=1.5)
        ledger.bind_destination(p2["id"], 3, now=2.0)

        p4, _ = ledger.certify(3, (12.5, -1.2), (12.5, -2.9), now=3.0)
        ledger.crossed(p4["id"], now=3.5)
        ledger.bind_destination(p4["id"], 4, now=4.0)
        # Reverse egress re-selects the already-committed edge -> state="selected"
        ledger.select(p4["id"], now=5.0)
        self.assertEqual(ledger.get(p4["id"])["state"], "selected")

        class DummyMemory:
            @staticmethod
            def by_id(pid):
                return {"id": pid, "state": "covered", "observations": 1}

        class DummyWorkItems:
            @staticmethod
            def unresolved_count(pid):
                return 1 if pid == 4 else 0

        self.assertTrue(
            ledger.has_unresolved_path(
                3,
                place_memory=DummyMemory(),
                work_item_ledger=DummyWorkItems(),
            )
        )



class TargetReinspectionPendingTest(unittest.TestCase):
    def setUp(self):
        from goal_manager_target_follow import GoalManagerTargetFollowMixin

        self.host = GoalManagerTargetFollowMixin()
        self.host.target_observation_gate = SimpleNamespace(
            loss_certified=lambda _track_id: False,
        )
        self.host.target_track_id = "target-1"
        self.host.target_reinspection_pending = True
        self.host.last_goal_source = "target"
        self.host.last_goal = None
        self.host.teb_terminal_goal = None
        self.host.fresh_global_frontier_goal = Mock(return_value=None)
        self.host.goal_from_frontiers_prior = Mock(return_value=object())
        self.host.release_target_follow_to_frontier = Mock()
        self.host.set_navigation_hold = Mock()

    def tearDown(self):
        self.host.release_target_follow_to_frontier.assert_not_called()
        self.host.set_navigation_hold.assert_not_called()
        self.assertTrue(self.host.target_reinspection_pending)

    def test_pending_reinspection_reuses_fresh_goal_on_repeated_ticks(self):
        fresh = object()
        self.host.fresh_global_frontier_goal.return_value = fresh
        self.host.last_goal_source = "global_slam_frontier"
        self.host.last_goal = object()

        for now in (100.0, 100.2):
            self.assertIs(self.host._request_target_reinspection(now), fresh)
            self.assertEqual(self.host.goal_source, "global_slam_frontier")
        self.host.goal_from_frontiers_prior.assert_not_called()

    def test_pending_reinspection_keeps_active_frontier_goal_on_repeated_ticks(self):
        self.host.last_goal_source = "global_slam_frontier"
        self.host.last_goal = object()
        prior = self.host.goal_from_frontiers_prior.return_value

        for now in (100.0, 100.2):
            self.assertIs(self.host._request_target_reinspection(now), prior)
        self.assertEqual(self.host.goal_from_frontiers_prior.call_count, 2)

    def test_pending_reinspection_waits_without_releasing_again(self):
        for source, goal, terminal in (
            ("target", object(), None),
            ("global_slam_frontier", None, None),
            ("global_slam_frontier", object(), object()),
        ):
            with self.subTest(source=source, goal=goal, terminal=terminal):
                self.host.last_goal_source = source
                self.host.last_goal = goal
                self.host.teb_terminal_goal = terminal
                for now in (100.0, 100.2):
                    self.assertIsNone(self.host._request_target_reinspection(now))
        self.host.goal_from_frontiers_prior.assert_not_called()


class TargetReinspectionRouteReadyTest(unittest.TestCase):
    def setUp(self):
        from goal_manager_frontier import GoalManagerFrontierMixin

        self.host = GoalManagerFrontierMixin()
        self.host.global_frontier_enabled = True
        self.host.target_reinspection_pending = True
        self.host.global_frontier_route_id = 7
        self.host.latest_global_frontier_goal = object()
        self.host.global_frontier_graph_transaction_id = 0
        self.host.global_frontier_graph_action = ""
        self.host.frontier_replan_pending_id = 42
        self.host.frontier_replan_ready_id = 42
        # Disable the active-frontier fallback to isolate replan readiness.
        self.host.last_goal_source = "target"
        self.host.teb_terminal_goal = object()

    def test_matching_replan_ids_activate_route_without_reinspect_graph_action(self):
        for action in ("", "observe_frontier"):
            with self.subTest(graph_action=action):
                self.host.global_frontier_graph_action = action
                self.assertTrue(self.host.target_reinspection_route_active())

    def test_route_requires_pending_enabled_goal_route_and_matching_positive_ids(self):
        for changes in (
            {"global_frontier_enabled": False},
            {"target_reinspection_pending": False},
            {"latest_global_frontier_goal": None},
            {"global_frontier_route_id": 0},
            {"frontier_replan_pending_id": 0, "frontier_replan_ready_id": 0},
            {"frontier_replan_ready_id": 41},
        ):
            with self.subTest(changes=changes):
                original = {name: getattr(self.host, name) for name in changes}
                for name, value in changes.items():
                    setattr(self.host, name, value)
                try:
                    self.assertFalse(self.host.target_reinspection_route_active())
                finally:
                    for name, value in original.items():
                        setattr(self.host, name, value)


class SimClockFreezeTest(unittest.TestCase):
    def test_freeze_requires_both_metrics_and_pose_to_be_stale(self):
        for metrics_age, pose_age, expected in (
            (151.0, 151.0, True),
            (151.0, 1.0, False),
            (1.0, 151.0, False),
            (1.0, 1.0, False),
        ):
            with self.subTest(metrics_age=metrics_age, pose_age=pose_age):
                self.assertIs(
                    campaign.detect_sim_clock_freeze(
                        {"_wall": 1000.0 - metrics_age},
                        {"wall": 1000.0 - pose_age},
                        now_wall=1000.0,
                        stall_seconds=300.0,
                    ),
                    expected,
                )

    def test_freeze_threshold_has_sixty_second_floor_and_scales_with_stall_limit(self):
        for stall_seconds, age, expected in (
            (60.0, 59.0, False),
            (60.0, 61.0, True),
            (300.0, 149.0, False),
            (300.0, 151.0, True),
            (600.0, 299.0, False),
            (600.0, 301.0, True),
        ):
            with self.subTest(stall_seconds=stall_seconds, age=age):
                self.assertIs(
                    campaign.detect_sim_clock_freeze(
                        {"_wall": 1000.0 - age},
                        {"wall": 1000.0 - age},
                        now_wall=1000.0,
                        stall_seconds=stall_seconds,
                    ),
                    expected,
                )




class TargetReinspectionIdempotencyTest(unittest.TestCase):
    def test_request_target_reinspection_is_idempotent_while_pending(self):
        from goal_manager_target_follow import GoalManagerTargetFollowMixin

        release_calls = []
        prior_calls = []

        class DummyGate:
            @staticmethod
            def loss_certified(track_id):
                return False

        class DummyGM(GoalManagerTargetFollowMixin):
            target_observation_gate = DummyGate()
            target_track_id = "yellow_cup:1"
            target_reinspection_pending = False
            target_execution_state = ""
            goal_source = ""
            last_goal_source = ""
            teb_terminal_goal = None
            last_goal = None
            _fresh_goal = None

            def set_navigation_hold(self, hold, reason):
                pass

            def release_target_follow_to_frontier(self, now, **kwargs):
                release_calls.append((now, kwargs))
                return None

            def fresh_global_frontier_goal(self, now):
                return self._fresh_goal

            def goal_from_frontiers_prior(self):
                prior_calls.append(True)
                return "prior_goal"

        gm = DummyGM()
        # 1st call: triggers release_target_follow_to_frontier once
        self.assertIsNone(gm._request_target_reinspection(10.0))
        self.assertTrue(gm.target_reinspection_pending)
        self.assertEqual(len(release_calls), 1)

        # 2nd call while waiting (fresh is None): does NOT re-release
        self.assertIsNone(gm._request_target_reinspection(10.2))
        self.assertEqual(len(release_calls), 1)

        # 3rd call when fresh frontier arrives: returns it without re-releasing
        gm._fresh_goal = "fresh_frontier"
        self.assertEqual(gm._request_target_reinspection(10.4), "fresh_frontier")
        self.assertEqual(gm.goal_source, "global_slam_frontier")
        self.assertEqual(len(release_calls), 1)

        # 4th call while active global_slam_frontier is running: returns prior without re-releasing
        gm._fresh_goal = None
        gm.last_goal_source = "global_slam_frontier"
        gm.last_goal = "active_goal"
        gm.teb_terminal_goal = None
        self.assertEqual(gm._request_target_reinspection(10.6), "prior_goal")
        self.assertEqual(len(release_calls), 1)
        self.assertEqual(len(prior_calls), 1)

    def test_target_reinspection_route_active_covers_strict_clearance_replan(self):
        from goal_manager_frontier import GoalManagerFrontierMixin

        class DummyFrontierGM(GoalManagerFrontierMixin):
            global_frontier_enabled = True
            target_reinspection_pending = True
            latest_global_frontier_goal = object()
            global_frontier_route_id = 93
            global_frontier_graph_transaction_id = 0
            global_frontier_graph_action = ""
            frontier_replan_pending_id = 59
            frontier_replan_ready_id = 59
            last_goal_source = ""
            teb_terminal_goal = None

        gm = DummyFrontierGM()
        self.assertTrue(gm.target_reinspection_route_active())

        gm.frontier_replan_ready_id = 0
        self.assertFalse(gm.target_reinspection_route_active())

        gm.last_goal_source = "global_slam_frontier"
        self.assertTrue(gm.target_reinspection_route_active())


class SimClockFreezeDetectionTest(unittest.TestCase):
    def test_detect_sim_clock_freeze_flags_stale_streams(self):
        self.assertTrue(
            campaign.detect_sim_clock_freeze(
                {"_wall": 1000.0}, {"wall": 1005.0}, now_wall=1200.0, stall_seconds=300.0,
            )
        )
        self.assertFalse(
            campaign.detect_sim_clock_freeze(
                {"_wall": 1190.0}, {"wall": 1195.0}, now_wall=1200.0, stall_seconds=300.0,
            )
        )
        self.assertFalse(
            campaign.detect_sim_clock_freeze({}, {}, now_wall=1200.0, stall_seconds=300.0)
        )


class ProjectionExhaustedEgressGuardTest(unittest.TestCase):
    def test_projection_exhausted_destination_is_skipped(self):
        from global_frontier_portal_egress import GlobalFrontierPortalEgressMixin
        from global_frontier_place_dfs import PlaceDfsTraversal

        class DummyEgress(GlobalFrontierPortalEgressMixin):
            def __init__(self):
                self.place_dfs = PlaceDfsTraversal()
                self.place_dfs.nodes[6] = {
                    "place_id": 6,
                    "parent_id": 4,
                    "portal_id": 5,
                    "children": [],
                    "state": "suspended",
                    "failure_reason": "place_projection_invalid_budget_exhausted",
                }
                self.place_dfs.nodes[4] = {
                    "place_id": 4,
                    "parent_id": 3,
                    "portal_id": 4,
                    "children": [6],
                    "state": "suspended",
                }

        egress = DummyEgress()
        self.assertTrue(egress._destination_place_projection_exhausted({"id": 6}))
        self.assertFalse(egress._destination_place_projection_exhausted({"id": 4}))
        egress.place_dfs.nodes[7] = {"place_id": 7, "state": "exploring"}
        egress.place_dfs.nodes[6]["children"] = [7]
        self.assertFalse(egress._destination_place_projection_exhausted({"id": 6}))


class CoveredTransitNoBacktrackTest(unittest.TestCase):
    def test_completed_leaf_does_not_allow_covered_transit_via_source(self):
        from global_frontier_portal_belief import PortalHypothesisLedger

        ledger = PortalHypothesisLedger()
        ledger._records[5] = {
            "id": 5,
            "source_place_id": 4,
            "destination_place_id": 5,
            "state": "crossed",
            "commit_state": "committed",
            "crossing_count": 1,
        }

        class DummyMemory:
            def __init__(self):
                self._regions = {
                    4: {"id": 4, "state": "dormant", "endpoint_observations": 1},
                    5: {"id": 5, "state": "dormant", "endpoint_observations": 1},
                }

            def by_id(self, pid):
                return self._regions.get(pid)

        class DummyWorkItems:
            def unresolved_count(self, pid):
                return 1 if pid == 4 else 0

        mem = DummyMemory()
        wi = DummyWorkItems()
        # From Place 4 -> completed leaf Place 5: must be False (cannot bounce through Place 4).
        self.assertFalse(
            ledger.allows_covered_transit(mem.by_id(4), mem.by_id(5), place_memory=mem, work_item_ledger=wi)
        )
        # From Place 5 -> Place 4 (which has unresolved work): must be True.
        self.assertTrue(
            ledger.allows_covered_transit(mem.by_id(5), mem.by_id(4), place_memory=mem, work_item_ledger=wi)
        )


if __name__ == "__main__":
    unittest.main()
