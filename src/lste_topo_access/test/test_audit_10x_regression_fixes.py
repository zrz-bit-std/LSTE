import math
from types import SimpleNamespace
import unittest

import numpy as np

from global_frontier_models import PortalTransitionRetry
from global_frontier_portal_authentication import (
    DoorwayAuthentication,
    JunctionDoorwayAuthentication,
)
from global_frontier_portal_crossing import portal_crossing_depth
from global_frontier_portal_recovery import GlobalFrontierPortalRecoveryMixin
from global_frontier_work_items import (
    PlaceWorkItemLedger,
    WORK_RESOLVED,
    WORK_UNRESOLVED,
)
from goal_manager_target_follow import GoalManagerTargetFollowMixin
from goal_manager_target_recovery import GoalManagerTargetRecoveryMixin


class _GoalManagerHarness(
    GoalManagerTargetFollowMixin,
    GoalManagerTargetRecoveryMixin,
):
    def __init__(self):
        self.target_track_id = "cup-1"
        self.target_observation_gate = SimpleNamespace(
            loss_certified=lambda _tid: False,
            needs_viewpoint_reinspection=True,
            active=True,
        )
        self.target_reinspection_pending = False
        self.target_reinspection_attempts = 0
        self.target_reinspection_since = None
        self.target_terminal_reobserve_pending = False
        self.target_execution_state = ""
        self.goal_source = ""
        self.target_last_goal = None
        self.target_last_seen = 10.0
        self.target_completed_segments = 0
        self.target_follow_confirmed = False
        self.frontier_replan_pending_id = 0
        self.frontier_replan_ready_id = 0
        self.frontier_replan_requested_at = 0.0
        self.global_frontier_route_id = 75
        self.replan_calls = []
        self.cleared_calls = []
        self.arbitration_events = []
        self.fresh_goal = None

    def set_navigation_hold(self, *_args, **_kwargs):
        pass

    def fresh_global_frontier_goal(self, _now):
        return self.fresh_goal

    def target_semantic_hint_map(self):
        return (45.1, 22.6)

    def clear_target_memory(self, reason="", preserve_obligation=False):
        self.cleared_calls.append((reason, preserve_obligation))
        self.target_last_goal = None
        if preserve_obligation:
            self.retain_target_observation_room(reason=reason, target_track_id=self.target_track_id)

    def request_global_frontier_replan(self, reason, **_kwargs):
        rid = len(self.replan_calls) + 1
        self.replan_calls.append((rid, reason))
        self.frontier_replan_pending_id = rid
        return rid

    def retain_target_observation_room(self, reason="target_viewpoint_insufficient", target_track_id=""):
        return self.request_global_frontier_replan(reason, target_track_id=target_track_id)

    def publish_goal_arbitration(self, event, **kwargs):
        self.arbitration_events.append((event, kwargs))


class _PortalRecoveryHarness(GlobalFrontierPortalRecoveryMixin):
    def __init__(self):
        self.active_route_kind = "portal_transition"
        self.active_route_id = 12
        self.active_frontier = (10, 10, 23.85, 7.75, 1.0)
        self.active_portal_crossing_observed = False
        self.active_portal_crossing_rejected = False
        self.active_portal_retry = False
        self.pending_portal_retry = None
        self.active_portal_gate_xy = (22.85, 7.75)
        self.place_departure = SimpleNamespace(region_id=2)
        self.teb_xy_goal_tolerance = 0.50
        self.graph_route_portal_id = 3
        self.portal_transaction = None
        self.place_work_items = PlaceWorkItemLedger(0.5)
        self.events = []

    def current_ros_time(self):
        return 146.0

    def publish_status(self, event, **kwargs):
        self.events.append((event, kwargs))

    def downgrade_departure_gate_requirement(self, _reason):
        pass

    def nearest_reachable_cell(self, msg, steps, x, y):
        c = int(round((x - msg.info.origin.position.x) / msg.info.resolution))
        r = int(round((y - msg.info.origin.position.y) / msg.info.resolution))
        if 0 <= r < steps.shape[0] and 0 <= c < steps.shape[1] and steps[r, c] >= 0:
            return (r, c)
        return None

    def cell_xy(self, msg, r, c):
        return (
            msg.info.origin.position.x + (c + 0.5) * msg.info.resolution,
            msg.info.origin.position.y + (r + 0.5) * msg.info.resolution,
        )

    def candidate_costmap_distance(self, _validation, _x, _y):
        return 1.0

    def navfn_goal_reachable(self, _robot_map, _xy, _frame):
        return True

    def component_at_map_position(self, *_args):
        return None


class Audit10xRegressionFixesTest(unittest.TestCase):
    def test_p0_1_target_reinspection_adopts_completed_replan_and_dedups(self):
        gm = _GoalManagerHarness()
        # First call initiates replan
        res1 = gm._request_target_reinspection(100.0)
        self.assertIsNone(res1)
        self.assertTrue(gm.target_reinspection_pending)
        self.assertEqual(gm.frontier_replan_pending_id, 1)

        # In-flight call within dedup window (< 8s) must NOT issue another replan
        res2 = gm._request_target_reinspection(100.005)
        self.assertIsNone(res2)
        self.assertEqual(len(gm.replan_calls), 1)

        # Once frontier_replan_ready_id matches pending_id, adopt fresh frontier!
        gm.frontier_replan_ready_id = 1
        gm.fresh_goal = SimpleNamespace(
            pose=SimpleNamespace(position=SimpleNamespace(x=44.2, y=22.1))
        )
        res3 = gm._request_target_reinspection(101.0)
        self.assertIsNotNone(res3)
        self.assertFalse(gm.target_reinspection_pending)
        self.assertEqual(gm.target_execution_state, "TARGET_REINSPECTION_DISPATCHED")
        self.assertEqual(gm.goal_source, "target_candidate_room_search")
        self.assertFalse(gm.target_observation_gate.needs_viewpoint_reinspection)

    def test_p0_1_target_reinspection_exhaustion_releases_obligation(self):
        gm = _GoalManagerHarness()
        for t in (100.0, 109.0, 118.0):
            gm._request_target_reinspection(t)
        # 4th attempt hits max_attempts=3 -> releases with preserve_obligation=False
        gm._request_target_reinspection(127.0)
        self.assertFalse(gm.target_reinspection_pending)
        self.assertEqual(gm.cleared_calls[-1], ("target_reinspection_exhausted", False))

    def test_p0_2_portal_retry_deepens_beyond_lste_teb_tolerance_and_cooldowns_wi(self):
        rec = _PortalRecoveryHarness()
        crossing = SimpleNamespace(
            required_destination_depth=portal_crossing_depth(0.52),
            terminal_signed_distance=0.10,
        )
        retry = rec.prepare_portal_transition_retry(
            "physical_destination_side_not_reached", crossing=crossing,
        )
        self.assertIsNotNone(retry)
        # LSTE teb_tol=0.50 -> push >= max(deficit + 0.70, 0.70)
        self.assertGreater(retry.goal_xy[0], 23.85 + 0.70)

        steps = np.ones((40, 80), dtype=np.float32) * 5.0
        msg = SimpleNamespace(
            header=SimpleNamespace(frame_id="map"),
            info=SimpleNamespace(
                resolution=0.1,
                origin=SimpleNamespace(position=SimpleNamespace(x=20.0, y=6.0)),
            ),
        )
        snap = SimpleNamespace(
            message=msg,
            robot_map=(23.56, 7.80),
            route_graph=SimpleNamespace(route_steps=steps, validation=object()),
            map_context=SimpleNamespace(components=None, known_free=np.ones_like(steps, dtype=bool)),
        )
        cand, mode, wait = rec.select_pending_portal_retry(snap)
        self.assertIsNotNone(cand)
        self.assertEqual(mode, "portal_recovery_retry")
        self.assertFalse(wait)
        self.assertGreater(
            math.hypot(cand[2] - 23.56, cand[3] - 7.80),
            rec.teb_xy_goal_tolerance + 0.15,
        )

        # Exhausting retry must cooldown/settle portal_entry WI (LSTE 90.0s default)
        rec.place_work_items.ensure_portal_entry(3, 2, (22.85, 7.75), 1, 0.5, now=100.0)
        rec.pending_portal_retry = PortalTransitionRetry(
            failed_route_id=13, source_region_id=2, goal_xy=(23.85, 7.75),
            failure_reason="physical_destination_side_not_reached",
            portal_gate_xy=(22.85, 7.75),
        )
        rec.discard_pending_portal_retry("post_egress_edge_not_reachable")
        cooldowns = rec.place_work_items.active_portal_entry_cooldowns(146.0)
        self.assertIn(3, cooldowns)
        self.assertAlmostEqual(cooldowns[3], 146.0 + 90.0, places=3)

    def test_p0_3_flapping_gp_branch_cooldown_and_complete_phase(self):
        task = JunctionDoorwayAuthentication(3, settle_seconds=0.5)
        b7 = DoorwayAuthentication(7, 3, (1.0, 0.0), (2.2, 0.0))
        b7.state = "completed"
        b6 = DoorwayAuthentication(6, 3, (0.0, 1.0), (0.0, 2.2))
        task.add(b7, now=1.0)
        self.assertEqual(task.phase, "complete")
        task.add(b6, now=2.0)
        self.assertEqual(task.phase, "watching")
        self.assertTrue(task.withdraw_pending(6, now=2.25))
        # Must immediately transition back to complete, never watching + all_finished=True
        self.assertTrue(task.all_finished())
        self.assertEqual(task.phase, "complete")

    def test_p1_1_repeated_place_scope_leak_abandons_unreachable_wi(self):
        ledger = PlaceWorkItemLedger(0.5)
        ledger.reconcile(
            3,
            [SimpleNamespace(
                anchor_xy=(15.85, 22.15),
                normal_xy=(1.0, 0.0),
                support_cells=((10, 10),),
                frontier_cells=((10, 11),),
                kind="frontier_observation",
                branch_scope=None,
            )],
            now=10.0,
        )
        item_id = ledger.snapshot()[0]["id"]
        for k in range(4):
            ledger.record_route_rejection(
                item_id, 500.0 + k, (15.85 + 1.0 * k, 22.15),
                reason="navfn_place_scope_path_leak", map_epoch=763,
            )
        snap = ledger.snapshot()[0]
        self.assertEqual(snap["state"], WORK_RESOLVED)
        self.assertEqual(ledger._items[item_id]["last_reason"], "navfn_place_scope_path_leak")

    def test_p1_2_reopen_pruned_observations_only_reopens_superseded(self):
        ledger = PlaceWorkItemLedger(0.5)
        ledger.reconcile(
            1,
            [
                SimpleNamespace(
                    anchor_xy=(10.0, 10.0), normal_xy=(1.0, 0.0),
                    support_cells=((10, 10),), frontier_cells=((10, 11),),
                    kind="frontier_observation", branch_scope=None,
                ),
                SimpleNamespace(
                    anchor_xy=(20.0, 10.0), normal_xy=(1.0, 0.0),
                    support_cells=((20, 10),), frontier_cells=((20, 11),),
                    kind="frontier_observation", branch_scope=None,
                ),
            ],
            now=1.0,
        )
        items = ledger.snapshot()
        id_completed, id_superseded = items[0]["id"], items[1]["id"]
        ledger.resolve(id_completed, 5.0, "endpoint_coverage_recorded")
        ledger.prune_frontier_observations(1, 10.0, reason="semantic_portal_entry_selected")
        reopened = ledger.reopen_pruned_frontier_observations(
            1, 217.5, reason="junction_finalized_without_entry",
        )
        self.assertEqual(reopened, [id_superseded])
        after = {it["id"]: it for it in ledger.snapshot()}
        self.assertEqual(after[id_completed]["state"], WORK_RESOLVED)
        self.assertEqual(after[id_superseded]["state"], WORK_UNRESOLVED)


if __name__ == "__main__":
    unittest.main()
