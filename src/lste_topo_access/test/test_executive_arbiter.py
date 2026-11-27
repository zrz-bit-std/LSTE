"""Unit tests for the renew executive arbiter, leaky bucket, and Tier 0-3 fallback."""

from types import SimpleNamespace
import unittest

from global_frontier_executive_arbiter import (
    GlobalFrontierExecutiveArbiterMixin,
    LeakyBucket,
    MODE_PLACE_EXPLORE,
    MODE_PORTAL_SURVEY,
    MODE_PORTAL_TRANSIT,
    MODE_RECOVERY,
    MODE_TARGET_FOLLOW,
    reconcile_dfs_with_physical_place,
    revoke_stale_transactions,
)
from global_frontier_graph_executive import (
    ACTION_HOLD,
    ACTION_PORTAL_CROSSING,
    choose_graph_action,
)
from global_frontier_place_dfs import PlaceDfsTraversal
from global_frontier_place_states import PLACE_DORMANT
from global_frontier_portal_selection import GlobalFrontierPortalSelectionMixin


class _DummyRegionMemory:
    def __init__(self, regions):
        self._regions = dict(regions)

    def by_id(self, place_id):
        return self._regions.get(int(place_id))


class _DummyWorkItems:
    def __init__(self):
        self.discarded = []

    def discard_unresolved_work(self, place_id, now, reason=""):
        self.discarded.append((int(place_id), reason))
        return [101]


class _DummyTx:
    def __init__(self, active=True):
        self.active = active
        self.aborted = False
        self.finished = False
        self.cleared = False

    def abort(self, reason):
        self.aborted = True
        self.active = False
        return self

    def finish(self, reason):
        self.finished = True
        return self

    def clear(self):
        self.cleared = True
        self.active = False


class _DummyExplorer(GlobalFrontierExecutiveArbiterMixin):
    def __init__(self):
        self.events = []
        self.place_dfs = PlaceDfsTraversal()
        self.region_memory = _DummyRegionMemory({})
        self.place_work_items = _DummyWorkItems()
        self.current_physical_place_id = None
        self.room_stack = []
        self.active_semantic_room = None
        self.active_frontier = None
        self.portal_transaction = None
        self.place_departure = None
        self.target_region_claim_active = False
        self.active_route_kind = ""
        self.pose_odom = SimpleNamespace(x=0.0, y=0.0, theta=0.0)
        self._initialize_executive_arbiter()

    def publish_status(self, event, **kwargs):
        self.events.append((event, kwargs))


class ExecutiveArbiterTest(unittest.TestCase):
    def test_leaky_bucket_resists_single_frame_flicker_and_resets_on_motion(self):
        bucket = LeakyBucket(limit_seconds=10.0, sustain_reset_seconds=5.0, min_translation_m=0.15)
        self.assertFalse(bucket.update(fault_active=True, now=0.0, pose_xy=(0.0, 0.0)))
        self.assertFalse(bucket.update(fault_active=True, now=6.0, pose_xy=(0.0, 0.0)))
        # Single valid flicker at t=7.0 must NOT wipe out accumulated 6.0s
        self.assertFalse(bucket.update(fault_active=False, now=7.0, pose_xy=(0.0, 0.0)))
        self.assertGreater(bucket.accumulated, 5.9)
        # Fault resumes at t=8.0 -> +1.0s = 7.0s, then t=11.0 -> 10.0s -> triggers
        self.assertFalse(bucket.update(fault_active=True, now=8.0, pose_xy=(0.0, 0.0)))
        self.assertTrue(bucket.update(fault_active=True, now=11.0, pose_xy=(0.0, 0.0)))
        # Real physical translation resets bucket
        self.assertFalse(bucket.update(fault_active=True, now=12.0, pose_xy=(0.30, 0.0)))
        self.assertEqual(bucket.accumulated, 0.0)

    def test_reconcile_pops_covered_and_suspends_uncovered_ancestors(self):
        exp = _DummyExplorer()
        exp.place_dfs.enter(1, 2, 10)
        exp.place_dfs.enter(2, 3, 11)
        exp.region_memory = _DummyRegionMemory({
            1: {"id": 1, "state": "suspended", "endpoint_observations": 1},
            2: {"id": 2, "state": "open", "endpoint_observations": 0},
            3: {"id": 3, "state": "open", "endpoint_observations": 2},
        })
        exp.room_stack = [{"place_id": 1}, {"place_id": 2}, {"place_id": 3}]
        exp.current_physical_place_id = 1

        changed = reconcile_dfs_with_physical_place(exp, now=50.0)
        self.assertTrue(changed)
        self.assertEqual(exp.place_dfs.stack, [1])
        self.assertEqual(exp.place_dfs.nodes[3]["state"], "completed")
        self.assertEqual(exp.place_dfs.nodes[2]["state"], "suspended")
        self.assertEqual(exp.place_work_items.discarded, [(3, "executive_dfs_reconcile_covered")])
        self.assertEqual(exp.active_semantic_room, {"place_id": 1})

    def test_orphan_lease_revoked_when_no_active_route(self):
        exp = _DummyExplorer()
        exp.portal_transaction = _DummyTx(active=True)
        exp.place_departure = _DummyTx(active=True)
        exp.executive_orphan_lease_grace_seconds = 5.0

        exp.executive_tick_precheck(None, now_sim=10.0, now_wall=100.0)
        self.assertTrue(exp.portal_transaction.active)
        exp.executive_tick_precheck(None, now_sim=15.0, now_wall=105.5)
        self.assertFalse(exp.portal_transaction.active)
        self.assertFalse(exp.place_departure.active)
        self.assertTrue(any(e[0] == "executive_lease_revoked" for e in exp.events))

    def test_dfs_projection_recovery_resists_transient_valid_flicker(self):
        dfs = PlaceDfsTraversal()
        dfs.enter(1, 2, 10)
        self.assertIsNone(dfs.update_projection_recovery(2, False, 0.0, (4.0, 0.0)))
        self.assertIsNone(dfs.update_projection_recovery(2, False, 20.0, (4.0, 0.0)))
        # Brief 1s valid flicker at t=21 must NOT reset the 20s accumulated fault
        self.assertIsNone(dfs.update_projection_recovery(2, True, 21.0, (4.0, 0.0)))
        self.assertIsNone(dfs.update_projection_recovery(2, False, 22.0, (4.0, 0.0)))
        self.assertEqual(dfs.update_projection_recovery(2, False, 32.0, (4.0, 0.0)), "started")

    def test_graph_executive_tier2_and_tier3_fallbacks(self):
        # Tier 0 blocks crossing while local_work_pending=True
        act0 = choose_graph_action(
            graph_ready=True, source_place_id=2, source_place_observed=True,
            place_hops=1, portal_certified=True, work_item_required=True,
            local_work_pending=True, target_work_pending=False, fallback_tier=0,
        )
        self.assertEqual(act0.kind, ACTION_HOLD)
        # Tier 2 relaxes non-target local_work_pending
        act2 = choose_graph_action(
            graph_ready=True, source_place_id=2, source_place_observed=True,
            place_hops=1, portal_certified=True, work_item_required=True,
            local_work_pending=True, target_work_pending=False, fallback_tier=2,
        )
        self.assertEqual(act2.kind, ACTION_PORTAL_CROSSING)
        # Tier 3 allows covered_transit
        act3 = choose_graph_action(
            graph_ready=True, source_place_id=2, source_place_state=PLACE_DORMANT,
            place_hops=0, portal_certified=True, fallback_tier=3,
        )
        self.assertEqual(act3.kind, ACTION_PORTAL_CROSSING)

    def test_portal_auth_return_stall_cap_and_mode_priority(self):
        exp = _DummyExplorer()
        exp.portal_auth_return_stall_cap_seconds = 10.0
        branch = SimpleNamespace(node_id=1, branch_id=2, state="returning", return_recovery_final_blocked=False, failure_reason=None)
        exp.active_portal_authentication = lambda: branch
        self.assertEqual(exp.executive_current_mode(), MODE_PORTAL_SURVEY)
        exp.target_region_claim_active = True
        self.assertEqual(exp.executive_current_mode(), MODE_TARGET_FOLLOW)
        exp.target_region_claim_active = False

        exp.executive_tick_precheck(None, now_sim=0.0, now_wall=0.0)
        self.assertFalse(branch.return_recovery_final_blocked)
        exp.executive_tick_precheck(None, now_sim=11.0, now_wall=11.0)
        self.assertTrue(branch.return_recovery_final_blocked)

    def test_tier1_deferred_portal_fallback_restores_skipped_portal(self):
        class _Host(GlobalFrontierPortalSelectionMixin):
            def __init__(self):
                self.current_physical_place_id = 1
                self.target_region_claim_active = False
                self.pose_odom = SimpleNamespace(x=0.0, y=0.0)
                self.events = []
                self.restored = []
                self.region_memory = _DummyRegionMemory({2: {"id": 2, "state": "open", "endpoint_observations": 0}})
                self._records = [{
                    "id": 7,
                    "source_place_id": 1,
                    "destination_place_id": 2,
                    "exploration_suppressed": True,
                    "policy_skip_reason": "negative_room_turn",
                    "state": "certified",
                    "crossing_count": 0,
                    "policy_restore_count": 0,
                    "physical_gate": (1.0, 0.0),
                    "semantic_score": -0.2,
                }]
                self.portal_hypothesis_ledger = SimpleNamespace(snapshot=lambda: list(self._records))
                self.place_work_items = SimpleNamespace(snapshot=lambda: [])

            def _restore_portal_entry_record(self, record, now=None):
                record["exploration_suppressed"] = False
                self.restored.append(record["id"])
                return True

            def publish_status(self, event, **kwargs):
                self.events.append((event, kwargs))

        host = _Host()
        self.assertTrue(host._fallback_tier1_deferred_portals(now=25.0))
        self.assertEqual(host.restored, [7])
        self.assertTrue(any(e[0] == "portal_selection_tier_fallback" for e in host.events))


    def test_precheck_reconcile_debounces_doorway_jitter_and_active_tx(self):
        exp = _DummyExplorer()
        exp.place_dfs.enter(1, 2, 10)
        exp.region_memory = _DummyRegionMemory({
            1: {"id": 1, "state": "open", "endpoint_observations": 1},
            2: {"id": 2, "state": "open", "endpoint_observations": 1},
        })
        exp.current_physical_place_id = 1
        exp.portal_transaction = _DummyTx(active=True)
        for idx in range(4):
            exp.executive_tick_precheck(None, now_sim=float(idx), now_wall=float(idx))
        self.assertEqual(exp.place_dfs.stack, [1, 2])

        exp.portal_transaction = None
        exp.executive_tick_precheck(None, now_sim=10.0, now_wall=10.0)
        exp.executive_tick_precheck(None, now_sim=10.5, now_wall=10.5)
        self.assertEqual(exp.place_dfs.stack, [1, 2])
        exp.executive_tick_precheck(None, now_sim=11.1, now_wall=11.1)
        self.assertEqual(exp.place_dfs.stack, [1])
        self.assertEqual(exp.place_dfs.nodes[2]["state"], "completed")

    def test_executive_portal_fallback_tier_activates_on_recovery_or_stall(self):
        exp = _DummyExplorer()
        exp.place_dfs.enter(1, 2, 10)
        exp.current_physical_place_id = 2
        self.assertEqual(exp.executive_portal_fallback_tier(), 0)

        exp.place_dfs.nodes[2]["state"] = "recovery_returning"
        self.assertEqual(exp.executive_portal_fallback_tier(), 2)
        exp.target_region_claim_active = True
        self.assertEqual(exp.executive_portal_fallback_tier(), 0)
        exp.target_region_claim_active = False

        exp.place_dfs.nodes[2]["state"] = "exploring"
        exp.executive_local_stall_tier2_seconds = 5.0
        exp._executive_local_stall_bucket.limit_seconds = 5.0
        exp.executive_tick_precheck(None, now_sim=0.0, now_wall=0.0)
        exp.executive_tick_precheck(None, now_sim=6.0, now_wall=6.0)
        self.assertEqual(exp.executive_portal_fallback_tier(), 2)

if __name__ == "__main__":
    unittest.main()
