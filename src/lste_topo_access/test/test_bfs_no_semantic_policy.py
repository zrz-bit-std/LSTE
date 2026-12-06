#!/usr/bin/env python3
"""Unit tests for the isolated bfs_no_semantic Traverse benchmark arm."""

from pathlib import Path
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import patch

PKG_ROOT = Path(__file__).resolve().parents[1]
for p in (PKG_ROOT / "scripts", PKG_ROOT / "src", PKG_ROOT.parent / "lste_core" / "scripts"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from global_frontier_bfs_policy import (
    rank_bfs_junction_rooms,
    select_bfs_frontier_action,
)
from global_frontier_experiment_policy import resolve_exploration_method
from global_frontier_frontier_decision import (
    FrontierActionCandidate,
    FrontierDecisionEvidence,
)
from global_frontier_portal_authentication import GlobalFrontierPortalAuthenticationMixin
from global_frontier_selection_planner import GlobalFrontierSelectionPlannerMixin
from gp_branch_frontier import GPBranchFrontierMixin


def _cand(
    cid,
    *,
    category="local",
    region_tier="new",
    place_hops=0,
    work_item_id=1,
    path_cost=2.0,
    route_valid=True,
):
    return FrontierActionCandidate(
        candidate_id=cid,
        action_category=category,
        route=(0, 0, float(path_cost), 0.0, float(path_cost), 1.0, 0.0, 99.0, 0, place_hops),
        region_tier=region_tier,
        work_item_id=work_item_id,
        evidence=FrontierDecisionEvidence(
            unknown_support=1.0,
            work_item_novelty=1.0,
            target_relevance=1.0 if category == "target_direction" else 0.0,
            clearance=0.4,
            path_cost=float(path_cost),
            turn_cost=0.0,
            risk=0.0,
        ),
        route_valid=route_valid,
    )


class BfsNoSemanticPolicyTest(unittest.TestCase):
    def test_capability_contract(self):
        cap = resolve_exploration_method("bfs_no_semantic")
        self.assertTrue(cap.place_memory)
        self.assertTrue(cap.work_items)
        self.assertTrue(cap.distance_deduplication)
        self.assertTrue(cap.gp_portal_assistance)
        self.assertFalse(cap.semantic_hint)
        self.assertFalse(cap.task_semantic_value)
        self.assertFalse(cap.branch_first)
        self.assertFalse(cap.structural_score)
        self.assertFalse(cap.heading_policy)
        self.assertFalse(cap.graph_route_planner)
        self.assertEqual(cap.frontier_action_policy, "bfs_fifo")

    def test_select_bfs_shallow_before_deep_and_fifo_ignoring_target_direction(self):
        c_deep = _cand("deep", category="local", place_hops=2, work_item_id=1, path_cost=0.5)
        c_dir = _cand("td", category="target_direction", place_hops=0, work_item_id=8, path_cost=1.0)
        c_fifo_first = _cand("fifo1", category="local", place_hops=0, work_item_id=3, path_cost=5.0)
        c_infeasible = _cand("bad", category="local", place_hops=0, work_item_id=2, route_valid=False)

        dec = select_bfs_frontier_action(
            [c_deep, c_dir, c_fifo_first, c_infeasible],
            allowed_categories=("target_direction", "local"),
            decision_epoch=(1, 10, None, None),
        )
        self.assertIsNotNone(dec.selected)
        self.assertEqual(dec.selected.candidate_id, "fifo1")
        self.assertEqual(dec.category, "local")
        self.assertEqual(len(dec.rejected), 1)
        self.assertEqual(dec.rejected[0].candidate.candidate_id, "bad")

    def test_rank_bfs_junction_rooms_neutralizes_semantics_and_preserves_fifo(self):
        rooms = [
            {"branch_id": 5, "semantic_score": 0.9, "state": "observed", "invalidated": False},
            {"branch_id": 2, "semantic_score": -1.0, "state": "observed", "invalidated": False},
            {"branch_id": 3, "semantic_score": -1.0, "state": "pruned", "invalidated": True},
        ]
        ranked = rank_bfs_junction_rooms(rooms)
        self.assertEqual([r["branch_id"] for r in ranked], [2, 5, 3])
        self.assertFalse(ranked[0]["exploration_suppressed"])
        self.assertEqual(ranked[0]["semantic_score"], 0.0)
        self.assertEqual(ranked[0]["semantic_score_source"], "bfs_neutral")
        self.assertFalse(ranked[1]["exploration_suppressed"])
        self.assertEqual(ranked[1]["semantic_score"], 0.0)
        self.assertTrue(ranked[2]["exploration_suppressed"])
        self.assertEqual([r["priority"] for r in ranked], [1, 2, 3])

    def test_gp_branch_mixin_disables_semantic_scoring_and_commit_in_place(self):
        class DummyGP(GPBranchFrontierMixin):
            frontier_action_policy = "bfs_fifo"
            task_semantic_value_enabled = False
            branch_first_enabled = False
            portal_auth_commit_in_place_enabled = True

        gp = DummyGP()
        self.assertEqual(gp._gp_room_semantic_score(["monitor", "keyboard"]), 0.0)
        self.assertEqual(
            gp._gp_room_semantic_evidence(["fire hydrant"]),
            {"score": 0.0, "negative_unique_count": 0, "negative_instance_count": 0},
        )
        task = SimpleNamespace(node_id=1)
        auth = SimpleNamespace(node_id=1, branch_id=1, state="inside")
        self.assertEqual(gp._should_commit_in_place(task, auth), (False, None, None))

    def test_finalize_junction_creates_entries_for_all_valid_siblings_without_pruning(self):
        class DummyLedger:
            def __init__(self):
                self.portals = {
                    10: {"id": 10, "source_place_id": 1, "map_gate": (1.0, 0.0)},
                    11: {"id": 11, "source_place_id": 1, "map_gate": (0.0, 1.0)},
                }

            def get(self, pid):
                return self.portals.get(int(pid))

        class DummyItems:
            def __init__(self):
                self.pruned = False
                self.deferred = False
                self.created = []

            def prune_frontier_observations(self, *args, **kwargs):
                self.pruned = True
                return [99]

            def defer_portal_entries(self, *args, **kwargs):
                self.deferred = True
                return [88]

            def ensure_portal_entry(self, portal_id, place_id, goal_xy, priority, semantic_score, now):
                wid = 100 + len(self.created)
                self.created.append((wid, portal_id, priority, semantic_score))
                return wid

        class DummyObsTree:
            def __init__(self):
                self.junctions = {
                    7: {
                        "rooms": {
                            1: {"branch_id": 1},
                            2: {"branch_id": 2},
                        }
                    }
                }

            def finish_junction(self, node_id):
                return [
                    {
                        "branch_id": 2,
                        "priority": 1,
                        "invalidated": False,
                        "state": "observed",
                        "semantic_score": 0.8,
                        "negative_unique_count": 0,
                        "negative_instance_count": 0,
                    },
                    {
                        "branch_id": 1,
                        "priority": 2,
                        "invalidated": False,
                        "state": "observed",
                        "semantic_score": -0.5,
                        "negative_unique_count": 1,
                        "negative_instance_count": 1,
                    },
                ]

            def snapshot(self):
                return {}

        class DummyAuth(GlobalFrontierPortalAuthenticationMixin):
            frontier_action_policy = "bfs_fifo"
            task_semantic_value_enabled = False

            def __init__(self):
                self.gp_observation_tree = DummyObsTree()
                self.gp_exploration_tree = SimpleNamespace(
                    branches={
                        1: {"canonical_portal_id": 10},
                        2: {"canonical_portal_id": 11},
                    }
                )
                self.portal_hypothesis_ledger = DummyLedger()
                self.place_work_items = DummyItems()
                self.portal_probe_ledger = None
                self.events = []

            def publish_status(self, event, **kwargs):
                self.events.append((event, kwargs))

        auth_node = DummyAuth()
        task = SimpleNamespace(node_id=7, all_finished=lambda: True)
        with patch(
            "global_frontier_portal_authentication.resolve_certified_probe_work_items",
            return_value=[],
        ):
            ranked = auth_node._finalize_completed_junction(task, now=12.0)

        self.assertEqual([r["branch_id"] for r in ranked], [1, 2])
        self.assertFalse(auth_node.place_work_items.pruned)
        self.assertFalse(auth_node.place_work_items.deferred)
        self.assertEqual(len(auth_node.place_work_items.created), 2)
        self.assertEqual([c[1] for c in auth_node.place_work_items.created], [10, 11])
        self.assertEqual([c[3] for c in auth_node.place_work_items.created], [0.0, 0.0])

    def test_selection_planner_dispatches_to_bfs_fifo(self):
        class DummyPlanner(GlobalFrontierSelectionPlannerMixin):
            frontier_action_policy = "bfs_fifo"

            def __init__(self):
                self.events = []

            def publish_status(self, event, **kwargs):
                self.events.append((event, kwargs))

        planner = DummyPlanner()
        req = SimpleNamespace(components=SimpleNamespace(epoch=3), allowed_region_tiers=None)
        c1 = _cand("first_wi", place_hops=0, work_item_id=1, path_cost=4.0)
        c2 = _cand("second_wi", place_hops=0, work_item_id=2, path_cost=1.0)
        selected = planner._select_frontier_decision_candidate([c2, c1], ("local",), req)
        self.assertEqual(selected, c1.route)
        self.assertEqual(planner.last_frontier_decision["policy"], "bfs_fifo")
        self.assertEqual(planner.events[-1][1]["policy"], "bfs_fifo")


if __name__ == "__main__":
    unittest.main()
