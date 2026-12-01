#!/usr/bin/env python3
"""Regression test: _classify_candidate_approach passes directed edge identity."""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import global_frontier_candidate_place_policy as policy_mod  # noqa: E402
from global_frontier_candidate_place_policy import (  # noqa: E402
    GlobalFrontierCandidatePlacePolicyMixin,
)
from global_frontier_place_memory import FrontierRegionMemory  # noqa: E402


class _FakePortalLedger:
    match_radius = 0.30

    def __init__(self, records):
        self._records = list(records)

    def snapshot(self):
        return list(self._records)


class _Host(GlobalFrontierCandidatePlacePolicyMixin):
    def __init__(self, memory, ledger):
        self.region_memory = memory
        self.portal_hypothesis_ledger = ledger
        self.certified_portals_enabled = True
        self.place_graph_hop_limit = 0
        self.target_region_claim_active = False
        self.last_observed_place_reentry_skips = 0
        self.last_covered_place_transit_skips = 0
        self.last_place_graph_unresolved_candidates = 0
        self.last_uncertified_place_transition_skips = 0
        self.last_cross_place_endpoint_deferrals = 0
        self.last_place_graph_hop_skips = 0
        self.last_portal_missing_transition_goals = 0
        self._portal_transition_certification_cache = {}
        self.queued = []

    @staticmethod
    def cell_xy(_msg, row, col):
        return (float(col), float(row))

    @staticmethod
    def _portal_wall_support_kwargs(_msg, _comp):
        return {}

    def _queue_first_portal_action(self, *args):
        self.queued.append(args)

    def sealed_portal_reentry(
        self, gate_xy, destination_xy, map_to_physical_xy=None,
        candidate_source_place_id=None, candidate_destination_place_id=None,
    ):
        matched = self.region_memory.sealed_portal_entry(
            gate_xy,
            destination_xy,
            candidate_source_place_id=candidate_source_place_id,
            candidate_destination_place_id=candidate_destination_place_id,
        )
        return None if matched is None else matched[0]


class CandidatePlacePolicyReentryTest(unittest.TestCase):
    def test_adjacent_doorway_within_2m_not_conflated_with_dormant_entry(self):
        memory = FrontierRegionMemory(2.0, 8, 20.0, 2, 16)
        memory.portal_entry_match_radius = 2.0
        memory.regions = [
            {
                "id": 1,
                "x": 18.0,
                "y": 8.0,
                "state": "active",
                "entry_portals": [],
                "viewpoints": [],
                "arrival_points": [],
            },
            {
                "id": 2,
                "x": 21.05,
                "y": 4.0,
                "state": "dormant",
                "entry_portals": [
                    {
                        "source_place_id": 1,
                        "gate": [21.05, 6.55],
                        "inside": [21.05, 5.55],
                    }
                ],
                "viewpoints": [],
                "arrival_points": [],
            },
            {
                "id": 3,
                "x": 24.0,
                "y": 8.41,
                "state": "active",
                "entry_portals": [],
                "viewpoints": [],
                "arrival_points": [],
            },
        ]
        ledger = _FakePortalLedger([
            {
                "id": 10,
                "source_place_id": 1,
                "destination_place_id": 2,
                "physical_gate": [21.05, 6.55],
            },
            {
                "id": 11,
                "source_place_id": 1,
                "destination_place_id": 3,
                "physical_gate": [21.54, 8.41],
            },
        ])
        host = _Host(memory, ledger)
        msg = SimpleNamespace(info=SimpleNamespace(resolution=1.0))
        request = SimpleNamespace(
            message=msg,
            components=SimpleNamespace(labels=np.ones((25, 30), dtype=np.int32)),
            steps=np.ones((25, 30), dtype=np.int32),
            unknown=np.zeros((25, 30), dtype=bool),
            occupied=np.zeros((25, 30), dtype=bool),
            map_to_physical_xy=None,
            allow_portal_transitions=True,
            now=10.0,
        )
        context = SimpleNamespace(
            covered_place_reachable=None,
            observed_reentry_labels=set(),
            place_graph_ready=True,
            source_label=1,
            source_place_id=1,
            source_place_observed=True,
        )

        orig_route_hops = policy_mod.route_place_hops
        orig_cert = policy_mod.certified_route_place_transitions
        try:
            policy_mod.route_place_hops = lambda *a, **kw: 1
            # Test P1 -> P3 doorway (1.92 m from dormant P1 -> P2): must NOT be rejected
            policy_mod.certified_route_place_transitions = lambda *a, **kw: [
                SimpleNamespace(portal_cell=(8, 22), destination_cell=(8, 23))
            ]
            # Adjust ledger gate to match cell (8, 22) -> (22.0, 8.0) within 1.92m of (21.05, 6.55)
            ledger._records[1]["physical_gate"] = [22.0, 8.0]
            res_p3 = host._classify_candidate_approach(
                request, 8, 24, 8, 24, context, {},
            )
            self.assertIsNone(res_p3)
            self.assertEqual(len(host.queued), 1)

            # Test genuine P1 -> P2 re-entry: MUST be rejected before queueing
            host.queued.clear()
            policy_mod.certified_route_place_transitions = lambda *a, **kw: [
                SimpleNamespace(portal_cell=(7, 21), destination_cell=(5, 21))
            ]
            ledger._records[0]["physical_gate"] = [21.0, 7.0]
            memory.regions[1]["entry_portals"][0]["gate"] = [21.0, 7.0]
            memory.regions[1]["entry_portals"][0]["inside"] = [21.0, 5.0]
            res_p2 = host._classify_candidate_approach(
                request, 5, 21, 5, 21, context, {},
            )
            self.assertIsNone(res_p2)
            self.assertEqual(len(host.queued), 0)
        finally:
            policy_mod.route_place_hops = orig_route_hops
            policy_mod.certified_route_place_transitions = orig_cert


if __name__ == "__main__":
    unittest.main()
