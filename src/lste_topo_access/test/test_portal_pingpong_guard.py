#!/usr/bin/env python3
"""Regression tests for the anti ping-pong guard on covered Portal transit."""

from pathlib import Path
import sys
import unittest
from types import SimpleNamespace

SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

sys.modules.setdefault(
    "rospy",
    SimpleNamespace(logwarn=lambda *_a, **_k: None,
                    logwarn_throttle=lambda *_a, **_k: None),
)

from global_frontier_portal_belief import PortalHypothesisLedger
from global_frontier_portal_egress import GlobalFrontierPortalEgressMixin


class LedgerGuardTest(unittest.TestCase):
    def setUp(self):
        self.ledger = PortalHypothesisLedger()
        record, _created = self.ledger.certify(1, (2.0, 0.0), (3.0, 0.0), now=1.0)
        self.portal_id = record["id"]

    def test_no_crossing_history_never_blocks(self):
        self.assertFalse(
            self.ledger.reverses_without_progress(self.portal_id, 2, (1, 0, 0))
        )

    def test_reverse_without_progress_is_blocked(self):
        self.ledger.note_crossing(self.portal_id, 1, (2, 3, 1))
        self.assertTrue(
            self.ledger.reverses_without_progress(self.portal_id, 2, (2, 3, 1))
        )

    def test_reverse_after_progress_is_allowed(self):
        self.ledger.note_crossing(self.portal_id, 1, (2, 3, 1))
        self.assertFalse(
            self.ledger.reverses_without_progress(self.portal_id, 2, (2, 4, 1))
        )

    def test_same_direction_is_not_a_reversal(self):
        self.ledger.note_crossing(self.portal_id, 1, (2, 3, 1))
        self.assertFalse(
            self.ledger.reverses_without_progress(self.portal_id, 1, (2, 3, 1))
        )


class ProgressSignatureTest(unittest.TestCase):
    def test_signature_ignores_exit_items_and_counts_stable_facts(self):
        explorer = GlobalFrontierPortalEgressMixin()
        explorer.region_memory = SimpleNamespace(regions=[1, 2])
        explorer.place_work_items = SimpleNamespace(snapshot=lambda: [
            {"state": "resolved", "kind": "portal_exit"},
            {"state": "resolved", "kind": "frontier"},
            {"state": "unresolved", "kind": "frontier"},
        ])
        explorer.portal_hypothesis_ledger = PortalHypothesisLedger()
        self.assertEqual(explorer.graph_progress_signature(), (2, 1, 0))

    def test_helper_blocks_ping_pong_through_the_ledger(self):
        explorer = GlobalFrontierPortalEgressMixin()
        explorer.region_memory = SimpleNamespace(regions=[1, 2])
        explorer.place_work_items = SimpleNamespace(snapshot=lambda: [])
        explorer.portal_hypothesis_ledger = PortalHypothesisLedger()
        record, _created = explorer.portal_hypothesis_ledger.certify(
            1, (2.0, 0.0), (3.0, 0.0), now=1.0,
        )
        explorer.portal_hypothesis_ledger.note_crossing(
            record["id"], 1, explorer.graph_progress_signature(),
        )
        self.assertTrue(
            explorer._covered_transit_reverses_without_progress(record["id"], 2)
        )
        self.assertFalse(
            explorer._covered_transit_reverses_without_progress(None, 2)
        )


if __name__ == "__main__":
    unittest.main()
