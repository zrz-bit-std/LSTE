#!/usr/bin/env python3
"""Regression tests for the durable exit_completed Portal marker."""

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


class ExitCompletedMarkerTest(unittest.TestCase):
    def _crossed_portal(self):
        ledger = PortalHypothesisLedger()
        record, _created = ledger.certify(1, (2.0, 0.0), (3.0, 0.0), now=1.0)
        ledger.crossed(record["id"], now=2.0)
        ledger.bind_destination(record["id"], 2, now=2.0)
        return ledger, record["id"]

    def test_marker_blocks_reentry_of_completed_place_only(self):
        ledger, portal_id = self._crossed_portal()
        self.assertFalse(ledger.enters_completed_place(portal_id, 2))

        ledger.mark_exit_completed(portal_id, 2, now=5.0)

        self.assertTrue(ledger.enters_completed_place(portal_id, 2))
        # The outward direction (towards the parent Place) stays open.
        self.assertFalse(ledger.enters_completed_place(portal_id, 1))

    def test_clear_reopens_the_portal(self):
        ledger, portal_id = self._crossed_portal()
        ledger.mark_exit_completed(portal_id, 2, now=5.0)

        ledger.clear_exit_completed(portal_id)

        self.assertFalse(ledger.enters_completed_place(portal_id, 2))

    def test_unknown_portal_and_bad_place_are_ignored(self):
        ledger, portal_id = self._crossed_portal()
        self.assertIsNone(ledger.mark_exit_completed(999, 2))
        self.assertIsNone(ledger.mark_exit_completed(portal_id, 0))
        self.assertIsNone(ledger.mark_exit_completed(portal_id, "x"))
        self.assertFalse(ledger.enters_completed_place(999, 2))


if __name__ == "__main__":
    unittest.main()
