#!/usr/bin/env python3
'''Covered transit must not count progress that is only reachable via the source Place.'''

from pathlib import Path
import sys
import unittest
from types import SimpleNamespace

SCRIPTS_DIR = Path(__file__).resolve().parents[1] / 'scripts'
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

sys.modules.setdefault(
    'rospy',
    SimpleNamespace(logwarn=lambda *_a, **_k: None,
                    logwarn_throttle=lambda *_a, **_k: None),
)

from global_frontier_portal_belief import PortalHypothesisLedger


class CoveredTransitExcludesSourceTest(unittest.TestCase):
    def setUp(self):
        self.regions = {
            1: {'id': 1, 'state': 'dormant', 'endpoint_observations': 1},
            2: {'id': 2, 'state': 'dormant', 'endpoint_observations': 1},
        }
        self.memory = SimpleNamespace(by_id=lambda pid: self.regions.get(int(pid)))
        # Only Place 1 still has unresolved local work.
        self.items = SimpleNamespace(
            unresolved_count=lambda pid: 1 if int(pid) == 1 else 0,
        )
        self.ledger = PortalHypothesisLedger()
        record, _created = self.ledger.certify(1, (2.0, 0.0), (3.0, 0.0), now=1.0)
        self.ledger.crossed(record['id'], now=2.0)
        self.ledger.bind_destination(record['id'], 2, now=2.0)

    def test_path_through_the_source_counts_by_default(self):
        self.assertTrue(self.ledger.has_unresolved_path(
            2, place_memory=self.memory, work_item_ledger=self.items,
        ))

    def test_excluding_the_source_removes_the_return_path(self):
        self.assertFalse(self.ledger.has_unresolved_path(
            2, place_memory=self.memory, work_item_ledger=self.items,
            exclude_place_id=1,
        ))

    def test_transit_into_a_dead_end_via_the_source_is_not_progress(self):
        self.assertFalse(self.ledger.allows_covered_transit(
            self.regions[1], self.regions[2],
            place_memory=self.memory, work_item_ledger=self.items,
        ))

    def test_transit_towards_the_unresolved_place_is_still_allowed(self):
        self.assertTrue(self.ledger.allows_covered_transit(
            self.regions[2], self.regions[1],
            place_memory=self.memory, work_item_ledger=self.items,
        ))


if __name__ == '__main__':
    unittest.main()
