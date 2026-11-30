#!/usr/bin/env python3
"""Reverse-arrival entries carry no portal_id; guards must still resolve the Portal."""

import unittest

from test_portal_egress import DurableEgressExplorer, snapshot


class ReverseEntryWithoutPortalIdTest(unittest.TestCase):
    def _explorer(self):
        explorer = DurableEgressExplorer()
        record, _created = explorer.portal_hypothesis_ledger.certify(
            1, (2.0, 0.0), (3.0, 0.0), now=1.0,
        )
        explorer.portal_hypothesis_ledger.crossed(record["id"], now=2.0)
        explorer.portal_hypothesis_ledger.bind_destination(
            record["id"], 4, now=2.0,
        )
        self.assertNotIn("portal_id", explorer.region["entry_portals"][0])
        return explorer, record["id"]

    def test_completed_exit_blocks_reentry_without_entry_portal_id(self):
        explorer, portal_id = self._explorer()
        explorer.portal_hypothesis_ledger.mark_exit_completed(portal_id, 1, now=3.0)

        self.assertIsNone(explorer.select_durable_portal_egress(snapshot()))

    def test_without_marker_the_egress_is_still_selectable(self):
        explorer, _portal_id = self._explorer()

        self.assertIsNotNone(explorer.select_durable_portal_egress(snapshot()))


if __name__ == "__main__":
    unittest.main()
