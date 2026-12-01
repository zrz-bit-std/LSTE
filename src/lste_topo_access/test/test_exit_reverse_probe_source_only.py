#!/usr/bin/env python3
"""An exit_reverse probe stays source-side-only and never enters destination phase."""

from pathlib import Path
import sys
import unittest

SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from global_frontier_portal_belief import PortalHypothesisLedger  # noqa: E402
from global_frontier_portal_probe_ledger import (  # noqa: E402
    PROBE_OBSERVED,
    PROBE_SOURCE_ARRIVED,
    PortalProbeLedger,
)
from global_frontier_portal_probe_lifecycle import (  # noqa: E402
    GlobalFrontierPortalProbeLifecycleMixin,
)
from test_portal_egress import DurableProbeExplorer, snapshot  # noqa: E402


class _LifecycleHost(GlobalFrontierPortalProbeLifecycleMixin):
    def __init__(self, observation_source="exit_reverse"):
        self.portal_probe_ledger = PortalProbeLedger(match_radius=0.35)
        self.portal_hypothesis_ledger = PortalHypothesisLedger()
        self.clearance = 0.52
        self.active_route_id = 12
        self.events = []
        record = self.portal_probe_ledger.observe(
            7,
            (5.0, 0.0),
            (1.0, 0.0),
            map_gate_xy=(5.0, 0.0),
            now=10.0,
            observation_source=observation_source,
        )
        self.probe_id = int(record["id"])
        self.portal_probe_ledger.start(
            self.probe_id,
            viewpoint_xy=(4.0, 0.0),
            now=11.0,
        )
        self.active_portal_probe_id = self.probe_id
        self.active_portal_probe_phase = "source"

    def publish_status(self, event, **fields):
        self.events.append((event, fields))

    def _record_directional_branch_view(self, *_args, **_kwargs):
        return None


class ExitReverseProbeSourceOnlyTest(unittest.TestCase):
    def test_exit_reverse_probe_settles_observed_on_source_arrival(self):
        host = _LifecycleHost(observation_source="exit_reverse")

        settled = host.settle_active_portal_probe(
            "source_arrived", now=20.0, reason="source_viewpoint_reached",
        )

        self.assertIsNotNone(settled)
        self.assertEqual(settled["state"], PROBE_OBSERVED)
        self.assertEqual(host.portal_probe_ledger.pending_for_source(7, include_source_arrived=True), [])
        self.assertEqual(len(host.portal_hypothesis_ledger._records), 0)

    def test_frontier_probe_still_enters_source_arrived(self):
        host = _LifecycleHost(observation_source="frontier")

        settled = host.settle_active_portal_probe(
            "source_arrived", now=20.0, reason="source_viewpoint_reached",
        )

        self.assertIsNotNone(settled)
        self.assertEqual(settled["state"], PROBE_SOURCE_ARRIVED)
        pending = host.portal_probe_ledger.pending_for_source(7, include_source_arrived=True)
        self.assertEqual(len(pending), 1)

    def test_select_durable_portal_probe_forbids_destination_view_for_exit_reverse(self):
        explorer = DurableProbeExplorer()
        record = explorer.portal_probe_ledger.observe(
            7,
            (2.0, 0.0),
            (1.0, 0.0),
            map_gate_xy=(2.0, 0.0),
            now=10.0,
            observation_source="exit_reverse",
        )
        probe_id = int(record["id"])
        explorer.portal_probe_ledger.start(probe_id, viewpoint_xy=(1.0, 0.0), now=11.0)
        explorer.portal_probe_ledger.finish(probe_id, "source_arrived", now=12.0, reason="source_viewpoint_reached")

        self.assertIsNone(explorer.select_durable_portal_probe(snapshot()))
        report = getattr(explorer, "last_durable_portal_probe_report", None)
        self.assertIsNotNone(report)
        self.assertEqual(report["rejection_reasons"].get("exit_reverse_destination_view_forbidden"), 1)

    def test_promote_destination_view_ignores_exit_reverse(self):
        host = _LifecycleHost(observation_source="exit_reverse")
        record = host.portal_probe_ledger.get(host.probe_id)

        promoted = host.promote_destination_view(record, now=30.0)

        self.assertIsNone(promoted)
        self.assertEqual(len(host.portal_hypothesis_ledger._records), 0)


if __name__ == "__main__":
    unittest.main()
