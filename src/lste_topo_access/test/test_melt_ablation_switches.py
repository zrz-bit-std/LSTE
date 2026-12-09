import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

TOPO_SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
CORE_SCRIPTS = Path(__file__).resolve().parents[2] / "lste_core" / "scripts"
for p in (TOPO_SCRIPTS, CORE_SCRIPTS):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from global_frontier_portal_certification_transitions import (
    _certify_transition,
    _certification_cache_key,
)
from global_frontier_work_items import (
    ATTEMPT_FAILED,
    WORK_RESOLVED,
    WORK_UNRESOLVED,
    PlaceWorkItemLedger,
)
import lste_cmd_vel_mux_node as mux_mod


def _dummy_transition():
    return SimpleNamespace(
        source_label=1,
        destination_label=2,
        source_cell=(1, 1),
        destination_cell=(1, 5),
        portal_cell=(1, 3),
        throat_cells=((1, 3),),
    )


def test_cut_certification_disabled_accepts_non_cut():
    known_free = np.ones((7, 7), dtype=bool)
    tr = _dummy_transition()
    accepted_on, _ = _certify_transition(
        known_free, None, tr, radius=1, margin=3, minimum_wall_span_cells=2,
        cut_certification_enabled=True,
    )
    accepted_off, opening_off = _certify_transition(
        known_free, None, tr, radius=1, margin=3, minimum_wall_span_cells=2,
        cut_certification_enabled=False,
    )
    assert accepted_on is False
    assert accepted_off is True
    assert opening_off == tr.portal_cell
    assert _certification_cache_key(tr, 1, 3, None, 2, True) != _certification_cache_key(
        tr, 1, 3, None, 2, False
    )


def test_wi_attempt_decoupling_enabled_vs_disabled():
    support = [SimpleNamespace(
        anchor_xy=(2.0, 2.0),
        support_cells=[(2, 2), (2, 3)],
        frontier_cells=[(2, 2)],
        normal_direction=(1.0, 0.0),
        normal_xy=(1.0, 0.0),
        map_epoch=1,
        observation_depth=0.5,
        kind="frontier_observation",
        branch_id=None,
        semantic_score=0.0,
    )]

    # Enabled (default): fail_attempt keeps WorkItem unresolved
    ledger_on = PlaceWorkItemLedger(1.0, viewpoint_merge_radius=0.25, attempt_decoupling_enabled=True)
    items_on = ledger_on.reconcile(place_id=1, supports=support, now=1.0)
    item_id_on = next(iter(ledger_on._items.keys()))
    att_id_on = ledger_on.dispatch_existing(
        item_id_on, now=2.0, viewpoint_xy=(1.5, 2.0), route_kind="frontier_endpoint", map_goal=(1.5, 2.0), map_epoch=1
    )
    ledger_on.fail_attempt(item_id_on, now=3.0, reason="teb_stall", state=ATTEMPT_FAILED, attempt_id=att_id_on)
    assert ledger_on._items[item_id_on]["state"] == WORK_UNRESOLVED
    assert ledger_on.closed_on_attempt_failure_count == 0

    # Disabled (ablation): fail_attempt closes ordinary WorkItem
    ledger_off = PlaceWorkItemLedger(1.0, viewpoint_merge_radius=0.25, attempt_decoupling_enabled=False)
    items_off = ledger_off.reconcile(place_id=1, supports=support, now=1.0)
    item_id_off = next(iter(ledger_off._items.keys()))
    att_id_off = ledger_off.dispatch_existing(
        item_id_off, now=2.0, viewpoint_xy=(1.5, 2.0), route_kind="frontier_endpoint", map_goal=(1.5, 2.0), map_epoch=1
    )
    ledger_off.fail_attempt(item_id_off, now=3.0, reason="teb_stall", state=ATTEMPT_FAILED, attempt_id=att_id_off)
    assert ledger_off._items[item_id_off]["state"] == WORK_RESOLVED
    assert ledger_off.closed_on_attempt_failure_count == 1


def test_cmd_vel_mux_governor_disabled():
    dummy = mux_mod.CmdVelMuxNode.__new__(mux_mod.CmdVelMuxNode)
    dummy.governor_enabled = False
    v, lim, reason = dummy._governed_linear(0.72)
    assert v == 0.72 and lim is None and reason == "governor_disabled"


if __name__ == "__main__":
    test_cut_certification_disabled_accepts_non_cut()
    test_wi_attempt_decoupling_enabled_vs_disabled()
    test_cmd_vel_mux_governor_disabled()
    print("ALL MELT UNIT TESTS PASSED!")
