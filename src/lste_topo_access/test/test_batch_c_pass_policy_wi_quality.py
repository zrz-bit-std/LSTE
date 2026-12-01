#!/usr/bin/env python3
"""Batch C regression tests: /lste/state PASS/SUS integration, WI geometric
quality & open-space viewpoint relocation, wall-backed furniture detection,
corridor-extension protection, and dead-end room PASS fast exit (5-8 s).
"""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from global_frontier_candidate_work_items import (  # noqa: E402
    GlobalFrontierCandidateWorkItemMixin,
)
from global_frontier_event_callbacks import (  # noqa: E402
    GlobalFrontierEventCallbacksMixin,
)
from global_frontier_pass_policy import (  # noqa: E402
    evaluate_place_pass_policy,
    filter_frontier_supports,
    place_is_corridor_extending,
    support_is_wall_backed,
)
from global_frontier_place_dfs import PlaceDfsTraversal  # noqa: E402
from global_frontier_work_item_components import ObservationSupport  # noqa: E402
from global_frontier_work_items import PlaceWorkItemLedger  # noqa: E402


def _make_support(arc_cells, sup_cells, anchor_xy=(0.0, 0.0), normal_xy=(1.0, 0.0)):
    return ObservationSupport(
        frontier_cells=frozenset(arc_cells),
        support_cells=frozenset(sup_cells),
        anchor_xy=anchor_xy,
        normal_xy=normal_xy,
    )


class WIQualityFilterTest(unittest.TestCase):
    def test_drops_small_fragments_and_narrow_chair_gaps(self):
        occ = np.zeros((40, 40), dtype=bool)
        # Narrow 4-cell (0.4 m) gap along rows 10..13 at col 20, flanked by occupied at rows 9 and 14
        occ[9, 15:25] = True
        occ[14, 15:25] = True

        tiny = _make_support([(5, 5), (5, 6)], [(5, 7 + i) for i in range(8)])
        narrow_gap = _make_support(
            [(r, 20) for r in range(10, 14)],
            [(r, c) for r in range(10, 14) for c in range(21, 24)],
        )
        wide_corridor = _make_support(
            [(r, 30) for r in range(20, 32)],
            [(r, c) for r in range(20, 32) for c in range(31, 35)],
        )

        kept, dropped = filter_frontier_supports(
            [tiny, narrow_gap, wide_corridor],
            occ,
            resolution=0.1,
            min_arc_cells=3,
            min_support_cells=6,
            min_gap_width_m=0.70,
        )
        self.assertEqual(len(kept), 1)
        self.assertEqual(kept[0], wide_corridor)
        self.assertEqual(
            dropped,
            ((0, "fragment_too_small"), (1, "narrow_furniture_gap")),
        )


class WallBackedAndCorridorProtectionTest(unittest.TestCase):
    def test_wall_backed_desk_shadow_vs_open_corridor(self):
        # 50x60 grid at 0.1 m/cell
        free = np.zeros((50, 60), dtype=bool)
        unknown = np.zeros((50, 60), dtype=bool)
        occ = np.zeros((50, 60), dtype=bool)

        # Room interior free space [10:35, 10:35]
        free[10:35, 10:35] = True
        # Outer wall at col 40 (observed) with desk shadow unknown [15:25, 35:40]
        unknown[15:25, 35:40] = True
        occ[12:28, 40] = True
        desk_shadow = _make_support(
            [(r, 34) for r in range(15, 25)],
            [(r, c) for r in range(15, 25) for c in range(35, 40)],
        )
        self.assertTrue(
            support_is_wall_backed(desk_shadow, free, unknown, occ, resolution=0.1, max_ray_m=2.2)
        )

        # Open corridor extending south/right into unbounded unknown [40:48, 35:58]
        free[38:48, 10:35] = True
        unknown[38:48, 35:58] = True
        corridor_front = _make_support(
            [(r, 34) for r in range(39, 47)],
            [(r, c) for r in range(39, 47) for c in range(35, 45)],
        )
        self.assertFalse(
            support_is_wall_backed(corridor_front, free, unknown, occ, resolution=0.1, max_ray_m=2.2)
        )

    def test_subcorridor_with_parent_is_protected_under_pass(self):
        free = np.zeros((50, 60), dtype=bool)
        unknown = np.zeros((50, 60), dtype=bool)
        occ = np.zeros((50, 60), dtype=bool)
        free[10:35, 10:35] = True
        unknown[15:22, 35:39] = True
        occ[14:24, 39] = True
        free[38:48, 10:35] = True
        unknown[38:48, 35:58] = True

        side_frag = _make_support(
            [(r, 34) for r in range(15, 22)],
            [(r, c) for r in range(15, 22) for c in range(35, 39)],
        )
        corridor_front = _make_support(
            [(r, 34) for r in range(39, 47)],
            [(r, c) for r in range(39, 47) for c in range(35, 45)],
        )
        policy = evaluate_place_pass_policy(
            lste_state="PASS",
            pass_duration_s=10.0,
            min_pass_seconds=6.0,
            max_pass_seconds=8.0,
            dfs_stack=(1, 2),  # has parent!
            place_evidence={"context_hits": 0, "target_hits": 0},
            supports=[side_frag, corridor_front],
            known_free=free,
            unknown=unknown,
            occupied=occ,
            resolution=0.1,
        )
        self.assertEqual(policy["mode"], "corridor_fast_push")
        self.assertTrue(policy["corridor_extending"])
        self.assertFalse(policy["fast_exit"])
        self.assertEqual(policy["prune_indices"], (0,))

    def test_dead_end_room_pass_fast_exit_after_6s_and_sus_cancels(self):
        free = np.zeros((40, 50), dtype=bool)
        unknown = np.zeros((40, 50), dtype=bool)
        occ = np.zeros((40, 50), dtype=bool)
        free[10:30, 10:30] = True
        unknown[15:23, 30:34] = True
        occ[12:26, 34] = True
        desk_shadow = _make_support(
            [(r, 29) for r in range(15, 23)],
            [(r, c) for r in range(15, 23) for c in range(30, 34)],
        )

        # Before 6.0 s -> still observing
        p_early = evaluate_place_pass_policy(
            lste_state="PASS",
            pass_duration_s=4.5,
            min_pass_seconds=6.0,
            max_pass_seconds=8.0,
            dfs_stack=(1, 2),
            place_evidence={"context_hits": 0, "target_hits": 0},
            supports=[desk_shadow],
            known_free=free,
            unknown=unknown,
            occupied=occ,
            resolution=0.1,
        )
        self.assertEqual(p_early["mode"], "room_pass_observing")
        self.assertFalse(p_early["fast_exit"])

        # At 6.5 s with zero positive clues -> fast exit!
        p_exit = evaluate_place_pass_policy(
            lste_state="PASS",
            pass_duration_s=6.5,
            min_pass_seconds=6.0,
            max_pass_seconds=8.0,
            dfs_stack=(1, 2),
            place_evidence={"context_hits": 0, "target_hits": 0},
            supports=[desk_shadow],
            known_free=free,
            unknown=unknown,
            occupied=occ,
            resolution=0.1,
        )
        self.assertEqual(p_exit["mode"], "room_pass_fast_exit")
        self.assertTrue(p_exit["fast_exit"])
        self.assertEqual(p_exit["prune_indices"], (0,))

        # SUSPICIOUS cancels pruning and fast exit immediately
        p_sus = evaluate_place_pass_policy(
            lste_state="SUSPICIOUS",
            pass_duration_s=12.0,
            min_pass_seconds=6.0,
            max_pass_seconds=8.0,
            dfs_stack=(1, 2),
            place_evidence={"context_hits": 0, "target_hits": 0},
            supports=[desk_shadow],
            known_free=free,
            unknown=unknown,
            occupied=occ,
            resolution=0.1,
        )
        self.assertEqual(p_sus["mode"], "explore_all")
        self.assertEqual(p_sus["prune_indices"], ())
        self.assertFalse(p_sus["fast_exit"])

        # DFS ready_to_return transitions cleanly after pruning local WIs
        ledger = PlaceWorkItemLedger(0.3, 0.3)
        ledger.dispatch(2, (2.9, 1.9), now=1.0)
        ledger.prune_frontier_observations(2, 6.5, reason="room_pass_fast_exit")
        dfs = PlaceDfsTraversal()
        dfs.bootstrap(1)
        dfs.enter(1, 2, 10)
        self.assertTrue(
            dfs.ready_to_return(
                2,
                unresolved_work=ledger.unresolved_ids(2),
                frontier_count=0,
                projection_complete=True,
            )
        )
        self.assertEqual(dfs.nodes[2]["state"], "returning")


class LsteStateCallbackTest(unittest.TestCase):
    def test_on_lste_state_tracks_pass_and_resets_on_suspicious(self):
        host = GlobalFrontierEventCallbacksMixin()
        host.current_task_id = "t1"
        host.current_physical_place_id = 3
        host.place_pass_since = {}
        host.on_lste_state(
            SimpleNamespace(
                task_id="t1", state=0,
                header=SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda: 10.0)),
            )
        )
        self.assertEqual(host.lste_state_name, "PASS")
        self.assertEqual(host.place_pass_since[3], 10.0)

        host.on_lste_state(
            SimpleNamespace(
                task_id="t1", state=1,
                header=SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda: 12.0)),
            )
        )
        self.assertEqual(host.lste_state_name, "SUSPICIOUS")
        self.assertNotIn(3, host.place_pass_since)


class OpenSpaceViewpointRelocationTest(unittest.TestCase):
    def test_prefers_higher_clearance_open_space_viewpoint(self):
        class Host(GlobalFrontierCandidateWorkItemMixin):
            pass

        host = Host()
        host.wi_open_space_relocation_enabled = True
        host.frontier_approach_distance = 1.0
        host.completed_radius = 1.0
        host.pose_odom = SimpleNamespace(x=1.0, y=2.0, theta=0.0)
        host.cell_xy = lambda _msg, r, c: ((c + 0.5) * 0.1, (r + 0.5) * 0.1)
        host.candidate_costmap_distance = lambda _val, _x, _y: 1.0

        ledger = PlaceWorkItemLedger(0.3, 0.3)
        ledger.reconcile(1, [_make_support([(20, 30)], [(20, 31)], anchor_xy=(3.0, 2.0), normal_xy=(1.0, 0.0))], now=0.0)
        host.place_work_items = ledger

        free = np.ones((40, 40), dtype=bool)
        occ = np.zeros((40, 40), dtype=bool)
        # Put a wall near the "normal" viewpoint (x=2.0, y=2.0 -> r=20, c=20)
        occ[21, 18:23] = True
        free[21, 18:23] = False
        # Leave lateral_right (x=2.0, y=1.0 -> r=10, c=20) wide open!
        steps = np.ones((40, 40), dtype=np.float32) * 10.0

        def nearest(_msg, _steps, dx, dy):
            c = max(0, min(39, int(round(dx / 0.1))))
            r = max(0, min(39, int(round(dy / 0.1))))
            return (r, c)

        host.nearest_reachable_cell = nearest
        msg = SimpleNamespace(
            header=SimpleNamespace(frame_id="map"),
            info=SimpleNamespace(
                resolution=0.1,
                origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0)),
            ),
        )
        req = SimpleNamespace(
            message=msg,
            steps=steps,
            validation=object(),
            map_to_physical_xy=None,
            components=SimpleNamespace(epoch=1),
            known_free=free,
            occupied=occ,
            unknown=~free,
        )
        ctx = SimpleNamespace(source_place_id=1)
        candidates = host.pending_local_work_item_candidates(req, ctx, None, None)
        self.assertEqual(len(candidates), 1)
        # Should pick open-space lateral viewpoint (y ~ 1.0) rather than wall-adjacent normal (y ~ 2.0)
        self.assertGreater(abs(candidates[0][2].y - 2.05), 0.8)


    def test_pending_gp_branches_scoped_to_source_place(self):
        from global_frontier_selection_context import GlobalFrontierSelectionContextMixin
        from global_frontier_pass_policy import evaluate_place_pass_policy
        from types import SimpleNamespace

        # Pending branch in Place 1 must NOT block room_pass_fast_exit in Place 3
        gp_tree = SimpleNamespace(branches={
            1: {"id": 1, "node_id": 1, "source_place_id": 1, "authentication_state": "pending"},
        })
        place_3_pending = [
            b.get("id") for b in gp_tree.branches.values()
            if isinstance(b, dict)
            and b.get("authentication_state") == "pending"
            and b.get("source_place_id") == 3
        ]
        self.assertEqual(place_3_pending, [])
        res = evaluate_place_pass_policy(
            lste_state="PASS",
            pass_duration_s=6.5,
            min_pass_seconds=6.0,
            max_pass_seconds=8.0,
            dfs_stack=[1, 2, 3],
            place_evidence={"target_hits": 0, "context_hits": 0},
            supports=(),
            known_free=np.ones((10, 10), dtype=bool),
            unknown=np.zeros((10, 10), dtype=bool),
            occupied=np.zeros((10, 10), dtype=bool),
            resolution=0.1,
            pending_gp_branches=place_3_pending,
            occluded_check_done=True,
        )
        self.assertTrue(res["fast_exit"])
        self.assertEqual(res["mode"], "room_pass_fast_exit")

        # Pending branch in Place 3 itself DOES protect Place 3
        gp_tree.branches[9] = {
            "id": 9, "node_id": 4, "source_place_id": 3, "authentication_state": "pending"
        }
        place_3_pending = [
            b.get("id") for b in gp_tree.branches.values()
            if isinstance(b, dict)
            and b.get("authentication_state") == "pending"
            and b.get("source_place_id") == 3
        ]
        self.assertEqual(place_3_pending, [9])
        res2 = evaluate_place_pass_policy(
            lste_state="PASS",
            pass_duration_s=6.5,
            min_pass_seconds=6.0,
            max_pass_seconds=8.0,
            dfs_stack=[1, 2, 3],
            place_evidence={"target_hits": 0, "context_hits": 0},
            supports=(),
            known_free=np.ones((10, 10), dtype=bool),
            unknown=np.zeros((10, 10), dtype=bool),
            occupied=np.zeros((10, 10), dtype=bool),
            resolution=0.1,
            pending_gp_branches=place_3_pending,
            occluded_check_done=True,
        )
        self.assertFalse(res2["fast_exit"])
        self.assertEqual(res2["mode"], "corridor_fast_push")


if __name__ == "__main__":
    unittest.main()
