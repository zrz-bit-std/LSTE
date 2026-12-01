#!/usr/bin/env python3
"""Batch A regression tests: semantic negative scoring, low-score ranking,
heading deadlock recovery, and conservative duplicate/entry pre-filtering.
"""

import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from global_frontier_graph_route_planner import (  # noqa: E402
    ACTION_CROSS_PORTAL,
    GraphRoutePlanner,
)
from global_frontier_place_portal_validation import (  # noqa: E402
    duplicate_observation_portal,
)
from global_frontier_portal_authentication import (  # noqa: E402
    DoorwayAuthentication,
    JunctionDoorwayAuthentication,
)
from global_frontier_portal_selection import (  # noqa: E402
    GlobalFrontierPortalSelectionMixin,
)
from global_frontier_semantic_belief import (  # noqa: E402
    matched_negative_phrases,
    semantic_room_evidence,
    semantic_room_score,
    task_intent_from_message,
)
from gp_observation_tree import JunctionObservationTree  # noqa: E402


def real_lab_task():
    return SimpleNamespace(
        task_id="red_chair_lab",
        target_name="red chair",
        target_attributes=["red", "wheeled"],
        env_related_structures=["office desk", "monitor", "chair", "whiteboard"],
        env_type_prior=["office lab"],
        obj_key_objects=["computer monitor", "keyboard"],
        obj_negative_clues=[
            "construction cone",
            "ladder",
            "cardboard box",
            "toolbox",
            "trash can",
            "pallet",
        ],
        ctx_left="desk",
        ctx_right="monitor",
        raw_json="",
    )


class NegativeClueScoringTest(unittest.TestCase):
    def setUp(self):
        self.intent = task_intent_from_message(real_lab_task(), "v1")

    def test_multi_word_negative_clue_equals_single_word_negative_clue(self):
        cone = semantic_room_evidence(self.intent, ["construction cone"])
        ladder = semantic_room_evidence(self.intent, ["ladder"])
        self.assertEqual(cone["negative_unique_count"], 1)
        self.assertEqual(ladder["negative_unique_count"], 1)
        self.assertEqual(cone["negative_instance_count"], 1)
        self.assertAlmostEqual(cone["score"], ladder["score"], places=6)

    def test_shared_modifier_does_not_cross_match_other_negative_phrase(self):
        intent = task_intent_from_message(
            SimpleNamespace(
                task_id="cup",
                target_name="cup",
                target_attributes=[],
                env_related_structures=["desk", "monitor", "chair"],
                env_type_prior=[],
                obj_key_objects=[],
                obj_negative_clues=["door", "fire hydrant", "fire extinguisher"],
                ctx_left="",
                ctx_right="",
                raw_json="",
            ),
            "v1",
        )
        matches = matched_negative_phrases("fire hydrant", intent)
        self.assertEqual(len(matches), 1)
        self.assertEqual(matches[0], frozenset({"fire", "hydrant"}))

    def test_monotone_in_unique_and_instance_counts_and_neutral_unavailable(self):
        s_empty = semantic_room_score(self.intent, [])
        s_one = semantic_room_score(self.intent, ["ladder"])
        s_one_three_inst = semantic_room_score(
            self.intent, ["cardboard box", "cardboard box", "cardboard box"]
        )
        s_two = semantic_room_score(self.intent, ["ladder", "construction cone"])
        s_three = semantic_room_score(
            self.intent, ["ladder", "construction cone", "cardboard box"]
        )
        s_four = semantic_room_score(
            self.intent, ["ladder", "construction cone", "cardboard box", "pallet"]
        )
        self.assertEqual(s_empty, 0.0)
        self.assertGreater(s_empty, s_one)
        self.assertGreater(s_one, s_one_three_inst)
        self.assertGreater(s_one_three_inst, s_two)
        self.assertGreater(s_two, s_three)
        self.assertGreater(s_three, s_four)
        self.assertGreater(s_four, -1.0)

    def test_observation_tree_uses_median_per_frame_counts_and_neutral_unavailable(self):
        tree = JunctionObservationTree(
            semantic_scorer=lambda labels: semantic_room_score(self.intent, labels),
            semantic_evidence_scorer=lambda labels: semantic_room_evidence(self.intent, labels),
        )
        # Branch 10: 1 ladder across 8 frames (dwell length must not inflate count)
        tree.begin(1, 10, 0.0)
        for t in range(1, 9):
            tree.observe(1, 10, [{"label": "ladder", "score": 0.9}], float(t))
        r10 = tree.finish_room(1, 10, valid=True)

        # Branch 11: 3 cardboard boxes per frame across 4 frames
        tree.begin(1, 11, 0.5)
        for t in range(1, 5):
            tree.observe(
                1, 11,
                [
                    {"label": "cardboard box", "score": 0.8},
                    {"label": "cardboard box", "score": 0.85},
                    {"label": "cardboard box", "score": 0.75},
                ],
                float(t),
            )
        r11 = tree.finish_room(1, 11, valid=True)

        # Branch 12: valid room with no detections (unavailable -> neutral 0.0)
        tree.begin(1, 12, -0.5)
        r12 = tree.finish_room(1, 12, valid=True)

        self.assertEqual(r10["negative_unique_count"], 1)
        self.assertEqual(r10["negative_instance_count"], 1)
        self.assertEqual(r11["negative_unique_count"], 1)
        self.assertEqual(r11["negative_instance_count"], 3)
        self.assertEqual(r12["semantic_score"], 0.0)
        self.assertEqual(r12["semantic_score_source"], "unavailable")

        ranked = tree.finish_junction(1)
        self.assertEqual([r["branch_id"] for r in ranked], [12, 10, 11])


class LowScoreSelectionAndHeadingRecoveryTest(unittest.TestCase):
    def _build_selector_host(self, records, deltas, distances=None, infos=None,
                             preferred_portal_id=None, max_heading_deg=115.0):
        distances = distances or {pid: 2.0 for pid in records}
        infos = infos or {pid: 10.0 for pid in records}
        host = GlobalFrontierPortalSelectionMixin()
        host.task_semantic_value_enabled = True
        host.heading_semantic_override_enabled = True
        host.heading_semantic_override_min_score = 0.06
        host.heading_semantic_override_min_margin = 0.20
        host.heading_semantic_override_max_attempts = 2
        host.heading_semantic_override_hold_seconds = 8.0
        host.room_turn_soft_limit_deg = 60.0
        host.room_turn_straight_score_tolerance = 0.25
        host.completed_radius = 0.5
        host.current_physical_place_id = 1
        host.graph_route_portal_id = preferred_portal_id
        host.last_portal_excluded = 0
        host.last_portal_rejected = 0
        host.last_portal_costmap_rejected = 0
        host.last_portal_heading_rejected = 0
        host.last_portal_heading_overrides = 0
        host.last_portal_negative_turn_rejected = 0
        host.last_portal_negative_turn_last_resort = 0
        host.last_portal_direction_rejected = 0
        host.last_portal_source_side_rejections = 0
        host.last_portal_covered_cycle_skips = 0
        host.events = []
        host.publish_status = lambda name, **kw: host.events.append((name, kw))
        host.portal_hypothesis_ledger = SimpleNamespace(
            get=lambda pid: records.get(int(pid)),
            snapshot=lambda: list(records.values()),
            select=lambda pid, now=0.0: records.get(int(pid)),
        )
        host.region_memory = SimpleNamespace(
            by_id=lambda pid: {"id": int(pid), "state": "open", "endpoint_observations": 0},
        )
        host.cell_xy = lambda _msg, row, _col: (float(row), 0.0)
        host.frontier_is_rejected = lambda _x, _y, _now: False
        host.candidate_costmap_distance = lambda _val, x, _y: float(distances[int(x)])
        host.sealed_portal_reentry = lambda *args, **kwargs: None
        host._route_heading_penalty = lambda _req, ep, _xy: (
            math.radians(deltas[int(ep[0])]), 0.0
        )
        host.frontier_information = lambda _u, row, _col: float(infos[int(row)])
        host.frontier_structure = lambda _o, _r, _c: 1.0
        host.score_frontier_candidate = lambda _req, info, _st, dist, _hp, _x, _y: info - dist
        host._frontier_candidate_score = lambda info, _st, dist, *_args: float(info) - float(dist)
        host._portal_destination_class = lambda *args, **kwargs: ("new_place", {"label": 2})
        host._refresh_or_certify_portal_hypothesis = lambda _req, src, *_a, **_kw: records.get(int(src.hypothesis_id))
        host.portal_destination_is_admissible = lambda *args, **kwargs: True
        host._portal_graph_action = lambda *args, **kwargs: SimpleNamespace(
            kind="enter_new_place", reason="test"
        )
        host._note_portal_deferral = lambda pid, reason, _now, **kw: (pid, reason)
        host.place_work_items = None

        sources = {
            pid: SimpleNamespace(
                hypothesis_id=pid,
                frontier_row=pid, frontier_col=0,
                identity_row=pid, identity_col=0,
                endpoint_row=pid, endpoint_col=0,
                gate_row=pid, gate_col=0,
            )
            for pid in records
        }
        request = SimpleNamespace(
            message=SimpleNamespace(info=SimpleNamespace(resolution=0.1)),
            excluded=None,
            validation=object(),
            now=100.0,
            steps=np.zeros((20, 20), dtype=np.float32),
            score_path_from_steps=False,
            max_heading_delta=math.radians(max_heading_deg),
            unknown=np.zeros((20, 20), dtype=bool),
            occupied=np.zeros((20, 20), dtype=bool),
            robot_map=(0.0, 0.0),
            semantic_hint=None,
            semantic_pursuit=False,
            map_to_physical_xy=lambda x, y: (x, y),
            route_anchor_xy=(0.0, 0.0),
            components=None,
        )
        return host, request, sources

    def test_fewer_negatives_beats_closer_worse_negative_in_evidence_selection(self):
        records = {
            1: {
                "id": 1, "source_place_id": 1, "destination_place_id": 10,
                "semantic_score": -0.63, "gp_authentication_state": "completed",
            },
            2: {
                "id": 2, "source_place_id": 1, "destination_place_id": 11,
                "semantic_score": -0.23, "gp_authentication_state": "completed",
            },
        }
        host, request, sources = self._build_selector_host(
            records,
            deltas={1: 80.0, 2: 85.0},
            distances={1: 1.5, 2: 3.0},
            infos={1: 20.0, 2: 10.0},
        )
        selected = host._select_portal_transition(request, sources)
        self.assertIsNotNone(selected)
        self.assertEqual(int(selected[2]), 2)

    def test_t_junction_corridor_straight_still_skips_negative_side_room(self):
        records = {
            1: {
                "id": 1, "source_place_id": 1, "destination_place_id": 10,
                "semantic_score": 0.0, "gp_authentication_state": "completed",
            },
            2: {
                "id": 2, "source_place_id": 1, "destination_place_id": 11,
                "semantic_score": -0.41, "gp_authentication_state": "completed",
            },
        }
        host, request, sources = self._build_selector_host(
            records, deltas={1: 10.0, 2: 90.0},
        )
        selected = host._select_portal_transition(request, sources)
        self.assertIsNotNone(selected)
        self.assertEqual(int(selected[2]), 1)
        self.assertTrue(records[2].get("exploration_suppressed"))

    def test_strongly_negative_straight_does_not_retire_cleaner_side_room(self):
        records = {
            1: {
                "id": 1, "source_place_id": 1, "destination_place_id": 10,
                "semantic_score": -0.63, "gp_authentication_state": "completed",
            },
            2: {
                "id": 2, "source_place_id": 1, "destination_place_id": 11,
                "semantic_score": -0.23, "gp_authentication_state": "completed",
            },
        }
        host, request, sources = self._build_selector_host(
            records, deltas={1: 10.0, 2: 90.0},
        )
        selected = host._select_portal_transition(request, sources)
        self.assertIsNotNone(selected)
        self.assertFalse(records[2].get("exploration_suppressed", False))
        self.assertEqual(int(selected[2]), 2)

    def test_heading_deadlock_recovery_authorizes_preferred_behind_portal(self):
        records = {
            6: {
                "id": 6, "source_place_id": 1, "destination_place_id": 16,
                "semantic_score": -0.248, "gp_authentication_state": "completed",
                "heading_override_count": 0,
            },
        }
        host, request, sources = self._build_selector_host(
            records, deltas={6: 179.0}, preferred_portal_id=6,
        )
        selected = host._select_portal_transition(request, sources)
        self.assertIsNotNone(selected)
        self.assertEqual(host.last_portal_heading_overrides, 1)
        self.assertEqual(records[6]["heading_override_count"], 1)

    def test_non_preferred_behind_portal_stays_rejected_when_forward_exists(self):
        records = {
            5: {
                "id": 5, "source_place_id": 1, "destination_place_id": 15,
                "semantic_score": -0.23, "gp_authentication_state": "completed",
                "heading_override_count": 0,
            },
            6: {
                "id": 6, "source_place_id": 1, "destination_place_id": 16,
                "semantic_score": -0.23, "gp_authentication_state": "completed",
                "heading_override_count": 0,
            },
        }
        host, request, sources = self._build_selector_host(
            records, deltas={5: 20.0, 6: 179.0}, preferred_portal_id=None,
        )
        selected = host._select_portal_transition(request, sources)
        self.assertIsNotNone(selected)
        self.assertEqual(int(selected[2]), 5)
        self.assertEqual(records[6]["heading_override_count"], 0)

    def test_retired_portal_restore_rank_prefers_higher_semantic_score(self):
        host = GlobalFrontierPortalSelectionMixin()
        host.pose_odom = SimpleNamespace(x=0.0, y=0.0)
        closer_worse = {"id": 1, "physical_gate": [1.0, 0.0], "semantic_score": -0.63}
        farther_better = {"id": 2, "physical_gate": [5.0, 0.0], "semantic_score": -0.23}
        chosen = min([closer_worse, farther_better], key=host._retired_portal_restore_rank)
        self.assertEqual(chosen["id"], 2)

    def test_graph_route_planner_fallback_sorts_by_priority_and_score(self):
        planner = GraphRoutePlanner()
        result = planner.plan(
            2,
            places=[
                {"id": 1, "state": "open", "endpoint_observations": 1},
                {"id": 2, "state": "open", "endpoint_observations": 1},
            ],
            portals=[
                {"id": 20, "source_place_id": 1, "destination_place_id": 2, "state": "crossed"},
                {"id": 21, "source_place_id": 2, "destination_place_id": 3,
                 "state": "certified", "semantic_priority": 3, "semantic_score": -0.63},
                {"id": 22, "source_place_id": 2, "destination_place_id": 4,
                 "state": "certified", "semantic_priority": 2, "semantic_score": -0.23},
            ],
            branch_first=True,
            room_work_item_only=True,
            room_branch_scope={
                "origin_xy": [0.0, 0.0],
                "selected_branch_id": 1,
                "directions": [{"branch_id": 1, "direction_xy": [1.0, 0.0]}],
            },
            work_items=[],
        )
        self.assertEqual(result.action, ACTION_CROSS_PORTAL)
        self.assertEqual(result.first_portal_id, 22)


class ConservativePreFilterTest(unittest.TestCase):
    def test_prefilter_detects_return_side_via_entry_xy_even_if_goal_depth_hits_wall(self):
        # Corridor along x in [1.0, 9.0], y in [1.0, 3.0], wall at x < 1.0
        free = np.zeros((40, 100), dtype=bool)
        free[10:30, 10:90] = True
        msg = SimpleNamespace(
            header=SimpleNamespace(frame_id="map", stamp=SimpleNamespace(to_sec=lambda: 1.0)),
            info=SimpleNamespace(resolution=0.1, origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0))),
        )
        entry_portal = {
            "id": 9,
            "source_place_id": 1,
            "destination_place_id": 2,
            "state": "crossed",
            "crossing_count": 1,
            "gp_authentication_state": "completed",
            "physical_destination": [2.8, 2.0],
        }
        node = SimpleNamespace(
            _place_partition_tf_key=("map", 1.0),
            _place_partition_projector=lambda x, y: (x, y),
            _update_place_partition=lambda *args: None,
            current_physical_place_id=2,
            active_semantic_room={"portal_id": 9},
            portal_hypothesis_ledger=SimpleNamespace(get=lambda pid: entry_portal if int(pid) == 9 else None),
            current_place_scope_projected_portals=[],
        )
        tree = SimpleNamespace(nodes={6: {"physical_xy": [4.5, 2.0]}})
        branch = {
            "node_id": 6,
            "heading": math.pi,
            "physical_gate": [3.2, 2.0],
            "map_geometry": {
                "width": 2.0,
                "physical_bounds": [[3.2, 1.0], [3.2, 3.0]],
            },
        }
        ctx = SimpleNamespace(known_free=free, unknown=~free, components=SimpleNamespace(epoch=1))
        matched = duplicate_observation_portal(
            node, tree, branch, msg, ctx,
            goal_depth=2.5, required_depth=0.75, conservative_prefilter=True,
        )
        self.assertIsNotNone(matched)
        self.assertEqual(matched["id"], 9)
        self.assertEqual(branch["connection"], "return")

    def test_prefilter_never_prunes_genuine_new_door(self):
        free = np.zeros((40, 100), dtype=bool)
        free[10:30, 10:90] = True
        msg = SimpleNamespace(
            header=SimpleNamespace(frame_id="map", stamp=SimpleNamespace(to_sec=lambda: 1.0)),
            info=SimpleNamespace(resolution=0.1, origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0))),
        )
        entry_portal = {
            "id": 9,
            "source_place_id": 1,
            "destination_place_id": 2,
            "state": "crossed",
            "crossing_count": 1,
            "gp_authentication_state": "completed",
            "physical_destination": [2.8, 2.0],
        }
        node = SimpleNamespace(
            _place_partition_tf_key=("map", 1.0),
            _place_partition_projector=lambda x, y: (x, y),
            _update_place_partition=lambda *args: None,
            current_physical_place_id=2,
            active_semantic_room={"portal_id": 9},
            portal_hypothesis_ledger=SimpleNamespace(get=lambda pid: entry_portal if int(pid) == 9 else None),
            current_place_scope_projected_portals=[],
        )
        tree = SimpleNamespace(nodes={6: {"physical_xy": [4.5, 2.0]}})
        branch = {
            "node_id": 6,
            "heading": 0.0,
            "physical_gate": [6.0, 2.0],
            "map_geometry": {
                "width": 2.0,
                "physical_bounds": [[6.0, 1.0], [6.0, 3.0]],
            },
        }
        ctx = SimpleNamespace(known_free=free, unknown=~free, components=SimpleNamespace(epoch=1))
        matched = duplicate_observation_portal(
            node, tree, branch, msg, ctx,
            goal_depth=1.3, required_depth=0.75, conservative_prefilter=True,
        )
        self.assertIsNone(matched)

    def test_withdraw_pending_finishes_junction_when_other_branch_already_completed(self):
        task = JunctionDoorwayAuthentication(6, settle_seconds=0.0)
        b1 = DoorwayAuthentication(10, 6, (2.0, 0.0), (3.3, 0.0))
        b2 = DoorwayAuthentication(11, 6, (2.1, 0.0), (3.4, 0.0))
        task.add(b1, now=0.0)
        task.add(b2, now=0.0)
        task.start_next((0.0, 0.0), now=1.0)
        b1.state = "completed"
        task.active_branch_id = None
        task.phase = "watching"
        self.assertFalse(task.all_finished())
        self.assertTrue(task.withdraw_pending(11, now=2.0))
        self.assertTrue(task.all_finished())
        self.assertEqual(task.phase, "complete")


if __name__ == "__main__":
    unittest.main()
