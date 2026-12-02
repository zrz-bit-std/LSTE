#!/usr/bin/env python3
"""Unit tests for SUS Place micro-binding and env/ctx hotspot WIs."""

import math
import types
import unittest

import numpy as np

from global_frontier_candidate_scoring import GlobalFrontierCandidateScoringMixin
from global_frontier_event_callbacks import GlobalFrontierEventCallbacksMixin
from global_frontier_models import FrontierCandidateRoute
from global_frontier_pass_policy import evaluate_place_pass_policy
from global_frontier_semantic_belief import SemanticTaskIntent
from global_frontier_semantic_hotspots import (
    SemanticHotspotMemory,
    bbox_horizontal_angle_rad,
    scan_range_at_angle,
)
from global_frontier_work_items import PlaceWorkItemLedger


class SusPlaceMicroBindingTest(unittest.TestCase):
    def _make_callback_host(self):
        host = types.SimpleNamespace()
        host.current_task_id = "yellow_cup"
        host.current_physical_place_id = 6
        host.place_pass_since = {}
        host.place_sus_locked = set()
        host.events = []
        host.publish_status = lambda ev, **kw: host.events.append((ev, kw))
        host._semantic_stamp = lambda msg: float(getattr(msg, "stamp", 10.0))
        host.on_lste_state = GlobalFrontierEventCallbacksMixin.on_lste_state.__get__(host)
        return host

    def test_strict_sus_place_locking_and_pass_policy(self):
        host = self._make_callback_host()
        # PASS alone does not lock the Place
        host.on_lste_state(types.SimpleNamespace(task_id="yellow_cup", state=0, subtype="", stamp=10.0))
        self.assertNotIn(6, host.place_sus_locked)
        self.assertEqual(host.place_pass_since[6], 10.0)

        # SUSPICIOUS locks Place 6 and clears pass_since
        host.on_lste_state(types.SimpleNamespace(task_id="yellow_cup", state=1, subtype="Sus-C", stamp=12.0))
        self.assertIn(6, host.place_sus_locked)
        self.assertNotIn(6, host.place_pass_since)
        self.assertTrue(any(ev == "place_sus_locked" and kw["place_id"] == 6 for ev, kw in host.events))

        # Subsequent transient PASS frames do NOT re-arm pass_since or allow fast_exit
        host.on_lste_state(types.SimpleNamespace(task_id="yellow_cup", state=0, subtype="", stamp=20.0))
        self.assertNotIn(6, host.place_pass_since)
        policy = evaluate_place_pass_policy(
            lste_state="PASS",
            pass_duration_s=99.0,
            min_pass_seconds=6.0,
            max_pass_seconds=8.0,
            dfs_stack=(1, 6),
            place_evidence=None,
            supports=(),
            known_free=np.ones((10, 10), dtype=bool),
            unknown=np.zeros((10, 10), dtype=bool),
            occupied=np.zeros((10, 10), dtype=bool),
            resolution=0.1,
            place_sus_locked=True,
        )
        self.assertEqual(policy["mode"], "sus_place_locked")
        self.assertFalse(policy["fast_exit"])
        self.assertEqual(policy["prune_indices"], ())


class SemanticHotspotMemoryTest(unittest.TestCase):
    def test_projects_env_ctx_ignores_negative_and_marks_inspected(self):
        mem = SemanticHotspotMemory(cluster_radius=0.85)
        intent = SemanticTaskIntent(
            task_id="yellow_cup",
            task_version="v1",
            target_terms=frozenset(("yellow", "cup")),
            context_terms=frozenset(("desk", "table")),
            negative_terms=frozenset(("fire", "hydrant")),
            room_terms=frozenset(("chair", "monitor", "desk", "table")),
            negative_phrases=(frozenset(("fire", "hydrant")),),
        )
        scan = types.SimpleNamespace(
            angle_min=-math.pi / 2.0,
            angle_increment=math.radians(1.0),
            range_min=0.1,
            range_max=20.0,
            ranges=[3.0] * 181,
        )
        cam = types.SimpleNamespace(width=640, K=[554.0, 0.0, 320.0])
        # Center bbox (cx=0.5) -> rel_angle ~ 0 -> 3.0m ahead along +x
        dets = [
            types.SimpleNamespace(label="desk", score=0.8, cx=0.5, w=0.2),
            types.SimpleNamespace(label="chair", score=0.7, cx=0.52, w=0.1),
            types.SimpleNamespace(label="fire hydrant", score=0.95, cx=0.2, w=0.1),
        ]
        added = mem.observe_detections(6, dets, intent, (1.0, 2.0), 0.0, scan, cam, now=5.0)
        self.assertEqual(added, 2)
        clusters = mem.uninspected_clusters(6, min_hits=2)
        self.assertEqual(len(clusters), 1)
        self.assertAlmostEqual(clusters[0]["x"], 4.0, delta=0.2)
        self.assertAlmostEqual(clusters[0]["y"], 2.0, delta=0.2)
        self.assertGreater(clusters[0]["weight"], 1.5)

        # Approaching within 2.2m facing the cluster marks it inspected
        marked = mem.mark_observed_from_pose(6, (2.3, 2.0), 0.0, now=10.0)
        self.assertEqual(marked, 1)
        self.assertEqual(len(mem.uninspected_clusters(6, min_hits=2)), 0)


class HotspotWorkItemAndScoringTest(unittest.TestCase):
    def test_hotspot_bonus_reranks_wis_and_survives_reconcile(self):
        ledger = PlaceWorkItemLedger(0.5)
        wid = ledger.ensure_semantic_hotspot(
            6, 1, (4.0, 2.0), (1.0, 0.0), 2.5, now=10.0,
        )
        self.assertIsNotNone(wid)
        # Geometric reconcile with empty supports must not retire semantic_hotspot
        ledger.reconcile(6, (), now=11.0)
        item = next(i for i in ledger.snapshot() if i["id"] == wid)
        self.assertEqual(item["state"], "unresolved")
        self.assertEqual(item["kind"], "semantic_hotspot")

        # Scoring prefers semantic_hotspot / hotspot-near candidate over empty corner
        host = types.SimpleNamespace()
        host.structure_weight = 0.16
        host.semantic_hint_weight = 0.0
        host.semantic_hint_max_distance = 12.0
        host.place_sus_locked = {6}
        host.task_semantic_value_enabled = False
        host.semantic_hotspots = SemanticHotspotMemory()
        intent = SemanticTaskIntent(
            task_id="yellow_cup",
            task_version="v1",
            target_terms=frozenset(("cup",)),
            context_terms=frozenset(("desk",)),
            negative_terms=frozenset(),
            room_terms=frozenset(("desk", "chair")),
        )
        scan = types.SimpleNamespace(
            angle_min=-1.0, angle_increment=0.05, range_min=0.1, range_max=20.0, ranges=[3.0] * 41,
        )
        host.semantic_hotspots.observe_detections(
            6,
            [types.SimpleNamespace(label="desk", score=0.9, cx=0.5, w=0.2)] * 2,
            intent, (1.0, 2.0), 0.0, scan, None, now=10.0,
        )
        host.frontier_information = lambda _u, _r, _c: 10
        host._candidate_region_pool = lambda _req, _cand, _ctx, _inf: ("new", 1)
        host.frontier_structure = lambda _o, _r, _c: 2
        host._route_heading_penalty = lambda _req, _rc, _xy: (0.0, 0.0)
        host._frontier_candidate_score = GlobalFrontierCandidateScoringMixin._frontier_candidate_score.__get__(host)
        host._score_frontier_endpoint = GlobalFrontierCandidateScoringMixin._score_frontier_endpoint.__get__(host)

        req = types.SimpleNamespace(
            unknown=np.zeros((10, 10), dtype=bool),
            occupied=np.zeros((10, 10), dtype=bool),
            max_heading_delta=None,
            semantic_hint=None,
            semantic_pursuit=False,
            map_to_physical_xy=None,
        )
        ctx = types.SimpleNamespace(source_place_id=6)
        cand_corner = FrontierCandidateRoute(
            row=1, col=1, action_tier="local", place_hops=0,
            x=10.0, y=10.0, path_distance=2.0, score_path_distance=2.0,
            work_item_id=2, work_item_match="rehydrated_work_item",
        )
        cand_hotspot = FrontierCandidateRoute(
            row=2, col=2, action_tier="local", place_hops=0,
            x=3.5, y=2.0, path_distance=2.0, score_path_distance=2.0,
            work_item_id=wid, work_item_match="semantic_hotspot",
        )
        scored_corner = host._score_frontier_endpoint(req, 1, 1, cand_corner, ctx)
        scored_hotspot = host._score_frontier_endpoint(req, 2, 2, cand_hotspot, ctx)
        self.assertGreater(scored_hotspot[0][7], scored_corner[0][7] + 3.0)

        # Resolving marks it resolved
        ledger.resolve_semantic_hotspot(6, 1, now=15.0)
        item = next(i for i in ledger.snapshot() if i["id"] == wid)
        self.assertEqual(item["state"], "resolved")


    def test_on_detections_reads_semantic_place_belief_intent_and_prunes_bare_wis(self):
        from global_frontier_semantic_belief import SemanticPlaceBelief

        host = types.SimpleNamespace()
        host.current_task_id = "yellow_cup"
        host.current_physical_place_id = 6
        host.semantic_place_belief = SemanticPlaceBelief()
        host.semantic_place_belief.intent = SemanticTaskIntent(
            task_id="yellow_cup",
            task_version="v1",
            target_terms=frozenset(("yellow", "cup")),
            context_terms=frozenset(("desk",)),
            negative_terms=frozenset(("fire", "hydrant")),
            room_terms=frozenset(("chair", "monitor", "desk")),
        )
        host.semantic_hotspots = SemanticHotspotMemory(cluster_radius=0.85)
        host.pose_odom = types.SimpleNamespace(x=16.0, y=-10.0, theta=0.7)
        host.gp_branch_scan = types.SimpleNamespace(
            angle_min=-1.5, angle_increment=0.05, range_min=0.1, range_max=20.0, ranges=[3.5] * 61,
        )
        host.gp_branch_camera_info = None
        host.active_portal_authentication = lambda: None
        host.gp_observation_tree = None
        host._detection_labels = lambda msg: (["chair", "desk"], [])
        host._target_visual_control_suppressed = lambda: False
        host._semantic_stamp = lambda msg: 100.0
        host.portal_room_observation_context = lambda auth: None
        host._record_target_belief_observation = lambda *a, **kw: None
        host._record_semantic_observation = lambda *a, **kw: None
        host.on_detections = GlobalFrontierEventCallbacksMixin.on_detections.__get__(host)

        msg = types.SimpleNamespace(
            task_id="yellow_cup",
            env_dets=[
                types.SimpleNamespace(label="chair", score=0.8, cx=0.5, w=0.1),
                types.SimpleNamespace(label="desk", score=0.9, cx=0.5, w=0.2),
            ],
        )
        host.on_detections(msg)
        host.on_detections(msg)
        clusters = host.semantic_hotspots.uninspected_clusters(6, min_hits=2)
        self.assertEqual(len(clusters), 1)

        # Prune bare-corner frontier_observation WIs (>3.0m from hotspot), keep near-hotspot, portal_exit & semantic_hotspot
        ledger = PlaceWorkItemLedger(0.5)
        hs_x, hs_y = clusters[0]["x"], clusters[0]["y"]
        ledger._new_item(6, frozenset(), 100.0, xy=(21.6, -3.9), anchor_xy=(21.6, -3.9), normal_xy=(0.0, 1.0))  # far empty corner
        near_item = ledger._new_item(6, frozenset(), 100.0, xy=(hs_x + 0.5, hs_y), anchor_xy=(hs_x + 0.5, hs_y), normal_xy=(1.0, 0.0))
        ledger.ensure_place_exit(6, 8, 5, (15.4, -11.8), (16.0, -11.0), now=100.0)
        hs_wi = ledger.ensure_semantic_hotspot(6, clusters[0]["id"], (hs_x, hs_y), (1.0, 1.0), clusters[0]["weight"], now=100.0)

        pruned = ledger.prune_non_hotspot_observations(6, [(hs_x, hs_y)], keep_radius=3.0, now=101.0)
        self.assertEqual(len(pruned), 1)
        by_id = {w["id"]: w for w in ledger.snapshot()}
        self.assertEqual(by_id[pruned[0]]["state"], "resolved")
        self.assertEqual(by_id[near_item["id"]]["state"], "unresolved")
        self.assertEqual(by_id[hs_wi]["state"], "unresolved")
        self.assertIsNotNone(ledger.place_exit_item(6))

    def test_snapshot_exports_hotspot_cluster_id_and_resolves(self):
        ledger = PlaceWorkItemLedger(0.5)
        wid = ledger.ensure_semantic_hotspot(
            6, 42, (4.0, 2.0), (1.0, 0.0), 2.5, now=10.0,
        )
        snap = {w["id"]: w for w in ledger.snapshot()}
        self.assertEqual(snap[wid]["hotspot_cluster_id"], 42)
        self.assertAlmostEqual(snap[wid]["hotspot_weight"], 2.5)
        resolved = ledger.resolve_semantic_hotspot(
            6, snap[wid]["hotspot_cluster_id"], now=12.0, reason="hotspot_inspected",
        )
        self.assertIsNotNone(resolved)
        snap2 = {w["id"]: w for w in ledger.snapshot()}
        self.assertEqual(snap2[wid]["state"], "resolved")

    def test_unreachable_semantic_hotspot_resolves_after_threshold_cycles(self):
        from global_frontier_candidate_work_items import GlobalFrontierCandidateWorkItemMixin

        ledger = PlaceWorkItemLedger(0.5)
        mem = SemanticHotspotMemory(cluster_radius=0.85)
        mem._clusters_by_place[6] = [{
            "id": 7,
            "x": 20.0,
            "y": 20.0,
            "weight": 2.0,
            "hits": 2,
            "labels": ["desk"],
            "last_seen": 10.0,
            "inspected": False,
            "exhausted": False,
            "origin_x": 19.0,
            "origin_y": 20.0,
            "attempt_count": 0,
        }]
        wid = ledger.ensure_semantic_hotspot(6, 7, (20.0, 20.0), (1.0, 0.0), 2.0, now=10.0)

        host = types.SimpleNamespace()
        host.place_work_items = ledger
        host.semantic_hotspots = mem
        host.semantic_hotspot_unreachable_resolve_cycles = 3
        host.nearest_reachable_cell = lambda msg, steps, x, y: None
        host.planning_should_preempt = lambda: False
        host.frontier_approach_distance = 0.8
        host.completed_radius = 0.6
        host._finite_xy = GlobalFrontierCandidateWorkItemMixin._finite_xy
        host._finite_normal = GlobalFrontierCandidateWorkItemMixin._finite_normal
        host._work_item_map_anchor = GlobalFrontierCandidateWorkItemMixin._work_item_map_anchor.__get__(host)
        host._work_item_map_normal = GlobalFrontierCandidateWorkItemMixin._work_item_map_normal.__get__(host)
        host.pending_local_work_item_candidates = GlobalFrontierCandidateWorkItemMixin.pending_local_work_item_candidates.__get__(host)
        host._viewpoint_ladder = lambda anchor, normal, depth: [("normal", (19.2, 20.0))]

        msg = types.SimpleNamespace(
            header=types.SimpleNamespace(stamp=15.0, frame_id="map"),
            info=types.SimpleNamespace(resolution=0.1),
        )
        req = types.SimpleNamespace(
            message=msg,
            steps=np.full((10, 10), -1, dtype=np.int32),
            components=types.SimpleNamespace(epoch=1),
            map_to_physical_xy=None,
            physical_to_map_xy=None,
            validation=None,
            occupied=None,
            known_free=None,
        )
        ctx = types.SimpleNamespace(source_place_id=6, work_item_filter=None, selected_work_item_id=None)

        for _ in range(2):
            host.pending_local_work_item_candidates(req, ctx, None, None)
            wi = next(w for w in ledger.snapshot() if w["id"] == wid)
            self.assertEqual(wi["state"], "unresolved")

        host.pending_local_work_item_candidates(req, ctx, None, None)
        wi = next(w for w in ledger.snapshot() if w["id"] == wid)
        self.assertEqual(wi["state"], "resolved")
        self.assertTrue(mem.cluster_by_id(6, 7)["exhausted"])


if __name__ == "__main__":
    unittest.main()
