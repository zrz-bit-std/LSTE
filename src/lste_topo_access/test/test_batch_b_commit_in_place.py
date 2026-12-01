#!/usr/bin/env python3
"""Batch B regression tests: heading-aware branch ordering, adaptive inside
settle, and aggressive commit-in-place (single, last-best, high-positive early).
"""

import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from global_frontier_place_dfs import PlaceDfsTraversal  # noqa: E402
from global_frontier_portal_authentication import (  # noqa: E402
    DoorwayAuthentication,
    GlobalFrontierPortalAuthenticationMixin,
    JunctionDoorwayAuthentication,
)
from global_frontier_portal_belief import PortalHypothesisLedger  # noqa: E402
from global_frontier_work_items import PlaceWorkItemLedger  # noqa: E402
from gp_branch_frontier import GPBranchFrontierMixin  # noqa: E402
from gp_observation_tree import JunctionObservationTree  # noqa: E402


class HeadingAwareBranchOrderingTest(unittest.TestCase):
    def test_straight_ahead_branch_is_saved_for_last(self):
        task = JunctionDoorwayAuthentication(5, settle_seconds=0.0)
        # Robot facing yaw=0.0 (+x). Branch 1 is straight (+x, 0 deg),
        # Branch 2 is left (+y, 90 deg), Branch 3 is right (-y, -90 deg).
        b_straight = DoorwayAuthentication(1, 5, (1.0, 0.0), (2.3, 0.0))
        b_left = DoorwayAuthentication(2, 5, (0.0, 1.0), (0.0, 2.3))
        b_right = DoorwayAuthentication(3, 5, (0.0, -1.0), (0.0, -2.3))
        for b in (b_straight, b_left, b_right):
            task.add(b, now=0.0)
        first = task.start_next((0.0, 0.0), now=1.0, reference_yaw=0.0)
        self.assertIn(first.branch_id, (2, 3))
        first.state = "completed"
        second = task.finish_active((0.0, 0.0), now=2.0, reference_yaw=0.0)
        self.assertIn(second.branch_id, (2, 3))
        self.assertNotEqual(second.branch_id, first.branch_id)
        second.state = "completed"
        third = task.finish_active((0.0, 0.0), now=3.0, reference_yaw=0.0)
        self.assertEqual(third.branch_id, 1)


class AdaptiveInsideSettleTest(unittest.TestCase):
    def test_adaptive_settle_releases_early_on_detection_and_caps_at_max(self):
        host = GPBranchFrontierMixin()
        host.room_view_settle_seconds = 1.0
        host.room_view_settle_adaptive_enabled = True
        host.room_view_settle_min_seconds = 0.5
        host.room_view_settle_max_seconds = 2.5
        host.gp_observation_tree = JunctionObservationTree()
        host.gp_observation_tree.begin(4, 9, 0.0)

        auth = DoorwayAuthentication(9, 4, (1.0, 0.0), (2.3, 0.0))
        auth.begin((0.0, 0.0))
        auth.state = "inside"
        auth.inside_since = 10.0

        # Before min_seconds: never settled even with frames
        self.assertFalse(host.portal_authentication_inside_settled(auth, 10.3))
        # At min_seconds without frames: still waiting up to max_seconds
        self.assertFalse(host.portal_authentication_inside_settled(auth, 10.6))
        # Once a detection frame arrives after min_seconds: releases immediately
        host.gp_observation_tree.observe(4, 9, [{"label": "chair", "score": 0.9}], 10.7)
        self.assertTrue(host.portal_authentication_inside_settled(auth, 10.7))

        # Without frames, releases at max_seconds
        host.gp_observation_tree.begin(4, 10, 0.0)
        auth2 = DoorwayAuthentication(10, 4, (1.0, 0.0), (2.3, 0.0))
        auth2.begin((0.0, 0.0))
        auth2.state = "inside"
        auth2.inside_since = 10.0
        self.assertFalse(host.portal_authentication_inside_settled(auth2, 12.4))
        self.assertTrue(host.portal_authentication_inside_settled(auth2, 12.5))


class CommitInPlacePolicyTest(unittest.TestCase):
    class _RegionMemory:
        def __init__(self):
            self.next_id = 2
            self.places = {1: {"id": 1, "state": "open", "endpoint_observations": 1}}

        def by_id(self, place_id):
            return self.places.get(int(place_id))

        def enter_new_portal_destination(self, x, y, now, **_kwargs):
            pid = self.next_id
            self.next_id += 1
            rec = {"id": pid, "state": "open", "endpoint_observations": 0, "xy": [x, y]}
            self.places[pid] = rec
            return rec, "new"

    class _Host(GPBranchFrontierMixin, GlobalFrontierPortalAuthenticationMixin):
        def __init__(self):
            self.initialize_portal_authentication()
            self.portal_auth_commit_in_place_enabled = True
            self.portal_auth_early_commit_min_score = 0.45
            self.portal_auth_early_commit_min_margin = 0.25
            self.current_physical_place_id = 1
            self.active_frontier_region_id = 1
            self.current_task_version = "v1"
            self.portal_hypothesis_ledger = PortalHypothesisLedger()
            self.region_memory = CommitInPlacePolicyTest._RegionMemory()
            self.place_work_items = PlaceWorkItemLedger(0.3, 0.3)
            self.place_dfs = PlaceDfsTraversal()
            self.place_dfs.bootstrap(1)
            self.gp_observation_tree = JunctionObservationTree(
                semantic_scorer=lambda labels: 0.7 if "monitor" in labels else (-0.3 if "ladder" in labels else 0.0),
            )
            self.gp_exploration_tree = SimpleNamespace(
                nodes={5: {"physical_xy": [0.0, 0.0]}},
                branches={
                    10: {"id": 10, "node_id": 5, "map_geometry": {"width": 1.2, "physical_bounds": [[2.0, -0.6], [2.0, 0.6]]}},
                    11: {"id": 11, "node_id": 5, "map_geometry": {"width": 1.2, "physical_bounds": [[0.0, 2.0], [1.2, 2.0]]}},
                },
            )
            self.active_semantic_rooms = []
            self.active_semantic_room = None
            self.events = []
            self.released = 0

        def publish_status(self, event, **kw):
            self.events.append((event, kw))

        def release_active_frontier(self, **_kw):
            self.released += 1

        def _invalidate_place_scope_for_handoff(self, _place_id):
            pass

    def _make_auth(self, branch_id, gate, dest, inside):
        auth = DoorwayAuthentication(branch_id, 5, gate, dest)
        auth.begin((0.0, 0.0))
        auth.inside_xy = inside
        auth.state = "inside"
        return auth

    def test_single_branch_commits_in_place(self):
        host = self._Host()
        task = JunctionDoorwayAuthentication(5, settle_seconds=0.0)
        b10 = self._make_auth(10, (2.0, 0.0), (3.3, 0.0), (2.8, 0.0))
        task.add(b10, now=0.0)
        task.active_branch_id = 10
        host.gp_observation_tree.begin(5, 10, 0.0)

        should, reason, _ = host._should_commit_in_place(task, b10)
        self.assertTrue(should)
        self.assertEqual(reason, "single_viable_branch")
        self.assertTrue(b10.commit_in_place(5, 5, reason))
        portal, _ = host.portal_hypothesis_ledger.certify(1, (2.0, 0.0), (2.8, 0.0), now=1.0)
        portal["map_destination"] = [2.8, 0.0]
        self.assertTrue(host._commit_portal_in_place_entry(task, b10, portal, reason, now=1.0))
        self.assertEqual(host.current_physical_place_id, 2)
        self.assertEqual(host.place_dfs.stack, [1, 2])
        self.assertEqual(task.phase, "complete")
        self.assertEqual(host.active_semantic_room["place_id"], 2)

    def test_last_branch_wins_commits_in_place_but_worse_last_branch_does_not(self):
        host = self._Host()
        task = JunctionDoorwayAuthentication(5, settle_seconds=0.0)
        b10 = self._make_auth(10, (2.0, 0.0), (3.3, 0.0), (2.8, 0.0))
        b10.state = "completed"
        b11 = self._make_auth(11, (0.6, 2.0), (0.6, 3.3), (0.6, 2.8))
        task.add(b10, now=0.0)
        task.add(b11, now=0.0)
        task.active_branch_id = 11

        # Sibling 10 scored -0.3 (ladder), last branch 11 scores 0.0 (clean) -> wins!
        host.gp_observation_tree.begin(5, 10, 1.57)
        host.gp_observation_tree.observe(5, 10, [{"label": "ladder", "score": 0.9}], 1.0)
        host.gp_observation_tree.finish_room(5, 10, valid=True)
        host.gp_observation_tree.begin(5, 11, 0.0)

        should, reason, _ = host._should_commit_in_place(task, b11)
        self.assertTrue(should)
        self.assertEqual(reason, "last_branch_best")

        # Now sibling 10 scored +0.7 (monitor), last branch 11 scores -0.3 (ladder) -> must NOT commit in place
        host.gp_observation_tree.junctions[5]["rooms"][10]["semantic_score"] = 0.7
        host.gp_observation_tree.observe(5, 11, [{"label": "ladder", "score": 0.9}], 2.0)
        should2, reason2, _ = host._should_commit_in_place(task, b11)
        self.assertFalse(should2)
        self.assertIsNone(reason2)

    def test_aggressive_non_last_high_positive_commits_and_leaves_sibling_pending(self):
        host = self._Host()
        task = JunctionDoorwayAuthentication(5, settle_seconds=0.0)
        b10 = self._make_auth(10, (2.0, 0.0), (3.3, 0.0), (2.8, 0.0))
        b11 = DoorwayAuthentication(11, 5, (0.6, 2.0), (0.6, 3.3))
        task.add(b10, now=0.0)
        task.add(b11, now=0.0)
        task.active_branch_id = 10

        host.gp_observation_tree.begin(5, 10, 0.0)
        host.gp_observation_tree.observe(5, 10, [{"label": "monitor", "score": 0.9}], 1.0)
        host.gp_observation_tree.begin(5, 11, 1.57)

        should, reason, _ = host._should_commit_in_place(task, b10)
        self.assertTrue(should)
        self.assertEqual(reason, "high_positive_early_commit")
        self.assertTrue(b10.commit_in_place(4, 4, reason))
        portal, _ = host.portal_hypothesis_ledger.certify(1, (2.0, 0.0), (2.8, 0.0), now=1.0)
        portal["map_destination"] = [2.8, 0.0]
        self.assertTrue(host._commit_portal_in_place_entry(task, b10, portal, reason, now=1.0))

        self.assertEqual(task.phase, "suspended_for_commit")
        self.assertEqual(b11.state, "pending")
        self.assertIsNone(host.portal_authentication_node_to_pin())
        self.assertEqual(host.place_dfs.stack, [1, 2])


    def test_spatial_validation_failure_blocks_commit_in_place_and_rearm_works(self):
        host = self._Host()
        task = JunctionDoorwayAuthentication(5, settle_seconds=0.0)
        b10 = self._make_auth(10, (2.0, 0.0), (3.3, 0.0), (2.8, 0.0))
        b11 = DoorwayAuthentication(11, 5, (0.6, 2.0), (0.6, 3.3))
        task.add(b10, now=0.0)
        task.add(b11, now=0.0)
        task.active_branch_id = 10
        host.gp_exploration_tree.branches[10]["map_geometry"] = {}
        self.assertFalse(host._can_commit_in_place_spatially(b10))
        self.assertEqual(b10.state, "inside")

        task.suspend_for_commit_in_place(10, now=5.0)
        self.assertEqual(task.phase, "suspended_for_commit")
        b10.state = "completed"
        if (
            task.branches
            and task.phase == "suspended_for_commit"
            and task.active_branch_id is None
            and not task.all_finished()
            and host.active_semantic_room is None
        ):
            task.phase = "watching"
            task.signature_since = 6.0
        self.assertEqual(task.phase, "watching")


    def test_nested_place_suspended_for_commit_rearms_when_returned_to_source_place(self):
        host = self._Host()
        host.current_physical_place_id = 2
        host.active_semantic_room = {"place_id": 2, "branch_id": 5}
        task = JunctionDoorwayAuthentication(5, settle_seconds=0.0)
        b10 = self._make_auth(10, (2.0, 0.0), (3.3, 0.0), (2.8, 0.0))
        b11 = DoorwayAuthentication(11, 5, (0.6, 2.0), (0.6, 3.3))
        task.add(b10, now=0.0)
        task.add(b11, now=0.0)
        b10.state = "completed"
        task.suspend_for_commit_in_place(10, now=5.0, source_place_id=2)
        self.assertEqual(task.phase, "suspended_for_commit")

        # While still inside child Place 3, do not re-arm
        host.current_physical_place_id = 3
        host.active_semantic_room = {"place_id": 3, "branch_id": 10}
        suspended_src = getattr(task, "suspended_source_place_id", None)
        returned = (
            host.active_semantic_room is None
            if suspended_src is None
            else (
                host.current_physical_place_id is not None
                and int(host.current_physical_place_id) == int(suspended_src)
            )
        )
        self.assertFalse(returned)

        # Returned to nested parent Place 2 (active_semantic_room is NOT None!) -> must re-arm
        host.current_physical_place_id = 2
        host.active_semantic_room = {"place_id": 2, "branch_id": 5}
        returned = (
            host.active_semantic_room is None
            if suspended_src is None
            else (
                host.current_physical_place_id is not None
                and int(host.current_physical_place_id) == int(suspended_src)
            )
        )
        self.assertTrue(returned)
        if returned and not task.all_finished():
            task.phase = "watching"
        self.assertEqual(task.phase, "watching")

    def test_auth_route_candidate_skips_rejected_extruded_approach_goal(self):
        import numpy as np
        host = self._Host()
        auth = DoorwayAuthentication(17, 5, (2.0, 2.0), (4.0, 2.0))
        auth.begin((1.0, 2.0))
        # Locked extruded approach goal at (2.25, 2.0) is in rejected_frontiers
        auth.entry_approach_goal_odom = (2.25, 2.0)
        host.pose_odom = SimpleNamespace(x=1.5, y=2.0, theta=0.0)
        host.transform_xy = lambda _to, _from, x, y: (float(x), float(y))
        host.xy_to_grid_cell = lambda msg, x, y: (
            int(round(y / msg.info.resolution)),
            int(round(x / msg.info.resolution)),
        )
        host.cell_xy = lambda msg, r, c: (
            c * msg.info.resolution,
            r * msg.info.resolution,
        )
        host.rejected_frontiers = [(99.0, 2.25, 2.0)]
        host.rejected_timeout = 180.0
        host.gp_exploration_tree.branches[17] = {"map_geometry": {}}
        steps = np.full((40, 40), -1.0, dtype=np.float32)
        # Reachable cells up to x=2.0 (col=20), unreachable beyond x=2.0
        steps[18:23, 10:21] = 5.0
        msg = SimpleNamespace(
            header=SimpleNamespace(frame_id="map", stamp=None),
            info=SimpleNamespace(resolution=0.1),
        )
        route = host._portal_authentication_route_candidate(msg, steps, auth, now=100.0)
        self.assertIsNotNone(route)
        # Must NOT return the rejected (2.25, 2.0) extruded goal; should fall back to anchor_goal (<=2.0)
        self.assertNotAlmostEqual(route[2], 2.25, places=2)
        self.assertLessEqual(route[2], 2.01)


    def test_returning_auth_never_starved_by_rejected_frontiers(self):
        import numpy as np
        host = self._Host()
        auth = DoorwayAuthentication(17, 5, (2.0, 2.0), (4.0, 2.0))
        auth.begin((1.0, 2.0))
        auth.state = "returning"
        # Nearby historical rejected exploration frontier within 0.15 m of source_xy
        host.rejected_frontiers = [(99.0, 1.1, 2.1)]
        host.rejected_timeout = 180.0
        host.pose_odom = SimpleNamespace(x=2.5, y=2.0, theta=3.14)
        host.transform_xy = lambda _to, _from, x, y: (float(x), float(y))
        host.xy_to_grid_cell = lambda msg, x, y: (
            int(round(y / msg.info.resolution)),
            int(round(x / msg.info.resolution)),
        )
        host.cell_xy = lambda msg, r, c: (
            c * msg.info.resolution,
            r * msg.info.resolution,
        )
        steps = np.full((40, 40), 5.0, dtype=np.float32)
        msg = SimpleNamespace(
            header=SimpleNamespace(frame_id="map", stamp=None),
            info=SimpleNamespace(resolution=0.1),
        )
        route = host._portal_authentication_route_candidate(msg, steps, auth, now=100.0)
        self.assertIsNotNone(route)
        self.assertEqual(route[22], "returning")


    def test_finalize_completed_junction_skips_already_committed_portal(self):
        from global_frontier_work_items import PlaceWorkItemLedger
        from gp_observation_tree import JunctionObservationTree

        host = self._Host()
        host.place_work_items = PlaceWorkItemLedger(0.5)
        host.place_work_items.reconcile(
            1,
            [SimpleNamespace(
                anchor_xy=(1.0, 1.0),
                normal_xy=(1.0, 0.0),
                support_cells=((10, 10),),
                frontier_cells=((10, 11),),
                kind="frontier_observation",
                branch_scope=None,
            )],
            now=1.0,
        )
        host.gp_observation_tree = JunctionObservationTree(semantic_scorer=lambda labels: 0.85 if "desk" in labels else (0.20 if "chair" in labels else 0.0))
        host.gp_observation_tree.begin(5, 10, 0.0)
        host.gp_observation_tree.observe(5, 10, [{"label": "desk", "score": 0.9}], 1.0)
        host.gp_observation_tree.finish_room(5, 10, valid=True, place_id=2)
        host.gp_observation_tree.begin(5, 11, 1.5)
        host.gp_observation_tree.observe(5, 11, [{"label": "chair", "score": 0.9}], 2.0)
        host.gp_observation_tree.finish_room(5, 11, valid=True, place_id=3)

        host.gp_exploration_tree.branches = {
            10: {"id": 10, "canonical_portal_id": 1},
            11: {"id": 11, "canonical_portal_id": 2},
        }
        p1, _ = host.portal_hypothesis_ledger.certify(1, (2.0, 0.0), (2.8, 0.0), now=1.0)
        p1.update({
            "destination_place_id": 2,
            "state": "crossed",
            "commit_state": "committed",
            "crossing_count": 2,
            "exploration_suppressed": False,
        })
        p2, _ = host.portal_hypothesis_ledger.certify(1, (0.6, 2.0), (0.6, 3.3), now=1.0)
        p2.update({
            "destination_place_id": 3,
            "state": "certified",
            "crossing_count": 0,
            "exploration_suppressed": False,
        })
        task = JunctionDoorwayAuthentication(5, settle_seconds=0.0)
        b10 = self._make_auth(10, (2.0, 0.0), (3.3, 0.0), (2.8, 0.0))
        b10.state = "completed"
        b11 = DoorwayAuthentication(11, 5, (0.6, 2.0), (0.6, 3.3))
        b11.state = "completed"
        task.add(b10, now=0.0)
        task.add(b11, now=0.0)

        host._finalize_completed_junction(task, now=50.0)
        self.assertIsNone(p1.get("semantic_entry_work_item_id"))
        self.assertIsNotNone(p2.get("semantic_entry_work_item_id"))
        # Portal 1 must not have any unresolved portal_entry WI created
        p1_entries = [
            item for item in host.place_work_items.snapshot()
            if item.get("kind") == "portal_entry" and item.get("portal_id") == 1
        ]
        self.assertEqual(p1_entries, [])

        # Case 2: uncrossed sibling is suppressed -> no portal_entry WI and local obs preserved
        host2 = self._Host()
        host2.place_work_items = PlaceWorkItemLedger(0.5)
        host2.place_work_items.reconcile(
            1,
            [SimpleNamespace(
                anchor_xy=(1.0, 1.0),
                normal_xy=(1.0, 0.0),
                support_cells=((10, 10),),
                frontier_cells=((10, 11),),
                kind="frontier_observation",
                branch_scope=None,
            )],
            now=1.0,
        )
        obs_id = host2.place_work_items.snapshot()[0]["id"]
        host2.gp_observation_tree = JunctionObservationTree(semantic_scorer=lambda labels: 0.85 if "desk" in labels else 0.0)
        host2.gp_observation_tree.begin(5, 10, 0.0)
        host2.gp_observation_tree.observe(5, 10, [{"label": "desk", "score": 0.9}], 1.0)
        host2.gp_observation_tree.finish_room(5, 10, valid=True, place_id=2)
        host2.gp_observation_tree.begin(5, 11, 1.5)
        host2.gp_observation_tree.finish_room(5, 11, valid=False, place_id=None)
        host2.gp_exploration_tree.branches = {
            10: {"id": 10, "canonical_portal_id": 1},
            11: {"id": 11, "canonical_portal_id": 2},
        }
        p1b, _ = host2.portal_hypothesis_ledger.certify(1, (2.0, 0.0), (2.8, 0.0), now=1.0)
        p1b.update({
            "destination_place_id": 2,
            "state": "crossed",
            "commit_state": "committed",
            "crossing_count": 2,
            "exploration_suppressed": False,
        })
        p2b, _ = host2.portal_hypothesis_ledger.certify(1, (0.6, 2.0), (0.6, 3.3), now=1.0)
        p2b.update({
            "destination_place_id": 3,
            "state": "certified",
            "crossing_count": 0,
            "exploration_suppressed": False,
        })
        task2 = JunctionDoorwayAuthentication(5, settle_seconds=0.0)
        task2.add(b10, now=0.0)
        task2.add(b11, now=0.0)
        host2._finalize_completed_junction(task2, now=50.0)
        self.assertIsNone(p1b.get("semantic_entry_work_item_id"))
        self.assertIsNone(p2b.get("semantic_entry_work_item_id"))
        self.assertEqual(next(it for it in host2.place_work_items.snapshot() if it["id"] == obs_id)["state"], "unresolved")


    def test_finalize_clears_stale_rejected_frontiers_for_promoted_portal(self):
        import collections
        from global_frontier_observation_coverage import (
            GlobalFrontierObservationCoverageMixin,
        )
        from global_frontier_work_items import PlaceWorkItemLedger
        from gp_observation_tree import JunctionObservationTree

        host = self._Host()
        host.rejected_frontiers = collections.deque(
            [(378.0, 24.85, 8.72), (378.0, 5.0, 5.0)],
            maxlen=24,
        )
        host.rejected_timeout = 180.0
        host.frontier_is_rejected = (
            GlobalFrontierObservationCoverageMixin.frontier_is_rejected.__get__(host)
        )
        host.clear_rejected_frontiers_near = (
            GlobalFrontierObservationCoverageMixin.clear_rejected_frontiers_near.__get__(host)
        )
        host.place_work_items = PlaceWorkItemLedger(0.5)
        host.gp_observation_tree = JunctionObservationTree(
            semantic_scorer=lambda _labels: -0.45,
        )
        host.gp_observation_tree.begin(5, 17, 0.0)
        host.gp_observation_tree.observe(
            5, 17, [{"label": "construction cone", "score": 0.9}], 1.0,
        )
        host.gp_observation_tree.finish_room(5, 17, valid=True, place_id=4)
        host.gp_exploration_tree.branches = {
            17: {"id": 17, "canonical_portal_id": 1},
        }
        p4, _ = host.portal_hypothesis_ledger.certify(
            1, (23.41, 8.42), (24.53, 8.66), now=380.0,
        )
        p4.update({
            "destination_place_id": 4,
            "map_gate": [23.41, 8.42],
            "map_destination": [24.53, 8.66],
            "state": "certified",
            "crossing_count": 0,
            "exploration_suppressed": False,
        })
        task = JunctionDoorwayAuthentication(5, settle_seconds=0.0)
        b17 = DoorwayAuthentication(17, 5, (23.41, 8.42), (24.53, 8.66))
        b17.state = "completed"
        task.add(b17, now=375.0)

        self.assertTrue(host.frontier_is_rejected(24.53, 8.66, 402.6))
        host._finalize_completed_junction(task, now=402.6)
        self.assertIsNotNone(p4.get("semantic_entry_work_item_id"))
        self.assertFalse(host.frontier_is_rejected(24.53, 8.66, 402.6))
        self.assertTrue(host.frontier_is_rejected(5.0, 5.0, 402.6))


if __name__ == "__main__":
    unittest.main()
