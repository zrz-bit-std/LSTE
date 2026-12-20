"""Streaming Place-Portal topological memory, semantic belief, and B3 early exit.

Replaces the 4-stage doorway round-trip authentication state machine, 10-class
EvidenceContract, and triple WorkItem/Probe/Attempt ledgers with one clean
directed graph G = (Places, Portals) + natural frontier clustering.
"""

from collections import Counter, deque
from dataclasses import dataclass, field
import math
import re
from typing import Dict, FrozenSet, Iterable, List, Optional, Sequence, Set, Tuple

import numpy as np

from .slim_config import SlimConfig
from .slim_geometry import (
    MapGrid,
    angle_delta,
    draw_segment_mask,
    flood_fill_component,
)
from .slim_gp_portals import DirectionProposal, PortalGeometry, measure_portal_cross_section

_TOKEN_RE = re.compile(r"[a-z0-9]+")

_ALIASES = {
    "mugs": "cup", "mug": "cup", "cups": "cup", "cup": "cup",
    "computer": "monitor", "display": "monitor", "screens": "monitor",
    "screen": "monitor", "monitors": "monitor", "monitor": "monitor",
    "tables": "desk", "table": "desk", "desks": "desk", "desk": "desk",
    "seats": "chair", "chairs": "chair", "chair": "chair",
    "keyboards": "keyboard", "keyboard": "keyboard",
    "folders": "folder", "folder": "folder",
    "cans": "can", "can": "can",
    "shelves": "bookshelf", "shelf": "bookshelf",
    "lamps": "lamp", "plants": "plant", "ladders": "ladder", "ladder": "ladder",
    "boxes": "box", "box": "box", "cones": "cone", "cone": "cone",
}

_STOPWORDS = frozenset((
    "a", "an", "and", "at", "by", "for", "from", "in", "near",
    "of", "on", "or", "the", "to", "with", "is", "are",
))


def semantic_tokens(text: Optional[str]) -> FrozenSet[str]:
    if not text:
        return frozenset()
    out = []
    for tok in _TOKEN_RE.findall(str(text).strip().lower().replace("-", " ")):
        if tok not in _STOPWORDS:
            out.append(_ALIASES.get(tok, tok))
    return frozenset(out)


@dataclass(frozen=True)
class TaskSemantics:
    task_id: str
    target_name: str
    target_terms: FrozenSet[str]
    room_terms: FrozenSet[str]
    negative_phrases: Tuple[FrozenSet[str], ...]
    ctx_left: FrozenSet[str]
    ctx_right: FrozenSet[str]

    @classmethod
    def from_fields(
        cls,
        task_id: str,
        target_name: str,
        target_attributes: Sequence[str] = (),
        obj_key_objects: Sequence[str] = (),
        env_related_structures: Sequence[str] = (),
        obj_negative_clues: Sequence[str] = (),
        ctx_left: str = "",
        ctx_right: str = "",
    ) -> "TaskSemantics":
        t_terms = set(semantic_tokens(target_name))
        # Keep primary object nouns in target_terms; keep attributes separate from room terms.
        r_terms: Set[str] = set()
        for item in list(obj_key_objects or ()) + list(env_related_structures or ()):
            r_terms.update(semantic_tokens(item))
        left_toks = semantic_tokens(ctx_left)
        right_toks = semantic_tokens(ctx_right)
        r_terms.update(left_toks)
        r_terms.update(right_toks)
        r_terms.difference_update(t_terms)

        neg_phrases: List[FrozenSet[str]] = []
        seen: Set[FrozenSet[str]] = set()
        for item in obj_negative_clues or ():
            toks = semantic_tokens(item)
            if toks and toks not in seen:
                seen.add(toks)
                neg_phrases.append(toks)

        return cls(
            task_id=str(task_id or ""),
            target_name=str(target_name or "").strip().lower(),
            target_terms=frozenset(t_terms),
            room_terms=frozenset(r_terms),
            negative_phrases=tuple(neg_phrases),
            ctx_left=left_toks,
            ctx_right=right_toks,
        )


def matches_target_label(label: str, sem: TaskSemantics) -> bool:
    if not label or not sem.target_terms:
        return False
    low = str(label).strip().lower()
    if sem.target_name and sem.target_name in low:
        return True
    toks = semantic_tokens(low)
    if not toks:
        return False
    overlap = len(toks & sem.target_terms)
    return (overlap / float(len(sem.target_terms))) >= 0.60


def _zero_anchored_logistic(x: float, mid: float, steep: float) -> float:
    if x <= 0.0:
        return 0.0
    s0 = 1.0 / (1.0 + math.exp(steep * mid))
    sx = 1.0 / (1.0 + math.exp(-steep * (x - mid)))
    return max(0.0, min(1.0, (sx - s0) / max(1e-9, 1.0 - s0)))


def compute_semantic_score(
    labels_counter: Counter,
    sem: Optional[TaskSemantics],
    cfg: SlimConfig,
) -> float:
    """Compute Eq. (5) task-conditioned semantic room relevance in [-0.95, 1.0]."""
    if sem is None or not labels_counter:
        return 0.0
    pos_hits: Set[str] = set()
    neg_phrase_hits: Counter = Counter()
    neg_instances = 0
    for label, count in labels_counter.items():
        if count <= 0:
            continue
        toks = semantic_tokens(label)
        pos_hits.update(toks & sem.room_terms)
        for phrase in sem.negative_phrases:
            if phrase.issubset(toks):
                neg_phrase_hits[phrase] += count
                neg_instances += count
    pos_ratio = (len(pos_hits) / float(len(sem.room_terms))) if sem.room_terms else 0.0
    unique_neg = len(neg_phrase_hits)
    extra_neg = max(0, neg_instances - unique_neg)
    eff_neg = float(unique_neg) + 0.35 * float(extra_neg)
    neg_pen = 0.0 if eff_neg <= 0.0 else cfg.neg_penalty_weight * (1.0 - math.exp(-0.30 * eff_neg))
    raw = _zero_anchored_logistic(pos_ratio, cfg.pos_logistic_mid, cfg.pos_logistic_steep) - neg_pen
    return max(-0.95, min(1.0, raw))


@dataclass
class FrontierCluster:
    cluster_id: str
    place_id: int
    centroid_xy: Tuple[float, float]
    viewpoint_xy: Tuple[float, float]
    viewpoint_yaw: float
    arc_width_m: float
    cell_count: int


@dataclass
class PortalEdge:
    portal_id: int
    src_place_id: int
    dst_place_id: Optional[int]
    geom: PortalGeometry
    peek_labels: Counter = field(default_factory=Counter)
    peek_score: float = 0.0
    crossed: bool = False
    deferred: bool = False
    blocked_until: float = 0.0

    def signed_depth(self, xy: Tuple[float, float]) -> float:
        return (
            (xy[0] - self.geom.center_xy[0]) * self.geom.normal_xy[0]
            + (xy[1] - self.geom.center_xy[1]) * self.geom.normal_xy[1]
        )

    def entry_goal_xy(self, margin: float = 0.90) -> Tuple[float, float]:
        return (
            self.geom.center_xy[0] + margin * self.geom.normal_xy[0],
            self.geom.center_xy[1] + margin * self.geom.normal_xy[1],
        )


@dataclass
class PlaceNode:
    place_id: int
    parent_id: Optional[int]
    entry_portal_id: Optional[int]
    anchor_xy: Tuple[float, float]
    labels: Counter = field(default_factory=Counter)
    semantic_score: float = 0.0
    exhausted: bool = False
    deferred: bool = False
    entered_at: float = 0.0


class TopoGraph:
    """Durable Place-Portal topological memory with streaming crossing & B3 early exit."""

    def __init__(self, cfg: SlimConfig) -> None:
        self.cfg = cfg
        self.semantics: Optional[TaskSemantics] = None
        self.places: Dict[int, PlaceNode] = {}
        self.portals: Dict[int, PortalEdge] = {}
        self.current_place_id: int = 0
        self.dfs_stack: List[int] = []
        self.visited_xy: List[Tuple[float, float]] = []
        self.current_frontiers: List[FrontierCluster] = []
        self._next_place_id: int = 1
        self._next_portal_id: int = 1
        self._current_scope_mask: Optional[np.ndarray] = None
        self._portal_last_side: Dict[int, float] = {}
        # Lightweight 2D semantic landmark memory: list of (x, y, polarity +1/-1, weight)
        self.semantic_landmarks: List[Tuple[float, float, float]] = []

    def set_semantics(self, sem: TaskSemantics) -> None:
        self.semantics = sem
        for p in self.places.values():
            p.semantic_score = compute_semantic_score(p.labels, sem, self.cfg)
        for e in self.portals.values():
            e.peek_score = compute_semantic_score(e.peek_labels, sem, self.cfg)

    def _record_visit(self, xy: Tuple[float, float]) -> None:
        if not self.visited_xy or math.hypot(
            xy[0] - self.visited_xy[-1][0], xy[1] - self.visited_xy[-1][1]
        ) >= 0.25:
            self.visited_xy.append(xy)
            if len(self.visited_xy) > 4000:
                self.visited_xy = self.visited_xy[-3000:]

    def update(
        self,
        grid: MapGrid,
        robot_xy: Tuple[float, float],
        robot_yaw: float,
        gp_proposals: Sequence[DirectionProposal],
        now: float,
    ) -> None:
        """Update Places, Portals, streaming crossings, frontiers, and B3 exit state."""
        self._record_visit(robot_xy)
        if not self.places:
            root = PlaceNode(
                place_id=self._next_place_id,
                parent_id=None,
                entry_portal_id=None,
                anchor_xy=robot_xy,
                entered_at=now,
            )
            self._next_place_id += 1
            self.places[root.place_id] = root
            self.current_place_id = root.place_id
            self.dfs_stack = [root.place_id]

        # 1. Check streaming portal crossing (both forward entry and reverse backtrack).
        self._check_streaming_crossings(robot_xy, now)

        # 2. Extract and register new portals from GP proposals on the current map.
        for prop in gp_proposals:
            geom = measure_portal_cross_section(
                grid,
                robot_xy,
                prop.heading_world,
                width_min=self.cfg.portal_width_min_m,
                width_max=self.cfg.portal_width_max_m,
            )
            if geom is not None:
                self._register_or_refresh_portal(geom)

        # 3. Partition current Place mask by cutting known-free space along all portals.
        scope_free = grid.free_mask.copy()
        for portal in self.portals.values():
            draw_segment_mask(scope_free, grid, portal.geom.left_xy, portal.geom.right_xy, thickness_cells=1)
        robot_rc = grid.world_to_cell(*robot_xy)
        self._current_scope_mask = flood_fill_component(scope_free, robot_rc)

        # 4. Extract valid unknown frontiers inside the current Place (D11 natural settlement).
        self.current_frontiers = self._extract_frontiers(grid, self._current_scope_mask, self.current_place_id)

        # 5. B3 Evidence-Driven Early Exit for non-root Places.
        self._evaluate_b3_early_exit(grid, robot_xy, now)

    def _check_streaming_crossings(self, robot_xy: Tuple[float, float], now: float) -> None:
        for portal in self.portals.values():
            dist_c = math.hypot(
                robot_xy[0] - portal.geom.center_xy[0],
                robot_xy[1] - portal.geom.center_xy[1],
            )
            depth = portal.signed_depth(robot_xy)
            prev_depth = self._portal_last_side.get(portal.portal_id, depth)
            self._portal_last_side[portal.portal_id] = depth

            if dist_c > max(1.35, portal.geom.width_m * 0.75):
                continue

            # Forward crossing: source side (< 0) -> destination side (>= +0.35m).
            if prev_depth < 0.15 and depth >= 0.25:
                if portal.dst_place_id is None:
                    # Loop-closure guard: snap to existing Place if destination anchor matches.
                    existing = self._find_nearby_place(robot_xy, exclude=portal.src_place_id, radius=1.25)
                    if existing is not None:
                        portal.dst_place_id = existing.place_id
                        portal.crossed = True
                    else:
                        new_place = PlaceNode(
                            place_id=self._next_place_id,
                            parent_id=portal.src_place_id,
                            entry_portal_id=portal.portal_id,
                            anchor_xy=robot_xy,
                            labels=Counter(portal.peek_labels),
                            semantic_score=portal.peek_score,
                            entered_at=now,
                        )
                        self._next_place_id += 1
                        self.places[new_place.place_id] = new_place
                        portal.dst_place_id = new_place.place_id
                        portal.crossed = True
                else:
                    portal.crossed = True
                dst_id = portal.dst_place_id
                if dst_id is not None and dst_id != self.current_place_id:
                    self.current_place_id = dst_id
                    if dst_id not in self.dfs_stack:
                        self.dfs_stack.append(dst_id)

            # Reverse crossing back into source Place.
            elif prev_depth > -0.15 and depth <= -0.35 and portal.dst_place_id == self.current_place_id:
                self.current_place_id = portal.src_place_id
                if len(self.dfs_stack) > 1 and self.dfs_stack[-1] == portal.dst_place_id:
                    self.dfs_stack.pop()

    def _find_nearby_place(
        self, xy: Tuple[float, float], exclude: int, radius: float
    ) -> Optional[PlaceNode]:
        for p in self.places.values():
            if p.place_id == exclude:
                continue
            if math.hypot(xy[0] - p.anchor_xy[0], xy[1] - p.anchor_xy[1]) <= radius:
                return p
        return None

    def _register_or_refresh_portal(self, geom: PortalGeometry) -> Optional[PortalEdge]:
        # Match against existing portals by center proximity & compatible orientation.
        for edge in self.portals.values():
            dist = math.hypot(
                geom.center_xy[0] - edge.geom.center_xy[0],
                geom.center_xy[1] - edge.geom.center_xy[1],
            )
            dot = geom.normal_xy[0] * edge.geom.normal_xy[0] + geom.normal_xy[1] * edge.geom.normal_xy[1]
            if dist <= self.cfg.portal_match_radius_m and abs(dot) >= 0.50:
                return edge
        # Skip portals whose destination side is already heavily visited (loop/corridor self-cut).
        entry_xy = (
            geom.center_xy[0] + 0.65 * geom.normal_xy[0],
            geom.center_xy[1] + 0.65 * geom.normal_xy[1],
        )
        if any(math.hypot(entry_xy[0] - vx, entry_xy[1] - vy) < 0.70 for vx, vy in self.visited_xy):
            return None

        edge = PortalEdge(
            portal_id=self._next_portal_id,
            src_place_id=self.current_place_id,
            dst_place_id=None,
            geom=geom,
        )
        self._next_portal_id += 1
        self.portals[edge.portal_id] = edge
        return edge

    def _extract_frontiers(
        self, grid: MapGrid, scope_mask: np.ndarray, place_id: int
    ) -> List[FrontierCluster]:
        """Extract 4-connected unknown frontier arcs inside scope_mask."""
        if scope_mask is None or not np.any(scope_mask):
            return []
        unk = grid.unknown_mask
        h, w = grid.height, grid.width
        adj_unk = np.zeros((h, w), dtype=bool)
        adj_unk[1:, :] |= unk[:-1, :]
        adj_unk[:-1, :] |= unk[1:, :]
        adj_unk[:, 1:] |= unk[:, :-1]
        adj_unk[:, :-1] |= unk[:, 1:]
        frontier_mask = scope_mask & adj_unk & (grid.clearance_m >= self.cfg.robot_radius)
        pts = np.argwhere(frontier_mask)
        if pts.size == 0:
            return []

        visited = np.zeros((h, w), dtype=bool)
        clusters: List[FrontierCluster] = []
        min_cells = max(3, int(round(self.cfg.frontier_min_gap_m / grid.resolution)))
        clr = grid.clearance_m

        for r0, c0 in pts:
            r0, c0 = int(r0), int(c0)
            if visited[r0, c0]:
                continue
            comp: List[Tuple[int, int]] = []
            q = deque([(r0, c0)])
            visited[r0, c0] = True
            while q:
                r, c = q.popleft()
                comp.append((r, c))
                for dr in (-1, 0, 1):
                    for dc in (-1, 0, 1):
                        if dr == 0 and dc == 0:
                            continue
                        nr, nc = r + dr, c + dc
                        if 0 <= nr < h and 0 <= nc < w and frontier_mask[nr, nc] and not visited[nr, nc]:
                            visited[nr, nc] = True
                            q.append((nr, nc))
            if len(comp) < min_cells:
                continue

            xs = [grid.origin_x + (c + 0.5) * grid.resolution for _, c in comp]
            ys = [grid.origin_y + (r + 0.5) * grid.resolution for r, _ in comp]
            arc_w = math.hypot(max(xs) - min(xs), max(ys) - min(ys)) + grid.resolution
            if arc_w < self.cfg.frontier_min_gap_m:
                continue

            cx = sum(xs) / float(len(xs))
            cy = sum(ys) / float(len(ys))

            # Pick safest reachable viewpoint near centroid inside scope_mask.
            vp = self._select_safe_viewpoint(grid, scope_mask, clr, (cx, cy))
            if vp is None:
                continue
            # D11 settlement: skip frontier viewpoints already thoroughly visited.
            if any(math.hypot(vp[0] - vx, vp[1] - vy) < 0.65 for vx, vy in self.visited_xy[-80:]):
                # Keep if actual unknown centroid itself is still > 1.35 m away from visited track.
                if any(math.hypot(cx - vx, cy - vy) < 1.15 for vx, vy in self.visited_xy):
                    continue

            vyaw = math.atan2(cy - vp[1], cx - vp[0])
            cid = f"p{place_id}_f_{int(round(cx * 2))}_{int(round(cy * 2))}"
            clusters.append(
                FrontierCluster(
                    cluster_id=cid,
                    place_id=place_id,
                    centroid_xy=(cx, cy),
                    viewpoint_xy=vp,
                    viewpoint_yaw=vyaw,
                    arc_width_m=arc_w,
                    cell_count=len(comp),
                )
            )
        return clusters

    def _select_safe_viewpoint(
        self,
        grid: MapGrid,
        scope_mask: np.ndarray,
        clr: np.ndarray,
        centroid_xy: Tuple[float, float],
    ) -> Optional[Tuple[float, float]]:
        cr, cc = grid.world_to_cell(*centroid_xy)
        rad = max(3, int(round(1.2 / grid.resolution)))
        best: Optional[Tuple[float, Tuple[float, float]]] = None
        min_clr = self.cfg.planning_clearance
        h, w = grid.height, grid.width
        for r in range(max(0, cr - rad), min(h, cr + rad + 1), 2):
            for c in range(max(0, cc - rad), min(w, cc + rad + 1), 2):
                if not scope_mask[r, c]:
                    continue
                cval = float(clr[r, c])
                if cval < max(0.48, min_clr * 0.88):
                    continue
                xy = grid.cell_to_world(r, c)
                dist = math.hypot(xy[0] - centroid_xy[0], xy[1] - centroid_xy[1])
                if dist > 1.30:
                    continue
                # Prefer clearance >= planning_clearance and closeness to frontier.
                score = min(cval, min_clr + 0.25) * 2.0 - dist
                if best is None or score > best[0]:
                    best = (score, xy)
        return None if best is None else best[1]

    def _evaluate_b3_early_exit(self, grid: MapGrid, robot_xy: Tuple[float, float], now: float) -> None:
        place = self.places.get(self.current_place_id)
        if place is None or place.place_id == 1 or len(self.dfs_stack) <= 1:
            return
        # Never early-exit a room that still exposes unexplored child portals (e.g. env06 B2->B3).
        child_open = [
            e for e in self.portals.values()
            if e.src_place_id == place.place_id and not e.crossed and not e.deferred
        ]
        if child_open:
            place.exhausted = False
            return
        if not self.current_frontiers:
            place.exhausted = True
            return
        # Negative-semantic dead-end room without child doorways: defer immediately after short peek.
        if place.semantic_score < -0.15 and (now - place.entered_at) >= 1.5:
            place.deferred = True

    def ingest_env_detections(
        self,
        env_labels: Sequence[str],
        robot_xy: Tuple[float, float],
        cam_yaw_world: float,
    ) -> None:
        """Attribute environment detections with doorway viewing-cone anti-bleed guard."""
        if not env_labels:
            return
        core_rad = math.radians(self.cfg.room_view_core_deg)
        # 1. Attribute peek semantics to any uncrossed portal we are actively looking INTO.
        attributed_to_portal = False
        for portal in self.portals.values():
            if portal.crossed:
                continue
            dist = math.hypot(
                robot_xy[0] - portal.geom.center_xy[0],
                robot_xy[1] - portal.geom.center_xy[1],
            )
            depth = portal.signed_depth(robot_xy)
            if dist <= 2.60 and depth >= -1.80:
                portal_yaw = math.atan2(portal.geom.normal_xy[1], portal.geom.normal_xy[0])
                if abs(angle_delta(cam_yaw_world, portal_yaw)) <= core_rad:
                    for lb in env_labels:
                        portal.peek_labels[str(lb).strip().lower()] += 1
                    portal.peek_score = compute_semantic_score(portal.peek_labels, self.semantics, self.cfg)
                    attributed_to_portal = True

        # 2. Attribute to current Place unless looking outward through our entry portal (return anti-bleed).
        place = self.places.get(self.current_place_id)
        if place is None or attributed_to_portal:
            return
        if place.entry_portal_id is not None and place.entry_portal_id in self.portals:
            entry = self.portals[place.entry_portal_id]
            outward_yaw = math.atan2(-entry.geom.normal_xy[1], -entry.geom.normal_xy[0])
            depth = entry.signed_depth(robot_xy)
            if depth < 0.85 and abs(angle_delta(cam_yaw_world, outward_yaw)) <= math.radians(65.0):
                # Camera is facing back out into the corridor; do not pollute room semantics.
                return
        for lb in env_labels:
            place.labels[str(lb).strip().lower()] += 1
        place.semantic_score = compute_semantic_score(place.labels, self.semantics, self.cfg)

    def uncrossed_portals(self, now: float, include_deferred: bool = False) -> List[PortalEdge]:
        return [
            e for e in self.portals.values()
            if not e.crossed and e.blocked_until <= now and (include_deferred or not e.deferred)
        ]

    def mark_portal_arrived(self, portal_id: Optional[int], robot_xy: Tuple[float, float], now: float) -> None:
        if portal_id is None or portal_id not in self.portals:
            return
        portal = self.portals[portal_id]
        if portal.crossed:
            return
        portal.crossed = True
        if portal.dst_place_id is None:
            existing = self._find_nearby_place(robot_xy, exclude=portal.src_place_id, radius=1.25)
            if existing is not None:
                portal.dst_place_id = existing.place_id
            else:
                new_place = PlaceNode(
                    place_id=self._next_place_id,
                    parent_id=portal.src_place_id,
                    entry_portal_id=portal.portal_id,
                    anchor_xy=robot_xy,
                    labels=Counter(portal.peek_labels),
                    semantic_score=portal.peek_score,
                    entered_at=now,
                )
                self._next_place_id += 1
                self.places[new_place.place_id] = new_place
                portal.dst_place_id = new_place.place_id
        if portal.dst_place_id is not None and portal.dst_place_id != self.current_place_id:
            self.current_place_id = portal.dst_place_id
            if portal.dst_place_id not in self.dfs_stack:
                self.dfs_stack.append(portal.dst_place_id)

    def unfreeze_nearest_deferred(self, robot_xy: Tuple[float, float], now: float) -> Optional[PortalEdge]:
        """D07 recovery in 8 lines: unfreeze nearest deferred portal when all preferred options are spent."""
        cands = [e for e in self.portals.values() if not e.crossed and e.deferred and e.blocked_until <= now]
        if not cands:
            return None
        cands.sort(key=lambda e: math.hypot(robot_xy[0] - e.geom.center_xy[0], robot_xy[1] - e.geom.center_xy[1]))
        chosen = cands[0]
        chosen.deferred = False
        return chosen

    def record_semantic_landmark(self, label: str, xy_map: Tuple[float, float]) -> None:
        if self.semantics is None:
            return
        toks = semantic_tokens(label)
        if not toks:
            return
        pol = 0.0
        if toks & self.semantics.room_terms:
            pol = 1.0
        elif any(phrase.issubset(toks) for phrase in self.semantics.negative_phrases):
            pol = -1.0
        if pol == 0.0:
            return
        # Spatial deduplication within 0.8m of same polarity.
        for lx, ly, lp in self.semantic_landmarks:
            if lp == pol and math.hypot(xy_map[0] - lx, xy_map[1] - ly) < 0.80:
                return
        self.semantic_landmarks.append((float(xy_map[0]), float(xy_map[1]), pol))
        if len(self.semantic_landmarks) > 250:
            self.semantic_landmarks = self.semantic_landmarks[-200:]

    def semantic_field_score(self, xy_map: Tuple[float, float], radius_m: float = 5.5) -> float:
        if not self.semantic_landmarks:
            return 0.0
        pos_s = 0.0
        neg_s = 0.0
        for lx, ly, pol in self.semantic_landmarks:
            d = math.hypot(xy_map[0] - lx, xy_map[1] - ly)
            if d > radius_m:
                continue
            w = math.exp(-0.45 * d)
            if pol > 0:
                pos_s += w
            else:
                neg_s += w
        return max(-0.85, min(1.5, 0.85 * math.tanh(pos_s) - 0.75 * math.tanh(neg_s)))
