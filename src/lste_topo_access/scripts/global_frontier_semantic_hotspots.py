#!/usr/bin/env python3
"""ROS-free semantic hotspot memory for SUS-locked Places.

Projects positive env/ctx detections (from /lste/detections + LaserScan +
CameraInfo) into 2D odom clusters per Place so SUS-confirmed rooms bias
work items toward dense env/ctx regions rather than bare corners.
"""

import math
import statistics

from global_frontier_semantic_belief import (
    matched_negative_phrases,
    semantic_tokens,
)


def bbox_horizontal_angle_rad(
    cx,
    w=0.0,
    camera_info=None,
    default_hfov_deg=62.0,
):
    """Return horizontal angle (rad, +CCW/left in robot frame) for bbox center."""
    del w
    try:
        cx_val = float(cx)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(cx_val):
        return None
    width = None
    fx = None
    if camera_info is not None:
        try:
            raw_w = float(getattr(camera_info, "width", 0.0) or 0.0)
            if math.isfinite(raw_w) and raw_w > 1.0:
                width = raw_w
            k = getattr(camera_info, "K", None)
            if k is not None and len(k) > 0:
                raw_fx = float(k[0])
                if math.isfinite(raw_fx) and raw_fx > 1.0:
                    fx = raw_fx
        except (TypeError, ValueError, IndexError):
            pass
    if cx_val > 1.0:
        denom = width if width is not None else 640.0
        cx_norm = cx_val / denom
    else:
        cx_norm = cx_val
    cx_norm = max(0.0, min(1.0, cx_norm))
    if width is not None and fx is not None:
        hfov_rad = 2.0 * math.atan2(width * 0.5, fx)
    else:
        hfov_rad = math.radians(float(default_hfov_deg))
    return (0.5 - cx_norm) * hfov_rad


def scan_range_at_angle(
    scan,
    rel_angle,
    half_window_rad=math.radians(4.0),
    min_range=0.6,
    max_range=7.5,
):
    """Return median valid LaserScan range around ``rel_angle``, clamped."""
    if scan is None or rel_angle is None or not math.isfinite(rel_angle):
        return None
    ranges = getattr(scan, "ranges", None)
    if not ranges:
        return None
    try:
        angle_min = float(getattr(scan, "angle_min"))
        angle_inc = float(getattr(scan, "angle_increment"))
        range_min = float(getattr(scan, "range_min", 0.05) or 0.05)
        range_max = float(getattr(scan, "range_max", 30.0) or 30.0)
    except (TypeError, ValueError):
        return None
    if not (math.isfinite(angle_min) and math.isfinite(angle_inc) and abs(angle_inc) > 1e-9):
        return None
    samples = []
    n = len(ranges)
    lo_angle = float(rel_angle) - float(half_window_rad)
    hi_angle = float(rel_angle) + float(half_window_rad)
    if angle_inc > 0.0:
        i0 = max(0, int(math.floor((lo_angle - angle_min) / angle_inc)))
        i1 = min(n - 1, int(math.ceil((hi_angle - angle_min) / angle_inc)))
    else:
        i0, i1 = 0, n - 1
    for idx in range(i0, i1 + 1):
        ang = angle_min + idx * angle_inc
        if abs(ang - float(rel_angle)) > float(half_window_rad):
            continue
        try:
            r = float(ranges[idx])
        except (TypeError, ValueError):
            continue
        if math.isfinite(r) and range_min < r < range_max:
            samples.append(r)
    if not samples:
        return None
    med = float(statistics.median(samples))
    return max(float(min_range), min(float(max_range), med))


class SemanticHotspotMemory:
    """Maintain per-Place 2D odom clusters of positive env/ctx detections."""

    def __init__(self, cluster_radius=0.85, max_clusters_per_place=12):
        self.cluster_radius = max(0.25, float(cluster_radius))
        self.max_clusters_per_place = max(1, int(max_clusters_per_place))
        self._clusters_by_place = {}
        self._next_cluster_id = 1

    def clear_place(self, place_id):
        try:
            pid = int(place_id)
        except (TypeError, ValueError):
            return
        self._clusters_by_place.pop(pid, None)

    def clear_all(self):
        self._clusters_by_place.clear()
        self._next_cluster_id = 1

    def clusters(self, place_id):
        try:
            pid = int(place_id)
        except (TypeError, ValueError):
            return ()
        return tuple(dict(c) for c in self._clusters_by_place.get(pid, ()))

    def observe_detections(
        self,
        place_id,
        env_dets,
        intent,
        pose_xy,
        pose_yaw,
        scan,
        camera_info=None,
        now=0.0,
    ):
        """Project positive env/ctx bboxes into odom clusters for ``place_id``."""
        if (
            intent is None
            or not getattr(intent, "active", False)
            or place_id is None
            or pose_xy is None
            or scan is None
            or not env_dets
        ):
            return 0
        try:
            pid = int(place_id)
            px, py = float(pose_xy[0]), float(pose_xy[1])
            yaw = float(pose_yaw)
            ts = float(now)
        except (IndexError, TypeError, ValueError):
            return 0
        if not (math.isfinite(px) and math.isfinite(py) and math.isfinite(yaw)):
            return 0

        ctx_terms = set(getattr(intent, "context_terms", ()) or ())
        room_terms = set(getattr(intent, "room_terms", ()) or ())
        neg_terms = set(getattr(intent, "negative_terms", ()) or ())
        added = 0
        place_clusters = self._clusters_by_place.setdefault(pid, [])

        for det in env_dets:
            label = str(getattr(det, "label", "") or "").strip().lower()
            if not label:
                continue
            if matched_negative_phrases(label, intent):
                continue
            tokens = set(semantic_tokens(label))
            if not tokens or (tokens & neg_terms):
                continue
            try:
                score = float(getattr(det, "score", 0.0) or 0.0)
            except (TypeError, ValueError):
                score = 0.0
            if not math.isfinite(score) or score <= 0.0:
                continue
            if tokens & ctx_terms:
                det_weight = 1.5 * score
            elif tokens & room_terms:
                det_weight = 1.0 * score
            else:
                continue

            rel_angle = bbox_horizontal_angle_rad(
                getattr(det, "cx", None),
                getattr(det, "w", 0.0),
                camera_info=camera_info,
            )
            dist = scan_range_at_angle(scan, rel_angle)
            if dist is None:
                continue
            world_angle = yaw + rel_angle
            hx = px + dist * math.cos(world_angle)
            hy = py + dist * math.sin(world_angle)
            if not (math.isfinite(hx) and math.isfinite(hy)):
                continue

            best = None
            best_d = self.cluster_radius
            for c in place_clusters:
                d = math.hypot(hx - c["x"], hy - c["y"])
                if d <= best_d:
                    best_d = d
                    best = c

            if best is not None:
                old_w = float(best["weight"])
                total_w = old_w + det_weight
                if total_w > 1e-9:
                    best["x"] = (best["x"] * old_w + hx * det_weight) / total_w
                    best["y"] = (best["y"] * old_w + hy * det_weight) / total_w
                best["weight"] = min(12.0, old_w + det_weight)
                best["hits"] = int(best["hits"]) + 1
                best["last_seen"] = ts
                best["origin_x"] = px
                best["origin_y"] = py
                if label not in best["labels"]:
                    best["labels"].append(label)
            else:
                if len(place_clusters) >= self.max_clusters_per_place:
                    # Drop the lowest-weight cluster to bound memory.
                    lowest = min(place_clusters, key=lambda c: (c["inspected"], c["weight"]))
                    place_clusters.remove(lowest)
                place_clusters.append({
                    "id": self._next_cluster_id,
                    "x": hx,
                    "y": hy,
                    "weight": min(12.0, det_weight),
                    "hits": 1,
                    "labels": [label],
                    "last_seen": ts,
                    "inspected": False,
                    "exhausted": False,
                    "origin_x": px,
                    "origin_y": py,
                    "attempt_count": 0,
                })
                self._next_cluster_id += 1
            added += 1
        return added

    def mark_observed_from_pose(
        self,
        place_id,
        pose_xy,
        pose_yaw,
        now=0.0,
        inspect_radius=2.2,
        close_radius=1.45,
        fov_half_rad=math.radians(65.0),
    ):
        """Mark clusters as inspected when robot views them closely."""
        del now
        if place_id is None or pose_xy is None:
            return 0
        try:
            pid = int(place_id)
            px, py = float(pose_xy[0]), float(pose_xy[1])
            yaw = float(pose_yaw)
        except (IndexError, TypeError, ValueError):
            return 0
        marked = 0
        for c in self._clusters_by_place.get(pid, ()):
            if c.get("inspected"):
                continue
            dx = float(c["x"]) - px
            dy = float(c["y"]) - py
            dist = math.hypot(dx, dy)
            if dist <= float(close_radius):
                c["inspected"] = True
                marked += 1
                continue
            if dist <= float(inspect_radius) and dist > 1e-6:
                bearing = math.atan2(dy, dx)
                err = math.atan2(math.sin(bearing - yaw), math.cos(bearing - yaw))
                if abs(err) <= float(fov_half_rad):
                    c["inspected"] = True
                    marked += 1
        return marked

    def hotspot_bonus(self, place_id, physical_xy, max_dist=4.0, max_bonus=2.5):
        """Return smooth positive score bonus near env/ctx hotspots."""
        if place_id is None or physical_xy is None:
            return 0.0
        try:
            pid = int(place_id)
            x, y = float(physical_xy[0]), float(physical_xy[1])
        except (IndexError, TypeError, ValueError):
            return 0.0
        if not (math.isfinite(x) and math.isfinite(y)):
            return 0.0
        clusters = self._clusters_by_place.get(pid)
        if not clusters:
            return 0.0
        total = 0.0
        md = max(0.5, float(max_dist))
        for c in clusters:
            d = math.hypot(x - float(c["x"]), y - float(c["y"]))
            if d >= md:
                continue
            decay = max(0.0, 1.0 - d / md)
            state_scale = 0.35 if c.get("inspected") else 1.0
            total += state_scale * min(3.0, float(c["weight"])) * decay * 0.45
        return min(float(max_bonus), total)

    def uninspected_clusters(self, place_id, min_hits=2, max_clusters=3):
        """Return top uninspected, non-exhausted clusters sorted by weight."""
        try:
            pid = int(place_id)
        except (TypeError, ValueError):
            return ()
        cands = [
            dict(c) for c in self._clusters_by_place.get(pid, ())
            if not c.get("inspected")
            and not c.get("exhausted")
            and int(c.get("hits", 0)) >= int(min_hits)
        ]
        cands.sort(key=lambda c: (-float(c["weight"]), -int(c["hits"])))
        return tuple(cands[: int(max_clusters)])

    def mark_cluster_exhausted(self, place_id, cluster_id):
        try:
            pid, cid = int(place_id), int(cluster_id)
        except (TypeError, ValueError):
            return False
        for c in self._clusters_by_place.get(pid, ()):
            if int(c.get("id", -1)) == cid:
                c["exhausted"] = True
                return True
        return False

    def cluster_by_id(self, place_id, cluster_id):
        try:
            pid, cid = int(place_id), int(cluster_id)
        except (TypeError, ValueError):
            return None
        for c in self._clusters_by_place.get(pid, ()):
            if int(c.get("id", -1)) == cid:
                return dict(c)
        return None
