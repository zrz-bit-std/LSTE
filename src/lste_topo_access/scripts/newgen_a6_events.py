"""A6 sidecar semantic target lifecycle events (DETECTED/LOCKED/VERIFIED/REACHED).

Preserves the existing PASS/SUSPICIOUS/LOCKED perception state machine and the
original ``task_done`` criterion.  In default sidecar mode
(``LSTE_NEWGEN_A6=1``, ``LSTE_NEWGEN_A6_FIND_ONLY=0``), this module only emits
structured arbitration evidence and never alters motion or stopping.
"""

import math
import os
import struct

from goal_manager_target_utils import labels_compatible
import newgen_parallax


def a6_enabled(manager=None):
    if manager is not None and hasattr(manager, "newgen_a6"):
        return bool(getattr(manager, "newgen_a6"))
    return os.getenv("LSTE_NEWGEN_A6", "1") == "1"


def a6_find_only_enabled(manager=None):
    if not a6_enabled(manager):
        return False
    if manager is not None and hasattr(manager, "newgen_a6_find_only"):
        return bool(getattr(manager, "newgen_a6_find_only"))
    return os.getenv("LSTE_NEWGEN_A6_FIND_ONLY", "0") == "1"


def _pose_list(manager):
    pose = getattr(manager, "latest_pose", None)
    if pose is None:
        return None
    try:
        vals = (float(pose.x), float(pose.y), float(getattr(pose, "theta", 0.0)))
    except (AttributeError, TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in vals):
        return None
    return [round(vals[0], 4), round(vals[1], 4), round(vals[2], 4)]


def _stamp_key(msg, image_stamp_seconds):
    header = getattr(msg, "header", None)
    stamp = getattr(header, "stamp", None)
    try:
        secs = int(getattr(stamp, "secs", 0) or 0)
        nsecs = int(getattr(stamp, "nsecs", 0) or 0)
        seq = int(getattr(header, "seq", 0) or 0)
        if secs > 0 or nsecs > 0:
            return (secs, nsecs, seq)
    except (TypeError, ValueError):
        pass
    if image_stamp_seconds is not None and float(image_stamp_seconds) > 0.0:
        return (round(float(image_stamp_seconds), 6), 0, 0)
    return None


def _decode_depth_pixel(data, encoding, row, col, width, step):
    enc = str(encoding or "").strip().lower()
    if enc in ("16uc1", "mono16"):
        offset = row * step + col * 2
        if offset < 0 or offset + 2 > len(data):
            return None
        raw = struct.unpack_from("<H", data, offset)[0]
        if raw == 0:
            return None
        return float(raw) * 0.001
    if enc == "32fc1":
        offset = row * step + col * 4
        if offset < 0 or offset + 4 > len(data):
            return None
        val = struct.unpack_from("<f", data, offset)[0]
        if not math.isfinite(val) or val <= 0.0:
            return None
        return float(val)
    return None


def validate_depth_support(
    depth_msg,
    depth_stamp_seconds,
    image_stamp_seconds,
    det,
    camera_info=None,
    pose=None,
    max_stamp_delta=0.25,
    min_depth_m=0.25,
    max_depth_m=8.0,
    min_valid_samples=3,
    max_iqr_m=0.35,
):
    """Validate aligned raw depth support inside a normalized detection box.

    Checks topic/message availability, source timestamp alignment, pixel
    encoding (16UC1 mm or 32FC1 m), inner-box depth consistency (median and
    interquartile spread), and optional world-frame projection when camera
    intrinsics and pose are supplied.
    """
    if depth_msg is None:
        return {"available": False, "valid": False, "reason": "no_depth_frame"}
    try:
        img_t = float(image_stamp_seconds)
        dep_t = float(depth_stamp_seconds)
    except (TypeError, ValueError):
        return {"available": False, "valid": False, "reason": "invalid_timestamp"}
    if not (math.isfinite(img_t) and img_t > 0.0 and math.isfinite(dep_t) and dep_t > 0.0):
        return {"available": False, "valid": False, "reason": "missing_timestamp"}
    delta = abs(dep_t - img_t)
    if delta > float(max_stamp_delta):
        return {
            "available": True,
            "valid": False,
            "reason": "depth_timestamp_mismatch",
            "stamp_delta_s": round(delta, 4),
        }
    encoding = str(getattr(depth_msg, "encoding", "") or "").strip()
    enc_low = encoding.lower()
    if enc_low not in ("16uc1", "mono16", "32fc1"):
        return {
            "available": True,
            "valid": False,
            "reason": "unsupported_depth_encoding",
            "encoding": encoding,
            "stamp_delta_s": round(delta, 4),
        }
    try:
        width = int(getattr(depth_msg, "width", 0) or 0)
        height = int(getattr(depth_msg, "height", 0) or 0)
        step = int(getattr(depth_msg, "step", 0) or 0)
        data = bytes(getattr(depth_msg, "data", b"") or b"")
    except (TypeError, ValueError):
        return {"available": True, "valid": False, "reason": "malformed_depth_image"}
    bytes_per_px = 2 if enc_low in ("16uc1", "mono16") else 4
    if step <= 0:
        step = width * bytes_per_px
    if width <= 0 or height <= 0 or len(data) < height * step:
        return {
            "available": True,
            "valid": False,
            "reason": "truncated_depth_image",
            "stamp_delta_s": round(delta, 4),
        }
    try:
        cx = float(det.cx)
        cy = float(det.cy)
        bw = float(det.w)
        bh = float(det.h)
    except (AttributeError, TypeError, ValueError):
        return {"available": True, "valid": False, "reason": "invalid_detection_box"}
    if not all(math.isfinite(v) for v in (cx, cy, bw, bh)) or bw <= 0.0 or bh <= 0.0:
        return {"available": True, "valid": False, "reason": "invalid_detection_box"}
    # Sample a 3x3 grid over the inner 50% of the detection box to avoid edge
    # bleed onto background walls or tables.
    x0 = max(0.0, min(1.0, cx - 0.25 * bw))
    x1 = max(0.0, min(1.0, cx + 0.25 * bw))
    y0 = max(0.0, min(1.0, cy - 0.25 * bh))
    y1 = max(0.0, min(1.0, cy + 0.25 * bh))
    samples = []
    for iy in (0.0, 0.5, 1.0):
        v = y0 + (y1 - y0) * iy
        row = max(0, min(height - 1, int(round(v * (height - 1)))))
        for ix in (0.0, 0.5, 1.0):
            u = x0 + (x1 - x0) * ix
            col = max(0, min(width - 1, int(round(u * (width - 1)))))
            z = _decode_depth_pixel(data, enc_low, row, col, width, step)
            if z is not None and float(min_depth_m) <= z <= float(max_depth_m):
                samples.append(z)
    if len(samples) < int(min_valid_samples):
        return {
            "available": True,
            "valid": False,
            "reason": "insufficient_valid_depth_samples",
            "valid_samples": len(samples),
            "stamp_delta_s": round(delta, 4),
        }
    samples.sort()
    n = len(samples)
    median_m = samples[n // 2] if n % 2 == 1 else 0.5 * (samples[n // 2 - 1] + samples[n // 2])
    q1 = samples[n // 4]
    q3 = samples[(3 * n) // 4]
    iqr_m = float(q3 - q1)
    if iqr_m > float(max_iqr_m):
        return {
            "available": True,
            "valid": False,
            "reason": "depth_spread_excessive",
            "valid_samples": n,
            "median_m": round(median_m, 4),
            "iqr_m": round(iqr_m, 4),
            "stamp_delta_s": round(delta, 4),
        }
    point_xy = None
    if pose is not None:
        try:
            rx = float(pose.x)
            ry = float(pose.y)
            rtheta = float(getattr(pose, "theta", 0.0))
            bearing_offset = 0.0
            if camera_info is not None and getattr(camera_info, "K", None):
                k = list(camera_info.K)
                fx = float(k[0])
                px_cx = float(k[2])
                cam_w = float(getattr(camera_info, "width", 0) or width)
                if fx > 1e-6 and cam_w > 0.0:
                    u_px = cx * cam_w
                    bearing_offset = -math.atan2(u_px - px_cx, fx)
            heading = rtheta + bearing_offset
            wx = rx + median_m * math.cos(heading)
            wy = ry + median_m * math.sin(heading)
            if math.isfinite(wx) and math.isfinite(wy):
                point_xy = (round(wx, 4), round(wy, 4))
        except (AttributeError, IndexError, TypeError, ValueError):
            point_xy = None
    return {
        "available": True,
        "valid": True,
        "reason": "validated_depth_support",
        "encoding": encoding,
        "valid_samples": n,
        "median_m": round(median_m, 4),
        "iqr_m": round(iqr_m, 4),
        "stamp_delta_s": round(delta, 4),
        "point_xy": point_xy,
    }


class TargetSemanticEventTracker:
    """Track per-track A6 semantic events without touching control or task_done."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.active_track_id = ""
        self.had_prior_track = False
        self.label = ""
        self.task_id = ""
        self.detected_emitted = False
        self.locked_emitted = False
        self.verified_emitted = False
        self.reached_emitted = False
        self.verified_record = None
        self.reached_record = None
        self.distinct_stamps = set()
        self.track_rays = []
        self.depth_points = []
        self.last_missing_reasons = []

    def _begin_track(self, track_id, label, task_id):
        if self.active_track_id and self.active_track_id != track_id:
            self.had_prior_track = True
        self.active_track_id = str(track_id or "")
        self.label = str(label or "")
        self.task_id = str(task_id or "")
        self.detected_emitted = False
        self.locked_emitted = False
        self.verified_emitted = False
        self.reached_emitted = False
        self.verified_record = None
        self.reached_record = None
        self.distinct_stamps = set()
        self.track_rays = []
        self.depth_points = []
        self.last_missing_reasons = []

    def on_track_cleared(self, preserve_obligation=False):
        if self.active_track_id:
            self.had_prior_track = True
        # Track switches and cleared tracks must never merge rays or depth
        # samples across distinct tracks.
        self._begin_track("", "", "")

    def _emit(self, manager, event_name, **fields):
        pub = getattr(manager, "publish_goal_arbitration", None)
        if callable(pub):
            pub(event_name, **fields)

    def _label_matches_task(self, manager, label):
        task = getattr(manager, "latest_task", None)
        target_name = str(getattr(task, "target_name", "") or "").strip()
        if not target_name:
            return True
        return bool(labels_compatible(target_name, str(label or "")))

    def _depth_stamp_seconds(self, manager):
        stamp = getattr(manager, "depth_stamp", None)
        if stamp is None:
            depth_msg = getattr(manager, "depth_image", None)
            stamp = getattr(getattr(depth_msg, "header", None), "stamp", None)
        if stamp is None:
            return None
        try:
            return float(stamp.to_sec())
        except AttributeError:
            try:
                return float(stamp)
            except (TypeError, ValueError):
                return None

    def _evaluate_depth_chain(self, manager, det, image_stamp_seconds):
        depth_msg = getattr(manager, "depth_image", None)
        if depth_msg is None:
            return {"available": False, "valid": False, "reason": "no_depth_frame"}
        depth_stamp = self._depth_stamp_seconds(manager)
        res = validate_depth_support(
            depth_msg,
            depth_stamp,
            image_stamp_seconds,
            det,
            camera_info=getattr(manager, "camera_info", None),
            pose=getattr(manager, "latest_pose", None),
        )
        if not res.get("valid"):
            return res
        point_xy = res.get("point_xy")
        if point_xy is None:
            return dict(res, valid=False, reason="depth_projection_unavailable")
        self.depth_points.append((float(image_stamp_seconds), point_xy, float(res["median_m"])))
        del self.depth_points[:-8]
        if len(self.depth_points) < 2:
            return dict(res, valid=False, reason="depth_needs_multi_frame_consistency", frames=len(self.depth_points))
        pts = [p[1] for p in self.depth_points[-4:]]
        spread = max(
            math.hypot(a[0] - b[0], a[1] - b[1])
            for i, a in enumerate(pts) for b in pts[i + 1:]
        )
        if spread > 0.45:
            return dict(res, valid=False, reason="depth_point_inconsistent", spread_m=round(spread, 4))
        return dict(res, valid=True, frames=len(self.depth_points), spread_m=round(spread, 4))

    def on_detection(
        self,
        manager,
        msg,
        det,
        now,
        image_stamp_seconds,
        ray=None,
        origin_from_tf=False,
    ):
        """Process one fresh target candidate detection for DETECTED & VERIFIED."""
        if not a6_enabled(manager) or det is None:
            return None
        track_id = str(getattr(manager, "target_track_id", "") or "")
        if not track_id:
            return None
        label = str(getattr(det, "label", "") or getattr(manager, "target_track_label", "") or "").strip().lower()
        task_id = str(getattr(manager, "current_task_id", "") or getattr(msg, "task_id", "") or "").strip()
        if not self._label_matches_task(manager, label):
            self.last_missing_reasons = ["label_mismatch"]
            return None
        if track_id != self.active_track_id:
            self._begin_track(track_id, label, task_id)
        try:
            score = float(det.score)
            box = [round(float(det.w), 4), round(float(det.h), 4)]
            center = [round(float(det.cx), 4), round(float(det.cy), 4)]
        except (AttributeError, TypeError, ValueError):
            return None
        min_score = float(getattr(manager, "target_follow_min_score", 0.20) or 0.20)
        if score < min_score:
            self.last_missing_reasons = ["score_below_threshold"]
            return None
        stamp_key = _stamp_key(msg, image_stamp_seconds)
        is_new_frame = False
        if stamp_key is not None and stamp_key not in self.distinct_stamps:
            self.distinct_stamps.add(stamp_key)
            is_new_frame = True

        pose = _pose_list(manager)
        if not self.detected_emitted:
            self.detected_emitted = True
            self._emit(
                manager,
                "target_semantic_detected",
                semantic_event="DETECTED",
                target_track_id=track_id,
                label=label,
                score=round(score, 4),
                box=box,
                center=center,
                image_stamp=round(float(image_stamp_seconds or 0.0), 6),
                pose=pose,
                recheck=bool(self.had_prior_track),
                task_id=task_id,
            )

        if ray is not None and origin_from_tf and is_new_frame:
            if all(math.dist(other[0], ray[0]) >= 0.04 for other in self.track_rays):
                self.track_rays.append(ray)
                del self.track_rays[:-12]

        if self.verified_emitted:
            return self.verified_record

        # Freshness and independent-frame gates for VERIFIED (found_verified).
        max_age = max(1.0, float(getattr(manager, "target_done_max_detection_age", 1.0) or 1.0))
        img_t = float(image_stamp_seconds or 0.0)
        age = float(now) - img_t if img_t > 0.0 else float("inf")
        missing = []
        if img_t <= 0.0 or age < -0.25 or age > max_age:
            missing.append("stale_or_missing_image_stamp")
        if len(self.distinct_stamps) < 2:
            missing.append("insufficient_independent_frames")

        geom = (
            newgen_parallax.geometry(self.track_rays[0], self.track_rays[1:])
            if len(self.track_rays) >= 3
            else dict(lateral=0.0, angle_deg=0.0, residual=None, drift=None, stable=False)
        )
        geom["distinct_origins"] = len(self.track_rays)
        multiview_ok = bool(geom.get("stable"))

        fresh_stamp = img_t > 0.0 and (-0.25 <= age <= max_age)
        depth_info = (
            self._evaluate_depth_chain(manager, det, img_t)
            if (is_new_frame and fresh_stamp)
            else {"available": getattr(manager, "depth_image", None) is not None, "valid": False, "reason": "depth_not_evaluated"}
        )
        depth_ok = bool(depth_info.get("valid"))

        if not multiview_ok and not depth_ok:
            missing.append("insufficient_geometry_or_depth")
        self.last_missing_reasons = missing
        if missing:
            return None

        if multiview_ok and depth_ok:
            basis = "multiview_geometry+validated_depth"
        elif multiview_ok:
            basis = "multiview_geometry"
        else:
            basis = "validated_depth"

        record = {
            "semantic_event": "VERIFIED",
            "target_track_id": track_id,
            "label": label,
            "score": round(score, 4),
            "box": box,
            "center": center,
            "image_stamp": round(img_t, 6),
            "pose": pose,
            "independent_frames": len(self.distinct_stamps),
            "basis": basis,
            "geometry": geom,
            "depth": depth_info,
            "task_id": task_id,
        }
        self.verified_emitted = True
        self.verified_record = record
        self._emit(manager, "found_verified", **record)
        return record

    def on_locked(self, manager, source="follow_confirmed", now=None):
        """Record LOCKED semantic milestone without altering state machine."""
        if not a6_enabled(manager):
            return False
        track_id = str(getattr(manager, "target_track_id", "") or "")
        if not track_id:
            return False
        label = str(getattr(manager, "target_track_label", "") or "").strip().lower()
        task_id = str(getattr(manager, "current_task_id", "") or "").strip()
        if track_id != self.active_track_id:
            self._begin_track(track_id, label, task_id)
        if self.locked_emitted:
            return False
        self.locked_emitted = True
        img_t = getattr(manager, "target_last_heading_source_stamp", None)
        self._emit(
            manager,
            "target_semantic_locked",
            semantic_event="LOCKED",
            target_track_id=track_id,
            label=label,
            source=str(source),
            hits=int(getattr(manager, "target_candidate_hits", 0) or 0),
            image_stamp=None if img_t is None else round(float(img_t), 6),
            pose=_pose_list(manager),
            task_id=task_id,
        )
        return True

    def maybe_record_reached(
        self,
        manager,
        now,
        det=None,
        close_box=False,
        completion_evidence="",
    ):
        """Record REACHED only after VERIFIED on the same track at a safe viewpoint."""
        if not a6_enabled(manager):
            return None
        track_id = str(getattr(manager, "target_track_id", "") or "")
        if not track_id or track_id != self.active_track_id or not self.verified_emitted:
            return None
        if self.reached_emitted:
            return self.reached_record

        standoff_ok = False
        standoff_fn = getattr(manager, "target_hypothesis_at_safe_standoff", None)
        if callable(standoff_fn):
            try:
                standoff_ok = bool(standoff_fn())
            except Exception:
                standoff_ok = False

        approach_terminal = bool(
            int(getattr(manager, "target_completed_segments", 0) or 0) >= 1
            and str(getattr(manager, "target_approach_track_id", "") or "") == track_id
        )
        at_viewpoint = bool(close_box or standoff_ok or approach_terminal)
        if not at_viewpoint:
            return None

        img_t = getattr(manager, "target_last_heading_source_stamp", None)
        record = {
            "semantic_event": "REACHED",
            "target_track_id": track_id,
            "label": self.label,
            "verified_basis": (self.verified_record or {}).get("basis"),
            "image_stamp": None if img_t is None else round(float(img_t), 6),
            "pose": _pose_list(manager),
            "close_box": bool(close_box),
            "safe_standoff": bool(standoff_ok),
            "approach_terminal": bool(approach_terminal),
            "completion_evidence": str(completion_evidence or ""),
            "task_done_published": bool(getattr(manager, "task_done_published", False)),
            "task_id": self.task_id,
        }
        self.reached_emitted = True
        self.reached_record = record
        self._emit(manager, "target_semantic_reached", **record)
        return record
