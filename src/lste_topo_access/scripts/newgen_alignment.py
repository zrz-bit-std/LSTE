"""Optional terminal steering grant issued by the owner of detector evidence."""

import math


def terminal_grant(m, msg, now):
    """At most two seconds per approach. An ambiguous frame revokes the grant."""
    stamp = msg.header.stamp.to_sec()
    denied = {"stamp": stamp, "authorized": False}
    b = m.successor.bridge
    track = m.target_track_id
    if (not track or not m.target_follow_confirmed or m.task_done_published
            or m.navigation_hold_active or not m.target_terminal_observation_bridge_ready()
            or not b.get("active") or b.get("active_target_track_id") != track
            or b.get("active_intent_source") not in ("target_follow", "target_terminal_advance")
            or b.get("active_goal_transaction_id") != m.goal_command_id
            or len(msg.target_dets) != 1 or stamp <= 0 or not 0 <= now-stamp <= .65):
        return denied
    det = m.target_detection_for_track(msg)
    if det is None or not m.target_detection_is_close(det):
        return denied
    cx = float(det.cx)
    if not math.isfinite(cx) or not 0 <= cx <= 1:
        return denied
    identity = {key: b.get(key) for key in (
        "active_action_generation", "active_route_id", "active_goal_transaction_id",
        "active_action_lifecycle_transaction_id", "active_route_map_epoch")}
    if not all(identity.values()):
        return denied
    key = (track, tuple(identity.values()))
    if getattr(m, "alignment_owner", None) != key:
        m.alignment_owner = key
        m.alignment_deadline = now+2.
    if now >= m.alignment_deadline:
        return denied
    return dict(identity, authorized=True, stamp=stamp, expires=min(stamp+.65, m.alignment_deadline),
                cx=cx, track=track)
