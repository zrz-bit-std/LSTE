"""Geometric exit and ownership handshake for a single parallax attempt."""

import math
import os

from goal_manager_target_geometry import MIN_TRANSLATION_BASELINE_M
from target_ray_hypothesis import estimate_target_point


def geometry(anchor, rays):
    """Compare source-stamped camera rays, never body yaw or detector count."""
    out = dict(lateral=0., angle_deg=0., residual=None, drift=None, stable=False)
    if not anchor or not rays:
        return out
    (x, y), (dx, dy) = anchor
    (u, v), (a, b) = rays[-1]
    out["lateral"] = round(abs((v-y)*dx - (u-x)*dy), 4)
    out["angle_deg"] = round(math.degrees(math.atan2(abs(dx*b-dy*a), dx*a+dy*b)), 3)
    distinct = [anchor]
    for ray in rays:
        if all(math.dist(other[0], ray[0]) >= .04 for other in distinct):
            distinct.append(ray)
    if len(distinct) < 3:
        return out
    estimate = estimate_target_point(distinct)
    previous = estimate_target_point(distinct[:-1])
    if estimate and previous:
        out["residual"] = round(estimate.residual, 4)
        out["drift"] = round(math.dist(estimate.point_xy, previous.point_xy), 4)
        out["stable"] = (out["lateral"] >= MIN_TRANSLATION_BASELINE_M
                         and 2.0 <= out["angle_deg"] < 90.
                         and out["residual"] <= .10 and out["drift"] <= .25)
    return out


def along_route_geometry(m):
    """Evaluate translational parallax already collected on the active track."""
    track = str(getattr(m, "target_track_id", "") or "")
    records = list(getattr(m, "target_along_route_rays", ()) or ())
    if not track or len(records) < 3:
        return dict(lateral=0., angle_deg=0., residual=None, drift=None, stable=False, count=len(records))
    aligned = [item["ray"] for item in records if item.get("track") == track and item.get("from_tf")]
    if len(aligned) < 3:
        return dict(lateral=0., angle_deg=0., residual=None, drift=None, stable=False, count=len(aligned))
    out = geometry(aligned[0], aligned[1:])
    out["count"] = len(aligned)
    return out


def start_view(m, now):
    rays = m.target_ray_history
    m.parallax_view = dict(track=m.target_track_id, anchor=rays[-1] if rays else None,
                           epoch=m.target_observation_epoch, started=now, arrived=None,
                           release=None, side=m.target_parallax_active_side,
                           samples=[], observed=m.target_observation_epoch)


def measure(m, now):
    view = m.parallax_view
    rays = m.target_ray_history
    if not view["anchor"] and rays:
        view["anchor"] = rays[-1]
    # The detector's six-frame window can shrink to one physical viewpoint
    # during a stop. Preserve distinct camera origins for this attempt only.
    if rays and m.target_observation_epoch > view["observed"]:
        view["observed"] = m.target_observation_epoch
        samples = view["samples"]
        if all(math.dist(other[0], rays[-1][0]) >= .04 for other in samples):
            samples.append(rays[-1])
            del samples[:-12]
    combined = list(view["samples"])
    if os.getenv("LSTE_NEWGEN_B4", "1") == "1":
        for item in getattr(m, "target_along_route_rays", ()) or ():
            if item.get("track") == view["track"] and item.get("from_tf"):
                ray = item["ray"]
                if all(math.dist(other[0], ray[0]) >= .04 for other in combined):
                    combined.append(ray)
    anchor = combined[0] if (view["anchor"] is None and combined) else view["anchor"]
    evidence = geometry(anchor, combined + rays[-1:])
    seen = m.target_last_seen
    evidence["fresh"] = (seen is not None and 0 <= now-seen <= 1.0
                         and m.target_observation_epoch > view["epoch"])
    evidence["remaining"] = m.goal_robot_distance(m.target_parallax_goal)
    view["evidence"] = evidence
    return evidence


def exit_view(m, now, terminal=False, failure=None):
    view = getattr(m, "parallax_view", None)
    if not view or view["track"] != m.target_track_id or m.target_parallax_goal is None:
        return False
    if view["release"]:
        return True
    evidence = measure(m, now)
    boundary = max(.30, min(.55, m.target_goal_reached_radius))
    distance = evidence["remaining"]
    reached = terminal or (distance is not None and distance <= boundary)
    if reached and view["arrived"] is None:
        view["arrived"] = now
    if evidence["stable"] and evidence["fresh"] and m.target_follow_confirmed:
        reason = "geometry_ready"
    elif failure:
        reason = failure
    elif view["arrived"] is not None and now-view["arrived"] >= 1.5:
        # Bounded opportunity for an in-flight frame, also during a short occlusion.
        reason = "insufficient_geometry" if evidence["fresh"] else "observation_gap"
    else:
        return False
    if not m.publish_target_terminal_observation_intent("parallax_" + reason):
        return False
    view["release"] = reason
    m.publish_goal_arbitration("parallax_release_requested", reason=reason,
                               side=view["side"], geometry=evidence,
                               target_track_id=view["track"])
    return True


def finish_view(m):
    """Only a matching bridge release ACK may retire this side."""
    view = getattr(m, "parallax_view", None)
    if not view or not view["release"] or view["track"] != m.target_track_id:
        return
    failed = view["release"] != "geometry_ready"
    side = view["side"]
    if failed and side and side not in m.target_parallax_failed_sides:
        m.target_parallax_failed_sides.append(side)
    retry = failed and m.target_parallax_attempts < 2
    m.target_parallax_goal = None
    m.target_parallax_active_side = ""
    m.target_parallax_completed = not retry
    m.target_execution_state = "TARGET_PARALLAX_RETRY" if retry else "TARGET_PARALLAX_REOBSERVE"
    m.parallax_view = None
    m.publish_goal_arbitration("parallax_released", reason=view["release"],
                               side=side, retry=retry, target_track_id=view["track"])


def matches_view(m, xy, frame="", payload=None):
    goal = m.target_parallax_goal
    view = getattr(m, "parallax_view", None)
    if not view or goal is None or view["track"] != m.target_track_id:
        return False
    if frame and frame.lstrip("/") != goal.header.frame_id.lstrip("/"):
        return False
    try:
        if payload:
            for key, expected in (("target_track_id", view["track"]),
                                  ("target_transaction_id", m.goal_command_id),
                                  ("transaction_id", m.goal_command_id),
                                  ("action_generation", m.bridge_action_generation)):
                if payload.get(key) and str(payload[key]) != str(expected):
                    return False
        return math.hypot(xy[0]-goal.pose.position.x, xy[1]-goal.pose.position.y) <= .25
    except (IndexError, TypeError, ValueError):
        return False
