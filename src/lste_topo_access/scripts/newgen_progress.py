"""Phase-specific high water marks. Inputs are monotone improvements, not heartbeats."""
import math
import os
from collections import Counter

from newgen_parallax import exit_view, measure
from newgen_resync import retire


class Progress:
    def __init__(self):
        self.enabled = os.getenv("LSTE_NEWGEN_A5", "1") == "1"
        self.records = {}
        self.retries = Counter()
        self.last = None
        self.previous = None

    def update(self, now, owner, phase, scores, paused=False, scale=1.):
        if not self.enabled:
            return
        if self.last is not None and now < self.last:
            self.records.clear()
            self.retries.clear()
            self.previous = None
        key = owner, phase
        state = self.records.setdefault(key, dict(
            high={}, seconds=0., stage=0, last_ros=now, reason="start", paused=0.))
        dt = now-self.last if self.previous == key else 0.
        self.previous, self.last = key, now
        if paused:
            state["paused"] += dt
            return
        state["seconds"] += dt
        for name, (value, margin) in scores.items():
            if value is None or not math.isfinite(value):
                continue
            high = state["high"]
            if name not in high:
                high[name] = value
            elif value >= high[name]+margin:
                high[name] = value
                state.update(reason=name, last_ros=now, stage=0, seconds=0.)
        stage = state["stage"]
        if stage >= 4 or state["seconds"] < (2., 5., 10., 20.)[stage]*scale:
            return
        state["stage"] += 1
        return dict(phase=phase, work=str(owner), stage=stage+1,
                    idle_s=round(state["seconds"], 2), paused_s=round(state["paused"], 2),
                    evidence=dict(state["high"]), last_progress=state["last_ros"],
                    progress_reason=state["reason"], retries=self.retries[owner])

    def permit(self, owner):
        if self.retries[owner] >= 2:
            return False
        self.retries[owner] += 1
        return True


def bridge_progress(b, now):
    monitor = b.motion_progress
    c = b.active_action_contract
    if not monitor.enabled or not b.action_active or not c:
        monitor.previous = None
        return False
    data = b.resync.latest or {}
    ident = data.get("command_identity") or {}
    target = c.get("target_track_id")
    wi = c.get("work_item_id")
    endpoint = b.active_goal_global
    fallback = (c.get("source"), round(endpoint.pose.position.x, 1),
                round(endpoint.pose.position.y, 1)) if endpoint else c.get("source")
    owner = ("target", target) if target else (("work", wi) if wi else fallback)
    error = ident.get("turn_error")
    remaining = b.active_navfn_remaining
    if remaining is None:
        remaining = b.active_feedback_distance
    if error is not None:
        phase, scores, scale = "turn", {"heading": (-abs(error), .05)}, 1.25
    else:
        phase = "navigation"
        scores = {"remaining": (-remaining if remaining is not None else None, .08)}
        scale = 1.5 if (remaining or 0) > 4. else 1.
    protected = (b.navigation_hold or data.get("navigation_hold")
                 or data.get("task_done") or data.get("selected_mode") != "teb"
                 or data.get("governor_linear_limit") == 0.
                 or ident.get("identity_mismatch") or not data.get("active"))
    report = monitor.update(now, owner, phase, scores, paused=protected, scale=scale)
    if not report:
        return False
    action = ("warn", "check_controls", "assess_successor", "reassess")[report["stage"]-1]
    # A long curved route can temporarily increase remaining distance. Only
    # retire if physical motion also stopped, with fresh matching feedback.
    from newgen_resync import lease, received
    from clock_provider import now_for
    moved = b.active_motion_progress_monotonic
    if (report["stage"] == 4 and phase == "navigation" and not protected
            and moved > 0. and now_for(b)-moved > 10.
            and received(ident) == lease(c) and c.get("source") != "target_parallax"
            and not b.active_graph_action and monitor.permit(owner)):
        action = "retire_stalled_lease"
    b.publish_bridge_status("phase_progress", recovery=action,
                            filter_reason=data.get("filter_reason"), **report)
    if action == "retire_stalled_lease":
        return bool(retire(b, "phase_no_progress"))
    return False


def mission_progress(m, now):
    monitor = m.mission_progress
    if not monitor.enabled or m.controller_mode != "teb":
        return
    b = m.successor.bridge
    waiting = m.navigation_hold_active or not m.target_terminal_observation_bridge_ready()
    view = m.parallax_view
    if view and m.target_parallax_goal and view["track"] == m.target_track_id:
        phase, owner = "parallax", ("target", view["track"])
        ev = measure(m, now)
        scores = {"lateral": (ev["lateral"], .05),
                  "intersection": (ev["angle_deg"] if ev["lateral"] >= .1 else None, 1.),
                  "stability": (-ev["drift"] if ev["drift"] is not None else None, .05)}
        # A new route to the same side does not constitute evidence.
        waiting = waiting or not b.get("active") or b.get("active_target_track_id") != view["track"]
        if not waiting and b.get("active_intent_source") == "target_parallax":
            exit_view(m, now)
    elif m.target_track_id and (m.target_close_since is not None or m.target_terminal_reobserve_pending):
        phase, owner = "terminal", ("target", m.target_track_id)
        # Close hits are deduplicated by camera header in maybe_publish_task_done.
        scores = {"independent_close_votes": (m.target_close_hits, 1)}
    elif m.successor.auth:
        from global_frontier_portal_crossing import portal_signed_distance
        auth = m.successor.auth
        phase, owner = "portal", ("branch", auth["branch"])
        depth = portal_signed_distance((m.latest_pose.x, m.latest_pose.y),
                                       auth["gate"], auth["inside"], auth["bounds"])
        if auth["phase"] == "returning":
            scores = {"return_depth": (None if depth is None else -depth, .06)}
        else:
            scores = {"entry_depth": (depth, .06)}
    elif b.get("active_graph_action") or "portal" in str(b.get("active_route_kind", "")):
        phase, owner = "portal", ("portal", m.portal_proof.get("portal_id"))
        proof = m.portal_proof
        scores = {"depth": (proof.get("source_signed_distance"), .05),
                  "crossed": (int(bool(proof.get("active_crossing_observed"))), 1),
                  "excluded": (int(bool(proof.get("active_crossing_rejected"))), 1)}
    else:
        phase, owner = "exploration", ("mission", m.current_task_id)
        scores = {"resolved": (len(m.resolved_places), 1),
                  "branches": (len(m.certified_portals), 1)}
    report = monitor.update(now, owner, phase, scores, paused=waiting,
                            scale=2. if phase == "exploration" else 1.)
    if report:
        action = ("warn", "check_controls", "assess_successor", "reassess")[report["stage"]-1]
        if (phase == "parallax" and report["stage"] >= 3
                and not view["release"] and b.get("active_intent_source") == "target_parallax"
                and monitor.permit(owner)):
            if exit_view(m, now, failure="no_geometry_progress"):
                action = "change_view"
        m.publish_goal_arbitration("phase_progress", recovery=action, **report)
