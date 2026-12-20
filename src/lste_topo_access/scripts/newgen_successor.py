"""Successor starvation policy. Only the lifecycle timer dispatches recovery."""

import json
import math
import os

from std_msgs.msg import String

WAIT_STEPS = (2., 5., 10., 20., 40.)
FRONTIER_REASONS = {
    "gp_branch_waiting": "projection_pending",
    "gp_branch_wait_superseded": "no_safe_projection",
    "gp_branch_wait_expired": "no_safe_projection",
    "frontier_validation_pending": "validation_pending",
    "portal_transaction_selection_blocked": "portal_owned",
    "graph_exploration_blocked": "unresolved_obligations",
    "frontier_exhausted": "search_exhausted",
    "route_command": "candidate_not_dispatched",
    "route_invalidated": "invalidated",
    "no_successor_evidence": "filtered",
}


class Successor:
    def __init__(self):
        self.enabled = os.getenv("LSTE_NEWGEN_A3", "1") == "1"
        self.frontier = {}
        self.bridge = {}
        self.command = None
        self.since = None
        self.step = 0
        self.origin = None
        self.replayed = set()
        self.guard = False
        self.auth = {}
        self.lease_pending = False
        self.last_tick = None
        self.idle = False
        self.last_replan = None
        self.release_id = None
        self.request = None
        self.receipt = None

    def observe_frontier(self, data):
        event = data.get("event")
        # A receipt can correlate one retry but never advances a motion
        # lease. Only a route command can adopt a new lifecycle in GM.
        if (event == "replan_acknowledged" and self.request is not None
                and (data.get("replan_request_id"), data.get("reason")) == self.request
                and not self.receipt):
            tx = data.get("lifecycle_transaction_id")
            if type(tx) is int and tx > 0:
                self.receipt = tx
        auth = data.get("portal_authentication")
        if isinstance(auth, dict):
            branch = auth.get("active_branch_id")
            self.auth = next((dict(branch=branch, phase=b.get("state"),
                                   gate=b.get("gate_xy"), inside=b.get("destination_xy"),
                                   bounds=b.get("physical_bounds"))
                              for b in auth.get("branches") or ()
                              if b.get("branch_id") == branch and b.get("state") in
                              ("entering", "inside", "turning", "returning")), {})
        if "awaiting_controller_lease_release_ack" in data:
            self.lease_pending = bool(data.get("awaiting_controller_lease_release_ack")
                                      or data.get("pending_controller_lease_release_count"))
        if event in FRONTIER_REASONS:
            self.frontier = {k: data[k] for k in (
                "event", "reason", "obligation_counts", "filtered", "route_id",
                "pending_branch_ids", "observed_place_reentry_skips"
            ) if k in data}

    def classify(self, m):
        if not m.target_terminal_observation_bridge_ready():
            return "release_ack", "bridge"
        if self.bridge.get("active"):
            return None, None
        if self.lease_pending:
            return "frontier_release_ack", "bridge"
        if self.auth:
            return "portal_" + self.auth["phase"], "frontier"
        if int(getattr(m.latest_state_msg, "state", 0) or 0) == 2 and m.target_track_id:
            return "locked_without_execution", "target"
        if self.command and self.command["transaction_id"] > int(
                self.bridge.get("latest_goal_transaction_id") or 0):
            return "dispatch_ack", "bridge"
        reason = FRONTIER_REASONS.get(self.frontier.get("event"), "no_candidate")
        if reason == "search_exhausted":
            return reason, "frontier"
        if m.frontier_replan_pending_id and m.frontier_replan_pending_id != m.frontier_replan_ready_id:
            return "replan_pending", "frontier"
        if (m.latest_global_frontier_goal is not None and
                m.global_frontier_route_id > m.last_published_frontier_route_id):
            return "candidate_not_dispatched", "goal_manager"
        return reason, "frontier"

    def due(self, now):
        if self.since is None or now < self.since:
            self.since = now
            self.step = 0
        if self.step < len(WAIT_STEPS) and now-self.since >= WAIT_STEPS[self.step]:
            self.step += 1
            return self.step
        return 0

    def replay(self, m, intent):
        if not intent or intent["transaction_id"] != m.goal_command_id:
            return "unbound_command"
        if intent["lifecycle_transaction_id"] != m._canonical_lifecycle_transaction_id():
            return "stale_lifecycle"
        key = (intent["event"], intent["transaction_id"])
        if key in self.replayed:
            return "ack_already_queried"
        self.replayed.add(key)
        query = dict(intent, status_query=True)
        m.pub_goal_command.publish(String(data=json.dumps(query, sort_keys=True)))
        return "query_same_transaction"

    def tick(self, m, now):
        if not self.enabled or not m.global_frontier_enabled or m.controller_mode != "teb":
            return
        dt = 0. if self.last_tick is None else max(0., now-self.last_tick)
        self.last_tick = now
        if not m.goal_command_id:
            return
        point = (m.latest_pose.x, m.latest_pose.y)
        reason, provider = self.classify(m)
        waiting = bool(reason) and not m.navigation_hold_active
        if not self.idle and self.since is not None:
            # Execution time, including a mandatory in-place turn, is not
            # successor wait time. A momentary dispatch cannot reset retries.
            self.since += dt
        self.idle = waiting
        if reason == "release_ack":
            tx = (m.release_intent or {}).get("transaction_id")
            if tx != self.release_id:
                self.since, self.release_id = None, tx
        elif self.origin is None or math.dist(point, self.origin) > .35:
            self.since = None
            self.origin = point
        if not waiting:
            return
        step = self.due(now)
        if not step:
            return
        action = "diagnose"
        if reason == "search_exhausted":
            action = "report_exhaustion"
        elif step == 5:
            action = "wait_for_new_evidence"
        elif step >= 2:
            if reason == "release_ack":
                action = self.replay(m, m.release_intent)
                if step >= 4 and not self.guard:
                    m.set_navigation_hold(True, "unconfirmed_controller_release")
                    self.guard = True
                    action = "release_unconfirmed_stop"
            elif reason == "dispatch_ack" and step == 2:
                action = self.replay(m, self.command)
            elif reason.startswith("portal_") or self.lease_pending:
                # Authentication owns its own handoff and physical-stall
                # budgets, including the mandatory return through the gate.
                action = "defer_to_portal_lease" if self.auth else "wait_for_lease"
            elif reason in ("projection_pending", "validation_pending") and step < 3:
                action = "wait_for_validation"
            elif reason == "replan_pending" and step < 4:
                action = "await_replan_result"
            elif reason == "locked_without_execution" and step == 2:
                # All target motion continues through normal Navfn validation.
                m.next_update_time = 0.
                action = "recheck_target_geometry"
            elif reason == "candidate_not_dispatched" and step == 2:
                m.next_update_time = 0.
                action = "recheck_candidate"
            elif not self.bridge or self.bridge.get("active"):
                action = "no_idle_ack"
            elif self.last_replan is not None and now-self.last_replan < 15.:
                action = "await_replan_result"
            else:
                force = step >= 3
                pending = m.frontier_replan_pending_id
                retry = bool(pending and m.frontier_replan_ready_id != pending)
                if retry and not force:
                    action = "await_replan_result"
                elif retry and (not self.receipt or not self.request or
                              self.request[0] != pending):
                    action = "no_matching_replan_ack"
                else:
                    fields = dict(force_region_recovery=force)
                    if retry:
                        fields.update(retry_of_replan=pending,
                                      retry_planner_lifecycle=self.receipt)
                    name = "successor_replan_pending" if retry else "successor_" + reason
                    request = m.request_global_frontier_replan(name, **fields)
                    if request:
                        self.last_replan = now
                        self.request = request, name
                        self.receipt = None
                    action = "reopen_regions" if force else "reselect"
                    m.next_update_time = 0.
        m.publish_goal_arbitration(
            "successor_wait", reason=reason, provider=provider, recovery=action,
            elapsed=round(now-self.since, 2), stage=step,
            next_check=WAIT_STEPS[step] if step < len(WAIT_STEPS) else None,
            frontier=self.frontier, authentication=self.auth, bridge_event=self.bridge.get("event"),
            pending_replan=m.frontier_replan_pending_id,
            target_confirmed=m.target_follow_confirmed,
            target_geometry=(m.parallax_view or {}).get("evidence"),
        )
