"""Consume actuator feedback on the bridge timer, never in a subscriber thread."""

import json
import os

from clock_provider import now_for


def lease(contract):
    return tuple(int(contract.get(k) or 0) for k in (
        "lifecycle_transaction_id", "route_id", "generation", "map_epoch",
        "transaction_id", "graph_transaction_id", "work_item_id", "attempt_id"))


def received(identity):
    return tuple(int(identity.get(k) or 0) for k in (
        "active_action_transaction_id", "active_action_route_id",
        "active_action_generation", "active_action_map_epoch",
        "active_goal_transaction_id", "active_action_graph_transaction_id",
        "work_item_id", "attempt_id"))


def retire(b, reason):
    if b.active_intent_priority >= 2:
        return b._latch_target_failure_locked(
            reason, action_contract=b.active_action_contract)
    return b._cancel_stalled_frontier_locked(
        now_for(b), b._pending_goal_delta_locked(), reason=reason)


class Resync:
    def __init__(self):
        self.enabled = os.getenv("LSTE_NEWGEN_A4", "1") == "1"
        self.latest = None
        self.key = None
        self.started = None
        self.attempts = 0
        self.consumed = None
        self.cancelled = None

    def observe(self, message):
        try:
            data = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if isinstance(data, dict) and data.get("source") == "teb":
            self.latest = data

    def tick(self, b, now):
        """Bound recovery to two queries and one identity-matched retirement."""
        data = self.latest
        c = b.active_action_contract
        if not self.enabled or not c or not b.action_active or b.navigation_hold:
            self.started = None
            return False
        key = lease(c)
        if key != self.key:
            self.key, self.started, self.attempts = key, None, 0
            self.cancelled = None
        if self.cancelled == key:
            return True
        if not data or data is self.consumed:
            return False
        self.consumed = data
        message = data.get("command_identity")
        if not isinstance(message, dict) or not all(key[:5]):
            return False
        try:
            if received(message) != key:
                return False
        except (TypeError, ValueError, OverflowError):
            return False
        if not message.get("identity_mismatch"):
            if data.get("active") and message.get("planner_route_id") == key[1]:
                if self.started is not None:
                    b.publish_bridge_status("controller_resynchronized", retries=self.attempts)
                self.started = None
            return False
        if self.started is None or now < self.started:
            self.started = now
        age = now-self.started
        current = (key[0] == int(b._canonical_lifecycle_transaction_id())
                   and key[1] == b.latest_route_id and key[2] == b.action_generation
                   and key[3] == b.latest_route_map_epoch
                   and key[4] == b.latest_goal_transaction_id
                   and key[5] == b.latest_graph_transaction_id
                   and key[6:] == (int(getattr(b, "latest_work_item_id", 0) or 0),
                                   int(getattr(b, "latest_attempt_id", 0) or 0)))
        if age >= 8.:
            self.cancelled = key
            b.publish_bridge_status("resync_exhausted", reason=data.get("block_reason"),
                                    expected=list(key), retries=self.attempts)
            if not retire(b, "command_identity_mismatch"):
                b.publish_bridge_status("resync_stop_unconfirmed", expected=list(key))
            return True
        if current and self.attempts < 2 and age >= (1., 4.)[self.attempts]:
            self.attempts += 1
            b.publish_bridge_status("resync_same_action", reason=data.get("block_reason"),
                                    expected=list(key), received=message,
                                    retries=self.attempts)
            if b.active_intent_priority >= 2:
                b._request_persistent_target_locked("resync_same_action")
            else:
                b._publish_persistent_mission_goal_locked("resync_same_action")
        return False
