"""Single-owner executive arbiter, physical-DFS reconciler, and bounded leases.

This module centralizes invariant enforcement for the frontier explorer without
replacing the underlying PPW ledgers, GP doorway discovery, or EA-TEB control:
1. ``reconcile_dfs_with_physical_place`` keeps ``PlaceDfsTraversal.stack``
   aligned with ``current_physical_place_id``.
2. ``LeakyBucket`` accumulates stall/invalid time and refuses to reset on
   single-frame flickers, resetting only on real physical progress or sustained
   clean validity.
3. ``ActiveLease`` & ``revoke_stale_transactions`` ensure orphaned
   ``portal_transaction`` / ``place_departure`` locks are atomically cleared.
4. ``GlobalFrontierExecutiveArbiterMixin`` exposes a single authoritative mode
   projection (``TARGET_FOLLOW > PORTAL_SURVEY > PORTAL_TRANSIT >
   PLACE_EXPLORE > RECOVERY > IDLE``).
"""

from dataclasses import dataclass, field
import math

from global_frontier_portal_belief import PortalHypothesisLedger


MODE_TARGET_FOLLOW = "TARGET_FOLLOW"
MODE_PORTAL_SURVEY = "PORTAL_SURVEY"
MODE_PORTAL_TRANSIT = "PORTAL_TRANSIT"
MODE_PLACE_EXPLORE = "PLACE_EXPLORE"
MODE_RECOVERY = "RECOVERY"
MODE_IDLE = "IDLE"


def _xy(value):
    try:
        pt = (float(value[0]), float(value[1]))
    except (TypeError, ValueError, IndexError):
        return None
    return pt if all(math.isfinite(v) for v in pt) else None


def _angle_delta(target, source):
    return math.atan2(math.sin(target - source), math.cos(target - source))


@dataclass
class LeakyBucket:
    """Accumulates fault/stall duration; resists transient valid flickers."""

    limit_seconds: float = 30.0
    sustain_reset_seconds: float = 5.0
    min_translation_m: float = 0.15
    min_rotation_rad: float = 0.12
    accumulated: float = 0.0
    last_time: float = None
    last_pose_xy: tuple = None
    last_yaw: float = None
    clean_since: float = None

    def reset(self):
        self.accumulated = 0.0
        self.last_time = None
        self.last_pose_xy = None
        self.last_yaw = None
        self.clean_since = None

    def update(self, *, fault_active, now, pose_xy=None, yaw=None):
        """Advance the leaky bucket and return True if ``accumulated >= limit``."""
        now = float(now)
        pose = _xy(pose_xy)
        try:
            yaw_f = None if yaw is None else float(yaw)
            if yaw_f is not None and not math.isfinite(yaw_f):
                yaw_f = None
        except (TypeError, ValueError):
            yaw_f = None

        if self.last_time is None:
            self.last_time = now
            self.last_pose_xy = pose
            self.last_yaw = yaw_f
            if not fault_active:
                self.clean_since = now
            return False

        dt = max(0.0, now - self.last_time)
        self.last_time = now

        moved = False
        if pose is not None and self.last_pose_xy is not None:
            if math.hypot(pose[0] - self.last_pose_xy[0], pose[1] - self.last_pose_xy[1]) >= self.min_translation_m:
                moved = True
        if not moved and yaw_f is not None and self.last_yaw is not None:
            if abs(_angle_delta(yaw_f, self.last_yaw)) >= self.min_rotation_rad:
                moved = True

        if moved:
            self.accumulated = 0.0
            self.last_pose_xy = pose
            self.last_yaw = yaw_f
            self.clean_since = None if fault_active else now
            return False

        if self.last_pose_xy is None and pose is not None:
            self.last_pose_xy = pose
        if self.last_yaw is None and yaw_f is not None:
            self.last_yaw = yaw_f

        if fault_active:
            self.clean_since = None
            self.accumulated += dt
        else:
            if self.clean_since is None:
                self.clean_since = now
            elif (now - self.clean_since) >= self.sustain_reset_seconds:
                self.accumulated = 0.0

        return self.accumulated >= max(0.0, float(self.limit_seconds))


@dataclass
class ActiveLease:
    """Single-owner execution lease for the active frontier action."""

    mode: str = MODE_IDLE
    generation: int = 0
    route_id: int = 0
    started_wall: float = 0.0
    max_wall_ttl: float = 45.0
    bucket: LeakyBucket = field(default_factory=LeakyBucket)

    def expired(self, now_wall):
        if self.mode == MODE_IDLE or self.max_wall_ttl <= 0.0:
            return False
        return max(0.0, float(now_wall) - float(self.started_wall)) >= float(self.max_wall_ttl)


def _align_room_stack(explorer, target_place_id):
    room_stack = getattr(explorer, "room_stack", None)
    if not isinstance(room_stack, list):
        return
    while room_stack:
        top = room_stack[-1]
        try:
            top_id = int(top.get("place_id", -1)) if isinstance(top, dict) else -1
        except (TypeError, ValueError):
            top_id = -1
        if top_id == target_place_id:
            break
        room_stack.pop()
    explorer.active_semantic_room = room_stack[-1] if room_stack else None


def reconcile_dfs_with_physical_place(explorer, now):
    """Ensure ``place_dfs.stack[-1]`` matches ``current_physical_place_id``.

    When the robot has physically returned to an ancestor Place already in
    ``place_dfs.stack``, pop all child frames above it: covered children are
    marked ``completed`` (with residual WIs discarded), while uncovered children
    are marked ``suspended`` (preserving WIs).
    """
    dfs = getattr(explorer, "place_dfs", None)
    if dfs is None or not getattr(dfs, "stack", None):
        return False
    try:
        physical_id = int(getattr(explorer, "current_physical_place_id", None))
    except (TypeError, ValueError):
        return False
    if physical_id <= 0 or dfs.stack[-1] == physical_id:
        return False
    if physical_id not in dfs.stack:
        return False

    before_stack = list(dfs.stack)
    region_memory = getattr(explorer, "region_memory", None)
    work_items = getattr(explorer, "place_work_items", None)
    popped = []

    while dfs.stack and dfs.stack[-1] != physical_id:
        child_id = int(dfs.stack.pop())
        node = dfs.nodes.get(child_id)
        region = None
        if region_memory is not None and callable(getattr(region_memory, "by_id", None)):
            region = region_memory.by_id(child_id)
        covered = bool(isinstance(region, dict) and PortalHypothesisLedger.place_is_covered(region))
        if node is not None:
            if covered:
                node["state"] = "completed"
                node["physical_exit"] = "reconciled_covered_return"
            else:
                node["state"] = "suspended"
                node["physical_exit"] = "reconciled_incomplete_return"
        if covered and work_items is not None:
            discard = getattr(work_items, "discard_unresolved_work", None)
            if callable(discard):
                discard(child_id, now, reason="executive_dfs_reconcile_covered")
        popped.append({"place_id": child_id, "covered": covered})

    if dfs.stack and dfs.stack[-1] == physical_id:
        parent_node = dfs.nodes.get(physical_id)
        if parent_node is not None and parent_node.get("state") in ("suspended", "returning"):
            parent_node["state"] = "exploring"

    _align_room_stack(explorer, physical_id)

    publish = getattr(explorer, "publish_status", None)
    if callable(publish):
        publish(
            "executive_dfs_reconciled",
            physical_place_id=physical_id,
            before_stack=before_stack,
            after_stack=list(dfs.stack),
            popped=popped,
            reason="physical_place_in_ancestor_stack",
        )
    return True


def revoke_stale_transactions(explorer, now_sim, now_wall, reason="orphan_lease_expired"):
    """Atomically clear orphaned portal_transaction, place_departure, and attempts."""
    cleared = []

    settle = getattr(explorer, "_settle_failed_route_obligations", None)
    if callable(settle):
        settle(now_sim, reason)

    pt = getattr(explorer, "portal_transaction", None)
    if pt is not None and getattr(pt, "active", False):
        abort = getattr(pt, "abort", None)
        finish = getattr(pt, "finish", None)
        if callable(abort):
            abort(reason)
        if callable(finish):
            finish(reason)
        cleared.append("portal_transaction")

    dep = getattr(explorer, "place_departure", None)
    if dep is not None and getattr(dep, "active", False):
        clear_dep = getattr(explorer, "_clear_active_place_departure", None)
        if callable(clear_dep):
            clear_dep()
        else:
            clear_fn = getattr(dep, "clear", None)
            if callable(clear_fn):
                clear_fn()
        cleared.append("place_departure")

    if hasattr(explorer, "_executive_orphan_since_wall"):
        explorer._executive_orphan_since_wall = None

    publish = getattr(explorer, "publish_status", None)
    if cleared and callable(publish):
        publish(
            "executive_lease_revoked",
            reason=str(reason),
            cleared=cleared,
            now_wall=round(float(now_wall), 3),
        )
    return cleared


class GlobalFrontierExecutiveArbiterMixin:
    """Tick-level invariant guard and single-owner mode projection."""

    def _initialize_executive_arbiter(self):
        self._executive_lease = ActiveLease()
        self._executive_orphan_since_wall = None
        self._executive_auth_return_bucket = LeakyBucket(
            limit_seconds=float(getattr(self, "portal_auth_return_stall_cap_seconds", 35.0) or 35.0),
            sustain_reset_seconds=5.0,
        )
        self._executive_auth_return_branch_key = None
        self._executive_reconcile_mismatch_key = None
        self._executive_reconcile_mismatch_ticks = 0
        self._executive_reconcile_mismatch_since_wall = None
        self._executive_local_stall_bucket = LeakyBucket(
            limit_seconds=float(getattr(self, "executive_local_stall_tier2_seconds", 30.0) or 30.0),
            sustain_reset_seconds=5.0,
        )
        self._executive_local_stall_place_id = None
        self._executive_route_stall_bucket = LeakyBucket(
            limit_seconds=float(getattr(self, "executive_route_stall_refresh_seconds", 18.0) or 18.0),
            sustain_reset_seconds=3.0,
        )
        self._executive_route_stall_route_id = None

    def _ensure_executive_arbiter_init(self):
        if not hasattr(self, "_executive_lease"):
            self._initialize_executive_arbiter()

    def executive_current_mode(self):
        """Return the single authoritative mode: TARGET_FOLLOW > PORTAL_SURVEY >
        PORTAL_TRANSIT > PLACE_EXPLORE > RECOVERY > IDLE.
        """
        if bool(getattr(self, "target_region_claim_active", False)):
            return MODE_TARGET_FOLLOW
        active_auth = getattr(self, "active_portal_authentication", None)
        if callable(active_auth) and active_auth() is not None:
            return MODE_PORTAL_SURVEY
        pt = getattr(self, "portal_transaction", None)
        if pt is not None and getattr(pt, "active", False):
            return MODE_PORTAL_TRANSIT
        if str(getattr(self, "active_route_kind", "") or "") == "portal_transition":
            return MODE_PORTAL_TRANSIT
        dfs = getattr(self, "place_dfs", None)
        physical_id = getattr(self, "current_physical_place_id", None)
        if dfs is not None and physical_id is not None:
            node = dfs.nodes.get(physical_id)
            if isinstance(node, dict) and node.get("state") in ("recovery_returning", "recovery_blocked"):
                return MODE_RECOVERY
        if getattr(self, "active_frontier", None) is not None or physical_id is not None:
            return MODE_PLACE_EXPLORE
        return MODE_IDLE

    def _reset_reconcile_debounce(self):
        self._executive_reconcile_mismatch_key = None
        self._executive_reconcile_mismatch_ticks = 0
        self._executive_reconcile_mismatch_since_wall = None

    def _debounced_reconcile_dfs(self, now_sim, now_wall):
        """Debounce periodic DFS reconciliation against doorway jitter."""
        pt = getattr(self, "portal_transaction", None)
        active_auth = getattr(self, "active_portal_authentication", None)
        if (pt is not None and getattr(pt, "active", False)) or (
            callable(active_auth) and active_auth() is not None
        ):
            self._reset_reconcile_debounce()
            return False

        dfs = getattr(self, "place_dfs", None)
        try:
            physical_id = int(getattr(self, "current_physical_place_id", None))
        except (TypeError, ValueError):
            physical_id = 0
        if (
            dfs is None
            or not getattr(dfs, "stack", None)
            or physical_id <= 0
            or dfs.stack[-1] == physical_id
            or physical_id not in dfs.stack
        ):
            self._reset_reconcile_debounce()
            return False

        key = (int(dfs.stack[-1]), physical_id)
        if key != getattr(self, "_executive_reconcile_mismatch_key", None):
            self._executive_reconcile_mismatch_key = key
            self._executive_reconcile_mismatch_ticks = 1
            self._executive_reconcile_mismatch_since_wall = float(now_wall)
        else:
            self._executive_reconcile_mismatch_ticks += 1

        req_ticks = max(1, int(getattr(self, "executive_reconcile_confirm_ticks", 3) or 3))
        req_secs = max(0.0, float(getattr(self, "executive_reconcile_confirm_seconds", 1.0) or 1.0))
        elapsed = float(now_wall) - float(self._executive_reconcile_mismatch_since_wall)
        if self._executive_reconcile_mismatch_ticks >= req_ticks and elapsed >= req_secs:
            changed = reconcile_dfs_with_physical_place(self, now_sim)
            self._reset_reconcile_debounce()
            return changed
        return False

    def _update_local_stall_bucket(self, now_wall):
        mode = self.executive_current_mode()
        physical_id = getattr(self, "current_physical_place_id", None)
        if mode != MODE_PLACE_EXPLORE or physical_id is None:
            self._executive_local_stall_place_id = None
            self._executive_local_stall_bucket.reset()
            return
        if physical_id != getattr(self, "_executive_local_stall_place_id", None):
            self._executive_local_stall_place_id = physical_id
            self._executive_local_stall_bucket.limit_seconds = float(
                getattr(self, "executive_local_stall_tier2_seconds", 30.0) or 30.0
            )
            self._executive_local_stall_bucket.reset()
        pose_msg = getattr(self, "pose_odom", None)
        pose_xy = None if pose_msg is None else (getattr(pose_msg, "x", None), getattr(pose_msg, "y", None))
        yaw = None if pose_msg is None else getattr(pose_msg, "theta", None)
        if yaw is None and pose_msg is not None:
            yaw = getattr(pose_msg, "yaw", None)
        self._executive_local_stall_bucket.update(
            fault_active=True,
            now=now_wall,
            pose_xy=pose_xy,
            yaw=yaw,
        )

    def executive_portal_fallback_tier(self):
        """Return Tier 2 when local exploration is in recovery or stalled."""
        self._ensure_executive_arbiter_init()
        if bool(getattr(self, "target_region_claim_active", False)):
            return 0
        dfs = getattr(self, "place_dfs", None)
        physical_id = getattr(self, "current_physical_place_id", None)
        if dfs is not None and physical_id is not None:
            node = dfs.nodes.get(physical_id)
            if isinstance(node, dict) and node.get("state") in (
                "returning", "recovery_returning", "recovery_blocked"
            ):
                return 2
        bucket = getattr(self, "_executive_local_stall_bucket", None)
        if bucket is not None and bucket.limit_seconds > 0.0 and bucket.accumulated >= bucket.limit_seconds:
            return 2
        return 0

    def executive_tick_precheck(self, robot_map, now_sim, now_wall):
        """Run debounced physical-DFS reconciliation and orphan-lease cleanup."""
        self._ensure_executive_arbiter_init()
        self._debounced_reconcile_dfs(now_sim, now_wall)
        self._update_local_stall_bucket(now_wall)

        pt = getattr(self, "portal_transaction", None)
        dep = getattr(self, "place_departure", None)
        has_tx = bool(
            (pt is not None and getattr(pt, "active", False))
            or (dep is not None and getattr(dep, "active", False))
        )
        has_active_route = getattr(self, "active_frontier", None) is not None

        if has_tx and not has_active_route:
            if bool(getattr(self, "target_region_claim_active", False)):
                revoke_stale_transactions(self, now_sim, now_wall, reason="target_follow_preempt_orphan")
            else:
                if self._executive_orphan_since_wall is None:
                    self._executive_orphan_since_wall = float(now_wall)
                grace = max(1.0, float(getattr(self, "executive_orphan_lease_grace_seconds", 5.0) or 5.0))
                if (float(now_wall) - float(self._executive_orphan_since_wall)) >= grace:
                    revoke_stale_transactions(self, now_sim, now_wall, reason="orphan_lease_expired")
        else:
            self._executive_orphan_since_wall = None

        self._check_portal_auth_return_stall(now_sim, now_wall)
        self._check_exploration_route_stall(now_sim, now_wall)

    def _check_exploration_route_stall(self, now_sim, now_wall):
        """Refresh active exploration route if controller stalls (e.g. terminal_hold)."""
        cap = float(getattr(self, "executive_route_stall_refresh_seconds", 18.0) or 0.0)
        if cap <= 0.0:
            return False
        mode = self.executive_current_mode()
        active_frontier = getattr(self, "active_frontier", None)
        if mode not in (MODE_PLACE_EXPLORE, MODE_PORTAL_TRANSIT, MODE_RECOVERY) or active_frontier is None:
            self._executive_route_stall_route_id = None
            self._executive_route_stall_bucket.reset()
            return False
        route_id = getattr(self, "active_route_id", None)
        if route_id != self._executive_route_stall_route_id:
            self._executive_route_stall_route_id = route_id
            self._executive_route_stall_bucket.limit_seconds = cap
            self._executive_route_stall_bucket.reset()
        pose_msg = getattr(self, "pose_odom", None)
        pose_xy = None if pose_msg is None else (getattr(pose_msg, "x", None), getattr(pose_msg, "y", None))
        yaw = None if pose_msg is None else getattr(pose_msg, "theta", None)
        if yaw is None and pose_msg is not None:
            yaw = getattr(pose_msg, "yaw", None)
        self._executive_route_stall_bucket.update(
            fault_active=True,
            now=now_wall,
            pose_xy=pose_xy,
            yaw=yaw,
        )
        if self._executive_route_stall_bucket.accumulated < cap:
            return False
        self._executive_route_stall_bucket.reset()
        self.active_frontier = None
        req_replan = getattr(self, "request_replan", None)
        if callable(req_replan):
            req_replan(reason="executive_route_stall_refresh")
        publish = getattr(self, "publish_status", None)
        if callable(publish):
            publish(
                "executive_route_stall_refreshed",
                mode=mode,
                route_id=route_id,
                now_wall=round(float(now_wall), 3),
            )
        return True

    def _check_portal_auth_return_stall(self, now_sim, now_wall):
        """Bound doorway-authentication return stalls using a leaky bucket."""
        cap = float(getattr(self, "portal_auth_return_stall_cap_seconds", 35.0) or 0.0)
        if cap <= 0.0:
            return False
        active_auth = getattr(self, "active_portal_authentication", None)
        branch = active_auth() if callable(active_auth) else None
        if branch is None or getattr(branch, "state", None) != "returning":
            self._executive_auth_return_branch_key = None
            self._executive_auth_return_bucket.reset()
            return False

        key = (int(getattr(branch, "node_id", 0)), int(getattr(branch, "branch_id", 0)))
        if key != self._executive_auth_return_branch_key:
            self._executive_auth_return_branch_key = key
            self._executive_auth_return_bucket.limit_seconds = cap
            self._executive_auth_return_bucket.reset()

        pose_msg = getattr(self, "pose_odom", None)
        pose_xy = None if pose_msg is None else (getattr(pose_msg, "x", None), getattr(pose_msg, "y", None))
        yaw = None if pose_msg is None else getattr(pose_msg, "theta", None)
        if yaw is None and pose_msg is not None:
            yaw = getattr(pose_msg, "yaw", None)

        if self._executive_auth_return_bucket.update(
            fault_active=True,
            now=now_wall,
            pose_xy=pose_xy,
            yaw=yaw,
        ):
            if not getattr(branch, "return_recovery_final_blocked", False):
                branch.return_recovery_final_blocked = True
                if not getattr(branch, "failure_reason", None):
                    branch.failure_reason = "executive_auth_return_stall_cap"
                publish = getattr(self, "publish_status", None)
                if callable(publish):
                    publish(
                        "executive_auth_return_stall_capped",
                        node_id=key[0],
                        branch_id=key[1],
                        cap_seconds=round(cap, 1),
                    )
                return True
        return False


__all__ = [
    "MODE_TARGET_FOLLOW",
    "MODE_PORTAL_SURVEY",
    "MODE_PORTAL_TRANSIT",
    "MODE_PLACE_EXPLORE",
    "MODE_RECOVERY",
    "MODE_IDLE",
    "LeakyBucket",
    "ActiveLease",
    "reconcile_dfs_with_physical_place",
    "revoke_stale_transactions",
    "GlobalFrontierExecutiveArbiterMixin",
]
