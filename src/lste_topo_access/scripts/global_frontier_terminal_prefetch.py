"""Terminal-time policy for precomputed frontier successors.

The policy currently invalidates cached successors. The implementation stays
isolated so a future safe handoff cannot obscure the terminal transaction.
"""

import rospy


class GlobalFrontierTerminalPrefetchMixin:
    """Discard a stale successor hint before planning from fresh map evidence."""

    def promote_prefetched_terminal(self, _terminal):
        """Discard a stale endpoint hint and require a fresh place decision.

        The final scan at an endpoint is exactly when online SLAM changes the
        local frontier graph. Directly promoting a branch scored before that
        scan allowed one physical room to reactivate itself before the place
        lifecycle could freeze it. A terminal is therefore a transaction
        boundary: the next timer builds one current snapshot and decides
        between an unseen local branch and an explicit doorway egress.
        """
        if self.prefetched_frontier is None or self.map_msg is None:
            return False
        _row, _col, x, y = self.prefetched_frontier
        b2_on = getattr(self, "newgen_b2", __import__("os").getenv("LSTE_NEWGEN_B2", "1") == "1")
        owns_auth = getattr(self, "portal_authentication_owns_navigation", None)
        tx = getattr(self, "portal_transaction", None)
        src_place = getattr(self, "prefetched_place_id", None)
        cur_place = getattr(self, "current_physical_place_id", None)
        src_epoch = getattr(self, "prefetched_map_epoch", None)
        cur_epoch = getattr(self, "last_map_epoch", None)
        epoch_ok = (
            src_epoch is None or cur_epoch is None
            or abs(int(cur_epoch) - int(src_epoch)) <= 12
        )
        src_route = getattr(self, "prefetched_source_route_id", None)
        active_route = int(getattr(self, "active_route_id", 0) or 0)
        route_ok = src_route is None or int(src_route) == active_route
        if (
            b2_on
            and str(getattr(self, "active_route_kind", "frontier_endpoint")) == "frontier_endpoint"
            and not bool(callable(owns_auth) and owns_auth())
            and not bool(tx is not None and getattr(tx, "active", False))
            and not bool(getattr(self, "target_region_claim_active", False))
            and getattr(self, "prefetched_branch_id", None) is None
            and src_place is not None and src_place == cur_place
            and epoch_ok and route_ok
        ):
            self.publish_status(
                "newgen_b2_prefetch_retained",
                route_id=active_route,
                b_place_id=cur_place,
                b_map_epoch=cur_epoch,
                b_source_epoch=src_epoch,
                b_pending_goal=[round(float(x), 3), round(float(y), 3)],
            )
            return False
        self.publish_status(
            "frontier_prefetch_discarded",
            reason="terminal_requires_fresh_observation_place_decision",
            pending_goal=[round(float(x), 3), round(float(y), 3)],
        )
        self.clear_prefetched_frontier()
        rospy.loginfo(
            "Global frontier discarded terminal prefetch map=(%.2f,%.2f); "
            "replanning from current observation-place state",
            x,
            y,
        )
        return False
