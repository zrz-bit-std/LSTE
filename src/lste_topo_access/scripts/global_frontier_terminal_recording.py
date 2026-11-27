"""Place-memory facts committed after a verified route terminal."""


def resolve_portal_authentication_entering_terminal(owner, auth, pose_xy):
    """Advance doorway entry on terminal or record a completed entry approach."""
    if auth is None or getattr(auth, "state", None) != "entering":
        return
    auth.update_entry(pose_xy)
    if auth.state == "inside":
        auth.entry_approach_goal_odom = None
        auth.last_completed_entry_approach_odom = None
        owner.active_portal_authentication_entry_approach = False
        return
    if getattr(owner, "active_portal_authentication_entry_approach", False):
        completed_approach = (
            getattr(auth, "entry_approach_goal_odom", None)
            or pose_xy
        )
        if completed_approach is not None:
            try:
                auth.last_completed_entry_approach_odom = (
                    float(completed_approach[0]),
                    float(completed_approach[1]),
                )
            except (IndexError, TypeError, ValueError):
                pass
        owner.active_portal_authentication_entry_approach = False
        auth.entry_approach_goal_odom = None
        publish = getattr(owner, "publish_status", None)
        if callable(publish):
            publish(
                "portal_authentication_entry_approach_terminal",
                node_id=int(auth.node_id),
                branch_id=int(auth.branch_id),
                pose=None if pose_xy is None else list(pose_xy),
            )
    else:
        auth.request_failure_return(
            "entry_terminal_before_fully_inside",
            pose_xy=pose_xy,
        )


class GlobalFrontierTerminalRecordingMixin:
    """Record the terminal outcome without choosing its successor route."""

    def record_execution_terminal(self, completed):
        """Record observation and place-crossing facts for a verified terminal."""
        self.active_terminal_received = True
        auth_phase = str(getattr(
            self, "active_portal_authentication_phase", "") or ""
        )
        if auth_phase == "entering":
            auth = getattr(self, "active_portal_authentication", lambda: None)()
            pose = getattr(self, "pose_odom", None)
            pose_xy = None if pose is None else (float(pose.x), float(pose.y))
            resolve_portal_authentication_entering_terminal(self, auth, pose_xy)
        portal_gate_xy = getattr(self, "active_portal_gate_xy", None)
        place_hops = getattr(self, "active_place_hops", None)
        crosses_place_boundary = False
        boundary_check = getattr(self, "route_crosses_place_boundary", None)
        if boundary_check is not None:
            crosses_place_boundary = bool(boundary_check(place_hops))
        transaction = getattr(self, "portal_transaction", None)
        if (
            completed is not None
            and self.active_route_kind != "portal_transition"
            and transaction is not None
            and transaction.active
            and str(transaction.state) == "crossing_verified"
        ):
            # The route kind can change before the terminal is recorded.  A
            # physically verified crossing still belongs to the transaction;
            # do not drop its arrival silently.
            self.publish_status(
                "portal_arrival_record_skipped",
                route_kind=str(self.active_route_kind),
                transaction_route_id=int(
                    transaction.snapshot().route_id or 0
                ),
                reason="route_kind_changed_before_terminal",
            )
            resolve = getattr(
                self, "resolve_verified_portal_crossing", None
            )
            if callable(resolve):
                resolve()
        if completed is not None and self.active_route_kind == "portal_transition":
            self.record_portal_place_arrival(completed)
        elif (
            completed is not None
            and crosses_place_boundary
            and portal_gate_xy is not None
            and self.active_route_kind != "local_egress"
            and self.active_frontier_region_id is not None
        ):
            entry = self.region_memory.record_entry_portal(
                self.active_frontier_region_id,
                portal_gate_xy,
                (float(completed[2]), float(completed[3])),
                physical_gate_xy=getattr(
                    self, "active_portal_gate_odom_xy", None,
                ),
                physical_inside_xy=(
                    None
                    if getattr(self, "pose_odom", None) is None
                    else (
                        float(self.pose_odom.x),
                        float(self.pose_odom.y),
                    )
                ),
                source_place_id=getattr(
                    getattr(self, "place_departure", None),
                    "region_id",
                    None,
                ),
            )
            if entry is not None:
                self.publish_status(
                    "frontier_region_portal_entry_recorded",
                    route_id=int(self.active_route_id),
                    region_id=int(self.active_frontier_region_id),
                    route_kind=str(self.active_route_kind),
                    place_graph_hops=int(place_hops),
                    gate=[
                        round(float(portal_gate_xy[0]), 3),
                        round(float(portal_gate_xy[1]), 3),
                    ],
                    inside=[
                        round(float(completed[2]), 3),
                        round(float(completed[3]), 3),
                    ],
                )
        if completed is not None and self.active_route_kind == "local_egress":
            if self.active_local_egress_resumes_portal:
                retry = self.pending_portal_retry
                self.publish_status(
                    "portal_transition_egress_completed",
                    route_id=int(self.active_route_id),
                    recovery_goal=[
                        round(float(completed[2]), 3),
                        round(float(completed[3]), 3),
                    ],
                    retry_goal=(
                        None if retry is None else [
                            round(float(retry.goal_xy[0]), 3),
                            round(float(retry.goal_xy[1]), 3),
                        ]
                    ),
                )
            else:
                self.local_egress_place_lease.complete()
                self.publish_status(
                    "local_egress_completed",
                    route_id=int(self.active_route_id),
                    recovery_goal=[
                        round(float(completed[2]), 3),
                        round(float(completed[3]), 3),
                    ],
                    source_region_id=self.local_egress_place_lease.source_region_id,
                )
        if (
            completed is not None
            and not auth_phase
            and self.active_route_kind not in (
                "portal_transition", "local_egress",
            )
        ):
            self.close_stagnant_place_after_terminal(completed)
            physical_xy = (
                None
                if getattr(self, "pose_odom", None) is None
                else (float(self.pose_odom.x), float(self.pose_odom.y))
            )
            observed_region = self.mark_frontier_observed(
                completed[2],
                completed[3],
                component=self.active_frontier_component,
                region_id=self.active_frontier_region_id,
                physical_xy=physical_xy,
            )
            self.remember_completed_observation_source(observed_region)
        if self.place_departure.active:
            self.publish_status(
                "frontier_place_departure_terminal_pending",
                region_id=int(self.place_departure.region_id),
                route_id=int(self.active_route_id),
                departure_basis=self.place_departure.basis,
                source=[
                    round(float(self.place_departure.anchor_map[0]), 3),
                    round(float(self.place_departure.anchor_map[1]), 3),
                ],
            )
