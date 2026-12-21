#!/usr/bin/env python3
"""LSTE cut50try Unified Single-Process Navigator (20 Hz deterministic tick).

Replaces 5 chained ROS nodes (global_frontier, goal_manager, teb_goal_bridge,
score_node, state_node) with one cohesive process while publishing lightweight
referee-compatible topics so unmodified evaluation scripts judge legacy vs slim
on the exact same ruler.
"""

import json
import math
import os
import sys
import threading
from typing import Optional, Tuple

import actionlib
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from image_geometry import PinholeCameraModel
from lste_msgs.msg import LsteDetections, LsteScores, LsteState, LsteTask
from lste_topo_access.msg import PersistentGoalCommand
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.srv import GetPlan
from sensor_msgs.msg import CameraInfo, LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from slim.slim_config import SlimConfig, load_from_ros_params
from slim.slim_execution import SlimExecutionController
from slim.slim_geometry import (
    MapGrid,
    angle_delta,
    project_pixel_to_world_ray,
    quat_from_yaw,
    rot_matrix_from_quat,
    yaw_from_quat,
)
from slim.slim_gp_portals import PolarGaussianProcess
from slim.slim_scheduler import ActionCandidate, BoundedNavfnValidator, SlimScheduler
from slim.slim_target_tracker import DetectionItem, TargetTracker
from slim.slim_topo_graph import TaskSemantics, TopoGraph


class SlimNavigatorNode:
    """Thin ROS wrapper composing the 6 pure-Python slim kernel modules."""

    def __init__(self) -> None:
        ws = os.environ.get("LSTE_WS", os.path.abspath(os.path.join(_SCRIPT_DIR, "../../..")))
        default_yaml = os.path.join(ws, "scripts/config/slim_defaults.yaml")
        self.cfg: SlimConfig = load_from_ros_params(default_yaml=default_yaml)

        self._lock = threading.Lock()
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(15.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.camera_model = PinholeCameraModel()
        self.camera_info: Optional[CameraInfo] = None
        self.camera_frame: Optional[str] = None
        self.latest_map: Optional[MapGrid] = None
        self.map_epoch: int = 0
        self.latest_scan: Optional[LaserScan] = None
        self.latest_odom: Optional[Odometry] = None
        self.semantics: Optional[TaskSemantics] = None
        self.task_id: str = ""
        self._pending_det: Optional[LsteDetections] = None

        self.gp = PolarGaussianProcess(bins=self.cfg.gp_angle_bins, length_scale=self.cfg.gp_length_scale)
        self.topo = TopoGraph(self.cfg)
        self.tracker = TargetTracker(self.cfg)
        self.validator = BoundedNavfnValidator(make_plan_fn=self._call_navfn_make_plan)
        self.scheduler = SlimScheduler(self.cfg, validator=self.validator)
        self.executor = SlimExecutionController(
            self.cfg,
            dispatch_fn=self._dispatch_to_move_base,
            clear_costmaps_fn=self._clear_costmaps,
        )

        self.move_base_client = actionlib.SimpleActionClient("/move_base", MoveBaseAction)
        self._make_plan_srv = rospy.ServiceProxy("/move_base/NavfnROS/make_plan", GetPlan)
        self._clear_costmaps_srv = rospy.ServiceProxy("/move_base/clear_costmaps", Empty)

        # Core slim control publishers
        self.pub_mission_cmd = rospy.Publisher(
            "/lste/persistent_execution/mission_command", PersistentGoalCommand, queue_size=5, latch=True
        )
        self.pub_motion_intent = rospy.Publisher(
            "/lste/slim/motion_intent", String, queue_size=5, latch=True
        )

        # Unmodified external referee compatibility publishers
        self.pub_task_done = rospy.Publisher("/lste/task_done", Bool, queue_size=1, latch=True)
        self.pub_final_goal = rospy.Publisher("/lste/final_goal", PoseStamped, queue_size=5, latch=True)
        self.pub_scores = rospy.Publisher("/lste/scores", LsteScores, queue_size=5)
        self.pub_state = rospy.Publisher("/lste/state", LsteState, queue_size=5, latch=True)
        self.pub_goal_arb = rospy.Publisher("/lste/goal_arbitration", String, queue_size=20)
        self.pub_task_done.publish(Bool(data=False))

        # Sensor & task subscribers
        rospy.Subscriber("/lste/task", LsteTask, self._on_task, queue_size=1)
        rospy.Subscriber("/lste/detections", LsteDetections, self._on_detections, queue_size=1)
        rospy.Subscriber("/map", OccupancyGrid, self._on_map, queue_size=1)
        rospy.Subscriber("/pro3/rlscan", LaserScan, self._on_scan, queue_size=1)
        rospy.Subscriber("/pro3/wheel_odom", Odometry, self._on_odom, queue_size=1)
        rospy.Subscriber("/kinect/hd/camera_info", CameraInfo, self._on_cam_info, queue_size=1)

        self._last_topo_update = 0.0
        self._last_goal_keepalive = 0.0
        self._last_score_pub = 0.0
        self._done_published = False
        rospy.on_shutdown(self.validator.shutdown)
        rospy.loginfo("lste_slim_navigator initialized (%d params)", SlimConfig.field_count())

    # --- Sensor Callbacks (lightweight capture only; logic runs on single 20 Hz tick) ---

    def _on_task(self, msg: LsteTask) -> None:
        sem = TaskSemantics.from_fields(
            task_id=msg.task_id,
            target_name=msg.target_name,
            target_attributes=list(msg.target_attributes),
            obj_key_objects=list(msg.obj_key_objects),
            env_related_structures=list(msg.env_related_structures),
            obj_negative_clues=list(msg.obj_negative_clues),
            ctx_left=msg.ctx_left,
            ctx_right=msg.ctx_right,
        )
        with self._lock:
            self.semantics = sem
            self.task_id = msg.task_id
            self.topo.set_semantics(sem)

    def _on_detections(self, msg: LsteDetections) -> None:
        with self._lock:
            self._pending_det = msg

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.map_epoch += 1
        grid = MapGrid.from_ros_msg(msg, epoch=self.map_epoch)
        with self._lock:
            self.latest_map = grid

    def _on_scan(self, msg: LaserScan) -> None:
        with self._lock:
            self.latest_scan = msg

    def _on_odom(self, msg: Odometry) -> None:
        with self._lock:
            self.latest_odom = msg

    def _on_cam_info(self, msg: CameraInfo) -> None:
        if self.camera_info is None:
            self.camera_model.fromCameraInfo(msg)
            self.camera_info = msg
            self.camera_frame = msg.header.frame_id

    # --- TF & move_base Helpers ---

    def _lookup_pose(self, target_frame: str, source_frame: str, stamp=None) -> Optional[Tuple[float, float, float]]:
        try:
            ts = stamp if stamp is not None else rospy.Time(0)
            tf = self.tf_buffer.lookup_transform(target_frame, source_frame, ts, rospy.Duration(0.03))
            tr = tf.transform.translation
            rt = tf.transform.rotation
            return float(tr.x), float(tr.y), yaw_from_quat(rt.x, rt.y, rt.z, rt.w)
        except Exception:
            return None

    def _project_det_ray_odom(self, det: DetectionItem, stamp_sec: float):
        if self.camera_info is None or not self.camera_frame:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(
                "odom", self.camera_frame, rospy.Time.from_sec(stamp_sec), rospy.Duration(0.04)
            )
        except Exception:
            return None
        rt = tf.transform.rotation
        tr = tf.transform.translation
        rot = rot_matrix_from_quat(rt.x, rt.y, rt.z, rt.w)
        return project_pixel_to_world_ray(
            det.cx, det.cy,
            int(self.camera_info.width), int(self.camera_info.height),
            float(self.camera_model.fx()), float(self.camera_model.fy()),
            float(self.camera_model.cx()), float(self.camera_model.cy()),
            rot, (float(tr.x), float(tr.y), float(tr.z)),
        )

    def _odom_to_map(self, xy_odom: Tuple[float, float]) -> Optional[Tuple[float, float]]:
        try:
            tf = self.tf_buffer.lookup_transform("map", "odom", rospy.Time(0), rospy.Duration(0.03))
            tr = tf.transform.translation
            rt = tf.transform.rotation
            yaw = yaw_from_quat(rt.x, rt.y, rt.z, rt.w)
            cy, sy = math.cos(yaw), math.sin(yaw)
            return (
                tr.x + cy * xy_odom[0] - sy * xy_odom[1],
                tr.y + sy * xy_odom[0] + cy * xy_odom[1],
            )
        except Exception:
            return None

    def _scan_range_at_bearing_map(self, scan: Optional[LaserScan], bearing_map: float) -> Optional[float]:
        if scan is None or not scan.ranges:
            return None
        pose = self._lookup_pose("map", scan.header.frame_id or "base_footprint")
        if pose is None:
            return None
        rel = angle_delta(bearing_map, pose[2])
        inc = scan.angle_increment
        if inc <= 0.0:
            return None
        idx = int(round((rel - scan.angle_min) / inc))
        if idx < 0 or idx >= len(scan.ranges):
            return None
        vals = [
            float(scan.ranges[k])
            for k in range(max(0, idx - 2), min(len(scan.ranges), idx + 3))
            if math.isfinite(scan.ranges[k]) and scan.range_min < scan.ranges[k] < scan.range_max
        ]
        return float(np.median(vals)) if vals else None

    def _call_navfn_make_plan(
        self, start_xy: Tuple[float, float], goal_xy: Tuple[float, float]
    ) -> Optional[Tuple[float, float]]:
        s = self._make_pose_stamped(start_xy, 0.0)
        g = self._make_pose_stamped(goal_xy, 0.0)
        resp = self._make_plan_srv(start=s, goal=g, tolerance=0.25)
        poses = resp.plan.poses
        if not poses:
            return None
        length = 0.0
        for a, b in zip(poses[:-1], poses[1:]):
            length += math.hypot(
                b.pose.position.x - a.pose.position.x,
                b.pose.position.y - a.pose.position.y,
            )
        look_idx = min(len(poses) - 1, max(1, min(6, len(poses) - 1)))
        lp = poses[look_idx].pose.position
        heading = math.atan2(lp.y - start_xy[1], lp.x - start_xy[0])
        return length, heading

    def _clear_costmaps(self) -> None:
        self._clear_costmaps_srv()

    @staticmethod
    def _make_pose_stamped(xy: Tuple[float, float], yaw: float) -> PoseStamped:
        ps = PoseStamped()
        ps.header.frame_id = "map"
        ps.header.stamp = rospy.Time.now()
        ps.pose.position.x = float(xy[0])
        ps.pose.position.y = float(xy[1])
        qx, qy, qz, qw = quat_from_yaw(yaw)
        ps.pose.orientation.x = qx
        ps.pose.orientation.y = qy
        ps.pose.orientation.z = qz
        ps.pose.orientation.w = qw
        return ps

    def _dispatch_to_move_base(self, seq_id: int, cand: ActionCandidate, map_epoch: int) -> None:
        ps = self._make_pose_stamped(cand.goal_xy, cand.goal_yaw)
        cmd = PersistentGoalCommand()
        cmd.transaction_id = int(seq_id)
        cmd.kind = PersistentGoalCommand.KIND_MISSION
        cmd.route_id = int(seq_id)
        cmd.graph_transaction_id = int(seq_id)
        cmd.action_generation = int(seq_id)
        cmd.map_epoch = int(map_epoch)
        cmd.lifecycle_transaction_id = f"slim_{seq_id}"
        cmd.route_kind = cand.kind
        cmd.mission_route_kind = cand.kind
        cmd.graph_action = cand.kind
        cmd.goal = ps
        self.pub_mission_cmd.publish(cmd)
        self.pub_final_goal.publish(ps)

        mb_goal = MoveBaseGoal()
        mb_goal.target_pose = ps
        self.move_base_client.send_goal(mb_goal)

    # --- Deterministic 20 Hz Main Tick ---

    def tick(self) -> None:
        now = rospy.Time.now().to_sec()
        if now <= 0.0:
            return
        with self._lock:
            grid = self.latest_map
            scan = self.latest_scan
            det_msg = self._pending_det
            self._pending_det = None
            sem = self.semantics

        robot_pose = self._lookup_pose("map", "base_footprint")
        if grid is None or robot_pose is None:
            return
        rx, ry, ryaw = robot_pose

        # 1. Process newest visual detections (Target Hypothesis + Anti-Bleed Room Semantics).
        if det_msg is not None:
            t_dets = [DetectionItem(d.label, d.score, d.cx, d.cy, d.w, d.h) for d in det_msg.target_dets]
            e_dets = [DetectionItem(d.label, d.score, d.cx, d.cy, d.w, d.h) for d in det_msg.env_dets]
            det_stamp = det_msg.header.stamp.to_sec() if det_msg.header.stamp.to_sec() > 0 else now
            self.tracker.ingest_frame(
                det_stamp=det_stamp,
                now=now,
                target_dets=t_dets,
                env_dets=e_dets,
                sem=sem,
                ray_projector_odom=self._project_det_ray_odom,
                odom_to_map=self._odom_to_map,
                robot_map_xy=(rx, ry),
                robot_map_yaw=ryaw,
                scan_range_at_bearing=lambda b: self._scan_range_at_bearing_map(scan, b),
            )
            cam_pose = self._lookup_pose("map", self.camera_frame or "base_footprint")
            cam_yaw = cam_pose[2] if cam_pose is not None else ryaw
            self.topo.ingest_env_detections([d.label for d in e_dets], (rx, ry), cam_yaw)
            # Project high-confidence env objects onto 2D map semantic landmark field.
            for ed in e_dets:
                if ed.score < 0.28:
                    continue
                ray_o = self._project_det_ray_odom(ed, det_stamp)
                if ray_o is None:
                    continue
                om = self._odom_to_map(ray_o[0])
                tm = self._odom_to_map((ray_o[0][0] + ray_o[1][0], ray_o[0][1] + ray_o[1][1]))
                if om is None or tm is None:
                    continue
                b_ang = math.atan2(tm[1] - om[1], tm[0] - om[0])
                rng = self._scan_range_at_bearing_map(scan, b_ang)
                dist = min(4.5, max(1.0, rng)) if rng is not None else 2.8
                self.topo.record_semantic_landmark(ed.label, (om[0] + dist * math.cos(b_ang), om[1] + dist * math.sin(b_ang)))
            self._publish_referee_scores_and_state(now)

        # Drain A6 sidecar events to /lste/goal_arbitration.
        while self.tracker.pending_events:
            ev = self.tracker.pending_events.pop(0)
            self.pub_goal_arb.publish(String(data=json.dumps(ev)))

        # 2. Immediate stop on confirmed task completion.
        if self.tracker.is_done():
            if not self._done_published:
                self._done_published = True
                self.pub_task_done.publish(Bool(data=True))
                self._publish_referee_scores_and_state(now)
                self.move_base_client.cancel_all_goals()
                rospy.loginfo("lste_slim_navigator: TARGET CONFIRMED -> task_done=true")
            self._publish_motion_intent(rx, ry, ryaw, done=True)
            return

        # 3. Periodic GP + Streaming Place-Portal topology refresh (~5 Hz).
        if (now - self._last_topo_update) >= 0.20:
            self._last_topo_update = now
            gp_props = []
            if scan is not None:
                scan_pose = self._lookup_pose("map", scan.header.frame_id or "base_footprint")
                syaw = scan_pose[2] if scan_pose is not None else ryaw
                gp_props = self.gp.propose(
                    scan.ranges, scan.angle_min, scan.angle_increment,
                    scan.range_min, scan.range_max, scan_yaw_world=syaw,
                    min_width=self.cfg.portal_width_min_m,
                )
            self.topo.update(grid, (rx, ry), ryaw, gp_props, now)

        # 4. Watchdog, B1/B2 Rolling Prefetch, Hot-Handoff, and Tier 1-3 Dispatch.
        self.executor.prune_blocked(now)
        wd_status = self.executor.tick_watchdog(
            (rx, ry), ryaw, grid.epoch, now, in_terminal_observe=self.tracker.reobserving
        )
        if wd_status == "failed":
            self.scheduler.clear_prefetch()
        if self.tracker.tick_reobserve_timeout(now):
            # Exited bounded 4.5s terminal stare without confirming -> block current vantage briefly & re-select.
            self.executor.block_point((rx, ry), now, ttl=25.0)
            self.scheduler.clear_prefetch()

        # Tier 1 preemption when target is located OR repeatedly/strongly sighted during exploration.
        wants_target_preempt = (
            self.tracker.estimate_map_xy is not None
            or self.tracker.sight_hits >= 2
            or self.tracker.last_score >= 0.35
        )
        if (
            self.executor.active is not None
            and self.executor.active.candidate.tier > 1
            and wants_target_preempt
        ):
            act_h = self.executor.active.candidate.initial_heading_rad
            act_rem = self.executor.remaining_distance((rx, ry))
            cand = self.scheduler.choose_action(
                grid, self.topo, self.tracker, (rx, ry), ryaw,
                self.executor.blocked_zones, now,
                active_heading=act_h, active_rem_m=act_rem,
            )
            if cand is not None and cand.tier == 1:
                self.executor.dispatch(cand, (rx, ry), ryaw, grid.epoch, now)
                self.scheduler.clear_prefetch()

        # B1/B2 prefetch & seamless hot-handoff before TEB terminal braking.
        if self.executor.active is not None:
            if self.executor.should_prefetch((rx, ry)):
                succ = self.scheduler.update_prefetch(
                    grid, self.topo, self.tracker, (rx, ry), ryaw,
                    self.executor.active.candidate.goal_xy, self.executor.blocked_zones, now,
                )
                if self.executor.can_hot_handoff(grid, (rx, ry), ryaw, succ):
                    self.executor.dispatch(succ, (rx, ry), ryaw, grid.epoch, now, is_hot_handoff=True)
                    self.scheduler.clear_prefetch()

            # Enter TERMINAL_ALIGN as soon as we reach the observation ring of a located target.
            if (
                self.tracker.is_within_observe_ring((rx, ry))
                and self.executor.active.candidate.kind in ("target_approach", "target_parallax")
            ):
                self.tracker.begin_terminal_reobserve(now)
                self.executor.clear_active()
            elif self.executor.active is not None and self.executor.check_arrival((rx, ry)):
                if self.executor.active.candidate.kind == "target_approach":
                    if self.tracker.last_box_max_dim >= self.cfg.done_min_box_size * 0.85 or self.tracker.last_seen_time < now - 1.5:
                        self.tracker.begin_terminal_reobserve(now)
                    self.executor.clear_active()
                elif self.executor.active.candidate.kind == "target_parallax":
                    self.tracker.parallax_attempts += 1
                    self.executor.clear_active()
                else:
                    if self.executor.active.candidate.kind == "portal_expand":
                        self.topo.mark_portal_arrived(self.executor.active.candidate.portal_id, (rx, ry), now)
                    self.executor.clear_active()

        # Dispatch next action immediately when idle.
        if self.executor.active is None and not self.tracker.reobserving:
            active_h = None
            active_rem = 0.0
            cand = self.scheduler.choose_action(
                grid, self.topo, self.tracker, (rx, ry), ryaw,
                self.executor.blocked_zones, now,
                active_heading=active_h, active_rem_m=active_rem,
            )
            if cand is not None:
                self.executor.dispatch(cand, (rx, ry), ryaw, grid.epoch, now)

        # Keepalive /lste/final_goal & /lste/scores for lste_health_audit freshness.
        if self.executor.active is not None and (now - self._last_goal_keepalive) >= 1.0:
            self._last_goal_keepalive = now
            act_c = self.executor.active.candidate
            self.pub_final_goal.publish(self._make_pose_stamped(act_c.goal_xy, act_c.goal_yaw))
        if (now - self._last_score_pub) >= 1.5:
            self._publish_referee_scores_and_state(now)

        self._publish_motion_intent(rx, ry, ryaw, done=False)

    def _publish_referee_scores_and_state(self, now: float) -> None:
        self._last_score_pub = now
        s = self.tracker.last_scores_summary
        sc = LsteScores()
        sc.header.stamp = rospy.Time.from_sec(now)
        sc.task_id = self.task_id
        sc.detected = bool(s["detected"] > 0.5)
        sc.s_target = float(s["s_target"])
        sc.s_env = float(self.topo.places[self.topo.current_place_id].semantic_score) if self.topo.current_place_id in self.topo.places else 0.0
        sc.s_ctx = float(s["s_ctx"])
        sc.s_total = float(s["s_total"])
        self.pub_scores.publish(sc)

        st = LsteState()
        st.header.stamp = rospy.Time.from_sec(now)
        st.task_id = self.task_id
        st.state = int(self.tracker.referee_state_code())
        st.subtype = "A" if st.state >= 1 else ""
        self.pub_state.publish(st)

    def _publish_motion_intent(self, rx: float, ry: float, ryaw: float, done: bool) -> None:
        phase = "DONE" if done else self.executor.motion_phase(self.tracker.reobserving)
        init_yaw = ryaw
        seq_id = 0
        if phase == "TERMINAL_ALIGN":
            tb = self.tracker.target_bearing_from((rx, ry))
            if tb is not None:
                init_yaw = tb
        elif self.executor.active is not None:
            init_yaw = self.executor.active.candidate.initial_heading_rad
            seq_id = self.executor.active.seq_id
        # B5 visibility-aware speed scaling: gently slow down while sighting small unlocated targets.
        speed_scale = 0.72 if (self.tracker.state == TargetTracker.STATE_SIGHTED) else 1.0
        payload = {
            "seq_id": seq_id,
            "phase": phase,
            "robot_yaw": round(ryaw, 4),
            "route_initial_yaw": round(init_yaw, 4),
            "target_box_cx": round(self.tracker.last_box_cx, 4),
            "speed_scale": speed_scale,
            "task_done": done,
        }
        self.pub_motion_intent.publish(String(data=json.dumps(payload)))

    def spin(self) -> None:
        rate = rospy.Rate(20.0)
        while not rospy.is_shutdown():
            try:
                self.tick()
            except Exception as exc:
                rospy.logerr_throttle(2.0, "lste_slim_navigator tick error: %s", exc)
            rate.sleep()


def main() -> None:
    rospy.init_node("lste_slim_navigator", anonymous=False)
    node = SlimNavigatorNode()
    node.spin()


if __name__ == "__main__":
    main()
