"""Replay selected 20261210 actuator/idle episodes. Usage: path to navigation/logs."""
import collections
import json
import sys
from pathlib import Path
from types import SimpleNamespace as NS
from test_newgen_mux import fixture, replay
from newgen_successor import Successor


def records(root, suffix):
    log = next(Path(root).glob("*" + suffix + "/*_navigation_metrics.log"))
    for line in log.open("rb"):
        event = line.partition(b" event=")[2].partition(b" ")[0]
        if event in (b"sample", b"global_frontier_event"):
            yield event, json.loads(line.partition(b" data=")[2])


def direction(root):
    for _, s in records(root, "103800"):
        m = s.get("cmd_vel_mux", {})
        if not (s.get("teb_bridge_active_intent_source") == "target_parallax"
                and m.get("filter_reason") == "target_visual_align_centered"
                and abs(m["input"]["angular_z"]) > .9 and m["input"]["linear_x"] < 0):
            continue
        data = dict(m["command_identity"], **m["input"], event="teb_command",
                    active_intent_source=s["teb_bridge_active_intent_source"])
        old = fixture()
        old.parallax_direction = False
        before = replay(old, data)["output_command"]
        after = replay(fixture(), data)["output_command"]
        assert before.angular.z == after.linear.x == 0.
        assert after.angular.z == data["angular_z"]
        return (before.angular.z, after.angular.z)
    raise RuntimeError("no parallax sample")


def stale(root):
    node = fixture()
    for _, s in records(root, "084008"):
        m = s.get("cmd_vel_mux") or {}
        identity = m.get("command_identity") or {}
        if m.get("block_reason") == "stale_command_transaction" and identity.get("active_action_route_id") == 26:
            # Sampled log omits the previous sequence. Inject the recorded
            # packet twice against a watermark at that same sequence.
            node.teb_contract_last_transaction_id = identity["transaction_id"]
            node.teb_contract_last_sequence = identity["command_sequence"]
            for _ in range(2):
                result = replay(node, dict(identity, **m["input"], event="teb_command"))
                assert not result["active"] and result["output_command"].angular.z == 0
            return result["block_reason"]
    raise RuntimeError("no stale command")


def idle(root, suffix):
    w = Successor()
    m = NS(target_terminal_observation_bridge_ready=lambda: True,
           latest_state_msg=NS(state=0), frontier_replan_pending_id=0,
           latest_global_frontier_goal=None)
    counts = collections.Counter()
    for event, s in records(root, suffix):
        if event == b"global_frontier_event":
            w.observe_frontier(dict(s, event=s["frontier_event"]))
            continue
        m.latest_state_msg.state = 2 if str(s.get("state")).split(":")[0].lower() in ("2", "locked") else 0
        m.target_track_id = s.get("target_track_id") or ("locked" if m.latest_state_msg.state == 2 else "")
        w.bridge = dict(active=s.get("teb_bridge_active"))
        why, provider = w.classify(m)
        if why:
            counts[why] += 1
    return dict(counts)


def audit_071312(root):
    from newgen_a6_events import TargetSemanticEventTracker
    log = next(Path(root).glob("*071312/*_navigation_metrics.log"))
    events = []
    tracker = TargetSemanticEventTracker()
    mgr = NS(
        newgen_a6=True,
        newgen_a6_find_only=False,
        current_task_id="yellow_cup",
        latest_task=NS(target_name="yellow cup"),
        target_track_id="",
        target_track_label="yellow cup",
        target_follow_min_score=0.2,
        target_done_max_detection_age=1.0,
        target_candidate_hits=0,
        target_completed_segments=0,
        target_approach_track_id="",
        target_last_heading_source_stamp=None,
        latest_pose=NS(x=0.0, y=0.0, theta=0.0),
        depth_image=None,
        depth_stamp=None,
        camera_info=None,
        task_done_published=False,
        publish_goal_arbitration=lambda name, **kw: events.append((name, kw)),
    )
    unmatched_last_2s = 0
    matched_last_2s = 0
    task_done_t = None
    eval_frames = []
    for line in log.open("rb"):
        ev = line.partition(b" event=")[2].partition(b" ")[0]
        if ev == b"task_done":
            d = json.loads(line.partition(b" data=")[2])
            if d.get("value") is True and task_done_t is None:
                task_done_t = float(d.get("ros_time", 0.0))
        elif ev == b"target_eval_detection_frame":
            d = json.loads(line.partition(b" data=")[2])
            eval_frames.append(d)
        elif ev == b"goal_arbitration":
            d = json.loads(line.partition(b" data=")[2])
            ge = d.get("goal_event")
            t = float(d.get("ros_time", 0.0))
            if ge == "target_track_started":
                mgr.target_track_id = str(d.get("target_track_id") or "")
                box = d.get("box") or [0.02, 0.02]
                ctr = d.get("center") or [0.5, 0.5]
                det = NS(label=d.get("label", "yellow cup"), score=float(d.get("score", 0.3)),
                         cx=ctr[0], cy=ctr[1], w=box[0], h=box[1])
                msg = NS(task_id="yellow_cup", header=NS(seq=1, stamp=NS(secs=int(t), nsecs=int((t%1)*1e9))))
                tracker.on_detection(mgr, msg, det, t, t, ray=None, origin_from_tf=False)
            elif ge == "target_follow_confirmed":
                mgr.target_candidate_hits = int(d.get("hits") or 0)
                tracker.on_locked(mgr, source="follow_confirmed", now=t)
            elif ge == "target_task_completed":
                mgr.task_done_published = True
                tracker.maybe_record_reached(mgr, t, close_box=True, completion_evidence=str(d.get("completion_evidence") or ""))
    if task_done_t is not None:
        for f in eval_frames:
            ft = float(f.get("ros_time", 0.0))
            has_cand = bool(f.get("best_candidate")) or int(f.get("target_candidate_count", 0) or 0) > 0
            if task_done_t - 2.0 <= ft <= task_done_t and has_cand:
                if f.get("matched"):
                    matched_last_2s += 1
                else:
                    unmatched_last_2s += 1
    names = [n for n, _ in events]
    assert "target_semantic_detected" in names
    assert "target_semantic_locked" in names
    assert "found_verified" not in names, "071312 lacks multiview/depth proof and must not verify"
    assert "target_semantic_reached" not in names, "unverified task_done must not emit REACHED"
    assert unmatched_last_2s >= 10 and matched_last_2s == 0, (unmatched_last_2s, matched_last_2s)
    return {
        "events": names,
        "verified": tracker.verified_emitted,
        "reached": tracker.reached_emitted,
        "unmatched_last_2s": unmatched_last_2s,
        "matched_last_2s": matched_last_2s,
    }


if __name__ == "__main__":
    root = sys.argv[1]
    print(json.dumps({"103800": direction(root), "084008": stale(root),
                      "000917": idle(root, "000917"), "011015": idle(root, "011015"),
                      "071312": audit_071312(root)}))
