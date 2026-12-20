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


if __name__ == "__main__":
    root = sys.argv[1]
    print(json.dumps({"103800": direction(root), "084008": stale(root),
                      "000917": idle(root, "000917"), "011015": idle(root, "011015")}))
