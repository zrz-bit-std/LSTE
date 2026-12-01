#!/usr/bin/env python3
"""Regression tests for direct high-confidence target locking in StateNode."""

import ast
import collections
from dataclasses import dataclass
from pathlib import Path
import types
import unittest


STATE_PASS = 0
STATE_SUSPICIOUS = 1
STATE_LOCKED = 2


@dataclass
class ScoreSample:
    stamp: float
    s_total: float
    s_target: float
    s_env: float
    s_ctx: float
    detected: bool


def load_lock_methods():
    source = Path(__file__).resolve().parents[1] / "scripts/lste_state_node.py"
    tree = ast.parse(source.read_text(encoding="utf-8"), filename=str(source))
    cls = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == "StateNode"
    )
    wanted = {
        "_sample_supports_lock_enter",
        "_sample_supports_lock_exit",
        "handle_locked",
    }
    methods = [
        node for node in cls.body
        if isinstance(node, ast.FunctionDef) and node.name in wanted
    ]
    namespace = {"ScoreSample": ScoreSample, "STATE_LOCKED": STATE_LOCKED}
    exec(compile(ast.Module(body=methods, type_ignores=[]), str(source), "exec"), namespace)
    return {name: namespace[name] for name in wanted}


METHODS = load_lock_methods()


class DirectTargetLockTest(unittest.TestCase):
    def make_node(self):
        node = types.SimpleNamespace(
            current_state=STATE_PASS,
            locked_unstable_count=0,
            lock_enter_total=0.58,
            lock_enter_target=0.20,
            lock_direct_target_enter=0.65,
            lock_enter_frames=10,
            lock_enter_min_hits=3,
            lock_exit_total=0.55,
            lock_exit_target=0.18,
            lock_direct_target_exit=0.50,
            lock_exit_unstable=15,
            lock_samples=collections.deque(maxlen=10),
        )
        for name, fn in METHODS.items():
            setattr(node, name, types.MethodType(fn, node))
        return node

    def test_three_high_target_frames_lock_despite_low_total(self):
        node = self.make_node()
        targets = [0.0, 0.72, 0.0, 0.25, 0.36, 0.90, 0.38, 0.44, 0.78, 0.0]
        locked_at = None
        for i, st in enumerate(targets):
            s = ScoreSample(float(i), 0.36 if st > 0 else 0.0, st, 0.01, 0.35, st > 0)
            node.lock_samples.append(s)
            if node.handle_locked(s) and locked_at is None:
                locked_at = i
        self.assertEqual(locked_at, 9)

    def test_single_high_target_frame_does_not_lock(self):
        node = self.make_node()
        for i in range(10):
            st = 0.90 if i == 5 else 0.30
            s = ScoreSample(float(i), 0.36, st, 0.01, 0.35, True)
            node.lock_samples.append(s)
            self.assertFalse(node.handle_locked(s))

    def test_low_target_and_low_total_never_locks(self):
        node = self.make_node()
        for i in range(10):
            s = ScoreSample(float(i), 0.36, 0.35, 0.01, 0.35, True)
            node.lock_samples.append(s)
            self.assertFalse(node.handle_locked(s))

    def test_legacy_total_and_target_gate_still_locks_and_stays_locked(self):
        node = self.make_node()
        for i in range(10):
            s = ScoreSample(float(i), 0.60, 0.25, 0.50, 0.70, True)
            node.lock_samples.append(s)
        self.assertTrue(node.handle_locked(node.lock_samples[-1]))
        node.current_state = STATE_LOCKED
        self.assertTrue(node.handle_locked(ScoreSample(10.0, 0.30, 0.55, 0.0, 0.0, True)))
        self.assertEqual(node.locked_unstable_count, 0)


if __name__ == "__main__":
    unittest.main()
