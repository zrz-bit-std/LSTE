#!/usr/bin/env python3
"""Equivalence and performance tests for vectorized inflate() and bfs()."""

import collections
from pathlib import Path
import sys
import time
import unittest

import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

import global_frontier_grid as grid  # noqa: E402


def naive_inflate(occupied, cells):
    inflated = occupied.copy()
    rows, cols = occupied.shape
    for dr in range(-cells, cells + 1):
        for dc in range(-cells, cells + 1):
            if dr * dr + dc * dc > cells * cells:
                continue
            srs, srp = max(0, -dr), min(rows, rows - dr)
            scs, scp = max(0, -dc), min(cols, cols - dc)
            trs, trp = max(0, dr), min(rows, rows + dr)
            tcs, tcp = max(0, dc), min(cols, cols + dc)
            inflated[trs:trp, tcs:tcp] |= occupied[srs:srp, scs:scp]
    return inflated


def naive_bfs(free, seed):
    steps = np.full(free.shape, -1, dtype=np.int32)
    q = collections.deque([seed])
    steps[seed] = 0
    rows, cols = free.shape
    while q:
        r, c = q.popleft()
        ns = steps[r, c] + 1
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols and free[nr, nc] and steps[nr, nc] < 0:
                steps[nr, nc] = ns
                q.append((nr, nc))
    return steps


class GridEquivalenceAndPerfTest(unittest.TestCase):
    def test_inflate_matches_naive_across_radii(self):
        rng = np.random.default_rng(42)
        occ = rng.random((48, 64)) < 0.08
        for radius in (0, 1, 3, 9):
            np.testing.assert_array_equal(
                grid.inflate(occ, radius),
                naive_inflate(occ, radius),
            )

    def test_bfs_matches_naive_on_maze_and_edge_cases(self):
        free = np.ones((32, 40), dtype=bool)
        free[5:28, 15] = False
        free[15, 5:35] = False
        free[15, 20] = True  # single doorway
        free[0:4, 0:4] = False  # disconnected corner if walled
        free[4, 0:5] = False
        free[0:5, 4] = False
        for seed in ((0, 0), (10, 10), (31, 39)):
            np.testing.assert_array_equal(
                grid.bfs(free, seed),
                naive_bfs(free, seed),
            )

    def test_bfs_abort_immediately_and_mid_run(self):
        free = np.ones((100, 100), dtype=bool)
        self.assertIsNone(grid.bfs(free, (50, 50), should_abort=lambda: True))
        calls = [0]

        def abort_after_one():
            calls[0] += 1
            return calls[0] >= 2

        self.assertIsNone(grid.bfs(free, (50, 50), should_abort=abort_after_one))

    def test_640x448_double_bfs_under_half_second(self):
        rng = np.random.default_rng(7)
        occ = rng.random((448, 640)) < 0.03
        occ[200:240, 300:340] = False
        t0 = time.monotonic()
        inflated = grid.inflate(occ, 9)
        free = ~inflated
        s1 = grid.bfs(free, (220, 320))
        s2 = grid.bfs(free, (220, 320))
        elapsed = time.monotonic() - t0
        self.assertIsNotNone(s1)
        self.assertIsNotNone(s2)
        self.assertLess(elapsed, 0.50, "elapsed=%.3fs" % elapsed)


if __name__ == "__main__":
    unittest.main()
