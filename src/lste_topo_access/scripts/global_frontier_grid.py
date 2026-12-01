#!/usr/bin/env python3
"""Pure occupancy-grid primitives for online frontier exploration.

This module deliberately knows nothing about ROS nodes, route ownership, or
place memory.  It contains the deterministic raster operations shared by the
frontier selector, structural-place lifecycle, and costmap validation.
Keeping these operations here makes their safety and coordinate contracts easy
to test without constructing a running navigation stack.
"""

import collections
import math

import numpy as np

try:
    import cv2
except ImportError:
    cv2 = None

_INFLATE_KERNELS = {}


def conservative_clearance_cells(clearance_m, resolution):
    """Convert a physical centre-clearance contract to grid cells.

    Occupancy cells represent an area, while the route endpoint is published
    at a cell centre.  Rounding down (or subtracting one cell after a ceil)
    can admit a centre whose footprint plus the controller's obstacle margin
    overlaps the occupied cell.  Keep this conversion in one place so the
    exploration route mask uses the same conservative contract as the
    Navfn/TEB endpoint checks.
    """
    try:
        clearance_m = max(0.0, float(clearance_m))
        resolution = float(resolution)
    except (TypeError, ValueError):
        return 1
    if resolution <= 0.0:
        return 1
    return max(1, int(math.ceil(clearance_m / resolution)))


def _circular_kernel(cells):
    kernel = _INFLATE_KERNELS.get(cells)
    if kernel is None:
        axis = np.arange(-cells, cells + 1, dtype=np.int32)
        yy, xx = np.meshgrid(axis, axis, indexing="ij")
        kernel = ((yy * yy + xx * xx) <= cells * cells).astype(np.uint8)
        _INFLATE_KERNELS[cells] = kernel
    return kernel


def inflate(occupied, cells):
    """Return ``occupied`` dilated by a circular radius in grid cells."""
    occ = np.asarray(occupied, dtype=bool)
    cells = int(cells)
    if occ.size == 0 or cells <= 0:
        return occ.copy()
    if cv2 is not None:
        kernel = _circular_kernel(cells)
        return cv2.dilate(
            occ.astype(np.uint8, copy=False),
            kernel,
            borderType=cv2.BORDER_CONSTANT,
            borderValue=0,
        ).astype(bool)
    inflated = occ.copy()
    rows, cols = occ.shape
    for delta_row in range(-cells, cells + 1):
        for delta_col in range(-cells, cells + 1):
            if delta_row * delta_row + delta_col * delta_col > cells * cells:
                continue
            source_row_start = max(0, -delta_row)
            source_row_stop = min(rows, rows - delta_row)
            source_col_start = max(0, -delta_col)
            source_col_stop = min(cols, cols - delta_col)
            target_row_start = max(0, delta_row)
            target_row_stop = min(rows, rows + delta_row)
            target_col_start = max(0, delta_col)
            target_col_stop = min(cols, cols + delta_col)
            inflated[
                target_row_start:target_row_stop,
                target_col_start:target_col_stop,
            ] |= occ[
                source_row_start:source_row_stop,
                source_col_start:source_col_stop,
            ]
    return inflated


def nearest_seed(free, row, col, limit):
    """Find the closest free cell around a requested grid coordinate."""
    rows, cols = free.shape
    if 0 <= row < rows and 0 <= col < cols and free[row, col]:
        return row, col
    for radius in range(1, limit + 1):
        row_start = max(0, row - radius)
        row_stop = min(rows, row + radius + 1)
        col_start = max(0, col - radius)
        col_stop = min(cols, col + radius + 1)
        candidates = np.argwhere(free[row_start:row_stop, col_start:col_stop])
        if candidates.size:
            candidates[:, 0] += row_start
            candidates[:, 1] += col_start
            distances = (
                (candidates[:, 0] - row) ** 2
                + (candidates[:, 1] - col) ** 2
            )
            result = candidates[np.argmin(distances)]
            return int(result[0]), int(result[1])
    return None


def bfs(free, seed, should_abort=None):
    """Return a four-connected shortest-path field, or ``None`` if invalidated."""
    free_arr = np.asarray(free, dtype=bool)
    rows, cols = free_arr.shape
    sr, sc = int(seed[0]), int(seed[1])
    if should_abort is not None and should_abort():
        return None
    unvisited = np.zeros((rows + 2, cols + 2), dtype=bool)
    unvisited[1:-1, 1:-1] = free_arr
    unvisited[sr + 1, sc + 1] = False
    steps_pad = np.full((rows + 2, cols + 2), -1, dtype=np.int32)
    steps_pad[sr + 1, sc + 1] = 0
    unvisited_flat = unvisited.ravel()
    steps_flat = steps_pad.ravel()
    stride = cols + 2
    frontier = np.array([(sr + 1) * stride + (sc + 1)], dtype=np.int32)
    step = 0
    visited = 1
    next_abort_check = 2048
    while frontier.size:
        if should_abort is not None and visited >= next_abort_check:
            if should_abort():
                return None
            next_abort_check = ((visited // 2048) + 1) * 2048
        step += 1
        parts = []
        for offset in (stride, -stride, 1, -1):
            cand = frontier + offset
            mask = unvisited_flat[cand]
            if mask.any():
                parts.append(cand[mask])
        if not parts:
            break
        frontier = parts[0] if len(parts) == 1 else np.unique(np.concatenate(parts))
        unvisited_flat[frontier] = False
        steps_flat[frontier] = step
        visited += int(frontier.size)
    return steps_pad[1:-1, 1:-1].copy()


def frontier_mask(free, unknown):
    """Return free cells with an orthogonally adjacent unknown cell."""
    adjacent_unknown = np.zeros_like(unknown, dtype=bool)
    adjacent_unknown[1:] |= unknown[:-1]
    adjacent_unknown[:-1] |= unknown[1:]
    adjacent_unknown[:, 1:] |= unknown[:, :-1]
    adjacent_unknown[:, :-1] |= unknown[:, 1:]
    return free & adjacent_unknown


def cell_xy(message, row, col):
    """Return the map-frame centre of an occupancy-grid cell."""
    return (
        message.info.origin.position.x + (col + 0.5) * message.info.resolution,
        message.info.origin.position.y + (row + 0.5) * message.info.resolution,
    )


def xy_to_grid_cell(message, x, y):
    """Return a grid cell for one map-frame coordinate, or ``None`` out of map."""
    resolution = float(message.info.resolution)
    if resolution <= 0.0:
        return None
    col = int(math.floor(
        (float(x) - float(message.info.origin.position.x)) / resolution
    ))
    row = int(math.floor(
        (float(y) - float(message.info.origin.position.y)) / resolution
    ))
    if not (0 <= row < int(message.info.height) and 0 <= col < int(message.info.width)):
        return None
    return row, col


def frontier_information(unknown, row, col, radius):
    """Count unknown cells in a square observation neighbourhood."""
    row_start = max(0, row - radius)
    row_stop = min(unknown.shape[0], row + radius + 1)
    col_start = max(0, col - radius)
    col_stop = min(unknown.shape[1], col + radius + 1)
    return float(np.count_nonzero(unknown[row_start:row_stop, col_start:col_stop]))


def waypoint_on_path(steps, row, col, lookahead_steps):
    """Walk a BFS field backward to the requested lookahead distance."""
    current = (row, col)
    while steps[current] > lookahead_steps:
        candidates = []
        for delta_row, delta_col in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            neighbour = current[0] + delta_row, current[1] + delta_col
            if (
                0 <= neighbour[0] < steps.shape[0]
                and 0 <= neighbour[1] < steps.shape[1]
                and 0 <= steps[neighbour] < steps[current]
            ):
                candidates.append(neighbour)
        if not candidates:
            return None
        current = min(candidates, key=lambda item: steps[item])
    return current


def route_path(steps, seed, target):
    """Recover a deterministic shortest route from a BFS distance field."""
    if steps is None or seed is None or target is None:
        return []
    if not (
        0 <= seed[0] < steps.shape[0]
        and 0 <= seed[1] < steps.shape[1]
        and 0 <= target[0] < steps.shape[0]
        and 0 <= target[1] < steps.shape[1]
    ):
        return []
    if steps[seed] < 0 or steps[target] < 0:
        return []
    current = (int(target[0]), int(target[1]))
    reverse_path = [current]
    while current != (int(seed[0]), int(seed[1])):
        current_step = int(steps[current])
        candidates = []
        for delta_row, delta_col in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            neighbour = current[0] + delta_row, current[1] + delta_col
            if (
                0 <= neighbour[0] < steps.shape[0]
                and 0 <= neighbour[1] < steps.shape[1]
                and 0 <= steps[neighbour] < current_step
            ):
                candidates.append(neighbour)
        if not candidates:
            return []
        # Lower path cost is the primary criterion; row/column makes equal
        # BFS ties deterministic across planning cycles.
        current = min(
            candidates,
            key=lambda item: (int(steps[item]), item[0], item[1]),
        )
        reverse_path.append(current)
    return list(reversed(reverse_path))
