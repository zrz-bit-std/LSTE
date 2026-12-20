"""120-bin periodic-kernel Polar GP branch proposer and grid portal measurement.

Implements Eq. (4) of LSTE: periodic-kernel GP over conservative 2D LiDAR
free-range bins to propose local open branches, paired with direct occupancy-
grid cross-section measurement to anchor physical doorway/corridor portals.
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .slim_geometry import MapGrid, angle_delta, wrap_angle


@dataclass(frozen=True)
class DirectionProposal:
    heading_world: float
    angular_width: float
    reach_m: float
    variance: float
    support_bins: int


@dataclass(frozen=True)
class PortalGeometry:
    center_xy: Tuple[float, float]
    left_xy: Tuple[float, float]
    right_xy: Tuple[float, float]
    normal_xy: Tuple[float, float]
    width_m: float
    heading_world: float


class PolarGaussianProcess:
    """Fixed-dimension periodic-kernel GP over 2D laser scan angular bins."""

    def __init__(self, bins: int = 120, length_scale: float = 0.14, noise: float = 0.03) -> None:
        self.bins = int(bins)
        self.angles = np.linspace(-math.pi, math.pi, self.bins, endpoint=False)
        delta = self.angles[:, None] - self.angles[None, :]
        self.kernel = np.exp(-2.0 * (np.sin(delta / 2.0) ** 2) / (length_scale ** 2))
        self.noise = float(noise)

    def propose(
        self,
        ranges: Sequence[float],
        angle_min: float,
        angle_increment: float,
        range_min: float,
        range_max: float,
        scan_yaw_world: float,
        min_reach: float = 1.25,
        min_width: float = 0.65,
    ) -> List[DirectionProposal]:
        """Return world-frame open-direction proposals from one 2D LaserScan."""
        if angle_increment <= 0.0 or not math.isfinite(range_max) or range_max <= 0.0:
            return []
        values = np.asarray(ranges, dtype=float)
        if values.size < 8:
            return []
        raw_angles = angle_min + np.arange(values.size, dtype=float) * angle_increment
        # Treat inf as max measured free range (clamped), drop NaN/invalid.
        clean = np.where(np.isinf(values) & (values > 0), range_max, values)
        valid = np.isfinite(clean) & (clean > range_min) & (clean <= range_max + 1e-3)
        if not np.any(valid):
            return []

        binned_angles = np.arctan2(np.sin(raw_angles[valid]), np.cos(raw_angles[valid]))
        idx = np.floor((binned_angles + math.pi) / (2.0 * math.pi) * self.bins + 0.5).astype(int) % self.bins
        obs = np.full(self.bins, np.nan, dtype=float)
        valid_vals = clean[valid]
        for b in np.unique(idx):
            obs[b] = float(np.quantile(valid_vals[idx == b], 0.25))

        ids = np.flatnonzero(np.isfinite(obs))
        if ids.size < 6:
            return []

        k_mat = self.kernel[np.ix_(ids, ids)] + np.eye(ids.size) * self.noise
        cross = self.kernel[:, ids]
        solved = np.linalg.solve(k_mat, np.column_stack((obs[ids], cross.T)))
        mean = cross @ solved[:, 0]
        variance = np.maximum(0.0, 1.0 - np.sum(cross * solved[:, 1:].T, axis=1))

        # Adaptive depth threshold based on local corridor lateral scale.
        lateral = float(np.quantile(obs[ids], 0.20))
        best_sectors: List[List[int]] = []
        best_depth = min_reach
        for scale in (1.5, 2.0, 2.5):
            cand_depth = max(min_reach, min(range_max * 0.75, lateral * scale))
            sectors = _circular_true_runs(mean >= cand_depth)
            passing = [
                sec
                for sec in sectors
                if len(sec) >= 2
                and (2.0 * cand_depth * math.sin(min(math.pi, len(sec) * (2.0 * math.pi / self.bins)) / 2.0) >= min_width)
            ]
            if len(passing) > len(best_sectors):
                best_sectors = passing
                best_depth = cand_depth

        if not best_sectors:
            cand_depth = max(min_reach, lateral * 1.4)
            best_sectors = [s for s in _circular_true_runs(mean >= cand_depth) if len(s) >= 2]
            best_depth = cand_depth

        proposals: List[DirectionProposal] = []
        bin_step = 2.0 * math.pi / self.bins
        for sec in best_sectors:
            arr = np.asarray(sec, dtype=int)
            extent = len(sec) * bin_step
            # Split very wide open sectors (> 120 deg) around local peaks so
            # T/cross junctions do not collapse into one giant arc.
            sub_arcs = _split_wide_sector(arr, mean, max_bins=int(self.bins * 0.34))
            for sub in sub_arcs:
                sub_extent = len(sub) * bin_step
                weights = np.maximum(1e-3, mean[sub] - best_depth * 0.5)
                h_local = math.atan2(
                    float(np.sum(np.sin(self.angles[sub]) * weights)),
                    float(np.sum(np.cos(self.angles[sub]) * weights)),
                )
                reach = float(np.max(mean[sub]))
                if 2.0 * min(reach, best_depth) * math.sin(min(math.pi, sub_extent) / 2.0) < min_width * 0.85:
                    continue
                proposals.append(
                    DirectionProposal(
                        heading_world=wrap_angle(scan_yaw_world + h_local),
                        angular_width=sub_extent,
                        reach_m=reach,
                        variance=float(np.mean(variance[sub])),
                        support_bins=int(len(sub)),
                    )
                )

        # Merge proposals within 28 deg to suppress jagged double-peaks.
        proposals.sort(key=lambda p: p.reach_m, reverse=True)
        merged: List[DirectionProposal] = []
        for prop in proposals:
            if any(abs(angle_delta(prop.heading_world, m.heading_world)) < math.radians(28.0) for m in merged):
                continue
            merged.append(prop)
        return merged


def _circular_true_runs(mask: np.ndarray) -> List[List[int]]:
    n = int(mask.size)
    if not np.any(mask):
        return []
    if np.all(mask):
        return [list(range(n))]
    runs: List[List[int]] = []
    in_run = False
    cur: List[int] = []
    for i in range(n):
        if mask[i]:
            if not in_run:
                in_run = True
                cur = [i]
            else:
                cur.append(i)
        elif in_run:
            runs.append(cur)
            in_run = False
    if in_run:
        runs.append(cur)
    if len(runs) >= 2 and runs[0][0] == 0 and runs[-1][-1] == n - 1:
        runs[0] = runs[-1] + runs[0]
        runs.pop()
    return runs


def _split_wide_sector(arc: np.ndarray, mean: np.ndarray, max_bins: int) -> List[np.ndarray]:
    if arc.size <= max_bins:
        return [arc]
    vals = mean[arc]
    peaks = []
    for i in range(1, vals.size - 1):
        if vals[i] >= vals[i - 1] and vals[i] >= vals[i + 1]:
            peaks.append(i)
    if len(peaks) < 2:
        # Split into two halves to preserve both arms of a wide corridor corner.
        mid = arc.size // 2
        return [arc[:mid], arc[mid:]]
    # Partition by valleys between the top 3 peaks.
    peaks.sort(key=lambda i: vals[i], reverse=True)
    chosen = sorted(peaks[:3])
    splits = [0]
    for a, b in zip(chosen[:-1], chosen[1:]):
        valley = a + int(np.argmin(vals[a : b + 1]))
        splits.append(valley)
    splits.append(arc.size)
    return [arc[s:e] for s, e in zip(splits[:-1], splits[1:]) if e - s >= 2]


def measure_portal_cross_section(
    grid: MapGrid,
    robot_xy: Tuple[float, float],
    heading_world: float,
    width_min: float = 0.65,
    width_max: float = 2.80,
    min_depth: float = 0.70,
    max_depth: float = 2.60,
) -> Optional[PortalGeometry]:
    """Measure the narrowest passable cross-section (doorway throat) along a GP ray.

    Scans depths from min_depth to max_depth along ``heading_world`` in the live
    occupancy grid, searching perpendicularly for the left/right wall anchors.
    """
    nx, ny = math.cos(heading_world), math.sin(heading_world)
    lx, ly = -ny, nx  # left perpendicular unit vector
    step = grid.resolution
    half_scan = width_max * 0.65

    best_candidate: Optional[Tuple[float, PortalGeometry]] = None
    d = min_depth
    while d <= max_depth:
        cx = robot_xy[0] + d * nx
        cy = robot_xy[1] + d * ny
        r, c = grid.world_to_cell(cx, cy)
        if not grid.in_bounds(r, c) or grid.occ_mask[r, c]:
            break
        if grid.unknown_mask[r, c]:
            break

        # Walk left and right until hitting wall/unknown or half_scan cap.
        left_d = _walk_side(grid, (cx, cy), (lx, ly), half_scan, step)
        right_d = _walk_side(grid, (cx, cy), (-lx, -ly), half_scan, step)
        if left_d is None or right_d is None:
            d += step * 1.5
            continue

        width = left_d + right_d
        if width_min <= width <= width_max:
            left_xy = (cx + left_d * lx, cy + left_d * ly)
            right_xy = (cx - right_d * lx, cy - right_d * ly)
            mid_xy = (0.5 * (left_xy[0] + right_xy[0]), 0.5 * (left_xy[1] + right_xy[1]))
            # Verify destination side beyond portal has free or unknown space (not dead wall).
            probe_x = mid_xy[0] + 0.45 * nx
            probe_y = mid_xy[1] + 0.45 * ny
            pr, pc = grid.world_to_cell(probe_x, probe_y)
            if grid.in_bounds(pr, pc) and not grid.occ_mask[pr, pc]:
                # Prefer true doorway throats (narrower bounded width + closer).
                score = width + 0.15 * d
                geom = PortalGeometry(
                    center_xy=mid_xy,
                    left_xy=left_xy,
                    right_xy=right_xy,
                    normal_xy=(nx, ny),
                    width_m=width,
                    heading_world=heading_world,
                )
                if best_candidate is None or score < best_candidate[0]:
                    best_candidate = (score, geom)
        d += step * 1.5

    return None if best_candidate is None else best_candidate[1]


def _walk_side(
    grid: MapGrid,
    center_xy: Tuple[float, float],
    dir_xy: Tuple[float, float],
    max_dist: float,
    step: float,
) -> Optional[float]:
    dist = step
    hit_wall = False
    while dist <= max_dist:
        x = center_xy[0] + dist * dir_xy[0]
        y = center_xy[1] + dist * dir_xy[1]
        r, c = grid.world_to_cell(x, y)
        if not grid.in_bounds(r, c):
            return None
        if grid.occ_mask[r, c]:
            hit_wall = True
            return dist
        dist += step
    return max_dist if hit_wall else None
