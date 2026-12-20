"""Pure geometry, occupancy-grid, TF camera-ray and triangulation primitives.

ROS-free where possible so all geometric invariants can be unit-tested offline
without a live ROS master or Gazebo instance.
"""

from collections import deque
from dataclasses import dataclass
import math
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

try:
    from scipy.ndimage import distance_transform_edt as _edt
except Exception:  # pragma: no cover - fallback when scipy unavailable
    _edt = None


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def angle_delta(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def quat_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def rot_matrix_from_quat(x: float, y: float, z: float, w: float) -> np.ndarray:
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-12:
        return np.eye(3, dtype=float)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


class MapGrid:
    """Compact wrapper around a 2D OccupancyGrid snapshot."""

    def __init__(
        self,
        data: np.ndarray,
        resolution: float,
        origin_x: float,
        origin_y: float,
        stamp_sec: float = 0.0,
        epoch: int = 0,
    ) -> None:
        self.grid = np.asarray(data, dtype=np.int8)
        self.height, self.width = self.grid.shape
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.stamp_sec = float(stamp_sec)
        self.epoch = int(epoch)
        self.free_mask = self.grid == 0
        self.occ_mask = self.grid >= 50
        self.unknown_mask = self.grid < 0
        self._clearance_m: Optional[np.ndarray] = None

    @classmethod
    def from_ros_msg(cls, msg, epoch: int = 0) -> "MapGrid":
        h = int(msg.info.height)
        w = int(msg.info.width)
        arr = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
        return cls(
            data=arr,
            resolution=float(msg.info.resolution),
            origin_x=float(msg.info.origin.position.x),
            origin_y=float(msg.info.origin.position.y),
            stamp_sec=msg.header.stamp.to_sec() if hasattr(msg.header.stamp, "to_sec") else 0.0,
            epoch=epoch,
        )

    def world_to_cell(self, x: float, y: float) -> Tuple[int, int]:
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = int(math.floor((y - self.origin_y) / self.resolution))
        return row, col

    def cell_to_world(self, row: int, col: int) -> Tuple[float, float]:
        return (
            self.origin_x + (col + 0.5) * self.resolution,
            self.origin_y + (row + 0.5) * self.resolution,
        )

    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.height and 0 <= col < self.width

    def is_free_xy(self, x: float, y: float) -> bool:
        r, c = self.world_to_cell(x, y)
        return self.in_bounds(r, c) and bool(self.free_mask[r, c])

    def is_occupied_xy(self, x: float, y: float) -> bool:
        r, c = self.world_to_cell(x, y)
        return self.in_bounds(r, c) and bool(self.occ_mask[r, c])

    @property
    def clearance_m(self) -> np.ndarray:
        """Euclidean distance (meters) from each cell to the nearest occupied cell."""
        if self._clearance_m is not None:
            return self._clearance_m
        if not np.any(self.occ_mask):
            self._clearance_m = np.full(self.grid.shape, 10.0, dtype=np.float32)
            return self._clearance_m
        if _edt is not None:
            self._clearance_m = (_edt(~self.occ_mask) * self.resolution).astype(np.float32)
        else:
            # Lightweight multi-source BFS Manhattan fallback (rarely needed).
            dist = np.full(self.grid.shape, 9999.0, dtype=np.float32)
            q = deque()
            for r, c in np.argwhere(self.occ_mask):
                dist[r, c] = 0.0
                q.append((int(r), int(c)))
            while q:
                r, c = q.popleft()
                nd = dist[r, c] + 1.0
                for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < self.height and 0 <= nc < self.width and nd < dist[nr, nc]:
                        dist[nr, nc] = nd
                        q.append((nr, nc))
            self._clearance_m = dist * self.resolution
        return self._clearance_m

    def clearance_at_xy(self, x: float, y: float) -> float:
        r, c = self.world_to_cell(x, y)
        if not self.in_bounds(r, c):
            return 0.0
        return float(self.clearance_m[r, c])

    def line_of_sight_clear(
        self,
        p0: Tuple[float, float],
        p1: Tuple[float, float],
        allow_unknown: bool = False,
    ) -> bool:
        """Check whether the segment p0->p1 avoids occupied cells (and optionally unknown)."""
        dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        steps = max(2, int(math.ceil(dist / (0.5 * self.resolution))))
        for i in range(1, steps):
            t = i / float(steps)
            x = p0[0] + t * (p1[0] - p0[0])
            y = p0[1] + t * (p1[1] - p0[1])
            r, c = self.world_to_cell(x, y)
            if not self.in_bounds(r, c):
                return False
            if self.occ_mask[r, c]:
                return False
            if not allow_unknown and self.unknown_mask[r, c]:
                return False
        return True

    def raycast(
        self,
        origin: Tuple[float, float],
        angle: float,
        max_dist: float,
    ) -> Tuple[float, str]:
        """Cast a ray in the occupancy grid; return (distance, hit_kind)."""
        step = 0.5 * self.resolution
        ca, sa = math.cos(angle), math.sin(angle)
        d = step
        while d <= max_dist:
            x = origin[0] + d * ca
            y = origin[1] + d * sa
            r, c = self.world_to_cell(x, y)
            if not self.in_bounds(r, c):
                return d, "oob"
            if self.occ_mask[r, c]:
                return d, "occupied"
            if self.unknown_mask[r, c]:
                return d, "unknown"
            d += step
        return max_dist, "free"


def draw_segment_mask(
    mask: np.ndarray,
    grid: MapGrid,
    p0: Tuple[float, float],
    p1: Tuple[float, float],
    thickness_cells: int = 1,
) -> None:
    """Clear a line segment (portal cut) on a copy of a boolean free-space mask."""
    dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    steps = max(2, int(math.ceil(dist / (0.4 * grid.resolution))))
    h, w = mask.shape
    for i in range(steps + 1):
        t = i / float(steps)
        r, c = grid.world_to_cell(
            p0[0] + t * (p1[0] - p0[0]),
            p0[1] + t * (p1[1] - p0[1]),
        )
        for dr in range(-thickness_cells, thickness_cells + 1):
            for dc in range(-thickness_cells, thickness_cells + 1):
                nr, nc = r + dr, c + dc
                if 0 <= nr < h and 0 <= nc < w:
                    mask[nr, nc] = False


def flood_fill_component(mask: np.ndarray, seed_rc: Tuple[int, int]) -> np.ndarray:
    """Return boolean mask of the 4-connected True component containing seed_rc."""
    h, w = mask.shape
    sr, sc = seed_rc
    out = np.zeros((h, w), dtype=bool)
    if not (0 <= sr < h and 0 <= sc < w):
        return out
    if not mask[sr, sc]:
        # Snap to nearest True cell within 4 cells if robot stands on a cut line.
        found = None
        for rad in range(1, 5):
            for dr in range(-rad, rad + 1):
                for dc in range(-rad, rad + 1):
                    nr, nc = sr + dr, sc + dc
                    if 0 <= nr < h and 0 <= nc < w and mask[nr, nc]:
                        found = (nr, nc)
                        break
                if found is not None:
                    break
            if found is not None:
                break
        if found is None:
            return out
        sr, sc = found

    q = deque([(sr, sc)])
    out[sr, sc] = True
    while q:
        r, c = q.popleft()
        if r > 0 and mask[r - 1, c] and not out[r - 1, c]:
            out[r - 1, c] = True
            q.append((r - 1, c))
        if r + 1 < h and mask[r + 1, c] and not out[r + 1, c]:
            out[r + 1, c] = True
            q.append((r + 1, c))
        if c > 0 and mask[r, c - 1] and not out[r, c - 1]:
            out[r, c - 1] = True
            q.append((r, c - 1))
        if c + 1 < w and mask[r, c + 1] and not out[r, c + 1]:
            out[r, c + 1] = True
            q.append((r, c + 1))
    return out


def grid_bfs_path_length(
    grid: MapGrid,
    start_xy: Tuple[float, float],
    goal_xy: Tuple[float, float],
    min_clearance: float = 0.30,
    max_expansions: int = 8000,
) -> Optional[Tuple[float, float]]:
    """Fast fallback grid path estimator returning (path_length_m, initial_heading_rad)."""
    sr, sc = grid.world_to_cell(*start_xy)
    gr, gc = grid.world_to_cell(*goal_xy)
    if not (grid.in_bounds(sr, sc) and grid.in_bounds(gr, gc)):
        return None
    if sr == gr and sc == gc:
        return 0.0, 0.0

    clr = grid.clearance_m
    h, w = grid.height, grid.width
    visited = np.zeros((h, w), dtype=bool)
    parent = {}
    q = deque([(sr, sc, 0.0)])
    visited[sr, sc] = True
    expansions = 0
    found_dist = None
    goal_rc = (gr, gc)
    nbrs = (
        (-1, 0, 1.0),
        (1, 0, 1.0),
        (0, -1, 1.0),
        (0, 1, 1.0),
        (-1, -1, 1.4142),
        (-1, 1, 1.4142),
        (1, -1, 1.4142),
        (1, 1, 1.4142),
    )
    while q and expansions < max_expansions:
        r, c, d = q.popleft()
        expansions += 1
        if abs(r - gr) <= 1 and abs(c - gc) <= 1:
            goal_rc = (r, c)
            found_dist = d * grid.resolution
            break
        for dr, dc, cost in nbrs:
            nr, nc = r + dr, c + dc
            if 0 <= nr < h and 0 <= nc < w and not visited[nr, nc]:
                if grid.free_mask[nr, nc] and clr[nr, nc] >= min_clearance:
                    visited[nr, nc] = True
                    parent[(nr, nc)] = (r, c)
                    q.append((nr, nc, d + cost))
    if found_dist is None:
        return None
    # Backtrack to ~0.6m ahead of start to compute clean initial path tangent.
    path = [goal_rc]
    cur = goal_rc
    while cur in parent:
        cur = parent[cur]
        path.append(cur)
    path.reverse()
    look_idx = min(len(path) - 1, max(1, int(round(0.60 / grid.resolution))))
    tx, ty = grid.cell_to_world(*path[look_idx])
    heading = math.atan2(ty - start_xy[1], tx - start_xy[0])
    return found_dist, heading


# --- Camera-Ray Projection & Multi-View Least-Squares Triangulation (D01 + D02/B4) ---


@dataclass(frozen=True)
class RayObservation:
    origin_xy: Tuple[float, float]
    direction_xy: Tuple[float, float]
    score: float = 1.0
    stamp: float = 0.0


@dataclass(frozen=True)
class TargetRayEstimate:
    point_xy: Tuple[float, float]
    residual: float
    baseline_m: float
    max_angle_rad: float
    ray_count: int
    forward_depths: Tuple[float, ...]


def project_pixel_to_world_ray(
    cx_norm: float,
    cy_norm: float,
    img_width: int,
    img_height: int,
    fx: float,
    fy: float,
    cx_px: float,
    cy_px: float,
    rot_world_cam: np.ndarray,
    trans_world_cam: Tuple[float, float, float],
) -> Optional[Tuple[Tuple[float, float], Tuple[float, float]]]:
    """Project normalized bbox center into world 2D (origin_xy, unit_dir_xy)."""
    if img_width <= 0 or img_height <= 0 or fx <= 1e-6 or fy <= 1e-6:
        return None
    u = max(0.0, min(float(img_width - 1), float(cx_norm) * img_width))
    v = max(0.0, min(float(img_height - 1), float(cy_norm) * img_height))
    ray_cam = np.array([(u - cx_px) / fx, (v - cy_px) / fy, 1.0], dtype=float)
    ray_world = rot_world_cam.dot(ray_cam)
    norm_xy = math.hypot(float(ray_world[0]), float(ray_world[1]))
    if not math.isfinite(norm_xy) or norm_xy <= 1e-6:
        return None
    ox, oy = float(trans_world_cam[0]), float(trans_world_cam[1])
    if not (math.isfinite(ox) and math.isfinite(oy)):
        return None
    return (ox, oy), (float(ray_world[0]) / norm_xy, float(ray_world[1]) / norm_xy)


def estimate_target_point(
    observations: Sequence[RayObservation],
    min_baseline_m: float = 0.20,
    max_rms_m: float = 0.20,
    min_angle_deg: float = 3.0,
    max_depth_m: float = 8.0,
) -> Optional[TargetRayEstimate]:
    """Triangulate a static 2D target point from multi-view camera rays.

    Rejects pure in-place rotation (insufficient physical baseline), nearly
    parallel forward-motion rays (poor observability), behind-camera points,
    and inconsistent multi-target rays (excessive perpendicular residual).
    """
    rays: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []
    for obs in observations or ():
        ox, oy = obs.origin_xy
        dx, dy = obs.direction_xy
        ln = math.hypot(dx, dy)
        if ln <= 1e-9 or not all(math.isfinite(v) for v in (ox, oy, dx, dy)):
            continue
        rays.append(((float(ox), float(oy)), (dx / ln, dy / ln)))
    if len(rays) < 2:
        return None

    max_baseline = 0.0
    max_angle = 0.0
    min_angle_rad = math.radians(min_angle_deg)
    has_observable_pair = False
    for i, (o1, d1) in enumerate(rays):
        for o2, d2 in rays[i + 1 :]:
            base = math.hypot(o1[0] - o2[0], o1[1] - o2[1])
            cross = abs(d1[0] * d2[1] - d1[1] * d2[0])
            dot = max(-1.0, min(1.0, d1[0] * d2[0] + d1[1] * d2[1]))
            ang = math.acos(dot)
            if base > max_baseline:
                max_baseline = base
            if ang > max_angle:
                max_angle = ang
            if base >= min_baseline_m and ang >= min_angle_rad and cross > 1e-3:
                has_observable_pair = True
    if not has_observable_pair:
        return None

    a00 = a01 = a11 = b0 = b1 = 0.0
    for (ox, oy), (dx, dy) in rays:
        p00 = 1.0 - dx * dx
        p01 = -dx * dy
        p11 = 1.0 - dy * dy
        a00 += p00
        a01 += p01
        a11 += p11
        b0 += p00 * ox + p01 * oy
        b1 += p01 * ox + p11 * oy

    det = a00 * a11 - a01 * a01
    tr = a00 + a11
    if not math.isfinite(det) or det <= 1e-6 or tr <= 1e-9:
        return None
    if (det / (tr * tr)) < 0.001:
        return None

    px = (b0 * a11 - a01 * b1) / det
    py = (a00 * b1 - a01 * b0) / det
    if not (math.isfinite(px) and math.isfinite(py)):
        return None

    depths = []
    sq_err = 0.0
    for (ox, oy), (dx, dy) in rays:
        vx, vy = px - ox, py - oy
        depth = vx * dx + vy * dy
        perp = vx * dy - vy * dx
        if depth <= 0.20 or depth > max_depth_m:
            return None
        depths.append(depth)
        sq_err += perp * perp

    rms = math.sqrt(sq_err / float(len(rays)))
    if not math.isfinite(rms) or rms > max_rms_m:
        return None

    return TargetRayEstimate(
        point_xy=(px, py),
        residual=rms,
        baseline_m=max_baseline,
        max_angle_rad=max_angle,
        ray_count=len(rays),
        forward_depths=tuple(depths),
    )
