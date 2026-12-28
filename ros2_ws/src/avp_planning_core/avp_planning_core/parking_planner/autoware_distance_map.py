"""Autoware-inspired collision-free distance map.

Rasterizes request-bound AVP geometry onto the existing
Hybrid A* spatial grid.

The distance map is a heuristic, not a collision certificate.
"""

from dataclasses import dataclass
import heapq
import math

import numpy as np
from scipy.ndimage import distance_transform_edt

from shapely.geometry import Point
from shapely.prepared import prep

from ..models.geometry import Pose2D


@dataclass(frozen=True, slots=True)
class CollisionFreeDistanceMap:

    resolution_m: float
    min_ix: int
    min_iy: int

    free: np.ndarray
    clearance_m: np.ndarray
    nearest_obstacle_indices: np.ndarray
    distances_m: np.ndarray

    half_width_m: float

    def index(self, pose):

        # Same XY indexing convention as StateDiscretizer.
        ix = (
            math.floor(pose.x / self.resolution_m + 0.5)
            - self.min_ix
        )

        iy = (
            math.floor(pose.y / self.resolution_m + 0.5)
            - self.min_iy
        )

        return ix, iy

    def distance_at(self, pose):

        ix, iy = self.index(pose)

        height, width = self.distances_m.shape

        if not (0 <= ix < width and 0 <= iy < height):
            return math.inf

        return float(self.distances_m[iy, ix])

    def clearance_at(self, pose):

        ix, iy = self.index(pose)

        height, width = self.clearance_m.shape

        if not (0 <= ix < width and 0 <= iy < height):
            return 0.0

        return float(self.clearance_m[iy, ix])


    def obstacle_edt_at(self, pose):

        ix, iy = self.index(pose)

        height, width = self.clearance_m.shape

        if not (0 <= ix < width and 0 <= iy < height):
            return 0.0, 0.0

        ny, nx = self.nearest_obstacle_indices[:, iy, ix]

        angle = math.atan2(
            int(ny) - iy,
            int(nx) - ix,
        )

        distance = float(self.clearance_m[iy, ix])

        return distance, angle


def build_collision_free_distance_map(
    geometry,
    goal_pose,
    resolution_m,
    budget,
):

    if (
        not math.isfinite(resolution_m)
        or resolution_m <= 0.0
    ):
        raise ValueError("Invalid grid resolution")

    def interrupted():
        return (
            budget.is_cancelled()
            or budget.remaining_time_sec() <= 0.0
        )

    if interrupted():
        return None

    # ------------------------------------
    # 1. Build the spatial grid.
    # ------------------------------------

    xmin, ymin, xmax, ymax = (
        geometry.drivable_region.bounds
    )

    min_ix = math.floor(xmin / resolution_m) - 1
    min_iy = math.floor(ymin / resolution_m) - 1

    max_ix = math.ceil(xmax / resolution_m) + 1
    max_iy = math.ceil(ymax / resolution_m) + 1

    width = max_ix - min_ix + 1
    height = max_iy - min_iy + 1

    free = np.zeros(
        (height, width),
        dtype=bool,
    )

    region = prep(geometry.drivable_region)

    obstacles = tuple(
        prep(polygon)
        for _, polygon in geometry.obstacle_polygons
    )

    for iy in range(height):

        if interrupted():
            return None

        y = (min_iy + iy) * resolution_m

        for ix in range(width):

            x = (min_ix + ix) * resolution_m
            point = Point(x, y)

            if not region.covers(point):
                continue

            if any(
                obstacle.intersects(point)
                for obstacle in obstacles
            ):
                continue

            free[iy, ix] = True

    # ------------------------------------
    # 2. Euclidean Distance Transform.
    # ------------------------------------

    clearance, nearest_indices = distance_transform_edt(
        free,
        sampling=resolution_m,
        return_indices=True,
    )

    if interrupted():
        return None

    footprint = geometry.footprint_polygon(
        Pose2D(0.0, 0.0, 0.0)
    )

    _, fymin, _, fymax = footprint.bounds

    half_width = 0.5 * (fymax - fymin)

    # ------------------------------------
    # 3. Initialize Dijkstra from Goal.
    # ------------------------------------

    distances = np.full(
        (height, width),
        np.inf,
        dtype=float,
    )

    closed = np.zeros(
        (height, width),
        dtype=bool,
    )

    gx = (
        math.floor(goal_pose.x / resolution_m + 0.5)
        - min_ix
    )

    gy = (
        math.floor(goal_pose.y / resolution_m + 0.5)
        - min_iy
    )

    if not (
        0 <= gx < width
        and 0 <= gy < height
        and free[gy, gx]
    ):
        raise ValueError(
            "Goal is not represented by a free grid cell"
        )

    distances[gy, gx] = 0.0

    heap = [(0.0, gx, gy)]

    # Same 8-neighbor distances as Autoware.
    offsets = tuple(
        (
            dx,
            dy,
            math.hypot(dx, dy) * resolution_m,
        )
        for dx in (-1, 0, 1)
        for dy in (-1, 0, 1)
        if dx != 0 or dy != 0
    )

    # ------------------------------------
    # 4. Reverse Dijkstra expansion.
    # ------------------------------------

    while heap:

        if interrupted():
            return None

        distance, ix, iy = heapq.heappop(heap)

        if closed[iy, ix]:
            continue

        closed[iy, ix] = True

        for dx, dy, step_cost in offsets:

            nx = ix + dx
            ny = iy + dy

            if not (
                0 <= nx < width
                and 0 <= ny < height
            ):
                continue

            if not free[ny, nx]:
                continue

            if closed[ny, nx]:
                continue

            # Autoware's minimum half-width clearance.
            if clearance[ny, nx] < half_width:
                continue

            candidate = distance + step_cost

            if candidate >= distances[ny, nx]:
                continue

            distances[ny, nx] = candidate

            heapq.heappush(
                heap,
                (candidate, nx, ny),
            )

    if interrupted():
        return None

    free.setflags(write=False)
    clearance.setflags(write=False)
    nearest_indices.setflags(write=False)
    distances.setflags(write=False)

    return CollisionFreeDistanceMap(
        resolution_m=resolution_m,
        min_ix=min_ix,
        min_iy=min_iy,
        free=free,
        clearance_m=clearance,
        nearest_obstacle_indices=nearest_indices,
        distances_m=distances,
        half_width_m=half_width,
    )
