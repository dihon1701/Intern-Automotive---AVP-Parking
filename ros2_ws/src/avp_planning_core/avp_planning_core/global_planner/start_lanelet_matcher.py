"""Geometric start lanelet matching for the forward-parking PoC."""
from __future__ import annotations

from dataclasses import dataclass
import math

from ..map.map_repository import MapRepository
from ..models.geometry import Pose2D
from ..models.planning_request import PlanningRequest


@dataclass(frozen=True, slots=True)
class LaneletMatch:
    lanelet_id: int
    projected_pose: Pose2D
    distance_m: float
    heading_error_rad: float
    longitudinal_s_m: float


def _threshold(value: float, name: str) -> float:
    if type(value) not in (int, float):
        raise TypeError(f"{name} must be int or float")
    value = float(value)
    if not math.isfinite(value) or value < 0:
        raise ValueError(f"{name} must be finite and non-negative")
    return value


@dataclass(frozen=True, slots=True)
class StartLaneletMatcher:
    """Match by centerline distance, then heading error, then lanelet ID.

    This is not a polygon containment or collision safety check.
    Repository-owned map objects are read only.
    """

    max_distance_m: float = 2.0
    max_heading_error_rad: float = math.pi / 4

    def __post_init__(self) -> None:
        for name in ("max_distance_m", "max_heading_error_rad"):
            object.__setattr__(self, name, _threshold(getattr(self, name), name))
        if self.max_heading_error_rad > math.pi:
            raise ValueError("max_heading_error_rad must not exceed pi")

    def match(self, request: PlanningRequest,
              map_repository: MapRepository) -> LaneletMatch | None:
        if type(request) is not PlanningRequest:
            raise TypeError("request must be PlanningRequest")
        if map_repository.get_map_context() != request.map_context:
            raise ValueError("Repository MapContext mismatch")
        pose = request.start_state.pose
        layer = map_repository.get_lanelet_map().laneletLayer
        best = None
        for lanelet_id in request.map_context.lanelet_ids:
            lanelet = layer[lanelet_id]
            points = tuple((float(p.x), float(p.y)) for p in lanelet.centerline)
            if len(points) < 2 or not all(
                math.isfinite(v) for point in points for v in point
            ):
                raise ValueError(f"Invalid centerline: {lanelet_id}")
            nearest = None
            s = 0.0
            for (ax, ay), (bx, by) in zip(points, points[1:]):
                dx, dy = bx - ax, by - ay
                length = math.hypot(dx, dy)
                if length == 0.0:
                    continue
                ux, uy = dx / length, dy / length
                along = min(length, max(0.0, (pose.x-ax)*ux + (pose.y-ay)*uy))
                qx, qy = ax + along*ux, ay + along*uy
                distance = math.hypot(pose.x-qx, pose.y-qy)
                yaw = math.atan2(dy, dx)
                error = abs((pose.yaw-yaw+math.pi) % (2*math.pi)-math.pi)
                candidate = LaneletMatch(lanelet_id, Pose2D(qx, qy, yaw),
                                         distance, error, s+along)
                if nearest is None or (distance, error) < (nearest.distance_m, nearest.heading_error_rad):
                    nearest = candidate
                s += length
            if nearest is None:
                raise ValueError(f"Degenerate centerline: {lanelet_id}")
            if (nearest.distance_m > self.max_distance_m or
                    nearest.heading_error_rad > self.max_heading_error_rad):
                continue
            if best is None or (nearest.distance_m, nearest.heading_error_rad, lanelet_id) < (
                best.distance_m, best.heading_error_rad, best.lanelet_id
            ):
                best = nearest
        return best
