"""Request-bound static collision geometry.

Pose checks use the complete ego safety footprint, physical obstacle polygons,
and mission-authorized drivable polygons. Reverse parking uses
road and authorized parking polygons without additional maneuver regions.
Other missions preserve the road, maneuver and parking union.
This is not a complete CollisionChecker: continuous motion handling is added
separately. Map V1 uses bounded coordinate precision normalization. No boundary buffering or obstacle inflation.
"""
from dataclasses import dataclass, field
import math

from shapely.geometry import Polygon
from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union, transform
from shapely.prepared import PreparedGeometry, prep

from ..models.geometry import Polygon2D, Pose2D
from ..models.planning_request import PlanningRequest
from ..models.enums import MissionType, ParkingMode
from ..kinematics.vehicle_footprint import compute_vehicle_footprint
from .collision_checker import CollisionResult


def _require_polygonal(geometry: BaseGeometry, label: str) -> None:
    if not isinstance(geometry, BaseGeometry):
        raise TypeError(f"{label}: expected Shapely geometry")
    if (geometry.geom_type not in ("Polygon", "MultiPolygon")
            or geometry.is_empty or not geometry.is_valid
            or not math.isfinite(geometry.area) or geometry.area <= 0.0):
        raise ValueError(f"{label}: invalid polygonal geometry")
    if not all(math.isfinite(value) for value in geometry.bounds):
        raise ValueError(f"{label}: non-finite bounds")


def polygon_to_shapely(boundary: Polygon2D, label: str = "polygon") -> Polygon:
    """Convert an approved structural polygon, preserving all interior rings."""
    if type(boundary) is not Polygon2D:
        raise TypeError(f"{label}: expected Polygon2D")
    polygon = Polygon(
        [(point.x, point.y) for point in boundary.exterior],
        [[(point.x, point.y) for point in ring] for ring in boundary.holes],
    )
    _require_polygonal(polygon, label)
    return polygon




# Precision policy restricted to the approved AVP map V1.
_AVP_V1_MAP_SHA256 = (
    "0c4136f70b76b74298aa9ff99ece7c126"
    "b84361da3982c55d39ab3652497f567"
)

_AVP_V1_PRECISION_GRID_M = 1e-5


def _normalize_map_v1_region(components, metadata):
    """Normalize projection noise before the polygon union.

    This map-specific policy does not alter the source map,
    physical obstacles, vehicle footprint or safety margin.
    """

    if metadata.map_sha256 != _AVP_V1_MAP_SHA256:
        return unary_union(components)

    grid = _AVP_V1_PRECISION_GRID_M

    def quantize(value):
        return round(float(value) / grid) * grid

    def normalize_xy(x, y, z=None):
        try:
            xs = tuple(quantize(value) for value in x)
            ys = tuple(quantize(value) for value in y)

        except TypeError:
            xs = quantize(x)
            ys = quantize(y)

        if z is None:
            return xs, ys

        return xs, ys, z

    normalized = []

    for index, polygon in enumerate(components):

        candidate = transform(normalize_xy, polygon)

        _require_polygonal(
            candidate,
            f"Normalized component[{index}]",
        )

        displacement = polygon.hausdorff_distance(candidate)

        if (
            not math.isfinite(displacement)
            or displacement > grid
        ):
            raise ValueError(
                "Geometry normalization exceeds "
                f"approved precision: {displacement}"
            )

        normalized.append(candidate)

    region = unary_union(normalized)

    _require_polygonal(
        region,
        "Precision-normalized drivable region",
    )

    return region


@dataclass(frozen=True, slots=True, init=False)
class CollisionGeometry:
    """Prepared, immutable geometry bound to one validated PlanningRequest.

    CollisionGeometry is deliberately pose-only. Its polygon classifier can
    also evaluate conservative swept envelopes in a later motion checker.
    """
    request: PlanningRequest
    drivable_region: BaseGeometry
    obstacle_polygons: tuple[tuple[str, Polygon], ...]
    _prepared_region: PreparedGeometry = field(repr=False, compare=False)
    _prepared_obstacles: tuple = field(repr=False, compare=False)

    def __init__(self, request: PlanningRequest):
        if type(request) is not PlanningRequest:
            raise TypeError("request must be PlanningRequest")
        context = request.map_context
        allowed_ids = request.resolved_mission.allowed_parking_ids
        parking = {area.parking_id: area for area in context.parking_areas}
        if any(parking_id not in parking for parking_id in allowed_ids):
            raise ValueError("Unknown authorized parking ID")

        # Reverse parking may use the road lanelet union and
        # mission-authorized parking areas only. End maneuver
        # regions remain available to the legacy mission policy.
        mission = request.resolved_mission.mission

        reverse_parking = (
            mission.mission_type is MissionType.PARKING
            and mission.parking_mode is ParkingMode.REVERSE
        )

        regions = (
            ("road", context.road_region),
        )

        if not reverse_parking:
            regions += (
                ("maneuver", context.maneuver_region),
            )

        components = []

        for name, region in regions:
            components.extend(
                polygon_to_shapely(boundary, f"{name}[{index}]")
                for index, boundary in enumerate(region.polygons)
            )
        components.extend(
            polygon_to_shapely(parking[parking_id].boundary,
                               f"parking:{parking_id}")
            for parking_id in allowed_ids
        )
        if not components:
            raise ValueError("No authorized drivable geometry")
        # Apply the approved map-specific precision policy.
        # Other maps retain their original strict polygon union.
        region = _normalize_map_v1_region(
            components,
            context.metadata,
        )
        _require_polygonal(region, "Authorized drivable region")

        obstacles = tuple(
            (obstacle.obstacle_id,
             polygon_to_shapely(obstacle.boundary,
                                f"obstacle:{obstacle.obstacle_id}"))
            for obstacle in context.static_obstacles
        )
        object.__setattr__(self, "request", request)
        object.__setattr__(self, "drivable_region", region)
        object.__setattr__(self, "obstacle_polygons", obstacles)
        object.__setattr__(self, "_prepared_region", prep(region))
        object.__setattr__(self, "_prepared_obstacles",
                           tuple((identifier, prep(polygon))
                                 for identifier, polygon in obstacles))

    def footprint_polygon(self, pose: Pose2D) -> Polygon:
        """Use existing rear-axle footprint geometry, with ego safety margin."""
        if type(pose) is not Pose2D:
            raise TypeError("pose must be Pose2D")
        footprint = compute_vehicle_footprint(
            pose, self.request.configuration.vehicle_params,
            include_safety_margin=True,
        )
        return polygon_to_shapely(footprint, "ego safety footprint")

    def classify_polygon(self, geometry: BaseGeometry) -> tuple[tuple[str, ...], bool]:
        """Return intersecting obstacle IDs and lack of full region coverage.

        This method can classify candidate envelopes as well as actual
        footprints. An envelope overlap is not necessarily an actual contact.
        Invalid input/GEOS errors raise rather than certifying safety.
        """
        _require_polygonal(geometry, "Query geometry")
        obstacle_ids = tuple(
            identifier for identifier, prepared in self._prepared_obstacles
            if prepared.intersects(geometry)
        )
        outside = not self._prepared_region.covers(geometry)
        return obstacle_ids, outside

    def check_pose(self, pose: Pose2D) -> CollisionResult:
        """Classify physical contact and full ego footprint coverage."""
        hits, outside = self.classify_polygon(self.footprint_polygon(pose))
        valid = not hits and not outside
        return CollisionResult(
            is_valid=valid, obstacle_ids=hits,
            outside_drivable_region=outside,
            first_invalid_pose=None if valid else pose,
        )
