"""Repository-backed ROS2 map marker generation."""

import math
import warnings

from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from lanelet2.core import LaneletMap

from avp_planning_core.models.geometry import Point2D
from avp_planning_core.models.map_context import MapContext
from avp_planning_core.models.enums import ParkingOccupancy
from avp_planning_core.map.parking_occupancy import (
    compute_parking_occupancy,
)

from .polygon_triangulation import (
    PolygonTriangulationError,
    triangulate_polygon,
)


ROAD_COLOR = (0.392, 0.455, 0.545, 0.35)
MANEUVER_COLOR = (0.231, 0.510, 0.965, 0.18)
BOUNDARY_COLOR = (0.85, 0.88, 0.92, 1.0)
CENTERLINE_COLOR = (0.92, 0.70, 0.03, 1.0)
LABEL_COLOR = (0.95, 0.96, 0.98, 1.0)
ENTRANCE_COLOR = (0.024, 0.714, 0.831, 1.0)
ORIENTATION_COLOR = (0.545, 0.361, 0.965, 1.0)
OBSTACLE_COLOR = (0.863, 0.149, 0.149, 0.85)

OCCUPANCY_COLORS = {
    ParkingOccupancy.FREE:
        (0.086, 0.639, 0.290, 0.25),
    ParkingOccupancy.OCCUPIED:
        (0.863, 0.149, 0.149, 0.25),
    ParkingOccupancy.UNKNOWN:
        (0.918, 0.702, 0.031, 0.25),
}

ORIENTATION_ARROW_LENGTH_M = 1.5


def _point(x, y, z):
    return Point(
        x=float(x),
        y=float(y),
        z=float(z),
    )


def _opaque(color):
    return (*color[:3], 1.0)


def _center(points):
    return (
        math.fsum(p.x for p in points) / len(points),
        math.fsum(p.y for p in points) / len(points),
    )


class _MarkerBuilder:
    """Allocate marker IDs independently for each namespace."""

    def __init__(self, frame_id):
        self.frame_id = frame_id
        self.markers = []
        self.next_ids = {}

    def create(self, namespace, marker_type, color):
        marker = Marker()

        marker.header.frame_id = self.frame_id
        marker.ns = namespace

        marker.id = self.next_ids.get(namespace, 0)
        self.next_ids[namespace] = marker.id + 1

        marker.type = marker_type
        marker.action = Marker.ADD

        marker.pose.orientation.w = 1.0

        marker.scale.x = 1.0
        marker.scale.y = 1.0
        marker.scale.z = 1.0

        marker.color = ColorRGBA(
            r=float(color[0]),
            g=float(color[1]),
            b=float(color[2]),
            a=float(color[3]),
        )

        return marker

    def append(self, marker):
        self.markers.append(marker)

    def line(
        self,
        namespace,
        points,
        color,
        z,
        width=0.05,
        *,
        closed=False,
        marker_type=Marker.LINE_STRIP,
    ):
        points = tuple(points)

        if len(points) < 2:
            raise ValueError(
                f"{namespace}: insufficient line points"
            )

        marker = self.create(
            namespace,
            marker_type,
            color,
        )

        marker.scale.x = float(width)

        marker.points = [
            _point(p.x, p.y, z)
            for p in points
        ]

        if closed and points[0] != points[-1]:
            marker.points.append(
                _point(
                    points[0].x,
                    points[0].y,
                    z,
                )
            )

        self.append(marker)

    def polygon(
        self,
        polygon,
        surface_namespace,
        outline_namespace,
        color,
        surface_z,
        outline_z,
        *,
        outline_width=0.05,
    ):
        # Outlines are always retained, including interior rings.
        for ring in (polygon.exterior, *polygon.holes):
            self.line(
                outline_namespace,
                ring,
                _opaque(color),
                outline_z,
                outline_width,
                closed=True,
            )

        try:
            triangles = triangulate_polygon(polygon)

        except PolygonTriangulationError as exc:
            warnings.warn(
                f"{surface_namespace}: fill omitted: {exc}",
                RuntimeWarning,
                stacklevel=2,
            )
            return

        marker = self.create(
            surface_namespace,
            Marker.TRIANGLE_LIST,
            color,
        )

        marker.points = [
            _point(p.x, p.y, surface_z)
            for triangle in triangles
            for p in triangle
        ]

        self.append(marker)

    def label(self, namespace, text, x, y):
        marker = self.create(
            namespace,
            Marker.TEXT_VIEW_FACING,
            LABEL_COLOR,
        )

        marker.pose.position = _point(x, y, 0.50)
        marker.scale.z = 0.45
        marker.text = str(text)

        self.append(marker)

    def arrow(self, namespace, x, y, yaw):
        marker = self.create(
            namespace,
            Marker.ARROW,
            ORIENTATION_COLOR,
        )

        length = ORIENTATION_ARROW_LENGTH_M

        marker.points = [
            _point(x, y, 0.10),
            _point(
                x + length * math.cos(yaw),
                y + length * math.sin(yaw),
                0.10,
            ),
        ]

        marker.scale.x = 0.08
        marker.scale.y = 0.20
        marker.scale.z = 0.30

        self.append(marker)


def _build_regions(builder, context):
    for polygon in context.road_region.polygons:
        builder.polygon(
            polygon,
            "road_region",
            "road_region_outline",
            ROAD_COLOR,
            0.02,
            0.04,
        )

    for polygon in context.maneuver_region.polygons:
        builder.polygon(
            polygon,
            "maneuver_region",
            "maneuver_region_outline",
            MANEUVER_COLOR,
            0.01,
            0.04,
        )


def _build_lanelets(builder, context, lanelet_map):
    for lanelet_id in sorted(context.lanelet_ids):
        lanelet = lanelet_map.laneletLayer[lanelet_id]

        for boundary in (
            lanelet.leftBound,
            lanelet.rightBound,
        ):
            points = tuple(
                Point2D(float(p.x), float(p.y))
                for p in boundary
            )

            builder.line(
                "lanelet_boundaries",
                points,
                BOUNDARY_COLOR,
                0.05,
            )

        centerline = tuple(
            Point2D(float(p.x), float(p.y))
            for p in lanelet.centerline
        )

        builder.line(
            "lanelet_centerlines",
            centerline,
            CENTERLINE_COLOR,
            0.06,
            0.04,
        )

        x, y = _center(centerline)

        builder.label(
            "lanelet_labels",
            lanelet_id,
            x,
            y,
        )


def _build_parking(builder, context):
    for parking in sorted(
        context.parking_areas,
        key=lambda p: p.parking_id,
    ):
        occupancy = compute_parking_occupancy(
            parking,
            context.static_obstacles,
        )

        color = OCCUPANCY_COLORS[occupancy]

        builder.polygon(
            parking.boundary,
            "parking_surfaces",
            "parking_boundaries",
            color,
            0.03,
            0.07,
        )

        x, y = _center(parking.boundary.exterior)

        builder.label(
            "parking_labels",
            parking.parking_id,
            x,
            y,
        )

        entrance = parking.entrance

        builder.line(
            "parking_entrances",
            entrance,
            ENTRANCE_COLOR,
            0.08,
            0.12,
            marker_type=Marker.LINE_LIST,
        )

        midpoint_x, midpoint_y = _center(entrance)

        builder.arrow(
            "parking_orientation",
            midpoint_x,
            midpoint_y,
            parking.inward_yaw,
        )


def _build_obstacles(builder, context):
    for obstacle in sorted(
        context.static_obstacles,
        key=lambda o: o.obstacle_id,
    ):
        builder.polygon(
            obstacle.boundary,
            "static_obstacles",
            "static_obstacle_outlines",
            OBSTACLE_COLOR,
            0.12,
            0.13,
            outline_width=0.07,
        )


def build_map_markers(
    map_context: MapContext,
    lanelet_map: LaneletMap,
) -> MarkerArray:
    """Convert repository geometry to a static MarkerArray.

    This function does not load maps, publish messages, modify
    planning geometry, or regenerate static obstacles.

    A failed polygon triangulation retains its outlines and
    emits a warning instead of displaying an incorrect fill.
    """

    if type(map_context) is not MapContext:
        raise TypeError(
            "map_context must be a MapContext"
        )

    if not isinstance(lanelet_map, LaneletMap):
        raise TypeError(
            "lanelet_map must be a LaneletMap"
        )

    builder = _MarkerBuilder(
        map_context.metadata.frame_id
    )

    _build_regions(builder, map_context)
    _build_lanelets(builder, map_context, lanelet_map)
    _build_parking(builder, map_context)
    _build_obstacles(builder, map_context)

    return MarkerArray(markers=builder.markers)
