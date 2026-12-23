"""Geometric operations for rectangular AVP parking areas."""

import math

from shapely.geometry import LineString, Polygon

from ..models.geometry import Point2D, Polygon2D, Pose2D


# Numerical tolerance for map geometry in meters.
GEOMETRY_TOLERANCE_M = 1e-6

# Dimensionless tolerance for perpendicularity.
ORTHOGONALITY_TOLERANCE = 1e-6


def _rectangle_vertices(
    boundary: Polygon2D,
) -> tuple[Point2D, ...]:
    """Return four rectangle vertices without a closing vertex."""

    if type(boundary) is not Polygon2D:
        raise TypeError("boundary must be a Polygon2D")

    if boundary.holes:
        raise ValueError("Parking areas must not contain holes")

    vertices = boundary.exterior

    if vertices[0] == vertices[-1]:
        vertices = vertices[:-1]

    if len(vertices) != 4 or len(set(vertices)) != 4:
        raise ValueError(
            "Parking area must have four distinct vertices"
        )

    return vertices


def _parking_polygon(boundary: Polygon2D) -> Polygon:
    """Construct and validate a rectangular parking polygon."""

    vertices = _rectangle_vertices(boundary)

    polygon = Polygon(
        [(point.x, point.y) for point in vertices]
    )

    if (
        not polygon.is_valid
        or polygon.is_empty
        or not math.isfinite(polygon.area)
        or polygon.area <= 0.0
    ):
        raise ValueError("Invalid parking polygon")

    edges = []

    for index in range(4):

        first = vertices[index]
        second = vertices[(index + 1) % 4]

        dx = second.x - first.x
        dy = second.y - first.y

        length = math.hypot(dx, dy)

        if (
            not math.isfinite(length)
            or length <= GEOMETRY_TOLERANCE_M
        ):
            raise ValueError("Degenerate parking edge")

        edges.append((dx / length, dy / length))

    # Every pair of adjacent edges must be perpendicular.
    for index in range(4):

        first = edges[index]
        second = edges[(index + 1) % 4]

        dot_product = (
            first[0] * second[0]
            + first[1] * second[1]
        )

        if abs(dot_product) > ORTHOGONALITY_TOLERANCE:
            raise ValueError(
                "Parking polygon must be rectangular"
            )

    return polygon


def compute_parking_center(
    boundary: Polygon2D,
) -> Point2D:
    """Compute the geometric centroid of a parking rectangle."""

    polygon = _parking_polygon(boundary)

    centroid = polygon.centroid

    return Point2D(
        float(centroid.x),
        float(centroid.y),
    )


def _validate_entrance(
    boundary: Polygon2D,
    entrance: tuple[Point2D, Point2D],
) -> None:
    """Require the entrance to coincide with one complete edge."""

    if type(entrance) is not tuple or len(entrance) != 2:
        raise TypeError(
            "entrance must be a tuple of two Point2D objects"
        )

    if any(type(point) is not Point2D for point in entrance):
        raise TypeError("Invalid entrance point type")

    first, second = entrance

    if math.hypot(
        second.x - first.x,
        second.y - first.y,
    ) <= GEOMETRY_TOLERANCE_M:
        raise ValueError("Degenerate parking entrance")

    entrance_line = LineString([
        (first.x, first.y),
        (second.x, second.y),
    ])

    vertices = _rectangle_vertices(boundary)

    matching_edges = 0

    for index in range(4):

        start = vertices[index]
        end = vertices[(index + 1) % 4]

        edge = LineString([
            (start.x, start.y),
            (end.x, end.y),
        ])

        if (
            entrance_line.hausdorff_distance(edge)
            <= GEOMETRY_TOLERANCE_M
        ):
            matching_edges += 1

    if matching_edges != 1:
        raise ValueError(
            "Entrance must match exactly one parking edge"
        )


def compute_parking_inward_yaw(
    boundary: Polygon2D,
    entrance: tuple[Point2D, Point2D],
) -> float:
    """Compute the inward-facing entrance normal.

    Independent of polygon winding and entrance point order.
    """

    center = compute_parking_center(boundary)

    _validate_entrance(boundary, entrance)

    first, second = entrance

    dx = second.x - first.x
    dy = second.y - first.y

    width = math.hypot(dx, dy)

    # Unit tangent along the entrance.
    tx = dx / width
    ty = dy / width

    # One of the two possible unit normals.
    nx = -ty
    ny = tx

    # Entrance midpoint.
    mx = (first.x + second.x) / 2.0
    my = (first.y + second.y) / 2.0

    # Vector from entrance midpoint to parking centroid.
    vx = center.x - mx
    vy = center.y - my

    dot_product = nx * vx + ny * vy

    if abs(dot_product) <= GEOMETRY_TOLERANCE_M:
        raise ValueError(
            "Cannot determine parking inward orientation"
        )

    # Reverse the normal when it points outside.
    if dot_product < 0.0:
        nx = -nx
        ny = -ny

    yaw = math.atan2(ny, nx)

    # Reuse the approved yaw normalization.
    return Pose2D(0.0, 0.0, yaw).yaw
