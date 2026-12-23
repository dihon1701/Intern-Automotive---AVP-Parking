"""Validated polygon triangulation for RViz2 visualization.

This module converts planning geometry into triangle meshes without
modifying the original planning geometry.

Delaunay triangulation is not constrained. Therefore, every generated
mesh must pass containment, coverage, and overlap validation.
"""

import math

from shapely.errors import GEOSException
from shapely.geometry import Polygon
from shapely.ops import triangulate, unary_union

from avp_planning_core.models.geometry import Point2D, Polygon2D


VISUALIZATION_AREA_TOLERANCE_M2 = 1e-9

Triangle2D = tuple[Point2D, Point2D, Point2D]


class PolygonTriangulationError(ValueError):
    """Raised when a valid visualization mesh cannot be generated."""


def _validate_polygon(
    polygon: Polygon,
    *,
    context: str,
) -> None:
    """Reject empty, invalid, or degenerate geometry."""

    if polygon.is_empty:
        raise PolygonTriangulationError(
            f"{context}: empty polygon"
        )

    if not polygon.is_valid:
        raise PolygonTriangulationError(
            f"{context}: invalid polygon"
        )

    area = float(polygon.area)

    if not math.isfinite(area) or area <= 0.0:
        raise PolygonTriangulationError(
            f"{context}: invalid polygon area"
        )


def _to_shapely_polygon(
    polygon: Polygon2D,
) -> Polygon:
    """Convert Polygon2D without modifying its coordinates."""

    exterior = [
        (point.x, point.y)
        for point in polygon.exterior
    ]

    holes = [
        [
            (point.x, point.y)
            for point in ring
        ]
        for ring in polygon.holes
    ]

    geometry = Polygon(
        shell=exterior,
        holes=holes,
    )

    _validate_polygon(
        geometry,
        context="Source geometry",
    )

    return geometry


def _signed_double_area(
    triangle: Triangle2D,
) -> float:
    """Return twice the signed triangle area."""

    a, b, c = triangle

    return (
        (b.x - a.x) * (c.y - a.y)
        - (b.y - a.y) * (c.x - a.x)
    )


def _normalize_triangle(
    triangle: Polygon,
) -> Triangle2D:
    """Return a CCW triangle with a deterministic starting vertex."""

    if len(triangle.interiors) != 0:
        raise PolygonTriangulationError(
            "Triangle contains interior rings"
        )

    coordinates = list(triangle.exterior.coords)[:-1]

    if len(coordinates) != 3:
        raise PolygonTriangulationError(
            "Generated geometry is not a triangle"
        )

    points = tuple(
        Point2D(float(x), float(y))
        for x, y in coordinates
    )

    signed_area = _signed_double_area(points)

    if not math.isfinite(signed_area) or signed_area == 0.0:
        raise PolygonTriangulationError(
            "Degenerate triangle orientation"
        )

    if signed_area < 0.0:
        points = (
            points[0],
            points[2],
            points[1],
        )

    first_index = min(
        range(3),
        key=lambda index: (
            points[index].x,
            points[index].y,
        ),
    )

    return (
        points[first_index],
        points[(first_index + 1) % 3],
        points[(first_index + 2) % 3],
    )


def _triangle_sort_key(
    triangle: Triangle2D,
) -> tuple[tuple[float, float], ...]:
    """Return a deterministic triangle ordering key."""

    return tuple(
        (point.x, point.y)
        for point in triangle
    )


def _validate_mesh(
    source: Polygon,
    triangles: tuple[Polygon, ...],
) -> None:
    """Validate containment, coverage, and non-overlap."""

    if not triangles:
        raise PolygonTriangulationError(
            "No valid triangles generated"
        )

    for triangle in triangles:
        _validate_polygon(
            triangle,
            context="Generated triangle",
        )

        if not source.covers(triangle):
            raise PolygonTriangulationError(
                "Triangle extends outside source polygon"
            )

    mesh = unary_union(triangles)

    if mesh.is_empty or not mesh.is_valid:
        raise PolygonTriangulationError(
            "Invalid triangle mesh union"
        )

    mesh_area = float(mesh.area)

    coverage_error = float(
        source.symmetric_difference(mesh).area
    )

    triangle_area_sum = math.fsum(
        float(triangle.area)
        for triangle in triangles
    )

    overlap_error = abs(
        triangle_area_sum - mesh_area
    )

    if not all(
        math.isfinite(value)
        for value in (
            mesh_area,
            coverage_error,
            triangle_area_sum,
            overlap_error,
        )
    ):
        raise PolygonTriangulationError(
            "Non-finite triangle mesh metrics"
        )

    if mesh_area <= 0.0:
        raise PolygonTriangulationError(
            "Non-positive triangle mesh area"
        )

    if coverage_error > VISUALIZATION_AREA_TOLERANCE_M2:
        raise PolygonTriangulationError(
            "Incomplete polygon triangulation: "
            f"coverage error={coverage_error:.12e} m^2"
        )

    if overlap_error > VISUALIZATION_AREA_TOLERANCE_M2:
        raise PolygonTriangulationError(
            "Overlapping triangle mesh: "
            f"overlap error={overlap_error:.12e} m^2"
        )


def triangulate_polygon(
    polygon: Polygon2D,
) -> tuple[Triangle2D, ...]:
    """Convert a valid Polygon2D into a validated CCW triangle mesh.

    The original polygon is never repaired, buffered, or snapped.

    Only triangles fully covered by the source polygon are retained.
    The resulting mesh must satisfy the visualization-only area
    tolerance for coverage and overlap.

    Returns:
        Deterministically ordered, counter-clockwise triangles.

    Raises:
        TypeError:
            If polygon is not a Polygon2D.

        PolygonTriangulationError:
            If source geometry is invalid or a complete, valid mesh
            cannot be generated using the selected triangulation.
    """

    if type(polygon) is not Polygon2D:
        raise TypeError(
            "polygon must be a Polygon2D"
        )

    try:
        source = _to_shapely_polygon(polygon)

        candidates = triangulate(
            source,
            tolerance=0.0,
            edges=False,
        )

        accepted = []

        for candidate in candidates:
            _validate_polygon(
                candidate,
                context="Delaunay candidate",
            )

            if source.covers(candidate):
                accepted.append(candidate)

        normalized = tuple(
            sorted(
                (
                    _normalize_triangle(triangle)
                    for triangle in accepted
                ),
                key=_triangle_sort_key,
            )
        )

        output_geometry = tuple(
            Polygon([
                (point.x, point.y)
                for point in triangle
            ])
            for triangle in normalized
        )

        _validate_mesh(
            source,
            output_geometry,
        )

        return normalized

    except GEOSException as exc:
        raise PolygonTriangulationError(
            f"GEOS triangulation failure: {exc}"
        ) from exc
