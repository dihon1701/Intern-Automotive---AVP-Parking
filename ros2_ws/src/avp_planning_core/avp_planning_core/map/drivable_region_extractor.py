"""Extract polygonal drivable regions from Lanelet2 maps."""

from __future__ import annotations

import math

from typing import TYPE_CHECKING

from shapely.geometry import MultiPolygon, Polygon
from shapely.ops import unary_union

from ..models.geometry import Point2D, Polygon2D
from ..models.map_context import DrivableRegion

if TYPE_CHECKING:
    from lanelet2.core import Area, Lanelet, LaneletMap


def _validate_polygon(
    polygon: Polygon,
    context: str,
) -> Polygon:
    """Reject invalid or degenerate polygon geometry."""

    if polygon.is_empty:
        raise ValueError(
            f"{context}: empty polygon"
        )

    if not polygon.is_valid:
        raise ValueError(
            f"{context}: invalid polygon geometry"
        )

    area = float(polygon.area)

    if not math.isfinite(area) or area <= 0.0:
        raise ValueError(
            f"{context}: invalid polygon area"
        )

    return polygon


def _lanelet_polygon(
    lanelet: Lanelet,
) -> Polygon:
    """Build a polygon from aligned lanelet boundaries."""

    left = tuple(
        Point2D(
            float(point.x),
            float(point.y),
        )
        for point in lanelet.leftBound
    )

    right = tuple(
        Point2D(
            float(point.x),
            float(point.y),
        )
        for point in lanelet.rightBound
    )

    if len(left) < 2 or len(right) < 2:
        raise ValueError(
            f"Lanelet {lanelet.id}: invalid boundaries"
        )

    boundary = left + tuple(reversed(right))

    polygon = Polygon(
        [(point.x, point.y) for point in boundary]
    )

    return _validate_polygon(
        polygon,
        f"Lanelet {lanelet.id}",
    )


def _extract_ring(
    boundary_lines,
    context: str,
) -> tuple[Point2D, ...]:
    """Join ordered boundary lines into an open polygon ring."""

    points = []

    first_point_id = None
    previous_point_id = None

    for line in boundary_lines:

        line_points = list(line)

        if len(line_points) < 2:
            raise ValueError(
                f"{context}: invalid boundary line {line.id}"
            )

        if previous_point_id is None:

            first_point_id = line_points[0].id

        elif line_points[0].id != previous_point_id:

            raise ValueError(
                f"{context}: disconnected boundary"
            )

        for point in line_points:

            if (
                points
                and point.id == previous_point_id
            ):
                continue

            points.append(
                Point2D(
                    float(point.x),
                    float(point.y),
                )
            )

            previous_point_id = point.id

    if (
        not points
        or previous_point_id != first_point_id
    ):
        raise ValueError(
            f"{context}: unclosed boundary"
        )

    # Remove the repeated closing vertex.
    ring = tuple(points[:-1])

    if len(set(ring)) < 3:
        raise ValueError(
            f"{context}: insufficient distinct vertices"
        )

    return ring


def _area_polygon(
    area: Area,
) -> Polygon:
    """Convert a Lanelet2 Area into a polygon with holes."""

    context = f"Area {area.id}"

    exterior = _extract_ring(
        area.outerBound,
        f"{context} exterior",
    )

    holes = tuple(
        _extract_ring(
            inner_boundary,
            f"{context} hole {index}",
        )
        for index, inner_boundary in enumerate(
            area.innerBounds
        )
    )

    polygon = Polygon(
        shell=[
            (point.x, point.y)
            for point in exterior
        ],
        holes=[
            [
                (point.x, point.y)
                for point in ring
            ]
            for ring in holes
        ],
    )

    return _validate_polygon(
        polygon,
        context,
    )


def _polygon_to_model(
    polygon: Polygon,
) -> Polygon2D:
    """Convert a valid Shapely polygon into an immutable model."""

    _validate_polygon(
        polygon,
        "Drivable region component",
    )

    exterior = tuple(
        Point2D(
            float(x),
            float(y),
        )
        for x, y in list(
            polygon.exterior.coords
        )[:-1]
    )

    holes = tuple(
        tuple(
            Point2D(
                float(x),
                float(y),
            )
            for x, y in list(
                interior.coords
            )[:-1]
        )
        for interior in polygon.interiors
    )

    return Polygon2D(
        exterior=exterior,
        holes=holes,
    )


def _union_region(
    polygons: list[Polygon],
    context: str,
) -> DrivableRegion:
    """Merge valid polygonal geometry into a drivable region."""

    if not polygons:
        raise ValueError(
            f"{context}: no source polygons"
        )

    for polygon in polygons:
        _validate_polygon(
            polygon,
            context,
        )

    merged = unary_union(polygons)

    if merged.is_empty:
        raise ValueError(
            f"{context}: empty union"
        )

    if not merged.is_valid:
        raise ValueError(
            f"{context}: invalid union geometry"
        )

    if isinstance(merged, Polygon):

        components = (merged,)

    elif isinstance(merged, MultiPolygon):

        components = tuple(merged.geoms)

    else:

        raise ValueError(
            f"{context}: unsupported union geometry "
            f"{merged.geom_type}"
        )

    # Normalize and sort components for deterministic output.
    components = tuple(
        sorted(
            (
                polygon.normalize()
                for polygon in components
            ),
            key=lambda polygon: (
                polygon.bounds,
                polygon.wkb_hex,
            ),
        )
    )

    return DrivableRegion(
        polygons=tuple(
            _polygon_to_model(polygon)
            for polygon in components
        )
    )


def extract_road_region(
    lanelet_map: LaneletMap,
) -> DrivableRegion:
    """Extract the union of all road lanelet polygons."""

    polygons = []

    for lanelet in sorted(
        lanelet_map.laneletLayer,
        key=lambda item: int(item.id),
    ):

        attributes = lanelet.attributes

        if (
            "subtype" not in attributes
            or str(attributes["subtype"]) != "road"
        ):
            continue

        polygons.append(
            _lanelet_polygon(lanelet)
        )

    return _union_region(
        polygons,
        "Road region",
    )


def extract_maneuver_region(
    lanelet_map: LaneletMap,
) -> DrivableRegion:
    """Extract the union of explicitly tagged maneuver areas."""

    polygons = []

    for area in sorted(
        lanelet_map.areaLayer,
        key=lambda item: int(item.id),
    ):

        attributes = area.attributes

        if (
            "avp:role" not in attributes
            or str(attributes["avp:role"])
            != "maneuver_area"
        ):
            continue

        polygons.append(
            _area_polygon(area)
        )

    return _union_region(
        polygons,
        "Maneuver region",
    )
