"""Convert Lanelet2 parking areas into planning core models."""

from __future__ import annotations

from typing import TYPE_CHECKING

from ..models.geometry import Point2D, Polygon2D
from ..models.map_context import ParkingArea

from .parking_geometry import compute_parking_inward_yaw

if TYPE_CHECKING:
    from lanelet2.core import Area, LaneletMap


def _required_attribute(
    attributes,
    key: str,
) -> str:
    """Read a mandatory Lanelet2 attribute."""

    if key not in attributes:
        raise ValueError(
            f"Missing required attribute: {key}"
        )

    value = str(attributes[key])

    if not value.strip():
        raise ValueError(
            f"Empty required attribute: {key}"
        )

    return value


def _extract_boundary(area: Area) -> Polygon2D:
    """Build an ordered polygon from outer boundary lines."""

    if len(area.innerBounds) != 0:
        raise ValueError(
            f"Parking area {area.id} contains inner boundaries"
        )

    points = []
    first_point_id = None
    previous_point_id = None

    for line in area.outerBound:

        line_points = list(line)

        if len(line_points) < 2:
            raise ValueError(
                f"Invalid boundary line: {line.id}"
            )

        if previous_point_id is None:

            first_point_id = line_points[0].id

        elif line_points[0].id != previous_point_id:

            raise ValueError(
                f"Disconnected boundary in area {area.id}"
            )

        for point in line_points:

            if points and point.id == previous_point_id:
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
            f"Unclosed parking boundary: {area.id}"
        )

    # Polygon2D supports an open ring representation.
    return Polygon2D(tuple(points[:-1]))


def _extract_entrance(
    area: Area,
    parking_id: str,
) -> tuple[Point2D, Point2D]:
    """Find the uniquely tagged parking entrance."""

    candidates = []

    for line in area.outerBound:

        attributes = line.attributes

        if (
            "avp:role" in attributes
            and str(attributes["avp:role"])
            == "parking_entrance"
        ):
            candidates.append(line)

    if len(candidates) != 1:
        raise ValueError(
            f"{parking_id}: expected exactly one entrance"
        )

    entrance_line = candidates[0]

    entrance_parking_id = _required_attribute(
        entrance_line.attributes,
        "avp:parking_id",
    )

    if entrance_parking_id != parking_id:
        raise ValueError(
            f"{parking_id}: entrance parking ID mismatch"
        )

    points = list(entrance_line)

    if len(points) != 2:
        raise ValueError(
            f"{parking_id}: entrance must have two points"
        )

    endpoints = tuple(
        Point2D(float(point.x), float(point.y))
        for point in points
    )

    # Deterministic ordering, independent of Area winding.
    first, second = sorted(
        endpoints,
        key=lambda point: (point.x, point.y),
    )

    return first, second


def _extract_approach_ids(
    area: Area,
) -> tuple[int, ...]:
    """Parse the custom approach-lanelet association."""

    raw_value = _required_attribute(
        area.attributes,
        "avp:approach_lanelet_ids",
    )

    try:
        lanelet_ids = tuple(
            int(value.strip())
            for value in raw_value.split(",")
        )

    except ValueError as exc:

        raise ValueError(
            f"Invalid approach IDs in area {area.id}"
        ) from exc

    if (
        not lanelet_ids
        or 0 in lanelet_ids
        or len(set(lanelet_ids)) != len(lanelet_ids)
    ):
        raise ValueError(
            f"Invalid approach IDs in area {area.id}"
        )

    return lanelet_ids


def extract_parking_area(area: Area) -> ParkingArea:
    """Convert a tagged Lanelet2 Area to a ParkingArea."""

    role = _required_attribute(
        area.attributes,
        "avp:role",
    )

    if role != "parking_area":
        raise ValueError(
            f"Area {area.id} is not a parking area"
        )

    subtype = _required_attribute(
        area.attributes,
        "subtype",
    )

    if subtype != "parking":
        raise ValueError(
            f"Invalid parking subtype in area {area.id}"
        )

    parking_id = _required_attribute(
        area.attributes,
        "avp:parking_id",
    )

    boundary = _extract_boundary(area)

    entrance = _extract_entrance(
        area,
        parking_id,
    )

    inward_yaw = compute_parking_inward_yaw(
        boundary,
        entrance,
    )

    approach_ids = _extract_approach_ids(area)

    return ParkingArea(
        area_id=int(area.id),
        parking_id=parking_id,
        boundary=boundary,
        entrance=entrance,
        inward_yaw=inward_yaw,
        approach_lanelet_ids=approach_ids,
    )


def extract_parking_areas(
    lanelet_map: LaneletMap,
) -> tuple[ParkingArea, ...]:
    """Extract all parking areas from a loaded Lanelet2 map."""

    parking_areas = []

    known_lanelet_ids = {
        int(lanelet.id)
        for lanelet in lanelet_map.laneletLayer
    }

    for area in lanelet_map.areaLayer:

        attributes = area.attributes

        if (
            "avp:role" not in attributes
            or str(attributes["avp:role"]) != "parking_area"
        ):
            continue

        parking_area = extract_parking_area(area)

        if not set(
            parking_area.approach_lanelet_ids
        ).issubset(known_lanelet_ids):

            raise ValueError(
                f"{parking_area.parking_id}: "
                "unknown approach lanelet"
            )

        parking_areas.append(parking_area)

    if not parking_areas:
        raise ValueError("Map contains no parking areas")

    parking_ids = [
        area.parking_id
        for area in parking_areas
    ]

    if len(set(parking_ids)) != len(parking_ids):
        raise ValueError("Duplicate parking identifiers")

    return tuple(
        sorted(
            parking_areas,
            key=lambda area: area.parking_id,
        )
    )
