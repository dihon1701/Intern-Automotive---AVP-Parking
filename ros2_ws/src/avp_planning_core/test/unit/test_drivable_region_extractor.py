"""Persistent tests for Lanelet2 drivable region extraction."""

from pathlib import Path

import lanelet2
import pytest

from lanelet2.core import (
    Area,
    Lanelet,
    LaneletMap,
    LineString3d,
    Point3d,
    getId,
)

from shapely.geometry import Polygon
from shapely.ops import unary_union

from avp_planning_core.map.drivable_region_extractor import (
    extract_road_region,
    extract_maneuver_region,
)

from avp_planning_core.map.parking_area_extractor import (
    extract_parking_areas,
)

from avp_planning_core.models.map_context import DrivableRegion


ROOT = next(
    parent
    for parent in Path(__file__).resolve().parents
    if (
        parent
        / "simulation/maps/avp_parking_v1/avp_parking_v1.osm"
    ).is_file()
)

MAP_PATH = (
    ROOT
    / "simulation/maps/avp_parking_v1/avp_parking_v1.osm"
)

AREA_TOLERANCE = 1e-3


def model_polygon(model):

    return Polygon(
        [(point.x, point.y) for point in model.exterior],
        [
            [(point.x, point.y) for point in ring]
            for ring in model.holes
        ],
    )


def region_geometry(region):

    assert isinstance(region, DrivableRegion)

    return unary_union([
        model_polygon(polygon)
        for polygon in region.polygons
    ])


def rectangle(xmin, ymin, xmax, ymax):

    return [
        (xmin, ymin),
        (xmin, ymax),
        (xmax, ymax),
        (xmax, ymin),
    ]


def make_point(x, y):

    return Point3d(
        getId(),
        float(x),
        float(y),
        0.0,
    )


def make_ring(coordinates):

    points = [
        make_point(x, y)
        for x, y in coordinates
    ]

    return [
        LineString3d(
            getId(),
            [
                points[index],
                points[(index + 1) % len(points)],
            ],
        )
        for index in range(len(points))
    ]


def make_area(
    exterior,
    holes=(),
    role="maneuver_area",
):

    area = Area(
        getId(),
        make_ring(exterior),
        [
            make_ring(hole)
            for hole in holes
        ],
    )

    area.attributes["avp:role"] = role

    return area


def make_road(
    xmin,
    ymin,
    xmax,
    ymax,
    subtype="road",
):

    left = LineString3d(
        getId(),
        [
            make_point(xmin, ymax),
            make_point(xmax, ymax),
        ],
    )

    right = LineString3d(
        getId(),
        [
            make_point(xmin, ymin),
            make_point(xmax, ymin),
        ],
    )

    lanelet = Lanelet(
        getId(),
        left,
        right,
    )

    lanelet.attributes["subtype"] = subtype

    return lanelet


@pytest.fixture(scope="module")
def actual_map():

    projector = (
        lanelet2.projection.LocalCartesianProjector(
            lanelet2.io.Origin(0.0, 0.0, 0.0)
        )
    )

    return lanelet2.io.load(
        str(MAP_PATH),
        projector,
    )


@pytest.fixture(scope="module")
def actual_road(actual_map):

    return extract_road_region(actual_map)


@pytest.fixture(scope="module")
def actual_maneuver(actual_map):

    return extract_maneuver_region(actual_map)


@pytest.fixture(scope="module")
def actual_parking(actual_map):

    return {
        area.parking_id: area
        for area in extract_parking_areas(actual_map)
    }


# ================================================================
# DR-A - ACTUAL MAP GEOMETRY
# ================================================================

def test_actual_road_geometry(actual_road):

    geometry = region_geometry(actual_road)

    assert geometry.is_valid
    assert not geometry.is_empty
    assert len(actual_road.polygons) == 1

    assert geometry.area == pytest.approx(
        272.0000099343183,
        rel=0.0,
        abs=AREA_TOLERANCE,
    )

    assert not actual_road.polygons[0].holes


def test_actual_maneuver_geometry(actual_maneuver):

    geometry = region_geometry(actual_maneuver)

    assert geometry.is_valid
    assert not geometry.is_empty
    assert len(actual_maneuver.polygons) == 1

    assert geometry.area == pytest.approx(
        464.0000208769426,
        rel=0.0,
        abs=AREA_TOLERANCE,
    )

    assert not actual_maneuver.polygons[0].holes


def test_actual_road_containment_within_tolerance(
    actual_road,
    actual_maneuver,
):

    road = region_geometry(actual_road)
    maneuver = region_geometry(actual_maneuver)

    # MR-I01: do not assume exact covers().
    assert (
        road.difference(maneuver).area
        <= AREA_TOLERANCE
    )


@pytest.mark.parametrize(
    "parking_id",
    [f"P{index:02d}" for index in range(1, 13)],
)
def test_actual_parking_interior_excluded(
    actual_maneuver,
    actual_parking,
    parking_id,
):

    maneuver = region_geometry(actual_maneuver)

    parking = model_polygon(
        actual_parking[parking_id].boundary
    )

    assert (
        parking.intersection(maneuver).area
        <= AREA_TOLERANCE
    )


# ================================================================
# DR-B - UNION AND FILTERING
# ================================================================

@pytest.mark.parametrize(
    "offset,expected_area,expected_components",
    [
        (0, 100.0, 1),
        (5, 150.0, 1),
        (10, 200.0, 1),
        (20, 200.0, 2),
    ],
    ids=[
        "identical",
        "overlapping",
        "edge-adjacent",
        "disconnected",
    ],
)
def test_maneuver_polygon_union(
    offset,
    expected_area,
    expected_components,
):

    lanelet_map = LaneletMap()

    lanelet_map.add(
        make_area(rectangle(0, 0, 10, 10))
    )

    lanelet_map.add(
        make_area(
            rectangle(offset, 0, offset + 10, 10)
        )
    )

    region = extract_maneuver_region(lanelet_map)

    geometry = region_geometry(region)

    assert geometry.is_valid
    assert len(region.polygons) == expected_components
    assert geometry.area == pytest.approx(expected_area)


@pytest.mark.parametrize(
    "offset,expected_area,expected_components",
    [
        (0, 40.0, 1),
        (5, 60.0, 1),
        (10, 80.0, 1),
        (20, 80.0, 2),
    ],
    ids=[
        "identical",
        "overlapping",
        "edge-adjacent",
        "disconnected",
    ],
)
def test_road_polygon_union(
    offset,
    expected_area,
    expected_components,
):

    lanelet_map = LaneletMap()

    lanelet_map.add(
        make_road(0, 0, 10, 4)
    )

    lanelet_map.add(
        make_road(offset, 0, offset + 10, 4)
    )

    region = extract_road_region(lanelet_map)

    geometry = region_geometry(region)

    assert geometry.is_valid
    assert len(region.polygons) == expected_components
    assert geometry.area == pytest.approx(expected_area)


@pytest.mark.parametrize(
    "role",
    ["parking_area", "other_area"],
)
def test_non_maneuver_area_excluded(role):

    lanelet_map = LaneletMap()

    lanelet_map.add(
        make_area(rectangle(0, 0, 10, 10))
    )

    lanelet_map.add(
        make_area(
            rectangle(20, 0, 30, 10),
            role=role,
        )
    )

    region = extract_maneuver_region(lanelet_map)

    assert len(region.polygons) == 1

    assert region_geometry(region).area == pytest.approx(
        100.0
    )


@pytest.mark.parametrize(
    "subtype",
    ["walkway", "crosswalk"],
)
def test_non_road_lanelet_excluded(subtype):

    lanelet_map = LaneletMap()

    lanelet_map.add(
        make_road(0, 0, 10, 4)
    )

    lanelet_map.add(
        make_road(
            20, 0, 30, 4,
            subtype=subtype,
        )
    )

    region = extract_road_region(lanelet_map)

    assert len(region.polygons) == 1

    assert region_geometry(region).area == pytest.approx(
        40.0
    )


# ================================================================
# DR-C - HOLES AND MULTIPOLYGON
# ================================================================

def test_single_hole_preserved():

    lanelet_map = LaneletMap()

    lanelet_map.add(
        make_area(
            rectangle(0, 0, 10, 10),
            holes=[
                list(reversed(
                    rectangle(3, 3, 7, 7)
                ))
            ],
        )
    )

    region = extract_maneuver_region(lanelet_map)

    assert len(region.polygons) == 1
    assert len(region.polygons[0].holes) == 1

    assert region_geometry(region).area == pytest.approx(
        84.0
    )


def test_multiple_holes_preserved():

    lanelet_map = LaneletMap()

    lanelet_map.add(
        make_area(
            rectangle(0, 0, 10, 10),
            holes=[
                list(reversed(
                    rectangle(1, 1, 3, 3)
                )),
                list(reversed(
                    rectangle(6, 6, 8, 8)
                )),
            ],
        )
    )

    region = extract_maneuver_region(lanelet_map)

    assert len(region.polygons) == 1
    assert len(region.polygons[0].holes) == 2

    assert region_geometry(region).area == pytest.approx(
        92.0
    )


def test_multipolygon_with_hole_preserved():

    lanelet_map = LaneletMap()

    lanelet_map.add(
        make_area(
            rectangle(0, 0, 10, 10),
            holes=[
                list(reversed(
                    rectangle(3, 3, 7, 7)
                ))
            ],
        )
    )

    lanelet_map.add(
        make_area(
            rectangle(20, 0, 30, 10)
        )
    )

    region = extract_maneuver_region(lanelet_map)

    geometry = region_geometry(region)

    assert geometry.geom_type == "MultiPolygon"
    assert len(region.polygons) == 2

    assert sorted(
        len(polygon.holes)
        for polygon in region.polygons
    ) == [0, 1]

    assert geometry.area == pytest.approx(184.0)


def test_union_fills_hole_when_covered():

    lanelet_map = LaneletMap()

    lanelet_map.add(
        make_area(
            rectangle(0, 0, 10, 10),
            holes=[
                list(reversed(
                    rectangle(3, 3, 7, 7)
                ))
            ],
        )
    )

    lanelet_map.add(
        make_area(
            rectangle(3, 3, 7, 7)
        )
    )

    region = extract_maneuver_region(lanelet_map)

    assert len(region.polygons) == 1
    assert not region.polygons[0].holes

    assert region_geometry(region).area == pytest.approx(
        100.0
    )


# ================================================================
# DR-D - INVALID GEOMETRY
# ================================================================

@pytest.mark.parametrize(
    "coordinates",
    [
        [
            (0, 0),
            (10, 10),
            (0, 10),
            (10, 0),
        ],
        [
            (0, 0),
            (5, 0),
            (10, 0),
        ],
    ],
    ids=["self-intersection", "zero-area"],
)
def test_invalid_maneuver_polygon_rejected(coordinates):

    lanelet_map = LaneletMap()

    lanelet_map.add(
        make_area(coordinates)
    )

    with pytest.raises(ValueError):
        extract_maneuver_region(lanelet_map)


def test_hole_outside_exterior_rejected():

    lanelet_map = LaneletMap()

    lanelet_map.add(
        make_area(
            rectangle(0, 0, 10, 10),
            holes=[
                list(reversed(
                    rectangle(20, 20, 22, 22)
                ))
            ],
        )
    )

    with pytest.raises(ValueError):
        extract_maneuver_region(lanelet_map)


def test_disconnected_outer_boundary_rejected():

    boundary = make_ring(
        rectangle(0, 0, 10, 10)
    )

    boundary[1] = LineString3d(
        getId(),
        [
            make_point(20, 20),
            make_point(30, 20),
        ],
    )

    lanelet_map = LaneletMap()

    area = Area(getId(), boundary, [])
    area.attributes["avp:role"] = "maneuver_area"

    lanelet_map.add(area)

    with pytest.raises(ValueError):
        extract_maneuver_region(lanelet_map)


def test_unclosed_outer_boundary_rejected():

    boundary = make_ring(
        rectangle(0, 0, 10, 10)
    )

    lanelet_map = LaneletMap()

    area = Area(getId(), boundary[:-1], [])
    area.attributes["avp:role"] = "maneuver_area"

    lanelet_map.add(area)

    with pytest.raises(ValueError):
        extract_maneuver_region(lanelet_map)


@pytest.mark.parametrize(
    "extractor",
    [
        extract_road_region,
        extract_maneuver_region,
    ],
)
def test_empty_map_rejected(extractor):

    with pytest.raises(ValueError):
        extractor(LaneletMap())


def test_map_without_road_lanelets_rejected():

    lanelet_map = LaneletMap()

    lanelet_map.add(
        make_road(
            0, 0, 10, 4,
            subtype="walkway",
        )
    )

    with pytest.raises(ValueError):
        extract_road_region(lanelet_map)


def test_map_without_maneuver_areas_rejected():

    lanelet_map = LaneletMap()

    lanelet_map.add(
        make_area(
            rectangle(0, 0, 10, 10),
            role="parking_area",
        )
    )

    with pytest.raises(ValueError):
        extract_maneuver_region(lanelet_map)
