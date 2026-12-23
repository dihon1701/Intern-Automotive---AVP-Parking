"""Persistent tests using in-memory Lanelet2 primitives."""

import math

import pytest

from lanelet2.core import (
    Area,
    AttributeMap,
    Lanelet,
    LaneletMap,
    LineString3d,
    Point3d,
)

from avp_planning_core.map.parking_area_extractor import (
    extract_parking_area,
    extract_parking_areas,
)


def attributes(values):
    result = AttributeMap()

    for key, value in values.items():
        result[key] = value

    return result


def make_area(
    *,
    role="parking_area",
    subtype="parking",
    parking_id="P01",
    entrance_id="P01",
    entrance_count=1,
    approach="101,102",
):
    points = [
        Point3d(1001, 0.0, 0.0, 0.0),
        Point3d(1002, 0.0, 6.0, 0.0),
        Point3d(1003, 3.0, 6.0, 0.0),
        Point3d(1004, 3.0, 0.0, 0.0),
    ]

    lines = []

    entrance_indices = (
        [3] if entrance_count == 1
        else [2, 3] if entrance_count == 2
        else []
    )

    for index in range(4):
        tags = {"type": "virtual"}

        if index in entrance_indices:
            tags.update({
                "avp:role": "parking_entrance",
                "avp:parking_id": entrance_id,
            })

        lines.append(
            LineString3d(
                2001 + index,
                [
                    points[index],
                    points[(index + 1) % 4],
                ],
                attributes(tags),
            )
        )

    tags = {
        "subtype": subtype,
        "avp:role": role,
        "avp:parking_id": parking_id,
    }

    if approach is not None:
        tags["avp:approach_lanelet_ids"] = approach

    return Area(
        3001,
        lines,
        [],
        attributes(tags),
    )


def test_extract_parking_area():
    result = extract_parking_area(make_area())

    assert result.area_id == 3001
    assert result.parking_id == "P01"
    assert len(result.boundary.exterior) == 4

    assert result.entrance[0].x == 0.0
    assert result.entrance[1].x == 3.0

    assert result.inward_yaw == pytest.approx(
        math.pi / 2,
        abs=1e-9,
    )

    assert result.approach_lanelet_ids == (101, 102)


@pytest.mark.parametrize(
    "kwargs",
    [
        {"role": "maneuver_area"},
        {"subtype": "road"},
        {"parking_id": ""},
        {"entrance_count": 0},
        {"entrance_count": 2},
        {"entrance_id": "P99"},
        {"approach": None},
        {"approach": "101,abc"},
        {"approach": "101,101"},
        {"approach": "101,0"},
        {"approach": ""},
    ],
)
def test_invalid_area_attributes(kwargs):
    with pytest.raises(ValueError):
        extract_parking_area(make_area(**kwargs))


def make_lanelet(lanelet_id, offset):
    base = 10000 + lanelet_id * 10

    left = LineString3d(
        base + 5,
        [
            Point3d(base + 1, offset, -1.0, 0.0),
            Point3d(base + 2, offset + 5.0, -1.0, 0.0),
        ],
    )

    right = LineString3d(
        base + 6,
        [
            Point3d(base + 3, offset, -3.0, 0.0),
            Point3d(base + 4, offset + 5.0, -3.0, 0.0),
        ],
    )

    return Lanelet(lanelet_id, left, right)


def test_extract_map_parking_areas():
    lanelet_map = LaneletMap()

    lanelet_map.add(make_lanelet(101, 0.0))
    lanelet_map.add(make_lanelet(102, 5.0))
    lanelet_map.add(make_area())

    result = extract_parking_areas(lanelet_map)

    assert len(result) == 1
    assert result[0].parking_id == "P01"


def test_unknown_approach_lanelet():
    lanelet_map = LaneletMap()

    lanelet_map.add(make_lanelet(101, 0.0))
    lanelet_map.add(make_area())

    with pytest.raises(
        ValueError,
        match="unknown approach lanelet",
    ):
        extract_parking_areas(lanelet_map)


def test_map_without_parking_areas():
    with pytest.raises(ValueError):
        extract_parking_areas(LaneletMap())
