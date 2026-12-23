"""Focused tests for map environment models."""

import math

from dataclasses import FrozenInstanceError, replace

import pytest

from avp_planning_core.models.enums import ObstacleType

from avp_planning_core.models.geometry import (
    Point2D,
    Polygon2D,
)

from avp_planning_core.models.obstacles import (
    StaticObstacle,
)

from avp_planning_core.models.map_context import (
    ParkingArea,
    DrivableRegion,
    MapMetadata,
    MapContext,
)


def rectangle(x_min, y_min, x_max, y_max):

    return Polygon2D(
        exterior=(
            Point2D(x_min, y_min),
            Point2D(x_max, y_min),
            Point2D(x_max, y_max),
            Point2D(x_min, y_max),
        )
    )


@pytest.fixture
def parking():

    return ParkingArea(
        area_id=201,
        parking_id="P01",
        boundary=rectangle(0.0, 0.0, 3.0, 6.0),
        entrance=(
            Point2D(0.0, 0.0),
            Point2D(3.0, 0.0),
        ),
        inward_yaw=math.pi / 2.0,
        approach_lanelet_ids=(101,),
    )


@pytest.fixture
def metadata():

    return MapMetadata(
        map_id="test_map",
        map_version="1.0",
        map_sha256="a" * 64,
        frame_id="map",
        projection_type="LocalCartesian",
        origin_latitude=0.0,
        origin_longitude=0.0,
        origin_altitude=0.0,
    )


@pytest.fixture
def context(parking, metadata):

    return MapContext(
        metadata=metadata,
        lanelet_ids=(101, 102),
        parking_areas=(parking,),
        road_region=DrivableRegion(
            polygons=(
                rectangle(-10.0, -5.0, 10.0, 0.0),
            )
        ),
        maneuver_region=DrivableRegion(
            polygons=(
                rectangle(-3.0, -5.0, 6.0, 0.0),
            )
        ),
        static_obstacles=(
            StaticObstacle(
                obstacle_id="pillar_01",
                boundary=rectangle(7.0, -2.0, 8.0, -1.0),
                obstacle_type=ObstacleType.FIXED_OBSTACLE,
            ),
        ),
        scenario_id="scenario_01",
        scenario_sha256="b" * 64,
    )


def test_parking_area(parking):

    assert parking.area_id == 201
    assert parking.parking_id == "P01"
    assert len(parking.entrance) == 2
    assert parking.approach_lanelet_ids == (101,)

    assert parking.inward_yaw == pytest.approx(
        math.pi / 2.0
    )


def test_parking_yaw_normalization(parking):

    updated = replace(
        parking,
        inward_yaw=3.0 * math.pi,
    )

    assert updated.inward_yaw == -math.pi


def test_parking_negative_area_id(parking):

    updated = replace(parking, area_id=-201)

    assert updated.area_id == -201


def test_parking_empty_approach_allowed(parking):

    updated = replace(
        parking,
        approach_lanelet_ids=(),
    )

    assert updated.approach_lanelet_ids == ()


@pytest.mark.parametrize(
    "field,value",
    [
        ("area_id", 0),
        ("parking_id", ""),
        ("entrance", ()),
        ("entrance", (Point2D(0.0, 0.0),)),
        (
            "entrance",
            (
                Point2D(0.0, 0.0),
                Point2D(0.0, 0.0),
            ),
        ),
        ("inward_yaw", math.nan),
        ("approach_lanelet_ids", (0,)),
        ("approach_lanelet_ids", (101, 101)),
    ],
)
def test_invalid_parking_values(
    parking, field, value
):

    with pytest.raises(ValueError):
        replace(parking, **{field: value})


@pytest.mark.parametrize(
    "field,value",
    [
        ("area_id", True),
        ("parking_id", 101),
        ("boundary", ()),
        ("entrance", []),
        ("entrance", ((0, 0), (3, 0))),
        ("inward_yaw", "1.57"),
        ("approach_lanelet_ids", [101]),
        ("approach_lanelet_ids", (True,)),
    ],
)
def test_invalid_parking_types(
    parking, field, value
):

    with pytest.raises(TypeError):
        replace(parking, **{field: value})


def test_multiple_drivable_polygons():

    first = rectangle(0.0, 0.0, 4.0, 4.0)
    second = rectangle(5.0, 0.0, 9.0, 4.0)

    region = DrivableRegion(
        polygons=(first, second)
    )

    assert region.polygons == (first, second)


def test_drivable_region_preserves_holes():

    polygon = Polygon2D(
        exterior=(
            Point2D(0.0, 0.0),
            Point2D(10.0, 0.0),
            Point2D(10.0, 10.0),
            Point2D(0.0, 10.0),
        ),
        holes=(
            (
                Point2D(3.0, 3.0),
                Point2D(3.0, 7.0),
                Point2D(7.0, 7.0),
                Point2D(7.0, 3.0),
            ),
        ),
    )

    region = DrivableRegion(
        polygons=(polygon,)
    )

    assert region.polygons[0] is polygon
    assert len(region.polygons[0].holes) == 1


def test_empty_drivable_region():

    region = DrivableRegion(polygons=())

    assert region.polygons == ()


@pytest.mark.parametrize(
    "polygons",
    [[], (Point2D(0.0, 0.0),)],
)
def test_invalid_drivable_region_types(polygons):

    with pytest.raises(TypeError):
        DrivableRegion(polygons=polygons)


def test_map_metadata(metadata):

    assert metadata.map_id == "test_map"
    assert metadata.frame_id == "map"
    assert metadata.map_sha256 == "a" * 64
    assert metadata.origin_latitude == 0.0


@pytest.mark.parametrize(
    "field,value",
    [
        ("map_id", ""),
        ("map_version", ""),
        ("frame_id", ""),
        ("projection_type", ""),
        ("map_sha256", "invalid"),
        ("map_sha256", "A" * 64),
        ("origin_latitude", 91.0),
        ("origin_longitude", -181.0),
        ("origin_altitude", math.inf),
    ],
)
def test_invalid_metadata_values(
    metadata, field, value
):

    with pytest.raises(ValueError):
        replace(metadata, **{field: value})


@pytest.mark.parametrize(
    "field,value",
    [
        ("map_id", 1),
        ("map_sha256", None),
        ("origin_latitude", True),
    ],
)
def test_invalid_metadata_types(
    metadata, field, value
):

    with pytest.raises(TypeError):
        replace(metadata, **{field: value})


def test_map_context(context):

    assert context.lanelet_ids == (101, 102)
    assert len(context.parking_areas) == 1
    assert len(context.static_obstacles) == 1

    assert context.scenario_id == "scenario_01"
    assert context.scenario_sha256 == "b" * 64


def test_map_context_preserves_separate_regions(context):

    assert (
        context.road_region
        is not context.maneuver_region
    )

    assert len(context.road_region.polygons) == 1
    assert len(context.maneuver_region.polygons) == 1


def test_map_context_without_obstacles(context):

    updated = replace(
        context,
        static_obstacles=(),
    )

    assert updated.static_obstacles == ()


def test_map_context_with_parked_vehicle(context):

    obstacle = StaticObstacle(
        obstacle_id="vehicle_01",
        boundary=rectangle(0.5, 0.5, 2.5, 5.5),
        obstacle_type=ObstacleType.PARKED_VEHICLE,
        parking_id="P01",
    )

    updated = replace(
        context,
        static_obstacles=(obstacle,),
    )

    assert updated.static_obstacles[0].parking_id == "P01"


def test_duplicate_lanelet_ids(context):

    with pytest.raises(ValueError):
        replace(
            context,
            lanelet_ids=(101, 101),
        )


def test_duplicate_area_ids(context, parking):

    with pytest.raises(ValueError):
        replace(
            context,
            parking_areas=(
                parking,
                replace(parking, parking_id="P02"),
            ),
        )


def test_duplicate_parking_ids(context, parking):

    with pytest.raises(ValueError):
        replace(
            context,
            parking_areas=(
                parking,
                replace(parking, area_id=202),
            ),
        )


def test_duplicate_obstacle_ids(context):

    obstacle = context.static_obstacles[0]

    with pytest.raises(ValueError):
        replace(
            context,
            static_obstacles=(obstacle, obstacle),
        )


def test_unknown_approach_lanelet(context, parking):

    with pytest.raises(ValueError):
        replace(
            context,
            parking_areas=(
                replace(
                    parking,
                    approach_lanelet_ids=(999,),
                ),
            ),
        )


def test_unknown_obstacle_parking(context):

    obstacle = replace(
        context.static_obstacles[0],
        parking_id="UNKNOWN",
    )

    with pytest.raises(ValueError):
        replace(
            context,
            static_obstacles=(obstacle,),
        )


@pytest.mark.parametrize(
    "field,value",
    [
        ("scenario_id", ""),
        ("scenario_sha256", "invalid"),
    ],
)
def test_invalid_scenario_identity(
    context, field, value
):

    with pytest.raises(ValueError):
        replace(context, **{field: value})


@pytest.mark.parametrize(
    "field,value",
    [
        ("metadata", None),
        ("lanelet_ids", [101]),
        ("parking_areas", []),
        ("parking_areas", (None,)),
        ("road_region", ()),
        ("maneuver_region", None),
        ("static_obstacles", []),
        ("static_obstacles", (None,)),
        ("scenario_id", 1),
    ],
)
def test_invalid_context_types(
    context, field, value
):

    with pytest.raises(TypeError):
        replace(context, **{field: value})


def test_parking_immutable(parking):

    with pytest.raises(FrozenInstanceError):
        parking.parking_id = "P02"


def test_metadata_immutable(metadata):

    with pytest.raises(FrozenInstanceError):
        metadata.frame_id = "odom"


def test_drivable_region_immutable(context):

    with pytest.raises(FrozenInstanceError):
        context.road_region.polygons = ()


def test_map_context_immutable(context):

    with pytest.raises(FrozenInstanceError):
        context.scenario_id = "scenario_02"
