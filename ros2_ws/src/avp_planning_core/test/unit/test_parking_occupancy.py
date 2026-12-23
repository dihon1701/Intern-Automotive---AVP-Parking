"""Persistent tests for geometric parking occupancy."""

import math

from dataclasses import replace
from pathlib import Path

import pytest

from avp_planning_core.config.loader import load_vehicle_parameters
from avp_planning_core.config.scenario_loader import load_scenario
from avp_planning_core.map.parking_area_extractor import (
    extract_parking_areas,
)
from avp_planning_core.map.parking_occupancy import (
    OCCUPANCY_AREA_TOLERANCE_M2,
    compute_parking_occupancy,
)
from avp_planning_core.map.static_obstacle_generator import (
    generate_static_obstacles,
)
from avp_planning_core.models.enums import ObstacleType, ParkingOccupancy
from avp_planning_core.models.geometry import Point2D, Polygon2D
from avp_planning_core.models.map_context import ParkingArea
from avp_planning_core.models.obstacles import StaticObstacle


FREE = ParkingOccupancy.FREE
OCCUPIED = ParkingOccupancy.OCCUPIED
UNKNOWN = ParkingOccupancy.UNKNOWN


def boundary(points):
    return Polygon2D(
        exterior=tuple(Point2D(x, y) for x, y in points)
    )


def rectangle(xmin, ymin, xmax, ymax):
    return boundary(
        [
            (xmin, ymin),
            (xmax, ymin),
            (xmax, ymax),
            (xmin, ymax),
        ]
    )


def obstacle(value, obstacle_id="fixed_01"):
    return StaticObstacle(
        obstacle_id=obstacle_id,
        boundary=value,
        obstacle_type=ObstacleType.FIXED_OBSTACLE,
        parking_id=None,
    )


@pytest.fixture
def parking():
    return ParkingArea(
        area_id=1001,
        parking_id="P01",
        boundary=rectangle(0.0, 0.0, 3.0, 6.0),
        entrance=(
            Point2D(0.0, 0.0),
            Point2D(3.0, 0.0),
        ),
        inward_yaw=math.pi / 2,
        approach_lanelet_ids=(101,),
    )


def test_empty_obstacle_collection(parking):
    assert compute_parking_occupancy(parking, ()) is FREE


@pytest.mark.parametrize(
    "bounds, expected",
    [
        ((4, 1, 5, 2), FREE),
        ((1, 1, 2, 2), OCCUPIED),
        ((2.5, 1, 4, 2), OCCUPIED),
        ((3, 1, 4, 2), FREE),
        ((3, 6, 4, 7), FREE),
        ((-1, -1, 4, 7), OCCUPIED),
        ((0, 0, 3, 6), OCCUPIED),
        ((-1, 1, 0, 2), FREE),
        ((1, 6, 2, 7), FREE),
        ((1, -1, 2, 0), FREE),
    ],
)
def test_occupancy_geometry(parking, bounds, expected):
    item = obstacle(rectangle(*bounds))

    assert compute_parking_occupancy(
        parking, (item,)
    ) is expected


@pytest.mark.parametrize(
    "factor, expected",
    [
        (0.1, FREE),
        (0.5, FREE),
        (2.0, OCCUPIED),
        (10.0, OCCUPIED),
    ],
)
def test_overlap_tolerance(parking, factor, expected):
    epsilon = OCCUPANCY_AREA_TOLERANCE_M2

    assert epsilon == 1e-9

    item = obstacle(
        rectangle(
            3.0 - factor * epsilon,
            1.0,
            4.0,
            2.0,
        )
    )

    assert compute_parking_occupancy(
        parking, (item,)
    ) is expected


def test_exact_tolerance(parking):
    # Use an intersection width equal to the tolerance,
    # avoiding subtraction near the x = 3 boundary.
    item = obstacle(
        rectangle(
            0.0,
            1.0,
            OCCUPANCY_AREA_TOLERANCE_M2,
            2.0,
        )
    )

    assert compute_parking_occupancy(
        parking, (item,)
    ) is FREE


@pytest.mark.parametrize(
    "points",
    [
        [(0, 0), (3, 6), (0, 6), (3, 0)],
        [(0, 0), (1, 0), (2, 0)],
    ],
)
def test_invalid_obstacle_geometry(parking, points):
    item = obstacle(boundary(points))

    assert compute_parking_occupancy(
        parking, (item,)
    ) is UNKNOWN


def test_invalid_parking_geometry(parking):
    invalid = replace(
        parking,
        boundary=boundary(
            [(0, 0), (3, 6), (0, 6), (3, 0)]
        ),
    )

    assert compute_parking_occupancy(
        invalid, ()
    ) is UNKNOWN


@pytest.mark.parametrize("reverse_order", [False, True])
def test_unknown_precedence(parking, reverse_order):
    valid = obstacle(
        rectangle(1, 1, 2, 2),
        obstacle_id="valid",
    )

    invalid = obstacle(
        boundary(
            [(0, 0), (3, 6), (0, 6), (3, 0)]
        ),
        obstacle_id="invalid",
    )

    items = (valid, invalid)

    if reverse_order:
        items = items[::-1]

    assert compute_parking_occupancy(
        parking, items
    ) is UNKNOWN


def test_multiple_outside_obstacles(parking):
    items = (
        obstacle(
            rectangle(4, 1, 5, 2),
            obstacle_id="outside_01",
        ),
        obstacle(
            rectangle(-2, 1, -1, 2),
            obstacle_id="outside_02",
        ),
    )

    assert compute_parking_occupancy(
        parking, items
    ) is FREE


@pytest.mark.parametrize("reverse_order", [False, True])
def test_multiple_valid_obstacles(parking, reverse_order):
    items = (
        obstacle(
            rectangle(4, 1, 5, 2),
            obstacle_id="outside",
        ),
        obstacle(
            rectangle(1, 1, 2, 2),
            obstacle_id="inside",
        ),
    )

    if reverse_order:
        items = items[::-1]

    assert compute_parking_occupancy(
        parking, items
    ) is OCCUPIED


def test_per_obstacle_tolerance(parking):
    # Two disjoint intersections are each below tolerance.
    # Their combined area exceeds tolerance.
    # The approved implementation evaluates each separately.
    epsilon = OCCUPANCY_AREA_TOLERANCE_M2

    items = (
        obstacle(
            rectangle(0, 1, 0.75 * epsilon, 2),
            obstacle_id="small_01",
        ),
        obstacle(
            rectangle(0, 3, 0.75 * epsilon, 4),
            obstacle_id="small_02",
        ),
    )

    assert compute_parking_occupancy(
        parking, items
    ) is FREE


def test_parking_id_does_not_override_geometry(parking):
    item = StaticObstacle(
        obstacle_id="outside_vehicle",
        boundary=rectangle(4, 1, 5, 2),
        obstacle_type=ObstacleType.PARKED_VEHICLE,
        parking_id="P01",
    )

    assert compute_parking_occupancy(
        parking, (item,)
    ) is FREE


@pytest.mark.parametrize(
    "items",
    [None, [], (None,)],
)
def test_invalid_obstacle_collection(parking, items):
    with pytest.raises(TypeError):
        compute_parking_occupancy(parking, items)


def test_invalid_parking_type():
    with pytest.raises(TypeError):
        compute_parking_occupancy(None, ())


@pytest.fixture(scope="module")
def default_environment():
    import lanelet2

    root = Path(__file__).resolve().parents[5]

    map_dir = root / "simulation/maps/avp_parking_v1"

    projector = lanelet2.projection.LocalCartesianProjector(
        lanelet2.io.Origin(0.0, 0.0, 0.0)
    )

    lanelet_map = lanelet2.io.load(
        str(map_dir / "avp_parking_v1.osm"),
        projector,
    )

    areas = extract_parking_areas(lanelet_map)

    scenario = load_scenario(
        map_dir / "scenarios/default.yaml"
    )

    vehicle = load_vehicle_parameters(
        root
        / "ros2_ws/src/avp_planning/config/vehicle_params.yaml"
    )

    obstacles = generate_static_obstacles(
        scenario,
        areas,
        vehicle,
        map_id="avp_parking_v1",
    )

    return {
        area.parking_id: area for area in areas
    }, obstacles


@pytest.mark.parametrize(
    "parking_id, expected",
    [
        ("P01", FREE),
        ("P02", OCCUPIED),
        ("P03", FREE),
        ("P04", OCCUPIED),
        ("P05", FREE),
        ("P06", FREE),
        ("P07", FREE),
        ("P08", OCCUPIED),
        ("P09", FREE),
        ("P10", FREE),
        ("P11", OCCUPIED),
        ("P12", FREE),
    ],
)
def test_default_scenario_occupancy(
    default_environment, parking_id, expected
):
    areas, obstacles = default_environment

    assert compute_parking_occupancy(
        areas[parking_id],
        obstacles,
    ) is expected
