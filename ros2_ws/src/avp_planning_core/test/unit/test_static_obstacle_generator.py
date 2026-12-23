"""Persistent tests for physical static obstacle generation."""

import math

from dataclasses import replace
from pathlib import Path

import pytest

from shapely.geometry import Polygon

from avp_planning_core.config.loader import load_vehicle_parameters
from avp_planning_core.config.scenario_loader import load_scenario
from avp_planning_core.map.static_obstacle_generator import (
    generate_static_obstacles,
)
from avp_planning_core.models.enums import ObstacleType, ParkingMode
from avp_planning_core.models.geometry import Point2D, Polygon2D
from avp_planning_core.models.map_context import ParkingArea
from avp_planning_core.models.scenario import FixedObstacleSpec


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


def polygon(value):
    return Polygon(
        [(p.x, p.y) for p in value.exterior],
        holes=[
            [(p.x, p.y) for p in ring]
            for ring in value.holes
        ],
    )


@pytest.fixture
def vehicle():
    root = Path(__file__).resolve().parents[5]

    return load_vehicle_parameters(
        root
        / "ros2_ws/src/avp_planning/config/vehicle_params.yaml"
    )


@pytest.fixture
def scenario(tmp_path):
    path = tmp_path / "scenario.yaml"

    path.write_text(
        """
scenario_id: synthetic
map_id: test_map
parked_vehicles:
  - obstacle_id: vehicle_01
    parking_id: P01
    parking_mode: FORWARD
fixed_obstacles: []
""",
        encoding="utf-8",
    )

    return load_scenario(path)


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


@pytest.fixture
def fixed_spec():
    return FixedObstacleSpec(
        obstacle_id="fixed_01",
        boundary=rectangle(10.0, 10.0, 11.0, 11.0),
    )


def generate(scenario, parking, vehicle):
    return generate_static_obstacles(
        scenario,
        (parking,),
        vehicle,
        map_id="test_map",
    )


@pytest.mark.parametrize(
    "mode",
    [ParkingMode.FORWARD, ParkingMode.REVERSE],
)
@pytest.mark.parametrize(
    "angle",
    [0.0, math.pi / 6, math.pi / 2, -math.pi / 3],
)
def test_parked_vehicle_geometry(
    scenario, parking, vehicle, mode, angle
):
    def transform(point):
        return Point2D(
            10.0 + point.x * math.cos(angle)
            - point.y * math.sin(angle),
            20.0 + point.x * math.sin(angle)
            + point.y * math.cos(angle),
        )

    rotated = replace(
        parking,
        boundary=Polygon2D(
            exterior=tuple(
                transform(p)
                for p in parking.boundary.exterior
            )
        ),
        entrance=tuple(
            transform(p) for p in parking.entrance
        ),
        inward_yaw=parking.inward_yaw + angle,
    )

    config = replace(
        scenario,
        parked_vehicles=(
            replace(
                scenario.parked_vehicles[0],
                parking_mode=mode,
            ),
        ),
    )

    result = generate(config, rotated, vehicle)

    assert type(result) is tuple
    assert len(result) == 1

    obstacle = result[0]

    assert obstacle.obstacle_id == "vehicle_01"
    assert obstacle.parking_id == "P01"
    assert obstacle.obstacle_type is ObstacleType.PARKED_VEHICLE

    physical = polygon(obstacle.boundary)
    slot = polygon(rotated.boundary)

    assert physical.is_valid
    assert len(obstacle.boundary.exterior) == 4

    assert physical.area == pytest.approx(
        vehicle.length * vehicle.width,
        abs=1e-8,
        rel=0.0,
    )

    assert slot.covers(physical)

    assert physical.centroid.distance(
        slot.centroid
    ) <= 1e-8

    assert physical.area < (
        vehicle.collision_length * vehicle.collision_width
    )


def test_obstacle_independent_of_ego_margin(
    scenario, parking, vehicle
):
    first = generate(scenario, parking, vehicle)

    modified = replace(vehicle, safety_margin=0.5)

    second = generate(scenario, parking, modified)

    assert first == second


def test_empty_scenario(scenario, parking, vehicle):
    empty = replace(
        scenario,
        parked_vehicles=(),
        fixed_obstacles=(),
    )

    assert generate(empty, parking, vehicle) == ()


def test_fixed_obstacle(
    scenario, parking, vehicle, fixed_spec
):
    config = replace(
        scenario,
        parked_vehicles=(),
        fixed_obstacles=(fixed_spec,),
    )

    result = generate(config, parking, vehicle)

    assert len(result) == 1
    assert result[0].boundary == fixed_spec.boundary
    assert result[0].parking_id is None
    assert result[0].obstacle_type is ObstacleType.FIXED_OBSTACLE


def test_mixed_scenario_order(
    scenario, parking, vehicle, fixed_spec
):
    config = replace(
        scenario,
        fixed_obstacles=(fixed_spec,),
    )

    result = generate(config, parking, vehicle)

    assert tuple(
        item.obstacle_id for item in result
    ) == ("vehicle_01", "fixed_01")


def test_map_id_mismatch(scenario, parking, vehicle):
    with pytest.raises(ValueError):
        generate_static_obstacles(
            scenario,
            (parking,),
            vehicle,
            map_id="wrong_map",
        )


def test_unknown_parking_id(scenario, parking, vehicle):
    config = replace(
        scenario,
        parked_vehicles=(
            replace(
                scenario.parked_vehicles[0],
                parking_id="P99",
            ),
        ),
    )

    with pytest.raises(ValueError):
        generate(config, parking, vehicle)


def test_duplicate_parking_id(scenario, parking, vehicle):
    with pytest.raises(ValueError):
        generate_static_obstacles(
            scenario,
            (parking, parking),
            vehicle,
            map_id="test_map",
        )


@pytest.mark.parametrize(
    "points",
    [
        [(0, 0), (2, 2), (0, 2), (2, 0)],
        [(0, 0), (1, 0), (2, 0)],
    ],
)
def test_invalid_fixed_polygon(
    scenario, parking, vehicle, points
):
    config = replace(
        scenario,
        parked_vehicles=(),
        fixed_obstacles=(
            FixedObstacleSpec(
                obstacle_id="invalid",
                boundary=boundary(points),
            ),
        ),
    )

    with pytest.raises(ValueError):
        generate(config, parking, vehicle)


@pytest.mark.parametrize(
    "changes",
    [
        {"left_overhang": 1.5, "right_overhang": 1.5},
        {"front_overhang": 4.0},
    ],
)
def test_oversized_vehicle(
    scenario, parking, vehicle, changes
):
    oversized = replace(vehicle, **changes)

    with pytest.raises(ValueError):
        generate(scenario, parking, oversized)


@pytest.mark.parametrize(
    "argument",
    ["scenario", "parking_areas", "vehicle_params", "map_id"],
)
def test_invalid_argument_type(
    scenario, parking, vehicle, argument
):
    arguments = {
        "scenario": scenario,
        "parking_areas": (parking,),
        "vehicle_params": vehicle,
        "map_id": "test_map",
    }

    arguments[argument] = None

    with pytest.raises(TypeError):
        generate_static_obstacles(**arguments)


def test_empty_map_id(scenario, parking, vehicle):
    with pytest.raises(ValueError):
        generate_static_obstacles(
            scenario,
            (parking,),
            vehicle,
            map_id="",
        )
