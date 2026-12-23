"""Persistent tests for scenario data models."""

import hashlib

from dataclasses import FrozenInstanceError, replace

import pytest

from avp_planning_core.config.scenario_loader import load_scenario
from avp_planning_core.models.enums import ParkingMode
from avp_planning_core.models.geometry import Point2D, Polygon2D
from avp_planning_core.models.scenario import FixedObstacleSpec


@pytest.fixture
def scenario(tmp_path):
    path = tmp_path / "scenario.yaml"

    path.write_text(
        """
scenario_id: test_scenario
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
def fixed_spec():
    return FixedObstacleSpec(
        obstacle_id="fixed_01",
        boundary=Polygon2D(
            exterior=(
                Point2D(0.0, 0.0),
                Point2D(1.0, 0.0),
                Point2D(1.0, 1.0),
                Point2D(0.0, 1.0),
            )
        ),
    )


def test_scenario_fields(scenario):
    assert scenario.scenario_id == "test_scenario"
    assert scenario.map_id == "test_map"
    assert type(scenario.parked_vehicles) is tuple
    assert scenario.fixed_obstacles == ()


def test_parked_vehicle_fields(scenario):
    spec = scenario.parked_vehicles[0]

    assert spec.obstacle_id == "vehicle_01"
    assert spec.parking_id == "P01"
    assert spec.parking_mode is ParkingMode.FORWARD


def test_fixed_obstacle_fields(fixed_spec):
    assert fixed_spec.obstacle_id == "fixed_01"
    assert len(fixed_spec.boundary.exterior) == 4


def test_scenario_immutable(scenario):
    with pytest.raises(FrozenInstanceError):
        scenario.scenario_id = "changed"


def test_parked_vehicle_immutable(scenario):
    with pytest.raises(FrozenInstanceError):
        scenario.parked_vehicles[0].parking_id = "P02"


def test_fixed_obstacle_immutable(fixed_spec):
    with pytest.raises(FrozenInstanceError):
        fixed_spec.obstacle_id = "changed"


def test_empty_collections(scenario):
    result = replace(
        scenario,
        parked_vehicles=(),
        fixed_obstacles=(),
    )

    assert result.parked_vehicles == ()
    assert result.fixed_obstacles == ()


def test_duplicate_parked_obstacle_id(scenario):
    first = scenario.parked_vehicles[0]

    second = replace(first, parking_id="P02")

    with pytest.raises(ValueError):
        replace(
            scenario,
            parked_vehicles=(first, second),
        )


def test_duplicate_parking_id(scenario):
    first = scenario.parked_vehicles[0]

    second = replace(first, obstacle_id="vehicle_02")

    with pytest.raises(ValueError):
        replace(
            scenario,
            parked_vehicles=(first, second),
        )


def test_duplicate_fixed_obstacle_id(scenario, fixed_spec):
    with pytest.raises(ValueError):
        replace(
            scenario,
            fixed_obstacles=(fixed_spec, fixed_spec),
        )


def test_duplicate_cross_collection_id(scenario, fixed_spec):
    fixed = replace(
        fixed_spec,
        obstacle_id=scenario.parked_vehicles[0].obstacle_id,
    )

    with pytest.raises(ValueError):
        replace(
            scenario,
            fixed_obstacles=(fixed,),
        )


@pytest.mark.parametrize(
    "field",
    ["scenario_id", "map_id"],
)
def test_empty_scenario_identifier(scenario, field):
    with pytest.raises((TypeError, ValueError)):
        replace(scenario, **{field: ""})


@pytest.mark.parametrize(
    "field",
    ["obstacle_id", "parking_id"],
)
def test_empty_parked_identifier(scenario, field):
    with pytest.raises((TypeError, ValueError)):
        replace(
            scenario.parked_vehicles[0],
            **{field: ""},
        )


def test_empty_fixed_identifier(fixed_spec):
    with pytest.raises((TypeError, ValueError)):
        replace(fixed_spec, obstacle_id="")


def test_invalid_parking_mode_type(scenario):
    with pytest.raises((TypeError, ValueError)):
        replace(
            scenario.parked_vehicles[0],
            parking_mode="FORWARD",
        )


def test_invalid_fixed_boundary_type(fixed_spec):
    with pytest.raises((TypeError, ValueError)):
        replace(fixed_spec, boundary=())


@pytest.mark.parametrize(
    "digest",
    ["", "abc", "g" * 64, "0" * 63, "0" * 65],
)
def test_invalid_scenario_sha256(scenario, digest):
    with pytest.raises((TypeError, ValueError)):
        replace(scenario, scenario_sha256=digest)


def test_valid_scenario_sha256(scenario):
    digest = hashlib.sha256(b"test").hexdigest()

    result = replace(
        scenario,
        scenario_sha256=digest,
    )

    assert result.scenario_sha256 == digest
