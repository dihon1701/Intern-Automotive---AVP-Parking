"""Persistent tests for strict Scenario YAML loading."""

import hashlib

from pathlib import Path

import pytest
import yaml

from avp_planning_core.config.scenario_loader import load_scenario
from avp_planning_core.models.enums import ParkingMode


DEFAULT_SHA256 = (
    "3552e45f91bb35a1853173fd1319a6878"
    "6707cef26125240247c311ac06eb4af"
)


def valid_data():
    return {
        "scenario_id": "synthetic",
        "map_id": "test_map",
        "parked_vehicles": [
            {
                "obstacle_id": "vehicle_01",
                "parking_id": "P01",
                "parking_mode": "FORWARD",
            }
        ],
        "fixed_obstacles": [],
    }


def write_data(tmp_path, data):
    path = tmp_path / "scenario.yaml"

    path.write_text(
        yaml.safe_dump(data, sort_keys=False),
        encoding="utf-8",
    )

    return path


def fixed_data(boundary):
    return {
        "obstacle_id": "fixed_01",
        "boundary": boundary,
    }


def test_valid_scenario(tmp_path):
    path = write_data(tmp_path, valid_data())

    result = load_scenario(path)

    assert result.scenario_id == "synthetic"
    assert result.map_id == "test_map"
    assert len(result.parked_vehicles) == 1
    assert result.fixed_obstacles == ()


def test_raw_file_sha256(tmp_path):
    path = write_data(tmp_path, valid_data())

    expected = hashlib.sha256(path.read_bytes()).hexdigest()

    assert load_scenario(path).scenario_sha256 == expected


def test_hash_changes_with_file_bytes(tmp_path):
    path = write_data(tmp_path, valid_data())

    before = load_scenario(path)

    with path.open("a", encoding="utf-8") as stream:
        stream.write("\n# Additional comment\n")

    after = load_scenario(path)

    assert before.scenario_sha256 != after.scenario_sha256
    assert before.parked_vehicles == after.parked_vehicles


@pytest.mark.parametrize("mode", ["FORWARD", "REVERSE"])
def test_parking_mode_conversion(tmp_path, mode):
    data = valid_data()
    data["parked_vehicles"][0]["parking_mode"] = mode

    result = load_scenario(write_data(tmp_path, data))

    assert result.parked_vehicles[0].parking_mode is ParkingMode[mode]


def test_empty_scenario(tmp_path):
    data = valid_data()
    data["parked_vehicles"] = []

    result = load_scenario(write_data(tmp_path, data))

    assert result.parked_vehicles == ()
    assert result.fixed_obstacles == ()


@pytest.mark.parametrize("closed", [False, True])
def test_fixed_obstacle_ring(tmp_path, closed):
    data = valid_data()

    points = [[0, 0], [2, 0], [2, 1], [0, 1]]

    if closed:
        points.append([0, 0])

    data["fixed_obstacles"] = [fixed_data(points)]

    result = load_scenario(write_data(tmp_path, data))

    exterior = result.fixed_obstacles[0].boundary.exterior

    assert len(exterior) == 4

    assert tuple((p.x, p.y) for p in exterior) == (
        (0.0, 0.0),
        (2.0, 0.0),
        (2.0, 1.0),
        (0.0, 1.0),
    )


@pytest.mark.parametrize(
    "field",
    [
        "scenario_id",
        "map_id",
        "parked_vehicles",
        "fixed_obstacles",
    ],
)
def test_missing_root_field(tmp_path, field):
    data = valid_data()
    del data[field]

    with pytest.raises(ValueError):
        load_scenario(write_data(tmp_path, data))


def test_unknown_root_field(tmp_path):
    data = valid_data()
    data["unexpected"] = True

    with pytest.raises(ValueError):
        load_scenario(write_data(tmp_path, data))


@pytest.mark.parametrize(
    "field",
    ["obstacle_id", "parking_id", "parking_mode"],
)
def test_missing_parked_field(tmp_path, field):
    data = valid_data()
    del data["parked_vehicles"][0][field]

    with pytest.raises(ValueError):
        load_scenario(write_data(tmp_path, data))


def test_unknown_parked_field(tmp_path):
    data = valid_data()
    data["parked_vehicles"][0]["unexpected"] = 1

    with pytest.raises(ValueError):
        load_scenario(write_data(tmp_path, data))


@pytest.mark.parametrize("field", ["obstacle_id", "boundary"])
def test_missing_fixed_field(tmp_path, field):
    data = valid_data()

    fixed = fixed_data([[0, 0], [1, 0], [0, 1]])
    del fixed[field]

    data["fixed_obstacles"] = [fixed]

    with pytest.raises(ValueError):
        load_scenario(write_data(tmp_path, data))


def test_unknown_fixed_field(tmp_path):
    data = valid_data()

    fixed = fixed_data([[0, 0], [1, 0], [0, 1]])
    fixed["unexpected"] = True

    data["fixed_obstacles"] = [fixed]

    with pytest.raises(ValueError):
        load_scenario(write_data(tmp_path, data))


@pytest.mark.parametrize(
    "mode",
    ["forward", "BACKWARD", "", 1, True, None],
)
def test_invalid_parking_mode(tmp_path, mode):
    data = valid_data()
    data["parked_vehicles"][0]["parking_mode"] = mode

    with pytest.raises(ValueError):
        load_scenario(write_data(tmp_path, data))


@pytest.mark.parametrize(
    "point",
    [
        [True, 0],
        ["1", 0],
        [float("nan"), 0],
        [float("inf"), 0],
        [float("-inf"), 0],
        [1],
        [1, 2, 3],
        None,
    ],
)
def test_invalid_coordinate(tmp_path, point):
    data = valid_data()

    data["fixed_obstacles"] = [
        fixed_data([[0, 0], [1, 0], point])
    ]

    with pytest.raises(ValueError):
        load_scenario(write_data(tmp_path, data))


def test_duplicate_yaml_key(tmp_path):
    path = tmp_path / "duplicate.yaml"

    path.write_text(
        "scenario_id: first\nscenario_id: second\n",
        encoding="utf-8",
    )

    with pytest.raises(ValueError):
        load_scenario(path)


def test_duplicate_nested_yaml_key(tmp_path):
    path = tmp_path / "duplicate_nested.yaml"

    path.write_text(
        """
scenario_id: synthetic
map_id: test_map
parked_vehicles:
  - obstacle_id: first
    obstacle_id: second
    parking_id: P01
    parking_mode: FORWARD
fixed_obstacles: []
""",
        encoding="utf-8",
    )

    with pytest.raises(ValueError):
        load_scenario(path)


def test_malformed_yaml(tmp_path):
    path = tmp_path / "malformed.yaml"

    path.write_text("scenario_id: [invalid", encoding="utf-8")

    with pytest.raises(ValueError):
        load_scenario(path)


@pytest.mark.parametrize("value", [None, [], 123, "invalid"])
def test_invalid_root_type(tmp_path, value):
    with pytest.raises(ValueError):
        load_scenario(write_data(tmp_path, value))


def test_duplicate_obstacle_ids(tmp_path):
    data = valid_data()

    fixed = fixed_data([[0, 0], [1, 0], [0, 1]])
    fixed["obstacle_id"] = "vehicle_01"

    data["fixed_obstacles"] = [fixed]

    with pytest.raises(ValueError):
        load_scenario(write_data(tmp_path, data))


def test_duplicate_parking_ids(tmp_path):
    data = valid_data()

    data["parked_vehicles"].append(
        {
            "obstacle_id": "vehicle_02",
            "parking_id": "P01",
            "parking_mode": "REVERSE",
        }
    )

    with pytest.raises(ValueError):
        load_scenario(write_data(tmp_path, data))


def test_approved_default_scenario():
    root = Path(__file__).resolve().parents[5]

    path = (
        root
        / "simulation/maps/avp_parking_v1/scenarios/default.yaml"
    )

    result = load_scenario(path)

    assert result.scenario_id == "avp_parking_v1_default"
    assert result.map_id == "avp_parking_v1"
    assert result.scenario_sha256 == DEFAULT_SHA256

    assert tuple(
        (spec.parking_id, spec.parking_mode)
        for spec in result.parked_vehicles
    ) == (
        ("P02", ParkingMode.FORWARD),
        ("P04", ParkingMode.REVERSE),
        ("P08", ParkingMode.FORWARD),
        ("P11", ParkingMode.REVERSE),
    )

    assert result.fixed_obstacles == ()
