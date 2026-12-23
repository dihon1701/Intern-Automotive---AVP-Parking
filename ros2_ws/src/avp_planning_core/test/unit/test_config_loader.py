"""Persistent unit tests for strict YAML configuration loading."""

import math

from dataclasses import asdict

import pytest
import yaml

from avp_planning_core.models.enums import MotionPolicy
from avp_planning_core.models.vehicle import VehicleParameters

from avp_planning_core.config.configuration import (
    PlanningConstraints,
    HybridAStarConfig,
    ValidationConfig,
    MissionExecutionConfig,
    EvaluationConfig,
    PlanningConfiguration,
)

from avp_planning_core.config.loader import (
    ConfigurationLoadError,
    load_vehicle_parameters,
    load_planning_constraints,
    load_hybrid_astar_config,
    load_validation_config,
    load_mission_execution_config,
    load_evaluation_config,
    load_planning_configuration,
)


# ==================================================
# Temporary YAML fixtures
# ==================================================

def write_yaml(path, data):

    path.write_text(
        yaml.safe_dump(
            data,
            sort_keys=False,
        ),
        encoding="utf-8",
    )

    return path


@pytest.fixture
def vehicle_data():

    return {
        "reference_point": "rear_axle_center",
        "wheel_radius": 0.383,
        "wheel_width": 0.235,
        "wheel_base": 2.79,
        "wheel_tread": 1.64,
        "front_overhang": 1.0,
        "rear_overhang": 1.1,
        "left_overhang": 0.128,
        "right_overhang": 0.128,
        "vehicle_height": 2.5,
        "max_steer_angle": 0.70,
        "safety_margin": 0.10,
    }


@pytest.fixture
def constraints_data():

    return {
        "motion_policy": "FORWARD_ONLY",
        "goal_position_tolerance_m": 0.10,
        "goal_yaw_tolerance_rad": math.radians(2.0),
        "max_start_speed_mps": 0.01,
    }


@pytest.fixture
def config_directory(
    tmp_path,
    vehicle_data,
    constraints_data,
):

    documents = {
        "vehicle_params.yaml": vehicle_data,
        "planning_constraints.yaml": constraints_data,
        "hybrid_astar.yaml": asdict(
            HybridAStarConfig()
        ),
        "validation.yaml": asdict(
            ValidationConfig()
        ),
        "mission_execution.yaml": asdict(
            MissionExecutionConfig()
        ),
        "evaluation.yaml": asdict(
            EvaluationConfig()
        ),
    }

    for filename, data in documents.items():

        write_yaml(
            tmp_path / filename,
            data,
        )

    return tmp_path


LOADERS = (
    (
        "vehicle_params.yaml",
        load_vehicle_parameters,
        VehicleParameters,
    ),
    (
        "planning_constraints.yaml",
        load_planning_constraints,
        PlanningConstraints,
    ),
    (
        "hybrid_astar.yaml",
        load_hybrid_astar_config,
        HybridAStarConfig,
    ),
    (
        "validation.yaml",
        load_validation_config,
        ValidationConfig,
    ),
    (
        "mission_execution.yaml",
        load_mission_execution_config,
        MissionExecutionConfig,
    ),
    (
        "evaluation.yaml",
        load_evaluation_config,
        EvaluationConfig,
    ),
)


# ==================================================
# Valid configuration loading
# ==================================================

@pytest.mark.parametrize(
    "filename,loader,expected_type",
    LOADERS,
)
def test_load_valid_configuration(
    config_directory,
    filename,
    loader,
    expected_type,
):

    config = loader(
        config_directory / filename
    )

    assert type(config) is expected_type


def test_vehicle_parameters(
    config_directory,
):

    vehicle = load_vehicle_parameters(
        config_directory / "vehicle_params.yaml"
    )

    assert vehicle.wheel_base == 2.79

    assert vehicle.length == pytest.approx(4.89)

    assert vehicle.width == pytest.approx(1.896)

    assert vehicle.min_turning_radius == pytest.approx(
        3.3124047116334356
    )

    assert not hasattr(
        vehicle,
        "reference_point",
    )


@pytest.mark.parametrize(
    "policy",
    tuple(MotionPolicy),
)
def test_motion_policy_conversion(
    tmp_path,
    constraints_data,
    policy,
):

    constraints_data["motion_policy"] = policy.name

    path = write_yaml(
        tmp_path / "constraints.yaml",
        constraints_data,
    )

    config = load_planning_constraints(path)

    assert config.motion_policy is policy


def test_hybrid_astar_default_values(
    config_directory,
):

    config = load_hybrid_astar_config(
        config_directory / "hybrid_astar.yaml"
    )

    assert config == HybridAStarConfig()


def test_validation_default_values(
    config_directory,
):

    config = load_validation_config(
        config_directory / "validation.yaml"
    )

    assert config == ValidationConfig()


def test_mission_execution_default_values(
    config_directory,
):

    config = load_mission_execution_config(
        config_directory / "mission_execution.yaml"
    )

    assert config == MissionExecutionConfig()


def test_evaluation_default_values(
    config_directory,
):

    config = load_evaluation_config(
        config_directory / "evaluation.yaml"
    )

    assert config == EvaluationConfig()


# ==================================================
# YAML schema validation
# ==================================================

@pytest.mark.parametrize(
    "filename,loader,expected_type",
    LOADERS,
)
def test_unknown_field_rejected(
    config_directory,
    filename,
    loader,
    expected_type,
):

    path = config_directory / filename

    data = yaml.safe_load(
        path.read_text(encoding="utf-8")
    )

    data["unknown_parameter"] = 123

    write_yaml(path, data)

    with pytest.raises(
        ConfigurationLoadError,
        match="Unknown fields",
    ):

        loader(path)


@pytest.mark.parametrize(
    "filename,loader,expected_type",
    LOADERS,
)
def test_missing_field_rejected(
    config_directory,
    filename,
    loader,
    expected_type,
):

    path = config_directory / filename

    data = yaml.safe_load(
        path.read_text(encoding="utf-8")
    )

    missing = next(iter(data))

    del data[missing]

    write_yaml(path, data)

    with pytest.raises(
        ConfigurationLoadError,
        match="Missing fields",
    ):

        loader(path)


@pytest.mark.parametrize(
    "filename,loader,expected_type",
    LOADERS,
)
def test_empty_mapping_rejected(
    config_directory,
    filename,
    loader,
    expected_type,
):

    path = config_directory / filename

    write_yaml(path, {})

    with pytest.raises(
        ConfigurationLoadError,
        match="Missing fields",
    ):

        loader(path)


# ==================================================
# Invalid YAML documents
# ==================================================

@pytest.mark.parametrize(
    "content",
    [
        "",
        "null\n",
        "123\n",
        "hello\n",
        "- 1\n- 2\n",
    ],
)
def test_invalid_yaml_root(
    tmp_path,
    content,
):

    path = tmp_path / "invalid.yaml"

    path.write_text(
        content,
        encoding="utf-8",
    )

    with pytest.raises(
        ConfigurationLoadError,
        match="YAML root must be a mapping",
    ):

        load_hybrid_astar_config(path)


@pytest.mark.parametrize(
    "content",
    [
        "value: [1, 2\n",
        "value: {x: 1\n",
        "---\nx: 1\n---\nx: 2\n",
    ],
)
def test_invalid_yaml_syntax(
    tmp_path,
    content,
):

    path = tmp_path / "invalid.yaml"

    path.write_text(
        content,
        encoding="utf-8",
    )

    with pytest.raises(ConfigurationLoadError):

        load_hybrid_astar_config(path)


def test_duplicate_keys_rejected(tmp_path):

    path = tmp_path / "duplicate.yaml"

    path.write_text(
        "xy_resolution_m: 0.25\n"
        "xy_resolution_m: 0.50\n",
        encoding="utf-8",
    )

    with pytest.raises(
        ConfigurationLoadError,
        match="Duplicate key",
    ):

        load_hybrid_astar_config(path)


def test_nested_duplicate_keys_rejected(tmp_path):

    path = tmp_path / "duplicate.yaml"

    path.write_text(
        "nested:\n"
        "  x: 1\n"
        "  x: 2\n",
        encoding="utf-8",
    )

    with pytest.raises(
        ConfigurationLoadError,
        match="Duplicate key",
    ):

        load_hybrid_astar_config(path)


@pytest.mark.parametrize(
    "content",
    [
        "1: value\n",
        "true: value\n",
        "null: value\n",
    ],
)
def test_non_string_keys_rejected(
    tmp_path,
    content,
):

    path = tmp_path / "invalid.yaml"

    path.write_text(
        content,
        encoding="utf-8",
    )

    with pytest.raises(
        ConfigurationLoadError,
        match="Mapping keys must be strings",
    ):

        load_hybrid_astar_config(path)


def test_yaml_merge_keys_rejected(tmp_path):

    path = tmp_path / "merge.yaml"

    path.write_text(
        "defaults: &defaults\n"
        "  xy_resolution_m: 0.25\n"
        "<<: *defaults\n",
        encoding="utf-8",
    )

    with pytest.raises(ConfigurationLoadError):

        load_hybrid_astar_config(path)


def test_unsafe_yaml_tag_rejected(tmp_path):

    path = tmp_path / "unsafe.yaml"

    path.write_text(
        "value: !!python/tuple [1, 2]\n",
        encoding="utf-8",
    )

    with pytest.raises(ConfigurationLoadError):

        load_hybrid_astar_config(path)


def test_missing_file_rejected(tmp_path):

    path = tmp_path / "missing.yaml"

    with pytest.raises(
        ConfigurationLoadError,
    ) as error:

        load_hybrid_astar_config(path)

    assert str(path) in str(error.value)


def test_invalid_utf8_rejected(tmp_path):

    path = tmp_path / "invalid.yaml"

    path.write_bytes(b"\xff\xfe\xff")

    with pytest.raises(ConfigurationLoadError):

        load_hybrid_astar_config(path)


# ==================================================
# Vehicle schema
# ==================================================

@pytest.mark.parametrize(
    "reference_point",
    [
        "vehicle_center",
        "front_axle_center",
        "REAR_AXLE_CENTER",
        "",
        None,
        1,
    ],
)
def test_invalid_reference_point(
    tmp_path,
    vehicle_data,
    reference_point,
):

    vehicle_data["reference_point"] = reference_point

    path = write_yaml(
        tmp_path / "vehicle.yaml",
        vehicle_data,
    )

    with pytest.raises(
        ConfigurationLoadError,
        match="reference_point",
    ):

        load_vehicle_parameters(path)


def test_derived_vehicle_fields_rejected(
    tmp_path,
    vehicle_data,
):

    vehicle_data["min_turning_radius"] = 3.31

    path = write_yaml(
        tmp_path / "vehicle.yaml",
        vehicle_data,
    )

    with pytest.raises(
        ConfigurationLoadError,
        match="Unknown fields",
    ):

        load_vehicle_parameters(path)


def test_invalid_vehicle_parameters(
    tmp_path,
    vehicle_data,
):

    vehicle_data["wheel_base"] = -2.79

    path = write_yaml(
        tmp_path / "vehicle.yaml",
        vehicle_data,
    )

    with pytest.raises(ConfigurationLoadError):

        load_vehicle_parameters(path)


# ==================================================
# MotionPolicy schema
# ==================================================

@pytest.mark.parametrize(
    "policy",
    [
        "forward_only",
        "FORWARD",
        " FORWARD_ONLY ",
        "",
        1,
        True,
        None,
    ],
)
def test_invalid_motion_policy(
    tmp_path,
    constraints_data,
    policy,
):

    constraints_data["motion_policy"] = policy

    path = write_yaml(
        tmp_path / "constraints.yaml",
        constraints_data,
    )

    with pytest.raises(
        ConfigurationLoadError,
        match="motion_policy",
    ):

        load_planning_constraints(path)


# ==================================================
# Configuration model validation propagation
# ==================================================

@pytest.mark.parametrize(
    "field,value",
    [
        ("xy_resolution_m", 0.0),
        ("xy_resolution_m", "0.25"),
        ("xy_resolution_m", True),
        ("xy_resolution_m", math.nan),
        ("xy_resolution_m", math.inf),
        ("steering_samples", 4),
        ("steering_samples", 5.0),
        ("max_iterations", 0),
        ("timeout_sec", -1.0),
        ("use_reeds_shepp_heuristic", 1),
        ("use_reeds_shepp_expansion", "true"),
    ],
)
def test_invalid_hybrid_astar_values(
    tmp_path,
    field,
    value,
):

    data = asdict(HybridAStarConfig())

    data[field] = value

    path = write_yaml(
        tmp_path / "hybrid_astar.yaml",
        data,
    )

    with pytest.raises(
        ConfigurationLoadError,
    ) as error:

        load_hybrid_astar_config(path)

    assert str(path) in str(error.value)


def test_invalid_evaluation_rate(tmp_path):

    data = asdict(EvaluationConfig())

    data["min_success_rate"] = 1.1

    path = write_yaml(
        tmp_path / "evaluation.yaml",
        data,
    )

    with pytest.raises(ConfigurationLoadError):

        load_evaluation_config(path)


# ==================================================
# Aggregate loading
# ==================================================

def test_load_planning_configuration(
    config_directory,
):

    config = load_planning_configuration(
        config_directory
    )

    assert type(config) is PlanningConfiguration

    assert config.hybrid_astar == HybridAStarConfig()

    assert config.validation == ValidationConfig()

    assert config.mission_execution == (
        MissionExecutionConfig()
    )

    assert config.constraints.motion_policy is (
        MotionPolicy.FORWARD_ONLY
    )

    assert not hasattr(config, "evaluation")


def test_evaluation_independent_of_planning(
    config_directory,
):

    path = config_directory / "evaluation.yaml"

    path.unlink()

    config = load_planning_configuration(
        config_directory
    )

    assert type(config) is PlanningConfiguration

    with pytest.raises(ConfigurationLoadError):

        load_evaluation_config(path)


def test_invalid_evaluation_does_not_block_planning(
    config_directory,
):

    path = config_directory / "evaluation.yaml"

    path.write_text(
        "invalid: true\n",
        encoding="utf-8",
    )

    config = load_planning_configuration(
        config_directory
    )

    assert type(config) is PlanningConfiguration

    with pytest.raises(ConfigurationLoadError):

        load_evaluation_config(path)


@pytest.mark.parametrize(
    "filename",
    [
        "vehicle_params.yaml",
        "planning_constraints.yaml",
        "hybrid_astar.yaml",
        "validation.yaml",
        "mission_execution.yaml",
    ],
)
def test_missing_planning_file_rejected(
    config_directory,
    filename,
):

    path = config_directory / filename

    path.unlink()

    with pytest.raises(
        ConfigurationLoadError,
    ) as error:

        load_planning_configuration(
            config_directory
        )

    assert str(path) in str(error.value)


def test_invalid_cross_configuration(
    config_directory,
):

    data = asdict(ValidationConfig())

    data["collision_sampling_step_m"] = 0.60

    write_yaml(
        config_directory / "validation.yaml",
        data,
    )

    with pytest.raises(
        ConfigurationLoadError,
        match="Cross-configuration validation failed",
    ):

        load_planning_configuration(
            config_directory
        )


def test_string_path_supported(
    config_directory,
):

    config = load_planning_configuration(
        str(config_directory)
    )

    assert type(config) is PlanningConfiguration


def test_yaml_key_order_independent(
    config_directory,
):

    path = config_directory / "hybrid_astar.yaml"

    original = load_hybrid_astar_config(path)

    data = asdict(original)

    reordered = dict(
        reversed(tuple(data.items()))
    )

    write_yaml(path, reordered)

    assert load_hybrid_astar_config(path) == original
