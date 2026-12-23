"""Persistent tests for deterministic configuration fingerprints."""

import hashlib
import math
import re

from dataclasses import asdict, replace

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
    load_planning_configuration,
    load_evaluation_config,
)

from avp_planning_core.config.fingerprint import (
    FINGERPRINT_SCHEMA_VERSION,
    planning_config_sha256,
    evaluation_config_sha256,
)


@pytest.fixture
def planning():

    return PlanningConfiguration(
        vehicle_params=VehicleParameters(
            wheel_radius=0.383,
            wheel_width=0.235,
            wheel_base=2.79,
            wheel_tread=1.64,
            front_overhang=1.0,
            rear_overhang=1.1,
            left_overhang=0.128,
            right_overhang=0.128,
            vehicle_height=2.5,
            max_steer_angle=0.70,
            safety_margin=0.10,
        ),
        constraints=PlanningConstraints(
            MotionPolicy.FORWARD_ONLY
        ),
        hybrid_astar=HybridAStarConfig(),
        validation=ValidationConfig(),
        mission_execution=MissionExecutionConfig(),
    )


@pytest.fixture
def config_directory(tmp_path, planning):

    vehicle = asdict(planning.vehicle_params)

    vehicle["reference_point"] = (
        "rear_axle_center"
    )

    constraints = asdict(planning.constraints)

    constraints["motion_policy"] = (
        planning.constraints.motion_policy.name
    )

    documents = {
        "vehicle_params.yaml": vehicle,
        "planning_constraints.yaml": constraints,
        "hybrid_astar.yaml": asdict(
            planning.hybrid_astar
        ),
        "validation.yaml": asdict(
            planning.validation
        ),
        "mission_execution.yaml": asdict(
            planning.mission_execution
        ),
        "evaluation.yaml": asdict(
            EvaluationConfig()
        ),
    }

    for filename, data in documents.items():

        (tmp_path / filename).write_text(
            yaml.safe_dump(data),
            encoding="utf-8",
        )

    return tmp_path


def test_fingerprint_schema_version():

    assert FINGERPRINT_SCHEMA_VERSION == 1


def test_planning_fingerprint_format(planning):

    digest = planning_config_sha256(planning)

    assert re.fullmatch(
        r"[0-9a-f]{64}",
        digest,
    )


def test_evaluation_fingerprint_format():

    digest = evaluation_config_sha256(
        EvaluationConfig()
    )

    assert re.fullmatch(
        r"[0-9a-f]{64}",
        digest,
    )


def test_planning_fingerprint_deterministic(planning):

    assert (
        planning_config_sha256(planning)
        == planning_config_sha256(replace(planning))
    )


def test_evaluation_fingerprint_deterministic():

    assert (
        evaluation_config_sha256(EvaluationConfig())
        == evaluation_config_sha256(EvaluationConfig())
    )


def test_evaluation_canonical_payload():

    canonical = (
        '{"configuration_type":"evaluation",'
        '"evaluation":{'
        '"mandatory_pass_rate":1.0,'
        '"max_p95_planning_time_sec":10.0,'
        '"min_success_rate":0.95},'
        '"schema_version":1}'
    )

    expected = hashlib.sha256(
        canonical.encode("utf-8")
    ).hexdigest()

    assert evaluation_config_sha256(
        EvaluationConfig()
    ) == expected


def test_planning_canonical_payload(planning):

    import json

    vehicle = asdict(planning.vehicle_params)
    vehicle["reference_point"] = "rear_axle_center"

    constraints = asdict(planning.constraints)
    constraints["motion_policy"] = "FORWARD_ONLY"

    payload = {
        "schema_version": 1,
        "configuration_type": "planning",
        "vehicle_params": vehicle,
        "constraints": constraints,
        "hybrid_astar": asdict(planning.hybrid_astar),
        "validation": asdict(planning.validation),
        "mission_execution": asdict(
            planning.mission_execution
        ),
    }

    expected = hashlib.sha256(
        json.dumps(
            payload,
            sort_keys=True,
            separators=(",", ":"),
            ensure_ascii=True,
            allow_nan=False,
        ).encode("utf-8")
    ).hexdigest()

    assert planning_config_sha256(
        planning
    ) == expected


PLANNING_CHANGES = (
    ("vehicle_params", "wheel_radius", 0.40),
    ("vehicle_params", "wheel_width", 0.24),
    ("vehicle_params", "wheel_base", 2.80),
    ("vehicle_params", "wheel_tread", 1.65),
    ("vehicle_params", "front_overhang", 1.1),
    ("vehicle_params", "rear_overhang", 1.2),
    ("vehicle_params", "left_overhang", 0.13),
    ("vehicle_params", "right_overhang", 0.13),
    ("vehicle_params", "vehicle_height", 2.6),
    ("vehicle_params", "max_steer_angle", 0.65),
    ("vehicle_params", "safety_margin", 0.15),

    (
        "constraints",
        "motion_policy",
        MotionPolicy.FORWARD_REVERSE,
    ),
    (
        "constraints",
        "motion_policy",
        MotionPolicy.REVERSE_ONLY,
    ),
    (
        "constraints",
        "goal_position_tolerance_m",
        0.15,
    ),
    (
        "constraints",
        "goal_yaw_tolerance_rad",
        math.radians(3.0),
    ),
    (
        "constraints",
        "max_start_speed_mps",
        0.02,
    ),

    ("hybrid_astar", "xy_resolution_m", 0.30),
    (
        "hybrid_astar",
        "yaw_resolution_rad",
        math.radians(6.0),
    ),
    ("hybrid_astar", "primitive_length_m", 0.60),
    ("hybrid_astar", "steering_samples", 7),
    ("hybrid_astar", "max_iterations", 200000),
    ("hybrid_astar", "timeout_sec", 12.0),
    (
        "hybrid_astar",
        "use_reeds_shepp_heuristic",
        False,
    ),
    (
        "hybrid_astar",
        "use_reeds_shepp_expansion",
        False,
    ),

    (
        "validation",
        "collision_sampling_step_m",
        0.04,
    ),
    (
        "validation",
        "kinematic_position_tolerance_m",
        1e-5,
    ),
    (
        "validation",
        "kinematic_yaw_tolerance_rad",
        1e-5,
    ),
    (
        "validation",
        "curvature_tolerance",
        1e-8,
    ),

    (
        "mission_execution",
        "overall_timeout_sec",
        20.0,
    ),
    (
        "mission_execution",
        "start_position_drift_tolerance_m",
        0.06,
    ),
    (
        "mission_execution",
        "start_yaw_drift_tolerance_rad",
        math.radians(2.0),
    ),
)


@pytest.mark.parametrize(
    "group,field,value",
    PLANNING_CHANGES,
)
def test_planning_field_changes_fingerprint(
    planning,
    group,
    field,
    value,
):

    original = planning_config_sha256(planning)

    updated_group = replace(
        getattr(planning, group),
        **{field: value},
    )

    updated = replace(
        planning,
        **{group: updated_group},
    )

    assert planning_config_sha256(updated) != original


@pytest.mark.parametrize(
    "field,value",
    [
        ("min_success_rate", 0.90),
        ("mandatory_pass_rate", 0.99),
        ("max_p95_planning_time_sec", 12.0),
    ],
)
def test_evaluation_field_changes_fingerprint(
    field,
    value,
):

    original = EvaluationConfig()

    updated = replace(
        original,
        **{field: value},
    )

    assert (
        evaluation_config_sha256(original)
        != evaluation_config_sha256(updated)
    )


def test_yaml_key_order_and_comments_independent(
    config_directory,
):

    original = planning_config_sha256(
        load_planning_configuration(
            config_directory
        )
    )

    path = config_directory / "hybrid_astar.yaml"

    data = yaml.safe_load(
        path.read_text(encoding="utf-8")
    )

    reordered = dict(
        reversed(tuple(data.items()))
    )

    path.write_text(
        "# Changed formatting only\n"
        + yaml.safe_dump(
            reordered,
            sort_keys=False,
        ),
        encoding="utf-8",
    )

    updated = planning_config_sha256(
        load_planning_configuration(
            config_directory
        )
    )

    assert updated == original


def test_evaluation_changes_do_not_change_planning_hash(
    config_directory,
):

    planning_before = planning_config_sha256(
        load_planning_configuration(config_directory)
    )

    path = config_directory / "evaluation.yaml"

    evaluation_before = evaluation_config_sha256(
        load_evaluation_config(path)
    )

    path.write_text(
        yaml.safe_dump(
            asdict(
                EvaluationConfig(
                    min_success_rate=0.90
                )
            )
        ),
        encoding="utf-8",
    )

    assert planning_config_sha256(
        load_planning_configuration(config_directory)
    ) == planning_before

    assert evaluation_config_sha256(
        load_evaluation_config(path)
    ) != evaluation_before


def test_planning_changes_do_not_change_evaluation_hash(
    config_directory,
):

    path = config_directory / "evaluation.yaml"

    evaluation_before = evaluation_config_sha256(
        load_evaluation_config(path)
    )

    planning_before = planning_config_sha256(
        load_planning_configuration(config_directory)
    )

    search_path = (
        config_directory / "hybrid_astar.yaml"
    )

    search_path.write_text(
        yaml.safe_dump(
            asdict(
                HybridAStarConfig(
                    xy_resolution_m=0.30
                )
            )
        ),
        encoding="utf-8",
    )

    assert planning_config_sha256(
        load_planning_configuration(config_directory)
    ) != planning_before

    assert evaluation_config_sha256(
        load_evaluation_config(path)
    ) == evaluation_before


def test_normalized_integer_and_float_equivalence(
    planning,
):

    first = replace(
        planning,
        hybrid_astar=HybridAStarConfig(
            timeout_sec=10
        ),
    )

    second = replace(
        planning,
        hybrid_astar=HybridAStarConfig(
            timeout_sec=10.0
        ),
    )

    assert (
        planning_config_sha256(first)
        == planning_config_sha256(second)
    )


def test_normalized_signed_zero_equivalence(planning):

    first = replace(
        planning,
        constraints=PlanningConstraints(
            MotionPolicy.FORWARD_ONLY,
            max_start_speed_mps=-0.0,
        ),
    )

    second = replace(
        planning,
        constraints=PlanningConstraints(
            MotionPolicy.FORWARD_ONLY,
            max_start_speed_mps=0.0,
        ),
    )

    assert (
        planning_config_sha256(first)
        == planning_config_sha256(second)
    )


@pytest.mark.parametrize(
    "value",
    [None, {}, "configuration", 1, EvaluationConfig()],
)
def test_invalid_planning_fingerprint_input(value):

    with pytest.raises(TypeError):

        planning_config_sha256(value)


@pytest.mark.parametrize(
    "value",
    [None, {}, "configuration", 1, HybridAStarConfig()],
)
def test_invalid_evaluation_fingerprint_input(value):

    with pytest.raises(TypeError):

        evaluation_config_sha256(value)


def test_configuration_types_are_not_interchangeable(
    planning,
):

    with pytest.raises(TypeError):

        evaluation_config_sha256(planning)
