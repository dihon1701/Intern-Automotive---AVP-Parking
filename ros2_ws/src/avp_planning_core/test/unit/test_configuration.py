"""Persistent unit tests for configuration models."""

import math

from dataclasses import FrozenInstanceError, replace

import pytest

from avp_planning_core.models.enums import MotionPolicy

from avp_planning_core.models.vehicle import (
    VehicleParameters,
)

from avp_planning_core.config.configuration import (
    PlanningConstraints,
    HybridAStarConfig,
    ValidationConfig,
    MissionExecutionConfig,
    EvaluationConfig,
    PlanningConfiguration,
)


@pytest.fixture
def vehicle_params():

    return VehicleParameters(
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
    )


@pytest.fixture
def planning_config(vehicle_params):

    return PlanningConfiguration(
        vehicle_params=vehicle_params,
        constraints=PlanningConstraints(
            motion_policy=MotionPolicy.FORWARD_ONLY,
        ),
        hybrid_astar=HybridAStarConfig(),
        validation=ValidationConfig(),
        mission_execution=MissionExecutionConfig(),
    )


# ==================================================
# PlanningConstraints
# ==================================================

@pytest.mark.parametrize(
    "policy",
    tuple(MotionPolicy),
)
def test_planning_constraints_defaults(policy):

    config = PlanningConstraints(
        motion_policy=policy,
    )

    assert config.motion_policy is policy

    assert config.goal_position_tolerance_m == 0.10

    assert config.goal_yaw_tolerance_rad == (
        math.radians(2.0)
    )

    assert config.max_start_speed_mps == 0.01


def test_motion_policy_is_required():

    with pytest.raises(TypeError):
        PlanningConstraints()


@pytest.mark.parametrize(
    "policy",
    [1, True, "FORWARD_ONLY", None],
)
def test_invalid_motion_policy(policy):

    with pytest.raises(TypeError):
        PlanningConstraints(motion_policy=policy)


# ==================================================
# Approved default values
# ==================================================

def test_hybrid_astar_defaults():

    config = HybridAStarConfig()

    assert config.xy_resolution_m == 0.25

    assert config.yaw_resolution_rad == (
        math.radians(5.0)
    )

    assert config.primitive_length_m == 0.50
    assert config.steering_samples == 5
    assert config.max_iterations == 100000
    assert config.timeout_sec == 10.0
    assert config.use_reeds_shepp_heuristic is True
    assert config.use_reeds_shepp_expansion is True


def test_validation_defaults():

    config = ValidationConfig()

    assert config.collision_sampling_step_m == 0.05

    assert config.kinematic_position_tolerance_m == 1e-6

    assert config.kinematic_yaw_tolerance_rad == 1e-6

    assert config.curvature_tolerance == 1e-9


def test_mission_execution_defaults():

    config = MissionExecutionConfig()

    assert config.overall_timeout_sec == 15.0

    assert config.start_position_drift_tolerance_m == 0.05

    assert config.start_yaw_drift_tolerance_rad == (
        math.radians(1.0)
    )


def test_evaluation_defaults():

    config = EvaluationConfig()

    assert config.min_success_rate == 0.95
    assert config.mandatory_pass_rate == 1.0
    assert config.max_p95_planning_time_sec == 10.0


# ==================================================
# Shared numeric validation
# ==================================================

NUMERIC_FIELDS = (
    (
        PlanningConstraints(
            MotionPolicy.FORWARD_ONLY
        ),
        "goal_position_tolerance_m",
    ),
    (
        PlanningConstraints(
            MotionPolicy.FORWARD_ONLY
        ),
        "goal_yaw_tolerance_rad",
    ),
    (
        PlanningConstraints(
            MotionPolicy.FORWARD_ONLY
        ),
        "max_start_speed_mps",
    ),
    (HybridAStarConfig(), "xy_resolution_m"),
    (HybridAStarConfig(), "yaw_resolution_rad"),
    (HybridAStarConfig(), "primitive_length_m"),
    (HybridAStarConfig(), "timeout_sec"),
    (ValidationConfig(), "collision_sampling_step_m"),
    (ValidationConfig(), "kinematic_position_tolerance_m"),
    (ValidationConfig(), "kinematic_yaw_tolerance_rad"),
    (ValidationConfig(), "curvature_tolerance"),
    (MissionExecutionConfig(), "overall_timeout_sec"),
    (
        MissionExecutionConfig(),
        "start_position_drift_tolerance_m",
    ),
    (
        MissionExecutionConfig(),
        "start_yaw_drift_tolerance_rad",
    ),
    (EvaluationConfig(), "min_success_rate"),
    (EvaluationConfig(), "mandatory_pass_rate"),
    (EvaluationConfig(), "max_p95_planning_time_sec"),
)


@pytest.mark.parametrize("config,field", NUMERIC_FIELDS)
@pytest.mark.parametrize(
    "value",
    [math.nan, math.inf, -math.inf],
)
def test_nonfinite_numeric_values(config, field, value):

    with pytest.raises(ValueError):
        replace(config, **{field: value})


@pytest.mark.parametrize("config,field", NUMERIC_FIELDS)
@pytest.mark.parametrize("value", [True, "0.5"])
def test_invalid_numeric_types(config, field, value):

    with pytest.raises(TypeError):
        replace(config, **{field: value})


@pytest.mark.parametrize("config,field", NUMERIC_FIELDS)
def test_negative_numeric_values(config, field):

    with pytest.raises(ValueError):
        replace(config, **{field: -0.1})


@pytest.mark.parametrize("config,field", NUMERIC_FIELDS)
def test_integer_to_float_normalization(config, field):

    updated = replace(config, **{field: 1})

    assert type(getattr(updated, field)) is float

    assert getattr(updated, field) == 1.0


POSITIVE_FIELDS = (
    (HybridAStarConfig(), "xy_resolution_m"),
    (HybridAStarConfig(), "yaw_resolution_rad"),
    (HybridAStarConfig(), "primitive_length_m"),
    (HybridAStarConfig(), "timeout_sec"),
    (ValidationConfig(), "collision_sampling_step_m"),
    (MissionExecutionConfig(), "overall_timeout_sec"),
    (EvaluationConfig(), "max_p95_planning_time_sec"),
)


@pytest.mark.parametrize("config,field", POSITIVE_FIELDS)
def test_positive_fields_reject_zero(config, field):

    with pytest.raises(ValueError):
        replace(config, **{field: 0.0})


YAW_FIELDS = (
    (
        PlanningConstraints(
            MotionPolicy.FORWARD_ONLY
        ),
        "goal_yaw_tolerance_rad",
    ),
    (HybridAStarConfig(), "yaw_resolution_rad"),
    (ValidationConfig(), "kinematic_yaw_tolerance_rad"),
    (
        MissionExecutionConfig(),
        "start_yaw_drift_tolerance_rad",
    ),
)


@pytest.mark.parametrize("config,field", YAW_FIELDS)
def test_yaw_upper_bound(config, field):

    updated = replace(config, **{field: math.pi})

    assert getattr(updated, field) == math.pi

    with pytest.raises(ValueError):
        replace(
            config,
            **{
                field: math.nextafter(
                    math.pi,
                    math.inf,
                )
            },
        )


def test_numeric_overflow_rejected():

    with pytest.raises(ValueError):
        HybridAStarConfig(
            xy_resolution_m=10**400,
        )


def test_negative_zero_normalized():

    config = PlanningConstraints(
        motion_policy=MotionPolicy.FORWARD_ONLY,
        max_start_speed_mps=-0.0,
    )

    assert config.max_start_speed_mps == 0.0

    assert math.copysign(
        1.0,
        config.max_start_speed_mps,
    ) == 1.0


# ==================================================
# Hybrid A* discrete parameters
# ==================================================

@pytest.mark.parametrize("samples", [3, 5, 7])
def test_valid_steering_samples(samples):

    config = HybridAStarConfig(
        steering_samples=samples,
    )

    assert config.steering_samples == samples


@pytest.mark.parametrize("samples", [-3, 0, 1, 2, 4, 6])
def test_invalid_steering_samples(samples):

    with pytest.raises(ValueError):
        HybridAStarConfig(
            steering_samples=samples,
        )


@pytest.mark.parametrize("samples", [True, 5.0, "5"])
def test_invalid_steering_sample_types(samples):

    with pytest.raises(TypeError):
        HybridAStarConfig(
            steering_samples=samples,
        )


@pytest.mark.parametrize("iterations", [-1, 0])
def test_invalid_max_iterations(iterations):

    with pytest.raises(ValueError):
        HybridAStarConfig(
            max_iterations=iterations,
        )


@pytest.mark.parametrize("iterations", [True, 10.0, "10"])
def test_invalid_iteration_types(iterations):

    with pytest.raises(TypeError):
        HybridAStarConfig(
            max_iterations=iterations,
        )


@pytest.mark.parametrize(
    "field",
    [
        "use_reeds_shepp_heuristic",
        "use_reeds_shepp_expansion",
    ],
)
@pytest.mark.parametrize("value", [0, 1, "true", None])
def test_invalid_reeds_shepp_flags(field, value):

    with pytest.raises(TypeError):
        HybridAStarConfig(**{field: value})


def test_reeds_shepp_flags_can_be_disabled():

    config = HybridAStarConfig(
        use_reeds_shepp_heuristic=False,
        use_reeds_shepp_expansion=False,
    )

    assert config.use_reeds_shepp_heuristic is False
    assert config.use_reeds_shepp_expansion is False


# ==================================================
# Evaluation configuration
# ==================================================

@pytest.mark.parametrize(
    "field",
    ["min_success_rate", "mandatory_pass_rate"],
)
def test_evaluation_rate_bounds(field):

    for value in (0.0, 1.0):

        config = EvaluationConfig(**{field: value})

        assert getattr(config, field) == value

    with pytest.raises(ValueError):
        EvaluationConfig(**{field: 1.01})


# ==================================================
# PlanningConfiguration aggregate
# ==================================================

def test_planning_configuration(planning_config):

    assert type(
        planning_config.vehicle_params
    ) is VehicleParameters

    assert (
        planning_config.constraints.motion_policy
        is MotionPolicy.FORWARD_ONLY
    )

    assert planning_config.hybrid_astar.timeout_sec == 10.0

    assert (
        planning_config.mission_execution.overall_timeout_sec
        == 15.0
    )

    assert not hasattr(
        planning_config,
        "evaluation",
    )


@pytest.mark.parametrize(
    "field",
    [
        "vehicle_params",
        "constraints",
        "hybrid_astar",
        "validation",
        "mission_execution",
    ],
)
def test_invalid_aggregate_dependencies(
    planning_config,
    field,
):

    with pytest.raises(TypeError):
        replace(
            planning_config,
            **{field: None},
        )


def test_collision_step_exceeds_primitive(planning_config):

    with pytest.raises(ValueError):

        replace(
            planning_config,
            validation=ValidationConfig(
                collision_sampling_step_m=0.51,
            ),
        )


def test_collision_step_equals_primitive(planning_config):

    config = replace(
        planning_config,
        validation=ValidationConfig(
            collision_sampling_step_m=0.50,
        ),
    )

    assert (
        config.validation.collision_sampling_step_m
        == config.hybrid_astar.primitive_length_m
    )


def test_collision_step_smaller_than_primitive(
    planning_config,
):

    assert (
        planning_config.validation.collision_sampling_step_m
        < planning_config.hybrid_astar.primitive_length_m
    )


def test_independent_search_and_overall_timeouts(
    planning_config,
):

    config = replace(
        planning_config,
        mission_execution=MissionExecutionConfig(
            overall_timeout_sec=5.0,
        ),
    )

    assert config.hybrid_astar.timeout_sec == 10.0

    assert config.mission_execution.overall_timeout_sec == 5.0


# ==================================================
# Immutability
# ==================================================

@pytest.mark.parametrize(
    "config,field",
    [
        (
            PlanningConstraints(
                MotionPolicy.FORWARD_ONLY
            ),
            "max_start_speed_mps",
        ),
        (HybridAStarConfig(), "timeout_sec"),
        (ValidationConfig(), "collision_sampling_step_m"),
        (MissionExecutionConfig(), "overall_timeout_sec"),
        (EvaluationConfig(), "min_success_rate"),
    ],
)
def test_configuration_models_are_immutable(config, field):

    with pytest.raises(FrozenInstanceError):
        setattr(config, field, 1.0)

    assert not hasattr(config, "__dict__")


def test_aggregate_is_immutable(planning_config):

    with pytest.raises(FrozenInstanceError):

        planning_config.hybrid_astar = HybridAStarConfig(
            timeout_sec=20.0,
        )

    assert not hasattr(
        planning_config,
        "__dict__",
    )
