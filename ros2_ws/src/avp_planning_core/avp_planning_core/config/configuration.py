"""Immutable configuration models for AVP planning."""

import math

from dataclasses import dataclass

from ..models.enums import MotionPolicy
from ..models.vehicle import VehicleParameters


# ==================================================
# Configuration validation helpers
# ==================================================

def _finite_float(
    name: str,
    value: float,
) -> float:

    if type(value) not in (int, float):
        raise TypeError(
            f"{name} must be an int or float"
        )

    try:
        result = float(value)

    except OverflowError as exc:
        raise ValueError(
            f"{name} must be finite"
        ) from exc

    if not math.isfinite(result):
        raise ValueError(
            f"{name} must be finite"
        )

    return 0.0 if result == 0.0 else result


def _positive_float(
    name: str,
    value: float,
) -> float:

    result = _finite_float(name, value)

    if result <= 0.0:
        raise ValueError(
            f"{name} must be positive"
        )

    return result


def _nonnegative_float(
    name: str,
    value: float,
) -> float:

    result = _finite_float(name, value)

    if result < 0.0:
        raise ValueError(
            f"{name} must be non-negative"
        )

    return result


def _yaw_tolerance(
    name: str,
    value: float,
) -> float:

    result = _nonnegative_float(name, value)

    if result > math.pi:
        raise ValueError(
            f"{name} must not exceed pi"
        )

    return result


def _positive_int(
    name: str,
    value: int,
) -> int:

    if type(value) is not int:
        raise TypeError(
            f"{name} must be an int"
        )

    if value <= 0:
        raise ValueError(
            f"{name} must be positive"
        )

    return value


def _validate_bool(
    name: str,
    value: bool,
) -> None:

    if type(value) is not bool:
        raise TypeError(
            f"{name} must be a bool"
        )


def _rate(
    name: str,
    value: float,
) -> float:

    result = _finite_float(name, value)

    if not 0.0 <= result <= 1.0:
        raise ValueError(
            f"{name} must be within [0, 1]"
        )

    return result


def _normalize_field(
    instance,
    name: str,
    validator,
) -> None:

    value = validator(
        name,
        getattr(instance, name),
    )

    object.__setattr__(
        instance,
        name,
        value,
    )


# ==================================================
# Planning constraints
# ==================================================

@dataclass(frozen=True, slots=True)
class PlanningConstraints:

    motion_policy: MotionPolicy

    goal_position_tolerance_m: float = 0.10

    goal_yaw_tolerance_rad: float = math.radians(2.0)

    max_start_speed_mps: float = 0.01

    def __post_init__(self) -> None:

        if type(self.motion_policy) is not MotionPolicy:
            raise TypeError(
                "motion_policy must be MotionPolicy"
            )

        _normalize_field(
            self,
            "goal_position_tolerance_m",
            _nonnegative_float,
        )

        _normalize_field(
            self,
            "goal_yaw_tolerance_rad",
            _yaw_tolerance,
        )

        _normalize_field(
            self,
            "max_start_speed_mps",
            _nonnegative_float,
        )


# ==================================================
# Hybrid A* configuration
# ==================================================

@dataclass(frozen=True, slots=True)
class HybridAStarConfig:

    xy_resolution_m: float = 0.25

    yaw_resolution_rad: float = math.radians(5.0)

    primitive_length_m: float = 0.50

    steering_samples: int = 5

    max_iterations: int = 100000

    timeout_sec: float = 10.0

    use_reeds_shepp_heuristic: bool = True

    use_reeds_shepp_expansion: bool = True

    def __post_init__(self) -> None:

        for name in (
            "xy_resolution_m",
            "yaw_resolution_rad",
            "primitive_length_m",
            "timeout_sec",
        ):

            _normalize_field(
                self,
                name,
                _positive_float,
            )

        if self.yaw_resolution_rad > math.pi:
            raise ValueError(
                "yaw_resolution_rad must not exceed pi"
            )

        _positive_int(
            "steering_samples",
            self.steering_samples,
        )

        if (
            self.steering_samples < 3
            or self.steering_samples % 2 == 0
        ):

            raise ValueError(
                "steering_samples must be odd "
                "and at least 3"
            )

        _positive_int(
            "max_iterations",
            self.max_iterations,
        )

        _validate_bool(
            "use_reeds_shepp_heuristic",
            self.use_reeds_shepp_heuristic,
        )

        _validate_bool(
            "use_reeds_shepp_expansion",
            self.use_reeds_shepp_expansion,
        )


# ==================================================
# Path validation configuration
# ==================================================

@dataclass(frozen=True, slots=True)
class ValidationConfig:

    collision_sampling_step_m: float = 0.05

    kinematic_position_tolerance_m: float = 1e-6

    kinematic_yaw_tolerance_rad: float = 1e-6

    curvature_tolerance: float = 1e-9

    def __post_init__(self) -> None:

        _normalize_field(
            self,
            "collision_sampling_step_m",
            _positive_float,
        )

        _normalize_field(
            self,
            "kinematic_position_tolerance_m",
            _nonnegative_float,
        )

        _normalize_field(
            self,
            "kinematic_yaw_tolerance_rad",
            _yaw_tolerance,
        )

        _normalize_field(
            self,
            "curvature_tolerance",
            _nonnegative_float,
        )


# ==================================================
# Mission execution configuration
# ==================================================

@dataclass(frozen=True, slots=True)
class MissionExecutionConfig:

    overall_timeout_sec: float = 15.0

    start_position_drift_tolerance_m: float = 0.05

    start_yaw_drift_tolerance_rad: float = (
        math.radians(1.0)
    )

    def __post_init__(self) -> None:

        _normalize_field(
            self,
            "overall_timeout_sec",
            _positive_float,
        )

        _normalize_field(
            self,
            "start_position_drift_tolerance_m",
            _nonnegative_float,
        )

        _normalize_field(
            self,
            "start_yaw_drift_tolerance_rad",
            _yaw_tolerance,
        )


# ==================================================
# Independent evaluation configuration
# ==================================================

@dataclass(frozen=True, slots=True)
class EvaluationConfig:

    min_success_rate: float = 0.95

    mandatory_pass_rate: float = 1.0

    max_p95_planning_time_sec: float = 10.0

    def __post_init__(self) -> None:

        _normalize_field(
            self,
            "min_success_rate",
            _rate,
        )

        _normalize_field(
            self,
            "mandatory_pass_rate",
            _rate,
        )

        _normalize_field(
            self,
            "max_p95_planning_time_sec",
            _positive_float,
        )


# ==================================================
# Planning configuration aggregate
# ==================================================

@dataclass(frozen=True, slots=True)
class PlanningConfiguration:

    vehicle_params: VehicleParameters

    constraints: PlanningConstraints

    hybrid_astar: HybridAStarConfig

    validation: ValidationConfig

    mission_execution: MissionExecutionConfig

    def __post_init__(self) -> None:

        expected_types = (
            ("vehicle_params", VehicleParameters),
            ("constraints", PlanningConstraints),
            ("hybrid_astar", HybridAStarConfig),
            ("validation", ValidationConfig),
            ("mission_execution", MissionExecutionConfig),
        )

        for name, expected_type in expected_types:

            if type(getattr(self, name)) is not expected_type:
                raise TypeError(
                    f"{name} must be "
                    f"{expected_type.__name__}"
                )

        if (
            self.validation.collision_sampling_step_m
            > self.hybrid_astar.primitive_length_m
        ):

            raise ValueError(
                "collision_sampling_step_m must not "
                "exceed primitive_length_m"
            )
