"""Immutable per-request planning metrics.

This module stores measured values.
It does not execute planning or calculate metrics
from an actual path.
"""

import math

from dataclasses import dataclass


def _nonnegative_float(value, name: str) -> float:

    if type(value) not in (int, float):
        raise TypeError(f"{name} must be numeric")

    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError(
            f"{name} must be finite"
        ) from exc

    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")

    if result < 0.0:
        raise ValueError(f"{name} must be non-negative")

    return 0.0 if result == 0.0 else result


def _nonnegative_int(value, name: str) -> None:

    if type(value) is not int:
        raise TypeError(
            f"{name} must be an integer"
        )

    if value < 0:
        raise ValueError(
            f"{name} must be non-negative"
        )


@dataclass(frozen=True, slots=True)
class PlanningMetrics:
    """Metrics recorded for one planning request.

    Path-dependent values are optional.

    None means unavailable or not evaluated.
    Zero represents an actual measured zero.
    """

    planning_time_sec: float

    path_length_m: float | None = None
    gear_shifts: int | None = None
    goal_position_error_m: float | None = None
    goal_yaw_error_rad: float | None = None
    max_abs_curvature: float | None = None

    expanded_states: int = 0
    candidate_attempts: int = 0
    analytic_expansion_attempts: int = 0

    def __post_init__(self) -> None:

        object.__setattr__(
            self,
            "planning_time_sec",
            _nonnegative_float(
                self.planning_time_sec,
                "planning_time_sec",
            ),
        )

        for name in (
            "path_length_m",
            "goal_position_error_m",
            "goal_yaw_error_rad",
            "max_abs_curvature",
        ):

            value = getattr(self, name)

            if value is not None:

                object.__setattr__(
                    self,
                    name,
                    _nonnegative_float(value, name),
                )

        if self.gear_shifts is not None:

            _nonnegative_int(
                self.gear_shifts,
                "gear_shifts",
            )

        for name in (
            "expanded_states",
            "candidate_attempts",
            "analytic_expansion_attempts",
        ):

            _nonnegative_int(
                getattr(self, name),
                name,
            )

        if (
            self.goal_yaw_error_rad is not None
            and self.goal_yaw_error_rad > math.pi
        ):
            raise ValueError(
                "Absolute goal yaw error must be <= pi"
            )
