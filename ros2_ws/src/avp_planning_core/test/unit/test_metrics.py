"""Focused planning metrics tests."""

import math

from dataclasses import FrozenInstanceError, replace

import pytest

from avp_planning_core.models.metrics import PlanningMetrics


@pytest.fixture
def metrics():

    return PlanningMetrics(
        planning_time_sec=0.82,
        path_length_m=18.45,
        gear_shifts=0,
        goal_position_error_m=0.035,
        goal_yaw_error_rad=math.radians(0.8),
        max_abs_curvature=0.25,
        expanded_states=1245,
        candidate_attempts=3,
        analytic_expansion_attempts=7,
    )


def test_success_metrics(metrics):

    assert metrics.planning_time_sec == 0.82
    assert metrics.path_length_m == 18.45
    assert metrics.gear_shifts == 0
    assert metrics.expanded_states == 1245
    assert metrics.candidate_attempts == 3


def test_unavailable_path_metrics():

    result = PlanningMetrics(
        planning_time_sec=10.0,
        expanded_states=100000,
    )

    assert result.path_length_m is None
    assert result.gear_shifts is None
    assert result.goal_position_error_m is None
    assert result.goal_yaw_error_rad is None
    assert result.max_abs_curvature is None


def test_zero_is_not_unavailable():

    result = PlanningMetrics(
        planning_time_sec=0.0,
        path_length_m=0.0,
        gear_shifts=0,
        goal_position_error_m=0.0,
        goal_yaw_error_rad=0.0,
        max_abs_curvature=0.0,
    )

    assert result.path_length_m == 0.0
    assert result.gear_shifts == 0


@pytest.mark.parametrize(
    "field",
    [
        "planning_time_sec",
        "path_length_m",
        "goal_position_error_m",
        "goal_yaw_error_rad",
        "max_abs_curvature",
    ],
)
@pytest.mark.parametrize(
    "value",
    [-1.0, float("inf"), float("nan")],
)
def test_invalid_float_values(metrics, field, value):

    with pytest.raises(ValueError):
        replace(metrics, **{field: value})


@pytest.mark.parametrize(
    "field",
    [
        "planning_time_sec",
        "path_length_m",
        "goal_position_error_m",
        "goal_yaw_error_rad",
        "max_abs_curvature",
    ],
)
@pytest.mark.parametrize("value", [True, "1.0"])
def test_invalid_float_types(metrics, field, value):

    with pytest.raises(TypeError):
        replace(metrics, **{field: value})


@pytest.mark.parametrize(
    "field",
    [
        "gear_shifts",
        "expanded_states",
        "candidate_attempts",
        "analytic_expansion_attempts",
    ],
)
def test_negative_counts(metrics, field):

    with pytest.raises(ValueError):
        replace(metrics, **{field: -1})


@pytest.mark.parametrize(
    "field",
    [
        "gear_shifts",
        "expanded_states",
        "candidate_attempts",
        "analytic_expansion_attempts",
    ],
)
@pytest.mark.parametrize("value", [True, 1.5])
def test_invalid_count_types(metrics, field, value):

    with pytest.raises(TypeError):
        replace(metrics, **{field: value})


def test_maximum_yaw_error(metrics):

    result = replace(
        metrics,
        goal_yaw_error_rad=math.pi,
    )

    assert result.goal_yaw_error_rad == math.pi


def test_excessive_yaw_error(metrics):

    with pytest.raises(ValueError):
        replace(
            metrics,
            goal_yaw_error_rad=math.pi + 0.01,
        )


def test_float_normalization(metrics):

    result = replace(metrics, path_length_m=10)

    assert type(result.path_length_m) is float


def test_metrics_immutable(metrics):

    with pytest.raises(FrozenInstanceError):
        metrics.gear_shifts = 2
