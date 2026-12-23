"""Persistent contracts for search and path planning interfaces."""

import inspect
import math

from dataclasses import FrozenInstanceError
from typing import get_type_hints

import pytest

from avp_planning_core.models.enums import (
    ModuleStatus,
    MotionPolicy,
    MovementDirection,
)

from avp_planning_core.models.geometry import Pose2D

from avp_planning_core.models.path import (
    PathPoint,
    PlanningPath,
)

from avp_planning_core.config.configuration import (
    HybridAStarConfig,
    PlanningConstraints,
    ValidationConfig,
)

from avp_planning_core.planning.budget import PlanningBudget

from avp_planning_core.planning.search_result import SearchResult

from avp_planning_core.parking_planner.hybrid_astar import (
    HybridAStarPlanner,
)

from avp_planning_core.parking_planner.reeds_shepp import (
    ReedsSheppPlanner,
)

from avp_planning_core.global_planner.road_path_planner import (
    RoadPathPlanner,
)

from avp_planning_core.parking_planner.parking_planner import (
    ParkingPlanner,
)

from avp_planning_core.planning.path_integrator import (
    PathIntegrator,
)

from avp_planning_core.validation.path_validator import (
    PathValidator,
)


PROTOCOLS = (
    HybridAStarPlanner,
    ReedsSheppPlanner,
    RoadPathPlanner,
    ParkingPlanner,
    PathIntegrator,
    PathValidator,
)


@pytest.mark.parametrize("protocol", PROTOCOLS)
def test_protocol_cannot_be_instantiated(protocol):
    with pytest.raises(TypeError):
        protocol()


@pytest.mark.parametrize(
    "interface,method_name,parameters",
    [
        (
            HybridAStarPlanner,
            "plan",
            (
                "self",
                "start_pose",
                "goal_pose",
                "constraints",
                "config",
                "budget",
            ),
        ),
        (
            ReedsSheppPlanner,
            "distance",
            (
                "self",
                "start_pose",
                "goal_pose",
                "motion_policy",
                "budget",
            ),
        ),
        (
            ReedsSheppPlanner,
            "connect",
            (
                "self",
                "start_pose",
                "goal_pose",
                "motion_policy",
                "budget",
            ),
        ),
        (
            RoadPathPlanner,
            "plan",
            (
                "self",
                "request",
                "reference_path",
                "transition",
                "budget",
            ),
        ),
        (
            ParkingPlanner,
            "plan",
            (
                "self",
                "request",
                "transition",
                "budget",
            ),
        ),
        (
            PathIntegrator,
            "merge",
            (
                "self",
                "first_path",
                "second_path",
                "config",
            ),
        ),
        (
            PathValidator,
            "validate",
            (
                "self",
                "request",
                "path",
            ),
        ),
    ],
)
def test_interface_signature(
    interface,
    method_name,
    parameters,
):
    method = getattr(interface, method_name)

    assert tuple(
        inspect.signature(method).parameters
    ) == parameters


def test_hybrid_astar_type_bindings():

    assert get_type_hints(HybridAStarPlanner.plan) == {
        "start_pose": Pose2D,
        "goal_pose": Pose2D,
        "constraints": PlanningConstraints,
        "config": HybridAStarConfig,
        "budget": PlanningBudget,
        "return": SearchResult,
    }


@pytest.mark.parametrize(
    "method,return_type",
    [
        (ReedsSheppPlanner.distance, float),
        (
            ReedsSheppPlanner.connect,
            PlanningPath | None,
        ),
    ],
)
def test_reeds_shepp_type_bindings(
    method,
    return_type,
):

    assert get_type_hints(method) == {
        "start_pose": Pose2D,
        "goal_pose": Pose2D,
        "motion_policy": MotionPolicy,
        "budget": PlanningBudget,
        "return": return_type,
    }


def test_path_integrator_type_bindings():

    assert get_type_hints(PathIntegrator.merge) == {
        "first_path": PlanningPath,
        "second_path": PlanningPath,
        "config": ValidationConfig,
        "return": PlanningPath,
    }


@pytest.mark.parametrize(
    "method,expected",
    [
        (
            RoadPathPlanner.plan,
            {
                "request": "PlanningRequest",
                "reference_path": "ReferencePath",
                "transition": "TransitionCandidate",
                "budget": "PlanningBudget",
                "return": "SearchResult",
            },
        ),
        (
            ParkingPlanner.plan,
            {
                "request": "PlanningRequest",
                "transition": "TransitionCandidate",
                "budget": "PlanningBudget",
                "return": "SearchResult",
            },
        ),
        (
            PathValidator.validate,
            {
                "request": "PlanningRequest",
                "path": "PlanningPath",
                "return": "PathValidationResult",
            },
        ),
    ],
)
def test_deferred_annotations(method, expected):

    assert inspect.get_annotations(
        method,
        eval_str=False,
    ) == expected


@pytest.fixture
def path():

    return PlanningPath(
        points=(
            PathPoint(
                pose=Pose2D(0.0, 0.0, 0.0),
                direction=MovementDirection.FORWARD,
                curvature=0.0,
                accumulated_distance_m=0.0,
            ),
            PathPoint(
                pose=Pose2D(1.0, 0.0, 0.0),
                direction=MovementDirection.STATIONARY,
                curvature=0.0,
                accumulated_distance_m=1.0,
            ),
        ),
    )


NON_SUCCESS_STATUSES = tuple(
    status
    for status in ModuleStatus
    if status is not ModuleStatus.SUCCESS
)


def test_success_result(path):

    result = SearchResult(
        status=ModuleStatus.SUCCESS,
        path=path,
        expanded_states=25,
        elapsed_sec=0.5,
    )

    assert result.path is path
    assert result.status is ModuleStatus.SUCCESS
    assert result.expanded_states == 25
    assert result.elapsed_sec == 0.5
    assert result.reason == ""


@pytest.mark.parametrize(
    "status",
    NON_SUCCESS_STATUSES,
)
def test_non_success_result(status):

    result = SearchResult(
        status=status,
        path=None,
        expanded_states=0,
        elapsed_sec=0.0,
        reason="Synthetic termination",
    )

    assert result.status is status
    assert result.path is None
    assert result.reason


@pytest.mark.parametrize(
    "status",
    NON_SUCCESS_STATUSES,
)
def test_non_success_rejects_path(status, path):

    with pytest.raises(ValueError):
        SearchResult(
            status=status,
            path=path,
            expanded_states=10,
            elapsed_sec=0.1,
            reason="Incomplete search",
        )


@pytest.mark.parametrize(
    "status",
    NON_SUCCESS_STATUSES,
)
@pytest.mark.parametrize(
    "reason",
    ["", "   "],
)
def test_non_success_requires_reason(status, reason):

    with pytest.raises(ValueError):
        SearchResult(
            status=status,
            path=None,
            expanded_states=0,
            elapsed_sec=0.0,
            reason=reason,
        )


@pytest.mark.parametrize(
    "invalid_path",
    [
        None,
        PlanningPath(points=()),
    ],
)
def test_success_requires_non_empty_path(invalid_path):

    with pytest.raises(ValueError):
        SearchResult(
            status=ModuleStatus.SUCCESS,
            path=invalid_path,
            expanded_states=0,
            elapsed_sec=0.0,
        )


def test_success_rejects_failure_reason(path):

    with pytest.raises(ValueError):
        SearchResult(
            status=ModuleStatus.SUCCESS,
            path=path,
            expanded_states=10,
            elapsed_sec=0.1,
            reason="Unexpected failure",
        )


def test_result_is_immutable(path):

    result = SearchResult(
        status=ModuleStatus.SUCCESS,
        path=path,
        expanded_states=10,
        elapsed_sec=0.1,
    )

    with pytest.raises(FrozenInstanceError):
        result.expanded_states = 20


@pytest.mark.parametrize(
    "elapsed_sec",
    [0, 0.0, -0.0, 2, 0.5],
)
def test_elapsed_time_normalization(
    path,
    elapsed_sec,
):

    result = SearchResult(
        status=ModuleStatus.SUCCESS,
        path=path,
        expanded_states=0,
        elapsed_sec=elapsed_sec,
    )

    assert type(result.elapsed_sec) is float
    assert result.elapsed_sec == float(elapsed_sec)

    if result.elapsed_sec == 0.0:
        assert math.copysign(
            1.0,
            result.elapsed_sec,
        ) == 1.0


@pytest.mark.parametrize(
    "overrides,error_type",
    [
        ({"status": 1}, TypeError),
        ({"path": ()}, TypeError),
        ({"expanded_states": True}, TypeError),
        ({"expanded_states": 1.0}, TypeError),
        ({"expanded_states": -1}, ValueError),
        ({"elapsed_sec": True}, TypeError),
        ({"elapsed_sec": "0.5"}, TypeError),
        ({"elapsed_sec": -0.1}, ValueError),
        ({"elapsed_sec": float("nan")}, ValueError),
        ({"elapsed_sec": float("inf")}, ValueError),
        ({"elapsed_sec": float("-inf")}, ValueError),
        ({"elapsed_sec": 10 ** 400}, ValueError),
        ({"reason": None}, TypeError),
    ],
)
def test_invalid_result_fields(
    path,
    overrides,
    error_type,
):

    kwargs = {
        "status": ModuleStatus.SUCCESS,
        "path": path,
        "expanded_states": 0,
        "elapsed_sec": 0.0,
        "reason": "",
    }

    kwargs.update(overrides)

    with pytest.raises(error_type):
        SearchResult(**kwargs)
