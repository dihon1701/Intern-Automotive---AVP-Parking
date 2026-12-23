"""Persistent contracts for map, mission and route interfaces."""

import inspect

from dataclasses import FrozenInstanceError
from typing import get_type_hints

import pytest

from avp_planning_core.models.enums import ModuleStatus
from avp_planning_core.models.geometry import Pose2D
from avp_planning_core.models.map_context import MapContext

from avp_planning_core.models.mission import (
    MissionRequest,
    ResolvedMission,
)

from avp_planning_core.models.route import (
    GlobalRoute,
    ReferencePath,
)

from avp_planning_core.models.vehicle import VehicleParameters

from avp_planning_core.map.map_repository import (
    MapRepository,
)

from avp_planning_core.mission.mission_resolver import (
    MissionResolver,
)

from avp_planning_core.global_planner.global_route_planner import (
    GlobalRoutePlanner,
    GlobalPlanningResult,
)

from avp_planning_core.parking_planner.transition_pose_generator import (
    TransitionPoseGenerator,
)


@pytest.mark.parametrize(
    "protocol",
    [
        MapRepository,
        MissionResolver,
        GlobalRoutePlanner,
        TransitionPoseGenerator,
    ],
)
def test_interface_cannot_be_instantiated(protocol):
    with pytest.raises(TypeError):
        protocol()


@pytest.mark.parametrize(
    "interface,method_name,parameters",
    [
        (
            MapRepository,
            "get_map_context",
            ("self",),
        ),
        (
            MapRepository,
            "get_lanelet_map",
            ("self",),
        ),
        (
            MapRepository,
            "get_routing_graph",
            ("self",),
        ),
        (
            MissionResolver,
            "resolve",
            (
                "self",
                "mission",
                "map_context",
                "vehicle_params",
            ),
        ),
        (
            GlobalRoutePlanner,
            "plan",
            (
                "self",
                "request",
                "map_repository",
                "budget",
            ),
        ),
        (
            TransitionPoseGenerator,
            "generate",
            (
                "self",
                "request",
                "reference_path",
                "collision_checker",
                "budget",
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


def test_map_context_type_binding():
    hints = get_type_hints(
        MapRepository.get_map_context
    )

    assert hints["return"] is MapContext


def test_lanelet2_deferred_annotations():
    map_annotations = inspect.get_annotations(
        MapRepository.get_lanelet_map,
        eval_str=False,
    )

    graph_annotations = inspect.get_annotations(
        MapRepository.get_routing_graph,
        eval_str=False,
    )

    assert map_annotations["return"] == "LaneletMap"

    assert graph_annotations["return"] == "RoutingGraph"


def test_mission_resolver_type_bindings():
    hints = get_type_hints(MissionResolver.resolve)

    assert hints["mission"] is MissionRequest
    assert hints["map_context"] is MapContext
    assert hints["vehicle_params"] is VehicleParameters
    assert hints["return"] is ResolvedMission


def test_global_planner_deferred_annotations():
    annotations = inspect.get_annotations(
        GlobalRoutePlanner.plan,
        eval_str=False,
    )

    assert annotations["request"] == "PlanningRequest"
    assert annotations["map_repository"] == "MapRepository"
    assert annotations["budget"] == "PlanningBudget"
    assert annotations["return"] == "GlobalPlanningResult"


def test_transition_generator_deferred_annotations():
    annotations = inspect.get_annotations(
        TransitionPoseGenerator.generate,
        eval_str=False,
    )

    assert annotations["request"] == "PlanningRequest"
    assert annotations["reference_path"] == "ReferencePath"
    assert annotations["collision_checker"] == "CollisionChecker"
    assert annotations["budget"] == "PlanningBudget"

    assert annotations["return"] == (
        "tuple[TransitionCandidate, ...]"
    )


@pytest.fixture
def route():
    return GlobalRoute(
        lanelet_ids=(101, 102),
        route_length_m=2.0,
    )


@pytest.fixture
def reference_path():
    return ReferencePath(
        poses=(
            Pose2D(0.0, 0.0, 0.0),
            Pose2D(2.0, 0.0, 0.0),
        ),
        lanelet_ids=(101, 102),
        length_m=2.0,
    )


NON_SUCCESS_STATUSES = tuple(
    status
    for status in ModuleStatus
    if status is not ModuleStatus.SUCCESS
)


def test_success_result(route, reference_path):
    result = GlobalPlanningResult(
        route=route,
        reference_path=reference_path,
        status=ModuleStatus.SUCCESS,
    )

    assert result.route is route
    assert result.reference_path is reference_path
    assert result.status is ModuleStatus.SUCCESS
    assert result.reason == ""


@pytest.mark.parametrize("status", NON_SUCCESS_STATUSES)
def test_non_success_result(status):
    result = GlobalPlanningResult(
        route=None,
        reference_path=None,
        status=status,
        reason="Global route unavailable",
    )

    assert result.status is status
    assert result.reason


@pytest.mark.parametrize("status", NON_SUCCESS_STATUSES)
def test_non_success_can_retain_partial_route(status, route):
    result = GlobalPlanningResult(
        route=route,
        reference_path=None,
        status=status,
        reason="Reference path unavailable",
    )

    assert result.route is route
    assert result.reference_path is None
    assert result.status is not ModuleStatus.SUCCESS


def test_result_is_immutable(route, reference_path):
    result = GlobalPlanningResult(
        route=route,
        reference_path=reference_path,
        status=ModuleStatus.SUCCESS,
    )

    with pytest.raises(FrozenInstanceError):
        result.reason = "Modified"


def test_success_requires_route(reference_path):
    with pytest.raises(ValueError):
        GlobalPlanningResult(
            route=None,
            reference_path=reference_path,
            status=ModuleStatus.SUCCESS,
        )


def test_success_requires_reference_path(route):
    with pytest.raises(ValueError):
        GlobalPlanningResult(
            route=route,
            reference_path=None,
            status=ModuleStatus.SUCCESS,
        )


def test_success_rejects_empty_route(reference_path):
    with pytest.raises(ValueError):
        GlobalPlanningResult(
            route=GlobalRoute(
                lanelet_ids=(),
                route_length_m=0.0,
            ),
            reference_path=reference_path,
            status=ModuleStatus.SUCCESS,
        )


def test_success_rejects_empty_reference_path(route):
    with pytest.raises(ValueError):
        GlobalPlanningResult(
            route=route,
            reference_path=ReferencePath(
                poses=(),
                lanelet_ids=(),
                length_m=0.0,
            ),
            status=ModuleStatus.SUCCESS,
        )


def test_success_rejects_failure_reason(route, reference_path):
    with pytest.raises(ValueError):
        GlobalPlanningResult(
            route=route,
            reference_path=reference_path,
            status=ModuleStatus.SUCCESS,
            reason="Unexpected failure",
        )


@pytest.mark.parametrize("status", NON_SUCCESS_STATUSES)
@pytest.mark.parametrize("reason", ["", "   "])
def test_non_success_requires_reason(status, reason):
    with pytest.raises(ValueError):
        GlobalPlanningResult(
            route=None,
            reference_path=None,
            status=status,
            reason=reason,
        )


@pytest.mark.parametrize(
    "overrides",
    [
        {"route": ()},
        {"reference_path": ()},
        {"status": 1},
        {"reason": None},
    ],
)
def test_invalid_result_types(
    route,
    reference_path,
    overrides,
):
    kwargs = {
        "route": route,
        "reference_path": reference_path,
        "status": ModuleStatus.SUCCESS,
        "reason": "",
    }

    kwargs.update(overrides)

    with pytest.raises(TypeError):
        GlobalPlanningResult(**kwargs)
