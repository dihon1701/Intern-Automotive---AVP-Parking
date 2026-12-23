"""Focused PlanningResult integration tests.

All validation outcomes and planning metrics
in this test module are synthetic.
"""

from dataclasses import FrozenInstanceError, replace

import pytest

from avp_planning_core.models.enums import (
    MovementDirection,
    MissionType,
    PlanningStatus,
    ValidationStatus,
    PathSegmentType,
    ModuleStatus,
    ErrorScope,
    PlanningErrorCode,
)

from avp_planning_core.models.errors import PlanningError
from avp_planning_core.models.geometry import Pose2D

from avp_planning_core.models.path import (
    PathPoint,
    PlanningPath,
)

from avp_planning_core.models.route import (
    GlobalRoute,
    ReferencePath,
)

from avp_planning_core.models.transition import (
    TransitionCandidate,
)

from avp_planning_core.models.validation import (
    MANDATORY_VALIDATION_CHECKS,
    ValidationCheck,
    PathValidationResult,
)

from avp_planning_core.models.diagnostics import (
    ModuleDiagnostic,
    CandidateDiagnostic,
    PlanningDiagnostics,
)

from avp_planning_core.models.metrics import PlanningMetrics

from avp_planning_core.models.planning_result import (
    PlanningResultContext,
    PathSegmentInfo,
    PlanningResult,
)


def make_validation(mission_type):

    return PathValidationResult(
        checks=tuple(
            ValidationCheck(
                check_id=check_id,
                status=(
                    ValidationStatus.NOT_APPLICABLE
                    if (
                        mission_type is MissionType.UNPARKING
                        and check_id == "PARKING_FOOTPRINT"
                    )
                    else ValidationStatus.PASS
                ),
            )
            for check_id in MANDATORY_VALIDATION_CHECKS
        )
    )


def make_success(
    mission_type=MissionType.PARKING,
):

    poses = tuple(
        Pose2D(float(i), 0.0, 0.0)
        for i in range(7)
    )

    path = PlanningPath(
        points=tuple(
            PathPoint(
                pose=pose,
                direction=(
                    MovementDirection.STATIONARY
                    if i == len(poses) - 1
                    else MovementDirection.FORWARD
                ),
                curvature=0.0,
                accumulated_distance_m=float(i),
            )
            for i, pose in enumerate(poses)
        )
    )

    first_type = (
        PathSegmentType.ROAD
        if mission_type is MissionType.PARKING
        else PathSegmentType.PARKING
    )

    second_type = (
        PathSegmentType.PARKING
        if mission_type is MissionType.PARKING
        else PathSegmentType.ROAD
    )

    return PlanningResult(
        context=PlanningResultContext(
            request_id="synthetic_001",
            map_sha256="a" * 64,
            scenario_sha256="b" * 64,
            config_sha256="c" * 64,
            frame_id="map",
            start_pose=poses[0],
            goal_pose=poses[-1],
        ),
        mission_type=mission_type,
        status=PlanningStatus.SUCCESS,
        global_route=GlobalRoute(
            lanelet_ids=(101, 102),
            route_length_m=2.0,
        ),
        reference_path=ReferencePath(
            poses=(
                poses[:3]
                if mission_type is MissionType.PARKING
                else poses[2:]
            ),
            lanelet_ids=(101, 102),
            length_m=(
                2.0
                if mission_type is MissionType.PARKING
                else 4.0
            ),
        ),
        selected_transition=TransitionCandidate(
            candidate_id="candidate_003",
            pose=poses[2],
            lanelet_id=102,
            route_distance_m=(
                2.0
                if mission_type is MissionType.PARKING
                else 0.0
            ),
            priority_score=0.5,
        ),
        final_path=path,
        validation=make_validation(mission_type),
        metrics=PlanningMetrics(
            planning_time_sec=0.82,
            path_length_m=6.0,
            gear_shifts=0,
            goal_position_error_m=0.0,
            goal_yaw_error_rad=0.0,
            max_abs_curvature=0.0,
            expanded_states=1245,
            candidate_attempts=3,
            analytic_expansion_attempts=7,
        ),
        diagnostics=PlanningDiagnostics(
            module_results=(
                ModuleDiagnostic(
                    module_name="parking_planner",
                    status=ModuleStatus.SUCCESS,
                    elapsed_sec=0.35,
                    candidate_id="candidate_003",
                ),
            ),
            candidate_results=(
                CandidateDiagnostic(
                    candidate_id="candidate_001",
                    status=ModuleStatus.FAILURE,
                    failed_module="parking_planner",
                    reason="No feasible path",
                ),
                CandidateDiagnostic(
                    candidate_id="candidate_002",
                    status=ModuleStatus.FAILURE,
                    failed_module="parking_planner",
                    reason="Collision detected",
                ),
                CandidateDiagnostic(
                    candidate_id="candidate_003",
                    status=ModuleStatus.SUCCESS,
                ),
            ),
        ),
        segments=(
            PathSegmentInfo(
                segment_type=first_type,
                start_point_index=0,
                end_point_index=2,
            ),
            PathSegmentInfo(
                segment_type=second_type,
                start_point_index=2,
                end_point_index=6,
            ),
        ),
    )


def make_terminal_error(scope=ErrorScope.REQUEST):

    # Use an existing non-NONE error code without
    # assuming a new enum member name.
    code = next(
        item
        for item in PlanningErrorCode
        if item.value != 0
    )

    return PlanningError(
        code=code,
        scope=scope,
        message="Synthetic terminal error",
    )


def make_failure():

    success = make_success()

    return replace(
        success,
        status=PlanningStatus.FAILURE,
        selected_transition=None,
        final_path=None,
        validation=PathValidationResult(
            checks=(
                ValidationCheck(
                    check_id="COLLISION",
                    status=ValidationStatus.FAIL,
                    reason="Synthetic collision",
                ),
            )
        ),
        metrics=PlanningMetrics(
            planning_time_sec=10.0,
            expanded_states=100000,
            candidate_attempts=3,
        ),
        diagnostics=PlanningDiagnostics(
            module_results=(),
            candidate_results=(),
            failure_reason="No feasible path",
            terminal_error=make_terminal_error(),
        ),
        segments=(),
    )


@pytest.fixture
def success():

    return make_success()


@pytest.fixture
def failure():

    return make_failure()


def test_parking_success(success):

    assert success.status is PlanningStatus.SUCCESS
    assert success.mission_type is MissionType.PARKING
    assert success.final_path.length_m == 6.0
    assert success.metrics.path_length_m == 6.0

    assert success.validation.is_valid_for(
        MissionType.PARKING
    )


def test_unparking_success():

    result = make_success(MissionType.UNPARKING)

    assert result.status is PlanningStatus.SUCCESS

    assert result.validation.is_valid_for(
        MissionType.UNPARKING
    )


def test_failed_candidates_allowed_on_success(success):

    assert success.diagnostics.candidate_results[0].status \
        is ModuleStatus.FAILURE

    assert success.diagnostics.candidate_results[-1].status \
        is ModuleStatus.SUCCESS


def test_failure_result(failure):

    assert failure.status is PlanningStatus.FAILURE
    assert failure.final_path is None
    assert failure.segments == ()
    assert failure.metrics.path_length_m is None
    assert failure.diagnostics.failure_reason


def test_failure_without_terminal_error(failure):

    result = replace(
        failure,
        diagnostics=replace(
            failure.diagnostics,
            terminal_error=None,
        ),
    )

    assert result.status is PlanningStatus.FAILURE


def test_success_requires_final_path(success):

    with pytest.raises(ValueError):
        replace(success, final_path=None)


def test_success_rejects_empty_path(success):

    with pytest.raises(ValueError):
        replace(
            success,
            final_path=PlanningPath(points=()),
        )


def test_success_rejects_wrong_mission_validation(success):

    with pytest.raises(ValueError):
        replace(
            success,
            mission_type=MissionType.UNPARKING,
        )


def test_success_rejects_partial_validation(success):

    with pytest.raises(ValueError):
        replace(
            success,
            validation=PathValidationResult(
                checks=success.validation.checks[:-1],
            ),
        )


def test_success_rejects_collision_failure(success):

    validation = PathValidationResult(
        checks=tuple(
            replace(
                check,
                status=ValidationStatus.FAIL,
                reason="Synthetic collision",
            )
            if check.check_id == "COLLISION"
            else check
            for check in success.validation.checks
        )
    )

    with pytest.raises(ValueError):
        replace(success, validation=validation)


def test_success_rejects_failure_reason(success):

    with pytest.raises(ValueError):
        replace(
            success,
            diagnostics=replace(
                success.diagnostics,
                failure_reason="Failure",
            ),
        )


def test_success_rejects_terminal_error(success):

    with pytest.raises(ValueError):
        replace(
            success,
            diagnostics=replace(
                success.diagnostics,
                terminal_error=make_terminal_error(),
            ),
        )


@pytest.mark.parametrize(
    "field",
    [
        "path_length_m",
        "gear_shifts",
        "goal_position_error_m",
        "goal_yaw_error_rad",
        "max_abs_curvature",
    ],
)
def test_success_requires_path_metrics(success, field):

    with pytest.raises(ValueError):
        replace(
            success,
            metrics=replace(
                success.metrics,
                **{field: None},
            ),
        )


def test_failure_rejects_final_path(success, failure):

    with pytest.raises(ValueError):
        replace(
            failure,
            final_path=success.final_path,
        )


@pytest.mark.parametrize("reason", ["", "   "])
def test_failure_requires_reason(failure, reason):

    with pytest.raises(ValueError):
        replace(
            failure,
            diagnostics=replace(
                failure.diagnostics,
                failure_reason=reason,
            ),
        )


def test_failure_rejects_segments(success, failure):

    with pytest.raises(ValueError):
        replace(
            failure,
            segments=success.segments,
        )


@pytest.mark.parametrize(
    "field",
    [
        "path_length_m",
        "gear_shifts",
        "goal_position_error_m",
        "goal_yaw_error_rad",
        "max_abs_curvature",
    ],
)
def test_failure_rejects_final_path_metrics(
    failure, field
):

    with pytest.raises(ValueError):
        replace(
            failure,
            metrics=replace(
                failure.metrics,
                **{field: 0},
            ),
        )


@pytest.mark.parametrize(
    "scope",
    [
        ErrorScope.SEARCH_BRANCH,
        ErrorScope.CANDIDATE,
    ],
)
def test_terminal_error_requires_request_scope(
    failure, scope
):

    with pytest.raises(ValueError):
        replace(
            failure,
            diagnostics=replace(
                failure.diagnostics,
                terminal_error=make_terminal_error(scope),
            ),
        )


@pytest.mark.parametrize(
    "ranges",
    [
        (),
        ((1, 2), (2, 6)),
        ((0, 2), (3, 6)),
        ((0, 3), (2, 6)),
        ((0, 2), (2, 5)),
        ((0, 2), (2, 7)),
    ],
)
def test_invalid_segment_coverage(success, ranges):

    segments = tuple(
        PathSegmentInfo(
            segment_type=(
                PathSegmentType.ROAD
                if i == 0
                else PathSegmentType.PARKING
            ),
            start_point_index=start,
            end_point_index=end,
        )
        for i, (start, end) in enumerate(ranges)
    )

    with pytest.raises(ValueError):
        replace(success, segments=segments)


def test_zero_motion_segment_allowed(success):

    result = replace(
        success,
        segments=(
            PathSegmentInfo(
                segment_type=PathSegmentType.ROAD,
                start_point_index=0,
                end_point_index=0,
            ),
            PathSegmentInfo(
                segment_type=PathSegmentType.PARKING,
                start_point_index=0,
                end_point_index=6,
            ),
        ),
    )

    assert result.segments[0].end_point_index == 0


@pytest.mark.parametrize(
    "field,value",
    [
        ("context", None),
        ("mission_type", 1),
        ("status", 1),
        ("global_route", (101, 102)),
        ("reference_path", ()),
        ("selected_transition", "candidate_003"),
        ("final_path", []),
        ("validation", None),
        ("metrics", None),
        ("diagnostics", None),
        ("segments", []),
        ("segments", ("invalid",)),
    ],
)
def test_invalid_result_types(success, field, value):

    with pytest.raises(TypeError):
        replace(success, **{field: value})


def test_result_immutable(success):

    with pytest.raises(FrozenInstanceError):
        success.status = PlanningStatus.FAILURE
