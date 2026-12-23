"""Persistent PlanningResult ROS adapter contracts."""

import pytest

from builtin_interfaces.msg import Time
from nav_msgs.msg import Path

from avp_planning_core.models.enums import (
    MissionType,
    MovementDirection,
    PathSegmentType,
    PlanningStatus,
    ValidationStatus,
)

from avp_planning_core.models.geometry import Pose2D

from avp_planning_core.models.path import (
    PathPoint,
    PlanningPath,
)

from avp_planning_core.models.planning_result import (
    PlanningResult,
    PlanningResultContext,
    PathSegmentInfo,
)

from avp_planning_core.models.validation import (
    MANDATORY_VALIDATION_CHECKS,
    ValidationCheck,
    PathValidationResult,
)

from avp_planning_core.models.metrics import (
    PlanningMetrics,
)

from avp_planning_core.models.diagnostics import (
    PlanningDiagnostics,
)

from avp_planning.adapters.planning_result_adapter import (
    planning_result_to_ros_path,
)


def make_result(mission_type, status):
    """Construct a synthetic structural test fixture.

    PASS checks are fixture data only, not evidence of
    real collision or kinematic validation.
    """

    start = Pose2D(0.0, 0.0, 0.0)
    goal = Pose2D(1.0, 0.0, 0.0)

    context = PlanningResultContext(
        request_id="adapter-test",
        map_sha256="a" * 64,
        scenario_sha256="b" * 64,
        config_sha256="c" * 64,
        frame_id="map",
        start_pose=start,
        goal_pose=goal,
    )

    if status is PlanningStatus.SUCCESS:

        path = PlanningPath(
            points=(
                PathPoint(
                    start,
                    MovementDirection.FORWARD,
                    0.0,
                    0.0,
                ),
                PathPoint(
                    goal,
                    MovementDirection.STATIONARY,
                    0.0,
                    1.0,
                ),
            )
        )

        validation = PathValidationResult(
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

        metrics = PlanningMetrics(
            planning_time_sec=0.1,
            path_length_m=1.0,
            gear_shifts=0,
            goal_position_error_m=0.0,
            goal_yaw_error_rad=0.0,
            max_abs_curvature=0.0,
        )

        diagnostics = PlanningDiagnostics(
            module_results=(),
            candidate_results=(),
        )

        segments = (
            PathSegmentInfo(
                segment_type=PathSegmentType.PARKING,
                start_point_index=0,
                end_point_index=1,
            ),
        )

    else:

        path = None

        validation = PathValidationResult(
            checks=()
        )

        metrics = PlanningMetrics(
            planning_time_sec=0.1,
        )

        diagnostics = PlanningDiagnostics(
            module_results=(),
            candidate_results=(),
            failure_reason="Synthetic planning failure",
        )

        segments = ()

    return PlanningResult(
        context=context,
        mission_type=mission_type,
        status=status,
        global_route=None,
        reference_path=None,
        selected_transition=None,
        final_path=path,
        validation=validation,
        metrics=metrics,
        diagnostics=diagnostics,
        segments=segments,
    )


@pytest.mark.parametrize(
    "mission_type",
    (
        MissionType.PARKING,
        MissionType.UNPARKING,
    ),
)
def test_successful_result_conversion(mission_type):

    core = make_result(
        mission_type,
        PlanningStatus.SUCCESS,
    )

    result = planning_result_to_ros_path(
        core,
        Time(sec=42, nanosec=123),
    )

    assert type(result) is Path
    assert len(result.poses) == 2

    assert result.header.frame_id == (
        core.context.frame_id
    )

    assert result.header.stamp.sec == 42
    assert result.header.stamp.nanosec == 123

    assert [
        point.pose.position.x
        for point in result.poses
    ] == [0.0, 1.0]


@pytest.mark.parametrize(
    "mission_type",
    (
        MissionType.PARKING,
        MissionType.UNPARKING,
    ),
)
def test_failure_returns_none(mission_type):

    core = make_result(
        mission_type,
        PlanningStatus.FAILURE,
    )

    assert planning_result_to_ros_path(
        core, Time()
    ) is None


def test_original_result_is_preserved():

    core = make_result(
        MissionType.PARKING,
        PlanningStatus.SUCCESS,
    )

    original_path = core.final_path
    original_validation = core.validation
    original_metrics = core.metrics
    original_diagnostics = core.diagnostics

    result = planning_result_to_ros_path(
        core, Time()
    )

    result.poses[0].pose.position.x = 999.0

    assert core.final_path is original_path
    assert core.validation is original_validation
    assert core.metrics is original_metrics
    assert core.diagnostics is original_diagnostics

    assert core.final_path.points[0].pose.x == 0.0

    assert core.status is PlanningStatus.SUCCESS


@pytest.mark.parametrize(
    "value",
    (None, Path(), PlanningPath(points=())),
)
def test_invalid_result_type(value):

    with pytest.raises(TypeError):

        planning_result_to_ros_path(
            value, Time()
        )


@pytest.mark.parametrize(
    "status",
    (
        PlanningStatus.SUCCESS,
        PlanningStatus.FAILURE,
    ),
)
def test_invalid_stamp_rejected_for_both_statuses(status):

    core = make_result(
        MissionType.PARKING,
        status,
    )

    with pytest.raises(TypeError):

        planning_result_to_ros_path(
            core, None
        )


def test_invalid_nanosec_rejected():

    core = make_result(
        MissionType.PARKING,
        PlanningStatus.SUCCESS,
    )

    with pytest.raises(ValueError):

        planning_result_to_ros_path(
            core,
            Time(sec=0, nanosec=1_000_000_000),
        )
