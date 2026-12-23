"""Convert successful Core results into geometric ROS paths."""

from builtin_interfaces.msg import Time
from nav_msgs.msg import Path

from avp_planning_core.models.enums import PlanningStatus

from avp_planning_core.models.planning_result import (
    PlanningResult,
)

from avp_planning.adapters.path_adapter import (
    _validate_stamp,
    planning_path_to_ros_path,
)


def planning_result_to_ros_path(
    result: PlanningResult,
    stamp: Time,
) -> Path | None:
    """Convert a successful PlanningResult into ROS Path.

    FAILURE returns None, not an empty clear-path message.

    A successful conversion does not grant publication
    permission or certify runtime freshness.

    Validation, metrics and diagnostics are preserved
    in the original immutable Core result.
    """

    if type(result) is not PlanningResult:
        raise TypeError("result must be PlanningResult")

    _validate_stamp(stamp)

    if result.status is PlanningStatus.FAILURE:
        return None

    if result.status is not PlanningStatus.SUCCESS:
        raise ValueError("Unsupported planning status")

    if (
        result.final_path is None
        or not result.final_path.points
    ):
        raise ValueError(
            "Successful result requires a nonempty final path"
        )

    if not result.validation.is_valid_for(
        result.mission_type
    ):
        raise ValueError(
            "Successful result requires complete valid checks"
        )

    return planning_path_to_ros_path(
        path=result.final_path,
        frame_id=result.context.frame_id,
        stamp=stamp,
    )
