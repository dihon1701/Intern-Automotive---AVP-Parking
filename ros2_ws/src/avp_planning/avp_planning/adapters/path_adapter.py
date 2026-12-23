"""Convert Core geometric paths into ROS Path messages."""

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

from avp_planning_core.models.path import PlanningPath

from avp_planning.adapters.geometry_adapter import (
    pose2d_to_pose,
)


def _validate_frame_id(frame_id: str) -> None:
    """Require an explicit nonblank coordinate frame."""

    if type(frame_id) is not str:
        raise TypeError("frame_id must be str")

    if not frame_id.strip():
        raise ValueError("frame_id must not be blank")


def _validate_stamp(stamp: Time) -> None:
    """Validate the ROS Time representation.

    No freshness, clock-domain or runtime validation
    is performed.
    """

    if type(stamp) is not Time:
        raise TypeError("stamp must be builtin_interfaces.msg.Time")

    if type(stamp.sec) is not int:
        raise TypeError("stamp.sec must be int")

    if type(stamp.nanosec) is not int:
        raise TypeError("stamp.nanosec must be int")

    if not -(2**31) <= stamp.sec < 2**31:
        raise ValueError("stamp.sec is outside int32 range")

    if not 0 <= stamp.nanosec < 1_000_000_000:
        raise ValueError("stamp.nanosec is outside valid range")


def _copy_stamp(stamp: Time) -> Time:

    return Time(
        sec=stamp.sec,
        nanosec=stamp.nanosec,
    )


def planning_path_to_ros_path(
    path: PlanningPath,
    frame_id: str,
    stamp: Time,
) -> Path:
    """Convert a Core path into a geometric ROS Path.

    Preserve point order, rear-axle positions and vehicle
    headings, including reverse motion.

    Direction, curvature and accumulated distance remain
    in the Core path and are not encoded in ROS Path.

    The caller supplies the coordinate frame and stamp.
    No TF, timing, resampling or publication is performed.

    An empty Core path produces an empty ROS Path.
    This conversion is not a clear-path instruction.
    """

    if type(path) is not PlanningPath:
        raise TypeError("path must be PlanningPath")

    _validate_frame_id(frame_id)
    _validate_stamp(stamp)

    result = Path()

    result.header.frame_id = frame_id
    result.header.stamp = _copy_stamp(stamp)

    for point in path.points:

        stamped = PoseStamped()

        stamped.header.frame_id = frame_id
        stamped.header.stamp = _copy_stamp(stamp)

        stamped.pose = pose2d_to_pose(
            point.pose
        )

        result.poses.append(stamped)

    return result
