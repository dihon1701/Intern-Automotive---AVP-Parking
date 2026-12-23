"""ROS geometry conversions for the planar AVP core."""

import math

from geometry_msgs.msg import Pose, Quaternion

from avp_planning_core.models.geometry import Pose2D


QUATERNION_NORM_TOLERANCE = 1e-6
PLANAR_TILT_TOLERANCE_RAD = 1e-6


def yaw_to_quaternion(yaw: float) -> Quaternion:
    """Convert a finite yaw into a unit planar quaternion."""

    normalized_yaw = Pose2D(
        0.0, 0.0, yaw
    ).yaw

    half_yaw = normalized_yaw / 2.0

    return Quaternion(
        x=0.0,
        y=0.0,
        z=math.sin(half_yaw),
        w=math.cos(half_yaw),
    )


def quaternion_to_yaw(quaternion: Quaternion) -> float:
    """Convert a valid near-planar quaternion into Core yaw.

    Quaternion sign does not change the represented
    orientation. Invalid norms and non-planar rotations
    outside the approved tolerance are rejected.
    """

    if type(quaternion) is not Quaternion:

        raise TypeError(
            "quaternion must be geometry_msgs.msg.Quaternion"
        )

    components = (
        quaternion.x,
        quaternion.y,
        quaternion.z,
        quaternion.w,
    )

    if not all(
        math.isfinite(value)
        for value in components
    ):

        raise ValueError(
            "Quaternion components must be finite"
        )

    norm = math.hypot(*components)

    if norm == 0.0 or not math.isfinite(norm):

        raise ValueError(
            "Quaternion norm must be finite and non-zero"
        )

    if abs(norm - 1.0) > QUATERNION_NORM_TOLERANCE:

        raise ValueError(
            "Quaternion norm exceeds tolerance"
        )

    qx, qy, qz, qw = (
        value / norm
        for value in components
    )

    tilt = 2.0 * math.asin(
        min(1.0, math.hypot(qx, qy))
    )

    if tilt > PLANAR_TILT_TOLERANCE_RAD:

        raise ValueError(
            "Quaternion orientation is not planar"
        )

    yaw = 2.0 * math.atan2(qz, qw)

    return Pose2D(
        0.0, 0.0, yaw
    ).yaw


def pose_to_pose2d(pose: Pose) -> Pose2D:
    """Convert ROS Pose into a planar rear-axle Pose2D.

    The caller must ensure that the input pose already
    uses the expected coordinate frame and reference point.

    Finite z is discarded by this geometric conversion.
    Runtime height policy belongs to the input adapter.
    """

    if type(pose) is not Pose:

        raise TypeError(
            "pose must be geometry_msgs.msg.Pose"
        )

    if not math.isfinite(pose.position.z):

        raise ValueError(
            "Pose position.z must be finite"
        )

    return Pose2D(
        x=pose.position.x,
        y=pose.position.y,
        yaw=quaternion_to_yaw(
            pose.orientation
        ),
    )


def pose2d_to_pose(pose: Pose2D) -> Pose:
    """Convert a Core Pose2D into a planar ROS Pose.

    No frame or vehicle reference point transformation
    is performed.
    """

    if type(pose) is not Pose2D:

        raise TypeError(
            "pose must be Pose2D"
        )

    result = Pose()

    result.position.x = pose.x
    result.position.y = pose.y
    result.position.z = 0.0

    result.orientation = yaw_to_quaternion(
        pose.yaw
    )

    return result
