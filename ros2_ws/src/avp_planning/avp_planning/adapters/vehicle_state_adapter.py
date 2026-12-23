"""Convert manual planar initialization inputs to immutable Core state."""
import math
from geometry_msgs.msg import PoseWithCovarianceStamped
from avp_planning_core.models.geometry import Pose2D
from avp_planning_core.models.vehicle import VehicleState
from avp_planning_core.models.enums import MovementDirection
from .geometry_adapter import pose_to_pose2d

HEIGHT_TOLERANCE_M = 1e-6


def stationary_state(pose: Pose2D) -> VehicleState:
    return VehicleState(pose=pose, speed_mps=0.0,
                        direction=MovementDirection.STATIONARY)


def initialpose_to_vehicle_state(message: PoseWithCovarianceStamped) -> VehicleState:
    if type(message) is not PoseWithCovarianceStamped:
        raise TypeError("Expected PoseWithCovarianceStamped")
    if message.header.frame_id != "map":
        raise ValueError("Initial pose frame must be map")
    pose = message.pose.pose
    if not math.isfinite(pose.position.z) or abs(pose.position.z) > HEIGHT_TOLERANCE_M:
        raise ValueError("Initial pose height exceeds planar tolerance")
    return stationary_state(pose_to_pose2d(pose))
