"""Rear-axle-centered constant-steering bicycle kinematics.

Implements the VehicleKinematics protocol without depending on ROS.
Signed distance: positive forward, negative reverse.
Steering: positive left, negative right. Pose yaw is vehicle heading.
"""
from dataclasses import dataclass
import math

from ..models.geometry import Pose2D
from ..models.vehicle import VehicleParameters


def _finite_number(value, name: str) -> float:
    if type(value) not in (int, float):
        raise TypeError(f"{name} must be a built-in int or float")
    try:
        value = float(value)
    except OverflowError as exc:
        raise ValueError(f"{name} must be finite") from exc
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return value


@dataclass(frozen=True, slots=True)
class KinematicBicycle:
    """Exact constant-steering arc propagation for a fixed vehicle."""

    vehicle_params: VehicleParameters

    def __post_init__(self) -> None:
        if type(self.vehicle_params) is not VehicleParameters:
            raise TypeError("vehicle_params must be VehicleParameters")

    def _motion_inputs(
        self, pose: Pose2D, signed_distance_m: float, steering_angle_rad: float
    ) -> tuple[float, float]:
        if type(pose) is not Pose2D:
            raise TypeError("pose must be Pose2D")
        distance = _finite_number(signed_distance_m, "signed_distance_m")
        steering = _finite_number(steering_angle_rad, "steering_angle_rad")
        if abs(steering) > self.vehicle_params.max_steer_angle:
            raise ValueError("steering_angle_rad exceeds vehicle steering limit")
        curvature = math.tan(steering) / self.vehicle_params.wheel_base
        return distance, curvature

    @staticmethod
    def _at_distance(pose: Pose2D, distance: float, curvature: float) -> Pose2D:
        if distance == 0.0:
            return pose
        delta_yaw = distance * curvature
        if not math.isfinite(delta_yaw):
            raise ValueError("Motion heading increment is not finite")

        # Equivalent to the exact sin/cos-difference arc equations, but
        # avoids catastrophic cancellation for small nonzero steering.
        half = 0.5 * delta_yaw
        sinc = 1.0 if half == 0.0 else math.sin(half) / half
        chord = distance * sinc
        middle_heading = pose.yaw + half
        return Pose2D(
            x=pose.x + chord * math.cos(middle_heading),
            y=pose.y + chord * math.sin(middle_heading),
            yaw=pose.yaw + delta_yaw,
        )

    def propagate(
        self,
        pose: Pose2D,
        signed_distance_m: float,
        steering_angle_rad: float,
    ) -> Pose2D:
        """Return the terminal pose of one constant-steering arc."""
        distance, curvature = self._motion_inputs(
            pose, signed_distance_m, steering_angle_rad
        )
        return self._at_distance(pose, distance, curvature)

    def sample_motion(
        self,
        pose: Pose2D,
        signed_distance_m: float,
        steering_angle_rad: float,
        sampling_step_m: float,
    ) -> tuple[Pose2D, ...]:
        """Include start/end, with arc intervals no larger than the step.

        Samples are evaluated directly from the original pose, not by
        recursively integrating prior samples. The explicit interval limit
        is a resource guard for the tuple-returning PoC API.
        """
        distance, curvature = self._motion_inputs(
            pose, signed_distance_m, steering_angle_rad
        )
        step = _finite_number(sampling_step_m, "sampling_step_m")
        if step <= 0.0:
            raise ValueError("sampling_step_m must be positive")
        if distance == 0.0:
            return (pose,)
        ratio = abs(distance) / step
        if not math.isfinite(ratio) or ratio > 1_000_000:
            raise ValueError("Motion sampling exceeds 1000000 intervals")
        interval_count = max(1, math.ceil(ratio))
        # Exact original start and the same terminal calculation as propagate.
        samples = [pose]
        for index in range(1, interval_count):
            samples.append(self._at_distance(
                pose, distance * (index / interval_count), curvature
            ))
        samples.append(self._at_distance(pose, distance, curvature))
        return tuple(samples)
