"""Forward constant-steering primitives; geometry only, no search or ROS."""
from dataclasses import dataclass
import math

from ..config.configuration import HybridAStarConfig, PlanningConstraints
from ..kinematics.kinematic_bicycle import KinematicBicycle
from ..models.enums import MotionPolicy, MovementDirection
from ..models.geometry import Pose2D


@dataclass(frozen=True, slots=True)
class MotionPrimitive:
    start_pose: Pose2D
    end_pose: Pose2D
    steering_angle_rad: float
    signed_distance_m: float
    curvature: float
    direction: MovementDirection

    def __post_init__(self):
        if type(self.start_pose) is not Pose2D or type(self.end_pose) is not Pose2D:
            raise TypeError("Primitive poses must be Pose2D")
        for name in ("steering_angle_rad", "signed_distance_m", "curvature"):
            value = getattr(self, name)
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f"Invalid {name}")
        if self.direction is not MovementDirection.FORWARD or self.signed_distance_m <= 0:
            raise ValueError("PP06 primitives are forward only")

    @property
    def length_m(self):
        return abs(self.signed_distance_m)


@dataclass(frozen=True, slots=True)
class ForwardMotionPrimitiveGenerator:
    kinematics: KinematicBicycle
    config: HybridAStarConfig
    constraints: PlanningConstraints

    def __post_init__(self):
        if type(self.kinematics) is not KinematicBicycle:
            raise TypeError("kinematics must be KinematicBicycle")
        if type(self.config) is not HybridAStarConfig or type(self.constraints) is not PlanningConstraints:
            raise TypeError("Expected validated configuration and constraints")
        if self.constraints.motion_policy is not MotionPolicy.FORWARD_ONLY:
            raise ValueError("PP06 supports FORWARD_ONLY")

    def steering_angles(self) -> tuple[float, ...]:
        """Deterministic order, from maximum left to maximum right."""
        limit = self.kinematics.vehicle_params.max_steer_angle
        half = self.config.steering_samples // 2
        return tuple(limit * (i / half) for i in range(half, -half-1, -1))

    def generate(
        self,
        start_pose: Pose2D,
        *,
        distance_m: float | None = None,
    ) -> tuple[MotionPrimitive, ...]:
        """Produce exact arcs. Caller must continuously check each before admission."""
        if type(start_pose) is not Pose2D:
            raise TypeError("start_pose must be Pose2D")
        ds = (
            self.config.primitive_length_m
            if distance_m is None
            else distance_m
        )

        if (
            type(ds) not in (int, float)
            or not math.isfinite(ds)
            or ds <= 0.0
        ):
            raise ValueError("Invalid primitive distance")
        wheel_base = self.kinematics.vehicle_params.wheel_base
        return tuple(
            MotionPrimitive(
                start_pose=start_pose,
                end_pose=self.kinematics.propagate(start_pose, ds, angle),
                steering_angle_rad=angle,
                signed_distance_m=ds,
                curvature=math.tan(angle)/wheel_base,
                direction=MovementDirection.FORWARD,
            )
            for angle in self.steering_angles()
        )
