"""Signed constant-steering primitives; geometry only, no search or ROS."""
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
        # Signed distance and movement direction must agree.
        if type(self.direction) is not MovementDirection:
            raise ValueError("Invalid primitive direction")

        if self.direction is MovementDirection.FORWARD:
            if self.signed_distance_m <= 0.0:
                raise ValueError(
                    "Forward primitive requires positive signed distance"
                )

        elif self.direction is MovementDirection.REVERSE:
            if self.signed_distance_m >= 0.0:
                raise ValueError(
                    "Reverse primitive requires negative signed distance"
                )

        else:
            raise ValueError(
                "Motion primitive cannot be stationary"
            )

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


@dataclass(frozen=True, slots=True)
class BidirectionalMotionPrimitiveGenerator:
    """Generate signed arcs according to the requested motion policy.

    Steering curvature is independent of travel direction.
    Primitive length is always positive.
    Signed distance is positive forward and negative reverse.

    Collision validation remains the caller's responsibility.
    """

    kinematics: KinematicBicycle
    config: HybridAStarConfig
    constraints: PlanningConstraints

    def __post_init__(self):
        if type(self.kinematics) is not KinematicBicycle:
            raise TypeError("kinematics must be KinematicBicycle")

        if (
            type(self.config) is not HybridAStarConfig
            or type(self.constraints) is not PlanningConstraints
        ):
            raise TypeError(
                "Expected validated configuration and constraints"
            )

        if self.constraints.motion_policy not in (
            MotionPolicy.FORWARD_ONLY,
            MotionPolicy.FORWARD_REVERSE,
            MotionPolicy.REVERSE_ONLY,
        ):
            raise ValueError("Unsupported motion policy")

    def steering_angles(self) -> tuple[float, ...]:
        """Preserve the existing forward steering sample order."""
        limit = self.kinematics.vehicle_params.max_steer_angle
        half = self.config.steering_samples // 2

        return tuple(
            limit * (i / half)
            for i in range(half, -half - 1, -1)
        )

    def movement_directions(self) -> tuple[MovementDirection, ...]:
        policy = self.constraints.motion_policy

        if policy is MotionPolicy.FORWARD_ONLY:
            return (MovementDirection.FORWARD,)

        if policy is MotionPolicy.REVERSE_ONLY:
            return (MovementDirection.REVERSE,)

        return (
            MovementDirection.FORWARD,
            MovementDirection.REVERSE,
        )

    def generate(
        self,
        start_pose: Pose2D,
        *,
        distance_m: float | None = None,
    ) -> tuple[MotionPrimitive, ...]:

        if type(start_pose) is not Pose2D:
            raise TypeError("start_pose must be Pose2D")

        distance = (
            self.config.primitive_length_m
            if distance_m is None
            else distance_m
        )

        if (
            type(distance) not in (int, float)
            or not math.isfinite(distance)
            or distance <= 0.0
        ):
            raise ValueError("Invalid primitive distance")

        wheel_base = self.kinematics.vehicle_params.wheel_base
        angles = self.steering_angles()

        primitives = []

        for direction in self.movement_directions():

            signed_distance = (
                distance
                if direction is MovementDirection.FORWARD
                else -distance
            )

            for angle in angles:

                primitives.append(
                    MotionPrimitive(
                        start_pose=start_pose,

                        end_pose=self.kinematics.propagate(
                            start_pose,
                            signed_distance,
                            angle,
                        ),

                        steering_angle_rad=angle,
                        signed_distance_m=signed_distance,

                        curvature=math.tan(angle) / wheel_base,

                        direction=direction,
                    )
                )

        return tuple(primitives)
