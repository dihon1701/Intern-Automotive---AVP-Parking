"""Vehicle data models for AVP planning."""

import math

from dataclasses import dataclass

from .enums import MovementDirection
from .geometry import Pose2D


def _finite_float(value, name: str) -> float:
    """Validate and normalize a built-in numeric value."""

    if type(value) not in (int, float):
        raise TypeError(
            f"{name} must be a built-in int or float"
        )

    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError(
            f"{name} must be finite"
        ) from exc

    if not math.isfinite(result):
        raise ValueError(
            f"{name} must be finite"
        )

    return result


@dataclass(frozen=True, slots=True)
class VehicleParameters:
    """Physical vehicle parameters in SI units.

    Reference point:
        Rear axle center.

    Coordinate convention:
        x: forward
        y: left

    Steering angle:
        Radians, positive toward the left.
    """

    wheel_radius: float
    wheel_width: float
    wheel_base: float
    wheel_tread: float

    front_overhang: float
    rear_overhang: float
    left_overhang: float
    right_overhang: float

    vehicle_height: float
    max_steer_angle: float
    safety_margin: float

    def __post_init__(self) -> None:

        positive_fields = (
            "wheel_radius",
            "wheel_width",
            "wheel_base",
            "wheel_tread",
            "vehicle_height",
        )

        nonnegative_fields = (
            "front_overhang",
            "rear_overhang",
            "left_overhang",
            "right_overhang",
            "safety_margin",
        )

        for name in positive_fields:
            value = _finite_float(
                getattr(self, name), name
            )

            if value <= 0.0:
                raise ValueError(
                    f"{name} must be positive"
                )

            object.__setattr__(self, name, value)

        for name in nonnegative_fields:
            value = _finite_float(
                getattr(self, name), name
            )

            if value < 0.0:
                raise ValueError(
                    f"{name} must be non-negative"
                )

            object.__setattr__(self, name, value)

        angle = _finite_float(
            self.max_steer_angle,
            "max_steer_angle",
        )

        if not 0.0 < angle < math.pi / 2.0:
            raise ValueError(
                "max_steer_angle must be "
                "between 0 and pi/2 radians"
            )

        object.__setattr__(
            self, "max_steer_angle", angle
        )

        # Prevent invalid derived parameters from
        # entering the planning algorithms.

        try:
            derived_values = (
                self.length,
                self.width,
                self.min_turning_radius,
                self.max_curvature,
                self.body_center_offset_x,
                self.body_center_offset_y,
                self.collision_length,
                self.collision_width,
            )
        except (OverflowError, ZeroDivisionError) as exc:
            raise ValueError(
                "Invalid derived vehicle parameters"
            ) from exc

        if not all(
            math.isfinite(value)
            for value in derived_values
        ):
            raise ValueError(
                "Derived vehicle parameters "
                "must be finite"
            )

        if (
            self.min_turning_radius <= 0.0
            or self.max_curvature <= 0.0
        ):
            raise ValueError(
                "Turning radius and curvature "
                "must be positive"
            )

    @property
    def length(self) -> float:
        """Physical vehicle length in meters."""

        return (
            self.wheel_base
            + self.front_overhang
            + self.rear_overhang
        )

    @property
    def width(self) -> float:
        """Physical vehicle width in meters."""

        return (
            self.wheel_tread
            + self.left_overhang
            + self.right_overhang
        )

    @property
    def min_turning_radius(self) -> float:
        """Minimum rear-axle turning radius."""

        return (
            self.wheel_base
            / math.tan(self.max_steer_angle)
        )

    @property
    def max_curvature(self) -> float:
        """Maximum absolute steering curvature."""

        return (
            math.tan(self.max_steer_angle)
            / self.wheel_base
        )

    @property
    def body_center_offset_x(self) -> float:
        """Longitudinal body-center offset."""

        return (
            self.wheel_base
            + self.front_overhang
            - self.rear_overhang
        ) / 2.0

    @property
    def body_center_offset_y(self) -> float:
        """Lateral body-center offset."""

        return (
            self.left_overhang
            - self.right_overhang
        ) / 2.0

    @property
    def collision_length(self) -> float:
        """Vehicle length including safety margin."""

        return self.length + 2.0 * self.safety_margin

    @property
    def collision_width(self) -> float:
        """Vehicle width including safety margin."""

        return self.width + 2.0 * self.safety_margin


@dataclass(frozen=True, slots=True)
class VehicleState:
    """Vehicle state at the rear axle center.

    speed_mps is signed longitudinal speed.
    direction describes actual motion, not gear.
    """

    pose: Pose2D
    speed_mps: float
    direction: MovementDirection

    def __post_init__(self) -> None:

        if type(self.pose) is not Pose2D:
            raise TypeError(
                "pose must be a Pose2D"
            )

        speed = _finite_float(
            self.speed_mps,
            "speed_mps",
        )

        if type(self.direction) is not MovementDirection:
            raise TypeError(
                "direction must be a MovementDirection"
            )

        if speed > 0.0:
            expected_direction = (
                MovementDirection.FORWARD
            )

        elif speed < 0.0:
            expected_direction = (
                MovementDirection.REVERSE
            )

        else:
            expected_direction = (
                MovementDirection.STATIONARY
            )

            speed = 0.0

        if self.direction is not expected_direction:
            raise ValueError(
                "speed_mps and direction "
                "are inconsistent"
            )

        object.__setattr__(
            self, "speed_mps", speed
        )
