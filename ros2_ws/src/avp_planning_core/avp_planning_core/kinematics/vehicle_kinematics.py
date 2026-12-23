"""Vehicle motion propagation interface."""

from typing import Protocol

from ..models.geometry import Pose2D


class VehicleKinematics(Protocol):
    """Rear-axle-centered kinematic bicycle interface.

    Implementations use validated VehicleParameters.

    Positive signed distance represents forward motion.
    Negative signed distance represents reverse motion.
    Positive steering represents left steering.

    Vehicle yaw always represents the vehicle heading.
    """

    def propagate(
        self,
        pose: Pose2D,
        signed_distance_m: float,
        steering_angle_rad: float,
    ) -> Pose2D:
        """Return the terminal pose of a constant-steering motion."""
        ...

    def sample_motion(
        self,
        pose: Pose2D,
        signed_distance_m: float,
        steering_angle_rad: float,
        sampling_step_m: float,
    ) -> tuple[Pose2D, ...]:
        """Sample a constant-steering motion.

        Include the initial and terminal poses.
        Arc-distance intervals must not exceed sampling_step_m.
        Zero-distance motion returns only the initial pose.
        """
        ...
