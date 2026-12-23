"""Collision checking interfaces and result contract."""

from dataclasses import dataclass
from typing import Protocol

from ..models.geometry import Pose2D
from ..models.path import PlanningPath


@dataclass(frozen=True, slots=True)
class CollisionResult:
    """Result of a collision and drivable-region check.

    An invalid result may indicate detected collision,
    a drivable-region violation or an uncertified motion.

    This model does not perform geometric collision checking.
    """

    is_valid: bool
    obstacle_ids: tuple[str, ...] = ()
    outside_drivable_region: bool = False
    first_invalid_pose: Pose2D | None = None

    def __post_init__(self) -> None:
        if type(self.is_valid) is not bool:
            raise TypeError("is_valid must be bool")

        if type(self.obstacle_ids) is not tuple:
            raise TypeError("obstacle_ids must be tuple")

        for obstacle_id in self.obstacle_ids:
            if type(obstacle_id) is not str:
                raise TypeError("obstacle_id must be str")

            if not obstacle_id.strip():
                raise ValueError("obstacle_id must not be blank")

        if len(set(self.obstacle_ids)) != len(self.obstacle_ids):
            raise ValueError("obstacle_ids must be unique")

        if type(self.outside_drivable_region) is not bool:
            raise TypeError("outside_drivable_region must be bool")

        if (
            self.first_invalid_pose is not None
            and type(self.first_invalid_pose) is not Pose2D
        ):
            raise TypeError(
                "first_invalid_pose must be Pose2D or None"
            )

        if self.is_valid:
            if self.obstacle_ids:
                raise ValueError(
                    "Valid result cannot contain collision obstacle IDs"
                )

            if self.outside_drivable_region:
                raise ValueError(
                    "Valid result cannot violate drivable region"
                )

            if self.first_invalid_pose is not None:
                raise ValueError(
                    "Valid result cannot contain an invalid pose"
                )


class CollisionChecker(Protocol):
    """Collision checking interface bound to a planning context.

    Implementations use vehicle collision geometry, static
    obstacles, the authorized drivable region and validation
    configuration associated with that context.

    Obstacle contact is invalid. The complete collision
    footprint must be covered by the drivable region.
    """

    def check_pose(
        self,
        pose: Pose2D,
    ) -> CollisionResult:
        """Check the complete collision footprint at one pose."""
        ...

    def check_motion(
        self,
        start_pose: Pose2D,
        signed_distance_m: float,
        steering_angle_rad: float,
    ) -> CollisionResult:
        """Check the complete constant-steering motion.

        Discrete collision-free samples alone are insufficient
        to certify continuous motion safety.
        """
        ...

    def check_path(
        self,
        path: PlanningPath,
    ) -> CollisionResult:
        """Check the complete path and its intervening motions."""
        ...
