"""Mission data models for AVP planning."""

from dataclasses import dataclass

from .enums import (
    MissionType,
    ParkingMode,
)

from .geometry import Pose2D


def _validate_identifier(value, name: str) -> None:

    if type(value) is not str:
        raise TypeError(
            f"{name} must be a string"
        )

    if not value.strip():
        raise ValueError(
            f"{name} must not be empty"
        )


def _validate_optional_identifier(
    value, name: str
) -> None:

    if value is not None:
        _validate_identifier(value, name)




def _validate_lanelet_ids(values) -> None:

    if type(values) is not tuple:
        raise TypeError(
            "approach_lanelet_ids must be a tuple"
        )

    for value in values:

        if type(value) is not int:
            raise TypeError(
                "Lanelet IDs must be built-in integers"
            )

        if value == 0:
            raise ValueError(
                "Lanelet ID must not be zero"
            )

    if len(set(values)) != len(values):
        raise ValueError(
            "Approach lanelet IDs must be unique"
        )


def _validate_parking_ids(values) -> None:

    if type(values) is not tuple:
        raise TypeError(
            "allowed_parking_ids must be a tuple"
        )

    for value in values:

        _validate_identifier(
            value,
            "parking_id",
        )

    if len(set(values)) != len(values):
        raise ValueError(
            "Allowed parking IDs must be unique"
        )




@dataclass(frozen=True, slots=True)
class MissionRequest:
    """User request for parking or unparking.

    Parking:
        target_parking_id and parking_mode required.

    Unparking:
        source_parking_id and target_pose required.

    Mission-specific runtime support is determined
    by the planning pipeline, not by this model.
    """

    request_id: str
    mission_type: MissionType

    target_parking_id: str | None = None
    source_parking_id: str | None = None
    parking_mode: ParkingMode | None = None
    target_pose: Pose2D | None = None

    def __post_init__(self) -> None:

        _validate_identifier(
            self.request_id,
            "request_id",
        )

        if type(self.mission_type) is not MissionType:
            raise TypeError(
                "mission_type must be a MissionType"
            )

        _validate_optional_identifier(
            self.target_parking_id,
            "target_parking_id",
        )

        _validate_optional_identifier(
            self.source_parking_id,
            "source_parking_id",
        )

        if (
            self.parking_mode is not None
            and type(self.parking_mode) is not ParkingMode
        ):
            raise TypeError(
                "parking_mode must be a ParkingMode or None"
            )

        if (
            self.target_pose is not None
            and type(self.target_pose) is not Pose2D
        ):
            raise TypeError(
                "target_pose must be a Pose2D or None"
            )

        if self.mission_type is MissionType.PARKING:

            if self.target_parking_id is None:
                raise ValueError(
                    "Parking requires target_parking_id"
                )

            if self.parking_mode is None:
                raise ValueError(
                    "Parking requires parking_mode"
                )

            if self.source_parking_id is not None:
                raise ValueError(
                    "Parking must not specify source_parking_id"
                )

            if self.target_pose is not None:
                raise ValueError(
                    "Parking goal pose must be resolved "
                    "from the target parking area"
                )

        elif self.mission_type is MissionType.UNPARKING:

            if self.source_parking_id is None:
                raise ValueError(
                    "Unparking requires source_parking_id"
                )

            if self.target_pose is None:
                raise ValueError(
                    "Unparking requires target_pose"
                )

            if self.target_parking_id is not None:
                raise ValueError(
                    "Unparking must not specify target_parking_id"
                )

            if self.parking_mode is not None:
                raise ValueError(
                    "Unparking must not specify parking_mode"
                )


@dataclass(frozen=True, slots=True)
class ResolvedMission:
    """Mission with an explicitly resolved goal pose.

    Goal pose uses the rear axle center reference.

    Allowed parking IDs define mission-specific
    authorization, not geometric occupancy.

    Goal computation and map validation are
    performed by the mission resolution module.
    """

    mission: MissionRequest
    goal_pose: Pose2D
    approach_lanelet_ids: tuple[int, ...]
    allowed_parking_ids: tuple[str, ...]

    def __post_init__(self) -> None:

        if type(self.mission) is not MissionRequest:
            raise TypeError(
                "mission must be a MissionRequest"
            )

        if type(self.goal_pose) is not Pose2D:
            raise TypeError(
                "goal_pose must be a Pose2D"
            )

        _validate_lanelet_ids(
            self.approach_lanelet_ids,
        )

        _validate_parking_ids(
            self.allowed_parking_ids,
        )

        if self.mission.mission_type is MissionType.PARKING:

            if (
                self.mission.target_parking_id
                not in self.allowed_parking_ids
            ):
                raise ValueError(
                    "Target parking area must be authorized"
                )

        elif self.mission.mission_type is MissionType.UNPARKING:

            if (
                self.mission.source_parking_id
                not in self.allowed_parking_ids
            ):
                raise ValueError(
                    "Source parking area must be authorized"
                )

            if self.goal_pose != self.mission.target_pose:
                raise ValueError(
                    "Unparking goal must match target_pose"
                )
