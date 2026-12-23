"""Immutable path validation data models.

These models store validation outcomes.
They do not execute geometric, collision,
kinematic or route validation algorithms.
"""

from dataclasses import dataclass

from .enums import (
    MissionType,
    ValidationStatus,
)


MANDATORY_VALIDATION_CHECKS = (
    "STRUCTURE",
    "START_POSE",
    "CONTINUITY",
    "KINEMATICS",
    "CURVATURE",
    "MOTION_POLICY",
    "ROUTE_COMPLIANCE",
    "COLLISION",
    "DRIVABLE_REGION",
    "GOAL_ACCURACY",
    "PARKING_FOOTPRINT",
)


@dataclass(frozen=True, slots=True)
class ValidationCheck:
    """Outcome of an individual validation check.

    invalid_point_index is optional because
    not every failure can be attributed to
    a specific path point.
    """

    check_id: str
    status: ValidationStatus
    reason: str = ""
    invalid_point_index: int | None = None

    def __post_init__(self) -> None:

        if type(self.check_id) is not str:
            raise TypeError(
                "check_id must be a string"
            )

        if self.check_id not in MANDATORY_VALIDATION_CHECKS:
            raise ValueError(
                f"Unknown validation check: {self.check_id}"
            )

        if type(self.status) is not ValidationStatus:
            raise TypeError(
                "status must be a ValidationStatus"
            )

        if type(self.reason) is not str:
            raise TypeError(
                "reason must be a string"
            )

        if (
            self.status is ValidationStatus.FAIL
            and not self.reason.strip()
        ):
            raise ValueError(
                "Failed validation requires a reason"
            )

        if self.invalid_point_index is not None:

            if type(self.invalid_point_index) is not int:
                raise TypeError(
                    "invalid_point_index must be an integer"
                )

            if self.invalid_point_index < 0:
                raise ValueError(
                    "invalid_point_index must be non-negative"
                )

            if self.status is not ValidationStatus.FAIL:
                raise ValueError(
                    "invalid_point_index requires FAIL status"
                )


@dataclass(frozen=True, slots=True)
class PathValidationResult:
    """Collection of path validation outcomes.

    Partial results are permitted for diagnostics,
    but cannot satisfy final mission acceptance.

    This model does not certify that the checks
    were actually executed on a particular path.
    """

    checks: tuple[ValidationCheck, ...]

    def __post_init__(self) -> None:

        if type(self.checks) is not tuple:
            raise TypeError(
                "checks must be a tuple"
            )

        check_ids = set()

        for check in self.checks:

            if type(check) is not ValidationCheck:
                raise TypeError(
                    "checks must contain ValidationCheck objects"
                )

            if check.check_id in check_ids:
                raise ValueError(
                    f"Duplicate validation check: {check.check_id}"
                )

            check_ids.add(check.check_id)

    @property
    def is_complete(self) -> bool:
        """Whether every mandatory check is represented."""

        return (
            len(self.checks)
            == len(MANDATORY_VALIDATION_CHECKS)
        )

    @property
    def failed_checks(self) -> tuple[ValidationCheck, ...]:

        return tuple(
            check
            for check in self.checks
            if check.status is ValidationStatus.FAIL
        )

    @property
    def missing_check_ids(self) -> tuple[str, ...]:

        available = {
            check.check_id
            for check in self.checks
        }

        return tuple(
            check_id
            for check_id in MANDATORY_VALIDATION_CHECKS
            if check_id not in available
        )

    def is_valid_for(
        self,
        mission_type: MissionType,
    ) -> bool:
        """Evaluate mission-specific status acceptance.

        This evaluates recorded statuses only.
        It is not a substitute for PathValidator.
        """

        if type(mission_type) is not MissionType:
            raise TypeError(
                "mission_type must be a MissionType"
            )

        if not self.is_complete:
            return False

        for check in self.checks:

            expected = ValidationStatus.PASS

            if (
                mission_type is MissionType.UNPARKING
                and check.check_id == "PARKING_FOOTPRINT"
            ):
                expected = ValidationStatus.NOT_APPLICABLE

            if check.status is not expected:
                return False

        return True
