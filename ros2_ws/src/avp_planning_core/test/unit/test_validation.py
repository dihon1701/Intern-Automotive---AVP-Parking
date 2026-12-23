"""Focused tests for path validation data models."""

from dataclasses import FrozenInstanceError, replace

import pytest

from avp_planning_core.models.enums import (
    MissionType,
    ValidationStatus,
)

from avp_planning_core.models.validation import (
    MANDATORY_VALIDATION_CHECKS,
    ValidationCheck,
    PathValidationResult,
)


@pytest.fixture
def passing_check():

    return ValidationCheck(
        check_id="COLLISION",
        status=ValidationStatus.PASS,
    )


@pytest.fixture
def parking_validation():

    return PathValidationResult(
        checks=tuple(
            ValidationCheck(
                check_id=check_id,
                status=ValidationStatus.PASS,
            )
            for check_id in MANDATORY_VALIDATION_CHECKS
        )
    )


def change_check(
    result,
    check_id,
    status,
):

    return PathValidationResult(
        checks=tuple(
            replace(
                check,
                status=status,
                reason=(
                    "Synthetic validation failure"
                    if status is ValidationStatus.FAIL
                    else ""
                ),
            )
            if check.check_id == check_id
            else check
            for check in result.checks
        )
    )


def test_mandatory_check_inventory():

    assert MANDATORY_VALIDATION_CHECKS == (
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


def test_passing_check(passing_check):

    assert passing_check.check_id == "COLLISION"
    assert passing_check.status is ValidationStatus.PASS
    assert passing_check.reason == ""
    assert passing_check.invalid_point_index is None


def test_failed_check_with_index():

    check = ValidationCheck(
        check_id="COLLISION",
        status=ValidationStatus.FAIL,
        reason="Collision with vehicle_01",
        invalid_point_index=15,
    )

    assert check.invalid_point_index == 15
    assert check.status is ValidationStatus.FAIL


def test_failed_check_without_index():

    check = ValidationCheck(
        check_id="STRUCTURE",
        status=ValidationStatus.FAIL,
        reason="Empty path",
    )

    assert check.invalid_point_index is None


def test_failed_check_at_first_point():

    check = ValidationCheck(
        check_id="START_POSE",
        status=ValidationStatus.FAIL,
        reason="Start pose mismatch",
        invalid_point_index=0,
    )

    assert check.invalid_point_index == 0


@pytest.mark.parametrize(
    "field,value",
    [
        ("check_id", ""),
        ("check_id", "UNKNOWN_CHECK"),
        ("invalid_point_index", -1),
        ("invalid_point_index", 0),
    ],
)
def test_invalid_check_values(
    passing_check, field, value
):

    with pytest.raises(ValueError):
        replace(
            passing_check,
            **{field: value},
        )


@pytest.mark.parametrize(
    "field,value",
    [
        ("check_id", 1),
        ("status", 1),
        ("reason", None),
        ("invalid_point_index", True),
        ("invalid_point_index", 1.5),
    ],
)
def test_invalid_check_types(
    passing_check, field, value
):

    with pytest.raises(TypeError):
        replace(
            passing_check,
            **{field: value},
        )


@pytest.mark.parametrize(
    "reason",
    ["", "   "],
)
def test_failed_check_requires_reason(reason):

    with pytest.raises(ValueError):

        ValidationCheck(
            check_id="COLLISION",
            status=ValidationStatus.FAIL,
            reason=reason,
        )


def test_complete_parking_validation(
    parking_validation,
):

    assert parking_validation.is_complete
    assert parking_validation.missing_check_ids == ()
    assert parking_validation.failed_checks == ()

    assert parking_validation.is_valid_for(
        MissionType.PARKING
    )


def test_complete_unparking_validation(
    parking_validation,
):

    result = change_check(
        parking_validation,
        "PARKING_FOOTPRINT",
        ValidationStatus.NOT_APPLICABLE,
    )

    assert result.is_complete

    assert result.is_valid_for(
        MissionType.UNPARKING
    )

    assert not result.is_valid_for(
        MissionType.PARKING
    )


def test_unparking_requires_footprint_na(
    parking_validation,
):

    assert not parking_validation.is_valid_for(
        MissionType.UNPARKING
    )


@pytest.mark.parametrize(
    "check_id",
    MANDATORY_VALIDATION_CHECKS,
)
def test_any_failed_parking_check_rejects_path(
    parking_validation,
    check_id,
):

    result = change_check(
        parking_validation,
        check_id,
        ValidationStatus.FAIL,
    )

    assert result.is_complete
    assert len(result.failed_checks) == 1
    assert result.failed_checks[0].check_id == check_id

    assert not result.is_valid_for(
        MissionType.PARKING
    )


@pytest.mark.parametrize(
    "status",
    [
        ValidationStatus.NOT_CHECKED,
        ValidationStatus.NOT_APPLICABLE,
    ],
)
def test_unfinished_collision_check_rejects_path(
    parking_validation,
    status,
):

    result = change_check(
        parking_validation,
        "COLLISION",
        status,
    )

    assert not result.is_valid_for(
        MissionType.PARKING
    )


def test_unparking_collision_failure(
    parking_validation,
):

    result = change_check(
        parking_validation,
        "PARKING_FOOTPRINT",
        ValidationStatus.NOT_APPLICABLE,
    )

    result = change_check(
        result,
        "COLLISION",
        ValidationStatus.FAIL,
    )

    assert not result.is_valid_for(
        MissionType.UNPARKING
    )


def test_partial_validation(
    parking_validation,
):

    result = PathValidationResult(
        checks=parking_validation.checks[:-1],
    )

    assert not result.is_complete

    assert result.missing_check_ids == (
        "PARKING_FOOTPRINT",
    )

    assert not result.is_valid_for(
        MissionType.PARKING
    )

    assert not result.is_valid_for(
        MissionType.UNPARKING
    )


def test_empty_validation():

    result = PathValidationResult(checks=())

    assert not result.is_complete
    assert result.failed_checks == ()

    assert (
        result.missing_check_ids
        == MANDATORY_VALIDATION_CHECKS
    )

    assert not result.is_valid_for(
        MissionType.PARKING
    )


def test_duplicate_check_rejected(passing_check):

    with pytest.raises(ValueError):

        PathValidationResult(
            checks=(
                passing_check,
                passing_check,
            ),
        )


def test_validation_requires_tuple(passing_check):

    with pytest.raises(TypeError):

        PathValidationResult(
            checks=[passing_check],
        )


def test_invalid_validation_item():

    with pytest.raises(TypeError):

        PathValidationResult(
            checks=("COLLISION",),
        )


def test_invalid_mission_type(parking_validation):

    with pytest.raises(TypeError):

        parking_validation.is_valid_for(1)


def test_validation_order_independent(
    parking_validation,
):

    result = PathValidationResult(
        checks=tuple(
            reversed(parking_validation.checks)
        ),
    )

    assert result.is_valid_for(
        MissionType.PARKING
    )


def test_check_immutable(passing_check):

    with pytest.raises(FrozenInstanceError):

        passing_check.status = ValidationStatus.FAIL


def test_validation_immutable(parking_validation):

    with pytest.raises(FrozenInstanceError):

        parking_validation.checks = ()
