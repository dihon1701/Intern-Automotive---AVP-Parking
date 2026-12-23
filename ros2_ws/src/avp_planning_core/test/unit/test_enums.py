"""Persistent regression tests for enumeration contracts."""

from enum import IntEnum

import pytest

from avp_planning_core.models import enums
from avp_planning_core.models.enums import (
    ErrorScope,
    MissionState,
    MissionType,
    ModuleStatus,
    MotionPolicy,
    MovementDirection,
    ObstacleType,
    ParkingMode,
    ParkingOccupancy,
    PathSegmentType,
    PlanningErrorCode,
    PlanningStatus,
    ResultValidity,
    ValidationStatus,
)


EXPECTED_ERROR_CODES = {
    "NONE": 0,

    "INVALID_REQUEST": 100,
    "INVALID_FRAME": 101,
    "INVALID_START_POSE": 102,
    "INVALID_START_SPEED": 103,
    "INVALID_GOAL_POSE": 104,
    "INVALID_CONFIGURATION": 105,
    "UNSUPPORTED_POLICY": 106,
    "DUPLICATE_REQUEST_ID": 107,

    "INVALID_MAP": 200,
    "INVALID_SCENARIO": 201,
    "PARKING_NOT_FOUND": 202,
    "PARKING_OCCUPIED": 203,
    "PARKING_OCCUPANCY_UNKNOWN": 204,
    "START_OUTSIDE_DRIVABLE": 205,
    "START_COLLISION": 206,
    "GOAL_OUTSIDE_PARKING": 207,
    "GOAL_COLLISION": 208,
    "GOAL_OUTSIDE_DRIVABLE": 209,

    "START_LANELET_NOT_FOUND": 300,
    "GOAL_LANELET_NOT_FOUND": 301,
    "GLOBAL_ROUTE_NOT_FOUND": 302,
    "NO_TRANSITION_CANDIDATES": 303,

    "ROAD_PATH_NOT_FOUND": 400,
    "PARKING_PATH_NOT_FOUND": 401,
    "NO_FEASIBLE_CANDIDATE": 402,
    "MOTION_PRIMITIVE_INVALID": 403,
    "ANALYTIC_CONNECTION_REJECTED": 404,

    "PATH_INTEGRATION_FAILED": 500,
    "PATH_DISCONTINUITY": 501,
    "PATH_KINEMATICS_INVALID": 502,
    "PATH_CURVATURE_EXCEEDED": 503,
    "PATH_MOTION_POLICY_VIOLATION": 504,
    "PATH_COLLISION": 505,
    "PATH_OUTSIDE_DRIVABLE": 506,
    "GOAL_TOLERANCE_EXCEEDED": 507,
    "PARKING_FOOTPRINT_INVALID": 508,
    "FINAL_VALIDATION_FAILED": 509,
    "PATH_ROUTE_VIOLATION": 510,
    "PATH_STRUCTURE_INVALID": 511,
    "PATH_START_MISMATCH": 512,

    "PLANNING_TIMEOUT": 600,
    "ITERATION_LIMIT_EXCEEDED": 601,
    "REQUEST_CANCELLED": 602,
    "REQUEST_SUPERSEDED": 603,
    "STALE_RESULT": 604,
    "SNAPSHOT_MISMATCH": 605,
    "VEHICLE_STATE_INVALIDATED": 606,

    "INTERNAL_ERROR": 900,
    "MODULE_CONTRACT_VIOLATION": 901,
    "INVALID_STATE_TRANSITION": 902,
}


ENUM_CONTRACTS = (
    (
        MovementDirection,
        {"REVERSE": -1, "STATIONARY": 0, "FORWARD": 1},
    ),
    (
        ParkingMode,
        {"FORWARD": 1, "REVERSE": 2},
    ),
    (
        MotionPolicy,
        {
            "FORWARD_ONLY": 1,
            "FORWARD_REVERSE": 2,
            "REVERSE_ONLY": 3,
        },
    ),
    (
        ObstacleType,
        {"PARKED_VEHICLE": 1, "FIXED_OBSTACLE": 2},
    ),
    (
        ParkingOccupancy,
        {"UNKNOWN": 0, "FREE": 1, "OCCUPIED": 2},
    ),
    (
        MissionType,
        {"PARKING": 1, "UNPARKING": 2},
    ),
    (
        PlanningStatus,
        {"SUCCESS": 1, "FAILURE": 2},
    ),
    (
        ValidationStatus,
        {
            "NOT_CHECKED": 0,
            "PASS": 1,
            "FAIL": 2,
            "NOT_APPLICABLE": 3,
        },
    ),
    (
        PathSegmentType,
        {"ROAD": 1, "PARKING": 2},
    ),
    (
        MissionState,
        {
            "IDLE": 0,
            "VALIDATING": 1,
            "PLANNING": 2,
            "FINAL_VALIDATION": 3,
            "SUCCEEDED": 4,
            "FAILED": 5,
            "CANCELLED": 6,
            "TIMED_OUT": 7,
        },
    ),
    (
        ResultValidity,
        {"UNAVAILABLE": 0, "VALID": 1, "INVALIDATED": 2},
    ),
    (
        ModuleStatus,
        {
            "SUCCESS": 1,
            "FAILURE": 2,
            "CANCELLED": 3,
            "TIMED_OUT": 4,
            "SKIPPED": 5,
        },
    ),
    (
        ErrorScope,
        {"SEARCH_BRANCH": 1, "CANDIDATE": 2, "REQUEST": 3},
    ),
    (
        PlanningErrorCode,
        EXPECTED_ERROR_CODES,
    ),
)


ENUM_TYPES = tuple(
    enum_type for enum_type, _ in ENUM_CONTRACTS
)


@pytest.mark.parametrize(
    "enum_type",
    ENUM_TYPES,
    ids=lambda enum_type: enum_type.__name__,
)
def test_enum_inherits_int_enum(enum_type):
    assert issubclass(enum_type, IntEnum)


@pytest.mark.parametrize(
    "enum_type,expected",
    ENUM_CONTRACTS,
    ids=[item[0].__name__ for item in ENUM_CONTRACTS],
)
def test_exact_enum_contract(enum_type, expected):
    actual = {
        name: member.value
        for name, member in enum_type.__members__.items()
    }

    assert actual == expected


@pytest.mark.parametrize(
    "enum_type",
    ENUM_TYPES,
    ids=lambda enum_type: enum_type.__name__,
)
def test_enum_has_no_aliases(enum_type):
    assert len(enum_type.__members__) == len(enum_type)


@pytest.mark.parametrize(
    "enum_type",
    ENUM_TYPES,
    ids=lambda enum_type: enum_type.__name__,
)
def test_enum_rejects_undefined_value(enum_type):
    with pytest.raises(ValueError):
        enum_type(999999)


@pytest.mark.parametrize(
    "name,value",
    tuple(EXPECTED_ERROR_CODES.items()),
    ids=tuple(EXPECTED_ERROR_CODES),
)
def test_individual_error_code_stability(name, value):
    member = PlanningErrorCode[name]

    assert member.value == value
    assert PlanningErrorCode(value) is member


def test_exact_enum_class_inventory():
    actual = {
        name
        for name, value in vars(enums).items()
        if isinstance(value, type)
        and issubclass(value, IntEnum)
        and value.__module__ == enums.__name__
    }

    expected = {
        enum_type.__name__
        for enum_type in ENUM_TYPES
    }

    assert actual == expected
    assert len(actual) == 14


def test_total_enum_member_count():
    assert sum(
        len(enum_type.__members__)
        for enum_type in ENUM_TYPES
    ) == 93


def test_error_code_count():
    assert len(PlanningErrorCode) == 51


def test_enum_types_are_distinct():
    assert len(set(ENUM_TYPES)) == 14

    assert type(MovementDirection.FORWARD) is MovementDirection
    assert type(ParkingMode.FORWARD) is ParkingMode

    assert not isinstance(
        MovementDirection.FORWARD,
        ParkingMode,
    )


def test_motion_policy_is_independent_of_parking_mode():
    assert MotionPolicy is not ParkingMode

    assert MotionPolicy.FORWARD_REVERSE.value == 2
    assert ParkingMode.REVERSE.value == 2

    assert not isinstance(
        MotionPolicy.FORWARD_REVERSE,
        ParkingMode,
    )


def test_deferred_vehicle_gear_is_not_implemented():
    assert not hasattr(enums, "VehicleGear")
