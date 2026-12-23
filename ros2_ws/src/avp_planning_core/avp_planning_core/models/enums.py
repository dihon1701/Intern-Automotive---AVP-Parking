"""Stable enumeration contracts for AVP planning."""

from enum import IntEnum, unique


@unique
class MovementDirection(IntEnum):
    """Direction of vehicle motion."""

    REVERSE = -1
    STATIONARY = 0
    FORWARD = 1


@unique
class ParkingMode(IntEnum):
    """Requested final parking orientation."""

    FORWARD = 1
    REVERSE = 2


@unique
class MotionPolicy(IntEnum):
    """Permitted movement directions during planning."""

    FORWARD_ONLY = 1
    FORWARD_REVERSE = 2
    REVERSE_ONLY = 3


@unique
class ObstacleType(IntEnum):
    """Supported static obstacle categories."""

    PARKED_VEHICLE = 1
    FIXED_OBSTACLE = 2


@unique
class ParkingOccupancy(IntEnum):
    """Occupancy state of a parking area."""

    UNKNOWN = 0
    FREE = 1
    OCCUPIED = 2


@unique
class MissionType(IntEnum):
    """Supported mission categories."""

    PARKING = 1
    UNPARKING = 2


@unique
class PlanningStatus(IntEnum):
    """Outcome of a planning operation."""

    SUCCESS = 1
    FAILURE = 2


@unique
class ValidationStatus(IntEnum):
    """Outcome of an individual validation check."""

    NOT_CHECKED = 0
    PASS = 1
    FAIL = 2
    NOT_APPLICABLE = 3


@unique
class PathSegmentType(IntEnum):
    """Semantic classification of a path segment."""

    ROAD = 1
    PARKING = 2


@unique
class MissionState(IntEnum):
    """Mission execution lifecycle states."""

    IDLE = 0
    VALIDATING = 1
    PLANNING = 2
    FINAL_VALIDATION = 3
    SUCCEEDED = 4
    FAILED = 5
    CANCELLED = 6
    TIMED_OUT = 7


@unique
class ResultValidity(IntEnum):
    """Current validity of a published planning result."""

    UNAVAILABLE = 0
    VALID = 1
    INVALIDATED = 2


@unique
class ModuleStatus(IntEnum):
    """Execution outcome of an individual planning module."""

    SUCCESS = 1
    FAILURE = 2
    CANCELLED = 3
    TIMED_OUT = 4
    SKIPPED = 5


@unique
class ErrorScope(IntEnum):
    """Scope of a structured planning error."""

    SEARCH_BRANCH = 1
    CANDIDATE = 2
    REQUEST = 3


@unique
class PlanningErrorCode(IntEnum):
    """Stable error codes shared by AVP planning modules."""

    NONE = 0

    # Input and configuration: 100-199.
    INVALID_REQUEST = 100
    INVALID_FRAME = 101
    INVALID_START_POSE = 102
    INVALID_START_SPEED = 103
    INVALID_GOAL_POSE = 104
    INVALID_CONFIGURATION = 105
    UNSUPPORTED_POLICY = 106
    DUPLICATE_REQUEST_ID = 107

    # Map, scenario and parking: 200-299.
    INVALID_MAP = 200
    INVALID_SCENARIO = 201
    PARKING_NOT_FOUND = 202
    PARKING_OCCUPIED = 203
    PARKING_OCCUPANCY_UNKNOWN = 204
    START_OUTSIDE_DRIVABLE = 205
    START_COLLISION = 206
    GOAL_OUTSIDE_PARKING = 207
    GOAL_COLLISION = 208
    GOAL_OUTSIDE_DRIVABLE = 209

    # Global planning: 300-399.
    START_LANELET_NOT_FOUND = 300
    GOAL_LANELET_NOT_FOUND = 301
    GLOBAL_ROUTE_NOT_FOUND = 302
    NO_TRANSITION_CANDIDATES = 303

    # Motion and parking planning: 400-499.
    ROAD_PATH_NOT_FOUND = 400
    PARKING_PATH_NOT_FOUND = 401
    NO_FEASIBLE_CANDIDATE = 402
    MOTION_PRIMITIVE_INVALID = 403
    ANALYTIC_CONNECTION_REJECTED = 404

    # Path integration and validation: 500-599.
    PATH_INTEGRATION_FAILED = 500
    PATH_DISCONTINUITY = 501
    PATH_KINEMATICS_INVALID = 502
    PATH_CURVATURE_EXCEEDED = 503
    PATH_MOTION_POLICY_VIOLATION = 504
    PATH_COLLISION = 505
    PATH_OUTSIDE_DRIVABLE = 506
    GOAL_TOLERANCE_EXCEEDED = 507
    PARKING_FOOTPRINT_INVALID = 508
    FINAL_VALIDATION_FAILED = 509
    PATH_ROUTE_VIOLATION = 510
    PATH_STRUCTURE_INVALID = 511
    PATH_START_MISMATCH = 512

    # Execution and lifecycle: 600-699.
    PLANNING_TIMEOUT = 600
    ITERATION_LIMIT_EXCEEDED = 601
    REQUEST_CANCELLED = 602
    REQUEST_SUPERSEDED = 603
    STALE_RESULT = 604
    SNAPSHOT_MISMATCH = 605
    VEHICLE_STATE_INVALIDATED = 606

    # Internal and contract errors: 900-999.
    INTERNAL_ERROR = 900
    MODULE_CONTRACT_VIOLATION = 901
    INVALID_STATE_TRANSITION = 902
