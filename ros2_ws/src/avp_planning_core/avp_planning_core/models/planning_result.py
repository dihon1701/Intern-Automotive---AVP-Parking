"""Planning result context and segment metadata.

PlanningResult will be implemented after the
diagnostics and metrics models.
"""

import re

from dataclasses import dataclass

from .enums import PathSegmentType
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


def _validate_sha256(value, name: str) -> None:

    if type(value) is not str:
        raise TypeError(
            f"{name} must be a string"
        )

    if re.fullmatch(r"[0-9a-f]{64}", value) is None:
        raise ValueError(
            f"{name} must be a lowercase SHA256 digest"
        )


def _validate_point_index(value, name: str) -> None:

    if type(value) is not int:
        raise TypeError(
            f"{name} must be an integer"
        )

    if value < 0:
        raise ValueError(
            f"{name} must be non-negative"
        )


@dataclass(frozen=True, slots=True)
class PlanningResultContext:
    """Identity of the inputs used to produce a result.

    Start and goal poses use the rear axle center.

    Cross-model consistency and publication
    eligibility are checked outside this model.
    """

    request_id: str

    map_sha256: str
    scenario_sha256: str
    config_sha256: str

    frame_id: str

    start_pose: Pose2D
    goal_pose: Pose2D

    def __post_init__(self) -> None:

        _validate_identifier(
            self.request_id,
            "request_id",
        )

        _validate_identifier(
            self.frame_id,
            "frame_id",
        )

        for name in (
            "map_sha256",
            "scenario_sha256",
            "config_sha256",
        ):
            _validate_sha256(
                getattr(self, name),
                name,
            )

        if type(self.start_pose) is not Pose2D:
            raise TypeError(
                "start_pose must be a Pose2D"
            )

        if type(self.goal_pose) is not Pose2D:
            raise TypeError(
                "goal_pose must be a Pose2D"
            )


@dataclass(frozen=True, slots=True)
class PathSegmentInfo:
    """Index range describing a segment of a final path.

    Both boundary points belong to the segment.

    Motion intervals use half-open indexing:
        [start_point_index, end_point_index)

    Adjacent segments may share a boundary point.

    A zero-motion segment may have equal indices.
    Path bounds and segment coverage are validated
    when integrating with the actual PlanningPath.
    """

    segment_type: PathSegmentType

    start_point_index: int
    end_point_index: int

    def __post_init__(self) -> None:

        if type(self.segment_type) is not PathSegmentType:
            raise TypeError(
                "segment_type must be a PathSegmentType"
            )

        _validate_point_index(
            self.start_point_index,
            "start_point_index",
        )

        _validate_point_index(
            self.end_point_index,
            "end_point_index",
        )

        if self.end_point_index < self.start_point_index:
            raise ValueError(
                "end_point_index must be >= start_point_index"
            )



# PlanningResult integration added in PP01.09.04.09.
# Previously approved definitions above are preserved.

from .enums import MissionType, PlanningStatus, ErrorScope
from .path import PlanningPath
from .route import GlobalRoute, ReferencePath
from .transition import TransitionCandidate
from .validation import PathValidationResult
from .diagnostics import PlanningDiagnostics
from .metrics import PlanningMetrics


@dataclass(frozen=True, slots=True)
class PlanningResult:
    """Immutable aggregate result of one planning request.

    Structural acceptance does not establish geometric
    safety or publication eligibility.

    Validation and metrics must be bound to the actual
    request and final path by the integration pipeline.
    """

    context: PlanningResultContext
    mission_type: MissionType
    status: PlanningStatus

    global_route: GlobalRoute | None
    reference_path: ReferencePath | None
    selected_transition: TransitionCandidate | None

    final_path: PlanningPath | None
    validation: PathValidationResult

    metrics: PlanningMetrics
    diagnostics: PlanningDiagnostics

    segments: tuple[PathSegmentInfo, ...]

    def __post_init__(self) -> None:

        required_types = (
            ("context", PlanningResultContext),
            ("mission_type", MissionType),
            ("status", PlanningStatus),
            ("validation", PathValidationResult),
            ("metrics", PlanningMetrics),
            ("diagnostics", PlanningDiagnostics),
        )

        for name, expected_type in required_types:

            if type(getattr(self, name)) is not expected_type:
                raise TypeError(
                    f"{name} must be a "
                    f"{expected_type.__name__}"
                )

        optional_types = (
            ("global_route", GlobalRoute),
            ("reference_path", ReferencePath),
            ("selected_transition", TransitionCandidate),
            ("final_path", PlanningPath),
        )

        for name, expected_type in optional_types:

            value = getattr(self, name)

            if (
                value is not None
                and type(value) is not expected_type
            ):
                raise TypeError(
                    f"{name} must be a "
                    f"{expected_type.__name__} or None"
                )

        if type(self.segments) is not tuple:
            raise TypeError("segments must be a tuple")

        for segment in self.segments:

            if type(segment) is not PathSegmentInfo:
                raise TypeError(
                    "segments must contain PathSegmentInfo"
                )

        terminal_error = self.diagnostics.terminal_error

        if (
            terminal_error is not None
            and terminal_error.scope is not ErrorScope.REQUEST
        ):
            raise ValueError(
                "Terminal error must have REQUEST scope"
            )

        path_metrics = (
            self.metrics.path_length_m,
            self.metrics.gear_shifts,
            self.metrics.goal_position_error_m,
            self.metrics.goal_yaw_error_rad,
            self.metrics.max_abs_curvature,
        )

        if self.status is PlanningStatus.SUCCESS:

            if (
                self.final_path is None
                or not self.final_path.points
            ):
                raise ValueError(
                    "SUCCESS requires a non-empty final path"
                )

            if not self.validation.is_valid_for(
                self.mission_type
            ):
                raise ValueError(
                    "SUCCESS requires accepted mission validation"
                )

            if self.diagnostics.failure_reason != "":
                raise ValueError(
                    "SUCCESS cannot have a failure reason"
                )

            if terminal_error is not None:
                raise ValueError(
                    "SUCCESS cannot have a terminal error"
                )

            if any(value is None for value in path_metrics):
                raise ValueError(
                    "SUCCESS requires all path-dependent metrics"
                )

            self._validate_segment_coverage()

        elif self.status is PlanningStatus.FAILURE:

            if self.final_path is not None:
                raise ValueError(
                    "FAILURE cannot contain a final path"
                )

            if not self.diagnostics.failure_reason.strip():
                raise ValueError(
                    "FAILURE requires a failure reason"
                )

            if self.segments:
                raise ValueError(
                    "FAILURE cannot contain final path segments"
                )

            if any(
                value is not None
                for value in path_metrics
            ):
                raise ValueError(
                    "FAILURE cannot contain final path metrics"
                )

        else:
            raise ValueError("Unsupported planning status")

    def _validate_segment_coverage(self) -> None:
        """Check half-open motion interval coverage."""

        if not self.segments:
            raise ValueError(
                "SUCCESS requires path segment metadata"
            )

        last_index = len(self.final_path.points) - 1

        expected_start = 0

        for segment in self.segments:

            if segment.start_point_index != expected_start:
                raise ValueError(
                    "Segment coverage has a gap or overlap"
                )

            if segment.end_point_index > last_index:
                raise ValueError(
                    "Segment index exceeds final path bounds"
                )

            expected_start = segment.end_point_index

        if expected_start != last_index:
            raise ValueError(
                "Segments do not cover the complete final path"
            )
