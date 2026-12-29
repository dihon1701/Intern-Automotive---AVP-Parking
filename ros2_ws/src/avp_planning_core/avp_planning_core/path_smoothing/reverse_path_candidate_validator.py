"""Request-bound reverse parking smoothing certification.

Preserve baseline start, terminal pose, cusp poses and
movement sequence. No uncertified candidate is returned.
"""

from dataclasses import dataclass
import math
import time

from ..models.enums import (
    MovementDirection,
    MotionPolicy,
    ParkingMode,
)

from ..models.path import (
    PathPoint,
    PlanningPath,
)

from ..collision.continuous_collision_checker import (
    ContinuousCollisionChecker,
)

from ..collision.collision_geometry import (
    polygon_to_shapely,
)

from .direction_aware_arc_geometry import (
    DirectedArc,
    split_direction_runs,
    merge_direction_runs,
    build_directed_path,
)

from .direction_aware_path_metrics import (
    direction_aware_path_metrics,
    direction_aware_quality_improved,
)


BOUNDARY_POSITION_TOLERANCE_M = 1e-8
BOUNDARY_YAW_TOLERANCE_RAD = 1e-8

DEFAULT_LENGTH_RATIO = 1.10


@dataclass(frozen=True, slots=True)
class ReverseCandidateResult:

    accepted: bool
    reason: str

    path: PlanningPath | None
    metrics: dict | None


def _reject(reason):

    return ReverseCandidateResult(
        accepted=False,
        reason=reason,
        path=None,
        metrics=None,
    )


def _pose_residual(a, b):

    return (
        math.hypot(
            a.x-b.x,
            a.y-b.y,
        ),

        abs(
            math.remainder(
                a.yaw-b.yaw,
                math.tau,
            )
        ),
    )


def _expired(deadline):

    return (
        deadline is not None
        and time.monotonic() >= deadline
    )


class ReversePathCandidateValidator:

    def __init__(
        self,
        request,
        baseline_path,
        *,
        max_length_ratio=DEFAULT_LENGTH_RATIO,
    ):

        if type(baseline_path) is not PlanningPath:
            raise TypeError(
                "Expected PlanningPath"
            )

        if len(baseline_path.points) < 2:
            raise ValueError(
                "Missing movement baseline"
            )

        if (
            type(max_length_ratio) not in (int, float)
            or not math.isfinite(max_length_ratio)
            or max_length_ratio < 1.0
        ):
            raise ValueError(
                "Invalid max length ratio"
            )

        mission = request.resolved_mission.mission

        if mission.parking_mode is not ParkingMode.REVERSE:
            raise ValueError(
                "Expected reverse parking request"
            )

        if (
            request.configuration.constraints.motion_policy
            is not MotionPolicy.FORWARD_REVERSE
        ):
            raise ValueError(
                "Expected FORWARD_REVERSE motion policy"
            )

        self.request = request
        self.baseline = baseline_path

        self.runs = split_direction_runs(
            baseline_path
        )

        self.direction_sequence = tuple(
            run.points[0].direction
            for run in self.runs
        )

        self.vehicle = (
            request.configuration.vehicle_params
        )

        self.wheelbase = self.vehicle.wheel_base

        self.max_curvature = (
            self.vehicle.max_curvature
        )

        self.max_length_m = (
            max_length_ratio
            * baseline_path.length_m
        )

        self.checker = ContinuousCollisionChecker(
            request
        )

        target_id = mission.target_parking_id

        area = next(
            a for a in request.map_context.parking_areas
            if a.parking_id == target_id
        )

        self.target_polygon = polygon_to_shapely(
            area.boundary
        )

        self.baseline_metrics = (
            direction_aware_path_metrics(
                baseline_path,
                self.wheelbase,
            )
        )

        certified = self.certify(
            baseline_path,
            require_improvement=False,
        )

        if not certified.accepted:

            raise ValueError(
                "Invalid reverse baseline: "
                + certified.reason
            )

    def certify(
        self,
        candidate,
        *,
        previous_metrics=None,
        require_improvement=True,
        deadline_monotonic=None,
    ):

        if type(require_improvement) is not bool:
            raise TypeError(
                "require_improvement must be bool"
            )

        if _expired(deadline_monotonic):
            return _reject("DEADLINE_REACHED")

        if (
            type(candidate) is not PlanningPath
            or len(candidate.points) < 2
        ):
            return _reject("INVALID_PATH")

        points = candidate.points

        if (
            points[0].pose
            != self.request.start_state.pose
        ):
            return _reject("START_POSE_MISMATCH")

        if (
            points[-1].pose
            != self.baseline.points[-1].pose
        ):
            return _reject("TERMINAL_POSE_MISMATCH")

        if (
            points[-2].direction
            is not MovementDirection.REVERSE
        ):
            return _reject("FINAL_DIRECTION_MISMATCH")

        if candidate.length_m > self.max_length_m + 1e-8:
            return _reject("LENGTH_LIMIT_EXCEEDED")

        if any(
            abs(point.curvature) > self.max_curvature
            for point in points[:-1]
        ):
            return _reject("CURVATURE_LIMIT_EXCEEDED")

        try:

            runs = split_direction_runs(
                candidate
            )

        except (TypeError, ValueError):

            return _reject("INVALID_DIRECTION_RUNS")

        directions = tuple(
            run.points[0].direction
            for run in runs
        )

        if directions != self.direction_sequence:
            return _reject("DIRECTION_SEQUENCE_MISMATCH")

        for reference, proposed in zip(
            self.runs[:-1],
            runs[:-1],
        ):

            if (
                reference.points[-1].pose
                != proposed.points[-1].pose
            ):
                return _reject("CUSP_POSE_MISMATCH")

        goal = self.request.resolved_mission.goal_pose

        pos_error, yaw_error = _pose_residual(
            points[-1].pose,
            goal,
        )

        constraints = (
            self.request.configuration.constraints
        )

        if (
            pos_error > constraints.goal_position_tolerance_m

            or yaw_error > constraints.goal_yaw_tolerance_rad
        ):
            return _reject("GOAL_TOLERANCE_EXCEEDED")

        footprint = self.checker.geometry.footprint_polygon(
            points[-1].pose
        )

        if not self.target_polygon.covers(footprint):
            return _reject("GOAL_FOOTPRINT_OUTSIDE_TARGET")

        metrics = direction_aware_path_metrics(
            candidate,
            self.wheelbase,
        )

        if require_improvement:

            if not direction_aware_quality_improved(
                metrics,
                self.baseline_metrics,
            ):
                return _reject("BASELINE_QUALITY_NOT_IMPROVED")

            if previous_metrics is not None:

                if not direction_aware_quality_improved(
                    metrics,
                    previous_metrics,
                ):
                    return _reject("INCUMBENT_QUALITY_NOT_IMPROVED")

        if _expired(deadline_monotonic):
            return _reject("DEADLINE_REACHED")

        if not self.checker.check_path(
            candidate
        ).is_valid:

            return _reject(
                "CONTINUOUS_PATH_VALIDATION_FAILED"
            )

        if _expired(deadline_monotonic):
            return _reject("DEADLINE_REACHED")

        return ReverseCandidateResult(
            accepted=True,
            reason="CERTIFIED",
            path=candidate,
            metrics=metrics,
        )

    def evaluate_arcs(
        self,
        run_arcs,
        *,
        previous_metrics=None,
        require_improvement=True,
        deadline_monotonic=None,
        max_step=0.05,
    ):
        """Build and certify an optimizer candidate.

        Each run must reach its exact reference boundary
        within a strict numerical residual tolerance.
        """

        if _expired(deadline_monotonic):
            return _reject("DEADLINE_REACHED")

        try:

            groups = tuple(
                tuple(arcs)
                for arcs in run_arcs
            )

            if len(groups) != len(self.runs):
                return _reject("RUN_COUNT_MISMATCH")

            total_length = 0.0

            for direction, arcs in zip(
                self.direction_sequence,
                groups,
            ):

                if not arcs:
                    return _reject("EMPTY_ARC_RUN")

                for arc in arcs:

                    if type(arc) is not DirectedArc:
                        return _reject("INVALID_ARC")

                    if arc.direction is not direction:
                        return _reject("ARC_DIRECTION_MISMATCH")

                    if (
                        abs(arc.curvature)
                        > self.max_curvature
                    ):
                        return _reject("CURVATURE_LIMIT_EXCEEDED")

                    total_length += arc.length_m

            if total_length > self.max_length_m + 1e-8:
                return _reject("LENGTH_LIMIT_EXCEEDED")

            rebuilt_runs = []

            for reference, arcs in zip(
                self.runs,
                groups,
            ):

                if _expired(deadline_monotonic):
                    return _reject("DEADLINE_REACHED")

                rebuilt = build_directed_path(
                    reference.points[0].pose,
                    arcs,
                    max_step=max_step,
                )

                expected_end = (
                    reference.points[-1].pose
                )

                actual_end = (
                    rebuilt.points[-1].pose
                )

                pos_error, yaw_error = _pose_residual(
                    actual_end,
                    expected_end,
                )

                if (
                    pos_error > BOUNDARY_POSITION_TOLERANCE_M

                    or yaw_error > BOUNDARY_YAW_TOLERANCE_RAD
                ):

                    return _reject(
                        "RUN_ENDPOINT_RESIDUAL_EXCEEDED"
                    )

                # Canonicalize only a verified numerical
                # endpoint residual. The exact original
                # boundary pose is retained.
                #
                # Continuous path validation below must
                # also certify the resulting outgoing arcs.

                terminal = PathPoint(
                    pose=expected_end,
                    direction=MovementDirection.STATIONARY,
                    curvature=0.0,
                    accumulated_distance_m=rebuilt.length_m,
                )

                rebuilt_runs.append(
                    PlanningPath(
                        points=(
                            rebuilt.points[:-1]
                            + (terminal,)
                        )
                    )
                )

            candidate = merge_direction_runs(
                rebuilt_runs
            )

        except (TypeError, ValueError, ArithmeticError):

            return _reject(
                "ARC_RECONSTRUCTION_INVALID"
            )

        return self.certify(
            candidate,

            previous_metrics=previous_metrics,

            require_improvement=require_improvement,

            deadline_monotonic=deadline_monotonic,
        )
