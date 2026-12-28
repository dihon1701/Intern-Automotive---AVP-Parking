"""Collision-certified bidirectional Reeds-Shepp expansion.

This module preserves the existing forward-only analytic
expansion and does not execute Hybrid A* search.
"""

import math

from dataclasses import replace

from ..collision.continuous_collision_checker import (
    ContinuousCollisionChecker,
)

from ..models.enums import (
    ModuleStatus,
    MotionPolicy,
    MovementDirection,
)

from ..models.geometry import Pose2D
from ..models.path import PlanningPath

from .analytic_expansion import (
    AnalyticAttempt,
    AnalyticExpansionResult,
)

from .reeds_shepp_solver import (
    ReedsSheppSolver,
    POSITION_EPS_M,
    YAW_EPS_RAD,
)


def allowed_directions(policy):

    if type(policy) is not MotionPolicy:
        raise TypeError("Expected MotionPolicy")

    if policy is MotionPolicy.FORWARD_ONLY:

        return (MovementDirection.FORWARD,)

    if policy is MotionPolicy.REVERSE_ONLY:

        return (MovementDirection.REVERSE,)

    return (
        MovementDirection.FORWARD,
        MovementDirection.REVERSE,
    )


def merge_bidirectional_paths(
    prefix: PlanningPath,
    suffix: PlanningPath,
) -> PlanningPath:
    """Join exact paths while preserving outgoing directions.

    The stationary sentinel of the prefix is replaced
    by the first point of the suffix.

    No pose snapping or interpolation is performed.
    """

    if (
        type(prefix) is not PlanningPath
        or type(suffix) is not PlanningPath
    ):
        raise TypeError("Expected PlanningPath")

    if not prefix.points or not suffix.points:
        raise ValueError("Cannot merge empty paths")

    if prefix.points[-1].pose != suffix.points[0].pose:
        raise ValueError("Path join pose mismatch")

    offset = prefix.length_m

    points = prefix.points[:-1] + tuple(
        replace(
            point,
            accumulated_distance_m=(
                point.accumulated_distance_m + offset
            ),
        )
        for point in suffix.points
    )

    return PlanningPath(points)


class BidirectionalAnalyticExpansion:
    """Generate and certify signed Reeds-Shepp connections.

    Candidate priority: shortest geometric arc length.

    This is not a search-cost optimality guarantee.

    Deadline and cancellation checks are cooperative.
    No additional search iteration is consumed.
    """

    def __init__(
        self,
        checker: ContinuousCollisionChecker,
    ):

        if type(checker) is not ContinuousCollisionChecker:
            raise TypeError(
                "Expected ContinuousCollisionChecker"
            )

        self.checker = checker

        self.rs = ReedsSheppSolver(
            checker.kinematics
        )

    def expand(
        self,
        start_pose: Pose2D,
        goal_pose: Pose2D,
        budget,
        *,
        required_goal_direction=None,
        enabled=None,
    ) -> AnalyticExpansionResult:

        if (
            type(start_pose) is not Pose2D
            or type(goal_pose) is not Pose2D
        ):
            raise TypeError("Expected Pose2D inputs")

        if not all(
            callable(getattr(budget, name, None))
            for name in (
                "remaining_time_sec",
                "remaining_iterations",
                "is_cancelled",
            )
        ):
            raise TypeError(
                "Expected shared budget or scoped view"
            )

        configuration = (
            self.checker.geometry.request.configuration
        )

        policy = configuration.constraints.motion_policy

        permitted = allowed_directions(policy)

        if required_goal_direction is not None:

            if type(required_goal_direction) is not MovementDirection:
                raise TypeError(
                    "Expected MovementDirection"
                )

            if required_goal_direction is MovementDirection.STATIONARY:
                raise ValueError(
                    "Required goal direction must be moving"
                )

        if enabled is None:

            enabled = (
                configuration.hybrid_astar.
                use_reeds_shepp_expansion
            )

        if type(enabled) is not bool:
            raise TypeError("enabled must be bool")

        attempts = []
        candidates = ()

        def outcome(
            status,
            reason,
            path=None,
            source=None,
            word=None,
        ):

            return AnalyticExpansionResult(
                status,
                reason,
                path,
                source,
                word,
                len(candidates),
                0,
                tuple(attempts),
            )

        def interrupted():

            if budget.is_cancelled():

                return outcome(
                    ModuleStatus.CANCELLED,
                    "Shared cancellation",
                )

            if budget.remaining_time_sec() <= 0.0:

                return outcome(
                    ModuleStatus.TIMED_OUT,
                    "Shared/local deadline",
                )

            return None

        def record(
            candidate,
            disposition,
            collision=None,
        ):

            attempts.append(
                AnalyticAttempt(
                    "RS",
                    candidate.word or "ZERO",
                    candidate.length_m,
                    tuple(
                        (
                            segment.kind,
                            segment.signed_distance_m,
                        )
                        for segment in candidate.segments
                    ),
                    disposition,
                    (
                        ()
                        if collision is None
                        else collision.obstacle_ids
                    ),
                    (
                        False
                        if collision is None
                        else collision.outside_drivable_region
                    ),
                )
            )

        stop = interrupted()

        if stop is not None:
            return stop

        if not enabled:

            return outcome(
                ModuleStatus.SKIPPED,
                "Analytic expansion disabled",
            )

        if (
            required_goal_direction is not None
            and required_goal_direction not in permitted
        ):

            return outcome(
                ModuleStatus.FAILURE,
                "Required goal direction violates motion policy",
            )

        candidates = self.rs.generate_candidates(
            start_pose,
            goal_pose,
        )

        stop = interrupted()

        if stop is not None:
            return stop

        for candidate in candidates:

            stop = interrupted()

            if stop is not None:
                return stop

            directions = tuple(
                segment.direction
                for segment in candidate.segments
            )

            if any(
                direction not in permitted
                for direction in directions
            ):

                record(
                    candidate,
                    "MOTION_POLICY_REJECTED",
                )

                continue

            if required_goal_direction is not None:

                if (
                    not directions
                    or directions[-1]
                    is not required_goal_direction
                ):

                    record(
                        candidate,
                        "FINAL_DIRECTION_REJECTED",
                    )

                    continue

            path = candidate.path

            if not path.points:

                record(
                    candidate,
                    "EMPTY_PATH_REJECTED",
                )

                continue

            start = path.points[0].pose
            end = path.points[-1].pose

            pe = math.hypot(
                end.x - goal_pose.x,
                end.y - goal_pose.y,
            )

            ye = abs(
                math.remainder(
                    end.yaw - goal_pose.yaw,
                    math.tau,
                )
            )

            if (
                start != start_pose
                or pe > POSITION_EPS_M
                or ye > YAW_EPS_RAD
                or any(
                    point.direction not in permitted
                    for point in path.points[:-1]
                )
                or path.points[-1].direction
                    is not MovementDirection.STATIONARY
            ):

                record(
                    candidate,
                    "ENDPOINT_OR_POLICY_REJECTED",
                )

                continue

            # The sparse RS path contains exact
            # constant-steering arcs and cusp states.
            # check_path certifies every outgoing arc.
            collision = self.checker.check_path(path)

            stop = interrupted()

            if stop is not None:
                return stop

            if not collision.is_valid:

                record(
                    candidate,
                    "FULL_PATH_UNCERTIFIED",
                    collision,
                )

                continue

            record(candidate, "ACCEPTED")

            return outcome(
                ModuleStatus.SUCCESS,
                "Bidirectional RS connection certified",
                path,
                "RS",
                candidate.word or "ZERO",
            )

        stop = interrupted()

        if stop is not None:
            return stop

        return outcome(
            ModuleStatus.FAILURE,
            "No certified RS candidate; not proof of infeasibility",
        )
