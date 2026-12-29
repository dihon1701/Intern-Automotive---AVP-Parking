"""Manage request-scoped interactive planning results."""

import time
import math

from ..models.enums import ParkingMode, MovementDirection
from ..collision.continuous_collision_checker import (
    ContinuousCollisionChecker,
)
from ..collision.collision_geometry import (
    polygon_to_shapely,
)

from .runtime_planning_pipeline import RuntimePlanningPipeline
from ..path_smoothing.path_metrics import path_metrics


class RuntimePlanningSession:

    def __init__(
        self,
        manager,
        builder,
        *,
        enable_reverse_playback=False,
    ):

        if type(enable_reverse_playback) is not bool:
            raise TypeError(
                "enable_reverse_playback must be bool"
            )

        self._enable_reverse_playback = (
            enable_reverse_playback
        )

        self.manager = manager
        self.builder = builder

        self.pipeline = RuntimePlanningPipeline(
            builder.repository
        )

        self._status = "IDLE"
        self._reason = ""

        self._snapshot = None
        self._baseline = None
        self._smoothing = None

        self._active = None
        self._result_revision = None
        self._elapsed_sec = 0.0

    @property
    def status(self):

        if (
            self._status == "READY"
            and self._result_revision != self.manager.revision
        ):
            self.invalidate()

        return self._status

    @property
    def reason(self):

        _ = self.status
        return self._reason

    @property
    def elapsed_sec(self):

        return self._elapsed_sec

    @property
    def active_trajectory(self):

        if self.status != "READY":
            return None

        return self._active

    @property
    def available_trajectories(self):

        if self.status != "READY":
            return ()

        if (
            self._smoothing is not None
            and self._smoothing.optimized_full_path is not None
        ):
            return ("BASELINE", "OPTIMIZED")

        return ("BASELINE",)

    @property
    def parking_mode(self):

        if self.status != "READY":
            return None

        return (
            self._snapshot.request
            .resolved_mission.mission.parking_mode
        )

    @property
    def playback_allowed(self):

        return (
            self.status == "READY"
            and self.get_active_path() is not None
            and (
                self.parking_mode is ParkingMode.FORWARD
                or (
                    self._enable_reverse_playback
                    and self.parking_mode is ParkingMode.REVERSE
                    and self.active_trajectory in (
                        "BASELINE",
                        "OPTIMIZED",
                    )
                )
            )
        )

    @staticmethod
    def _validate_reverse_result(snapshot, path):

        request = snapshot.request

        if path is None or len(path.points) < 2:
            raise ValueError(
                "Missing reverse movement trajectory"
            )

        points = path.points

        if points[0].pose != request.start_state.pose:
            raise ValueError("Reverse path start mismatch")

        allowed = (
            MovementDirection.FORWARD,
            MovementDirection.REVERSE,
        )

        if any(p.direction not in allowed for p in points[:-1]):
            raise ValueError("Invalid reverse path direction")

        if points[-2].direction is not MovementDirection.REVERSE:
            raise ValueError("Final movement must be REVERSE")

        if points[-1].direction is not MovementDirection.STATIONARY:
            raise ValueError("Missing terminal stationary point")

        goal = request.resolved_mission.goal_pose
        end = points[-1].pose

        constraints = request.configuration.constraints

        position_error = math.hypot(
            end.x - goal.x,
            end.y - goal.y,
        )

        yaw_error = abs(
            math.remainder(end.yaw - goal.yaw, math.tau)
        )

        if (
            position_error > constraints.goal_position_tolerance_m
            or yaw_error > constraints.goal_yaw_tolerance_rad
        ):
            raise ValueError("Reverse goal tolerance exceeded")

        target = (
            request.resolved_mission.mission.target_parking_id
        )

        area = next(
            area
            for area in request.map_context.parking_areas
            if area.parking_id == target
        )

        checker = ContinuousCollisionChecker(request)

        target_polygon = polygon_to_shapely(area.boundary)

        footprint = checker.geometry.footprint_polygon(end)

        if not target_polygon.covers(footprint):
            raise ValueError(
                "Reverse goal footprint outside target"
            )

        if not checker.check_path(path).is_valid:
            raise ValueError(
                "Reverse path collision certification failed"
            )

    def _validate_reverse_smoothing(
        self,
        snapshot,
        baseline,
        optimized,
        smoothing_status,
        *,
        deadline_monotonic,
    ):
        """Certify reverse trajectories against the parent request."""

        if time.monotonic() >= deadline_monotonic:
            raise TimeoutError(
                "Overall planning timeout"
            )

        # Preserve the R7 baseline certification.
        self._validate_reverse_result(
            snapshot,
            baseline,
        )

        if time.monotonic() >= deadline_monotonic:
            raise TimeoutError(
                "Overall planning timeout"
            )

        if optimized is None:

            if smoothing_status not in (
                "NOT_AVAILABLE",
                "NO_FEASIBLE_IMPROVEMENT",
                "SMOOTHING_TIMEOUT",
            ):

                raise ValueError(
                    "Invalid reverse baseline-only smoothing status"
                )

            return

        if smoothing_status not in (
            "FEASIBLE_LOCAL_IMPROVEMENT",
            "FEASIBLE_IMPROVEMENT_AT_TIMEOUT",
        ):

            raise ValueError(
                "Invalid reverse optimized smoothing status"
            )

        from ..path_smoothing.reverse_path_candidate_validator import (
            ReversePathCandidateValidator,
        )

        validator = ReversePathCandidateValidator(
            snapshot.request,
            baseline,
        )

        if time.monotonic() >= deadline_monotonic:
            raise TimeoutError(
                "Overall planning timeout"
            )

        certification = validator.certify(
            optimized,
            require_improvement=True,
            deadline_monotonic=deadline_monotonic,
        )

        if time.monotonic() >= deadline_monotonic:

            raise TimeoutError(
                "Overall planning timeout"
            )

        if not certification.accepted:

            raise ValueError(
                "Reverse optimized path rejected: "
                + certification.reason
            )

        if certification.path is not optimized:

            raise ValueError(
                "Reverse certification path identity mismatch"
            )

        print(
            "Reverse optimized trajectory certification: PASS",
            "| Status:", smoothing_status,
            "| Length:", optimized.length_m,
            flush=True,
        )


    def _clear_results(self):

        self._snapshot = None
        self._baseline = None
        self._smoothing = None
        self._active = None
        self._result_revision = None

    def invalidate(self):

        self._clear_results()

        self._status = "STALE"
        self._reason = "Scenario changed; replan required"

    def plan(self, *, enable_smoothing=True):

        if self._status == "PLANNING":
            raise RuntimeError("Planning already in progress")

        self._clear_results()

        self._status = "PLANNING"
        self._reason = ""

        started = time.monotonic()
        revision = self.manager.revision

        try:

            snapshot = self.builder.build(self.manager)

            baseline, smoothing = (
                self.pipeline.plan_with_smoothing(
                    snapshot,
                    started=started,
                    enable_smoothing=enable_smoothing,
                )
            )

            self._elapsed_sec = time.monotonic()-started

            if (
                revision != self.manager.revision
                or snapshot.revision != revision
                or baseline.revision != revision
            ):
                self.invalidate()
                return False

            if (
                baseline.request_id
                != snapshot.request.context.request_id
            ):
                self._status = "FAILED"
                self._reason = "Request ID mismatch"
                return False

            expected_mode = (
                snapshot.request
                .resolved_mission.mission.parking_mode
            )

            if baseline.parking_mode is not expected_mode:
                raise ValueError("Planning result mode mismatch")

            if expected_mode is not self.manager.parking_mode:
                raise ValueError("Scenario parking mode mismatch")

            overall_limit = (
                snapshot.request.configuration
                .mission_execution.overall_timeout_sec
            )

            if self._elapsed_sec > overall_limit:

                self._status = "FAILED"
                self._reason = "Overall planning timeout"
                return False

            if (
                baseline.status != "SUCCESS"
                or baseline.full_path is None
            ):

                self._status = "FAILED"

                self._reason = (
                    baseline.status + ": " + baseline.reason
                )

                return False

            if expected_mode is ParkingMode.REVERSE:

                if not enable_smoothing and smoothing is not None:

                    raise ValueError(
                        "Unexpected reverse smoothing result"
                    )

                optimized = (
                    smoothing.optimized_full_path
                    if smoothing is not None
                    else None
                )

                smoothing_status = (
                    smoothing.status
                    if smoothing is not None
                    else "NOT_AVAILABLE"
                )

                if (
                    smoothing is not None
                    and smoothing.optimized_parking_path
                        is not optimized
                ):

                    raise ValueError(
                        "Reverse optimized path contract mismatch"
                    )

                self._validate_reverse_smoothing(
                    snapshot,
                    baseline.full_path,
                    optimized,
                    smoothing_status,
                    deadline_monotonic=started + overall_limit,
                )

                self._elapsed_sec = time.monotonic()-started

                if self._elapsed_sec > overall_limit:
                    raise TimeoutError(
                        "Overall planning timeout"
                    )

                if self.manager.revision != revision:
                    self.invalidate()
                    return False

            self._snapshot = snapshot
            self._baseline = baseline
            self._smoothing = smoothing

            self._result_revision = revision
            self._status = "READY"

            self._active = (
                "OPTIMIZED"
                if (
                    smoothing is not None
                    and smoothing.optimized_full_path is not None
                )
                else "BASELINE"
            )

            return True

        except Exception as exc:

            self._elapsed_sec = time.monotonic()-started

            self._clear_results()

            self._status = "FAILED"
            self._reason = (
                type(exc).__name__ + ": " + str(exc)
            )

            return False

    def select_trajectory(self, name):

        if name not in self.available_trajectories:
            return False

        self._active = name
        return True

    def get_path(self, name):

        if name not in self.available_trajectories:
            return None

        if name == "BASELINE":
            return self._baseline.full_path

        return self._smoothing.optimized_full_path

    def get_active_path(self):

        return self.get_path(self.active_trajectory)

    def get_quality_metrics(self, name=None):

        if name is None:
            name = self.active_trajectory

        path = self.get_path(name)

        if path is None:
            return None

        wheelbase = (
            self._snapshot.request.configuration
            .vehicle_params.wheel_base
        )

        return path_metrics(path, wheelbase)

    def get_snapshot(self):

        if self.status != "READY":
            return None

        return self._snapshot

    def get_smoothing_status(self):

        if self.status != "READY":
            return "NOT_AVAILABLE"

        if self._smoothing is None:
            return "NOT_AVAILABLE"

        return self._smoothing.status


    def accept_process_result(
        self, snapshot, result, started
    ):

        from types import SimpleNamespace
        from ..models.geometry import Pose2D
        from ..models.enums import MovementDirection
        from ..models.path import PathPoint, PlanningPath

        self._clear_results()

        self._elapsed_sec = time.monotonic()-started

        try:

            if (
                result["revision"] != self.manager.revision
                or snapshot.revision != self.manager.revision
            ):

                self.invalidate()
                return False

            if result["status"] != "SUCCESS":

                raise ValueError(
                    result["status"] + ": "
                    + result.get("reason", "")
                )

            context = snapshot.request.context

            expected_mode = (
                snapshot.request
                .resolved_mission.mission.parking_mode
            )

            if result.get("parent_request_id") != context.request_id:
                raise ValueError("Process parent request ID mismatch")

            if result.get("parking_mode") != expected_mode.name:
                raise ValueError("Process parking mode mismatch")

            if expected_mode is not self.manager.parking_mode:
                raise ValueError("Scenario parking mode mismatch")

            for key in (
                "map_sha256",
                "scenario_sha256",
                "config_sha256",
            ):

                if result[key] != getattr(context, key):

                    raise ValueError(
                        "Process context mismatch: " + key
                    )

            def deserialize(rows):

                if rows is None:
                    return None

                return PlanningPath(
                    points=tuple(
                        PathPoint(
                            pose=Pose2D(
                                row["x"],
                                row["y"],
                                row["yaw"],
                            ),
                            direction=MovementDirection[
                                row["direction"]
                            ],
                            curvature=row["curvature"],
                            accumulated_distance_m=(
                                row["distance"]
                            ),
                        )
                        for row in rows
                    )
                )

            baseline = deserialize(result["baseline"])
            optimized = deserialize(result["optimized"])

            if baseline is None:

                raise ValueError(
                    "Missing baseline trajectory"
                )

            if expected_mode is ParkingMode.REVERSE:

                self._validate_reverse_smoothing(
                    snapshot,
                    baseline,
                    optimized,
                    result["smoothing_status"],
                    deadline_monotonic=(
                        started
                        + snapshot.request.configuration
                            .mission_execution.overall_timeout_sec
                    ),
                )

            if snapshot.revision != self.manager.revision:
                self.invalidate()
                return False

            limit = (
                snapshot.request.configuration
                .mission_execution.overall_timeout_sec
            )

            self._elapsed_sec = time.monotonic()-started

            if self._elapsed_sec > limit:

                raise TimeoutError(
                    "Overall planning timeout"
                )

            self._snapshot = snapshot

            self._baseline = SimpleNamespace(
                full_path=baseline,
                parking_mode=expected_mode,
            )

            self._smoothing = SimpleNamespace(
                optimized_full_path=optimized,
                status=result["smoothing_status"],
            )

            self._result_revision = snapshot.revision

            self._active = (
                "OPTIMIZED"
                if optimized is not None
                else "BASELINE"
            )

            self._status = "READY"
            self._reason = ""

            return True

        except Exception as exc:

            self._clear_results()

            self._status = "FAILED"
            self._reason = (
                type(exc).__name__ + ": " + str(exc)
            )

            return False
