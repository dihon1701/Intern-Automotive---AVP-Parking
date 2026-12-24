"""Manage request-scoped interactive planning results."""

import time

from .runtime_planning_pipeline import RuntimePlanningPipeline
from ..path_smoothing.path_metrics import path_metrics


class RuntimePlanningSession:

    def __init__(self, manager, builder):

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
    def playback_allowed(self):

        return (
            self.status == "READY"
            and self.get_active_path() is not None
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
                full_path=baseline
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
