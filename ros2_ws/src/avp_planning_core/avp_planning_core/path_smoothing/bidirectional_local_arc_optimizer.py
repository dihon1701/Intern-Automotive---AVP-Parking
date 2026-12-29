"""Cusp-preserving local arc optimization for reverse parking."""

import math
import time

from dataclasses import dataclass

import numpy as np

from scipy.optimize import minimize

from .arc_geometry import propagate

from .direction_aware_spatial_constraints import (
    DirectionAwareSpatialConstraints,
)

from .direction_aware_arc_geometry import (
    DirectedArc,
    extract_directed_arcs,
    split_direction_runs,
)

from .direction_aware_path_metrics import (
    direction_aware_path_metrics,
)

from .reverse_path_candidate_validator import (
    ReversePathCandidateValidator,
)


W_LENGTH = 1.0
W_CURVATURE = 1.0
W_CHANGE = 20.0

DEFAULT_MAX_LENGTH_RATIO = 1.10
DEFAULT_SAMPLE_STEP_M = 0.05
DEFAULT_MAX_ITERATIONS = 80


class DeadlineReached(Exception):
    """Cooperative optimization deadline."""


@dataclass(frozen=True)
class ReverseSmoothingResult:

    status: str
    elapsed_sec: float

    trials: int
    accepted_changes: int

    baseline_metrics: dict
    selected_metrics: dict

    optimized_path: object

    trial_log: tuple


class BidirectionalLocalArcOptimizer:
    """Optimize directed arcs without moving direction boundaries."""

    @staticmethod
    def _subdivide(groups, enabled):

        output = []

        for group in groups:

            arcs = []

            for arc in group:

                pieces = (
                    2
                    if enabled and arc.length_m >= 1.0
                    else 1
                )

                for _ in range(pieces):

                    arcs.append(
                        DirectedArc(
                            length_m=arc.length_m / pieces,
                            curvature=arc.curvature,
                            direction=arc.direction,
                        )
                    )

            # Add degrees of freedom for short direction runs.
            while enabled and len(arcs) < 3:

                index = max(
                    range(len(arcs)),
                    key=lambda i: arcs[i].length_m,
                )

                arc = arcs[index]

                half = DirectedArc(
                    length_m=arc.length_m / 2.0,
                    curvature=arc.curvature,
                    direction=arc.direction,
                )

                arcs[index:index + 1] = [half, half]

            output.append(tuple(arcs))

        return tuple(output)

    @staticmethod
    def _endpoint(lengths, curvatures, direction):

        pose = np.zeros(3, dtype=float)

        sign = float(direction.value)

        for length, curvature in zip(
            lengths,
            curvatures,
        ):

            pose = propagate(
                pose,
                sign * length,
                curvature,
            )

        return pose

    @staticmethod
    def _relative_goal(run, arcs):

        start = run.points[0].pose
        goal = run.points[-1].pose

        dx = goal.x - start.x
        dy = goal.y - start.y

        c = math.cos(start.yaw)
        s = math.sin(start.yaw)

        expected_yaw = sum(
            arc.signed_distance_m * arc.curvature
            for arc in arcs
        )

        relative_yaw = (
            expected_yaw
            + math.remainder(
                goal.yaw - start.yaw - expected_yaw,
                math.tau,
            )
        )

        return np.asarray(
            [
                c * dx + s * dy,
                -s * dx + c * dy,
                relative_yaw,
            ],
            dtype=float,
        )

    def optimize(
        self,
        request,
        baseline_path,
        *,
        deadline_monotonic,
    ):

        started = time.monotonic()

        if not math.isfinite(deadline_monotonic):

            raise ValueError(
                "A finite optimization deadline is required"
            )

        def deadline():

            if time.monotonic() >= deadline_monotonic:

                raise DeadlineReached()

        wheelbase = (
            request.configuration.vehicle_params.wheel_base
        )

        baseline_metrics = direction_aware_path_metrics(
            baseline_path,
            wheelbase,
        )

        best_metrics = baseline_metrics
        best_path = None

        logs = []
        trials = 0
        accepted_changes = 0
        timed_out = False

        def finish():

            if timed_out:

                status = (
                    "FEASIBLE_IMPROVEMENT_AT_TIMEOUT"
                    if best_path is not None
                    else "SMOOTHING_TIMEOUT"
                )

            else:

                status = (
                    "FEASIBLE_LOCAL_IMPROVEMENT"
                    if best_path is not None
                    else "NO_FEASIBLE_IMPROVEMENT"
                )

            return ReverseSmoothingResult(
                status=status,
                elapsed_sec=time.monotonic() - started,
                trials=trials,
                accepted_changes=accepted_changes,
                baseline_metrics=baseline_metrics,
                selected_metrics=best_metrics,
                optimized_path=best_path,
                trial_log=tuple(logs),
            )

        try:

            deadline()

            validator = ReversePathCandidateValidator(
                request,
                baseline_path,
                max_length_ratio=DEFAULT_MAX_LENGTH_RATIO,
            )

            deadline()

            runs = split_direction_runs(baseline_path)

            original_groups = tuple(
                extract_directed_arcs(run)
                for run in runs
            )

            goals = tuple(
                self._relative_goal(run, arcs)
                for run, arcs in zip(
                    runs,
                    original_groups,
                )
            )

            max_curvature = float(
                validator.max_curvature
            )

            max_length = float(
                validator.max_length_m
            )

            # Each attempt starts from the certified baseline.
            # These are deterministic experimental profiles.
            profiles = (
                (False, 20.0, 0.50, 1.50),
                (True, 20.0, 0.50, 1.50),
                (True, 40.0, 0.50, 1.50),
                (True, 80.0, 0.50, 1.50),
                (True, 20.0, 0.80, 1.20),
                (True, 40.0, 0.80, 1.20),
            )

            original_profile_count = len(profiles)

            # Spatial fallback profiles. The original six
            # profiles remain unchanged and run first.
            profiles += (
                (True, 20.0, 0.50, 1.50),
                (True, 20.0, 0.80, 1.20),
                (True, 40.0, 0.80, 1.20),
            )

            for (
                subdivide,
                cusp_weight,
                lower_ratio,
                upper_ratio,
            ) in profiles:


                spatial = trials >= original_profile_count

                # Preserve an already certified R8.5 solution.
                # Spatial fallback is only necessary when none exists.
                if spatial and best_path is not None:

                    break
                deadline()

                trials += 1

                groups = self._subdivide(
                    original_groups,
                    subdivide,
                )

                arcs = tuple(
                    arc
                    for group in groups
                    for arc in group
                )

                n = len(arcs)

                initial_lengths = np.asarray(
                    [arc.length_m for arc in arcs],
                    dtype=float,
                )

                initial_curvatures = np.asarray(
                    [arc.curvature for arc in arcs],
                    dtype=float,
                )

                initial = np.concatenate(
                    (
                        initial_lengths,
                        initial_curvatures,
                    )
                )

                run_offsets = np.cumsum(
                    [0] + [len(group) for group in groups]
                )

                change_weights = np.full(
                    n - 1,
                    W_CHANGE,
                    dtype=float,
                )

                for offset in run_offsets[1:-1]:

                    change_weights[offset - 1] = (
                        cusp_weight
                    )

                # Relative bounds preserve short terminal arcs.
                bounds = [
                    (
                        lower_ratio * length,
                        upper_ratio * length,
                    )
                    for length in initial_lengths
                ]

                bounds += [
                    (-max_curvature, max_curvature)
                ] * n

                def objective(z):

                    deadline()

                    lengths = z[:n]
                    curvatures = z[n:]

                    changes = np.diff(curvatures)

                    return float(
                        W_LENGTH * np.sum(lengths)
                        + W_CURVATURE * np.sum(
                            lengths * curvatures**2
                        )
                        + np.sum(
                            change_weights * changes**2
                        )
                    )

                def endpoint_constraints(z):

                    deadline()

                    errors = []

                    lengths = z[:n]
                    curvatures = z[n:]

                    for index, group in enumerate(groups):

                        begin = int(run_offsets[index])

                        end = int(run_offsets[index + 1])

                        calculated = self._endpoint(
                            lengths[begin:end],
                            curvatures[begin:end],
                            group[0].direction,
                        )

                        errors.extend(
                            calculated - goals[index]
                        )

                    return np.asarray(
                        errors,
                        dtype=float,
                    )

                def length_constraint(z):

                    deadline()

                    return (
                        max_length
                        - float(np.sum(z[:n]))
                    )

                constraints = [
                    {
                        "type": "eq",
                        "fun": endpoint_constraints,
                    },
                    {
                        "type": "ineq",
                        "fun": length_constraint,
                    },
                ]

                spatial_constraint = None

                if spatial:

                    spatial_constraint = DirectionAwareSpatialConstraints(
                        request,
                        runs,
                        groups,
                        length_upper_ratio=upper_ratio,
                        sample_step_m=0.50,
                        clearance_m=0.01,
                        deadline=deadline,
                    )

                    constraints.append(
                        {
                            "type": "ineq",
                            "fun": spatial_constraint,
                        }
                    )

                report = {
                    "trial": trials,
                    "subdivided": subdivide,
                    "arc_count": n,
                    "cusp_weight": cusp_weight,
                    "length_lower_ratio": lower_ratio,
                    "length_upper_ratio": upper_ratio,
                }

                report["spatial_constraints"] = spatial

                if spatial_constraint is not None:

                    report["spatial_sample_count"] = (
                        spatial_constraint.sample_count
                    )

                    report["spatial_constraint_count"] = (
                        spatial_constraint.constraint_count
                    )

                try:

                    result = minimize(
                        objective,
                        initial,
                        method="SLSQP",
                        bounds=bounds,
                        constraints=constraints,
                        callback=lambda _: deadline(),
                        options={
                            "maxiter": DEFAULT_MAX_ITERATIONS,
                            "ftol": 1e-11,
                            "disp": False,
                        },
                    )

                    deadline()

                    report["solver_success"] = bool(
                        result.success
                    )

                    report["solver_message"] = str(
                        result.message
                    )

                    report["iterations"] = int(
                        result.nit
                    )

                    if (
                        not result.success
                        or not np.all(np.isfinite(result.x))
                    ):

                        report["accepted"] = False

                        report["reason"] = (
                            "SOLVER_NOT_CONVERGED"
                        )

                        logs.append(report)

                        continue


                    if spatial_constraint is not None:

                        minimum_margin = float(
                            np.min(
                                spatial_constraint(result.x)
                            )
                        )

                        report["spatial_min_margin_m"] = minimum_margin

                        if minimum_margin < -1e-7:

                            report["accepted"] = False

                            report["reason"] = (
                                "SPATIAL_CONSTRAINT_VIOLATION"
                            )

                            logs.append(report)

                            continue
                    residual = endpoint_constraints(
                        result.x
                    )

                    report["endpoint_residual"] = float(
                        np.max(np.abs(residual))
                    )

                    lengths = result.x[:n]

                    curvatures = result.x[n:]

                    candidate_groups = []

                    for index, group in enumerate(groups):

                        begin = int(run_offsets[index])

                        end = int(run_offsets[index + 1])

                        candidate_groups.append(
                            tuple(
                                DirectedArc(
                                    length_m=float(lengths[j]),
                                    curvature=float(curvatures[j]),
                                    direction=group[0].direction,
                                )
                                for j in range(begin, end)
                            )
                        )

                    candidate = validator.evaluate_arcs(
                        tuple(candidate_groups),
                        previous_metrics=(
                            best_metrics
                            if best_path is not None
                            else None
                        ),
                        require_improvement=True,
                        deadline_monotonic=deadline_monotonic,
                        max_step=DEFAULT_SAMPLE_STEP_M,
                    )

                    deadline()

                    report["accepted"] = candidate.accepted

                    report["reason"] = candidate.reason

                    if candidate.accepted:

                        best_path = candidate.path

                        best_metrics = candidate.metrics

                        accepted_changes += 1

                        report["length_m"] = (
                            best_path.length_m
                        )

                        report["steering_tv_deg"] = (
                            best_metrics[
                                "total_steering_variation_deg"
                            ]
                        )

                        report["cusp_steering_tv_deg"] = (
                            best_metrics[
                                "cusp_total_steering_variation_deg"
                            ]
                        )

                    logs.append(report)

                except DeadlineReached:

                    report["accepted"] = False

                    report["reason"] = "DEADLINE_REACHED"

                    logs.append(report)

                    raise

        except DeadlineReached:

            timed_out = True

        return finish()
