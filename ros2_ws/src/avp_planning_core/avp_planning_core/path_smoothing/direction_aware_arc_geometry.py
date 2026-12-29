"""Direction-aware constant-curvature arc geometry.

Lengths are always positive.
Movement direction determines signed propagation distance.

Preserve the existing S8 forward arc implementation.
"""

from dataclasses import dataclass
import math

import numpy as np

from ..models.enums import MovementDirection
from ..models.geometry import Pose2D
from ..models.path import PathPoint, PlanningPath

from .arc_geometry import propagate


_MOVING = (
    MovementDirection.FORWARD,
    MovementDirection.REVERSE,
)

_MAX_SAMPLE_INTERVALS = 1_000_000


def _finite(value, name):

    if (
        type(value) not in (int, float)
        or not math.isfinite(value)
    ):
        raise ValueError(
            f"Invalid {name}"
        )

    return float(value)


@dataclass(frozen=True, slots=True)
class DirectedArc:
    """Constant steering curvature over positive arc length."""

    length_m: float
    curvature: float
    direction: MovementDirection

    def __post_init__(self):

        length = _finite(
            self.length_m,
            "arc length",
        )

        curvature = _finite(
            self.curvature,
            "arc curvature",
        )

        if length <= 0.0:
            raise ValueError(
                "Arc length must be positive"
            )

        if (
            type(self.direction) is not MovementDirection
            or self.direction not in _MOVING
        ):
            raise ValueError(
                "Arc requires a moving direction"
            )

        object.__setattr__(
            self,
            "length_m",
            length,
        )

        object.__setattr__(
            self,
            "curvature",
            curvature,
        )

    @property
    def signed_distance_m(self):

        return (
            self.length_m
            * int(self.direction)
        )


def _moving_path(path):

    if type(path) is not PlanningPath:
        raise TypeError(
            "Expected PlanningPath"
        )

    if len(path.points) < 2:
        raise ValueError(
            "Expected a nonzero movement path"
        )

    for point in path.points[:-1]:

        if point.direction not in _MOVING:
            raise ValueError(
                "Invalid movement direction"
            )

    return path.points


def extract_directed_arcs(path):
    """Merge adjacent arcs only if direction and curvature agree."""

    points = _moving_path(path)

    arcs = []

    for a, b in zip(
        points[:-1],
        points[1:],
    ):

        ds = (
            b.accumulated_distance_m
            - a.accumulated_distance_m
        )

        arc = DirectedArc(
            length_m=ds,
            curvature=a.curvature,
            direction=a.direction,
        )

        if (
            arcs
            and arcs[-1].direction is arc.direction
            and arcs[-1].curvature == arc.curvature
        ):

            previous = arcs[-1]

            arcs[-1] = DirectedArc(
                length_m=(
                    previous.length_m
                    + arc.length_m
                ),
                curvature=arc.curvature,
                direction=arc.direction,
            )

        else:

            arcs.append(arc)

    return tuple(arcs)


def _make_run(points, start, end):

    offset = points[start].accumulated_distance_m

    run_points = [
        PathPoint(
            pose=p.pose,
            direction=p.direction,
            curvature=p.curvature,
            accumulated_distance_m=(
                p.accumulated_distance_m
                - offset
            ),
        )
        for p in points[start:end]
    ]

    terminal = points[end]

    run_points.append(
        PathPoint(
            pose=terminal.pose,
            direction=MovementDirection.STATIONARY,
            curvature=0.0,
            accumulated_distance_m=(
                terminal.accumulated_distance_m
                - offset
            ),
        )
    )

    return PlanningPath(
        points=tuple(run_points)
    )


def split_direction_runs(path):
    """Split at exact original direction-change poses.

    Every run starts at absolute distance zero and ends
    with a stationary sentinel.
    """

    points = _moving_path(path)

    runs = []

    start = 0
    direction = points[0].direction

    for i in range(1, len(points)-1):

        if points[i].direction is direction:
            continue

        runs.append(
            _make_run(
                points,
                start,
                i,
            )
        )

        start = i
        direction = points[i].direction

    runs.append(
        _make_run(
            points,
            start,
            len(points)-1,
        )
    )

    return tuple(runs)


def merge_direction_runs(runs):
    """Merge single-direction runs with exact pose seams.

    Intermediate stationary sentinels are removed.
    Absolute arc length remains strictly increasing.
    """

    runs = tuple(runs)

    if not runs:
        raise ValueError(
            "Expected at least one direction run"
        )

    points = []

    offset = 0.0
    previous_end = None
    previous_direction = None

    for run in runs:

        current = _moving_path(run)
        direction = current[0].direction

        if any(
            p.direction is not direction
            for p in current[:-1]
        ):
            raise ValueError(
                "Expected a single-direction run"
            )

        if previous_end is not None:

            if previous_end != current[0].pose:
                raise ValueError(
                    "Nonidentical direction-run seam"
                )

            if previous_direction is direction:
                raise ValueError(
                    "Consecutive runs must change direction"
                )

        for p in current[:-1]:

            points.append(
                PathPoint(
                    pose=p.pose,
                    direction=p.direction,
                    curvature=p.curvature,
                    accumulated_distance_m=(
                        offset
                        + p.accumulated_distance_m
                    ),
                )
            )

        offset += run.length_m

        previous_end = current[-1].pose
        previous_direction = direction

    points.append(
        PathPoint(
            pose=previous_end,
            direction=MovementDirection.STATIONARY,
            curvature=0.0,
            accumulated_distance_m=offset,
        )
    )

    return PlanningPath(
        points=tuple(points)
    )


def _validated_arcs(arcs):

    arcs = tuple(arcs)

    if not arcs:
        raise ValueError(
            "Expected at least one arc"
        )

    if any(
        type(arc) is not DirectedArc
        for arc in arcs
    ):
        raise TypeError(
            "Expected DirectedArc objects"
        )

    return arcs


def directed_endpoint(start, arcs):
    """Return continuous, unwrapped numerical endpoint."""

    arcs = _validated_arcs(arcs)

    pose = np.asarray(
        start,
        dtype=float,
    ).copy()

    if (
        pose.shape != (3,)
        or not np.all(np.isfinite(pose))
    ):
        raise ValueError(
            "Expected finite [x, y, yaw]"
        )

    for arc in arcs:

        pose = propagate(
            pose,
            arc.signed_distance_m,
            arc.curvature,
        )

        if not np.all(np.isfinite(pose)):
            raise ValueError(
                "Nonfinite propagated pose"
            )

    return pose


def build_directed_path(
    start_pose,
    arcs,
    max_step=0.05,
):
    """Sample directed arcs without snapping their endpoints."""

    if type(start_pose) is not Pose2D:
        raise TypeError(
            "Expected Pose2D"
        )

    arcs = _validated_arcs(arcs)

    max_step = _finite(
        max_step,
        "max_step",
    )

    if max_step <= 0.0:
        raise ValueError(
            "max_step must be positive"
        )

    pose = np.array([
        start_pose.x,
        start_pose.y,
        start_pose.yaw,
    ], dtype=float)

    points = []
    accumulated = 0.0
    total_intervals = 0

    for arc in arcs:

        ratio = arc.length_m / max_step

        if (
            not math.isfinite(ratio)
            or ratio > _MAX_SAMPLE_INTERVALS
        ):
            raise ValueError(
                "Arc sampling limit exceeded"
            )

        count = max(
            1,
            math.ceil(ratio),
        )

        total_intervals += count

        if total_intervals > _MAX_SAMPLE_INTERVALS:
            raise ValueError(
                "Path sampling limit exceeded"
            )

        for i in range(count):

            distance = (
                arc.length_m * i / count
            )

            p = propagate(
                pose,
                distance * int(arc.direction),
                arc.curvature,
            )

            current_pose = (
                start_pose
                if not points
                else Pose2D(
                    float(p[0]),
                    float(p[1]),
                    math.remainder(
                        float(p[2]),
                        math.tau,
                    ),
                )
            )

            points.append(
                PathPoint(
                    pose=current_pose,
                    direction=arc.direction,
                    curvature=arc.curvature,
                    accumulated_distance_m=(
                        accumulated + distance
                    ),
                )
            )

        pose = propagate(
            pose,
            arc.signed_distance_m,
            arc.curvature,
        )

        accumulated += arc.length_m

    points.append(
        PathPoint(
            pose=Pose2D(
                float(pose[0]),
                float(pose[1]),
                math.remainder(
                    float(pose[2]),
                    math.tau,
                ),
            ),
            direction=MovementDirection.STATIONARY,
            curvature=0.0,
            accumulated_distance_m=accumulated,
        )
    )

    return PlanningPath(
        points=tuple(points)
    )
