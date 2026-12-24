"""Constant-curvature arc geometry."""

import math
import numpy as np

from ..models.geometry import Pose2D
from ..models.enums import MovementDirection
from ..models.path import PathPoint, PlanningPath


def extract_arcs(path):

    lengths = []
    curvatures = []

    for a, b in zip(path.points[:-1], path.points[1:]):

        ds = (
            b.accumulated_distance_m
            - a.accumulated_distance_m
        )

        k = a.curvature

        if ds <= 0 or a.direction is not MovementDirection.FORWARD:
            raise ValueError("Invalid forward baseline")

        if curvatures and abs(k-curvatures[-1]) <= 1e-12:
            lengths[-1] += ds
        else:
            lengths.append(ds)
            curvatures.append(k)

    return (
        np.asarray(lengths, dtype=float),
        np.asarray(curvatures, dtype=float),
    )


def propagate(pose, length, curvature):

    x, y, yaw = pose

    half = curvature * length / 2.0
    travel = length * np.sinc(half / np.pi)

    return np.array([
        x + travel * math.cos(yaw + half),
        y + travel * math.sin(yaw + half),
        yaw + curvature * length,
    ])


def endpoint(start, lengths, curvatures):

    pose = start.copy()

    for length, curvature in zip(lengths, curvatures):
        pose = propagate(pose, length, curvature)

    return pose


def build_path(start_pose, lengths, curvatures, max_step=0.05):

    pose = np.array([
        start_pose.x,
        start_pose.y,
        start_pose.yaw,
    ])

    accumulated = 0.0
    points = []

    for length, curvature in zip(lengths, curvatures):

        count = max(1, math.ceil(length / max_step))
        step = length / count

        for i in range(count):

            d = i * step
            p = propagate(pose, d, curvature)

            current_pose = (
                start_pose
                if not points
                else Pose2D(
                    float(p[0]),
                    float(p[1]),
                    math.remainder(float(p[2]), math.tau),
                )
            )

            points.append(PathPoint(
                pose=current_pose,
                direction=MovementDirection.FORWARD,
                curvature=float(curvature),
                accumulated_distance_m=float(accumulated+d),
            ))

        pose = propagate(pose, length, curvature)
        accumulated += length

    points.append(PathPoint(
        pose=Pose2D(
            float(pose[0]),
            float(pose[1]),
            math.remainder(float(pose[2]), math.tau),
        ),
        direction=MovementDirection.STATIONARY,
        curvature=0.0,
        accumulated_distance_m=float(accumulated),
    ))

    return PlanningPath(points=tuple(points))
