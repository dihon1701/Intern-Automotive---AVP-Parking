"""Sampled footprint constraints for directed arc optimization."""

import math

import numpy as np

from ..models.geometry import Pose2D

from ..collision.continuous_collision_checker import (
    ContinuousCollisionChecker,
)

from .arc_geometry import propagate


class DirectionAwareSpatialConstraints:

    """Fixed-size spatial inequalities for SLSQP.

    Sampling is not continuous-path certification.
    Every selected path must still pass the existing validator.
    """

    def __init__(
        self,
        request,
        runs,
        groups,
        *,
        length_upper_ratio,
        sample_step_m=0.50,
        clearance_m=0.01,
        deadline=None,
    ):

        if (
            not math.isfinite(sample_step_m)
            or sample_step_m <= 0.0
        ):

            raise ValueError("Invalid spatial sample step")

        if (
            not math.isfinite(clearance_m)
            or clearance_m <= 0.0
        ):

            raise ValueError("Invalid clearance margin")

        if (
            not math.isfinite(length_upper_ratio)
            or length_upper_ratio < 1.0
        ):

            raise ValueError("Invalid arc upper ratio")

        if not groups or len(runs) != len(groups):

            raise ValueError("Invalid direction groups")

        self._deadline = (
            deadline if deadline is not None
            else lambda: None
        )

        self._deadline()

        checker = ContinuousCollisionChecker(
            request
        )

        self.geometry = checker.geometry

        self.region = self.geometry.drivable_region

        self.boundary = self.region.boundary

        self.obstacles = tuple(
            self.geometry.obstacle_polygons
        )

        self.clearance_m = clearance_m

        self.sample_step_m = sample_step_m

        self.groups = tuple(
            tuple(group)
            for group in groups
        )

        self.starts = tuple(
            np.asarray(
                [
                    run.points[0].pose.x,
                    run.points[0].pose.y,
                    run.points[0].pose.yaw,
                ],
                dtype=float,
            )
            for run in runs
        )

        self.fractions = []

        self.arc_count = 0

        self.sample_count = len(self.groups)

        for run, group in zip(runs, self.groups):

            if not group:

                raise ValueError("Empty direction run")

            direction = run.points[0].direction

            for arc in group:

                if arc.direction is not direction:

                    raise ValueError(
                        "Spatial arc direction mismatch"
                    )

            group_fractions = []

            for arc in group:

                upper_length = (
                    arc.length_m * length_upper_ratio
                )

                intervals = max(
                    1,
                    math.ceil(
                        upper_length / sample_step_m
                    ),
                )

                if intervals > 2000:

                    raise ValueError(
                        "Spatial sample limit exceeded"
                    )

                fractions = np.linspace(
                    0.0,
                    1.0,
                    intervals + 1,
                )[1:]

                group_fractions.append(fractions)

                self.sample_count += intervals

                self.arc_count += 1

            self.fractions.append(
                tuple(group_fractions)
            )

        self.constraint_count = (
            self.sample_count
            * (1 + len(self.obstacles))
        )

        self._last_z = None

        self._last_values = None

    def pose_margins(self, pose):

        self._deadline()

        footprint = (
            self.geometry.footprint_polygon(pose)
        )

        if self.region.covers(footprint):

            region_margin = footprint.distance(
                self.boundary
            )

        else:

            outside_area = footprint.difference(
                self.region
            ).area

            region_margin = -math.sqrt(
                max(0.0, outside_area)
            )

        values = [
            region_margin - self.clearance_m
        ]

        for _, obstacle in self.obstacles:

            if footprint.intersects(obstacle):

                overlap = footprint.intersection(
                    obstacle
                ).area

                obstacle_margin = -math.sqrt(
                    max(0.0, overlap)
                )

            else:

                obstacle_margin = footprint.distance(
                    obstacle
                )

            values.append(
                obstacle_margin
                - self.clearance_m
            )

        return np.asarray(
            values,
            dtype=float,
        )

    def _array_pose_margins(self, pose):

        return self.pose_margins(
            Pose2D(
                x=float(pose[0]),
                y=float(pose[1]),
                yaw=float(pose[2]),
            )
        )

    def __call__(self, z):

        self._deadline()

        z = np.asarray(z, dtype=float)

        n = self.arc_count

        if z.shape != (2 * n,):

            raise ValueError(
                "Spatial optimizer vector size mismatch"
            )

        if not np.all(np.isfinite(z)):

            raise ValueError(
                "Nonfinite spatial optimizer vector"
            )

        if np.any(z[:n] <= 0.0):

            raise ValueError(
                "Nonpositive spatial arc length"
            )

        if (
            self._last_z is not None
            and np.array_equal(z, self._last_z)
        ):

            return self._last_values.copy()

        values = []

        index = 0

        for group, start, fractions in zip(
            self.groups,
            self.starts,
            self.fractions,
        ):

            pose = start.copy()

            values.extend(
                self._array_pose_margins(pose)
            )

            for arc, arc_fractions in zip(
                group,
                fractions,
            ):

                self._deadline()

                length = float(z[index])

                curvature = float(z[n + index])

                signed = (
                    float(arc.direction.value)
                    * length
                )

                # All poses are evaluated from the start
                # of this constant-curvature arc.
                for fraction in arc_fractions:

                    sample = propagate(
                        pose,
                        signed * float(fraction),
                        curvature,
                    )

                    values.extend(
                        self._array_pose_margins(sample)
                    )

                pose = propagate(
                    pose,
                    signed,
                    curvature,
                )

                index += 1

        result = np.asarray(
            values,
            dtype=float,
        )

        if len(result) != self.constraint_count:

            raise RuntimeError(
                "Spatial constraint count changed"
            )

        if not np.all(np.isfinite(result)):

            raise RuntimeError(
                "Invalid spatial constraint result"
            )

        self._last_z = z.copy()

        self._last_values = result.copy()

        return result
