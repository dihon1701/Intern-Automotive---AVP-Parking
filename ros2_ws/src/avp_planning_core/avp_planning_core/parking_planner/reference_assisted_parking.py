"""Reference-assisted forward parking connection."""

import math

from ..models.enums import ModuleStatus, MovementDirection
from ..models.path import PathPoint, PlanningPath
from ..collision.collision_geometry import polygon_to_shapely

from .analytic_expansion import AnalyticExpansion
from .analytic_hybrid_astar_planner import merge_forward_paths


class ReferenceAssistedParking:

    def __init__(self, checker):
        self.checker = checker

    def connect(
        self,
        request,
        reference_path,
        budget,
        *,
        max_reference_distance_m=7.0,
        sample_interval_m=0.5,
    ):

        cfg = request.configuration
        start = request.start_state.pose
        goal = request.resolved_mission.goal_pose

        expansion = AnalyticExpansion(self.checker)

        target = next(
            area
            for area in request.map_context.parking_areas
            if area.parking_id in
            request.resolved_mission.allowed_parking_ids
        )

        target_polygon = polygon_to_shapely(
            target.boundary
        )

        last_sample_distance = 0.0

        for index, point in enumerate(
            reference_path.points[:-1]
        ):

            distance = point.accumulated_distance_m

            if distance > max_reference_distance_m + 1e-9:
                break

            if (
                distance - last_sample_distance
                < sample_interval_m - 1e-9
            ):
                continue

            if (
                budget.is_cancelled()
                or budget.is_exhausted()
                or budget.remaining_time_sec() <= 0.5
            ):
                return None

            last_sample_distance = distance

            print(
                "Reference connection:",
                index,
                "| distance:", round(distance, 3),
                flush=True,
            )

            result = expansion.expand(
                start,
                point.pose,
                budget,
                enabled=True,
            )

            if result.status is not ModuleStatus.SUCCESS:
                continue

            connector = result.path

            try:

                suffix = self._build_suffix(
                    reference_path,
                    index,
                    connector.points[-1].pose,
                    cfg.vehicle_params,
                )

                full = merge_forward_paths(
                    connector,
                    suffix,
                )

            except (ValueError, ArithmeticError):

                continue

            if self._validate(
                request,
                full,
                target_polygon,
            ):

                if (
                    budget.is_cancelled()
                    or budget.remaining_time_sec() <= 0.0
                ):
                    return None

                print(
                    "REFERENCE ASSISTED PARKING: SUCCESS",
                    "| source:", result.source,
                    "| word:", result.word,
                    "| length:", full.length_m,
                    flush=True,
                )

                return full

        print(
            "REFERENCE ASSISTED PARKING: NO VALID PATH",
            flush=True,
        )

        return None

    def _build_suffix(
        self,
        reference,
        index,
        connector_end,
        vehicle,
    ):

        pose = connector_end
        distance = 0.0
        points = []

        for a, b in zip(
            reference.points[index:-1],
            reference.points[index + 1:],
        ):

            points.append(
                PathPoint(
                    pose=pose,
                    direction=a.direction,
                    curvature=a.curvature,
                    accumulated_distance_m=distance,
                )
            )

            ds = (
                b.accumulated_distance_m
                - a.accumulated_distance_m
            )

            steering = math.atan(
                vehicle.wheel_base * a.curvature
            )

            pose = self.checker.kinematics.propagate(
                pose,
                ds,
                steering,
            )

            distance += ds

        terminal = reference.points[-1]

        points.append(
            PathPoint(
                pose=pose,
                direction=terminal.direction,
                curvature=terminal.curvature,
                accumulated_distance_m=distance,
            )
        )

        return PlanningPath(tuple(points))

    def _validate(
        self,
        request,
        path,
        target_polygon,
    ):

        cfg = request.configuration
        goal = request.resolved_mission.goal_pose

        if path.points[0].pose != request.start_state.pose:
            return False

        if any(
            p.direction is not MovementDirection.FORWARD
            for p in path.points[:-1]
        ):
            return False

        if (
            path.points[-1].direction
            is not MovementDirection.STATIONARY
        ):
            return False

        final = path.points[-1].pose

        position_error = math.hypot(
            final.x - goal.x,
            final.y - goal.y,
        )

        yaw_error = abs(
            math.remainder(
                final.yaw - goal.yaw,
                math.tau,
            )
        )

        if (
            position_error
            > cfg.constraints.goal_position_tolerance_m
            or yaw_error
            > cfg.constraints.goal_yaw_tolerance_rad
        ):
            return False

        if not target_polygon.covers(
            self.checker.geometry.footprint_polygon(final)
        ):
            return False

        return self.checker.check_path(path).is_valid
