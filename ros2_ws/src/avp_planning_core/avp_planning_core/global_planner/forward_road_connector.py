"""Forward analytic road connection for straight reference routes."""

import math
import time

from shapely.geometry import Polygon
from shapely.ops import unary_union

from ..models.enums import (
    ModuleStatus,
    MovementDirection,
)
from ..planning.search_result import SearchResult
from ..parking_planner.analytic_expansion import AnalyticExpansion
from ..parking_planner.lanelet_transition_generator import (
    arc_lengths,
    pose_at,
    stopped,
)


class ForwardRoadConnector:

    def __init__(self, repository, checker):
        self.repository = repository
        self.checker = checker
        self.expansion = AnalyticExpansion(checker)

    def plan(self, request, reference, transition, budget):

        began = time.monotonic()

        def result(status, reason="", path=None):
            return SearchResult(
                status,
                path,
                0,
                time.monotonic() - began,
                reason,
            )

        def interrupted():
            if budget.is_cancelled():
                return result(
                    ModuleStatus.CANCELLED,
                    "Road connection cancelled",
                )

            if stopped(budget):
                return result(
                    ModuleStatus.TIMED_OUT,
                    "Shared budget exhausted",
                )

            return None

        def fail(reason):
            return result(ModuleStatus.FAILURE, reason)

        stop = interrupted()
        if stop is not None:
            return stop

        start = request.start_state.pose
        target = transition.pose
        poses = reference.poses
        tol = 1e-6

        if not poses:
            return fail("Empty reference path")

        if (
            transition.lanelet_id not in reference.lanelet_ids
            or transition.lanelet_id not in
                request.resolved_mission.approach_lanelet_ids
        ):
            return fail("Transition lanelet not authorized")

        # Validate transition membership in the reference.
        arc = arc_lengths(poses)
        s = transition.route_distance_m

        if not 0.0 < s <= arc[-1]:
            return fail("Connector requires a downstream transition")

        expected = pose_at(poses, arc, s)

        if (
            math.hypot(
                expected.x-target.x,
                expected.y-target.y,
            ) > tol
            or abs(math.remainder(
                expected.yaw-target.yaw, math.tau
            )) > tol
        ):
            return fail("Transition inconsistent with reference")

        ref_yaw = poses[0].yaw
        cx = math.cos(ref_yaw)
        cy = math.sin(ref_yaw)

        # This implementation is intentionally restricted
        # to straight, same-direction reference routes.
        for pose in poses:

            dx = pose.x - poses[0].x
            dy = pose.y - poses[0].y

            lateral = -dx*cy + dy*cx

            if (
                abs(lateral) > tol
                or abs(math.remainder(
                    pose.yaw-ref_yaw, math.tau
                )) > tol
            ):
                return fail("Curved reference connector unsupported")

        # Construct the authorized route corridor.
        layer = self.repository.get_lanelet_map().laneletLayer

        polygons = []

        for lane_id in reference.lanelet_ids:

            stop = interrupted()
            if stop is not None:
                return stop

            lane = layer[lane_id]

            polygon = Polygon(
                [(p.x, p.y) for p in lane.leftBound]
                + [
                    (p.x, p.y)
                    for p in reversed(list(lane.rightBound))
                ]
            )

            if polygon.is_empty or not polygon.is_valid:
                return fail("Invalid route corridor polygon")

            polygons.append(polygon)

        corridor = unary_union(polygons)

        if corridor.is_empty or not corridor.is_valid:
            return fail("Invalid route corridor")

        # Reuse the existing certified forward analytic expansion.
        shot = self.expansion.expand(
            start,
            target,
            budget,
            enabled=True,
        )

        if shot.status is not ModuleStatus.SUCCESS:
            return result(shot.status, shot.reason)

        path = shot.path

        if (
            path is None
            or len(path.points) < 2
            or path.points[0].pose != start
        ):
            return fail("Invalid connector path")

        if (
            path.points[-1].direction
            is not MovementDirection.STATIONARY
        ):
            return fail("Invalid connector terminal direction")

        vehicle = request.configuration.vehicle_params

        max_curvature = (
            math.tan(vehicle.max_steer_angle)
            / vehicle.wheel_base
        )

        clearances = []
        radii = []

        # Check the actual vehicle footprint against
        # the route's lanelet corridor.
        for point in path.points:

            stop = interrupted()
            if stop is not None:
                return stop

            footprint = self.checker.geometry.footprint_polygon(
                point.pose
            )

            if not corridor.covers(footprint):
                return fail("Connector footprint outside route corridor")

            clearance = footprint.distance(
                corridor.boundary
            )

            min_x, min_y, max_x, max_y = footprint.bounds

            radius = math.hypot(
                max(
                    abs(min_x-point.pose.x),
                    abs(max_x-point.pose.x),
                ),
                max(
                    abs(min_y-point.pose.y),
                    abs(max_y-point.pose.y),
                ),
            )

            clearances.append(clearance)
            radii.append(radius)

        for i, (a, b) in enumerate(
            zip(path.points, path.points[1:])
        ):

            if a.direction is not MovementDirection.FORWARD:
                return fail("Non-forward connector")

            ds = (
                b.accumulated_distance_m
                - a.accumulated_distance_m
            )

            if ds <= 0.0:
                return fail("Invalid connector distance")

            k = abs(a.curvature)

            if k > max_curvature + 1e-9:
                return fail("Connector curvature exceeded")

            # Require forward progress along the route direction,
            # including intermediate headings.
            for point in (a, b):

                heading_error = abs(math.remainder(
                    point.pose.yaw-ref_yaw,
                    math.tau,
                ))

                if heading_error + k*ds/2 >= math.pi/2:
                    return fail("Connector opposes route direction")

            # Conservative bound on footprint displacement
            # between adjacent path samples.
            radius = max(radii[i], radii[i+1])

            displacement_bound = (
                0.5 * ds * (1.0 + radius*k)
            )

            if min(
                clearances[i],
                clearances[i+1],
            ) <= displacement_bound:
                return fail(
                    "Insufficient swept corridor clearance"
                )

        stop = interrupted()
        if stop is not None:
            return stop

        if not self.checker.check_path(path).is_valid:
            return fail("Connector collision validation failed")

        stop = interrupted()
        if stop is not None:
            return stop

        print(
            "Forward road connection:",
            shot.source,
            shot.word,
            "| length:", round(path.length_m, 6),
            "| points:", len(path.points),
            flush=True,
        )

        return result(
            ModuleStatus.SUCCESS,
            path=path,
        )
