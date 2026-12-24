"""Forward straight-reference road planner; no collision certification."""
import math
import time
from ..models.enums import ModuleStatus, MovementDirection
from ..models.path import PathPoint, PlanningPath
from ..planning.search_result import SearchResult
from ..parking_planner.lanelet_transition_generator import arc_lengths, pose_at, stopped


class ReferenceRoadPathPlanner:
    def plan(self,request,reference_path,transition,budget):
        began = time.monotonic()
        def result(status,reason="",path=None):
            return SearchResult(status,path,0,time.monotonic()-began,reason)
        def interrupted():
            if budget.is_cancelled():
                return result(ModuleStatus.CANCELLED,"Request cancelled")
            if stopped(budget):
                return result(ModuleStatus.TIMED_OUT,"Shared budget exhausted")
            return None
        def fail(reason):
            return result(ModuleStatus.FAILURE,reason)
        stop = interrupted()
        if stop is not None:
            return stop
        poses = reference_path.poses
        if not poses:
            return fail("Empty reference path")
        if transition.lanelet_id not in reference_path.lanelet_ids or transition.lanelet_id not in request.resolved_mission.approach_lanelet_ids:
            return fail("Transition lanelet not authorized")
        start = request.start_state.pose
        end = transition.pose
        tol = 1e-6
        def same(a,b):
            return math.hypot(a.x-b.x,a.y-b.y) <= tol and abs(math.remainder(a.yaw-b.yaw,2*math.pi)) <= tol
        if not same(start,poses[0]):
            return fail("Off-centerline or heading connection deferred to PP05")
        try:
            arc = arc_lengths(poses)
            s = transition.route_distance_m
            if not 0 <= s <= arc[-1]:
                return fail("Transition distance outside reference")
            if not same(end,pose_at(poses,arc,s)):
                return fail("Transition pose inconsistent with reference")
            if s == 0:
                if not same(start, end):
                    return fail("Zero-length transition differs from actual start")
                return result(ModuleStatus.SUCCESS,path=PlanningPath((PathPoint(start,MovementDirection.STATIONARY,0.0,0.0),)))
            selected = [start] + [p for t,p in zip(arc[1:],poses[1:]) if t < s] + [end]
            points = []
            distance = 0.0
            for a,b in zip(selected,selected[1:]):
                stop = interrupted()
                if stop is not None:
                    return stop
                dx,dy = b.x-a.x,b.y-a.y
                d = math.hypot(dx,dy)
                if d <= 0:
                    return fail("Degenerate road segment")
                if abs(math.remainder(b.yaw-a.yaw,2*math.pi)) > tol or math.hypot(dx-d*math.cos(a.yaw),dy-d*math.sin(a.yaw)) > tol or dx*math.cos(a.yaw)+dy*math.sin(a.yaw) <= 0:
                    return fail("Nonstraight or nonforward segment deferred to PP05")
                points.append(PathPoint(a,MovementDirection.FORWARD,0.0,distance))
                distance += d
            points.append(PathPoint(end,MovementDirection.STATIONARY,0.0,distance))
            stop = interrupted()
            if stop is not None:
                return stop
            return result(ModuleStatus.SUCCESS,path=PlanningPath(tuple(points)))
        except (ValueError,TypeError) as exc:
            return fail(str(exc))
