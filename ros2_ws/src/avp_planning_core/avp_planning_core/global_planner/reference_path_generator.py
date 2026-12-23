"""Geometry-only reference path generation (PP04.04)."""
import math
from bisect import bisect_right
from ..models.geometry import Pose2D
from ..models.route import ReferencePath


class ReferencePathGenerator:
    def __init__(self, sampling_interval_m=0.25):
        if not math.isfinite(sampling_interval_m) or sampling_interval_m <= 0:
            raise ValueError("Invalid sampling interval")
        self.step = float(sampling_interval_m)

    def generate(self, candidate, start_match, map_repository, check_budget=lambda: None):
        ids = candidate.route.lanelet_ids
        if ids[0] != start_match.lanelet_id:
            raise ValueError("Route start mismatch")
        layer = map_repository.get_lanelet_map().laneletLayer
        points = []
        first_length = 0.0
        tol = 1e-6
        for index, lane_id in enumerate(ids):
            check_budget()
            local = []
            for p in layer[lane_id].centerline:
                xy = (float(p.x), float(p.y))
                if not all(map(math.isfinite, xy)):
                    raise ValueError("Nonfinite centerline")
                if not local or xy != local[-1]:
                    local.append(xy)
            if len(local) < 2:
                raise ValueError("Degenerate centerline")
            if index == 0:
                first_length = sum(math.dist(a,b) for a,b in zip(local,local[1:]))
            if points:
                if math.dist(points[-1], local[0]) > tol:
                    raise ValueError("Disconnected centerlines")
                local = local[1:]
            for xy in local:
                if not points or xy != points[-1]:
                    points.append(xy)
        arc = [0.0]
        for a,b in zip(points,points[1:]):
            arc.append(arc[-1]+math.dist(a,b))
        s = start_match.longitudinal_s_m
        if not math.isfinite(s) or not 0 <= s <= first_length + tol:
            raise ValueError("Invalid start distance")
        s = min(s, first_length)
        def interpolate(t):
            i = min(bisect_right(arc,t)-1,len(points)-2)
            a,b = points[i],points[i+1]
            f = (t-arc[i])/(arc[i+1]-arc[i])
            return (a[0]+f*(b[0]-a[0]), a[1]+f*(b[1]-a[1]))
        projected = (start_match.projected_pose.x,start_match.projected_pose.y)
        if math.dist(interpolate(s),projected) > tol:
            raise ValueError("Projected start mismatch")
        length = arc[-1]-s
        if abs(length-candidate.remaining_length_m) > tol*max(1,len(ids)):
            raise ValueError("Remaining length mismatch")
        # Preserve every vertex; sample each interval without cutting corners.
        trimmed = [projected] + [p for t,p in zip(arc,points) if t>s]
        sampled = [trimmed[0]]
        for a,b in zip(trimmed,trimmed[1:]):
            d = math.dist(a,b)
            if d == 0: continue
            n = max(1,math.ceil(d/self.step))
            for k in range(1,n+1):
                check_budget()
                sampled.append(b if k==n else (a[0]+(b[0]-a[0])*k/n,a[1]+(b[1]-a[1])*k/n))
        poses = []
        for i,p in enumerate(sampled):
            if len(sampled)==1:
                yaw = start_match.projected_pose.yaw
            else:
                a,b = (p,sampled[i+1]) if i+1<len(sampled) else (sampled[i-1],p)
                yaw = math.atan2(b[1]-a[1],b[0]-a[0])
            poses.append(Pose2D(*p,yaw))
        actual = sum(math.dist(a,b) for a,b in zip(sampled,sampled[1:]))
        check_budget()
        return ReferencePath(poses=tuple(poses),lanelet_ids=ids,length_m=actual)
