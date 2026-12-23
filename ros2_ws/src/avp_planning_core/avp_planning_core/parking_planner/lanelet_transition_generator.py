"""Sample and rank transition poses on authorized route lanelets."""
import math
from bisect import bisect_right
from shapely.geometry import Point, Polygon
from ..models.geometry import Pose2D
from ..models.transition import TransitionCandidate


def stopped(budget):
    return (budget.is_cancelled() or budget.remaining_time_sec() <= 0
            or budget.remaining_iterations() <= 0 or budget.is_exhausted())


def arc_lengths(poses):
    arc = [0.0]
    for a,b in zip(poses,poses[1:]):
        d = math.hypot(b.x-a.x,b.y-a.y)
        if d <= 0:
            raise ValueError("Duplicate reference pose")
        arc.append(arc[-1]+d)
    return arc


def pose_at(poses,arc,s):
    if s == arc[-1]:
        return poses[-1]
    i = bisect_right(arc,s)-1
    a,b = poses[i],poses[i+1]
    f = (s-arc[i])/(arc[i+1]-arc[i])
    return Pose2D(a.x+f*(b.x-a.x),a.y+f*(b.y-a.y),math.atan2(b.y-a.y,b.x-a.x))


class LaneletTransitionGenerator:
    def __init__(self,map_repository,sampling_interval_m=0.5):
        if not math.isfinite(sampling_interval_m) or sampling_interval_m <= 0:
            raise ValueError("Invalid sampling interval")
        self.repository = map_repository
        self.step = float(sampling_interval_m)

    def generate(self,request,reference_path,collision_checker,budget):
        if self.repository.get_map_context() != request.map_context:
            raise ValueError("Repository context mismatch")
        poses = reference_path.poses
        if not poses or stopped(budget):
            return ()
        allowed = set(request.resolved_mission.approach_lanelet_ids)
        layer = self.repository.get_lanelet_map().laneletLayer
        regions = []
        for lid in reference_path.lanelet_ids:
            if lid not in allowed:
                continue
            ll = layer[lid]
            polygon = Polygon([(p.x,p.y) for p in ll.leftBound] + [(p.x,p.y) for p in reversed(list(ll.rightBound))])
            if not polygon.is_valid or polygon.is_empty:
                raise ValueError("Invalid lanelet polygon")
            regions.append((lid,polygon))
        arc = arc_lengths(poses)
        goal = request.resolved_mission.goal_pose
        result = []
        n = math.ceil(arc[-1]/self.step)
        for k in range(n+1):
            if stopped(budget):
                return ()
            s = min(k*self.step,arc[-1])
            pose = pose_at(poses,arc,s)
            point = Point(pose.x,pose.y)
            ids = [lid for lid,poly in regions if poly.distance(point) <= 1e-6]
            if not ids or not collision_checker.check_pose(pose).is_valid:
                continue
            lid = ids[-1]
            angle = abs(math.remainder(goal.yaw-pose.yaw,2*math.pi))
            score = 0.2*s + math.hypot(goal.x-pose.x,goal.y-pose.y) + angle
            route_key = "-".join(map(str,reference_path.lanelet_ids))
            result.append(TransitionCandidate(f"{route_key}:{k}",pose,lid,s,score))
        if stopped(budget):
            return ()
        return tuple(sorted(result,key=lambda c:(c.priority_score,c.route_distance_m,c.candidate_id)))
