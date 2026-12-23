"""Six canonical forward-only Dubins words, with bicycle endpoint screening.

Angles/lengths in the normalized equations are in unit-turning-radius
coordinates. A positive segment distance always means forward motion.
"""
from dataclasses import dataclass
import math

from ..kinematics.kinematic_bicycle import KinematicBicycle
from ..models.enums import MovementDirection
from ..models.geometry import Pose2D
from ..models.path import PathPoint, PlanningPath
from .reeds_shepp_solver import (
    ReedsSheppCandidate, ReedsSheppSegment, POSITION_EPS_M, YAW_EPS_RAD,
)

WORDS = ("LSL", "RSR", "LSR", "RSL", "RLR", "LRL")
_EPS = 1e-10


def _mod(a):
    a = a % math.tau
    return 0.0 if min(a, math.tau-a) <= 1e-12 else a


def _root(p2):
    return math.sqrt(max(0., p2)) if p2 >= -_EPS else None


def _words(a, b, d):
    sa, sb = math.sin(a), math.sin(b)
    ca, cb = math.cos(a), math.cos(b)
    cab = math.cos(a-b)
    # CSC solutions from external (same turn) and internal tangents.
    p = _root(2+d*d-2*cab+2*d*(sa-sb))
    if p is not None:
        t0 = math.atan2(cb-ca, d+sa-sb)
        yield "LSL", (_mod(-a+t0), p, _mod(b-t0))
    p = _root(2+d*d-2*cab+2*d*(sb-sa))
    if p is not None:
        t0 = math.atan2(ca-cb, d-sa+sb)
        yield "RSR", (_mod(a-t0), p, _mod(-b+t0))
    p = _root(-2+d*d+2*cab+2*d*(sa+sb))
    if p is not None:
        t0 = math.atan2(-ca-cb,d+sa+sb)-math.atan2(-2.,p)
        yield "LSR", (_mod(-a+t0),p,_mod(-b+t0))
    p = _root(-2+d*d+2*cab-2*d*(sa+sb))
    if p is not None:
        t0 = math.atan2(ca+cb,d-sa-sb)-math.atan2(2.,p)
        yield "RSL", (_mod(a-t0),p,_mod(b-t0))
    # CCC solutions: canonical middle turn >= pi.
    v=(6-d*d+2*cab+2*d*(sa-sb))/8
    if abs(v)<=1+_EPS:
        p=_mod(math.tau-math.acos(max(-1.,min(1.,v))))
        t=_mod(a-math.atan2(ca-cb,d-sa+sb)+p/2)
        yield "RLR",(t,p,_mod(a-b-t+p))
    v=(6-d*d+2*cab+2*d*(sb-sa))/8
    if abs(v)<=1+_EPS:
        p=_mod(math.tau-math.acos(max(-1.,min(1.,v))))
        t=_mod(-a-math.atan2(ca-cb,d+sa-sb)+p/2)
        yield "LRL",(t,p,_mod(b-a-t+p))


@dataclass(frozen=True, slots=True)
class DubinsSolver:
    kinematics: KinematicBicycle

    def __post_init__(self):
        if type(self.kinematics) is not KinematicBicycle:
            raise TypeError("Expected KinematicBicycle")

    @property
    def radius_m(self):
        return self.kinematics.vehicle_params.min_turning_radius

    def _build(self,start,goal,word,normalized):
        params=self.kinematics.vehicle_params
        segments=tuple(ReedsSheppSegment(k,v*self.radius_m)
                       for k,v in zip(word,normalized) if v>1e-12)
        pose=start
        distance=0.
        points=[]
        for s in segments:
            steer={"L":params.max_steer_angle,"S":0.,"R":-params.max_steer_angle}[s.kind]
            nxt=distance+s.signed_distance_m
            if not math.isfinite(nxt) or nxt<=distance:
                return None
            points.append(PathPoint(pose,MovementDirection.FORWARD,
                                    math.tan(steer)/params.wheel_base,distance))
            pose=self.kinematics.propagate(pose,s.signed_distance_m,steer)
            distance=nxt
        pe=math.hypot(pose.x-goal.x,pose.y-goal.y)
        ye=abs(math.remainder(pose.yaw-goal.yaw,math.tau))
        if pe>POSITION_EPS_M or ye>YAW_EPS_RAD:
            return None
        points.append(PathPoint(pose,MovementDirection.STATIONARY,0.,distance))
        family="ZERO" if not word else ("CSC" if word[1]=="S" else "CCC")
        return ReedsSheppCandidate(family,word,segments,PlanningPath(tuple(points)),pe,ye)

    def generate_candidates(self,start_pose:Pose2D,goal_pose:Pose2D):
        if type(start_pose) is not Pose2D or type(goal_pose) is not Pose2D:
            raise TypeError("Expected Pose2D inputs")
        if start_pose==goal_pose:
            return (self._build(start_pose,goal_pose,"",()),)
        dx=(goal_pose.x-start_pose.x)/self.radius_m
        dy=(goal_pose.y-start_pose.y)/self.radius_m
        d=math.hypot(dx,dy)
        if not math.isfinite(d) or not math.isfinite(d*d):
            raise ValueError("Nonfinite normalized separation")
        theta=math.atan2(dy,dx)
        a=_mod(start_pose.yaw-theta)
        b=_mod(goal_pose.yaw-theta)
        candidates=[]
        for word,vals in _words(a,b,d):
            if not all(math.isfinite(v) and v>=0 for v in vals):
                continue
            c=self._build(start_pose,goal_pose,word,vals)
            if c is not None:
                candidates.append(c)
        return tuple(sorted(candidates,key=lambda c:(c.length_m,c.word)))

    def shortest(self,start_pose,goal_pose):
        candidates=self.generate_candidates(start_pose,goal_pose)
        return candidates[0] if candidates else None
