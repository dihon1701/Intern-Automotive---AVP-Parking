"""Reeds--Shepp geometric candidate generation for the AVP PoC.

Mathematical reference: Reeds & Shepp, Pacific J. Math. 145 (1990), 367-393,
section 8; corrected equation conventions cross-checked against OMPL
ReedsSheppStateSpace.cpp (https://ompl.kavrakilab.org/ReedsSheppStateSpace_8cpp_source.html).
This implementation enumerates the canonical shortest-path families and
their symmetries, retains all valid candidates, and reconstructs them using
AVP's own exact rear-axle bicycle model. No obstacle/policy certification.
"""
from dataclasses import dataclass
import math

from ..kinematics.kinematic_bicycle import KinematicBicycle
from ..models.enums import MovementDirection
from ..models.geometry import Pose2D
from ..models.path import PathPoint, PlanningPath

_EPS = 1e-10
_HALF_PI = math.pi / 2
POSITION_EPS_M = 1e-6
YAW_EPS_RAD = 1e-7
FAMILIES = ("CSC", "CCC", "CCCC", "CCSC", "CSCC", "CCSCC")


def _angle(a):
    return math.remainder(a, math.tau)


def _polar(x, y):
    return math.hypot(x, y), math.atan2(y, x)


def _unit(a):
    return max(-1., min(1., a))


def _nonneg(*values):
    return all(v >= -_EPS for v in values)


def _lsl(x, y, h):
    # 8.1: L+ S+ L+
    u, t = _polar(x-math.sin(h), y-1+math.cos(h))
    v = _angle(h-t)
    if _nonneg(t, v):
        return t, u, v


def _lsr(x, y, h):
    # 8.2: L+ S+ R+
    r, alpha = _polar(x+math.sin(h), y-1-math.cos(h))
    if r < 2-_EPS:
        return None
    u = math.sqrt(max(0., (r-2)*(r+2)))
    t = _angle(alpha+math.atan2(2., u))
    v = _angle(t-h)
    if _nonneg(t, v):
        return t, u, v


def _lrl(x, y, h):
    # 8.3/8.4: L+ R- L(+/-); inverse symmetry adds the other cusp case.
    r, alpha = _polar(x-math.sin(h), y-1+math.cos(h))
    if r > 4+_EPS:
        return None
    u = -2*math.asin(_unit(r/4))
    t = _angle(alpha+u/2+math.pi)
    v = _angle(h-t+u)
    if _nonneg(t, -u):
        return t, u, v


def _outer_turns(a, b, dx, dy, h):
    # Solve the endpoint heading/translation for the outer arcs (8.7/8.8).
    d = _angle(a-b)
    s = math.sin(a)-math.sin(d)
    c = math.cos(a)-math.cos(d)-1.
    phase = math.atan2(dy*s-dx*c, dx*s+dy*c)
    if 3+2*(math.cos(d)-math.cos(a)-math.cos(b)) < 0:
        phase += math.pi
    t = _angle(phase)
    return t, _angle(t-a+b-h)


def _lrlr_opposite(x, y, h):
    # 8.7: L+ R+ L- R-
    dx, dy = x+math.sin(h), y-1-math.cos(h)
    z = (2+math.hypot(dx, dy))/4
    if z > 1+_EPS:
        return None
    a = math.acos(_unit(z))
    t, v = _outer_turns(a, -a, dx, dy, h)
    if _nonneg(t, -v):
        return t, a, -a, v


def _lrlr_equal(x, y, h):
    # 8.8: L+ R- L- R+
    dx, dy = x+math.sin(h), y-1-math.cos(h)
    z = (20-dx*dx-dy*dy)/16
    if not -_EPS <= z <= 1+_EPS:
        return None
    a = -math.acos(max(0., min(1., z)))
    t, v = _outer_turns(a, a, dx, dy, h)
    if _nonneg(t, v):
        return t, a, a, v


def _lrsl(x, y, h):
    # 8.9: L+ R-(pi/2) S- L-
    r, alpha = _polar(x-math.sin(h), y-1+math.cos(h))
    if r < 2-_EPS:
        return None
    d = math.sqrt(max(0., (r-2)*(r+2)))
    u = 2-d
    t = _angle(alpha+math.atan2(d, -2.))
    v = _angle(h-t-_HALF_PI)
    if _nonneg(t, -u, -v):
        return t, -_HALF_PI, u, v


def _lrsr(x, y, h):
    # 8.10: L+ R-(pi/2) S- R-
    r, t = _polar(1+math.cos(h)-y, x+math.sin(h))
    u = 2-r
    v = _angle(t+_HALF_PI-h)
    if _nonneg(t, -u, -v):
        return t, -_HALF_PI, u, v


def _lrslr(x, y, h):
    # 8.11: L+ R-(pi/2) S- L-(pi/2) R+
    dx, dy = x+math.sin(h), y-1-math.cos(h)
    r = math.hypot(dx, dy)
    if r < 2-_EPS:
        return None
    u = 4-math.sqrt(max(0., (r-2)*(r+2)))
    if not _nonneg(-u):
        return None
    d = 4-u
    t = _angle(math.atan2(d*dx-2*dy, -2*dx-d*dy))
    v = _angle(t-h)
    if _nonneg(t, v):
        return t, -_HALF_PI, u, -_HALF_PI, v


# Each reduced formula is expanded by reflection and signed time symmetry.
# The inverse endpoint problem supplies the reverse-order CCC and CSCC forms.
_BASE = (
    ("CSC", "LSL", _lsl, False),
    ("CSC", "LSR", _lsr, False),
    ("CCC", "LRL", _lrl, True),
    ("CCCC", "LRLR", _lrlr_opposite, False),
    ("CCCC", "LRLR", _lrlr_equal, False),
    ("CCSC", "LRSL", _lrsl, True),
    ("CCSC", "LRSR", _lrsr, True),
    ("CCSCC", "LRSLR", _lrslr, False),
)
_MIRROR = str.maketrans("LR", "RL")


def _symmetric_words(x, y, h):
    for family, word, formula, inverse in _BASE:
        for backward in ((False, True) if inverse else (False,)):
            # In the goal frame, the original start has this inverse pose.
            if backward:
                c, s = math.cos(h), math.sin(h)
                px, py, ph = -c*x-s*y, s*x-c*y, -h
            else:
                px, py, ph = x, y, h
            for time_sign in (1, -1):
                for mirror_sign in (1, -1):
                    args = formula(time_sign*px, mirror_sign*py,
                                   _angle(time_sign*mirror_sign*ph))
                    if args is None:
                        continue
                    letters = word.translate(_MIRROR) if mirror_sign < 0 else word
                    values = tuple(time_sign*a for a in args)
                    group = family
                    if backward:
                        letters = letters[::-1]
                        values = tuple(-a for a in reversed(values))
                        if family == "CCSC":
                            group = "CSCC"
                    yield group, letters, values


@dataclass(frozen=True, slots=True)
class ReedsSheppSegment:
    kind: str
    signed_distance_m: float

    def __post_init__(self):
        if self.kind not in ("L", "S", "R"):
            raise ValueError("Invalid segment kind")
        if (type(self.signed_distance_m) not in (float, int)
                or not math.isfinite(self.signed_distance_m)
                or self.signed_distance_m == 0):
            raise ValueError("Segment distance must be finite and nonzero")

    @property
    def direction(self):
        return (MovementDirection.FORWARD if self.signed_distance_m > 0
                else MovementDirection.REVERSE)


@dataclass(frozen=True, slots=True)
class ReedsSheppCandidate:
    family: str
    word: str
    segments: tuple[ReedsSheppSegment, ...]
    path: PlanningPath
    position_error_m: float
    yaw_error_rad: float

    @property
    def length_m(self):
        return self.path.length_m

    @property
    def forward_only(self):
        return all(s.signed_distance_m > 0 for s in self.segments)

    @property
    def reverse_length_m(self):
        return sum(-s.signed_distance_m for s in self.segments if s.signed_distance_m < 0)

    @property
    def cusp_count(self):
        return sum(a.direction is not b.direction for a,b in zip(self.segments,self.segments[1:]))


@dataclass(frozen=True, slots=True)
class ReedsSheppSolver:
    kinematics: KinematicBicycle

    def __post_init__(self):
        if type(self.kinematics) is not KinematicBicycle:
            raise TypeError("Expected KinematicBicycle")

    @property
    def radius_m(self):
        v = self.kinematics.vehicle_params
        return v.wheel_base / math.tan(v.max_steer_angle)

    def steering(self, kind):
        if kind not in ("L", "S", "R"):
            raise ValueError("Unknown segment kind")
        return {"L":1, "S":0, "R":-1}[kind]*self.kinematics.vehicle_params.max_steer_angle

    def _build(self, start, goal, family, word, values):
        # Drop only exact zero intervals; never replace the computed end with goal.
        segments = tuple(ReedsSheppSegment(k, a*self.radius_m)
                         for k,a in zip(word, values) if a*self.radius_m != 0.)
        pts = []
        pos = start
        distance = 0.
        for seg in segments:
            ds = seg.signed_distance_m
            angle = self.steering(seg.kind)
            kappa = math.tan(angle)/self.kinematics.vehicle_params.wheel_base
            # Omit no nonzero segment merely for a preferred direction.
            # Cumulative arc length must remain strictly increasing.
            new_distance = distance + abs(ds)
            if new_distance <= distance or not math.isfinite(new_distance):
                return None
            pts.append(PathPoint(pos, seg.direction, kappa, distance))
            pos = self.kinematics.propagate(pos, ds, angle)
            distance = new_distance
        pe = math.hypot(pos.x-goal.x, pos.y-goal.y)
        ye = abs(_angle(pos.yaw-goal.yaw))
        if pe > POSITION_EPS_M or ye > YAW_EPS_RAD:
            return None
        pts.append(PathPoint(pos, MovementDirection.STATIONARY, 0., distance))
        return ReedsSheppCandidate(family, word, segments, PlanningPath(tuple(pts)), pe, ye)

    def generate_candidates(self, start_pose: Pose2D, goal_pose: Pose2D):
        """Return endpoint-verified canonical RS candidates, sorted by arc length.

        Empty tuple means no numerically verified candidate. Does not imply
        infeasibility, enforce FORWARD_ONLY, or certify collision freedom.
        """
        if type(start_pose) is not Pose2D or type(goal_pose) is not Pose2D:
            raise TypeError("Expected Pose2D inputs")
        if start_pose == goal_pose:
            return (self._build(start_pose,goal_pose,"ZERO","",()),)
        r = self.radius_m
        dx, dy = (goal_pose.x-start_pose.x)/r, (goal_pose.y-start_pose.y)/r
        c,s = math.cos(start_pose.yaw), math.sin(start_pose.yaw)
        x,y = c*dx+s*dy,-s*dx+c*dy
        h = _angle(goal_pose.yaw-start_pose.yaw)
        if not all(math.isfinite(a) for a in (x,y,h)):
            raise ValueError("Nonfinite normalized endpoint")
        candidates = []
        seen = set()
        for family,word,values in _symmetric_words(x,y,h):
            # Floating-point trigonometric boundary residuals can introduce tiny
            # phantom segments; remove only <= 1e-12 normalized units, and
            # verify the resulting actual endpoint independently.
            values = tuple(0. if abs(a)<=1e-12 else a for a in values)
            if not all(math.isfinite(a) for a in values):
                continue
            candidate = self._build(start_pose,goal_pose,family,word,values)
            if candidate is None:
                continue
            # Keep different family labels even for degenerate words.
            key = (family, tuple((seg.kind, round(seg.signed_distance_m,12)) for seg in candidate.segments))
            if key not in seen:
                candidates.append(candidate)
                seen.add(key)
        return tuple(sorted(candidates,key=lambda p:(p.length_m,p.family,p.word,
                      tuple(s.signed_distance_m for s in p.segments))))

    def shortest(self, start_pose, goal_pose):
        candidates = self.generate_candidates(start_pose,goal_pose)
        return candidates[0] if candidates else None

    def sample_path(self, candidate: ReedsSheppCandidate, step_m: float):
        """Dense PlanningPath with exact cusp/boundary points and outgoing labels."""
        if type(candidate) is not ReedsSheppCandidate:
            raise TypeError("Expected ReedsSheppCandidate")
        if type(step_m) not in (float,int) or not math.isfinite(step_m) or step_m <= 0:
            raise ValueError("Invalid sampling step")
        if not candidate.segments:
            return candidate.path
        points = []
        base = candidate.path.points
        for i, seg in enumerate(candidate.segments):
            a,b = base[i],base[i+1]
            n = max(1,math.ceil(abs(seg.signed_distance_m)/step_m))
            if n+len(points)>1_000_000:
                raise ValueError("RS sampling resource limit")
            for j in range(n):
                f = j/n
                pose = a.pose if j == 0 else self.kinematics.propagate(
                    a.pose,seg.signed_distance_m*f,self.steering(seg.kind))
                distance = a.accumulated_distance_m+(b.accumulated_distance_m-a.accumulated_distance_m)*f
                points.append(PathPoint(pose,a.direction,a.curvature,distance))
        points.append(base[-1])
        return PlanningPath(tuple(points))
