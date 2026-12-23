"""Conservative continuous static collision checking for the AVP simulation.

Each accepted constant-steering interval is covered by the union of two
expanded rear-axle footprints. Uncertifiable intervals fail closed.
"""
from dataclasses import dataclass, field
import math

from shapely.geometry import Polygon
from shapely.errors import GEOSException

from ..models.geometry import Pose2D
from ..models.path import PlanningPath
from ..models.enums import MovementDirection
from ..models.planning_request import PlanningRequest
from ..kinematics.kinematic_bicycle import KinematicBicycle
from .collision_geometry import CollisionGeometry
from .collision_checker import CollisionResult

MAX_SUBDIVISION_DEPTH = 12
MAX_INTERVALS_PER_MOTION = 100_000


def _finite(value, name):
    if type(value) not in (int, float):
        raise TypeError(f"{name} must be a built-in int or float")
    try:
        value = float(value)
    except OverflowError as exc:
        raise ValueError(f"{name} must be finite") from exc
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return value


def _uncertified():
    # Do not confuse an envelope intersection or exhausted budget with a
    # witnessed collision. The existing contract permits unlabelled INVALID.
    return CollisionResult(is_valid=False)


@dataclass(frozen=True, slots=True, init=False)
class ContinuousCollisionChecker:
    """Concrete CollisionChecker bound to an immutable PlanningRequest."""

    geometry: CollisionGeometry
    kinematics: KinematicBicycle
    _local_bounds: tuple = field(repr=False)
    _radius: float

    def __init__(self, request: PlanningRequest):
        if type(request) is not PlanningRequest:
            raise TypeError("request must be PlanningRequest")
        geometry = CollisionGeometry(request)
        kinematics = KinematicBicycle(request.configuration.vehicle_params)
        bounds = geometry.footprint_polygon(Pose2D(0.0, 0.0, 0.0)).bounds
        radius = max(math.hypot(x, y) for x in (bounds[0], bounds[2])
                     for y in (bounds[1], bounds[3]))
        if not math.isfinite(radius) or radius <= 0:
            raise ValueError("Invalid local ego footprint radius")
        object.__setattr__(self, "geometry", geometry)
        object.__setattr__(self, "kinematics", kinematics)
        object.__setattr__(self, "_local_bounds", bounds)
        object.__setattr__(self, "_radius", radius)

    @property
    def radius_m(self):
        return self._radius

    def check_pose(self, pose: Pose2D) -> CollisionResult:
        return self.geometry.check_pose(pose)

    def _envelope(self, pose: Pose2D, expansion: float):
        # Local rectangular dilation contains the Euclidean ball dilation.
        # Small OUTWARD numerical guard; never dilate the drivable region.
        guard = 1e-9 + 64.0 * math.ulp(max(1.0, abs(pose.x), abs(pose.y),
                                         self._radius, expansion))
        b = expansion + guard
        x0, y0, x1, y1 = self._local_bounds
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        return Polygon([
            (pose.x + c*x - s*y, pose.y + s*x + c*y)
            for x, y in ((x0-b,y0-b),(x1+b,y0-b),
                         (x1+b,y1+b),(x0-b,y1+b))
        ])

    def _envelope_clear(self, pose, expansion):
        hits, outside = self.geometry.classify_polygon(self._envelope(pose, expansion))
        return not hits and not outside

    def check_motion(self, start_pose: Pose2D, signed_distance_m: float,
                     steering_angle_rad: float) -> CollisionResult:
        if type(start_pose) is not Pose2D:
            raise TypeError("start_pose must be Pose2D")
        distance = _finite(signed_distance_m, "signed_distance_m")
        steering = _finite(steering_angle_rad, "steering_angle_rad")
        params = self.kinematics.vehicle_params
        if abs(steering) > params.max_steer_angle:
            raise ValueError("steering_angle_rad exceeds vehicle steering limit")
        step = self.geometry.request.configuration.validation.collision_sampling_step_m
        curvature = math.tan(steering) / params.wheel_base
        if distance == 0.0:
            return self.check_pose(start_pose)
        ratio = abs(distance) / step
        if not math.isfinite(ratio) or ratio > MAX_INTERVALS_PER_MOTION:
            return _uncertified()
        count = max(1, math.ceil(ratio))
        processed = 0

        def at(offset):
            # Evaluate each pose from the original start, avoiding drift
            # from repeated propagation of short subsegments.
            return self.kinematics.propagate(start_pose, offset, steering)

        def certify(a, pa, b, pb, depth):
            nonlocal processed
            if processed >= MAX_INTERVALS_PER_MOTION:
                return _uncertified()
            processed += 1
            # Check actual endpoints before considering heuristic conservatism.
            # A witnessed invalid pose is returned, but we do not claim the
            # exact time of first contact.
            for p in (pa, pb):
                result = self.check_pose(p)
                if not result.is_valid:
                    return result
            expansion = 0.5 * abs(b-a) * (1.0 + self._radius*abs(curvature))
            if not math.isfinite(expansion):
                return _uncertified()
            if self._envelope_clear(pa, expansion) and self._envelope_clear(pb, expansion):
                return CollisionResult(is_valid=True)
            if depth >= MAX_SUBDIVISION_DEPTH:
                return _uncertified()
            middle = a + 0.5*(b-a)
            if middle == a or middle == b:
                return _uncertified()
            pm = at(middle)
            left = certify(a, pa, middle, pm, depth+1)
            if not left.is_valid:
                return left
            return certify(middle, pm, b, pb, depth+1)

        # A point on the rigid rectangle moves at most 1+r*|kappa| metres
        # per metre of rear-axle arc length. Each intermediate pose is
        # within half an interval from at least one endpoint. Thus the two
        # rectangles enlarged by this bound together cover the swept body.
        try:
            a, pa = 0.0, start_pose
            for i in range(1, count+1):
                b = distance if i == count else distance*(i/count)
                pb = at(b)
                result = certify(a, pa, b, pb, 0)
                if not result.is_valid:
                    return result
                a, pa = b, pb
        except (ValueError, OverflowError, GEOSException):
            return _uncertified()
        return CollisionResult(is_valid=True)

    def check_path(self, path: PlanningPath) -> CollisionResult:
        """Certify outgoing arcs; reject unmodelled jumps and empty paths.

        Reconstructed end versus recorded end must meet kinematic tolerances.
        Any nonzero residual additionally needs a clear conservative endpoint
        envelope. This covers the geometric rounding gap, not a newly planned
        or physically executable connector.
        """
        if type(path) is not PlanningPath:
            raise TypeError("path must be PlanningPath")
        if not path.points:
            return _uncertified()
        params = self.kinematics.vehicle_params
        validation = self.geometry.request.configuration.validation
        if len(path.points) == 1:
            return self.check_pose(path.points[0].pose)
        try:
            for a,b in zip(path.points,path.points[1:]):
                h = b.accumulated_distance_m-a.accumulated_distance_m
                if a.direction not in (MovementDirection.FORWARD, MovementDirection.REVERSE):
                    return _uncertified()
                if not math.isfinite(h) or h <= 0.0 or abs(a.curvature) > params.max_curvature:
                    return _uncertified()
                signed = h if a.direction is MovementDirection.FORWARD else -h
                steering = math.atan(params.wheel_base*a.curvature)
                # Only compensate for atan/tan roundoff at the exact limit;
                # excessive supplied curvature has already been rejected.
                steering = max(-params.max_steer_angle, min(params.max_steer_angle, steering))
                predicted = self.kinematics.propagate(a.pose,signed,steering)
                position_error = math.hypot(predicted.x-b.pose.x,predicted.y-b.pose.y)
                yaw_error = abs(math.remainder(predicted.yaw-b.pose.yaw,math.tau))
                if (position_error > validation.kinematic_position_tolerance_m
                        or yaw_error > validation.kinematic_yaw_tolerance_rad):
                    return _uncertified()
                result = self.check_motion(a.pose,signed,steering)
                if not result.is_valid:
                    return result
                result = self.check_pose(b.pose)
                if not result.is_valid:
                    return result
                residual = position_error + self._radius*yaw_error
                if residual > 0.0 and not self._envelope_clear(predicted,residual):
                    return _uncertified()
        except (ValueError, OverflowError, GEOSException):
            return _uncertified()
        return CollisionResult(is_valid=True)
