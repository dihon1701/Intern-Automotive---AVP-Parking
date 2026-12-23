"""Request-bound forward-only analytic expansion; no change to Hybrid A*."""
from dataclasses import dataclass
import math

from ..collision.continuous_collision_checker import ContinuousCollisionChecker
from ..models.enums import ModuleStatus, MotionPolicy, MovementDirection
from ..models.geometry import Pose2D
from ..models.path import PlanningPath
from ..planning.shared_planning_budget import SharedPlanningBudget
from .dubins import DubinsSolver
from .reeds_shepp_solver import ReedsSheppSolver, POSITION_EPS_M, YAW_EPS_RAD


@dataclass(frozen=True, slots=True)
class AnalyticAttempt:
    source: str
    word: str
    length_m: float
    signed_segments: tuple[tuple[str,float], ...]
    disposition: str
    obstacle_ids: tuple[str,...] = ()
    outside_drivable_region: bool = False


@dataclass(frozen=True, slots=True)
class AnalyticExpansionResult:
    status: ModuleStatus
    reason: str
    path: PlanningPath | None
    source: str | None
    word: str | None
    rs_count: int
    dubins_count: int
    attempts: tuple[AnalyticAttempt,...]


class AnalyticExpansion:
    """Uses the checker's immutable request, including actual motion policy.

    Cancellation and deadline are cooperative at call boundaries; the
    existing checker does not support interruption within a single call.
    No expansion iteration is consumed by analytic candidate evaluation.
    """
    def __init__(self,checker:ContinuousCollisionChecker):
        if type(checker) is not ContinuousCollisionChecker:
            raise TypeError("Expected ContinuousCollisionChecker")
        self.checker=checker
        self.rs=ReedsSheppSolver(checker.kinematics)
        self.dubins=DubinsSolver(checker.kinematics)

    def expand(self,start_pose:Pose2D,goal_pose:Pose2D,budget:SharedPlanningBudget,
               *,enabled:bool|None=None)->AnalyticExpansionResult:
        if type(start_pose) is not Pose2D or type(goal_pose) is not Pose2D:
            raise TypeError("Expected Pose2D inputs")
        # A scoped budget view sharing the original budget is also supported.
        if not all(callable(getattr(budget,n,None)) for n in
                   ("remaining_time_sec","is_cancelled","remaining_iterations")):
            raise TypeError("Expected shared planning budget or compatible scoped view")
        cfg=self.checker.geometry.request.configuration
        if cfg.constraints.motion_policy is not MotionPolicy.FORWARD_ONLY:
            raise ValueError("Only approved FORWARD_ONLY expansion is implemented")
        if enabled is None:
            enabled=cfg.hybrid_astar.use_reeds_shepp_expansion
        if type(enabled) is not bool:
            raise TypeError("enabled must be bool")
        attempts=[]
        rs=()
        dubins=()

        def result(status,reason,path=None,source=None,word=None):
            return AnalyticExpansionResult(status,reason,path,source,word,
                                           len(rs),len(dubins),tuple(attempts))

        def interrupted():
            if budget.is_cancelled():
                return result(ModuleStatus.CANCELLED,"Shared cancellation")
            if budget.remaining_time_sec()<=0.:
                return result(ModuleStatus.TIMED_OUT,"Shared/local deadline")
            return None

        def record(source,c,disposition,collision=None):
            attempts.append(AnalyticAttempt(source,c.word or "ZERO",c.length_m,
                tuple((s.kind,s.signed_distance_m) for s in c.segments),disposition,
                () if collision is None else collision.obstacle_ids,
                False if collision is None else collision.outside_drivable_region))

        stop=interrupted()
        if stop is not None: return stop
        if not enabled:
            return result(ModuleStatus.SKIPPED,"Analytic expansion disabled")
        rs=self.rs.generate_candidates(start_pose,goal_pose)
        stop=interrupted()
        if stop is not None: return stop
        dubins=self.dubins.generate_candidates(start_pose,goal_pose)
        stop=interrupted()
        if stop is not None: return stop
        eligible=[]
        for source,candidates in (("RS",rs),("DUBINS",dubins)):
            for c in candidates:
                if not c.forward_only:
                    record(source,c,"MOTION_POLICY_REJECTED")
                else:
                    eligible.append((source,c))
        eligible.sort(key=lambda pair:(pair[1].length_m,pair[0],pair[1].word,
                         tuple((s.kind,s.signed_distance_m) for s in pair[1].segments)))
        for source,c in eligible:
            stop=interrupted()
            if stop is not None: return stop
            rejected=False
            for i,s in enumerate(c.segments):
                stop=interrupted()
                if stop is not None: return stop
                collision=self.checker.check_motion(c.path.points[i].pose,
                                s.signed_distance_m,self.rs.steering(s.kind))
                stop=interrupted()
                if stop is not None: return stop
                if not collision.is_valid:
                    record(source,c,"SEGMENT_UNCERTIFIED",collision)
                    rejected=True
                    break
            if rejected: continue
            # Sample using the RS candidate contract shared by both solvers.
            try:
                path=self.rs.sample_path(c,cfg.validation.collision_sampling_step_m)
            except (ArithmeticError,ValueError):
                record(source,c,"SAMPLING_REJECTED")
                continue
            stop=interrupted()
            if stop is not None: return stop
            end=path.points[-1].pose
            pe=math.hypot(end.x-goal_pose.x,end.y-goal_pose.y)
            ye=abs(math.remainder(end.yaw-goal_pose.yaw,math.tau))
            if (path.points[0].pose!=start_pose or pe>POSITION_EPS_M or ye>YAW_EPS_RAD
                or any(p.direction is not MovementDirection.FORWARD for p in path.points[:-1])
                or path.points[-1].direction is not MovementDirection.STATIONARY):
                record(source,c,"ENDPOINT_OR_POLICY_REJECTED")
                continue
            collision=self.checker.check_path(path)
            stop=interrupted()
            if stop is not None: return stop
            if not collision.is_valid:
                record(source,c,"FULL_PATH_UNCERTIFIED",collision)
                continue
            record(source,c,"ACCEPTED")
            return result(ModuleStatus.SUCCESS,"Forward analytic connection certified",path,source,c.word or "ZERO")
        stop=interrupted()
        if stop is not None: return stop
        return result(ModuleStatus.FAILURE,"No certified forward analytic candidate; not proof of infeasibility")
