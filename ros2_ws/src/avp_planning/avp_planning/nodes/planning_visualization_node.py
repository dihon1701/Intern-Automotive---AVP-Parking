"""Startup-only PP04 planning preview, not a controller."""
import time
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from visualization_msgs.msg import MarkerArray
from .mission_node import MissionNode
from ..visualization.preview_pose_checker import PreviewPoseChecker
from ..visualization.planning_marker_builder import build_planning_markers, clear_markers
from avp_planning_core.models.enums import ModuleStatus, MovementDirection
from avp_planning_core.global_planner.lanelet_global_route_planner import LaneletGlobalRoutePlanner
from avp_planning_core.parking_planner.lanelet_transition_generator import LaneletTransitionGenerator
from avp_planning_core.global_planner.reference_road_path_planner import ReferenceRoadPathPlanner


class PreviewBudget:
    def __init__(self,cfg):
        self.deadline=time.monotonic()+cfg.mission_execution.overall_timeout_sec
        self.iterations=cfg.hybrid_astar.max_iterations
    def remaining_time_sec(self): return max(0.0,self.deadline-time.monotonic())
    def remaining_iterations(self): return self.iterations
    def is_cancelled(self): return not rclpy.ok()
    def is_exhausted(self): return self.remaining_time_sec()<=0 or self.iterations<=0 or self.is_cancelled()
    def consume_iteration(self):
        if self.is_exhausted(): return False
        self.iterations-=1
        return True
    def check(self):
        if self.is_exhausted(): raise RuntimeError('Preview budget exhausted or cancelled')


class PlanningVisualizationNode(MissionNode):
    def __init__(self,*,parameter_overrides=None):
        super().__init__(parameter_overrides=parameter_overrides)
        try:
            self._path_pub=self.create_publisher(MarkerArray,'/avp/planning/path_markers',QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self._preview_state=None
            self._preview_timer=self.create_timer(0.1,self._invalidate_preview)
        except Exception:
            self.destroy_node(); raise

    def _invalidate_preview(self):
        if self._preview_state is None: return
        snapshot=self.get_snapshot()
        if snapshot is None or (snapshot.state,snapshot.received_ns)!=self._preview_state:
            self._path_pub.publish(clear_markers())
            self._preview_state=None
            self.get_logger().info('Planning preview invalidated: state changed; restart to plan again')

    def run_startup_preview(self):
        self._path_pub.publish(clear_markers()); self._preview_state=None
        try:
            req=self.create_planning_request()
            budget=PreviewBudget(req.configuration)
            result=LaneletGlobalRoutePlanner().plan_candidates(req,self._repository,budget)
            if result.status is not ModuleStatus.SUCCESS: raise RuntimeError(result.reason)
            checker=PreviewPoseChecker(req.map_context,req.resolved_mission,req.configuration.vehicle_params)
            generator=LaneletTransitionGenerator(self._repository)
            planner=ReferenceRoadPathPlanner(); ranked=[]
            for c in result.candidates:
                budget.check()
                candidates=generator.generate(req,c.reference_path,checker,budget)
                budget.check()
                ranked.extend((t,c) for t in candidates)
                self.get_logger().info(f'Route {c.route.lanelet_ids}: {len(candidates)} transition candidates')
            ranked.sort(key=lambda pair:(pair[0].priority_score,pair[0].route_distance_m,pair[0].candidate_id))
            for t,c in ranked:
                budget.check(); r=planner.plan(req,c.reference_path,t,budget); budget.check()
                if r.status is not ModuleStatus.SUCCESS: continue
                path=r.path
                if path.points[0].pose!=req.start_state.pose or path.points[-1].pose!=t.pose or path.points[-1].direction is not MovementDirection.STATIONARY:
                    raise RuntimeError('Road path contract mismatch')
                valid=True
                for p in path.points:
                    budget.check()
                    if not checker.check_pose(p.pose).is_valid: valid=False; break
                if not valid: continue
                markers=build_planning_markers(req,[v.reference_path for v in result.candidates],[v for v,_ in ranked],t,path)
                budget.check()
                snapshot=self.get_snapshot()
                if snapshot is None or (snapshot.state,snapshot.received_ns)!=(req.start_state,req.state_received_ns): raise RuntimeError('State changed during preview')
                self._path_pub.publish(markers)
                self._preview_state=(req.start_state,req.state_received_ns)
                self.get_logger().info(f'PV PREVIEW SUCCESS route={c.route.lanelet_ids} candidate={t.candidate_id} transition={t.pose} length_m={path.length_m:.9f} points={len(path.points)} candidates={len(ranked)} continuous_collision_certified=False')
                return
            raise RuntimeError('No usable road path')
        except Exception as exc:
            self._path_pub.publish(clear_markers()); self._preview_state=None
            self.get_logger().error(f'PV PREVIEW FAILURE: {type(exc).__name__}: {exc}')


def main(args=None):
    rclpy.init(args=args); node=None
    try:
        node=PlanningVisualizationNode(); node.run_startup_preview(); rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if node is not None: node.destroy_node()
        rclpy.try_shutdown()
