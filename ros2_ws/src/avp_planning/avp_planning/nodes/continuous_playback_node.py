"""PP05 static-scene road playback; visualization only, never a controller."""
from bisect import bisect_right
import math
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from visualization_msgs.msg import Marker

from avp_planning_core.collision.continuous_collision_checker import ContinuousCollisionChecker
from avp_planning_core.kinematics.kinematic_bicycle import KinematicBicycle
from avp_planning_core.global_planner.lanelet_global_route_planner import LaneletGlobalRoutePlanner
from avp_planning_core.global_planner.reference_road_path_planner import ReferenceRoadPathPlanner
from avp_planning_core.parking_planner.lanelet_transition_generator import LaneletTransitionGenerator
from avp_planning_core.models.enums import ModuleStatus, MovementDirection
from avp_planning_core.models.vehicle import VehicleState

from .planning_visualization_node import PlanningVisualizationNode, PreviewBudget
from ..adapters.geometry_adapter import yaw_to_quaternion
from ..visualization.planning_marker_builder import build_planning_markers, clear_markers
from ..visualization.vehicle_marker_builder import build_vehicle_markers

PLAYBACK_SPEED_MPS = 1.0
PLAYBACK_DELAY_SEC = 3.0


class ContinuousPlaybackNode(PlanningVisualizationNode):
    """Dedicated PP05 executable reusing the PP04 interfaces and publishers."""

    def __init__(self, *, parameter_overrides=None):
        self._accepted_snapshot = None
        self._playback_path = None
        self._playback_distances = ()
        self._playback_bicycle = None
        self._playback_epoch = None
        self._playback_phase = None
        super().__init__(parameter_overrides=parameter_overrides)
        # The inherited vehicle visualization timer is 0.1 seconds (10 Hz).
        # Its bound callback is this class's _publish_visualization.

    def _reset_playback(self):
        self._accepted_snapshot = None
        self._preview_state = None
        self._playback_path = None
        self._playback_distances = ()
        self._playback_bicycle = None
        self._playback_epoch = None
        self._playback_phase = None

    def _status_marker(self, message, valid, pose):
        m = Marker()
        m.header.frame_id = "map"
        # Static zero stamp, consistent with PP04 path markers.
        m.ns = "road_path"  # Existing enabled RViz namespace.
        m.id = 1000000
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.pose.position.x = pose.x if pose is not None else 17.0
        m.pose.position.y = 21.0
        m.pose.position.z = 0.7
        m.scale.z = 0.55
        m.color.r, m.color.g, m.color.b = (0.1, 1.0, 0.2) if valid else (1.0, 0.2, 0.15)
        m.color.a = 1.0
        m.text = message
        return m

    def _invalidate_preview(self):
        if self._accepted_snapshot is not None and self.get_snapshot() is not self._accepted_snapshot:
            self._reset_playback()
            self._path_pub.publish(clear_markers())
            self.get_logger().warning(
                "CI PLAYBACK INVALIDATED: planning input changed; restart to plan again")

    def _on_initialpose(self, message):
        # Parent validates and commits the new immutable input, if accepted.
        super()._on_initialpose(message)
        self._invalidate_preview()

    def reset_state(self):
        super().reset_state()
        self._invalidate_preview()

    def run_startup_preview(self):
        self._reset_playback()
        self._path_pub.publish(clear_markers())
        req = None
        try:
            snapshot = self.get_snapshot()
            req = self.create_planning_request()
            if snapshot is None or (snapshot.state, snapshot.received_ns) != (req.start_state, req.state_received_ns):
                raise RuntimeError("Planning request/snapshot mismatch")
            budget = PreviewBudget(req.configuration)
            result = LaneletGlobalRoutePlanner().plan_candidates(req, self._repository, budget)
            if result.status is not ModuleStatus.SUCCESS:
                raise RuntimeError(result.reason)
            checker = ContinuousCollisionChecker(req)
            generator = LaneletTransitionGenerator(self._repository)
            planner = ReferenceRoadPathPlanner()
            ranked = []
            for c in result.candidates:
                budget.check()
                candidates = generator.generate(req, c.reference_path, checker, budget)
                budget.check()
                ranked.extend((t, c) for t in candidates)
                self.get_logger().info(f"Route {c.route.lanelet_ids}: {len(candidates)} transition candidates")
            ranked.sort(key=lambda pair: (pair[0].priority_score, pair[0].route_distance_m, pair[0].candidate_id))
            for t, c in ranked:
                budget.check()
                r = planner.plan(req, c.reference_path, t, budget)
                budget.check()
                if r.status is not ModuleStatus.SUCCESS:
                    continue
                path = r.path
                if (not path.points or path.points[0].pose != req.start_state.pose
                    or path.points[-1].pose != t.pose
                    or path.points[-1].direction is not MovementDirection.STATIONARY):
                    raise RuntimeError("Road path contract mismatch")
                if any(p.direction is not MovementDirection.FORWARD for p in path.points[:-1]):
                    continue  # PP04 forward-only road segment.
                certificate = checker.check_path(path)
                budget.check()
                if not certificate.is_valid:
                    self.get_logger().warning(f"CI rejected/uncertified candidate {t.candidate_id}: {certificate}")
                    continue
                distances = tuple(p.accumulated_distance_m for p in path.points)
                if not all(math.isfinite(d) for d in distances) or any(b <= a for a,b in zip(distances,distances[1:])):
                    raise RuntimeError("Invalid playback arc lengths")
                if not math.isclose(distances[-1]-distances[0], path.length_m, abs_tol=1e-8, rel_tol=1e-9):
                    raise RuntimeError("Playback length mismatch")
                markers = build_planning_markers(
                    req, [v.reference_path for v in result.candidates],
                    [v for v,_ in ranked], t, path)
                for marker in markers.markers:
                    if marker.ns == "road_path" and marker.action == Marker.ADD:
                        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.1, 1.0, 0.2, 1.0
                markers.markers.append(self._status_marker(
                    "CONTINUOUS STATIC CHECK: PASS | ROAD SEGMENT ONLY", True, t.pose))
                budget.check()
                if self.get_snapshot() is not snapshot:
                    raise RuntimeError("Planning input changed during certification")
                self._playback_bicycle = KinematicBicycle(req.configuration.vehicle_params)
                self._playback_distances = distances
                self._playback_path = path
                self._accepted_snapshot = snapshot
                self._preview_state = (snapshot.state, snapshot.received_ns)
                self._playback_phase = "WAITING"
                self._path_pub.publish(markers)
                self._playback_epoch = time.monotonic()
                self.get_logger().info(
                    f"CI CONTINUOUS PASS route={c.route.lanelet_ids} candidate={t.candidate_id} "
                    f"transition={t.pose} length_m={path.length_m:.9f} points={len(path.points)} "
                    "continuous_collision_certified=True (static PoC road only)")
                self.get_logger().info("CI PLAYBACK WAITING 3 s; speed=1 m/s; rate=10 Hz")
                return
            raise RuntimeError("No continuously certified forward road path")
        except Exception as exc:
            self._reset_playback()
            markers = clear_markers()
            markers.markers.append(self._status_marker(
                "ROAD PLAYBACK BLOCKED: NOT CERTIFIED", False,
                None if req is None else req.start_state.pose))
            self._path_pub.publish(markers)
            self.get_logger().error(f"CI PREVIEW FAILURE: {type(exc).__name__}: {exc}")

    def _playback_state(self, now):
        path = self._playback_path
        elapsed = now - self._playback_epoch - PLAYBACK_DELAY_SEC
        if elapsed < 0:
            return VehicleState(pose=path.points[0].pose, speed_mps=0.0,
                                direction=MovementDirection.STATIONARY)
        length = self._playback_distances[-1] - self._playback_distances[0]
        distance = min(length, max(0.0, elapsed * PLAYBACK_SPEED_MPS))
        if distance >= length:
            if self._playback_phase != "COMPLETE":
                self._playback_phase = "COMPLETE"
                self.get_logger().info(
                    f"CI PLAYBACK COMPLETE transition={path.points[-1].pose}; speed=0; planning input unchanged")
            return VehicleState(pose=path.points[-1].pose, speed_mps=0.0,
                                direction=MovementDirection.STATIONARY)
        if self._playback_phase == "WAITING":
            self._playback_phase = "RUNNING"
            self.get_logger().info("CI PLAYBACK STARTED")
        s = self._playback_distances[0] + distance
        index = min(len(path.points)-2, bisect_right(self._playback_distances, s)-1)
        a = path.points[index]
        params = self._playback_bicycle.vehicle_params
        steering = math.atan(params.wheel_base * a.curvature)
        steering = max(-params.max_steer_angle, min(params.max_steer_angle, steering))
        pose = self._playback_bicycle.propagate(
            a.pose, max(0.0, s-self._playback_distances[index]), steering)
        return VehicleState(pose=pose, speed_mps=PLAYBACK_SPEED_MPS,
                            direction=MovementDirection.FORWARD)

    def _publish_visualization(self):
        self._invalidate_preview()
        if self._playback_path is None:
            return super()._publish_visualization()
        try:
            state = self._playback_state(time.monotonic())
            stamp = self.get_clock().now().to_msg()
            tf = TransformStamped()
            tf.header.frame_id = "map"
            tf.header.stamp = stamp
            tf.child_frame_id = "base_link"
            tf.transform.translation.x = state.pose.x
            tf.transform.translation.y = state.pose.y
            tf.transform.rotation = yaw_to_quaternion(state.pose.yaw)
            markers = build_vehicle_markers(state, self._vehicle_params, stamp)
            # Only visualization is driven by this derived state. Never _commit.
            self._tf.sendTransform(tf)
            self._marker_publisher.publish(markers)
        except Exception as exc:
            self._reset_playback()
            self._path_pub.publish(clear_markers())
            self.get_logger().error(f"CI PLAYBACK ABORTED: {exc}")
            return super()._publish_visualization()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ContinuousPlaybackNode()
        node.run_startup_preview()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
