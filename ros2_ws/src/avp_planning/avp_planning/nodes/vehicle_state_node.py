"""Manual vehicle initialization for the planning-only PoC."""
from dataclasses import dataclass
from threading import Lock

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from avp_planning_core.models.geometry import Pose2D
from avp_planning_core.models.vehicle import VehicleState
from ..adapters.vehicle_state_adapter import stationary_state, initialpose_to_vehicle_state


@dataclass(frozen=True, slots=True)
class StateSnapshot:
    state: VehicleState
    received_ns: int
    source_stamp_ns: int | None
    frame_id: str = "map"


class VehicleStateNode(Node):
    def __init__(self, *, parameter_overrides=None):
        super().__init__("avp_planning_vehicle_state", parameter_overrides=parameter_overrides)
        self._lock = Lock()
        self._snapshot = None
        try:
            self.declare_parameter("initialize_on_start", True)
            self.declare_parameter("initial_x", 4.0)
            self.declare_parameter("initial_y", 8.0)
            self.declare_parameter("initial_yaw", 0.0)
            if self.get_parameter("initialize_on_start").value:
                pose = Pose2D(*(self.get_parameter(name).value for name in
                               ("initial_x", "initial_y", "initial_yaw")))
                self._commit(stationary_state(pose), None)
            self._subscription = self.create_subscription(
                PoseWithCovarianceStamped, "/initialpose", self._on_initialpose,
                QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.VOLATILE))
        except Exception:
            self.destroy_node()
            raise

    def _commit(self, state: VehicleState, source_stamp_ns: int | None):
        with self._lock:
            self._snapshot = StateSnapshot(state, self.get_clock().now().nanoseconds,
                                           source_stamp_ns)

    def get_snapshot(self) -> StateSnapshot | None:
        with self._lock:
            return self._snapshot

    def get_vehicle_state(self) -> VehicleState | None:
        snapshot = self.get_snapshot()
        return None if snapshot is None else snapshot.state

    def reset_state(self) -> None:
        with self._lock:
            self._snapshot = None

    def _on_initialpose(self, message: PoseWithCovarianceStamped) -> None:
        try:
            state = initialpose_to_vehicle_state(message)
            stamp = message.header.stamp
            source_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        except (TypeError, ValueError) as exc:
            self.get_logger().warning(f"Rejected initial pose: {exc}")
            return
        self._commit(state, source_ns)
        self.get_logger().info(f"Vehicle initialized: {state.pose}")


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VehicleStateNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
