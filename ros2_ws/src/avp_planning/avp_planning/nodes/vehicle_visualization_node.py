"""Extend the approved state node without modifying its source."""
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import TransformStamped
from visualization_msgs.msg import MarkerArray
from tf2_ros import TransformBroadcaster
from avp_planning_core.config.loader import load_vehicle_parameters
from .vehicle_state_node import VehicleStateNode
from ..adapters.geometry_adapter import yaw_to_quaternion
from ..visualization.vehicle_marker_builder import build_vehicle_markers, delete_vehicle_markers

class VehicleVisualizationNode(VehicleStateNode):
    def __init__(self, *, parameter_overrides=None):
        super().__init__(parameter_overrides=parameter_overrides)
        try:
            self.declare_parameter("vehicle_params_path", "")
            path = self.get_parameter("vehicle_params_path").value
            if not path.strip():
                raise ValueError("vehicle_params_path is required")
            self._vehicle_params = load_vehicle_parameters(path)
            self._tf = TransformBroadcaster(self)
            self._marker_publisher = self.create_publisher(MarkerArray, "/avp/planning/vehicle_markers", QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self._visualization_timer = self.create_timer(0.1, self._publish_visualization)
        except Exception:
            self.destroy_node()
            raise

    def _publish_visualization(self):
        snapshot = self.get_snapshot()
        stamp = self.get_clock().now().to_msg()
        if snapshot is None:
            self._marker_publisher.publish(delete_vehicle_markers(stamp))
            return
        pose = snapshot.state.pose
        tf = TransformStamped()
        tf.header.frame_id = "map"
        tf.header.stamp = stamp
        tf.child_frame_id = "base_link"
        tf.transform.translation.x = pose.x
        tf.transform.translation.y = pose.y
        tf.transform.rotation = yaw_to_quaternion(pose.yaw)
        markers = build_vehicle_markers(snapshot.state, self._vehicle_params, stamp)
        self._tf.sendTransform(tf)
        self._marker_publisher.publish(markers)

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VehicleVisualizationNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()

if __name__ == "__main__":
    main()
