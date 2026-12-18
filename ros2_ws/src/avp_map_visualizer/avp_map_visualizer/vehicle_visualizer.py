
import math

import rclpy
from rclpy.node import Node

from avp_interfaces.msg import VehicleState
from visualization_msgs.msg import Marker, MarkerArray


class VehicleVisualizer(Node):

    def __init__(self):
        super().__init__('vehicle_visualizer')

        self.state_sub = self.create_subscription(
            VehicleState,
            '/vehicle/state',
            self.state_callback,
            10
        )

        self.marker_pub = self.create_publisher(
            MarkerArray,
            '/avp/vehicle_marker',
            10
        )

        # Approximate vehicle dimensions in meters
        self.vehicle_length = 4.5
        self.vehicle_width = 1.8
        self.vehicle_height = 1.5

        self.get_logger().info(
            'Vehicle Visualizer started. Waiting for /vehicle/state...'
        )

    def create_vehicle_body(self, msg, yaw):
        marker = Marker()

        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'avp_vehicle'
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD

        marker.pose.position.x = msg.x
        marker.pose.position.y = msg.y
        marker.pose.position.z = self.vehicle_height / 2.0

        marker.pose.orientation.x = 0.0
        marker.pose.orientation.y = 0.0
        marker.pose.orientation.z = math.sin(yaw / 2.0)
        marker.pose.orientation.w = math.cos(yaw / 2.0)

        marker.scale.x = self.vehicle_length
        marker.scale.y = self.vehicle_width
        marker.scale.z = self.vehicle_height

        marker.color.r = 0.1
        marker.color.g = 0.4
        marker.color.b = 0.9
        marker.color.a = 0.9

        return marker

    def create_vehicle_arrow(self, msg, yaw):
        marker = Marker()

        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'avp_vehicle'
        marker.id = 1
        marker.type = Marker.ARROW
        marker.action = Marker.ADD

        marker.pose.position.x = msg.x
        marker.pose.position.y = msg.y
        marker.pose.position.z = self.vehicle_height + 0.1

        marker.pose.orientation.x = 0.0
        marker.pose.orientation.y = 0.0
        marker.pose.orientation.z = math.sin(yaw / 2.0)
        marker.pose.orientation.w = math.cos(yaw / 2.0)

        marker.scale.x = 2.5
        marker.scale.y = 0.18
        marker.scale.z = 0.18

        marker.color.r = 1.0
        marker.color.g = 0.8
        marker.color.b = 0.0
        marker.color.a = 1.0

        return marker

    def create_vehicle_text(self, msg):
        marker = Marker()

        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'avp_vehicle'
        marker.id = 2
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD

        marker.pose.position.x = msg.x
        marker.pose.position.y = msg.y
        marker.pose.position.z = self.vehicle_height + 1.0

        marker.pose.orientation.w = 1.0

        marker.scale.z = 0.45

        speed_kmh = abs(msg.speed) * 3.6
        heading_deg = math.degrees(msg.heading)

        marker.text = (
            f'X: {msg.x:.2f} m\n'
            f'Y: {msg.y:.2f} m\n'
            f'Heading: {heading_deg:.1f} deg\n'
            f'Speed: {speed_kmh:.2f} km/h\n'
            f'Gear: {msg.gear}'
        )

        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.color.a = 1.0

        return marker

    def state_callback(self, msg):
        yaw = msg.heading

        marker_array = MarkerArray()

        marker_array.markers.append(
            self.create_vehicle_body(msg, yaw)
        )

        marker_array.markers.append(
            self.create_vehicle_arrow(msg, yaw)
        )

        marker_array.markers.append(
            self.create_vehicle_text(msg)
        )

        self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)

    node = VehicleVisualizer()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
