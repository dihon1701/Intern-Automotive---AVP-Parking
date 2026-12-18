
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose2D


class VehiclePoseSubscriber(Node):

    def __init__(self):
        super().__init__('vehicle_pose_subscriber')

        # Create Subscriber
        self.subscription = self.create_subscription(
            Pose2D,
            '/vehicle/pose',
            self.pose_callback,
            10
        )

        self.get_logger().info('Vehicle Pose Subscriber Started')

    def pose_callback(self, msg):

        self.get_logger().info(
            f'Received: x={msg.x}, y={msg.y}, theta={msg.theta}'
        )


def main(args=None):

    rclpy.init(args=args)

    node = VehiclePoseSubscriber()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
