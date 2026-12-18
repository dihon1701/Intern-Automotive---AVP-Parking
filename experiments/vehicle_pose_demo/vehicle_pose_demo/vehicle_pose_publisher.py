
# # import rclpy
# # from rclpy.node import Node
# # from geometry_msgs.msg import Pose2D


# # class VehiclePosePublisher(Node):

# #     def __init__(self):
# #         super().__init__('vehicle_pose_publisher')

# #         # Create Publisher
# #         self.publisher_ = self.create_publisher(
# #             Pose2D,
# #             '/vehicle/pose',
# #             10
# #         )

# #         # Create Timer: 0.5 seconds
# #         self.timer = self.create_timer(
# #             0.5,
# #             self.publish_pose
# #         )

# #         # Vehicle position
# #         self.x = 1.0
# #         self.y = 2.0
# #         self.theta = 0.5

# #         self.get_logger().info('Vehicle Pose Publisher Started')

# #     def publish_pose(self):

# #         msg = Pose2D()

# #         msg.x = self.x
# #         msg.y = self.y
# #         msg.theta = self.theta

# #         self.publisher_.publish(msg)

# #         self.get_logger().info(
# #             f'Publishing: x={msg.x}, y={msg.y}, theta={msg.theta}'
# #         )


# # def main(args=None):

# #     rclpy.init(args=args)

# #     node = VehiclePosePublisher()

# #     rclpy.spin(node)

# #     node.destroy_node()

# #     rclpy.shutdown()


# # if __name__ == '__main__':
# #     main()


# import math

# import rclpy
# from rclpy.node import Node
# from geometry_msgs.msg import Pose2D


# class VehiclePosePublisher(Node):

#     def __init__(self):
#         super().__init__('vehicle_pose_publisher')

#         # Publisher
#         self.publisher_ = self.create_publisher(
#             Pose2D,
#             '/vehicle/pose',
#             10
#         )

#         # Vehicle parameters
#         self.x = 0.0
#         self.y = 0.0
#         self.theta = 0.0

#         self.velocity = 1.0       # m/s
#         self.wheelbase = 2.7      # m
#         self.steering_angle = 0.15  # radian

#         # Simulation time step
#         self.dt = 0.1

#         # Timer: update every 0.1 second
#         self.timer = self.create_timer(
#             self.dt,
#             self.update_vehicle
#         )

#         self.step_count = 0

#         self.get_logger().info(
#             'Vehicle Motion Publisher Started'
#         )

#     def update_vehicle(self):

#         # Calculate yaw rate using Bicycle Model
#         yaw_rate = (
#             self.velocity / self.wheelbase
#         ) * math.tan(self.steering_angle)

#         # Update vehicle position
#         self.x += (
#             self.velocity * math.cos(self.theta) * self.dt
#         )

#         self.y += (
#             self.velocity * math.sin(self.theta) * self.dt
#         )

#         # Update vehicle heading
#         self.theta += yaw_rate * self.dt

#         # Normalize angle to [-pi, pi]
#         self.theta = math.atan2(
#             math.sin(self.theta),
#             math.cos(self.theta)
#         )

#         # Create message
#         msg = Pose2D()
#         msg.x = self.x
#         msg.y = self.y
#         msg.theta = self.theta

#         # Publish message
#         self.publisher_.publish(msg)

#         self.step_count += 1

#         # Log every 10 steps
#         if self.step_count % 10 == 0:
#             self.get_logger().info(
#                 f'Position: x={self.x:.2f}, '
#                 f'y={self.y:.2f}, '
#                 f'theta={self.theta:.3f}'
#             )


# def main(args=None):
#     rclpy.init(args=args)

#     node = VehiclePosePublisher()

#     rclpy.spin(node)

#     node.destroy_node()
#     rclpy.shutdown()


# if __name__ == '__main__':
#     main()


import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose2D, TransformStamped
from tf2_ros import TransformBroadcaster


class VehiclePosePublisher(Node):

    def __init__(self):
        super().__init__('vehicle_pose_publisher')

        # Publisher for vehicle pose
        self.publisher_ = self.create_publisher(
            Pose2D,
            '/vehicle/pose',
            10
        )

        # TF2 Broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # Vehicle state
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # Vehicle parameters
        self.velocity = 1.0
        self.wheelbase = 2.7
        self.steering_angle = 0.15

        self.dt = 0.1

        self.timer = self.create_timer(
            self.dt,
            self.update_vehicle
        )

        self.step_count = 0

        self.get_logger().info(
            'Vehicle Motion Publisher with TF2 Started'
        )

    def update_vehicle(self):

        # Kinematic Bicycle Model
        yaw_rate = (
            self.velocity / self.wheelbase
        ) * math.tan(self.steering_angle)

        self.x += (
            self.velocity * math.cos(self.theta) * self.dt
        )

        self.y += (
            self.velocity * math.sin(self.theta) * self.dt
        )

        self.theta += yaw_rate * self.dt

        # Normalize angle
        self.theta = math.atan2(
            math.sin(self.theta),
            math.cos(self.theta)
        )

        # Publish Pose2D
        pose_msg = Pose2D()
        pose_msg.x = self.x
        pose_msg.y = self.y
        pose_msg.theta = self.theta

        self.publisher_.publish(pose_msg)

        # Broadcast TF
        self.broadcast_transform()

        self.step_count += 1

        if self.step_count % 10 == 0:
            self.get_logger().info(
                f'x={self.x:.2f}, '
                f'y={self.y:.2f}, '
                f'theta={self.theta:.3f}'
            )

    def broadcast_transform(self):

        transform = TransformStamped()

        # Timestamp
        transform.header.stamp = self.get_clock().now().to_msg()

        # Parent and child frames
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'base_link'

        # Translation
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.translation.z = 0.0

        # Convert yaw to quaternion
        transform.transform.rotation.x = 0.0
        transform.transform.rotation.y = 0.0

        transform.transform.rotation.z = math.sin(
            self.theta / 2.0
        )

        transform.transform.rotation.w = math.cos(
            self.theta / 2.0
        )

        # Send transform
        self.tf_broadcaster.sendTransform(transform)


def main(args=None):

    rclpy.init(args=args)

    node = VehiclePosePublisher()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
