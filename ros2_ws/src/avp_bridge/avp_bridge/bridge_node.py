import json
import socket
import threading

import rclpy
from rclpy.node import Node

from avp_interfaces.msg import VehicleCommand, VehicleState


TCP_HOST = "127.0.0.1"
TCP_PORT = 5000


class AVPBridgeNode(Node):

    def __init__(self):
        super().__init__('avp_bridge_node')

        # 1. Connect to MetaDrive TCP Server
        self.tcp_socket = socket.create_connection(
            (TCP_HOST, TCP_PORT),
            timeout=5.0
        )

        self.tcp_socket.settimeout(0.5)
        self.socket_lock = threading.Lock()
        self.running = True

        self.get_logger().info(
            f'Connected to MetaDrive TCP Server: '
            f'{TCP_HOST}:{TCP_PORT}'
        )

        # 2. ROS 2 Publisher: MetaDrive -> ROS 2
        self.state_publisher = self.create_publisher(
            VehicleState,
            '/vehicle/state',
            10
        )

        # 3. ROS 2 Subscriber: ROS 2 -> MetaDrive
        self.command_subscriber = self.create_subscription(
            VehicleCommand,
            '/vehicle/cmd',
            self.command_callback,
            10
        )

        # 4. Start TCP receiving thread after publisher creation
        self.receive_thread = threading.Thread(
            target=self.receive_from_metadrive,
            daemon=True
        )
        self.receive_thread.start()

        self.get_logger().info('AVP Bridge Node started.')
        self.get_logger().info('Subscribed to: /vehicle/cmd')
        self.get_logger().info('Publishing to: /vehicle/state')

    def command_callback(self, msg):

        # Validate command
        if not -1.0 <= msg.steering <= 1.0:
            self.get_logger().warning('Invalid steering command.')
            return

        if not 0.0 <= msg.throttle <= 1.0:
            self.get_logger().warning('Invalid throttle command.')
            return

        if not 0.0 <= msg.brake <= 1.0:
            self.get_logger().warning('Invalid brake command.')
            return

        if msg.gear not in ('P', 'D', 'R'):
            self.get_logger().warning(
                'Invalid gear command. Expected P, D or R.'
            )
            return

        # Park safety: ignore driving inputs while in P
        if msg.gear == 'P':
            if msg.throttle != 0.0:
                self.get_logger().warning(
                    'Throttle ignored while gear is P.'
                )

        # Convert ROS 2 message to JSON
        command = {
            'type': 'command',
            'steering': float(msg.steering),
            'throttle': float(msg.throttle),
            'brake': float(msg.brake),
            'gear': msg.gear
        }

        try:
            payload = (json.dumps(command) + '\n').encode('utf-8')

            with self.socket_lock:
                self.tcp_socket.sendall(payload)

            self.get_logger().info(
                f'Command forwarded | '
                f'Steering: {msg.steering:.2f} | '
                f'Throttle: {msg.throttle:.2f} | '
                f'Brake: {msg.brake:.2f} | '
                f'Gear: {msg.gear}'
            )

        except OSError as error:
            self.get_logger().error(
                f'TCP send failed: {error}'
            )

    def publish_vehicle_state(self, data):

        try:
            # Only process vehicle state messages
            if data.get('type') != 'state':
                return

            msg = VehicleState()

            # ROS 2 Header
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'map'

            # Vehicle state from MetaDrive
            msg.x = float(data['x'])
            msg.y = float(data['y'])
            msg.heading = float(data['heading'])
            msg.speed = float(data['speed'])
            msg.gear = str(data['gear'])

            # Publish ROS 2 message
            self.state_publisher.publish(msg)

        except (KeyError, TypeError, ValueError) as error:
            self.get_logger().warning(
                f'Invalid vehicle state: {error}'
            )

    def receive_from_metadrive(self):

        buffer = b''

        while self.running:
            try:
                data = self.tcp_socket.recv(4096)

                if not data:
                    if self.running:
                        self.get_logger().warning(
                            'MetaDrive TCP connection closed.'
                        )
                    break

                buffer += data

                while b'\n' in buffer:
                    line, buffer = buffer.split(b'\n', 1)

                    if not line:
                        continue

                    try:
                        response = json.loads(line.decode('utf-8'))

                        # Convert TCP state into ROS 2 VehicleState
                        self.publish_vehicle_state(response)

                    except json.JSONDecodeError:
                        self.get_logger().warning(
                            'Invalid JSON received from MetaDrive.'
                        )

            except socket.timeout:
                continue

            except OSError as error:
                if self.running:
                    self.get_logger().error(
                        f'TCP receive failed: {error}'
                    )
                break

    def destroy_node(self):

        self.running = False

        try:
            self.tcp_socket.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass

        try:
            self.tcp_socket.close()
        except OSError:
            pass

        if self.receive_thread.is_alive():
            self.receive_thread.join(timeout=1.0)

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:
        node = AVPBridgeNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except OSError as error:
        print(f'TCP connection error: {error}')

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
