import json
import socket
import threading
import time

from metadrive import MetaDriveEnv
from metadrive.policy.env_input_policy import EnvInputPolicy


# ============================================================
# 1. TCP SERVER
# ============================================================

HOST = "127.0.0.1"
PORT = 5000


class MetaDriveTCPServer:
    def __init__(self, host, port):
        self.host = host
        self.port = port

        self.server_socket = None
        self.client_socket = None

        self.lock = threading.Lock()
        self.running = True

        # Default command: vehicle stopped
        self.command = {
            "steering": 0.0,
            "throttle": 0.0,
            "brake": 0.0,
            "gear": "D",
            "timestamp": time.monotonic(),
        }

    def start(self):
        self.server_socket = socket.socket(
            socket.AF_INET, socket.SOCK_STREAM
        )
        self.server_socket.setsockopt(
            socket.SOL_SOCKET, socket.SO_REUSEADDR, 1
        )
        self.server_socket.bind((self.host, self.port))
        self.server_socket.listen(1)
        self.server_socket.settimeout(1.0)

        print(f"[TCP] Listening on {self.host}:{self.port}")

        threading.Thread(
            target=self.accept_loop,
            daemon=True
        ).start()

    def accept_loop(self):
        while self.running:
            try:
                client, address = self.server_socket.accept()
                print(f"[TCP] ROS 2 client connected: {address}")

                with self.lock:
                    old_client = self.client_socket
                    self.client_socket = client

                if old_client:
                    try:
                        old_client.close()
                    except OSError:
                        pass

                self.receive_loop(client)

            except socket.timeout:
                continue
            except OSError:
                if self.running:
                    print("[TCP] Server socket error.")
                break

    def receive_loop(self, client):
        try:
            file = client.makefile("r", encoding="utf-8")

            for line in file:
                if not self.running:
                    break

                try:
                    data = json.loads(line.strip())

                    if data.get("type") != "command":
                        continue

                    steering = float(data["steering"])
                    throttle = float(data["throttle"])
                    brake = float(data["brake"])
                    gear = str(data["gear"]).upper()

                    if not (-1.0 <= steering <= 1.0):
                        continue
                    if not (0.0 <= throttle <= 1.0):
                        continue
                    if not (0.0 <= brake <= 1.0):
                        continue
                    if gear not in ("P", "D", "R"):
                        continue

                    with self.lock:
                        self.command = {
                            "steering": steering,
                            "throttle": throttle,
                            "brake": brake,
                            "gear": gear,
                            "timestamp": time.monotonic(),
                        }

                except (ValueError, KeyError, json.JSONDecodeError):
                    print("[TCP] Invalid command received.")

        except (OSError, ConnectionError):
            pass

        finally:
            with self.lock:
                if self.client_socket is client:
                    self.client_socket = None

                    # Stop vehicle when ROS 2 disconnects
                    self.command = {
                        "steering": 0.0,
                        "throttle": 0.0,
                        "brake": 0.0,
                        "gear": "D",
                        "timestamp": time.monotonic(),
                    }

            try:
                client.close()
            except OSError:
                pass

            print("[TCP] ROS 2 client disconnected.")

    def get_command(self):
        with self.lock:
            command = self.command.copy()

        # Watchdog: stop if no fresh command for 1 second
        if time.monotonic() - command["timestamp"] > 1.0:
            command["steering"] = 0.0
            command["throttle"] = 0.0
            command["brake"] = 0.0

        return command

    def send_state(self, state):
        message = json.dumps(state) + "\n"

        with self.lock:
            client = self.client_socket

            if client is None:
                return

            try:
                client.sendall(message.encode("utf-8"))
            except OSError:
                self.client_socket = None
                try:
                    client.close()
                except OSError:
                    pass

    def stop(self):
        self.running = False

        with self.lock:
            client = self.client_socket
            self.client_socket = None

        if client:
            try:
                client.close()
            except OSError:
                pass

        if self.server_socket:
            try:
                self.server_socket.close()
            except OSError:
                pass


# ============================================================
# 2. CUSTOM PARKING MAP
# ============================================================

parking_map_config = {
    "type": "pg_map_file",
    "config": [
        {
            "id": "I",
            "pre_block_socket_index": 0,
        },
        {
            "id": "P",
            "pre_block_socket_index": 0,
            "one_side_vehicle_number": 2,
            "radius": 4,
            "length": 8,
        },
    ],
    "lane_width": 3.5,
    "lane_num": 1,
    "exit_length": 30,
    "start_position": [0, 0],
}


# ============================================================
# 3. CREATE METADRIVE ENVIRONMENT
# ============================================================

env = MetaDriveEnv({
    "num_scenarios": 1,
    "start_seed": 0,
    "horizon": 10000,
    "traffic_density": 0.0,
    "use_render": True,

    # ROS 2 controls the vehicle through env.step()
    "manual_control": False,
    "agent_policy": EnvInputPolicy,
    "discrete_action": False,

    "log_level": 50,

    "vehicle_config": {
        "enable_reverse": True,
    },

    "out_of_road_done": False,
    "map_config": parking_map_config,
})


# ============================================================
# 4. MAIN SIMULATION LOOP
# ============================================================

tcp_server = MetaDriveTCPServer(HOST, PORT)

try:
    obs, info = env.reset()

    vehicle = env.agent

    # Ensure manual brake starts released
    vehicle.manual_brake = 0.0

    print("\n===== METADRIVE AVP TCP BRIDGE =====")
    print("Policy:", type(env.engine.get_policy(env.agent.name)).__name__)
    print("Vehicle position:", vehicle.position)
    print("Vehicle heading:", vehicle.heading_theta)
    print("Vehicle speed:", vehicle.speed)
    print("Map blocks:", env.current_map.num_blocks)
    print("TCP:", f"{HOST}:{PORT}")
    print("Waiting for ROS 2 commands...")
    print("Press CTRL+C to stop.")
    print("====================================\n")

    tcp_server.start()

    while True:

        # 1. Get the latest ROS 2 command
        command = tcp_server.get_command()

        steering = command["steering"]
        throttle = command["throttle"]
        brake = command["brake"]
        gear = command["gear"]

        # 2. Convert ROS 2 command into MetaDrive action
        if gear == "P":
            # Park: ignore steering/throttle and apply full brake
            vehicle.manual_brake = 1.0
            action = [0.0, 0.0]

        else:
            if brake > 0.0:
                vehicle.manual_brake = brake
                throttle_brake = 0.0
            else:
                vehicle.manual_brake = 0.0

                if gear == "R":
                    throttle_brake = -throttle
                else:  # D
                    throttle_brake = throttle

            action = [steering, throttle_brake]

        # 3. Only the main thread calls env.step()
        obs, reward, terminated, truncated, info = env.step(action)

        # 4. Park lock / Brake Hold
        if gear == "P":
            chassis = vehicle.chassis.node()

            # Lock horizontal translation while preserving vertical velocity
            velocity = chassis.getLinearVelocity()
            chassis.setLinearVelocity(
                type(velocity)(0.0, 0.0, velocity.z)
            )

            # Prevent residual chassis rotation while parked
            angular_velocity = chassis.getAngularVelocity()
            chassis.setAngularVelocity(
                type(angular_velocity)(0.0, 0.0, 0.0)
            )

        else:
            BRAKE_HOLD_SPEED = 0.25
            BRAKE_HOLD_MIN_BRAKE = 0.5

            if (
                brake >= BRAKE_HOLD_MIN_BRAKE
                and vehicle.speed < BRAKE_HOLD_SPEED
            ):
                chassis = vehicle.chassis.node()
                velocity = chassis.getLinearVelocity()

                # Remove horizontal drift, preserve vertical velocity
                chassis.setLinearVelocity(
                    type(velocity)(0.0, 0.0, velocity.z)
                )

        # 5. Read vehicle state
        position = vehicle.position

        state = {
            "type": "state",
            "x": float(position[0]),
            "y": float(position[1]),
            "heading": float(vehicle.heading_theta),
            "speed": float(vehicle.speed),
            "gear": gear,
        }

        # 6. Send state to ROS 2
        tcp_server.send_state(state)

        if terminated or truncated:
            print("[MetaDrive] Episode terminated or truncated.")
            break

except KeyboardInterrupt:
    print("\n[MetaDrive] Stopping simulation...")

finally:
    tcp_server.stop()
    env.close()
    print("[MetaDrive] Environment closed.")
