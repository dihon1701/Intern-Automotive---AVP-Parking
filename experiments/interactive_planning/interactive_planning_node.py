#!/usr/bin/env python3

"""Interactive AVP planning and kinematic playback."""

import json
import math
import time

from bisect import bisect_right

from direction_aware_playback import (
    DirectionAwarePlayback,
    DirectionAwarePlaybackClock,
)
import multiprocessing

from concurrent.futures import ProcessPoolExecutor

from planning_process_worker import (
    initialize_worker,
    warmup,
    plan_scenario,
)

import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
)

from std_msgs.msg import String
from std_srvs.srv import Trigger, SetBool

from geometry_msgs.msg import Point, TransformStamped
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster

from avp_planning.visualization.map_marker_builder import build_map_markers

from runtime_request_demo import create_runtime

from avp_planning_core.planning.runtime_planning_session import (
    RuntimePlanningSession,
)

from avp_planning_core.kinematics.kinematic_bicycle import (
    KinematicBicycle,
)

from avp_planning_core.models.vehicle import VehicleState
from avp_planning_core.models.enums import (
    MovementDirection,
    ParkingMode,
)

from avp_planning_core.collision.collision_geometry import (
    polygon_to_shapely,
)

from avp_planning.visualization.vehicle_marker_builder import (
    build_vehicle_markers,
)

from avp_planning.adapters.geometry_adapter import (
    yaw_to_quaternion,
)


class InteractivePlanningNode(Node):

    def __init__(self):

        super().__init__("avp_interactive_planning_node")

        self.manager, self.builder = create_runtime(interactive=True)

        self.session = RuntimePlanningSession(
            self.manager,
            self.builder,
            enable_reverse_playback=True,
        )

        self.preview_snapshot = self.builder.build(
            self.manager
        )

        self.cfg = (
            self.preview_snapshot.request.configuration
        )

        self.bicycle = KinematicBicycle(
            self.cfg.vehicle_params
        )

        self.worker = ProcessPoolExecutor(
            max_workers=1,
            mp_context=multiprocessing.get_context("spawn"),
            initializer=initialize_worker,
        )

        # Initialize map and configuration before planning.
        self.worker.submit(warmup).result(timeout=60)

        self._process_snapshot = None
        self._process_started = None
        self.future = None

        # Reduce ROS2 publishing overhead while planning.
        self._last_busy_publish = 0.0
        self._busy_publish_period = 1.0

        self.mode = "WAITING"
        self.epoch = None
        self.paused_elapsed = 0.0

        self.rows = []
        self.ds = []
        self.active_name = None

        self._reverse_clock = None

        self.command_message = ""
        self.command_id = None

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.path_pub = self.create_publisher(
            MarkerArray,
            "/avp/planning/path_markers",
            qos,
        )

        self.map_pub = self.create_publisher(
            MarkerArray,
            "/avp/planning/map_markers",
            qos,
        )

        self.vehicle_pub = self.create_publisher(
            MarkerArray,
            "/avp/planning/vehicle_markers",
            qos,
        )

        self.telemetry_pub = self.create_publisher(
            String,
            "/avp/planning/vehicle_telemetry",
            qos,
        )

        self.scenario_pub = self.create_publisher(
            String,
            "/avp/scenario/state",
            qos,
        )

        self.status_pub = self.create_publisher(
            String,
            "/avp/planning/status",
            qos,
        )

        self.metrics_pub = self.create_publisher(
            String,
            "/avp/planning/quality_metrics",
            qos,
        )

        self.tf = TransformBroadcaster(self)

        self.command_sub = self.create_subscription(
            String,
            "/avp/scenario/command",
            self.on_scenario_command,
            10,
        )

        self.plan_srv = self.create_service(
            SetBool,
            "/avp/planning/plan",
            self.on_plan,
        )

        self.parking_mode_srv = self.create_service(
            SetBool,
            "/avp/scenario/set_reverse_parking",
            self.on_set_reverse_parking,
        )

        self._service_handles = []

        callbacks = {
            "/avp/scenario/reset": self.on_reset_scenario,
            "/avp/playback/start": self.on_start,
            "/avp/playback/pause": self.on_pause,
            "/avp/playback/reset": self.on_reset,
            "/avp/playback/replay": self.on_replay,
            "/avp/playback/select_baseline":
                self.on_select_baseline,
            "/avp/playback/select_optimized":
                self.on_select_optimized,
        }

        for name, callback in callbacks.items():

            self._service_handles.append(
                self.create_service(
                    Trigger,
                    name,
                    callback,
                )
            )

        self.create_timer(0.1, self.tick)
        self.create_timer(1.0, self.publish_scene)

        self.publish_scene()

        self.get_logger().info(
            "Interactive planning node ready"
        )

    @property
    def busy(self):

        # Do not access the session while the worker
        # owns it, even if the future has just finished.
        return self.future is not None

    @property
    def editable(self):

        return (
            not self.busy
            and self.mode != "RUNNING"
        )

    @property
    def parking_mode_editable(self):

        # Do not change parking mode during planning,
        # running playback, or paused playback.
        return (
            self.editable
            and self.mode != "PAUSED"
        )

    @staticmethod
    def reply(response, success, message):

        response.success = success
        response.message = message

        return response

    @staticmethod
    def publish_json(publisher, data):

        msg = String()
        msg.data = json.dumps(data)

        publisher.publish(msg)

    def clear_playback(self):

        self._reverse_clock = None

        self.rows = []
        self.ds = []
        self.active_name = None

        self.mode = "WAITING"
        self.epoch = None
        self.paused_elapsed = 0.0

    def invalidate(self):

        self.session.invalidate()
        self.clear_playback()

        self.preview_snapshot = None

        self.publish_scene()

    def on_scenario_command(self, msg):

        self.command_id = None

        if not self.editable:

            self.command_message = (
                "Rejected: planning or playback active"
            )

            return

        try:

            data = json.loads(msg.data)

            self.command_id = data.get("command_id")

            operation = data["operation"]

            if operation == "set_start_pose":

                changed = self.manager.set_start_pose(
                    float(data["x"]),
                    float(data["y"]),
                    math.radians(float(data["yaw_deg"])),
                )

            elif operation == "set_target":

                changed = self.manager.set_target_parking(
                    data["parking_id"]
                )

            elif operation == "set_occupied":

                changed = self.manager.set_parking_occupied(
                    data["parking_id"],
                    data["occupied"],
                )

            else:

                raise ValueError(
                    "Unknown scenario operation"
                )

            if changed:
                self.invalidate()

            self.command_message = (
                "Scenario updated"
                if changed else "No change"
            )

        except Exception as exc:

            self.command_message = (
                type(exc).__name__ + ": " + str(exc)
            )

        self.get_logger().info(self.command_message)

    def on_set_reverse_parking(self, request, response):

        if not self.parking_mode_editable:

            return self.reply(
                response,
                False,
                "Parking mode is locked",
            )

        parking_mode = (
            ParkingMode.REVERSE
            if request.data
            else ParkingMode.FORWARD
        )

        try:

            changed = self.manager.set_parking_mode(
                parking_mode
            )

            if changed:
                self.invalidate()

            self.publish_status()

            message = (
                f"Parking mode: {parking_mode.name}"
                if changed
                else f"Parking mode unchanged: {parking_mode.name}"
            )

            self.get_logger().info(message)

            return self.reply(
                response,
                True,
                message,
            )

        except Exception as exc:

            return self.reply(
                response,
                False,
                type(exc).__name__ + ": " + str(exc),
            )

    def on_reset_scenario(self, request, response):

        if not self.editable:

            return self.reply(
                response,
                False,
                "Scenario is locked",
            )

        self.manager.reset_scenario()
        self.invalidate()

        return self.reply(
            response,
            True,
            "Default scenario restored",
        )

    def on_plan(self, request, response):

        if not self.editable:

            return self.reply(
                response,
                False,
                "Planning or playback active",
            )

        self.clear_playback()
        self.session.invalidate()

        self._last_busy_publish = 0.0

        self._process_started = time.monotonic()

        try:

            self._process_snapshot = self.builder.build(
                self.manager
            )

            pose = self.manager.start_pose

            data = {
                "revision": self.manager.revision,
                "target": self.manager.target_parking_id,
                "occupied": self.manager.occupied_parking_ids,
                "parking_mode": self.manager.parking_mode.name,
                "parent_request_id": (
                    self._process_snapshot.request.context.request_id
                ),
                "x": pose.x,
                "y": pose.y,
                "yaw": pose.yaw,
                "timestamp_ns": (
                    self._process_snapshot.request.context
                    .created_at_ns
                ),
            }

            self.future = self.worker.submit(
                plan_scenario,
                data,
                request.data,
                self._process_started,
            )

        except Exception as exc:

            self.session.accept_process_result(
                self._process_snapshot,
                {
                    "revision": self.manager.revision,
                    "status": "FAILED",
                    "reason": str(exc),
                },
                self._process_started,
            ) if self._process_snapshot is not None else None

            self._process_snapshot = None

            self.publish_scene()

            return self.reply(
                response,
                False,
                str(exc),
            )

        self.publish_scene()

        return self.reply(
            response,
            True,
            "Planning request accepted",
        )

    def poll_planning(self):

        if self.future is None:
            return

        if not self.future.done():
            return

        future = self.future

        try:

            result = future.result()

            success = self.session.accept_process_result(
                self._process_snapshot,
                result,
                self._process_started,
            )

            self._process_snapshot = None

        except Exception as exc:

            success = False
            self.session.invalidate()

            self.get_logger().error(str(exc))

        finally:

            self.future = None

        if (
            success
            and self.session.playback_allowed
            and self.load_active_path()
        ):

            self.get_logger().info(
                "Planning READY | "
                + str(self.session.elapsed_sec)
                + " s"
            )

        elif success:

            self.clear_playback()

            self.get_logger().warning(
                "Planning READY | Playback unavailable"
            )

        else:

            self.clear_playback()

            self.get_logger().warning(
                "Planning unsuccessful: "
                + self.session.reason
            )

        self.publish_scene()

    def load_active_path(self):

        if not self.session.playback_allowed:

            self.clear_playback()
            return False

        path = self.session.get_active_path()

        if path is None:

            self.clear_playback()
            return False

        self._reverse_clock = None

        if self.session.parking_mode is ParkingMode.REVERSE:

            snapshot = self.session.get_snapshot()

            if snapshot is None:

                self.clear_playback()
                return False

            try:

                bicycle = KinematicBicycle(
                    snapshot.request.configuration.vehicle_params
                )

                timeline = DirectionAwarePlayback(
                    path,
                    bicycle,
                    forward_speed_mps=1.0,
                    reverse_speed_mps=1.0,
                    cusp_stop_sec=1.0,
                )

                self._reverse_clock = (
                    DirectionAwarePlaybackClock(timeline)
                )

            except (TypeError, ValueError, ArithmeticError) as exc:

                self.clear_playback()

                self.get_logger().error(
                    "Reverse playback initialization failed: "
                    + str(exc)
                )

                return False

            self.get_logger().info(
                "Reverse playback timeline READY | "
                f"Length: {path.length_m:.6f} m | "
                f"Duration: {timeline.duration_sec:.6f} s | "
                f"Cusps: {len(timeline.cusp_distances_m)}"
            )

        self.active_name = self.session.active_trajectory

        self.rows = [
            (
                p.pose,
                p.direction.name,
                p.curvature,
                p.accumulated_distance_m,
            )
            for p in path.points
        ]

        self.ds = [r[3] for r in self.rows]

        self.mode = "WAITING"
        self.epoch = None
        self.paused_elapsed = 0.0

        return True

    def ready(self):

        if (
            self.busy
            or not self.session.playback_allowed
            or not self.rows
        ):
            return False

        if self.session.parking_mode is ParkingMode.REVERSE:

            return (
                self._reverse_clock is not None
                and self._reverse_clock.playback.path
                is self.session.get_active_path()
            )

        return self._reverse_clock is None

    def select_trajectory(self, name, response):

        if not self.ready() or self.mode == "RUNNING":

            return self.reply(
                response,
                False,
                "Trajectory selection unavailable",
            )

        if not self.session.select_trajectory(name):

            return self.reply(
                response,
                False,
                name + " unavailable",
            )

        if not self.load_active_path():

            self.publish_scene()

            return self.reply(
                response,
                False,
                "Trajectory playback initialization failed",
            )

        self.publish_scene()

        return self.reply(
            response,
            True,
            name + " selected",
        )

    def on_select_baseline(self, request, response):

        return self.select_trajectory(
            "BASELINE", response
        )

    def on_select_optimized(self, request, response):

        return self.select_trajectory(
            "OPTIMIZED", response
        )

    def on_start(self, request, response):

        if (
            not self.ready()
            or self.mode not in ("WAITING", "PAUSED")
        ):

            return self.reply(
                response,
                False,
                "No playable trajectory",
            )

        if self._reverse_clock is not None:

            self._reverse_clock.start(
                time.monotonic()
            )

            self.mode = self._reverse_clock.mode

            return self.reply(
                response,
                True,
                "Playback started/resumed",
            )

        self.epoch = (
            time.monotonic() - self.paused_elapsed
        )

        self.mode = "RUNNING"

        return self.reply(
            response,
            True,
            "Playback started/resumed",
        )

    def on_pause(self, request, response):

        if not self.ready() or self.mode != "RUNNING":

            return self.reply(
                response,
                False,
                "Playback is not running",
            )

        if self._reverse_clock is not None:

            self._reverse_clock.pause(
                time.monotonic()
            )

            self.mode = self._reverse_clock.mode

            return self.reply(
                response,
                True,
                self.mode,
            )

        self.paused_elapsed = min(
            self.ds[-1],
            max(0.0, time.monotonic()-self.epoch),
        )

        self.mode = (
            "COMPLETE"
            if self.paused_elapsed >= self.ds[-1]
            else "PAUSED"
        )

        return self.reply(
            response,
            True,
            self.mode,
        )

    def on_reset(self, request, response):

        if not self.ready():

            return self.reply(
                response,
                False,
                "No valid trajectory",
            )

        if self._reverse_clock is not None:

            self._reverse_clock.reset()

            self.mode = self._reverse_clock.mode

            return self.reply(
                response,
                True,
                "Reset to start pose",
            )

        self.mode = "WAITING"
        self.epoch = None
        self.paused_elapsed = 0.0

        return self.reply(
            response,
            True,
            "Reset to start pose",
        )

    def on_replay(self, request, response):

        if not self.ready():

            return self.reply(
                response,
                False,
                "No valid trajectory",
            )

        if self._reverse_clock is not None:

            self._reverse_clock.replay(
                time.monotonic()
            )

            self.mode = self._reverse_clock.mode

            return self.reply(
                response,
                True,
                "Replay started",
            )

        self.paused_elapsed = 0.0
        self.epoch = time.monotonic()
        self.mode = "RUNNING"

        return self.reply(
            response,
            True,
            "Replay started",
        )

    def pose_at(self, distance):

        if distance >= self.ds[-1]:
            return self.rows[-1][0]

        index = min(
            len(self.ds)-2,
            max(
                0,
                bisect_right(self.ds, distance)-1,
            ),
        )

        row = self.rows[index]

        delta = math.atan(
            self.cfg.vehicle_params.wheel_base
            * row[2]
        )

        limit = self.cfg.vehicle_params.max_steer_angle

        delta = max(-limit, min(limit, delta))

        return self.bicycle.propagate(
            row[0],
            max(0.0, distance-self.ds[index]),
            delta,
        )

    def marker(self, ns, marker_id, kind, color):

        marker = Marker()

        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = ns
        marker.id = marker_id

        marker.type = kind
        marker.action = Marker.ADD

        marker.pose.orientation.w = 1.0

        (
            marker.color.r,
            marker.color.g,
            marker.color.b,
        ) = color

        marker.color.a = 1.0

        return marker

    @staticmethod
    def delete_all():

        marker = Marker()
        marker.header.frame_id = "map"
        marker.action = Marker.DELETEALL

        return marker

    def polygon_marker(
        self, ns, marker_id, boundary, color, z=0.08
    ):

        marker = self.marker(
            ns,
            marker_id,
            Marker.LINE_STRIP,
            color,
        )

        marker.scale.x = 0.08

        polygon = polygon_to_shapely(boundary)

        marker.points = [
            Point(x=float(x), y=float(y), z=z)
            for x, y in polygon.exterior.coords
        ]

        return marker

    def text_marker(self, ns, marker_id, x, y, text):

        marker = self.marker(
            ns,
            marker_id,
            Marker.TEXT_VIEW_FACING,
            (1.0, 1.0, 1.0),
        )

        marker.pose.position.x = float(x)
        marker.pose.position.y = float(y)
        marker.pose.position.z = 0.3

        marker.scale.z = 0.4
        marker.text = text

        return marker

    def drop_off_ui_state(self):

        from avp_planning_core.scenario.runtime_drop_off import (
            build_drop_off_zones,
            validate_drop_off,
        )

        from avp_planning_core.collision.continuous_collision_checker import (
            ContinuousCollisionChecker,
        )

        revision = self.manager.revision

        if getattr(
            self, "_drop_off_ui_revision", None
        ) == revision:

            return self._cached_drop_off_ui_state

        zones = build_drop_off_zones(
            self.builder.repository
        )

        presets = [
            {
                "id": zone.drop_off_id,
                "lanelet_id": zone.lanelet_id,
                "x": zone.nominal_pose.x,
                "y": zone.nominal_pose.y,
                "yaw_deg": math.degrees(
                    zone.nominal_pose.yaw
                ),
            }
            for zone in zones
        ]

        validation = {
            "valid": False,
            "id": "",
            "lanelet_id": None,
            "reason": "",
        }

        options = getattr(
            self, "_drop_off_ui_options", {}
        )

        self.preview_snapshot = None
        goal_preview = None

        try:

            snapshot = self.builder.build(
                self.manager
            )

            request = snapshot.request
            cfg = request.configuration

            self.preview_snapshot = snapshot

            goal_pose = request.resolved_mission.goal_pose

            goal_preview = {
                "revision": snapshot.revision,
                "parking_id":
                    request.resolved_mission.mission.target_parking_id,
                "parking_mode":
                    request.resolved_mission.mission.parking_mode.name,
                "x": goal_pose.x,
                "y": goal_pose.y,
                "yaw_deg": math.degrees(goal_pose.yaw),
            }

            options = {
                "motion_policy":
                    cfg.constraints.motion_policy.name,

                "search_timeout_sec":
                    cfg.hybrid_astar.timeout_sec,

                "overall_timeout_sec":
                    cfg.mission_execution.overall_timeout_sec,
            }

            self._drop_off_ui_options = options

            checker = ContinuousCollisionChecker(
                request
            )

            zone = validate_drop_off(
                self.builder.repository,
                checker,
                request,
            )

            validation = {
                "valid": True,
                "id": zone.drop_off_id,
                "lanelet_id": zone.lanelet_id,
                "reason": "",
            }

        except Exception as exc:

            validation["reason"] = str(exc)

        state = {
            "drop_off_zones": presets,
            "drop_off_validation": validation,
            "planning_options": options,
            "goal_preview": goal_preview,
        }

        self._cached_drop_off_ui_state = state
        self._drop_off_ui_revision = revision

        return state


    def build_drop_off_markers(self, frame_id):

        import math

        from geometry_msgs.msg import Point
        from visualization_msgs.msg import Marker

        from avp_planning_core.scenario.runtime_drop_off import (
            build_drop_off_zones,
        )

        zones = build_drop_off_zones(
            self.builder.repository
        )

        markers = []

        def make_marker(namespace, marker_id, marker_type):

            marker = Marker()

            marker.header.frame_id = frame_id
            marker.ns = namespace
            marker.id = marker_id
            marker.type = marker_type
            marker.action = Marker.ADD

            marker.pose.orientation.w = 1.0

            marker.color.r = 0.02
            marker.color.g = 0.85
            marker.color.b = 1.0
            marker.color.a = 1.0

            return marker

        for index, zone in enumerate(zones):

            pose = zone.nominal_pose

            # Drop-off boundary.
            boundary = make_marker(
                "drop_off_boundaries",
                index,
                Marker.LINE_STRIP,
            )

            boundary.scale.x = 0.12

            boundary.points = [
                Point(
                    x=float(x),
                    y=float(y),
                    z=0.22,
                )
                for x, y in zone.polygon.exterior.coords
            ]

            markers.append(boundary)

            # Drop-off label.
            label = make_marker(
                "drop_off_labels",
                index,
                Marker.TEXT_VIEW_FACING,
            )

            label.text = (
                zone.drop_off_id.replace("_", "-")
                + " | L"
                + str(zone.lanelet_id)
            )

            label.pose.position.x = (
                pose.x - 1.25 * math.sin(pose.yaw)
            )

            label.pose.position.y = (
                pose.y + 1.25 * math.cos(pose.yaw)
            )

            label.pose.position.z = 0.65
            label.scale.z = 0.32

            markers.append(label)

            # Nominal pose and forward orientation.
            arrow = make_marker(
                "drop_off_orientation",
                index,
                Marker.ARROW,
            )

            arrow.points = [
                Point(
                    x=float(pose.x),
                    y=float(pose.y),
                    z=0.30,
                ),
                Point(
                    x=float(
                        pose.x + 1.5 * math.cos(pose.yaw)
                    ),
                    y=float(
                        pose.y + 1.5 * math.sin(pose.yaw)
                    ),
                    z=0.30,
                ),
            ]

            arrow.scale.x = 0.10
            arrow.scale.y = 0.25
            arrow.scale.z = 0.30

            markers.append(arrow)

        return markers


    def publish_map(self):

        revision = self.manager.revision

        # Rebuild geometry only when the scenario changes.
        if getattr(
            self, "_map_marker_revision", None
        ) != revision:

            # Reuse the request snapshot constructed for
            # scenario UI state. The result is revision-cached.
            self.drop_off_ui_state()

            scenario = (
                self.manager.build_scenario_config()
            )

            context = self.builder.build_map_context(
                scenario
            )

            lanelet_map = (
                self.builder.repository.get_lanelet_map()
            )

            # Reuse the original PP02.06 visualization.
            base_markers = build_map_markers(
                context,
                lanelet_map,
            )

            markers = [self.delete_all()]

            markers.extend(base_markers.markers)

            markers.extend(
                self.build_drop_off_markers(
                    context.metadata.frame_id
                )
            )

            target = self.manager.target_parking_id

            # Additional interactive target highlight.
            for area in context.parking_areas:

                if area.parking_id != target:
                    continue

                target_marker = self.polygon_marker(
                    "target_parking",
                    0,
                    area.boundary,
                    (0.1, 0.5, 1.0),
                    z=0.20,
                )

                target_marker.scale.x = 0.12

                markers.append(target_marker)

                center = polygon_to_shapely(
                    area.boundary
                ).centroid

                target_label = self.text_marker(
                    "target_parking_label",
                    0,
                    center.x,
                    center.y,
                    "TARGET " + target,
                )

                target_label.pose.position.z = 0.75
                target_label.color.r = 0.1
                target_label.color.g = 0.6
                target_label.color.b = 1.0

                markers.append(target_label)

                break

            snapshot = self.preview_snapshot

            if (
                snapshot is not None
                and snapshot.revision == revision
            ):

                goal = (
                    snapshot.request
                    .resolved_mission.goal_pose
                )

                # Arrow represents the vehicle heading,
                # not its movement direction.
                arrow_length = 1.4

                goal_arrow = self.marker(
                    "parking_goal_heading",
                    0,
                    Marker.ARROW,
                    (0.15, 0.9, 0.35),
                )

                goal_arrow.header.frame_id = (
                    context.metadata.frame_id
                )

                goal_arrow.scale.x = 0.10
                goal_arrow.scale.y = 0.23
                goal_arrow.scale.z = 0.25

                goal_arrow.points = [
                    Point(
                        x=goal.x,
                        y=goal.y,
                        z=0.50,
                    ),
                    Point(
                        x=goal.x + arrow_length * math.cos(goal.yaw),
                        y=goal.y + arrow_length * math.sin(goal.yaw),
                        z=0.50,
                    ),
                ]

                markers.append(goal_arrow)

            self._cached_map_markers = MarkerArray(
                markers=markers
            )

            self._map_marker_revision = revision

            self.get_logger().info(
                f"Map visualization updated | "
                f"revision={revision} | "
                f"markers={len(markers)}"
            )

        # Republish cached markers for RViz2.
        self.map_pub.publish(
            self._cached_map_markers
        )

    def _reverse_path_markers(self, path):
        """Render a validated mixed-direction path.

        Visualization only: preserve the certified path,
        direction labels, cusp poses and arc lengths.
        No planning or playback state is modified.
        """

        if len(path.points) < 2:
            return []

        colors = {
            MovementDirection.FORWARD: (
                0.15, 0.85, 0.40
            ),
            MovementDirection.REVERSE: (
                1.0, 0.60, 0.05
            ),
        }

        namespaces = {
            MovementDirection.FORWARD:
                "reverse_parking_forward_path",
            MovementDirection.REVERSE:
                "reverse_parking_reverse_path",
        }

        markers = []
        cusp_points = []

        previous_direction = None
        run_marker = None

        # Visualization sampling resolution only.
        # The original certified PlanningPath is unchanged.
        render_step_m = 0.10

        wheelbase = self.cfg.vehicle_params.wheel_base

        def point(pose):
            return Point(
                x=float(pose.x),
                y=float(pose.y),
                z=0.45,
            )

        for a, b in zip(
            path.points,
            path.points[1:],
        ):

            direction = a.direction

            if direction not in colors:
                raise ValueError(
                    "Invalid moving path direction"
                )

            distance = (
                b.accumulated_distance_m
                - a.accumulated_distance_m
            )

            if (
                not math.isfinite(distance)
                or distance <= 0.0
            ):
                raise ValueError(
                    "Invalid visualization arc length"
                )

            # A direction change occurs at the shared
            # boundary pose, not at an interpolated point.
            if direction is not previous_direction:

                if previous_direction is not None:
                    cusp_points.append(point(a.pose))

                run_marker = self.marker(
                    namespaces[direction],
                    700 + len(markers),
                    Marker.LINE_STRIP,
                    colors[direction],
                )

                run_marker.scale.x = 0.16

                run_marker.points = [
                    point(a.pose)
                ]

                markers.append(run_marker)

            steering = math.atan(
                wheelbase * a.curvature
            )

            sign = (
                1.0
                if direction is MovementDirection.FORWARD
                else -1.0
            )

            sample_count = max(
                1,
                math.ceil(distance / render_step_m),
            )

            # Use the same signed bicycle propagation
            # as the original planning geometry.
            for j in range(1, sample_count):

                ds = (
                    sign * distance * j / sample_count
                )

                pose = self.bicycle.propagate(
                    a.pose,
                    ds,
                    steering,
                )

                run_marker.points.append(
                    point(pose)
                )

            # Preserve every original segment endpoint.
            run_marker.points.append(
                point(b.pose)
            )

            previous_direction = direction

        if cusp_points:

            cusp_marker = self.marker(
                "reverse_parking_cusps",
                900,
                Marker.SPHERE_LIST,
                (1.0, 0.15, 0.15),
            )

            cusp_marker.scale.x = 0.30
            cusp_marker.scale.y = 0.30
            cusp_marker.scale.z = 0.30

            for cusp in cusp_points:
                cusp.z = 0.55

            cusp_marker.points = cusp_points

            markers.append(cusp_marker)

        return markers


    def publish_paths(self):

        markers = [self.delete_all()]

        if (
            not self.busy
            and self.session.status == "READY"
            and self.manager.parking_mode
                is ParkingMode.REVERSE
        ):

            snapshot = self.session.get_snapshot()

            if (
                snapshot is not None
                and snapshot.revision == self.manager.revision
                and "BASELINE"
                    in self.session.available_trajectories
            ):

                available = (
                    self.session.available_trajectories
                )

                active = self.session.active_trajectory

                # Preserve the original R6 appearance
                # when only the baseline is available.
                if "OPTIMIZED" not in available:

                    markers.extend(
                        self._reverse_path_markers(
                            self.session.get_path("BASELINE")
                        )
                    )

                else:

                    # Draw the reference trajectory first,
                    # then the selected trajectory above it.
                    ordered = sorted(
                        available,
                        key=lambda name: name == active,
                    )

                    for name in ordered:

                        path = self.session.get_path(name)

                        path_markers = (
                            self._reverse_path_markers(path)
                        )

                        for marker in path_markers:

                            # Separate baseline and optimized
                            # namespaces without modifying
                            # the original path geometry.
                            if name == "OPTIMIZED":

                                marker.ns = marker.ns.replace(
                                    "reverse_parking_",
                                    "reverse_optimized_",
                                    1,
                                )

                            if name != active:

                                # The inactive path is a
                                # muted comparison reference.
                                marker.color.r = 0.60
                                marker.color.g = 0.65
                                marker.color.b = 0.70
                                marker.color.a = 0.50

                                if marker.type == Marker.LINE_STRIP:

                                    marker.scale.x = 0.20

                                    for point in marker.points:
                                        point.z = 0.40

                                elif marker.type == Marker.SPHERE_LIST:

                                    marker.scale.x = 0.22
                                    marker.scale.y = 0.22
                                    marker.scale.z = 0.22

                                    for point in marker.points:
                                        point.z = 0.50

                        markers.extend(path_markers)

        elif not self.busy and self.session.playback_allowed:

            # Forward visualization uses the same active/reference
            # style as reverse parking. Path geometry is unchanged.
            active_name = self.session.active_trajectory

            active_color = (0.15, 0.85, 0.40)

            reference_color = (0.60, 0.65, 0.70)

            # Publish inactive reference paths before the active path.
            ordered_names = sorted(
                self.session.available_trajectories,
                key=lambda name: name == active_name,
            )

            for name in ordered_names:

                path = self.session.get_path(name)

                active = (
                    name == active_name
                )

                marker = self.marker(
                    name.lower() + "_path",
                    700,
                    Marker.LINE_STRIP,
                    active_color if active else reference_color,
                )

                marker.color.a = (
                    1.0 if active else 0.5
                )

                marker.scale.x = (
                    0.16 if active else 0.20
                )

                marker.points = [
                    Point(
                        x=p.pose.x,
                        y=p.pose.y,
                        z=0.45 if active else 0.40,
                    )
                    for p in path.points
                ]

                markers.append(marker)

        self.path_pub.publish(
            MarkerArray(markers=markers)
        )

    def publish_scene(self):

        # Scenario mutation is blocked during planning.
        # Avoid accessing shared builder/session objects
        # while the worker is active.
        if not self.busy:
            self.publish_map()

        self.publish_paths()

    def publish_status(self):

        pose = self.manager.start_pose

        self.publish_json(
            self.scenario_pub,
            {
                "revision": self.manager.revision,
                "start": {
                    "x": pose.x,
                    "y": pose.y,
                    "yaw_deg": math.degrees(pose.yaw),
                },
                "target": self.manager.target_parking_id,
                "occupied": self.manager.occupied_parking_ids,
                "parking_ids": self.builder.parking_ids,
                "parking_mode": self.manager.parking_mode.name,
                "parking_mode_editable": self.parking_mode_editable,
                "editable": self.editable,
                **self.drop_off_ui_state(),
                "command_id": self.command_id,
                "message": self.command_message,
            },
        )

        if self.busy:

            status = "PLANNING"
            reason = ""
            available = ()
            smoothing = "PENDING"
            elapsed = None
            metrics = {}

        else:

            status = self.session.status
            reason = self.session.reason
            available = self.session.available_trajectories
            smoothing = self.session.get_smoothing_status()
            elapsed = self.session.elapsed_sec

            metrics = {
                name: self.session.get_quality_metrics(name)
                for name in available
            }

        # Steering adjustment statistics for the
        # currently validated planning result.
        steering_counts = {
            "threshold_deg": None,
            "baseline": None,
            "optimized": None,
            "active": None,
            "reduction": None,
            "reduction_pct": None,
        }

        if status == "READY":

            baseline_metrics = metrics.get("BASELINE") or {}
            optimized_metrics = metrics.get("OPTIMIZED") or {}
            active_metrics = metrics.get(self.active_name) or {}

            baseline_count = baseline_metrics.get(
                "steering_count"
            )

            optimized_count = optimized_metrics.get(
                "steering_count"
            )

            steering_counts["threshold_deg"] = (
                baseline_metrics.get(
                    "steering_count_threshold_deg"
                )
            )

            steering_counts["baseline"] = baseline_count
            steering_counts["optimized"] = optimized_count

            steering_counts["active"] = active_metrics.get(
                "steering_count"
            )

            if (
                baseline_count is not None
                and optimized_count is not None
            ):

                reduction = baseline_count - optimized_count

                steering_counts["reduction"] = reduction

                if baseline_count > 0:

                    steering_counts["reduction_pct"] = (
                        100.0 * reduction / baseline_count
                    )

        self.publish_json(
            self.status_pub,
            {
                "status": status,
                "reason": reason,
                "revision": self.manager.revision,
                "elapsed_sec": elapsed,
                "smoothing": smoothing,
                "available": available,
                "active": self.active_name,
                "playback": self.mode,
                "steering_counts": steering_counts,
            },
        )

        self.publish_json(
            self.metrics_pub,
            {
                "revision": self.manager.revision,
                "active": self.active_name,
                "metrics": metrics,
            },
        )

    def tick(self):

        self.poll_planning()

        if self.busy:

            now = time.monotonic()

            if (
                now - self._last_busy_publish
                < self._busy_publish_period
            ):
                return

            self._last_busy_publish = now

        ready = self.ready()

        reverse_sample = None

        if ready and self._reverse_clock is not None:

            reverse_sample = self._reverse_clock.advance(
                time.monotonic()
            )

            self.mode = self._reverse_clock.mode

            length = (
                self._reverse_clock.playback.path.length_m
            )

            distance = reverse_sample.distance_m

            pose = reverse_sample.state.pose

            curvature = reverse_sample.curvature

            goal = (
                self.session.get_snapshot()
                .request.resolved_mission.goal_pose
            )

            planning = (
                self.active_name + " | VALIDATED"
            )

            # Keep the control state RUNNING at a cusp.
            # The sample still reports STATIONARY and zero speed.
            phase = self.mode

        elif ready:

            length = self.ds[-1]

            if self.mode == "RUNNING":

                distance = min(
                    length,
                    max(
                        0.0,
                        time.monotonic()-self.epoch,
                    ),
                )

                if distance >= length:
                    self.mode = "COMPLETE"

            elif self.mode == "PAUSED":

                distance = self.paused_elapsed

            elif self.mode == "COMPLETE":

                distance = length

            else:

                distance = 0.0

            pose = self.pose_at(distance)

            moving = self.mode == "RUNNING"

            index = min(
                len(self.ds)-2,
                max(
                    0,
                    bisect_right(self.ds, distance)-1,
                ),
            )

            curvature = (
                self.rows[index][2] if moving else 0.0
            )

            goal = (
                self.session.get_snapshot()
                .request.resolved_mission.goal_pose
            )

            planning = (
                self.active_name + " | VALIDATED"
            )

            phase = self.mode

        else:

            pose = self.manager.start_pose

            length = 0.0
            distance = 0.0
            curvature = 0.0
            moving = False

            goal = None

            planning = (
                "PLANNING"
                if self.busy else self.session.status
            )

            phase = "UNAVAILABLE"

        if reverse_sample is not None:

            state = reverse_sample.state

        else:

            state = VehicleState(
                pose=pose,
                speed_mps=1.0 if moving else 0.0,
                direction=(
                    MovementDirection.FORWARD
                    if moving else MovementDirection.STATIONARY
                ),
            )

        stamp = self.get_clock().now().to_msg()

        transform = TransformStamped()

        transform.header.frame_id = "map"
        transform.header.stamp = stamp
        transform.child_frame_id = "base_link"

        transform.transform.translation.x = pose.x
        transform.transform.translation.y = pose.y

        transform.transform.rotation = yaw_to_quaternion(
            pose.yaw
        )

        self.tf.sendTransform(transform)

        self.vehicle_pub.publish(
            build_vehicle_markers(
                state,
                self.cfg.vehicle_params,
                stamp,
            )
        )

        steering = math.degrees(math.atan(
            self.cfg.vehicle_params.wheel_base
            * curvature
        ))

        values = [
            f"{pose.x:.3f} m",
            f"{pose.y:.3f} m",
            f"{math.degrees(pose.yaw):.2f} deg",
            f"{state.speed_mps:.2f} m/s",
            f"{steering:.2f} deg",
            f"{curvature:.4f} 1/m",
            state.direction.name,
            f"{length:.3f} m",
            f"{distance:.3f} m",
            f"{length-distance:.3f} m",
            f"{100*distance/length if length else 0:.1f}%",
            self.manager.target_parking_id,
            planning,
            phase,
            (
                f"{math.hypot(pose.x-goal.x, pose.y-goal.y):.3f} m"
                if goal is not None else "N/A"
            ),
            (
                f"{math.degrees(abs(math.remainder(pose.yaw-goal.yaw, math.tau))):.2f} deg"
                if goal is not None else "N/A"
            ),
        ]

        self.publish_json(
            self.telemetry_pub,
            values,
        )

        self.publish_status()

    def close(self):

        self.worker.shutdown(
            wait=True,
            cancel_futures=True,
        )


def main():

    rclpy.init()

    node = None

    try:

        node = InteractivePlanningNode()

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        if node is not None:

            node.close()
            node.destroy_node()

        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
