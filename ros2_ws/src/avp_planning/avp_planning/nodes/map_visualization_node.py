"""Static repository-backed map visualization node."""

from collections import Counter
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)

from visualization_msgs.msg import MarkerArray

from avp_planning_core.config.loader import (
    load_vehicle_parameters,
)
from avp_planning_core.map.lanelet_map_repository import (
    LaneletMapRepository,
)
from avp_planning.visualization.map_marker_builder import (
    build_map_markers,
)


NODE_NAME = "avp_planning_map_visualizer"
MARKER_TOPIC = "/avp/planning/map_markers"


def create_map_marker_qos() -> QoSProfile:
    """Return QoS for a static, retained MarkerArray."""

    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )


class MapVisualizationNode(Node):
    """Load geometry once and periodically publish cached markers."""

    def __init__(self, *, parameter_overrides=None):
        super().__init__(
            NODE_NAME,
            parameter_overrides=parameter_overrides,
        )

        try:
            self._initialize()

        except Exception:
            self.destroy_node()
            raise

    def _declare_parameters(self):
        self.declare_parameter("map_path", "")
        self.declare_parameter("scenario_path", "")
        self.declare_parameter("vehicle_params_path", "")

        self.declare_parameter(
            "map_id",
            "avp_parking_v1",
        )

        self.declare_parameter(
            "map_version",
            "1.0.0",
        )

        self.declare_parameter("frame_id", "map")
        self.declare_parameter("origin_latitude", 0.0)
        self.declare_parameter("origin_longitude", 0.0)
        self.declare_parameter("origin_altitude", 0.0)

    def _required_path(self, parameter_name):
        value = self.get_parameter(
            parameter_name
        ).value

        if not isinstance(value, str) or not value.strip():
            raise ValueError(
                f"Required path parameter: {parameter_name}"
            )

        path = Path(value).expanduser()

        if not path.is_file():
            raise FileNotFoundError(
                f"{parameter_name}: {path}"
            )

        return path.resolve()

    def _initialize(self):
        self._declare_parameters()

        map_path = self._required_path("map_path")

        scenario_path = self._required_path(
            "scenario_path"
        )

        vehicle_path = self._required_path(
            "vehicle_params_path"
        )

        vehicle_params = load_vehicle_parameters(
            vehicle_path
        )

        self._repository = LaneletMapRepository(
            map_path=map_path,
            scenario_path=scenario_path,
            vehicle_params=vehicle_params,
            map_id=self.get_parameter("map_id").value,
            map_version=self.get_parameter(
                "map_version"
            ).value,
            frame_id=self.get_parameter(
                "frame_id"
            ).value,
            origin_latitude=self.get_parameter(
                "origin_latitude"
            ).value,
            origin_longitude=self.get_parameter(
                "origin_longitude"
            ).value,
            origin_altitude=self.get_parameter(
                "origin_altitude"
            ).value,
        )

        context = self._repository.get_map_context()

        lanelet_map = self._repository.get_lanelet_map()

        self._marker_array = build_map_markers(
            context,
            lanelet_map,
        )

        if not self._marker_array.markers:
            raise RuntimeError(
                "Map marker generation returned no markers"
            )

        # A zero timestamp is intentional for static markers.
        # The fixed frame is provided by the repository metadata.

        self._publisher = self.create_publisher(
            MarkerArray,
            MARKER_TOPIC,
            create_map_marker_qos(),
        )

        self._publisher.publish(
            self._marker_array
        )

        # Republish cached markers for RViz2 namespace recovery.
        self._publish_timer = self.create_timer(
            1.0,
            self._republish_markers,
        )

        counts = Counter(
            marker.ns
            for marker in self._marker_array.markers
        )

        logger = self.get_logger()

        logger.info(
            f"Map ID: {context.metadata.map_id}"
        )

        logger.info(
            f"Map version: {context.metadata.map_version}"
        )

        logger.info(
            f"Map SHA256: {context.metadata.map_sha256}"
        )

        logger.info(
            f"Scenario ID: {context.scenario_id}"
        )

        logger.info(
            f"Scenario SHA256: {context.scenario_sha256}"
        )

        logger.info(
            f"Frame: {context.metadata.frame_id}"
        )

        logger.info(
            f"Road lanelets: {len(context.lanelet_ids)}"
        )

        logger.info(
            f"Parking areas: {len(context.parking_areas)}"
        )

        logger.info(
            f"Static obstacles: "
            f"{len(context.static_obstacles)}"
        )

        logger.info(
            f"Published {len(self._marker_array.markers)} "
            f"markers in {len(counts)} namespaces "
            f"to {MARKER_TOPIC}"
        )

        logger.info(
            "Static map ready: RELIABLE, TRANSIENT_LOCAL, "
            "KEEP_LAST depth=1; cached republish at 1 Hz"
        )


    def _republish_markers(self):
        """Publish the existing cached MarkerArray."""
        self._publisher.publish(
            self._marker_array
        )


def main(args=None):
    """Run the repository-backed visualization node."""

    rclpy.init(args=args)

    node = None

    try:
        node = MapVisualizationNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:
            node.destroy_node()

        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
