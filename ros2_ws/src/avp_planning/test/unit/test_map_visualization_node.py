"""ROS2 node regression for cached static-map publishing and late subscribers."""
from collections import Counter
from pathlib import Path
import time
from unittest.mock import patch
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, ReliabilityPolicy, DurabilityPolicy
from rclpy.serialization import serialize_message, deserialize_message
from visualization_msgs.msg import MarkerArray
from avp_planning.nodes import map_visualization_node as vis


@pytest.fixture
def ros_context():
    rclpy.init(args=[])
    try:
        yield
    finally:
        rclpy.try_shutdown()


@pytest.fixture
def overrides():
    root = next(p for p in Path(__file__).resolve().parents
                if (p / "simulation/maps/avp_parking_v1/avp_parking_v1.osm").is_file())
    base = root / "simulation/maps/avp_parking_v1"
    paths = {
        "map_path": base / "avp_parking_v1.osm",
        "scenario_path": base / "scenarios/default.yaml",
        "vehicle_params_path": root / "ros2_ws/src/avp_planning/config/vehicle_params.yaml",
    }
    return [Parameter(k, value=str(v)) for k, v in paths.items()]


def test_static_qos():
    qos = vis.create_map_marker_qos()
    assert qos.history == HistoryPolicy.KEEP_LAST
    assert qos.depth == 1
    assert qos.reliability == ReliabilityPolicy.RELIABLE
    assert qos.durability == DurabilityPolicy.TRANSIENT_LOCAL


@pytest.mark.parametrize("retained_only", [True, False], ids=["retained", "periodic"])
def test_transport_uses_cached_wire_data(ros_context, overrides, retained_only):
    received = []
    producer = consumer = executor = None
    with patch.object(vis, "LaneletMapRepository", wraps=vis.LaneletMapRepository) as repository, \
         patch.object(vis, "build_map_markers", wraps=vis.build_map_markers) as build:
        try:
            producer = vis.MapVisualizationNode(parameter_overrides=overrides)
            assert producer.get_name() == "avp_planning_map_visualizer"
            timers = list(producer.timers)
            assert len(timers) == 1
            assert timers[0].timer_period_ns == 1_000_000_000
            if retained_only:
                # Isolate TRANSIENT_LOCAL from periodic retransmission.
                timers[0].cancel()
            cached = producer._marker_array
            wire = deserialize_message(serialize_message(cached), MarkerArray)
            consumer = Node("avp_visualization_persistent_test_subscriber")
            sub = consumer.create_subscription(MarkerArray, vis.MARKER_TOPIC,
                                               received.append, vis.create_map_marker_qos())
            executor = SingleThreadedExecutor()
            executor.add_node(producer)
            executor.add_node(consumer)
            needed = 1 if retained_only else 3
            deadline = time.monotonic() + 10.0
            while len(received) < needed and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.1)
            assert len(received) >= needed
            assert all(msg == wire for msg in received)
            assert len(wire.markers) == 112
            assert len(Counter(m.ns for m in wire.markers)) == 14
            assert producer._marker_array is cached
            assert repository.call_count == 1
            assert build.call_count == 1
        finally:
            if executor is not None:
                if consumer is not None:
                    executor.remove_node(consumer)
                if producer is not None:
                    executor.remove_node(producer)
                executor.shutdown()
            if consumer is not None:
                consumer.destroy_node()
            if producer is not None:
                producer.destroy_node()


def test_missing_required_path(ros_context):
    with pytest.raises(ValueError, match="Required path parameter"):
        vis.MapVisualizationNode()


def test_missing_map_file(ros_context, overrides, tmp_path):
    bad = [Parameter("map_path", value=str(tmp_path / "missing.osm"))
           if p.name == "map_path" else p for p in overrides]
    with pytest.raises(FileNotFoundError, match="map_path"):
        vis.MapVisualizationNode(parameter_overrides=bad)
