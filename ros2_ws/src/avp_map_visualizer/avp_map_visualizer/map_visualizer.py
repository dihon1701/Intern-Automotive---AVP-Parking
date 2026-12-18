import rclpy

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
)

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

from pathlib import Path

from lanelet2 import io
from lanelet2.projection import LocalCartesianProjector


class AVPMapVisualizer(Node):

    def __init__(self):
        super().__init__('avp_map_visualizer')

        # ==========================================
        # 1. LOAD LANELET2 MAP
        # ==========================================

        self.declare_parameter(
            'map_path',
            str(Path.home() / 'avp_parking_base_v3.osm')
        )

        self.map_path = Path(
            self.get_parameter('map_path').value
        ).expanduser()

        if not self.map_path.exists():
            raise FileNotFoundError(
                f'Lanelet2 map not found: {self.map_path}'
            )

        self.projector = LocalCartesianProjector(
            io.Origin(0, 0, 0)
        )

        self.lanelet_map = io.load(
            str(self.map_path),
            self.projector
        )

        self.get_logger().info(
            f'Loaded Lanelet2 map: {self.map_path}'
        )

        # ==========================================
        # 2. MARKER PUBLISHER
        # ==========================================

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.marker_pub = self.create_publisher(
            MarkerArray,
            '/avp/map_markers',
            qos
        )

        self.timer = self.create_timer(
            1.0,
            self.publish_map_markers
        )

        self.get_logger().info(
            'AVP Map Visualizer initialized'
        )

    # ==============================================
    # CREATE LINE MARKER
    # ==============================================

    def create_line_marker(
        self,
        namespace,
        marker_id,
        points,
        color,
        line_width
    ):

        marker = Marker()

        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = namespace
        marker.id = marker_id

        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD

        marker.pose.orientation.w = 1.0

        marker.scale.x = line_width

        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        marker.color.a = 1.0

        for point in points:

            p = Point()

            p.x = float(point.x)
            p.y = float(point.y)
            p.z = float(point.z) + 0.05

            marker.points.append(p)

        return marker

    # ==============================================
    # CREATE POLYGON FILL MARKER
    # ==============================================

    def create_polygon_marker(
        self,
        namespace,
        marker_id,
        polygon_points,
        color,
        alpha
    ):

        marker = Marker()

        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = namespace
        marker.id = marker_id

        marker.type = Marker.TRIANGLE_LIST
        marker.action = Marker.ADD

        marker.pose.orientation.w = 1.0

        marker.scale.x = 1.0
        marker.scale.y = 1.0
        marker.scale.z = 1.0

        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        marker.color.a = alpha

        points = list(polygon_points)

        # Remove duplicated closing point
        if len(points) > 1:
            if (
                abs(points[0].x - points[-1].x) < 1e-6
                and abs(points[0].y - points[-1].y) < 1e-6
            ):
                points = points[:-1]

        if len(points) < 3:
            return marker

        # Calculate polygon signed area
        signed_area = 0.0

        for i in range(len(points)):

            j = (i + 1) % len(points)

            signed_area += (
                points[i].x * points[j].y
                - points[j].x * points[i].y
            )

        # Ensure counter-clockwise vertex order
        if signed_area < 0:
            points.reverse()

        # Triangulate convex polygon using triangle fan
        origin = points[0]

        for i in range(1, len(points) - 1):

            triangle = [
                origin,
                points[i],
                points[i + 1],
            ]

            for point in triangle:

                p = Point()

                p.x = float(point.x)
                p.y = float(point.y)
                p.z = float(point.z) + 0.01

                marker.points.append(p)

        return marker

    # ==============================================
    # CREATE TEXT MARKER
    # ==============================================

    def create_text_marker(
        self,
        namespace,
        marker_id,
        text,
        x,
        y,
        z,
        text_size=0.55
    ):

        marker = Marker()

        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = namespace
        marker.id = marker_id

        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD

        marker.pose.position.x = float(x)
        marker.pose.position.y = float(y)
        marker.pose.position.z = float(z) + 0.5

        marker.pose.orientation.w = 1.0

        marker.scale.z = text_size

        marker.color.r = 1.0
        marker.color.g = 0.2
        marker.color.b = 0.2
        marker.color.a = 1.0

        marker.text = text

        return marker

    # ==============================================
    # PUBLISH MAP MARKERS
    # ==============================================

    def publish_map_markers(self):

        marker_array = MarkerArray()

        # ==========================================
        # 1. LANELET ROAD SURFACES
        # ==========================================

        lanelet_fill_id = 0

        for lanelet in self.lanelet_map.laneletLayer:

            # Construct polygon from left and right boundaries
            left_points = list(lanelet.leftBound)
            right_points = list(lanelet.rightBound)

            polygon = left_points + list(reversed(right_points))

            marker_array.markers.append(
                self.create_polygon_marker(
                    'lanelet_surfaces',
                    lanelet_fill_id,
                    polygon,
                    (0.35, 0.45, 0.55),
                    0.45
                )
            )

            lanelet_fill_id += 1

        # ==========================================
        # 2. LANELET BOUNDARIES AND CENTERLINES
        # ==========================================

        boundary_id = 0
        centerline_id = 0
        lanelet_label_id = 0

        for lanelet in self.lanelet_map.laneletLayer:

            # Left boundary
            marker_array.markers.append(
                self.create_line_marker(
                    'lanelet_boundaries',
                    boundary_id,
                    lanelet.leftBound,
                    (0.9, 0.9, 0.9),
                    0.12
                )
            )

            boundary_id += 1

            # Right boundary
            marker_array.markers.append(
                self.create_line_marker(
                    'lanelet_boundaries',
                    boundary_id,
                    lanelet.rightBound,
                    (0.9, 0.9, 0.9),
                    0.12
                )
            )

            boundary_id += 1

            # Centerline
            marker_array.markers.append(
                self.create_line_marker(
                    'lanelet_centerlines',
                    centerline_id,
                    lanelet.centerline,
                    (1.0, 0.8, 0.0),
                    0.08
                )
            )

            centerline_id += 1

            # Lanelet label
            center_points = list(lanelet.centerline)

            if center_points:

                middle = center_points[len(center_points) // 2]

                marker_array.markers.append(
                    self.create_text_marker(
                        'lanelet_labels',
                        lanelet_label_id,
                        f'L{lanelet.id}',
                        middle.x,
                        middle.y,
                        middle.z
                    )
                )

                lanelet_label_id += 1

        # ==========================================
        # 3. PARKING AREA SURFACES, BOUNDARIES
        #    AND LABELS
        # ==========================================

        parking_fill_id = 0
        parking_boundary_id = 0
        parking_label_id = 0

        for area in self.lanelet_map.areaLayer:

            for boundary in area.outerBound:

                points = list(boundary)

                # Parking surface
                marker_array.markers.append(
                    self.create_polygon_marker(
                        'parking_surfaces',
                        parking_fill_id,
                        points,
                        (0.1, 0.65, 0.9),
                        0.40
                    )
                )

                parking_fill_id += 1

                # Parking boundary
                marker_array.markers.append(
                    self.create_line_marker(
                        'parking_boundaries',
                        parking_boundary_id,
                        boundary,
                        (0.0, 1.0, 0.2),
                        0.15
                    )
                )

                parking_boundary_id += 1

                # Calculate approximate polygon center
                if len(points) > 1:
                    points = points[:-1]

                if points:

                    center_x = sum(p.x for p in points) / len(points)
                    center_y = sum(p.y for p in points) / len(points)
                    center_z = sum(p.z for p in points) / len(points)

                    marker_array.markers.append(
                        self.create_text_marker(
                            'parking_labels',
                            parking_label_id,
                            (
                                str(area.attributes['source_area_id'])
                                if 'source_area_id' in area.attributes
                                else f'AREA_{area.id}'
                            ),
                            center_x,
                            center_y,
                            center_z,
                            text_size=0.55
                        )
                    )

                    parking_label_id += 1

        # ==========================================
        # 4. PUBLISH
        # ==========================================

        self.marker_pub.publish(marker_array)

        self.get_logger().info(
            f'Published {len(marker_array.markers)} markers '
            f'to /avp/map_markers'
        )


def main(args=None):

    rclpy.init(args=args)

    node = AVPMapVisualizer()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
