import math
from pathlib import Path

from lanelet2 import io
from lanelet2.projection import LocalCartesianProjector
import lanelet2.traffic_rules as traffic_rules
import lanelet2.routing as routing


class GlobalRoutePlanner:
    """
    Global Route Planner sử dụng Lanelet2.

    Responsibilities:
        - Load Lanelet2 map.
        - Create vehicle traffic rules.
        - Build RoutingGraph.
        - Retrieve Lanelet by ID.
    """

    def __init__(self, map_path):
        """
        Initialize Global Route Planner.

        Args:
            map_path (str): Path to Lanelet2 OSM map.
        """

        # ----------------------------------------------------
        # 1. Validate map path
        # ----------------------------------------------------

        self.map_path = Path(map_path).expanduser()

        if not self.map_path.is_file():
            raise FileNotFoundError(
                f"Lanelet2 map not found: {self.map_path}"
            )

        # ----------------------------------------------------
        # 2. Create map projector
        # ----------------------------------------------------

        self.projector = LocalCartesianProjector(
            io.Origin(0.0, 0.0, 0.0)
        )

        # ----------------------------------------------------
        # 3. Load Lanelet2 map
        # ----------------------------------------------------

        self.lanelet_map = io.load(
            str(self.map_path),
            self.projector
        )

        # ----------------------------------------------------
        # 4. Create vehicle traffic rules
        # ----------------------------------------------------

        self.traffic_rules = traffic_rules.create(
            traffic_rules.Locations.Germany,
            traffic_rules.Participants.Vehicle
        )

        # ----------------------------------------------------
        # 5. Create RoutingGraph
        # ----------------------------------------------------

        self.routing_graph = routing.RoutingGraph(
            self.lanelet_map,
            self.traffic_rules
        )

        # ----------------------------------------------------
        # 6. Build Lanelet lookup table
        # ----------------------------------------------------

        self.lanelets = {
            lanelet.id: lanelet
            for lanelet in self.lanelet_map.laneletLayer
        }

    def get_lanelet_by_id(self, lanelet_id):
        """
        Retrieve a Lanelet using its ID.

        Args:
            lanelet_id (int): Lanelet ID.

        Returns:
            ConstLanelet: Requested Lanelet.

        Raises:
            KeyError: If Lanelet ID does not exist.
        """

        lanelet = self.lanelets.get(lanelet_id)

        if lanelet is None:
            raise KeyError(
                f"Lanelet ID {lanelet_id} does not exist in the map."
            )

        return lanelet
    def plan_route(self, start_lanelet_id, goal_lanelet_id):
        """
        Find the shortest route between two Lanelets.

        Args:
            start_lanelet_id (int): Starting Lanelet ID.
            goal_lanelet_id (int): Destination Lanelet ID.

        Returns:
            dict: Route information.

        Raises:
            KeyError: If a Lanelet ID does not exist.
            RuntimeError: If no route is found.
        """

        # 1. Retrieve start and goal Lanelets
        start_lanelet = self.get_lanelet_by_id(
            start_lanelet_id
        )

        goal_lanelet = self.get_lanelet_by_id(
            goal_lanelet_id
        )

        # 2. Find route using RoutingGraph
        route = self.routing_graph.getRoute(
            start_lanelet,
            goal_lanelet
        )

        # 3. Check whether a route exists
        if route is None:
            raise RuntimeError(
                f"No route found from Lanelet "
                f"{start_lanelet_id} to Lanelet {goal_lanelet_id}."
            )

        # 4. Extract ordered LaneletPath
        lanelet_path = route.shortestPath()

        # 5. Extract Lanelet IDs
        lanelet_ids = [
            lanelet.id
            for lanelet in lanelet_path
        ]

        # 6. Build route result
        result = {
            "start_lanelet_id": start_lanelet_id,
            "goal_lanelet_id": goal_lanelet_id,
            "lanelet_ids": lanelet_ids,
            "lanelet_path": lanelet_path,
            "route": route,
        }

        return result
    def extract_waypoints(self, lanelet_path, tolerance=1e-6):
        """
        Extract ordered waypoints from a LaneletPath.

        Duplicate junction waypoints are removed.
        """

        waypoints = []

        for lanelet in lanelet_path:
            for point in lanelet.centerline:

                waypoint = (
                    float(point.x),
                    float(point.y),
                    float(point.z)
                )

                if not waypoints:
                    waypoints.append(waypoint)
                    continue

                previous = waypoints[-1]

                dx = waypoint[0] - previous[0]
                dy = waypoint[1] - previous[1]
                dz = waypoint[2] - previous[2]

                distance = (dx**2 + dy**2 + dz**2)**0.5

                if distance > tolerance:
                    waypoints.append(waypoint)

        return waypoints


    def calculate_path_length(self, waypoints):
        """
        Calculate total Euclidean length of a waypoint path.
        """

        total_length = 0.0

        for index in range(1, len(waypoints)):
            previous = waypoints[index - 1]
            current = waypoints[index]

            dx = current[0] - previous[0]
            dy = current[1] - previous[1]

            distance = (dx**2 + dy**2)**0.5

            total_length += distance

        return total_length

    def calculate_headings(self, waypoints):
        """
        Calculate heading (yaw) for each waypoint.

        Heading is measured in radians from the positive X-axis.

        Convention:
            +X:  0
            +Y:  pi/2
            -X:  pi
            -Y: -pi/2

        The last waypoint reuses the heading of the
        previous path segment.
        """

        if len(waypoints) < 2:
            raise ValueError(
                "At least two waypoints are required "
                "to calculate headings."
            )

        headings = []

        for index in range(len(waypoints) - 1):

            current = waypoints[index]
            next_point = waypoints[index + 1]

            dx = next_point[0] - current[0]
            dy = next_point[1] - current[1]

            # Normalize very small coordinate differences.
            if math.isclose(dx, 0.0, abs_tol=1e-9):
                dx = 0.0

            if math.isclose(dy, 0.0, abs_tol=1e-9):
                dy = 0.0

            if dx == 0.0 and dy == 0.0:
                raise ValueError(
                    f"Duplicate consecutive waypoints "
                    f"at index {index} and {index + 1}."
                )

            heading = math.atan2(dy, dx)

            # Normalize -pi to +pi.
            if math.isclose(
                heading,
                -math.pi,
                abs_tol=1e-9
            ):
                heading = math.pi

            # Normalize signed zero.
            if math.isclose(
                heading,
                0.0,
                abs_tol=1e-9
            ):
                heading = 0.0

            headings.append(heading)

        # Last waypoint uses the heading of the final segment.
        headings.append(headings[-1])

        return headings
    def build_global_path(self, start_lanelet_id, goal_lanelet_id):
        """
        Build a complete Global Path from start Lanelet
        to goal Lanelet.

        Output:
            Dictionary containing:
                - start_lanelet_id
                - goal_lanelet_id
                - lanelet_ids
                - waypoints
                - length
                - num_waypoints
        """

        # 1. Calculate Lanelet route
        route_result = self.plan_route(
            start_lanelet_id,
            goal_lanelet_id
        )

        lanelet_path = route_result["lanelet_path"]

        # 2. Extract centerline waypoints
        waypoints = self.extract_waypoints(
            lanelet_path
        )

        # 3. Calculate heading for each waypoint
        headings = self.calculate_headings(
            waypoints
        )

        # 4. Combine coordinates and headings
        global_waypoints = []

        for waypoint, heading in zip(waypoints, headings):

            x, y, z = waypoint

            global_waypoint = {
                "x": x,
                "y": y,
                "z": z,
                "yaw": heading
            }

            global_waypoints.append(global_waypoint)

        # 5. Calculate total path length
        path_length = self.calculate_path_length(
            waypoints
        )

        # 6. Build final Global Path
        global_path = {
            "start_lanelet_id": start_lanelet_id,
            "goal_lanelet_id": goal_lanelet_id,
            "lanelet_ids": route_result["lanelet_ids"],
            "waypoints": global_waypoints,
            "length": path_length,
            "num_waypoints": len(global_waypoints)
        }

        return global_path
    def build_global_path_from_pose(
        self,
        x,
        y,
        yaw,
        goal_lanelet_id,
        max_heading_error=math.pi / 4,
        max_distance=2.0,
    ):
        """
        Build Global Path directly from vehicle pose.

        Steps:
        1. Match vehicle pose to a Lanelet.
        2. Plan route from matched Lanelet to goal Lanelet.
        3. Project vehicle position onto the matched centerline.
        4. Build waypoints starting from the projected position.
        5. Calculate waypoint headings and path length.
        """

        # Step 1: Match vehicle pose to a Lanelet
        start_match = self.match_lanelet_by_pose(
            x=x,
            y=y,
            yaw=yaw,
            max_heading_error=max_heading_error,
            max_distance=max_distance,
        )

        start_lanelet_id = start_match["lanelet_id"]

        # Step 2: Plan route
        route_result = self.plan_route(
            start_lanelet_id=start_lanelet_id,
            goal_lanelet_id=goal_lanelet_id,
        )

        lanelet_path = route_result["lanelet_path"]

        # Step 3: Build waypoints starting from vehicle projection
        waypoints = []

        for lanelet_index, lanelet in enumerate(lanelet_path):

            centerline_points = [
                (
                    float(point.x),
                    float(point.y),
                    float(point.z),
                )
                for point in lanelet.centerline
            ]

            if len(centerline_points) < 2:
                continue

            if lanelet_index == 0:

                # Start at the nearest projected point
                nearest_x, nearest_y = start_match["nearest_point"]

                segment_index = start_match["segment_index"]

                waypoints.append(
                    (nearest_x, nearest_y, centerline_points[segment_index][2])
                )

                # Only take centerline points ahead of the vehicle
                remaining_points = centerline_points[segment_index + 1:]

            else:

                # Take the complete centerline of following Lanelets
                remaining_points = centerline_points

            for point in remaining_points:

                if not waypoints:
                    waypoints.append(point)
                    continue

                previous = waypoints[-1]

                distance = math.sqrt(
                    (point[0] - previous[0]) ** 2
                    + (point[1] - previous[1]) ** 2
                    + (point[2] - previous[2]) ** 2
                )

                if distance > 1e-6:
                    waypoints.append(point)

        # Step 4: Calculate headings
        if len(waypoints) < 2:
            raise RuntimeError(
                "Not enough waypoints to build Global Path"
            )

        headings = self.calculate_headings(waypoints)

        global_waypoints = []

        for point, heading in zip(waypoints, headings):

            global_waypoints.append({
                "x": point[0],
                "y": point[1],
                "z": point[2],
                "yaw": heading,
            })

        # Step 5: Calculate path length
        path_length = self.calculate_path_length(waypoints)

        return {
            "start_lanelet_id": start_lanelet_id,
            "goal_lanelet_id": goal_lanelet_id,
            "lanelet_ids": route_result["lanelet_ids"],
            "waypoints": global_waypoints,
            "length": path_length,
            "num_waypoints": len(global_waypoints),
            "start_match": start_match,
        }
    @staticmethod
    def _point_to_segment_distance(px, py, ax, ay, bx, by):
        """
        Tính khoảng cách từ điểm P(px, py) đến đoạn thẳng AB.

        Trả về:
            distance: khoảng cách nhỏ nhất
            nearest_x: tọa độ X của điểm chiếu
            nearest_y: tọa độ Y của điểm chiếu
        """

        ab_x = bx - ax
        ab_y = by - ay

        ap_x = px - ax
        ap_y = py - ay

        ab_length_squared = ab_x * ab_x + ab_y * ab_y

        # Trường hợp A và B trùng nhau
        if ab_length_squared < 1e-12:
            nearest_x = ax
            nearest_y = ay

        else:
            # Hệ số chiếu của P lên đường thẳng AB
            t = (ap_x * ab_x + ap_y * ab_y) / ab_length_squared

            # Giới hạn phép chiếu trong đoạn AB
            t = max(0.0, min(1.0, t))

            nearest_x = ax + t * ab_x
            nearest_y = ay + t * ab_y

        dx = px - nearest_x
        dy = py - nearest_y

        distance = math.hypot(dx, dy)

        return distance, nearest_x, nearest_y

    def find_nearest_lanelet(self, x, y):
        """
        Tìm Lanelet có centerline gần vị trí (x, y) nhất.

        Chưa xét heading của xe.

        Trả về:
            {
                "lanelet_id": ...,
                "distance": ...,
                "nearest_point": (x, y),
                "segment_index": ...
            }
        """

        best_match = None

        for lanelet_id, lanelet in self.lanelets.items():

            centerline_points = [
                (float(point.x), float(point.y))
                for point in lanelet.centerline
            ]

            if len(centerline_points) < 2:
                continue

            # Xét từng đoạn thẳng trên centerline
            for i in range(len(centerline_points) - 1):

                ax, ay = centerline_points[i]
                bx, by = centerline_points[i + 1]

                distance, nearest_x, nearest_y = (
                    self._point_to_segment_distance(
                        x, y,
                        ax, ay,
                        bx, by
                    )
                )

                if best_match is None or distance < best_match["distance"]:

                    best_match = {
                        "lanelet_id": lanelet_id,
                        "distance": distance,
                        "nearest_point": (nearest_x, nearest_y),
                        "segment_index": i,
                    }

        if best_match is None:
            raise RuntimeError("No valid Lanelet centerline found")

        return best_match
    def match_lanelet_by_pose(
        self,
        x,
        y,
        yaw,
        max_heading_error=math.pi / 4,
        max_distance=2.0
    ):
        """
        Tìm Lanelet phù hợp với pose (x, y, yaw).

        Tiêu chí:
        1. Xét khoảng cách từ xe đến từng đoạn centerline.
        2. Tính heading của từng đoạn centerline.
        3. Loại bỏ đoạn có heading error lớn hơn ngưỡng.
        4. Trong các ứng viên còn lại, chọn ứng viên gần nhất.

        Trả về:
            {
                "lanelet_id": ...,
                "distance": ...,
                "nearest_point": (..., ...),
                "segment_index": ...,
                "lanelet_heading": ...,
                "heading_error": ...
            }

        Nếu không có ứng viên phù hợp về heading:
            raise RuntimeError
        """

        best_match = None

        for lanelet_id, lanelet in self.lanelets.items():

            centerline_points = [
                (float(point.x), float(point.y))
                for point in lanelet.centerline
            ]

            if len(centerline_points) < 2:
                continue

            for i in range(len(centerline_points) - 1):

                ax, ay = centerline_points[i]
                bx, by = centerline_points[i + 1]

                dx = bx - ax
                dy = by - ay

                # Bỏ qua đoạn centerline có độ dài gần bằng 0
                if math.hypot(dx, dy) < 1e-9:
                    continue

                # Heading của đoạn centerline
                lanelet_heading = math.atan2(dy, dx)

                # Sai lệch góc giữa xe và Lanelet
                heading_error = abs(
                    self.normalize_angle(yaw - lanelet_heading)
                )

                # Loại bỏ ứng viên không phù hợp về hướng
                if heading_error > max_heading_error:
                    continue

                # Khoảng cách hình học từ xe đến đoạn centerline
                distance, nearest_x, nearest_y = (
                    self._point_to_segment_distance(
                        x, y,
                        ax, ay,
                        bx, by
                    )
                )

                if best_match is None or distance < best_match["distance"]:

                    best_match = {
                        "lanelet_id": lanelet_id,
                        "distance": distance,
                        "nearest_point": (nearest_x, nearest_y),
                        "segment_index": i,
                        "lanelet_heading": lanelet_heading,
                        "heading_error": heading_error,
                    }

        if best_match is None:
            raise RuntimeError(
                "No Lanelet matches the vehicle heading"
            )

        # Kiểm tra khoảng cách tối đa
        if best_match["distance"] > max_distance:
            raise RuntimeError(
                f"No suitable Lanelet found: "
                f"nearest distance = {best_match['distance']:.3f} m, "
                f"maximum allowed = {max_distance:.3f} m"
            )
        return best_match
    @staticmethod
    def normalize_angle(angle):
        """
        Chuẩn hóa góc về khoảng [-pi, pi].
        """
        return math.atan2(math.sin(angle), math.cos(angle))
