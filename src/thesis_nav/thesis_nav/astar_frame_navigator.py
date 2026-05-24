#!/usr/bin/env python3

import heapq
import math
import os

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String
import tf2_ros
import yaml


def clamp(value, low, high):
    return max(low, min(high, value))


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def quat_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class OccupancyGrid:
    def __init__(self, yaml_path, inflation_radius_m):
        self.yaml_path = os.path.expanduser(yaml_path)
        with open(self.yaml_path, "r") as f:
            meta = yaml.safe_load(f) or {}

        image_path = meta["image"]
        if not os.path.isabs(image_path):
            image_path = os.path.join(os.path.dirname(self.yaml_path), image_path)

        self.resolution = float(meta["resolution"])
        self.origin_x = float(meta["origin"][0])
        self.origin_y = float(meta["origin"][1])
        self.negate = int(meta.get("negate", 0))
        self.occupied_thresh = float(meta.get("occupied_thresh", 0.65))
        self.free_thresh = float(meta.get("free_thresh", 0.196))

        self.width, self.height, pixels = self._read_pgm(image_path)
        self.blocked = self._build_blocked_grid(pixels)
        self._inflate_obstacles(inflation_radius_m)

    def _read_token(self, f):
        token = bytearray()
        while True:
            ch = f.read(1)
            if not ch:
                return None
            if ch == b"#":
                f.readline()
                continue
            if ch.isspace():
                if token:
                    return bytes(token)
                continue
            token.extend(ch)

    def _read_pgm(self, path):
        with open(path, "rb") as f:
            magic = self._read_token(f)
            if magic != b"P5":
                raise RuntimeError(f"Only binary PGM P5 maps are supported: {path}")

            width = int(self._read_token(f))
            height = int(self._read_token(f))
            max_value = int(self._read_token(f))
            if max_value != 255:
                raise RuntimeError(f"Unsupported PGM max value {max_value}: {path}")

            pixels = f.read(width * height)
            if len(pixels) != width * height:
                raise RuntimeError(f"PGM data size mismatch: {path}")

        return width, height, pixels

    def _build_blocked_grid(self, pixels):
        blocked = [[False for _ in range(self.width)] for _ in range(self.height)]
        for row in range(self.height):
            offset = row * self.width
            for col in range(self.width):
                color = pixels[offset + col] / 255.0
                occ = color if self.negate else 1.0 - color
                blocked[row][col] = occ >= self.free_thresh
        return blocked

    def _inflate_obstacles(self, inflation_radius_m):
        radius_cells = int(math.ceil(inflation_radius_m / self.resolution))
        if radius_cells <= 0:
            return

        inflated = [row[:] for row in self.blocked]
        offsets = []
        for dr in range(-radius_cells, radius_cells + 1):
            for dc in range(-radius_cells, radius_cells + 1):
                if math.hypot(dr, dc) <= radius_cells:
                    offsets.append((dr, dc))

        for row in range(self.height):
            for col in range(self.width):
                if not self.blocked[row][col]:
                    continue
                for dr, dc in offsets:
                    rr = row + dr
                    cc = col + dc
                    if 0 <= rr < self.height and 0 <= cc < self.width:
                        inflated[rr][cc] = True

        self.blocked = inflated

    def in_bounds(self, cell):
        row, col = cell
        return 0 <= row < self.height and 0 <= col < self.width

    def is_free(self, cell):
        row, col = cell
        return self.in_bounds(cell) and not self.blocked[row][col]

    def world_to_cell(self, x, y):
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row_from_bottom = int(math.floor((y - self.origin_y) / self.resolution))
        row = self.height - 1 - row_from_bottom
        return row, col

    def cell_to_world(self, cell):
        row, col = cell
        x = self.origin_x + (col + 0.5) * self.resolution
        row_from_bottom = self.height - 1 - row
        y = self.origin_y + (row_from_bottom + 0.5) * self.resolution
        return x, y

    def nearest_free(self, cell, max_radius_cells):
        if self.is_free(cell):
            return cell

        best = None
        best_dist = float("inf")
        start_row, start_col = cell
        for radius in range(1, max_radius_cells + 1):
            for row in range(start_row - radius, start_row + radius + 1):
                for col in range(start_col - radius, start_col + radius + 1):
                    if abs(row - start_row) != radius and abs(col - start_col) != radius:
                        continue
                    candidate = (row, col)
                    if not self.is_free(candidate):
                        continue
                    dist = math.hypot(row - start_row, col - start_col)
                    if dist < best_dist:
                        best = candidate
                        best_dist = dist
            if best is not None:
                return best
        return None


class AStarPlanner:
    NEIGHBORS = [
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, math.sqrt(2.0)), (-1, 1, math.sqrt(2.0)),
        (1, -1, math.sqrt(2.0)), (1, 1, math.sqrt(2.0)),
    ]

    def __init__(self, grid):
        self.grid = grid

    def plan(self, start, goal):
        open_heap = [(self._heuristic(start, goal), 0.0, start)]
        came_from = {}
        cost_so_far = {start: 0.0}

        while open_heap:
            _, cost, current = heapq.heappop(open_heap)
            if current == goal:
                return self._reconstruct(came_from, current)
            if cost > cost_so_far[current]:
                continue

            for dr, dc, step_cost in self.NEIGHBORS:
                neighbor = (current[0] + dr, current[1] + dc)
                if not self.grid.is_free(neighbor):
                    continue

                new_cost = cost_so_far[current] + step_cost
                if neighbor not in cost_so_far or new_cost < cost_so_far[neighbor]:
                    cost_so_far[neighbor] = new_cost
                    priority = new_cost + self._heuristic(neighbor, goal)
                    heapq.heappush(open_heap, (priority, new_cost, neighbor))
                    came_from[neighbor] = current

        return []

    def _heuristic(self, a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def _reconstruct(self, came_from, current):
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        path.reverse()
        return path


class AStarFrameNavigator(Node):
    def __init__(self):
        super().__init__("astar_frame_navigator")

        self.declare_parameter("map_yaml", "/home/thesis/thesis_ws/maps/rplidar_rf2o_hallway_map.yaml")
        self.declare_parameter("stops_file", "/home/thesis/thesis_ws/src/thesis_nav/thesis_nav/frame_stops.yaml")
        self.declare_parameter("routes_file", "/home/thesis/thesis_ws/src/thesis_nav/config/frame_routes.yaml")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel_raw")
        self.declare_parameter("inflation_radius_m", 0.28)
        self.declare_parameter("nearest_free_radius_m", 0.60)
        self.declare_parameter("waypoint_spacing_m", 0.35)
        self.declare_parameter("pos_tolerance", 0.18)
        self.declare_parameter("yaw_tolerance_deg", 10.0)
        self.declare_parameter("heading_tolerance_deg", 14.0)
        self.declare_parameter("max_linear", 0.15)
        self.declare_parameter("max_angular", 0.35)
        self.declare_parameter("k_linear", 0.45)
        self.declare_parameter("k_angular", 1.2)

        self.map_frame = self.get_parameter("map_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.pos_tolerance = float(self.get_parameter("pos_tolerance").value)
        self.yaw_tolerance = math.radians(float(self.get_parameter("yaw_tolerance_deg").value))
        self.heading_tolerance = math.radians(float(self.get_parameter("heading_tolerance_deg").value))
        self.max_linear = float(self.get_parameter("max_linear").value)
        self.max_angular = float(self.get_parameter("max_angular").value)
        self.k_linear = float(self.get_parameter("k_linear").value)
        self.k_angular = float(self.get_parameter("k_angular").value)
        self.waypoint_spacing_m = float(self.get_parameter("waypoint_spacing_m").value)
        self.nearest_free_radius_m = float(self.get_parameter("nearest_free_radius_m").value)

        self.grid = OccupancyGrid(
            self.get_parameter("map_yaml").value,
            float(self.get_parameter("inflation_radius_m").value),
        )
        self.planner = AStarPlanner(self.grid)
        self.stops = self.load_yaml_file(self.get_parameter("stops_file").value)
        self.routes = self.load_yaml_file(self.get_parameter("routes_file").value)

        self.cmd_pub = self.create_publisher(Twist, self.get_parameter("cmd_vel_topic").value, 10)
        self.status_pub = self.create_publisher(String, "/astar_frame_status", 10)
        self.goal_sub = self.create_subscription(String, "/astar_frame_goal", self.goal_callback, 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.active_route_name = None
        self.route_waypoints = []
        self.waypoint_index = 0
        self.final_yaw = None
        self.state = "IDLE"

        self.timer = self.create_timer(0.10, self.control_loop)

        self.publish_status(
            f"A* frame navigator ready. Routes: {list(self.routes.keys())}"
        )

    def load_yaml_file(self, path):
        expanded = os.path.expanduser(path)
        with open(expanded, "r") as f:
            return yaml.safe_load(f) or {}

    def publish_status(self, text):
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)
        self.get_logger().info(text)

    def publish_stop(self):
        self.cmd_pub.publish(Twist())

    def goal_callback(self, msg):
        route_name = msg.data.strip()
        try:
            stop_names = self.resolve_goal_to_stops(route_name)
        except Exception as e:
            self.publish_status(str(e))
            self.publish_stop()
            return

        try:
            self.route_waypoints, self.final_yaw = self.build_route_waypoints(stop_names)
        except Exception as e:
            self.publish_status(f"Failed to plan route {route_name}: {e}")
            self.publish_stop()
            self.state = "IDLE"
            return

        self.active_route_name = route_name
        self.waypoint_index = 0
        self.state = "GO_TO_POSITION"
        self.publish_status(
            f"Starting A* route {route_name}: {len(self.route_waypoints)} generated waypoints"
        )

    def resolve_goal_to_stops(self, route_name):
        if route_name in self.routes:
            return self.routes[route_name]

        if ":" in route_name:
            start_name, goal_name = [part.strip() for part in route_name.split(":", 1)]
            missing = [name for name in [start_name, goal_name] if name not in self.stops]
            if missing:
                raise RuntimeError(
                    f"Unknown frame stop(s): {missing}. Available: {list(self.stops.keys())}"
                )
            return [start_name, goal_name]

        raise RuntimeError(
            "Unknown route. Send a frame route name or direct pair like "
            f"'wp_after_doorway:station2_bio_stop'. Available routes: {list(self.routes.keys())}"
        )

    def build_route_waypoints(self, stop_names):
        if len(stop_names) < 2:
            raise RuntimeError("Route must contain at least two frame stops.")

        all_waypoints = []
        for start_name, goal_name in zip(stop_names[:-1], stop_names[1:]):
            segment = self.plan_segment(start_name, goal_name)
            if all_waypoints and segment:
                segment = segment[1:]
            all_waypoints.extend(segment)

        final_stop = self.stops[stop_names[-1]]
        final_yaw = math.radians(float(final_stop["yaw_deg"]))
        return all_waypoints, final_yaw

    def plan_segment(self, start_name, goal_name):
        start = self.stop_to_free_cell(start_name)
        goal = self.stop_to_free_cell(goal_name)
        cells = self.planner.plan(start, goal)
        if not cells:
            raise RuntimeError(f"No A* path from {start_name} to {goal_name}.")
        return self.cells_to_spaced_waypoints(cells, goal_name)

    def stop_to_free_cell(self, stop_name):
        if stop_name not in self.stops:
            raise RuntimeError(f"Stop '{stop_name}' not found in frame_stops.yaml")

        stop = self.stops[stop_name]
        cell = self.grid.world_to_cell(float(stop["x"]), float(stop["y"]))
        if not self.grid.in_bounds(cell):
            raise RuntimeError(
                f"Stop '{stop_name}' is outside map bounds at x={stop['x']} y={stop['y']}."
            )

        max_radius_cells = int(math.ceil(self.nearest_free_radius_m / self.grid.resolution))
        free_cell = self.grid.nearest_free(cell, max_radius_cells)
        if free_cell is None:
            raise RuntimeError(f"No free map cell near stop '{stop_name}'.")
        return free_cell

    def cells_to_spaced_waypoints(self, cells, goal_name):
        waypoints = []
        last_x = None
        last_y = None

        for cell in cells:
            x, y = self.grid.cell_to_world(cell)
            if last_x is None or math.hypot(x - last_x, y - last_y) >= self.waypoint_spacing_m:
                waypoints.append((x, y))
                last_x = x
                last_y = y

        goal = self.stops[goal_name]
        goal_xy = (float(goal["x"]), float(goal["y"]))
        if not waypoints or math.hypot(waypoints[-1][0] - goal_xy[0], waypoints[-1][1] - goal_xy[1]) > 0.05:
            waypoints.append(goal_xy)
        return waypoints

    def get_robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                rclpy.time.Time(),
            )
            x = transform.transform.translation.x
            y = transform.transform.translation.y
            yaw = quat_to_yaw(transform.transform.rotation)
            return x, y, yaw
        except Exception as e:
            self.get_logger().warn(f"Waiting for TF {self.map_frame} -> {self.base_frame}: {e}")
            return None

    def control_loop(self):
        if self.state == "IDLE":
            self.publish_stop()
            return

        pose = self.get_robot_pose()
        if pose is None:
            self.publish_stop()
            return

        x, y, yaw = pose
        cmd = Twist()

        if self.state == "GO_TO_POSITION":
            if self.waypoint_index >= len(self.route_waypoints):
                self.state = "FINAL_YAW"
                self.publish_stop()
                return

            goal_x, goal_y = self.route_waypoints[self.waypoint_index]
            dx = goal_x - x
            dy = goal_y - y
            distance = math.hypot(dx, dy)
            heading_error = normalize_angle(math.atan2(dy, dx) - yaw)

            if distance <= self.pos_tolerance:
                self.waypoint_index += 1
                self.publish_status(
                    f"Waypoint {self.waypoint_index}/{len(self.route_waypoints)} reached"
                )
                self.publish_stop()
                return

            if abs(heading_error) > self.heading_tolerance:
                cmd.angular.z = clamp(self.k_angular * heading_error, -self.max_angular, self.max_angular)
            else:
                cmd.linear.x = clamp(self.k_linear * distance, 0.06, self.max_linear)
                cmd.angular.z = clamp(self.k_angular * heading_error, -self.max_angular, self.max_angular)

            self.cmd_pub.publish(cmd)

        elif self.state == "FINAL_YAW":
            yaw_error = normalize_angle(self.final_yaw - yaw)
            if abs(yaw_error) <= self.yaw_tolerance:
                self.publish_stop()
                self.publish_status(f"REACHED:{self.active_route_name}")
                self.state = "IDLE"
                self.active_route_name = None
                return

            cmd.angular.z = clamp(self.k_angular * yaw_error, -self.max_angular, self.max_angular)
            self.cmd_pub.publish(cmd)

    def destroy_node(self):
        self.publish_stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AStarFrameNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
