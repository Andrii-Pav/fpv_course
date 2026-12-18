#!/usr/bin/env python3
import csv
import math
import os

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from .flight_state import FlightState
from .flight_test_node import FlightTestNode
from .grid_map import GridMap
from .handlers import HANDLERS
from .handlers.climbing import ClimbingHandler
from .handlers.following_path import FollowingPathHandler
from .handlers.planning import PlanningHandler
from .handlers.point_reached import PointReachedHandler
from .metrics import MissionMetrics, append_row
from .path_tools import line_is_free, smooth
from .planner import make_planner
from .route import PathFollower, point_error, route_targets
from .safety import min_distance, min_distance_in_cone, scan_points

PARAMETERS = {
    "takeoff_altitude": 2.0,
    "route_offsets": [5.2, -0.4, 7.8, 1.4, 8.2, 0.2, 5.8, -1.1, 4.7, 0.5],
    "offset_sign": -1.0,
    "algorithm": "D",
    "safety_margin": 0.5,
    "unknown_cost": 1.5,
    "planning_bounds": [-10.0, -10.0, 10.0, 10.0],
    "max_speed": 0.6,
    "speed_gain": 0.8,
    "min_speed": 0.1,
    "max_accel": 0.5,
    "goal_tolerance": 0.2,
    "waypoint_tolerance": 0.2,
    "point_hold_time": 1.0,
    "lidar_cone_deg": 25.0,
    "lidar_stop_distance": 0.7,
    "scan_to_map_distance": 3.0,
    "critical_distance": 0.2,
    "replan_delay": 0.2,
    "data_timeout": 2.0,
    "takeoff_timeout": 30.0,
    "segment_timeout": 300.0,
    "mission_timeout": 900.0,
    "replan_timeout": 10.0,
    "results_file": "logs/results.csv",
    "run_label": "run",
}

FLIGHT_STATES = (FlightState.HOVERING, FlightState.PLANNING,
                 FlightState.FOLLOWING_PATH, FlightState.POINT_REACHED)


class MissionNode(FlightTestNode):
    CONTROL_PERIOD = 0.1

    def __init__(self):
        super().__init__()
        for name, default in PARAMETERS.items():
            self.declare_parameter(name, default)
        self.p = {name: self.get_parameter(name).value for name in PARAMETERS}
        self.TAKEOFF_ALTITUDE = self.p["takeoff_altitude"]

        self._handlers = {
            **HANDLERS,
            FlightState.HOVERING: ClimbingHandler(),
            FlightState.PLANNING: PlanningHandler(),
            FlightState.FOLLOWING_PATH: FollowingPathHandler(),
            FlightState.POINT_REACHED: PointReachedHandler(),
        }
        self.planner = make_planner(self.p["algorithm"], self.p["unknown_cost"])
        self.metrics = MissionMetrics()

        self.slam_map = None
        self.obstacle_memory = None
        self.map_version = 0
        self.map_time = None
        self.scan = None
        self.scan_time = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.targets = None
        self.target_index = 0
        self.follower = None
        self.replanning = False
        self.path_map_version = 0
        self.failed_map_version = -1
        self.last_velocity = (0.0, 0.0)
        self.state_since = self.now()
        self.segment_since = self.now()
        self.last_state = self.state
        self.abort_reason = ""

        self.create_subscription(OccupancyGrid, "/map", self.map_callback, 10)
        self.create_subscription(LaserScan, "/scan", self.scan_callback,
                                 qos_profile_sensor_data)
        self.velocity_publisher = self.create_publisher(TwistStamped, "/ap/v1/cmd_vel", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_publisher = self.create_publisher(Path, "/planned_path", latched)

        log_dir = os.path.dirname(self.p["results_file"]) or "."
        os.makedirs(log_dir, exist_ok=True)
        label = self.p["run_label"]
        self.telemetry_file = open(os.path.join(log_dir, f"telemetry_{label}.csv"), "w", newline="")
        self.telemetry = csv.writer(self.telemetry_file)
        self.telemetry.writerow(["t", "state", "x", "y", "z", "vx", "vy", "min_range"])
        self.paths_file = open(os.path.join(log_dir, f"paths_{label}.csv"), "w", newline="")
        self.paths = csv.writer(self.paths_file)
        self.paths.writerow(["target", "replan", "x", "y"])

        self.get_logger().info(
            f"Mission: algorithm {self.p['algorithm']}, safety margin "
            f"{self.p['safety_margin']} m, max speed {self.p['max_speed']} m/s"
        )


    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def map_callback(self, msg):
        info = msg.info
        cells = np.array(msg.data, dtype=np.int8).reshape(info.height, info.width)
        self.slam_map = GridMap(cells, info.resolution,
                                info.origin.position.x, info.origin.position.y)
        x_min, y_min, x_max, y_max = self.p["planning_bounds"]
        frame = GridMap.empty(x_min, y_min, x_max, y_max, info.resolution)
        frame.paste(self.slam_map)
        if self.obstacle_memory is None:
            self.obstacle_memory = np.zeros(frame.cells.shape, dtype=bool)
        self.obstacle_memory |= frame.occupied_mask()
        self.map_version += 1
        self.map_time = self.now()

    def scan_callback(self, msg):
        self.scan = msg
        self.scan_time = self.now()

    def pose(self):
        if self.odometry is None:
            return None
        try:
            t = self.tf_buffer.lookup_transform("map", "base_link", Time())
        except TransformException:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        p = t.transform.translation
        return p.x, p.y, self.odometry.pose.pose.position.z, yaw

    def services_ready(self):
        if not super().services_ready():
            return False
        pose = self.pose()
        if self.slam_map is None or self.scan is None or pose is None:
            return False
        if self.targets is None:
            offsets = self.p["route_offsets"]
            pairs = list(zip(offsets[0::2], offsets[1::2]))
            self.targets = route_targets(pose[0], pose[1], pairs, self.p["offset_sign"])
            self.get_logger().info(f"Start: x={pose[0]:.2f}, y={pose[1]:.2f}")
            for i, (x, y) in enumerate(self.targets, 1):
                self.get_logger().info(f"Target P{i}: x={x:.2f}, y={y:.2f}")
        return True

    def missing_data(self):
        now = self.now()
        timeout = self.p["data_timeout"]
        if self.pose() is None:
            return "TF map->base_link or /odometry"
        if self.scan_time is None or now - self.scan_time > timeout:
            return "LiDAR /scan"
        if self.map_time is None or now - self.map_time > timeout:
            return "map /map"
        return None


    def control_loop(self):
        if self.state != self.last_state:
            self.get_logger().info(f"State: {self.last_state.name} -> {self.state.name}")
            if self.state == FlightState.TAKING_OFF:
                self.metrics.start_time = self.now()
            if self.state == FlightState.FINISHED:
                self.metrics.end_time = self.now()
            self.last_state = self.state
            self.state_since = self.now()
        super().control_loop()
        self.record_telemetry()

    def time_in_state(self):
        return self.now() - self.state_since

    def publish_velocity(self, vx, vy):
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "map"
        message.twist.linear.x = float(vx)
        message.twist.linear.y = float(vy)
        self.velocity_publisher.publish(message)
        self.last_velocity = (vx, vy)

    def abort(self, reason):
        self.get_logger().error(f"Mission aborted: {reason}")
        self.abort_reason = reason
        self.publish_velocity(0.0, 0.0)
        self.state = FlightState.LANDING

    def check_flight(self):
        if self.status is None or not self.status.armed:
            self.fail("Drone disarmed unexpectedly during flight")
            return False
        missing = self.missing_data()
        if missing:
            self.abort(f"no data: {missing}")
            return False
        if self.metrics.start_time and self.now() - self.metrics.start_time > self.p["mission_timeout"]:
            self.abort("mission timeout")
            return False
        distance = min_distance(self.scan.ranges, self.scan.range_min, self.scan.range_max)
        self.metrics.add_distance(distance)
        if distance < self.p["critical_distance"]:
            self.abort(f"obstacle closer than {self.p['critical_distance']} m")
            return False
        x, y, _, _ = self.pose()
        self.metrics.add_position(x, y)
        return True


    def planning_grid(self):
        x_min, y_min, x_max, y_max = self.p["planning_bounds"]
        grid = GridMap.empty(x_min, y_min, x_max, y_max, self.slam_map.resolution)
        grid.paste(self.slam_map)
        grid.cells[self.obstacle_memory] = 100
        x, y, _, yaw = self.pose()
        scan = self.scan
        for px, py in scan_points(x, y, yaw, scan.ranges, scan.angle_min, scan.angle_increment,
                                  scan.range_min, self.p["scan_to_map_distance"]):
            row, col = grid.world_to_cell(px, py)
            if grid.contains(row, col):
                grid.cells[row, col] = 100
        return grid

    def current_target(self):
        return self.targets[self.target_index]

    def plan_path(self):
        if self.map_version == self.failed_map_version:
            return False
        x, y, _, _ = self.pose()
        target = self.current_target()
        grid = self.planning_grid()
        start, goal = grid.world_to_cell(x, y), grid.world_to_cell(*target)
        blocked = grid.blocked_mask(self.p["safety_margin"], keep_free=[start, goal])
        result = self.planner.plan(blocked, grid.unknown_mask(), start, goal)
        if not result.cells:
            self.failed_map_version = self.map_version
            self.metrics.plan_time_ms += result.time_ms
            self.get_logger().warning(f"No path to P{self.target_index + 1}")
            return False

        cells = smooth(result.cells, blocked)
        points = [grid.cell_to_world(*cell) for cell in cells]
        points[0], points[-1] = (x, y), target
        self.metrics.add_plan(result.cells, points, result.time_ms, result.expanded,
                              initial=not self.replanning)
        self.follower = PathFollower(
            points, self.p["max_speed"], self.p["speed_gain"], self.p["min_speed"],
            self.p["waypoint_tolerance"], self.p["goal_tolerance"],
            accel_step=self.p["max_accel"] * self.CONTROL_PERIOD)
        self.path_map_version = self.map_version
        self.publish_path(points)
        self.get_logger().info(
            f"Path to P{self.target_index + 1}: {len(points)} points, "
            f"{result.time_ms:.0f} ms, {result.expanded} cells expanded"
            + (" (replanned)" if self.replanning else ""))
        self.replanning = False
        return True

    def publish_path(self, points):
        message = Path()
        message.header.frame_id = "map"
        message.header.stamp = self.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = self.TAKEOFF_ALTITUDE
            message.poses.append(pose)
            self.paths.writerow([self.target_index + 1, self.metrics.replans,
                                 round(x, 3), round(y, 3)])
        self.path_publisher.publish(message)

    def path_blocked(self):
        x, y, _, yaw = self.pose()
        heading, to_waypoint = self.follower.direction_to_waypoint(x, y)
        if to_waypoint > 0.05:
            ahead = min_distance_in_cone(
                self.scan.ranges, self.scan.angle_min, self.scan.angle_increment,
                self.scan.range_min, self.scan.range_max,
                heading - yaw, math.radians(self.p["lidar_cone_deg"]))
            limit = min(self.p["lidar_stop_distance"],
                        max(to_waypoint, self.p["safety_margin"]))
            if ahead < limit:
                self.get_logger().warning(f"Obstacle ahead by LiDAR: {ahead:.2f} m")
                return True

        if self.map_version == self.path_map_version:
            return False
        self.path_map_version = self.map_version
        grid = self.planning_grid()
        start = grid.world_to_cell(x, y)
        goal = grid.world_to_cell(*self.current_target())
        blocked = grid.blocked_mask(self.p["safety_margin"] - grid.resolution,
                                    keep_free=[start, goal])
        remaining = [(x, y)] + self.follower.points[self.follower.index:]
        cells = [grid.world_to_cell(px, py) for px, py in remaining]
        for a, b in zip(cells, cells[1:]):
            if not line_is_free(blocked, a, b):
                self.get_logger().warning("Path blocked on updated map")
                return True
        return False

    def finish_point(self):
        x, y, _, _ = self.pose()
        target = self.current_target()
        error = point_error((x, y), target)
        self.metrics.point_errors.append(error)
        self.get_logger().info(
            f"P{self.target_index + 1} reached: target ({target[0]:.2f}, {target[1]:.2f}), "
            f"actual ({x:.2f}, {y:.2f}), error {error:.3f} m")
        self.target_index += 1
        self.segment_since = self.now()
        if self.target_index < len(self.targets):
            self.state = FlightState.PLANNING
        else:
            self.get_logger().info("All points reached, landing")
            self.state = FlightState.LANDING


    def record_telemetry(self):
        pose = self.pose()
        if pose is None or self.state not in FLIGHT_STATES:
            return
        distance = min_distance(self.scan.ranges, self.scan.range_min, self.scan.range_max)
        self.telemetry.writerow([round(self.now(), 2), self.state.name,
                                 round(pose[0], 3), round(pose[1], 3), round(pose[2], 3),
                                 round(self.last_velocity[0], 3),
                                 round(self.last_velocity[1], 3), round(distance, 3)])

    def save_map(self):
        if self.slam_map is None:
            return
        log_dir = os.path.dirname(self.p["results_file"]) or "."
        path = os.path.join(log_dir, f"map_{self.p['run_label']}.npz")
        np.savez_compressed(
            path, cells=self.slam_map.cells, resolution=self.slam_map.resolution,
            origin=(self.slam_map.origin_x, self.slam_map.origin_y),
            targets=np.array(self.targets or []), safety_margin=self.p["safety_margin"])
        self.get_logger().info(f"Map saved: {path}")

    def save_results(self):
        self.save_map()
        if self.metrics.end_time is None:
            self.metrics.end_time = self.now()
        success = (self.state == FlightState.FINISHED and not self.abort_reason
                   and self.target_index == len(self.targets or []))
        reason = self.abort_reason or ("completed" if success else self.state.name)
        row = self.metrics.row(self.p["run_label"], self.p["safety_margin"], success, reason)
        append_row(self.p["results_file"], row)
        self.telemetry_file.close()
        self.paths_file.close()
        self.get_logger().info("--- Mission result ---")
        for key, value in row.items():
            self.get_logger().info(f"{key}: {value}")


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        while (
            rclpy.ok()
            and node.state != FlightState.FINISHED
            and node.state != FlightState.ERROR
        ):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.abort_reason = "interrupted by user"
    finally:
        node.save_results()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
