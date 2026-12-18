#!/usr/bin/env python3
import math
import random
import subprocess
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from .grid_map import GridMap
from .path_tools import point_ahead
from .planner import make_planner

SIZE = 0.5
HEIGHT = 3.0


def spawn(name, x, y):
    box = f"<box><size>{SIZE} {SIZE} {HEIGHT}</size></box>"
    sdf = (f"<sdf version='1.9'><model name='{name}'><static>true</static><link name='link'>"
           f"<collision name='collision'><geometry>{box}</geometry></collision>"
           f"<visual name='visual'><geometry>{box}</geometry><material>"
           f"<diffuse>0.9 0.2 0.2 1</diffuse><ambient>0.9 0.2 0.2 1</ambient></material>"
           f"</visual></link></model></sdf>")
    request = (f'sdf: "{sdf}" name: "{name}" allow_renaming: true '
               f'pose: {{position: {{x: {x}, y: {y}, z: {HEIGHT / 2}}}}}')
    result = subprocess.run(
        ["gz", "service", "-s", "/world/maze/create", "--reqtype", "gz.msgs.EntityFactory",
         "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", request],
        capture_output=True, text=True)
    return "true" in result.stdout


class ObstacleNode(Node):
    def __init__(self):
        super().__init__("obstacle")
        self.declare_parameter("name", "obstacle")
        self.declare_parameter("x", math.nan)
        self.declare_parameter("y", math.nan)
        self.declare_parameter("min_ahead", 1.5)
        self.declare_parameter("max_ahead", 3.0)
        self.declare_parameter("goal_clearance", 1.0)
        self.declare_parameter("wall_clearance", 0.6)
        self.declare_parameter("safety_margin", 0.6)
        self.p = {n: self.get_parameter(n).value for n in
                  ["name", "x", "y", "min_ahead", "max_ahead", "goal_clearance", "wall_clearance",
                   "safety_margin"]}
        self.path = None
        self.map = None
        self.position = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, "/planned_path", self.path_callback, latched)
        self.create_subscription(OccupancyGrid, "/map", self.map_callback, 10)
        self.create_subscription(Odometry, "/odometry", self.odometry_callback, 10)

    def path_callback(self, msg):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def map_callback(self, msg):
        info = msg.info
        cells = np.array(msg.data, dtype=np.int8).reshape(info.height, info.width)
        self.map = GridMap(cells, info.resolution, info.origin.position.x, info.origin.position.y)

    def odometry_callback(self, msg):
        self.position = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def near_wall(self, x, y):
        radius = int(math.ceil(self.p["wall_clearance"] / self.map.resolution))
        row, col = self.map.world_to_cell(x, y)
        occupied = self.map.occupied_mask()
        for d_row in range(-radius, radius + 1):
            for d_col in range(-radius, radius + 1):
                if self.map.contains(row + d_row, col + d_col) and occupied[row + d_row, col + d_col]:
                    return True
        return False

    def leaves_passage(self, x, y):
        grid = GridMap(self.map.cells.copy(), self.map.resolution,
                       self.map.origin_x, self.map.origin_y)
        half = SIZE / 2
        for px in np.arange(x - half, x + half + 1e-6, grid.resolution / 2):
            for py in np.arange(y - half, y + half + 1e-6, grid.resolution / 2):
                row, col = grid.world_to_cell(px, py)
                if grid.contains(row, col):
                    grid.cells[row, col] = 100
        start, goal = grid.world_to_cell(*self.position), grid.world_to_cell(*self.path[-1])
        blocked = grid.blocked_mask(self.p["safety_margin"], keep_free=[start, goal])
        return bool(make_planner("D").plan(blocked, grid.unknown_mask(), start, goal).cells)

    def choose_point(self):
        goal = self.path[-1]
        for _ in range(50):
            distance = random.uniform(self.p["min_ahead"], self.p["max_ahead"])
            point = point_ahead(self.path, self.position, distance)
            if point is None:
                continue
            if math.dist(point, goal) < self.p["goal_clearance"] or self.near_wall(*point):
                continue
            if not self.leaves_passage(*point):
                continue
            return point
        return None


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleNode()
    try:
        x, y = node.p["x"], node.p["y"]
        if math.isnan(x) or math.isnan(y):
            node.get_logger().info("Waiting for /planned_path, /map and /odometry ...")
            while rclpy.ok() and (node.path is None or node.map is None or node.position is None):
                rclpy.spin_once(node, timeout_sec=0.5)
            point = node.choose_point()
            if point is None:
                node.get_logger().error("No suitable point on the current path, try again later")
                return
            x, y = point
        name = f"{node.p['name']}_{int(time.time())}"
        ok = spawn(name, round(x, 2), round(y, 2))
        node.get_logger().info(f"Obstacle '{name}' at x={x:.2f}, y={y:.2f}: "
                               + ("request sent" if ok else "FAILED"))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
