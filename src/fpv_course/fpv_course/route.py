import math


def route_targets(start_x, start_y, offsets, sign=-1.0):
    return [(start_x + sign * dx, start_y + sign * dy) for dx, dy in offsets]


def point_error(actual, target):
    return math.dist(actual, target)


class PathFollower:
    def __init__(self, points, max_speed, gain, min_speed,
                 waypoint_tolerance, goal_tolerance, accel_step=math.inf):
        self.points = list(points)
        self.index = 1 if len(self.points) > 1 else 0
        self.max_speed = max_speed
        self.gain = gain
        self.min_speed = min_speed
        self.waypoint_tolerance = waypoint_tolerance
        self.goal_tolerance = goal_tolerance
        self.accel_step = accel_step
        self.speed = 0.0

    def command(self, x, y):
        while True:
            target_x, target_y = self.points[self.index]
            distance = math.hypot(target_x - x, target_y - y)
            is_last = self.index == len(self.points) - 1
            if is_last and distance <= self.goal_tolerance:
                self.speed = 0.0
                return 0.0, 0.0, True
            if not is_last and distance <= self.waypoint_tolerance:
                self.index += 1
                continue
            break

        speed = min(self.max_speed, max(self.min_speed, self.gain * distance))
        speed = min(speed, self.speed + self.accel_step)
        self.speed = speed
        return (speed * (target_x - x) / distance,
                speed * (target_y - y) / distance,
                False)

    def direction_to_waypoint(self, x, y):
        target_x, target_y = self.points[self.index]
        return (math.atan2(target_y - y, target_x - x),
                math.hypot(target_x - x, target_y - y))
