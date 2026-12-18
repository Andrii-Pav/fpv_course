import math


def valid_ranges(ranges, range_min, range_max):
    return [(i, r) for i, r in enumerate(ranges)
            if math.isfinite(r) and range_min <= r <= range_max]


def min_distance(ranges, range_min, range_max):
    values = [r for _, r in valid_ranges(ranges, range_min, range_max)]
    return min(values) if values else math.inf


def min_distance_in_cone(ranges, angle_min, angle_increment, range_min, range_max,
                         direction, half_angle):
    result = math.inf
    for i, r in valid_ranges(ranges, range_min, range_max):
        angle = angle_min + i * angle_increment
        diff = abs((angle - direction + math.pi) % (2 * math.pi) - math.pi)
        if diff <= half_angle:
            result = min(result, r)
    return result


def scan_points(x, y, yaw, ranges, angle_min, angle_increment, range_min, max_distance):
    points = []
    for i, r in valid_ranges(ranges, range_min, max_distance):
        angle = yaw + angle_min + i * angle_increment
        points.append((x + r * math.cos(angle), y + r * math.sin(angle)))
    return points

