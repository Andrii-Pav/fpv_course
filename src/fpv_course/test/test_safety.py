import math

from fpv_course.safety import min_distance, min_distance_in_cone

ANGLE_MIN, STEP = -math.pi, math.pi / 4


def test_min_distance_ignores_invalid_values():
    ranges = [math.inf, 0.01, 2.0, float("nan"), 1.5, 50.0]
    assert min_distance(ranges, 0.08, 10.0) == 1.5
    assert min_distance([math.inf], 0.08, 10.0) == math.inf


def test_cone_sees_only_obstacle_in_direction():
    ranges = [5.0] * 8
    ranges[4] = 0.5
    ahead = min_distance_in_cone(ranges, ANGLE_MIN, STEP, 0.08, 10.0, 0.0, math.radians(25))
    behind = min_distance_in_cone(ranges, ANGLE_MIN, STEP, 0.08, 10.0, math.pi, math.radians(25))
    assert ahead == 0.5
    assert behind == 5.0


def test_scan_points_in_map_frame():
    from fpv_course.safety import scan_points
    ranges = [1.0, math.inf, 5.0, 2.0]
    points = scan_points(1.0, 2.0, 0.0, ranges, -math.pi, math.pi / 2, 0.08, 3.0)
    assert len(points) == 2
    assert math.isclose(points[0][0], 0.0) and math.isclose(points[0][1], 2.0, abs_tol=1e-9)
    assert math.isclose(points[1][1], 4.0)

