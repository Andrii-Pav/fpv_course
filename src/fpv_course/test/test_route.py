import math

from fpv_course.route import PathFollower, point_error, route_targets


def test_route_targets_formula():
    targets = route_targets(1.0, 2.0, [(5.2, -0.4), (4.0, 0.5)])
    assert targets[0] == (1.0 - 5.2, 2.0 + 0.4)
    assert targets[1] == (1.0 - 4.0, 2.0 - 0.5)


def test_point_error():
    assert point_error((3.0, 4.0), (0.0, 0.0)) == 5.0


def make_follower(points):
    return PathFollower(points, max_speed=0.6, gain=0.8, min_speed=0.1,
                        waypoint_tolerance=0.3, goal_tolerance=0.2)


def test_speed_is_limited_and_slows_near_goal():
    follower = make_follower([(0.0, 0.0), (5.0, 0.0)])
    vx, vy, done = follower.command(0.0, 0.0)
    assert math.isclose(math.hypot(vx, vy), 0.6) and not done
    vx, _, _ = follower.command(4.5, 0.0)
    assert vx < 0.6


def test_switches_waypoint_and_reaches_goal():
    follower = make_follower([(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)])
    follower.command(0.8, 0.0)
    assert follower.index == 2
    assert follower.command(1.0, 0.85)[2] is True


def test_acceleration_is_limited():
    follower = PathFollower([(0.0, 0.0), (5.0, 0.0)], max_speed=0.6, gain=0.8,
                            min_speed=0.1, waypoint_tolerance=0.2, goal_tolerance=0.2,
                            accel_step=0.05)
    speeds = [follower.command(0.0, 0.0)[0] for _ in range(3)]
    assert [round(v, 2) for v in speeds] == [0.05, 0.1, 0.15]
