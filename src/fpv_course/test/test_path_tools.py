import numpy as np

from fpv_course.path_tools import count_moves, count_turns, path_length, smooth


def test_count_moves():
    assert count_moves([(0, 0), (0, 1), (1, 2), (2, 3)]) == (1, 2)


def test_smoothing_removes_points_in_open_space():
    blocked = np.zeros((10, 10), dtype=bool)
    cells = [(0, 0), (0, 1), (1, 2), (2, 3), (3, 3), (4, 4)]
    assert smooth(cells, blocked) == [(0, 0), (4, 4)]


def test_smoothing_keeps_corner_near_wall():
    blocked = np.zeros((10, 10), dtype=bool)
    blocked[0:5, 3] = True
    cells = [(0, 0), (5, 0), (6, 1), (6, 2), (6, 3), (5, 4), (0, 6)]
    result = smooth(cells, blocked)
    assert result[0] == (0, 0) and result[-1] == (0, 6)
    assert len(result) > 2


def test_length_and_turns():
    points = [(0.0, 0.0), (3.0, 0.0), (3.0, 4.0), (3.0, 6.0)]
    assert path_length(points) == 9.0
    assert count_turns(points) == 1


def test_point_ahead_on_path():
    from fpv_course.path_tools import point_ahead
    path = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0)]
    assert point_ahead(path, (1.0, 0.3), 2.0) == (3.0, 0.0)
    assert point_ahead(path, (1.0, 0.0), 4.0) == (4.0, 1.0)
    assert point_ahead(path, (1.0, 0.0), 10.0) is None
