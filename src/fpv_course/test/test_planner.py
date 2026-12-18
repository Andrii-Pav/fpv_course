import math

import numpy as np

from fpv_course.planner import make_planner


def free_grid(size=10):
    return np.zeros((size, size), dtype=bool), np.zeros((size, size), dtype=bool)


def test_dijkstra_straight_line_cost():
    blocked, unknown = free_grid()
    result = make_planner("D").plan(blocked, unknown, (0, 0), (0, 5))
    assert result.cells[0] == (0, 0) and result.cells[-1] == (0, 5)
    assert len(result.cells) == 6
    assert result.expanded > 0


def test_dijkstra_uses_diagonals():
    blocked, unknown = free_grid()
    result = make_planner("D").plan(blocked, unknown, (0, 0), (4, 4))
    assert len(result.cells) == 5


def test_path_goes_around_wall():
    blocked, unknown = free_grid()
    blocked[0:8, 5] = True
    result = make_planner("D").plan(blocked, unknown, (0, 0), (0, 9))
    assert result.cells[-1] == (0, 9)
    assert all(not blocked[cell] for cell in result.cells)


def test_no_diagonal_through_corner():
    blocked, unknown = free_grid(3)
    blocked[0, 1] = True
    blocked[1, 0] = True
    result = make_planner("D").plan(blocked, unknown, (0, 0), (1, 1))
    assert result.cells == []


def test_no_path_when_goal_enclosed():
    blocked, unknown = free_grid()
    blocked[:, 5] = True
    result = make_planner("D").plan(blocked, unknown, (0, 0), (0, 9))
    assert result.cells == []


def test_astar_expands_fewer_cells_than_dijkstra():
    blocked, unknown = free_grid(30)
    dijkstra = make_planner("D").plan(blocked, unknown, (0, 0), (29, 29))
    astar = make_planner("B").plan(blocked, unknown, (0, 0), (29, 29))
    assert astar.expanded < dijkstra.expanded
    assert len(astar.cells) == len(dijkstra.cells)


def test_unknown_cells_cost_more():
    blocked, unknown = free_grid()
    unknown[0, 1:9] = True
    result = make_planner("D", unknown_cost=3.0).plan(blocked, unknown, (0, 0), (0, 9))
    assert any(row > 0 for row, _ in result.cells)
    assert not math.isinf(result.time_ms)
