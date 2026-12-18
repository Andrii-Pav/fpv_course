import numpy as np

from fpv_course.grid_map import GridMap, UNKNOWN


def make_map(cells):
    return GridMap(np.array(cells), resolution=0.1, origin_x=-1.0, origin_y=-2.0)


def test_world_cell_round_trip():
    grid = make_map(np.zeros((40, 30)))
    row, col = grid.world_to_cell(0.26, 0.04)
    assert (row, col) == (20, 12)
    assert np.allclose(grid.cell_to_world(row, col), (0.25, 0.05))


def test_safety_margin_inflates_obstacle():
    cells = np.zeros((21, 21))
    cells[10, 10] = 100
    blocked = make_map(cells).blocked_mask(safety_margin=0.3)
    assert blocked[10, 13] and blocked[13, 10]
    assert not blocked[10, 14]
    assert not blocked[13, 13]


def test_keep_free_clears_margin_but_not_wall():
    cells = np.zeros((21, 21))
    cells[10, 10] = 100
    blocked = make_map(cells).blocked_mask(0.3, keep_free=[(10, 12)])
    assert not blocked[10, 12]
    assert blocked[10, 10]


def test_paste_copies_only_known_cells():
    world = GridMap.empty(-1.0, -1.0, 1.0, 1.0, resolution=0.1)
    slam = GridMap(np.array([[100, UNKNOWN], [0, 0]]), 0.1, 0.0, 0.0)
    world.paste(slam)
    assert world.cells[world.world_to_cell(0.05, 0.05)] == 100
    assert world.cells[world.world_to_cell(0.15, 0.05)] == UNKNOWN
    assert world.cells[world.world_to_cell(0.15, 0.15)] == 0


def test_value_50_is_not_an_obstacle():
    cells = np.zeros((5, 5))
    cells[1, 1] = 50
    cells[3, 3] = 51
    blocked = make_map(cells).blocked_mask(safety_margin=0.0)
    assert not blocked[1, 1]
    assert blocked[3, 3]
