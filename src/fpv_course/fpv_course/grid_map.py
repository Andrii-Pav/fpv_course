import math

import numpy as np

UNKNOWN = -1
OCCUPIED_THRESHOLD = 51


class GridMap:
    def __init__(self, cells, resolution, origin_x, origin_y):
        self.cells = np.asarray(cells, dtype=np.int8)
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y

    @property
    def height(self):
        return self.cells.shape[0]

    @property
    def width(self):
        return self.cells.shape[1]

    @classmethod
    def empty(cls, x_min, y_min, x_max, y_max, resolution):
        width = int(math.ceil((x_max - x_min) / resolution))
        height = int(math.ceil((y_max - y_min) / resolution))
        cells = np.full((height, width), UNKNOWN, dtype=np.int8)
        return cls(cells, resolution, x_min, y_min)

    def world_to_cell(self, x, y):
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        return row, col

    def cell_to_world(self, row, col):
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def contains(self, row, col):
        return 0 <= row < self.height and 0 <= col < self.width

    def paste(self, other):
        for row in range(other.height):
            x, y = other.cell_to_world(row, 0)
            dst_row, dst_col = self.world_to_cell(x, y)
            if not 0 <= dst_row < self.height:
                continue
            src = other.cells[row]
            col_from = max(0, -dst_col)
            col_to = min(other.width, self.width - dst_col)
            if col_from >= col_to:
                continue
            target = self.cells[dst_row, dst_col + col_from:dst_col + col_to]
            part = src[col_from:col_to]
            known = part != UNKNOWN
            target[known] = part[known]

    def occupied_mask(self):
        return self.cells >= OCCUPIED_THRESHOLD

    def unknown_mask(self):
        return self.cells == UNKNOWN

    def blocked_mask(self, safety_margin, keep_free=()):
        occupied = self.occupied_mask()
        radius = int(math.ceil(safety_margin / self.resolution))
        disk = [(d_row, d_col)
                for d_row in range(-radius, radius + 1)
                for d_col in range(-radius, radius + 1)
                if d_row * d_row + d_col * d_col <= radius * radius]

        blocked = occupied.copy()
        rows, cols = np.nonzero(occupied)
        for d_row, d_col in disk:
            r, c = rows + d_row, cols + d_col
            inside = (r >= 0) & (r < self.height) & (c >= 0) & (c < self.width)
            blocked[r[inside], c[inside]] = True

        for row, col in keep_free:
            for d_row, d_col in disk:
                r, c = row + d_row, col + d_col
                if self.contains(r, c) and not occupied[r, c]:
                    blocked[r, c] = False
        return blocked
