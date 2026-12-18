import heapq
import math
import time
from dataclasses import dataclass

NEIGHBORS_4 = [(-1, 0), (1, 0), (0, -1), (0, 1)]
NEIGHBORS_8 = NEIGHBORS_4 + [(-1, -1), (-1, 1), (1, -1), (1, 1)]


def zero(a, b):
    return 0.0


def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def diagonal(a, b):
    d_row, d_col = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (d_row + d_col) + (math.sqrt(2) - 2) * min(d_row, d_col)


@dataclass
class PlanResult:
    cells: list
    expanded: int
    time_ms: float


class GridPlanner:
    def __init__(self, neighbors, heuristic, weight, unknown_cost=1.0):
        self.neighbors = neighbors
        self.heuristic = heuristic
        self.weight = weight
        self.unknown_cost = unknown_cost

    def plan(self, blocked, unknown, start, goal):
        started = time.perf_counter()
        height, width = blocked.shape
        cost = {start: 0.0}
        parent = {start: None}
        queue = [(0.0, start)]
        closed = set()

        while queue:
            _, cell = heapq.heappop(queue)
            if cell in closed:
                continue
            closed.add(cell)
            if cell == goal:
                break
            row, col = cell
            for d_row, d_col in self.neighbors:
                nxt = (row + d_row, col + d_col)
                if not (0 <= nxt[0] < height and 0 <= nxt[1] < width):
                    continue
                if blocked[nxt] or nxt in closed:
                    continue
                if d_row and d_col and (blocked[row + d_row, col] or blocked[row, col + d_col]):
                    continue
                step = math.sqrt(2) if d_row and d_col else 1.0
                if unknown[nxt]:
                    step *= self.unknown_cost
                new_cost = cost[cell] + step
                if new_cost < cost.get(nxt, math.inf):
                    cost[nxt] = new_cost
                    parent[nxt] = cell
                    priority = new_cost + self.weight * self.heuristic(nxt, goal)
                    heapq.heappush(queue, (priority, nxt))

        cells = []
        if goal in closed:
            cell = goal
            while cell is not None:
                cells.append(cell)
                cell = parent[cell]
            cells.reverse()
        elapsed_ms = (time.perf_counter() - started) * 1000.0
        return PlanResult(cells, len(closed), elapsed_ms)


ALGORITHMS = {
    "A": (NEIGHBORS_4, manhattan, 1.0),
    "B": (NEIGHBORS_8, diagonal, 1.0),
    "C": (NEIGHBORS_8, diagonal, 1.5),
    "D": (NEIGHBORS_8, zero, 0.0),
}


def make_planner(code, unknown_cost=1.0):
    neighbors, heuristic, weight = ALGORITHMS[code]
    return GridPlanner(neighbors, heuristic, weight, unknown_cost)
