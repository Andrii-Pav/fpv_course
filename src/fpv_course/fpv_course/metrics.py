import csv
import math
import os

from .path_tools import count_moves, count_turns, path_length


class MissionMetrics:
    def __init__(self):
        self.planned_length = 0.0
        self.flown_distance = 0.0
        self.plan_time_ms = 0.0
        self.expanded = 0
        self.replans = 0
        self.straight_moves = 0
        self.diagonal_moves = 0
        self.turns = 0
        self.min_distance = math.inf
        self.point_errors = []
        self.start_time = None
        self.end_time = None
        self._last_position = None

    def add_plan(self, cells, points, plan_time_ms, expanded, initial):
        self.plan_time_ms += plan_time_ms
        self.expanded += expanded
        if not initial:
            self.replans += 1
            return
        straight, diagonal = count_moves(cells)
        self.straight_moves += straight
        self.diagonal_moves += diagonal
        self.turns += count_turns(points)
        self.planned_length += path_length(points)

    def add_position(self, x, y):
        if self._last_position is not None:
            self.flown_distance += math.dist(self._last_position, (x, y))
        self._last_position = (x, y)

    def add_distance(self, distance):
        self.min_distance = min(self.min_distance, distance)

    def duration(self):
        if self.start_time is None or self.end_time is None:
            return 0.0
        return self.end_time - self.start_time

    def row(self, label, safety_margin, success, reason):
        errors = self.point_errors or [math.nan]
        return {
            "run": label,
            "safety_margin_m": safety_margin,
            "planned_length_m": round(self.planned_length, 2),
            "flown_distance_m": round(self.flown_distance, 2),
            "plan_time_ms": round(self.plan_time_ms, 1),
            "expanded_cells": self.expanded,
            "replans": self.replans,
            "straight_moves": self.straight_moves,
            "diagonal_moves": self.diagonal_moves,
            "turns": self.turns,
            "mission_time_s": round(self.duration(), 1),
            "min_distance_m": round(self.min_distance, 2),
            "mean_point_error_m": round(sum(errors) / len(errors), 3),
            "max_point_error_m": round(max(errors), 3),
            "success": "yes" if success else "no",
            "result": reason,
        }


def append_row(path, row):
    directory = os.path.dirname(path)
    if directory:
        os.makedirs(directory, exist_ok=True)
    new_file = not os.path.exists(path)
    with open(path, "a", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(row))
        if new_file:
            writer.writeheader()
        writer.writerow(row)
