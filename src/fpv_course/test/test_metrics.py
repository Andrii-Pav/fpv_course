import csv
import math

from fpv_course.metrics import MissionMetrics, append_row


def test_plan_and_replan_are_counted_separately():
    metrics = MissionMetrics()
    cells = [(0, 0), (0, 1), (1, 2)]
    metrics.add_plan(cells, [(0.0, 0.0), (3.0, 0.0), (3.0, 4.0)], 10.0, 50, initial=True)
    metrics.add_plan(cells, [(0.0, 0.0), (1.0, 0.0)], 5.0, 20, initial=False)
    assert metrics.planned_length == 7.0
    assert (metrics.straight_moves, metrics.diagonal_moves, metrics.turns) == (1, 1, 1)
    assert metrics.replans == 1
    assert metrics.expanded == 70 and metrics.plan_time_ms == 15.0


def test_flown_distance_and_min_distance():
    metrics = MissionMetrics()
    for x, y in [(0, 0), (3, 0), (3, 4)]:
        metrics.add_position(x, y)
    metrics.add_distance(1.2)
    metrics.add_distance(0.8)
    assert metrics.flown_distance == 7.0
    assert metrics.min_distance == 0.8


def test_results_csv_has_header_once(tmp_path):
    path = tmp_path / "logs" / "results.csv"
    metrics = MissionMetrics()
    metrics.point_errors = [0.1, 0.3]
    for _ in range(2):
        append_row(str(path), metrics.row("base", 0.5, True, "completed"))
    rows = list(csv.DictReader(open(path)))
    assert len(rows) == 2
    assert math.isclose(float(rows[0]["mean_point_error_m"]), 0.2)
    assert rows[0]["success"] == "yes"
