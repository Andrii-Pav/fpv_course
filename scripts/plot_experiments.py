#!/usr/bin/env python3
import csv
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

COLUMNS = [
    ("safety_margin_m", "Відступ, м"),
    ("planned_length_m", "Запланований шлях, м"),
    ("flown_distance_m", "Пройдено, м"),
    ("plan_time_ms", "Час планування, мс"),
    ("expanded_cells", "Розгорнуті клітини"),
    ("replans", "Перебудови"),
    ("mission_time_s", "Тривалість місії, с"),
    ("min_distance_m", "Мін. відстань, м"),
    ("mean_point_error_m", "Сер. похибка точки, м"),
    ("max_point_error_m", "Макс. похибка точки, м"),
    ("success", "Успіх"),
]


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "results/T5/experiments.csv"
    rows = sorted(csv.DictReader(open(path)), key=lambda r: float(r["safety_margin_m"]))
    folder = os.path.dirname(path)

    lines = ["| " + " | ".join(title for _, title in COLUMNS) + " |",
             "|" + "---|" * len(COLUMNS)]
    for row in rows:
        lines.append("| " + " | ".join(row[key] for key, _ in COLUMNS) + " |")
    table = "\n".join(lines)
    open(os.path.join(folder, "experiments_table.md"), "w").write(table + "\n")
    print(table)

    margins = [float(r["safety_margin_m"]) for r in rows]
    labels = [f"{m:.1f}" for m in margins]

    def values(key):
        return [float(r[key]) for r in rows]

    fig, axes = plt.subplots(2, 2, figsize=(11, 8))
    plots = [
        (axes[0][0], ["planned_length_m", "flown_distance_m"], ["запланований", "пройдений"],
         "Довжина маршруту, м"),
        (axes[0][1], ["min_distance_m"], ["мінімальна відстань"], "Мінімальна відстань до перешкод, м"),
        (axes[1][0], ["mission_time_s"], ["тривалість"], "Тривалість місії, с"),
        (axes[1][1], ["expanded_cells"], ["розгорнуті клітини"], "Розгорнуті клітини (сумарно)"),
    ]
    for ax, keys, names, title in plots:
        width = 0.8 / len(keys)
        for i, (key, name) in enumerate(zip(keys, names)):
            positions = [j + (i - (len(keys) - 1) / 2) * width for j in range(len(rows))]
            bars = ax.bar(positions, values(key), width, label=name)
            ax.bar_label(bars, fmt="%g", fontsize=8)
        ax.set_ylim(0, max(max(values(k)) for k in keys) * 1.3)
        ax.set_xticks(range(len(rows)), labels)
        ax.set_xlabel("Безпечний відступ, м")
        ax.set_title(title)
        ax.grid(axis="y", alpha=0.3)
        if len(keys) > 1:
            ax.legend(loc="upper left", ncol=2)
    fig.suptitle("Вплив безпечного відступу на роботу системи (варіант 14, Dijkstra)")
    fig.tight_layout()
    output = os.path.join(folder, "experiments.png")
    fig.savefig(output, dpi=120)
    print(f"Збережено: {output}")


if __name__ == "__main__":
    main()
