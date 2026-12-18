#!/usr/bin/env python3
import argparse
import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")


def read_csv(folder, name):
    path = os.path.join(folder, name)
    if not os.path.exists(path):
        return []
    with open(path) as file:
        return list(csv.DictReader(file))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("label", nargs="?", default="base")
    parser.add_argument("--dir", default=os.path.join(ROOT, "logs"))
    args = parser.parse_args()
    label, folder = args.label, args.dir
    data = np.load(os.path.join(folder, f"map_{label}.npz"))
    cells, resolution = data["cells"], float(data["resolution"])
    origin_x, origin_y = data["origin"]
    extent = [origin_x, origin_x + cells.shape[1] * resolution,
              origin_y, origin_y + cells.shape[0] * resolution]

    image = np.full(cells.shape, 0.75)
    image[cells == 0] = 1.0
    image[cells >= 50] = 0.0

    fig, ax = plt.subplots(figsize=(9, 9))
    ax.imshow(image, origin="lower", extent=extent, cmap="gray", vmin=0, vmax=1)

    paths = {}
    for row in read_csv(folder, f"paths_{label}.csv"):
        key = (row["target"], row["replan"])
        paths.setdefault(key, []).append((float(row["x"]), float(row["y"])))
    for i, points in enumerate(paths.values()):
        xs, ys = zip(*points)
        ax.plot(xs, ys, "--", color="tab:orange", linewidth=1,
                label="заплановані шляхи" if i == 0 else None)

    track = read_csv(folder, f"telemetry_{label}.csv")
    if track:
        ax.plot([float(r["x"]) for r in track], [float(r["y"]) for r in track],
                color="tab:blue", linewidth=2, label="фактична траєкторія")
        ax.plot(float(track[0]["x"]), float(track[0]["y"]), "k^", markersize=10, label="старт")

    for i, (x, y) in enumerate(data["targets"], 1):
        ax.plot(x, y, "o", color="tab:red", markersize=8)
        ax.annotate(f"P{i}", (x, y), xytext=(5, 5), textcoords="offset points",
                    color="tab:red", fontweight="bold")

    ax.set_xlabel("x, м")
    ax.set_ylabel("y, м")
    ax.set_title(f"Політ {label}: безпечний відступ {float(data['safety_margin'])} м")
    ax.grid(alpha=0.3)
    ax.legend(loc="lower right")
    output = os.path.join(folder, f"plot_{label}.png")
    fig.savefig(output, dpi=120, bbox_inches="tight")
    print(f"Збережено: {output}")


if __name__ == "__main__":
    main()
