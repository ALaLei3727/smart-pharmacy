#!/usr/bin/env python3
"""Plot only the poses returned by the isolated Nav2 mission planner."""
import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
import yaml


def main():
    # 将导出的全局路径画在比赛地图上，检查站点顺序、进站方向和转弯空间。
    parser = argparse.ArgumentParser()
    parser.add_argument("report", type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    report = json.loads(args.report.read_text(encoding="utf-8"))
    metadata = yaml.safe_load((root / "maps/competition.yaml").read_text())
    image = np.asarray(Image.open(root / "maps" / metadata["image"]))
    resolution = float(metadata["resolution"])
    x, y = metadata["origin"][:2]
    extent = [x, x + image.shape[1] * resolution,
              y, y + image.shape[0] * resolution]

    fig, ax = plt.subplots(figsize=(10, 10))
    ax.imshow(image, cmap="gray", origin="upper", extent=extent,
              vmin=0, vmax=255, interpolation="nearest")
    ax.set_facecolor("#eeeeee")

    colors = plt.get_cmap("tab10")
    plans = report.get("plans", [])
    failed = next((item for item in plans if item.get("status") not in (4, "TASK_MANEUVER")), None)
    for plan_index, plan in enumerate(plans):
        poses = plan.get("poses", [])
        if len(poses) < 2:
            continue
        color = colors(plan_index % 10)
        xy = np.asarray(poses, dtype=float)[:, :2]
        directions = plan.get("directions", [])
        for i in range(len(xy) - 1):
            reverse = i < len(directions) and directions[i] == "reverse"
            ax.plot(xy[i:i+2, 0], xy[i:i+2, 1],
                    color="#d04a35" if reverse else color,
                    linestyle="--" if reverse else "-", linewidth=2.0,
                    alpha=.9, zorder=3)
        stride = max(1, len(poses) // 12)
        for i in range(0, len(poses) - 1, stride):
            a, b = poses[i], poses[i + 1]
            dx, dy = b[0] - a[0], b[1] - a[1]
            reverse = i < len(directions) and directions[i] == "reverse"
            ax.annotate("", xy=(a[0] + .55*dx, a[1] + .55*dy), xytext=(a[0], a[1]),
                        arrowprops={"arrowstyle": "-|>", "color": "#d04a35" if reverse else color,
                                    "lw": 1.2, "mutation_scale": 9}, zorder=4)
        mid = poses[len(poses)//2]
        ax.annotate(plan["segment"], (mid[0], mid[1]), xytext=(4, 5),
                    textcoords="offset points", fontsize=7, color="#222222",
                    bbox={"boxstyle": "round,pad=0.15", "fc": "white", "alpha": .72, "lw": 0})

    names = report.get("waypoints", {})
    for name, point in names.items():
        px, py, yaw = point
        ax.plot(px, py, marker="o", ms=5, color="#161616", zorder=6)
        ax.annotate(name, (px, py), xytext=(5, 5), textcoords="offset points",
                    fontsize=9, weight="bold", color="#111111", zorder=7)
        ax.annotate("", xy=(px + .16*math.cos(yaw), py + .16*math.sin(yaw)),
                    xytext=(px, py), arrowprops={"arrowstyle": "->", "color": "#161616", "lw": 1.1},
                    zorder=6)

    if failed:
        ax.text(.02, .98, "PLANNING FAILED at: " + failed["segment"] +
                " (status " + str(failed["status"]) + ")",
                transform=ax.transAxes, va="top", color="#a40000", weight="bold",
                bbox={"boxstyle": "round,pad=.35", "fc": "white", "ec": "#a40000"})
    else:
        ax.text(.02, .98, "Static Nav2 plan; not physically tested",
                transform=ax.transAxes, va="top", color="#333333",
                bbox={"boxstyle": "round,pad=.35", "fc": "white", "ec": "#777777"})

    from matplotlib.lines import Line2D
    legend = [Line2D([0], [0], color="#2878b5", lw=2, label="Forward (segment colors)"),
              Line2D([0], [0], color="#d04a35", lw=2, ls="--", label="Reverse")]
    ax.legend(handles=legend, loc="lower right")
    ax.set(xlabel="Map X (m)", ylabel="Map Y (m)", aspect="equal",
           title="Global mission plan: " + " → ".join(report.get("sequence", [])))
    ax.set_xlim(extent[0] - .15, extent[1] + .15)
    ax.set_ylim(extent[2] - .15, extent[3] + .15)
    ax.grid(alpha=.18)
    fig.tight_layout()
    output = args.report.with_name("global_planned_route.png")
    fig.savefig(output, dpi=180)
    plt.close(fig)
    print(output)


if __name__ == "__main__":
    main()
