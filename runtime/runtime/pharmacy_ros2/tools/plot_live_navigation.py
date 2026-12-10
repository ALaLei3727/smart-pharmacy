"""Plot recorded Nav2 plans against logged map localization, without reconstruction."""
# 从同一次记录读取规划路径和地图定位轨迹，可据两条线开始分离的位置排查偏差。
import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np
import yaml


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("log_directory", type=Path)
    args = parser.parse_args()
    folder = args.log_directory
    rows = [json.loads(line) for line in
            (folder / "telemetry.jsonl").read_text(encoding="utf-8").splitlines()]
    points = yaml.safe_load((folder / "route.yaml").read_text(encoding="utf-8"))["coordinates"]
    map_row = next(row["data"] for row in rows if row["topic"] == "/map")
    plans = [row for row in rows if row["topic"] == "/pharmacy/commanded_path" and
             row["data"]["frame"] == "map" and row["data"]["poses"]]
    actual = [row for row in rows if row["topic"] == "/test/map_pose"]
    if not actual:
        raise ValueError("Recorded map localization is required")
    fonts = {font.name for font in font_manager.fontManager.ttflist}
    for name in ("Microsoft YaHei", "SimHei", "Noto Sans CJK SC"):
        if name in fonts:
            plt.rcParams["font.sans-serif"] = [name]
            break
    plt.rcParams["axes.unicode_minus"] = False
    grid = np.array(map_row["cells"]).reshape(map_row["height"], map_row["width"])
    shade = np.where(grid < 0, .78, 1. - grid / 100.)
    x, y = map_row["origin"]
    resolution = map_row["resolution"]
    extent = [x, x + grid.shape[1]*resolution, y, y + grid.shape[0]*resolution]
    trace = np.array([row["data"][:2] for row in actual])
    fig, axes = plt.subplots(1, 2, figsize=(13, 9), layout="constrained")
    fig.suptitle("本次实车：导航规划路径与地图定位轨迹对照", fontsize=18)
    names = {"START": "起点", "QR1": "QR1", "QR2": "QR2",
             "A": "A", "B": "B", "C": "C",
             "LAB1": "1", "LAB2": "2", "LAB3": "3", "LAB4": "4"}
    for ax in axes:
        ax.imshow(shade, cmap="gray", vmin=0, vmax=1, origin="lower", extent=extent)
        start, qr1 = np.array(points["START"][:2]), np.array(points["QR1"][:2])
        ax.plot([start[0], qr1[0]], [start[1], qr1[1]], "--",
                color="#18865d", linewidth=2, label="起点→QR1 直行目标段")
        for i, row in enumerate(plans):
            path = np.array(row["data"]["poses"])
            ax.plot(path[:, 0], path[:, 1], color="#1264c2", linewidth=2.5,
                    label="实际下发给控制器的路径" if i == 0 else None)
        ax.plot(trace[:, 0], trace[:, 1], "-o", color="#db521e",
                linewidth=2, markersize=1.5, label="实车地图定位反馈")
        for key, pose in points.items():
            if ax is axes[1] and key not in ("START", "QR1", "C"):
                continue
            px, py, yaw = pose
            ax.plot(px, py, "o", color="#202020", markersize=4)
            ax.annotate(names[key], (px, py), xytext=(7, 5),
                        textcoords="offset points", fontsize=10)
            ax.arrow(px, py, .12*math.cos(yaw), .12*math.sin(yaw),
                     width=.007, head_width=.045, color="#555555", length_includes_head=True)
        ax.set_aspect("equal")
        ax.set_xlabel("地图 X（米）")
        ax.set_ylabel("地图 Y（米）")
        ax.grid(alpha=.16)
    summary_file = folder / "summary.json"
    summary = json.loads(summary_file.read_text(encoding="utf-8")) if summary_file.exists() else {}
    status = summary.get("result", "未提供结果")
    if not plans:
        status += "；日志中没有下发路径"
    axes[0].set_title("全图：本次已记录轨迹（%s）" % status, fontsize=12)
    axes[0].set_xlim(extent[:2])
    axes[0].set_ylim(extent[2:])
    axes[1].set_title("局部放大：%s，橙线是定位反馈" %
                      ("蓝线是计划" if plans else "绿虚线是直行目标"), fontsize=12)
    axes[1].set_xlim(-.08, 1.85)
    axes[1].set_ylim(-.30, 2.50)
    last_annotation = -10.
    for row in actual:
        elapsed = row["test_elapsed"]
        if elapsed is None or elapsed-last_annotation < 2.:
            continue
        px, py, yaw = row["data"]
        if not (-.08 <= px <= 1.85 and -.30 <= py <= 2.50):
            continue
        last_annotation = elapsed
        axes[1].annotate("%.1fs" % elapsed, (px, py), xytext=(7, -12),
                         textcoords="offset points", fontsize=9, color="#96390d")
        axes[1].arrow(px, py, .08*math.cos(yaw), .08*math.sin(yaw),
                      width=.004, head_width=.025, color="#db521e",
                      length_includes_head=True)
    qr1_state = next((row for row in rows if row["topic"] == "/pharmacy/state"
                      and isinstance(row["data"], dict)
                      and row["data"].get("state") == "QR1"
                      and row["test_elapsed"] is not None), None)
    if qr1_state:
        at_qr1 = next((row for row in actual
                       if row["test_elapsed"] is not None
                       and row["test_elapsed"] >= qr1_state["test_elapsed"]), None)
        if at_qr1:
            qx, qy = at_qr1["data"][:2]
            offset = np.linalg.norm(np.array([qx, qy]) - np.array(points["QR1"][:2]))
            axes[1].annotate("首次进入 QR1 阶段定位距目标约 %.0f cm" % (offset*100), (qx, qy),
                             xytext=(.05, -.23), textcoords="data", fontsize=10,
                             arrowprops={"arrowstyle": "->", "color": "#555555"})
    axes[0].legend(loc="lower left", fontsize=9, framealpha=.95)
    fig.supxlabel("橙线是定位估计，不是外部测量；图中未绘制未执行路段。", fontsize=11)
    target = folder / "planned_vs_actual.png"
    fig.savefig(target, dpi=160)
    plt.close(fig)
    print(target.resolve())


if __name__ == "__main__":
    main()
