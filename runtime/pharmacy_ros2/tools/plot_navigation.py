"""Render the fixed map, task poses and optional dynamic navigation traces."""
# 固定地图和任务点作为底图，有轨迹数据时再叠加，坐标均使用地图参考系。
import argparse
import ast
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
    parser = argparse.ArgumentParser()
    parser.add_argument("--report", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    metadata = yaml.safe_load((root / "maps/competition.yaml").read_text())
    route = yaml.safe_load((root / "config/route.yaml").read_text())
    vehicle = yaml.safe_load((root / "config/vehicle.yaml").read_text())
    image = np.asarray(Image.open(root / "maps" / metadata["image"]))
    x, y = metadata["origin"][:2]
    scale = metadata["resolution"]
    fig, ax = plt.subplots(figsize=(9, 11))
    ax.imshow(image, cmap="gray", origin="upper",
              extent=[x, x+image.shape[1]*scale, y, y+image.shape[0]*scale])
    body = np.array(ast.literal_eval(vehicle["footprint"]), dtype=float)
    body = np.vstack([body, body[0]])
    for name, (px, py, yaw) in route["coordinates"].items():
        c, s = math.cos(yaw), math.sin(yaw)
        corners = body @ np.array([[c, s], [-s, c]]) + [px, py]
        ax.plot(corners[:, 0], corners[:, 1], color="tab:red", linewidth=1)
        ax.arrow(px, py, .25*c, .25*s, width=.012, color="tab:red")
        ax.annotate(name, (px, py), xytext=(5, 5), textcoords="offset points")
    if args.report:
        report = json.loads(args.report.read_text())
        trace = np.array(json.loads(args.report.with_name(
            args.report.stem+"_trace.json").read_text()))
        for edge in report.get("edges", []):
            start, end = edge.get("trace_range", [0, 0])
            segment = trace[start:end]
            if len(segment):
                ax.plot(segment[:, 1], segment[:, 2], linewidth=1.2,
                        label=edge["from"]+"->"+edge["to"])
        if "states" in report and len(trace):
            ax.plot(trace[:, 1], trace[:, 2], color="tab:blue", linewidth=1)
    ax.set(xlabel="map x (m)", ylabel="map y (m)", aspect="equal")
    ax.grid(alpha=.2)
    fig.tight_layout()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
