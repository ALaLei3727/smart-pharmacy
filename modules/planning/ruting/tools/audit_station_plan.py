"""复核实车选路的静态净距，并输出窄处与提前减速位置。"""
import argparse
import ast
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
import yaml


def audit(report_file, map_config, vehicle_config, trial=None):
    report = json.loads(report_file.read_text(encoding="utf8"))
    cfg = yaml.safe_load(map_config.read_text(encoding="utf8"))
    vehicle = yaml.safe_load(vehicle_config.read_text(encoding="utf8"))
    pgm = Image.open(map_config.parent / cfg["image"]).convert("L")
    res = cfg["resolution"]
    ox, oy, angle = cfg["origin"]
    car = np.asarray(ast.literal_eval(vehicle["footprint"]))
    xmin, ymin = car.min(axis=0)
    xmax, ymax = car.max(axis=0)
    if angle != 0 or len({tuple(p) for p in car}) != 4 or len(set(car[:, 0])) != 2 or len(set(car[:, 1])) != 2:
        raise ValueError("Audit requires an axis-aligned map and rectangular footprint")
    radius = max(math.hypot(*p) for p in car)
    occupancy = np.asarray(pgm, dtype=float)[::-1] / 255.
    occupancy = occupancy if cfg.get("negate") else 1 - occupancy
    row, col = np.nonzero(occupancy >= cfg["free_thresh"])
    xx, yy = ox + (col + .5) * res, oy + (row + .5) * res
    pad = vehicle["footprint_padding"]
    # 实测扰动取任意平移方向和任意偏航符号，并给采样间距留出半步。
    uncertainty = .031 + 2 * radius * math.sin(.099 / 2) + .006
    speed = vehicle["max_speed"]
    decel = vehicle["linear_deceleration"]
    lag = vehicle["linear_response_delay"] + vehicle["linear_response_time_constant"]
    from pharmacy_ros2.keepout import keepout_cells
    grid = np.where(occupancy > cfg["occupied_thresh"], 100,
                    np.where(occupancy < cfg["free_thresh"], 0, -1)).astype(np.int8)
    red = keepout_cells(grid, res, cfg["origin"])
    rgb = np.asarray(pgm.convert("RGB")).copy()
    rgb[red[::-1]] = (225, 57, 63)
    canvas = Image.fromarray(rgb).resize((pgm.width * 3, pgm.height * 3), resample=0)
    draw = ImageDraw.Draw(canvas)

    def pixel(p):
        return (int(3*(p[0]-ox)/res), int(3*(pgm.height-(p[1]-oy)/res)))

    def clearance(x, y, yaw):
        # 栅格外也按障碍处理；格心距离减半条对角线是保守下界。
        c, s = math.cos(yaw), math.sin(yaw)
        px, py = x + c*car[:, 0] - s*car[:, 1], y + s*car[:, 0] + c*car[:, 1]
        edge = min(px.min()-ox, ox+pgm.width*res-px.max(), py.min()-oy, oy+pgm.height*res-py.max())
        mask = (np.abs(xx-x) < radius+1) & (np.abs(yy-y) < radius+1)
        dx, dy = xx[mask]-x, yy[mask]-y
        bx, by = c*dx+s*dy, -s*dx+c*dy
        dist = np.hypot(np.maximum(0, np.maximum(xmin-bx, bx-xmax)),
                        np.maximum(0, np.maximum(ymin-by, by-ymax))).min(initial=1.)
        return max(0., min(edge, dist-res/math.sqrt(2)))

    rows = []
    for item in report["plans"]:
        poses = item["poses"]
        if len(poses) < 2:
            rows.append(dict(segment=item["segment"], passed=False, reason="no path"))
            continue
        samples, offsets, caps = [], [], []
        offset, last_dir = 0., None
        for a, b in zip(poses, poses[1:]):
            dx, dy = b[0]-a[0], b[1]-a[1]
            ds, dh = math.hypot(dx, dy), math.remainder(b[2]-a[2], math.tau)
            if ds < 1e-8 and abs(dh) < 1e-8:
                continue
            n = max(1, math.ceil((ds + radius*abs(dh))/.01))
            direction = dx*math.cos(a[2])+dy*math.sin(a[2]) >= 0
            k = abs(dh)/max(1e-8, ds)
            cap = min(speed if direction else vehicle["max_reverse_speed"],
                      math.sqrt(vehicle["max_lateral_acceleration"]/max(k, 1e-8)),
                      vehicle["max_angular_speed"]/max(k, 1e-8))
            for i in range(n):
                t = i/n
                samples.append((a[0]+t*dx, a[1]+t*dy, a[2]+t*dh))
                offsets.append(offset+t*ds)
                caps.append(0. if i == 0 and last_dir is not None and direction != last_dir else cap)
            offset += ds
            last_dir = direction
        samples.append(poses[-1])
        offsets.append(offset)
        caps.append(0.)
        clear = [clearance(*p) for p in samples]
        j = int(np.argmin(clear))
        limits = np.array(caps)
        # 对每个降速或停车点反推：反应时间内维持原速，随后匀减速。
        for i in range(1, len(caps)):
            if caps[i] >= caps[i-1]:
                continue
            distance = offsets[i] - np.asarray(offsets[:i])
            brake = np.sqrt((decel*lag)**2 + caps[i]**2 + 2*decel*distance) - decel*lag
            limits[:i] = np.minimum(limits[:i], np.maximum(caps[i], brake))
        safe = clear[j]-uncertainty >= pad
        draw.line([pixel(p) for p in samples], fill=(0, 130, 150), width=3)
        x, y = pixel(samples[j])
        draw.ellipse((x-5, y-5, x+5, y+5), fill=(20, 138, 64) if safe else (220, 45, 30))
        brakes = [i for i in range(len(samples)) if limits[i] + .01 < caps[i]]
        if brakes:
            x, y = pixel(samples[brakes[0]])
            draw.rectangle((x-4, y-4, x+4, y+4), fill=(235, 142, 0))
        rows.append(dict(segment=item["segment"], passed=bool(safe), length_m=offset,
                         clearance_m=clear[j], robust_lower_bound_m=max(0.,clear[j]-uncertainty),
                         bottleneck=samples[j], braking_from_m=offsets[brakes[0]] if brakes else None,
                         speed_profile=list(zip(offsets, limits.tolist()))))
    output = report_file.parent
    observed = None
    if trial:
        trace = []
        for line in trial.read_text(encoding="utf8").splitlines():
            row = json.loads(line)
            task = row.get("task") or {}
            if task.get("position") == "QR1" and task.get("target") == "C":
                trace.append(row)
            elif trace:
                if task.get("state") == "ERROR" and row.get("pose"):
                    trace.append(row)
                break
        if len(trace) < 2:
            raise ValueError("Trial has no QR1 -> C trace")
        end = trace[-1]
        draw.line([pixel(row["pose"]) for row in trace], fill=(176, 39, 146), width=4)
        x, y = pixel(end["pose"])
        draw.text((x+6, y), "old run end", fill=(137, 14, 102), stroke_width=1, stroke_fill="white")
        observed = dict(samples=len(trace), final_pose=end["pose"], final_speed=end["speed"],
                        final_state=end["task"]["state"], final_static_clearance_m=clearance(*end["pose"]))
    for name, point in report.get("waypoints", {}).items():
        if name in report["sequence"]:
            x, y = pixel(point)
            draw.text((x+5, y+5), name, fill=(24, 24, 24), stroke_width=1, stroke_fill="white")
    canvas.save(output/"clearance.png")
    data = dict(passed=bool(report["passed"] and all(r["passed"] for r in rows)),
                required_clearance_m=pad, translation_m=.031, heading_rad=.099, segments=rows,
                historical_trace=observed)
    (output/"clearance.json").write_text(json.dumps(data, indent=2), encoding="utf8")
    for r in rows:
        print(r["segment"], r["passed"], round(100*r.get("robust_lower_bound_m", 0), 1))
    return data


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("report", "map", "vehicle"):
        parser.add_argument(key, type=Path)
    parser.add_argument("--trial", type=Path)
    args = parser.parse_args()
    raise SystemExit(0 if audit(args.report, args.map, args.vehicle, args.trial)["passed"] else 1)
