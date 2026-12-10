#!/usr/bin/env python3
"""Compare a stationary scan with the map without sending poses or commands."""
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from scipy.optimize import differential_evolution
from sensor_msgs.msg import LaserScan
import yaml


def main():
    root = Path.home() / "pharmacy_ros2"
    output = root / "logs" / ("map_alignment_" + time.strftime("%Y%m%d_%H%M%S"))
    output.mkdir(parents=True)
    metadata = yaml.safe_load((root / "maps/competition.yaml").read_text())
    image = cv2.imread(str(root / "maps" / metadata["image"]), cv2.IMREAD_GRAYSCALE)
    image = np.flipud(image)
    occupied_probability = image / 255.0 if metadata["negate"] else 1 - image / 255.0
    occupied = occupied_probability > metadata["occupied_thresh"]
    free = occupied_probability < metadata["free_thresh"]
    resolution = metadata["resolution"]
    origin = np.array(metadata["origin"][:2])
    if abs(metadata["origin"][2]) > 1e-6:
        raise RuntimeError("Diagnostic currently requires an axis-aligned map")
    distance = cv2.distanceTransform((~occupied).astype(np.uint8), cv2.DIST_L2, 5) * resolution
    rclpy.init()
    node = rclpy.create_node("stationary_scan_map_diagnosis")
    received = []
    subscription = node.create_subscription(
        LaserScan, "/scan", lambda msg: received.append(msg), qos_profile_sensor_data)
    end = time.monotonic() + 8
    while time.monotonic() < end and len(received) < 5:
        rclpy.spin_once(node, timeout_sec=.1)
    del subscription
    node.destroy_node()
    rclpy.shutdown()
    if not received:
        raise RuntimeError("No live laser scans")
    scan = received[-1]
    ranges = np.array(scan.ranges)
    angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
    valid = np.isfinite(ranges) & (ranges > max(scan.range_min, .15)) & (ranges < min(scan.range_max, 8))
    laser_points = np.column_stack((ranges[valid] * np.cos(angles[valid]),
                                   ranges[valid] * np.sin(angles[valid])))
    vehicle = yaml.safe_load((root / "config/vehicle.yaml").read_text())
    laser_pose = vehicle["laser_pose"]
    c, s = math.cos(laser_pose[5]), math.sin(laser_pose[5])
    points = laser_points @ np.array([[c, s], [-s, c]]) + np.array(laser_pose[:2])
    np.savez_compressed(output / "scan.npz", points=points, ranges=ranges,
                        angle_min=scan.angle_min, angle_increment=scan.angle_increment)
    points = points[::2]
    height, width = image.shape

    def errors(pose, query=points):
        # 将扫描点投到候选位姿上，根据它们离地图障碍的距离评估对齐程度。
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        world = query @ np.array([[c, s], [-s, c]]) + [x, y]
        cells = np.floor((world - origin) / resolution).astype(int)
        inside = ((cells[:, 0] >= 0) & (cells[:, 0] < width)
                  & (cells[:, 1] >= 0) & (cells[:, 1] < height))
        error = np.full(len(query), .6)
        ix, iy = cells[inside, 0], cells[inside, 1]
        error[inside] = np.where(free[iy, ix] | occupied[iy, ix],
                                 np.minimum(distance[iy, ix], .6), .6)
        return error, world

    # Check the robot center and ray interiors as well as laser endpoints.
    interiors = np.concatenate([points * fraction for fraction in (.25, .5, .75)])

    def objective(pose):
        cell = np.floor((np.array(pose[:2]) - origin) / resolution).astype(int)
        if not (0 <= cell[0] < width and 0 <= cell[1] < height) or not free[cell[1], cell[0]]:
            return 2.0
        error, _ = errors(pose)
        _, ray_world = errors(pose, interiors)
        rc = np.floor((ray_world - origin) / resolution).astype(int)
        inside = (rc[:, 0] >= 0) & (rc[:, 0] < width) & (rc[:, 1] >= 0) & (rc[:, 1] < height)
        blocked = np.ones(len(rc), dtype=bool)
        blocked[inside] = occupied[rc[inside, 1], rc[inside, 0]]
        return float(np.mean(np.minimum(error, .3)) + .25 * np.mean(blocked))

    route = yaml.safe_load((root / "config/route.yaml").read_text())
    reference = route["coordinates"]["START"]
    ref_error, _ = errors(reference)
    report = {"reference": reference, "reference_mean_error": float(np.mean(ref_error)),
              "reference_fraction_within_10cm": float(np.mean(ref_error < .10)),
              "candidates": [], "diagnostic_only": True}
    bounds = [(origin[0], origin[0] + width * resolution),
              (origin[1], origin[1] + height * resolution), (-math.pi, math.pi)]
    for seed in range(6):
        result = differential_evolution(objective, bounds, seed=seed, popsize=22,
                                        maxiter=180, tol=.002, polish=False)
        error, _ = errors(result.x)
        report["candidates"].append({
            "pose": result.x.tolist(), "score": float(result.fun),
            "fraction_within_10cm": float(np.mean(error < .1)),
        })
    report["candidates"].sort(key=lambda item: item["score"])
    canvas = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    for label, pose, color in [
        ("reference", reference, (0, 0, 255)),
        ("candidate", report["candidates"][0]["pose"], (0, 170, 0)),
    ]:
        _, world = errors(pose)
        cells = np.floor((world - origin) / resolution).astype(int)
        for x, y in cells:
            if 0 <= x < width and 0 <= y < height:
                cv2.circle(canvas, (x, y), 1, color, -1)
        x, y = np.floor((np.array(pose[:2]) - origin) / resolution).astype(int)
        cv2.circle(canvas, (x, y), 3, color, -1)
    cv2.imwrite(str(output / "alignment.png"), cv2.resize(np.flipud(canvas), None,
                fx=3, fy=3, interpolation=cv2.INTER_NEAREST))
    (output / "report.json").write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2), flush=True)
    print("OUTPUT=" + str(output), flush=True)


if __name__ == "__main__":
    main()
