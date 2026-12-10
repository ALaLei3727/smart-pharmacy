"""用实测地图及 C 停车位静态验证取样路径，不启动 ROS 节点。"""
import ast
import asyncio
import json
import math
from pathlib import Path
import re
import sys

import yaml
from nav_msgs.msg import OccupancyGrid
from pharmacy_ros2.keepout import FootprintClearance
from pharmacy_ros2.station_plan import direction_sections, path_values, select_station_path


def main(config, log):
    vehicle = yaml.safe_load((config / 'vehicle.yaml').read_text())
    points = yaml.safe_load((config / 'route.yaml').read_text())['coordinates']
    with (log / 'telemetry.jsonl').open() as stream:
        data = next(r['data'] for r in map(json.loads, stream) if r['topic'] == '/map')
    grid = OccupancyGrid()
    grid.info.height, grid.info.width = data['height'], data['width']
    grid.info.resolution = data['resolution']
    grid.info.origin.position.x, grid.info.origin.position.y = data['origin']
    grid.info.origin.orientation.w = 1.
    grid.data = data['cells']
    clearance = FootprintClearance(grid, json.loads(vehicle['footprint']))
    vehicle['_footprint_clearance'] = clearance
    stops = re.findall(r'C stopped pose=(\([^)]*\))', (log / 'launch.log').read_text(errors='replace'))
    assert stops, 'Missing recorded C stop'
    for stop in stops:
        source = {'C': ast.literal_eval(stop)}
        for origin, target in [('C', 'A'), ('A', 'B'), ('C', 'B')]:
            result = asyncio.run(select_station_path(None, source[origin], origin, target,
                                 'B' if target == 'A' else 'QR2', points, vehicle))
            assert result, f'No path {origin}->{target} from {source[origin]}'
            values = path_values(result[1])
            assert math.isfinite(clearance.penalty(values))
            sections = [path_values(p) for p in direction_sections(result[1])]
            lengths = []
            for section in sections:
                length = 0.
                for a, b in zip(section, section[1:]):
                    dx, dy = b[0]-a[0], b[1]-a[1]
                    length += math.copysign(math.hypot(dx, dy), dx*math.cos(a[2])+dy*math.sin(a[2]))
                lengths.append(round(length, 3))
            print(f'{origin}->{target}: {lengths} m', flush=True)
            if target == 'A':
                assert len(lengths) == 1 and lengths[0] > 0
                source['A'] = values[-1]
            else:
                assert len(lengths) == 2 and lengths[0] < 0 < lengths[1]
                x, y, yaw = points['B']
                assert math.dist(values[-1][:2], (x, y)) < .001
                straight = 0.
                for a, b in zip(reversed(values[:-1]), reversed(values[1:])):
                    if abs(math.remainder(a[2]-yaw, math.tau)) > 1e-5:
                        break
                    straight += math.dist(a[:2], b[:2])
                assert straight >= vehicle['b_straight_entry_length']-.001


if __name__ == '__main__':
    main(*map(Path, sys.argv[1:]))
