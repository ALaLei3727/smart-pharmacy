"""Goal-aligned approach constraints for the autonomous planner."""
import math


def departure_pose(source, target, pose, distance=.30):
    """Give the tight C departure room, with a separately stopped reverse leg."""
    if source != "C" or target not in ("A", "B"):
        return None
    x, y, yaw = map(float, pose)
    if not all(math.isfinite(v) for v in (x, y, yaw, distance)) or distance <= 0:
        raise ValueError("Invalid departure pose")
    return (x-distance*math.cos(yaw), y-distance*math.sin(yaw), yaw)


def approach_poses(target, distance=.18, entry_yaw=None):
    x, y, recorded_yaw = map(float, target)
    yaw = recorded_yaw if entry_yaw is None else float(entry_yaw)
    if not all(math.isfinite(v) for v in (x, y, yaw, distance)) or distance <= 0:
        raise ValueError("Invalid goal approach")
    return [(x-distance*math.cos(yaw), y-distance*math.sin(yaw), yaw),
            (x, y, yaw)]


def mission_goal_poses(source, target, source_name, target_name, vehicle,
                       distance=.18):
    """Create the shared task and preview approach poses from a leg's source."""
    sx, sy = map(float, source[:2])
    tx, ty, recorded_yaw = map(float, target)
    arm = vehicle.get("body_center_ahead_of_axle", 0.)
    # 先在车身中心坐标下选进站方向，再按新朝向换回后轴目标。只改 yaw 会把车身中心挪离窗口。
    tx += arm * math.cos(recorded_yaw)
    ty += arm * math.sin(recorded_yaw)
    sx += arm * math.cos(source[2])
    sy += arm * math.sin(source[2])
    if not all(math.isfinite(v) for v in (sx, sy, tx, ty, recorded_yaw)):
        raise ValueError("Invalid mission leg pose")
    if target_name == "C" and source_name == "QR1":
        distance = max(distance, float(vehicle.get("c_approach_distance", distance)))
        offset = vehicle.get("c_goal_offset", [-.022, -.048])
        tx += float(offset[0])
        ty += float(offset[1])
        yaw = float(vehicle.get("qr1_to_c_entry_yaw", .70))
    else:
        dx, dy = tx - sx, ty - sy
        yaw = (recorded_yaw if math.hypot(dx, dy) < .05
               else math.atan2(dy, dx))
    return approach_poses((tx-arm*math.cos(yaw), ty-arm*math.sin(yaw), recorded_yaw), distance=distance,
                          entry_yaw=yaw)


def maneuver_cost(poses, radius):
    """Charge one turning radius for each forward/reverse transition."""
    total = 0.
    previous_direction = None
    for a, b in zip(poses, poses[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length < 1e-5:
            continue
        direction = dx * math.cos(a[2]) + dy * math.sin(a[2]) >= 0
        if previous_direction is not None and direction != previous_direction:
            total += radius
        total += length
        previous_direction = direction
    return total


def scan_footprint_clearance(scan, footprint, laser_pose):
    """Return the nearest valid lidar return beyond the robot footprint in meters."""
    polygon = footprint
    if len(polygon) < 3:
        raise ValueError("Footprint must have at least three vertices")
    lx, ly, laser_yaw = float(laser_pose[0]), float(laser_pose[1]), float(laser_pose[5])
    points = [(float(x), float(y)) for x, y in polygon]
    cosine, sine = math.cos(laser_yaw), math.sin(laser_yaw)
    clearances = []
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not scan.range_min < distance < scan.range_max:
            continue
        angle = scan.angle_min + index * scan.angle_increment
        # 把雷达回波转到车体坐标系，再算它到轮廓各边的最短距离。
        x = lx + cosine * distance * math.cos(angle) - sine * distance * math.sin(angle)
        y = ly + sine * distance * math.cos(angle) + cosine * distance * math.sin(angle)
        inside = False
        nearest = math.inf
        for i, (ax, ay) in enumerate(points):
            bx, by = points[(i + 1) % len(points)]
            if (ay > y) != (by > y):
                crossing = (bx - ax) * (y - ay) / (by - ay) + ax
                if x < crossing:
                    inside = not inside
            dx, dy = bx - ax, by - ay
            fraction = max(0., min(1., ((x-ax)*dx + (y-ay)*dy) / (dx*dx + dy*dy)))
            nearest = min(nearest, math.hypot(x - (ax + fraction*dx),
                                             y - (ay + fraction*dy)))
        clearances.append(0. if inside else nearest)
    return min(clearances) if clearances else 0.


def collision_stop_is_arrival(target, position, goal, speed, scan_age, odom_age,
                              clearance, tolerance=.12, minimum_clearance=.03):
    """Accept only a stationary, sensor-fresh obstacle stop close to a task station."""
    if target not in ("A", "B", "C", "LAB1", "LAB2", "LAB3", "LAB4"):
        return False
    values = [*position[:2], *goal[:2], speed, scan_age, odom_age, clearance,
              tolerance, minimum_clearance]
    if not all(math.isfinite(float(value)) for value in values):
        return False
    return (math.hypot(position[0] - goal[0], position[1] - goal[1]) <= tolerance
            and abs(speed) <= .02 and 0. <= scan_age <= .75 and 0. <= odom_age <= .75
            and clearance >= minimum_clearance)
