"""比赛和静态验算共用的进出站选路。compute 只负责向 Nav2 求解一段路径。"""
import math

from .goal_approach import departure_pose, maneuver_cost, mission_goal_poses


def path_values(path):
    return [(p.pose.position.x, p.pose.position.y,
             2 * math.atan2(p.pose.orientation.z, p.pose.orientation.w)) for p in path.poses]


def release_cost(values, vehicle):
    """估算曲率减小或反向时，回正过程带来的横向偏移代价（米）。"""
    horizon = vehicle.get("steering_release_horizon", 0.)
    if horizon <= 0.:
        return 0.
    cost = 0.
    last_tangent = last_direction = None
    previous_length = curvature = 0.
    for a, b in zip(values, values[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length < .001:
            continue
        tangent = math.atan2(dy, dx)
        direction = 1 if dx * math.cos(a[2]) + dy * math.sin(a[2]) >= 0 else -1
        if direction == last_direction == 1:
            step = (previous_length + length) / 2
            k = math.remainder(tangent - last_tangent, math.tau) / step
            limit = 1 / vehicle["minimum_turning_radius"]
            k = max(-limit, min(limit, k))
            distance = vehicle["max_speed"] * horizon
            # 空间低通保留上一个弯的影响，也避免量化后的航向角造成假换向。
            if curvature * (curvature - k) > 0:
                cost += abs(curvature - k) * step * distance / 2
            curvature += (k - curvature) * -math.expm1(-step / distance)
        else:
            curvature = 0.
        last_tangent, last_direction, previous_length = tangent, direction, length
    return cost


def tracking_profile(values, vehicle):
    if vehicle.get("model") == "ackermann" and vehicle.get("tracking_controller", "rpp") == "rpp":
        if release_cost(values, vehicle) > .25 * vehicle["station_xy_tolerance"]:
            return "ForwardRelease"
    return "FollowPath"


def travel_cost(values, vehicle):
    # 折算为等效前进行程，倒车和换向刹停均占用比赛时间。
    cruise = vehicle.get("max_speed", .45)
    reverse = vehicle.get("max_reverse_speed", .15)
    cost = maneuver_cost(values, vehicle.get("planning_turning_radius", .48))
    for a, b in zip(values, values[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        if dx * math.cos(a[2]) + dy * math.sin(a[2]) < 0.:
            cost += math.hypot(dx, dy) * (cruise / reverse - 1.)
    clearance = vehicle.get("_footprint_clearance")
    return cost + release_cost(values, vehicle) + (clearance.penalty(values) if clearance else 0.)


def direction_sections(path):
    values = path_values(path)
    direction = 0
    boundaries = [0]
    for i, (a, b) in enumerate(zip(values, values[1:])):
        dx, dy = b[0] - a[0], b[1] - a[1]
        if math.hypot(dx, dy) < 1e-5:
            continue
        sign = 1 if dx * math.cos(a[2]) + dy * math.sin(a[2]) > 0 else -1
        if direction and sign != direction:
            boundaries.append(i)
        direction = sign
    boundaries.append(len(values) - 1)
    return [type(path)(header=path.header, poses=path.poses[a:b+1])
            for a, b in zip(boundaries, boundaries[1:])]


def station_headings(source, target, successor, arm):
    x, y, yaw = target
    cx, cy = x + arm * math.cos(yaw), y + arm * math.sin(yaw)
    inbound = math.atan2(cy-source[1], cx-source[0])
    outbound = math.atan2(successor[1]-cy, successor[0]-cx)
    bisector = inbound + .5 * math.remainder(outbound-inbound, math.tau)
    reversing_bisector = inbound + .5 * math.remainder(outbound + math.pi - inbound, math.tau)
    return [(cx-arm*math.cos(h), cy-arm*math.sin(h), h) for h in
            (bisector, yaw, outbound, inbound, outbound + math.pi, inbound + math.pi,
             reversing_bisector, reversing_bisector + math.pi)]


def corridor_goals(source, points, origin, target, vehicle):
    x, y, yaw = points[target]
    if target == "QR2" and origin in ("A", "B", "C"):
        arm = vehicle.get("body_center_ahead_of_axle", 0.)
        endpoint = (x + arm * (math.cos(yaw) + 1.), y + arm * math.sin(yaw), math.pi)
        return [(endpoint[0] + .85, endpoint[1], math.pi), endpoint]
    if target == "QR1" and origin.startswith("LAB"):
        # 在通道入口前完成转向，让返程末段沿起点方向直行。
        return [(x - .95 * math.cos(yaw), y - .95 * math.sin(yaw), yaw), points[target]]
    return mission_goal_poses(source, points[target], origin, target, vehicle)


def terminal_turn_cost(values, vehicle):
    # 只计停车响应距离内的转角；临停仍在大幅打方向的路径容易滑过目标朝向。
    horizon = (float(vehicle.get("linear_response_delay", .275)) +
               float(vehicle.get("linear_response_time_constant", .275)))
    remaining = max(.12, horizon * vehicle.get("max_reverse_speed", .15))
    turn = 0.
    for a, b in zip(reversed(values[:-1]), reversed(values[1:])):
        distance = math.hypot(b[0] - a[0], b[1] - a[1])
        if distance < 1e-5:
            continue
        turn += abs(math.remainder(b[2] - a[2], math.tau)) * min(1., remaining / distance)
        remaining -= distance
        if remaining <= 0.:
            break
    return turn * vehicle.get("planning_turning_radius", .48)


def pickup_endpoints(source, target, successor, points, vehicle):
    arm = vehicle.get("body_center_ahead_of_axle", 0.)
    if target == "B" and "b_station_yaw_deg" in vehicle:
        x, y, recorded_yaw = points[target]
        yaw = math.radians(vehicle["b_station_yaw_deg"])
        return [(x + arm * (math.cos(recorded_yaw) - math.cos(yaw)),
                 y + arm * (math.sin(recorded_yaw) - math.sin(yaw)), yaw)]
    return station_headings(source, points[target], points[successor], arm)


def has_straight_station_entry(values, endpoint, sign, minimum_length, *, grid_sample=False):
    # 检查规划结果的末段，不能假定规划器会原样保留途经点。
    x, y, yaw = endpoint
    cs, sn = math.cos(yaw), math.sin(yaw)
    last = 0.
    # Smac samples heading in 5-degree bins. Check the chord as well as each sample.
    angle_limit = math.radians(5.5 if grid_sample else 3.)
    end_x, end_y = values[-1][:2] if values else (x, y)
    for px, py, heading in reversed(values):
        dx, dy = px - x, py - y
        along = -sign * (dx * cs + dy * sn)
        if (along < last - .006 or abs(dy * cs - dx * sn) > .022
                or abs(math.remainder(heading - yaw, math.tau)) > angle_limit):
            return False
        if along >= minimum_length:
            return not grid_sample or abs((py-end_y)*cs - (px-end_x)*sn) <= .022
        last = along
    return False


def append_motion(values, length, curvature):
    """沿后轴轨迹每两厘米采样，负行程表示倒车。"""
    x, y, yaw = values[-1]
    count = math.ceil(abs(length) / .02)
    for i in range(1, count + 1):
        s = length * i / count
        h = yaw + curvature * s
        if curvature:
            values.append((x + (math.sin(h) - math.sin(yaw)) / curvature,
                           y + (math.cos(yaw) - math.cos(h)) / curvature, h))
        else:
            values.append((x + s * math.cos(h), y + s * math.sin(h), h))


def forward_tangents(source, goal, radius, limit):
    """两段定半径圆弧与公切线相接，剔除需要绕圈的解。"""
    x, y, h = source
    gx, gy, gh = goal
    for first in (1, -1):
        for last in (1, -1):
            dx = gx - last*radius*math.sin(gh) - (x - first*radius*math.sin(h))
            dy = gy + last*radius*math.cos(gh) - (y + first*radius*math.cos(h))
            d = math.hypot(dx, dy)
            offset = (last - first)*radius
            if d < 1e-8 or d < abs(offset):
                continue
            tangent = math.atan2(dy, dx) - math.asin(offset/d)
            turn1 = (first*(tangent-h) + 1e-10) % math.tau
            turn2 = (last*(gh-tangent) + 1e-10) % math.tau
            straight = math.sqrt(max(0., d*d-offset*offset))
            if max(turn1, turn2) > math.pi or radius*(turn1+turn2)+straight > limit:
                continue
            values = [source]
            append_motion(values, radius*turn1, first/radius)
            append_motion(values, straight, 0.)
            append_motion(values, radius*turn2, last/radius)
            yield values


def pickup_curve(source, origin, target, points, vehicle, canceled):
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path

    clearance = vehicle.get('_footprint_clearance')
    if clearance is None:
        return None
    gx, gy, recorded = points[target]
    arm = vehicle.get('body_center_ahead_of_axle', 0.)
    cx, cy = gx + arm*math.cos(recorded), gy + arm*math.sin(recorded)
    chord = math.atan2(cy-source[1], cx-source[0])
    if target == 'A':
        headings = [2*chord-source[2]+math.radians(i) for i in (0,-15,15,-30,30,-45,45,-60,60)]
        distances, lead = [0.], 0.
    else:
        headings = [recorded]
        distances = vehicle['a_to_b_retreat_distances'] if origin == 'A' else vehicle['c_to_b_retreat_distances']
        lead = vehicle['b_straight_entry_length']
    preferred = vehicle['planning_turning_radius']
    minimum = max(vehicle['minimum_turning_radius'], vehicle['wheelbase']/math.tan(vehicle['max_steering_angle']))
    radii = sorted({max(minimum, r) for r in (preferred, .55, .45, minimum)}, reverse=True)
    for distance in distances:
        best = None
        # A 前进到站后可能横向朝向窗口，倒出时可打方向，给接下来的前进留出切线。
        bends = (0., .65, -.65, 1., -1.) if origin == 'A' else (0.,)
        for bend in bends:
            prefix = [source]
            append_motion(prefix, -distance*.25, 0.)
            append_motion(prefix, -distance*.75, bend/minimum)
            if not math.isfinite(clearance.penalty(prefix)):
                continue
            for yaw in headings:
                if canceled():
                    return None
                candidate = best_forward_pickup(prefix, cx, cy, arm, lead, yaw, radii, vehicle)
                if candidate and (best is None or candidate[0] < best[0]):
                    best = candidate
        if best is not None:
            path = Path()
            path.header.frame_id = 'map'
            for x, y, h in best[1]:
                p = PoseStamped()
                p.header = path.header
                p.pose.position.x, p.pose.position.y = x, y
                p.pose.orientation.z, p.pose.orientation.w = math.sin(h/2), math.cos(h/2)
                path.poses.append(p)
            return best[0], path
    return None


def best_forward_pickup(prefix, cx, cy, arm, lead, yaw, radii, vehicle):
    best = None
    guide = (cx-(arm+lead)*math.cos(yaw), cy-(arm+lead)*math.sin(yaw), yaw)
    for radius in radii:
        for curve in forward_tangents(prefix[-1], guide, radius,
                                      1.6*math.dist(prefix[-1][:2], guide[:2])+.05):
            values = prefix[:-1] + curve
            append_motion(values, lead, 0.)
            cost = travel_cost(values, vehicle)
            if math.isfinite(cost) and (best is None or cost < best[0]):
                best = cost, values
    return best


async def reverse_first_pickup_path(compute, source, successor, points, vehicle, canceled):
    """从 A 的实测位置倒出，在空地换向后前进到 B。"""
    distances = vehicle["a_to_b_retreat_distances"]
    headings = vehicle["a_to_b_entry_yaws_deg"]
    x, y, recorded = points["B"]
    arm = vehicle.get("body_center_ahead_of_axle", 0.)
    center_x = x + arm * math.cos(recorded)
    center_y = y + arm * math.sin(recorded)
    cs, sn = math.cos(source[2]), math.sin(source[2])
    for distance in distances:
        if canceled():
            return None
        retreat = (source[0] - distance * cs, source[1] - distance * sn, source[2])
        backup = await compute(source, [retreat])
        if not backup or canceled():
            continue
        reverse_values = path_values(backup)
        start = reverse_values[-1]
        if (len(direction_sections(backup)) != 1 or
                not has_straight_station_entry(reverse_values, retreat, -1, distance - .04)):
            continue
        for heading in headings:
            if canceled():
                return None
            yaw = math.radians(heading)
            endpoint = (center_x - arm * math.cos(yaw), center_y - arm * math.sin(yaw), yaw)
            lead = .22
            entry = (endpoint[0] - lead * math.cos(yaw),
                     endpoint[1] - lead * math.sin(yaw), yaw)
            for goals in ([entry, endpoint], [endpoint]):
                if canceled():
                    return None
                forward = await compute(start, goals)
                if not forward or canceled():
                    continue
                forward_values = path_values(forward)
                if (len(forward_values) < 2 or len(direction_sections(forward)) != 1 or
                        math.dist(start[:2], forward_values[0][:2]) > .025 or
                        math.dist(forward_values[-1][:2], endpoint[:2]) > .035):
                    continue
                end = forward_values[-1]
                if abs(math.remainder(end[2] - yaw, math.tau)) > math.radians(5):
                    continue
                if len(goals) == 2 and not has_straight_station_entry(forward_values, endpoint, 1, lead - .04):
                    continue
                dx = forward_values[1][0] - forward_values[0][0]
                dy = forward_values[1][1] - forward_values[0][1]
                if dx * math.cos(start[2]) + dy * math.sin(start[2]) <= 0.:
                    continue
                joined = type(backup)(header=backup.header, poses=backup.poses + forward.poses[1:])
                values = path_values(joined)
                clearance = vehicle.get("_footprint_clearance")
                if len(direction_sections(joined)) != 2 or (clearance and not math.isfinite(clearance.penalty(values))):
                    continue
                return travel_cost(values, vehicle), joined
    return None


async def select_station_path(compute, source, origin, target, successor, points, vehicle,
                              canceled=lambda: False):
    if vehicle.get('b_straight_entry_length') and (origin, target) in (("C", "A"), ("A", "B"), ("C", "B")):
        return pickup_curve(source, origin, target, points, vehicle, canceled)
    if (origin, target, successor) == ("A", "B", "QR2") and vehicle.get("a_to_b_retreat_distances"):
        return await reverse_first_pickup_path(compute, source, successor, points, vehicle, canceled)
    hint = vehicle.get("station_chain_guides", {}).get(f"{origin}:{target}:{successor}")
    if hint and not canceled():
        # 指定地标和末端切线，Nav2 仍从本次定位重新生成整段路径并检查车身净距。
        x, y, old = points[target]
        end_yaw = math.radians(hint["yaw_deg"])
        arm = vehicle["body_center_ahead_of_axle"]
        dx, dy = vehicle["c_goal_offset"] if target == "C" else (0., 0.)
        if target.startswith("LAB"):
            dx, dy = hint.get("window_offset", (0., 0.))
            if math.hypot(dx, dy) > vehicle["station_xy_tolerance"] / 2:
                raise ValueError("Window offset exceeds the docking margin")
        end = (x + dx + arm*(math.cos(old)-math.cos(end_yaw)),
               y + dy + arm*(math.sin(old)-math.sin(end_yaw)), end_yaw)
        guides = [(gx, gy, math.radians(gh)) for gx, gy, gh in hint.get("via", ())]
        chosen = await compute(source, [*guides, end])
        if chosen is not None and not canceled():
            values = path_values(chosen)
            if math.dist(values[-1][:2], end[:2]) <= vehicle["station_xy_tolerance"]*.5:
                return travel_cost(values, vehicle), chosen
    inspect_exit = origin == "QR1" and target == "C"
    entry = vehicle.get("qr1_to_c_entry_yaw", .70)
    headings = [entry]
    if inspect_exit:
        station = points[target]
        outbound = math.atan2(points[successor][1] - station[1],
                              points[successor][0] - station[0])
        bisector = station[2] + .5 * math.remainder(outbound - station[2], math.tau)
        headings = [bisector, outbound, station[2], entry + .25, entry, entry - .25]
    radius = vehicle.get("planning_turning_radius", .48)
    best = None
    if inspect_exit and successor == "A":
        if canceled():
            return None
        goals = corridor_goals(source, points, origin, target, dict(vehicle, qr1_to_c_entry_yaw=points["C"][2]))
        path = await compute(source, goals)
        if path is not None and not canceled() and len(direction_sections(path)) == 1:
            values = path_values(path)
            length = sum(math.dist(a[:2], b[:2]) for a, b in zip(values, values[1:]))
            if length <= 1.35 * math.dist(source[:2], goals[-1][:2]):
                onward = await short_pickup_path(compute, values[-1], vehicle.get("station_after_successor", "QR2"),
                                                 points, vehicle, canceled)
                if onward is not None and not canceled():
                    return travel_cost(values, vehicle) + onward[0], path
    if origin == "QR2" and target.startswith("LAB"):
        # 化验窗口临墙。先沿标点朝向进站，停车误差带内也要能从原地规划返程。
        arm = vehicle.get("body_center_ahead_of_axle", 0.)
        station = points[target]
        goal = points["QR1"]
        candidates = station_headings(source, station, goal, arm)
        for endpoint in (station, candidates[0], candidates[2], candidates[3]):
            if canceled():
                return None
            x, y, yaw = endpoint
            cs, sn = math.cos(yaw), math.sin(yaw)
            lead = (x - .38 * cs, y - .38 * sn, yaw)
            path = await compute(source, [lead, endpoint])
            if path is None or canceled():
                continue
            values = path_values(path)
            x, y, yaw = values[-1]
            probe = vehicle.get("station_xy_tolerance", .08) * .5
            exits = []
            for offset in (0., probe, -probe):
                if canceled():
                    return None
                start = (x + offset * cs, y + offset * sn, yaw)
                following = await compute(start, corridor_goals(start, points, target, "QR1", vehicle))
                if following is None:
                    break
                exits.append(travel_cost(path_values(following), vehicle))
            if len(exits) == 3:
                cost = travel_cost(values, vehicle) + max(exits)
                if best is None or cost < best[0]:
                    best = cost, path
        return best
    fixed_b = target == "B" and "b_station_yaw_deg" in vehicle
    if target in ("A", "B") and successor in points:
        if origin == "C" and target == "A":
            direct = await short_pickup_path(compute, source, successor, points, vehicle, canceled)
            if direct is not None or canceled() or (
                    successor == "B" and vehicle.get("a_to_b_retreat_distances")):
                return direct
        # 在同一取样窗口比较直通和倒车进站，两侧路段共同决定停车朝向。
        for endpoint in pickup_endpoints(source, target, successor, points, vehicle):
            if canceled():
                return None
            # 留出一段完整的跟踪前视距离，让舵机在窗口前回正。比较前进和倒车进站。
            candidates = []
            x, y, yaw = endpoint
            lead = vehicle.get("tracking_min_lookahead", .36)
            for sign in (1., -1.):
                # 倒车进站时，先给底盘留出消除上一段转向的行程，再进入直线引导段。
                approach = lead
                if sign < 0:
                    approach += vehicle.get("max_reverse_speed", .15) * vehicle.get("steering_release_horizon", 0.)
                entry_pose = (x-sign*approach*math.cos(yaw), y-sign*approach*math.sin(yaw), yaw)
                candidate = await compute(source, [entry_pose, endpoint])
                if canceled():
                    return None
                if candidate is not None:
                    vals = path_values(candidate)
                    if fixed_b and not has_straight_station_entry(vals, endpoint, sign, lead - .05):
                        continue
                    candidates.append((travel_cost(vals, vehicle) + terminal_turn_cost(vals, vehicle), candidate, vals))
            if not candidates:
                continue
            entry_cost, path, values = min(candidates, key=lambda item: item[0])
            exits = ([[pose] for pose in pickup_endpoints(values[-1], successor, "QR2", points, vehicle)]
                     if successor == "B" else [corridor_goals(values[-1], points, target, successor, vehicle)])
            exit_cost = math.inf
            for goals in exits:
                if canceled():
                    return None
                following = await compute(values[-1], goals)
                if following is not None:
                    exit_cost = min(exit_cost, travel_cost(path_values(following), vehicle))
            if not math.isfinite(exit_cost):
                continue
            cost = entry_cost + exit_cost
            if best is None or cost < best[0]:
                best = cost, path
        # 只进得去、无法从停车朝向开向下一站的候选不能用于取样。
        return best
    if fixed_b:
        return None
    for heading in headings:
        if canceled():
            return None
        profile = dict(vehicle, qr1_to_c_entry_yaw=heading)
        goals = corridor_goals(source, points, origin, target, profile)
        path = await compute(source, goals)
        if path is None or canceled():
            continue
        values = path_values(path)
        cost = travel_cost(values, vehicle)
        if inspect_exit:
            exit_goals = mission_goal_poses(values[-1], points[successor], target, successor, profile)
            exit_path = await compute(values[-1], [exit_goals[-1]])
            if exit_path is None and successor in ("A", "B"):
                after_pickup = vehicle.get("station_after_successor", "QR2")
                for endpoint in pickup_endpoints(values[-1], successor, after_pickup, points, vehicle):
                    if canceled():
                        return None
                    exit_path = await compute(values[-1], [endpoint])
                    if exit_path is not None:
                        break
            if exit_path is None and not canceled():
                retreat = departure_pose(target, successor, values[-1])
                if retreat is not None:
                    reverse_path = await compute(values[-1], [retreat])
                    if reverse_path is not None and not canceled():
                        reverse_values = path_values(reverse_path)
                        reverse_cost = maneuver_cost(reverse_values, radius)
                        if reverse_cost < .38:
                            cost += reverse_cost
                            exit_goals = mission_goal_poses(reverse_values[-1], points[successor],
                                                           target, successor, profile)
                            exit_path = await compute(reverse_values[-1], exit_goals)
            if exit_path is None:
                continue
            cost += travel_cost(path_values(exit_path), vehicle)
            cost += radius * abs(math.remainder(heading - points[target][2], math.tau))
        if best is None or cost < best[0]:
            best = cost, path
    if best is None and origin.startswith("LAB") and target == "QR1":
        # 实际离窗位置会有厘米级误差。缩短入直道的引导段，保留 QR1 的位置和朝向。
        for lead in (.65, .40):
            if canceled():
                return None
            x, y, yaw = points[target]
            guide = (x-lead*math.cos(yaw), y-lead*math.sin(yaw), yaw)
            path = await compute(source, [guide, points[target]])
            if path is not None and not canceled():
                return travel_cost(path_values(path), vehicle), path
    if best is None and origin == "C" and target in ("A", "B"):
        goals = mission_goal_poses(source, points[target], origin, target, vehicle)
        for distance in (.20, .32):
            if canceled():
                return None
            path = await compute(source, [departure_pose(origin, target, source, distance), *goals])
            if path is not None and not canceled():
                return maneuver_cost(path_values(path), radius), path
    if best is None and not inspect_exit and target in ("A", "B", "C"):
        # 保留车身中心的取样位置，换一个可行的车头朝向，从实际停车位重新求路。
        arm = vehicle.get("body_center_ahead_of_axle", 0.)
        x, y, yaw = points[target]
        center = x + arm * math.cos(yaw), y + arm * math.sin(yaw)
        for offset in (0., .35, -.35, .7, -.7, math.pi):
            if canceled():
                return None
            heading = yaw + offset
            endpoint = (center[0] - arm * math.cos(heading), center[1] - arm * math.sin(heading), heading)
            path = await compute(source, [endpoint])
            if path is not None and not canceled():
                cost = maneuver_cost(path_values(path), radius)
                if best is None or cost < best[0]:
                    best = cost, path
    return best


async def short_pickup_path(compute, source, successor, points, vehicle, canceled, *, after_retreat=False):
    """从实际 C 停车位直达 A，出站检查采用下一站的实际进站约束。"""
    headings = pickup_endpoints(source, "A", successor, points, vehicle)
    # 单段圆弧的终点切线是起点切线关于弦的镜像，先试这个车头角度。
    x, y, recorded = points["A"]
    arm = vehicle.get("body_center_ahead_of_axle", 0.)
    cx, cy = x + arm*math.cos(recorded), y + arm*math.sin(recorded)
    chord = math.atan2(cy-source[1], cx-source[0])
    yaw = 2*chord - source[2]
    arc = (cx-arm*math.cos(yaw), cy-arm*math.sin(yaw), yaw)
    lead = vehicle.get("tracking_min_lookahead", .36)
    retreat = lead + vehicle["max_reverse_speed"] * vehicle.get("steering_release_horizon", 0.)
    bisector = headings[0]
    entry = (bisector[0]+retreat*math.cos(bisector[2]), bisector[1]+retreat*math.sin(bisector[2]), bisector[2])
    reverse_first = successor == "B" and vehicle.get("a_to_b_retreat_distances")
    candidates = ([arc], [entry, bisector])
    if reverse_first:
        # 先尝试较短的 A 入站引导，减少在窗口前向外绕行的距离。
        candidates = []
        for heading in (recorded, bisector[2], bisector[2] - .17, bisector[2] + .17):
            for distance in ((0.,) if after_retreat else (.14, .20, .28, .36)):
                prefix = [departure_pose("C", "A", source, distance)] if distance else []
                for approach_length in ((retreat, .28) if after_retreat else (.28, retreat)):
                    endpoint = (cx - arm * math.cos(heading), cy - arm * math.sin(heading), heading)
                    staging = (endpoint[0] + approach_length * math.cos(heading),
                               endpoint[1] + approach_length * math.sin(heading), heading)
                    candidates.append([*prefix, staging, endpoint])
    for goals in candidates:
        if canceled():
            return None
        endpoint = goals[-1]
        path = await compute(source, goals)
        if path is None or canceled():
            continue
        values = path_values(path)
        length = sum(math.dist(a[:2], b[:2]) for a, b in zip(values, values[1:]))
        split = direction_sections(path)
        if reverse_first:
            if len(split) != (2 if after_retreat else 3):
                continue
            if not after_retreat and not has_straight_station_entry(
                    path_values(split[0]), goals[0], -1, .08):
                continue
            # A reverse final section plus exactly two sections guarantees a forward departure.
            if not has_straight_station_entry(path_values(split[-1]), endpoint, -1, .20, grid_sample=after_retreat):
                continue
        # 遇到绕圈或反复换向的候选，继续选车头方向。
        ratio, sections = (1.45, 2) if len(goals) == 1 else (2.35, 3)
        if length > ratio * math.dist(source[:2], endpoint[:2]) or len(split) > sections:
            continue
        start = values[-1]
        if reverse_first:
            return travel_cost(values, vehicle), path
        if successor == "B" and "b_station_yaw_deg" in vehicle:
            goal = pickup_endpoints(start, "B", "QR2", points, vehicle)[0]
            lead = vehicle.get("tracking_min_lookahead", .36)
            for sign in (-1, 1):
                if canceled():
                    return None
                offset = lead + (vehicle["max_reverse_speed"] * vehicle.get("steering_release_horizon", 0.)
                                 if sign < 0 else 0.)
                entry = (goal[0]-sign*offset*math.cos(goal[2]), goal[1]-sign*offset*math.sin(goal[2]), goal[2])
                exit_path = await compute(start, [entry, goal])
                if exit_path and has_straight_station_entry(path_values(exit_path), goal, sign, lead-.05):
                    break
            else:
                continue
        else:
            exit_path = await compute(start, corridor_goals(start, points, "A", successor, vehicle))
        if exit_path is not None and not canceled():
            return travel_cost(values, vehicle) + travel_cost(path_values(exit_path), vehicle), path
    return None


def short_reverse_arc(source, center, vehicle):
    """按后轴圆弧倒车，让车身中心停在窗口内。"""
    from nav_msgs.msg import Path
    from geometry_msgs.msg import PoseStamped

    clearance = vehicle.get("_footprint_clearance")
    if clearance is None:
        return None
    x, y, yaw = source
    cs, sn = math.cos(yaw), math.sin(yaw)
    arm = vehicle.get("body_center_ahead_of_axle", 0.)
    dx, dy = center[0]-x, center[1]-y
    along, lateral = cs*dx+sn*dy, cs*dy-sn*dx
    if along >= -arm or abs(along+arm) < 1e-5:
        return None
    # 先选较平缓的圆弧，并给窗口实际停靠误差留出余量。
    margin = min(.035, .45 * vehicle.get("station_xy_tolerance", .08))
    for shift in (min(abs(lateral), margin), margin/2, 0.):
        side = lateral - math.copysign(shift, lateral)
        turn = 2*math.atan(side/(along+arm))
        chord = along-arm*math.cos(turn)
        k = math.sin(turn)/chord
        length = turn/k if abs(k) > 1e-7 else chord
        if not -.65 <= length < 0 or abs(k) > 1/vehicle["minimum_turning_radius"]:
            continue
        samples = max(2, math.ceil(-length/.02))
        values = []
        for i in range(samples+1):
            s = length*i/samples
            h = yaw+k*s
            if abs(k) > 1e-7:
                px, py = x+(math.sin(h)-sn)/k, y+(cs-math.cos(h))/k
            else:
                px, py = x+s*cs, y+s*sn
            values.append((px, py, h))
        if not math.isfinite(clearance.penalty(values)):
            continue
        path = Path()
        path.header.frame_id = "map"
        for px, py, h in values:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = px, py
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(h/2), math.cos(h/2)
            path.poses.append(pose)
        return travel_cost(values, vehicle), path
    return None


async def pickup_final_reverse(compute, source, endpoint, points, vehicle, canceled):
    """从 A 前实际停稳的换向位置重新接入最后一段，不重新从 C 出站。"""
    if canceled():
        return None
    distance = math.dist(source[:2], endpoint[:2])
    arm = vehicle.get("body_center_ahead_of_axle", 0.)
    x, y, recorded = points["A"]
    cx, cy = x + arm*math.cos(recorded), y + arm*math.sin(recorded)
    direct = short_reverse_arc(source, (cx, cy), vehicle)
    if direct is not None:
        return direct
    # 车身中心对准窗口即可。换向位有横向偏差时允许小弧线倒车。
    for offset in (0, -10, 10, -20, 20, -30, 30):
        yaw = endpoint[2] + math.radians(offset)
        goal = (cx-arm*math.cos(yaw), cy-arm*math.sin(yaw), yaw)
        path = await compute(source, [goal])
        if canceled():
            return None
        if not path:
            continue
        values = path_values(path)
        if len(values) < 2 or math.dist(values[0][:2], source[:2]) > .025:
            continue
        last = values[-1]
        if (math.dist(last[:2], goal[:2]) > .035
                or abs(math.remainder(last[2]-yaw, math.tau)) > vehicle.get("station_yaw_tolerance", .28)):
            continue
        steps = [(b[0]-a[0], b[1]-a[1], a[2]) for a,b in zip(values, values[1:])
                 if math.dist(a[:2], b[:2]) > 1e-5]
        if (steps and all(dx*math.cos(h)+dy*math.sin(h) < 0 for dx,dy,h in steps)
                and sum(math.hypot(dx,dy) for dx,dy,_ in steps) <= distance + .15):
            return travel_cost(values, vehicle), path
    return None
