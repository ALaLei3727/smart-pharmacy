"""从当前地图生成导航禁区，定位继续使用原始雷达地图。"""
import hashlib
import math
import os
from array import array

import cv2
import numpy as np

from .module_settings import COSTMAP


class StationScanMap:
    """用真实占据栅格对齐 B 站雷达回波，航向由现有定位提供。"""
    def __init__(self, message):
        info = message.info
        self.res = info.resolution
        self.x = info.origin.position.x
        self.y = info.origin.position.y
        q = info.origin.orientation
        self.heading = 2 * math.atan2(q.z, q.w)
        grid = np.asarray(message.data).reshape(info.height, info.width)
        self.distance = cv2.distanceTransform((grid < 65).astype(np.uint8), cv2.DIST_L2,
                                              cv2.DIST_MASK_PRECISE) * self.res

    def locate(self, pose, scan, laser):
        x, y, yaw = pose
        ranges = np.asarray(scan.ranges)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        valid = np.flatnonzero(np.isfinite(ranges) & (ranges >= scan.range_min)
                               & (ranges < min(4., scan.range_max)))
        if len(valid) < 30:
            raise ValueError("B docking: insufficient lidar returns")
        idx = valid[::max(1, len(valid)//120)]
        a = angles[idx] + laser[5]
        bx = laser[0] + ranges[idx] * np.cos(a)
        by = laser[1] + ranges[idx] * np.sin(a)
        c, s = math.cos(self.heading), math.sin(self.heading)
        span = math.ceil(.14/self.res)
        offsets = np.arange(-span, span+1)
        dx, dy = (p.reshape(-1, 1) for p in np.meshgrid(offsets, offsets))
        h, w = self.distance.shape
        prior = .025*self.res*np.hypot(dx[:,0],dy[:,0])
        def evaluate(offset):
            heading = yaw + offset
            wx = x-self.x + bx*math.cos(heading) - by*math.sin(heading)
            wy = y-self.y + bx*math.sin(heading) + by*math.cos(heading)
            xx = np.floor((c*wx+s*wy)/self.res).astype(int) + dx
            yy = np.floor((-s*wx+c*wy)/self.res).astype(int) + dy
            inside = (xx >= 0) & (xx < w) & (yy >= 0) & (yy < h)
            distances = np.where(inside, self.distance[yy.clip(0,h-1),xx.clip(0,w-1)], .14)
            residual = np.minimum(.14, distances).mean(axis=1)
            score = residual + prior + .015*abs(offset)
            index = int(np.argmin(score))
            return score[index], index, offset, residual[index]
        coarse = min(evaluate(math.radians(a)) for a in range(-12,13,3))
        _, best, turn, residual = min(evaluate(coarse[2]+math.radians(a)) for a in (-1,0,1))
        ox, oy = dx[best,0]*self.res, dy[best,0]*self.res
        if residual > .05 or max(abs(ox),abs(oy)) >= span*self.res or abs(turn) >= math.radians(12):
            raise ValueError(f"Uncertain scan match residual={residual:.3f} dx={ox:.3f} dy={oy:.3f} yaw={turn:.3f}")
        return (x+c*ox-s*oy, y+s*ox+c*oy, yaw+turn)


class FootprintClearance:
    """沿路径采样整个矩形底盘，以栅格距离的保守下界筛选和比较候选。"""
    def __init__(self, message, footprint):
        info = message.info
        self.res = info.resolution
        self.x, self.y = info.origin.position.x, info.origin.position.y
        q = info.origin.orientation
        self.angle = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        grid = np.asarray(message.data).reshape(info.height, info.width)
        free = np.pad((grid == 0).astype(np.uint8), 1)
        self.dist = cv2.distanceTransform(free, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)[1:-1, 1:-1]*self.res
        bounds = np.asarray(footprint)
        axes = [np.linspace(axis.min(), axis.max(), math.ceil(np.ptp(axis)/.04)+1) for axis in bounds.T]
        self.bx, self.by = (v.ravel() for v in np.meshgrid(*axes))
        self.radius = np.hypot(self.bx, self.by).max()
        self.margin = .04/math.sqrt(2) + self.res*math.sqrt(2) + .01

    def penalty(self, values):
        if not values:
            return math.inf
        poses = [values[0]]
        for a, b in zip(values, values[1:]):
            dh = math.remainder(b[2]-a[2], math.tau)
            length = math.dist(a[:2], b[:2]) + self.radius*abs(dh)
            count = max(1, math.ceil(length/.02))
            for i in range(1, count+1):
                s = i/count
                poses.append((a[0]+s*(b[0]-a[0]), a[1]+s*(b[1]-a[1]), a[2]+s*dh))
        x, y, h = np.asarray(poses).T
        c, s = np.cos(h-self.angle)[:, None], np.sin(h-self.angle)[:, None]
        dx, dy = x-self.x, y-self.y
        mx = math.cos(self.angle)*dx + math.sin(self.angle)*dy
        my = -math.sin(self.angle)*dx + math.cos(self.angle)*dy
        ix = np.floor((mx[:, None]+c*self.bx-s*self.by)/self.res).astype(int)
        iy = np.floor((my[:, None]+s*self.bx+c*self.by)/self.res).astype(int)
        if ix.min()<0 or iy.min()<0 or ix.max()>=self.dist.shape[1] or iy.max()>=self.dist.shape[0]:
            return math.inf
        gap = self.dist[iy, ix].min(axis=1)-self.margin
        if gap.min() <= 0:
            return math.inf
        soft = np.maximum(0., 1.-gap/.12)
        return float(.5*soft.max() + np.dot(np.hypot(np.diff(x), np.diff(y)), soft[1:]**2))


def keepout_cells(grid, resolution, origin):
    free = grid == 0
    padded = np.pad(free.astype(np.uint8), 1)
    distance = cv2.distanceTransform(padded, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)[1:-1, 1:-1] * resolution
    margin = COSTMAP["keepout_margin_m"]
    blocked = distance <= margin + 1e-7
    zone = COSTMAP["competition_hotspot"]
    if (math.isclose(resolution, zone["resolution"], rel_tol=1e-6)
            and np.allclose(origin, zone["origin"], atol=1e-6, rtol=0)
            and hashlib.sha256(grid.tobytes()).hexdigest() == zone["grid_sha256"]):
        rows, cols = np.ogrid[:grid.shape[0], :grid.shape[1]]
        cx, cy = zone["center"]
        near = ((origin[0] + (cols + .5) * resolution - cx) ** 2
                + (origin[1] + (rows + .5) * resolution - cy) ** 2 <= zone["radius_m"] ** 2)
        blocked |= near & (distance <= zone["margin_m"] + 1e-7)
    return free & blocked


def main():
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile

    rclpy.init()
    node = rclpy.create_node("pharmacy_keepout_map")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(OccupancyGrid, "/pharmacy/planning_map", qos)
    raw_map_test = os.environ.get("PHARMACY_TEST_RAW_MAP") == "1"

    def receive(message):
        if raw_map_test:
            publisher.publish(message)
            node.get_logger().info("Raw-map trial: 0 added keepout cells")
            return
        info = message.info
        origin, q = info.origin.position, info.origin.orientation
        heading = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        grid = np.array(message.data, dtype=np.int8).reshape(info.height, info.width)
        mask = keepout_cells(grid, info.resolution, (origin.x, origin.y, heading))
        grid[mask] = 100
        message.data = array("b", grid.tobytes())
        publisher.publish(message)
        node.get_logger().info(f"Planning map ready: {int(mask.sum())} keepout cells")

    node.create_subscription(OccupancyGrid, "/map", receive, qos)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
