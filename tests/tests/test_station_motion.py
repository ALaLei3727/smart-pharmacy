"""Offline regressions against the assembled package; no ROS graph or motion."""
import asyncio
import importlib
import math
from pathlib import Path
import sys
import tempfile
import unittest
import yaml
from unittest.mock import AsyncMock, MagicMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from assemble import export


def setUpModule():
    # 先导出运行包再导入被测模块，确保回归用例与比赛启动入口读取同一套源码。
    global control, approach, task, perception, plant_class, vehicle, config_dir, station_plan
    temp = tempfile.TemporaryDirectory()
    unittest.addModuleCleanup(temp.cleanup)
    package = Path(temp.name) / "package"
    export(package)
    sys.path.insert(0, str(package))
    unittest.addModuleCleanup(sys.path.remove, str(package))
    control = importlib.import_module("pharmacy_ros2.ackermann_control")
    approach = importlib.import_module("pharmacy_ros2.straight_approach")
    station_plan = importlib.import_module("pharmacy_ros2.station_plan")
    perception = importlib.import_module("pharmacy_ros2.perception_core")
    plant_class = importlib.import_module("pharmacy_ros2.simulation_core").AckermannPlant
    config_dir = package / "config"
    vehicle = yaml.safe_load((config_dir / "vehicle.yaml").read_text(encoding="utf-8"))
    deps = ("rclpy rclpy.node rclpy.time rclpy.action rclpy.qos tf2_ros "
            "action_msgs.msg geometry_msgs.msg nav_msgs.msg sensor_msgs.msg "
            "nav2_msgs.action std_msgs.msg std_srvs.srv").split()
    stubs = {name: MagicMock() for name in deps}
    stubs["rclpy.node"].Node = object
    with patch.dict(sys.modules, stubs):
        task = importlib.import_module("pharmacy_ros2.task_state_node")


class StationMotion(unittest.TestCase):
    def test_return_guide_fallback_preserves_actual_start_and_qr_pose(self):
        source = (-1.74, 1.43, -1.61)
        points = {"QR1": (.58, -.02, .025)}
        path = object()
        compute = AsyncMock(side_effect=[None, path])
        with patch.object(station_plan, "path_values", return_value=[source, points["QR1"]]):
            chosen = asyncio.run(station_plan.select_station_path(
                compute, source, "LAB3", "QR1", "QR2", points, vehicle))
        self.assertIs(chosen[1], path)
        for request, length in zip(compute.await_args_list, (.95, .65)):
            actual, (guide, end) = request.args
            self.assertEqual((actual, end, guide[2]), (source, points["QR1"], end[2]))
            self.assertAlmostEqual(math.dist(guide[:2], end[:2]), length)

    def test_short_pickup_rejects_blocked_successor(self):
        points = {"A": (1., 0., 0.), "QR2": (2., 0., 0.)}
        path = object()
        compute = AsyncMock(side_effect=[path, None, path, None])
        with patch.object(station_plan, "path_values", return_value=[(0., 0., 0.), points["A"]]), \
                patch.object(station_plan, "direction_sections", return_value=[path]):
            chosen = asyncio.run(station_plan.short_pickup_path(
                compute, (0., 0., 0.), "QR2", points, vehicle, lambda: False))
        self.assertIsNone(chosen)
        self.assertEqual(compute.await_count, 4)

    def test_b_uses_one_heading_without_moving_the_pickup_window(self):
        points = {"B": (1.3, 3.1, 1.6), "QR2": (-.4, 3.9, math.pi)}
        arm = vehicle["body_center_ahead_of_axle"]
        b = points["B"]
        for source in ((.5, 2.7, 0.), (1.4, 2., 1.5)):
            x, y, yaw = station_plan.pickup_endpoints(source, "B", "QR2", points, vehicle)[0]
            self.assertAlmostEqual(math.degrees(yaw), 155.)
            self.assertAlmostEqual(x + arm * math.cos(yaw), b[0] + arm * math.cos(b[2]))
            self.assertAlmostEqual(y + arm * math.sin(yaw), b[1] + arm * math.sin(b[2]))

    def test_fixed_station_entry_checks_direction_and_heading(self):
        goal = (1., 2., 0.)
        reverse = [(1.4, 2., 0.), (1.2, 2., 0.), goal]
        check = station_plan.has_straight_station_entry
        self.assertTrue(check(reverse, goal, -1, .31))
        self.assertFalse(check(reverse, goal, 1, .31))
        self.assertFalse(check([(1.4, 2., .3), *reverse[1:]], goal, -1, .31))
        self.assertFalse(check([(1.4, 2.08, 0.), *reverse[1:]], goal, -1, .31))

    def test_release_profile_only_for_forward_bend_with_curvature_drop(self):
        arc = [(.68 * math.sin(i / 40), .68 * (1 - math.cos(i / 40)), i / 40)
               for i in range(41)]
        x, y, yaw = arc[-1]
        exit_path = arc + [(x + s * math.cos(yaw), y + s * math.sin(yaw), yaw)
                           for s in (.1, .2, .3, .4, .5)]
        self.assertGreater(station_plan.release_cost(exit_path, vehicle), .02)
        self.assertEqual(station_plan.tracking_profile(exit_path, vehicle), "ForwardRelease")
        self.assertEqual(station_plan.tracking_profile(arc, vehicle), "FollowPath")
        self.assertEqual(station_plan.tracking_profile(arc[-1:] + exit_path[41:], vehicle), "FollowPath")
        self.assertEqual(station_plan.tracking_profile(exit_path[::-1], vehicle), "FollowPath")
        self.assertEqual(station_plan.tracking_profile(
            exit_path, dict(vehicle, steering_release_horizon=0)), "FollowPath")

    def test_curvature_feedback_uses_signed_motion_and_fresh_gyro(self):
        for v in (.2, -.2):
            self.assertAlmostEqual(control.curvature_feedback(v, 0., v, v, .6), -.6*v)
            for speed, gyro in ((-v, .2), (.01, .2), (v, None), (v, float("nan"))):
                self.assertEqual(control.curvature_feedback(v, .15, speed, gyro, .6), .15)

    def test_lateral_response_is_ground_motion_not_encoder_motion(self):
        for w in (-.4, 0., .4):
            p = plant_class.for_navigation(vehicle, (1., 2., .7), config_dir)
            for _ in range(150):
                x, y, yaw = p.x, p.y, p.yaw
                p.step(.2, w, .01)
                mid = yaw + p.omega*.005
                side = (-(p.x-x)*math.sin(mid) + (p.y-y)*math.cos(mid))/.01
                self.assertAlmostEqual(side, -p.vehicle["sim_lateral_lag_arm_m"]*p.omega)
                self.assertAlmostEqual(p.speed, p.encoder_speed*p.vehicle["sim_ground_speed_scale"])

    def test_default_navigation_sim_tracks_new_heading_commands(self):
        plant = plant_class.for_navigation(vehicle, (0., 0., 0.), config_dir)
        self.assertTrue(plant.wheel_model)
        self.assertNotIn("sim_steering_delay", vehicle)
        # 每个控制周期用当前仿真车头方向重新计算指令，中途切换目标。
        for target in (.45, -.35):
            for _ in range(500):
                error = target - plant.yaw
                if abs(error) < .025:
                    break
                plant.step(.2, max(-.42, min(.42, 2. * error)), .02)
            self.assertAlmostEqual(plant.yaw, target, delta=.025)
        distance = plant.distance
        plant.step(0., 0., .02)
        self.assertGreater(plant.speed, .1)
        for _ in range(200):
            plant.step(0., 0., .02)
        self.assertGreater(plant.distance - distance, .01)
        self.assertLess(plant.speed, .001)

    def test_three_laps_with_recognition_wait_and_fallback(self):
        mission = task.Mission(laps=3)
        now = 0.
        self.assertEqual(mission.start(), "QR1")
        mission.arrive("QR1", now)
        for lap, (qr, stops, wait, lab) in enumerate((
                ("AC1", "CA", 0, 1), ("BC4", "CB", 7, 4), ("?", "CAB", 0, 3)), 1):
            payload = perception.parse_qr(qr)
            if payload["valid"]:
                mission.accept_task(task.Task.parse(payload))
            self.assertIsNone(mission.tick(now + 4.99))
            now += 5
            target = mission.tick(now)
            for station in stops:
                self.assertEqual(target, station)
                target = mission.arrive(station, now)
            self.assertEqual(target, "QR2")
            mission.arrive("QR2", now)
            seconds = perception.parse_lab_wait("忙碌7秒" if wait else "空闲")
            self.assertEqual(seconds, wait)
            mission.accept_wait(seconds, now)
            now += 5
            target = mission.tick(now)
            if wait:
                self.assertIsNone(target)
                now += wait
                target = mission.tick(now)
            self.assertEqual(target, "LAB%d" % lab)
            self.assertEqual(mission.arrive(target, now), "QR1")
            mission.arrive("QR1", now)
            self.assertEqual(mission.completed_laps, lap)
        self.assertEqual((mission.state, mission.delivered_samples), ("DONE", 7))

    def test_configured_plant_response_and_reversal(self):
        plant = plant_class(vehicle, (0, 0, 0))
        for _ in range(180):
            plant.step(.18, .72, .02)
        self.assertAlmostEqual(plant.omega, .18 / vehicle["minimum_turning_radius"], places=3)
        for _ in range(200):
            before = plant.speed
            plant.step(-.15, 0., .02)
            if plant.command[0] < 0:
                self.assertLess(abs(before), .02)
                break
        else:
            self.fail("Delayed model never released reverse after braking")
        self.assertTrue(math.isfinite(plant.yaw))

    def test_reverse_brakes_in_original_curve(self):
        for sign in (-1, 1):
            cmd = (.2 * sign, 0., .2 * sign / .48)
            target = (-.15 * sign, 0., .15 * sign / .48)
            for _ in range(5):
                cmd = control.limit_command(cmd, target, .05, .35, .45, 16,
                                            .6, .45, .1682, .035, .9)
                self.assertGreaterEqual(cmd[2] * sign, 0.)
            self.assertEqual(cmd[0], 0.)

    def test_reverse_feedback_after_zero(self):
        gate = control.DirectionGate()
        for sign in (-1, 1):
            gate.sent(sign * .2, 10.)
            target = (-sign * .15, 0., .3)
            self.assertEqual(gate.allow(target, 10.1, 10.05, 0., .5)[0], 0.)
            gate.sent(0., 10.1)
            for stamp, v in ((None, 0.), (10.05, 0.), (10.2, .05), (10.2, float("nan"))):
                self.assertEqual(gate.allow(target, 10.3, stamp, v, .5)[0], 0.)
            self.assertEqual(gate.allow(target, 11., 10.2, 0., .5)[0], 0.)
            self.assertEqual(gate.allow(target, 10.3, 10.2, 0., .5), target)

    def test_qr1_lateral_miss(self):
        goal = (.6, 0., 0.)
        line = approach.StraightApproach((0., 0., 0.), goal)
        for pose in ((.59, .1, 0.), (.70, 0., 0.), (.59, 0., .30)):
            self.assertEqual(line.command(pose, 10.), (0., 0.))
            with self.assertRaises(ValueError):
                approach.verify_station_pose(pose, goal, .08, .28)
        approach.verify_station_pose((.58, .02, .03), goal, .08, .28)

    def station_node(self):
        node = object.__new__(task.TaskStateNode)
        node.planned_maneuvers = True
        node.departure_target = None
        node.brake_requested = False
        node.retry_target = None
        node.sections, node.cusp_wait = [], None
        node.generation = 3
        node.straight_pub = MagicMock()
        node.machine = MagicMock()
        node.say, node.send, node.publish_state = MagicMock(), MagicMock(), MagicMock()
        node.now_seconds = lambda: 10.
        node.get_logger = MagicMock()
        node.station_xy_tolerance, node.station_yaw_tolerance = .08, .28
        node.measured_speed = .1
        node.points = {}
        node.map_pose = MagicMock(return_value=(.5, .6, .7))
        node.machine.task.samples = "ABC"
        return node

    def test_each_planned_station_accepts_only_after_pose_and_stop(self):
        goal = (.5, .6, .7)
        result = MagicMock()
        result.result.return_value.status = task.GoalStatus.STATUS_SUCCEEDED
        for target in ("QR1", "QR2", "A", "B", "C", "LAB1", "LAB2", "LAB3", "LAB4"):
            for actual in (goal, (.6, .6, .7), (.5, .6, 1.2)):
                with self.subTest(target=target, actual=actual):
                    self.check_planned_arrival(result, target, goal, actual)

    def check_planned_arrival(self, result, target, goal, actual):
        node = self.station_node()
        with patch.object(task.time, "monotonic", return_value=10.) as clock:
            node.arrived(result, target, 3, goal)
            node.still_since, node.odom_received = 9., 10.1
            clock.return_value = 10.5
            node.tick()
            node.machine.arrive.assert_not_called()
            node.say.assert_not_called()
            node.odom_received = 10.48
            node.map_pose = MagicMock(return_value=actual)
            node.tick()
            node.map_pose.assert_called_once_with(max_age=.25)
            if actual != goal:
                node.machine.fail.assert_called_once()
                self.assertIn(target + " FAIL", node.machine.fail.call_args.args[0])
                node.machine.arrive.assert_not_called()
                node.say.assert_not_called()
            else:
                node.machine.arrive.assert_called_once_with(target, 10.)
                node.send.assert_called_once()
                self.assertEqual(node.say.call_count, int(not target.startswith("QR")))
                self.assertIn(target + " PASS", node.get_logger().info.call_args.args[0])
            self.assertIsNone(node.station_wait)

    def test_station_unavailable_feedback(self):
        for mode in ("odom_timeout", "stale_tf"):
            with self.subTest(mode=mode):
                node = self.station_node()
                node.station_wait = ("QR2", (.5, .6, .7), 10.)
                node.still_since, node.odom_received = 10., 10.5
                node.map_pose = MagicMock(side_effect=ValueError("Map localization is stale"))
                now = 16. if mode == "odom_timeout" else 10.5
                with patch.object(task.time, "monotonic", return_value=now):
                    node.tick()
                self.assertIn("QR2 FAIL", node.machine.fail.call_args.args[0])
                node.machine.arrive.assert_not_called()
                node.send.assert_not_called()
                self.assertIsNone(node.station_wait)


if __name__ == "__main__":
    unittest.main()
