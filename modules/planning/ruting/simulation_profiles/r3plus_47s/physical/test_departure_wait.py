import asyncio
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from geometry_msgs.msg import PoseStamped, Twist
from pharmacy_ros2.task_state_node import LocalizationUnavailable, TaskStateNode


class DepartureWaitTest(unittest.TestCase):
    def test_c_scan_wait(self):
        for outcome in ("recover", "stale", "blocked", "late_clear"):
            with self.subTest(outcome=outcome), patch(
                    "pharmacy_ros2.task_state_node.time.monotonic", return_value=11.) as clock:
                node = Mock()
                node.departure_pose_wait = node.dock_started = node.cusp_wait = node.retry_target = None
                pose = (1.4, 2., 1.5)
                node.station_wait = ("C", pose, 10.)
                node.settled_after.return_value = True
                node.departure_localization.return_value = pose
                node.clearance.penalty.return_value = 0.
                node.station_xy_tolerance = .1
                node.scan_received, node.scan_footprint_clearance = 10.7, .2
                node.minimum_scan_clearance = .03
                node.c_scan_hold_reason.side_effect = lambda: TaskStateNode.c_scan_hold_reason(node)
                TaskStateNode.tick(node)
                self.assertIn("scan stale", node.get_logger().warning.call_args.args[0])
                node.complete_station.assert_not_called()
                clock.return_value = node.scan_received = 11.1
                node.scan_footprint_clearance = .02
                TaskStateNode.tick(node)
                self.assertIn("insufficient scan clearance", node.get_logger().warning.call_args.args[0])
                node.complete_station.assert_not_called()
                node.machine.fail.assert_not_called()
                clock.return_value = 11.2 if outcome == "recover" else 15.1
                if outcome != "stale":
                    node.scan_received = clock.return_value
                node.scan_footprint_clearance = .02 if outcome == "blocked" else .03
                TaskStateNode.tick(node)
                self.assertIsNone(node.station_wait)
                self.assertEqual([call.args[0] for call in node.straight_pub.publish.call_args_list],
                                 [Twist(), Twist(), Twist()])
                if outcome == "recover":
                    node.complete_station.assert_called_once_with("C")
                    node.machine.fail.assert_not_called()
                else:
                    node.complete_station.assert_not_called()
                    node.machine.fail.assert_called_once()
                    if outcome != "late_clear":
                        message = node.machine.fail.call_args.args[0]
                        self.assertIn("scan stale" if outcome == "stale" else "insufficient scan clearance", message)
                        self.assertIn("clearance=", message)
                        self.assertIn("scan_age=", message)

    def run_leg(self, outcome):
        node = Mock()
        source = (0.57, -0.02, 0.)
        stale = LocalizationUnavailable("Map localization is stale (TF age 0.269s)")
        node.departure_localization.side_effect = [stale, stale,
            (.80, -.02, 0.) if outcome == "drift" else source]
        node.wait_for_departure_pose.side_effect = lambda *a: TaskStateNode.wait_for_departure_pose(node, *a)
        node.generation = 1
        node.machine.position = "QR1"
        node.machine.remaining = ["A"]
        node.single_pass_leg.side_effect = lambda target: TaskStateNode.single_pass_leg(node, target)
        node.scan_received = 10.
        node.scan_footprint_clearance, node.minimum_scan_clearance = .3, .03
        node.clearance.penalty.return_value = .01
        node.stamped_pose.side_effect = lambda xyz: PoseStamped()
        node.settled_after.return_value = True
        with tempfile.TemporaryDirectory() as tmp, patch(
                "pharmacy_ros2.task_state_node.time.monotonic", return_value=10.) as clock:
            Path(tmp, "curve.json").write_text(json.dumps([
                {"station": "C", "path": [source, (.9, .1, .1)]}]))
            node.get_parameter.return_value.value = str(Path(tmp, "vehicle.yaml"))
            asyncio.run(TaskStateNode.plan_and_follow(node, source, "C",
                        {"trajectory_reference": "curve.json"}, 1))
            self.assertEqual(node.straight_pub.publish.call_args.args[0], Twist())
            node.commanded_path.publish.assert_not_called()
            clock.return_value = 10.2
            TaskStateNode.tick_departure_pose(node)
            node.follow_section.assert_not_called()
            if outcome == "timeout":
                clock.return_value = 11.51
            if outcome == "cancel":
                node.generation += 1
            TaskStateNode.tick_departure_pose(node)
            if outcome == "recover":
                node.follow_section.assert_called_once_with("C", 1)
                node.machine.fail.assert_not_called()
            else:
                node.commanded_path.publish.assert_not_called()
                if outcome != "cancel":
                    node.machine.fail.assert_called_once()
            self.assertIsNone(node.departure_pose_wait)

    def test_selected_curve(self):
        for outcome in ("recover", "drift", "timeout", "cancel"):
            with self.subTest(outcome=outcome):
                self.run_leg(outcome)


if __name__ == "__main__":
    unittest.main()
