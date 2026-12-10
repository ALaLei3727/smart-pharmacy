"""Test-only task entry point for starting a simulated mission mid-route."""
import os
import sys

import rclpy
from pharmacy_ros2.task_core import Task
from pharmacy_ros2.task_state_node import TaskStateNode


class ReturnTrial(TaskStateNode):
    def start(self, request, response):
        if (not self.get_parameter("use_sim_time").value
                or self.get_parameter("command_topic").value != "/pharmacy/preview/cmd_vel"
                or os.environ.get("ROS_LOCALHOST_ONLY") != "1"):
            response.message = "An isolated preview graph is required"
            return response
        if self.machine.state != "IDLE":
            return response
        try:
            self.points = self.load_points()
            self.check_straight_sensors()
            self.map_pose()
            if pickup_trial and self.clearance is None:
                raise ValueError("Waiting for planning map")
        except ValueError as error:
            response.message = str(error)
            return response
        self.machine.task = Task.parse({"samples": samples, "lab": lab})
        if pickup_trial:
            self.machine.position = "A"
            self.send(self.machine.go("B"))
        else:
            self.machine.go("QR2")
            self.machine.arrive("QR2", self.now_seconds())
        response.success = True
        return response


if __name__ == "__main__":
    samples, lab = sys.argv[1], int(sys.argv[2])
    pickup_trial = sys.argv[3:4] == ["--a-to-b"]
    rclpy.init(args=sys.argv[4 if pickup_trial else 3:])
    node = ReturnTrial()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
