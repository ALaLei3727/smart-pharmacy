import select
import os
import sys
import time
import json
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

try:
    from .teleop_core import HeldKeysCommand
except ImportError:
    from teleop_core import HeldKeysCommand


class KeyboardTeleop(Node):
    # 将终端的按键状态交给遥控逻辑，再通过 ROS 速度话题发给底盘。
    def __init__(self):
        super().__init__("pharmacy_keyboard_teleop")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.jog = HeldKeysCommand()
        self.timer = self.create_timer(0.05, self.publish)
        self.log = None
        self.last_log = 0.0
        self.last_velocity = None
        self.feedback = None
        directory = Path.home() / "pharmacy_ros2/logs/keyboard"
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / (time.strftime("%Y%m%d_%H%M%S") + "_%d.jsonl" % os.getpid())
        self.log = path.open("a", buffering=1)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        print("KEYBOARD_LOG=" + str(path), flush=True)

    def on_odom(self, message):
        self.feedback = {
            "time": time.time(),
            "linear": message.twist.twist.linear.x,
            "yaw_rate": message.twist.twist.angular.z,
        }

    def wait_for_chassis(self):
        deadline = time.monotonic() + 15
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            subscriptions = self.get_subscriptions_info_by_topic("/cmd_vel")
            connected = any(info.node_name == "c30d_chassis" for info in subscriptions)
            feedback_ready = self.log is None or (
                self.feedback is not None and time.time() - self.feedback["time"] < 0.5)
            if connected and feedback_ready:
                return
        raise RuntimeError("C30D connection or fresh /odom missing; check keyboard_c30d.log")

    def publish(self):
        msg = Twist()
        msg.linear.x, msg.angular.z = self.jog.velocity()
        self.pub.publish(msg)
        velocity = (msg.linear.x, msg.angular.z)
        if self.log and (velocity != self.last_velocity
                         or time.monotonic() - self.last_log >= 0.2):
            self.log.write(json.dumps({
                "time": time.time(), "keys": "".join(sorted(self.jog.keys)),
                "linear": velocity[0], "yaw_rate": velocity[1],
                "subscribers": self.pub.get_subscription_count(),
                "odom": self.feedback,
            }) + "\n")
            self.last_log = time.monotonic()
            self.last_velocity = velocity

def main():
    if "--key-state-stdin" in sys.argv:
        return run_key_states()
    raise SystemExit(
        "SSH 终端不能可靠读取组合键和松键。请在电脑 PowerShell 运行：\n"
        r"python H:\linghangbei\rdk\keyboard_control.py")


def run_key_states():
    """Read key snapshots from the Windows client, never terminal autorepeat."""
    rclpy.init(args=[])
    node = KeyboardTeleop()
    pending = bytearray()
    try:
        node.wait_for_chassis()
        print("KEY_STATE_READY", flush=True)
        while rclpy.ok():
            ready, _, _ = select.select([sys.stdin], [], [], 0.02)
            if ready:
                data = os.read(sys.stdin.fileno(), 4096)
                if not data:
                    break
                pending.extend(data)
                if len(pending) > 8192:
                    raise ValueError("Keyboard input too long")
                while b"\n" in pending:
                    line, _, remaining = pending.partition(b"\n")
                    pending = bytearray(remaining)
                    message = json.loads(line)
                    node.jog.update(message["keys"])
                    if message.get("quit"):
                        return
            rclpy.spin_once(node, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        node.jog.update("")
        deadline = time.monotonic() + 0.8
        while rclpy.ok() and time.monotonic() < deadline:
            node.publish()
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(0.05)
        node.destroy_node()
        if node.log:
            node.log.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

