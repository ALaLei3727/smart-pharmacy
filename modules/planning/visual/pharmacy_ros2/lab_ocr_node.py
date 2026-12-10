import json
import os
import subprocess
import time

import cv2
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .perception_core import parse_lab_wait
from .module_settings import VISUAL


class LabOcrNode(Node):
    def __init__(self):
        super().__init__("pharmacy_lab_ocr")
        for key in ("image_topic", "diagnostic_mode"):
            self.declare_parameter(key, VISUAL[key])
        self.active = bool(self.get_parameter("diagnostic_mode").value)
        self.bridge, self.latest = CvBridge(), None
        cv2.setNumThreads(1)
        self.publisher = self.create_publisher(String, "/pharmacy/lab_wait", 10)
        self.create_subscription(Image, self.get_parameter("image_topic").value, self.image, qos_profile_sensor_data)
        self.create_subscription(String, "/pharmacy/state", self.state, 10)
        self.create_timer(1.0, self.process)

    def image(self, message):
        if self.active:
            self.latest = (message, time.monotonic())

    def state(self, message):
        if self.get_parameter("diagnostic_mode").value:
            return
        try:
            active = json.loads(message.data).get("state") == "QR2"
            if active != self.active:
                self.latest = None
            self.active = active
        except (ValueError, AttributeError):
            pass

    def process(self):
        if not self.active or self.latest is None:
            return
        message, received = self.latest
        self.latest = None
        if time.monotonic()-received > 1:
            # 过期画面可能来自上一站，丢弃以免影响本轮的等待时间。
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(message, desired_encoding="mono8")
            ok, png = cv2.imencode(".png", frame)
            if not ok:
                return
            env = dict(os.environ, OMP_THREAD_LIMIT="1", OPENBLAS_NUM_THREADS="1")
            result = subprocess.run(
                ["tesseract", "stdin", "stdout", "-l", "chi_sim", "--psm", "11"],
                input=png.tobytes(), stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                timeout=3, env=env,
            )
            if result.returncode:
                self.get_logger().warning("OCR failed: "+result.stderr.decode("utf-8", "replace")[:250])
                return
            text = result.stdout.decode("utf-8", "replace")
            seconds = parse_lab_wait(text)
            if seconds is not None:
                self.publisher.publish(String(data=json.dumps(
                    {"wait_seconds": seconds, "text": text}, ensure_ascii=False)))
        except (CvBridgeError, cv2.error, OSError, subprocess.TimeoutExpired) as exc:
            self.get_logger().warning("OCR frame skipped: %s" % exc)


def main(args=None):
    rclpy.init(args=args)
    node = LabOcrNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
