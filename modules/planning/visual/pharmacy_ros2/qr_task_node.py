import json
import time

import cv2
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from pyzbar.pyzbar import ZBarSymbol, decode

from .perception_core import parse_qr
from .module_settings import VISUAL


class QrTaskNode(Node):
    def __init__(self):
        super().__init__("pharmacy_qr_task")
        for key in ("image_topic", "cooldown", "max_hz"):
            self.declare_parameter(key, VISUAL[key])
        self.image_topic = self.get_parameter("image_topic").value
        self.cooldown = float(self.get_parameter("cooldown").value)
        self.publisher = self.create_publisher(String, "/pharmacy/qr_task", 10)
        self.subscription = self.create_subscription(Image, self.image_topic, self.on_image, qos_profile_sensor_data)
        self.latest = None
        self.create_timer(1.0 / max(0.5, float(self.get_parameter("max_hz").value)), self.process)
        cv2.setNumThreads(1)
        self.decoder = cv2.QRCodeDetector()
        self.bridge = CvBridge()
        self.last_times = {}
        self.get_logger().info(
            "QR task node ready on %s; no motion commands are sent" % self.image_topic
        )

    def on_image(self, message):
        self.latest = (message, time.monotonic())

    def process(self):
        if self.latest is None:
            return
        message, received = self.latest
        self.latest = None
        if time.monotonic() - received > 1:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            codes = decode(gray, symbols=[ZBarSymbol.QRCODE])
            if len(codes) != 4:
                enhanced = decode(cv2.equalizeHist(gray), symbols=[ZBarSymbol.QRCODE])
                if len(enhanced) > len(codes):
                    codes = enhanced
            records = []
            for code in codes:
                x, y, w, h = code.rect
                records.append((code.data.decode("utf-8", "replace"), x+w/2, y+h/2, w, h))
            multi = self.board_windows(records)
        except (CvBridgeError, cv2.error) as exc:
            self.get_logger().warning("QR frame skipped: %s" % exc)
            return
        candidates = [parse_qr(text, lab) for text, lab in multi]
        if not multi:
            candidates = [parse_qr(r[0]) for r in records]
        if not candidates:
            try:
                text, _, _ = self.decoder.detectAndDecode(frame)
                if text:
                    candidates = [parse_qr(text)]
            except cv2.error:
                pass
        interference = [c["raw"] for c in candidates if c["interference"]]
        valid = [c for c in candidates if c["valid"]]
        if valid:
            best = max(valid, key=lambda item: (len(item["samples"]), -item["lab"]))
            best["interference_samples"] = interference
            self.publish_payload(best)
        elif interference:
            self.publish_payload(next(c for c in candidates if c["interference"]))

    @staticmethod
    def board_windows(records):
        # 按两行两列的版面推断化验区编号，缺码或间距不合理时放弃位置推断。
        """Keep window indices only when all four physical QR positions are known."""
        if len(records) != 4:
            return []
        by_y = sorted(records, key=lambda r: r[2])
        top = sorted(by_y[:2], key=lambda r: r[1])
        bottom = sorted(by_y[2:], key=lambda r: r[1])
        if min(r[2] for r in bottom)-max(r[2] for r in top) < .4*min(r[4] for r in records):
            return []
        if any(row[1][1]-row[0][1] < .8*min(r[3] for r in row) for row in (top, bottom)):
            return []
        if max(top[0][1], bottom[0][1]) >= min(top[1][1], bottom[1][1]):
            return []
        return [(record[0], index+1) for index, record in enumerate(top+bottom)]

    def publish_payload(self, payload):
        now = time.monotonic()
        key = json.dumps(payload, ensure_ascii=False, sort_keys=True)
        if now - self.last_times.get(key, -self.cooldown) < self.cooldown:
            return
        self.last_times = {k: t for k, t in self.last_times.items() if now-t < self.cooldown}
        self.last_times[key] = now
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.publisher.publish(msg)

    @staticmethod
    def parse_payload(text, lab=0):
        return parse_qr(text, lab)


def main(args=None):
    rclpy.init(args=args)
    node = QrTaskNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
