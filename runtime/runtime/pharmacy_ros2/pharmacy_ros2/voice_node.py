import shutil
import subprocess
import hashlib
from collections import deque
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class VoiceNode(Node):
    def __init__(self):
        super().__init__("pharmacy_voice")
        self.declare_parameter("voice", "cmn")
        self.declare_parameter("enabled", True)
        self.declare_parameter("audio_device", "default")
        self.voice = str(self.get_parameter("voice").value)
        self.enabled = bool(self.get_parameter("enabled").value)
        self.player = shutil.which("espeak-ng") or shutil.which("espeak")
        self.audio_device = str(self.get_parameter("audio_device").value)
        self.queue = deque(maxlen=12)
        self.process = None
        self.job = None
        self.phase = ""
        self.last_text = ""
        self.last_received = 0
        self.cache = Path.home() / ".cache/pharmacy_ros2/voice"
        self.cache.mkdir(parents=True, exist_ok=True)
        self.status = self.create_publisher(String, "/pharmacy/voice_status", 10)
        self.create_subscription(String, "/pharmacy/say", self.on_say, 10)
        self.create_timer(.1, self.tick)
        if self.enabled and not self.player:
            self.get_logger().warning("No espeak executable found; /pharmacy/say remains available")
        else:
            self.get_logger().info("Voice output: %s" % (self.player or "disabled"))

    def on_say(self, message):
        text = message.data.strip()
        if not text or not self.enabled or not self.player:
            return
        now = self.get_clock().now().nanoseconds
        if text == self.last_text and now-self.last_received < 3_000_000_000:
            return
        self.last_text, self.last_received = text, now
        self.queue.append(text[:200])

    def run_process(self, command):
        try:
            self.process = subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
            import time
            self.started = time.monotonic()
        except OSError as exc:
            self.get_logger().error("Voice playback failed: %s" % exc)
            self.status.publish(String(data="ERROR: "+str(exc)))
            self.job = None

    def tick(self):
        # 从队列推进语音合成和播放，避免语音进程占住 ROS 消息回调。
        import time
        if self.process is not None:
            if self.process.poll() is None and time.monotonic()-self.started < 30:
                return
            if self.process.poll() is None:
                self.process.kill()
            _, stderr = self.process.communicate()
            code, self.process = self.process.returncode, None
            if code:
                self.status.publish(String(data="ERROR: "+stderr.decode("utf-8", "replace")[-500:]))
                if self.phase == "synth":
                    self.wav.unlink(missing_ok=True)
                self.job = None
            elif self.phase == "synth":
                self.phase = "play"
                self.run_process(["aplay", "-q", "-D", self.audio_device, str(self.wav)])
                return
            else:
                self.status.publish(String(data="PLAYED: "+self.job))
                self.job = None
        if self.job is None and self.queue:
            self.job = self.queue.popleft()
            key = hashlib.sha256((self.voice+":"+self.job).encode("utf-8")).hexdigest()
            self.wav = self.cache / (key+".wav")
            if self.wav.is_file() and self.wav.stat().st_size > 44:
                self.phase = "play"
                self.run_process(["aplay", "-q", "-D", self.audio_device, str(self.wav)])
            else:
                self.phase = "synth"
                self.run_process([self.player, "-v", self.voice, "-s", "175", "-w", str(self.wav), self.job])

    def close(self):
        if self.process is not None:
            self.process.terminate()
            try:
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()


def main(args=None):
    rclpy.init(args=args)
    node = VoiceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
