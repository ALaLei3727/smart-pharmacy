"""Wire protocol used by the WHEELTEC C30D ROS chassis firmware."""

import math

HEADER = 0x7B
TAIL = 0x7D
COMMAND_SIZE = 11
FEEDBACK_SIZE = 24


def limited_wire_yaw(speed, value, wheelbase, max_angle, max_yaw, direct_angle,
                     reverse_angle_sign):
    """Return signed body yaw rate before the chassis wiring polarity."""
    if abs(speed) <= 1e-6:
        return 0.0
    if direct_angle:
        angle = max(-max_angle, min(max_angle, value))
        if speed < 0:
            angle *= reverse_angle_sign
        value = speed * math.tan(angle) / wheelbase
    # Keep the steering envelope in both directions. C30D consumes rad/s.
    bound = min(max_yaw, abs(speed) * math.tan(max_angle) / wheelbase)
    return max(-bound, min(bound, value))


def _signed_i16(value):
    value &= 0xFFFF
    return value - 0x10000 if value & 0x8000 else value


def command_frame(linear_x, linear_y, angular_z):
    """Build the official 11-byte command frame; velocities are SI units."""
    frame = bytearray(COMMAND_SIZE)
    frame[0] = HEADER
    frame[1] = 0
    frame[2] = 0
    for offset, value in ((3, linear_x), (5, linear_y), (7, angular_z)):
        # 三个指令字段均放大 1000 倍，按有符号 16 位整数编码，高字节先发。
        raw = max(-32768, min(32767, int(round(value * 1000)))) & 0xFFFF
        frame[offset] = (raw >> 8) & 0xFF
        frame[offset + 1] = raw & 0xFF
    checksum = 0
    for byte in frame[:9]:
        checksum ^= byte
    frame[9] = checksum
    frame[10] = TAIL
    return bytes(frame)


def parse_feedback(frame):
    """Return decoded feedback or None when framing/checksum is invalid."""
    if len(frame) != FEEDBACK_SIZE or frame[0] != HEADER or frame[23] != TAIL:
        return None
    checksum = 0
    for byte in frame[:22]:
        checksum ^= byte
    if checksum != frame[22]:
        # 校验失败的帧直接丢弃，避免错误速度进入里程计。
        return None
    values = [_signed_i16((frame[i] << 8) | frame[i + 1])
              for i in range(2, 22, 2)]
    return {
        "software_stop": frame[1],
        "linear_x": values[0] / 1000.0,
        "linear_y": values[1] / 1000.0,
        "angular_z": values[2] / 1000.0,
        "accel_x": values[3] / 1671.84,
        "accel_y": values[4] / 1671.84,
        "accel_z": values[5] / 1671.84,
        "gyro_x": values[6] * 0.00026644,
        "gyro_y": values[7] * 0.00026644,
        "gyro_z": values[8] * 0.00026644,
        "voltage": values[9] / 1000.0,
    }
