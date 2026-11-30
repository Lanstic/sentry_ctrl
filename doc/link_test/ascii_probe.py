#!/usr/bin/env python3
"""Probe whether the STM32 accepts the ASCII 'SP,...' gimbal command over USB CDC.

Writes the exact frames produced by sp_vision_25's
io::serialize_vision_to_gimbal() to /dev/ttyACM0 while sampling the 0x0C joint
telemetry.  The ROS2 pp node keeps the port open; writing extra bytes does not
steal its reads, so the running stack is undisturbed.

If the firmware had ROBOT_COMM_ASCII_COMMAND_INPUT enabled, the gimbal would
take over and move by the commanded delta.  No movement => command path absent.
"""
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

sys.path.insert(0, "/home/paimiomio/ros_ws/src/sentry_robot_comm")
from sentry_robot_comm.crc_tables import CRC16_TAB  # noqa: E402

DELTA = float(sys.argv[1]) if len(sys.argv) > 1 else 0.20


def crc16(data: bytes, init: int = 0xFFFF) -> int:
    crc = init
    for b in data:
        crc = ((crc >> 8) ^ CRC16_TAB[(crc ^ b) & 0xFF]) & 0xFFFF
    return crc


def sp_frame(mode: float, yaw: float, pitch: float) -> bytes:
    payload = (
        f"SP,mode:{int(mode)},yaw:{yaw:.6f},yaw_vel:0.000000,yaw_acc:0.000000,"
        f"pitch:{pitch:.6f},pitch_vel:0.000000,pitch_acc:0.000000"
    )
    crc = crc16(payload.encode())
    return (payload + f"*{crc:04X}" + "\r\n").encode()


class Probe(Node):
    def __init__(self):
        super().__init__("ascii_probe")
        self.pitch = None
        self.yaw = None
        self.create_subscription(JointState, "/serial/gimbal_joint_state", self.on_joint, 20)

    def on_joint(self, msg):
        names = list(msg.name)
        if "gimbal_pitch_joint" in names and "gimbal_yaw_joint" in names:
            self.pitch = msg.position[names.index("gimbal_pitch_joint")]
            self.yaw = msg.position[names.index("gimbal_yaw_joint")]


def spin(node, seconds):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.01)


def main():
    rclpy.init()
    node = Probe()
    spin(node, 2.0)
    if node.pitch is None:
        print("FAIL: no joint telemetry")
        return 1

    p0, y0 = node.pitch, node.yaw
    print(f"baseline: pitch={p0:+.4f} yaw={y0:+.4f}")

    fd = os.open("/dev/ttyACM0", os.O_WRONLY | os.O_NOCTTY)
    target_yaw = y0 + DELTA
    print(f"writing ASCII SP frames: yaw -> {target_yaw:+.4f} (delta {DELTA:+.3f})")
    t0 = time.time()
    sent = 0
    while time.time() - t0 < 3.0:
        os.write(fd, sp_frame(1, target_yaw, p0))
        sent += 1
        rclpy.spin_once(node, timeout_sec=0.005)
        time.sleep(0.05)
    os.close(fd)

    spin(node, 0.5)
    p1, y1 = node.pitch, node.yaw
    print(f"after {sent} ASCII frames: pitch={p1:+.4f} yaw={y1:+.4f} d_yaw={y1-y0:+.4f}")

    spin(node, 1.5)
    p2, y2 = node.pitch, node.yaw
    print(f"after release 1.5s      : pitch={p2:+.4f} yaw={y2:+.4f}")

    node.destroy_node()
    rclpy.shutdown()
    if abs(y1 - y0) < 0.01:
        print("RESULT: NO reaction -> firmware ignores ASCII 'SP,' commands")
    else:
        print(f"RESULT: gimbal moved by {y1-y0:+.4f} rad -> ASCII path ACTIVE")
    return 0


if __name__ == "__main__":
    sys.exit(main())
