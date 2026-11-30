#!/usr/bin/env python3
"""Characterise the 0x01 gimbal command path: hold -> step -> release.

Samples feedback at 10 Hz so the settling curve and the steady-state ratio
(measured delta / commanded delta) are visible.

usage: gimbal_step_test2.py <axis: yaw|pitch> <delta_rad> [hold_seconds]
"""
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

AXIS = sys.argv[1] if len(sys.argv) > 1 else "yaw"
DELTA = float(sys.argv[2]) if len(sys.argv) > 2 else 0.20
HOLD = float(sys.argv[3]) if len(sys.argv) > 3 else 4.0


class Tester(Node):
    def __init__(self):
        super().__init__("gimbal_step2")
        self.pitch = None
        self.yaw = None
        self.create_subscription(JointState, "/serial/gimbal_joint_state", self.on_joint, 20)
        self.pub = self.create_publisher(JointState, "/cmd_gimbal_joint", 10)

    def on_joint(self, msg):
        names = list(msg.name)
        if "gimbal_pitch_joint" in names and "gimbal_yaw_joint" in names:
            self.pitch = msg.position[names.index("gimbal_pitch_joint")]
            self.yaw = msg.position[names.index("gimbal_yaw_joint")]

    def send(self, pitch, yaw):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ["gimbal_pitch_joint", "gimbal_yaw_joint"]
        msg.position = [float(pitch), float(yaw)]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = Tester()
    t = time.time()
    while node.pitch is None and time.time() - t < 5:
        rclpy.spin_once(node, timeout_sec=0.05)

    p0, y0 = node.pitch, node.yaw
    print(f"start: pitch={p0:+.4f} yaw={y0:+.4f}")
    tgt_p, tgt_y = p0, y0
    if AXIS == "yaw":
        tgt_y = y0 + DELTA
    else:
        tgt_p = p0 + DELTA
    print(f"axis={AXIS} delta={DELTA:+.4f} target pitch={tgt_p:+.4f} yaw={tgt_y:+.4f}")

    t0 = time.time()
    nxt = 0.0
    while time.time() - t0 < HOLD:
        node.send(tgt_p, tgt_y)
        rclpy.spin_once(node, timeout_sec=0.005)
        el = time.time() - t0
        if el >= nxt:
            print(
                f"  t={el:4.2f} pitch={node.pitch:+.4f} yaw={node.yaw:+.4f}"
                f"  dyaw={node.yaw-y0:+.4f} dpitch={node.pitch-p0:+.4f}"
            )
            nxt += 0.25
        time.sleep(0.01)

    held_p, held_y = node.pitch, node.yaw
    print(f"end of hold: pitch={held_p:+.4f} yaw={held_y:+.4f}")

    # stop publishing -> 300 ms freshness timeout in the pp node -> NaN -> release
    t0 = time.time()
    while time.time() - t0 < 1.5:
        rclpy.spin_once(node, timeout_sec=0.01)
        time.sleep(0.01)
    print(f"after release: pitch={node.pitch:+.4f} yaw={node.yaw:+.4f}")

    if AXIS == "yaw":
        ratio = (held_y - y0) / DELTA
        print(f"RESULT yaw: measured_delta={held_y-y0:+.4f} ratio={ratio:.3f} err={(held_y-tgt_y):+.4f}")
    else:
        ratio = (held_p - p0) / DELTA
        print(f"RESULT pitch: measured_delta={held_p-p0:+.4f} ratio={ratio:.3f} err={(held_p-tgt_p):+.4f}")

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
