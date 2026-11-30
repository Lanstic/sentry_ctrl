#!/usr/bin/env python3
"""Sample /serial/gimbal_joint_state and /serial/imu for a few seconds.

Purpose: tell whether the gimbal motors are currently being driven (angle
stable / holding) or are limp (angle drifts under gravity).
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu

DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0


class Sampler(Node):
    def __init__(self):
        super().__init__("link_probe")
        self.pitch = None
        self.yaw = None
        self.imu = None
        self.create_subscription(JointState, "/serial/gimbal_joint_state", self.on_joint, 10)
        self.create_subscription(Imu, "/serial/imu", self.on_imu, 10)

    def on_joint(self, msg):
        names = list(msg.name)
        if "gimbal_pitch_joint" in names and "gimbal_yaw_joint" in names:
            self.pitch = msg.position[names.index("gimbal_pitch_joint")]
            self.yaw = msg.position[names.index("gimbal_yaw_joint")]

    def on_imu(self, msg):
        q = msg.orientation
        # yaw/pitch from quaternion (w,x,y,z)
        w, x, y, z = q.w, q.x, q.y, q.z
        sinp = 2.0 * (w * y - z * x)
        sinp = max(-1.0, min(1.0, sinp))
        self.imu = (
            math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)),
            math.asin(sinp),
        )


def main():
    rclpy.init()
    node = Sampler()
    deadline = time.time() + DURATION
    t0 = time.time()
    while rclpy.ok() and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.pitch is not None and node.imu is not None:
            print(
                f"t={time.time()-t0:5.2f}  joint pitch={node.pitch:+.4f} yaw={node.yaw:+.4f}"
                f"  imu yaw={node.imu[0]:+.4f} pitch={node.imu[1]:+.4f}"
            )
            time.sleep(0.25)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
