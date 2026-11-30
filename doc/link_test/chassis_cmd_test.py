#!/usr/bin/env python3
"""Chassis command path test: publish a tiny /cmd_vel and read back 0x08 motion.

Keeps the magnitude and duration deliberately small (vx 0.03 m/s, 0.4 s => 12 mm).
"""
import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

VX = float(sys.argv[1]) if len(sys.argv) > 1 else 0.03
HOLD = float(sys.argv[2]) if len(sys.argv) > 2 else 0.4


class Tester(Node):
    def __init__(self):
        super().__init__("chassis_cmd_test")
        self.vx = None
        self.vy = None
        self.wz = None
        self.create_subscription(Twist, "/serial/robot_motion", self.on_motion, 20)
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)

    def on_motion(self, msg):
        self.vx = msg.linear.x
        self.vy = msg.linear.y
        self.wz = msg.angular.z


def main():
    rclpy.init()
    node = Tester()
    t = time.time()
    while node.vx is None and time.time() - t < 5:
        rclpy.spin_once(node, timeout_sec=0.05)
    print(f"baseline motion: vx={node.vx:+.4f} vy={node.vy:+.4f} wz={node.wz:+.4f}")

    msg = Twist()
    msg.linear.x = VX
    t0 = time.time()
    peak = 0.0
    while time.time() - t0 < HOLD:
        node.pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.005)
        peak = max(peak, abs(node.vx))
        time.sleep(0.02)
    print(f"during {HOLD}s cmd vx={VX:+.3f}: peak measured |vx|={peak:.4f}")

    # stop publishing: pp node zeroes the speed vector after cmd_vel_timeout_ms
    t0 = time.time()
    while time.time() - t0 < 1.0:
        rclpy.spin_once(node, timeout_sec=0.01)
        time.sleep(0.02)
    print(f"after stop: vx={node.vx:+.4f} vy={node.vy:+.4f} wz={node.wz:+.4f}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
