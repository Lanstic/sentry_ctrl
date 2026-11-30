#!/usr/bin/env python3
"""Verify that the ASCII 'SP,...' frames used in the probe are byte-exact with
sp_vision_25's own unit-test vector, i.e. the CRC16 implementation matches."""
import sys

sys.path.insert(0, "/home/paimiomio/ros_ws/src/sentry_robot_comm")
from sentry_robot_comm.crc_tables import CRC16_TAB  # noqa: E402


def crc16(data: bytes, init: int = 0xFFFF) -> int:
    crc = init
    for b in data:
        crc = ((crc >> 8) ^ CRC16_TAB[(crc ^ b) & 0xFF]) & 0xFFFF
    return crc


cases = [
    (
        "SP,mode:1,yaw:0.120000,yaw_vel:0.030000,yaw_acc:0.500000,"
        "pitch:-0.080000,pitch_vel:0.010000,pitch_acc:0.200000",
        0x338C,
    ),
    (
        "SP,mode:0,yaw:0.000000,yaw_vel:0.000000,yaw_acc:0.000000,"
        "pitch:0.000000,pitch_vel:0.000000,pitch_acc:0.000000",
        0x78DC,
    ),
]

ok = True
for payload, expected in cases:
    got = crc16(payload.encode())
    print(f"crc={got:04X} expected={expected:04X} {'OK' if got == expected else 'MISMATCH'}")
    ok = ok and got == expected

# also show the exact frame the probe sent for the 0.2 rad step
p = "SP,mode:1,yaw:-0.658900,yaw_vel:0.000000,yaw_acc:0.000000,pitch:0.477600,pitch_vel:0.000000,pitch_acc:0.000000"
c = crc16(p.encode())
print(f"probe frame: {p}*{c:04X}\\r\\n  (len={len(p)})")
print("VERDICT:", "frames match sp_vision_25 format" if ok else "CRC mismatch")
