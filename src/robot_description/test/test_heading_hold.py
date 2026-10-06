"""Heading-hold PID logic in CPGWalkNode.heading_correction(), no sim needed.
Run: python3 -m pytest test/test_heading_hold.py (ROS sourced)."""
import math
import os
import sys

import rclpy
from rclpy.time import Time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from cpg_walk import CPGWalkNode  # noqa: E402

T0 = Time(seconds=100)
DT = 0.02


def walking_node():
    n = CPGWalkNode()
    n.gait_amp, n.cur_wz, n.heading, n.gyro_z = 1.0, 0.0, 0.0, 0.0
    n.last_imu_time = T0
    return n


def test_heading_hold():
    rclpy.init()
    try:
        n = walking_node()
        assert n.heading_correction(T0, DT) == 0.0        # first call locks the heading, no error yet
        n.heading = -0.1                                  # drifted right (clockwise)
        assert n.heading_correction(T0, DT) > 0.0         # -> turn left (+wz, REP 103)
        n.heading = 0.1
        assert n.heading_correction(T0, DT) < 0.0

        # Turning: the target advances at the commanded rate.
        n.heading_ref, n.heading, n.cur_wz = None, 0.0, 0.5
        n.heading_correction(T0, DT)
        for _ in range(25):                               # body not turning (feet slipping)
            out = n.heading_correction(T0, DT)
        assert out > 0.0                                  # -> push the turn harder
        n.heading_ref, n.heading_i, n.heading = None, 0.0, 0.0
        n.gyro_z = 0.5
        n.heading_correction(T0, DT)
        for _ in range(50):                               # body turning exactly as commanded
            n.heading += 0.5 * DT                         # (imu update arrives between ticks)
            out = n.heading_correction(T0, DT)
        assert abs(out) < 1e-9                            # -> nothing to correct

        stale = Time(seconds=100 + 2 * n.imu_timeout)     # imu went quiet: off
        assert n.heading_correction(stale, DT) == 0.0 and n.heading_ref is None
        n.gait_amp = 0.0                                  # standing: off
        assert n.heading_correction(T0, DT) == 0.0 and n.heading_ref is None

        # Stuck robot under a turn command: error capped, I term and output clamped.
        n.gait_amp, n.cur_wz, n.gyro_z, n.heading = 1.0, 0.8, 0.0, 0.0
        for _ in range(5000):
            out = n.heading_correction(T0, DT)
        assert abs(n.heading_ref - n.heading) <= n.max_heading_err + 1e-9
        assert out <= n.max_wz and abs(n.ki * n.heading_i) <= n.max_wz + 1e-9
        n.destroy_node()
    finally:
        rclpy.shutdown()
