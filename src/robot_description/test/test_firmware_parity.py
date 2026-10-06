"""Firmware gait (spot_gait.h) must command the same joint angles as the sim
gait (cpg_walk.py) tick by tick. Compiles the header with g++ on the PC.
Run: python3 -m pytest test/test_firmware_parity.py (ROS sourced)."""
import math
import os
import shutil
import subprocess
import sys

import pytest
import rclpy
from rclpy.time import Time

PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(PKG, 'scripts'))
import cpg_walk  # noqa: E402

HOME = (-0.8418, 1.5128)  # crouched home, both ends (robot_geometry.yaml)
TICKS = 350


def command(k):
    """Forward, forward + turning, sideways, then stop."""
    return (0.1 if k < 200 else 0.0,
            -0.05 if 200 <= k < 300 else 0.0,
            0.3 if 100 <= k < 200 else 0.0)


def imu(k):
    """Synthetic IMU: heading wobbling off course, and its rate."""
    t = k * 0.02
    return 0.05 * math.sin(t), 0.05 * math.cos(t)


def compile_run(tmp_path, source):
    src = tmp_path / 'check.cpp'
    src.write_text(source)
    exe = tmp_path / 'check'
    subprocess.run(['g++', '-std=c++17', '-I', os.path.join(PKG, 'firmware', 'robot_esp32'),
                    '-o', str(exe), str(src)], check=True)
    return subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout.splitlines()


HARNESS = r'''
#include <cstdio>
#include "spot_gait.h"
int main() {
  float home[12];
  for (int l = 0; l < 4; l++) { home[3 * l] = 0; home[3 * l + 1] = %(hip)ff; home[3 * l + 2] = %(knee)ff; }
  spot::Gait g; g.setHome(home);
  float q[12]; for (int i = 0; i < 12; i++) q[i] = home[i];
  float cmd[%(n)d][3] = {%(cmds)s};
  float imu[%(n)d][2] = {%(imus)s};
  for (int k = 0; k < %(n)d; k++) {
    spot::ImuState st{true, imu[k][0], imu[k][1]};
    g.step(k == 0 ? 0.0f : 0.02f, cmd[k][0], cmd[k][1], cmd[k][2], q, &st);
    for (int i = 0; i < 12; i++) printf("%%.7f%%c", q[i], i == 11 ? '\n' : ' ');
  }
}
'''


@pytest.mark.skipif(shutil.which('g++') is None, reason='needs g++')
def test_firmware_matches_sim(tmp_path):
    """Same commands and IMU readings in, same 12 joint angles out, heading hold on."""
    cmds = ','.join('{%ff,%ff,%ff}' % command(k) for k in range(TICKS))
    imus = ','.join('{%.9ff,%.9ff}' % imu(k) for k in range(TICKS))
    cpp = [[float(v) for v in line.split()] for line in compile_run(
        tmp_path, HARNESS % {'hip': HOME[0], 'knee': HOME[1], 'n': TICKS, 'cmds': cmds, 'imus': imus})]

    rclpy.init(args=['--ros-args', '-p', 'heading_hold:=true'] +
               [a for end in ('front', 'rear') for a in
                ('-p', f'home_hip_{end}:={HOME[0]}', '-p', f'home_knee_{end}:={HOME[1]}')])
    try:
        n = cpg_walk.CPGWalkNode()
        t = [0.0]

        class Clock:
            def now(self):
                return Time(nanoseconds=int(round(t[0] * 1e9)))

        n.get_clock = lambda: Clock()
        n.publisher_.get_subscription_count = lambda: 1
        py = []
        n.publisher_.publish = lambda m: py.append(list(m.points[0].positions))
        for k in range(TICKS):
            t[0] = k * 0.02
            n.target_vx, n.target_vy, n.target_wz = command(k)
            n.last_cmd_time = n.last_imu_time = Clock().now()
            n.heading, n.gyro_z = imu(k)
            n.control_loop()
        n.destroy_node()
    finally:
        rclpy.shutdown()

    assert len(py) == len(cpp) == TICKS
    worst = max(abs(a - b) for p, c in zip(py, cpp) for a, b in zip(p, c))
    assert math.degrees(worst) < 0.01, f'firmware and sim gait differ by {math.degrees(worst):.4f} deg'
    assert max(abs(a - b) for p in py for a, b in zip(p, py[0])) > 0.1  # the gait actually moved


IMU_HARNESS = r'''
#include <cstdio>
#include "spot_gait.h"
int main() {
  float s[%(n)d][7] = {%(samples)s};  // gx gy gz ax ay az standing
  spot::ImuEstimator e;
  for (int k = 0; k < %(n)d; k++) {
    e.update(s[k][0], s[k][1], s[k][2], s[k][3], s[k][4], s[k][5], %(dt)ff, s[k][6] > 0.5f);
    printf("%%.7f\n", e.heading());
  }
}
'''


@pytest.mark.skipif(shutil.which('g++') is None, reason='needs g++')
def test_imu_heading_estimate(tmp_path):
    """Firmware heading from raw gyro + accel: yaw 0.5 rad/s while rocking
    +-5 deg roll / +-3 deg pitch at the trot's step rate, with a 0.02 rad/s
    gyro bias learned in the first 3 s of standing still."""
    dt, g, bias = 0.004, 9.80665, 0.02          # 250 Hz, like the firmware
    stand, walk = 750, 2500                      # 3 s standing, 10 s turning
    w = 2 * math.pi / 0.36                       # rocking at one step per 0.36 s
    rows, truth = [], []
    for k in range(stand + walk):
        t = max(0.0, (k - stand) * dt)
        moving = k >= stand
        r, p = (math.radians(5) * math.sin(w * t), math.radians(3) * math.cos(w * t)) if moving else (0.0, 0.0)
        rd, pd = (math.radians(5) * w * math.cos(w * t), -math.radians(3) * w * math.sin(w * t)) if moving else (0, 0)
        yd = 0.5 if moving else 0.0
        # Euler (ZYX) rates -> body rates, gravity -> accelerometer.
        gx = rd - yd * math.sin(p)
        gy = pd * math.cos(r) + yd * math.sin(r) * math.cos(p)
        gz = -pd * math.sin(r) + yd * math.cos(r) * math.cos(p) + bias
        ax, ay, az = -g * math.sin(p), g * math.sin(r) * math.cos(p), g * math.cos(r) * math.cos(p)
        rows.append('{%.9ff,%.9ff,%.9ff,%.6ff,%.6ff,%.6ff,%d}' % (gx, gy, gz, ax, ay, az, not moving))
        truth.append(yd * t)
    est = [float(v) for v in compile_run(tmp_path, IMU_HARNESS % {
        'n': len(rows), 'samples': ','.join(rows), 'dt': dt})]
    err = abs(est[-1] - est[stand] - truth[-1])
    assert math.degrees(err) < 1.0, f'heading off by {math.degrees(err):.2f} deg after a {math.degrees(truth[-1]):.0f} deg turn'
