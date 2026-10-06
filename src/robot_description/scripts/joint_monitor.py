#!/usr/bin/env python3
"""Live gait monitor: per-joint commanded vs measured angle, speed, range of
motion and limit flags, plus IMU body motion. Optional CSV for plotting.

    ros2 run robot_description joint_monitor.py --ros-args \
        -p use_sim_time:=true -p csv_path:=/tmp/gait.csv

Measured values come from /joint_states, so this is a sim tool: the real
robot's MG995 servos report nothing back (only commanded angles exist).
Joint limits are read from the URDF on /robot_description, not hardcoded.
"""
import collections
import csv
import math
from typing import Deque, Dict, List, Optional, Tuple

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory
from urdf_parser_py.urdf import URDF

GROUPS = ('shoulder', 'leg', 'foot')   # URDF joint suffixes = shoulder / hip / knee
LABEL = {'shoulder': 'shoulder', 'leg': 'hip', 'foot': 'knee'}
LEGS = ('front_left', 'front_right', 'rear_left', 'rear_right')


def spread(values) -> float:
    """5-95 percentile range: peak-to-peak without single-sample outliers."""
    v = sorted(values)
    return v[int(0.95 * (len(v) - 1))] - v[int(0.05 * (len(v) - 1))] if v else float('nan')


class JointMonitor(Node):
    def __init__(self) -> None:
        super().__init__('joint_monitor')

        def param(name, default, desc):
            return self.declare_parameter(name, default, ParameterDescriptor(description=desc)).value

        self.window: float = param('window', 1.0, 'rolling window for peaks and ranges [s]')
        self.limit_margin: float = param('limit_margin', 0.087, 'flag angles closer than this to a limit [rad]')
        self.vel_frac: float = param('vel_frac', 0.9, 'flag speeds above this fraction of the URDF velocity limit')
        self.err_flag: float = param('err_flag', 0.26, 'flag tracking errors above this [rad]')
        csv_path: str = param('csv_path', '', 'write every joint_states sample here; empty = off')
        period: float = param('print_period', 0.5, 'table refresh period [s]')

        self.limits: Dict[str, Tuple[float, float, float]] = {}   # joint -> (lower, upper, velocity)
        self.cmd: Dict[str, float] = {}
        self.meas: Dict[str, Tuple[float, float]] = {}            # joint -> (position, velocity)
        self.hist: Dict[str, Deque[Tuple[float, float, float]]] = collections.defaultdict(collections.deque)
        self.imu: Deque[Tuple[float, float, float, float, float]] = collections.deque()  # t, roll, pitch, gyro_z, acc_z

        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'robot_description', self.on_urdf, latched)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10)
        self.create_subscription(JointTrajectory, 'leg_controller/joint_trajectory', self.on_cmd, 10)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)

        self.csv_file = open(csv_path, 'w', newline='') if csv_path else None
        self.csv: Optional[csv.writer] = None
        if self.csv_file:
            self.csv = csv.writer(self.csv_file)
            joints = [f'{leg}_{g}' for leg in LEGS for g in GROUPS]
            self.csv.writerow(['t'] + [f'{j}_{k}' for j in joints for k in ('cmd', 'pos', 'vel')]
                              + ['roll', 'pitch', 'gyro_z', 'acc_z'])
            self.get_logger().info(f'writing {csv_path}')
        self.create_timer(period, self.print_table)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_urdf(self, msg: String) -> None:
        for j in URDF.from_xml_string(msg.data).joints:
            if j.type == 'revolute' and j.limit is not None:
                self.limits[j.name] = (j.limit.lower, j.limit.upper, j.limit.velocity)

    def on_cmd(self, msg: JointTrajectory) -> None:
        if msg.points:
            self.cmd.update(zip(msg.joint_names, msg.points[0].positions))

    def on_joints(self, msg: JointState) -> None:
        t = self.now()
        vel = msg.velocity if len(msg.velocity) == len(msg.name) else [float('nan')] * len(msg.name)
        for name, pos, v in zip(msg.name, msg.position, vel):
            self.meas[name] = (pos, v)
            h = self.hist[name]
            h.append((t, pos, v))
            while h and t - h[0][0] > self.window:
                h.popleft()
        if self.csv:
            row = [f'{t:.3f}']
            for j in (f'{leg}_{g}' for leg in LEGS for g in GROUPS):
                pos, v = self.meas.get(j, (float('nan'), float('nan')))
                row += [f'{self.cmd.get(j, float("nan")):.4f}', f'{pos:.4f}', f'{v:.4f}']
            last = self.imu[-1][1:] if self.imu else (float('nan'),) * 4
            self.csv.writerow(row + [f'{x:.4f}' for x in last])

    def on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x ** 2 + q.y ** 2))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        t = self.now()
        self.imu.append((t, roll, pitch, msg.angular_velocity.z, msg.linear_acceleration.z))
        while self.imu and t - self.imu[0][0] > 2.0 * self.window:
            self.imu.popleft()

    def flags(self, name: str, pos: float, peak_v: float, err: float) -> str:
        out: List[str] = []
        lo, hi, vmax = self.limits.get(name, (-math.inf, math.inf, math.inf))
        if pos - lo < self.limit_margin or hi - pos < self.limit_margin:
            out.append('NEAR-LIMIT')
        if peak_v > self.vel_frac * vmax:
            out.append('FAST')
        if abs(err) > self.err_flag:
            out.append('LAG')
        return ' '.join(out)

    def print_table(self) -> None:
        if not self.meas:
            print('waiting for /joint_states ...', flush=True)
            return
        d = math.degrees
        lines = ['\033[2J\033[H'  # clear screen, cursor home
                 f'{"joint":20s} {"cmd":>7s} {"meas":>7s} {"err":>6s} {"vel":>6s} {"peak":>6s} {"range":>6s}  flags',
                 f'{"":20s} {"deg":>7s} {"deg":>7s} {"deg":>6s} {"r/s":>6s} {"r/s":>6s} {"deg":>6s}   (last {self.window:.1f} s)']
        for leg in LEGS:
            for g in GROUPS:
                name = f'{leg}_{g}'
                if name not in self.meas:
                    continue
                pos, v = self.meas[name]
                h = self.hist[name]
                peak = max((abs(x[2]) for x in h), default=float('nan'))
                rng = spread([x[1] for x in h])
                cmd = self.cmd.get(name, float('nan'))
                err = cmd - pos
                lines.append(f'{leg + " " + LABEL[g]:20s} {d(cmd):7.1f} {d(pos):7.1f} {d(err):6.1f} {v:6.2f} '
                             f'{peak:6.2f} {d(rng):6.1f}  {self.flags(name, pos, peak, err)}')
        if self.imu:
            _, roll, pitch, gz, _ = self.imu[-1]
            lines.append('')
            lines.append(f'IMU  roll {d(roll):+5.1f}  pitch {d(pitch):+5.1f} deg   yaw rate {gz:+5.2f} rad/s')
            lines.append(f'     last {2 * self.window:.0f} s p-p: roll {d(spread(x[1] for x in self.imu)):4.1f} deg  '
                         f'pitch {d(spread(x[2] for x in self.imu)):4.1f} deg  '
                         f'vertical accel {spread(x[4] for x in self.imu):4.1f} m/s^2 (bounce)')
        print('\n'.join(lines), flush=True)

    def destroy_node(self) -> None:
        if self.csv_file:
            self.csv_file.close()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JointMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
