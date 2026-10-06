#!/usr/bin/env python3
"""ROS 2 -> WiFi bridge for the real SpotMicro (firmware/robot_esp32).

The ESP32 runs the IK and CPG gait itself; this node only forwards body
velocity and mode:

    cmd_vel (geometry_msgs/Twist)  --+
    spot_mode (std_msgs/String:      +--> UDP "C,vx,vy,wz,mode" @ heartbeat_hz
               'stand' | 'walk')   --+

The ESP32 broadcasts "S,..." status lines; the first one tells us its IP
(unless esp32_ip is set), and each one is republished on spot_status.

Safety: the command is re-sent every heartbeat so the ESP32 watchdog stays
fed, but if cmd_vel itself goes quiet for cmd_vel_timeout (teleop crashed,
Wi-Fi hiccup on the PC side) the velocity sent drops to zero - otherwise the
heartbeat would keep a dead teleop's last "walk forward" alive forever.

Sim equivalent of the calibration check (step 3 in the sketch header): the
ESP32's `q` command prints an absolute joint angle; send the same value to
the sim with
    ros2 topic pub --once /leg_controller/joint_trajectory \
      trajectory_msgs/msg/JointTrajectory "{joint_names: [front_left_leg],
      points: [{positions: [<rad>], time_from_start: {sec: 1}}]}"
"""
import socket

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from std_msgs.msg import String

MODES = ('stand', 'walk')


class Esp32Bridge(Node):
    def __init__(self) -> None:
        super().__init__('esp32_bridge')

        def param(name, default, desc):
            return self.declare_parameter(name, default, ParameterDescriptor(description=desc)).value

        self.cmd_port: int = param('cmd_port', 5007, 'ESP32 UDP command port (CMD_PORT in sketch)')
        status_port: int = param('status_port', 5008, 'UDP port the ESP32 broadcasts status on')
        heartbeat_hz: float = param('heartbeat_hz', 10.0, 'command resend rate [Hz]; ESP32 watchdog is 0.5 s')
        self.cmd_vel_timeout: float = param('cmd_vel_timeout', 0.5, 'zero velocity if cmd_vel older than this [s]')
        self.status_timeout: float = param('status_timeout', 2.0, 'warn if no ESP32 status for this long [s]')
        self.max_vx: float = param('max_vx', 0.10, 'forward speed clamp [m/s] (firmware also clamps)')
        self.max_vy: float = param('max_vy', 0.10, 'lateral speed clamp [m/s]')
        self.max_wz: float = param('max_wz', 0.8, 'yaw rate clamp [rad/s]')
        fixed_ip: str = param('esp32_ip', '', 'ESP32 IP; empty = learn from status broadcast')

        self.esp32_ip: str | None = fixed_ip or None
        self.mode = 'stand'
        self.twist = Twist()
        self.last_twist_time = None
        self.last_status_time = None

        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx.bind(('', status_port))
        self.rx.setblocking(False)

        # Commands: reliable, keep only the newest.
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
        self.create_subscription(String, 'spot_mode', self.on_mode, 10)
        self.status_pub = self.create_publisher(String, 'spot_status', 10)

        self.create_timer(1.0 / heartbeat_hz, self.tick)
        self.get_logger().info(
            f'bridge up: waiting for ESP32 status on UDP {status_port}'
            + (f', sending to {self.esp32_ip}' if self.esp32_ip else ''))

    def on_cmd_vel(self, msg: Twist) -> None:
        self.twist = msg
        self.last_twist_time = self.get_clock().now()

    def on_mode(self, msg: String) -> None:
        mode = msg.data.strip().lower()
        if mode not in MODES:
            self.get_logger().warn(f"unknown mode '{msg.data}', expected one of {MODES}")
            return
        if mode != self.mode:
            self.get_logger().info(f'mode -> {mode}')
        self.mode = mode

    def poll_status(self) -> None:
        while True:
            try:
                data, (addr, _) = self.rx.recvfrom(256)
            except BlockingIOError:
                return
            line = data.decode(errors='replace').strip()
            if not line.startswith('S,'):
                continue
            if self.esp32_ip is None:
                self.esp32_ip = addr
                self.get_logger().info(f'found ESP32 at {addr}')
            self.last_status_time = self.get_clock().now()
            self.status_pub.publish(String(data=line))

    def tick(self) -> None:
        self.poll_status()
        now = self.get_clock().now()

        if self.last_status_time is None or \
                (now - self.last_status_time).nanoseconds * 1e-9 > self.status_timeout:
            self.get_logger().warn('no status from ESP32 (powered? same WiFi?)', throttle_duration_sec=5.0)
        if self.esp32_ip is None:
            return

        fresh = self.last_twist_time is not None and \
            (now - self.last_twist_time).nanoseconds * 1e-9 < self.cmd_vel_timeout
        vx = vy = wz = 0.0
        if fresh:
            vx = max(-self.max_vx, min(self.max_vx, self.twist.linear.x))
            vy = max(-self.max_vy, min(self.max_vy, self.twist.linear.y))
            wz = max(-self.max_wz, min(self.max_wz, self.twist.angular.z))

        msg = f'C,{vx:.3f},{vy:.3f},{wz:.3f},{self.mode}\n'
        try:
            self.tx.sendto(msg.encode(), (self.esp32_ip, self.cmd_port))
        except OSError as e:
            self.get_logger().warn(f'UDP send failed: {e}', throttle_duration_sec=5.0)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Esp32Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()  # Ctrl-C already shut the context down


if __name__ == '__main__':
    main()
