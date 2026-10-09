#!/usr/bin/env python3
"""Central Pattern Generator (CPG) gait controller.

Unlike a wall-clock-driven trot state machine (each leg computes its phase
independently as t / cycle_time), this uses coupled phase oscillators: each
leg has its own phase state that evolves from a base frequency PLUS a
coupling term pulling it toward the correct relative phase against every
other leg (Kuramoto-style sine coupling). The trot pattern - front_left and
rear_right together, front_right and rear_left together, the two pairs a
half-cycle apart - is encoded as target phase offsets that the coupling
dynamically enforces, rather than each leg reading a shared clock.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from rclpy.duration import Duration as RclpyDuration
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from rcl_interfaces.msg import ParameterDescriptor
from std_srvs.srv import SetBool
import math


class SpotMicroIK:
    """Analytic leg IK - robot leg geometry, unrelated to gait strategy."""

    def __init__(self, l_shoulder, l_upper, l_lower):
        self.L_SHOULDER = l_shoulder
        self.L_HIP = l_upper
        self.L_KNEE = l_lower
        # [shoulder, hip, knee]: geometric angle -> URDF joint angle. All
        # shoulder axes are body +x, so +q swings left feet in, right feet out
        # (checked against the URDF chain in test/test_cpg_ik.py).
        self.leg_signs = {
            'front_left':  [-1, -1,  1],
            'front_right': [ 1, -1,  1],
            'rear_left':   [-1, -1,  1],
            'rear_right':  [ 1, -1,  1]
        }

    def solve(self, x, y, z, leg_name):
        """Foot (x, y, z) in leg coordinates -> URDF joint angles
        [shoulder, hip, knee], or None if the foot is out of reach.
        Only valid for feet below the shoulder (z < 0): it uses |z|."""
        L = math.hypot(y, z)
        if L <= self.L_SHOULDER:
            return None
        D = math.sqrt(L**2 - self.L_SHOULDER**2)
        omega = math.atan2(y, abs(z)) - math.asin(self.L_SHOULDER / L)

        G = math.hypot(D, x)
        # Law of cosines: cosine of the interior knee angle. Outside [-1, 1]
        # the upper+lower links can't span G (too far or too close); clamping
        # it would silently lock the knee straight and miss the target.
        knee_cos = (G**2 - self.L_HIP**2 - self.L_KNEE**2) / (-2.0 * self.L_HIP * self.L_KNEE)
        if abs(knee_cos) > 1.0:
            return None
        phi = math.pi - math.acos(knee_cos)

        # Clamp only absorbs float noise: the triangle exists if knee_cos did.
        hip_cos = max(-1.0, min(1.0, (G**2 + self.L_HIP**2 - self.L_KNEE**2) / (2.0 * G * self.L_HIP)))
        theta = math.atan2(x, D) + math.acos(hip_cos)

        return [omega * self.leg_signs[leg_name][0],
                theta * self.leg_signs[leg_name][1],
                phi * self.leg_signs[leg_name][2]]

    def fk(self, q, leg_name):
        """Exact inverse of solve(): URDF joint angles [shoulder, hip, knee]
        -> foot (x, y, z) in the same leg coordinates."""
        s = self.leg_signs[leg_name]
        omega, theta, phi = q[0] * s[0], q[1] * s[1], q[2] * s[2]
        x = self.L_HIP * math.sin(theta) + self.L_KNEE * math.sin(theta - phi)
        D = self.L_HIP * math.cos(theta) + self.L_KNEE * math.cos(theta - phi)
        L = math.hypot(D, self.L_SHOULDER)
        a = omega + math.atan2(self.L_SHOULDER, D)
        return x, L * math.sin(a), -L * math.cos(a)


LEGS = ['front_left', 'front_right', 'rear_left', 'rear_right']

# URDF joint limits [rad] per [shoulder, hip, knee] (macro.xacro), the same
# as Q_LOWER/Q_UPPER in robot_esp32.ino.
JOINT_LIMITS = [(-0.548, 0.548), (-2.666, 1.548), (-0.1, 2.59)]

# Trot: diagonal pairs share phase, the two pairs are a half-cycle apart.
TROT_PHASE_OFFSET = {
    'front_left': 0.0,
    'rear_right': 0.0,
    'front_right': math.pi,
    'rear_left': math.pi,
}


class CPGWalkNode(Node):
    def __init__(self):
        super().__init__('cpg_walk_node')
        self.publisher_ = self.create_publisher(JointTrajectory, 'leg_controller/joint_trajectory', 1)
        self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)
        # Geometry/home/gait come from config/robot_geometry.yaml, which must
        # match firmware/robot_esp32/spot_gait.h so sim and real walk alike.
        p = {name: self.declare_parameter(name, default, ParameterDescriptor(description=desc)).value
             for name, default, desc in [
                 ('l_shoulder', 0.052, 'shoulder axis -> hip plane lateral offset [m]'),
                 ('l_upper', 0.120, 'hip axis -> knee axis [m]'),
                 ('l_lower', 0.115, 'knee axis -> foot contact [m]'),
                 ('home_hip_front', -0.8418, 'front hip joint angle at home [rad]'),
                 ('home_knee_front', 1.5128, 'front knee joint angle at home [rad]'),
                 ('home_hip_rear', -0.8418, 'rear hip joint angle at home [rad]'),
                 ('home_knee_rear', 1.5128, 'rear knee joint angle at home [rad]'),
                 ('home_shoulder_in', 0.0, 'shoulder angle at home, + = feet toward the body centreline [rad]'),
                 ('cycle_time', 0.72, 'trot cycle period [s]'),
                 ('duty_factor', 0.65, 'fraction of the cycle each foot is on the ground, 0.5..0.95; '
                                       '> 0.5 gives an all-four-feet phase between the diagonal swings'),
                 ('lift_height', 0.025, 'swing foot clearance [m]'),
                 ('coupling_gain', 2.0, 'CPG phase coupling strength [1/s]'),
                 ('hip_x', 0.093, 'shoulder joint distance from body centre, fore-aft [m] (URDF shiftx)'),
                 ('hip_y', 0.036, 'shoulder joint distance from body centre, sideways [m] (URDF shifty)'),
                 # Same names/defaults as esp32_bridge.py so sim and real stop and clamp alike.
                 ('cmd_vel_timeout', 0.5, 'stop if cmd_vel older than this [s]'),
                 ('max_vx', 0.10, 'forward speed clamp [m/s]; front legs lose reach ~0.2'),
                 ('max_vy', 0.10, 'lateral speed clamp [m/s]'),
                 ('max_wz', 0.8, 'yaw rate clamp [rad/s]'),
                 ('cmd_filter_tau', 0.2, 'cmd_vel low-pass time constant [s]'),
                 ('idle_threshold', 0.01, 'filtered speed below which the gait winds down [m/s, rad/s]'),
                 ('amp_ramp_time', 0.25, 'stride/lift fade in/out time on start/stop [s]'),
                 ('traj_time_from_start', 0.06, 'JTC point time_from_start [s]'),
                 ('heading_hold', True, 'PID-track the commanded heading while walking: holds it at '
                                        'wz = 0, turns the commanded angle otherwise (needs imu)'),
                 ('heading_kp', 3.0, 'heading hold P gain [(rad/s)/rad]'),
                 ('heading_ki', 0.5, 'heading hold I gain [(rad/s)/(rad s)]'),
                 ('heading_kd', 0.1, 'heading hold D gain on the yaw-rate error [s]'),
                 ('heading_max_err', 0.3, 'largest heading error the hold acts on [rad]'),
                 ('imu_timeout', 0.5, 'heading hold off if no imu message for this long [s]'),
                 # Sit (service `sit`, std_srvs/SetBool): read on every call, so
                 # `ros2 param set` takes effect on the next sit. Same geometry and
                 # defaults as SIT_* in robot_esp32.ino.
                 ('sit_pitch', 0.698, 'sit: body nose-up angle [rad] (0..45 deg)'),
                 ('sit_rear_knee', 2.356, 'sit: rear knee joint angle [rad]; rear lower legs end almost flat'),
                 ('sit_knee_lift', 0.015, 'sit: rear knee axis above the floor [m], keeps the knee housing off it'),
                 ('sit_time', 2.0, 'stand <-> sit blend time [s]'),
             ]}
        if not 0.5 <= p['duty_factor'] <= 0.95:
            raise ValueError(f"duty_factor {p['duty_factor']} outside 0.5..0.95: below 0.5 both "
                             'diagonal pairs would be in the air at once')
        self.duty_factor = p['duty_factor']
        self.cmd_vel_timeout = p['cmd_vel_timeout']
        self.max_vx, self.max_vy, self.max_wz = p['max_vx'], p['max_vy'], p['max_wz']
        self.cmd_filter_tau = p['cmd_filter_tau']
        self.idle_threshold = p['idle_threshold']
        self.amp_ramp_time = p['amp_ramp_time']
        self.traj_time = RclpyDuration(seconds=p['traj_time_from_start']).to_msg()
        self.heading_hold = p['heading_hold']
        self.kp, self.ki, self.kd = p['heading_kp'], p['heading_ki'], p['heading_kd']
        self.max_heading_err = p['heading_max_err']
        self.imu_timeout = p['imu_timeout']
        self.ik = SpotMicroIK(p['l_shoulder'], p['l_upper'], p['l_lower'])
        self.hip_x = p['hip_x']

        self.joint_names = [
            'front_left_shoulder', 'front_left_leg', 'front_left_foot',
            'front_right_shoulder', 'front_right_leg', 'front_right_foot',
            'rear_left_shoulder', 'rear_left_leg', 'rear_left_foot',
            'rear_right_shoulder', 'rear_right_leg', 'rear_right_foot'
        ]

        # --- Gait shape ---
        # Neutral foot per leg = FK of the home pose, so standing still
        # commands exactly the home joint angles (crouched stance; see yaml).
        self.neutral = {}
        for leg in LEGS:
            end = 'front' if leg.startswith('front') else 'rear'
            # URDF shoulder +q swings left feet in, right feet out.
            shoulder = p['home_shoulder_in'] * (1.0 if 'left' in leg else -1.0)
            self.neutral[leg] = self.ik.fk([shoulder, p[f'home_hip_{end}'], p[f'home_knee_{end}']], leg)
        # Neutral foot in base_link relative to the body centre (for turning):
        # IK x points rear, IK y points outward from the shoulder axis.
        self.foot_base = {}
        for leg in LEGS:
            nx, ny, _ = self.neutral[leg]
            fore = 1.0 if leg.startswith('front') else -1.0
            side = 1.0 if 'left' in leg else -1.0
            self.foot_base[leg] = (fore * p['hip_x'] - nx, side * (p['hip_y'] + ny))
        self.cycle_time = p['cycle_time']
        self.lift_height = p['lift_height']

        # --- CPG oscillator state ---
        self.phase = dict(TROT_PHASE_OFFSET)     # current phase per leg (rad)
        self.coupling_gain = p['coupling_gain']   # how hard legs pull each other into sync
        self.last_loop_time = None

        self.target_vx = 0.0
        self.target_vy = 0.0
        self.target_wz = 0.0
        self.cur_vx = 0.0
        self.cur_vy = 0.0
        self.cur_wz = 0.0
        self.last_cmd_time = None
        # 0..1 scale on stride and lift: fades the gait in/out so stopping
        # lowers a mid-swing foot over amp_ramp_time instead of in one tick.
        self.gait_amp = 0.0
        # Last commanded angles; a leg whose IK fails holds these.
        self.home_positions = [a for leg in LEGS for a in self.ik.solve(*self.neutral[leg], leg)]
        self.last_positions = list(self.home_positions)

        # --- Sit ---
        # While not None the gait is off and the joints blend between two poses:
        # {'from', 'to': 12 angles, 't0', 'duration': s, 'to_stand': bool}.
        self.pose = None
        self.create_service(SetBool, 'sit', self.sit_callback)

        # --- Heading hold ---
        # Heading = integrated gyro yaw rate, not the IMU orientation: the real
        # robot's MPU6050 has no magnetometer, so this is what it can do too.
        self.gyro_z = 0.0          # bias-corrected yaw rate [rad/s], + = turning left
        self.gyro_bias = 0.0       # estimated while standing still
        self.gyro_bias_n = 0       # standing samples averaged so far
        self.heading = 0.0         # [rad], relative to wherever it started
        self.heading_ref = None    # set when a straight walk starts
        self.heading_i = 0.0
        self.last_imu_time = None
        self.last_imu_stamp = None
        self.create_subscription(Imu, 'imu', self.imu_callback, qos_profile_sensor_data)

        self.timer = self.create_timer(0.02, self.control_loop)  # 50Hz: smoother oscillator integration

    def imu_callback(self, msg):
        self.last_imu_time = self.get_clock().now()  # arrival: only for the timeout check
        # Integrate over the SENSOR's sample spacing (header stamps), not the
        # arrival spacing: messages arrive in bursts, and arrival-time dt
        # under-counts rotation (sim: an uncorrected 3 deg creep in 15 s).
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.last_imu_stamp is None else stamp - self.last_imu_stamp
        dt = min(max(dt, 0.0), 0.1)  # stamps jump back on a sim reset; gaps on a stall
        self.last_imu_stamp = stamp
        # Yaw rate of the heading, not of the tilted body z axis: the trot rocks
        # roll and pitch together, and integrating plain gyro z then misses
        # 1-2 deg per 15 s (coning). Euler kinematics:
        #   psi_dot = (sin(roll) * w_y + cos(roll) * w_z) / cos(pitch)
        # Roll/pitch come from the IMU orientation (sim) - on the real MPU6050
        # they come from gravity (DMP or complementary filter); only the yaw
        # part of the orientation is unobservable without a magnetometer.
        w = msg.angular_velocity
        if msg.orientation_covariance[0] == -1.0:  # no orientation: plain gyro z
            raw = w.z
        else:
            o = msg.orientation
            roll = math.atan2(2 * (o.w * o.x + o.y * o.z), 1 - 2 * (o.x ** 2 + o.y ** 2))
            pitch = math.asin(max(-1.0, min(1.0, 2 * (o.w * o.y - o.z * o.x))))
            raw = (math.sin(roll) * w.y + math.cos(roll) * w.z) / math.cos(pitch)
        if self.gait_amp == 0.0:
            # Standing still: the true yaw rate is ~0, so the reading is bias.
            # Plain mean of all standing samples at first (converges in ~1 s),
            # then a slow ~2 s average so a bump doesn't corrupt it
            # (ImuEstimator in spot_gait.h does the same).
            self.gyro_bias_n += 1
            self.gyro_bias += (raw - self.gyro_bias) * max(1.0 / self.gyro_bias_n, min(1.0, dt / 2.0))
        self.gyro_z = raw - self.gyro_bias
        self.heading += self.gyro_z * dt

    def heading_correction(self, now, dt):
        """PID yaw-rate correction that keeps the heading on a target that
        advances at the commanded turn rate: with wz = 0 it holds the heading,
        while turning it makes the robot turn exactly the commanded angle even
        if its feet slip. Same logic as HeadingHold in spot_gait.h."""
        imu_ok = self.last_imu_time is not None and \
            (now - self.last_imu_time).nanoseconds * 1e-9 < self.imu_timeout
        walking = self.gait_amp > 0.0
        if not (self.heading_hold and imu_ok and walking):
            if self.heading_hold and walking and not imu_ok:
                self.get_logger().warn('no imu data, heading hold off', throttle_duration_sec=5.0)
            self.heading_ref = None
            return 0.0
        cmd_wz = self.cur_wz * self.gait_amp  # the turn rate the feet are actually given
        if self.heading_ref is None:  # walk just started: target = where it points now
            self.heading_ref, self.heading_i = self.heading, 0.0
        else:  # advancing on the start tick too would leave it one tick ahead for good
            self.heading_ref += cmd_wz * dt
        err = math.atan2(math.sin(self.heading_ref - self.heading), math.cos(self.heading_ref - self.heading))
        # Cap how far the target may lead: a stuck or lifted robot must not
        # wind up a large error and lurch around when it gets free.
        err = max(-self.max_heading_err, min(self.max_heading_err, err))
        self.heading_ref = self.heading + err
        # Anti-windup: the I term alone never asks for more than max_wz.
        i_max = self.max_wz / self.ki if self.ki > 0.0 else 0.0
        self.heading_i = max(-i_max, min(i_max, self.heading_i + err * dt))
        # D on the rate error (commanded minus measured yaw rate) = d(err)/dt,
        # taken from the gyro instead of differentiating err: no kick on reset.
        wz = self.kp * err + self.ki * self.heading_i + self.kd * (cmd_wz - self.gyro_z)
        return max(-self.max_wz, min(self.max_wz, wz))

    def sit_positions(self):
        """Dog sit, the same geometry as computeSitQ() in robot_esp32.ino: body
        pitched nose-up by sit_pitch about its centre (which keeps its standing
        fore-aft place), rear knees folded to sit_rear_knee with the knee axis
        sit_knee_lift above the floor (rear feet slide forward under the body),
        front feet where they stand. None if a leg can't reach or a joint
        leaves its URDF limits."""
        pitch = self.get_parameter('sit_pitch').value
        knee = self.get_parameter('sit_rear_knee').value
        lift = self.get_parameter('sit_knee_lift').value
        a, l1, l2 = self.hip_x, self.ik.L_HIP, self.ik.L_KNEE
        if not 0.0 <= pitch <= math.radians(45.0) or not 0.0 <= lift < l2:
            return None
        beta = math.asin(lift / l2)             # rear lower leg below horizontal, foot toward the head
        alpha = knee - math.pi / 2 + beta        # rear upper leg from vertical, knee toward the rear
        if alpha < 0.0:
            return None
        centre_z = l1 * math.cos(alpha) + lift + a * math.sin(pitch)  # above the floor
        c, s = math.cos(pitch), math.sin(pitch)
        positions = []
        for leg in LEGS:
            x, y, _ = self.neutral[leg]          # standing foot, IK frame (x = rear)
            fore = 1.0 if leg.startswith('front') else -1.0
            hip_x, hip_z = fore * a * c, centre_z + fore * a * s       # world, floor at z = 0
            foot_x = fore * a - x if fore > 0 else hip_x - l1 * math.sin(alpha) + l2 * math.cos(beta)
            dx, dz = foot_x - hip_x, -hip_z
            q = self.ik.solve(-(c * dx + s * dz), y, -s * dx + c * dz, leg)  # world -> pitched body
            if q is None:
                return None
            positions.extend(q)
        if any(not JOINT_LIMITS[i % 3][0] <= v <= JOINT_LIMITS[i % 3][1] for i, v in enumerate(positions)):
            return None
        return positions

    def start_pose(self, target, to_stand):
        self.pose = {'from': list(self.last_positions), 'to': target, 'to_stand': to_stand,
                     't0': self.get_clock().now().nanoseconds / 1e9,
                     'duration': max(0.1, self.get_parameter('sit_time').value)}

    def sit_callback(self, request, response):
        if request.data:
            if self.pose is None and self.gait_amp > 0.0:
                response.success, response.message = False, 'walking: send cmd_vel 0, wait, then sit'
                return response
            target = self.sit_positions()
            if target is None:
                response.success = False
                response.message = 'sit pose out of reach or outside the joint limits: check the sit_* parameters'
                return response
            self.start_pose(target, to_stand=False)
            response.success, response.message = True, 'sitting'
        elif self.pose is None:
            response.success, response.message = True, 'already standing'
        else:
            self.start_pose(self.home_positions, to_stand=True)
            response.success, response.message = True, 'standing up'
        self.get_logger().info(response.message)
        return response

    def pose_positions(self, t):
        s = min(1.0, max(0.0, (t - self.pose['t0']) / self.pose['duration']))
        e = s * s * (3.0 - 2.0 * s)  # smoothstep: starts and ends at zero speed
        positions = [a + (b - a) * e for a, b in zip(self.pose['from'], self.pose['to'])]
        if s >= 1.0 and self.pose['to_stand']:
            self.pose = None  # back in the stance: the gait takes over
            self.get_logger().info('standing')
        return positions

    def cmd_vel_callback(self, msg):
        if self.pose is not None:
            self.get_logger().warn('sitting: cmd_vel ignored, call sit false first', throttle_duration_sec=2.0)
            return
        self.target_vx = max(-self.max_vx, min(self.max_vx, msg.linear.x))
        self.target_vy = max(-self.max_vy, min(self.max_vy, msg.linear.y))
        self.target_wz = max(-self.max_wz, min(self.max_wz, msg.angular.z))
        self.last_cmd_time = self.get_clock().now()

    def step_oscillators(self, dt, omega):
        """Synchronous Kuramoto-style update: every leg's next phase is
        computed from the CURRENT phases of all legs (not updated one at a
        time), so there's no order-dependent bias between legs.
        """
        new_phase = {}
        for leg in LEGS:
            d_theta = omega
            for other in LEGS:
                if other == leg:
                    continue
                target_diff = TROT_PHASE_OFFSET[other] - TROT_PHASE_OFFSET[leg]
                d_theta += (self.coupling_gain / (len(LEGS) - 1)) * math.sin(
                    self.phase[other] - self.phase[leg] - target_diff)
            new_phase[leg] = (self.phase[leg] + d_theta * dt) % (2 * math.pi)
        self.phase = new_phase

    def foot_target(self, leg, wz):
        """Foot position in the leg's IK frame for its current phase.

        Phase 0 .. (1 - duty_factor) of the cycle is swing, the rest stance
        (design after mike4192/spotMicro's trot). A stance foot stays fixed
        on the ground: relative to the body it moves at -(v + w x r), which
        sets the stride (v * stance time) and makes turning rotate every foot
        about the body centre.
        """
        amp = self.gait_amp
        vx, vy, wz = self.cur_vx * amp, self.cur_vy * amp, wz * amp
        px, py = self.foot_base[leg]
        # Foot velocity relative to the body while planted, base_link (REP 103).
        fvx, fvy = -vx + wz * py, -vy - wz * px
        t_stance = self.duty_factor * self.cycle_time
        t_swing = self.cycle_time - t_stance

        u = self.phase[leg] / (2.0 * math.pi)
        if u < 1.0 - self.duty_factor:  # swing: from stance end back to stance start
            s = u / (1.0 - self.duty_factor)
            # Cubic Hermite with end tangents = the stance velocity: the foot
            # leaves and meets the ground at ground speed, no scuffing at the
            # handover (the speed jump there made a linear stance slip before).
            h00, h01 = 2 * s ** 3 - 3 * s ** 2 + 1, -2 * s ** 3 + 3 * s ** 2
            h1 = (s ** 3 - 2 * s ** 2 + s + s ** 3 - s ** 2) * t_swing  # h10 + h11, equal tangents
            end, start = t_stance / 2.0, -t_stance / 2.0
            dx = (h00 * end + h01 * start) * fvx + h1 * fvx
            dy = (h00 * end + h01 * start) * fvy + h1 * fvy
            # sin^2: zero vertical foot speed at lift-off and touch-down.
            dz = self.lift_height * amp * math.sin(math.pi * s) ** 2
        else:  # stance: centred on the neutral position, linear in time
            t = ((u - (1.0 - self.duty_factor)) / self.duty_factor - 0.5) * t_stance
            dx, dy, dz = fvx * t, fvy * t, 0.0

        # base_link -> IK frame: IK x = rear (-x), IK y = outward (+y left, -y right).
        nx, ny, nz = self.neutral[leg]
        return nx - dx, ny + (dy if 'left' in leg else -dy), nz + dz

    def control_loop(self):
        if self.publisher_.get_subscription_count() == 0:
            return

        now = self.get_clock().now()
        current_time = now.nanoseconds / 1e9
        dt = 0.0 if self.last_loop_time is None else current_time - self.last_loop_time
        dt = min(dt, 0.1)  # guard against a stalled tick injecting a large phase jump
        self.last_loop_time = current_time

        if self.pose is not None:  # sitting or blending: the gait is off
            self.last_positions = self.pose_positions(current_time)
            self.publish(self.last_positions)
            return

        # Watchdog: a dead teleop must not leave the last command latched.
        if self.last_cmd_time is not None and \
                (now - self.last_cmd_time).nanoseconds * 1e-9 > self.cmd_vel_timeout:
            if self.target_vx or self.target_vy or self.target_wz:
                self.get_logger().warn('cmd_vel stale, stopping')
            self.target_vx = self.target_vy = self.target_wz = 0.0

        # First-order low-pass on elapsed time, so it doesn't depend on tick rate.
        alpha = min(1.0, dt / self.cmd_filter_tau)
        self.cur_vx += (self.target_vx - self.cur_vx) * alpha
        self.cur_vy += (self.target_vy - self.cur_vy) * alpha
        self.cur_wz += (self.target_wz - self.cur_wz) * alpha

        moving = max(abs(self.cur_vx), abs(self.cur_vy), abs(self.cur_wz)) >= self.idle_threshold
        ramp = dt / self.amp_ramp_time
        self.gait_amp = min(1.0, self.gait_amp + ramp) if moving else max(0.0, self.gait_amp - ramp)

        # At gait_amp == 0 the oscillators freeze and foot_target() returns
        # the neutral stance, so the legs stay planted instead of idling
        # through swing.
        if self.gait_amp > 0.0:
            self.step_oscillators(dt, 2 * math.pi / self.cycle_time)
        # The correction bypasses the cmd_vel low-pass: that filter's lag
        # would sit inside the feedback loop and make it oscillate.
        wz = self.cur_wz - self.heading_correction(now, dt)
        positions = []
        for i, leg in enumerate(LEGS):
            q = self.ik.solve(*self.foot_target(leg, wz), leg)
            if q is None:
                self.get_logger().warn(f'{leg} foot target out of reach, holding',
                                       throttle_duration_sec=1.0)
                q = self.last_positions[3 * i:3 * i + 3]
            positions.extend(q)
        self.last_positions = positions
        self.publish(positions)

    def publish(self, positions):
        msg = JointTrajectory()
        msg.joint_names = self.joint_names
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0
        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start = self.traj_time
        msg.points.append(point)
        self.publisher_.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CPGWalkNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()  # Ctrl-C already shut the context down


if __name__ == '__main__':
    main()
