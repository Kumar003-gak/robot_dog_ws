// spot_gait.h -- leg IK + CPG trot gait for SpotMicro.
//
// Line-for-line port of scripts/cpg_walk.py (SpotMicroIK.solve and the CPG
// in CPGWalkNode) so the ESP32 walks exactly like the Gazebo sim for the same
// /cmd_vel. Pure C++ (no Arduino headers) so it also compiles on the PC for
// the IK parity check against the Python version.
//
// KEEP IN SYNC WITH config/robot_geometry.yaml (same names, same values).
//
// Conventions (same as the sim):
//   Foot position per leg (IK frame): x toward the robot's REAR, y outward
//   from the shoulder axis, z up [m].
//   Joint angles q: URDF joint angles [rad], order per leg
//   {shoulder, leg (hip), foot (knee)}, legs ordered FL, FR, RL, RR --
//   i.e. exactly the 12 values leg_controller receives in the sim.
#pragma once
#include <math.h>

namespace spot {

// ---- Geometry (URDF = real robot) --------------------------------------------
constexpr float GEOM_L_SHOULDER = 0.052f;  // shoulder axis -> hip plane, lateral
constexpr float GEOM_L_UPPER    = 0.120f;  // hip axis -> knee axis
constexpr float GEOM_L_LOWER    = 0.115f;  // knee axis -> foot contact

// ---- Gait shape (sim sweeps, see robot_geometry.yaml) --------------------------
constexpr float GAIT_CYCLE_TIME    = 0.72f;  // s
constexpr float GAIT_DUTY_FACTOR   = 0.65f;  // fraction of the cycle each foot is down
constexpr float GAIT_LIFT_HEIGHT   = 0.025f; // m
constexpr float GAIT_COUPLING_GAIN = 2.0f;   // 1/s
constexpr float GAIT_HIP_X         = 0.093f; // shoulder joint from body centre, fore-aft [m]
constexpr float GAIT_HIP_Y         = 0.036f; // ... sideways [m]
constexpr float GAIT_CMD_TAU       = 0.2f;   // s, velocity command low-pass
constexpr float GAIT_IDLE_VEL      = 0.01f;  // below this on all axes: wind the gait down
constexpr float GAIT_AMP_RAMP      = 0.25f;  // s, stride/lift fade in/out on start/stop

// ---- Heading hold (heading_* in robot_geometry.yaml) ---------------------------
constexpr float HOLD_KP      = 3.0f;   // (rad/s) per rad
constexpr float HOLD_KI      = 0.5f;   // (rad/s) per rad*s
constexpr float HOLD_KD      = 0.1f;   // s, on the yaw-rate error
constexpr float HOLD_MAX_ERR = 0.3f;   // rad, the target never leads the heading by more
constexpr float HOLD_MAX_WZ  = 0.8f;   // rad/s, correction clamp (= max_wz)
constexpr float IMU_TILT_TAU = 0.5f;   // s, complementary filter: gyro short-term, gravity long-term
constexpr float IMU_BIAS_TAU = 2.0f;   // s, gyro bias average while standing

enum Leg { FL = 0, FR = 1, RL = 2, RR = 3, NUM_LEGS = 4 };
constexpr int NUM_JOINTS = 12;
enum LegJoint { SHOULDER = 0, HIP = 1, KNEE = 2 };

// cpg_walk.py leg_signs: maps the geometric solution onto each URDF joint.
// Shoulder column flipped to match the URDF (+q: left feet in, right feet out);
// re-verify shoulder DIR on the robot (calibration step 3) before walking.
constexpr int LEG_SIGNS[NUM_LEGS][3] = {
  {-1, -1, 1},   // FL
  { 1, -1, 1},   // FR
  {-1, -1, 1},   // RL
  { 1, -1, 1},   // RR
};

// Trot: FL+RR together, FR+RL half a cycle later.
constexpr float TROT_PHASE_OFFSET[NUM_LEGS] = {0.0f, (float)M_PI, (float)M_PI, 0.0f};

inline bool isLeft(int leg) { return leg == FL || leg == RL; }

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Analytic leg IK. Returns false (and leaves q untouched, so the caller keeps
// the last valid command) if the point is unreachable. Only valid for feet
// below the shoulder (z < 0): it uses |z|.
inline bool solveLeg(float x, float y, float z, int leg, float q[3]) {
  float L = sqrtf(y * y + z * z);
  if (L <= GEOM_L_SHOULDER) return false;
  float D = sqrtf(L * L - GEOM_L_SHOULDER * GEOM_L_SHOULDER);
  float omega = atan2f(y, fabsf(z)) - asinf(GEOM_L_SHOULDER / L);

  float G = sqrtf(D * D + x * x);
  if (G < 1e-6f) return false;
  // Law of cosines; outside [-1, 1] the links can't span G. Clamping would
  // silently lock the knee straight and miss the target.
  float knee_cos = (G * G - GEOM_L_UPPER * GEOM_L_UPPER - GEOM_L_LOWER * GEOM_L_LOWER) /
                   (-2.0f * GEOM_L_UPPER * GEOM_L_LOWER);
  if (fabsf(knee_cos) > 1.0f) return false;
  float phi = (float)M_PI - acosf(knee_cos);

  float hip_cos = clampf((G * G + GEOM_L_UPPER * GEOM_L_UPPER - GEOM_L_LOWER * GEOM_L_LOWER) /
                             (2.0f * G * GEOM_L_UPPER), -1.0f, 1.0f);
  float theta = atan2f(x, D) + acosf(hip_cos);

  q[SHOULDER] = omega * LEG_SIGNS[leg][0];
  q[HIP]      = theta * LEG_SIGNS[leg][1];
  q[KNEE]     = phi * LEG_SIGNS[leg][2];
  return true;
}

// Forward kinematics, exact inverse of solveLeg(): URDF joint angles of one
// leg -> foot position in the same leg coordinates.
inline void fkLeg(const float q[3], int leg, float& x, float& y, float& z) {
  float omega = q[SHOULDER] * LEG_SIGNS[leg][0];
  float theta = q[HIP] * LEG_SIGNS[leg][1];
  float phi   = q[KNEE] * LEG_SIGNS[leg][2];
  x = GEOM_L_UPPER * sinf(theta) + GEOM_L_LOWER * sinf(theta - phi);
  float D = GEOM_L_UPPER * cosf(theta) + GEOM_L_LOWER * cosf(theta - phi);
  float L = sqrtf(D * D + GEOM_L_SHOULDER * GEOM_L_SHOULDER);
  float a = omega + atan2f(GEOM_L_SHOULDER, D);
  y = L * sinf(a);
  z = -L * cosf(a);
}

// Heading from a 6-axis IMU without a magnetometer (MPU6050): roll/pitch from
// a complementary filter (gyro, pulled toward the gravity direction), yaw
// rate tilt-compensated with Euler kinematics, heading = its integral. The
// sim takes roll/pitch from Gazebo's IMU orientation; the rest is identical
// (cpg_walk.py imu_callback). Axes: x forward, y left, z up (REP 103).
class ImuEstimator {
 public:
  // gyro [rad/s], accel [m/s^2, +z up when level], dt [s]; standing = the
  // robot is not walking, so the true yaw rate is ~0 and the reading is bias.
  void update(float gx, float gy, float gz, float ax, float ay, float az, float dt, bool standing) {
    float roll_acc = atan2f(ay, az);
    float pitch_acc = atan2f(-ax, sqrtf(ay * ay + az * az));
    if (!init_) { roll_ = roll_acc; pitch_ = pitch_acc; init_ = true; }
    float sr = sinf(roll_), cr = cosf(roll_), cp = cosf(pitch_), tp = tanf(pitch_);
    float roll_dot = gx + (sr * gy + cr * gz) * tp;
    float pitch_dot = cr * gy - sr * gz;
    float yaw_dot = (sr * gy + cr * gz) / cp;
    float a = IMU_TILT_TAU / (IMU_TILT_TAU + dt);
    roll_ = a * (roll_ + roll_dot * dt) + (1.0f - a) * roll_acc;
    pitch_ = a * (pitch_ + pitch_dot * dt) + (1.0f - a) * pitch_acc;
    if (standing) {
      // Plain mean of all standing samples at first (converges in ~1 s after
      // power-on), then a slow average that follows temperature drift.
      bias_n_ += 1.0f;
      bias_ += (yaw_dot - bias_) * fmaxf(1.0f / bias_n_, fminf(1.0f, dt / IMU_BIAS_TAU));
    }
    yaw_rate_ = yaw_dot - bias_;
    heading_ += yaw_rate_ * dt;
  }
  float heading() const { return heading_; }     // rad, relative to power-on
  float yawRate() const { return yaw_rate_; }    // rad/s, bias-corrected, + = turning left
  float roll() const { return roll_; }
  float pitch() const { return pitch_; }
  float bias() const { return bias_; }

 private:
  bool init_ = false;
  float roll_ = 0, pitch_ = 0, heading_ = 0, yaw_rate_ = 0, bias_ = 0, bias_n_ = 0;
};

// What the gait needs from the IMU each tick.
struct ImuState {
  bool ok;         // fresh data from a working IMU
  float heading;   // rad
  float yaw_rate;  // rad/s
};

// PID that keeps the heading on a target advancing at the commanded turn
// rate: wz = 0 holds the heading, a turn command turns exactly that far even
// when the feet slip. Line-for-line CPGWalkNode.heading_correction().
class HeadingHold {
 public:
  float update(bool enabled, float heading, float yaw_rate, float cmd_wz, float dt) {
    if (!enabled) { active_ = false; return 0.0f; }
    if (!active_) { ref_ = heading; integ_ = 0.0f; active_ = true; }  // start: target = now
    else ref_ += cmd_wz * dt;
    float err = atan2f(sinf(ref_ - heading), cosf(ref_ - heading));
    err = clampf(err, -HOLD_MAX_ERR, HOLD_MAX_ERR);  // stuck robot: no wind-up, no lurch
    ref_ = heading + err;
    float i_max = HOLD_KI > 0.0f ? HOLD_MAX_WZ / HOLD_KI : 0.0f;
    integ_ = clampf(integ_ + err * dt, -i_max, i_max);
    float wz = HOLD_KP * err + HOLD_KI * integ_ + HOLD_KD * (cmd_wz - yaw_rate);
    return clampf(wz, -HOLD_MAX_WZ, HOLD_MAX_WZ);
  }

 private:
  bool active_ = false;
  float ref_ = 0, integ_ = 0;
};

// Coupled-oscillator trot gait (CPGWalkNode.control_loop). Call at 50 Hz.
class Gait {
 public:
  Gait() { for (int i = 0; i < NUM_LEGS; i++) phase_[i] = TROT_PHASE_OFFSET[i]; }

  // Neutral foot per leg = FK of the home pose, so standing still commands
  // exactly homeQ (= the HOME_US pulses on the real robot).
  void setHome(const float homeQ[NUM_JOINTS]) {
    for (int leg = 0; leg < NUM_LEGS; leg++) {
      fkLeg(&homeQ[leg * 3], leg, nx_[leg], ny_[leg], nz_[leg]);
      // Neutral foot in body coordinates (REP 103) for turning.
      float fore = (leg == FL || leg == FR) ? 1.0f : -1.0f;
      float side = isLeft(leg) ? 1.0f : -1.0f;
      px_[leg] = fore * GAIT_HIP_X - nx_[leg];
      py_[leg] = side * (GAIT_HIP_Y + ny_[leg]);
    }
  }

  // Target body velocity in, 12 URDF joint angles out. Joints of a leg whose
  // foot target is unreachable keep their previous value in q. imu == nullptr
  // (or !imu->ok): no heading hold, turning is open-loop.
  void step(float dt, float target_vx, float target_vy, float target_wz, float q[NUM_JOINTS],
            const ImuState* imu = nullptr) {
    dt = fminf(dt, 0.1f);  // a stalled tick must not inject a large phase jump
    float alpha = fminf(1.0f, dt / GAIT_CMD_TAU);  // on elapsed time, not per tick
    vx_ += (target_vx - vx_) * alpha;
    vy_ += (target_vy - vy_) * alpha;
    wz_ += (target_wz - wz_) * alpha;

    // Fade stride and lift in/out so stopping lowers a mid-swing foot over
    // GAIT_AMP_RAMP instead of in one tick.
    bool moving = fmaxf(fabsf(vx_), fmaxf(fabsf(vy_), fabsf(wz_))) >= GAIT_IDLE_VEL;
    float ramp = dt / GAIT_AMP_RAMP;
    amp_ = moving ? fminf(1.0f, amp_ + ramp) : fmaxf(0.0f, amp_ - ramp);

    // At amp 0 the oscillators freeze and footTarget() returns the home stance.
    if (amp_ > 0.0f) stepOscillators(dt, 2.0f * (float)M_PI / GAIT_CYCLE_TIME);
    // The correction bypasses the command low-pass: that filter's lag would
    // sit inside the feedback loop and make it oscillate.
    bool hold = imu != nullptr && imu->ok && amp_ > 0.0f;
    wz_corr_ = hold_.update(hold, hold ? imu->heading : 0.0f, hold ? imu->yaw_rate : 0.0f,
                            wz_ * amp_, dt);
    for (int leg = 0; leg < NUM_LEGS; leg++) {
      float x, y, z;
      footTarget(leg, x, y, z);
      solveLeg(x, y, z, leg, &q[leg * 3]);
    }
  }

  bool idle() const { return amp_ == 0.0f; }

 private:
  // Synchronous Kuramoto update: every leg's next phase is computed from the
  // CURRENT phases of all legs, so leg update order introduces no bias.
  void stepOscillators(float dt, float omega) {
    float next[NUM_LEGS];
    for (int leg = 0; leg < NUM_LEGS; leg++) {
      float d_theta = omega;
      for (int other = 0; other < NUM_LEGS; other++) {
        if (other == leg) continue;
        float target_diff = TROT_PHASE_OFFSET[other] - TROT_PHASE_OFFSET[leg];
        d_theta += (GAIT_COUPLING_GAIN / (NUM_LEGS - 1)) *
                   sinf(phase_[other] - phase_[leg] - target_diff);
      }
      next[leg] = fmodf(phase_[leg] + d_theta * dt, 2.0f * (float)M_PI);
      if (next[leg] < 0) next[leg] += 2.0f * (float)M_PI;
    }
    for (int leg = 0; leg < NUM_LEGS; leg++) phase_[leg] = next[leg];
  }

  // Phase 0 .. (1 - duty) of the cycle is swing, the rest stance. A stance
  // foot stays fixed on the ground: relative to the body it moves at
  // -(v + w x r), which sets the stride and turns by rotating every foot about
  // the body centre (trot design after mike4192/spotMicro).
  void footTarget(int leg, float& x, float& y, float& z) const {
    float vx = vx_ * amp_, vy = vy_ * amp_, wz = (wz_ + wz_corr_) * amp_;
    float fvx = -vx + wz * py_[leg];  // planted-foot velocity, body frame (REP 103)
    float fvy = -vy - wz * px_[leg];
    float t_stance = GAIT_DUTY_FACTOR * GAIT_CYCLE_TIME;
    float t_swing = GAIT_CYCLE_TIME - t_stance;
    float swing_frac = 1.0f - GAIT_DUTY_FACTOR;

    float u = phase_[leg] / (2.0f * (float)M_PI);
    float dx, dy, dz;
    if (u < swing_frac) {  // swing: stance end back to stance start
      float s = u / swing_frac;
      // Cubic Hermite, end tangents = stance velocity: leaves and meets the
      // ground at ground speed, no scuffing at the handover.
      float h00 = 2 * s * s * s - 3 * s * s + 1, h01 = -2 * s * s * s + 3 * s * s;
      float h1 = (2 * s * s * s - 3 * s * s + s) * t_swing;  // h10 + h11
      float pos = h00 * (t_stance / 2) + h01 * (-t_stance / 2) + h1;
      dx = pos * fvx;
      dy = pos * fvy;
      float lift = sinf((float)M_PI * s);
      dz = GAIT_LIFT_HEIGHT * amp_ * lift * lift;  // sin^2: zero vertical speed at the ends
    } else {  // stance: centred on neutral, linear in time
      float t = ((u - swing_frac) / GAIT_DUTY_FACTOR - 0.5f) * t_stance;
      dx = fvx * t;
      dy = fvy * t;
      dz = 0.0f;
    }
    // Body frame -> IK frame: IK x = rear, IK y = outward (+y left, -y right).
    x = nx_[leg] - dx;
    y = ny_[leg] + (isLeft(leg) ? dy : -dy);
    z = nz_[leg] + dz;
  }

  float phase_[NUM_LEGS];
  float nx_[NUM_LEGS] = {0}, ny_[NUM_LEGS] = {0}, nz_[NUM_LEGS] = {0};
  float px_[NUM_LEGS] = {0}, py_[NUM_LEGS] = {0};
  float vx_ = 0, vy_ = 0, wz_ = 0, amp_ = 0, wz_corr_ = 0;
  HeadingHold hold_;
};

}  // namespace spot
