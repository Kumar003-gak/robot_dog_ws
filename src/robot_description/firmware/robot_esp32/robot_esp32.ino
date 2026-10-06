/*
 * robot_esp32.ino
 *
 * Firmware for the real SpotMicro: ESP32 + PCA9685 + 12x MG995.
 * Runs the leg IK and CPG trot gait on board (spot_gait.h, a port of the
 * sim's scripts/cpg_walk.py) and takes body-velocity commands from ROS 2 over
 * WiFi via scripts/esp32_bridge.py.
 *
 * DATA FLOW (50 Hz)
 *   /cmd_vel -> esp32_bridge.py -> UDP "C,vx,vy,wz,mode" -> Gait::step()
 *   -> 12 URDF joint angles q -> calibration map -> clamp -> slew limit
 *   -> PCA9685 pulse [us]
 *   The q values are the same numbers the sim's leg_controller receives, so
 *   sim and real get identical joint commands; only the calibration map below
 *   is real-robot specific.
 *   MPU6050 (250 Hz) -> ImuEstimator -> heading -> HeadingHold inside
 *   Gait::step(): holds the heading at wz = 0 and makes turns exact. Without
 *   an MPU6050 the gait runs open-loop.
 *
 * CHANNEL MAP (PCA9685) - this robot's wiring, see channelOf()
 *   ch0-3  knees      RL RR FL FR
 *   ch4-7  hips       RL RR FL FR
 *   ch8-11 shoulders  RL RR FL FR
 *
 * CALIBRATION MODEL (per servo, after mike4192/spotMicro)
 *   us = calCenter[ch] + calSlope[ch] * q    (q = URDF joint angle, rad)
 *   The slope's sign is the servo's direction and its size the servo's own
 *   us/rad (MG995s differ by a few %). Both are stored in the ESP32's flash
 *   (NVS) and set from the phone app's Calibration screen or the serial
 *   console (CONFIG COMMANDS below): a reassembly needs no reflash. The home
 *   pose is HOME_Q (joint angles), so its pulses, the gait, the sit pose and
 *   the trims all follow from the calibration. Output is clamped to the URDF
 *   joint limits (converted to us) and 500..2500 us.
 *
 * CALIBRATION (the app's Calibration screen has a step-by-step manual)
 *   Idle pose (no measuring, servo angles only), robot on a stand:
 *     idle                      all servos to the idle pose IDLE_Q as the current
 *                               calibration sees it: legs straight down seen from
 *                               the front, upper legs vertical, knees at a right
 *                               angle (foot toward the head)
 *     nudge <leg> <joint> <deg> that servo +-deg servo angle until it looks right
 *     setidle <leg> <joint>     this joint IS in the idle pose: new zero, scale
 *     setidle all               kept (all 12 at once), saved
 *     home                      stand up: stance, gait, sit follow automatically
 *   Fine adjust: K,OFFSET shifts one joint's zero by a few degrees while the
 *   robot stands, live and saved - for small corrections after a rebuild.
 *   Assembly: K,ASSEMBLE moves servos to one angle to fit the horns; the
 *   stored calibration is kept (fine adjust afterwards).
 *   Full calibration (new servo, horn moved a whole tooth): move the servo
 *   (K,SERVO) to 2-3 angles approached with a rising pulse (gear backlash),
 *   measure the joint angle at each (links = straight lines axis to axis);
 *   the app fits the line and sends K,CAL. Knee: with the upper leg vertical.
 *   Checks: a servo fails if its scale is more than SCALE_TOLERANCE off
 *   nominal or the home pose would need a pulse outside 500..2500 us. A
 *   K,OFFSET / K,CAL that would fail is refused; the gait runs only while
 *   all 12 pass (a failing servo is named on the console and in K,GET).
 *
 * CONFIG COMMANDS (UDP to CMD_PORT, or typed on the serial console; replies
 * "R,..." go back to the sender: UDP to its address/port, else serial)
 *   K,GET                         R,STATE,<gaitOk>,<mode>,<checks-passed mask hex>
 *                                 R,CAL,<ch>,<center us>,<slope us/rad>,<passes>,<assembly us>,<now us>  x12
 *                                 R,TRIM,<pitch deg>,<FL>,<FR>,<RL>,<RR mm>   then R,END  (one datagram)
 *   K,OFFSET,<ch>,<deg>           shift that joint's zero by deg (URDF sign, max 10) - not while walking
 *   K,IDLE                        all servos slowly to the idle pose (manual mode)
 *   K,NUDGE,<ch>,<deg>            that servo +-deg servo angle (max 10), manual mode
 *   K,SETIDLE,<ch|all>            take the servo's present pulse as its idle pose: new zero, scale kept
 *   K,SERVO,<ch>,<deg>            servo to deg (0..180 = 500..2500 us), slowly (manual mode)
 *   K,ASSEMBLE,<deg>,<group>      group all|shoulder|hip|knee to deg for fitting horns (manual mode)
 *   K,CAL,<ch>,<center>,<slope>   store one servo's calibration (manual mode only)
 *   K,TRIM,<pitch>,<FL>,<FR>,<RL>,<RR>  store the stance trims (standing still only)
 *   K,HOME                        leave manual mode: smooth stand-up
 *   Every K,OFFSET / K,SETIDLE / K,ASSEMBLE / K,CAL / K,TRIM (and serial trim / leg) is saved to flash.
 *
 * WIRING
 *   PCA9685: SDA -> GPIO21, SCL -> GPIO22, VCC -> 3V3, V+ -> external servo
 *   supply (5-6 V, several amps: 12 MG995 stall at ~1.2 A each), GND common.
 *   MPU6050 (optional): same SDA/SCL, VCC -> 3V3, GND, AD0 -> GND (0x68).
 *   Mount rigidly at the body centre, chip up, X arrow toward the head
 *   (else set IMU_SIGN); check with the serial `imu` command.
 *
 * WIRE PROTOCOL (UDP, text, one line)
 *   PC -> ESP32, CMD_PORT:    "C,<vx m/s>,<vy m/s>,<wz rad/s>,<stand|walk|sit|rest>\n"
 *     The bridge re-sends at 10 Hz. No valid command for CMD_TIMEOUT_MS, or
 *     WiFi loss -> velocity forced to 0: the gait settles into the home
 *     stance. PWM stays ON (cutting it would drop the robot).
 *     The mode is the desired state: keep sending `sit` to stay seated
 *     (walking first stops, then sits); `stand`/`walk` stand it up first.
 *     `rest` lies down the same way (knees folded, lower legs flat on the
 *     floor; status mode "rest").
 *     A sit/rest started on the serial console ignores UDP until serial
 *     `stand`; a seated or resting robot stays put if the link drops.
 *   ESP32 -> broadcast, STATUS_PORT (2 Hz):
 *     "S,<mode>,<vx>,<vy>,<wz>,<link ok|stale>,<cal ok|needed>\n"
 *     The bridge learns the ESP32's IP from this, nothing is hardcoded.
 *
 * SERIAL CONSOLE (115200, newline-terminated)
 *   pos                  commanded pulse/angle table
 *   home                 back to home stance (leaves manual mode)
 *   jog <ch> <us>        raw pulse on one channel (manual mode)
 *   q <leg> <joint> <deg>  joint = HOME_Q + deg, URDF convention (manual)
 *                        leg: FL FR RL RR, joint: shoulder hip knee
 *   ik <x> <y> <z>       print IK joint angles for a foot position [m]
 *   walk <vx> <vy> <wz>  walk for WALK_TEST_MS, then stop (no PC needed)
 *   sit [pitch knee] / rest / stand   sit down / lie down / get up (from standing still)
 *   stop                 zero velocity
 *   off / on             PWM off (servos go limp!) / back on
 *   K,...                config commands, see CONFIG COMMANDS
 *   While in manual mode (jog/q/K,SERVO), UDP "C" commands are ignored.
 *
 * LIBRARIES: "Adafruit PWM Servo Driver Library" (WiFi/Wire are in the core).
 */

#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Adafruit_PWMServoDriver.h>
#include <Preferences.h>
#include "spot_gait.h"

using namespace spot;

// ============================================================================
// CONFIG
// ============================================================================
#include "secrets.h"  // WIFI_SSID / WIFI_PASSWORD (not in git: copy secrets.example.h)

#define CMD_PORT    5007  // PC -> ESP32
#define STATUS_PORT 5008  // ESP32 -> broadcast

#define I2C_SDA_PIN  21
#define I2C_SCL_PIN  22
#define PCA9685_ADDR 0x40
// The PCA9685's internal oscillator is nominally 25 MHz but typically runs
// 26-27 MHz; writeMicroseconds() is only accurate if this matches. If a scope
// shows 1500 us commanded != 1500 us measured, trim this value.
#define PCA9685_OSC_HZ 27000000

// Home pose = the gait's crouch in URDF joint angles [rad], per LegJoint:
// shoulder 0, hip -48.2 deg, knee +86.7 deg, the same as home_* in
// config/robot_geometry.yaml (hips 170 mm above the feet). The pulses follow
// from the calibration, so a reassembly needs only a new calibration.
static const float HOME_Q[3] = { 0.0f, -0.8418f, 1.5128f };
// Idle pose for calibrating by eye, per LegJoint [rad]: leg straight down
// seen from the front, upper leg vertical, lower leg at a right angle to it
// (foot toward the head). Only straight lines and right angles, so it can be
// set within ~1 deg without measuring (a book corner shows the right angle).
static const float IDLE_Q[3] = { 0.0f, 0.0f, (float)M_PI / 2 };

// First-boot calibration default: used only while the flash holds none (see
// CALIBRATION MODEL). Two-point table: the pulses with the joint at
// reference angles CAL_Q_A/B (URDF convention, links axis to axis):
//   shoulder A = 0       leg plane vertical
//            B = +25 deg left foot swung IN / right foot swung OUT
//   hip      A = 0       hip shaft -> knee bearing line vertical
//            B = -60 deg that line tilted 60 deg, knee toward the REAR
//   knee     A = 0       lower leg in line with the upper leg (straight)
//            B = +90 deg lower leg at a right angle to the upper leg
// A and B bracket the angles the crouched gait uses (hip ~-48, knee ~87 deg),
// where a two-point fit is most accurate.
static const float CAL_Q_A[3] = { 0.0f, 0.0f, 0.0f };
static const float CAL_Q_B[3] = { 0.4363f, -1.0472f, (float)M_PI / 2 };
// Measured 2026-10-01 (robot on a stand, phone inclinometer, body level
// within 1 deg). Each servo: 2-3 angles approached with rising pulse, fitted
// with a straight line (residuals <= 1.3 deg), corrected by half the measured
// gear backlash (~2.7 deg) so the line is the middle of the play. A and B are
// points on that line; the knee A values (straight leg) are below 500 us
// for RL/RR and only define the line, they are never commanded.
//                                 RL    RR    FL    FR
static const uint16_t CAL_US_A[12] = {
                                  404,  314,  574, 2437,   // knees      ch0-3
                                 2151,  829, 1906, 1050,   // hips       ch4-7
                                 1484, 1523, 1510, 1485 }; // shoulders  ch8-11
static const uint16_t CAL_US_B[12] = {
                                 1484, 1416, 1640, 1437,   // knees      ch0-3
                                 1422, 1528, 1287, 1752,   // hips       ch4-7
                                 1766, 1799, 1257, 1190 }; // shoulders  ch8-11

// MG995: 500..2500 us over 180 deg -> 2000 us / pi rad nominal. A measured
// scale further than this fraction from nominal is taken as a typo.
#define US_PER_RAD_NOMINAL (2000.0f / (float)M_PI)
#define SCALE_TOLERANCE 0.15f
#define US_ABS_MIN 500
#define US_ABS_MAX 2500
#define DEFAULT_ASSEMBLY_US 1500.0f  // horn-fitting pulse until a K,ASSEMBLE says otherwise

// URDF joint limits [rad] (macro.xacro), per LegJoint.
static const float Q_LOWER[3] = { -0.548f, -2.666f, -0.1f };
static const float Q_UPPER[3] = {  0.548f,  1.548f,  2.59f };

// Rear stance trim, REAL ROBOT ONLY (the sim has none). The rear legs held
// the body nose-down (2026-10-01: 6 deg standing). Positive = nose up: the
// rear feet are pulled up by 2 * GAIT_HIP_X * tan(trim), the front legs keep
// the calibrated crouch. Tune live with `trim <deg>` while standing, measure
// the body tilt. First-boot default; the tuned value is stored in flash.
#define PITCH_TRIM_DEG 4.0f
#define PITCH_TRIM_MAX_DEG 10.0f
// Per-leg length trim [mm], REAL ROBOT ONLY, on top of the pitch trim:
// + = longer leg (foot lower). Four feet are statically indeterminate, like a
// table: a leg a few mm short carries almost nothing, and in the trot its
// diagonal partner then carries the robot alone. Tune live with
// `leg <FL|FR|RL|RR> <mm>` while standing (paper test / knee temperatures).
// First-boot default; the tuned values are stored in flash.
//                                    FL     FR     RL     RR
static const float LEG_TRIM_MM[4] = { 0.0f,  0.0f,  0.0f,  0.0f };
#define LEG_TRIM_MAX_MM 15.0f

// Sit pose (`sit` / `stand`): body pitched nose-up, rear knees folded with
// the rear lower legs almost flat on the floor, front feet where they stand.
// Tune live with `sit <pitch> <knee>` on the stand, then enter the values here.
#define SIT_PITCH_DEG     40.0f   // body nose-up
#define SIT_REAR_KNEE_DEG 135.0f  // rear knee fold
#define SIT_KNEE_LIFT_M   0.015f  // rear knee axis above the floor: keeps the knee housing off it
#define SIT_TIME_MS       2000    // stand <-> sit / rest blend

// Rest (lie-down) pose (`rest`, UDP mode `rest`): hips stay at their standing
// angle, knees fold until the lower legs lie level, feet toward the head; the
// body comes down onto the folded legs. Knee about 138 deg (limit 148).

// Command limits (the bridge clamps too; this is the backstop).
#define MAX_VX 0.10f   // m/s
#define MAX_VY 0.10f   // m/s
#define MAX_WZ 0.8f    // rad/s

#define CMD_TIMEOUT_MS 500      // several bridge heartbeats (100 ms)
#define WALK_TEST_MS   60000    // serial `walk` duration
#define TICK_MS        20       // 50 Hz, same as the sim gait node
#define STATUS_MS      500
// Slew limit per servo: ~250 deg/s. MG995 manages ~300 deg/s unloaded; this
// stops mode switches / gait idle-snap from commanding instant jumps.
#define MAX_US_PER_TICK 55.0f
// Manual / calibration moves: ~500 us/s, so a mistyped angle can't swing a
// leg hard into the stand or a stop.
#define MANUAL_US_PER_TICK 10.0f

// ============================================================================
// Globals
// ============================================================================
Adafruit_PWMServoDriver pwm(PCA9685_ADDR);
WiFiUDP cmdUdp;
WiFiUDP statusUdp;
Gait gait;

enum Mode { MODE_STAND, MODE_WALK, MODE_MANUAL, MODE_SIT };
Mode mode = MODE_STAND;
bool pwmOn = true;
bool udpStarted = false;
bool gaitOk = false;          // all 12 calibrated and the checks pass; else raw jog / K,SERVO only

Preferences prefs;
float calCenter[12];          // pulse at q = 0 (stored in flash)
float calSlope[12];           // us per rad, signed (sign = servo direction)
uint16_t calOkMask = 0;       // bit ch: that servo's calibration passes the checks (computeCalibration)
float assemblyUs[12];         // pulse its horn was fitted at; held while the calibration checks fail
float baseHomeQ[NUM_JOINTS];  // crouch = HOME_Q, untrimmed
float homeQ[NUM_JOINTS];      // stance the gait uses = baseHomeQ + rear trim
float pitchTrimDeg = 0.0f;
float legTrimMm[4] = { 0.0f, 0.0f, 0.0f, 0.0f };  // FL FR RL RR
float q[NUM_JOINTS];          // latest joint command (URDF, rad)
// MODE_SIT: joint-space blend from poseFrom to poseTo over SIT_TIME_MS.
float poseFrom[NUM_JOINTS], poseTo[NUM_JOINTS];
uint32_t poseStartMs = 0;
bool poseToStand = false;     // blending back to the stance: hand over to the gait at the end
bool sitFromSerial = false;   // serial sit/rest: UDP can't stand it up
bool restPose = false;        // MODE_SIT is holding the rest (lie-down) pose, not the sit
float usMin[12], usMax[12];   // per-channel clamp derived from URDF limits
float currentUs[12];          // what is actually being sent (after slew)
float targetUs[12];

float cmdVx = 0, cmdVy = 0, cmdWz = 0;
uint32_t lastCmdMs = 0;
bool linkOk = false;
uint32_t walkTestUntilMs = 0;  // >0 while a serial `walk` test is running

uint32_t lastTickMs = 0, lastStatusMs = 0;
char udpBuf[96];
String serialLine;

// ============================================================================
// Joint <-> channel mapping and calibration
// ============================================================================
// Joint index j = leg*3 + {shoulder, hip, knee}, legs FL FR RL RR (spot_gait.h).
// This robot's wiring: knees ch0-3, hips ch4-7, shoulders ch8-11, each group
// in the leg order RL RR FL FR. Everything (gait, q, limits, calibration)
// goes through this function, so rewiring only means editing these tables.
static const int GROUP_FIRST_CH[3] = { 8, 4, 0 };    // shoulder, hip, knee
static const int LEG_CH_OFFSET[4]  = { 2, 3, 0, 1 }; // FL FR RL RR
inline int channelOf(int j) { return GROUP_FIRST_CH[j % 3] + LEG_CH_OFFSET[j / 3]; }

// Joint name of a channel (for `pos`), found through channelOf().
const char* channelName(int ch) {
  static const char* const names[12] = {
    "FL shoulder", "FL hip", "FL knee", "FR shoulder", "FR hip", "FR knee",
    "RL shoulder", "RL hip", "RL knee", "RR shoulder", "RR hip", "RR knee" };
  for (int j = 0; j < 12; j++) if (channelOf(j) == ch) return names[j];
  return "?";
}

float jointToUs(int j, float qj) {
  int ch = channelOf(j);
  float us = calCenter[ch] + calSlope[ch] * qj;
  return constrain(us, usMin[ch], usMax[ch]);
}

bool scaleOk(float slope) { return fabsf(fabsf(slope) / US_PER_RAD_NOMINAL - 1.0f) <= SCALE_TOLERANCE; }

// ---- Stored configuration (flash, NVS): calibration, assembly pulses, trims ----
struct StoredConfig {
  uint32_t version;
  float center[12], slope[12], assemblyUs[12];
  uint16_t validMask;
  float pitchTrimDeg, legTrimMm[4];
};
static const uint32_t CONFIG_VERSION = 0x524F4231;  // "ROB1"; change if the struct changes

bool saveConfig() {
  StoredConfig c;
  c.version = CONFIG_VERSION;
  for (int ch = 0; ch < 12; ch++) {
    c.center[ch] = calCenter[ch];
    c.slope[ch] = calSlope[ch];
    c.assemblyUs[ch] = assemblyUs[ch];
  }
  c.validMask = 0x0FFF;  // unused since the gait lock was dropped; kept so stored configs still load
  c.pitchTrimDeg = pitchTrimDeg;
  for (int i = 0; i < 4; i++) c.legTrimMm[i] = legTrimMm[i];
  prefs.begin("robot", false);
  bool ok = prefs.putBytes("cfg", &c, sizeof(c)) == sizeof(c);
  prefs.end();
  if (!ok) Serial.println("ERROR: saving the configuration to flash failed");
  return ok;
}

// Stored config, or on first boot the compiled defaults (CAL_US_A/B, trims).
void loadConfig() {
  StoredConfig c;
  prefs.begin("robot", true);
  size_t n = prefs.getBytes("cfg", &c, sizeof(c));
  prefs.end();
  if (n == sizeof(c) && c.version == CONFIG_VERSION) {
    for (int ch = 0; ch < 12; ch++) {
      calCenter[ch] = c.center[ch];
      calSlope[ch] = c.slope[ch];
      assemblyUs[ch] = c.assemblyUs[ch];
    }
    pitchTrimDeg = c.pitchTrimDeg;
    for (int i = 0; i < 4; i++) legTrimMm[i] = c.legTrimMm[i];
    Serial.println("configuration loaded from flash");
    return;
  }
  for (int j = 0; j < NUM_JOINTS; j++) {
    int ch = channelOf(j), jt = j % 3;
    calSlope[ch] = ((float)CAL_US_B[ch] - CAL_US_A[ch]) / (CAL_Q_B[jt] - CAL_Q_A[jt]);
    calCenter[ch] = CAL_US_A[ch] - calSlope[ch] * CAL_Q_A[jt];
    assemblyUs[ch] = DEFAULT_ASSEMBLY_US;
  }
  pitchTrimDeg = PITCH_TRIM_DEG;
  for (int i = 0; i < 4; i++) legTrimMm[i] = LEG_TRIM_MM[i];
  Serial.println("no configuration in flash: using the compiled 2026-10-01 calibration");
}

int okCount() {
  int n = 0;
  for (int ch = 0; ch < 12; ch++) n += (calOkMask >> ch) & 1;
  return n;
}

// Checks every servo's calibration and maps the home pose through it. A
// servo passes if its scale is within SCALE_TOLERANCE of nominal (else a
// typo or a misread point) and the home pose lands inside 500..2500 us (else
// that joint would be driven into the servo's end). Gait only if all 12 pass.
bool computeCalibration() {
  calOkMask = 0;
  for (int j = 0; j < NUM_JOINTS; j++) {
    int ch = channelOf(j);
    baseHomeQ[j] = homeQ[j] = HOME_Q[j % 3];
    bool ok = true;
    if (!scaleOk(calSlope[ch])) {
      Serial.printf("ch%d %s: scale %.0f us/rad, nominal %.0f - recalibrate\n",
                    ch, channelName(ch), calSlope[ch], US_PER_RAD_NOMINAL);
      ok = false;
    }
    float us = calCenter[ch] + calSlope[ch] * HOME_Q[j % 3];
    if (us < US_ABS_MIN || us > US_ABS_MAX) {
      Serial.printf("ch%d %s: home pose needs %.0f us, outside %d..%d - recalibrate or refit the horn\n",
                    ch, channelName(ch), us, US_ABS_MIN, US_ABS_MAX);
      ok = false;
    }
    if (ok) calOkMask |= 1u << ch;
  }
  return calOkMask == 0x0FFF;
}

void computeLimits() {
  for (int j = 0; j < NUM_JOINTS; j++) {
    int ch = channelOf(j);
    float a = calCenter[ch] + calSlope[ch] * Q_LOWER[j % 3];
    float b = calCenter[ch] + calSlope[ch] * Q_UPPER[j % 3];
    usMin[ch] = max((float)US_ABS_MIN, min(a, b));
    usMax[ch] = min((float)US_ABS_MAX, max(a, b));
  }
}

void writeChannel(int ch, float us) {
  if (pwmOn) pwm.writeMicroseconds(ch, (uint16_t)(us + 0.5f));
}

// Rear feet raised by this much for a pitch trim of deg (+ = nose up) [m].
float rearLiftM(float deg) { return 2.0f * GAIT_HIP_X * tanf(deg * (float)M_PI / 180.0f); }

// Re-solve the stance: rear feet raised by rearLiftM(deg), then each foot
// lowered by its leg trim mm[leg]. Rejects (keeps the current stance) if a
// leg can't reach or a joint leaves its URDF limits. Only call while the gait
// is idle: the gait's neutral feet move with it.
bool applyStanceTrim(float deg, const float mm[4]) {
  if (fabsf(deg) > PITCH_TRIM_MAX_DEG) return false;
  float trimmed[NUM_JOINTS];
  for (int leg = 0; leg < NUM_LEGS; leg++) {
    if (fabsf(mm[leg]) > LEG_TRIM_MAX_MM) return false;
    float x, y, z;
    fkLeg(&baseHomeQ[leg * 3], leg, x, y, z);
    z += (leg == RL || leg == RR ? rearLiftM(deg) : 0.0f) - mm[leg] / 1000.0f;  // z < 0: below the shoulder
    if (!solveLeg(x, y, z, leg, &trimmed[leg * 3])) return false;
  }
  for (int j = 0; j < NUM_JOINTS; j++)
    if (trimmed[j] < Q_LOWER[j % 3] || trimmed[j] > Q_UPPER[j % 3]) return false;
  for (int j = 0; j < NUM_JOINTS; j++) homeQ[j] = trimmed[j];
  pitchTrimDeg = deg;
  for (int leg = 0; leg < NUM_LEGS; leg++) legTrimMm[leg] = mm[leg];
  gait.setHome(homeQ);
  return true;
}

// Recompute everything that depends on the calibration: limits, home pose,
// gait neutral, stance trims. The sit pose is built from homeQ when used.
// Call at boot and after a calibration change (manual mode, gait idle).
void refreshModel() {
  gaitOk = computeCalibration();
  computeLimits();
  gait.setHome(homeQ);
  if (gaitOk && !applyStanceTrim(pitchTrimDeg, legTrimMm))
    Serial.println("stored stance trims rejected (limits), standing untrimmed");
  if (!gaitOk)
    Serial.printf("GAIT BLOCKED: %d of 12 servos fail the checks above (fix with K,OFFSET or K,CAL)\n",
                  12 - okCount());
}

// Gives one servo a new calibration if it passes the checks; otherwise the old
// one stays. Saved to flash on success.
bool setServoCal(int ch, float center, float slope) {
  float oldCenter = calCenter[ch], oldSlope = calSlope[ch];
  calCenter[ch] = center;
  calSlope[ch] = slope;
  refreshModel();
  if (!((calOkMask >> ch) & 1)) {
    calCenter[ch] = oldCenter;
    calSlope[ch] = oldSlope;
    refreshModel();
    return false;
  }
  saveConfig();
  return true;
}

// Dog sit: body pitched nose-up by pitchDeg about its centre (which keeps its
// standing fore-aft place), rear knees folded to kneeDeg with the knee axis
// SIT_KNEE_LIFT_M above the floor (rear feet slide forward under the body),
// front feet where they stand. Built from the current stance (homeQ, trim
// included). False if a leg can't reach or a joint leaves its URDF limits.
bool computeSitQ(float pitchDeg, float kneeDeg, float out[NUM_JOINTS]) {
  if (pitchDeg < 0.0f || pitchDeg > 45.0f) return false;
  const float a = GAIT_HIP_X, th = pitchDeg * (float)M_PI / 180.0f;
  float beta = asinf(SIT_KNEE_LIFT_M / GEOM_L_LOWER);  // rear lower leg below horizontal, foot toward the head
  float alpha = kneeDeg * (float)M_PI / 180.0f - (float)M_PI / 2 + beta;  // rear upper leg from vertical, knee to the rear
  if (alpha < 0.0f) return false;
  float centreZ = GEOM_L_UPPER * cosf(alpha) + SIT_KNEE_LIFT_M + a * sinf(th);  // above the floor
  for (int leg = 0; leg < NUM_LEGS; leg++) {
    float x, y, z;
    fkLeg(&homeQ[leg * 3], leg, x, y, z);  // standing foot, IK frame (x = rear)
    bool front = leg == FL || leg == FR;
    float fore = front ? 1.0f : -1.0f;
    float hipX = fore * a * cosf(th), hipZ = centreZ + fore * a * sinf(th);  // world, floor at z = 0
    float footX = front ? fore * a - x : hipX - GEOM_L_UPPER * sinf(alpha) + GEOM_L_LOWER * cosf(beta);
    float dx = footX - hipX, dz = -hipZ;
    float bx = cosf(th) * dx + sinf(th) * dz, bz = -sinf(th) * dx + cosf(th) * dz;  // world -> pitched body
    if (!solveLeg(-bx, y, bz, leg, &out[leg * 3])) return false;
  }
  for (int j = 0; j < NUM_JOINTS; j++)
    if (out[j] < Q_LOWER[j % 3] || out[j] > Q_UPPER[j % 3]) return false;
  return true;
}

// Rest pose: every leg keeps its standing shoulder and hip (trims included);
// the knee bends to 90 deg + the hip's backward lean, which puts the lower
// leg level (fkLeg: foot at the knee's height). False if a knee would leave
// its URDF limits.
bool computeRestQ(float out[NUM_JOINTS]) {
  for (int leg = 0; leg < NUM_LEGS; leg++) {
    float* o = &out[leg * 3];
    o[SHOULDER] = homeQ[leg * 3 + SHOULDER];
    o[HIP] = homeQ[leg * 3 + HIP];
    o[KNEE] = (float)M_PI / 2 - o[HIP];  // hip - = knee to the rear
  }
  for (int j = 0; j < NUM_JOINTS; j++)
    if (out[j] < Q_LOWER[j % 3] || out[j] > Q_UPPER[j % 3]) return false;
  return true;
}

void startPose(const float to[NUM_JOINTS], bool toStand, bool rest = false) {
  restPose = rest;
  for (int j = 0; j < NUM_JOINTS; j++) { poseFrom[j] = q[j]; poseTo[j] = to[j]; }
  poseStartMs = millis();
  poseToStand = toStand;
  mode = MODE_SIT;
}

void stepPose() {
  float s = fminf(1.0f, (millis() - poseStartMs) / (float)SIT_TIME_MS);
  float e = s * s * (3.0f - 2.0f * s);  // smoothstep: starts and ends at zero speed
  for (int j = 0; j < NUM_JOINTS; j++) {
    q[j] = poseFrom[j] + (poseTo[j] - poseFrom[j]) * e;
    targetUs[channelOf(j)] = jointToUs(j, q[j]);
  }
  if (s >= 1.0f && poseToStand) {  // back in the stance (q == homeQ): the idle gait takes over
    poseToStand = false;
    mode = MODE_STAND;
    Serial.println("standing");
  }
}

// Move currentUs toward targetUs by at most MAX_US_PER_TICK.
void applySlew() {
  for (int ch = 0; ch < 12; ch++) {
    float step = mode == MODE_MANUAL ? MANUAL_US_PER_TICK : MAX_US_PER_TICK;
    float d = constrain(targetUs[ch] - currentUs[ch], -step, step);
    if (fabsf(d) < 0.5f) continue;
    currentUs[ch] += d;
    writeChannel(ch, currentUs[ch]);
  }
}

// Back to the standing stance. From manual mode (jog / calibration poses) it
// stands up smoothly from wherever the joints are. While a calibration
// check fails it can only return the servos to their assembly pulses.
bool goHome() {
  cmdVx = cmdVy = cmdWz = 0;
  walkTestUntilMs = 0;
  if (!gaitOk) {
    mode = MODE_MANUAL;
    for (int ch = 0; ch < 12; ch++) targetUs[ch] = assemblyUs[ch];
    return false;
  }
  if (mode == MODE_MANUAL) {
    for (int j = 0; j < NUM_JOINTS; j++) {
      int ch = channelOf(j);
      q[j] = (currentUs[ch] - calCenter[ch]) / calSlope[ch];
    }
    startPose(homeQ, true);
    return true;
  }
  mode = MODE_STAND;
  return true;
}

// ============================================================================
// IMU (MPU6050, optional): heading hold for straight walking and turning
// ============================================================================
#define MPU_ADDR       0x68    // AD0 to GND
#define IMU_PERIOD_US  4000    // 250 Hz. At 50 Hz, sampling locked to the gait
                               // under-counted yaw by ~18% in the sim.
#define IMU_TIMEOUT_MS 50      // no good sample for this long -> heading hold off
// Board axes -> robot axes (x forward, y left, z up). Chip facing up with
// the board's X arrow toward the head: all +1. Upside down: {+1, -1, -1}.
static const float IMU_SIGN[3] = { +1.0f, +1.0f, +1.0f };

bool imuPresent = false;
ImuEstimator imu;
uint32_t lastImuUs = 0, lastImuOkMs = 0;

bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool imuBegin() {
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;  // nothing answers at 0x68
  return mpuWrite(0x6B, 0x01)    // wake up, clock from the gyro PLL
      && mpuWrite(0x1A, 0x03)    // digital low-pass ~44 Hz: tames foot-impact spikes
      && mpuWrite(0x19, 0x03)    // 1 kHz / (1 + 3) = 250 Hz sample rate
      && mpuWrite(0x1B, 0x08)    // gyro +-500 deg/s
      && mpuWrite(0x1C, 0x08);   // accel +-4 g
}

// One sample in robot axes: gyro [rad/s], accel [m/s^2].
bool imuRead(float g[3], float a[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);  // ACCEL_XOUT_H: accel xyz, temperature, gyro xyz
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) return false;  // casts: unambiguous overload
  int16_t r[7];
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();  // two statements: the order of reads inside one
    uint8_t lo = Wire.read();  // expression is unspecified in C++
    r[i] = (int16_t)((hi << 8) | lo);
  }
  for (int i = 0; i < 3; i++) {
    a[i] = IMU_SIGN[i] * r[i] * (9.80665f / 8192.0f);                  // 8192 LSB/g
    g[i] = IMU_SIGN[i] * r[i + 4] * ((float)M_PI / 180.0f / 65.5f);    // 65.5 LSB/(deg/s)
  }
  return true;
}

void pollImu() {
  if (!imuPresent) return;
  uint32_t nowUs = micros();
  if (nowUs - lastImuUs < IMU_PERIOD_US) return;
  float dt = fminf((nowUs - lastImuUs) * 1e-6f, 0.1f);
  lastImuUs = nowUs;
  float g[3], a[3];
  if (!imuRead(g, a)) return;
  // Bias is learned while the gait is idle (standing, or on the stand).
  imu.update(g[0], g[1], g[2], a[0], a[1], a[2], dt, gait.idle());
  lastImuOkMs = millis();
}

// ============================================================================
// Control tick
// ============================================================================
void controlTick(float dt) {
  // Link state first, so status reports it even while the gait is locked
  // (before calibration) or in manual mode.
  bool stale = millis() - lastCmdMs > CMD_TIMEOUT_MS || WiFi.status() != WL_CONNECTED;
  if (linkOk && stale) Serial.println("WATCHDOG: command link lost -> stopping (stance hold)");
  linkOk = !stale;

  if (mode == MODE_SIT) { stepPose(); return; }
  if (mode == MODE_MANUAL || !gaitOk) return;  // targetUs is set directly by jog/q

  bool testWalk = walkTestUntilMs && millis() < walkTestUntilMs;
  if (walkTestUntilMs && !testWalk) {
    walkTestUntilMs = 0;
    cmdVx = cmdVy = cmdWz = 0;
    Serial.println("walk test done");
  }

  float vx = 0, vy = 0, wz = 0;
  if (mode == MODE_WALK && (linkOk || testWalk)) { vx = cmdVx; vy = cmdVy; wz = cmdWz; }

  // No IMU or stale IMU: ok = false, the gait walks open-loop.
  ImuState st{imuPresent && millis() - lastImuOkMs < IMU_TIMEOUT_MS, imu.heading(), imu.yawRate()};
  gait.step(dt, vx, vy, wz, q, &st);
  for (int j = 0; j < NUM_JOINTS; j++) targetUs[channelOf(j)] = jointToUs(j, q[j]);
}

// ============================================================================
// UDP
// ============================================================================
const char* modeName() {
  return mode == MODE_WALK ? "walk" : mode == MODE_STAND ? "stand" : mode == MODE_SIT ? (restPose ? "rest" : "sit") : "manual";
}

// Where a config command came from, so its replies go back there.
struct Reply {
  bool udp;
  IPAddress ip;
  uint16_t port;
};
// Declared by hand: the Arduino builder would put its own prototypes above Reply.
void reply(const Reply& r, const char* fmt, ...);
void replyBatchSend(const Reply& r);
void handleConfig(char* line, const Reply& r);

// A multi-line UDP answer (K,GET) goes out as ONE datagram: sent as a burst
// of small packets, all but the first were dropped by the ESP32's WiFi.
static char replyBatch[1024];
static size_t replyBatchLen = 0;
static bool replyBatching = false;

void reply(const Reply& r, const char* fmt, ...) {
  char line[160];  // longest reply (a refusal naming the servo) ~120 chars
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line, sizeof(line), fmt, ap);
  va_end(ap);
  if (!r.udp) {
    Serial.println(line);
    return;
  }
  if (replyBatching) {
    int n = snprintf(replyBatch + replyBatchLen, sizeof(replyBatch) - replyBatchLen, "%s\n", line);
    if (n > 0 && replyBatchLen + n < sizeof(replyBatch)) replyBatchLen += n;
    else replyBatch[replyBatchLen] = '\0';  // doesn't fit: drop the whole line, never half of it
    return;
  }
  cmdUdp.beginPacket(r.ip, r.port);
  cmdUdp.print(line);
  cmdUdp.print("\n");
  cmdUdp.endPacket();
}

void replyBatchBegin() {
  replyBatchLen = 0;
  replyBatching = true;
}

void replyBatchSend(const Reply& r) {
  replyBatching = false;
  if (!r.udp || replyBatchLen == 0) return;
  cmdUdp.beginPacket(r.ip, r.port);
  cmdUdp.print(replyBatch);
  cmdUdp.endPacket();
}

void pollUdp() {
  if (!udpStarted) return;
  int len = cmdUdp.parsePacket();
  if (len <= 0) return;
  len = cmdUdp.read(udpBuf, sizeof(udpBuf) - 1);
  if (len <= 0) return;
  udpBuf[len] = '\0';
  // Senders end lines with "\n" (sometimes "\r\n"): strip it, or the last
  // comma-separated field of a K command ("GET\n") would not match.
  while (len > 0 && (udpBuf[len - 1] == '\n' || udpBuf[len - 1] == '\r' || udpBuf[len - 1] == ' ')) udpBuf[--len] = '\0';
  if (udpBuf[0] == 'K') {  // config command: calibration / trims
    handleConfig(udpBuf, Reply{true, cmdUdp.remoteIP(), cmdUdp.remotePort()});
    return;
  }

  float vx, vy, wz;
  char modeStr[8];
  if (sscanf(udpBuf, "C,%f,%f,%f,%7s", &vx, &vy, &wz, modeStr) != 4) {
    Serial.printf("bad UDP command ignored: %s\n", udpBuf);
    return;
  }
  bool walk = strncmp(modeStr, "walk", 4) == 0, sit = strncmp(modeStr, "sit", 3) == 0,
       rest = strncmp(modeStr, "rest", 4) == 0;
  if (!walk && !sit && !rest && strncmp(modeStr, "stand", 5) != 0) {
    Serial.printf("unknown mode '%s' ignored\n", modeStr);
    return;
  }
  if (mode == MODE_MANUAL) return;                    // bench calibration has priority
  if (mode == MODE_SIT && sitFromSerial) return;      // so does a serial sit

  lastCmdMs = millis();
  if (!linkOk) Serial.println("command link up");
  walkTestUntilMs = 0;
  if (sit || rest) {
    cmdVx = cmdVy = cmdWz = 0;
    if (mode == MODE_WALK) mode = MODE_STAND;         // let the gait wind down first
    if (!gaitOk || (mode == MODE_STAND && !gait.idle())) return;
    if (mode == MODE_SIT && !poseToStand) {
      // Sitting and asked to rest (or the other way): stand up first; the
      // repeated command then starts the new pose from the stance.
      if (restPose != rest) { startPose(homeQ, true); Serial.println("changing pose: standing up first (UDP)"); }
      return;
    }
    float qs[NUM_JOINTS];
    if (rest ? !computeRestQ(qs) : !computeSitQ(SIT_PITCH_DEG, SIT_REAR_KNEE_DEG, qs)) {
      Serial.printf("UDP %s rejected: pose out of reach / limits\n", rest ? "rest" : "sit");
      return;
    }
    sitFromSerial = false;
    startPose(qs, false, rest);
    Serial.println(rest ? "lying down (UDP)" : "sitting (UDP)");
    return;
  }
  if (mode == MODE_SIT) {                             // stand/walk while seated: get up first
    if (!poseToStand) { startPose(homeQ, true); Serial.println("standing up (UDP)"); }
    return;
  }
  cmdVx = constrain(vx, -MAX_VX, MAX_VX);
  cmdVy = constrain(vy, -MAX_VY, MAX_VY);
  cmdWz = constrain(wz, -MAX_WZ, MAX_WZ);
  mode = walk ? MODE_WALK : MODE_STAND;
}

void sendStatus() {
  if (!udpStarted) return;
  statusUdp.beginPacket(IPAddress(255, 255, 255, 255), STATUS_PORT);
  statusUdp.printf("S,%s,%.3f,%.3f,%.3f,%s,%s\n", modeName(), cmdVx, cmdVy, cmdWz, linkOk ? "ok" : "stale",
                   gaitOk ? "ok" : "needed");
  statusUdp.endPacket();
}

void updateWifi() {
  bool up = WiFi.status() == WL_CONNECTED;
  if (up && !udpStarted) {
    cmdUdp.begin(CMD_PORT);
    udpStarted = true;
    Serial.printf("WiFi connected, IP %s, listening on UDP %d\n",
                  WiFi.localIP().toString().c_str(), CMD_PORT);
  } else if (!up && udpStarted) {
    cmdUdp.stop();
    udpStarted = false;
    Serial.println("WiFi lost (auto-reconnecting)");
  }
}

// ============================================================================
// Serial console
// ============================================================================
int parseLeg(const char* s) {
  static const char* names[4] = {"FL", "FR", "RL", "RR"};
  for (int i = 0; i < 4; i++) if (strcasecmp(s, names[i]) == 0) return i;
  return -1;
}

int parseJoint(const char* s) {
  if (strcasecmp(s, "shoulder") == 0) return SHOULDER;
  if (strcasecmp(s, "hip") == 0) return HIP;
  if (strcasecmp(s, "knee") == 0) return KNEE;
  return -1;
}

void printPos() {
  Serial.println("---- Commanded positions (NOT measured — MG995 has no feedback) ----");
  Serial.println(" CH | JOINT       | STATE | PULSE  | ANGLE");
  for (int ch = 0; ch < 12; ch++) {
    Serial.printf(" %2d | %-11s | %-5s | %4d us| %5.1f deg\n", ch, channelName(ch), pwmOn ? "ON" : "OFF",
                  (int)(currentUs[ch] + 0.5f), (currentUs[ch] - 500.0f) * 180.0f / 2000.0f);
  }
  Serial.println("--------------------------------------------------------------------");
}

void enterManual() {
  if (mode != MODE_MANUAL) Serial.println("manual mode: UDP ignored until `home`");
  mode = MODE_MANUAL;
  walkTestUntilMs = 0;
}

float degToUs(float deg) { return US_ABS_MIN + deg * (US_ABS_MAX - US_ABS_MIN) / 180.0f; }

int jointOfChannel(int ch) {
  for (int j = 0; j < NUM_JOINTS; j++) if (channelOf(j) == ch) return j;
  return -1;
}

// All servos (slowly, manual mode) to the idle pose as the calibration sees it.
void goIdle() {
  enterManual();
  for (int j = 0; j < NUM_JOINTS; j++) {
    int ch = channelOf(j);
    targetUs[ch] = constrain(calCenter[ch] + calSlope[ch] * IDLE_Q[j % 3], (float)US_ABS_MIN, (float)US_ABS_MAX);
  }
}

// Takes servo ch's commanded pulse as its idle pose: new zero, scale kept.
// False (old calibration kept) if the result fails the checks.
bool setIdle(int ch) {
  int j = jointOfChannel(ch);
  return setServoCal(ch, targetUs[ch] - calSlope[ch] * IDLE_Q[j % 3], calSlope[ch]);
}

// K,... config commands (see CONFIG COMMANDS in the header). [line] is
// modified (split on commas).
void handleConfig(char* line, const Reply& r) {
  char* t[8];
  int n = 0;
  for (char* p = strtok(line, ","); p && n < 8; p = strtok(nullptr, ",")) t[n++] = p;
  const char* c = n > 1 ? t[1] : "";

  if (!strcmp(c, "GET") && n == 2) {
    replyBatchBegin();  // ~600 bytes: one datagram
    reply(r, "R,STATE,%d,%s,%03X", gaitOk ? 1 : 0, modeName(), calOkMask);
    for (int ch = 0; ch < 12; ch++)
      reply(r, "R,CAL,%d,%.1f,%.2f,%d,%.0f,%.0f", ch, calCenter[ch], calSlope[ch], (calOkMask >> ch) & 1,
            assemblyUs[ch], currentUs[ch]);
    reply(r, "R,TRIM,%.2f,%.1f,%.1f,%.1f,%.1f", pitchTrimDeg, legTrimMm[0], legTrimMm[1], legTrimMm[2], legTrimMm[3]);
    reply(r, "R,END");
    replyBatchSend(r);
  } else if (!strcmp(c, "OFFSET") && n == 4) {
    int ch = atoi(t[2]);
    float d = atof(t[3]);
    if (ch < 0 || ch > 11 || fabsf(d) > 10.0f) { reply(r, "R,ERR,usage: K OFFSET <ch 0-11> <deg, max 10>"); return; }
    if (mode == MODE_WALK || (mode == MODE_STAND && !gait.idle())) {
      reply(r, "R,ERR,stop walking first");
      return;
    }
    // Same joint angle, shifted pulse: the joint moves by d (URDF sign). The
    // stance / sit pose re-sends it next tick, so the change is visible live.
    if (!setServoCal(ch, calCenter[ch] + calSlope[ch] * d * (float)M_PI / 180.0f, calSlope[ch])) {
      reply(r, "R,ERR,ch%d %s: that would put the stance outside the servo's 500-2500 us range", ch,
            channelName(ch));
      return;
    }
    reply(r, "R,OK,ch%d %s %+.2f deg, saved", ch, channelName(ch), d);
  } else if (!strcmp(c, "IDLE") && n == 2) {
    if (mode == MODE_SIT) { reply(r, "R,ERR,sitting: stand up first"); return; }
    goIdle();
    reply(r, "R,OK,moving to the idle pose: legs straight down, upper legs vertical, knees at a right angle");
  } else if (!strcmp(c, "NUDGE") && n == 4) {
    int ch = atoi(t[2]);
    float d = atof(t[3]);
    if (ch < 0 || ch > 11 || fabsf(d) > 10.0f) { reply(r, "R,ERR,usage: K NUDGE <ch 0-11> <servo deg, max 10>"); return; }
    if (mode == MODE_SIT) { reply(r, "R,ERR,sitting: stand up first"); return; }
    enterManual();
    targetUs[ch] = constrain(targetUs[ch] + d * (US_ABS_MAX - US_ABS_MIN) / 180.0f, (float)US_ABS_MIN, (float)US_ABS_MAX);
    reply(r, "R,OK,ch%d %s servo %.2f deg (%.0f us)", ch, channelName(ch),
          (targetUs[ch] - US_ABS_MIN) * 180.0f / (US_ABS_MAX - US_ABS_MIN), targetUs[ch]);
  } else if (!strcmp(c, "SETIDLE") && n == 3) {
    bool all = !strcmp(t[2], "all");
    int ch = all ? -1 : atoi(t[2]);
    if (!all && (ch < 0 || ch > 11 || !isdigit((unsigned char)t[2][0]))) {
      reply(r, "R,ERR,usage: K SETIDLE <ch 0-11 | all>");
      return;
    }
    if (mode != MODE_MANUAL) { reply(r, "R,ERR,move to the idle pose first (idle / K,IDLE)"); return; }
    for (int c2 = 0; c2 < 12; c2++) {
      if ((all || c2 == ch) && fabsf(currentUs[c2] - targetUs[c2]) > 1.0f) {
        reply(r, "R,ERR,ch%d %s is still moving - wait a moment", c2, channelName(c2));
        return;
      }
    }
    int done = 0, failed = -1;
    for (int c2 = 0; c2 < 12; c2++) {
      if (!all && c2 != ch) continue;
      if (setIdle(c2)) done++;
      else if (failed < 0) failed = c2;
    }
    if (failed >= 0) {
      reply(r, "R,ERR,%d set; ch%d %s refused: from this idle pose its stance needs a pulse outside 500-2500 us - "
            "refit the horn", done, failed, channelName(failed));
      return;
    }
    reply(r, "R,OK,%d idle pose%s saved, gait %s - send home to stand up", done, done == 1 ? "" : "s",
          gaitOk ? "ready" : "blocked");
  } else if (!strcmp(c, "SERVO") && n == 4) {
    int ch = atoi(t[2]);
    float deg = atof(t[3]);
    if (ch < 0 || ch > 11 || deg < 0 || deg > 180) { reply(r, "R,ERR,usage: K SERVO <ch 0-11> <deg 0-180>"); return; }
    if (mode == MODE_SIT) { reply(r, "R,ERR,sitting: stand up first"); return; }
    enterManual();
    targetUs[ch] = degToUs(deg);
    reply(r, "R,OK,ch%d %s -> %.1f deg (%.0f us)", ch, channelName(ch), deg, targetUs[ch]);
  } else if (!strcmp(c, "ASSEMBLE") && n == 4) {
    float deg = atof(t[2]);
    bool all = !strcmp(t[3], "all");
    int jt = all ? -1 : parseJoint(t[3]);
    if (deg < 0 || deg > 180 || (!all && jt < 0)) {
      reply(r, "R,ERR,usage: K ASSEMBLE <deg 0-180> <all|shoulder|hip|knee>");
      return;
    }
    if (mode == MODE_SIT) { reply(r, "R,ERR,sitting: stand up first"); return; }
    enterManual();
    for (int j = 0; j < NUM_JOINTS; j++) {
      if (!all && j % 3 != jt) continue;
      int ch = channelOf(j);
      targetUs[ch] = assemblyUs[ch] = degToUs(deg);
    }
    saveConfig();
    reply(r, "R,OK,%s at %.1f deg: fit the horns, then Finish and fine adjust", t[3], deg);
  } else if (!strcmp(c, "CAL") && n == 5) {
    int ch = atoi(t[2]);
    float center = atof(t[3]), slope = atof(t[4]);
    if (ch < 0 || ch > 11) { reply(r, "R,ERR,usage: K CAL <ch 0-11> <center us> <slope us/rad>"); return; }
    if (mode != MODE_MANUAL) { reply(r, "R,ERR,calibrate in manual mode (move a servo first)"); return; }
    if (!scaleOk(slope)) {
      reply(r, "R,ERR,scale %.0f us/rad is not within %.0f%% of %.0f: remeasure", slope, SCALE_TOLERANCE * 100,
            US_PER_RAD_NOMINAL);
      return;
    }
    if (!setServoCal(ch, center, slope)) {
      reply(r, "R,ERR,ch%d %s: with this calibration the stance needs a pulse outside 500-2500 us - "
            "refit the horn", ch, channelName(ch));
      return;
    }
    reply(r, "R,OK,ch%d %s calibrated and saved, gait %s", ch, channelName(ch), gaitOk ? "ready" : "blocked");
  } else if (!strcmp(c, "TRIM") && n == 7) {
    if (!gaitOk || mode != MODE_STAND || !gait.idle()) {
      reply(r, "R,ERR,trims only while standing still (and the calibration checks pass)");
      return;
    }
    float mm[4] = {(float)atof(t[3]), (float)atof(t[4]), (float)atof(t[5]), (float)atof(t[6])};
    if (!applyStanceTrim(atof(t[2]), mm)) {
      reply(r, "R,ERR,trim rejected (pitch max %.0f deg, legs max %.0f mm, or a joint limit)", PITCH_TRIM_MAX_DEG,
            LEG_TRIM_MAX_MM);
      return;
    }
    saveConfig();
    reply(r, "R,OK,trims saved");
  } else if (!strcmp(c, "HOME") && n == 2) {
    if (mode == MODE_SIT) {
      startPose(homeQ, true);
    } else if (!goHome()) {
      reply(r, "R,ERR,gait blocked: %d of 12 servos fail the calibration checks (see K,GET)", 12 - okCount());
      return;
    }
    reply(r, "R,OK,standing up");
  } else {
    reply(r, "R,ERR,unknown config command");
  }
}

void handleSerialLine(const String& line) {
  char buf[64];
  line.toCharArray(buf, sizeof(buf));
  if (buf[0] == 'K' && buf[1] == ',') {  // config command, replies printed here
    handleConfig(buf, Reply{false, IPAddress(0, 0, 0, 0), 0});
    return;
  }
  char cmd[12] = "", a[12] = "", b[12] = "", c[12] = "";
  int n = sscanf(buf, "%11s %11s %11s %11s", cmd, a, b, c);
  if (n <= 0) return;

  if (!strcmp(cmd, "idle") && n == 1) {
    char k[] = "K,IDLE";
    handleConfig(k, Reply{false, IPAddress(0, 0, 0, 0), 0});
  } else if ((!strcmp(cmd, "nudge") && n == 4) || (!strcmp(cmd, "setidle") && (n == 2 || n == 3))) {
    char k[40];
    if (n == 2) {
      if (strcmp(a, "all")) { Serial.println("usage: setidle <leg> <joint> | setidle all"); return; }
      snprintf(k, sizeof(k), "K,SETIDLE,all");
    } else {
      int leg = parseLeg(a), jt = parseJoint(b);
      if (leg < 0 || jt < 0) { Serial.println("usage: nudge <FL|FR|RL|RR> <shoulder|hip|knee> <deg> | setidle <leg> <joint>"); return; }
      int ch = channelOf(leg * 3 + jt);
      if (n == 4) snprintf(k, sizeof(k), "K,NUDGE,%d,%s", ch, c);
      else snprintf(k, sizeof(k), "K,SETIDLE,%d", ch);
    }
    handleConfig(k, Reply{false, IPAddress(0, 0, 0, 0), 0});
  } else if (!strcmp(cmd, "pos")) {
    printPos();
  } else if (!strcmp(cmd, "home") && mode == MODE_SIT) {
    startPose(homeQ, true);  // a slow stand-up, not a slew-limited jump
    Serial.println("standing up");
  } else if (!strcmp(cmd, "home")) {
    goHome();
    Serial.println("-> home");
  } else if (!strcmp(cmd, "jog") && n == 3) {
    int ch = atoi(a);
    float us = atof(b);
    if (ch < 0 || ch > 11) { Serial.println("ch must be 0..11"); return; }
    enterManual();
    targetUs[ch] = constrain(us, (float)US_ABS_MIN, (float)US_ABS_MAX);
    Serial.printf("ch%d -> %.0f us\n", ch, targetUs[ch]);
  } else if (!strcmp(cmd, "q") && n == 4) {
    int leg = parseLeg(a), jt = parseJoint(b);
    if (leg < 0 || jt < 0) { Serial.println("usage: q <FL|FR|RL|RR> <shoulder|hip|knee> <deg>"); return; }
    if (!gaitOk) { Serial.println("calibration invalid (see boot message), use jog"); return; }
    enterManual();
    int j = leg * 3 + jt;
    float qj = homeQ[j] + atof(c) * (float)M_PI / 180.0f;
    targetUs[channelOf(j)] = jointToUs(j, qj);
    Serial.printf("joint %d (ch%d) q = %.4f rad -> %.0f us  [sim: same joint, %.4f rad]\n",
                  j, channelOf(j), qj, targetUs[channelOf(j)], qj);
  } else if (!strcmp(cmd, "ik") && n == 4) {
    float x = atof(a), y = atof(b), z = atof(c), qq[3];
    for (int leg = 0; leg < 4; leg++) {
      if (solveLeg(x, y, z, leg, qq))
        Serial.printf("leg %d: %.4f %.4f %.4f rad\n", leg, qq[0], qq[1], qq[2]);
      else
        Serial.printf("leg %d: unreachable\n", leg);
    }
  } else if (!strcmp(cmd, "sit") && (n == 1 || n == 3)) {
    if (!gaitOk) { Serial.println("gait blocked: calibration check failed (K,GET)"); return; }
    if (mode == MODE_SIT && restPose) { Serial.println("lying down: send `stand` first"); return; }
    if (mode != MODE_SIT && (mode != MODE_STAND || !gait.idle())) {
      Serial.println("sit only from standing still: send `stop`, wait, retry");
      return;
    }
    float p = n == 3 ? atof(a) : SIT_PITCH_DEG, k = n == 3 ? atof(b) : SIT_REAR_KNEE_DEG;
    float qs[NUM_JOINTS];
    if (!computeSitQ(p, k, qs)) {
      Serial.printf("sit %.0f %.0f rejected (pitch 0..45, or a leg can't reach / leaves its limits)\n", p, k);
      return;
    }
    sitFromSerial = true;
    startPose(qs, false);
    Serial.printf("sitting: pitch %.0f deg, rear knee %.0f deg (`stand` to get up)\n", p, k);
  } else if (!strcmp(cmd, "rest") && n == 1) {
    if (!gaitOk) { Serial.println("gait blocked: calibration check failed (K,GET)"); return; }
    if (mode != MODE_STAND || !gait.idle()) {
      Serial.println("rest only from standing still: send `stop` (or `stand`), wait, retry");
      return;
    }
    float qr[NUM_JOINTS];
    if (!computeRestQ(qr)) { Serial.println("rest rejected: a knee would leave its limits"); return; }
    sitFromSerial = true;
    startPose(qr, false, true);
    Serial.printf("lying down: knees %.0f %.0f %.0f %.0f deg (`stand` to get up)\n", qr[KNEE] * 57.2958f,
                  qr[3 + KNEE] * 57.2958f, qr[6 + KNEE] * 57.2958f, qr[9 + KNEE] * 57.2958f);
  } else if (!strcmp(cmd, "stand")) {
    if (mode != MODE_SIT) { Serial.println("not sitting or resting"); return; }
    startPose(homeQ, true);
    Serial.println("standing up");
  } else if (!strcmp(cmd, "walk") && n == 4) {
    if (mode == MODE_SIT) { Serial.println("sitting: send `stand` first"); return; }
    if (!gaitOk) { Serial.println("gait blocked: calibration check failed (K,GET), use jog"); return; }
    mode = MODE_WALK;
    cmdVx = constrain(atof(a), -MAX_VX, MAX_VX);
    cmdVy = constrain(atof(b), -MAX_VY, MAX_VY);
    cmdWz = constrain(atof(c), -MAX_WZ, MAX_WZ);
    walkTestUntilMs = millis() + WALK_TEST_MS;
    Serial.printf("walk test %.2f %.2f %.2f for %d ms\n", cmdVx, cmdVy, cmdWz, WALK_TEST_MS);
  } else if (!strcmp(cmd, "trim")) {
    if (n == 2) {
      if (!gaitOk) { Serial.println("gait blocked: calibration check failed (K,GET)"); return; }
      if (mode != MODE_STAND || !gait.idle()) { Serial.println("trim only while standing: send `stop`, wait, retry"); return; }
      if (!applyStanceTrim(atof(a), legTrimMm)) {
        Serial.printf("trim %.1f rejected (max %.0f deg, or a rear joint would leave its limits)\n",
                      atof(a), PITCH_TRIM_MAX_DEG);
        return;
      }
      saveConfig();
    }
    Serial.printf("pitch trim %+.1f deg (+ = nose up): rear feet raised %.1f mm, front unchanged\n",
                  pitchTrimDeg, 1000.0f * rearLiftM(pitchTrimDeg));
  } else if (!strcmp(cmd, "leg") && (n == 1 || n == 3)) {
    if (n == 3) {
      int leg = parseLeg(a);
      if (leg < 0) { Serial.println("usage: leg <FL|FR|RL|RR> <mm>  (+ = longer leg)"); return; }
      if (!gaitOk) { Serial.println("gait blocked: calibration check failed (K,GET)"); return; }
      if (mode != MODE_STAND || !gait.idle()) { Serial.println("leg trim only while standing: send `stop`, wait, retry"); return; }
      float mm[4];
      for (int i = 0; i < 4; i++) mm[i] = legTrimMm[i];
      mm[leg] = atof(b);
      if (!applyStanceTrim(pitchTrimDeg, mm)) {
        Serial.printf("leg %s %.1f rejected (max %.0f mm, or a joint would leave its limits)\n",
                      a, atof(b), LEG_TRIM_MAX_MM);
        return;
      }
      saveConfig();
    }
    Serial.printf("leg trim mm (+ = longer): FL %+.1f  FR %+.1f  RL %+.1f  RR %+.1f\n",
                  legTrimMm[0], legTrimMm[1], legTrimMm[2], legTrimMm[3]);
  } else if (!strcmp(cmd, "stop")) {
    cmdVx = cmdVy = cmdWz = 0;
    walkTestUntilMs = 0;
    if (mode == MODE_WALK) mode = MODE_STAND;
    Serial.println("stopped");
  } else if (!strcmp(cmd, "off")) {
    pwmOn = false;
    for (int ch = 0; ch < 12; ch++) pwm.setPWM(ch, 0, 0);
    Serial.println("PWM OFF (servos limp)");
  } else if (!strcmp(cmd, "on")) {
    pwmOn = true;
    for (int ch = 0; ch < 12; ch++) writeChannel(ch, currentUs[ch]);
    Serial.println("PWM ON");
  } else if (!strcmp(cmd, "imu")) {
    // Mounting check: tilt the nose down -> pitch +, lift the left side -> roll +,
    // turn left -> heading +. A wrong sign means a wrong IMU_SIGN entry.
    if (!imuPresent) { Serial.println("no MPU6050 found at boot: heading hold off"); return; }
    Serial.printf("roll %+.1f  pitch %+.1f  heading %+.1f deg  yaw rate %+.3f rad/s  "
                  "gyro bias %+.4f rad/s  %s\n",
                  imu.roll() * 57.2958f, imu.pitch() * 57.2958f, imu.heading() * 57.2958f,
                  imu.yawRate(), imu.bias(), millis() - lastImuOkMs < IMU_TIMEOUT_MS ? "ok" : "STALE");
  } else {
    Serial.println("commands: pos | home | jog <ch> <us> | q <leg> <joint> <deg> | "
                   "ik <x> <y> <z> | walk <vx> <vy> <wz> | trim [deg] | leg [FL|FR|RL|RR mm] | sit [pitch knee] | rest | stand | stop | off | on | imu | idle | nudge <leg> <joint> <deg> | "
                   "setidle <leg> <joint>|all | K,GET|OFFSET|IDLE|NUDGE|SETIDLE|SERVO|ASSEMBLE|CAL|TRIM|HOME");
  }
}

void pollSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (serialLine.length()) handleSerialLine(serialLine);
      serialLine = "";
    } else if (serialLine.length() < 63) {
      serialLine += ch;
    }
  }
}

// ============================================================================
// Setup / loop
// ============================================================================
void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  pwm.begin();
  pwm.setOscillatorFrequency(PCA9685_OSC_HZ);
  pwm.setPWMFreq(50);

  // Calibration first (flash, fast), then the servos straight to the stance,
  // or while a calibration check fails to their assembly pulses (manual mode:
  // slow moves, UDP walking ignored, the gait stays off).
  loadConfig();
  refreshModel();
  for (int j = 0; j < NUM_JOINTS; j++) {
    int ch = channelOf(j);
    q[j] = homeQ[j];
    currentUs[ch] = targetUs[ch] = gaitOk ? jointToUs(j, homeQ[j]) : assemblyUs[ch];
    writeChannel(ch, currentUs[ch]);
  }
  if (!gaitOk) mode = MODE_MANUAL;

  // After pwm.begin(), which may re-init the bus: 400 kHz so 250 Hz IMU
  // reads and the servo updates share it comfortably.
  Wire.setClock(400000);
  imuPresent = imuBegin();
  Serial.println(imuPresent ? "MPU6050 found: heading hold on (keep still ~1 s to learn gyro bias)"
                            : "no MPU6050 at 0x68: heading hold off, turning open-loop");

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  // No modem power-save: sleeping between beacons delays each command by up
  // to ~100 ms and drops packets. A walking robot needs the radio awake.
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);  // non-blocking: serial console works without WiFi

  Serial.println("SpotMicro ready: at home. Type `help` for serial commands.");
  printPos();
  lastTickMs = millis();
}

void loop() {
  pollSerial();
  updateWifi();
  pollUdp();
  pollImu();

  uint32_t now = millis();
  if (now - lastTickMs >= TICK_MS) {
    float dt = (now - lastTickMs) / 1000.0f;
    lastTickMs = now;
    controlTick(dt);
    applySlew();
  }
  if (now - lastStatusMs >= STATUS_MS) {
    lastStatusMs = now;
    sendStatus();
  }
}
