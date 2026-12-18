#include "motor.h"

#include <Arduino.h>
#include <math.h>

#include "board_pins.h"
#include "config.h"

#ifdef MOTORS
#include <AlfredoDShot.h>
static AlfredoDShot s_esc[2];
#endif

static_assert(MOTOR_MAX_THROTTLE > 0.0f && MOTOR_MAX_THROTTLE <= 1.0f, "MOTOR_MAX_THROTTLE in (0, 1]");
static_assert(MOTOR_AGGRESSION >= 0.0f && MOTOR_AGGRESSION <= 1.0f, "MOTOR_AGGRESSION in [0, 1]");
static_assert(MOTOR_SPINUP_MIN_US < MOTOR_SPINUP_MAX_US, "MOTOR_SPINUP_MIN_US must be below MOTOR_SPINUP_MAX_US");
static_assert(MOTOR_1_DIRECTION == 1 || MOTOR_1_DIRECTION == -1, "MOTOR_1_DIRECTION is +1 or -1");
static_assert(MOTOR_2_DIRECTION == 1 || MOTOR_2_DIRECTION == -1, "MOTOR_2_DIRECTION is +1 or -1");
static_assert(MOTOR_MODE_LOW_US < MOTOR_MODE_HIGH_US, "MOTOR_MODE_LOW_US must be below MOTOR_MODE_HIGH_US");
static_assert(TANK_DEAD_ZONE_US >= 0 && TANK_DEAD_ZONE_US < 500, "TANK_DEAD_ZONE_US in [0, 500)");
static_assert(TANK_MAX_THROTTLE > 0.0f && TANK_MAX_THROTTLE <= 1.0f, "TANK_MAX_THROTTLE in (0, 1]");
static_assert(MOTOR_STOP_LOGIC == 0 || MOTOR_STOP_LOGIC == 1, "MOTOR_STOP_LOGIC is 0 (original) or 1 (pulse)");
static_assert(MOTOR_TRANSLATION_DEAD_ZONE >= 0.0f && MOTOR_TRANSLATION_DEAD_ZONE < 1.0f, "MOTOR_TRANSLATION_DEAD_ZONE in [0, 1)");
static_assert(MOTOR_PULSE_FRACTION > 0.0f && MOTOR_PULSE_FRACTION <= 0.5f, "MOTOR_PULSE_FRACTION in (0, 0.5]");
static_assert(MOTOR_PULSE_DECEL_TARGET >= -1.0f && MOTOR_PULSE_DECEL_TARGET <= 1.0f, "MOTOR_PULSE_DECEL_TARGET in [-1, 1]");
static_assert(MOTOR_PULSE_ACCEL_TARGET >= -1.0f && MOTOR_PULSE_ACCEL_TARGET <= 1.0f, "MOTOR_PULSE_ACCEL_TARGET in [-1, 1]");
static_assert(MOTOR_SIM_SEND_US >= 0 && MOTOR_SIM_SEND_US <= 1000, "MOTOR_SIM_SEND_US in [0, 1000]");

static const int kPins[2] = {PIN_DSHOT_1, PIN_DSHOT_2};
static const float kDirection[2] = {(float)MOTOR_1_DIRECTION, (float)MOTOR_2_DIRECTION};
static const float kRadPerDeg = 0.01745329f;

static MotorInputs  s_in;        // the registers
static MotorOutputs s_out;
static MotorOutputs s_shared;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

#ifdef BENCH_SIM
// Bench profiling: time spent inside the per-ESC send (real RMT or simulated)
static volatile uint32_t s_benchSendSumUs = 0, s_benchSendMaxUs = 0, s_benchSendN = 0;
void motorBenchSendStats(uint32_t &sumUs, uint32_t &maxUs, uint32_t &n, bool reset) {
  sumUs = s_benchSendSumUs;
  maxUs = s_benchSendMaxUs;
  n = s_benchSendN;
  if (reset) s_benchSendSumUs = s_benchSendMaxUs = s_benchSendN = 0;
}
#endif

// Signed throttle -> AM32 3D frame. Same mapping as test_dshot / PWMtodShot.
static uint16_t toDshot3D(float t) {
  t = clampf(t, -MOTOR_MAX_THROTTLE, MOTOR_MAX_THROTTLE);
  if (fabsf(t) < 1e-4f) return 0;                           // stop
  if (t < 0) return 48 + (uint16_t)(-t * 999.0f + 0.5f);   // 48..1047 reverse
  return 1049 + (uint16_t)(t * 998.0f + 0.5f);             // 1049..2047 forward
}

// Applies the per-motor direction and the hard clamp, then sends
static void sendFrames(const float throttle[2]) {
  for (int i = 0; i < 2; i++) {
    float t = throttle[i] * kDirection[i] + 0.0f;  // + 0.0f turns -0 into +0 for the telemetry
    s_out.throttle[i] = clampf(t, -MOTOR_MAX_THROTTLE, MOTOR_MAX_THROTTLE);
    s_out.dshot[i] = toDshot3D(s_out.throttle[i]);
#ifdef BENCH_SIM
    int64_t tSend = esp_timer_get_time();
#endif
#ifdef MOTORS
    s_esc[i].send(s_out.dshot[i]);
    s_out.armed[i] = s_esc[i].isArmed();
#else
    // Bench without ESCs: stand in for the frame's wire time so loop-rate
    // measurements include it (one blocking frame per ESC, worst case)
#if MOTOR_SIM_SEND_US > 0
    delayMicroseconds(MOTOR_SIM_SEND_US);
#endif
    s_out.armed[i] = true;  // nothing to arm without ESC output
#endif
#ifdef BENCH_SIM
    uint32_t dUs = (uint32_t)(esp_timer_get_time() - tSend);
    s_benchSendSumUs = s_benchSendSumUs + dUs;
    s_benchSendN = s_benchSendN + 1;
    if (dUs > s_benchSendMaxUs) s_benchSendMaxUs = dUs;
#endif
  }
  s_out.frames++;
  portENTER_CRITICAL(&s_lock);
  s_shared = s_out;
  portEXIT_CRITICAL(&s_lock);
}

bool motorInit() {
  memset(&s_in, 0, sizeof(s_in));
  memset(&s_out, 0, sizeof(s_out));
  bool ok = true;
  s_out.rmtChannel[0] = s_out.rmtChannel[1] = -1;
#ifdef MOTORS
  for (int i = 0; i < 2; i++) {
    if (!s_esc[i].begin(kPins[i], MOTOR_DSHOT_RATE, MOTOR_DSHOT_BIDIR != 0, MOTOR_POLES)) ok = false;
#if MOTOR_DSHOT_DIRECT && !MOTOR_DSHOT_BIDIR
    if (ok && s_esc[i].enableDirectSend()) s_out.rmtChannel[i] = (int8_t)s_esc[i].directChannel();
#endif
  }
#endif
  portENTER_CRITICAL(&s_lock);
  s_shared = s_out;
  portEXIT_CRITICAL(&s_lock);
  return ok;
}

float motorSpinupFromUs(int us) {
  if (us < MOTOR_SPINUP_MIN_US) return 0.0f;  // dead zone: stopped, lets the ESCs arm
  float t = (float)(us - MOTOR_SPINUP_MIN_US) / (float)(MOTOR_SPINUP_MAX_US - MOTOR_SPINUP_MIN_US);
  return clampf(t, 0.0f, 1.0f);
}

float motorTankAxisFromUs(int us) {
  int d = us - 1500;
  int mag = d < 0 ? -d : d;
  if (mag <= TANK_DEAD_ZONE_US) return 0.0f;
  float a = (float)(mag - TANK_DEAD_ZONE_US) / (float)(500 - TANK_DEAD_ZONE_US);
  a = clampf(a, 0.0f, 1.0f);
  return d < 0 ? -a : a;
}

MotorMode motorModeFromUs(int us) {
  if (us < MOTOR_MODE_LOW_US) return MOTOR_MODE_POS1;
  if (us > MOTOR_MODE_HIGH_US) return MOTOR_MODE_POS3;
  return MOTOR_MODE_POS2;
}

int motorSpinSign(MotorMode mode) { return mode == MOTOR_MODE_MELTY_FLIPPED ? -1 : 1; }

void motorSetMode(MotorMode mode) { s_in.mode = mode; }

void motorSetInputs(float spinup, float headingRelDeg, float translation) {
  s_in.spinup = clampf(spinup, -1.0f, 1.0f);
  s_in.translation = clampf(translation, 0.0f, 1.0f);
  float rel = headingRelDeg;
  if (rel < 0.0f) rel += 360.0f;
  else if (rel >= 360.0f) rel -= 360.0f;
  s_in.headingRelDeg = clampf(rel, 0.0f, 360.0f);
}

float motorHeadingCos(const MotorInputs &in) {
  return in.translation > 0.0f ? cosf(kRadPerDeg * in.headingRelDeg) : 0.0f;
}

void motorSetTankInputs(float x, float y) {
  s_in.tankX = clampf(x, -1.0f, 1.0f);
  s_in.tankY = clampf(y, -1.0f, 1.0f);
}

// Tank: y drives both the same way, x turns them against each other
static void tankLogic(const MotorInputs &in) {
  float left = TANK_GAIN_DRIVE * in.tankY + TANK_GAIN_TURN * in.tankX;
  float right = TANK_GAIN_DRIVE * in.tankY - TANK_GAIN_TURN * in.tankX;
  float t[2] = {clampf(left, -1.0f, 1.0f) * TANK_MAX_THROTTLE, clampf(right, -1.0f, 1.0f) * TANK_MAX_THROTTLE};
  s_out.D = s_out.M = s_out.modulation = 0.0f;
  sendFrames(t);
}

// Translation demand D (shared by both algorithms): |stick| (already capped
// at 1, so corners equal edges) -> 0 inside the dead zone, linear to 1 at the
// edge, optionally squared
static float translationDemand(const MotorInputs &in) {
  float ramp = (in.translation - MOTOR_TRANSLATION_DEAD_ZONE) / (1.0f - MOTOR_TRANSLATION_DEAD_ZONE);
  ramp = clampf(ramp, 0.0f, 1.0f);
#if MOTOR_TRANSLATION_SQUARED
  return ramp * ramp;
#else
  return ramp;
#endif
}

#if MOTOR_STOP_LOGIC == 1
// Melty Brain Kit translate(): two pulses per revolution, each lasting
// MOTOR_PULSE_FRACTION of a rotation. The kit keys its pulse off a time since
// the heading zero crossing; here the heading estimate itself provides the
// angle, so the pulse is placed directly on the heading-relative angle and
// centred on the stick direction (where the legacy logic put its modulation,
// so the tuned LED arc / heading offsets carry over).
//
// Inside a pulse, with t = D in [0, 1] (the kit's transpeed / 100):
//   slowing motor  = spin + (DECEL_TARGET * sign - spin) * t   (kit: map(t, 0, 100, spinspeed, 0))
//   speeding motor = spin + (ACCEL_TARGET * sign - spin) * t   (kit: map(t, 0, 100, spinspeed, 1000))
// where sign is the spin throttle's sign, so a reversed spin ramps towards
// -ACCEL_TARGET like the kit's "reversed" branch. Outside a pulse both motors
// sit at the spin throttle (kit: spin()).
static void pulseLogic(const MotorInputs &in, float D, float t[2], float &M, float &modulation) {
  const float halfWidth = 180.0f * MOTOR_PULSE_FRACTION;  // pulse spans +-halfWidth about its centre
  float rel = in.headingRelDeg;                           // [0, 360)
  float dist0 = rel > 180.0f ? 360.0f - rel : rel;        // angular distance to 0 deg
  float dist180 = fabsf(rel - 180.0f);                    // angular distance to 180 deg

  M = 0.0f;
  if (D > 0.0f && fabsf(in.spinup) > MOTOR_SPINUP_DEAD_ZONE) {
    if (dist0 <= halfWidth) M = 1.0f;         // pulse 1: motor 1 slows, motor 2 speeds up
    else if (dist180 <= halfWidth) M = -1.0f; // pulse 2: roles swapped
  }

  float spin = in.spinup;
  t[0] = t[1] = spin;
  modulation = 0.0f;
  if (M != 0.0f) {
    float sign = spin < 0.0f ? -1.0f : 1.0f;
    float slow = spin + (MOTOR_PULSE_DECEL_TARGET * sign - spin) * D;
    float fast = spin + (MOTOR_PULSE_ACCEL_TARGET * sign - spin) * D;
    t[0] = M > 0.0f ? slow : fast;
    t[1] = M > 0.0f ? fast : slow;
    modulation = t[0] - spin;
  }
}
#else
// Original stopLogic (original_code/Motor_Control.ino): symmetric dip/rise of
// D*spinup while |heading . stick| is above MOTOR_HEADING_THRESHOLD (same arc
// either side of the heading); outside the arc both motors sit at spinup.
static void legacyLogic(const MotorInputs &in, float D, float t[2], float &M, float &modulation) {
  float headingCos = motorHeadingCos(in);
  // TEMPORARY (2026-12-17 bench test): the threshold arc is commented out so
  // the modulation follows the cosine smoothly over the whole revolution.
  // Restore the block below to get the original +-1 arc back.
  M = headingCos;
  // M = 0.0f;
  // if (headingCos > MOTOR_HEADING_THRESHOLD) M = 1.0f;
  // else if (-headingCos > MOTOR_HEADING_THRESHOLD) M = -1.0f;

#if MOTOR_REVERSE_THROTTLE
  float amplitude = MOTOR_AGGRESSION * (fabsf(in.spinup) + 1.0f);
#else
  float amplitude = -MOTOR_AGGRESSION;
#endif
  modulation = M * D * in.spinup * amplitude;

  t[0] = t[1] = in.spinup;
  if (fabsf(in.spinup) > MOTOR_SPINUP_DEAD_ZONE) {
    t[0] += modulation;
    t[1] -= modulation;
  }
}
#endif

void motorStopLogic() {
  const MotorInputs in = s_in;
  s_out.in = in;
  s_out.killed = false;

  if (in.mode == MOTOR_MODE_TANK) {
    tankLogic(in);
    return;
  }

  float D = translationDemand(in);
  float M, modulation;
  float t[2];
#if MOTOR_STOP_LOGIC == 1
  pulseLogic(in, D, t, M, modulation);
#else
  legacyLogic(in, D, t, M, modulation);
#endif

  // Melty: the motors run against each other (motor 1 = -(spinup + mod),
  // motor 2 = +(spinup - mod), as in the old code); flipped mode negates both,
  // which also reverses the robot's spin
  t[0] = -t[0];
  if (in.mode == MOTOR_MODE_MELTY_FLIPPED) {
    t[0] = -t[0];
    t[1] = -t[1];
  }
  for (int i = 0; i < 2; i++) t[i] = clampf(t[i], -1.0f, 1.0f);

  s_out.D = D;
  s_out.M = M;
  s_out.modulation = modulation;
  sendFrames(t);
}

void motorKill() {
  s_out.killed = true;
  s_out.D = s_out.M = s_out.modulation = 0.0f;
  const float zero[2] = {0.0f, 0.0f};
  sendFrames(zero);
}

MotorOutputs motorGet() {
  MotorOutputs copy;
  portENTER_CRITICAL(&s_lock);
  copy = s_shared;
  portEXIT_CRITICAL(&s_lock);
  return copy;
}
