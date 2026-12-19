#include "heading.h"

#include <Arduino.h>
#include <math.h>

#include "config.h"

static_assert(HEADING_IMU_INDEX >= 0 && HEADING_IMU_INDEX < IMU_COUNT, "HEADING_IMU_INDEX out of range");
static_assert(HEADING_AXIS == 0 || HEADING_AXIS == 1, "HEADING_AXIS is 0 (X) or 1 (Y); Z points up");
static_assert(HEADING_K_MIN > 0.0f && HEADING_K_MAX > 0.0f, "HEADING_K_MIN/MAX must be positive (min > max just reverses S1)");

static const float kRadPerDeg = 0.01745329f;

static HeadingState s_state;
static HeadingState s_shared;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t     s_lastImuSeq = 0;
static uint32_t     s_lastUs = 0;
static bool         s_haveTime = false;

void headingReset() {
  memset(&s_state, 0, sizeof(s_state));
  s_lastImuSeq = 0;
  s_haveTime = false;
  s_state.imuIndex = -1;
  portENTER_CRITICAL(&s_lock);
  s_shared = s_state;
  portEXIT_CRITICAL(&s_lock);
}

void headingUpdate(const ImuState &imu, float trimAxis, int spinSign, uint32_t nowUs) {
  // New IMU sample: run the low-pass once, like the old 20 ms read.
  // Source IMU: HEADING_IMU_INDEX if it answered at init, else the other one
  // (board 1's 0x6A is dead), else none: the heading then stays put.
  if (imu.seq != s_lastImuSeq) {
    s_lastImuSeq = imu.seq;
    int idx = -1;
    if (imu.imu[HEADING_IMU_INDEX].present) idx = HEADING_IMU_INDEX;
    else {
      for (int i = 0; i < IMU_COUNT; i++)
        if (imu.imu[i].present) { idx = i; break; }
    }
    s_state.imuIndex = (int8_t)idx;
    if (idx >= 0) {
      const ImuSample &s = imu.imu[idx];
#if HEADING_USE_HIGH_G
      float a = s.accelHg[HEADING_AXIS];
#else
      float a = s.accel[HEADING_AXIS];
#endif
      s_state.accel = (1.0f - HEADING_LOW_PASS_RATIO) * s_state.accel + HEADING_LOW_PASS_RATIO * a;
      s_state.samples++;
    }
  }

  // Dead zone, then rate = K * sqrt(|a|) with K set by CH10 across [K_MIN, K_MAX]
  float a = fabsf(s_state.accel) < HEADING_ACCEL_DEAD_ZONE ? 0.0f : fabsf(s_state.accel);
  s_state.k = HEADING_K_MIN + (HEADING_K_MAX - HEADING_K_MIN) * 0.5f * (trimAxis + 1.0f);
  s_state.rateDps = s_state.k * sqrtf(a);

  // Integrate over the real loop period
  if (s_haveTime) {
    float dt = (float)(nowUs - s_lastUs) * 1e-6f;
    float step = (spinSign < 0 ? -s_state.rateDps : s_state.rateDps) * dt;
    float h = s_state.headingDeg + step;
    // Wrap by subtraction: a step is far below 360 deg, and fmodf is a slow
    // software routine on this core
    while (h >= 360.0f) h -= 360.0f;
    while (h < 0.0f) h += 360.0f;
    s_state.headingDeg = h;
  }
  s_lastUs = nowUs;
  s_haveTime = true;
  s_state.spinSign = (int8_t)(spinSign < 0 ? -1 : 1);

  portENTER_CRITICAL(&s_lock);
  s_shared = s_state;
  portEXIT_CRITICAL(&s_lock);
}

float headingDot(float tx, float ty) {
  float mag = sqrtf(tx * tx + ty * ty);
  if (mag == 0.0f) return 0.0f;
  float hx = cosf(kRadPerDeg * s_state.headingDeg);
  float hy = sinf(kRadPerDeg * s_state.headingDeg);
  return (tx * hx + ty * hy) / mag;
}

float headingRelativeDeg(float tx, float ty) {
  if (tx == 0.0f && ty == 0.0f) return 0.0f;
  float stickDeg = atan2f(ty, tx) * (180.0f / 3.14159265f);  // (-180, 180]
  float rel = s_state.headingDeg - stickDeg;                  // (-180, 540)
  if (rel < 0.0f) rel += 360.0f;
  else if (rel >= 360.0f) rel -= 360.0f;
  return rel;
}

void headingApplyReference(float referenceDeg, float gain) {
  float e = referenceDeg - s_state.headingDeg;
  while (e > 180.0f) e -= 360.0f;
  while (e <= -180.0f) e += 360.0f;
  s_state.rssiErrDeg = e;
  s_state.rssiCorrections++;
  float h = s_state.headingDeg + gain * e;
  while (h >= 360.0f) h -= 360.0f;
  while (h < 0.0f) h += 360.0f;
  s_state.headingDeg = h;
  portENTER_CRITICAL(&s_lock);
  s_shared = s_state;
  portEXIT_CRITICAL(&s_lock);
}

float headingDegrees() { return s_state.headingDeg; }
float headingRateDps() { return s_state.rateDps; }

HeadingState headingGet() {
  HeadingState copy;
  portENTER_CRITICAL(&s_lock);
  copy = s_shared;
  portEXIT_CRITICAL(&s_lock);
  return copy;
}
