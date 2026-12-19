#include "rssi_heading.h"

#include <Arduino.h>
#include <esp_now.h>
#include <esp_timer.h>
#include <math.h>
#include <string.h>

#include "config.h"
#include "telemetry.h"

static_assert(RSSI_HEADING_MIN_LAG >= 4 && RSSI_HEADING_MAX_LAG > RSSI_HEADING_MIN_LAG, "RSSI_HEADING lag range");
static_assert(RSSI_HEADING_MAX_LAG + 300 < RSSI_HEADING_RING, "RSSI_HEADING_RING too small for RSSI_HEADING_MAX_LAG");
static_assert(RSSI_HEADING_SPAN > 0.05f && RSSI_HEADING_SPAN < 0.5f, "RSSI_HEADING_SPAN: 0.05..0.5 (0.5 reaches the half-period harmonic)");
static_assert(RSSI_HEADING_GAIN >= 0.0f && RSSI_HEADING_GAIN <= 1.0f, "RSSI_HEADING_GAIN is 0..1");

struct __attribute__((packed)) BeaconFrame {
  uint8_t  m0, m1;   // 'B' 'C'
  uint32_t seq;
  uint32_t txUs;
};

/* ---------------------------------------------------------------------------
 * Ring of interpolated RSSI samples, written by the WiFi task
 * ------------------------------------------------------------------------- */
static int8_t      s_ring[RSSI_HEADING_RING];

#if RSSI_HEADING_DUMP
#define RSSI_DUMP_N 4096  // power of two; ~2.4 s of beacon at 1.7 kHz
static int64_t           s_dumpTs[RSSI_DUMP_N];
static int8_t            s_dumpRssi[RSSI_DUMP_N];
static uint32_t          s_dumpSeq[RSSI_DUMP_N];
static volatile uint32_t s_dumpW = 0, s_dumpR = 0, s_dumpDropped = 0;
#endif
static int         s_head = 0;        // next write index
static int         s_count = 0;       // valid samples (<= RING)
static int64_t     s_headTsUs = 0;    // esp_timer time of the newest sample (head - 1)
static int64_t     s_lastRawTs = 0;   // last raw frame (esp_timer domain)
static int8_t      s_lastRawRssi = 0;
static bool        s_haveRaw = false;
static portMUX_TYPE s_ringLock = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_switchShared = false;  // SD on (comms writes, WiFi task and control core read)

// WiFi MAC timestamp -> esp_timer. The callback runs some tens of us after
// the frame, never before, so the smallest (esp - mac) over a window is the
// true offset. Two windows: the one being built and the one in use.
static int64_t s_offsetBuild = INT64_MAX, s_offsetUse = 0;
static int64_t s_offsetWindowStartUs = 0;
static bool    s_offsetReady = false;

// Beacon statistics (WiFi task writes, comms reads)
static volatile uint32_t s_frames = 0;
static volatile int32_t  s_rssiSum = 0;
static volatile int8_t   s_rssiMin = 127, s_rssiMax = -128;
static volatile int64_t  s_lastFrameUs = 0;

static void ringPush(int8_t v) {
  s_ring[s_head] = v;
  s_head = (s_head + 1) % RSSI_HEADING_RING;
  if (s_count < RSSI_HEADING_RING) s_count++;
}

static void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != (int)sizeof(BeaconFrame) || data[0] != 'B' || data[1] != 'C' || !info->rx_ctrl) return;
  int64_t nowUs = esp_timer_get_time();
  int8_t rssi = (int8_t)info->rx_ctrl->rssi;
  int64_t macTs = (int64_t)(uint32_t)info->rx_ctrl->timestamp;

  // Clock offset tracking (1 s windows)
  int64_t off = nowUs - macTs;
  if (off < s_offsetBuild) s_offsetBuild = off;
  if (nowUs - s_offsetWindowStartUs > 1000000) {
    if (s_offsetBuild != INT64_MAX) { s_offsetUse = s_offsetBuild; s_offsetReady = true; }
    s_offsetBuild = INT64_MAX;
    s_offsetWindowStartUs = nowUs;
  }
  if (!s_offsetReady) { s_offsetUse = off; s_offsetReady = true; }
  // The MAC timer is 32 bits: unwrap against now
  int64_t ts = macTs + s_offsetUse;
  while (ts < nowUs - 0x80000000LL) ts += 0x100000000LL;
  while (ts > nowUs + 0x80000000LL) ts -= 0x100000000LL;

#if RSSI_HEADING_DUMP
  // Test aid: queue every raw (timestamp, rssi) pair for the comms task to
  // print over USB serial ("R <us> <dBm>" lines), see tools/telem/rssi_dump_plot.py
  {
    uint32_t w = s_dumpW;
    if (w - s_dumpR < RSSI_DUMP_N) {
      s_dumpTs[w & (RSSI_DUMP_N - 1)] = ts;
      s_dumpRssi[w & (RSSI_DUMP_N - 1)] = rssi;
      memcpy(&s_dumpSeq[w & (RSSI_DUMP_N - 1)], data + 2, 4);
      s_dumpW = w + 1;
    } else s_dumpDropped = s_dumpDropped + 1;
  }
#endif

  s_frames = s_frames + 1;
  s_rssiSum = s_rssiSum + rssi;
  if (rssi < s_rssiMin) s_rssiMin = rssi;
  if (rssi > s_rssiMax) s_rssiMax = rssi;
  s_lastFrameUs = nowUs;

  // SD off: nothing beyond the counters above runs (no grid, no estimates).
  // The grid restarts from the first frame after SD goes on.
  if (!s_switchShared) { s_haveRaw = false; return; }

  portENTER_CRITICAL(&s_ringLock);
  if (!s_haveRaw || ts - s_lastRawTs > (int64_t)RSSI_HEADING_BEACON_GAP_MS * 1000 || ts <= s_lastRawTs) {
    // First frame, or a gap: restart the grid here (an out-of-order
    // timestamp is treated the same way)
    s_head = 0;
    s_count = 0;
    ringPush(rssi);
    s_headTsUs = ts;
  } else {
    // Linear interpolation from the previous raw sample onto the grid
    int64_t target = s_headTsUs + RSSI_HEADING_GRID_US;
    float span = (float)(ts - s_lastRawTs);
    int n = 0;
    while (target <= ts && n < RSSI_HEADING_RING) {
      float ratio = (float)(target - s_lastRawTs) / span;
      float v = (float)s_lastRawRssi + ((float)rssi - (float)s_lastRawRssi) * ratio;
      ringPush((int8_t)lrintf(v));
      s_headTsUs = target;
      target += RSSI_HEADING_GRID_US;
      n++;
    }
  }
  s_lastRawTs = ts;
  s_lastRawRssi = rssi;
  s_haveRaw = true;
  portEXIT_CRITICAL(&s_ringLock);
}

/* ---------------------------------------------------------------------------
 * Estimator (comms core)
 * ------------------------------------------------------------------------- */
static RssiHeadingState     s_state;        // working copy (rssi task)
static RssiHeadingState     s_stateShared;  // snapshot for telemetry / DISPLAY_SERIAL
static portMUX_TYPE         s_stateLock = portMUX_INITIALIZER_UNLOCKED;
static RssiHeadingEstimate  s_est;
static RssiHeadingEstimate  s_estShared;
static portMUX_TYPE         s_estLock = portMUX_INITIALIZER_UNLOCKED;
static bool                 s_cbRegistered = false;
static uint32_t             s_nextEstimateMs = 0;
static int8_t               s_work[RSSI_HEADING_RING];   // linear copy of the ring tail

// Sum of |x[i] - x[i - lag]| over the last `win` samples of a linear buffer of n
static inline uint32_t sadAtLag(const int8_t *buf, int n, int win, int lag) {
  const int8_t *a = buf + n - win;
  const int8_t *b = a - lag;
  uint32_t acc = 0;
  for (int i = 0; i < win; i++) {
    int d = (int)a[i] - (int)b[i];
    acc += (uint32_t)(d < 0 ? -d : d);
  }
  return acc;
}

static void runEstimate(const HeadingState &h) {
  int64_t t0 = esp_timer_get_time();
  s_est.seq++;
  s_est.valid = false;
  s_state.estimates++;

  // Search window from the accelerometer period
  float imuPeriodUs = h.rateDps > 1.0f ? 360.0f / h.rateDps * 1e6f : 0.0f;
  s_state.imuPeriodUs = imuPeriodUs;
  float p = imuPeriodUs / RSSI_HEADING_GRID_US;   // in samples
  int lo = (int)(p * (1.0f - RSSI_HEADING_SPAN));
  int hi = (int)(p * (1.0f + RSSI_HEADING_SPAN));
  if (lo < RSSI_HEADING_MIN_LAG) lo = RSSI_HEADING_MIN_LAG;
  if (hi > RSSI_HEADING_MAX_LAG) hi = RSSI_HEADING_MAX_LAG;
  if (hi - lo < 4) { s_state.quality = 0.0f; goto publish; }
  {
    int step = (hi - lo) / RSSI_HEADING_LAGS;
    if (step < 1) step = 1;
    int win = (int)(3.0f * p);
    if (win < 300) win = 300;
    if (win > 2000) win = 2000;
    int need = win + hi + 1;

    // Copy the newest `need` samples out of the ring
    int n = 0;
    int64_t headTs = 0;
    portENTER_CRITICAL(&s_ringLock);
    if (s_count >= need) {
      n = need;
      int start = (s_head - need + RSSI_HEADING_RING) % RSSI_HEADING_RING;
      int first = RSSI_HEADING_RING - start;
      if (first >= need) memcpy(s_work, s_ring + start, need);
      else { memcpy(s_work, s_ring + start, first); memcpy(s_work + first, s_ring, need - first); }
      headTs = s_headTsUs;
    }
    portEXIT_CRITICAL(&s_ringLock);
    if (n == 0) { s_state.quality = 0.0f; goto publish; }

    // Coarse sweep
    uint32_t errMin = UINT32_MAX;
    uint64_t errSum = 0;
    int nLags = 0, bestIdx = -1, best = 0;
    for (int lag = lo; lag <= hi; lag += step) {
      uint32_t e = sadAtLag(s_work, n, win, lag);
      errSum += e;
      if (e < errMin) { errMin = e; best = lag; bestIdx = nLags; }
      nLags++;
    }
    float errMean = nLags ? (float)errSum / nLags : 1.0f;
    float quality = errMean > 0.0f ? 1.0f - (float)errMin / errMean : 0.0f;
    bool edge = bestIdx == 0 || bestIdx == nLags - 1;
    s_state.quality = quality;
    if (quality < RSSI_HEADING_MIN_QUALITY || edge) goto publish;

    // Fine search +- step
    for (int lag = best - step; lag <= best + step; lag++) {
      if (lag < lo || lag > hi || lag == best) continue;
      uint32_t e = sadAtLag(s_work, n, win, lag);
      if (e < errMin) { errMin = e; best = lag; }
    }
    float periodUs = (float)best * RSSI_HEADING_GRID_US;

    // IQ demodulation over the last RSSI_HEADING_IQ_PERIODS periods, phase
    // referenced to the newest sample; rotating phasor instead of sin/cos per sample
    int m = RSSI_HEADING_IQ_PERIODS * best;
    if (m > n) m = n;
    float mean = 0.0f;
    for (int i = n - m; i < n; i++) mean += s_work[i];
    mean /= (float)m;
    float w = 2.0f * (float)M_PI / (float)best;           // rad per sample
    float cw = cosf(w), sw = sinf(w);
    // angle for sample i (counting back from newest): -w * k, k = n-1-i
    float c = 1.0f, s = 0.0f, I = 0.0f, Q = 0.0f;
    for (int k = 0; k < m; k++) {
      float v = (float)s_work[n - 1 - k] - mean;
      I += v * c;
      Q += v * s;
      // rotate by -w: (c + js)(cw - jsw)
      float c2 = c * cw + s * sw;
      float s2 = s * cw - c * sw;
      c = c2; s = s2;
    }
    float phi = atan2f(Q, I);                          // signal ~ cos(w (t - tRef) - phi)
    int64_t tPeak = headTs + (int64_t)lrintf(phi / w * RSSI_HEADING_GRID_US);

    s_est.valid = true;
    s_est.tPeakUs = tPeak;
    s_est.periodUs = periodUs;
    s_est.quality = quality;
    s_state.periodUs = periodUs;
    s_state.kScale = imuPeriodUs > 0.0f ? imuPeriodUs / periodUs : 0.0f;
    s_state.locks++;
  }
publish:
  s_state.computeUs = (uint32_t)(esp_timer_get_time() - t0);
  if (s_state.computeUs > s_state.computeMaxUs) s_state.computeMaxUs = s_state.computeUs;
  portENTER_CRITICAL(&s_estLock);
  s_estShared = s_est;
  portEXIT_CRITICAL(&s_estLock);
}

void rssiHeadingInit() {
  memset(&s_state, 0, sizeof(s_state));
  memset(&s_est, 0, sizeof(s_est));
  s_state.rssiMin = 127;
  s_state.rssiMax = -128;
  s_state.kScale = 1.0f;
  if (esp_now_register_recv_cb(onRecv) == ESP_OK) s_cbRegistered = true;
}

bool rssiHeadingWantsRadio() { return RSSI_HEADING_ENABLE != 0; }

void rssiHeadingUpdate(const ReceiverState &rx, const HeadingState &h) {
  uint32_t nowMs = millis();
  int64_t nowUs = esp_timer_get_time();

  // The telemetry module owns the radio; re-register after it restarts
  TelemetryStats ts = telemetryStats();
  if (!ts.radioOn) s_cbRegistered = false;
  else if (!s_cbRegistered && esp_now_register_recv_cb(onRecv) == ESP_OK) s_cbRegistered = true;

  // SD switch (RSSI_HEADING_CHANNEL)
  int us = rxChannelUs(rx, RSSI_HEADING_CHANNEL);
  s_state.switchUs = (uint16_t)us;
#if RSSI_HEADING_SWITCH_ABOVE
  bool on = rx.safe && us > RSSI_HEADING_SWITCH_US;
#else
  bool on = rx.safe && us < RSSI_HEADING_SWITCH_US;
#endif
  s_state.switchOn = on;
  s_switchShared = on;

  s_state.beaconOk = s_lastFrameUs != 0 && nowUs - s_lastFrameUs < 100000;

#if RSSI_HEADING_DUMP
  {
    static char line[36 * 64];
    int len = 0, n = 0;
    while (s_dumpR != s_dumpW && n < 64) {
      uint32_t r = s_dumpR;
      len += snprintf(line + len, sizeof(line) - len, "R %lld %d %lu\n", (long long)s_dumpTs[r & (RSSI_DUMP_N - 1)],
                      (int)s_dumpRssi[r & (RSSI_DUMP_N - 1)], (unsigned long)s_dumpSeq[r & (RSSI_DUMP_N - 1)]);
      s_dumpR = r + 1;
      n++;
    }
    if (len) Serial.write((const uint8_t *)line, len);
    static uint32_t lastDumpStatMs = 0;
    if (nowMs - lastDumpStatMs >= 1000) {
      lastDumpStatMs = nowMs;
      Serial.printf("D frames %lu/s dropped %lu rate %.0f dps ring %d\n", (unsigned long)s_state.framesPerS,
                    (unsigned long)s_dumpDropped, h.rateDps, s_count);
    }
  }
#endif
  s_state.spinning = h.rateDps >= RSSI_HEADING_MIN_RATE_DPS;

  // Per-second beacon statistics
  static uint32_t lastStatMs = 0, lastFrames = 0;
  if (nowMs - lastStatMs >= 1000) {
    uint32_t elapsed = nowMs - lastStatMs;
    lastStatMs = nowMs;
    uint32_t f = s_frames;
    uint32_t n = f - lastFrames;
    s_state.framesPerS = (uint32_t)((uint64_t)n * 1000 / elapsed);
    s_state.framesTotal = f;
    int32_t sum = s_rssiSum;
    s_state.rssiMean = n ? (float)sum / (float)n : 0.0f;
    s_state.rssiMin = s_rssiMin;
    s_state.rssiMax = s_rssiMax;
    s_rssiSum = 0;
    s_rssiMin = 127;
    s_rssiMax = -128;
    lastFrames = f;
  }

  // Periodic estimate: only while SD is on (RSSI_HEADING_ESTIMATE_ALWAYS lets
  // it run whenever the beacon is there and the robot spins, for bench work)
  bool want = s_state.beaconOk && s_state.spinning && (RSSI_HEADING_ESTIMATE_ALWAYS || on);
  if (want && (int32_t)(nowMs - s_nextEstimateMs) >= 0) {
    s_nextEstimateMs = nowMs + RSSI_HEADING_INTERVAL_MS;
    runEstimate(h);
    if (s_est.valid) {
      // Error against the integrated heading, for telemetry: positive means
      // the RSSI reference is ahead of the integrator
      float target = rssiHeadingAt(s_est, h.spinSign, nowUs);
      float e = target - h.headingDeg;
      while (e > 180.0f) e -= 360.0f;
      while (e <= -180.0f) e += 360.0f;
      s_state.errDeg = e;
    }
  } else if (!want) {
    if (!on) {
      portENTER_CRITICAL(&s_ringLock);
      s_count = 0; s_head = 0;
      portEXIT_CRITICAL(&s_ringLock);
    }
    s_est.valid = false;
    portENTER_CRITICAL(&s_estLock);
    s_estShared.valid = false;
    portEXIT_CRITICAL(&s_estLock);
  }
  portENTER_CRITICAL(&s_stateLock);
  s_stateShared = s_state;
  portEXIT_CRITICAL(&s_stateLock);
}

RssiHeadingEstimate rssiHeadingEstimate() {
  RssiHeadingEstimate copy;
  portENTER_CRITICAL(&s_estLock);
  copy = s_estShared;
  portEXIT_CRITICAL(&s_estLock);
  return copy;
}

bool rssiHeadingSwitchOn() { return s_switchShared; }

RssiHeadingState rssiHeadingGet() {
  RssiHeadingState copy;
  portENTER_CRITICAL(&s_stateLock);
  copy = s_stateShared;
  portEXIT_CRITICAL(&s_stateLock);
  return copy;
}

float rssiHeadingAt(const RssiHeadingEstimate &e, int spinSign, int64_t nowUs) {
  if (e.periodUs <= 0.0f) return 0.0f;
  float turns = (float)(nowUs - e.tPeakUs) / e.periodUs;
  float deg = (spinSign < 0 ? -360.0f : 360.0f) * turns + RSSI_HEADING_PHASE_OFFSET_DEG;
  deg = fmodf(deg, 360.0f);
  if (deg < 0.0f) deg += 360.0f;
  return deg;
}
