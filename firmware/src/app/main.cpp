/**
 * @file main.cpp
 * @brief Eyeliner firmware entry: starts the control task on core 1 and the
 *        comms task on core 0, then retires Arduino's loop task.
 *
 * Port of original_code/Main_DPD_Alliances.ino onto a two-core layout.
 * See config.h for the core assignment and build switches.
 */
#include <Arduino.h>

#include "driver/gptimer.h"

#include "config.h"
#include "esc_telem.h"
#include "heading.h"
#include "imu.h"
#include "leds.h"
#include "motor.h"
#include "power.h"
#include "receiver.h"
#include "telemetry.h"

/* ---------------------------------------------------------------------------
 * Core 1: heading + motor control only (CONTROL_LOOP_HZ).
 *   receiver/IMU snapshots -> heading estimate -> stop-logic registers ->
 *   one DShot frame per ESC. On failsafe the ESCs get zero throttle instead.
 * ------------------------------------------------------------------------- */
// Written by the control task, read by the comms task for DISPLAY_SERIAL, so
// the control core never touches the serial port itself.
static volatile int      s_controlCore = -1;
static volatile uint32_t s_controlLoops = 0;
static volatile uint32_t s_controlRxSeq = 0;
static volatile uint32_t s_controlBusyMaxUs = 0;   // longest loop body since last report
static volatile uint32_t s_controlBusySumUs = 0;   // summed loop body time since last report
static volatile uint32_t s_controlLateTicks = 0;   // timer ticks that found the task still busy
static TaskHandle_t      s_controlTaskHandle = nullptr;
#ifdef BENCH_SIM
// Per-stage time of the loop body, summed since the last report:
// 0 inputs (bench synth / snapshots), 1 heading, 2 registers, 3 motor logic + send
static volatile uint32_t s_profSumUs[4] = {0, 0, 0, 0};
#define PROF_MARK(i) do { int64_t _n = esp_timer_get_time(); s_profSumUs[i] = s_profSumUs[i] + (uint32_t)(_n - tProf); tProf = _n; } while (0)
#else
#define PROF_MARK(i) do { } while (0)
#endif

// The loop body measures ~50 us; at 32 kHz the timer-paced loop never catches
// up and the board locks up, at 16 kHz it runs at ~80 % with a few late ticks
// per second. Rates above 20 kHz are for the bench sweep (see platformio.ini).
static_assert(CONTROL_LOOP_HZ >= 100 && CONTROL_LOOP_HZ <= 100000, "CONTROL_LOOP_HZ out of range");

// GPTimer alarm, on core 1 (registered from the control task): wake the loop
static bool IRAM_ATTR onControlTimer(gptimer_handle_t, const gptimer_alarm_event_data_t *, void *) {
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(s_controlTaskHandle, &woken);
  return woken == pdTRUE;
}

static bool startControlTimer() {
  gptimer_handle_t timer = nullptr;
  gptimer_config_t cfg = {};
  cfg.clk_src = GPTIMER_CLK_SRC_DEFAULT;
  cfg.direction = GPTIMER_COUNT_UP;
  cfg.resolution_hz = 1000000;  // 1 us ticks
  if (gptimer_new_timer(&cfg, &timer) != ESP_OK) return false;
  gptimer_event_callbacks_t cbs = {};
  cbs.on_alarm = onControlTimer;
  if (gptimer_register_event_callbacks(timer, &cbs, nullptr) != ESP_OK) return false;
  gptimer_alarm_config_t alarm = {};
  alarm.alarm_count = 1000000 / CONTROL_LOOP_HZ;
  alarm.reload_count = 0;
  alarm.flags.auto_reload_on_alarm = true;
  if (gptimer_set_alarm_action(timer, &alarm) != ESP_OK) return false;
  if (gptimer_enable(timer) != ESP_OK) return false;
  return gptimer_start(timer) == ESP_OK;
}

static volatile bool     s_motorsOk = false;

#ifdef BENCH_SIM
// Synthetic inputs for the bench: a live link in melty mode at ~2/3 spin
// throttle, right stick circling at 1 Hz (so the pulse windows and the dead
// zone both get exercised), and an IMU reading that integrates to
// BENCH_RATE_DPS through the real heading estimate, refreshed every
// IMU_READ_INTERVAL_MS like the real one.
static void benchInputs(ReceiverState &rx, ImuState &imu, uint32_t nowUs) {
  memset(&rx, 0, sizeof(rx));
  rx.safe = rx.linkUp = true;
  float ph = (float)(nowUs % 1000000u) * 6.2831853e-6f;
  float r = 0.5f + 0.5f * sinf(ph * 0.1f);  // radius drifts through the dead zone
  rx.raw[RX_RIGHT_X] = 1500 + (int)(500.0f * r * cosf(ph));
  rx.raw[RX_RIGHT_Y] = 1500 + (int)(500.0f * r * sinf(ph));
  rx.raw[RX_LEFT_X] = 1500;
  rx.raw[RX_LEFT_Y] = 1700;
  for (int i = 0; i < RX_AXIS_COUNT; i++) rx.axis[i] = rxRemap(rx.raw[i]);
  for (int i = 0; i < 6; i++) rx.aux[i] = 1500;
  rx.aux[MOTOR_MODE_CHANNEL - 5] = 1000;  // melty
  rx.aux[MOTOR_KILL_CHANNEL - 5] = 1000;  // not killed
  rx.seq = nowUs / 10000;                 // "new frame" every 10 ms

  static ImuState fake = {};
  static uint32_t lastUs = 0;
  if (nowUs - lastUs >= IMU_READ_INTERVAL_MS * 1000u) {
    lastUs = nowUs;
    // rate = K * sqrt(a) -> a = (rate / K)^2 at the mid K
    float k = 0.5f * (HEADING_K_MIN + HEADING_K_MAX);
    float a = (BENCH_RATE_DPS / k) * (BENCH_RATE_DPS / k);
    for (int i = 0; i < IMU_COUNT; i++) {
      fake.imu[i].present = true;
      fake.imu[i].accelHg[HEADING_AXIS] = a;
      fake.imu[i].accel[HEADING_AXIS] = a;
    }
    fake.seq++;
    fake.sampleUs = nowUs;
  }
  imu = fake;
}
#endif

static void controlTask(void *) {
  // Let setup()/loop() on the Arduino loop task (same core, lower priority)
  // finish and delete itself before this task can monopolise core 1
  vTaskDelay(pdMS_TO_TICKS(20));
  s_controlCore = xPortGetCoreID();
  s_controlTaskHandle = xTaskGetCurrentTaskHandle();
  headingReset();
  s_motorsOk = motorInit();
#if CONTROL_LOOP_SPIN
  const bool timerOk = false;
  const int64_t periodUs = 1000000 / CONTROL_LOOP_HZ;
  int64_t nextUs = esp_timer_get_time() + periodUs;
#else
  bool timerOk = startControlTimer();
#endif
  for (;;) {
#if CONTROL_LOOP_SPIN
    // Busy-wait for the next period. If the previous iteration overran, count
    // the periods skipped as late ticks and re-align
    int64_t now = esp_timer_get_time();
    if (now > nextUs) {
      uint32_t missed = (uint32_t)((now - nextUs) / periodUs);
      s_controlLateTicks = s_controlLateTicks + missed;
      nextUs += (int64_t)missed * periodUs;
    }
    while (esp_timer_get_time() < nextUs) {
    }
    nextUs += periodUs;
#else
    // Block until the timer fires. A count above 1 means ticks were missed
    // while the previous iteration was still running; fall back to a 1 ms
    // delay if the timer never started
    if (timerOk) {
      uint32_t n = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
      if (n > 1) s_controlLateTicks = s_controlLateTicks + (n - 1);
    } else {
      vTaskDelay(1);
    }
#endif
    uint32_t t0 = micros();
#ifdef BENCH_SIM
    int64_t tProf = esp_timer_get_time();
    ReceiverState rx;
    ImuState imu;
    benchInputs(rx, imu, t0);
#else
    ReceiverState rx = receiverGet();
    ImuState imu = imuGet();
#endif
    PROF_MARK(0);

    // Drive mode from SB; melty flipped spins the other way, so the heading
    // integrates with the opposite sign
    MotorMode mode = motorModeFromUs(rxChannelUs(rx, MOTOR_MODE_CHANNEL));

    // Heading: one radial high-g axis, rate constant K set by S1 (CH10)
    headingUpdate(imu, rxAuxAxis(rx, RX_CH_S1), motorSpinSign(mode), micros());
    PROF_MARK(1);

    // Kill: receiver failsafe, or SC held high
    bool killSwitch = rxChannelUs(rx, MOTOR_KILL_CHANNEL) > MOTOR_KILL_US;
    if (rx.safe && !killSwitch) {
      // Registers: mode; melty spin throttle (own dead zone + scale), heading
      // relative to the right stick direction, |right stick|; tank axes (own
      // dead zone)
      float tx = rx.axis[RX_RIGHT_X], ty = rx.axis[RX_RIGHT_Y];
      float spinup = motorSpinupFromUs(rxChannelUs(rx, MOTOR_SPINUP_CHANNEL));
      motorSetMode(mode);
      motorSetInputs(spinup, headingRelativeDeg(tx, ty), sqrtf(tx * tx + ty * ty));
      motorSetTankInputs(motorTankAxisFromUs(rx.raw[RX_RIGHT_X]), motorTankAxisFromUs(rx.raw[RX_RIGHT_Y]));
      PROF_MARK(2);
      motorStopLogic();
    } else {
      PROF_MARK(2);
      motorKill();
    }
    PROF_MARK(3);
    s_controlRxSeq = rx.seq;
    s_controlLoops = s_controlLoops + 1;
    uint32_t busy = micros() - t0;
    s_controlBusySumUs = s_controlBusySumUs + busy;
    if (busy > s_controlBusyMaxUs) s_controlBusyMaxUs = busy;
  }
}

/* ---------------------------------------------------------------------------
 * Core 0: everything else.
 * ------------------------------------------------------------------------- */
static void commsTask(void *) {
  // Serial is started here, not in setup(), so the USB-serial interrupt is
  // allocated on this core and never lands on the control core
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);  // never block the comms loop on a host that isn't reading
#ifdef DISPLAY_SERIAL
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);
  Serial.println("\n=== Eyeliner ===");
#endif

  bool rxOk = receiverInit();
  int imus = imuInit();
  bool ledsOk = ledsInit();  // after imuInit: needs Wire
  powerInit();
  escTelemInit();
#ifdef ESP_NOW
  bool telemOk = telemetryInit();
#else
  bool telemOk = false;
#endif
#ifdef DISPLAY_SERIAL
  Serial.printf("[comms] core %d, receiver %s, %d IMUs, PCA9570 %s, ESP-NOW %s\n", xPortGetCoreID(),
                rxOk ? "up" : "FAILED", imus, ledsOk ? "ok" : "NO ACK",
#ifdef ESP_NOW
                telemOk ? "up" : "FAILED");
#else
                "off");
#endif
#else
  (void)rxOk;
  (void)imus;
  (void)ledsOk;
  (void)telemOk;
#endif
  uint32_t loops = 0, busySum = 0, busyMax = 0;
  static SystemStats stats = {};
  for (;;) {
    uint32_t tLoop = micros();
    receiverUpdate();
    imuUpdate();
    ledsUpdate(headingGet(), motorGet());
    powerUpdate();
    escTelemUpdate();
#ifdef ESP_NOW
    telemetryUpdate(receiverGet(), imuGet(), headingGet(), motorGet(), ledsGet(), powerGet(), escTelemGet(), stats);
#endif

    // Once a second: loop statistics (for telemetry and the DISPLAY_SERIAL line)
    static uint32_t lastStatsMs = 0, lastControlLoops = 0, lastUartBytes = 0;
    uint32_t nowMs = millis();
    if (nowMs - lastStatsMs >= 1000) {
      // Scale the counts to a true per-second figure: a slow comms iteration
      // (I2C timeout, serial) can stretch the window well past 1000 ms
      uint32_t elapsedMs = nowMs - lastStatsMs;
      lastStatsMs = nowMs;
      uint32_t cl = s_controlLoops;
      ReceiverState rxs = receiverGet();
      stats.commsLoopsPerS = (uint16_t)((uint64_t)loops * 1000 / elapsedMs);
      stats.commsBusyMaxUs = (uint16_t)(busyMax > 65535 ? 65535 : busyMax);
      uint32_t controlPerS = (uint32_t)((uint64_t)(cl - lastControlLoops) * 1000 / elapsedMs);
      stats.controlLoopsPerS = (uint16_t)(controlPerS > 65535 ? 65535 : controlPerS);
      stats.controlBusyMaxUs = (uint16_t)(s_controlBusyMaxUs > 65535 ? 65535 : s_controlBusyMaxUs);
      stats.controlLatePerS = (uint16_t)(s_controlLateTicks > 65535 ? 65535 : s_controlLateTicks);
      stats.uartBytesPerS = (uint16_t)(rxs.uartBytes - lastUartBytes);
#ifdef DISPLAY_SERIAL
      uint32_t n = cl - lastControlLoops, sum = s_controlBusySumUs;
      Serial.printf("[cores] comms core %d: %lu loops/s, busy avg %lu us max %lu us, uart %lu B/s | "
                    "control core %d: %lu loops/s (target %d), busy avg %lu us max %lu us, late ticks %lu | motors %s\n",
                    xPortGetCoreID(), (unsigned long)stats.commsLoopsPerS, (unsigned long)(loops ? busySum / loops : 0),
                    (unsigned long)busyMax, (unsigned long)stats.uartBytesPerS, s_controlCore, (unsigned long)controlPerS,
                    CONTROL_LOOP_HZ, (unsigned long)(n ? sum / n : 0), (unsigned long)s_controlBusyMaxUs,
                    (unsigned long)s_controlLateTicks, s_motorsOk ? "ok" : "INIT FAILED");
#ifdef MOTORS
      {
        MotorOutputs mo = motorGet();
        Serial.printf("[dshot] send path: ESC1 %s, ESC2 %s\n",
                      mo.rmtChannel[0] >= 0 ? "direct" : "driver", mo.rmtChannel[1] >= 0 ? "direct" : "driver");
        if (mo.rmtChannel[0] >= 0 || mo.rmtChannel[1] >= 0)
          Serial.printf("[dshot] RMT TX channels %d %d\n", mo.rmtChannel[0], mo.rmtChannel[1]);
      }
#endif
#ifdef BENCH_SIM
      {
        uint32_t ss, sm, sn;
        motorBenchSendStats(ss, sm, sn, true);
        Serial.printf("[prof] per loop: inputs %.1f us, heading %.1f us, registers %.1f us, logic+send %.1f us | per ESC send avg %.1f us max %lu us (%lu sends)\n",
                      n ? (float)s_profSumUs[0] / n : 0.0f, n ? (float)s_profSumUs[1] / n : 0.0f,
                      n ? (float)s_profSumUs[2] / n : 0.0f, n ? (float)s_profSumUs[3] / n : 0.0f,
                      sn ? (float)ss / sn : 0.0f, (unsigned long)sm, (unsigned long)sn);
        for (int i = 0; i < 4; i++) s_profSumUs[i] = 0;
      }
#endif
      LedState led = ledsGet();
      static const char *ledModeName[] = {"melty", "tank", "failsafe"};
      Serial.printf("[led] %s rgb %3u %3u %3u arc %d | %lu frames | PCA9570 %s\n",
                    ledModeName[led.mode <= 2 ? led.mode : 2], led.r, led.g, led.b, led.arcOn,
                    (unsigned long)led.frames, led.pcaOk ? "ok" : "NO ACK");
      PowerState pw = powerGet();
      TelemetryStats ts = telemetryStats();
      Serial.printf("[pwr] vbat %5.2f V (%u mV at pin) | chip %4.1f C | espnow %s (SA %s) ch %d: fast %lu slow %lu, send errors %lu, cb fail %lu\n",
                    pw.vbatV, pw.senseMv, pw.chipTempC,
#ifdef ESP_NOW
                    telemetryInitError() ? telemetryInitError() : (ts.radioOn ? "radio on" : "radio off"),
                    ts.enabled ? "on" : "off", telemetryChannel(),
#else
                    "off", "-", -1,
#endif
                    (unsigned long)ts.sentFast, (unsigned long)ts.sentSlow, (unsigned long)ts.sendErrors,
                    (unsigned long)ts.cbFail);
#endif
      s_controlBusySumUs = 0;
      s_controlBusyMaxUs = 0;
      s_controlLateTicks = 0;
      lastControlLoops = cl;
      lastUartBytes = rxs.uartBytes;
      loops = busySum = busyMax = 0;
    }

#ifdef DISPLAY_SERIAL
    static uint32_t lastHeadingMs = 0;
    if (nowMs - lastHeadingMs >= HEADING_TELEM_PERIOD_MS) {
      lastHeadingMs = nowMs;
      HeadingState h = headingGet();
      Serial.printf("[hdg] imu %s | a %+6.2f m/s2 | rate %7.1f dps | heading %6.1f deg | K %5.1f | samples %lu\n",
                    h.imuIndex == 0 ? "0x6A" : h.imuIndex == 1 ? "0x6B" : "NONE", h.accel, h.rateDps, h.headingDeg, h.k,
                    (unsigned long)h.samples);
      MotorOutputs m = motorGet();
      static const char *modeName[] = {"melty", "tank ", "flip "};
      Serial.printf("[mot] %s %s spin %+.2f rel %5.1f cos %+.2f mag %.2f tank %+.2f %+.2f | D %.2f M %+.0f mod %+.2f | m1 %+.2f m2 %+.2f | dshot %4u %4u | %s%s | %lu frames\n",
                    m.killed ? "KILL" : "run ", modeName[m.in.mode <= 2 ? m.in.mode : 0], m.in.spinup, m.in.headingRelDeg,
                    motorHeadingCos(m.in), m.in.translation, m.in.tankX, m.in.tankY, m.D, m.M, m.modulation, m.throttle[0], m.throttle[1],
                    m.dshot[0], m.dshot[1],
#ifdef MOTORS
                    m.armed[0] ? "armed " : "arming ", m.armed[1] ? "armed" : "arming",
#else
                    "MOTORS off", "",
#endif
                    (unsigned long)m.frames);
    }
    static uint32_t lastEscMs = 0;
    if (nowMs - lastEscMs >= ESC_TELEM_PERIOD_MS) {
      lastEscMs = nowMs;
      EscTelemState es = escTelemGet();
      for (int i = 0; i < 2; i++) {
        const EscTelem &e = es.esc[i];
        Serial.printf("[esc%d] %s %3uC %5.2fV %6.2fA %5u mAh erpm %6lu rpm %7.0f | %lu pkts %lu bad\n", i + 1,
                      e.valid ? "ok  " : "----", e.tempC, e.volts, e.amps, e.mAh, (unsigned long)e.erpm, e.rpm,
                      (unsigned long)e.packets, (unsigned long)e.crcErrors);
      }
    }
#endif
    uint32_t busy = micros() - tLoop;
    busySum += busy;
    if (busy > busyMax) busyMax = busy;
    loops++;
    vTaskDelay(1);
  }
}

void setup() {
  // Comms first: setup() runs on Arduino's loop task on core 1, and a control
  // loop that saturates core 1 (>= 20 kHz) would otherwise starve setup()
  // before the comms task exists, leaving the board silent
  xTaskCreatePinnedToCore(commsTask, "comms", COMMS_TASK_STACK, nullptr, COMMS_TASK_PRIORITY, nullptr,
                          COMMS_TASK_CORE);
  xTaskCreatePinnedToCore(controlTask, "control", CONTROL_TASK_STACK, nullptr, CONTROL_TASK_PRIORITY, nullptr,
                          CONTROL_TASK_CORE);
}

void loop() {
  // Work is in the two pinned tasks; free core 1 of the Arduino loop task.
  vTaskDelete(nullptr);
}
