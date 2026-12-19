/**
 * @file telemetry.h
 * @brief ESP-NOW broadcast telemetry: two packed frame types.
 *
 * Comms core only. Every frame starts with TelemHeader; all fields are
 * little-endian, packed, no padding. Python: struct.unpack('<...').
 *   type 1  TelemFast   every ESPNOW_FAST_INTERVAL_MS
 *   type 2  TelemSlow   every ESPNOW_SLOW_INTERVAL_MS
 * Frames are protected by the 802.11 FCS, so a dropped frame shows up only as
 * a gap in seq. The receiver side is src/tests/espnow_dongle.cpp.
 */
#pragma once

#include <stdint.h>

#include "esc_telem.h"
#include "heading.h"
#include "imu.h"
#include "leds.h"
#include "motor.h"
#include "power.h"
#include "receiver.h"
#include "rssi_heading.h"

#define TELEM_MAGIC0      'E'
#define TELEM_MAGIC1      'Y'
#define TELEM_VERSION     5
#define TELEM_TYPE_FAST   1
#define TELEM_TYPE_SLOW   2

// Flags in TelemFast.flags
#define TELEM_FLAG_RX_SAFE   (1u << 0)
#define TELEM_FLAG_LINK_UP   (1u << 1)
#define TELEM_FLAG_KILLED    (1u << 2)
#define TELEM_FLAG_ARMED_1   (1u << 3)
#define TELEM_FLAG_ARMED_2   (1u << 4)
#define TELEM_FLAG_LED_ARC   (1u << 5)
#define TELEM_FLAG_HDG_IMU_B (1u << 6)  // v4: heading estimate is using IMU 0x6B (else 0x6A or none)

struct __attribute__((packed)) TelemHeader {
  uint8_t  magic0, magic1;   // 'E', 'Y'
  uint8_t  type;             // TELEM_TYPE_*
  uint8_t  version;          // TELEM_VERSION
  uint16_t len;              // whole frame length in bytes
  uint16_t seq;              // per-type counter
};

struct __attribute__((packed)) TelemImu {
  float accel[3];            // m/s^2
  float gyro[3];             // dps
  float accelHg[3];          // m/s^2
};

// v4: per-ESC AM32 serial telemetry
struct __attribute__((packed)) TelemEsc {
  uint32_t erpm;
  uint16_t voltsCv;          // V * 100
  uint16_t ampsCa;           // A * 100 (bogus on ESCs without a shunt)
  uint16_t mAh;
  uint8_t  tempC;
  uint8_t  ageDs;            // deciseconds since the last packet, 255 = none / stale
};

// v5: RSSI beacon heading reference
#define TELEM_RSSI_SWITCH   (1u << 0)  // SD on: corrections applied
#define TELEM_RSSI_VALID    (1u << 1)  // last estimate locked
#define TELEM_RSSI_BEACON   (1u << 2)  // beacon frames arriving
#define TELEM_RSSI_SPINNING (1u << 3)  // IMU rate above the estimator minimum
struct __attribute__((packed)) TelemRssiHdg {
  int16_t  errDeg10;         // reference minus integrated heading, deg * 10 (last estimate)
  int16_t  appliedDeg10;     // last correction actually applied on the control core, deg * 10
  uint16_t periodUs10;       // RSSI period / 10 us (0 = none)
  uint16_t beaconPerS;       // beacon frames received per second
  uint16_t kScale1000;       // imuPeriod / rssiPeriod * 1000 (1000 = K agrees)
  uint16_t switchUs;         // raw RSSI switch (SD) pulse width
  uint8_t  quality;          // valley depth * 255
  int8_t   rssiMean, rssiMin, rssiMax;  // dBm over the last second
  uint8_t  flags;            // TELEM_RSSI_*
  uint8_t  pad;
};

// Group 1
struct __attribute__((packed)) TelemFast {
  TelemHeader hdr;
  uint32_t tMs;              // millis()
  float    headingDeg;
  float    rateDps;
  float    k;                // heading rate constant in use
  float    spinup;           // stop-logic registers
  float    headingCos;
  float    translation;
  float    tankX, tankY;
  float    M;
  float    modulation;
  float    throttle[2];      // signed, as sent (after direction + clamp)
  uint16_t dshot[2];
  uint8_t  mode;             // MotorMode
  uint8_t  flags;            // TELEM_FLAG_*
  uint8_t  lq;               // uplink link quality, %
  uint8_t  rssi;             // uplink RSSI magnitude, dBm
  int16_t  rawCh[4];         // left x, left y, right y, right x (us)
  TelemImu imu[2];           // 0x6A, 0x6B
  uint32_t imuSeq;
  uint32_t rxSeq;
  float    vbatV;            // v3: VCC_HV, volts, sampled every VBAT_INTERVAL_MS
  TelemEsc esc[2];           // v4: ESC1, ESC2
  TelemRssiHdg rssiHdg;      // v5
};

// Loop statistics gathered by main.cpp once a second
struct SystemStats {
  uint16_t commsLoopsPerS, controlLoopsPerS;
  uint16_t commsBusyMaxUs, controlBusyMaxUs;
  uint16_t uartBytesPerS;
  uint16_t controlLatePerS;  // control-timer ticks missed in the last second
};

// Group 2
struct __attribute__((packed)) TelemSlow {
  TelemHeader hdr;
  uint32_t tMs;
  float    vbatV;            // also in TelemFast since v3; kept here for the 1 Hz log
  uint16_t vbatSenseMv;
  float    chipTempC;
  float    imuTempC[2];
  uint16_t commsLoopsPerS, controlLoopsPerS;
  uint16_t commsBusyMaxUs, controlBusyMaxUs;
  uint16_t uartBytesPerS;
  uint32_t imuErrors[2];
  uint32_t ledFrames;
  uint32_t motorFrames;
  uint32_t espnowSent, espnowFailed;
  uint32_t freeHeap;
  uint8_t  ledMode;
  uint8_t  imuPresentMask;   // bit0 0x6A, bit1 0x6B
  uint8_t  pcaOk;
  uint8_t  pad;
  uint16_t controlLatePerS;  // v2: control loop ticks missed per second
  uint16_t controlLoopHz;    // v2: configured CONTROL_LOOP_HZ
  uint32_t escPackets[2];    // v4: CRC-clean ESC telemetry packets since boot
  uint32_t escCrcErrors[2];  // v4: rejected ESC telemetry packets
  uint32_t rssiEstimates;    // v5: RSSI heading estimate attempts
  uint32_t rssiLocks;        // v5: estimates accepted
  uint16_t rssiComputeMaxUs; // v5: longest estimate since the last slow frame
  uint16_t rssiCorrections;  // v5: corrections applied on the control core since boot (wraps)
};

static_assert(sizeof(TelemFast) <= 250, "TelemFast exceeds one ESP-NOW frame");
static_assert(sizeof(TelemSlow) <= 250, "TelemSlow exceeds one ESP-NOW frame");

struct TelemetryStats {
  uint32_t sentFast, sentSlow, sendErrors, cbFail;
  bool     enabled;     // SA switch state as last applied
  bool     radioOn;     // WiFi driver running
};

// Starts WiFi (station, no connection) on ESPNOW_WIFI_CHANNEL and ESP-NOW with
// the broadcast peer. Returns false if any step failed.
bool telemetryInit();

// Applies the SA enable switch (starting/stopping the radio) and sends whichever
// groups are due. Call from the comms loop.
// keepRadio: another module (the RSSI beacon receiver) needs the WiFi driver
// up even while SA has telemetry frames switched off.
void telemetryUpdate(const ReceiverState &rx, const ImuState &imu, const HeadingState &h, const MotorOutputs &m,
                     const LedState &led, const PowerState &pwr, const EscTelemState &esc, const RssiHeadingState &rh,
                     const SystemStats &stats, bool keepRadio);

TelemetryStats telemetryStats();

// nullptr once init succeeded, else the step or esp_err name that failed.
const char *telemetryInitError();

// Current WiFi channel as reported by the driver (-1 if unavailable).
int telemetryChannel();
