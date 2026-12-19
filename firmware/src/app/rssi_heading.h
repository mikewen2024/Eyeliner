/**
 * @file rssi_heading.h
 * @brief Absolute heading reference from the RSSI of a beacon the dongle
 *        broadcasts over ESP-NOW (src/tests/espnow_dongle.cpp with
 *        DONGLE_BEACON_HZ), after TGower's rotation_sensing idea.
 *
 * As the robot spins, the received signal strength of each beacon frame
 * rises and falls once per revolution (antenna pattern + body shadowing).
 * The frames arrive at ~3 kHz with a hardware timestamp and RSSI; they are
 * interpolated onto a RSSI_HEADING_GRID_US grid in a ring buffer (WiFi task).
 * Every RSSI_HEADING_INTERVAL_MS the comms core:
 *   1. takes the spin period from the accelerometer heading estimate and
 *      sweeps autocorrelation lags over period * (1 +- RSSI_HEADING_SPAN),
 *      which keeps harmonics and aliases out of the search;
 *   2. accepts the best lag if the valley is deep enough (quality) and not on
 *      the edge of the span;
 *   3. IQ-demodulates the last few periods at that lag to find the time the
 *      RSSI fundamental peaks -> an absolute phase anchor.
 * The control core turns the anchor into a heading and pulls the integrated
 * heading toward it (headingApplyReference) while the SD switch is on.
 *
 * Comms core owns the estimator; the WiFi task fills the ring; the control
 * core reads estimates through a spinlock-protected snapshot.
 */
#pragma once

#include <stdint.h>

#include "heading.h"
#include "receiver.h"

struct RssiHeadingEstimate {
  uint32_t seq;        // bumps on every estimate attempt
  bool     valid;      // lock accepted
  int64_t  tPeakUs;    // esp_timer time at which the RSSI fundamental peaks (phase anchor)
  float    periodUs;   // period from the autocorrelation
  float    quality;    // 1 - minErr / meanErr over the swept lags (0 = flat)
};

struct RssiHeadingState {
  bool     switchOn;       // SD on: corrections are applied on the control core
  bool     beaconOk;       // beacon frames seen within the last 100 ms
  bool     spinning;       // IMU rate above RSSI_HEADING_MIN_RATE_DPS
  uint32_t framesPerS;     // beacon frames received, last second
  uint32_t framesTotal;
  int8_t   rssiMin, rssiMax;   // over the last second
  float    rssiMean;
  float    quality;        // last estimate
  float    periodUs;       // last valid estimate
  float    imuPeriodUs;    // what the accelerometer said at that moment
  float    kScale;         // imuPeriod / rssiPeriod: multiply K by this to match (1 = agree)
  float    errDeg;         // last estimate's heading minus the integrated heading, wrapped to +-180
  uint32_t estimates, locks;
  uint32_t computeUs, computeMaxUs;
  uint16_t switchUs;       // raw SD pulse width
};

// Registers the ESP-NOW receive callback. The radio must be up (telemetryInit
// first); call again after the radio restarts (esp_now_deinit drops callbacks).
void rssiHeadingInit();

// Comms loop: switch state, beacon statistics, periodic estimate.
void rssiHeadingUpdate(const ReceiverState &rx, const HeadingState &h);

// True when the beacon receive path needs the WiFi driver kept on.
bool rssiHeadingWantsRadio();

// Latest estimate (control core).
RssiHeadingEstimate rssiHeadingEstimate();

// Switch state for the control core: apply corrections while true.
bool rssiHeadingSwitchOn();

// Telemetry snapshot (comms core).
RssiHeadingState rssiHeadingGet();

// Heading implied by an estimate at time nowUs (esp_timer), degrees [0, 360):
// spinSign * 360 * (now - tPeak) / period + RSSI_HEADING_PHASE_OFFSET_DEG.
float rssiHeadingAt(const RssiHeadingEstimate &e, int spinSign, int64_t nowUs);
