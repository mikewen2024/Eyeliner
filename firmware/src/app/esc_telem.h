/**
 * @file esc_telem.h
 * @brief AM32 serial telemetry (KISS 10-byte packets) from both ESCs.
 *
 * Comms core only (core 0). The ESCs send unsolicited packets every 30 ms
 * when their periodic-telemetry setting is on (AM32 config tool); the
 * telemetry-request bit in the DShot frame is not used. One receive-only UART
 * per ESC: ESC1 on PIN_ESC_TELEM_1, ESC2 on PIN_ESC_TELEM_2 (board_pins.h).
 *
 * Packet: [0] temp C, [1..2] volts*100, [3..4] amps*100, [5..6] mAh,
 * [7..8] eRPM/100, [9] CRC8 (poly 0x07) over bytes 0..8. The Flycolor Raptor5
 * has no current shunt, so amps and mAh are meaningless on it.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

struct EscTelem {
  bool     valid;      // a packet arrived within ESC_TELEM_STALE_MS
  uint8_t  tempC;      // MCU die temperature
  float    volts;
  float    amps;
  uint16_t mAh;
  uint32_t erpm;
  float    rpm;        // erpm * 2 / MOTOR_POLES
  uint32_t packets;    // CRC-clean packets since boot
  uint32_t crcErrors;  // packets rejected (CRC or sanity)
  uint32_t lastMs;     // millis() of the last valid packet
};

struct EscTelemState {
  EscTelem esc[2];
};

// Opens both UARTs (receive only). Safe to call with nothing connected.
void escTelemInit();

// Drains the UARTs and decodes packets. Call from the comms loop; never blocks.
void escTelemUpdate();

// Latest state (comms core only; the telemetry sender reads it in the same task).
EscTelemState escTelemGet();
