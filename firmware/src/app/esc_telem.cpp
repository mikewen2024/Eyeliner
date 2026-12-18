#include "esc_telem.h"

#include <Arduino.h>

#include "driver/gpio.h"
#include "driver/uart.h"

#include "board_pins.h"
#include "config.h"

static_assert(ESC_TELEM_1_UART != ESC_TELEM_2_UART, "ESC telemetry UARTs must differ");
static_assert(ESC_TELEM_1_UART != RX_UART_NUM && ESC_TELEM_2_UART != RX_UART_NUM, "ESC telemetry UART clashes with the receiver");

// IDF driver, not HardwareSerial: the Arduino wrapper falls back to a UART's
// "previously used" pins when one is given as -1, and for UART0 those are the
// ROM console's GPIO43/44, so a receive-only HardwareSerial(0) ends up driving
// UART0 TX onto GPIO43, the receiver's line (seen 2026-12-17: link dead).
// uart_set_pin() with UART_PIN_NO_CHANGE touches nothing but the RX pin named.
static const uart_port_t kUart[2] = {(uart_port_t)ESC_TELEM_1_UART, (uart_port_t)ESC_TELEM_2_UART};
static const int kPins[2] = {PIN_ESC_TELEM_1, PIN_ESC_TELEM_2};
static bool s_open[2];

struct Parser {
  uint8_t  buf[10];
  uint8_t  n;
  uint32_t lastByteUs;
};
static Parser        s_parser[2];
static EscTelemState s_state;

static uint8_t crc8(const uint8_t *p, size_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; ++i) {
    crc ^= p[i];
    for (int b = 0; b < 8; ++b) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}

// Returns true if buf holds a plausible packet (CRC and sanity checks)
static bool packetOk(const uint8_t *b) {
  if (crc8(b, 9) != b[9]) return false;
  // Garbage passes CRC8 1 in 256 and an idle-low line gives all zeros (CRC 0)
  bool allZero = true;
  for (int i = 0; i < 9; ++i) allZero &= (b[i] == 0);
  uint16_t v = (uint16_t)((b[1] << 8) | b[2]), a = (uint16_t)((b[3] << 8) | b[4]);
  return !(allZero || b[0] > 150 || v > 6000 || a > 20000);
}

static void feed(int i, uint8_t byte, uint32_t nowUs, uint32_t nowMs) {
  Parser &p = s_parser[i];
  EscTelem &e = s_state.esc[i];
  // Bytes of one packet arrive back to back (87 us apart); anything over a
  // few byte times starts a new packet. The comms loop reads whole packets
  // from the FIFO in one go, so the gap between those reads is ~0.
  if (nowUs - p.lastByteUs > ESC_TELEM_GAP_US) p.n = 0;
  p.lastByteUs = nowUs;
  if (p.n < 10) p.buf[p.n++] = byte;
  if (p.n < 10) return;
  if (packetOk(p.buf)) {
    e.tempC = p.buf[0];
    e.volts = ((p.buf[1] << 8) | p.buf[2]) * 0.01f;
    e.amps = ((p.buf[3] << 8) | p.buf[4]) * 0.01f;
    e.mAh = (uint16_t)((p.buf[5] << 8) | p.buf[6]);
    e.erpm = (uint32_t)((p.buf[7] << 8) | p.buf[8]) * 100u;
    e.rpm = (float)e.erpm * 2.0f / (float)MOTOR_POLES;
    e.packets++;
    e.lastMs = nowMs;
    e.valid = true;
    p.n = 0;
  } else {
    // Misaligned: slide one byte and try again with the next one
    e.crcErrors++;
    memmove(p.buf, p.buf + 1, 9);
    p.n = 9;
  }
}

void escTelemInit() {
  memset(&s_state, 0, sizeof(s_state));
  memset(s_parser, 0, sizeof(s_parser));
#if ESC_TELEM_ENABLE
  for (int i = 0; i < 2; i++) {
    s_open[i] = false;
    if (!(ESC_TELEM_MASK & (1 << i))) continue;
    uart_config_t cfg = {};
    cfg.baud_rate = ESC_TELEM_BAUD;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;
    bool ok = uart_driver_install(kUart[i], 256, 0, 0, nullptr, 0) == ESP_OK;
    ok = ok && uart_param_config(kUart[i], &cfg) == ESP_OK;
    ok = ok && uart_set_pin(kUart[i], UART_PIN_NO_CHANGE, kPins[i], UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) == ESP_OK;
    // Idle high; an unconnected pad otherwise floats and picks up DShot edges.
    // IDF call, not pinMode(): in Arduino-ESP32 3.x pinMode() on a pin owned
    // by a peripheral detaches that peripheral (the UART would lose its RX pin)
    if (ok) gpio_pullup_en((gpio_num_t)kPins[i]);
    s_open[i] = ok;
  }
#ifdef DISPLAY_SERIAL
  Serial.printf("[esc] telemetry ESC1 UART%d GPIO%d %s, ESC2 UART%d GPIO%d %s, %lu 8N1 (mask %d)\n", ESC_TELEM_1_UART,
                kPins[0], s_open[0] ? "open" : "off", ESC_TELEM_2_UART, kPins[1], s_open[1] ? "open" : "off",
                (unsigned long)ESC_TELEM_BAUD, ESC_TELEM_MASK);
#endif
#endif
}

void escTelemUpdate() {
#if ESC_TELEM_ENABLE
  uint32_t nowMs = millis();
  for (int i = 0; i < 2; i++) {
    if (!s_open[i]) continue;
    uint8_t buf[64];  // bounded: never spin on a flooded line
    int n = uart_read_bytes(kUart[i], buf, sizeof(buf), 0);
    uint32_t nowUs = micros();
    for (int k = 0; k < n; k++) feed(i, buf[k], nowUs, nowMs);
    EscTelem &e = s_state.esc[i];
    if (e.valid && nowMs - e.lastMs > ESC_TELEM_STALE_MS) e.valid = false;
  }
#endif
}

EscTelemState escTelemGet() { return s_state; }
