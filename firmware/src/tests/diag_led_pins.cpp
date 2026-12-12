/**
 * @brief LED strip line check: drives the SK9822 DATA (GPIO40) and CLK (GPIO2 =
 * I2C SCL) pins as plain push-pull outputs, both high for DIAG_PERIOD_MS then
 * both low for DIAG_PERIOD_MS, so the connector pins / level shifter outputs
 * can be probed with a meter. First opens the clock gate (PCA9570 P0 low) with
 * a bit-banged I2C write, because IC2 only passes SCL to the strip while P0 is
 * low. Toggles are logged over USB serial.
 *
 *   pio run -e diag_led_pins -t upload && pio device monitor -e diag_led_pins
 *
 * Serial keys: 'e'/'d' open/close the clock gate (re-written over I2C while
 * both lines are released), 'p' pause/resume toggling, 'h'/'l' force both high/low.
 */
#include <Arduino.h>
#include "board_pins.h"

#ifndef DIAG_PERIOD_MS
#define DIAG_PERIOD_MS 2000
#endif
#ifndef DIAG_DATA_PIN
#define DIAG_DATA_PIN PIN_LED_DATA   // 40
#endif
#ifndef DIAG_CLK_PIN
#define DIAG_CLK_PIN PIN_I2C_SCL     // 2
#endif
#ifndef DIAG_SDA_PIN
#define DIAG_SDA_PIN PIN_I2C_SDA     // 1
#endif
#ifndef DIAG_OPEN_GATE
#define DIAG_OPEN_GATE 1             // 0 = leave the PCA9570 alone
#endif
#ifndef DIAG_DRIVE_CLK
#define DIAG_DRIVE_CLK 1             // 0 = toggle DATA (MTDO) only, SCL left released
#endif

static uint8_t g_pcaShadow = 0x0F;

// --- bit-banged I2C (open-drain) on SDA/SCL, same as test_sk9822 -----------
static inline void i2cDelay() { delayMicroseconds(5); }
static inline void sdaRelease() { pinMode(DIAG_SDA_PIN, INPUT); }
static inline void sclRelease() { pinMode(DIAG_CLK_PIN, INPUT); }
static inline void sdaLow() { pinMode(DIAG_SDA_PIN, OUTPUT_OPEN_DRAIN); digitalWrite(DIAG_SDA_PIN, LOW); }
static inline void sclLow() { pinMode(DIAG_CLK_PIN, OUTPUT_OPEN_DRAIN); digitalWrite(DIAG_CLK_PIN, LOW); }
static bool sclHigh() {
  sclRelease();
  for (int i = 0; i < 200; i++) { if (digitalRead(DIAG_CLK_PIN)) return true; delayMicroseconds(1); }
  return false;
}
static void i2cStart() { sdaRelease(); sclHigh(); i2cDelay(); sdaLow(); i2cDelay(); sclLow(); i2cDelay(); }
static void i2cStop()  { sdaLow(); i2cDelay(); sclHigh(); i2cDelay(); sdaRelease(); i2cDelay(); }
static bool i2cWriteByte(uint8_t b) {
  for (int i = 7; i >= 0; i--) {
    if ((b >> i) & 1) sdaRelease(); else sdaLow();
    i2cDelay(); sclHigh(); i2cDelay(); sclLow();
  }
  sdaRelease(); i2cDelay(); sclHigh(); i2cDelay();
  bool ack = !digitalRead(DIAG_SDA_PIN);
  sclLow(); i2cDelay();
  return ack;
}
static bool pcaWrite(uint8_t v) {
  i2cStart();
  bool a = i2cWriteByte((PCA9570_I2C_ADDR << 1) | 0);
  bool d = a && i2cWriteByte(v & 0x0F);
  i2cStop();
  if (a && d) g_pcaShadow = v & 0x0F;
  Serial.printf("PCA9570 write 0x%02X -> %s (P0 LED clock gate %s)\n", v & 0x0F,
                (a && d) ? "ACK" : (a ? "NACK on data" : "NACK on address"),
                (v & (1u << PCA9570_BIT_LED_CLK_EN)) ? "CLOSED" : "OPEN");
  return a && d;
}
static bool setGate(bool open) {
  uint8_t v = open ? (g_pcaShadow & ~(1u << PCA9570_BIT_LED_CLK_EN)) : (g_pcaShadow | (1u << PCA9570_BIT_LED_CLK_EN));
  return pcaWrite(v);
}

// --- push-pull drive of both strip lines -----------------------------------
static void driveBoth(bool high) {
  pinMode(DIAG_DATA_PIN, OUTPUT);
  digitalWrite(DIAG_DATA_PIN, high);
#if DIAG_DRIVE_CLK
  pinMode(DIAG_CLK_PIN, OUTPUT);
  digitalWrite(DIAG_CLK_PIN, high);
  Serial.printf("[%8lu ms] DATA (GPIO%d) = %s, CLK (GPIO%d) = %s | readback %d %d\n", millis(),
                DIAG_DATA_PIN, high ? "HIGH" : "LOW ", DIAG_CLK_PIN, high ? "HIGH" : "LOW ",
                digitalRead(DIAG_DATA_PIN), digitalRead(DIAG_CLK_PIN));
#else
  Serial.printf("[%8lu ms] DATA (GPIO%d) = %s | readback %d | SCL (GPIO%d) released, reads %d\n", millis(),
                DIAG_DATA_PIN, high ? "HIGH" : "LOW ", digitalRead(DIAG_DATA_PIN), DIAG_CLK_PIN,
                digitalRead(DIAG_CLK_PIN));
#endif
}

static bool g_level = false, g_paused = false;
static uint32_t g_nextMs = 0;

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);
  Serial.printf("\n=== LED line check: DATA GPIO%d, CLK GPIO%d (I2C SCL), %d ms per level ===\n",
                DIAG_DATA_PIN, DIAG_CLK_PIN, DIAG_PERIOD_MS);
  sdaRelease(); sclRelease(); delayMicroseconds(10);
  Serial.printf("bus idle: SDA=%d SCL=%d\n", digitalRead(DIAG_SDA_PIN), digitalRead(DIAG_CLK_PIN));
#if DIAG_OPEN_GATE
  setGate(true);
#else
  Serial.println("PCA9570 left untouched (DIAG_OPEN_GATE=0): gate is CLOSED at power-on");
#endif
  sdaRelease();  // SDA stays released; only SCL and DATA are driven from here on
  Serial.println("keys: e/d gate open/close, p pause, h/l force high/low");
  driveBoth(g_level);
  g_nextMs = millis() + DIAG_PERIOD_MS;
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'e': case 'd':
        sclRelease(); delayMicroseconds(20);
        setGate(c == 'e');
        driveBoth(g_level);
        break;
      case 'p': g_paused = !g_paused; Serial.println(g_paused ? "paused" : "resumed"); break;
      case 'h': g_paused = true; g_level = true;  driveBoth(true);  break;
      case 'l': g_paused = true; g_level = false; driveBoth(false); break;
      default: break;
    }
  }
  if (!g_paused && (int32_t)(millis() - g_nextMs) >= 0) {
    g_level = !g_level;
    driveBoth(g_level);
    g_nextMs += DIAG_PERIOD_MS;
  }
  delay(1);
}
