/**
 * @file espnow_rx_count.cpp
 * @brief Robot-side counter for the ESP-NOW beacon (src/tests/espnow_beacon.cpp)
 *        plus the ELRS link statistics from the CRSF receiver, printed side by
 *        side once a second. Measures delivered beacon rate and whether the
 *        beacon hurts ELRS reception.
 *
 * Build/flash: pio run -e espnow_rx_count -t upload --upload-port <robot>
 *
 * Per second: beacon frames/s, seq loss, RSSI min/mean/max/std, max
 * inter-arrival gap (radio timestamps) | ELRS link up, LQ, uplink RSSI, SNR,
 * channel frames/s.
 */
#include <Arduino.h>
#include <AlfredoCRSF.h>
#include <HardwareSerial.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>

#include "board_pins.h"

#ifndef RXC_CHANNEL
#define RXC_CHANNEL 6
#endif
#ifndef RXC_CRSF_BAUD
#define RXC_CRSF_BAUD 420000
#endif

struct __attribute__((packed)) BeaconFrame {
  uint8_t  m0, m1;
  uint32_t seq;
  uint32_t txUs;
};

// Shared with the WiFi task: plain volatiles, read-modify-write only in the cb
static volatile uint32_t g_frames = 0, g_other = 0, g_lost = 0;
static volatile int32_t  g_rssiSum = 0;
static volatile int64_t  g_rssiSq = 0;
static volatile int8_t   g_rssiMin = 127, g_rssiMax = -128;
static volatile uint32_t g_gapMaxUs = 0;
static volatile int8_t   g_lastRssi = 0;
static uint32_t g_lastSeq = 0; static bool g_haveSeq = false;
static uint32_t g_lastTs = 0;   static bool g_haveTs = false;

static void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != (int)sizeof(BeaconFrame) || data[0] != 'B' || data[1] != 'C') { g_other++; return; }
  BeaconFrame f; memcpy(&f, data, sizeof(f));
  int8_t rssi = info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : 0;
  uint32_t ts = info->rx_ctrl ? info->rx_ctrl->timestamp : micros();
  g_frames++;
  g_rssiSum += rssi; g_rssiSq += (int64_t)rssi * rssi;
  if (rssi < g_rssiMin) g_rssiMin = rssi;
  if (rssi > g_rssiMax) g_rssiMax = rssi;
  g_lastRssi = rssi;
  if (g_haveSeq) { uint32_t gap = f.seq - g_lastSeq - 1; if (gap < 100000) g_lost += gap; }
  g_lastSeq = f.seq; g_haveSeq = true;
  if (g_haveTs) { uint32_t d = ts - g_lastTs; if (d > g_gapMaxUs) g_gapMaxUs = d; }
  g_lastTs = ts; g_haveTs = true;
}

static HardwareSerial s_uart(1);
static AlfredoCRSF    s_crsf;

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);

  // Receiver UART (same recipe as src/app/receiver.cpp)
  pinMode(PIN_RECEIVER_UART_RX, INPUT);
  pinMode(PIN_RECEIVER_UART_TX, INPUT);
  s_uart.setRxBufferSize(1024);
  s_uart.begin(RXC_CRSF_BAUD, SERIAL_8N1, PIN_RECEIVER_UART_RX, PIN_RECEIVER_UART_TX);
  s_crsf.begin(s_uart);

  WiFi.mode(WIFI_STA);
  uint32_t tw = millis();
  while (!WiFi.STA.started() && millis() - tw < 2000) delay(5);
  esp_err_t err = esp_wifi_set_channel(RXC_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_ps(WIFI_PS_NONE);
  if (err == ESP_OK) err = esp_now_init();
  if (err == ESP_OK) err = esp_now_register_recv_cb(onRecv);
  uint8_t ch = 0; wifi_second_chan_t sc;
  esp_wifi_get_channel(&ch, &sc);
  Serial.printf("=== beacon RX counter === ch %u MAC %s init %s | CRSF UART1 RX=GPIO%d TX=GPIO%d %lu\n", ch,
                WiFi.macAddress().c_str(), esp_err_to_name(err), PIN_RECEIVER_UART_RX, PIN_RECEIVER_UART_TX,
                (unsigned long)RXC_CRSF_BAUD);
}

void loop() {
  static uint32_t lastReport = millis();
  static uint32_t lastFrames = 0, lastLost = 0, lastOther = 0;
  static uint32_t chFrames = 0; static uint16_t lastCh1 = 0; static uint32_t lastChMs = 0;

  s_crsf.update();
  // Count channel frames crudely: the library has no counter, so sample the
  // byte rate instead via uartBytes-like approach is unavailable here; use
  // the link-up flag and the link statistics the receiver reports.

  uint32_t ms = millis();
  if (ms - lastReport >= 1000) {
    uint32_t dt = ms - lastReport;
    lastReport = ms;
    // Snapshot and reset the per-second accumulators
    uint32_t frames = g_frames, lost = g_lost, other = g_other;
    int32_t sum = g_rssiSum; int64_t sq = g_rssiSq;
    int8_t mn = g_rssiMin, mx = g_rssiMax; uint32_t gapMax = g_gapMaxUs;
    g_rssiSum = 0; g_rssiSq = 0; g_rssiMin = 127; g_rssiMax = -128; g_gapMaxUs = 0;
    uint32_t n = frames - lastFrames;
    float mean = n ? (float)sum / n : 0.0f;
    float var  = n ? (float)sq / n - mean * mean : 0.0f;
    if (var < 0) var = 0;

    const crsfLinkStatistics_t *ls = s_crsf.getLinkStatistics();
    Serial.printf("beacon %5lu/s lost %4lu rssi %4d/%6.1f/%4d dBm sd %4.1f gapMax %6lu us other %lu | ELRS %s LQ %3u%% RSSI -%u dBm SNR %+d TXpwr %u rate %u | ch1 %u\n",
                  (unsigned long)(n * 1000 / dt), (unsigned long)(lost - lastLost), mn == 127 ? 0 : mn, mean,
                  mx == -128 ? 0 : mx, sqrtf(var), (unsigned long)gapMax, (unsigned long)(other - lastOther),
                  s_crsf.isLinkUp() ? "up  " : "DOWN", ls->uplink_Link_quality, ls->uplink_RSSI_1, (int)ls->uplink_SNR,
                  ls->uplink_TX_Power, ls->rf_Mode, s_crsf.getChannel(1));
    lastFrames = frames; lastLost = lost; lastOther = other;
  }
  delay(1);
}
