/**
 * @file espnow_dongle.cpp
 * @brief ESP-NOW receiver for the Eyeliner telemetry (src/app/telemetry.h).
 *        Flash onto a second XIAO ESP32-S3 and open its USB serial port.
 *
 * Build/flash: pio run -e espnow_dongle -t upload
 * Monitor:     pio device monitor -e espnow_dongle
 *
 * Output: one text line per frame (default), or raw frames with DONGLE_RAW=1
 * (env espnow_dongle_raw): each frame as received, prefixed by
 * 0xAA 0x55 <len> <rssi as int8>, for tools/telem/telem_logger.py.
 * Channel must match ESPNOW_WIFI_CHANNEL on the robot.
 *
 * DONGLE_BEACON_HZ > 0 (env espnow_dongle_beacon) also broadcasts a 10-byte
 * beacon frame at that rate (24M PHY) for the robot's RSSI heading reference
 * (src/app/rssi_heading.h). Timer-paced, never flat out: oversubscribing the
 * send queue wedges the ESP-NOW TX path (NO_MEM for good); a watchdog cycles
 * the WiFi driver if that ever happens.
 */
#include <Arduino.h>
#include <stddef.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include "../app/telemetry.h"

#ifndef DONGLE_CHANNEL
#define DONGLE_CHANNEL 6
#endif
#ifndef DONGLE_RAW
#define DONGLE_RAW 0
#endif
#ifndef DONGLE_BEACON_HZ
#define DONGLE_BEACON_HZ 0      // 0 = receive only
#endif
#ifndef DONGLE_BEACON_HOLD_MS
#define DONGLE_BEACON_HOLD_MS 300  // beacon only while a robot fast frame with the SD bit arrived this recently
#endif

static const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
struct __attribute__((packed)) BeaconFrame { uint8_t m0, m1; uint32_t seq; uint32_t txUs; };
static uint32_t g_beaconSeq = 0, g_beaconAccepted = 0, g_beaconNoMem = 0, g_beaconSkipped = 0, g_beaconRestarts = 0;
static volatile uint32_t g_beaconWantedUntilMs = 0;  // on demand: set by the robot's SD bit in its fast frame
static volatile uint32_t g_beaconCbOk = 0;
static void onSent(const wifi_tx_info_t *, esp_now_send_status_t status) {
  if (status == ESP_NOW_SEND_SUCCESS) g_beaconCbOk++;
}

static volatile uint32_t g_frames = 0, g_bad = 0, g_lostFast = 0;
static esp_err_t g_err = ESP_OK;
static uint16_t g_lastFastSeq = 0;
static bool g_haveFast = false;

static void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len < (int)sizeof(TelemHeader)) { g_bad++; return; }
  const TelemHeader *h = (const TelemHeader *)data;
  if (h->magic0 != TELEM_MAGIC0 || h->magic1 != TELEM_MAGIC1 || h->len != len) { g_bad++; return; }
  g_frames++;

#if DONGLE_BEACON_HZ > 0
  // Beacon on demand: the robot asks for it with TELEM_RSSI_SWITCH (SD on) in
  // every fast frame; no frames (SA off) or SD off and the beacon stops
  if (h->type == TELEM_TYPE_FAST && len == (int)sizeof(TelemFast)) {
    uint8_t rf = data[offsetof(TelemFast, rssiHdg) + offsetof(TelemRssiHdg, flags)];
    if (rf & TELEM_RSSI_SWITCH) g_beaconWantedUntilMs = millis() + DONGLE_BEACON_HOLD_MS;
  }
#endif

#if DONGLE_RAW
  int8_t rssi = info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : 0;
  uint8_t pre[4] = {0xAA, 0x55, (uint8_t)len, (uint8_t)rssi};
  Serial.write(pre, 4);
  Serial.write(data, len);
  return;
#else
  if (h->type == TELEM_TYPE_FAST && len == (int)sizeof(TelemFast)) {
    TelemFast f;
    memcpy(&f, data, sizeof(f));
    if (g_haveFast) {
      uint16_t gap = (uint16_t)(f.hdr.seq - g_lastFastSeq - 1);
      if (gap < 30000) g_lostFast += gap;  // a huge gap is the robot rebooting, not loss
      else g_lostFast = 0;
    }
    g_lastFastSeq = f.hdr.seq;
    g_haveFast = true;
    // Print every 10th fast frame to keep the USB port readable
    if ((f.hdr.seq % 10) != 0) return;
    static const char *modeName[] = {"melty", "tank", "flip"};
    Serial.printf("F %5u t=%lu hdg %6.1f rate %7.1f K %5.1f | spin %+.2f cos %+.2f mag %.2f | M %+.0f mod %+.2f m %+.2f %+.2f | %s%s%s%s | LQ %u RSSI -%u | "
                  "imuA %+6.2f %+6.2f %+6.2f | imuB %+6.2f %+6.2f %+6.2f | vbat %5.2f V | esc1 %lu erpm %uC %.2fV age %u | lost %lu rssi %d\n",
                  f.hdr.seq, (unsigned long)f.tMs, f.headingDeg, f.rateDps, f.k, f.spinup, f.headingCos, f.translation,
                  f.M, f.modulation, f.throttle[0], f.throttle[1], modeName[f.mode <= 2 ? f.mode : 0],
                  (f.flags & TELEM_FLAG_RX_SAFE) ? "" : " RXFAIL", (f.flags & TELEM_FLAG_KILLED) ? " KILL" : "",
                  (f.flags & TELEM_FLAG_LED_ARC) ? " ARC" : "", f.lq, f.rssi, f.imu[0].accel[0], f.imu[0].accel[1],
                  f.imu[0].accel[2], f.imu[1].accel[0], f.imu[1].accel[1], f.imu[1].accel[2], f.vbatV, (unsigned long)f.esc[0].erpm, f.esc[0].tempC, f.esc[0].voltsCv * 0.01f,
                  f.esc[0].ageDs, (unsigned long)g_lostFast,
                  info->rx_ctrl ? info->rx_ctrl->rssi : 0);
  } else if (h->type == TELEM_TYPE_SLOW && len == (int)sizeof(TelemSlow)) {
    TelemSlow s;
    memcpy(&s, data, sizeof(s));
    Serial.printf("S %5u t=%lu vbat %5.2f V (%u mV) chip %4.1f C imu %4.1f %4.1f C | comms %u/s max %u us, control %u/s (target %u) max %u us late %u, uart %u B/s | "
                  "imu err %lu %lu | led %u frames %lu | espnow sent %lu failed %lu | heap %lu | pca %u present %u\n",
                  s.hdr.seq, (unsigned long)s.tMs, s.vbatV, s.vbatSenseMv, s.chipTempC, s.imuTempC[0], s.imuTempC[1],
                  s.commsLoopsPerS, s.commsBusyMaxUs, s.controlLoopsPerS, s.controlLoopHz, s.controlBusyMaxUs,
                  s.controlLatePerS, s.uartBytesPerS,
                  (unsigned long)s.imuErrors[0], (unsigned long)s.imuErrors[1], s.ledMode, (unsigned long)s.ledFrames,
                  (unsigned long)s.espnowSent, (unsigned long)s.espnowFailed, (unsigned long)s.freeHeap, s.pcaOk,
                  s.imuPresentMask);
  } else {
    g_bad++;
  }
#endif
}

static void radioUp() {
  // WiFi.mode() starts the driver asynchronously: wait for it before setting
  // the channel, or the call fails and the radio stays on channel 1
  WiFi.mode(WIFI_STA);
  uint32_t tw = millis();
  while (!WiFi.STA.started() && millis() - tw < 2000) delay(5);
  g_err = esp_wifi_set_channel(DONGLE_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_ps(WIFI_PS_NONE);
  if (g_err == ESP_OK) g_err = esp_now_init();
  if (g_err == ESP_OK) g_err = esp_now_register_recv_cb(onRecv);
#if DONGLE_BEACON_HZ > 0
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  if (g_err == ESP_OK) g_err = esp_now_register_send_cb(onSent);
  if (g_err == ESP_OK && !esp_now_is_peer_exist(kBroadcast)) {
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, kBroadcast, 6);
    peer.channel = DONGLE_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    g_err = esp_now_add_peer(&peer);
  }
  if (g_err == ESP_OK) {
    esp_now_rate_config_t cfg = {};
    cfg.phymode = WIFI_PHY_MODE_11G;
    cfg.rate = WIFI_PHY_RATE_24M;
    g_err = esp_now_set_peer_rate_config(kBroadcast, &cfg);
  }
#endif
}

#if DONGLE_BEACON_HZ > 0
// Paced beacon; watchdog restarts the radio if sends are refused with no
// callbacks for two seconds (the TX-path wedge seen under oversubscription)
static void beaconService() {
  static uint32_t nextUs = micros();
  static uint32_t lastCheckMs = millis(), lastAccepted = 0, lastNoMem = 0;
  static int wedged = 0;
  const uint32_t period = 1000000UL / DONGLE_BEACON_HZ;
  uint32_t now = micros();
  if ((int32_t)(now - nextUs) >= 0) {
    // Never burst to catch up after a stall (USB write): skip the missed
    // slots. And never queue more than 2 frames ahead of the send callback:
    // a full queue (NO_MEM) is what wedges the TX path.
    nextUs += period;
    if ((int32_t)(now - nextUs) > 0) nextUs = now + period;
    uint32_t outstanding = g_beaconAccepted - g_beaconCbOk;
    bool wanted = (int32_t)(millis() - g_beaconWantedUntilMs) < 0;
    if (!wanted) {
      // idle: nothing on the air, nothing queued
    } else if (outstanding < 3) {
      BeaconFrame f = {'B', 'C', g_beaconSeq, now};
      esp_err_t err = esp_now_send(kBroadcast, (const uint8_t *)&f, sizeof(f));
      if (err == ESP_OK) { g_beaconAccepted++; g_beaconSeq++; }
      else if (err == ESP_ERR_ESPNOW_NO_MEM) g_beaconNoMem++;
    } else {
      g_beaconSkipped++;
    }
  }
  uint32_t ms = millis();
  if (ms - lastCheckMs >= 1000) {
    lastCheckMs = ms;
    // Wedged: nothing accepted for a second while sends were attempted or
    // callbacks stopped coming (outstanding never drains)
    bool stuck = (g_beaconAccepted == lastAccepted && g_beaconNoMem != lastNoMem) ||
                 (g_beaconAccepted - g_beaconCbOk >= 3 && g_beaconAccepted == lastAccepted);
    if (stuck) wedged++; else wedged = 0;
    lastAccepted = g_beaconAccepted; lastNoMem = g_beaconNoMem;
    if (wedged >= 1) {
      wedged = 0;
      g_beaconRestarts++;
      esp_now_deinit();
      WiFi.mode(WIFI_OFF);
      delay(50);
      radioUp();
      g_beaconCbOk = g_beaconAccepted;  // nothing outstanding after a restart
    }
  }
}
#endif

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);

  radioUp();
#if !DONGLE_RAW
  uint8_t ch = 0;
  wifi_second_chan_t sc;
  esp_wifi_get_channel(&ch, &sc);
  Serial.printf("=== Eyeliner ESP-NOW dongle === channel %u (want %d), MAC %s, init %s, fast frame %u B, slow frame %u B\n",
                ch, DONGLE_CHANNEL, WiFi.macAddress().c_str(), esp_err_to_name(g_err), (unsigned)sizeof(TelemFast),
                (unsigned)sizeof(TelemSlow));
#endif
}

void loop() {
#if !DONGLE_RAW
  static uint32_t last = 0;
  if (millis() - last >= 2000) {
    last = millis();
    uint8_t ch = 0;
    wifi_second_chan_t sc;
    esp_wifi_get_channel(&ch, &sc);
    Serial.printf("-- ch %u init %s | %lu frames, %lu bad, %lu fast lost\n", ch, esp_err_to_name(g_err),
                  (unsigned long)g_frames, (unsigned long)g_bad, (unsigned long)g_lostFast);
  }
#endif
#if DONGLE_BEACON_HZ > 0
  beaconService();
  static uint32_t lastBeaconReport = 0;
  if (millis() - lastBeaconReport >= 5000) {
    lastBeaconReport = millis();
#if !DONGLE_RAW
    Serial.printf("-- beacon %d Hz (%s): accepted %lu cb ok %lu noMem %lu skipped %lu restarts %lu init %s\n", DONGLE_BEACON_HZ,
                  (int32_t)(millis() - g_beaconWantedUntilMs) < 0 ? "wanted" : "idle, SD off or no telemetry",
                  (unsigned long)g_beaconAccepted, (unsigned long)g_beaconCbOk, (unsigned long)g_beaconNoMem,
                  (unsigned long)g_beaconSkipped, (unsigned long)g_beaconRestarts, esp_err_to_name(g_err));
#endif
  }
  taskYIELD();
#else
  delay(1);
#endif
}
