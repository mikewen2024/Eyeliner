/**
 * @file espnow_beacon.cpp
 * @brief ESP-NOW broadcast beacon for RSSI-based rotation sensing experiments.
 *        Flash onto the telemetry dongle (second XIAO ESP32-S3). Sends a tiny
 *        broadcast frame at a timer-paced rate; the robot stamps each arrival
 *        with its own clock and RSSI.
 *
 * Build/flash: pio run -e espnow_beacon -t upload --upload-port <dongle>
 *
 * Payload (10 B): 'B' 'C' <u32 seq> <u32 sender micros>
 *
 * Serial commands (newline-terminated):
 *   r <hz>   send rate in Hz, 0 = flat out (send until the queue is full)
 *   p <n>    PHY rate: 0 = 1M (ESP-NOW default), 1 = 6M, 2 = 24M, 3 = 54M, 4 = MCS7
 *   s        stop / start sending
 *   ?        help
 * Prints once a second: attempted / accepted sends, API errors, send-callback
 * ok / fail, achieved rate.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#ifndef BEACON_CHANNEL
#define BEACON_CHANNEL 6
#endif
#ifndef BEACON_HZ
#define BEACON_HZ 2000
#endif
#ifndef BEACON_PHY
#define BEACON_PHY 2  // 24M
#endif

struct __attribute__((packed)) BeaconFrame {
  uint8_t  m0, m1;
  uint32_t seq;
  uint32_t txUs;
};
static_assert(sizeof(BeaconFrame) == 10, "beacon size");

static const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static volatile uint32_t g_cbOk = 0, g_cbFail = 0;
static uint32_t g_attempt = 0, g_accepted = 0, g_noMem = 0, g_otherErr = 0;
static uint32_t g_hz = BEACON_HZ;
static int      g_phy = BEACON_PHY;
static bool     g_run = true;
static uint32_t g_seq = 0;
static esp_err_t g_lastErr = ESP_OK;

// Send -> callback latency: time the frame spent queued in the driver/MAC.
// A long latency means the radio could not transmit (channel busy, etc).
static volatile uint32_t g_txAt[256];
static volatile uint32_t g_txW = 0, g_txR = 0;
static volatile uint32_t g_latMaxUs = 0, g_latHist[4];  // <1 ms, 1-5 ms, 5-20 ms, >20 ms
static uint8_t g_channel = BEACON_CHANNEL;
static bool    g_psNone = false;  // z: toggle WiFi modem power save off/on
static void onSent(const wifi_tx_info_t *, esp_now_send_status_t status) {
  if (status == ESP_NOW_SEND_SUCCESS) g_cbOk++; else g_cbFail++;
  if (g_txR != g_txW) {
    uint32_t lat = micros() - g_txAt[g_txR & 255];
    g_txR++;
    if (lat > g_latMaxUs) g_latMaxUs = lat;
    g_latHist[lat < 1000 ? 0 : lat < 5000 ? 1 : lat < 20000 ? 2 : 3]++;
  }
}

static const char *phyName(int p) {
  switch (p) { case 0: return "1M"; case 1: return "6M"; case 2: return "24M"; case 3: return "54M"; case 4: return "MCS7"; default: return "?"; }
}

static esp_err_t applyPhy(int p) {
  esp_now_rate_config_t cfg = {};
  cfg.ersu = false; cfg.dcm = false;
  switch (p) {
    case 0: cfg.phymode = WIFI_PHY_MODE_11B; cfg.rate = WIFI_PHY_RATE_1M_L; break;
    case 1: cfg.phymode = WIFI_PHY_MODE_11G; cfg.rate = WIFI_PHY_RATE_6M; break;
    case 2: cfg.phymode = WIFI_PHY_MODE_11G; cfg.rate = WIFI_PHY_RATE_24M; break;
    case 3: cfg.phymode = WIFI_PHY_MODE_11G; cfg.rate = WIFI_PHY_RATE_54M; break;
    case 4: cfg.phymode = WIFI_PHY_MODE_HT20; cfg.rate = WIFI_PHY_RATE_MCS7_SGI; break;
    default: return ESP_ERR_INVALID_ARG;
  }
  esp_err_t err = esp_now_set_peer_rate_config(kBroadcast, &cfg);
  if (err != ESP_OK) {
    // Older global API as a fallback
    err = esp_wifi_config_espnow_rate(WIFI_IF_STA, cfg.rate);
  }
  if (err == ESP_OK) g_phy = p;
  return err;
}

// ESP-NOW TX path wedged (NO_MEM forever, no callbacks). esp_now_deinit/init
// alone does not clear it: cycle the whole WiFi driver.
static esp_err_t radioUp() {
  WiFi.mode(WIFI_STA);
  uint32_t tw = millis();
  while (!WiFi.STA.started() && millis() - tw < 2000) delay(5);
  esp_err_t err = esp_wifi_set_channel(g_channel, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_ps(WIFI_PS_NONE);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  if (err == ESP_OK) err = esp_now_init();
  if (err == ESP_OK) err = esp_now_register_send_cb(onSent);
  if (err == ESP_OK) {
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, kBroadcast, 6);
    peer.channel = g_channel;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    err = esp_now_add_peer(&peer);
  }
  return err;
}

static void radioRestart() {
  g_txR = g_txW;  // sends in flight are lost with the radio: resync the latency FIFO
  uint32_t t0 = millis();
  esp_now_deinit();
  WiFi.mode(WIFI_OFF);
  delay(50);
  esp_err_t err = radioUp();
  esp_err_t perr = applyPhy(g_phy);
  Serial.printf("# radio restart (%lu ms): %s, phy %s\n", (unsigned long)(millis() - t0), esp_err_to_name(err),
                esp_err_to_name(perr));
}

static void sendOne() {
  BeaconFrame f = {'B', 'C', g_seq, micros()};
  g_attempt++;
  esp_err_t err = esp_now_send(kBroadcast, (const uint8_t *)&f, sizeof(f));
  if (err == ESP_OK) { g_accepted++; g_seq++; g_txAt[g_txW & 255] = micros(); g_txW++; }
  else if (err == ESP_ERR_ESPNOW_NO_MEM) g_noMem++;
  else { g_otherErr++; g_lastErr = err; }
}

static void handleLine(char *line) {
  while (*line == ' ') line++;
  if (line[0] == 'r') {
    g_hz = (uint32_t)strtoul(line + 1, nullptr, 10);
    Serial.printf("# rate -> %lu Hz%s\n", (unsigned long)g_hz, g_hz == 0 ? " (flat out)" : "");
  } else if (line[0] == 'p') {
    int p = atoi(line + 1);
    // Changing the rate with frames queued wedged the TX path (every send
    // then returns NO_MEM for good): pause, let the queue drain, then apply
    bool wasRun = g_run; g_run = false; delay(100);
    esp_err_t err = applyPhy(p);
    g_run = wasRun;
    Serial.printf("# phy %d (%s) -> %s\n", p, phyName(p), esp_err_to_name(err));
  } else if (line[0] == 's') {
    g_run = !g_run;
    Serial.printf("# %s\n", g_run ? "running" : "stopped");
  } else if (line[0] == 'x') {
    radioRestart();
  } else if (line[0] == 'z') {
    g_psNone = !g_psNone;
    esp_err_t err = esp_wifi_set_ps(g_psNone ? WIFI_PS_NONE : WIFI_PS_MIN_MODEM);
    wifi_ps_type_t ps; esp_wifi_get_ps(&ps);
    Serial.printf("# power save -> %s (%s), now %d\n", g_psNone ? "NONE" : "MIN_MODEM", esp_err_to_name(err), (int)ps);
  } else if (line[0] == 'c') {
    int c = atoi(line + 1);
    if (c >= 1 && c <= 13) { g_channel = (uint8_t)c; radioRestart(); }
    Serial.printf("# channel -> %u\n", g_channel);
  } else if (line[0] == 'w') {
    // Survey: APs per channel (count / strongest), then back to our channel
    bool wasRun = g_run; g_run = false; delay(100);
    int n = WiFi.scanNetworks(false, true);
    int cnt[15] = {0}; int best[15]; for (int i = 0; i < 15; i++) best[i] = -127;
    for (int i = 0; i < n; i++) { int ch = WiFi.channel(i); if (ch >= 1 && ch <= 14) { cnt[ch]++; if (WiFi.RSSI(i) > best[ch]) best[ch] = WiFi.RSSI(i); } }
    Serial.printf("# scan: %d APs |", n);
    for (int ch = 1; ch <= 13; ch++) Serial.printf(" ch%d:%d(%d)", ch, cnt[ch], cnt[ch] ? best[ch] : 0);
    Serial.println();
    WiFi.scanDelete();
    radioRestart();
    g_run = wasRun;
  } else if (line[0] == '?') {
    Serial.println("# r <hz> | p <0:1M 1:6M 2:24M 3:54M 4:MCS7> | s | x (radio restart) | c <ch> | w (scan) | ?");
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);

  esp_err_t err = radioUp();
  esp_err_t perr = applyPhy(BEACON_PHY);
  uint8_t ch = 0; wifi_second_chan_t sc;
  esp_wifi_get_channel(&ch, &sc);
  Serial.printf("=== ESP-NOW beacon === ch %u MAC %s init %s phy %s (%s) rate %lu Hz\n", ch,
                WiFi.macAddress().c_str(), esp_err_to_name(err), phyName(g_phy), esp_err_to_name(perr),
                (unsigned long)g_hz);
}

void loop() {
  static char line[32]; static size_t n = 0;
  static uint32_t nextUs = micros();
  static uint32_t lastReport = millis();
  static uint32_t lastAccepted = 0, lastCbOk = 0, lastCbFail = 0, lastNoMem = 0;

  // Serial commands
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') { if (n) { line[n] = 0; handleLine(line); n = 0; } }
    else if (n < sizeof(line) - 1) line[n++] = c;
  }

  if (g_run) {
    if (g_hz == 0) {
      sendOne();
    } else {
      uint32_t period = 1000000UL / g_hz;
      uint32_t now = micros();
      if ((int32_t)(now - nextUs) >= 0) {
        sendOne();
        nextUs += period;
        if ((int32_t)(now - nextUs) > (int32_t)(10 * period)) nextUs = now;  // fell far behind: resync
      }
    }
  }

  uint32_t ms = millis();
  if (ms - lastReport >= 1000) {
    uint32_t dt = ms - lastReport;
    lastReport = ms;
    uint32_t cbOk = g_cbOk, cbFail = g_cbFail;
    Serial.printf("tx %s %-4s %5lu Hz set | accepted %5lu/s cb ok %5lu/s fail %4lu/s noMem %5lu/s | total seq %lu err %lu (%s)\n",
                  g_run ? "RUN " : "STOP", phyName(g_phy), (unsigned long)g_hz,
                  (unsigned long)((g_accepted - lastAccepted) * 1000 / dt),
                  (unsigned long)((cbOk - lastCbOk) * 1000 / dt), (unsigned long)((cbFail - lastCbFail) * 1000 / dt),
                  (unsigned long)((g_noMem - lastNoMem) * 1000 / dt), (unsigned long)g_seq, (unsigned long)g_otherErr,
                  esp_err_to_name(g_lastErr));
    Serial.printf("   ch %u tx latency: max %6lu us | <1ms %5lu  1-5ms %4lu  5-20ms %4lu  >20ms %4lu\n", g_channel,
                  (unsigned long)g_latMaxUs, (unsigned long)g_latHist[0], (unsigned long)g_latHist[1],
                  (unsigned long)g_latHist[2], (unsigned long)g_latHist[3]);
    g_latMaxUs = 0; g_latHist[0] = g_latHist[1] = g_latHist[2] = g_latHist[3] = 0;
    static int wedged = 0;
    if (g_run && g_accepted == lastAccepted && g_noMem != lastNoMem) wedged++; else wedged = 0;
    lastAccepted = g_accepted; lastCbOk = cbOk; lastCbFail = cbFail; lastNoMem = g_noMem;
    if (wedged >= 2) { wedged = 0; radioRestart(); }
  }
}
