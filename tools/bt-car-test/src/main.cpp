// Car Bluetooth presence test: can a gate ESP32 tell that a known car is nearby by paging the
// car stereo's classic-Bluetooth address (a remote-name request), the way a phone reconnects?
//
// Commands (Serial or UDP to CMD_PORT; results go to Serial + UDP LOG_HOST:LOG_PORT):
//   scan                 10 s inquiry: address, class, RSSI, name of every DISCOVERABLE device
//   page AA:BB:CC:DD:EE:FF        one remote-name request, logs HIT name / MISS status and time
//   brute AA:BB:CC:??:EE:FF       page all 256 values of the ?? byte (stops at the first HIT)
//   watch AA:..,BB:..    page these addresses in a loop forever (saved; resumes after power-up)
//   stop                 stop watch/brute (and clear the saved watch list)
//   status
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Preferences.h>
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_bt_device.h"
#include "secrets.h"

// Arduino releases all Bluetooth memory at boot unless the sketch says it uses Bluetooth.
extern "C" bool btInUse() { return true; }

static WiFiUDP logUdp, cmdUdp;
static Preferences prefs;
static volatile bool busy = false;          // a discovery or name request is in flight
static uint32_t t0;                         // start of the current operation
static esp_bd_addr_t cur;                   // address being paged
static uint8_t watchList[8][6]; static int watchN = 0, watchI = 0;
static bool watching = false, bruting = false; static int bruteI = 0, bruteSlot = -1;
static uint8_t bruteBase[6];
static uint32_t hits = 0, misses = 0;
static bool scanSeenReset = false;   // cleared when a scan starts

static void logf(const char *fmt, ...) {
  char b[300]; va_list a; va_start(a, fmt); vsnprintf(b, sizeof b, fmt, a); va_end(a);
  char line[340]; snprintf(line, sizeof line, "[%8.1f] %s", millis() / 1000.0, b);
  Serial.println(line);
  if (WiFi.status() == WL_CONNECTED) { logUdp.beginPacket(LOG_HOST, LOG_PORT); logUdp.print(line); logUdp.endPacket(); }
}

static String fmtAddr(const uint8_t *a) {
  char s[18]; snprintf(s, sizeof s, "%02X:%02X:%02X:%02X:%02X:%02X", a[0], a[1], a[2], a[3], a[4], a[5]); return s;
}

// Parse "AA:BB:CC:DD:EE:FF"; "??" in one position marks the brute-force slot (returned in *slot).
static bool parseAddr(const String &s, uint8_t *out, int *slot = nullptr) {
  if (s.length() < 17) return false;
  if (slot) *slot = -1;
  for (int i = 0; i < 6; i++) {
    String p = s.substring(i * 3, i * 3 + 2);
    if (p == "??") { if (!slot) return false; *slot = i; out[i] = 0; continue; }
    char *e; long v = strtol(p.c_str(), &e, 16); if (*e) return false; out[i] = v;
  }
  return true;
}

static void pageAddr(const uint8_t *a) {
  memcpy(cur, a, 6); busy = true; t0 = millis();
  esp_err_t r = esp_bt_gap_read_remote_name(cur);
  if (r != ESP_OK) { busy = false; logf("page %s: request failed (%s)", fmtAddr(cur).c_str(), esp_err_to_name(r)); }
}

static void gapCb(esp_bt_gap_cb_event_t ev, esp_bt_gap_cb_param_t *p) {
  switch (ev) {
  case ESP_BT_GAP_DISC_RES_EVT: {
    int rssi = 0; uint32_t cod = 0; char name[64] = "";
    for (int i = 0; i < p->disc_res.num_prop; i++) {
      esp_bt_gap_dev_prop_t *pr = &p->disc_res.prop[i];
      if (pr->type == ESP_BT_GAP_DEV_PROP_RSSI) rssi = *(int8_t *)pr->val;
      else if (pr->type == ESP_BT_GAP_DEV_PROP_COD) cod = *(uint32_t *)pr->val;
      else if (pr->type == ESP_BT_GAP_DEV_PROP_BDNAME) { int n = min(pr->len, 63); memcpy(name, pr->val, n); name[n] = 0; }
      else if (pr->type == ESP_BT_GAP_DEV_PROP_EIR && !name[0]) {
        uint8_t len = 0; uint8_t *d = esp_bt_gap_resolve_eir_data((uint8_t *)pr->val, ESP_BT_EIR_TYPE_CMPL_LOCAL_NAME, &len);
        if (!d) d = esp_bt_gap_resolve_eir_data((uint8_t *)pr->val, ESP_BT_EIR_TYPE_SHORT_LOCAL_NAME, &len);
        if (d) { int n = min((int)len, 63); memcpy(name, d, n); name[n] = 0; }
      }
    }
    // Report each device once per scan (discoverable devices answer every inquiry train).
    static uint8_t seen[32][6]; static int nSeen = 0;
    if (!scanSeenReset) { nSeen = 0; scanSeenReset = true; }
    for (int i = 0; i < nSeen; i++) if (!memcmp(seen[i], p->disc_res.bda, 6)) return;
    if (!name[0]) return;                         // wait for a result that carries the name
    if (nSeen < 32) memcpy(seen[nSeen++], p->disc_res.bda, 6);
    logf("FOUND %s rssi %d dBm class 0x%06X name \"%s\"", fmtAddr(p->disc_res.bda).c_str(), rssi, cod, name);
    break;
  }
  case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
    if (p->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED) { busy = false; logf("scan done"); }
    break;
  case ESP_BT_GAP_READ_REMOTE_NAME_EVT: {
    uint32_t ms = millis() - t0;
    if (p->read_rmt_name.stat == ESP_BT_STATUS_SUCCESS) {
      hits++; logf("HIT  %s \"%s\" in %u ms", fmtAddr(cur).c_str(), (char *)p->read_rmt_name.rmt_name, ms);
      if (bruting) { bruting = false; logf("brute: FOUND %s", fmtAddr(cur).c_str()); }
    } else {
      misses++;
      if (!bruting) logf("MISS %s status %d after %u ms", fmtAddr(cur).c_str(), p->read_rmt_name.stat, ms);
    }
    busy = false;
    break;
  }
  default: break;
  }
}

static void saveWatch() {
  prefs.putBytes("w", watchList, watchN * 6); prefs.putInt("n", watching ? watchN : 0);
}

static void handle(String c) {
  c.trim(); if (!c.length()) return;
  logf("> %s", c.c_str());
  if (c == "scan") {
    if (busy) { logf("busy"); return; }
    watching = bruting = false; busy = true; scanSeenReset = false;
    esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 8, 0);   // 8 x 1.28 s
  } else if (c.startsWith("page ")) {
    uint8_t a[6]; if (!parseAddr(c.substring(5), a)) { logf("bad address"); return; }
    if (busy) { logf("busy"); return; }
    pageAddr(a);
  } else if (c.startsWith("brute ")) {
    if (!parseAddr(c.substring(6), bruteBase, &bruteSlot) || bruteSlot < 0) { logf("need one ?? byte"); return; }
    watching = false; bruting = true; bruteI = 0; logf("brute: paging 256 addresses, misses are not logged");
  } else if (c.startsWith("watch ")) {
    String l = c.substring(6); watchN = 0;
    while (l.length() && watchN < 8) {
      int k = l.indexOf(','); String one = k < 0 ? l : l.substring(0, k); l = k < 0 ? "" : l.substring(k + 1);
      one.trim(); if (parseAddr(one, watchList[watchN])) watchN++;
    }
    bruting = false; watching = watchN > 0; watchI = 0; saveWatch();
    logf("watching %d address(es)", watchN);
  } else if (c == "stop") {
    watching = bruting = false; saveWatch(); logf("stopped");
  } else if (c == "status") {
    logf("wifi %s ip %s rssi %d, busy %d watch %d(%d) brute %d(%d) hits %u misses %u heap %u",
         WiFi.status() == WL_CONNECTED ? "up" : "down", WiFi.localIP().toString().c_str(), WiFi.RSSI(),
         busy, watching, watchN, bruting, bruteI, hits, misses, ESP.getFreeHeap());
  } else logf("commands: scan | page <addr> | brute <addr with ?? byte> | watch <addr,addr> | stop | status");
}

void setup() {
  Serial.begin(115200); delay(200);
  WiFi.mode(WIFI_STA); WiFi.setHostname("bt-car-test"); WiFi.begin(WIFI_SSID, WIFI_PASS);
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) delay(250);
  logUdp.begin(0); cmdUdp.begin(CMD_PORT);

  esp_bt_controller_mem_release(ESP_BT_MODE_BLE);              // classic only: frees BLE memory
  esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
  cfg.mode = ESP_BT_MODE_CLASSIC_BT;
  esp_err_t e;
  if ((e = esp_bt_controller_init(&cfg))) { logf("BT controller init FAILED: %s", esp_err_to_name(e)); return; }
  if ((e = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT))) { logf("BT controller enable FAILED: %s", esp_err_to_name(e)); return; }
  if ((e = esp_bluedroid_init())) { logf("bluedroid init FAILED: %s", esp_err_to_name(e)); return; }
  if ((e = esp_bluedroid_enable())) { logf("bluedroid enable FAILED: %s", esp_err_to_name(e)); return; }
  esp_bt_dev_set_device_name("gate-bt-test");
  esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);   // we only ask, never answer
  esp_bt_gap_register_callback(gapCb);

  prefs.begin("bttest");
  watchN = prefs.getInt("n", 0);
  if (watchN > 0 && watchN <= 8) { prefs.getBytes("w", watchList, watchN * 6); watching = true; }
  else watchN = 0;
  uint8_t own[6]; memcpy(own, esp_bt_dev_get_address(), 6);
  logf("bt-car-test up: BT %s, wifi %s, %s", fmtAddr(own).c_str(), WiFi.localIP().toString().c_str(),
       watching ? "resuming watch" : "idle (send 'help')");
}

void loop() {
  static String line;
  while (Serial.available()) { char ch = Serial.read(); if (ch == '\n') { handle(line); line = ""; } else if (ch != '\r') line += ch; }
  int n = cmdUdp.parsePacket();
  if (n > 0) { char b[200]; int k = cmdUdp.read(b, sizeof b - 1); b[max(k, 0)] = 0; handle(String(b)); }
  if (WiFi.status() != WL_CONNECTED) {
    static uint32_t last = 0; if (millis() - last > 30000) { last = millis(); WiFi.reconnect(); }
  }
  if (busy) { delay(5); return; }
  if (bruting) {
    if (bruteI >= 256) { bruting = false; logf("brute: no answer from any of the 256"); return; }
    uint8_t a[6]; memcpy(a, bruteBase, 6); a[bruteSlot] = bruteI++;
    if (bruteI % 32 == 0) logf("brute: %d/256", bruteI);
    pageAddr(a);
  } else if (watching && watchN) {
    static uint32_t next = 0;
    if (millis() >= next) { pageAddr(watchList[watchI]); watchI = (watchI + 1) % watchN; next = millis() + 1000; }
  }
  delay(5);
}
