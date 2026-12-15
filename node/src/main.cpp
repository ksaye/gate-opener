// Gate node: a standalone Heltec WiFi LoRa 32 V2 at the gate, on a LiPo + solar. It checks in with
// ChirpStack (US915 sub-band 2, OTAA, class A) on a schedule so Home Assistant can reach it: a downlink
// can only arrive right after an uplink, so the check-in interval is HA's command latency. Between
// check-ins the ESP32 light-sleeps (RAM and the LoRaWAN session survive) and the radio sleeps.
// Bluetooth car detection is added once the cars' addresses are known (tools/bt-car-test).
//
// Uplinks (all fit the 11-byte limit at US915 DR0):
//   40 check-in   bat mV u16, flags u8, uptime min u16, version u8, wifi minutes left u8, motion count u8, board temp i8, free heap kB u8 (capped 255) (temp: °C, from the SX1276 radio's sensor; the ESP32's own reads a fixed 53 on this chip)
//                 flags: 0 clock set, 1 day schedule now, 2 Wi-Fi on, 3 Wi-Fi connected, 4 gate opened
//                 since the last check-in, 5 time request (please send fPort 60), 6 motion now (radar), 7 Bluetooth pairing mode on
//                 A radar trigger (RCWL-0516 OUT on GPIO33) wakes the node and sends a check-in at once.
//   42 open result code u8 ('O' opened, 'S' stale, 'B' bad), fcnt echo u16
//   44 settings   day s u16, night s u16, day start h u8, day end h u8, relay ms u16 (8 bytes)
//   45 Wi-Fi      IPv4 4 bytes, RSSI i8 (once connected)
//   46 boot       reset reason u8 (esp_reset_reason_t), once after each start
//   47 BT pairing status u8 (0 = paired), BT address 6 bytes
//   48 BT name    last 2 bytes of the address, then up to 8 chars of the device's name
// Downlinks:
//   51 open gate  'O','P', fcnt u16: the low 16 bits of the uplink counter the bridge last saw. Refused
//                 when that is more than OPEN_MAX_AGE check-ins old (a command queued long ago, or a replay
//                 attempt; LoRaWAN's own frame counter already stops plain replays).
//   60 time       unix u32 (UTC), local offset s i32 (from HA's time zone)
//   61 settings   same 8 bytes as uplink 44
//   62 Wi-Fi creds ssid len u8, ssid, password (stored in NVS)
//   63 Wi-Fi      minutes u8 (0 = off): station mode + Arduino OTA, then off again
//   64 reboot     'R','B'
//   65 BT pairing minutes u8 (0 = off): classic Bluetooth discoverable as "Gate" (a phone), accepting pairing.
//                 Opening it IS the approval; it closes 15 s after a successful pairing.
//   66 BT forget  BT address 6 bytes (all 0xFF = forget every bond)
#include <Arduino.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <RadioLib.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>
#include <driver/gpio.h>
#include <esp_sleep.h>
#include <esp_task_wdt.h>
#include "esp_bt.h"
#include "esp_bt_device.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_spp_api.h"
#include <SSD1306Wire.h>

// Keep Arduino from releasing the Bluetooth controller's memory at boot (it does unless Bluetooth is "in use").
extern "C" bool btInUse() { return true; }
#include <sys/time.h>

#include "secrets.h"

static const int FW_VERSION = 22;
static const uint32_t AP_FALLBACK_MS = 45000;   // the configured Wi-Fi not joined by then: open the gate-node hotspot
static const int WDT_S = 120;            // a stuck loop (radio wait, Wi-Fi) reboots the node
static const int PIN_LORA_NSS = 18, PIN_LORA_DIO0 = 26, PIN_LORA_RST = 14, PIN_LORA_DIO1 = 35;
static const int PIN_VEXT = 21;          // OLED power, active low: off unless HA turns the OLED on (v20)
static const int PIN_RELAY = 23;         // relay module IN (active high), pulsed to open the gate
static const int PIN_VBAT = 37;          // Heltec V2.1: VBAT through 220k/100k
static const int PIN_VBAT_ALT = 13;      // Heltec V2.0 put the same divider on GPIO13
static const int PIN_LED = 25;
static const int PIN_RADAR = 33;         // RCWL-0516 OUT: high ~2 s per motion (pulled down when not fitted)
static const uint8_t SUB_BAND = 2;
static const uint32_t JOIN_RETRY_S = 30;
static const uint8_t OPEN_MAX_AGE = 3;   // check-ins

// SX1276 with its Module exposed, for the temperature read
class GateRadio : public SX1276 {
 public:
  using SX1276::SX1276;
  Module* module() { return getMod(); }
};
GateRadio radio = new Module(PIN_LORA_NSS, PIN_LORA_DIO0, PIN_LORA_RST, PIN_LORA_DIO1);
LoRaWANNode node(&radio, &US915, SUB_BAND);
Preferences store;
uint8_t appKey[] = {LORAWAN_APP_KEY};

struct Settings {
  uint16_t dayS = 10, nightS = 30;
  uint8_t dayStart = 7, dayEnd = 22;
  uint16_t relayMs = 500;
} cfg;

bool joined = false, clockSet = false, openedSinceCheckin = false, wifiOn = false, wifiReported = false;
bool sendSettingsNext = true, otaStarted = false;
int32_t tzOffset = 0;
uint32_t wifiUntilMs = 0;
uint8_t motionCount = 0; bool motionLatched = false; uint32_t lastMotionCheckin = 0;
bool bootReported = false;
uint8_t pendingResult[3]; bool havePendingResult = false;
uint16_t lastMv = 0; int8_t lastTemp = 0; uint32_t lastCheckinMs = 0;   // for the web page
WebServer web(80);
// ---- Bluetooth (classic): on only while pairing mode is open
bool btOn = false; uint32_t btUntilMs = 0;
void btStopAll();
bool btOpen();
void oledSet(uint8_t minutes);
struct BtEvent { uint8_t status; uint8_t addr[6]; char name[33]; uint8_t kind; uint32_t cod; };   // kind 1 = car found
// v17: cars (GM, others) never search; they wait for a phone to find them and start pairing. So while the window
// is open the node also runs inquiries, picks the first audio/video device (car stereo), and starts the pairing
// itself with an outgoing SPP connection (security runs before the channel opens, so a car without SPP still bonds).
volatile uint8_t btSt = 0; uint32_t btStMs = 0; uint8_t btTarget[6]; volatile bool btHaveTarget = false;
volatile bool btDiscStopped = false; volatile int btScn = -1; volatile bool btConnDone = false; bool btPaired = false;
uint8_t btFoundCount = 0;
// v20: pairing is accepted ONLY while the HA pairing window is open. The car test runs non-connectable (its connects
// are outgoing) and refuses any pairing request.
volatile bool btPairOpen = false;
String ckLast = "";   // last car-check result, for the OLED
// v20 OLED status screen for testing (HA switch, fPort 68 = minutes, 0 = off). fPort 69 from the bridge = gateway
// RSSI, SNR x4 and the temperature offset, so the screen shows what the gateways hear.
bool oledOn = false; uint32_t oledUntilMs = 0, oledDrawnMs = 0;
int8_t gwRssi = 0, gwSnr4 = 0, tempOffset = 0; bool haveGw = false; uint32_t gwAtMs = 0;
int16_t rxRssi = 0; bool haveRx = false;
SSD1306Wire oled(0x3c, 4, 15);
// v18 car-check test (no radar yet): every ~20 s page each bonded device. Step A = SDP (does it answer at all),
// step B = outgoing SPP connect with authentication (does it accept our stored bond). Every result goes out on fPort 50.
bool btCheck = false; volatile uint8_t ckFlags = 0; volatile uint32_t ckHandle = 0;
enum { CK_SDP_OK = 1, CK_AUTH_OK = 2, CK_AUTH_FAIL = 4, CK_SPP_OPEN = 8, CK_CL_FAIL = 16, CK_CLOSED = 32, CK_SDP_FAIL = 64 };
uint8_t ckIdx = 0; uint16_t ckTa = 0, ckTb = 0; uint8_t ckScn = 0; uint8_t ckAddr[6];
QueueHandle_t btEvents;
String btLastCode = "";
void btPairing(uint8_t minutes);
void btForget(const uint8_t* a);
String btBondList();
bool send(uint8_t port, const uint8_t* data, size_t len);
bool webStarted = false;
bool apMode = false; uint32_t wifiStartedMs = 0;   // fallback hotspot (v14)
bool netUp() { return wifiOn && (apMode || WiFi.status() == WL_CONNECTED); }
IPAddress ipNow() { return apMode ? WiFi.softAPIP() : WiFi.localIP(); }

uint16_t batteryMv() {
  // The divider is 220k/100k: VBAT = Vpin * 3.2. Read both possible pins, keep the plausible one.
  // V2.1: the divider's low side is switched by GPIO21 (shared with the OLED's Vext), LOW = connected. With it HIGH
  // the pin floats near full scale (~10 V after scaling), so connect it just for the reading (v16).
  auto readMv = [](int pin) { return (uint32_t)analogReadMilliVolts(pin) * 32 / 10; };
  uint32_t a = 0, b = 0;
  digitalWrite(PIN_VEXT, LOW); delay(20);
  for (int i = 0; i < 8; i++) { a += readMv(PIN_VBAT); if (!wifiOn) b += readMv(PIN_VBAT_ALT); }
  if (!oledOn) digitalWrite(PIN_VEXT, HIGH);   // Vext also powers the OLED (v20)
  a /= 8; b /= 8;
  Serial.printf("# vbat gpio37 %u mV, gpio13 %u mV\n", a, b);
  if (a >= 2500 && a <= 4500) return a;
  if (b >= 2500 && b <= 4500) return b;
  return a;
}

bool isDay() {
  if (!clockSet) return true;                       // unknown time: stay on the faster schedule
  time_t t = time(nullptr) + tzOffset;
  struct tm lt; gmtime_r(&t, &lt);
  if (cfg.dayStart <= cfg.dayEnd) return lt.tm_hour >= cfg.dayStart && lt.tm_hour < cfg.dayEnd;
  return lt.tm_hour >= cfg.dayStart || lt.tm_hour < cfg.dayEnd;   // a window across midnight
}

uint32_t intervalS() { return max<uint32_t>(5, isDay() ? cfg.dayS : cfg.nightS); }

void loadSettings() {
  if (store.getBytes("cfg", &cfg, sizeof cfg) != sizeof cfg) cfg = Settings();
}

void settingsBytes(uint8_t* b) {
  b[0] = cfg.dayS >> 8; b[1] = cfg.dayS; b[2] = cfg.nightS >> 8; b[3] = cfg.nightS;
  b[4] = cfg.dayStart; b[5] = cfg.dayEnd; b[6] = cfg.relayMs >> 8; b[7] = cfg.relayMs;
}

void applySettings(Settings s) {
  s.dayS = constrain(s.dayS, 5, 3600); s.nightS = constrain(s.nightS, 5, 3600);
  s.dayStart %= 24; s.dayEnd %= 24; s.relayMs = constrain(s.relayMs, 100, 5000);
  cfg = s; store.putBytes("cfg", &cfg, sizeof cfg); sendSettingsNext = true;   // reported to HA at the next check-in
}

void openGate() {
  Serial.printf("# OPEN: relay %u ms\n", cfg.relayMs);
  digitalWrite(PIN_RELAY, HIGH); delay(cfg.relayMs); digitalWrite(PIN_RELAY, LOW);
  openedSinceCheckin = true;
}

void wifiStart(uint8_t minutes) {
  if (minutes == 0) {
    if (webStarted) { web.stop(); webStarted = false; }
    if (wifiOn) { ArduinoOTA.end(); if (apMode) WiFi.softAPdisconnect(true); WiFi.disconnect(true); WiFi.mode(WIFI_OFF); }
    wifiOn = otaStarted = apMode = false; Serial.println("# Wi-Fi off");
    return;
  }
  String ssid = store.getString("ssid", ""), pass = store.getString("pass", "");
  if (!ssid.length()) { Serial.println("# Wi-Fi: no network configured"); return; }
  wifiUntilMs = millis() + minutes * 60000UL;
  // Wi-Fi and classic Bluetooth must take turns: starting Wi-Fi while Bluetooth runs aborts in coex_core_enable
  // (crashed v11 on 2026-12-13). Wi-Fi wins here; opening Bluetooth pairing turns Wi-Fi off.
  if (btOn) { Serial.println("# Wi-Fi requested: closing Bluetooth pairing first"); btStopAll(); }
  if (!wifiOn) {
    WiFi.mode(WIFI_STA); WiFi.setHostname("gate-node"); WiFi.setSleep(false);   // power save made the web page crawl
    // Default is a fast scan that joins the FIRST access point with this name, channel 1 first: the node sat on
    // a weak AP on ch 1 at -86 dBm while a -55 dBm AP was beside it (2026-12-14). Scan everything, take the strongest.
    WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN); WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
    WiFi.begin(ssid.c_str(), pass.c_str());
    wifiOn = true; wifiReported = false; otaStarted = false; apMode = false; wifiStartedMs = millis();
  }
  Serial.printf("# Wi-Fi on for %u min (%s)\n", minutes, ssid.c_str());
}

// ---------------------------------------------------------------- web server (only while Wi-Fi update mode is on)
// ESPHome-style page: live state, Open gate, settings, firmware upload, reboot. No password (update mode only).
static const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>gate-node</title><style>
body{font-family:-apple-system,Segoe UI,Roboto,sans-serif;margin:0;background:#f4f6f8;color:#222}
header{background:#18bcf2;color:#fff;padding:14px 20px}header h1{margin:0;font-size:22px}header p{margin:2px 0 0;opacity:.85;font-size:13px}
main{max-width:760px;margin:0 auto;padding:16px}section{background:#fff;border-radius:8px;box-shadow:0 1px 3px #0002;margin-bottom:16px}
h2{font-size:15px;margin:0;padding:12px 16px;border-bottom:1px solid #eee;color:#555}
table{width:100%;border-collapse:collapse}td{padding:8px 16px;border-bottom:1px solid #f0f0f0;font-size:14px}td:first-child{color:#666;width:45%}
button{background:#18bcf2;color:#fff;border:0;border-radius:4px;padding:7px 14px;font-size:14px;cursor:pointer}
button.warn{background:#e05050}input[type=number]{width:90px;padding:4px}.row{padding:12px 16px}#msg{color:#18a058;font-size:14px;padding:0 16px 12px}
</style></head><body><header><h1>gate-node</h1><p id="sub">LoRaWAN gate node</p></header><main>
<section><h2>States</h2><table id="st"></table></section>
<section><h2>Controls</h2><div class="row"><button onclick="act('open','Open the gate?')">Open gate</button>
<button class="warn" onclick="act('reboot','Reboot the node?')">Reboot</button>
<button onclick="act('wifioff','Turn Wi-Fi off? This page will go away.')">Wi-Fi off</button></div></section>
<section><h2>Settings</h2><form onsubmit="return save(event)"><table>
<tr><td>Daytime check-in (s)</td><td><input type="number" name="day_s" min="5" max="3600"></td></tr>
<tr><td>Off-hours check-in (s)</td><td><input type="number" name="night_s" min="5" max="3600"></td></tr>
<tr><td>Day starts (hour)</td><td><input type="number" name="day_start" min="0" max="23"></td></tr>
<tr><td>Day ends (hour)</td><td><input type="number" name="day_end" min="0" max="23"></td></tr>
<tr><td>Gate relay pulse (ms)</td><td><input type="number" name="relay_ms" min="100" max="5000" step="50"></td></tr>
</table><div class="row"><button>Save</button></div></form><div id="msg"></div></section>
<section><h2>Bluetooth bonds</h2><div class="row" id="bonds">loading...</div></section>
<section><h2>OTA Update</h2><form method="POST" action="/update" enctype="multipart/form-data" class="row">
<input type="file" name="update" accept=".bin"> <button>Update</button></form></section></main><script>
const L={battery_v:'Battery voltage',temp_raw:'Board temperature (raw, uncalibrated)',motion:'Motion',motion_count:'Motion triggers since check-in',
mode:'Check-in mode',interval_s:'Check-in interval (s)',last_checkin_s:'Last check-in (s ago)',fcnt:'LoRa uplink counter',
clock:'Clock',heap_kb:'Free heap (kB)',heap_min_kb:'Lowest free heap (kB)',uptime:'Uptime',wifi_rssi:'Wi-Fi signal (dBm)',
wifi_left_min:'Wi-Fi turns off in (min)',ip:'IP address',reset:'Last restart reason',version:'Firmware',bt:'Bluetooth',bt_code:'Last pairing code'};
let filled=false;
async function load(){try{const r=await fetch('/state');const j=await r.json();
document.getElementById('st').innerHTML=Object.keys(L).map(k=>'<tr><td>'+L[k]+'</td><td>'+j[k]+'</td></tr>').join('');
document.getElementById('sub').textContent='v'+j.version+' · '+j.ip;
if(!filled){for(const k of ['day_s','night_s','day_start','day_end','relay_ms'])document.querySelector('[name='+k+']').value=j[k];filled=true;}}catch(e){}}
async function act(a,q){if(!confirm(q))return;const r=await fetch('/'+a,{method:'POST'});document.getElementById('msg').textContent=await r.text();}
async function save(e){e.preventDefault();const r=await fetch('/settings',{method:'POST',body:new URLSearchParams(new FormData(e.target))});
document.getElementById('msg').textContent=await r.text();filled=false;return false;}
load();setInterval(load,2000);
fetch('/bonds').then(r=>r.text()).then(t=>document.getElementById('bonds').innerHTML=t);
</script></body></html>)HTML";

// Restart from the web page (update or reboot) keeps Wi-Fi update mode on for the minutes that were left.
void restartKeepingWifi() {
  if (wifiOn) store.putUChar("wifiResume", (uint8_t)min<uint32_t>(255, (wifiUntilMs - millis()) / 60000 + 1));
  delay(300); ESP.restart();
}

static const char* resetName(int r) {
  static const char* n[] = {"unknown", "power on", "external pin", "software restart", "crash (panic)", "interrupt watchdog",
                            "task watchdog (hung)", "other watchdog", "deep sleep wake", "brownout (low voltage)", "SDIO"};
  return r >= 0 && r <= 10 ? n[r] : "?";
}

// No password (owner, 2026-12-14): the page only exists in Wi-Fi update mode, which HA turns on and which ends itself.
bool webAuth() { return true; }

void webState() {
  if (!webAuth()) return;
  char clock[24] = "not set";
  if (clockSet) { time_t t = time(nullptr) + tzOffset; struct tm lt; gmtime_r(&t, &lt); strftime(clock, sizeof clock, "%Y-%m-%d %H:%M:%S", &lt); }
  uint32_t up = millis() / 1000;
  char buf[1000];
  snprintf(buf, sizeof buf,
    "{\"battery_v\":\"%.2f\",\"temp_raw\":%d,\"motion\":\"%s\",\"motion_count\":%u,\"mode\":\"%s\",\"interval_s\":%u,"
    "\"last_checkin_s\":%u,\"fcnt\":%u,\"clock\":\"%s\",\"heap_kb\":%u,\"heap_min_kb\":%u,\"uptime\":\"%ud %02u:%02u:%02u\","
    "\"wifi_rssi\":%d,\"wifi_left_min\":%u,\"ip\":\"%s\",\"reset\":\"%s\",\"version\":%d,\"bt\":\"%s\",\"bt_code\":\"%s\","
    "\"day_s\":%u,\"night_s\":%u,\"day_start\":%u,\"day_end\":%u,\"relay_ms\":%u}",
    lastMv / 1000.0, lastTemp, digitalRead(PIN_RADAR) ? "detected" : "clear", motionCount, isDay() ? "Day" : "Off-hours",
    intervalS(), (millis() - lastCheckinMs) / 1000, (unsigned)node.getFCntUp(), clock, ESP.getFreeHeap() / 1024,
    ESP.getMinFreeHeap() / 1024, up / 86400, up / 3600 % 24, up / 60 % 60, up % 60, WiFi.RSSI(),
    (unsigned)((wifiUntilMs - millis()) / 60000 + 1), ipNow().toString().c_str(), resetName(esp_reset_reason()),
    FW_VERSION, btOn ? "pairing open (as Gate)" : "off", btLastCode.c_str(), cfg.dayS, cfg.nightS, cfg.dayStart, cfg.dayEnd, cfg.relayMs);
  web.send(200, "application/json", buf);
}

void webBegin() {
  web.on("/", HTTP_GET, [] { if (webAuth()) web.send_P(200, "text/html", PAGE); });
  web.on("/state", HTTP_GET, webState);
  web.on("/bonds", HTTP_GET, [] { web.send(200, "text/html", btBondList()); });
  web.on("/open", HTTP_POST, [] { if (!webAuth()) return; openGate(); web.send(200, "text/plain", "Gate opened."); });
  web.on("/reboot", HTTP_POST, [] { if (!webAuth()) return; web.send(200, "text/plain", "Rebooting..."); restartKeepingWifi(); });
  web.on("/wifioff", HTTP_POST, [] { if (!webAuth()) return; web.send(200, "text/plain", "Wi-Fi off."); delay(300); wifiStart(0); });
  web.on("/settings", HTTP_POST, [] {
    if (!webAuth()) return;
    Settings s = cfg;
    if (web.hasArg("day_s")) s.dayS = web.arg("day_s").toInt();
    if (web.hasArg("night_s")) s.nightS = web.arg("night_s").toInt();
    if (web.hasArg("day_start")) s.dayStart = web.arg("day_start").toInt();
    if (web.hasArg("day_end")) s.dayEnd = web.arg("day_end").toInt();
    if (web.hasArg("relay_ms")) s.relayMs = web.arg("relay_ms").toInt();
    applySettings(s);
    web.send(200, "text/plain", "Saved. Home Assistant gets the new settings at the next check-in.");
  });
  web.on("/update", HTTP_POST,
    [] {
      if (!webAuth()) return;
      bool ok = !Update.hasError();
      web.send(200, "text/html", ok ? "<meta http-equiv=refresh content='15;url=/'>Update OK, rebooting..." : "Update FAILED");
      delay(200); if (ok) restartKeepingWifi();
    },
    [] {
      HTTPUpload& u = web.upload();
      esp_task_wdt_reset();
      if (u.status == UPLOAD_FILE_START) { Serial.printf("# web OTA: %s\n", u.filename.c_str()); Update.begin(UPDATE_SIZE_UNKNOWN); }
      else if (u.status == UPLOAD_FILE_WRITE) Update.write(u.buf, u.currentSize);
      else if (u.status == UPLOAD_FILE_END) { Update.end(true); Serial.printf("# web OTA: %u bytes\n", u.totalSize); }
    });
  web.begin();
  webStarted = true;
}

void wifiPoll() {
  if (!wifiOn) return;
  if ((int32_t)(millis() - wifiUntilMs) >= 0) { wifiStart(0); return; }
  // Can't reach the configured network (e.g. at the gate): become a WPA2 hotspot "gate-node" with the same web page
  // at http://192.168.4.1/. STA retries stop (they would hop channels under the hotspot).
  if (!apMode && WiFi.status() != WL_CONNECTED && millis() - wifiStartedMs > AP_FALLBACK_MS) {
    WiFi.disconnect(false); WiFi.mode(WIFI_AP);
    apMode = WiFi.softAP("gate-node", AP_PASSWORD);
    wifiReported = false; otaStarted = false;
    Serial.printf("# no Wi-Fi network: hotspot gate-node %s at %s\n", apMode ? "up" : "FAILED", WiFi.softAPIP().toString().c_str());
  }
  if (netUp() && !otaStarted) {
    ArduinoOTA.setHostname("gate-node");   // no password, like the web page
    ArduinoOTA.onStart([] { Serial.println("# OTA start"); });
    ArduinoOTA.begin(); otaStarted = true;
    if (!webStarted) webBegin();
    Serial.printf("# Wi-Fi up %s%s, OTA ready\n", ipNow().toString().c_str(), apMode ? " (hotspot)" : "");
  }
  if (otaStarted) ArduinoOTA.handle();
  if (webStarted) web.handleClient();
}

void handleDownlink(uint8_t port, const uint8_t* d, size_t n) {
  Serial.printf("# RX port %u, %u bytes\n", port, (unsigned)n);
  if (port == 51 && n == 4 && d[0] == 'O' && d[1] == 'P') {
    uint16_t want = (d[2] << 8) | d[3], now = node.getFCntUp() & 0xFFFF;
    uint16_t age = now - want;
    bool ok = age <= OPEN_MAX_AGE;
    if (ok) openGate();
    pendingResult[0] = ok ? 'O' : 'S'; pendingResult[1] = want >> 8; pendingResult[2] = want;
    havePendingResult = true;
  } else if (port == 60 && n == 8) {
    uint32_t unix = (d[0] << 24) | (d[1] << 16) | (d[2] << 8) | d[3];
    tzOffset = (int32_t)((d[4] << 24) | (d[5] << 16) | (d[6] << 8) | d[7]);
    struct timeval tv = {(time_t)unix, 0}; settimeofday(&tv, nullptr);
    clockSet = true; store.putInt("tz", tzOffset);
    Serial.printf("# clock set %u, tz %d\n", unix, tzOffset);
  } else if (port == 61 && n == 8) {
    Settings s;
    s.dayS = (d[0] << 8) | d[1]; s.nightS = (d[2] << 8) | d[3]; s.dayStart = d[4] % 24; s.dayEnd = d[5] % 24;
    s.relayMs = (d[6] << 8) | d[7];
    applySettings(s);
  } else if (port == 62 && n >= 1 && d[0] <= n - 1) {
    store.putString("ssid", String((const char*)d + 1).substring(0, d[0]));
    String pass; for (size_t i = 1 + d[0]; i < n; i++) pass += (char)d[i];
    store.putString("pass", pass);
    Serial.printf("# Wi-Fi network saved (%u-char name)\n", d[0]);
  } else if (port == 63 && n == 1) {
    wifiStart(d[0]);
  } else if (port == 67 && n == 1) {   // car-check test window, minutes (0 = stop)
    if (!d[0]) btStopAll();
    else if (btOpen()) {
      btPairOpen = false;
      esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);   // outgoing connects only (v20)
      btCheck = true; btSt = 0; btStMs = millis() - 15000; btUntilMs = millis() + d[0] * 60000UL;
      Serial.printf("# car check test for %u min\n", d[0]);
    }
  } else if (port == 68 && n == 1) {
    oledSet(d[0]);
  } else if (port == 69 && n == 3) {
    gwRssi = (int8_t)d[0]; gwSnr4 = (int8_t)d[1]; tempOffset = (int8_t)d[2]; haveGw = true; gwAtMs = millis();
  } else if (port == 65 && n == 1) {
    btPairing(d[0]);
  } else if (port == 66 && n == 6) {
    btForget(d);
  } else if (port == 64 && n == 2 && d[0] == 'R' && d[1] == 'B') {
    Serial.println("# reboot requested"); delay(100); ESP.restart();
  }
}

// One uplink + its receive windows. Returns false on a radio/network error.
// At SF10 (US915 DR0) a frame holds 11 bytes, and pending MAC answers (FOpts) take some of them. A check-in that
// doesn't fit is trimmed (its last fields are optional); anything else is preceded by an empty frame that carries the
// MAC answers out. Without this a 10-byte check-in after a join failed forever with -4 (v6, 2026-12-13).
bool send(uint8_t port, const uint8_t* data, size_t len) {
  uint8_t down[256]; size_t downLen = 0;
  LoRaWANEvent_t evUp, evDown;
  size_t room = node.getMaxPayloadLen();
  if (len > room) {
    Serial.printf("# %u bytes, only %u fit\n", (unsigned)len, (unsigned)room);
    if (port == 40 && room >= 7) len = room;
    else {
      int16_t e = node.sendReceive((const uint8_t*)"", 0, 40, down, &downLen, false, &evUp, &evDown);
      radio.sleep();
      Serial.printf("# empty frame to flush MAC answers: %d\n", e);
      if (e > 0 && downLen > 0 && evDown.fPort > 0) handleDownlink(evDown.fPort, down, downLen);
      downLen = 0;
      if (len > node.getMaxPayloadLen()) return false;
    }
  }
  int16_t st = node.sendReceive(data, len, port, down, &downLen, false, &evUp, &evDown);
  radio.sleep();
  Serial.printf("# TX port %u fcnt %u: %d\n", port, (unsigned)evUp.fCnt, st);
  if (st > 0) { rxRssi = (int16_t)radio.getRSSI(); haveRx = true; }
  if (st > 0 && downLen > 0 && evDown.fPort > 0) handleDownlink(evDown.fPort, down, downLen);
  return st >= RADIOLIB_ERR_NONE;
}

// SX1276 die temperature (datasheet 2.1.3.8): FSK mode, RxSynth, temp monitor on for >140 us, then read RegTemp
// (0x3C, -1 C per LSB, uncalibrated). RadioLib's getTempRaw() returned 0 here. Leaves the radio in LoRa sleep;
// LoRaWAN reconfigures the radio before every uplink.
int8_t radioTemp() {
  Module* m = radio.module();
  m->SPIwriteRegister(0x01, 0x80);                 // LoRa sleep
  m->SPIwriteRegister(0x01, 0x00);                 // FSK sleep
  m->SPIwriteRegister(0x01, 0x01); delay(1);       // FSK standby
  m->SPIwriteRegister(0x01, 0x04); delay(1);       // FSK RxSynth
  uint8_t cal = m->SPIreadRegister(0x3B);
  m->SPIwriteRegister(0x3B, cal & ~0x01); delay(2); // TempMonitorOff = 0: measure
  m->SPIwriteRegister(0x3B, cal | 0x01);           // stop
  m->SPIwriteRegister(0x01, 0x01);                 // FSK standby
  uint8_t raw = m->SPIreadRegister(0x3C);
  m->SPIwriteRegister(0x01, 0x00);                 // FSK sleep
  m->SPIwriteRegister(0x01, 0x80);                 // back to LoRa sleep
  Serial.printf("# radio temp reg 0x%02X, imagecal 0x%02X\n", raw, cal);
  return (int8_t)(-(int8_t)raw);
}

// ---------------------------------------------------------------- Bluetooth pairing (test, v11)
String btAddrStr(const uint8_t* a) { char b[18]; snprintf(b, sizeof b, "%02X:%02X:%02X:%02X:%02X:%02X", a[0], a[1], a[2], a[3], a[4], a[5]); return b; }
String btKey(const uint8_t* a) { char b[13]; snprintf(b, sizeof b, "%02x%02x%02x%02x%02x%02x", a[0], a[1], a[2], a[3], a[4], a[5]); return b; }

void btGap(esp_bt_gap_cb_event_t ev, esp_bt_gap_cb_param_t* p) {
  switch (ev) {
    case ESP_BT_GAP_AUTH_CMPL_EVT: {
      if (btCheck) {
        ckFlags |= p->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS ? CK_AUTH_OK : CK_AUTH_FAIL;
        // a new bond outside the pairing window must not stay (belt and braces: requests are refused below)
        if (p->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS && memcmp(p->auth_cmpl.bda, ckAddr, 6))
          esp_bt_gap_remove_bond_device(p->auth_cmpl.bda);
        break;
      }
      BtEvent e = {}; e.status = p->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS ? 0 : (uint8_t)p->auth_cmpl.stat;
      memcpy(e.addr, p->auth_cmpl.bda, 6); strncpy(e.name, (const char*)p->auth_cmpl.device_name, 32);
      xQueueSend(btEvents, &e, 0);
      break;
    }
    case ESP_BT_GAP_CFM_REQ_EVT:     // numeric comparison: the car shows the same number; accept (test mode)
      btLastCode = String(p->cfm_req.num_val);
      Serial.printf("# BT confirm %s code %06u\n", btAddrStr(p->cfm_req.bda).c_str(), p->cfm_req.num_val);
      esp_bt_gap_ssp_confirm_reply(p->cfm_req.bda, btPairOpen);   // v20: refused outside the pairing window
      break;
    case ESP_BT_GAP_KEY_NOTIF_EVT:   // passkey display: the car asks for this number
      btLastCode = String(p->key_notif.passkey);
      Serial.printf("# BT passkey %06u\n", p->key_notif.passkey);
      break;
    case ESP_BT_GAP_PIN_REQ_EVT: {   // legacy pairing: PIN 0000
      esp_bt_pin_code_t pin = {'0', '0', '0', '0'};
      if (!btPairOpen) { esp_bt_gap_pin_reply(p->pin_req.bda, false, 0, pin); break; }
      Serial.printf("# BT PIN request from %s: 0000\n", btAddrStr(p->pin_req.bda).c_str());
      btLastCode = "PIN 0000";
      esp_bt_gap_pin_reply(p->pin_req.bda, true, 4, pin);
      break;
    }
    case ESP_BT_GAP_DISC_RES_EVT: {
      uint32_t cod = 0;
      for (int i = 0; i < p->disc_res.num_prop; i++)
        if (p->disc_res.prop[i].type == ESP_BT_GAP_DEV_PROP_COD) cod = *(uint32_t*)p->disc_res.prop[i].val;
      if (esp_bt_gap_get_cod_major_dev(cod) != ESP_BT_COD_MAJOR_DEV_AV) break;
      if (!btHaveTarget && !btPaired) {
        memcpy(btTarget, p->disc_res.bda, 6); btHaveTarget = true; esp_bt_gap_cancel_discovery();
        BtEvent e = {}; e.kind = 1; e.cod = cod; memcpy(e.addr, p->disc_res.bda, 6); xQueueSend(btEvents, &e, 0);
      }
      break;
    }
    case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
      if (p->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED) btDiscStopped = true;
      break;
    case ESP_BT_GAP_MODE_CHG_EVT:
      Serial.printf("# BT link %s mode %d\n", btAddrStr(p->mode_chg.bda).c_str(), p->mode_chg.mode);
      break;
    default: break;
  }
}

void btSpp(esp_spp_cb_event_t ev, esp_spp_cb_param_t* p) {
  if (ev == ESP_SPP_SRV_OPEN_EVT) Serial.printf("# BT SPP opened by %s\n", btAddrStr(p->srv_open.rem_bda).c_str());
  if (ev == ESP_SPP_CLOSE_EVT) { Serial.println("# BT SPP closed"); btConnDone = true; }
  if (btCheck) {
    if (ev == ESP_SPP_DISCOVERY_COMP_EVT) {
      bool ok = p->disc_comp.status == ESP_SPP_SUCCESS;
      ckFlags |= ok ? CK_SDP_OK : CK_SDP_FAIL; btScn = ok && p->disc_comp.scn_num > 0 ? p->disc_comp.scn[0] : 0;
    }
    if (ev == ESP_SPP_OPEN_EVT) { ckFlags |= CK_SPP_OPEN; ckHandle = p->open.handle; }
    if (ev == ESP_SPP_CL_INIT_EVT && p->cl_init.status != ESP_SPP_SUCCESS) ckFlags |= CK_CL_FAIL;
    if (ev == ESP_SPP_CLOSE_EVT) ckFlags |= CK_CLOSED;
    return;
  }
  if (ev == ESP_SPP_DISCOVERY_COMP_EVT)
    btScn = (p->disc_comp.status == ESP_SPP_SUCCESS && p->disc_comp.scn_num > 0) ? p->disc_comp.scn[0] : 0;
  if (ev == ESP_SPP_OPEN_EVT) Serial.println("# BT SPP client open");
  if (ev == ESP_SPP_CL_INIT_EVT && p->cl_init.status != ESP_SPP_SUCCESS) btConnDone = true;
}

bool btOpen() {
  if (btOn) return true;
  if (wifiOn) { Serial.println("# Bluetooth requested: turning Wi-Fi off first"); wifiStart(0); }
  esp_bt_controller_status_t cs = esp_bt_controller_get_status();
  esp_err_t e = ESP_OK;
  if (cs == ESP_BT_CONTROLLER_STATUS_IDLE) {
    static bool released = false;
    if (!released) { esp_bt_controller_mem_release(ESP_BT_MODE_BLE); released = true; }
    esp_bt_controller_config_t c = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    c.mode = ESP_BT_MODE_CLASSIC_BT;
    if ((e = esp_bt_controller_init(&c))) { Serial.printf("# BT init: %s\n", esp_err_to_name(e)); return false; }
  }
  if ((e = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT)) && e != ESP_ERR_INVALID_STATE) { Serial.printf("# BT enable: %s\n", esp_err_to_name(e)); return false; }
  // v22: classic-BT TX at the ESP32 maximum (+9 dBm) for range; the default left the truck at ~26 ft in open air.
  if ((e = esp_bredr_tx_power_set(ESP_PWR_LVL_P9, ESP_PWR_LVL_P9))) Serial.printf("# BT TX power: %s\n", esp_err_to_name(e));
  if ((e = esp_bluedroid_init()) && e != ESP_ERR_INVALID_STATE) { Serial.printf("# bluedroid init: %s\n", esp_err_to_name(e)); return false; }
  if ((e = esp_bluedroid_enable()) && e != ESP_ERR_INVALID_STATE) { Serial.printf("# bluedroid enable: %s\n", esp_err_to_name(e)); return false; }
  esp_bt_dev_set_device_name("Gate");
  esp_bt_gap_register_callback(btGap);
  esp_bt_sp_param_t pt = ESP_BT_SP_IOCAP_MODE; esp_bt_io_cap_t io = ESP_BT_IO_CAP_IO;   // display + yes/no, like a phone
  esp_bt_gap_set_security_param(pt, &io, sizeof io);
  esp_bt_pin_code_t pin = {'0', '0', '0', '0'}; esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_VARIABLE, 0, pin);
  esp_bt_cod_t cod = {}; cod.major = ESP_BT_COD_MAJOR_DEV_PHONE; cod.minor = 0x03;   // smartphone
  cod.service = ESP_BT_COD_SRVC_TELEPHONY | ESP_BT_COD_SRVC_OBJ_TRANSFER;
  esp_bt_gap_set_cod(cod, ESP_BT_SET_COD_ALL);
  esp_spp_register_callback(btSpp);
  esp_spp_init(ESP_SPP_MODE_CB);
  esp_spp_start_srv(ESP_SPP_SEC_AUTHENTICATE, ESP_SPP_ROLE_SLAVE, 0, "Gate");
  esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);   // btPairing opens it (v20)
  btOn = true; btSt = 0; btStMs = millis() - 10000; btHaveTarget = false; btPaired = false; btFoundCount = 0;
  Serial.printf("# BT pairing open as \"Gate\" (%s)\n", btAddrStr(esp_bt_dev_get_address()).c_str());
  return true;
}

// Outgoing pairing state machine, run from the main loop while the window is open (v17).
// ---------------------------------------------------------------- OLED status screen (v20, testing)
static const float LIPO_V[] = {4.20, 4.10, 4.00, 3.90, 3.80, 3.75, 3.70, 3.65, 3.60, 3.50, 3.40, 3.30};
static const uint8_t LIPO_P[] = {100, 90, 79, 66, 51, 42, 32, 22, 14, 6, 2, 0};   // same table as the bridge
int lipoPct(float v) {
  if (v >= LIPO_V[0]) return 100;
  for (int i = 0; i < 11; i++)
    if (v >= LIPO_V[i + 1]) return LIPO_P[i + 1] + (int)((v - LIPO_V[i + 1]) / (LIPO_V[i] - LIPO_V[i + 1]) * (LIPO_P[i] - LIPO_P[i + 1]));
  return 0;
}

void oledSet(uint8_t minutes) {
  if (!minutes) {
    if (oledOn) { oled.displayOff(); oledOn = false; digitalWrite(PIN_VEXT, HIGH); Serial.println("# OLED off"); }
    return;
  }
  if (!oledOn) {
    digitalWrite(PIN_VEXT, LOW); delay(50);
    pinMode(16, OUTPUT); digitalWrite(16, LOW); delay(20); digitalWrite(16, HIGH); delay(20);   // OLED reset
    oled.init(); oled.flipScreenVertically(); oled.setFont(ArialMT_Plain_10);
    oledOn = true; oledDrawnMs = 0;
  }
  oledUntilMs = millis() + minutes * 60000UL;
  Serial.printf("# OLED on for %u min\n", minutes);
}

void oledDraw() {
  if (!oledOn) return;
  if ((int32_t)(millis() - oledUntilMs) >= 0) { oledSet(0); return; }
  if (oledDrawnMs && millis() - oledDrawnMs < 1000) return;
  oledDrawnMs = millis();
  char l[6][40];
  char clk[12] = "--:--:--";
  if (clockSet) { time_t t = time(nullptr) + tzOffset; struct tm lt; gmtime_r(&t, &lt); strftime(clk, sizeof clk, "%H:%M:%S", &lt); }
  snprintf(l[0], 40, "Gate v%d   %s", FW_VERSION, clk);
  float v = lastMv / 1000.0f;
  int tf = (int)lroundf((lastTemp + tempOffset) * 9.0f / 5.0f + 32);   // Fahrenheit (owner, v21)
  if (v > 2.5f && v < 4.5f) snprintf(l[1], 40, "Bat %.2fV %d%%   %dF", v, lipoPct(v), tf);
  else snprintf(l[1], 40, "Bat --   %dF", tf);
  if (haveGw) snprintf(l[2], 40, "GW %d dBm %.1f dB (%lus)", gwRssi, gwSnr4 / 4.0f, (unsigned long)((millis() - gwAtMs) / 1000));
  else snprintf(l[2], 40, "GW waiting for bridge");
  if (haveRx) snprintf(l[3], 40, "Node rx %d dBm", rxRssi); else snprintf(l[3], 40, "Node rx --");
  if (netUp()) { IPAddress ip = ipNow(); snprintf(l[3] + strlen(l[3]), 40 - strlen(l[3]), "  W%d", apMode ? 0 : (int)WiFi.RSSI());
                 snprintf(l[4], 40, "IP %u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]); }
  else snprintf(l[4], 40, wifiOn ? "Wi-Fi connecting" : "Wi-Fi off");
  int bonds = btOn ? esp_bt_gap_get_bond_device_num() : -1;
  const char* mode = !btOn ? "off" : btPairOpen ? "PAIRING" : btCheck ? "car test" : "on";
  if (btOn && btCheck && ckLast.length()) snprintf(l[5], 40, "BT %s: %s", mode, ckLast.c_str());
  else if (bonds >= 0) snprintf(l[5], 40, "BT %s, %d paired", mode, bonds);
  else snprintf(l[5], 40, "BT %s", mode);
  oled.clear();
  for (int i = 0; i < 6; i++) oled.drawString(0, i * 10 + 2, l[i]);
  oled.display();
}

void btCheckStep() {
  uint32_t now = millis(), age = now - btStMs;
  switch (btSt) {
    case 0: {   // pick the next bonded device, start SDP
      if (age < 20000) return;
      int n = esp_bt_gap_get_bond_device_num();
      if (n <= 0) { btStMs = now; return; }
      esp_bd_addr_t* list = (esp_bd_addr_t*)malloc(n * sizeof(esp_bd_addr_t));
      esp_bt_gap_get_bond_device_list(&n, list);
      memcpy(ckAddr, list[ckIdx++ % n], 6); free(list);
      ckFlags = 0; ckHandle = 0; btScn = -1; ckTa = ckTb = 0;
      esp_spp_start_discovery(ckAddr); btSt = 1; btStMs = now;
      return;
    }
    case 1:   // SDP: answered or not
      if (!(ckFlags & (CK_SDP_OK | CK_SDP_FAIL)) && age < 15000) return;
      ckTa = age;
      // v19: the Silverado fails SDP in under 3 s (no SPP record), which is an ANSWER; a car that is off takes the
      // ~5 s page timeout. Go on to the authenticated connect either way, so the bond check decides.
      ckScn = btScn > 0 ? btScn : 1;
      esp_spp_connect(ESP_SPP_SEC_AUTHENTICATE, ESP_SPP_ROLE_MASTER, ckScn, ckAddr);
      btSt = 2; btStMs = now;
      return;
    case 2:   // authenticated connect: wait for open, failure or close
      if (!(ckFlags & (CK_SPP_OPEN | CK_CL_FAIL | CK_CLOSED | CK_AUTH_FAIL)) && age < 15000) return;
      if (!(ckFlags & CK_SPP_OPEN) && age < 15000 && !(ckFlags & (CK_CL_FAIL | CK_CLOSED)) ) return;
      ckTb = age;
      if (ckHandle) esp_spp_disconnect(ckHandle);
      btSt = 3;
      return;
    case 3: {   // report: flags, addr tail, times in 0.1 s, channel
      uint8_t a[7] = {ckFlags, ckAddr[4], ckAddr[5], (uint8_t)min(255, ckTa / 100), (uint8_t)min(255, ckTb / 100), ckScn,
                      (uint8_t)min(255, (int)((int32_t)(btUntilMs - millis()) / 60000))};
      Serial.printf("# car check %s flags 0x%02X sdp %u ms connect %u ms ch %u\n", btAddrStr(ckAddr).c_str(), ckFlags, ckTa, ckTb, ckScn);
      {
        Preferences nm; nm.begin("btnames", true); String name = nm.getString(btKey(ckAddr).c_str(), "car"); nm.end();
        char t[40]; snprintf(t, sizeof t, "%.8s %s", name.c_str(),
                             (ckFlags & (CK_SPP_OPEN | CK_AUTH_OK)) ? "HERE" : (ckFlags & CK_SDP_FAIL && ckTa < 4000) ? "answers" : "gone");
        ckLast = t;
      }
      send(50, a, 7);
      btSt = 0; btStMs = millis();
      return;
    }
  }
}

void btStep() {
  if (btCheck) { btCheckStep(); return; }
  if (!btOn || btPaired) return;
  uint32_t now = millis(), age = now - btStMs;
  switch (btSt) {
    case 0:   // idle: start an inquiry (about 10 s) after a short pause
      if (age < 3000) return;
      btDiscStopped = false; btHaveTarget = false;
      if (esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 8, 0) == ESP_OK) { btSt = 1; btStMs = now; }
      else btStMs = now;
      return;
    case 1:   // inquiring
      if (btDiscStopped || age > 20000) {
        if (!btDiscStopped) esp_bt_gap_cancel_discovery();
        if (btHaveTarget) { btScn = -1; esp_spp_start_discovery(btTarget); btSt = 2; }
        else btSt = 0;
        btStMs = now;
      }
      return;
    case 2:   // SDP for an SPP channel; channel 1 if the car has none
      if (btScn >= 0 || age > 12000) {
        int scn = btScn > 0 ? btScn : 1;
        Serial.printf("# BT pairing out to %s (SPP channel %d)\n", btAddrStr(btTarget).c_str(), scn);
        btConnDone = false; esp_spp_connect(ESP_SPP_SEC_AUTHENTICATE, ESP_SPP_ROLE_MASTER, scn, btTarget);
        btSt = 3; btStMs = now;
      }
      return;
    case 3:   // connecting / pairing: AUTH_CMPL reports the result; retry with a fresh inquiry on failure
      if (btConnDone || age > 45000) { btSt = 0; btStMs = now + 5000; }
      return;
  }
}

void btStopAll() {
  if (!btOn) return;
  btCheck = false; btPairOpen = false;
  esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
  esp_spp_deinit();
  esp_bluedroid_disable(); esp_bluedroid_deinit();
  esp_bt_controller_disable(); esp_bt_controller_deinit();
  btOn = false;
  Serial.println("# BT off");
}

void btPairing(uint8_t minutes) {
  if (!minutes) { btStopAll(); return; }
  if (!btOpen()) return;
  btCheck = false; btPairOpen = true; btSt = 0; btStMs = millis() - 10000; btHaveTarget = false; btPaired = false;
  esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
  btUntilMs = millis() + minutes * 60000UL;
}

// Bonds live in Bluedroid's own NVS store; names in ours. Listing needs Bluedroid up, so it starts it briefly if off.
String btBondList() {
  bool was = btOn;
  if (!was && !btOpen()) return "(Bluetooth failed to start)";
  if (!was) esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
  int n = esp_bt_gap_get_bond_device_num();
  String out;
  if (n > 0) {
    esp_bd_addr_t* list = (esp_bd_addr_t*)malloc(n * sizeof(esp_bd_addr_t));
    esp_bt_gap_get_bond_device_list(&n, list);
    Preferences names; names.begin("btnames", true);
    for (int i = 0; i < n; i++) out += btAddrStr(list[i]) + " " + names.getString(btKey(list[i]).c_str(), "?") + "<br>";
    names.end(); free(list);
  }
  if (!was) { btOn = true; btStopAll(); }
  return n > 0 ? out : String("none");
}

void btForget(const uint8_t* a) {
  bool was = btOn;
  if (!was && !btOpen()) return;
  Preferences names; names.begin("btnames", false);
  bool all = true; for (int i = 0; i < 6; i++) all &= a[i] == 0xFF;
  if (all) {
    int n = esp_bt_gap_get_bond_device_num();
    esp_bd_addr_t* list = (esp_bd_addr_t*)malloc(max(1, n) * sizeof(esp_bd_addr_t));
    esp_bt_gap_get_bond_device_list(&n, list);
    for (int i = 0; i < n; i++) esp_bt_gap_remove_bond_device(list[i]);
    free(list); names.clear();
  } else {
    esp_bt_gap_remove_bond_device((uint8_t*)a); names.remove(btKey(a).c_str());
  }
  names.end();
  Serial.printf("# BT forgot %s\n", all ? "everything" : btAddrStr(a).c_str());
  if (!was) btStopAll();
}

// Pairing results queued by the Bluetooth task, sent from the main loop.
void btPollEvents() {
  BtEvent e;
  while (btEvents && xQueueReceive(btEvents, &e, 0) == pdTRUE) {
    if (e.kind == 1) {   // car found: port 49 = address + class of device
      if (btFoundCount++ < 6) {
        uint8_t a[9]; memcpy(a, e.addr, 6); a[6] = e.cod >> 16; a[7] = e.cod >> 8; a[8] = e.cod;
        send(49, a, 9);
      }
      continue;
    }
    if (!e.status) btPaired = true;
    Serial.printf("# BT pairing %s with %s \"%s\"\n", e.status ? "FAILED" : "done", btAddrStr(e.addr).c_str(), e.name);
    if (!e.status) {
      Preferences names; names.begin("btnames", false); names.putString(btKey(e.addr).c_str(), e.name); names.end();
      // Opening pairing mode is the approval (owner, 2026-12-14): one car per window. Close 15 s after a success so
      // the car can finish its post-pairing setup instead of reporting "pairing failed".
      if (btOn && (int32_t)(btUntilMs - millis()) > 15000) btUntilMs = millis() + 15000;
    }
    uint8_t a[7] = {e.status}; memcpy(a + 1, e.addr, 6);
    send(47, a, 7);
    if (!e.status) {
      uint8_t b[10] = {e.addr[4], e.addr[5]}; size_t n = 2;
      for (int i = 0; i < 8 && e.name[i]; i++) b[n++] = e.name[i];
      send(48, b, n);
    }
  }
}

void checkIn() {
  if (!bootReported) { uint8_t r = (uint8_t)esp_reset_reason(); if (send(46, &r, 1)) bootReported = true; }
  if (havePendingResult) { havePendingResult = false; send(42, pendingResult, 3); }
  if (sendSettingsNext) { uint8_t b[8]; settingsBytes(b); if (send(44, b, 8)) sendSettingsNext = false; }
  if (netUp() && !wifiReported) {   // hotspot: 192.168.4.1 with RSSI 0
    IPAddress ip = ipNow(); uint8_t b[5] = {ip[0], ip[1], ip[2], ip[3], (uint8_t)(int8_t)(apMode ? 0 : WiFi.RSSI())};
    if (send(45, b, 5)) wifiReported = true;
  }
  uint16_t mv = batteryMv(), up = millis() / 60000;
  uint8_t flags = (clockSet ? 1 : 0) | (isDay() ? 2 : 0) | (wifiOn ? 4 : 0) |
                  (netUp() ? 8 : 0) | (openedSinceCheckin ? 16 : 0) |
                  (!clockSet ? 32 : 0) | (digitalRead(PIN_RADAR) ? 64 : 0) | (btPairOpen ? 128 : 0);   // v20: pairing window, not just radio on
  uint8_t wifiLeft = wifiOn ? min<uint32_t>(255, (wifiUntilMs - millis()) / 60000 + 1) : 0;
  int8_t temp = radioTemp();   // uncalibrated (offset applied in the bridge)
  uint8_t heapKb = min<uint32_t>(255, ESP.getFreeHeap() / 1024);
  Serial.printf("# radio temp raw %d C, free heap %u B (min %u)\n", temp, ESP.getFreeHeap(), ESP.getMinFreeHeap());
  lastMv = mv; lastTemp = temp; lastCheckinMs = millis();
  uint8_t b[10] = {(uint8_t)(mv >> 8), (uint8_t)mv, flags, (uint8_t)(up >> 8), (uint8_t)up, FW_VERSION, wifiLeft, motionCount,
                   (uint8_t)temp, heapKb};
  if (send(40, b, 10)) { openedSinceCheckin = false; motionCount = 0; }
}

bool tryJoin() {
  int16_t st = node.activateOTAA();
  radio.sleep();
  store.putBytes("nonces", node.getBufferNonces(), RADIOLIB_LORAWAN_NONCES_BUF_SIZE);   // only changes on a join
  Serial.printf("# join: %d\n", st);
  return st == RADIOLIB_LORAWAN_NEW_SESSION;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_VEXT, OUTPUT); digitalWrite(PIN_VEXT, HIGH);   // OLED off
  pinMode(PIN_RELAY, OUTPUT); digitalWrite(PIN_RELAY, LOW);
  pinMode(PIN_RADAR, INPUT_PULLDOWN);
  pinMode(PIN_LED, OUTPUT); digitalWrite(PIN_LED, LOW);
  setCpuFrequencyMhz(80);
  WiFi.mode(WIFI_OFF);
  analogReadResolution(12);
  Serial.printf("\ngate-node v%d DevEUI %016llX\n", FW_VERSION, (unsigned long long)LORAWAN_DEV_EUI);
  esp_task_wdt_init(WDT_S, true);
  esp_task_wdt_add(nullptr);
  Serial.printf("# reset reason %d\n", (int)esp_reset_reason());
  btEvents = xQueueCreate(8, sizeof(BtEvent));
  store.begin("gatenode", false);
  loadSettings();
  tzOffset = store.getInt("tz", 0);
  uint8_t resume = store.getUChar("wifiResume", 0);
  if (resume) { store.remove("wifiResume"); wifiStart(resume); }
  if (radio.begin() != RADIOLIB_ERR_NONE) { Serial.println("# radio init FAILED"); }
  node.beginOTAA(LORAWAN_JOIN_EUI, LORAWAN_DEV_EUI, nullptr, appKey);
  uint8_t buf[RADIOLIB_LORAWAN_NONCES_BUF_SIZE];
  if (store.getBytes("nonces", buf, sizeof buf) == sizeof buf) node.setBufferNonces(buf);
}

// True when the radar has just gone high (a new motion event).
bool newMotion() {
  bool high = digitalRead(PIN_RADAR);
  if (high && !motionLatched) { motionLatched = true; if (motionCount < 255) motionCount++; Serial.println("# motion"); return true; }
  if (!high) motionLatched = false;
  return false;
}

void loop() {
  esp_task_wdt_reset();
  if (!joined) {
    joined = tryJoin();
    if (!joined) { delay(JOIN_RETRY_S * 1000UL); return; }
  }
  uint32_t start = millis();
  lastMotionCheckin = start;
  checkIn();
  // Wait for the next check-in: light sleep when nothing needs the CPU (Wi-Fi/OTA or USB serial). A new radar
  // trigger ends the wait early (at most one early check-in per 5 s).
  uint32_t waitMs = intervalS() * 1000UL;
  while (millis() - start < waitMs) {
    esp_task_wdt_reset();
    wifiPoll();
    if (newMotion() && millis() - lastMotionCheckin >= 5000) break;
    if (btOn && (int32_t)(millis() - btUntilMs) >= 0) btStopAll();
    oledDraw();
    if (btOn || (btEvents && uxQueueMessagesWaiting(btEvents))) { btStep(); btPollEvents(); delay(20); continue; }
    if (wifiOn || oledOn || Serial.available()) { delay(20); continue; }
    uint32_t left = waitMs - (millis() - start);
    if (left < 50) break;
    left = min<uint32_t>(left, 60000);   // wake at least once a minute to feed the watchdog
    Serial.flush();
    // While the radar output is high, a level wake-up would fire at once: poll every 250 ms until it drops.
    if (digitalRead(PIN_RADAR)) {
      esp_sleep_enable_timer_wakeup((uint64_t)min<uint32_t>(left, 250) * 1000ULL);
      gpio_wakeup_disable((gpio_num_t)PIN_RADAR);
    } else {
      esp_sleep_enable_timer_wakeup((uint64_t)left * 1000ULL);
      gpio_wakeup_enable((gpio_num_t)PIN_RADAR, GPIO_INTR_HIGH_LEVEL);
      esp_sleep_enable_gpio_wakeup();
    }
    esp_light_sleep_start();
  }
}
