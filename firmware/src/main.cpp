// Gate Opener LoRa modem. The Heltec WiFi LoRa 32 V2 sits on the LPR Pi's USB and is a dumb
// LoRaWAN modem for it: the Pi decides WHAT to send, this sketch only joins ChirpStack (US915
// sub-band 2, Class A, OTAA) and moves bytes.
//
// Serial protocol, 115200 baud, one line per message:
//   Pi -> modem   TX <fport> <hex payload> [C]     queue an uplink (C = confirmed)
//                 STATUS                           ask for a STATE line (and a WIFI line)
//                 WIFI ON <minutes>                Wi-Fi + OTA on for 1-120 min (then off by itself)
//                 WIFI OFF | WIFI                  Wi-Fi off now | report the Wi-Fi state
//                 VERSION                          ask for the firmware version
//                 GPS                              ask for a GPS line now
//                 GPS SCAN                         look for the GPS on the free pins again (a few seconds)
//                 GPS ON                           power the GPS now for a fix window (if it is on Vext);
//                                                  when the fix settles the position is sent on fPort 2
//                 TIME                             ask for a TIME line now
//   modem -> Pi   READY                            booted, about to join
//                 TIME <unix ms> <trusted 0|1>     UTC from the GPS (valid RMC), carried forward on millis();
//                                                  trusted once the leap-second step is seen or after 13 min on;
//                                                  on the first valid RMC of a window and every 10 min while
//                                                  the GPS time is under an hour old (so the Pi can set its clock)
//                 JOINED <devaddr hex>             session up
//                 TXDONE <fport> <ok|err:<code>> <ack|noack|-> <maxlen>
//                 RX <fport> <hex payload>         application downlink
//                 STATE <joined 0/1> <queue len> <maxlen> <uptime s>
//                 WIFI off | WIFI connecting - <s left> | WIFI on <ip> <s left>   (also sent on every change)
//                 VERSION <n>
//                 GPS <fix 0/1> <lat> <lon> <alt m> <sats> <hdop> <rx pin> <age s> <power on|off|always>
//                     (every 60 s and on a fix change; lat/lon in degrees, "-" when unknown; rx pin -1 = none)
//                 # ...                            log line, ignore
//
// Wi-Fi is OFF unless asked for (solar battery): a WIFI ON line from the Pi, or a downlink on fPort 30
// ("WF" + u8 minutes, 0 = off) that the modem acts on ITSELF, so it still works if the Pi or USB link is
// down. While on, it joins the Pi's "Gate Opener" AP and accepts password-protected Arduino OTA
// (port 3232, no mDNS). The CPU stays at a fixed 80 MHz (saves power; Wi-Fi works at 80). Never change it
// at run time: switching while the UART is sending garbled a line to the Pi (modem v2, 2026-12-08).
//
// If the Pi sends nothing for KEEPALIVE_S, the modem sends its own keepalive so ChirpStack keeps seeing it and
// queued downlinks still get delivered: fPort 2 = position (same 11 bytes as the Pi's fPort 17: lat, lon as
// int32 1e-6 deg, alt int16 m, sats u8, big-endian) when the GPS has a fix, else fPort 1 = uptime (u32 s).
//
// GPS (v4): a NEO-6M style receiver sending NMEA at 9600 baud. Which ESP32 pin its TXD is wired to is found
// at boot: if none is stored, each free GPIO is listened to for valid NMEA and the winner is kept in NVS.
//
// Power (v5): the OLED is on for the first minute after boot and for a minute after the PRG button is pressed,
// otherwise off. The LoRa radio sleeps between uplinks. The GPS (~45 mA) is the big load: if it is powered from
// Vext (tested once at boot by switching Vext off and watching the NMEA stop; result kept in NVS), it is only
// powered until it has held a fix for GPS_HOLD_S (at most GPS_WINDOW_S), then again every GPS_EVERY_S. The last
// good position is kept, so the keepalive still carries it while the GPS is off.

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <RadioLib.h>
#include <SSD1306Wire.h>
#include <WiFi.h>

#include "secrets.h"

static const int PIN_LORA_NSS = 18;
static const int PIN_LORA_DIO0 = 26;
static const int PIN_LORA_RST = 14;
static const int PIN_LORA_DIO1 = 35;
static const int PIN_OLED_SDA = 4;
static const int PIN_OLED_SCL = 15;
static const int PIN_OLED_RST = 16;
static const int PIN_VEXT = 21;
// Free GPIOs that could carry the GPS's TXD (not LoRa, OLED, Vext, LED, USB serial or the boot pin).
static const int GPS_CANDIDATES[] = {17, 23, 22, 13, 12, 2, 32, 33, 36, 37, 38, 39};
static const uint32_t GPS_BAUD = 9600;
static const uint32_t GPS_REPORT_S = 60;
static const uint32_t GPS_HOLD_S = 60;          // keep a fix this long before powering the GPS down (settles)
static const uint32_t GPS_WINDOW_S = 900;       // give up on a fix after this long, try again next period
static const uint32_t GPS_EVERY_S = 86400;      // power the GPS for a new fix this often
static const uint32_t GPS_RETRY_S = 3600;       // ...but only an hour after a window that found no fix
static const uint32_t TIME_REPORT_S = 600;      // TIME line to the Pi this often while the GPS time is fresh
static const float GPS_GOOD_HDOP = 2.5;          // a fix counts as settled only this good (3-sat fixes were ~40 m off)
static const uint32_t GPS_UTC_S = 780;          // every window with a fix stays on 13 min: the UTC/leap-second page
                                                // is broadcast once per 12.5 min, and until the receiver has it its
                                                // NMEA time runs a few seconds ahead (+3 s seen: old default leap)
static const double RMC_LAG_S = 0.15;           // RMC (first in the 1 Hz burst) ends ~0.1-0.2 s after its second
static const uint32_t TIME_FRESH_S = 3600;      // GPS time older than this is not passed on (crystal drift)
static const uint32_t DISPLAY_ON_S = 60;
static const int PIN_BUTTON = 0;                // PRG button, active low

static const uint32_t KEEPALIVE_S = 300;
static const uint32_t JOIN_RETRY_S = 30;
static const uint8_t SUB_BAND = 2;
static const size_t QUEUE_MAX = 8;
static const int FW_VERSION = 11;
static const uint8_t WIFI_FPORT = 30;
static const uint32_t WIFI_MAX_MIN = 120;

SX1276 radio = new Module(PIN_LORA_NSS, PIN_LORA_DIO0, PIN_LORA_RST, PIN_LORA_DIO1);
LoRaWANNode node(&radio, &US915, SUB_BAND);
SSD1306Wire oled(0x3c, PIN_OLED_SDA, PIN_OLED_SCL);
Preferences store;

uint8_t appKey[] = {LORAWAN_APP_KEY};

struct Uplink {
  uint8_t port;
  bool confirmed;
  size_t len;
  uint8_t data[RADIOLIB_LORAWAN_MAX_PAYLOAD_SIZE];
};
Uplink queue[QUEUE_MAX];
size_t qHead = 0, qLen = 0;

bool joined = false;
uint32_t lastTxMs = 0;
uint32_t txCount = 0, rxCount = 0;
String lineBuf;

bool wifiOn = false, wifiUp = false, otaStarted = false;
uint32_t wifiUntilMs = 0;

struct Gps {
  int rxPin = -1;            // GPIO the GPS TXD is on, -1 = none found
  bool fix = false;
  double lat = 0, lon = 0;
  float alt = 0, hdop = 0;
  int sats = 0;
  uint32_t lastSentenceMs = 0, lastFixMs = 0, lastReportMs = 0;
  bool reportedFix = false;
  String buf;
  int onVext = -1;           // 1 = powered from Vext (we can switch it), 0 = always powered, -1 = unknown
  bool powered = true;
  uint32_t powerOnMs = 0, nextOnMs = 0, fixSinceMs = 0;
  bool havePos = false;      // last good position, kept while the GPS is off
  double posLat = 0, posLon = 0;
  float posAlt = 0;
  int posSats = 0;
  bool windowFixed = false;  // this power window got a settled fix (next window in a day, else in an hour)
  double timeEpoch = 0;      // UTC seconds from the last valid RMC, and the millis() it arrived at
  uint32_t timeRxMs = 0, lastTimeReportMs = 0;
  uint32_t lastPollMs = 0;
  bool timeable = false;
  bool settledSent = false;  // this window already sent its settled position
  bool utcOk = false;        // this window's time is trusted: leap step seen, or on GPS_UTC_S (backup cell can't
                             // be relied on to keep the leap seconds through a day off)
  bool stepPending = false;  // a whole-second step waits for one more RMC to confirm it
  uint32_t lineStartMs = 0;  // when the current NMEA line's '$' arrived     // this poll reads the UART live (no backlog after a blocking LoRa send)
} gps;

bool displayAwake = true, vextOn = true;
uint32_t displayUntilMs = DISPLAY_ON_S * 1000UL;
String shown[3];

String gpsSummary() {
  if (gps.rxPin < 0) return "GPS: not found";
  if (!gps.powered) {
    uint32_t m = (gps.nextOnMs - millis()) / 60000UL;
    return "GPS: off, next in " + (m >= 120 ? String(m / 60) + " h" : String(m) + " min");
  }
  if (!gps.lastSentenceMs || millis() - gps.lastSentenceMs > 5000) return "GPS: no data (pin " + String(gps.rxPin) + ")";
  if (!gps.fix) return "GPS: no fix, " + String(gps.sats) + " sats";
  return "GPS: fix, " + String(gps.sats) + " sats";
}

void setVext(bool on) {          // Vext feeds the OLED and (maybe) the GPS; LOW = on
  if (on == vextOn) return;
  vextOn = on;
  digitalWrite(PIN_VEXT, on ? LOW : HIGH);
}

void draw() {
  oled.clear();
  oled.setFont(ArialMT_Plain_10);
  oled.drawString(0, 0, "Gate Opener modem");
  oled.drawString(0, 13, shown[0]);
  oled.drawString(0, 26, shown[1]);
  oled.drawString(0, 39, shown[2]);
  oled.drawString(0, 52, gpsSummary());
  oled.display();
}

void show(const String& l1, const String& l2 = "", const String& l3 = "") {
  shown[0] = l1;
  shown[1] = l2;
  shown[2] = l3;
  if (displayAwake) draw();
  Serial.printf("# %s | %s | %s\n", l1.c_str(), l2.c_str(), l3.c_str());
}

void displayWake() {
  bool wasOff = !vextOn;
  setVext(true);
  if (wasOff || !displayAwake) {
    if (wasOff) {                   // the panel lost power: reset and set it up again
      delay(5);
      digitalWrite(PIN_OLED_RST, LOW);
      delay(20);
      digitalWrite(PIN_OLED_RST, HIGH);
      oled.init();
      oled.flipScreenVertically();
    }
    oled.displayOn();
  }
  displayAwake = true;
  displayUntilMs = millis() + DISPLAY_ON_S * 1000UL;
  draw();
}

void displayPoll() {
  static uint32_t lastBtn = 0;
  if (digitalRead(PIN_BUTTON) == LOW && millis() - lastBtn > 500) {
    lastBtn = millis();
    displayWake();
  }
  if (displayAwake && (int32_t)(millis() - displayUntilMs) >= 0) {
    oled.displayOff();
    displayAwake = false;
    if (gps.onVext == 1 ? !gps.powered : true) setVext(false);   // nothing else on Vext needs power
  } else if (displayAwake) {
    static uint32_t lastDraw = 0;
    if (millis() - lastDraw > 2000) {   // keep the GPS line fresh while it is visible
      lastDraw = millis();
      draw();
    }
  }
}

String toHex(const uint8_t* b, size_t n) {
  String s;
  char h[3];
  for (size_t i = 0; i < n; i++) {
    snprintf(h, sizeof(h), "%02X", b[i]);
    s += h;
  }
  return s;
}

int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  c |= 0x20;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

size_t maxLen() { return node.getMaxPayloadLen(); }

void restoreNonces() {
  uint8_t buf[RADIOLIB_LORAWAN_NONCES_BUF_SIZE];
  if (store.getBytes("nonces", buf, sizeof(buf)) == sizeof(buf)) {
    Serial.printf("# restored nonces: %d\n", node.setBufferNonces(buf));
  }
}

void saveNonces() { store.putBytes("nonces", node.getBufferNonces(), RADIOLIB_LORAWAN_NONCES_BUF_SIZE); }

bool tryJoin() {
  show("Joining...", "US915 sub-band 2");
  int16_t state = node.activateOTAA();
  radio.sleep();
  saveNonces();
  if (state == RADIOLIB_LORAWAN_NEW_SESSION) {
    joined = true;
    Serial.printf("JOINED %08lX\n", (unsigned long)node.getDevAddr());
    show("Joined", "DevAddr " + String(node.getDevAddr(), HEX));
    return true;
  }
  show("Join failed: " + String(state), "retry in " + String(JOIN_RETRY_S) + " s");
  return false;
}

void enqueue(uint8_t port, const uint8_t* data, size_t len, bool confirmed) {
  if (qLen >= QUEUE_MAX) {
    Serial.println("# queue full, dropping oldest");
    qHead = (qHead + 1) % QUEUE_MAX;
    qLen--;
  }
  Uplink& u = queue[(qHead + qLen) % QUEUE_MAX];
  u.port = port;
  u.confirmed = confirmed;
  u.len = len;
  memcpy(u.data, data, len);
  qLen++;
}

uint32_t wifiLeftS() { return wifiOn ? (uint32_t)(wifiUntilMs - millis()) / 1000 : 0; }

void wifiReport() {
  if (!wifiOn) Serial.println("WIFI off");
  else if (wifiUp) Serial.printf("WIFI on %s %lu\n", WiFi.localIP().toString().c_str(), (unsigned long)wifiLeftS());
  else Serial.printf("WIFI connecting - %lu\n", (unsigned long)wifiLeftS());
}

void wifiStop() {
  if (!wifiOn) return;
  if (otaStarted) ArduinoOTA.end();
  otaStarted = wifiUp = wifiOn = false;
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  wifiReport();
  show("Wi-Fi off");
}

void wifiStart(uint32_t minutes) {
  if (minutes == 0) {
    wifiStop();
    return;
  }
  if (minutes > WIFI_MAX_MIN) minutes = WIFI_MAX_MIN;
  wifiUntilMs = millis() + minutes * 60000UL;
  if (!wifiOn) {
    WiFi.persistent(false);   // never store credentials or auto-connect from flash
    WiFi.mode(WIFI_STA);
    WiFi.setHostname("gate-modem");
    WiFi.begin(WIFI_SSID, WIFI_PSK);
    wifiOn = true;
    show("Wi-Fi on for " + String(minutes) + " min", WIFI_SSID);
  }
  wifiReport();
}

void wifiPoll() {
  if (!wifiOn) return;
  if ((int32_t)(millis() - wifiUntilMs) >= 0) {
    wifiStop();
    return;
  }
  bool up = WiFi.status() == WL_CONNECTED;
  if (up != wifiUp) {
    wifiUp = up;
    if (up && !otaStarted) {
      ArduinoOTA.setHostname("gate-modem");
      ArduinoOTA.setPassword(OTA_PASSWORD);
      ArduinoOTA.setMdnsEnabled(false);
      ArduinoOTA.onStart([]() { show("OTA update...", "LoRa paused"); });
      ArduinoOTA.onEnd([]() { show("OTA done", "rebooting"); });
      ArduinoOTA.onError([](ota_error_t e) { Serial.printf("# OTA error %u\n", (unsigned)e); });
      ArduinoOTA.begin();
      otaStarted = true;
    }
    wifiReport();
    if (up) show("Wi-Fi " + WiFi.localIP().toString(), "OTA ready", String(wifiLeftS() / 60) + " min left");
  }
  if (otaStarted) ArduinoOTA.handle();
}

void gpsReport();
void timeReport();
void gpsScan();
void gpsPower(bool on);

void handleLine(String line) {
  line.trim();
  if (line.isEmpty()) return;
  if (line == "STATUS") {
    Serial.printf("STATE %d %u %u %lu\n", joined ? 1 : 0, (unsigned)qLen, (unsigned)(joined ? maxLen() : 0),
                  (unsigned long)(millis() / 1000));
    wifiReport();
    return;
  }
  if (line == "VERSION") {
    Serial.printf("VERSION %d\n", FW_VERSION);
    return;
  }
  if (line == "WIFI") {
    wifiReport();
    return;
  }
  if (line == "GPS") {
    gpsReport();
    return;
  }
  if (line == "GPS SCAN") {
    gpsScan();
    store.remove("gpsvext");   // re-test the power wiring at the next boot
    return;
  }
  if (line == "TIME") {
    timeReport();
    return;
  }
  if (line == "GPS ON") {
    gpsPower(true);
    return;
  }
  if (line == "WIFI OFF") {
    wifiStop();
    return;
  }
  if (line.startsWith("WIFI ON")) {
    long m = line.length() > 8 ? line.substring(8).toInt() : 30;
    wifiStart(m > 0 ? (uint32_t)m : 30);
    return;
  }
  if (!line.startsWith("TX ")) {
    Serial.printf("# unknown command: %s\n", line.c_str());
    return;
  }
  int sp1 = line.indexOf(' ', 3);
  int port = line.substring(3, sp1 < 0 ? line.length() : sp1).toInt();
  if (sp1 < 0 || port < 1 || port > 223) {
    Serial.println("# bad TX: need TX <port 1-223> <hex> [C]");
    return;
  }
  int sp2 = line.indexOf(' ', sp1 + 1);
  String hex = line.substring(sp1 + 1, sp2 < 0 ? line.length() : sp2);
  bool confirmed = sp2 >= 0 && line.substring(sp2 + 1) == "C";
  if (hex.length() % 2 || hex.length() / 2 > RADIOLIB_LORAWAN_MAX_PAYLOAD_SIZE) {
    Serial.println("# bad TX: hex length");
    return;
  }
  uint8_t buf[RADIOLIB_LORAWAN_MAX_PAYLOAD_SIZE];
  size_t n = hex.length() / 2;
  for (size_t i = 0; i < n; i++) {
    int hi = hexVal(hex[2 * i]), lo = hexVal(hex[2 * i + 1]);
    if (hi < 0 || lo < 0) {
      Serial.println("# bad TX: not hex");
      return;
    }
    buf[i] = (hi << 4) | lo;
  }
  enqueue(port, buf, n, confirmed);
}

void pollSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      handleLine(lineBuf);
      lineBuf = "";
    } else if (lineBuf.length() < 600) {
      lineBuf += c;
    }
  }
}


// ---- GPS -----------------------------------------------------------------------------------------
bool nmeaChecksumOk(const String& l) {
  int star = l.lastIndexOf('*');
  if (l.length() < 8 || l[0] != '$' || star < 0 || star + 3 > (int)l.length()) return false;
  uint8_t c = 0;
  for (int i = 1; i < star; i++) c ^= (uint8_t)l[i];
  int hi = hexVal(l[star + 1]), lo = hexVal(l[star + 2]);
  return hi >= 0 && lo >= 0 && c == ((hi << 4) | lo);
}

String nmeaField(const String& l, int n) {   // field n (0 = sentence id), without the checksum
  int start = 0;
  for (int i = 0; i < n; i++) {
    start = l.indexOf(',', start);
    if (start < 0) return "";
    start++;
  }
  int end = l.indexOf(',', start);
  int star = l.indexOf('*', start);
  if (end < 0 || (star >= 0 && star < end)) end = star;
  return end < 0 ? l.substring(start) : l.substring(start, end);
}

double nmeaDeg(const String& v, const String& hemi) {   // ddmm.mmmm / dddmm.mmmm -> signed degrees
  if (v.length() < 4) return 0;
  double raw = v.toDouble();
  int deg = (int)(raw / 100);
  double d = deg + (raw - deg * 100) / 60.0;
  return (hemi == "S" || hemi == "W") ? -d : d;
}

const char* gpsPowerWord() { return gps.onVext == 0 ? "always" : gps.powered ? "on" : "off"; }

void gpsReport() {
  gps.lastReportMs = millis();
  uint32_t age = gps.lastFixMs ? (millis() - gps.lastFixMs) / 1000 : 0;
  if (gps.fix)
    Serial.printf("GPS 1 %.6f %.6f %.0f %d %.1f %d %lu %s\n", gps.lat, gps.lon, gps.alt, gps.sats, gps.hdop, gps.rxPin,
                  (unsigned long)age, gpsPowerWord());
  else
    Serial.printf("GPS 0 - - - %d - %d - %s\n", gps.sats, gps.rxPin, gpsPowerWord());
}

void enqueue(uint8_t port, const uint8_t* data, size_t len, bool confirmed);

// fPort 2: the last good position (lat, lon i32 1e-6 deg, alt i16 m, sats u8, big-endian).
size_t positionPayload(uint8_t* b) {
  int32_t la = (int32_t)lround(gps.posLat * 1e6), lo = (int32_t)lround(gps.posLon * 1e6);
  int16_t al = (int16_t)constrain(lroundf(gps.posAlt), -32768L, 32767L);
  uint8_t p[11] = {(uint8_t)(la >> 24), (uint8_t)(la >> 16), (uint8_t)(la >> 8), (uint8_t)la,
                   (uint8_t)(lo >> 24), (uint8_t)(lo >> 16), (uint8_t)(lo >> 8), (uint8_t)lo,
                   (uint8_t)(al >> 8), (uint8_t)al, (uint8_t)constrain(gps.posSats, 0, 255)};
  memcpy(b, p, sizeof(p));
  return sizeof(p);
}

void gpsPower(bool on) {
  if (gps.onVext != 1 || on == gps.powered) return;
  gps.powered = on;
  if (on) {
    setVext(true);
    gps.powerOnMs = millis();
    gps.fixSinceMs = 0;
    gps.windowFixed = false;
    gps.settledSent = false;
    gps.utcOk = false;
    gps.stepPending = false;
    Serial2.begin(GPS_BAUD, SERIAL_8N1, gps.rxPin, -1);
  } else {
    Serial2.end();
    gps.fix = false;
    gps.reportedFix = false;
    gps.nextOnMs = millis() + (gps.windowFixed ? GPS_EVERY_S : GPS_RETRY_S) * 1000UL;
    if (!displayAwake) setVext(false);
  }
  Serial.printf("# GPS power %s\n", on ? "on" : "off");
  gpsReport();
}

bool timeFresh() { return gps.timeRxMs && millis() - gps.timeRxMs < TIME_FRESH_S * 1000UL; }

void timeReport() {
  gps.lastTimeReportMs = millis();
  if (!timeFresh()) {
    Serial.printf("# TIME: no GPS time\n");
    return;
  }
  uint64_t ms = (uint64_t)(gps.timeEpoch * 1000.0) + (millis() - gps.timeRxMs);
  Serial.printf("TIME %llu %d\n", (unsigned long long)ms, gps.utcOk ? 1 : 0);
}

// Days since 1970-01-01 for a civil date (Howard Hinnant's algorithm).
int64_t daysFromCivil(int y, int m, int d) {
  y -= m <= 2;
  int64_t era = (y >= 0 ? y : y - 399) / 400;
  int yoe = y - era * 400;
  int doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + doe - 719468;
}

// $xxRMC,hhmmss.ss,A,lat,N,lon,W,speed,course,ddmmyy,...  (A = valid)
void gpsRmc(const String& l) {
  String t = nmeaField(l, 1), d = nmeaField(l, 9);
  if (!gps.timeable) return;                  // read late from a backlog: its arrival time says nothing
  if (millis() - gps.lineStartMs > 200) return;   // line straddled a blocking send (an RMC takes ~70 ms)
  if (nmeaField(l, 2) != "A" || t.length() < 6 || d.length() != 6) return;
  int yy = d.substring(4, 6).toInt();
  if (yy < 24) return;                        // receiver not yet sure of the date (or week rollover junk)
  double epoch = (double)daysFromCivil(2000 + yy, d.substring(2, 4).toInt(), d.substring(0, 2).toInt()) * 86400.0 +
                 t.substring(0, 2).toInt() * 3600 + t.substring(2, 4).toInt() * 60 + t.substring(4).toFloat() + RMC_LAG_S;
  bool first = !timeFresh() || millis() - gps.powerOnMs < (millis() - gps.timeRxMs);
  if (timeFresh() && !first) {
    double step = epoch - (gps.timeEpoch + (millis() - gps.timeRxMs) / 1000.0);
    if (fabs(step) > 0.8) {                   // whole-second jump: maybe the leap seconds arrived; confirm next RMC
      Serial.printf("# GPS time stepped %+.1f s, confirming\n", step);
      gps.stepPending = true;
    } else if (gps.stepPending) {             // the new timeline held for a second RMC: real
      gps.stepPending = false;
      if (!gps.utcOk) Serial.printf("# GPS UTC parameters received: time trusted\n");
      gps.utcOk = true;
      first = true;                           // tell the Pi straight away
    }
  }
  if (!gps.utcOk && millis() - gps.powerOnMs > GPS_UTC_S * 1000UL) {
    gps.utcOk = true;
    first = true;
  }
  gps.timeEpoch = epoch;
  gps.timeRxMs = millis();
  if (first || millis() - gps.lastTimeReportMs > TIME_REPORT_S * 1000UL) timeReport();
}

void gpsSentence(const String& l) {
  if (!nmeaChecksumOk(l)) return;
  gps.lastSentenceMs = millis();
  String id = nmeaField(l, 0);
  if (id.length() == 6 && id.endsWith("RMC")) {
    gpsRmc(l);
    return;
  }
  if (id.length() != 6 || !id.endsWith("GGA")) return;
  int quality = nmeaField(l, 6).toInt();
  gps.sats = nmeaField(l, 7).toInt();
  bool fix = quality > 0 && nmeaField(l, 2).length() >= 4;
  if (fix) {
    gps.lat = nmeaDeg(nmeaField(l, 2), nmeaField(l, 3));
    gps.lon = nmeaDeg(nmeaField(l, 4), nmeaField(l, 5));
    gps.hdop = nmeaField(l, 8).toFloat();
    gps.alt = nmeaField(l, 9).toFloat();
    gps.lastFixMs = millis();
    if (!gps.fixSinceMs) gps.fixSinceMs = millis();
    gps.havePos = true;
    gps.posLat = gps.lat;
    gps.posLon = gps.lon;
    gps.posAlt = gps.alt;
    gps.posSats = gps.sats;
  } else {
    gps.fixSinceMs = 0;
  }
  gps.fix = fix;
  if (fix != gps.reportedFix) {
    gps.reportedFix = fix;
    gpsReport();
  }
}

void gpsPoll() {
  if (gps.rxPin < 0) return;
  if (!gps.powered) {
    if ((int32_t)(millis() - gps.nextOnMs) >= 0) gpsPower(true);
    if (timeFresh() && millis() - gps.lastTimeReportMs > TIME_REPORT_S * 1000UL) timeReport();
    if (millis() - gps.lastReportMs > GPS_REPORT_S * 1000UL) gpsReport();
    return;
  }
  if (gps.onVext == 1) {   // duty cycle: off once the fix has settled, or when this window found none
    bool held = gps.fixSinceMs && millis() - gps.fixSinceMs > GPS_HOLD_S * 1000UL && gps.fix &&
                gps.hdop > 0 && gps.hdop <= GPS_GOOD_HDOP;
    bool timeUp = millis() - gps.powerOnMs > GPS_WINDOW_S * 1000UL;
    if (timeUp && !gps.settledSent && gps.havePos && gps.lastFixMs > gps.powerOnMs) held = true;  // best we got
    if (held && !gps.settledSent) {   // the settled position goes out over LoRa once per window
      gps.settledSent = gps.windowFixed = true;
      timeReport();
      gpsReport();
      uint8_t b[11];
      enqueue(2, b, positionPayload(b), false);
      Serial.printf("# GPS fix settled: position queued (fPort 2)\n");
    }
    bool utcWait = !gps.utcOk && millis() - gps.powerOnMs < (GPS_UTC_S + 10) * 1000UL;
    if ((gps.settledSent && !utcWait) || timeUp) {
      if (gps.settledSent) timeReport();   // a last, freshest TIME for the Pi
      Serial.printf("# GPS powering down\n");
      gpsPower(false);
      return;
    }
  }
  // A LoRa send blocks loop() for seconds; NMEA queued meanwhile is fine for position but useless for time.
  gps.timeable = millis() - gps.lastPollMs < 100 && Serial2.available() < 100;
  gps.lastPollMs = millis();
  while (Serial2.available()) {
    char c = Serial2.read();
    if (c == '$') gps.lineStartMs = millis();
    if (c == '\n') {
      gps.buf.trim();
      gpsSentence(gps.buf);
      gps.timeable = gps.timeable && Serial2.available() < 100;
      gps.buf = "";
    } else if (c != '\r' && gps.buf.length() < 120) {
      gps.buf += c;
    }
  }
  if (gps.fix && millis() - gps.lastFixMs > 10000) gps.fix = false;   // receiver went quiet or lost the fix
  if (millis() - gps.lastReportMs > GPS_REPORT_S * 1000UL) gpsReport();
}

// Listen on one pin for up to ms; true once two NMEA sentences with good checksums arrive.
bool gpsListen(int pin, uint32_t ms) {
  Serial2.end();
  Serial2.begin(GPS_BAUD, SERIAL_8N1, pin, -1);
  String l;
  int good = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    pollSerial();
    while (Serial2.available()) {
      char c = Serial2.read();
      if (c == '\n') {
        l.trim();
        if (nmeaChecksumOk(l) && ++good >= 2) return true;
        l = "";
      } else if (c != '\r' && l.length() < 120) {
        l += c;
      }
    }
    delay(5);
  }
  Serial2.end();
  return false;
}

void gpsScan() {
  gps.rxPin = -1;
  for (int pin : GPS_CANDIDATES) {
    show("GPS scan", "pin " + String(pin));
    if (gpsListen(pin, 2200)) {
      gps.rxPin = pin;
      break;
    }
  }
  store.putChar("gpsrx", (int8_t)gps.rxPin);
  Serial.printf("# GPS scan: %s\n", gps.rxPin >= 0 ? ("TXD on GPIO" + String(gps.rxPin)).c_str() : "no GPS found");
  if (gps.rxPin >= 0) Serial2.begin(GPS_BAUD, SERIAL_8N1, gps.rxPin, -1);
  gpsReport();
}

// Is the GPS powered from Vext? Switch Vext off for 3 s: if the NMEA stops, yes.
void gpsTestVext() {
  uint32_t t0 = millis();
  while (millis() - t0 < 1500) gpsPoll();   // data is flowing before the test
  uint32_t before = gps.lastSentenceMs;
  digitalWrite(PIN_VEXT, HIGH);
  t0 = millis();
  while (millis() - t0 < 1200) { while (Serial2.available()) Serial2.read(); delay(5); }   // drain + settle
  uint32_t mark = millis();
  while (millis() - t0 < 3000) gpsPoll();
  bool stillTalking = gps.lastSentenceMs > mark;
  digitalWrite(PIN_VEXT, LOW);
  delay(20);
  digitalWrite(PIN_OLED_RST, LOW);   // the OLED may have lost power with Vext: set it up again
  delay(20);
  digitalWrite(PIN_OLED_RST, HIGH);
  oled.init();
  oled.flipScreenVertically();
  if (!before) return;               // no data to judge by; try again next boot
  gps.onVext = stillTalking ? 0 : 1;
  store.putChar("gpsvext", (int8_t)gps.onVext);
  Serial.printf("# GPS power: %s\n", gps.onVext ? "from Vext (duty-cycled)" : "always on (not on Vext)");
}

void gpsBegin() {
  int8_t saved = store.getChar("gpsrx", -2);   // -2 = never scanned
  if (saved == -2) {
    gpsScan();
  } else {
    gps.rxPin = saved;
    if (gps.rxPin >= 0) Serial2.begin(GPS_BAUD, SERIAL_8N1, gps.rxPin, -1);
  }
  if (gps.rxPin < 0) return;
  gps.powerOnMs = millis();
  gps.onVext = store.getChar("gpsvext", -1);
  if (gps.onVext < 0) gpsTestVext();
}

void sendOne(Uplink& u) {
  uint8_t down[RADIOLIB_LORAWAN_MAX_PAYLOAD_SIZE];
  size_t downLen = 0;
  LoRaWANEvent_t evUp, evDown;
  int16_t state = node.sendReceive(u.data, u.len, u.port, down, &downLen, u.confirmed, &evUp, &evDown);
  radio.sleep();   // ~0.2 uA instead of ~1.6 mA standby until the next uplink
  saveNonces();
  lastTxMs = millis();
  txCount++;

  const char* ack = "-";
  if (u.confirmed) ack = (state > 0 && evDown.confirming) ? "ack" : "noack";
  if (state < RADIOLIB_ERR_NONE) {
    Serial.printf("TXDONE %u err:%d %s %u\n", u.port, state, ack, (unsigned)maxLen());
  } else {
    Serial.printf("TXDONE %u ok %s %u\n", u.port, ack, (unsigned)maxLen());
  }
  if (state > 0 && downLen > 0 && evDown.fPort > 0) {
    rxCount++;
    Serial.printf("RX %u %s\n", evDown.fPort, toHex(down, downLen).c_str());
    // Wi-Fi on/off is handled here, not by the Pi, so it works even when the Pi or the USB link is down.
    if (evDown.fPort == WIFI_FPORT && downLen == 3 && down[0] == 'W' && down[1] == 'F') wifiStart(down[2]);
  }
  show("TX " + String(txCount) + "  RX " + String(rxCount), state < 0 ? "error " + String(state) : "ok",
       "RSSI " + String(radio.getRSSI(), 0) + "  SNR " + String(radio.getSNR(), 1));
}

void setup() {
  Serial.setRxBufferSize(1024);
  Serial.begin(115200);
  pinMode(PIN_VEXT, OUTPUT);
  digitalWrite(PIN_VEXT, LOW);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_OLED_RST, OUTPUT);
  digitalWrite(PIN_OLED_RST, LOW);
  delay(20);
  digitalWrite(PIN_OLED_RST, HIGH);
  oled.init();
  oled.flipScreenVertically();

  Serial.flush();
  setCpuFrequencyMhz(80);   // once, before anything else talks: plenty for LoRa, serial and Wi-Fi
  WiFi.mode(WIFI_OFF);
  Serial.println("READY");
  Serial.printf("VERSION %d\n", FW_VERSION);
  Serial.printf("# DevEUI %016llX\n", (unsigned long long)LORAWAN_DEV_EUI);
  int16_t state = radio.begin();
  if (state != RADIOLIB_ERR_NONE) {
    show("Radio init failed", String(state));
    while (true) delay(1000);
  }
  state = node.beginOTAA(LORAWAN_JOIN_EUI, LORAWAN_DEV_EUI, nullptr, appKey);
  if (state != RADIOLIB_ERR_NONE) {
    show("Node init failed", String(state));
    while (true) delay(1000);
  }
  store.begin("gatemodem", false);
  restoreNonces();
  gpsBegin();
}

uint32_t lastJoinTry = 0;

void loop() {
  pollSerial();
  wifiPoll();
  gpsPoll();
  displayPoll();
  if (!joined) {
    if (lastJoinTry == 0 || millis() - lastJoinTry > JOIN_RETRY_S * 1000UL) {
      lastJoinTry = millis();
      tryJoin();
      lastTxMs = millis();
    }
    delay(10);
    return;
  }
  if (qLen > 0) {
    Uplink u = queue[qHead];
    qHead = (qHead + 1) % QUEUE_MAX;
    qLen--;
    sendOne(u);
  } else if (millis() - lastTxMs > KEEPALIVE_S * 1000UL) {
    if (gps.havePos) {
      Uplink u{2, false, 11, {}};
      positionPayload(u.data);
      sendOne(u);
    } else {
      uint32_t up = millis() / 1000;
      Uplink u{1, false, 4, {(uint8_t)(up >> 24), (uint8_t)(up >> 16), (uint8_t)(up >> 8), (uint8_t)up}};
      sendOne(u);
    }
  }
  delay(10);
}
