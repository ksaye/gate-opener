// Gate node (Heltec V2 standalone) uplink decoder for ChirpStack. Mirrors bridge/node_bridge.py; firmware node/src/main.cpp.
var TEMP_OFFSET = 11;   // SX1276 sensor calibration (raw 0 = 51.4 F on the Pi's DHT22, 2026-12-14)
var RESET = ["unknown", "power on", "external pin", "software restart", "crash (panic)", "interrupt watchdog",
             "task watchdog (hung)", "other watchdog", "deep sleep wake", "brownout (low voltage)", "SDIO"];
function lipoPct(v) {
  var t = [[4.20,100],[4.10,90],[4.00,79],[3.90,66],[3.80,51],[3.75,42],[3.70,32],[3.65,22],[3.60,14],[3.50,6],[3.40,2],[3.30,0]];
  if (v >= t[0][0]) return 100;
  for (var i = 1; i < t.length; i++) if (v >= t[i][0])
    return Math.round(t[i][1] + (t[i-1][1] - t[i][1]) * (v - t[i][0]) / (t[i-1][0] - t[i][0]));
  return 0;
}
function s8(b) { return b > 127 ? b - 256 : b; }
function decodeUplink(input) {
  var b = input.bytes, d = {};
  switch (input.fPort) {
    case 40:
      if (b.length < 7) return { errors: ["check-in too short"] };
      var mv = (b[0] << 8) | b[1], f = b[2];
      d.type = "check-in";
      if (mv >= 2500 && mv <= 4500) { d.batteryVoltage = mv / 1000; d.batteryPercent = lipoPct(mv / 1000); }
      d.clockSet = !!(f & 1); d.dayMode = !!(f & 2); d.wifiOn = !!(f & 4); d.wifiConnected = !!(f & 8);
      d.gateOpened = !!(f & 16); d.motion = !!(f & 64); d.bluetoothPairing = !!(f & 128);
      d.uptimeMinutes = (b[3] << 8) | b[4]; d.firmware = b[5]; d.wifiMinutesLeft = b[6];
      if (b.length >= 8) { d.motionTriggers = b[7]; if (b[7] > 0) d.motion = true; }
      if (b.length >= 9) d.temperature = s8(b[8]) + TEMP_OFFSET;
      if (b.length >= 10) d.freeHeapKb = b[9];
      break;
    case 42:
      d.type = "open result";
      d.result = { O: "opened", S: "refused (stale)", B: "refused" }[String.fromCharCode(b[0])] || "unknown";
      d.fcntEcho = (b[1] << 8) | b[2];
      break;
    case 44:
      d.type = "settings";
      d.daytimeCheckinS = (b[0] << 8) | b[1]; d.offHoursCheckinS = (b[2] << 8) | b[3];
      d.dayStartHour = b[4]; d.dayEndHour = b[5]; d.relayPulseMs = (b[6] << 8) | b[7];
      break;
    case 45:
      d.type = "wifi"; d.ip = b[0] + "." + b[1] + "." + b[2] + "." + b[3]; d.wifiRssi = s8(b[4]);
      break;
    case 46:
      d.type = "boot"; d.resetReason = RESET[b[0]] || ("code " + b[0]);
      break;
    case 47:
      d.type = "bluetooth pairing"; d.paired = b[0] === 0; d.status = b[0];
      d.address = b.slice(1, 7).map(function (x) { return ("0" + x.toString(16).toUpperCase()).slice(-2); }).join(":");
      break;
    case 48:
      d.type = "bluetooth name"; d.addressTail = ("0" + b[0].toString(16)).slice(-2) + ":" + ("0" + b[1].toString(16)).slice(-2);
      d.name = String.fromCharCode.apply(null, b.slice(2));
      break;
    default:
      d.type = "unknown port " + input.fPort;
  }
  return { data: d };
}
