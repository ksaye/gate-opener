// Gate Opener (Pi 4 "lpr" + Heltec LoRa modem) uplink decoder for ChirpStack. Mirrors bridge/bridge.py on_uplink().
var SETTINGS = [["minOcrConfidence",100],["consensusFrames",1],["repeatSuppressionS",0.1],["motionTriggerPct",10],
  ["motionHoldS",1],["idleCheckS",10],["maxDetectionsPerS",10],["inferenceThreads",1],["healthIntervalMin",1],
  ["framePauseS",100],["checkinIntervalS",1]];
var SETTINGS2 = [["objectCheckIntervalS",10],["objectConfidence",100],["objectHoldS",1],["objectMovingPct",10]];
function u16(b, i) { return (b[i] << 8) | b[i + 1]; }
function s16(b, i) { var v = u16(b, i); return v > 32767 ? v - 65536 : v; }
function s32(b, i) { return (b[i] << 24) | (b[i + 1] << 16) | (b[i + 2] << 8) | b[i + 3]; }
function u32(b, i) { return s32(b, i) >>> 0; }
function s8(v) { return v > 127 ? v - 256 : v; }
function text(b, from) { var s = ""; for (var i = from; i < b.length; i++) s += String.fromCharCode(b[i]); return s; }
function page(b, layout) { var d = {}; for (var i = 0; i < layout.length && i < b.length; i++) d[layout[i][0]] = Math.round(b[i] / layout[i][1] * 1000) / 1000; return d; }

function decodeUplink(input) {
  var b = input.bytes, d = {};
  switch (input.fPort) {
    case 1:     // modem heartbeat
      if (b.length >= 8) { d.type = "modem heartbeat"; d.counter = u32(b, 0); d.modemUptimeS = u32(b, 4); }
      break;
    case 2: case 17:   // GPS (2 = modem, 17 = Pi)
      if (b.length >= 11) {
        d.type = "gps"; d.source = input.fPort === 17 ? "pi" : "modem";
        d.latitude = s32(b, 0) / 1e6; d.longitude = s32(b, 4) / 1e6; d.altitude = s16(b, 8); d.satellites = b[10];
      }
      break;
    case 10:    // Pi status
      if (b.length >= 6) {
        d.type = "status"; d.plateCount = b[1]; d.plateListCrc = u16(b, 2); d.piUptimeMin = u16(b, 4);
        if (b.length >= 7) {
          d.motion = !!(b[6] & 3); d.motionNow = !!(b[6] & 1);
          d.person = !!(b[6] & 4); d.vehicle = !!(b[6] & 8); d.animal = !!(b[6] & 16);
        }
      }
      break;
    case 11:    // plate read
      if (b.length >= 3) {
        d.type = "plate"; d.accepted = !!(b[0] & 1); d.opened = !!(b[0] & 2);
        d.confidence = b[1] / 100; d.plate = text(b, 2);
      }
      break;
    case 12:    // plate list part
      if (b.length >= 2) { d.type = "plate list part"; d.part = b[0] + 1; d.parts = b[1]; d.plates = text(b, 2); }
      break;
    case 13:    // Pi health
      if (b.length >= 11) {
        var f = b[4];
        d.type = "health"; d.piVersion = b[0]; d.piTemperature = s8(b[1]); d.cpuPct = b[2];
        d.detectionsPerS = b[3] / 10; d.memPct = b[5]; d.streamFps = b[6]; d.cameraReopens = b[7];
        d.uptimeH = Math.round(u16(b, 8) / 60 * 100) / 100; d.loraErrors = b[10];
        d.cameraConnected = !!(f & 1); d.cameraRtsp = !!(f & 2); d.underVoltageNow = !!(f & 4); d.throttledNow = !!(f & 8);
        d.underVoltageSinceBoot = !!(f & 16); d.throttledSinceBoot = !!(f & 32);
        if (b[0] >= 13) d.tailscale = !!(f & 64);
        if (b[0] >= 14) d.modemWifi = !!(f & 128);
      }
      break;
    case 14:    // settings page 1
      if (b.length === SETTINGS.length) { d = page(b, SETTINGS); d.type = "settings"; }
      break;
    case 16:    // settings page 2 (object detection)
      if (b.length === SETTINGS2.length) { d = page(b, SETTINGS2); d.type = "settings (objects)"; }
      break;
    case 15:    // versions text part
      if (b.length >= 2) { d.type = "versions part"; d.part = b[0] + 1; d.parts = b[1]; d.text = text(b, 2); }
      break;
    case 18:    // enclosure DHT22
      if (b.length >= 4) {
        d.type = "environment"; d.enclosureTemperature = s16(b, 0) / 10; d.enclosureHumidity = b[2]; d.fresh = !!b[3];
      }
      break;
    case 19:    // camera reboot event
      if (b.length >= 4) {
        d.type = "camera reboot"; d.trigger = b[0] === 0 ? "watchdog" : "ha_button";
        d.cameraAccepted = !!b[1]; d.cameraDownS = u16(b, 2);
      }
      break;
  }
  if (!d.type) d.type = "port " + input.fPort + " (" + b.length + " bytes)";
  return { data: d };
}
