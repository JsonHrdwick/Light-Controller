/*
 * Cabinet Lighting Controller
 * ESP32 + Dual-channel LED strip (Warm White + Cool White)
 *
 * Required Libraries (install via Arduino Library Manager or PlatformIO):
 *   - ESP Async WebServer  (me-no-dev/ESPAsyncWebServer)
 *   - AsyncTCP             (me-no-dev/AsyncTCP)
 *   - ArduinoJson          (bblanchon/ArduinoJson) v6.x
 *
 * Hardware:
 *   - GPIO 25 → MOSFET gate for Warm White channel
 *   - GPIO 26 → MOSFET gate for Cool White channel
 *   - GPIO 27 → MOSFET gate for Candle channel (digital on/off, 3.3V rail)
 *   - GPIO 34 → LDR/Photodiode voltage divider (ADC input only, no pullup)
 *
 * Wiring notes:
 *   - Use N-channel MOSFETs (e.g. IRLZ44N, AO3400) on each PWM pin.
 *     Gate → ESP32 GPIO (via 100Ω resistor), Drain → LED - lead, Source → GND.
 *     LED + leads go to 24V supply. Common - connects through MOSFET drain.
 *   - LDR: one leg to 3.3V, other leg to GPIO34 AND a 10kΩ resistor to GND.
 *     Bright = higher ADC value, Dark = lower value.
 */

#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <AsyncJson.h>
#include <ArduinoJson.h>
#include <ArduinoOTA.h>
#include <SPIFFS.h>
#include <time.h>
#include <algorithm>

// ============================================================
// USER CONFIGURATION  —  edit credentials.ini (never committed)
// ============================================================
// WIFI_SSID, WIFI_PASSWORD and OTA_PASSWORD are injected as macros from credentials.ini
#ifndef OTA_PASSWORD
#error "Set OTA_PASSWORD in credentials.ini (see credentials.ini.example)"
#endif
#define OTA_HOSTNAME "cabinet-lights"

// Timezone: seconds offset from UTC
//  UTC-5 (US Eastern Standard) = -18000
//  UTC-6 (US Central Standard) = -21600
//  UTC-7 (US Mountain Standard)= -25200
//  UTC-8 (US Pacific Standard) = -28800
const long  GMT_OFFSET_SEC      = -18000;
const int   DAYLIGHT_OFFSET_SEC = 3600;   // 3600 if your region uses DST, else 0
// ============================================================

// --- Pin assignments ---
#define PIN_WARM_WHITE   25
#define PIN_COOL_WHITE   26
#define PIN_LIGHT_SENSOR 34   // ADC1 channel — must be input-only pin
#define PIN_CANDLES      27   // Digital on/off for candle circuit (MOSFET gate)

// --- LEDC (PWM) config ---
#define PWM_FREQ        1000   // Hz — above audible whine range for most strips
#define PWM_RESOLUTION  8      // bits → duty range 0–255
#define LEDC_CH_WARM    0
#define LEDC_CH_COOL    1

// ============================================================
//  Data structures
// ============================================================
struct LightState {
  bool    on         = false;
  uint8_t brightness = 80;  // 1–100 %
  uint8_t colorTemp  = 30;  // 0 = full warm, 100 = full cool
};

struct Schedule {
  String  id;
  String  time;       // "HH:MM" 24-hour
  uint8_t brightness;
  uint8_t colorTemp;
  bool    enabled;
  bool    days[7];    // index 0 = Sunday … 6 = Saturday
};

struct SensorConfig {
  bool    enabled   = false;
  int     threshold = 500;   // ADC 0–4095; reading BELOW this → "dark"
  String  action    = "dim"; // "dim" | "off" | "on"
  uint8_t dimLevel    = 20;  // brightness % used when action == "dim"
  uint8_t dimColorTemp = 0;  // color temp % used when action == "dim" (0 = full warm)
};

struct CandleState {
  bool on = false;
};

struct CandleSchedule {
  String  id;
  String  time;    // "HH:MM" 24-hour
  bool    on;      // true = turn on, false = turn off
  bool    enabled;
  bool    days[7]; // index 0 = Sunday … 6 = Saturday
};

struct SensorSchedule {
  String  id;
  String  time;          // "HH:MM" 24-hour
  bool    sensorEnabled; // true = enable sensor, false = disable sensor
  String  action;        // "dim" | "off" | "on"
  uint8_t dimLevel;      // brightness % when action=="dim"
  uint8_t dimColorTemp;  // color temp % when action=="dim"
  bool    enabled;       // whether this schedule entry is active
  bool    days[7];
};

// ============================================================
//  Globals
// ============================================================
AsyncWebServer server(80);

LightState   currentState;
SensorConfig sensorCfg;
std::vector<Schedule> schedules;

bool       sensorTriggered   = false;
LightState preTriggerState;

unsigned long lastScheduleCheck = 0;  // millis
unsigned long lastSensorCheck   = 0;
int           lastMinuteChecked = -1; // prevents multiple firings per minute

CandleState candleState;
std::vector<CandleSchedule> candleScheds;
unsigned long lastCandleSchedCheck = 0;
int           lastCandleMinChecked = -1;

std::vector<SensorSchedule> sensorScheds;
unsigned long lastSensorSchedCheck = 0;
int           lastSensorMinChecked = -1;

// ============================================================
//  Smooth transition state
// ============================================================
static float transWarm = 0.0f;   // current PWM output (float for sub-step precision)
static float transCool = 0.0f;
static float targetWarm = 0.0f;  // desired PWM target
static float targetCool = 0.0f;
static unsigned long lastTransStep = 0;
#define TRANS_INTERVAL_MS 20     // step every 20 ms (~50 Hz)
#define TRANS_DURATION_MS 500    // full 0→255 sweep in 500 ms

// ============================================================
//  PWM helpers
// ============================================================

// Set transition targets — actual PWM is updated gradually in stepTransition()
void applyState(const LightState& s) {
  if (!s.on) {
    targetWarm = 0.0f;
    targetCool = 0.0f;
    return;
  }
  float bri = constrain(s.brightness, 1, 100) / 100.0f;
  float ct  = constrain(s.colorTemp,  0, 100) / 100.0f;
  targetWarm = 255.0f * bri * (1.0f - ct);
  targetCool = 255.0f * bri * ct;
}

// Move current PWM values one step toward their targets
void stepTransition() {
  const float maxStep = (255.0f * TRANS_INTERVAL_MS) / TRANS_DURATION_MS;
  auto approach = [](float cur, float tgt, float step) -> float {
    float d = tgt - cur;
    if (fabsf(d) <= step) return tgt;
    return cur + (d > 0.0f ? step : -step);
  };
  transWarm = approach(transWarm, targetWarm, maxStep);
  transCool = approach(transCool, targetCool, maxStep);
  ledcWrite(LEDC_CH_WARM, (uint8_t)transWarm);
  ledcWrite(LEDC_CH_COOL, (uint8_t)transCool);
}

void applyCandles() {
  digitalWrite(PIN_CANDLES, candleState.on ? HIGH : LOW);
}

// ============================================================
//  SPIFFS persistence
// ============================================================
void saveState(const LightState& s = currentState) {
  File f = SPIFFS.open("/state.json", "w");
  if (!f) return;
  StaticJsonDocument<128> doc;
  doc["on"]         = s.on;
  doc["brightness"] = s.brightness;
  doc["colorTemp"]  = s.colorTemp;
  serializeJson(doc, f);
  f.close();
}

void loadState() {
  if (!SPIFFS.exists("/state.json")) return;
  File f = SPIFFS.open("/state.json", "r");
  if (!f) return;
  StaticJsonDocument<128> doc;
  if (!deserializeJson(doc, f)) {
    currentState.on         = doc["on"]         | false;
    currentState.brightness = doc["brightness"] | 80;
    currentState.colorTemp  = doc["colorTemp"]  | 30;
  }
  f.close();
}

void saveSchedules() {
  File f = SPIFFS.open("/schedules.json", "w");
  if (!f) return;
  DynamicJsonDocument doc(8192);
  JsonArray arr = doc.to<JsonArray>();
  for (auto& s : schedules) {
    JsonObject obj = arr.createNestedObject();
    obj["id"]         = s.id;
    obj["time"]       = s.time;
    obj["brightness"] = s.brightness;
    obj["colorTemp"]  = s.colorTemp;
    obj["enabled"]    = s.enabled;
    JsonArray d = obj.createNestedArray("days");
    for (int i = 0; i < 7; i++) d.add(s.days[i]);
  }
  serializeJson(doc, f);
  f.close();
}

void loadSchedules() {
  if (!SPIFFS.exists("/schedules.json")) return;
  File f = SPIFFS.open("/schedules.json", "r");
  if (!f) return;
  DynamicJsonDocument doc(8192);
  if (deserializeJson(doc, f)) { f.close(); return; }
  schedules.clear();
  for (JsonObject obj : doc.as<JsonArray>()) {
    Schedule s;
    s.id         = obj["id"].as<String>();
    s.time       = obj["time"].as<String>();
    s.brightness = obj["brightness"] | 80;
    s.colorTemp  = obj["colorTemp"]  | 30;
    s.enabled    = obj["enabled"]    | true;
    JsonArray d  = obj["days"].as<JsonArray>();
    for (int i = 0; i < 7 && i < (int)d.size(); i++) s.days[i] = (bool)d[i];
    schedules.push_back(s);
  }
  f.close();
}

void saveSensorCfg() {
  File f = SPIFFS.open("/sensor.json", "w");
  if (!f) return;
  StaticJsonDocument<256> doc;
  doc["enabled"]   = sensorCfg.enabled;
  doc["threshold"] = sensorCfg.threshold;
  doc["action"]    = sensorCfg.action;
  doc["dimLevel"]    = sensorCfg.dimLevel;
  doc["dimColorTemp"] = sensorCfg.dimColorTemp;
  serializeJson(doc, f);
  f.close();
}

void loadSensorCfg() {
  if (!SPIFFS.exists("/sensor.json")) return;
  File f = SPIFFS.open("/sensor.json", "r");
  if (!f) return;
  StaticJsonDocument<256> doc;
  if (!deserializeJson(doc, f)) {
    sensorCfg.enabled   = doc["enabled"]   | false;
    sensorCfg.threshold = doc["threshold"] | 500;
    sensorCfg.action    = doc["action"] | "dim";
    sensorCfg.dimLevel    = doc["dimLevel"]    | 20;
    sensorCfg.dimColorTemp = doc["dimColorTemp"] | 0;
  }
  f.close();
}

void saveCandleState() {
  File f = SPIFFS.open("/candles.json", "w");
  if (!f) return;
  StaticJsonDocument<64> doc;
  doc["on"] = candleState.on;
  serializeJson(doc, f);
  f.close();
}

void loadCandleState() {
  if (!SPIFFS.exists("/candles.json")) return;
  File f = SPIFFS.open("/candles.json", "r");
  if (!f) return;
  StaticJsonDocument<64> doc;
  if (!deserializeJson(doc, f)) candleState.on = doc["on"] | false;
  f.close();
}

void saveCandleScheds() {
  File f = SPIFFS.open("/candle_scheds.json", "w");
  if (!f) return;
  DynamicJsonDocument doc(4096);
  JsonArray arr = doc.to<JsonArray>();
  for (auto& s : candleScheds) {
    JsonObject obj = arr.createNestedObject();
    obj["id"]      = s.id;
    obj["time"]    = s.time;
    obj["on"]      = s.on;
    obj["enabled"] = s.enabled;
    JsonArray d = obj.createNestedArray("days");
    for (int i = 0; i < 7; i++) d.add(s.days[i]);
  }
  serializeJson(doc, f);
  f.close();
}

void loadCandleScheds() {
  if (!SPIFFS.exists("/candle_scheds.json")) return;
  File f = SPIFFS.open("/candle_scheds.json", "r");
  if (!f) return;
  DynamicJsonDocument doc(4096);
  if (deserializeJson(doc, f)) { f.close(); return; }
  candleScheds.clear();
  for (JsonObject obj : doc.as<JsonArray>()) {
    CandleSchedule s;
    s.id      = obj["id"].as<String>();
    s.time    = obj["time"].as<String>();
    s.on      = obj["on"]      | true;
    s.enabled = obj["enabled"] | true;
    JsonArray d = obj["days"].as<JsonArray>();
    for (int i = 0; i < 7 && i < (int)d.size(); i++) s.days[i] = (bool)d[i];
    candleScheds.push_back(s);
  }
  f.close();
}

void saveSensorScheds() {
  File f = SPIFFS.open("/sensor_scheds.json", "w");
  if (!f) return;
  DynamicJsonDocument doc(4096);
  JsonArray arr = doc.to<JsonArray>();
  for (auto& s : sensorScheds) {
    JsonObject obj = arr.createNestedObject();
    obj["id"]            = s.id;
    obj["time"]          = s.time;
    obj["sensorEnabled"] = s.sensorEnabled;
    obj["action"]        = s.action;
    obj["dimLevel"]      = s.dimLevel;
    obj["dimColorTemp"]  = s.dimColorTemp;
    obj["enabled"]       = s.enabled;
    JsonArray d = obj.createNestedArray("days");
    for (int i = 0; i < 7; i++) d.add(s.days[i]);
  }
  serializeJson(doc, f);
  f.close();
}

void loadSensorScheds() {
  if (!SPIFFS.exists("/sensor_scheds.json")) return;
  File f = SPIFFS.open("/sensor_scheds.json", "r");
  if (!f) return;
  DynamicJsonDocument doc(4096);
  if (deserializeJson(doc, f)) { f.close(); return; }
  sensorScheds.clear();
  for (JsonObject obj : doc.as<JsonArray>()) {
    SensorSchedule s;
    s.id            = obj["id"].as<String>();
    s.time          = obj["time"].as<String>();
    s.sensorEnabled = obj["sensorEnabled"] | true;
    s.action        = obj["action"] | "dim";
    s.dimLevel      = obj["dimLevel"]     | 20;
    s.dimColorTemp  = obj["dimColorTemp"] | 0;
    s.enabled       = obj["enabled"]      | true;
    JsonArray d = obj["days"].as<JsonArray>();
    for (int i = 0; i < 7 && i < (int)d.size(); i++) s.days[i] = (bool)d[i];
    sensorScheds.push_back(s);
  }
  f.close();
}

// ============================================================
//  Sensor dark-mode helpers
// ============================================================
void applyDarkAction() {
  currentState = preTriggerState;
  if (sensorCfg.action == "on") {
    currentState.on = true;
    currentState.brightness = 100;
  } else if (sensorCfg.action == "off") {
    currentState.on = false;
  } else { // "dim"
    currentState.on         = true;
    currentState.brightness = sensorCfg.dimLevel;
    currentState.colorTemp  = sensorCfg.dimColorTemp;
  }
  applyState(currentState);
}

// Call after any sensorCfg change so an active dark state follows it
void reapplySensorCfg() {
  if (!sensorTriggered) return;
  if (sensorCfg.enabled) { applyDarkAction(); return; }
  sensorTriggered = false;
  currentState = preTriggerState;
  applyState(currentState);
}

// ============================================================
//  Schedule checker  (called once per minute)
// ============================================================
void checkSchedules() {
  struct tm ti;
  if (!getLocalTime(&ti)) return;

  int minute = ti.tm_hour * 60 + ti.tm_min;
  if (minute == lastMinuteChecked) return;
  lastMinuteChecked = minute;

  char hhmm[6];
  snprintf(hhmm, sizeof(hhmm), "%02d:%02d", ti.tm_hour, ti.tm_min);
  int dow = ti.tm_wday; // 0=Sun

  for (auto& s : schedules) {
    if (!s.enabled)       continue;
    if (!s.days[dow])     continue;
    if (s.time != hhmm)   continue;

    LightState scheduled;
    scheduled.on         = (s.brightness > 0);
    scheduled.brightness = s.brightness;
    scheduled.colorTemp  = s.colorTemp;

    if (sensorTriggered) {
      // Sensor has precedence — store schedule as the state to restore when dark ends
      preTriggerState = scheduled;
      saveState(preTriggerState);  // persist so a reboot also gets the right state
      Serial.printf("[Schedule] Fired during dark: %s  bri=%d  ct=%d  (deferred)\n", hhmm, s.brightness, s.colorTemp);
    } else {
      currentState = scheduled;
      applyState(currentState);
      saveState();
      Serial.printf("[Schedule] Fired: %s  bri=%d  ct=%d\n", hhmm, s.brightness, s.colorTemp);
    }
  }
}

void checkCandleSchedules() {
  struct tm ti;
  if (!getLocalTime(&ti)) return;

  int minute = ti.tm_hour * 60 + ti.tm_min;
  if (minute == lastCandleMinChecked) return;
  lastCandleMinChecked = minute;

  char hhmm[6];
  snprintf(hhmm, sizeof(hhmm), "%02d:%02d", ti.tm_hour, ti.tm_min);
  int dow = ti.tm_wday;

  for (auto& s : candleScheds) {
    if (!s.enabled)     continue;
    if (!s.days[dow])   continue;
    if (s.time != hhmm) continue;
    candleState.on = s.on;
    applyCandles();
    saveCandleState();
    Serial.printf("[CandleSched] Fired: %s  on=%d\n", hhmm, s.on);
  }
}

void checkSensorSchedules() {
  struct tm ti;
  if (!getLocalTime(&ti)) return;

  int minute = ti.tm_hour * 60 + ti.tm_min;
  if (minute == lastSensorMinChecked) return;
  lastSensorMinChecked = minute;

  char hhmm[6];
  snprintf(hhmm, sizeof(hhmm), "%02d:%02d", ti.tm_hour, ti.tm_min);
  int dow = ti.tm_wday;

  for (auto& s : sensorScheds) {
    if (!s.enabled)     continue;
    if (!s.days[dow])   continue;
    if (s.time != hhmm) continue;
    sensorCfg.enabled = s.sensorEnabled;
    if (s.sensorEnabled) {
      sensorCfg.action       = s.action;
      sensorCfg.dimLevel     = s.dimLevel;
      sensorCfg.dimColorTemp = s.dimColorTemp;
    }
    saveSensorCfg();
    reapplySensorCfg();
    Serial.printf("[SensorSched] Fired: %s  enabled=%d  action=%s  dim=%d  ct=%d\n",
      hhmm, s.sensorEnabled, s.action.c_str(), s.dimLevel, s.dimColorTemp);
  }
}

// ============================================================
//  Light sensor logic  (polled every 2 s)
// ============================================================
void checkLightSensor() {
  if (!sensorCfg.enabled) return;

  int reading = analogRead(PIN_LIGHT_SENSOR);
  bool dark = (reading < sensorCfg.threshold);

  if (dark && !sensorTriggered) {
    preTriggerState = currentState;
    sensorTriggered = true;
    Serial.printf("[Sensor] Dark (ADC=%d). Saving state: on=%d bri=%d ct=%d. Action: %s\n",
      reading, preTriggerState.on, preTriggerState.brightness, preTriggerState.colorTemp,
      sensorCfg.action.c_str());
    applyDarkAction();

  } else if (!dark && sensorTriggered) {
    sensorTriggered = false;
    currentState    = preTriggerState;
    Serial.printf("[Sensor] Light restored (ADC=%d). Restoring: on=%d bri=%d ct=%d\n",
      reading, currentState.on, currentState.brightness, currentState.colorTemp);
    applyState(currentState);
  }
}

// ============================================================
//  Inline HTML/CSS/JS web portal
// ============================================================
static const char INDEX_HTML[] PROGMEM = R"HTMLEOF(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="theme-color" content="#0e0e14">
<link rel="icon" href="data:,">
<title>Cabinet Lights</title>
<style>
:root{--bg:#0e0e14;--card:#17171f;--card2:#21212c;--border:#2a2a3a;--accent:#f5a623;--cool:#87ceeb;--candle:#e8845c;--text:#e6e6f0;--muted:#80809e;--red:#e86a6a;--green:#4ecb71;color-scheme:dark}
*{box-sizing:border-box;margin:0;padding:0;scrollbar-width:none}
*::-webkit-scrollbar{display:none}
html,body{height:100%;background:var(--bg);color:var(--text);font-family:system-ui,-apple-system,"Segoe UI",sans-serif}
button{font:inherit;cursor:pointer}
#app{height:100vh;height:100dvh;max-width:520px;margin:0 auto}
.sw{position:relative;width:46px;height:26px;flex-shrink:0;display:inline-block}
.sw input{position:absolute;opacity:0;width:100%;height:100%;margin:0;cursor:pointer;z-index:1}
.sw span{position:absolute;inset:0;background:var(--border);border-radius:26px;transition:background .2s}
.sw span::before{content:'';position:absolute;width:20px;height:20px;left:3px;top:3px;background:#fff;border-radius:50%;transition:transform .2s}
.sw input:checked+span{background:var(--accent)}
.sw input:checked+span::before{transform:translateX(20px)}
.sw input:focus-visible+span{outline:2px solid var(--cool);outline-offset:2px}
.seg{display:flex;background:var(--bg);border:1px solid var(--border);border-radius:11px;padding:3px;gap:3px}
.seg button{flex:1;background:none;border:0;color:var(--muted);padding:8px 4px;border-radius:8px;font-size:.8rem;font-weight:600}
.seg button.on{background:var(--card2);color:var(--text)}
.days{display:flex;gap:6px;flex-wrap:wrap}
.days button{width:36px;height:36px;border-radius:50%;border:0;background:var(--border);color:var(--muted);font-weight:700;font-size:.75rem}
.days button.on{background:var(--accent);color:#16161d}
input[type=range]{width:100%;accent-color:var(--accent);height:24px;cursor:pointer}
input.ct{-webkit-appearance:none;appearance:none;height:8px;border-radius:8px;background:linear-gradient(90deg,#ffb347,#ffe5b4,#fff,#cce8ff,#87ceeb)}
input.ct::-webkit-slider-thumb{-webkit-appearance:none;width:22px;height:22px;border-radius:50%;background:#fff;border:3px solid var(--bg);box-shadow:0 0 0 1px #555}
input.ct::-moz-range-thumb{width:16px;height:16px;border-radius:50%;background:#fff;border:3px solid var(--bg)}
input[type=time]{background:var(--bg);border:1px solid var(--border);color:var(--text);border-radius:10px;padding:10px 12px;font-size:1rem;font-family:inherit}
.ctl{margin-bottom:18px}
.ctl-head,.fm-label{display:flex;justify-content:space-between;font-size:.76rem;color:var(--muted);margin-bottom:6px}
.ctl-head b,.fm-label b{color:var(--text);font-weight:600}
.thr-row{display:flex;gap:10px;align-items:center}
.btn-sm{flex-shrink:0;background:var(--card2);border:1px solid var(--border);color:var(--text);border-radius:9px;padding:6px 10px;font-size:.72rem;font-weight:600}
.btn{border:0;border-radius:12px;padding:12px 16px;font-weight:700;font-size:.85rem}
.btn-p{background:var(--accent);color:#16161d;flex:1}
.btn-g{background:var(--card2);color:var(--text)}
.btn-d{background:none;color:var(--red)}
.fm-field{margin-bottom:16px}
.fm-btns{display:flex;gap:8px;margin-top:6px}
.meter{position:relative;height:10px;background:var(--border);border-radius:10px;margin:14px 0 6px}
.meter-fill{position:absolute;left:0;top:0;bottom:0;border-radius:10px;background:var(--cool);transition:width .6s}
.meter-thr{position:absolute;top:-5px;bottom:-5px;width:3px;margin-left:-1px;border-radius:2px;background:var(--accent)}
.meter-legend{display:flex;justify-content:space-between;font-size:.66rem;color:var(--muted)}
.sec-label{font-size:.68rem;font-weight:700;text-transform:uppercase;letter-spacing:.09em;color:var(--muted);margin:22px 0 10px}
.scenes{display:grid;grid-template-columns:repeat(4,1fr);gap:8px}
.scene{background:var(--card);border:1px solid var(--border);border-radius:14px;padding:12px 4px;color:var(--text);font-size:.72rem;font-weight:600;display:flex;flex-direction:column;align-items:center;gap:7px}
.scene i{display:block;width:16px;height:16px;border-radius:50%}
.row-card{display:flex;align-items:center;gap:12px;background:var(--card);border:1px solid var(--border);border-radius:16px;padding:14px 16px;margin-top:10px;cursor:pointer}
.rc-ic{font-size:1.25rem;width:26px;text-align:center}
.rc-body{flex:1;min-width:0}
.rc-body b{display:block;font-size:.9rem}
.rc-body small{font-size:.75rem;color:var(--muted)}
.chev{color:var(--muted);font-size:1.3rem}
.sen-hero{text-align:center;padding:10px 0 4px}
.sen-num{font-size:3rem;font-weight:800;font-variant-numeric:tabular-nums;line-height:1.1}
.sen-state{font-size:.85rem;color:var(--muted)}
.sen-state b{color:var(--text)}
.dot{display:inline-block;width:6px;height:6px;border-radius:50%;background:var(--green);margin-right:5px;vertical-align:1px}
.dot.err{background:var(--red)}
.status{text-align:center;font-size:.7rem;color:var(--muted);margin-top:22px}
.grp-card{background:var(--card);border:1px solid var(--border);border-radius:18px;padding:6px 16px 8px;margin-bottom:12px;scroll-margin-top:12px}
.grp{display:flex;justify-content:space-between;align-items:center;min-height:44px;font-size:.72rem;font-weight:800;text-transform:uppercase;letter-spacing:.08em}
.grp-r{display:flex;align-items:center;gap:12px}
.grp-r small{font-size:.68rem;font-weight:600;color:var(--muted);text-transform:none;letter-spacing:0;margin-right:-4px}
.grp button{background:none;border:0;color:var(--accent);font-size:.78rem;font-weight:700;text-transform:none;letter-spacing:0;padding:6px 0}
.br{display:flex;align-items:center;gap:12px;padding:11px 0;border-top:1px solid var(--border);cursor:pointer}
.br.off{opacity:.45}
.br-time{font-weight:700;font-size:1rem;min-width:48px;font-variant-numeric:tabular-nums}
.br-body{flex:1;font-size:.84rem}
.br-body small{display:block;font-size:.7rem;color:var(--muted)}
.empty{font-size:.8rem;color:var(--muted);padding:10px 0;border-top:1px solid var(--border)}
.sheet-wrap{position:fixed;inset:0;background:rgba(0,0,0,.55);display:none;align-items:flex-end;justify-content:center;z-index:10}
.sheet-wrap.open{display:flex}
.sheet{background:var(--card);width:100%;max-width:520px;max-height:90%;overflow-y:auto;border-radius:24px 24px 0 0;padding:10px 20px 26px}
.grab{width:40px;height:4px;background:var(--border);border-radius:4px;margin:0 auto 12px}
.sheet-head{display:flex;justify-content:space-between;align-items:center;margin-bottom:16px}
.sheet-head h3{font-size:1.05rem}
.x{background:var(--card2);border:0;color:var(--muted);width:30px;height:30px;border-radius:50%}
.da{display:flex;flex-direction:column;height:100%}
.da-main{flex:1;overflow-y:auto;padding:20px 20px 28px}
.da-nav{display:flex;border-top:1px solid var(--border);background:var(--card)}
.da-nav button{flex:1;padding:10px 0 16px;background:none;border:0;color:var(--muted);display:flex;flex-direction:column;align-items:center;gap:3px;font-size:.68rem;font-weight:700}
.da-nav button.on{color:var(--accent)}
.da-nav .ic{font-size:1.25rem}
.da-power{display:flex;flex-direction:column;align-items:center;justify-content:center;width:176px;height:176px;border-radius:50%;margin:16px auto 24px;border:1px solid var(--border);background:var(--card);color:var(--muted);transition:background .3s,box-shadow .3s}
.da-power.lit{border-color:transparent;background:rgba(var(--g),var(--a));box-shadow:0 0 70px rgba(var(--g),calc(var(--a)*.7))}
.pw-ic{font-size:1.3rem}
.pw-big{font-size:2.2rem;font-weight:800;line-height:1.15}
.pw-sub{font-size:.78rem;font-weight:600}
.cols{display:grid;grid-template-columns:1fr 1.15fr 1fr;gap:28px;align-items:start}
.col-h{display:flex;align-items:center;gap:8px;font-size:.78rem;font-weight:800;text-transform:uppercase;letter-spacing:.09em;color:var(--muted);margin-bottom:14px}
@media (hover:hover){.br:hover,.row-card:hover,.scene:hover{background:var(--card2)}.br{margin:0 -8px;padding-left:8px;padding-right:8px;border-radius:10px}}
@media (min-width:1000px){
  #app{max-width:none}
  .da-main{padding:32px 32px 24px;display:flex;flex-direction:column}
  .wide-wrap{width:100%;max-width:1176px;margin:auto;zoom:var(--z,1)}
  .sheet{zoom:var(--z,1)}
  .da-power{margin-top:4px}
  .sheet-wrap{align-items:center}
  .sheet{max-width:460px;border-radius:20px;padding:20px 22px 22px}
  .grab{display:none}
}
</style>
</head>
<body>
<div id="app"></div>
<div id="sheetWrap" class="sheet-wrap"></div>
<script>
const TYPES={
  light:{label:'Lights',color:'var(--accent)',icon:'☀',list:'/api/schedules',one:'/api/schedule'},
  sensor:{label:'Sensor',color:'var(--cool)',icon:'◐',list:'/api/sensor/schedules',one:'/api/sensor/schedule'},
  candle:{label:'Candles',color:'var(--candle)',icon:'🕯',list:'/api/candle/schedules',one:'/api/candle/schedule'}
};
const DN=['S','M','T','W','T','F','S'];
const DAYNAMES=['Su','Mo','Tu','We','Th','Fr','Sa'];
const SCENES=[['Night',5,0],['Warm',100,0],['Neutral',80,50],['Cool',100,100]];
const DEFAULTS={light:{brightness:80,colorTemp:30},sensor:{sensorEnabled:true,action:'dim',dimLevel:20,dimColorTemp:0},candle:{on:true}};

const S={
  light:{on:false,brightness:80,colorTemp:30},
  candles:false,
  sensor:{enabled:false,threshold:500,action:'dim',dimLevel:20,dimColorTemp:0},
  reading:null,
  scheds:{light:[],sensor:[],candle:[]},
  connected:true
};
let tab='lights', sheetOpen=false, draft=null, draftNew=false, scrollToGroup=null, lastInteraction=0;
const $=id=>document.getElementById(id);
const wide=matchMedia('(min-width:1000px)');
wide.onchange=()=>render();
function fit(){document.documentElement.style.setProperty('--z',Math.max(1,Math.min((innerWidth-64)/1176,(innerHeight-56)/760)).toFixed(3))}
addEventListener('resize',fit);fit();

// ---------- API ----------
function api(url,body){
  const opts=body===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)};
  return fetch(url,opts).then(r=>{if(!r.ok)throw new Error('HTTP '+r.status);return r.json()})
    .then(d=>{setConn(true);return d},e=>{setConn(false);throw e})}
function post(url,body,then){return api(url,body).then(then).catch(()=>{})}
function setConn(ok){S.connected=ok;
  document.querySelectorAll('.js-dot').forEach(e=>e.classList.toggle('err',!ok));
  document.querySelectorAll('.js-conn').forEach(e=>e.textContent=ok?'Connected':'Not connected')}
function loadState(){return api('/api/state').then(d=>{S.light=d})}
function loadCandles(){return api('/api/candles').then(d=>{S.candles=d.on})}
function loadSensor(){return api('/api/sensor').then(d=>{S.sensor=d})}
function loadScheds(type){return api(TYPES[type].list).then(d=>{S.scheds[type]=d})}
function loadReading(){return api('/api/sensor/reading').then(d=>{S.reading=d.value;updateLive()}).catch(()=>{})}

// ---------- helpers ----------
function setText(id,t){const e=$(id);if(e)e.textContent=t}
function ctLabel(v){return v<15?'Warm':v>85?'Cool':v<40?'Warm-ish':v>60?'Cool-ish':'Neutral'}
function glow(ct){const w=[255,179,71],c=[214,236,255],t=ct/100;return w.map((v,i)=>Math.round(v+(c[i]-v)*t)).join(',')}
function litStyle(l){return `--g:${glow(l.colorTemp)};--a:${(.5+l.brightness/200).toFixed(2)};color:${l.brightness>20?'#15151d':'var(--text)'}`}
function clock(){const d=new Date();return String(d.getHours()).padStart(2,'0')+':'+String(d.getMinutes()).padStart(2,'0')}
function daysLabel(d){const n=d.filter(Boolean).length;
  if(n===7)return 'Every day'; if(!n)return 'Never';
  if(n===5&&!d[0]&&!d[6])return 'Weekdays'; if(n===2&&d[0]&&d[6])return 'Weekends';
  return d.map((x,i)=>x?DAYNAMES[i]:null).filter(Boolean).join(' ')}
function darkAction(a,dim){return a==='dim'?`dim to ${dim}%`:a==='off'?'lights off':'full on'}
function summary(type,s){
  if(type==='light') return s.brightness===0?'Turn off':`${s.brightness}% · ${ctLabel(s.colorTemp)}`;
  if(type==='sensor') return s.sensorEnabled?`Turn on · dark → ${darkAction(s.action,s.dimLevel)}`:'Turn off';
  return s.on?'Turn on':'Turn off'}
function senSummary(){const s=S.sensor;return s.enabled?`When dark: ${darkAction(s.action,s.dimLevel)}`:'Sensor is off'}
function senState(){return S.reading===null?'—':S.reading<S.sensor.threshold?'Dark':'Bright'}
function sorted(type){return [...S.scheds[type]].sort((a,b)=>a.time.localeCompare(b.time))}
function goTab(t){tab=t;render()}

// ---------- actions ----------
function sendState(){post('/api/state',S.light)}
function setPower(v){S.light.on=v;render();sendState()}
function scene(i){const[,b,c]=SCENES[i];S.light={on:true,brightness:b,colorTemp:c};render();sendState()}
function setCandles(v){S.candles=v;render();post('/api/candles',{on:v})}
function setSen(k,v){S.sensor[k]=v;render();post('/api/sensor',S.sensor)}
function toggleSched(type,id,v){S.scheds[type].find(s=>s.id===id).enabled=v;render();post(TYPES[type].one+'/toggle',{id,enabled:v})}
function lightSchedsOn(){return S.scheds.light.some(s=>s.enabled)}
function setLightScheds(v){
  const changed=S.scheds.light.filter(s=>s.enabled!==v);
  changed.forEach(s=>s.enabled=v);render();
  changed.reduce((p,s)=>p.then(()=>api('/api/schedule/toggle',{id:s.id,enabled:v})),Promise.resolve())
    .then(()=>loadScheds('light')).then(render).catch(()=>{})}

// ---------- pieces ----------
function sw(on,handler,label){return `<label class="sw" onclick="event.stopPropagation()"><input type="checkbox" aria-label="${label}" ${on?'checked':''} onchange="${handler}"><span></span></label>`}
function seg(opts,cur,mk){return `<div class="seg">${opts.map(([v,l])=>`<button class="${v===cur?'on':''}" onclick="${mk(v)}">${l}</button>`).join('')}</div>`}
function sceneBtns(){return SCENES.map(([n,b,c],i)=>`<button class="scene" onclick="scene(${i})"><i style="background:rgb(${glow(c)});opacity:${(.35+b/155).toFixed(2)}"></i>${n}</button>`).join('')}
function lightControls(){const l=S.light;return `
  <div class="ctl"><div class="ctl-head"><span>Brightness</span><b id="briV">${l.brightness}%</b></div>
  <input type="range" min="1" max="100" value="${l.brightness}" aria-label="Brightness" oninput="S.light.brightness=+this.value;setText('briV',this.value+'%')" onchange="S.light.on=true;render();sendState()"></div>
  <div class="ctl"><div class="ctl-head"><span>Color temperature</span><b id="ctV">${ctLabel(l.colorTemp)}</b></div>
  <input class="ct" type="range" min="0" max="100" value="${l.colorTemp}" aria-label="Color temperature" oninput="S.light.colorTemp=+this.value;setText('ctV',ctLabel(+this.value))" onchange="render();sendState()"></div>`}
function meter(){const s=S.sensor,r=S.reading||0;return `<div class="meter"><div class="meter-fill js-fill" style="width:${r/40.95}%"></div><div class="meter-thr js-thr" style="left:${s.threshold/40.95}%"></div></div><div class="meter-legend"><span>Dark</span><span>Threshold <b class="js-thrv">${s.threshold}</b></span><span>Bright</span></div>`}
function sensorControls(){const s=S.sensor;return `
  <div class="ctl" style="margin-top:18px"><div class="ctl-head"><span>Dark below</span><b id="thrV">${s.threshold}</b></div>
  <div class="thr-row"><input type="range" min="0" max="4095" value="${s.threshold}" aria-label="Dark threshold" oninput="S.sensor.threshold=+this.value;setText('thrV',this.value);updateLive()" onchange="setSen('threshold',+this.value)">
  <button class="btn-sm" onclick="if(S.reading!==null)setSen('threshold',S.reading)">Use current</button></div></div>
  <div class="ctl"><div class="ctl-head"><span>When it gets dark</span></div>${seg([['dim','Dim'],['off','Turn off'],['on','Full on']],s.action,v=>`setSen('action','${v}')`)}</div>
  ${s.action==='dim'?`
  <div class="ctl"><div class="ctl-head"><span>Dim level</span><b id="sdV">${s.dimLevel}%</b></div>
  <input type="range" min="1" max="100" value="${s.dimLevel}" aria-label="Dim level" oninput="setText('sdV',this.value+'%')" onchange="setSen('dimLevel',+this.value)"></div>
  <div class="ctl"><div class="ctl-head"><span>Dim color temperature</span><b id="sdcV">${ctLabel(s.dimColorTemp)}</b></div>
  <input class="ct" type="range" min="0" max="100" value="${s.dimColorTemp}" aria-label="Dim color temperature" oninput="setText('sdcV',ctLabel(+this.value))" onchange="setSen('dimColorTemp',+this.value)"></div>`:''}`}

// ---------- schedule editor ----------
function openEdit(type,id){draft={...JSON.parse(JSON.stringify(S.scheds[type].find(s=>s.id===id))),type};draftNew=false;sheetOpen=true;render()}
function openNew(type){draft={type,time:'20:00',enabled:true,days:[true,true,true,true,true,true,true],...DEFAULTS[type]};draftNew=true;sheetOpen=true;render()}
function draftSet(k,v){draft[k]=v;render()}
function draftDay(i){draft.days[i]=!draft.days[i];render()}
function field(l,c){return `<div class="fm-field"><div class="fm-label"><span>${l}</span></div>${c}</div>`}
function sliderField(l,k,min,max,kind){const v=draft[k],ct=kind==='ct';return `
  <div class="fm-field"><div class="fm-label"><span>${l}</span><b id="fv-${k}">${ct?ctLabel(v):v+'%'}</b></div>
  <input ${ct?'class="ct"':''} type="range" min="${min}" max="${max}" value="${v}" aria-label="${l}" oninput="draft.${k}=+this.value;setText('fv-${k}',${ct?'ctLabel(+this.value)':"this.value+'%'"})"></div>`}
function formHTML(){const d=draft;let f=field('Time',`<input type="time" value="${d.time}" oninput="draft.time=this.value">`);
  if(d.type==='light'){
    f+=field('Action',seg([['set','Set lights'],['off','Turn off']],d.brightness===0?'off':'set',v=>`draftSet('brightness',${v==='off'?0:80})`));
    if(d.brightness>0) f+=sliderField('Brightness','brightness',1,100)+sliderField('Color temperature','colorTemp',0,100,'ct');
  }
  if(d.type==='sensor'){
    f+=field('Sensor',seg([['on','Turn on'],['off','Turn off']],d.sensorEnabled?'on':'off',v=>`draftSet('sensorEnabled',${v==='on'})`));
    if(d.sensorEnabled){
      f+=field('When dark',seg([['dim','Dim'],['off','Turn off'],['on','Full on']],d.action,v=>`draftSet('action','${v}')`));
      if(d.action==='dim') f+=sliderField('Dim level','dimLevel',1,100)+sliderField('Dim color temperature','dimColorTemp',0,100,'ct');
    }
  }
  if(d.type==='candle') f+=field('Candles',seg([['on','Turn on'],['off','Turn off']],d.on?'on':'off',v=>`draftSet('on',${v==='on'})`));
  f+=field('Repeat',`<div class="days">${d.days.map((on,i)=>`<button class="${on?'on':''}" aria-pressed="${on}" onclick="draftDay(${i})">${DN[i]}</button>`).join('')}</div>`);
  return f+`<div class="fm-btns"><button class="btn btn-p" onclick="saveDraft()">${draftNew?'Add schedule':'Save'}</button><button class="btn btn-g" onclick="closeSheet()">Cancel</button>${draftNew?'':'<button class="btn btn-d" onclick="deleteDraft()">Delete</button>'}</div>`}
function finishEdit(d,type){return()=>loadScheds(type).then(()=>{if(draft===d)closeSheet();else render()})}
function saveDraft(){
  if(!draft.time)return;
  const d=draft,{type,...body}=d,t=TYPES[type];
  post(draftNew?t.list:t.one+'/update',body,finishEdit(d,type))}
function deleteDraft(){const d=draft,t=TYPES[d.type];post(t.one+'/delete',{id:d.id},finishEdit(d,d.type))}
function closeSheet(){draft=null;sheetOpen=false;render()}

// ---------- tabs ----------
function lightsTab(){const l=S.light;return `
  <button class="da-power ${l.on?'lit':''}" style="${l.on?litStyle(l):''}" aria-pressed="${l.on}" onclick="setPower(!S.light.on)">
    <span class="pw-ic">⏻</span><span class="pw-big">${l.on?l.brightness+'%':'Off'}</span><span class="pw-sub">${l.on?ctLabel(l.colorTemp):'Tap to turn on'}</span></button>
  ${lightControls()}
  <div class="sec-label">Scenes</div><div class="scenes">${sceneBtns()}</div>
  <div class="sec-label">Also here</div>
  <div class="row-card" onclick="setCandles(!S.candles)"><span class="rc-ic">🕯</span><div class="rc-body"><b>Candles</b><small>${S.candles?'On':'Off'}</small></div>${sw(S.candles,'setCandles(this.checked)','Candles')}</div>
  ${wide.matches?'':`<div class="row-card" onclick="goTab('sensor')"><span class="rc-ic">◐</span><div class="rc-body"><b>Light sensor</b><small>${S.sensor.enabled?`<span class="js-state">${senState()}</span> · reading <span class="js-reading">${S.reading??'—'}</span>`:'Off'}</small></div><span class="chev">›</span></div>
  ${statusLine()}`}`}
function statusLine(){return `<div class="status"><i class="dot js-dot ${S.connected?'':'err'}"></i><span class="js-conn">${S.connected?'Connected':'Not connected'}</span> · <span class="js-clock">${clock()}</span></div>`}
function schedRow(type,s){return `
  <div class="br ${s.enabled?'':'off'}" onclick="openEdit('${type}','${s.id}')" role="button" tabindex="0">
    <span class="br-time">${s.time}</span><span class="br-body">${summary(type,s)}<small>${daysLabel(s.days)}</small></span>
    ${sw(s.enabled,`toggleSched('${type}','${s.id}',this.checked)`,'Schedule enabled')}</div>`}
function schedulesTab(){return Object.entries(TYPES).map(([k,t])=>`
  <section class="grp-card" id="grp-${k}">
    <div class="grp"><span style="color:${t.color}">${t.icon} ${t.label}</span>
      <span class="grp-r">${k==='light'&&S.scheds.light.length?`<small>All</small>${sw(lightSchedsOn(),'setLightScheds(this.checked)','All light schedules')}`:''}<button onclick="openNew('${k}')">+ Add</button></span></div>
    ${sorted(k).map(s=>schedRow(k,s)).join('')||'<p class="empty">No schedules yet</p>'}
  </section>`).join('')}
function sensorTab(){return `
  <div class="sen-hero"><div class="sen-num js-reading">${S.reading??'—'}</div><div class="sen-state">Room is <b class="js-state">${senState()}</b>${S.sensor.enabled?'':' · sensor off'}</div></div>
  ${meter()}
  <div class="row-card" style="margin-top:20px;cursor:default"><div class="rc-body"><b>Automatic dimming</b><small>${senSummary()}</small></div>${sw(S.sensor.enabled,"setSen('enabled',this.checked)",'Sensor enabled')}</div>
  ${sensorControls()}
  ${wide.matches?'':`<div class="row-card" onclick="scrollToGroup='sensor';goTab('scheds')"><span class="rc-ic">🕑</span><div class="rc-body"><b>Sensor schedules</b><small>${S.scheds.sensor.length} set</small></div><span class="chev">›</span></div>`}`}
function desktop(){return `<div class="wide-wrap"><div class="cols">${[['☀','Lights',lightsTab],['🕑','Schedules',schedulesTab],['◐','Sensor',sensorTab]]
  .map(([i,t,f])=>`<section><h2 class="col-h">${i} ${t}</h2>${f()}</section>`).join('')}</div>${statusLine()}</div>`}

// ---------- render ----------
function render(){
  const app=$('app'),old=app.querySelector('[data-scroll]');
  const view=wide.matches?'wide':tab;
  const saved=old&&old.dataset.scroll===view?old.scrollTop:0;
  const oldSheet=document.querySelector('.sheet'),sheetTop=oldSheet?oldSheet.scrollTop:0;
  const body=wide.matches?desktop():tab==='lights'?lightsTab():tab==='scheds'?schedulesTab():sensorTab();
  app.innerHTML=`<div class="da">
    <main class="da-main" data-scroll="${view}">${body}</main>
    ${wide.matches?'':`<nav class="da-nav">${[['lights','☀','Lights'],['scheds','🕑','Schedules'],['sensor','◐','Sensor']].map(([k,i,t])=>`<button class="${tab===k?'on':''}" onclick="goTab('${k}')"><span class="ic">${i}</span>${t}</button>`).join('')}</nav>`}</div>`;
  app.querySelector('[data-scroll]').scrollTop=saved;
  if(scrollToGroup){$('grp-'+scrollToGroup).scrollIntoView();scrollToGroup=null}
  const w=$('sheetWrap');
  if(!sheetOpen){w.className='sheet-wrap';w.innerHTML='';return}
  const title=`${draftNew?'New':'Edit'} ${TYPES[draft.type].label.toLowerCase()} schedule`;
  w.className='sheet-wrap open';
  w.innerHTML=`<div class="sheet" role="dialog" aria-label="${title}" onclick="event.stopPropagation()"><div class="grab"></div><div class="sheet-head"><h3>${title}</h3><button class="x" aria-label="Close" onclick="closeSheet()">✕</button></div>${formHTML()}</div>`;
  w.onclick=closeSheet;
  document.querySelector('.sheet').scrollTop=sheetTop}
function updateLive(){const r=S.reading,s=S.sensor;
  document.querySelectorAll('.js-reading').forEach(e=>e.textContent=r??'—');
  document.querySelectorAll('.js-state').forEach(e=>e.textContent=senState());
  document.querySelectorAll('.js-fill').forEach(e=>e.style.width=(r||0)/40.95+'%');
  document.querySelectorAll('.js-thr').forEach(e=>e.style.left=s.threshold/40.95+'%');
  document.querySelectorAll('.js-thrv').forEach(e=>e.textContent=s.threshold)}

// ---------- polling ----------
['pointerdown','input','keydown'].forEach(ev=>document.addEventListener(ev,()=>lastInteraction=Date.now()));
function pollState(){
  if(sheetOpen||Date.now()-lastInteraction<3000)return;
  const before=JSON.stringify([S.light,S.candles]);
  Promise.all([loadState(),loadCandles()]).then(()=>{
    if(!sheetOpen&&Date.now()-lastInteraction>=3000&&JSON.stringify([S.light,S.candles])!==before)render()}).catch(()=>{})}
setInterval(pollState,5000);
setInterval(loadReading,3000);
setInterval(()=>document.querySelectorAll('.js-clock').forEach(e=>e.textContent=clock()),15000);
document.addEventListener('keydown',e=>{
  if(e.key==='Escape'&&sheetOpen)closeSheet();
  if((e.key==='Enter'||e.key===' ')&&e.target.getAttribute('role')==='button'){e.preventDefault();e.target.click()}});

render();
Promise.all([loadState(),loadCandles(),loadSensor(),loadScheds('light'),loadScheds('sensor'),loadScheds('candle')])
  .catch(()=>{}).then(()=>{render();loadReading()});
</script>
</body>
</html>
)HTMLEOF";

// ============================================================
//  JSON helpers
// ============================================================
String stateJson() {
  StaticJsonDocument<128> doc;
  doc["on"]         = currentState.on;
  doc["brightness"] = currentState.brightness;
  doc["colorTemp"]  = currentState.colorTemp;
  String s; serializeJson(doc, s); return s;
}

String sensorJson() {
  StaticJsonDocument<256> doc;
  doc["enabled"]   = sensorCfg.enabled;
  doc["threshold"] = sensorCfg.threshold;
  doc["action"]    = sensorCfg.action;
  doc["dimLevel"]    = sensorCfg.dimLevel;
  doc["dimColorTemp"] = sensorCfg.dimColorTemp;
  String s; serializeJson(doc, s); return s;
}

String schedulesJson() {
  DynamicJsonDocument doc(8192);
  JsonArray arr = doc.to<JsonArray>();
  for (auto& s : schedules) {
    JsonObject obj = arr.createNestedObject();
    obj["id"]         = s.id;
    obj["time"]       = s.time;
    obj["brightness"] = s.brightness;
    obj["colorTemp"]  = s.colorTemp;
    obj["enabled"]    = s.enabled;
    JsonArray d = obj.createNestedArray("days");
    for (int i = 0; i < 7; i++) d.add(s.days[i]);
  }
  String s; serializeJson(doc, s); return s;
}

String candleStateJson() {
  return candleState.on ? "{\"on\":true}" : "{\"on\":false}";
}

String candleSchedsJson() {
  DynamicJsonDocument doc(4096);
  JsonArray arr = doc.to<JsonArray>();
  for (auto& s : candleScheds) {
    JsonObject obj = arr.createNestedObject();
    obj["id"]      = s.id;
    obj["time"]    = s.time;
    obj["on"]      = s.on;
    obj["enabled"] = s.enabled;
    JsonArray d = obj.createNestedArray("days");
    for (int i = 0; i < 7; i++) d.add(s.days[i]);
  }
  String out; serializeJson(doc, out); return out;
}

String sensorSchedsJson() {
  DynamicJsonDocument doc(4096);
  JsonArray arr = doc.to<JsonArray>();
  for (auto& s : sensorScheds) {
    JsonObject obj = arr.createNestedObject();
    obj["id"]            = s.id;
    obj["time"]          = s.time;
    obj["sensorEnabled"] = s.sensorEnabled;
    obj["action"]        = s.action;
    obj["dimLevel"]      = s.dimLevel;
    obj["dimColorTemp"]  = s.dimColorTemp;
    obj["enabled"]       = s.enabled;
    JsonArray d = obj.createNestedArray("days");
    for (int i = 0; i < 7; i++) d.add(s.days[i]);
  }
  String out; serializeJson(doc, out); return out;
}

String makeId() {
  return String(millis(), HEX) + String(esp_random() & 0xFFFF, HEX);
}

// ============================================================
//  Route setup
// ============================================================
void setupRoutes() {

  // ---- Serve index ----
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send_P(200, "text/html", INDEX_HTML);
  });

  // ---- GET /api/state ----
  server.on("/api/state", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "application/json", stateJson());
  });

  // ---- POST /api/state ----
  auto* stateH = new AsyncCallbackJsonWebHandler("/api/state",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      JsonObject obj = json.as<JsonObject>();
      if (obj.containsKey("on"))         currentState.on         = obj["on"].as<bool>();
      if (obj.containsKey("brightness")) currentState.brightness = obj["brightness"].as<uint8_t>();
      if (obj.containsKey("colorTemp"))  currentState.colorTemp  = obj["colorTemp"].as<uint8_t>();
      applyState(currentState);
      saveState();
      req->send(200, "application/json", "{\"ok\":true}");
    });
  server.addHandler(stateH);

  // ---- GET /api/schedules ----
  server.on("/api/schedules", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "application/json", schedulesJson());
  });

  // ---- POST /api/schedules  (add) ----
  auto* addSchedH = new AsyncCallbackJsonWebHandler("/api/schedules",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      JsonObject obj = json.as<JsonObject>();
      Schedule s;
      s.id         = makeId();
      s.time       = obj["time"].as<String>();
      s.brightness = obj["brightness"] | 80;
      s.colorTemp  = obj["colorTemp"]  | 30;
      s.enabled    = obj["enabled"]    | true;
      JsonArray d  = obj["days"].as<JsonArray>();
      for (int i = 0; i < 7 && i < (int)d.size(); i++) s.days[i] = (bool)d[i];
      schedules.push_back(s);
      saveSchedules();
      req->send(200, "application/json", "{\"ok\":true,\"id\":\"" + s.id + "\"}");
    });
  server.addHandler(addSchedH);

  // ---- POST /api/schedule/update ----
  auto* updSchedH = new AsyncCallbackJsonWebHandler("/api/schedule/update",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      JsonObject obj = json.as<JsonObject>();
      String id = obj["id"].as<String>();
      for (auto& s : schedules) {
        if (s.id != id) continue;
        s.time       = obj["time"].as<String>();
        s.brightness = obj["brightness"] | s.brightness;
        s.colorTemp  = obj["colorTemp"]  | s.colorTemp;
        s.enabled    = obj["enabled"]    | s.enabled;
        JsonArray d  = obj["days"].as<JsonArray>();
        for (int i = 0; i < 7 && i < (int)d.size(); i++) s.days[i] = (bool)d[i];
        break;
      }
      saveSchedules();
      req->send(200, "application/json", "{\"ok\":true}");
    });
  server.addHandler(updSchedH);

  // ---- POST /api/schedule/delete ----
  auto* delSchedH = new AsyncCallbackJsonWebHandler("/api/schedule/delete",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      String id = json["id"].as<String>();
      schedules.erase(std::remove_if(schedules.begin(), schedules.end(),
        [&id](const Schedule& s){ return s.id == id; }), schedules.end());
      saveSchedules();
      req->send(200, "application/json", "{\"ok\":true}");
    });
  server.addHandler(delSchedH);

  // ---- POST /api/schedule/toggle ----
  auto* togSchedH = new AsyncCallbackJsonWebHandler("/api/schedule/toggle",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      String id      = json["id"].as<String>();
      bool   enabled = json["enabled"].as<bool>();
      for (auto& s : schedules) {
        if (s.id == id) { s.enabled = enabled; break; }
      }
      saveSchedules();
      req->send(200, "application/json", "{\"ok\":true}");
    });
  server.addHandler(togSchedH);

  // ---- GET /api/sensor/reading (must be before /api/sensor) ----
  server.on("/api/sensor/reading", HTTP_GET, [](AsyncWebServerRequest* req) {
    int v = analogRead(PIN_LIGHT_SENSOR);
    req->send(200, "application/json", "{\"value\":" + String(v) + "}");
  });

  // ---- GET /api/sensor/schedules ----
  // NOTE: must be registered BEFORE GET /api/sensor. server.on() handlers match
  // by prefix (url == uri || url.startsWith(uri+"/")), so "/api/sensor" would
  // otherwise swallow GET "/api/sensor/schedules" and return the config object
  // instead of the schedules array — leaving the UI stuck on "No schedules yet."
  server.on("/api/sensor/schedules", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "application/json", sensorSchedsJson());
  });

  // ---- GET /api/sensor ----
  server.on("/api/sensor", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "application/json", sensorJson());
  });

  // ---- POST /api/sensor/schedules  (add) ----
  auto* addSenSchedH = new AsyncCallbackJsonWebHandler("/api/sensor/schedules",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      JsonObject obj = json.as<JsonObject>();
      SensorSchedule s;
      s.id            = makeId();
      s.time          = obj["time"].as<String>();
      s.sensorEnabled = obj["sensorEnabled"] | true;
      s.action        = obj["action"] | "dim";
      s.dimLevel      = obj["dimLevel"]     | 20;
      s.dimColorTemp  = obj["dimColorTemp"] | 0;
      s.enabled       = obj["enabled"]      | true;
      JsonArray d = obj["days"].as<JsonArray>();
      for (int i = 0; i < 7 && i < (int)d.size(); i++) s.days[i] = (bool)d[i];
      sensorScheds.push_back(s);
      saveSensorScheds();
      req->send(200, "application/json", "{\"ok\":true,\"id\":\"" + s.id + "\"}");
    });
  server.addHandler(addSenSchedH);

  // ---- POST /api/sensor/schedule/update ----
  auto* updSenSchedH = new AsyncCallbackJsonWebHandler("/api/sensor/schedule/update",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      JsonObject obj = json.as<JsonObject>();
      String id = obj["id"].as<String>();
      for (auto& s : sensorScheds) {
        if (s.id != id) continue;
        s.time          = obj["time"].as<String>();
        s.sensorEnabled = obj["sensorEnabled"] | s.sensorEnabled;
        s.action        = obj["action"] | s.action;
        s.dimLevel      = obj["dimLevel"]     | s.dimLevel;
        s.dimColorTemp  = obj["dimColorTemp"] | s.dimColorTemp;
        s.enabled       = obj["enabled"]      | s.enabled;
        JsonArray d = obj["days"].as<JsonArray>();
        for (int i = 0; i < 7 && i < (int)d.size(); i++) s.days[i] = (bool)d[i];
        break;
      }
      saveSensorScheds();
      req->send(200, "application/json", "{\"ok\":true}");
    });
  server.addHandler(updSenSchedH);

  // ---- POST /api/sensor/schedule/delete ----
  auto* delSenSchedH = new AsyncCallbackJsonWebHandler("/api/sensor/schedule/delete",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      String id = json["id"].as<String>();
      sensorScheds.erase(std::remove_if(sensorScheds.begin(), sensorScheds.end(),
        [&id](const SensorSchedule& s){ return s.id == id; }), sensorScheds.end());
      saveSensorScheds();
      req->send(200, "application/json", "{\"ok\":true}");
    });
  server.addHandler(delSenSchedH);

  // ---- POST /api/sensor/schedule/toggle ----
  auto* togSenSchedH = new AsyncCallbackJsonWebHandler("/api/sensor/schedule/toggle",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      String id      = json["id"].as<String>();
      bool   enabled = json["enabled"].as<bool>();
      for (auto& s : sensorScheds) {
        if (s.id == id) { s.enabled = enabled; break; }
      }
      saveSensorScheds();
      req->send(200, "application/json", "{\"ok\":true}");
    });
  server.addHandler(togSenSchedH);

  // ---- POST /api/sensor ----
  // NOTE: must be registered AFTER all /api/sensor/schedule* handlers.
  // AsyncCallbackJsonWebHandler matches by prefix (url == uri || url.startsWith(uri+"/")),
  // so "/api/sensor" would otherwise swallow every "/api/sensor/..." POST.
  auto* sensorH = new AsyncCallbackJsonWebHandler("/api/sensor",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      JsonObject obj = json.as<JsonObject>();
      if (obj.containsKey("enabled"))   sensorCfg.enabled   = obj["enabled"].as<bool>();
      if (obj.containsKey("threshold")) sensorCfg.threshold = obj["threshold"].as<int>();
      if (obj.containsKey("action"))    sensorCfg.action    = obj["action"].as<String>();
      if (obj.containsKey("dimLevel"))    sensorCfg.dimLevel    = obj["dimLevel"].as<uint8_t>();
      if (obj.containsKey("dimColorTemp")) sensorCfg.dimColorTemp = obj["dimColorTemp"].as<uint8_t>();
      saveSensorCfg();
      reapplySensorCfg();
      req->send(200, "application/json", "{\"ok\":true}");
    });
  server.addHandler(sensorH);

  // ---- GET /api/candles ----
  server.on("/api/candles", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "application/json", candleStateJson());
  });

  // ---- POST /api/candles ----
  auto* candleH = new AsyncCallbackJsonWebHandler("/api/candles",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      candleState.on = json["on"].as<bool>();
      applyCandles();
      saveCandleState();
      req->send(200, "application/json", "{\"ok\":true}");
    });
  server.addHandler(candleH);

  // ---- GET /api/candle/schedules ----
  server.on("/api/candle/schedules", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "application/json", candleSchedsJson());
  });

  // ---- POST /api/candle/schedules  (add) ----
  auto* addCandleSchedH = new AsyncCallbackJsonWebHandler("/api/candle/schedules",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      JsonObject obj = json.as<JsonObject>();
      CandleSchedule s;
      s.id      = makeId();
      s.time    = obj["time"].as<String>();
      s.on      = obj["on"]      | true;
      s.enabled = obj["enabled"] | true;
      JsonArray d = obj["days"].as<JsonArray>();
      for (int i = 0; i < 7 && i < (int)d.size(); i++) s.days[i] = (bool)d[i];
      candleScheds.push_back(s);
      saveCandleScheds();
      req->send(200, "application/json", "{\"ok\":true,\"id\":\"" + s.id + "\"}");
    });
  server.addHandler(addCandleSchedH);

  // ---- POST /api/candle/schedule/update ----
  auto* updCandleH = new AsyncCallbackJsonWebHandler("/api/candle/schedule/update",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      JsonObject obj = json.as<JsonObject>();
      String id = obj["id"].as<String>();
      for (auto& s : candleScheds) {
        if (s.id != id) continue;
        s.time    = obj["time"].as<String>();
        s.on      = obj["on"]      | s.on;
        s.enabled = obj["enabled"] | s.enabled;
        JsonArray d = obj["days"].as<JsonArray>();
        for (int i = 0; i < 7 && i < (int)d.size(); i++) s.days[i] = (bool)d[i];
        break;
      }
      saveCandleScheds();
      req->send(200, "application/json", "{\"ok\":true}");
    });
  server.addHandler(updCandleH);

  // ---- POST /api/candle/schedule/delete ----
  auto* delCandleH = new AsyncCallbackJsonWebHandler("/api/candle/schedule/delete",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      String id = json["id"].as<String>();
      candleScheds.erase(std::remove_if(candleScheds.begin(), candleScheds.end(),
        [&id](const CandleSchedule& s){ return s.id == id; }), candleScheds.end());
      saveCandleScheds();
      req->send(200, "application/json", "{\"ok\":true}");
    });
  server.addHandler(delCandleH);

  // ---- POST /api/candle/schedule/toggle ----
  auto* togCandleH = new AsyncCallbackJsonWebHandler("/api/candle/schedule/toggle",
    [](AsyncWebServerRequest* req, JsonVariant& json) {
      String id      = json["id"].as<String>();
      bool   enabled = json["enabled"].as<bool>();
      for (auto& s : candleScheds) {
        if (s.id == id) { s.enabled = enabled; break; }
      }
      saveCandleScheds();
      req->send(200, "application/json", "{\"ok\":true}");
    });
  server.addHandler(togCandleH);

  server.onNotFound([](AsyncWebServerRequest* req) { req->send(404); });
}

// ============================================================
//  Setup
// ============================================================
void setup() {
  Serial.begin(115200);

  // PWM channels
  ledcSetup(LEDC_CH_WARM, PWM_FREQ, PWM_RESOLUTION);
  ledcSetup(LEDC_CH_COOL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(PIN_WARM_WHITE,  LEDC_CH_WARM);
  ledcAttachPin(PIN_COOL_WHITE,  LEDC_CH_COOL);

  // Start with lights off
  ledcWrite(LEDC_CH_WARM, 0);
  ledcWrite(LEDC_CH_COOL, 0);

  // Candle channel
  pinMode(PIN_CANDLES, OUTPUT);
  digitalWrite(PIN_CANDLES, LOW);

  // SPIFFS
  if (!SPIFFS.begin(true)) {
    Serial.println("[SPIFFS] Mount failed — formatting…");
  }

  // Restore persisted state
  loadState();
  loadSchedules();
  loadSensorCfg();
  loadSensorScheds();
  loadCandleState();
  loadCandleScheds();
  applyState(currentState);
  // Snap transition to saved state on boot — no unwanted fade-in
  transWarm = targetWarm;
  transCool = targetCool;
  ledcWrite(LEDC_CH_WARM, (uint8_t)transWarm);
  ledcWrite(LEDC_CH_COOL, (uint8_t)transCool);
  applyCandles();

  // WiFi
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("[WiFi] Connecting");
  unsigned long t = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t < 15000) {
    delay(400); Serial.print('.');
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[WiFi] Connected. IP: %s\n", WiFi.localIP().toString().c_str());
  } else {
    Serial.println("\n[WiFi] Failed — running in offline mode");
  }

  // Wireless flashing: pio run -e ota -t upload
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.begin();

  // NTP time sync
  configTime(GMT_OFFSET_SEC, DAYLIGHT_OFFSET_SEC, "pool.ntp.org", "time.nist.gov");
  Serial.println("[NTP] Syncing…");

  // HTTP routes
  setupRoutes();
  server.begin();
  Serial.println("[HTTP] Server started on port 80");
}

// ============================================================
//  Loop
// ============================================================
void loop() {
  ArduinoOTA.handle();
  unsigned long now = millis();

  // Smooth PWM transition — runs at ~50 Hz
  if (now - lastTransStep >= TRANS_INTERVAL_MS) {
    lastTransStep = now;
    stepTransition();
  }

  // Schedule check — every 30 s is fine, deduplicated by minute
  if (now - lastScheduleCheck >= 30000) {
    lastScheduleCheck = now;
    checkSchedules();
  }

  if (now - lastCandleSchedCheck >= 30000) {
    lastCandleSchedCheck = now;
    checkCandleSchedules();
  }

  if (now - lastSensorSchedCheck >= 30000) {
    lastSensorSchedCheck = now;
    checkSensorSchedules();
  }

  // Sensor check — every 2 s
  if (now - lastSensorCheck >= 2000) {
    lastSensorCheck = now;
    checkLightSensor();
  }
}
