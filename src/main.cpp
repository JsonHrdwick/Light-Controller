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
<title>Cabinet Lights</title>
<style>
:root{--bg:#0e0e14;--card:#17171f;--border:#262636;--accent:#f5a623;--cool:#87ceeb;--text:#dde;--muted:#66668a;--red:#e05555;--green:#4ecb71}
*{box-sizing:border-box;margin:0;padding:0}
body{background:var(--bg);color:var(--text);font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;padding:16px;max-width:520px;margin:auto}
h1{font-size:1.3rem;color:var(--accent);text-align:center;margin-bottom:20px;letter-spacing:.06em}
h2{font-size:.72rem;font-weight:700;text-transform:uppercase;letter-spacing:.1em;color:var(--muted);margin-bottom:14px}
.card{background:var(--card);border:1px solid var(--border);border-radius:12px;padding:18px;margin-bottom:14px}
.row{display:flex;align-items:center;gap:10px;margin-bottom:12px}
.row:last-child{margin-bottom:0}
label.lbl{font-size:.78rem;color:var(--muted);min-width:88px;flex-shrink:0}
input[type=range]{flex:1;accent-color:var(--accent);cursor:pointer;height:5px}
.val{font-size:.8rem;min-width:38px;text-align:right}
/* toggle */
.tog{position:relative;width:48px;height:26px;flex-shrink:0}
.tog input{opacity:0;width:0;height:0}
.tslider{position:absolute;inset:0;background:var(--border);border-radius:26px;cursor:pointer;transition:.25s}
.tslider::before{content:'';position:absolute;width:18px;height:18px;left:4px;bottom:4px;background:#fff;border-radius:50%;transition:.25s}
.tog input:checked+.tslider{background:var(--accent)}
.tog input:checked+.tslider::before{transform:translateX(22px)}
/* color-temp gradient track */
#ctSlider{background:linear-gradient(to right,#ffb347,#ffe5b4,#ffffff,#cce8ff,#87ceeb);border-radius:4px}
/* buttons */
button{border:none;border-radius:7px;cursor:pointer;font-size:.8rem;font-weight:600;padding:7px 14px;transition:opacity .15s}
button:active{opacity:.65}
.btn-p{background:var(--accent);color:#000}
.btn-d{background:var(--red);color:#fff}
.btn-s{padding:4px 9px;font-size:.72rem}
/* schedule list */
.sched-item{display:flex;align-items:center;gap:8px;padding:9px 10px;background:var(--bg);border-radius:8px;margin-bottom:7px;font-size:.78rem}
.sched-time{font-weight:700;color:var(--accent);min-width:40px}
.sched-info{flex:1;color:var(--muted)}
.days{display:flex;gap:3px;margin-top:3px}
.day{width:22px;height:22px;border-radius:50%;display:flex;align-items:center;justify-content:center;font-size:.62rem;background:var(--border);color:var(--muted);cursor:pointer;user-select:none;font-weight:600}
.day.on{background:var(--accent);color:#000}
/* add-schedule form */
details summary{cursor:pointer;font-size:.8rem;color:var(--accent);padding:4px 0;margin-top:4px}
.frow{display:flex;flex-wrap:wrap;gap:10px;margin-bottom:10px;align-items:flex-end}
.fg label{display:block;font-size:.72rem;color:var(--muted);margin-bottom:3px}
input[type=time],input[type=number],select{background:var(--bg);border:1px solid var(--border);color:var(--text);border-radius:6px;padding:5px 8px;font-size:.78rem}
/* status */
.foot{text-align:center;font-size:.72rem;color:var(--muted);margin-top:8px}
.dot{display:inline-block;width:7px;height:7px;border-radius:50%;background:var(--green);margin-right:5px}
.dot.err{background:var(--red)}
/* quick actions */
.qa-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:4px}
.qa-btn{display:flex;flex-direction:column;align-items:center;gap:5px;padding:14px 8px;border-radius:10px;background:var(--border);color:var(--text);width:100%;cursor:pointer;transition:background .2s,color .2s;border:none}
.qa-btn:active{opacity:.7;transform:scale(.97)}
.qa-icon{font-size:1.5rem;line-height:1;display:block}
.qa-lbl{font-size:.6rem;font-weight:700;text-transform:uppercase;letter-spacing:.07em;display:block}
.qa-btn.active{background:var(--accent);color:#000}
.qa-btn.cool-active{background:var(--cool);color:#000}
.qa-btn:last-child:nth-child(3n+1){grid-column:2}
</style>
</head>
<body>
<h1>&#9728; Cabinet Lighting</h1>

<!-- QUICK ACTIONS -->
<div class="card">
  <h2>Quick Actions</h2>
  <div class="qa-grid">
    <button class="qa-btn" id="qaOnOff" onclick="qaTogglePower()">
      <span class="qa-icon">&#x25CF;</span>
      <span class="qa-lbl">Power</span>
    </button>
    <button class="qa-btn" id="qaSensor" onclick="qaToggleSensor()">
      <span class="qa-icon">&#128161;</span>
      <span class="qa-lbl">Sensor</span>
    </button>
    <button class="qa-btn" id="qaSchedule" onclick="qaToggleSchedules()">
      <span class="qa-icon">&#128336;</span>
      <span class="qa-lbl">Schedule</span>
    </button>
    <button class="qa-btn" onclick="qaNightLight()">
      <span class="qa-icon">&#127769;</span>
      <span class="qa-lbl">Night</span>
    </button>
    <button class="qa-btn" onclick="qaFullCool()">
      <span class="qa-icon">&#10052;</span>
      <span class="qa-lbl">Full Cool</span>
    </button>
    <button class="qa-btn" onclick="qaFullWarm()">
      <span class="qa-icon">&#127774;</span>
      <span class="qa-lbl">Full Warm</span>
    </button>
    <button class="qa-btn" id="qaCandles" onclick="qaToggleCandles()">
      <span class="qa-icon">&#128367;</span>
      <span class="qa-lbl">Candles</span>
    </button>
  </div>
</div>

<!-- CONTROL CARD -->
<div class="card">
  <h2>Control</h2>
  <div class="row">
    <label class="lbl">Power</label>
    <label class="tog">
      <input type="checkbox" id="pwr" onchange="sendState()">
      <span class="tslider"></span>
    </label>
    <span id="pwrLbl" style="font-size:.8rem;color:var(--muted)">OFF</span>
  </div>
  <div class="row">
    <label class="lbl">Brightness</label>
    <input type="range" id="bri" min="1" max="100" value="80" oninput="onBri(this.value)" onchange="sendState()">
    <span class="val" id="briV">80%</span>
  </div>
  <div class="row">
    <label class="lbl">Color Temp</label>
    <input type="range" id="ct" min="0" max="100" value="30" oninput="onCt(this.value)" onchange="sendState()">
    <span class="val" id="ctV" style="font-size:.7rem">Warm</span>
  </div>
  <div style="display:flex;justify-content:space-between;font-size:.68rem;color:var(--muted);padding:0 2px;margin-top:-6px">
    <span>&#127774; Warm</span><span>&#10052; Cool</span>
  </div>
</div>

<!-- SCHEDULE CARD -->
<div class="card">
  <h2>Schedules</h2>
  <div id="schedList"><p style="color:var(--muted);font-size:.78rem">No schedules yet.</p></div>
  <details id="addForm" ontoggle="onAddFormToggle(this)">
    <summary id="addFormSummary">+ Add Schedule</summary>
    <div style="margin-top:12px">
      <div class="frow">
        <div class="fg"><label>Time</label><input type="time" id="nTime" value="08:00"></div>
        <div class="fg"><label>Brightness %</label><input type="number" id="nBri" min="0" max="100" value="80" style="width:64px"></div>
        <div class="fg"><label>Color Temp %</label><input type="number" id="nCt" min="0" max="100" value="30" style="width:64px"></div>
      </div>
      <div style="font-size:.72rem;color:var(--muted);margin-bottom:6px">Days active:</div>
      <div class="days" id="nDays">
        <span class="day" data-d="0">Su</span>
        <span class="day on" data-d="1">Mo</span>
        <span class="day on" data-d="2">Tu</span>
        <span class="day on" data-d="3">We</span>
        <span class="day on" data-d="4">Th</span>
        <span class="day on" data-d="5">Fr</span>
        <span class="day" data-d="6">Sa</span>
      </div>
      <button class="btn-p" id="addFormBtn" style="margin-top:12px" onclick="addSchedule()">Save Schedule</button>
    </div>
  </details>
</div>

<!-- LIGHT SENSOR CARD -->
<div class="card">
  <h2>Light Sensor</h2>
  <div class="row">
    <label class="lbl">Enable</label>
    <label class="tog">
      <input type="checkbox" id="senEn" onchange="saveSensor()">
      <span class="tslider"></span>
    </label>
    <span id="senReading" style="flex:1;text-align:right;font-size:.72rem;color:var(--muted)">ADC: —</span>
  </div>
  <div class="row">
    <label class="lbl">Dark Threshold</label>
    <input type="range" id="senThr" min="0" max="4095" value="500" oninput="document.getElementById('senThrV').textContent=this.value" onchange="saveSensor()">
    <span class="val" id="senThrV" style="min-width:44px">500</span>
  </div>
  <div style="display:flex;justify-content:space-between;align-items:center;margin:-8px 0 10px 98px">
    <span style="font-size:.68rem;color:var(--muted)">&#9432; Trigger when ADC reading falls below this</span>
    <button class="btn-s" style="background:var(--border);color:var(--text);white-space:nowrap" onclick="setBaseline()">Use Current</button>
  </div>
  <div class="row">
    <label class="lbl">When Dark</label>
    <select id="senAct" onchange="onSenAct();saveSensor()" style="flex:1">
      <option value="dim">Dim to level</option>
      <option value="off">Turn off</option>
      <option value="on">Turn on (full)</option>
    </select>
  </div>
  <div class="row" id="dimRow">
    <label class="lbl">Dim Level</label>
    <input type="range" id="senDim" min="1" max="100" value="20" oninput="document.getElementById('senDimV').textContent=this.value+'%'" onchange="saveSensor()">
    <span class="val" id="senDimV">20%</span>
  </div>
  <div class="row" id="dimCtRow">
    <label class="lbl">Dim Color Temp</label>
    <input type="range" id="senDimCt" min="0" max="100" value="0" oninput="document.getElementById('senDimCtV').textContent=this.value+'%'" onchange="saveSensor()">
    <span class="val" id="senDimCtV">0%</span>
  </div>
  <div id="senSchedList" style="margin-top:10px"></div>
  <details id="senAddForm" ontoggle="onSenAddFormToggle(this)">
    <summary id="senAddFormSummary">+ Add Schedule</summary>
    <div style="margin-top:12px">
      <div class="frow">
        <div class="fg"><label>Time</label><input type="time" id="ssTime" value="20:00"></div>
        <div class="fg"><label>Sensor</label>
          <select id="ssSensor" onchange="onSsSensor()">
            <option value="on">Enable</option>
            <option value="off">Disable</option>
          </select>
        </div>
      </div>
      <div id="ssActionGroup">
        <div class="frow">
          <div class="fg"><label>When Dark</label>
            <select id="ssAct" onchange="onSsAct()">
              <option value="dim">Dim to level</option>
              <option value="off">Turn off</option>
              <option value="on">Turn on (full)</option>
            </select>
          </div>
        </div>
        <div class="frow" id="ssDimGroup">
          <div class="fg"><label>Dim Level %</label><input type="number" id="ssDim" min="1" max="100" value="20" style="width:64px"></div>
          <div class="fg"><label>Color Temp %</label><input type="number" id="ssDimCt" min="0" max="100" value="0" style="width:64px"></div>
        </div>
      </div>
      <div style="font-size:.72rem;color:var(--muted);margin-bottom:6px">Days active:</div>
      <div class="days" id="ssDays">
        <span class="day" data-d="0">Su</span>
        <span class="day on" data-d="1">Mo</span>
        <span class="day on" data-d="2">Tu</span>
        <span class="day on" data-d="3">We</span>
        <span class="day on" data-d="4">Th</span>
        <span class="day on" data-d="5">Fr</span>
        <span class="day" data-d="6">Sa</span>
      </div>
      <button class="btn-p" id="ssBtn" style="margin-top:12px" onclick="addSensorSched()">Save Schedule</button>
    </div>
  </details>
</div>

<!-- CANDLES CARD -->
<div class="card">
  <h2>Candles</h2>
  <div class="row">
    <label class="lbl">Power</label>
    <label class="tog">
      <input type="checkbox" id="candlePwr" onchange="sendCandleState()">
      <span class="tslider"></span>
    </label>
    <span id="candleLbl" style="font-size:.8rem;color:var(--muted)">OFF</span>
  </div>
  <div id="candleSchedList"></div>
  <details id="candleAddForm" ontoggle="onCandleAddFormToggle(this)">
    <summary id="candleAddFormSummary">+ Add Schedule</summary>
    <div style="margin-top:12px">
      <div class="frow">
        <div class="fg"><label>Time</label><input type="time" id="cTime" value="20:00"></div>
        <div class="fg"><label>Action</label>
          <select id="cAction">
            <option value="on">Turn On</option>
            <option value="off">Turn Off</option>
          </select>
        </div>
      </div>
      <div style="font-size:.72rem;color:var(--muted);margin-bottom:6px">Days active:</div>
      <div class="days" id="cDays">
        <span class="day" data-d="0">Su</span>
        <span class="day on" data-d="1">Mo</span>
        <span class="day on" data-d="2">Tu</span>
        <span class="day on" data-d="3">We</span>
        <span class="day on" data-d="4">Th</span>
        <span class="day on" data-d="5">Fr</span>
        <span class="day" data-d="6">Sa</span>
      </div>
      <button class="btn-p" id="candleBtn" style="margin-top:12px" onclick="addCandleSchedule()">Save Schedule</button>
    </div>
  </details>
</div>

<div class="foot">
  <span class="dot" id="dot"></span><span id="statusTxt">Connecting…</span>
  &nbsp;|&nbsp; <span id="clk">--:--</span>
</div>

<script>
const DN = ['Su','Mo','Tu','We','Th','Fr','Sa'];

function onBri(v){ document.getElementById('briV').textContent = v+'%' }
function onCt(v){
  const t = v<15?'Warm':v>85?'Cool':v<40?'Warm-ish':v>60?'Cool-ish':'Neutral';
  document.getElementById('ctV').textContent = t+' ('+v+'%)';
}
function onSenAct(){
  const isDim = document.getElementById('senAct').value==='dim';
  document.getElementById('dimRow').style.display   = isDim ? 'flex' : 'none';
  document.getElementById('dimCtRow').style.display = isDim ? 'flex' : 'none';
}

// ---- State ----
function sendState(){
  const on = document.getElementById('pwr').checked;
  document.getElementById('pwrLbl').textContent = on ? 'ON' : 'OFF';
  post('/api/state',{on,brightness:+document.getElementById('bri').value,colorTemp:+document.getElementById('ct').value});
}
function loadState(){
  get('/api/state',d=>{
    document.getElementById('pwr').checked = d.on;
    document.getElementById('pwrLbl').textContent = d.on?'ON':'OFF';
    document.getElementById('bri').value = d.brightness;
    document.getElementById('ct').value  = d.colorTemp;
    onBri(d.brightness); onCt(d.colorTemp);
    updateQaStates();
  });
}

// ---- Schedules ----
let scheds = [];
let editingId = null;
function loadSchedules(){
  get('/api/schedules', data=>{ scheds=data; renderSchedules(); updateQaStates(); });
}
function renderSchedules(){
  const el = document.getElementById('schedList');
  if(!scheds.length){ el.innerHTML='<p style="color:var(--muted);font-size:.78rem">No schedules yet.</p>'; return; }
  el.innerHTML = scheds.map(s=>`
    <div class="sched-item">
      <span class="sched-time">${s.time}</span>
      <span class="sched-info">
        Bri: ${s.brightness}% &nbsp; CT: ${s.colorTemp}%
        <div class="days">${[0,1,2,3,4,5,6].map(i=>`<span class="day ${s.days[i]?'on':''}">${DN[i]}</span>`).join('')}</div>
      </span>
      <label class="tog" style="width:44px;height:24px">
        <input type="checkbox" ${s.enabled?'checked':''} onchange="toggleSched('${s.id}',this.checked)">
        <span class="tslider"></span>
      </label>
      <button class="btn-s" onclick="editSched('${s.id}')">&#x270E;</button>
      <button class="btn-d btn-s" onclick="deleteSched('${s.id}')">&#x2715;</button>
    </div>`).join('');
}
function editSched(id){
  const s = scheds.find(x=>x.id===id);
  if(!s) return;
  editingId = id;
  document.getElementById('nTime').value = s.time;
  document.getElementById('nBri').value  = s.brightness;
  document.getElementById('nCt').value   = s.colorTemp;
  document.querySelectorAll('#nDays .day').forEach(el=>{
    el.classList.toggle('on', !!s.days[+el.dataset.d]);
  });
  document.getElementById('addFormSummary').textContent = 'Edit Schedule';
  document.getElementById('addFormBtn').textContent = 'Update Schedule';
  document.getElementById('addForm').open = true;
}
function onAddFormToggle(el){
  if(!el.open && editingId){
    editingId = null;
    document.getElementById('addFormSummary').textContent = '+ Add Schedule';
    document.getElementById('addFormBtn').textContent = 'Save Schedule';
  }
}
function addSchedule(){
  const days=[0,0,0,0,0,0,0];
  document.querySelectorAll('#nDays .day').forEach(el=>{
    if(el.classList.contains('on')) days[+el.dataset.d]=1;
  });
  const payload={
    time: document.getElementById('nTime').value,
    brightness: +document.getElementById('nBri').value,
    colorTemp:  +document.getElementById('nCt').value,
    enabled: true, days
  };
  if(editingId){
    payload.id = editingId;
    post('/api/schedule/update', payload, ()=>{
      editingId=null;
      document.getElementById('addFormSummary').textContent='+ Add Schedule';
      document.getElementById('addFormBtn').textContent='Save Schedule';
      document.getElementById('addForm').removeAttribute('open');
      loadSchedules();
    });
  } else {
    post('/api/schedules', payload, ()=>{
      document.getElementById('addForm').removeAttribute('open');
      loadSchedules();
    });
  }
}
function deleteSched(id){ post('/api/schedule/delete',{id},loadSchedules); }
function toggleSched(id,enabled){ post('/api/schedule/toggle',{id,enabled},loadSchedules); }

document.querySelectorAll('#nDays .day').forEach(el=>{
  el.addEventListener('click',()=>el.classList.toggle('on'));
});

// ---- Sensor ----
function loadSensor(){
  get('/api/sensor',d=>{
    document.getElementById('senEn').checked = d.enabled;
    document.getElementById('senThr').value  = d.threshold;
    document.getElementById('senThrV').textContent = d.threshold;
    document.getElementById('senAct').value  = d.action;
    document.getElementById('senDim').value  = d.dimLevel;
    document.getElementById('senDimV').textContent = d.dimLevel+'%';
    document.getElementById('senDimCt').value = d.dimColorTemp;
    document.getElementById('senDimCtV').textContent = d.dimColorTemp+'%';
    onSenAct(); updateQaStates();
  });
}
function saveSensor(){
  post('/api/sensor',{
    enabled:   document.getElementById('senEn').checked,
    threshold: +document.getElementById('senThr').value,
    action:       document.getElementById('senAct').value,
    dimLevel:     +document.getElementById('senDim').value,
    dimColorTemp: +document.getElementById('senDimCt').value
  });
}

function setBaseline(){
  get('/api/sensor/reading',d=>{
    if(d==null||d.value===undefined) return;
    const thr=Math.min(d.value,4095);
    document.getElementById('senThr').value=thr;
    document.getElementById('senThrV').textContent=thr;
    saveSensor();
  });
}

// ---- Sensor reading poll ----
function pollSensor(){
  get('/api/sensor/reading',d=>{
document.getElementById('senReading').textContent='ADC: '+(d!=null&&d.value!==undefined?d.value:'—');
  });
}

// ---- Candles ----
let candleScheds = [];
let candleEditingId = null;
function sendCandleState(){
  const on = document.getElementById('candlePwr').checked;
  document.getElementById('candleLbl').textContent = on ? 'ON' : 'OFF';
  post('/api/candles', {on});
  updateQaStates();
}
function loadCandleState(){
  get('/api/candles', d=>{
    document.getElementById('candlePwr').checked = d.on;
    document.getElementById('candleLbl').textContent = d.on ? 'ON' : 'OFF';
    updateQaStates();
  });
}
function loadCandleScheds(){
  get('/api/candle/schedules', data=>{ candleScheds=data; renderCandleScheds(); });
}
function renderCandleScheds(){
  const el = document.getElementById('candleSchedList');
  if(!candleScheds.length){ el.innerHTML='<p style="color:var(--muted);font-size:.78rem;margin-bottom:8px">No schedules yet.</p>'; return; }
  el.innerHTML = candleScheds.map(s=>`
    <div class="sched-item">
      <span class="sched-time">${s.time}</span>
      <span class="sched-info">
        <span style="color:${s.on?'var(--accent)':'var(--muted)'}">${s.on?'Turn On':'Turn Off'}</span>
        <div class="days">${[0,1,2,3,4,5,6].map(i=>`<span class="day ${s.days[i]?'on':''}">${DN[i]}</span>`).join('')}</div>
      </span>
      <label class="tog" style="width:44px;height:24px">
        <input type="checkbox" ${s.enabled?'checked':''} onchange="toggleCandleSched('${s.id}',this.checked)">
        <span class="tslider"></span>
      </label>
      <button class="btn-s" onclick="editCandleSched('${s.id}')">&#x270E;</button>
      <button class="btn-d btn-s" onclick="deleteCandleSched('${s.id}')">&#x2715;</button>
    </div>`).join('');
}
function editCandleSched(id){
  const s = candleScheds.find(x=>x.id===id);
  if(!s) return;
  candleEditingId = id;
  document.getElementById('cTime').value = s.time;
  document.getElementById('cAction').value = s.on ? 'on' : 'off';
  document.querySelectorAll('#cDays .day').forEach(el=>{
    el.classList.toggle('on', !!s.days[+el.dataset.d]);
  });
  document.getElementById('candleAddFormSummary').textContent = 'Edit Schedule';
  document.getElementById('candleBtn').textContent = 'Update Schedule';
  document.getElementById('candleAddForm').open = true;
}
function resetCandleForm(){
  candleEditingId = null;
  document.getElementById('candleAddFormSummary').textContent = '+ Add Schedule';
  document.getElementById('candleBtn').textContent = 'Save Schedule';
}
function onCandleAddFormToggle(el){
  if(!el.open && candleEditingId) resetCandleForm();
}
function addCandleSchedule(){
  const days=[0,0,0,0,0,0,0];
  document.querySelectorAll('#cDays .day').forEach(el=>{
    if(el.classList.contains('on')) days[+el.dataset.d]=1;
  });
  const payload={
    time: document.getElementById('cTime').value,
    on:   document.getElementById('cAction').value==='on',
    enabled: true, days
  };
  if(candleEditingId) payload.id = candleEditingId;
  post(candleEditingId ? '/api/candle/schedule/update' : '/api/candle/schedules', payload, ()=>{
    resetCandleForm();
    document.getElementById('candleAddForm').removeAttribute('open');
    loadCandleScheds();
  });
}
function deleteCandleSched(id){ post('/api/candle/schedule/delete',{id},loadCandleScheds); }
function toggleCandleSched(id,enabled){ post('/api/candle/schedule/toggle',{id,enabled},loadCandleScheds); }
document.querySelectorAll('#cDays .day').forEach(el=>{
  el.addEventListener('click',()=>el.classList.toggle('on'));
});

// ---- Sensor Schedules ----
let senScheds = [];
let senEditingId = null;
function onSsSensor(){
  const en = document.getElementById('ssSensor').value === 'on';
  document.getElementById('ssActionGroup').style.display = en ? '' : 'none';
}
function onSsAct(){
  const isDim = document.getElementById('ssAct').value === 'dim';
  document.getElementById('ssDimGroup').style.display = isDim ? '' : 'none';
}
function loadSensorScheds(){
  get('/api/sensor/schedules', data=>{ senScheds=data; renderSensorScheds(); });
}
function renderSensorScheds(){
  const el = document.getElementById('senSchedList');
  if(!senScheds.length){ el.innerHTML='<p style="color:var(--muted);font-size:.78rem;margin-bottom:8px">No schedules yet.</p>'; return; }
  el.innerHTML = senScheds.map(s=>{
    let info = s.sensorEnabled
      ? (s.action==='dim' ? `Dim ${s.dimLevel}% / CT ${s.dimColorTemp}%` : s.action==='off' ? 'Turn off' : 'Turn on (full)')
      : '<span style="color:var(--muted)">Disable sensor</span>';
    return `<div class="sched-item">
      <span class="sched-time">${s.time}</span>
      <span class="sched-info">
        <span style="color:${s.sensorEnabled?'var(--accent)':'var(--muted)'}">Sensor ${s.sensorEnabled?'ON':'OFF'}</span>${s.sensorEnabled?' — '+info:''}
        <div class="days">${[0,1,2,3,4,5,6].map(i=>`<span class="day ${s.days[i]?'on':''}">${DN[i]}</span>`).join('')}</div>
      </span>
      <label class="tog" style="width:44px;height:24px">
        <input type="checkbox" ${s.enabled?'checked':''} onchange="toggleSensorSched('${s.id}',this.checked)">
        <span class="tslider"></span>
      </label>
      <button class="btn-s" onclick="editSensorSched('${s.id}')">&#x270E;</button>
      <button class="btn-d btn-s" onclick="deleteSensorSched('${s.id}')">&#x2715;</button>
    </div>`;
  }).join('');
}
function editSensorSched(id){
  const s = senScheds.find(x=>x.id===id);
  if(!s) return;
  senEditingId = id;
  document.getElementById('ssTime').value = s.time;
  document.getElementById('ssSensor').value = s.sensorEnabled ? 'on' : 'off';
  document.getElementById('ssAct').value = s.action;
  document.getElementById('ssDim').value = s.dimLevel;
  document.getElementById('ssDimCt').value = s.dimColorTemp;
  document.querySelectorAll('#ssDays .day').forEach(el=>{
    el.classList.toggle('on', !!s.days[+el.dataset.d]);
  });
  onSsSensor(); onSsAct();
  document.getElementById('senAddFormSummary').textContent = 'Edit Schedule';
  document.getElementById('ssBtn').textContent = 'Update Schedule';
  document.getElementById('senAddForm').open = true;
}
function onSenAddFormToggle(el){
  if(!el.open && senEditingId){
    senEditingId = null;
    document.getElementById('senAddFormSummary').textContent = '+ Add Schedule';
    document.getElementById('ssBtn').textContent = 'Save Schedule';
  }
}
function addSensorSched(){
  const days=[0,0,0,0,0,0,0];
  document.querySelectorAll('#ssDays .day').forEach(el=>{
    if(el.classList.contains('on')) days[+el.dataset.d]=1;
  });
  const payload={
    time: document.getElementById('ssTime').value,
    sensorEnabled: document.getElementById('ssSensor').value==='on',
    action: document.getElementById('ssAct').value,
    dimLevel: +document.getElementById('ssDim').value,
    dimColorTemp: +document.getElementById('ssDimCt').value,
    enabled: true, days
  };
  if(senEditingId){
    payload.id = senEditingId;
    post('/api/sensor/schedule/update', payload, ()=>{
      senEditingId=null;
      document.getElementById('senAddFormSummary').textContent='+ Add Schedule';
      document.getElementById('ssBtn').textContent='Save Schedule';
      document.getElementById('senAddForm').removeAttribute('open');
      loadSensorScheds();
    });
  } else {
    post('/api/sensor/schedules', payload, ()=>{
      document.getElementById('senAddForm').removeAttribute('open');
      loadSensorScheds();
    });
  }
}
function deleteSensorSched(id){ post('/api/sensor/schedule/delete',{id},loadSensorScheds); }
function toggleSensorSched(id,enabled){ post('/api/sensor/schedule/toggle',{id,enabled},loadSensorScheds); }
document.querySelectorAll('#ssDays .day').forEach(el=>{
  el.addEventListener('click',()=>el.classList.toggle('on'));
});

// ---- Quick Actions ----
function updateQaStates(){
  document.getElementById('qaOnOff').classList.toggle('active', document.getElementById('pwr').checked);
  document.getElementById('qaSensor').classList.toggle('active', document.getElementById('senEn').checked);
  document.getElementById('qaSchedule').classList.toggle('active', scheds.some(s=>s.enabled));
  document.getElementById('qaCandles').classList.toggle('active', document.getElementById('candlePwr').checked);
}
function qaTogglePower(){
  const el=document.getElementById('pwr'); el.checked=!el.checked;
  sendState(); updateQaStates();
}
function qaToggleSensor(){
  const el=document.getElementById('senEn'); el.checked=!el.checked;
  saveSensor(); updateQaStates();
}
function qaToggleSchedules(){
  const anyOn=scheds.some(s=>s.enabled);
  let p=Promise.resolve();
  scheds.forEach(s=>{
    if(anyOn?s.enabled:!s.enabled)
      p=p.then(()=>fetch('/api/schedule/toggle',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({id:s.id,enabled:!anyOn})}).then(r=>r.json()));
  });
  p.then(()=>loadSchedules());
}
function qaNightLight(){
  document.getElementById('pwr').checked=true;
  document.getElementById('bri').value=5; onBri(5);
  document.getElementById('ct').value=0; onCt(0);
  sendState(); updateQaStates();
}
function qaFullCool(){
  document.getElementById('pwr').checked=true;
  document.getElementById('bri').value=100; onBri(100);
  document.getElementById('ct').value=100; onCt(100);
  sendState(); updateQaStates();
}
function qaFullWarm(){
  document.getElementById('pwr').checked=true;
  document.getElementById('bri').value=100; onBri(100);
  document.getElementById('ct').value=0; onCt(0);
  sendState(); updateQaStates();
}
function qaToggleCandles(){
  const el=document.getElementById('candlePwr'); el.checked=!el.checked;
  sendCandleState();
}

// ---- Fetch helpers ----
function get(url, cb){
  fetch(url).then(r=>r.json()).then(cb)
    .catch(e=>setStatus('Error: '+e.message,true));
}
function post(url, body, cb){
  fetch(url,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)})
    .then(r=>r.json()).then(d=>{ if(cb) cb(d); })
    .catch(e=>setStatus('Error: '+e.message,true));
}
function setStatus(msg,err){
  document.getElementById('statusTxt').textContent=msg;
  document.getElementById('dot').className='dot'+(err?' err':'');
}

// ---- Clock ----
function tick(){
  const n=new Date();
  document.getElementById('clk').textContent=
    String(n.getHours()).padStart(2,'0')+':'+String(n.getMinutes()).padStart(2,'0');
}

// ---- Init ----
loadState(); loadSchedules(); loadSensor(); loadSensorScheds(); loadCandleState(); loadCandleScheds(); tick();
setStatus('Connected');
setInterval(tick, 15000);
setInterval(pollSensor, 4000);

let lastInteraction = 0;
document.addEventListener('input', () => lastInteraction = Date.now());
function pollState(){
  if (Date.now() - lastInteraction < 2000) return;
  loadState(); loadCandleState();
}
setInterval(pollState, 5000);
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
