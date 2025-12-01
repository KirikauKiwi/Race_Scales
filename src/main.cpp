// main.cpp - RaceScales Hub (MAC-based calibration patch)
// Drop-in replacement for your existing main.cpp
//
// Key changes:
// - Per-node (MAC) calibration stored in Preferences (cal_<MAC>_s, cal_<MAC>_i)
// - Calibration page at /cal lists nodes and shows assignment status
// - Calibration applied on ESP-NOW receive before storing into cornerWeights[]
// - Clean function ordering and forward declarations
//
// Save a backup of your old main.cpp first.

// -----------------------------------------------------------------------------
// Undefine possible conflicting macros
// -----------------------------------------------------------------------------
#undef min
#undef max

// -----------------------------------------------------------------------------
// Standard / STL
// -----------------------------------------------------------------------------
#include <math.h>
#include <vector>

// -----------------------------------------------------------------------------
// ESP32 / Arduino core
// -----------------------------------------------------------------------------
#include <WiFi.h>
#include <esp_now.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include "esp_wifi.h"
#include "esp_system.h"

// -----------------------------------------------------------------------------
// M5Stack
// -----------------------------------------------------------------------------
#include <M5Unified.h>
#include <M5UnitUnified.h>
#include <M5UnitUnifiedWEIGHT.h>
#include <M5Utility.h>

// -----------------------------------------------------------------------------
// Project headers
// -----------------------------------------------------------------------------
#include "NodeCalibration.h"

// -----------------------------------------------------------------------------
// Globals: hardware / framework objects
// -----------------------------------------------------------------------------
m5::unit::UnitUnified Units;
m5::unit::UnitWeightI2C weightUnit;
Preferences prefs;
WebServer server(80);

// -----------------------------------------------------------------------------
// Configuration constants
// -----------------------------------------------------------------------------
#define DEFAULT_CHANNEL 6
#define ALPHA           0.2f
#define REFRESH_MS      500

// Buzzer pin (G2 on StickC Plus) -> GPIO 2
#define BUZZER_PIN 2

// NVS namespaces
#define PREF_NS_UI   "ui"
#define PREF_NS_CAL  "cal"
#define PREF_NS_MAP  "map"

// Units
const float LB_FACTOR = 2.2046226218f;

// Preferences keys
const char* PREF_NS_WIFI = "wifi";
const char* KEY_SSID     = "ssid";
const char* KEY_PASS     = "pass";
const char* KEY_UNIT     = "unit";  // "kg" or "lb"

// UI / timing constants
const unsigned long LONGPRESS_MS        = 750;    // 0.75s long press
const float         WEIGHT_EPS          = 0.05f;  // small epsilon for redraw
const unsigned long IDENTIFY_TIMEOUT_MS = 45000;
const unsigned long RECENT_MAC_WINDOW_MS = 10000;
const unsigned long NODE_TIMEOUT_MS     = 5000;

// -----------------------------------------------------------------------------
// Enums
// -----------------------------------------------------------------------------
enum HubMode {
    MODE_MAIN = 0,
    MODE_CORNER_SELECT = 1,
    MODE_DIAG = 2
};

enum Corner {
    FL = 0,
    FR = 1,
    RL = 2,
    RR = 3
};

enum UnitMode {
    UNIT_KG = 0,
    UNIT_LB = 1
};

// Unified role selection (Hub vs Node)
enum DeviceRole {
    ROLE_UNKNOWN = 0,
    ROLE_HUB     = 1,
    ROLE_NODE    = 2
};

// -----------------------------------------------------------------------------
// State
// -----------------------------------------------------------------------------
// Corner / weight state
float   cornerWeights[4]      = {0, 0, 0, 0};   // stored in kg internally (calibrated)
bool    cornerAssigned[4]     = {false, false, false, false};
uint8_t cornerMacs[4][6]      = {{0}};

float hubSmoothed      = NAN;
float nodeRawSmoothed  = NAN;   // node-role: smoothed raw kg for calibration
float tareOffset       = 0.0f;  // non-persistent
float globalTare[4]    = {0, 0, 0, 0};

// UI state
HubMode hubMode        = MODE_MAIN;
int     cornerSelection = 0;
int     uiPage          = 0;    // 0 = Assigned corner, 1 = 4-corner, 2 = percentages
int     lastUiPage      = -1;   // tracks page changes
bool    tareAllowed     = true;
const char* cornerNames[] = {"FL", "FR", "RL", "RR"};

// Previous values for partial redraw
float prevCornerWeights[4] = {-9999.f, -9999.f, -9999.f, -9999.f};
float prevFrontPct         = -9999.f;
float prevRearPct          = -9999.f;
float prevCrossPct         = -9999.f;
float prevAssigned         = -9999.f;

// Role / discovery state
DeviceRole gRole             = ROLE_UNKNOWN;
bool       roleDetectionActive = true;  // during startup we scan ESP-NOW to see if a hub exists
bool       hubSeenDuringDetect = false;

// ESP-NOW tracking
uint8_t lastEspNowMac[6] = {0};
unsigned long lastEspNowTs = 0;

// Identify timing
unsigned long identifyStartMillis = 0;

// Node connectivity tracking
unsigned long lastSeen[4] = {0, 0, 0, 0};

// Global base MAC for the HUB
uint8_t baseMac[6] = {0, 0, 0, 0, 0, 0};

// -----------------------------------------------------------------------------
// Calibration objects
// -----------------------------------------------------------------------------
NodeCalibration cal("cal");  // stored under NVS namespace "cal"
NodeCalibration hubCal;

// Identify mode state
int identifyTarget = -1;           // Corner index currently being identified (0–3), or -1 for none
int pendingIdentifyIndex = -1;     // Corner index we are waiting to confirm
bool identPending = false;         // True when a MAC has been detected and waiting for acceptance
String pendingMac = "";            // MAC that was detected for identification
bool discoveryMode = false;        // True while scanning/listening for identify event


// ============================================================================
//  CONNECTION STATE + UI FLAGS
// ============================================================================

// Return true if the given corner index has been seen recently
bool isConnected(int idx) {
    if (idx < 0 || idx > 3) return false;

    // Local hub always counts as connected
    if (cornerAssigned[idx] && memcmp(cornerMacs[idx], baseMac, 6) == 0) {
        return true;
    }

    // Remote node
    if (!cornerAssigned[idx]) return false;
    return (millis() - lastSeen[idx]) <= NODE_TIMEOUT_MS;
}

UnitMode unitMode = UNIT_KG;               // kg/lb state
volatile uint32_t mapVersion = 0;          // UI update invalidation counter
bool cs_firstDraw       = true;
bool diag_firstDraw     = true;
bool assigned_firstDraw = true;

// -----------------------------------------------------------------------------
// NVS KEYS (short names only — replaces too-long "cornerSetupActive")
// -----------------------------------------------------------------------------
const char* KEY_CS = "csActive";

// ============================================================================
//  FORWARD DECLARATIONS  (must stay here)
// ============================================================================

// Page generators
String makeRootPage();
String makeSetupPage();
String makeWifiPage();
String makeCalPage();

// HTTP handlers
void handleRoot();
void handleData();
void handleStart();
void handleStop();
void handleMap();
void handleAssign();
void handleIdentifyStart();
void handleIdentifyStatus();
void handleIdentifyCancel();
void handleIdentifyAcceptLocal();
void nodeSendWeight(float kg);
void handleMode();
void handleWifiPage();
void handleSaveWifi();
void handleMapVersion();
void handleUnits();
void handleSetUnits();

// Data loading
void loadMap();
void loadWifiCredentials(String &outSsid, String &outPass);
void saveMap();

// Drawing functions
void drawMainLCD();
void drawDiagLCD();
void drawCornerSelectScreen();
void drawPageAssigned();
void drawPageCorners();
void drawPagePercentages();

// Calibration endpoints
void handleCalZero();
void handleCalSpan();
void handleCalReset();
void handleCalGet();
void handleCalPage();


// ESP-NOW receive handler
void onEspNowRecv(const uint8_t *mac, const uint8_t *data, int len);

String cornerNameForMac(const uint8_t *mac);


// ============================================================================
//  CALIBRATION HELPERS
// ============================================================================

// Remove separators and uppercase (AABBCCDDEEFF)
static String macSanitize(const String &mac) {
    String out;
    for (unsigned int i = 0; i < mac.length(); ++i) {
        char c = mac.charAt(i);
        if (c == ':' || c == '-' || c == ' ') continue;
        out += (char)toupper(c);
    }
    return out;
}

static String calKeySlope(const String &mac) { return "cal_" + macSanitize(mac) + "_s"; }
static String calKeyInter(const String &mac) { return "cal_" + macSanitize(mac) + "_i"; }
static String calNodesKey()                  { return "cal_nodes"; }

bool hasCalibrationForMac(const String &mac) {
    prefs.begin("cal", true);
    float s  = prefs.getFloat(calKeySlope(mac).c_str(), NAN);
    float it = prefs.getFloat(calKeyInter(mac).c_str(), NAN);
    prefs.end();
    return (!isnan(s) && !isnan(it));
}

void loadCalibrationForMac(const String &mac, float &slope, float &intercept) {
    prefs.begin("cal", true);
    slope     = prefs.getFloat(calKeySlope(mac).c_str(), NAN);
    intercept = prefs.getFloat(calKeyInter(mac).c_str(), NAN);
    prefs.end();
    if (isnan(slope) || isnan(intercept)) {
        slope     = 1.0f;
        intercept = 0.0f;
    }
}

void saveCalibrationForMac(const String &mac, float slope, float intercept) {
    prefs.begin("cal", false);
    prefs.putFloat(calKeySlope(mac).c_str(), slope);
    prefs.putFloat(calKeyInter(mac).c_str(), intercept);

    String list = prefs.getString(calNodesKey().c_str(), "");
    String smac = macSanitize(mac);

    if (list.indexOf(smac) < 0) {
        if (list.length()) list += ",";
        list += smac;
        prefs.putString(calNodesKey().c_str(), list);
    }

    prefs.end();
}

void removeCalibrationForMac(const String &mac) {
    prefs.begin("cal", false);
    prefs.remove(calKeySlope(mac).c_str());
    prefs.remove(calKeyInter(mac).c_str());

    String list = prefs.getString(calNodesKey().c_str(), "");
    String smac = macSanitize(mac);

    std::vector<String> parts;
    int start = 0;
    while (start < list.length()) {
        int comma = list.indexOf(',', start);
        if (comma < 0) comma = list.length();
        String p = list.substring(start, comma);
        if (p != smac && p.length()) parts.push_back(p);
        start = comma + 1;
    }

    String out;
    for (size_t i = 0; i < parts.size(); ++i) {
        if (i) out += ",";
        out += parts[i];
    }

    prefs.putString(calNodesKey().c_str(), out);
    prefs.end();
}

std::vector<String> listCalibratedNodes() {
    prefs.begin("cal", true);
    String nodes = prefs.getString(calNodesKey().c_str(), "");
    prefs.end();

    std::vector<String> out;
    int start = 0;
    while (start < nodes.length()) {
        int comma = nodes.indexOf(',', start);
        if (comma < 0) comma = nodes.length();
        String p = nodes.substring(start, comma);
        if (p.length()) out.push_back(p);
        start = comma + 1;
    }
    return out;
}


// ============================================================================
//  MAC UTILITIES
// ============================================================================

String macToString(const uint8_t mac[6]) {
    char buf[32];
    sprintf(buf, "%02X:%02X:%02X:%02X:%02X:%02X",
            mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    return String(buf);
}

String macToSanitized(const uint8_t mac[6]) {
    String s;
    char buf[3];
    for (int i = 0; i < 6; ++i) {
        sprintf(buf, "%02X", mac[i]);
        s += buf;
    }
    return s;
}

bool parseMacStringToBytes(const String &str, uint8_t out[6]) {
    int a, b, c, d, e, f;
    if (sscanf(str.c_str(), "%02X:%02X:%02X:%02X:%02X:%02X",
               &a,&b,&c,&d,&e,&f) == 6) {
        out[0]=a; out[1]=b; out[2]=c; out[3]=d; out[4]=e; out[5]=f;
        return true;
    }
    return false;
}

// ============================================================================
//  MAC ASSIGNMENT + BEEP
// ============================================================================

void clearMacFromOtherCorners(const uint8_t mac[6]) {
    for (int i = 0; i < 4; i++) {
        if (memcmp(cornerMacs[i], mac, 6) == 0) {
            memset(cornerMacs[i], 0, 6);
            cornerAssigned[i] = false;
            prefs.begin("map", false);
            prefs.putBytes(("mac" + String(i)).c_str(), cornerMacs[i], 6);
            prefs.end();
        }
    }
}

void beep() {
    const int ch = 0;
    ledcWriteTone(ch, 3000);
    ledcWrite(ch, 220);
    delay(120);
    ledcWriteTone(ch, 0);
}

void assignCornerMacFromString(int idx, const String &s) {
    uint8_t mac[6];
    if (!parseMacStringToBytes(s, mac)) return;
    clearMacFromOtherCorners(mac);

    memcpy(cornerMacs[idx], mac, 6);
    cornerAssigned[idx] = true;

    prefs.begin("map", false);
    prefs.putBytes(("mac" + String(idx)).c_str(), mac, 6);
    prefs.end();

    mapVersion++;
    beep();
}

void assignCornerMacFromLocal(int idx) {
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    clearMacFromOtherCorners(mac);

    memcpy(cornerMacs[idx], mac, 6);
    cornerAssigned[idx] = true;

    prefs.begin("map", false);
    prefs.putBytes(("mac" + String(idx)).c_str(), mac, 6);
    prefs.end();

    mapVersion++;
    beep();
}

int getAssignedCorner() {
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);

    // Exact match
    for (int i = 0; i < 4; i++)
        if (memcmp(cornerMacs[i], mac, 6) == 0) return i;

    // Fallback: first non-zero slot
    for (int i = 0; i < 4; i++)
        for (int b = 0; b < 6; b++)
            if (cornerMacs[i][b] != 0) return i;

    return -1;
}


// ============================================================================
//  UNIT HELPER WRAPPERS
// ============================================================================

float toDisplayWeight(float kg) {
    return (unitMode == UNIT_KG) ? kg : kg * LB_FACTOR;
}

const char* unitLabel() {
    return (unitMode == UNIT_KG) ? "kg" : "lb";
}

float getCalibratedKg(int idx) {
    return cornerWeights[idx] - globalTare[idx];
}

// ============================================================================
//  IDENTIFY LOGIC
// ============================================================================

void startIdentifyForCorner(int idx) {
    if (idx < 0 || idx > 3) return;

    identifyTarget       = idx;
    pendingIdentifyIndex = -1;
    identPending         = false;
    pendingMac           = "";
    identifyStartMillis  = millis();
    discoveryMode        = true;

    M5.Display.fillScreen(BLACK);
    M5.Display.setTextColor(YELLOW);
    M5.Display.setTextSize(2);
    M5.Display.setCursor(10, 40);
    M5.Display.printf("Identifying %s...", cornerNames[idx]);

    cs_firstDraw = true;
    hubMode      = MODE_CORNER_SELECT;

    ledcWriteTone(0, 2000);
    delay(80);
    ledcWriteTone(0, 0);
}

bool isLocalMac(const String &s) {
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    return s.equalsIgnoreCase(macToString(mac));
}


// ============================================================================
//  HUB CALIBRATION WRAPPER
// ============================================================================

float hubCalibratedKg() {
    if (isnan(hubSmoothed)) return NAN;
    return hubCal.apply(hubSmoothed);
}

// ============================================================================
// WEB PAGES
// ============================================================================

String makeRootPage() {
  String p = R"rawliteral(
<!doctype html>
<html>
<head>
<meta charset='utf-8'>
<title>Race Scales Hub</title>
<style>
  body { font-family:sans-serif; background:#111; color:#eee; text-align:center; }
  table { margin:auto; border-collapse:collapse; }
  td, th { padding:6px 12px; border:1px solid #333; }
  a { color:#6cf; font-size:18px; }
  button { padding:6px 8px; margin-left:8px; }
</style>

<script>
  // User clicked "Corner Setup"
  async function enterSetup() {
    try {
      await fetch('/mode?enter_setup=1');
      window.location = '/setup';
    } catch (e) {}
  }

  // Periodic data refresh
  async function refresh() {
    try {
      const r = await fetch('/data');
      if (!r.ok) return;
      const j = await r.json();

      document.getElementById('fl').innerText = (j.fl === "NC" ? "NC" : j.fl.toFixed(1));
      document.getElementById('fr').innerText = (j.fr === "NC" ? "NC" : j.fr.toFixed(1));
      document.getElementById('rl').innerText = (j.rl === "NC" ? "NC" : j.rl.toFixed(1));
      document.getElementById('rr').innerText = (j.rr === "NC" ? "NC" : j.rr.toFixed(1));

      document.getElementById('total').innerText = j.total.toFixed(1);

      document.getElementById('frontpct').innerText     = j.front.toFixed(1);
      document.getElementById('rearpct').innerText      = j.rear.toFixed(1);
      document.getElementById('cross_fl_rr').innerText  = j.cross_fl_rr_pct.toFixed(1);
      document.getElementById('cross_fr_rl').innerText  = j.cross_fr_rl_pct.toFixed(1);

      document.getElementById('front_kg').innerText       = j.front_kg.toFixed(1);
      document.getElementById('rear_kg').innerText        = j.rear_kg.toFixed(1);
      document.getElementById('cross_fl_rr_kg').innerText = j.cross_fl_rr_kg.toFixed(1);
      document.getElementById('cross_fr_rl_kg').innerText = j.cross_fr_rl_kg.toFixed(1);

      document.getElementById('unitLabel').innerText = j.unit_label;

    } catch (e) {}
  }

  // Detect mode change (device long-press A)
  async function checkMode() {
    try {
      const r = await fetch('/mode');
      if (!r.ok) return;
      const j = await r.json();

      if (j.mode === 'setup') {
        if (location.pathname !== '/setup') location.href = '/setup';
      } else {
        if (location.pathname === '/setup') location.href = '/';
      }
    } catch (e) {}
  }

  // Toggle Units kg ↔ lb
  async function toggleUnits() {
    try {
      const r = await fetch('/units');
      if (!r.ok) return;

      const j = await r.json();
      const current = j.unit;

      const next = (current === 'kg') ? 'lb' : 'kg';

      await fetch('/set_units?u=' + next);
      document.getElementById('unitLabel').innerText = next;

    } catch (e) {
      console.log("Unit toggle failed");
    }
  }

  setInterval(refresh, 1000);
  setInterval(checkMode, 500);

  window.onload = function() {
    refresh();
    checkMode();
  };
</script>

</head>
<body>

<h1>Race Scales Hub</h1>

<p>
  <a href="#" onclick="enterSetup()">Corner Setup</a> |
  <a href="/cal">Calibration</a> |
  <a href="/wifi">Wi-Fi</a>

  <button onclick="toggleUnits()" style="margin-left:12px">Toggle Units</button>
  <span style="margin-left:8px">Current: <strong id="unitLabel">kg</strong></span>
</p>

<!-- CORNER READINGS TABLE -->
<table>
  <tr><th></th><th>Left</th><th>Right</th></tr>
  <tr><th>Front</th><td id='fl'>0.0</td><td id='fr'>0.0</td></tr>
  <tr><th>Rear</th><td id='rl'>0.0</td><td id='rr'>0.0</td></tr>
  <tr><th>Total</th><td colspan="2" id="total">0.0</td></tr>
</table>

<!-- PERCENTAGES -->
<p>
  Front: <span id='frontpct'>0</span>% |
  Rear: <span id='rearpct'>0</span>% |
  Cross (FL+RR): <span id='cross_fl_rr'>0</span>% |
  Cross (FR+RL): <span id='cross_fr_rl'>0</span>%
</p>

<!-- WEIGHT DETAILS -->
<h3>Weight Details</h3>
<p>
  Front Weight: <span id='front_kg'>0.0</span> <span id='unitLabel'>kg</span><br>
  Rear  Weight: <span id='rear_kg'>0.0</span> <span id='unitLabel'>kg</span><br>
  Cross FL+RR:  <span id='cross_fl_rr_kg'>0.0</span> <span id='unitLabel'>kg</span><br>
  Cross FR+RL:  <span id='cross_fr_rl_kg'>0.0</span> <span id='unitLabel'>kg</span>
</p>

</body>
</html>
)rawliteral";
  return p;
}

String makeSetupPage() {
  return R"rawliteral(
<!doctype html>
<html>
<head>
<meta charset='utf-8'>
<title>Corner Setup</title>
<style>
  body { font-family:sans-serif; background:#111; color:#eee; text-align:center; }
  table { margin:auto; border-collapse:collapse; }
  td, th { padding:6px 12px; border:1px solid #333; }
  a { color:#6cf; font-size:18px; }
  button { padding:6px 10px; margin:6px; }
  #popup {
    position:fixed; top:30%; left:50%; transform:translateX(-50%);
    background:#222; padding:18px 25px; border:2px solid #6cf;
    border-radius:10px; display:none; color:#fff; width:260px;
  }
</style>

<script>
let identifyActive = false;
let identifyTimer = null;

function showPopup(msg) {
  let p = document.getElementById('popup');
  p.innerText = msg;
  p.style.display = 'block';
}

function hidePopup() {
  document.getElementById('popup').style.display = 'none';
}

async function loadAssignments() {
  try {
    const r = await fetch('/map');
    if (!r.ok) return;
    const j = await r.json();

    document.getElementById('fl_mac').innerText = j.fl || "(none)";
    document.getElementById('fr_mac').innerText = j.fr || "(none)";
    document.getElementById('rl_mac').innerText = j.rl || "(none)";
    document.getElementById('rr_mac').innerText = j.rr || "(none)";

  } catch(e) {}
}

async function identify(corner) {
  identifyActive = true;
  showPopup("Identifying…\nMove weight or press B on device");

  await fetch('/identify_start?c=' + corner);
  setTimeout(checkIdentifyStatus, 900);
}

async function checkIdentifyStatus() {
  if (!identifyActive) return;

  try {
    const r = await fetch('/identify_status');
    const t = await r.text();

    if (t.startsWith("WAIT")) {
      showPopup("Waiting for scale signal…");
      identifyTimer = setTimeout(checkIdentifyStatus, 900);
      return;
    }

    if (t.startsWith("DONE:")) {
      let mac = t.substring(5);
      showPopup("Scale detected:\n" + mac);
      identifyActive = false;
      loadAssignments();
      setTimeout(hidePopup, 1600);
      return;
    }

    if (t.startsWith("ERR:timeout")) {
      showPopup("Timeout.\nNo activity detected.");
      identifyActive = false;
      setTimeout(hidePopup, 2000);
      return;
    }

    // Other errors
    showPopup("Identify failed:\n" + t);
    identifyActive = false;
    setTimeout(hidePopup, 2000);

  } catch(e) {
    showPopup("Communication error");
    identifyActive = false;
    setTimeout(hidePopup, 2000);
  }
}

async function cancelIdentify() {
  identifyActive = false;
  hidePopup();
  await fetch('/identify_cancel');
}

async function checkMode() {
  try {
    const r = await fetch('/mode');
    if (!r.ok) return;
    const j = await r.json();
    if (j.mode !== 'setup') location.href = '/';
  } catch(e) {}
}

setInterval(loadAssignments, 1500);
setInterval(checkMode, 600);

window.onload = () => {
  loadAssignments();
  checkMode();
};
</script>

</head>
<body>

<div id="popup"></div>

<h1>Corner Setup</h1>
<p><a href="/">Return to Main</a></p>

<table>
<tr><th>Corner</th><th>MAC Address</th><th>Action</th></tr>

<tr><td>FL</td><td id="fl_mac">(none)</td>
    <td><button onclick="identify(0)">Identify</button></td></tr>

<tr><td>FR</td><td id="fr_mac">(none)</td>
    <td><button onclick="identify(1)">Identify</button></td></tr>

<tr><td>RL</td><td id="rl_mac">(none)</td>
    <td><button onclick="identify(2)">Identify</button></td></tr>

<tr><td>RR</td><td id="rr_mac">(none)</td>
    <td><button onclick="identify(3)">Identify</button></td></tr>

</table>

<p>
  <button onclick="cancelIdentify()" style="background:#500;color:#fff">
    Cancel Identify
  </button>
</p>

</body>
</html>
)rawliteral";
}

String makeCalPage() {
  return R"PAGE(
<!DOCTYPE html>
<html>
<head>
<meta name='viewport' content='width=device-width, initial-scale=1'>
<style>
body{font-family:Arial;margin:20px;}
.card{border:1px solid #ccc;padding:15px;margin-bottom:15px;border-radius:10px;}
.mac{font-weight:bold;font-size:18px;}
.corner{color:#888;font-size:14px;}
label{font-size:14px;}
button{padding:8px 12px;margin:4px;}
input{padding:6px;}
</style>
</head>

<body>
<h2>Scale Calibration</h2>
<div id='list'>Loading...</div>

<script>
function load() {
  fetch('/cal_get')
    .then(r=>r.json())
    .then(list=>{
      let html = '';
      list.forEach(dev=>{
        let safe = dev.mac.replace(/:/g,'_');  // *** FIXED ID ***

        html += '<div class="card">';
        html += '<div class="mac">'+ dev.mac +'</div>';
        html += '<div class="corner">Corner: '+ dev.corner + (dev.isHub?' (Hub)':'') +'</div><br>';

        html += '<button onclick="zero(\''+dev.mac+'\')">Zero</button>';

        html += '<input id="w'+dev.mac+'" type="number" step="0.1" placeholder="Weight kg">';
        html += '<button onclick="span(\''+dev.mac+'\')">Span</button>';

        html += '<button onclick="resetCal(\''+dev.mac+'\')">Reset</button>';

        html += '</div>';
      });
      document.getElementById('list').innerHTML = html;
    });
}

function zero(mac) {
  fetch('/cal_zero?mac='+mac).then(r=>r.text()).then(alert);
}

function span(mac) {
  let safe = mac.replace(/:/g,'_');   // *** FIX ***
  let w = document.getElementById('w_'+safe).value;
  if (!w) { alert('Enter weight'); return; }
  fetch('/cal_span?mac='+mac+'&w='+w).then(r=>r.text()).then(alert);
}

function resetCal(mac) {
  fetch('/cal_reset?mac='+mac).then(r=>r.text()).then(alert);
}

load();
</script>

</body>
</html>
)PAGE";
}

String makeWifiPage() {
  String p = R"rawliteral(
<!doctype html>
<html>
<head>
  <meta charset='utf-8'>
  <title>Wi-Fi Setup</title>
</head>
<body style='background:#111;color:#fff;font-family:sans-serif;text-align:center'>
  <h1>Wi-Fi Setup</h1>
  <form action='/savewifi' method='post'>
    <p>SSID: <input name='ssid' /></p>
    <p>Password: <input name='pass' type='password' /></p>
    <p><input type='submit' value='Save and Connect' /></p>
  </form>
  <p><a href='/'>Back</a></p>
</body>
</html>
  )rawliteral";
  return p;
}

// ============================================================================
// WEB HANDLERS
// ============================================================================

void handleRoot() {
  server.send(200, "text/html", makeRootPage());
}

bool webCornerSetupActive = false;

// --------------------------------------------------------
//  /mode  → JSON mode report and optional mode change
// --------------------------------------------------------
void handleMode() {

    // Accept both ?set=setup AND ?enter_setup=1
    bool reqSetup = false;
    bool reqMain  = false;

    if (server.hasArg("enter_setup") && server.arg("enter_setup") == "1") {
        reqSetup = true;
    }

    String set = server.arg("set");
    if (set == "setup") reqSetup = true;
    if (set == "main")  reqMain  = true;

    // Enter setup
if (reqSetup) {
    hubMode = MODE_CORNER_SELECT;
    webCornerSetupActive = true;

    prefs.begin(PREF_NS_UI, false);
    prefs.putBool(KEY_CS, true);
    prefs.end();

    cs_firstDraw = true;
}

// Exit setup
if (reqMain) {
    hubMode = MODE_MAIN;
    webCornerSetupActive = false;

    prefs.begin(PREF_NS_UI, false);
    prefs.putBool(KEY_CS, false);
    prefs.end();

    assigned_firstDraw = true;
}

    // Report current mode
    String modeStr = (hubMode == MODE_CORNER_SELECT ? "setup" : "main");
    server.send(200, "application/json", "{ \"mode\":\"" + modeStr + "\" }");
}

void handleTareGlobal() {
  for (int i = 0; i < 4; i++) {
    if (cornerAssigned[i]) {
      globalTare[i] = cornerWeights[i];
    } else {
      globalTare[i] = 0.0f;
    }
  }
  tareOffset = 0.0f;
  server.send(200, "text/plain", "OK:global-tare");
}

// /data → full JSON for UI
void handleData() {
    // -------------------------------------
    // 1) Collect per-corner calibrated kg
    // -------------------------------------
    float kg[4] = {0, 0, 0, 0};
    bool present[4] = {false, false, false, false};

    for (int i = 0; i < 4; i++) {
        if (cornerAssigned[i] && isConnected(i)) {
            kg[i] = getCalibratedKg(i);   // includes globalTare
            present[i] = true;
        }
    }

    // -------------------------------------
    // 2) Totals (internal kg)
    // -------------------------------------
    float frontKg = 0, rearKg = 0, totalKg = 0;

    if (present[0]) { frontKg += kg[0]; totalKg += kg[0]; }  // FL
    if (present[1]) { frontKg += kg[1]; totalKg += kg[1]; }  // FR
    if (present[2]) { rearKg  += kg[2]; totalKg += kg[2]; }  // RL
    if (present[3]) { rearKg  += kg[3]; totalKg += kg[3]; }  // RR

    // -------------------------------------
    // 3) Cross weights (internal kg)
    // -------------------------------------
    float crossFLRRKg = 0, crossFRRLKg = 0;
    if (present[0]) crossFLRRKg += kg[0];
    if (present[3]) crossFLRRKg += kg[3];
    if (present[1]) crossFRRLKg += kg[1];
    if (present[2]) crossFRRLKg += kg[2];

    // -------------------------------------
    // 4) Percentages (0 if total=0)
    // -------------------------------------
    float frontPct        = (totalKg > 0 ? (frontKg / totalKg * 100.0f) : 0);
    float rearPct         = (totalKg > 0 ? (rearKg  / totalKg * 100.0f) : 0);
    float crossFLRRPct    = (totalKg > 0 ? (crossFLRRKg / totalKg * 100.0f) : 0);
    float crossFRRLPct    = (totalKg > 0 ? (crossFRRLKg / totalKg * 100.0f) : 0);

    // -------------------------------------
    // 5) Hub weight (always present)
    // -------------------------------------
    float hubKg = hubCalibratedKg();
    if (isnan(hubKg)) hubKg = 0;

    // -------------------------------------
    // 6) Helper: convert kg → display units
    // -------------------------------------
    auto disp = [&](float kgVal) {
        return toDisplayWeight(kgVal);
    };

    // -------------------------------------
    // 7) Build JSON
    // -------------------------------------
    String out = "{";

    // Unit label
    out += "\"unit_label\":\"";
    out += unitLabel();
    out += "\"";

    // Hub
    out += ",\"hub\":";
    out += String(disp(hubKg), 3);

    // Corner fields (NC or number)
    auto appendCorner = [&](const char *name, int idx) {
        out += ",\"";
        out += name;
        out += "\":";

        if (!present[idx])
            out += "\"NC\"";
        else
            out += String(disp(kg[idx]), 3);
    };

    appendCorner("fl", 0);
    appendCorner("fr", 1);
    appendCorner("rl", 2);
    appendCorner("rr", 3);

    // Totals (display)
    out += ",\"total\":";
    out += String(disp(totalKg), 3);

    // Front / Rear weights
    out += ",\"front_kg\":";
    out += String(disp(frontKg), 3);

    out += ",\"rear_kg\":";
    out += String(disp(rearKg), 3);

    // Cross weights (display)
    out += ",\"cross_fl_rr_kg\":";
    out += String(disp(crossFLRRKg), 3);

    out += ",\"cross_fr_rl_kg\":";
    out += String(disp(crossFRRLKg), 3);

    // Percentages
    out += ",\"front\":";
    out += String(frontPct, 3);

    out += ",\"rear\":";
    out += String(rearPct, 3);

    out += ",\"cross_fl_rr_pct\":";
    out += String(crossFLRRPct, 3);

    out += ",\"cross_fr_rl_pct\":";
    out += String(crossFRRLPct, 3);

    out += "}";

    server.send(200, "application/json", out);
}

void handleStart() {
  discoveryMode = true;
  server.send(200, "text/plain", "ok");
}

void handleStop() {
  discoveryMode = false;
  server.send(200, "text/plain", "ok");
}

// include pending captured MAC for UI (so web shows the pending MAC until confirmed)
void handleMap() {
  String out = "{";

  auto add = [&](const char* key, int idx) {
    out += "\"";
    out += key;
    out += "\":\"";

    char buf[32];
    sprintf(buf, "%02X:%02X:%02X:%02X:%02X:%02X",
            cornerMacs[idx][0], cornerMacs[idx][1], cornerMacs[idx][2],
            cornerMacs[idx][3], cornerMacs[idx][4], cornerMacs[idx][5]);

    out += buf;
    out += "\"";
  };

  add("fl", 0);
  out += ",";
  add("fr", 1);
  out += ",";
  add("rl", 2);
  out += ",";
  add("rr", 3);

  out += "}";
  server.send(200, "application/json", out);
}

void handleMapVersion() {
  String out = "{\"v\":";
  out += String((unsigned long)mapVersion);
  out += "}";
  server.send(200, "application/json", out);
}

// ---------------- Calibration HTTP handlers (MAC-based) ----------------

// Normalize mac param: accept "AA:BB:..." or sanitized "AABB..." and return colon form if possible
static String normalizeMacParam(const String &param) {
  String p = param;
  p.trim();
  if (p.length() == 0) return "";
  if (p.indexOf(':') >= 0) {
    // uppercase and remove separators to reformat
    String s;
    for (unsigned int i=0;i<p.length();++i) {
      char c = p.charAt(i);
      if (c == ':' || c == '-' || c == ' ') continue;
      s += (char)toupper(c);
    }
    if (s.length() == 12) {
      char buf[32];
      sprintf(buf, "%c%c:%c%c:%c%c:%c%c:%c%c:%c%c",
        s.charAt(0),s.charAt(1), s.charAt(2),s.charAt(3), s.charAt(4),s.charAt(5),
        s.charAt(6),s.charAt(7), s.charAt(8),s.charAt(9), s.charAt(10),s.charAt(11));
      return String(buf);
    } else {
      return s; // fallback
    }
  } else {
    // assume sanitized, uppercase
    String s;
    for (unsigned int i=0;i<p.length();++i) s += (char)toupper(p.charAt(i));
    if (s.length() == 12) {
      char buf[32];
      sprintf(buf, "%c%c:%c%c:%c%c:%c%c:%c%c:%c%c",
        s.charAt(0),s.charAt(1), s.charAt(2),s.charAt(3), s.charAt(4),s.charAt(5),
        s.charAt(6),s.charAt(7), s.charAt(8),s.charAt(9), s.charAt(10),s.charAt(11));
      return String(buf);
    }
    return s;
  }
}

static const char *HUBCAL_NS = "hubcal";

void saveHubCalibration() {
  prefs.begin(HUBCAL_NS, false);
  prefs.putFloat("slope", hubCal.getSlope());
  prefs.putFloat("inter", hubCal.getIntercept());
  prefs.end();
}

void loadHubCalibration() {
  prefs.begin(HUBCAL_NS, true);
  float s = prefs.getFloat("slope", 1.0f);
  float i = prefs.getFloat("inter", 0.0f);
  prefs.end();
  hubCal.importCal(s, i);
}

void handleCalZero() {
  if (!server.hasArg("mac")) {
    server.send(400, "text/plain", "ERR:missing mac");
    return;
  }

  String macStr = server.arg("mac");
  Serial.printf("[CalZero] Raw MAC received: '%s'\n", macStr.c_str());

  // Local hub scale?
  if (isLocalMac(macStr)) {
    if (isnan(hubSmoothed)) {
      server.send(400, "text/plain", "ERR:no local reading");
      return;
    }

    hubCal.captureZero(hubSmoothed);
    saveHubCalibration();
    server.send(200, "text/plain", "OK:zero-hub");
    return;
  }

  // Remote node: send 'Z' command
  uint8_t mac[6];
  if (!parseMacStringToBytes(macStr, mac)) {
    server.send(400, "text/plain", "ERR:bad mac");
    return;
  }

  uint8_t cmd = 'Z';
  esp_now_send(mac, &cmd, 1);

  server.send(200, "text/plain", "OK:zero-sent");
}

void handleCalSpan() {
  if (!server.hasArg("mac") || !server.hasArg("w")) {
    server.send(400, "text/plain", "ERR:missing args");
    return;
  }

  String macStr  = server.arg("mac");
  float knownKg  = server.arg("w").toFloat();

  if (knownKg <= 0) {
    server.send(400, "text/plain", "ERR:bad weight");
    return;
  }

  // Local hub scale?
  if (isLocalMac(macStr)) {
    if (isnan(hubSmoothed)) {
      server.send(400, "text/plain", "ERR:no local reading");
      return;
    }

    if (hubCal.captureSpan(hubSmoothed, knownKg)) {
      saveHubCalibration();
      server.send(200, "text/plain", "OK:span-hub");
    } else {
      server.send(400, "text/plain", "ERR:span-hub");
    }
    return;
  }

  // Remote node: send 'S' + float
  uint8_t mac[6];
  if (!parseMacStringToBytes(macStr, mac)) {
    server.send(400, "text/plain", "ERR:bad mac");
    return;
  }

  uint8_t pkt[1 + sizeof(float)];
  pkt[0] = 'S';
  memcpy(pkt + 1, &knownKg, sizeof(float));

  esp_now_send(mac, pkt, sizeof(pkt));

  server.send(200, "text/plain", "OK:span-sent");
}

void handleCalReset() {
  if (!server.hasArg("mac")) {
    server.send(400, "text/plain", "ERR:missing mac");
    return;
  }

  String macStr = server.arg("mac");

  if (isLocalMac(macStr)) {
    hubCal.reset();
    saveHubCalibration();
    server.send(200, "text/plain", "OK:reset-hub");
    return;
  }

  uint8_t mac[6];
  if (!parseMacStringToBytes(macStr, mac)) {
    server.send(400, "text/plain", "ERR:bad mac");
    return;
  }

  uint8_t cmd = 'R';
  esp_now_send(mac, &cmd, 1);

  server.send(200, "text/plain", "OK:reset-sent");
}

String cornerNameForMac(const uint8_t *mac) {
  for (int i = 0; i < 4; i++) {
    if (cornerAssigned[i] && memcmp(cornerMacs[i], mac, 6) == 0) {
      return cornerNames[i];
    }
  }
  return "Unassigned";
}

void handleCalGet() {
  DynamicJsonDocument doc(2048);
  JsonArray arr = doc.to<JsonArray>();

  // 1. Hub entry
  uint8_t hubmac[6];
  esp_read_mac(hubmac, ESP_MAC_WIFI_STA);
  String hubMacStr = macToString(hubmac);

  JsonObject hubObj = arr.createNestedObject();
  hubObj["mac"]    = hubMacStr;
  hubObj["corner"] = cornerNameForMac(hubmac);
  hubObj["isHub"]  = true;

  // 2. Node entries
  prefs.begin("cal", true);
  String nodes = prefs.getString(calNodesKey().c_str(), "");
  prefs.end();

  if (nodes.length() > 0) {
    int start = 0;
    while (start < nodes.length()) {
      int comma = nodes.indexOf(',', start);
      if (comma < 0) comma = nodes.length();

      String smac = nodes.substring(start, comma);
      start = comma + 1;

      uint8_t mac[6];
      if (!parseMacStringToBytes(smac, mac)) continue;

      JsonObject obj = arr.createNestedObject();
      obj["mac"]    = smac;
      obj["corner"] = cornerNameForMac(mac);
      obj["isHub"]  = false;
    }
  }

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

// -------------------------------------------------------------------
//   Identify HTTP handlers
// -------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Unified exit from corner setup
// ---------------------------------------------------------------------------
void exitCornerSetupToMain() {
    hubMode = MODE_MAIN;
    webCornerSetupActive = false;

    prefs.begin(PREF_NS_UI, false);
    prefs.putBool(KEY_CS, false);
    prefs.end();

    cs_firstDraw       = true;
    assigned_firstDraw = true;

    drawMainLCD();
}

void handleIdentifyStart() {
  if (!server.hasArg("c")) {
    server.send(400, "text/plain", "ERR:missing corner");
    return;
  }

  int idx = server.arg("c").toInt();
  if (idx < 0 || idx > 3) {
    server.send(400, "text/plain", "ERR:bad corner");
    return;
  }

  if (identifyTarget >= 0 || identPending) {
    server.send(409, "text/plain", "ERR:busy");
    return;
  }

  identifyTarget        = idx;
  pendingIdentifyIndex  = -1;
  pendingMac            = "";
  identifyStartMillis   = millis();
  identPending          = false;
  discoveryMode         = true;

  Serial.printf("Identify started for corner %d\n", idx);

  M5.Display.fillScreen(BLACK);
  M5.Display.setTextSize(2);
  M5.Display.setCursor(6,40);
  M5.Display.setTextColor(YELLOW);
  M5.Display.printf("Identifying %s...", cornerNames[idx]);
  delay(300);

  cs_firstDraw = true;
  hubMode      = MODE_CORNER_SELECT;
  drawCornerSelectScreen();

  server.send(200, "text/plain", "OK:started");
}

void handleIdentifyStatus() {

  // -------------------------------------------------
  // SUCCESS CASE (B-button or weight spike)
  // -------------------------------------------------
  if (identPending && pendingMac.length() > 0) {

    String out = "DONE:" + pendingMac;
    server.send(200, "text/plain", out);

    // Assign MAC to the selected corner
    if (pendingIdentifyIndex >= 0) {
        uint8_t macBytes[6];
        parseMacStringToBytes(pendingMac, macBytes);

        clearMacFromOtherCorners(macBytes);
        memcpy(cornerMacs[pendingIdentifyIndex], macBytes, 6);
        cornerAssigned[pendingIdentifyIndex] = true;

        saveMap();
        mapVersion++;
    }

    // Clear identify state
    identPending         = false;
    pendingIdentifyIndex = -1;
    pendingMac           = "";
    identifyTarget       = -1;
    discoveryMode        = false;

    return;
  }

  // -------------------------------------------------
  // IDENTIFY STILL RUNNING
  // -------------------------------------------------
  if (identifyTarget >= 0) {

    // Timeout?
    if (millis() - identifyStartMillis > IDENTIFY_TIMEOUT_MS) {

        identifyTarget       = -1;
        identPending         = false;
        pendingMac           = "";
        pendingIdentifyIndex = -1;
        discoveryMode        = false;

        exitCornerSetupToMain();
        server.send(200, "text/plain", "ERR:timeout");
        return;
    }

    server.send(200, "text/plain", "WAIT");
    return;
  }

  // -------------------------------------------------
  // NO IDENTIFY ACTIVE
  // -------------------------------------------------
  server.send(200, "text/plain", "ERR:none");
}

void handleIdentifyCancel() {

  identifyTarget       = -1;
  identPending         = false;
  pendingMac           = "";
  pendingIdentifyIndex = -1;
  discoveryMode        = false;

  Serial.println("Identify cancelled");

  exitCornerSetupToMain();
  server.send(200, "text/plain", "OK:cancelled");
}

void handleIdentifyAcceptLocal() {

  if (millis() - lastEspNowTs <= RECENT_MAC_WINDOW_MS) {

    char macStr[32];
    sprintf(macStr, "%02X:%02X:%02X:%02X:%02X:%02X",
            lastEspNowMac[0], lastEspNowMac[1], lastEspNowMac[2],
            lastEspNowMac[3], lastEspNowMac[4], lastEspNowMac[5]);

    pendingMac = String(macStr);
    identPending = true;

    // Preserve which corner was being identified
    if (pendingIdentifyIndex < 0 && identifyTarget >= 0) {
        pendingIdentifyIndex = identifyTarget;
    }

    identifyTarget = -1;
    discoveryMode = false;

    Serial.printf("Local accept set pending Mac: %s for corner %d\n",
                  pendingMac.c_str(), pendingIdentifyIndex);

    M5.Display.fillScreen(BLACK);
    M5.Display.setTextSize(2);
    M5.Display.setCursor(6,40);
    M5.Display.setTextColor(GREEN);
    M5.Display.printf("Identified %s", pendingMac.c_str());
    delay(600);

    exitCornerSetupToMain();

    server.send(200, "text/plain", "OK:accepted");
  }
  else {
    server.send(400, "text/plain", "ERR:no-recent-mac");
  }
}

void handleAssign() {
  // Setup page uses /assign?c=IDX&m=MAC
  if (!server.hasArg("c") || !server.hasArg("m")) {
    server.send(400, "text/plain", "missing parameters");
    return;
  }

  int idx = server.arg("c").toInt();
  if (idx < 0 || idx > 3) {
    server.send(400, "text/plain", "invalid index");
    return;
  }

  String macStr = server.arg("m");
  int a,b,c,d,e,f;
  if (sscanf(macStr.c_str(), "%x:%x:%x:%x:%x:%x",&a,&b,&c,&d,&e,&f)!=6) {
    server.send(400,"text/plain","invalid mac");
    return;
  }

  // Detect if assigning the hub's own MAC
  uint8_t hubMac[6];
  esp_read_mac(hubMac, ESP_MAC_WIFI_STA);

  uint8_t incoming[6] = {
    (uint8_t)a, (uint8_t)b, (uint8_t)c,
    (uint8_t)d, (uint8_t)e, (uint8_t)f
  };

  if (memcmp(incoming, hubMac, 6) == 0) {
    assignCornerMacFromLocal(idx);
    server.send(200,"text/plain","assigned");
    return;
  }

  assignCornerMacFromString(idx, macStr);
  server.send(200, "text/plain", "assigned");
}

void handleWifiPage() {
  server.send(200, "text/html", makeWifiPage());
}

void handleSaveWifi() {
  if (!server.hasArg("ssid") || !server.hasArg("pass")) {
    server.send(400, "text/plain", "missing");
    return;
  }

  String ssid = server.arg("ssid");
  String pass = server.arg("pass");

  prefs.begin(PREF_NS_WIFI, false);
  prefs.putString(KEY_SSID, ssid);
  prefs.putString(KEY_PASS, pass);
  prefs.end();

  server.send(200, "text/html",
              "<html><body><p>Saved. Attempting to connect...</p>"
              "<p><a href='/'>Back</a></p></body></html>");

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid.c_str(), pass.c_str());
}

void handleUnits() {
  String out = "{\"unit\":\"";
  out += (unitMode == UNIT_KG) ? "kg" : "lb";
  out += "\"}";
  server.send(200, "application/json", out);
}

void handleSetUnits() {
  if (!server.hasArg("u")) {
    server.send(400, "text/plain", "ERR:missing");
    return;
  }

  String u = server.arg("u");
  if (u.equalsIgnoreCase("kg")) {
    unitMode = UNIT_KG;
    prefs.begin(PREF_NS_UI, false);
    prefs.putString(KEY_UNIT, "kg");
    prefs.end();
    lastUiPage        = -1;
    assigned_firstDraw = true;
    cs_firstDraw       = true;
    server.send(200, "text/plain", "OK:kg");
  } else if (u.equalsIgnoreCase("lb")) {
    unitMode = UNIT_LB;
    prefs.begin(PREF_NS_UI, false);
    prefs.putString(KEY_UNIT, "lb");
    prefs.end();
    lastUiPage        = -1;
    assigned_firstDraw = true;
    cs_firstDraw       = true;
    server.send(200, "text/plain", "OK:lb");
  } else {
    server.send(400,"text/plain","ERR:badunit");
  }
}

void loadMap() {
  prefs.begin("map", true);
  for (int i = 0; i < 4; i++) {
    String key = "mac" + String(i);
    size_t len = prefs.getBytesLength(key.c_str());
    if (len == 6) {
      prefs.getBytes(key.c_str(), cornerMacs[i], 6);
      bool allZero = true;
      for (int b = 0; b < 6; b++) {
        if (cornerMacs[i][b] != 0x00) {
          allZero = false;
          break;
        }
      }
      cornerAssigned[i] = !allZero;
    } else {
      memset(cornerMacs[i], 0, 6);
      cornerAssigned[i] = false;
    }
  }
  prefs.end();
  tareAllowed = true;
}

void loadWifiCredentials(String &outSsid, String &outPass) {
  prefs.begin(PREF_NS_WIFI, true);
  outSsid = prefs.getString(KEY_SSID, "");
  outPass = prefs.getString(KEY_PASS, "");
  prefs.end();
}

void saveMap() {
    prefs.begin(PREF_NS_MAP, false);

    static const char* cornerPrefixes[4] = {"fl", "fr", "rl", "rr"};

    for (int i = 0; i < 4; i++) {
        // Save assigned flag
        prefs.putBool(String(cornerPrefixes[i] + String("_assigned")).c_str(),
                      cornerAssigned[i]);

        // Save MAC as a string
        prefs.putString(String(cornerPrefixes[i] + String("_mac")).c_str(),
                        macToString(cornerMacs[i]));
    }

    prefs.end();
}

void onEspNowRecv(const uint8_t *mac, const uint8_t *data, int len) {

    if (len <= 0) return;

    uint8_t t = data[0];

    // -------------------------------------------------
    // (1) ROLE DETECTION PHASE
    // -------------------------------------------------
    if (roleDetectionActive) {
        if (t == 'H') {
            hubSeenDuringDetect = true;
            Serial.println("Saw hub beacon during role detection");
        }
        return;
    }

    // -------------------------------------------------
    // (2) NODE ROLE: Calibration Command Handler
    // -------------------------------------------------
    if (gRole == ROLE_NODE) {

        switch (t) {
            case 'Z':   // Zero
                if (!isnan(nodeRawSmoothed)) {
                    cal.captureZero(nodeRawSmoothed);
                    Serial.println("[NODE] Zero captured");
                }
                break;

            case 'S':   // Span
                if (len >= 1 + sizeof(float)) {
                    float knownKg;
                    memcpy(&knownKg, data + 1, sizeof(float));
                    if (!isnan(nodeRawSmoothed) &&
                        cal.captureSpan(nodeRawSmoothed, knownKg)) {
                        Serial.printf("[NODE] Span OK: %.2f kg\n", knownKg);
                    }
                }
                break;

            case 'R':   // Reset
                cal.reset();
                Serial.println("[NODE] Calibration reset");
                break;
        }

        return;   // Nodes ignore all other packets
    }

    // -------------------------------------------------
    // (3) HUB ROLE FROM HERE
    // -------------------------------------------------
    if (gRole != ROLE_HUB) return;

    memcpy(lastEspNowMac, mac, 6);
    lastEspNowTs = millis();

    // Expect 'W' weight packet
    if (t != 'W' || len < 1 + sizeof(float)) return;

    float kg;
    memcpy(&kg, data + 1, sizeof(float));
    if (!isfinite(kg)) return;

    float calibrated = kg;  // Node already applied calibration

    // -------------------------------------------------
    // (3A) IDENTIFY MODE — weight spike maps scale to corner
    // -------------------------------------------------
    if (identifyTarget >= 0 && calibrated > 3.0f) {

        int idx = identifyTarget;

        // Assign MAC to this corner
        clearMacFromOtherCorners(mac);
        memcpy(cornerMacs[idx], mac, 6);
        cornerAssigned[idx] = true;

        saveMap();
        mapVersion++;

        // -------------------------------------------------
        // NEW: Inform Web GUI of the successful identification
        // -------------------------------------------------
        pendingMac = macToString(mac);
        pendingIdentifyIndex = idx;
        identPending = true;

        // -------------------------------------------------
        // Clear identify state for hub device
        // -------------------------------------------------
        identifyTarget       = -1;
        discoveryMode        = false;
        // (DO NOT clear pendingMac/pendingIdentifyIndex here—Web GUI needs them)

        // Unified exit
        exitCornerSetupToMain();
        beep();
        return;
    }

    // -------------------------------------------------
    // (3B) NORMAL WEIGHT UPDATE
    // -------------------------------------------------
    int hubIdx = getAssignedCorner();

    for (int i = 0; i < 4; i++) {
        if (i == hubIdx) continue;  // hub corner cannot be overwritten

        if (cornerAssigned[i] && memcmp(cornerMacs[i], mac, 6) == 0) {
            cornerWeights[i] = calibrated;
            lastSeen[i] = millis();
            break;
        }
    }

    // -------------------------------------------------
    // (3C) Ensure node appears in /cal listing
    // -------------------------------------------------
    String smac = macToSanitized(mac);

    prefs.begin("cal", true);
    String nodes = prefs.getString(calNodesKey().c_str(), "");
    prefs.end();

    if (nodes.indexOf(smac) < 0) {
        prefs.begin("cal", false);
        if (!nodes.isEmpty()) nodes += ",";
        nodes += smac;
        prefs.putString(calNodesKey().c_str(), nodes);
        prefs.end();
    }

    // Serial.printf("ESP-NOW from %s weight=%.3f\n",
    //              macToString(mac).c_str(), calibrated);
}

// ---------------- display pages and drawing ----------------

// ---------- LCD DRAW HELPERS ----------

void lcdClearArea(int x, int y, int w, int h) {
    M5.Display.fillRect(x, y, w, h, BLACK);
}

void lcdText(const char* text, int x, int y, uint32_t color, int size) {
    M5.Display.setTextColor(color);
    M5.Display.setTextSize(size);
    M5.Display.setCursor(x, y);
    M5.Display.print(text);
}

void lcdTextF(const char* fmt, int x, int y, uint32_t color, int size, ...) {
    char buf[64];
    va_list args;
    va_start(args, size);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    M5.Display.setTextColor(color);
    M5.Display.setTextSize(size);
    M5.Display.setCursor(x, y);
    M5.Display.print(buf);
}

// Centered text (makes pages nicer)
void lcdTextCenter(const char* text, int y, uint32_t color, int size) {
    M5.Display.setTextSize(size);
    int16_t w = M5.Display.textWidth(text);
    int x = (240 - w) / 2;
    lcdText(text, x, y, color, size);
}

void drawPageAssigned() {

    int mappedCorner = getAssignedCorner();
    float valueKg = (mappedCorner >= 0)
                    ? cornerWeights[mappedCorner]
                    : hubCalibratedKg() - tareOffset;

    // Full redraw requested?
    bool fullRedraw = (uiPage != lastUiPage || assigned_firstDraw);
    if (fullRedraw) {
        assigned_firstDraw = false;
        lastUiPage = uiPage;

        M5.Display.fillScreen(BLACK);

        // Title
        if (mappedCorner >= 0)
            lcdTextF("%s:", 6, 6, WHITE, 3, cornerNames[mappedCorner]);
        else
            lcdText("Local:", 6, 6, WHITE, 3);

        // Weight display
        lcdClearArea(12, 50, 220, 60);

        if (mappedCorner >= 0 && !isConnected(mappedCorner)) {
            lcdText("NC", 12, 50, RED, 5);
        } else {
            float disp = toDisplayWeight(valueKg -
                           (mappedCorner >= 0 ? globalTare[mappedCorner] : 0));
            lcdTextF("%.1f %s", 12, 50, WHITE, 5, disp, unitLabel());
        }

        prevAssigned = valueKg;
        return;
    }

    // Partial update
    if (fabs(valueKg - prevAssigned) > WEIGHT_EPS) {
        lcdClearArea(12, 50, 220, 60);

        if (mappedCorner >= 0 && !isConnected(mappedCorner)) {
            lcdText("NC", 12, 50, RED, 5);
        } else {
            float disp = toDisplayWeight(valueKg -
                           (mappedCorner >= 0 ? globalTare[mappedCorner] : 0));
            lcdTextF("%.1f %s", 12, 50, WHITE, 5, disp, unitLabel());
        }

        prevAssigned = valueKg;
    }
}


void drawPagePercentages() {

    M5.Display.fillScreen(BLACK);

    lcdText("Percentages", 10, 6, WHITE, 3);

    float fl = isConnected(0) ? cornerWeights[0] - globalTare[0] : 0;
    float fr = isConnected(1) ? cornerWeights[1] - globalTare[1] : 0;
    float rl = isConnected(2) ? cornerWeights[2] - globalTare[2] : 0;
    float rr = isConnected(3) ? cornerWeights[3] - globalTare[3] : 0;

    float total = fl + fr + rl + rr;

    int connected =
        (isConnected(0) ? 1 : 0) +
        (isConnected(1) ? 1 : 0) +
        (isConnected(2) ? 1 : 0) +
        (isConnected(3) ? 1 : 0);

    float front = 0, rear = 0, cross = 0;

    if (total > 5.0f) {
    front = (fl + fr) / total * 100.0f;
    rear  = (rl + rr) / total * 100.0f;
    cross = (fl + rr) / total * 100.0f;
}

    int y = 50;
    lcdTextF("Front: %.1f%%", 10, y, WHITE, 2, front);
    lcdTextF("Rear : %.1f%%", 10, y + 40, WHITE, 2, rear);
    lcdTextF("Cross: %.1f%%", 10, y + 80, WHITE, 2, cross);
}

void drawMainLCD() {
    switch (uiPage) {
        case 0: drawPageAssigned(); break;
        case 1: drawPageCorners(); break;
        case 2: drawPagePercentages(); break;
        default: drawPageAssigned(); break;
    }
}

void diagUpdate(const char* fmt, int y, float a, const char* b) {
    lcdClearArea(100, y - 2, 200, 24);
    lcdTextF(fmt, 100, y, WHITE, 2, a, b);
}

void diagUpdate2(const char* fmt, int y, int a, int b) {
    lcdClearArea(100, y - 2, 200, 24);
    lcdTextF(fmt, 100, y, WHITE, 2, a, b);
}

void diagUpdateStr(const char* fmt, int y, const char* s) {
    lcdClearArea(100, y - 2, 200, 24);
    lcdTextF(fmt, 100, y, WHITE, 2, s);
}

void diagUpdateFV(const char* fmt, int y, float v, int pct) {
    lcdClearArea(100, y - 2, 200, 24);
    lcdTextF(fmt, 100, y, WHITE, 2, v, pct);
}

void drawDiagLCD() {

    static float prevLocalKg = -9999;
    static int   prevRSSI    = 9999;
    static String prevIP     = "";
    static float prevBattV   = -9999;
    static int   prevBattPct = -9999;

    const int X_LABEL = 6;
    const int X_VALUE = 90;
    const int Y_BASE  = 10;
    const int Y_STEP  = 26;

    float localKg = hubCalibratedKg();
    float disp    = toDisplayWeight(localKg);

    int rssi = WiFi.RSSI();

    IPAddress ip = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP() : WiFi.softAPIP();
    String ipStr = ip.toString();

    float v   = M5.Power.getBatteryVoltage() / 1000.0f;
    int pct = constrain(map((int)(v * 1000), 3300, 4200, 0, 100), 0, 100);

    // First draw
    if (hubMode != MODE_DIAG || diag_firstDraw) {
        diag_firstDraw = false;

        M5.Display.fillScreen(BLACK);

        M5.Display.setTextSize(3);
        M5.Display.setCursor(X_LABEL, Y_BASE);
        M5.Display.setTextColor(WHITE);
        M5.Display.print("Diag");

        M5.Display.setTextSize(2);

        M5.Display.setCursor(X_LABEL, Y_BASE + Y_STEP);
        M5.Display.print("Local:");

        M5.Display.setCursor(X_LABEL, Y_BASE + Y_STEP*2);
        M5.Display.print("Ch/RSSI:");

        M5.Display.setCursor(X_LABEL, Y_BASE + Y_STEP*3);
        M5.Display.print("IP:");

        M5.Display.setCursor(X_LABEL, Y_BASE + Y_STEP*4);
        M5.Display.print("Batt:");

        prevLocalKg = prevBattPct = prevRSSI = -9999;
        prevIP = "";
    }

    // --- LOCAL WEIGHT ---
    if (fabs(localKg - prevLocalKg) > 0.02f) {
        M5.Display.fillRect(X_VALUE, Y_BASE + Y_STEP - 3, 200, 24, BLACK);
        lcdTextF("%.2f %s", X_VALUE, Y_BASE + Y_STEP, WHITE, 2, disp, unitLabel());
        prevLocalKg = localKg;
    }

    // --- WIFI RSSI ---
    if (rssi != prevRSSI) {
        M5.Display.fillRect(X_VALUE, Y_BASE + Y_STEP*2 - 3, 200, 24, BLACK);
        lcdTextF("%d / %d", X_VALUE, Y_BASE + Y_STEP*2, WHITE, 2, DEFAULT_CHANNEL, rssi);
        prevRSSI = rssi;
    }

    // --- IP ADDRESS ---
    if (ipStr != prevIP) {
        M5.Display.fillRect(X_VALUE, Y_BASE + Y_STEP*3 - 3, 220, 24, BLACK);
        lcdTextF("%s", X_VALUE, Y_BASE + Y_STEP*3, WHITE, 2, ipStr.c_str());
        prevIP = ipStr;
    }

    // --- BATTERY ---
    if (fabs(v - prevBattV) > 0.01f || pct != prevBattPct) {
        M5.Display.fillRect(X_VALUE, Y_BASE + Y_STEP*4 - 3, 220, 24, BLACK);
        lcdTextF("%.2fV (%d%%)", X_VALUE, Y_BASE + Y_STEP*4, WHITE, 2, v, pct);
        prevBattV = v;
        prevBattPct = pct;
    }

    
}

void handleCalPage() {
    server.send(200, "text/html", makeCalPage());
}


// ---------------- setup / loop ----------------

void setup() {
    Serial.begin(115200);
    Serial.println("SETUP: start");

    m5::M5Unified::config_t cfg{};
    Serial.println("SETUP: before M5.begin");
    M5.begin(cfg);
    Serial.println("SETUP: after M5.begin");

    // --- REQUIRED STABILIZATION DELAY FOR M5STICKC PLUS ---
    delay(120);

    // --- FORCE INITIAL LCD WAKEUP / SYNC ---
    M5.Display.setRotation(1);
    M5.Display.setBrightness(128);
    M5.Display.fillScreen(BLACK);
    M5.Display.setCursor(6, 6);
    M5.Display.println("RaceScales");

    // NOW DO I2C + WEIGHT UNIT SETUP
    int sda = M5.getPin(m5::pin_name_t::port_a_sda);
    int scl = M5.getPin(m5::pin_name_t::port_a_scl);
    Wire.begin(sda, scl, 100000);

    if (!Units.add(weightUnit, Wire) || !Units.begin()) {
        Serial.println("WeightUnit init FAILED!");
    } 
    else 
    {
        // ------------------------------
        //  *** BEGIN WEIGHT-UNIT BLOCK ***
        // ------------------------------
        Serial.println("WeightUnit init OK");
        Serial.println("SETUP: after M5.begin");

        weightUnit.resetOffset();
        Serial.println("HX711 I2C weight unit initialized");

        cal.load();

        // LCD again
        M5.Power.setUsbOutput(true);
        M5.Display.setBrightness(128);
        M5.Display.setRotation(1);
        M5.Display.fillScreen(BLACK);
        M5.Display.setTextColor(WHITE);
        M5.Display.setTextSize(2);
        M5.Display.setCursor(6, 6);
        M5.Display.println("RaceScales");

        // Buzzer
        ledcSetup(0, 2000, 8);
        ledcAttachPin(BUZZER_PIN, 0);

        // Load map + UI units
        loadMap();

        prefs.begin(PREF_NS_UI, true);
        String u = prefs.getString(KEY_UNIT, "kg");
        prefs.end();
        unitMode = u.equalsIgnoreCase("lb") ? UNIT_LB : UNIT_KG;

        loadHubCalibration();

        // ---------- BASIC WIFI + ESP-NOW FOR ROLE DETECTION ----------
        WiFi.mode(WIFI_STA);
        WiFi.disconnect();
        esp_wifi_set_channel(DEFAULT_CHANNEL, WIFI_SECOND_CHAN_NONE);

        esp_read_mac(baseMac, ESP_MAC_WIFI_STA);
        Serial.printf("Hub MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                      baseMac[0], baseMac[1], baseMac[2],
                      baseMac[3], baseMac[4], baseMac[5]);

        if (esp_now_init() == ESP_OK) {
            esp_now_register_recv_cb(onEspNowRecv);
            Serial.println("esp_now_init OK (role detect)");
        } else {
            Serial.println("esp_now_init FAILED");
        }

        // Detect hub for 1.5 sec
        unsigned long detectStart = millis();
        while (millis() - detectStart < 1500) {
            M5.update();
            delay(10);
        }

        if (hubSeenDuringDetect) {
            gRole = ROLE_NODE;
            Serial.println("Role decided: NODE (hub seen)");
        } else {
            gRole = ROLE_HUB;
            Serial.println("Role decided: HUB (no hub seen)");
        }

        roleDetectionActive = false;

        // ---------- ROLE-SPECIFIC SETUP ----------
        if (gRole == ROLE_HUB) {

            M5.Display.fillScreen(BLACK);
            M5.Display.setCursor(6, 6);
            M5.Display.println("RaceScales Hub");

            // Hub AP+STA
            String ssid, pass;
            loadWifiCredentials(ssid, pass);

            WiFi.mode(WIFI_AP_STA);
            WiFi.softAP("RaceScalesHub_AP", "racer123");
            esp_wifi_set_channel(DEFAULT_CHANNEL, WIFI_SECOND_CHAN_NONE);

            if (ssid.length() > 0) {
                WiFi.begin(ssid.c_str(), pass.c_str());
                unsigned long start = millis();
                while (millis() - start < 5000) {
                    if (WiFi.status() == WL_CONNECTED) break;
                    delay(200);
                }
                if (WiFi.status() == WL_CONNECTED) {
                    M5.Display.setCursor(6, 30);
                    M5.Display.printf("STA:%s", ssid.c_str());
                }
            }

            // Web endpoints
            server.on("/", handleRoot);
            server.on("/mode", handleMode);
            server.on("/data", handleData);
            server.on("/setup", [](void){ server.send(200,"text/html",makeSetupPage()); });
            server.on("/start", handleStart);
            server.on("/stop", handleStop);
            server.on("/map", handleMap);
            server.on("/map_version", handleMapVersion);
            server.on("/assign", handleAssign);
            server.on("/identify_start", handleIdentifyStart);
            server.on("/identify_status", handleIdentifyStatus);
            server.on("/identify_cancel", handleIdentifyCancel);
            server.on("/identify_accept_local", handleIdentifyAcceptLocal);
            server.on("/identify_accept", handleIdentifyAcceptLocal);
            server.on("/wifi", handleWifiPage);
            server.on("/savewifi", HTTP_POST, handleSaveWifi);
            server.on("/units", handleUnits);
            server.on("/set_units", handleSetUnits);
            server.on("/tare_global", handleTareGlobal);
            // Web → enter/exit corner setup
            server.on("/mode", handleMode);

            /// ---------------------
            // CALIBRATION ROUTES
            // ---------------------
            server.on("/cal",       HTTP_GET, handleCalPage);
            server.on("/cal_get",   HTTP_GET, handleCalGet);
            server.on("/cal_zero",  HTTP_GET, handleCalZero);
            server.on("/cal_span",  HTTP_GET, handleCalSpan);
            server.on("/cal_reset", HTTP_GET, handleCalReset);



            server.begin();

            lastUiPage = -1;
            uiPage = 0;
            assigned_firstDraw = true;
            cs_firstDraw = true;
            diag_firstDraw = true;
            drawMainLCD();
        }
        else
        {
            // -------------------------
            // NODE ROLE
            // -------------------------
            M5.Display.fillScreen(BLACK);
            M5.Display.setCursor(6, 6);
            M5.Display.println("RaceScales Node");
        }

        // -------------------------------
        //  *** END WEIGHT-UNIT BLOCK ***
        // -------------------------------
    }  
}

void drawPageCorners() {
    M5.Display.fillScreen(BLACK);
    M5.Display.setTextSize(2);
    M5.Display.setTextColor(WHITE);

    const char* names[4] = {"FL", "FR", "RL", "RR"};
    int y = 12;

    for (int i = 0; i < 4; i++) {

        M5.Display.setCursor(10, y);
        M5.Display.printf("%s: ", names[i]);

        if (!isConnected(i)) {
            M5.Display.setTextColor(RED);
            M5.Display.print("NC");
            M5.Display.setTextColor(WHITE);
        } 
        else {
            float kg   = cornerWeights[i] - globalTare[i];
            float disp = toDisplayWeight(kg);

            M5.Display.setTextColor(GREEN);
            M5.Display.printf("%.1f %s", disp, unitLabel());
            M5.Display.setTextColor(WHITE);
        }

        y += 30;
    }
}

void drawCornerSelectScreen() {

    static int  prevSelection   = -1;
    static bool prevAssigned[4] = {false,false,false,false};
    static bool prevPending[4]  = {false,false,false,false};

    const int X      = 10;
    const int Y_BASE = 40;
    const int ROW_H  = 20;

    auto renderRow = [&](int i) {
        // Clear row background
        M5.Display.fillRect(0, Y_BASE + i*ROW_H - 1, 240, ROW_H + 2, BLACK);

        // Highlight selected
        M5.Display.setCursor(X, Y_BASE + i*ROW_H);
        M5.Display.setTextColor(i == cornerSelection ? YELLOW : WHITE);

        bool isPending = (identPending && pendingIdentifyIndex == i);

        if (isPending) {
            M5.Display.printf("%s (* pending)", cornerNames[i]);
        }
        else if (cornerAssigned[i]) {
            M5.Display.printf("%s (Assigned)", cornerNames[i]);
        }
        else {
            M5.Display.printf("%s ( )", cornerNames[i]);
        }

        // Save state
        prevAssigned[i] = cornerAssigned[i];
        prevPending[i]  = isPending;
    };

    // FULL redraw
    if (hubMode != MODE_CORNER_SELECT || cs_firstDraw) {
        cs_firstDraw = false;
        prevSelection = -1;

        M5.Display.fillScreen(BLACK);
        M5.Display.setTextSize(2);

        M5.Display.setCursor(10,10);
        M5.Display.setTextColor(WHITE);
        M5.Display.print("Select Corner:");

        M5.Display.setCursor(10,120);
        M5.Display.print("Select A, Confirm B");

        for (int i = 0; i < 4; i++) {
            renderRow(i);
        }

        prevSelection = cornerSelection;
        return;
    }

    // PARTIAL redraw of changed rows
    for (int i = 0; i < 4; i++) {

        bool isPending = (identPending && pendingIdentifyIndex == i);

        bool rowChanged =
            (i == cornerSelection) ||
            (i == prevSelection)   ||
            (prevAssigned[i] != cornerAssigned[i]) ||
            (prevPending[i]  != isPending);

        if (rowChanged) {
            renderRow(i);
        }
    }

    prevSelection = cornerSelection;
}

  // --------- Hub beacon (for role detection by nodes) ---------
void sendHubBeacon() {
    if (!roleDetectionActive) {
        uint8_t b = 'H';
        esp_now_send(nullptr, &b, 1);
    }
}

void nodeLoop() {
    M5.update();
    Units.update();   // REQUIRED for HX711 I2C

    static unsigned long lastSend = 0;
    static float lastSent = NAN;

    const unsigned long SEND_MS  = 300;   // min interval
    const float         SEND_EPS = 0.05f; // send if >50 g change

    // -----------------------
    // 1) Read raw HX711 → kg
    // -----------------------
    float v = NAN;
    if (weightUnit.updated()) {
        v = weightUnit.weight() / 1000.0f;   // grams → kg (raw)
    }

    // -----------------------
    // 2) Smooth reading
    // -----------------------
    if (!isnan(v)) {
        if (isnan(nodeRawSmoothed))
            nodeRawSmoothed = v;
        else
            nodeRawSmoothed = ALPHA * v + (1 - ALPHA) * nodeRawSmoothed;
    }

    // -----------------------
    // 3) Send on button B
    // -----------------------
    if (M5.BtnB.wasReleased()) {

        if (!isnan(nodeRawSmoothed)) {
            float calKg = cal.apply(nodeRawSmoothed);
            nodeSendWeight(calKg);

            lastSend = millis();
            lastSent = calKg;
        }

        ledcWriteTone(0, 2000);
        delay(80);
        ledcWriteTone(0, 0);
    }

    // -----------------------
    // 4) Send periodically if changed
    // -----------------------
    if (millis() - lastSend >= SEND_MS) {

        if (!isnan(nodeRawSmoothed)) {
            float calKg = cal.apply(nodeRawSmoothed);

            if (isnan(lastSent) || fabs(calKg - lastSent) > SEND_EPS) {
                nodeSendWeight(calKg);

                lastSend = millis();
                lastSent = calKg;
            }
        }
    }

    // Optional: LCD display here
}

void loop() {

    // --------------------------------------------------------
    // ROLE: NODE → simple sensor loop
    // --------------------------------------------------------
    if (gRole == ROLE_NODE) {
        nodeLoop();
        delay(10);
        return;
    }

    // --------------------------------------------------------
    // ROLE: HUB
    // --------------------------------------------------------
    M5.update();
    server.handleClient();

    // --- Sync device ↔ web GUI ONLY when change comes from web ---
    if (webCornerSetupActive) {
        // Web GUI says: "Device MUST be in corner-select"
        if (hubMode != MODE_CORNER_SELECT) {
            hubMode = MODE_CORNER_SELECT;
            cs_firstDraw = true;
        }
    }
    // NOTE: DO NOT force hubMode back to MODE_MAIN if webCornerSetupActive is false.
    // The device must be allowed to enter/exit corner-select independently (long press A).

    const unsigned long now = millis();

    // --------------------------------------------------------
    // HUB BEACON (every 500 ms)
    // --------------------------------------------------------
    static unsigned long lastHubBeacon = 0;
    if (now - lastHubBeacon >= 500) {
        sendHubBeacon();
        lastHubBeacon = now;
    }

    // --------------------------------------------------------
    // BUTTON STATE TRACKERS
    // --------------------------------------------------------
    static unsigned long aPressMs = 0;
    static bool aLongDone = false;

    static unsigned long bPressMs = 0;
    static bool bLongDone = false;

    // -----------------------------
    // BUTTON A PRESS START
    // -----------------------------
    if (M5.BtnA.wasPressed()) {
        aPressMs = now;
        aLongDone = false;
    }

    // -----------------------------
    // BUTTON A LONG PRESS
    // -----------------------------
    if (M5.BtnA.isPressed() && !aLongDone) {
        if (now - aPressMs > LONGPRESS_MS) {

            if (hubMode == MODE_MAIN) {
                // ENTER corner select
                hubMode = MODE_CORNER_SELECT;
                webCornerSetupActive = true;

                prefs.begin(PREF_NS_UI, false);
                prefs.putBool(KEY_CS, true);
                prefs.end();

                cs_firstDraw = true;
            }
            else if (hubMode == MODE_CORNER_SELECT) {
                // EXIT corner select
                hubMode = MODE_MAIN;
                webCornerSetupActive = false;

                prefs.begin(PREF_NS_UI, false);
                prefs.putBool(KEY_CS, false);
                prefs.end();

                assigned_firstDraw = true;
            }

            aLongDone = true;
        }
    }

    // -----------------------------
    // BUTTON A SHORT PRESS
    // -----------------------------
    if (M5.BtnA.wasReleased() && !aLongDone) {

        if (hubMode == MODE_MAIN) {
            uiPage = (uiPage + 1) % 3;
            assigned_firstDraw = true;
            cs_firstDraw = true;
            diag_firstDraw = true;
        }
        else if (hubMode == MODE_CORNER_SELECT) {
            cornerSelection = (cornerSelection + 1) & 3;
            cs_firstDraw = true;
        }
    }

    // -----------------------------
    // BUTTON B PRESS START
    // -----------------------------
    if (M5.BtnB.wasPressed()) {
        bPressMs = now;
        bLongDone = false;
    }

    // -----------------------------
    // BUTTON B LONG PRESS (DIAG)
    // -----------------------------
    if (M5.BtnB.isPressed() && !bLongDone) {
        if (now - bPressMs > LONGPRESS_MS) {

            if (hubMode == MODE_MAIN) {
                hubMode = MODE_DIAG;
                diag_firstDraw = true;
            }
            else if (hubMode == MODE_DIAG) {
                hubMode = MODE_MAIN;
                assigned_firstDraw = true;
            }

            bLongDone = true;
        }
    }

    // -----------------------------
    // BUTTON B SHORT PRESS (UNIFIED)
    // -----------------------------
    if (M5.BtnB.wasReleased() && !bLongDone) {

        // =========================================
        // CORNER SELECT MODE (Identify + Assign)
        // =========================================
        if (hubMode == MODE_CORNER_SELECT) {

            // ---------------------------------------------------
            // A) IDENTIFY ACTIVE → confirm for hub OR last ESP-NOW node
            // ---------------------------------------------------
            if (identifyTarget >= 0 || identPending) {

                int idx = identifyTarget;
                if (idx < 0 && pendingIdentifyIndex >= 0) {
                    idx = pendingIdentifyIndex;
                }

                if (idx >= 0 && idx < 4) {
                    uint8_t chosenMac[6];
                    bool fromNode = false;

                    // If we've seen a node recently, prefer that MAC
                    if (lastEspNowTs > 0 && (now - lastEspNowTs) <= RECENT_MAC_WINDOW_MS) {
                        memcpy(chosenMac, lastEspNowMac, 6);
                        fromNode = true;
                    } else {
                        // Otherwise, treat this as hub identify → use hub's MAC
                        esp_read_mac(chosenMac, ESP_MAC_WIFI_STA);
                        fromNode = false;
                    }

                    // Apply mapping
                    clearMacFromOtherCorners(chosenMac);
                    memcpy(cornerMacs[idx], chosenMac, 6);
                    cornerAssigned[idx] = true;

                    saveMap();
                    mapVersion++;

                    // For web popup: remember which MAC was used
                    char macStr[32];
                    sprintf(macStr, "%02X:%02X:%02X:%02X:%02X:%02X",
                            chosenMac[0], chosenMac[1], chosenMac[2],
                            chosenMac[3], chosenMac[4], chosenMac[5]);
                    pendingMac           = macStr;
                    pendingIdentifyIndex = idx;
                    identPending         = false; // mapping already applied

                    Serial.printf("B-press Identify confirm: %s for corner %d (%s)\n",
                                  macStr, idx, fromNode ? "node" : "hub");
                }

                // Clear identify state
                identifyTarget = -1;
                discoveryMode  = false;

                hubMode = MODE_MAIN;
                webCornerSetupActive = false;

                cs_firstDraw       = true;
                assigned_firstDraw = true;
                drawMainLCD();
                beep();
                return;
            }

            // ---------------------------------------------------
            // B) NO IDENTIFY ACTIVE → assign hub to selected corner
            // ---------------------------------------------------
            assignCornerMacFromLocal(cornerSelection);
            saveMap();
            mapVersion++;

            hubMode = MODE_MAIN;
            webCornerSetupActive = false;

            cs_firstDraw       = true;
            assigned_firstDraw = true;
            drawMainLCD();
            beep();
            return;
        }

        // =========================================
// MAIN SCREEN → TARE (LOCAL + NODE SUPPORT)
// =========================================
if (hubMode == MODE_MAIN) {

    int mc = getAssignedCorner();

    if (mc >= 0) {
        // ------------------------------
        // TARE REMOTE NODE (if present)
        // ------------------------------
        if (cornerAssigned[mc]) {

            // Check if this MAC belongs to hub or node
            uint8_t hubmac[6];
            esp_read_mac(hubmac, ESP_MAC_WIFI_STA);

            if (memcmp(cornerMacs[mc], hubmac, 6) != 0) {
                // ---- Remote node: send remote zero ----
                uint8_t cmd = 'Z';
                esp_now_send(cornerMacs[mc], &cmd, 1);
                Serial.printf("[TARE] Sent remote zero to corner %d\n", mc);
            }
        }

        // ------------------------------
        // TARE HUB LOCAL VALUE
        // ------------------------------
        globalTare[mc] = cornerWeights[mc];
        Serial.printf("[TARE] Local hub tare applied on corner %d\n", mc);
    }
    else {
        // Hub unassigned → local tare only
        float h = hubCalibratedKg();
        if (!isnan(h)) {
            globalTare[0] = h;    // or keep a dedicated var if desired
            Serial.println("[TARE] Hub unassigned → local tare only");
        }
    }

    beep();
    return;
}
  

    }

    // --------------------------------------------------------
    // READ HUB LOAD CELL
    // --------------------------------------------------------
    Units.update();
    float v = NAN;

    if (weightUnit.updated()) {
        v = weightUnit.weight() / 1000.0f;  // grams → kg
    }

    if (!isnan(v)) {
        if (isnan(hubSmoothed))
            hubSmoothed = v;
        else
            hubSmoothed = ALPHA * v + (1 - ALPHA) * hubSmoothed;
    }

    // Store hub reading into mapped corner
    int hubCorner = getAssignedCorner();
    if (hubCorner >= 0) {
        cornerWeights[hubCorner] = hubCalibratedKg();
    }

    // --------------------------------------------------------
    // WEIGHT-BASED IDENTIFY
    // --------------------------------------------------------
    if (identifyTarget >= 0 && !isnan(hubSmoothed)) {

        if (hubSmoothed > 3.0f) {

            int idx = identifyTarget;

            assignCornerMacFromLocal(idx);
            saveMap();
            mapVersion++;

            uint8_t hubmac[6];
            esp_read_mac(hubmac, ESP_MAC_WIFI_STA);

            char macStr[32];
            sprintf(macStr, "%02X:%02X:%02X:%02X:%02X:%02X",
                hubmac[0], hubmac[1], hubmac[2],
                hubmac[3], hubmac[4], hubmac[5]);

            pendingMac           = macStr;
            pendingIdentifyIndex = idx;
            identPending         = true;

            identifyTarget = -1;
            discoveryMode  = false;

            cs_firstDraw       = true;
            assigned_firstDraw = true;

            hubMode = MODE_MAIN;
            drawMainLCD();
            beep();
            return;
        }
    }

    // --------------------------------------------------------
    // SCREEN REFRESH
    // --------------------------------------------------------
    static unsigned long lastUpdate = 0;

    if (now - lastUpdate >= REFRESH_MS) {

        switch (hubMode) {
            case MODE_DIAG:          drawDiagLCD();            break;
            case MODE_CORNER_SELECT: drawCornerSelectScreen(); break;
            default:                 drawMainLCD();            break;
        }

        lastUpdate = now;
    }

    delay(10);
}


// --------------------------------------------
// Global function definition (correct placement)
// --------------------------------------------
void nodeSendWeight(float kg) {
    struct __attribute__((packed)) {
        uint8_t t;
        float   w;
    } pkt;

    pkt.t = 'W';
    pkt.w = kg;

    if (!roleDetectionActive)
        esp_now_send(nullptr, (uint8_t*)&pkt, sizeof(pkt));
}
