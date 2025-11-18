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

#undef min
#undef max

#include <M5Unified.h>
#include <M5UnitUnifiedWEIGHT.h>
#include "esp_wifi.h"
#include "esp_system.h"
#include <WiFi.h>
#include <esp_now.h>
#include <WebServer.h>
#include <Preferences.h>
#include <math.h>
#include <vector>

m5::unit::UnitWeightI2C scale;
Preferences prefs;
WebServer server(80);

#define DEFAULT_CHANNEL 6
#define ALPHA 0.2f
#define REFRESH_MS 500

// Buzzer pin (G2 on StickC Plus) -> GPIO 2
#define BUZZER_PIN 2

enum Corner { FL=0, FR=1, RL=2, RR=3 };
enum HubMode { MODE_MAIN, MODE_CORNER_SELECT, MODE_DIAG };
enum UnitMode { UNIT_KG = 0, UNIT_LB = 1 };

const float LB_FACTOR = 2.2046226218f;

// state
float cornerWeights[4] = {0,0,0,0};        // stored in kg internally (calibrated values)
bool cornerAssigned[4] = {false,false,false,false};
uint8_t cornerMacs[4][6] = {{0}};
float hubSmoothed = NAN;
float tareOffset = 0.0f;          // non-persistent
bool discoveryMode = false;
int identifyTarget = -1;
int pendingIdentifyIndex = -1;
bool identPending = false;
String pendingMac = "";
HubMode hubMode = MODE_MAIN;
int cornerSelection = 0;
bool diagMode = false;
bool tareAllowed = true;
const char* cornerNames[] = {"FL","FR","RL","RR"};
int uiPage = 0;   // 0 = Assigned corner weight, 1 = 4-corner weights, 2 = percentages
unsigned long cs_btnA_pressTime = 0;
bool cs_btnA_isPressed = false;

// transient structure used during Zero->Span flow
struct CalTransient {
  String mac; // sanitized uppercase without colons, e.g. "AABBCCDDEEFF"
  float zeroRaw;
  bool haveZero;
};
std::vector<CalTransient> calTransients;

int lastUiPage = -1;       // tracks page changes

// previous values for partial redraw, use small epsilon
const float WEIGHT_EPS = 0.05f;
float prevCornerWeights[4] = { -9999.f, -9999.f, -9999.f, -9999.f };
float prevFrontPct = -9999.f;
float prevRearPct  = -9999.f;
float prevCrossPct = -9999.f;
float prevAssigned = -9999.f;

// last seen esp-now sender
uint8_t lastEspNowMac[6] = {0};
unsigned long lastEspNowTs = 0;

// identify timing
unsigned long identifyStartMillis = 0;
const unsigned long IDENTIFY_TIMEOUT_MS = 10000;
const unsigned long RECENT_MAC_WINDOW_MS = 10000;

const char* PREF_NS_WIFI = "wifi";
const char* KEY_SSID = "ssid";
const char* KEY_PASS = "pass";

const char* PREF_NS_UI = "ui";
const char* KEY_UNIT = "unit"; // "kg" or "lb"

// unit selection state
UnitMode unitMode = UNIT_KG;

// map version for UI instant-update
volatile uint32_t mapVersion = 0;

// first-draw flags
bool cs_firstDraw = true;
bool diag_firstDraw = true;
bool assigned_firstDraw = true; // for assigned page when switching back

// forward declarations
String makeRootPage();
String makeSetupPage();
String makeWifiPage();
String makeCalPage();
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
void handleMode();
void handleWifiPage();
void handleSaveWifi();
void handleMapVersion();
void handleUnits();
void handleSetUnits();
void loadMap();
void loadWifiCredentials(String &outSsid, String &outPass);
void onEspNowRecv(const uint8_t *mac, const uint8_t *data, int len);
void drawMainLCD();
void drawDiagLCD();
void drawCornerSelectScreen();
void drawPageAssigned();
void drawPageCorners();
void drawPagePercentages();

// calibration endpoints forward
void handleCalZero();
void handleCalSpan();
void handleCalReset();
void handleCalGet();

// ---------------- Calibration helpers (MAC-based) ----------------

// Sanitize MAC string: remove separators and uppercase (AABBCCDDEEFF)
static String macSanitize(const String &mac) {
  String out;
  for (unsigned int i = 0; i < mac.length(); ++i) {
    char c = mac.charAt(i);
    if (c == ':' || c == '-' || c == ' ') continue;
    out += (char)toupper(c);
  }
  return out;
}
static String calKeySlope(const String &mac) { return String("cal_") + macSanitize(mac) + "_s"; }
static String calKeyInter(const String &mac) { return String("cal_") + macSanitize(mac) + "_i"; }
static String calNodesKey() { return String("cal_nodes"); }

// Return true if calibration exists for this MAC (mac can be colon or sanitized)
bool hasCalibrationForMac(const String &mac) {
  prefs.begin("cal", true);
  float s = prefs.getFloat(calKeySlope(mac).c_str(), NAN);
  float it = prefs.getFloat(calKeyInter(mac).c_str(), NAN);
  prefs.end();
  return (!isnan(s) && !isnan(it));
}

// Load calibration for mac into slope/intercept (returns defaults if missing)
void loadCalibrationForMac(const String &mac, float &slope, float &intercept) {
  prefs.begin("cal", true);
  slope = prefs.getFloat(calKeySlope(mac).c_str(), NAN);
  intercept = prefs.getFloat(calKeyInter(mac).c_str(), NAN);
  prefs.end();
  if (isnan(slope) || isnan(intercept)) { slope = 1.0f; intercept = 0.0f; }
}

// Save calibration and add mac to cal_nodes CSV list (sanitized)
void saveCalibrationForMac(const String &mac, float slope, float intercept) {
  prefs.begin("cal", false);
  prefs.putFloat(calKeySlope(mac).c_str(), slope);
  prefs.putFloat(calKeyInter(mac).c_str(), intercept);
  String nodes = prefs.getString(calNodesKey().c_str(), "");
  String smac = macSanitize(mac);
  if (nodes.indexOf(smac) < 0) {
    if (nodes.length() > 0) nodes += ",";
    nodes += smac;
    prefs.putString(calNodesKey().c_str(), nodes);
  }
  prefs.end();
}

// Remove calibration for a MAC (and remove it from cal_nodes)
void removeCalibrationForMac(const String &mac) {
  prefs.begin("cal", false);
  prefs.remove(calKeySlope(mac).c_str());
  prefs.remove(calKeyInter(mac).c_str());
  String nodes = prefs.getString(calNodesKey().c_str(), "");
  String smac = macSanitize(mac);
  std::vector<String> parts;
  int start = 0;
  while (start < (int)nodes.length()) {
    int comma = nodes.indexOf(',', start);
    if (comma < 0) comma = nodes.length();
    String p = nodes.substring(start, comma);
    if (p != smac && p.length() > 0) parts.push_back(p);
    start = comma + 1;
  }
  String newnodes;
  for (size_t i = 0; i < parts.size(); ++i) {
    if (i) newnodes += ",";
    newnodes += parts[i];
  }
  prefs.putString(calNodesKey().c_str(), newnodes);
  prefs.end();
}

// Return list of sanitized MACs from cal_nodes
std::vector<String> listCalibratedNodes() {
  prefs.begin("cal", true);
  String nodes = prefs.getString(calNodesKey().c_str(), "");
  prefs.end();
  std::vector<String> out;
  int start = 0;
  while (start < (int)nodes.length()) {
    int comma = nodes.indexOf(',', start);
    if (comma < 0) comma = nodes.length();
    String p = nodes.substring(start, comma);
    if (p.length() > 0) out.push_back(p);
    start = comma + 1;
  }
  return out;
}

// Convert mac bytes to "AA:BB:CC:DD:EE:FF"
String macToString(const uint8_t mac[6]) {
  char buf[32];
  sprintf(buf, "%02X:%02X:%02X:%02X:%02X:%02X",
          mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  return String(buf);
}

// Convert mac bytes to sanitized string "AABBCCDDEEFF"
String macToSanitized(const uint8_t mac[6]) {
  String s;
  for (int i = 0; i < 6; ++i) {
    char b[3];
    sprintf(b, "%02X", mac[i]);
    s += String(b);
  }
  return s;
}

// Apply stored calibration for a mac to a raw kg value
float applyCalibrationForMac(const String &mac, float rawKg) {
  float s=1.0f, it=0.0f;
  loadCalibrationForMac(mac, s, it);
  return s * rawKg + it;
}

// ---------------- helpers ----------------

bool parseMacStringToBytes(const String &macStr, uint8_t out[6]) {
  int a,b,c,d,e,f;
  if (sscanf(macStr.c_str(), "%02X:%02X:%02X:%02X:%02X:%02X", &a,&b,&c,&d,&e,&f) == 6) {
    out[0] = (uint8_t)a; out[1] = (uint8_t)b; out[2] = (uint8_t)c;
    out[3] = (uint8_t)d; out[4] = (uint8_t)e; out[5] = (uint8_t)f;
    return true;
  }
  return false;
}

// Remove identical MAC from any other corner so a MAC only belongs to one corner at a time
void clearMacFromOtherCorners(const uint8_t mac[6]) {
  for (int i=0;i<4;i++) {
    if (memcmp(cornerMacs[i], mac, 6) == 0) {
      // clear it
      for (int b=0;b<6;b++) cornerMacs[i][b] = 0x00;
      cornerAssigned[i] = false;
      // persist change
      prefs.begin("map", false);
      prefs.putBytes(("mac"+String(i)).c_str(), cornerMacs[i], 6);
      prefs.end();
    }
  }
}

// short beep using LEDC tone on buzzer pin
void beep() {
  const int channel = 0;
  const int freq = 3000;     // tone frequency
  const int duty = 220;      // 0–255 (≈80% volume). Increase for louder.

  ledcWriteTone(channel, freq);
  ledcWrite(channel, duty);
  delay(120);
  ledcWriteTone(channel, 0);
}

// assign a MAC string like "AA:BB:CC:DD:EE:FF" to corner idx; increments mapVersion
void assignCornerMacFromString(int idx, const String &macStr) {
  uint8_t mac[6];
  if (!parseMacStringToBytes(macStr, mac)) return;
  // ensure uniqueness: remove this mac from any other corners
  clearMacFromOtherCorners(mac);
  for (int i=0;i<6;i++) cornerMacs[idx][i] = mac[i];
  cornerAssigned[idx] = true;
  prefs.begin("map", false);
  prefs.putBytes(("mac"+String(idx)).c_str(), cornerMacs[idx], 6);
  prefs.end();
  mapVersion++;
  // audio feedback
  beep();
}

// assign the HUB's own MAC to a corner (ensuring it's removed from other corners first)
void assignCornerMacFromLocal(int idx) {
  uint8_t baseMac[6];
  esp_read_mac(baseMac, ESP_MAC_WIFI_STA);
  clearMacFromOtherCorners(baseMac);
  for (int i=0;i<6;i++) cornerMacs[idx][i] = baseMac[i];
  cornerAssigned[idx] = true;
  prefs.begin("map", false);
  prefs.putBytes(("mac"+String(idx)).c_str(), cornerMacs[idx], 6);
  prefs.end();
  mapVersion++;
  // audio feedback
  beep();
}

// Prefer corner that matches HUB MAC (so Local->corner maps correctly after assign local)
int getAssignedCorner() {
    uint8_t baseMac[6];
    esp_read_mac(baseMac, ESP_MAC_WIFI_STA);

    // check for corner that equals hub MAC
    for (int i = 0; i < 4; i++) {
        if (memcmp(cornerMacs[i], baseMac, 6) == 0) return i;
    }
    // fallback: return first non-zero assigned corner
    for (int i = 0; i < 4; i++) {
        bool allZero = true;
        for (int b = 0; b < 6; b++) {
            if (cornerMacs[i][b] != 0x00) { allZero = false; break; }
        }
        if (!allZero) return i;
    }
    return -1; // no assigned corner
}

// Convert internal kg to displayed unit
float toDisplayWeight(float kg) {
    if (unitMode == UNIT_KG) return kg;
    return kg * LB_FACTOR;
}

const char* unitLabel() {
    return (unitMode == UNIT_KG) ? "kg" : "lb";
}

// getCalibratedKg - wrapper (cornerWeights[] already holds calibrated kg values)
float getCalibratedKg(int idx) {
    return cornerWeights[idx];
}

// ---------------- Web pages ----------------

String makeRootPage() {
  // Note: JS will query /units on load to set UI state correctly
  String p = R"rawliteral(
  <!doctype html><html><head><meta charset='utf-8'><title>Race Scales Hub</title>
  <style>body{font-family:sans-serif;background:#111;color:#eee;text-align:center}table{margin:auto;border-collapse:collapse}td,th{padding:6px 12px;border:1px solid #333}a{color:#6cf}button{padding:6px 8px;margin-left:8px}</style>
  <script>
    async function refresh(){ const r=await fetch('/data'); const j=await r.json();
      document.getElementById('fl').innerText=j.fl.toFixed(1);
      document.getElementById('fr').innerText=j.fr.toFixed(1);
      document.getElementById('rl').innerText=j.rl.toFixed(1);
      document.getElementById('rr').innerText=j.rr.toFixed(1);
      document.getElementById('total').innerText=j.total.toFixed(1);
      document.getElementById('front').innerText=j.front.toFixed(1)+'%';
      document.getElementById('rear').innerText=j.rear.toFixed(1)+'%';
      document.getElementById('cross').innerText=j.cross.toFixed(1)+'%';
      document.getElementById('unitLabel').innerText = j.unit_label;
      document.getElementById('unitLabelSuffix').innerText = j.unit_label;
    }
    async function checkMode(){
      try {
        const r = await fetch('/mode');
        if (!r.ok) return;
        const j = await r.json();
        if (j.mode === 'setup') {
          if (location.pathname !== '/setup') location.href = '/setup';
        } else {
          if (location.pathname === '/setup') location.href = '/';
        }
      } catch(e){ /* ignore */ }
    }
    async function loadUnits(){
      try {
        const r = await fetch('/units');
        if (!r.ok) return;
        const j = await r.json();
        document.getElementById('unitLabel').innerText = j.unit;
        const btn = document.getElementById('toggleUnit');
        btn.innerText = (j.unit === 'kg') ? 'Switch to lb' : 'Switch to kg';
      } catch(e){}
    }
    async function toggleUnit(){
      try {
        const current = document.getElementById('unitLabel').innerText || 'kg';
        const target = (current === 'kg') ? 'lb' : 'kg';
        await fetch('/set_units?u=' + target);
        await loadUnits();
        await refresh();
      } catch(e){}
    }
    setInterval(refresh,1000);
    setInterval(checkMode, 500);
    window.onload=function(){ refresh(); checkMode(); loadUnits(); };
  </script></head><body>
  <h1>Race Scales Hub</h1>
  <p>
    <a href='/setup'>Corner Setup</a> |
    <a href='/cal'>Calibration</a> |
    <a href='/wifi'>Wi-Fi</a>
     <span style="margin-left:12px">Unit: <strong id="unitLabel">kg</strong></span>
     <button id="toggleUnit" onclick="toggleUnit()">Switch to lb</button>
  </p>
  <table><tr><th></th><th>Left</th><th>Right</th></tr>
  <tr><th>Front</th><td id='fl'>0.0</td><td id='fr'>0.0</td></tr>
  <tr><th>Rear</th><td id='rl'>0.0</td><td id='rr'>0.0</td></tr>
  </table>
  <p>Total: <span id='total'>0.0</span> <span id='unitLabelSuffix'>kg</span></p>
  <p>Front: <span id='front'>0</span> | Rear: <span id='rear'>0</span> | Cross: <span id='cross'>0</span></p>
  </body></html>
  )rawliteral";
  return p;
}

String makeSetupPage() {
  String p = R"rawliteral(
  <!doctype html><html><head><meta charset='utf-8'><title>Corner Setup</title>
  <style>body{font-family:sans-serif;background:#111;color:#fff;text-align:center}button{margin:3px;padding:4px 8px}a{color:#6cf}</style>
  <script>
  async function list(){
    const r = await fetch('/map');
    if (!r.ok) return;
    const j = await r.json();
    let html='<table style="margin:auto"><tr><th>Corner</th><th>MAC</th><th>Action</th></tr>';
    const names=['FL','FR','RL','RR'];
    for(let i=0;i<4;i++){
      html+='<tr><td>'+names[i]+'</td><td>'+(j[i]||'---')+'</td>';
      html+='<td><button onclick="startIdentify('+i+')">Identify</button></td></tr>';
    }
    html+='</table>';
    document.getElementById('map').innerHTML = html;
  }

  async function startIdentify(idx){
    let r = await fetch('/identify_start?c='+idx);
    let res = await r.text();
    if (!res.startsWith('OK')) { alert('Identify start failed: ' + res); return; }
    alert('Identify started for ' + ['FL','FR','RL','RR'][idx] + '. Now step on the corner scale or press identify on the node.');
    let attempts = 0;
    while (attempts < 25) {
      await new Promise(r => setTimeout(r, 500));
      let s = await fetch('/identify_status');
      let t = await s.text();
      if (t === 'WAIT') { attempts++; continue; }
      if (t.startsWith('ERR')) { alert('Identify error: ' + t); break; }
      // assign returned MAC
      await fetch('/assign?c=' + idx + '&m=' + encodeURIComponent(t));
      alert('Assigned MAC ' + t + ' to ' + ['FL','FR','RL','RR'][idx]);
      break;
    }
    if (attempts >= 25) alert('Identify timed out.');
  }

  // AUTO-REFRESH MAP TABLE EVERY SECOND
  setInterval(list, 1000);

  // Listen for immediate map_version changes and refresh immediately
  let lastMapVer = null;
  async function pollMapVer(){
    try {
      const r = await fetch('/map_version');
      if (!r.ok) return;
      const j = await r.json();
      if (lastMapVer === null) lastMapVer = j.v;
      else if (j.v !== lastMapVer) {
        lastMapVer = j.v;
        list(); // immediate refresh on change
      }
    } catch(e){}
  }
  setInterval(pollMapVer, 400);

  window.onload = list;
</script></head><body>
  <h1>Corner Setup</h1>
  <div id='map'></div>
  <p><a href='/'>Back</a></p>
  </body></html>
  )rawliteral";
  return p;
}

String makeCalPage() {
  String p = R"rawliteral(
  <!doctype html>
  <html>
  <head>
    <meta charset='utf-8'>
    <title>Calibration</title>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <style>
      body { font-family: system-ui, -apple-system, Roboto, sans-serif; background:#111; color:#fff; text-align:center; margin:0; padding:12px; }
      .wrap { max-width:900px; margin:0 auto; }
      h1 { margin:6px 0 12px; font-size:20px; }
      table { width:100%; border-collapse:collapse; margin:10px 0; }
      th, td { padding:8px 6px; border:1px solid #333; font-size:14px; }
      th { background:#1a1a1a; text-align:left; }
      input[type=text] { padding:6px; width:70px; }
      button { padding:6px 8px; margin:2px; }
      .small { font-size:12px; color:#ccc; }
      .assigned { color:#6f6; font-weight:bold; }
      .unassigned { color:#f66; font-weight:bold; }
      .footer { margin-top:10px; }
      @media (min-width:600px) { th, td { font-size:15px; } }
    </style>
  </head>
  <body>
    <div class="wrap">
      <h1>Calibration (per-node)</h1>
      <div id="status" class="small">Loading...</div>
      <div id="caltable">...</div>
      <p class="footer"><a href="/">Back</a></p>
    </div>

  <script>
  async function loadCal() {
    document.getElementById('status').innerText = 'Loading...';
    try {
      const r = await fetch('/cal_get');
      if (!r.ok) { document.getElementById('status').innerText = 'Failed to load'; return; }
      const arr = await r.json();
      if (!Array.isArray(arr) || arr.length === 0) {
        document.getElementById('caltable').innerHTML = '<p class=\"small\">No calibrated nodes yet. Step on each node or wait for data to appear.</p>';
        document.getElementById('status').innerText = '';
        return;
      }

      let html = '<table><thead><tr><th>MAC</th><th>Assigned</th><th>Slope</th><th>Intercept</th><th>Span (kg)</th><th>Actions</th></tr></thead><tbody>';
      for (let i=0;i<arr.length;i++) {
        const node = arr[i];
        const mac = node.mac;
        const san = node.san || mac.replace(/[:\-]/g,'').toUpperCase();
        const assigned = node.assigned || 'UNASSIGNED';
        html += '<tr>';
        html += '<td>' + mac + '</td>';
        html += '<td>' + (assigned === 'UNASSIGNED' ? '<span class=\"unassigned\">UNASSIGNED</span>' : '<span class=\"assigned\">' + assigned + '</span>') + '</td>';
        html += '<td id=\"s_' + san + '\">' + Number(node.s).toFixed(6) + '</td>';
        html += '<td id=\"i_' + san + '\">' + Number(node.i).toFixed(6) + '</td>';
        html += '<td><input id=\"w_' + san + '\" placeholder=\"kg\" type=\"text\"></td>';
        html += '<td>';
        html += '<button onclick=\"doZero(\\'' + mac + '\\',\\'' + san + '\\')\">Zero</button>';
        html += '<button onclick=\"doSpan(\\'' + mac + '\\',\\'' + san + '\\')\">Span</button>';
        html += '<button onclick=\"doReset(\\'' + mac + '\\',\\'' + san + '\\')\">Reset</button>';
        html += '</td>';
        html += '</tr>';
      }
      html += '</tbody></table>';
      document.getElementById('caltable').innerHTML = html;
      document.getElementById('status').innerText = '';
    } catch (e) {
      document.getElementById('status').innerText = 'Error: ' + e.message;
    }
  }

  async function doZero(mac, san) {
    if (!confirm('Capture zero for ' + mac + '? Ensure the node is unloaded then press OK.')) return;
    document.getElementById('status').innerText = 'Capturing zero...';
    const r = await fetch('/cal_zero?mac=' + encodeURIComponent(mac));
    const t = await r.text();
    alert(t);
    await loadCal();
  }

  async function doSpan(mac, san) {
    const el = document.getElementById('w_' + san);
    const w = el ? el.value.trim() : '';
    if (!w) { alert('Enter span known mass in kg'); return; }
    if (isNaN(Number(w))) { alert('Span must be a number (kg)'); return; }
    document.getElementById('status').innerText = 'Applying span...';
    const r = await fetch('/cal_span?mac=' + encodeURIComponent(mac) + '&w=' + encodeURIComponent(w));
    const t = await r.text();
    alert(t);
    await loadCal();
  }

  async function doReset(mac, san) {
    if (!confirm('Reset calibration for ' + mac + '?')) return;
    document.getElementById('status').innerText = 'Resetting...';
    const r = await fetch('/cal_reset?mac=' + encodeURIComponent(mac));
    const t = await r.text();
    alert(t);
    await loadCal();
  }

  // refresh periodically so new nodes appear when they send data
  setInterval(loadCal, 2000);
  window.addEventListener('load', loadCal);
  </script>
  </body>
  </html>
  )rawliteral";
  return p;
}

String makeWifiPage() {
  String p = R"rawliteral(
  <!doctype html><html><head><meta charset='utf-8'><title>Wi-Fi Setup</title></head><body style='background:#111;color:#fff;font-family:sans-serif;text-align:center'>
  <h1>Wi-Fi Setup</h1>
  <form action='/savewifi' method='post'>
    <p>SSID: <input name='ssid' /></p>
    <p>Password: <input name='pass' type='password' /></p>
    <p><input type='submit' value='Save and Connect' /></p>
  </form>
  <p><a href='/'>Back</a></p>
  </body></html>
  )rawliteral";
  return p;
}

// ---------------- Web handlers ----------------

void handleRoot() { server.send(200, "text/html", makeRootPage()); }

void handleMode() {
  String m = "main";
  if (hubMode == MODE_CORNER_SELECT) m = "setup";
  else if (hubMode == MODE_DIAG) m = "diag";
  String out = "{\"mode\":\"" + m + "\"}";
  server.send(200, "application/json", out);
}

void handleData() {
  // Use calibrated cornerWeights[] (we apply calibration on receive)
  float fl_kg = getCalibratedKg(0);
  float fr_kg = getCalibratedKg(1);
  float rl_kg = getCalibratedKg(2);
  float rr_kg = getCalibratedKg(3);

  float totalKg = fl_kg + fr_kg + rl_kg + rr_kg;

  float frontPct = (totalKg > 0.001f) ? ((fl_kg + fr_kg) / totalKg * 100.0f) : 0.0f;
  float rearPct  = (totalKg > 0.001f) ? ((rl_kg + rr_kg) / totalKg * 100.0f) : 0.0f;
  float crossPct = (totalKg > 0.001f) ? ((fl_kg + rr_kg) / totalKg * 100.0f) : 0.0f;

  float out_fl    = toDisplayWeight(fl_kg);
  float out_fr    = toDisplayWeight(fr_kg);
  float out_rl    = toDisplayWeight(rl_kg);
  float out_rr    = toDisplayWeight(rr_kg);
  float out_total = toDisplayWeight(totalKg);

  String json = "{";
  json += "\"fl\":" + String(out_fl,1) + ",";
  json += "\"fr\":" + String(out_fr,1) + ",";
  json += "\"rl\":" + String(out_rl,1) + ",";
  json += "\"rr\":" + String(out_rr,1) + ",";
  json += "\"total\":" + String(out_total,1) + ",";
  json += "\"front\":" + String(frontPct,1) + ",";
  json += "\"rear\":" + String(rearPct,1) + ",";
  json += "\"cross\":" + String(crossPct,1) + ",";
  json += "\"unit_label\":\"" + String(unitLabel()) + "\"";
  json += "}";

  server.send(200, "application/json", json);
}

void handleStart(){ discoveryMode=true; server.send(200,"text/plain","ok"); }
void handleStop(){ discoveryMode=false; server.send(200,"text/plain","ok"); }

// include pending captured MAC for UI (so web shows the pending MAC until confirmed)
void handleMap() {
  String out = "[";
  for (int i=0;i<4;i++) {
    bool allZero = true;
    for (int b=0;b<6;b++) {
      if (cornerMacs[i][b] != 0x00) { allZero = false; break; }
    }
    if (!allZero) {
      char buf[32];
      sprintf(buf, "%02X:%02X:%02X:%02X:%02X:%02X",
              cornerMacs[i][0],cornerMacs[i][1],cornerMacs[i][2],
              cornerMacs[i][3],cornerMacs[i][4],cornerMacs[i][5]);
      out += String("\"") + String(buf) + String("\"");
    } else {
      // show pending captured MAC if it's for this corner
      if (identPending && pendingIdentifyIndex == i && pendingMac.length() > 0) {
        out += String("\"") + pendingMac + String("\"");
      } else {
        out += "null";
      }
    }
    if (i<3) out += ",";
  }
  out += "]";
  server.send(200, "application/json", out);
}

void handleMapVersion() {
  String out = "{\"v\":" + String((unsigned long)mapVersion) + "}";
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

void handleCalZero() {
  if (!server.hasArg("mac")) { server.send(400,"text/plain","ERR:missing mac"); return; }
  String macParam = normalizeMacParam(server.arg("mac"));
  if (macParam.length() < 12) { server.send(400,"text/plain","ERR:bad mac"); return; }

  // Try to find a reading for this mac (search assigned corners)
  float lastReading = NAN;
  for (int i=0;i<4;i++) {
    char buf[32];
    sprintf(buf, "%02X:%02X:%02X:%02X:%02X:%02X",
            cornerMacs[i][0],cornerMacs[i][1],cornerMacs[i][2],
            cornerMacs[i][3],cornerMacs[i][4],cornerMacs[i][5]);
    String cm = String(buf);
    if (cm.equalsIgnoreCase(macParam)) {
      lastReading = cornerWeights[i]; // note: cornerWeights[] are calibrated values; acceptable baseline
      break;
    }
  }

  if (isnan(lastReading)) {
    server.send(400,"text/plain","ERR:no-reading-for-mac");
    return;
  }

  String smac = macSanitize(macParam);
  // remove existing transient for this mac
  for (size_t i=0;i<calTransients.size();) {
    if (calTransients[i].mac == smac) calTransients.erase(calTransients.begin() + i);
    else ++i;
  }
  CalTransient t; t.mac = smac; t.zeroRaw = lastReading; t.haveZero = true;
  calTransients.push_back(t);

  server.send(200,"text/plain","OK:zero-captured");
}

void handleCalSpan() {
  if (!server.hasArg("mac") || !server.hasArg("w")) { server.send(400,"text/plain","ERR:missing"); return; }
  String macParam = normalizeMacParam(server.arg("mac"));
  float known = server.arg("w").toFloat();
  if (macParam.length() < 12) { server.send(400,"text/plain","ERR:bad mac"); return; }
  String smac = macSanitize(macParam);

  // find transient zero
  bool found = false;
  float zeroRaw = 0.0f;
  for (size_t i=0;i<calTransients.size();++i) {
    if (calTransients[i].mac == smac && calTransients[i].haveZero) {
      found = true;
      zeroRaw = calTransients[i].zeroRaw;
      calTransients.erase(calTransients.begin() + i);
      break;
    }
  }
  if (!found) { server.send(400,"text/plain","ERR:no-zero"); return; }

  // find current span reading (from assigned corner)
  float spanRaw = NAN;
  for (int i=0;i<4;i++) {
    char buf[32];
    sprintf(buf, "%02X:%02X:%02X:%02X:%02X:%02X",
            cornerMacs[i][0],cornerMacs[i][1],cornerMacs[i][2],
            cornerMacs[i][3],cornerMacs[i][4],cornerMacs[i][5]);
    String cm = String(buf);
    if (cm.equalsIgnoreCase(macParam)) {
      spanRaw = cornerWeights[i];
      break;
    }
  }
  if (isnan(spanRaw)) { server.send(400,"text/plain","ERR:no-reading-for-span"); return; }

  // convert known weight to kg if UI is lb
  float knownKg = (unitMode == UNIT_KG) ? known : (known / LB_FACTOR);

  if (fabs(spanRaw - zeroRaw) < 1e-6f) { server.send(400,"text/plain","ERR:bad-span-reading"); return; }

  float slope = knownKg / (spanRaw - zeroRaw);
  float intercept = -slope * zeroRaw;

  if (!isfinite(slope) || fabs(slope) > 10000.0f) { server.send(400,"text/plain","ERR:bad-slope"); return; }

  // convert sanitized back to colon form for storage keys
  String macSan = smac;
  char buf2[32];
  if (macSan.length() == 12) {
    sprintf(buf2, "%c%c:%c%c:%c%c:%c%c:%c%c:%c%c",
      macSan.charAt(0),macSan.charAt(1), macSan.charAt(2),macSan.charAt(3), macSan.charAt(4),macSan.charAt(5),
      macSan.charAt(6),macSan.charAt(7), macSan.charAt(8),macSan.charAt(9), macSan.charAt(10),macSan.charAt(11));
  } else strcpy(buf2, macParam.c_str());

  saveCalibrationForMac(String(buf2), slope, intercept);
  server.send(200,"text/plain","OK:calibrated");
}

void handleCalReset() {
  if (!server.hasArg("mac")) { server.send(400,"text/plain","ERR:missing mac"); return; }
  String macParam = normalizeMacParam(server.arg("mac"));
  if (macParam.length() < 12) { server.send(400,"text/plain","ERR:bad mac"); return; }

  removeCalibrationForMac(macParam);
  server.send(200,"text/plain","OK:reset");
}

void handleCalGet() {
  // Return JSON array: [{ mac:"AA:BB:...", san:"AABB...", s:..., i:..., assigned:"FL" }, ...]
  std::vector<String> nodes = listCalibratedNodes(); // sanitized list
  String out = "[";

  for (size_t i = 0; i < nodes.size(); ++i) {
    String san = nodes[i];
    char macBuf[32];
    if (san.length() == 12) {
      sprintf(macBuf, "%c%c:%c%c:%c%c:%c%c:%c%c:%c%c",
              san.charAt(0),san.charAt(1), san.charAt(2),san.charAt(3),
              san.charAt(4),san.charAt(5), san.charAt(6),san.charAt(7),
              san.charAt(8),san.charAt(9), san.charAt(10),san.charAt(11));
    } else {
      // fallback - shouldn't happen usually
      strncpy(macBuf, san.c_str(), sizeof(macBuf)); macBuf[sizeof(macBuf)-1]=0;
    }
    String macStr = String(macBuf);

    float s,i_val;
    loadCalibrationForMac(macStr, s, i_val);

    // determine assignment (FL/FR/RL/RR/UNASSIGNED)
    String assign = "UNASSIGNED";
    for (int j=0;j<4;j++) {
      char buf2[32];
      sprintf(buf2, "%02X:%02X:%02X:%02X:%02X:%02X",
              cornerMacs[j][0],cornerMacs[j][1],cornerMacs[j][2],
              cornerMacs[j][3],cornerMacs[j][4],cornerMacs[j][5]);
      if (String(buf2).equalsIgnoreCase(macStr)) {
        assign = String(cornerNames[j]);
        break;
      }
    }

    out += "{\"mac\":\"" + macStr + "\",";
    out += "\"san\":\"" + san + "\",";
    out += "\"s\":" + String(s,6) + ",";
    out += "\"i\":" + String(i_val,6) + ",";
    out += "\"assigned\":\"" + assign + "\"}";
    if (i + 1 < nodes.size()) out += ",";
  }

  out += "]";
  server.send(200, "application/json", out);
}

// ---------------- End calibration handlers ----------------

// Start identify (non-blocking)
void handleIdentifyStart() {
  if (!server.hasArg("c")) { server.send(400,"text/plain","ERR:missing corner"); return; }
  int idx = server.arg("c").toInt();
  if (idx < 0 || idx > 3) { server.send(400,"text/plain","ERR:bad corner"); return; }

  // only one identify at a time
  if (identifyTarget >= 0 || identPending) { server.send(409,"text/plain","ERR:busy"); return; }

  identifyTarget = idx;
  pendingIdentifyIndex = -1;
  identPending = false;
  pendingMac = "";
  identifyStartMillis = millis();
  discoveryMode = true;

  Serial.printf("Identify started for corner %d\n", idx);
  // show local identify message then draw corner select
  M5.Display.fillScreen(BLACK);
  M5.Display.setTextSize(2);
  M5.Display.setCursor(6,40);
  M5.Display.setTextColor(YELLOW);
  M5.Display.printf("Identifying %s...", cornerNames[idx]);
  delay(300);

  // request a full redraw of corner select UI
  cs_firstDraw = true;
  hubMode = MODE_CORNER_SELECT;
  drawCornerSelectScreen();

  server.send(200,"text/plain","OK:started");
}

void handleIdentifyStatus() {
  if (identPending && pendingMac.length() > 0) {
    server.send(200,"text/plain", pendingMac);
    return;
  }
  if (identifyTarget >= 0) {
    if (millis() - identifyStartMillis > IDENTIFY_TIMEOUT_MS) {
      identifyTarget = -1;
      identPending = false;
      pendingMac = "";
      pendingIdentifyIndex = -1;
      discoveryMode = false;
      M5.Display.fillScreen(BLACK);
      M5.Display.setCursor(6,40);
      M5.Display.setTextSize(2);
      M5.Display.setTextColor(RED);
      M5.Display.println("Identify timeout");
      delay(700);
      cs_firstDraw = true;
      drawCornerSelectScreen();
      server.send(200,"text/plain","ERR:timeout");
      return;
    }
    server.send(200,"text/plain","WAIT");
    return;
  }
  server.send(200,"text/plain","ERR:none");
}

void handleIdentifyCancel() {
  identifyTarget = -1;
  identPending = false;
  pendingMac = "";
  pendingIdentifyIndex = -1;
  discoveryMode = false;
  Serial.println("Identify cancelled");
  cs_firstDraw = true;
  server.send(200,"text/plain","OK:cancelled");
}

void handleIdentifyAcceptLocal() {
  if (millis() - lastEspNowTs <= RECENT_MAC_WINDOW_MS) {
    char macStr[32];
    sprintf(macStr, "%02X:%02X:%02X:%02X:%02X:%02X",
            lastEspNowMac[0], lastEspNowMac[1], lastEspNowMac[2],
            lastEspNowMac[3], lastEspNowMac[4], lastEspNowMac[5]);
    pendingMac = String(macStr);
    identPending = true;
    pendingIdentifyIndex = identifyTarget >= 0 ? identifyTarget : -1;
    identifyTarget = -1;
    discoveryMode = false;
    Serial.printf("Local accept set pending Mac: %s\n", pendingMac.c_str());
    M5.Display.fillScreen(BLACK);
    M5.Display.setTextSize(2);
    M5.Display.setCursor(6,40);
    M5.Display.setTextColor(GREEN);
    M5.Display.printf("Identified %s", pendingMac.c_str());
    delay(600);
    cs_firstDraw = true;
    drawCornerSelectScreen();
    server.send(200,"text/plain","OK:accepted");
  } else {
    server.send(400,"text/plain","ERR:no-recent-mac");
  }
}

void handleAssign() {
  if (!server.hasArg("c") || !server.hasArg("m")) { server.send(400,"text/plain","ERR:missing"); return; }
  int idx = server.arg("c").toInt();
  String macs = server.arg("m");
  int a,b,c,d,e,f;
  if (sscanf(macs.c_str(), "%02X:%02X:%02X:%02X:%02X:%02X", &a,&b,&c,&d,&e,&f) == 6) {
    // ensure uniqueness
    uint8_t mac[6] = {(uint8_t)a,(uint8_t)b,(uint8_t)c,(uint8_t)d,(uint8_t)e,(uint8_t)f};
    clearMacFromOtherCorners(mac);
    cornerMacs[idx][0]=a; cornerMacs[idx][1]=b; cornerMacs[idx][2]=c; cornerMacs[idx][3]=d; cornerMacs[idx][4]=e; cornerMacs[idx][5]=f;
    cornerAssigned[idx] = true;
    prefs.begin("map", false);
    prefs.putBytes(("mac"+String(idx)).c_str(), cornerMacs[idx], 6);
    prefs.end();
    if (identPending && pendingMac.equalsIgnoreCase(macs)) {
      identPending = false;
      pendingMac = "";
      pendingIdentifyIndex = -1;
    }
    mapVersion++;
    // beep to acknowledge assignment
    beep();
    Serial.printf("Assigned corner %d to MAC %s\n", idx, macs.c_str());
    cs_firstDraw = true; // refresh corner select screen
    assigned_firstDraw = true; // force assigned page refresh
    server.send(200,"text/plain","assigned");
  } else server.send(400,"text/plain","ERR:badmac");
}

void handleWifiPage() { server.send(200, "text/html", makeWifiPage()); }

void handleSaveWifi() {
  if (!server.hasArg("ssid") || !server.hasArg("pass")) { server.send(400,"text/plain","missing"); return; }
  String ssid = server.arg("ssid");
  String pass = server.arg("pass");
  prefs.begin(PREF_NS_WIFI, false);
  prefs.putString(KEY_SSID, ssid);
  prefs.putString(KEY_PASS, pass);
  prefs.end();
  server.send(200, "text/html", "<html><body><p>Saved. Attempting to connect...</p><p><a href='/'>Back</a></p></body></html>");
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
  if (!server.hasArg("u")) { server.send(400,"text/plain","ERR:missing"); return; }
  String u = server.arg("u");
  if (u.equalsIgnoreCase("kg")) {
    unitMode = UNIT_KG;
    prefs.begin(PREF_NS_UI, false);
    prefs.putString(KEY_UNIT, "kg");
    prefs.end();
    lastUiPage = -1;
    assigned_firstDraw = true;
    cs_firstDraw = true;
    server.send(200,"text/plain","OK:kg");
    return;
  } else if (u.equalsIgnoreCase("lb")) {
    unitMode = UNIT_LB;
    prefs.begin(PREF_NS_UI, false);
    prefs.putString(KEY_UNIT, "lb");
    prefs.end();
    lastUiPage = -1;
    assigned_firstDraw = true;
    cs_firstDraw = true;
    server.send(200,"text/plain","OK:lb");
    return;
  }
  server.send(400,"text/plain","ERR:badunit");
}

void loadMap() {
  prefs.begin("map", true);
  for (int i=0;i<4;i++) {
    size_t len = prefs.getBytesLength(("mac"+String(i)).c_str());
    if (len==6) {
      prefs.getBytes(("mac"+String(i)).c_str(), cornerMacs[i], 6);
      // mark assigned only if non-zero bytes read
      bool allZero = true;
      for (int b=0;b<6;b++) if (cornerMacs[i][b] != 0x00) { allZero = false; break; }
      cornerAssigned[i] = !allZero;
    } else {
      for (int b=0;b<6;b++) cornerMacs[i][b]=0;
      cornerAssigned[i]=false;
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

void onEspNowRecv(const uint8_t *mac, const uint8_t *data, int len) {
  if (len < 1) return;
  memcpy(lastEspNowMac, mac, 6);
  lastEspNowTs = millis();
  uint8_t t = data[0];

  // if identify active, capture first valid sender (I or W)
  if ((t == 'W' && len >= 1 + (int)sizeof(float)) || t == 'I') {
    if (identifyTarget >= 0 && !identPending) {
      char macStr[32];
      sprintf(macStr, "%02X:%02X:%02X:%02X:%02X:%02X",
              mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
      pendingMac = String(macStr);
      identPending = true;
      pendingIdentifyIndex = identifyTarget;
      identifyTarget = -1;
      discoveryMode = false;
      Serial.printf("onEspNowRecv captured identify packet: %s\n", macStr);
      cs_firstDraw = true;
      return;
    }
  }

  if (t == 'W' && len >= 1 + (int)sizeof(float)) {
    float w;
    memcpy(&w, data + 1, sizeof(float));

    // compute cal using MAC string and store calibrated kg
    String macStr = macToString(mac);
    float calibrated = applyCalibrationForMac(macStr, w);

    for (int i = 0; i < 4; i++) {
        if (cornerAssigned[i] && memcmp(cornerMacs[i], mac, 6) == 0) {
            cornerWeights[i] = calibrated;
            break;
        }
    }

    // Add mac to cal_nodes if not present (so it shows up on /cal)
    String smac = macToSanitized(mac);
    prefs.begin("cal", true);
    String nodes = prefs.getString(calNodesKey().c_str(), "");
    prefs.end();
    if (nodes.indexOf(smac) < 0) {
      prefs.begin("cal", false);
      if (nodes.length() > 0) nodes += ",";
      nodes += smac;
      prefs.putString(calNodesKey().c_str(), nodes);
      prefs.end();
    }
  }
}

// ---------------- display pages and drawing ----------------

void drawPageAssigned() {
    int mappedCorner = getAssignedCorner();
    // value (kg) used for comparisons and logic
    float valueKg = (mappedCorner >= 0)
        ? cornerWeights[mappedCorner]
        : (isnan(hubSmoothed) ? 0.0f : (hubSmoothed - tareOffset));

    // full redraw when switching to this page or requested
    if (uiPage != lastUiPage || assigned_firstDraw) {
        assigned_firstDraw = false;
        M5.Display.fillScreen(BLACK);
        M5.Display.setTextSize(3);
        M5.Display.setCursor(6, 6);
        M5.Display.setTextColor(WHITE);
        if (mappedCorner >= 0) {
            M5.Display.printf("%s:", cornerNames[mappedCorner]);
        } else {
            M5.Display.print("Local:");
        }
        // prepare number area (big)
        M5.Display.setTextSize(5);
        M5.Display.setCursor(50, 65);
        float displayed = toDisplayWeight(valueKg);
        M5.Display.printf("%.1f", displayed);
        M5.Display.print(" ");
        M5.Display.print(unitLabel());
        prevAssigned = valueKg;
        lastUiPage = uiPage;
        return;
    }

    // partial redraw: only update numeric if changed beyond EPS (compare kg)
    if (fabs(valueKg - prevAssigned) > WEIGHT_EPS) {
        // clear numeric area (approx position)
        M5.Display.fillRect(12, 50, 220, 60, BLACK);
        M5.Display.setTextSize(5);
        M5.Display.setCursor(12, 50);
        float displayed = toDisplayWeight(valueKg);
        M5.Display.printf("%.1f", displayed);
        M5.Display.print(" ");
        M5.Display.print(unitLabel());
        prevAssigned = valueKg;
    }
}

void drawPageCorners() {

    // Layout grid: two columns FL/FR on top row, RL/RR on bottom row
    const int colLabelX[2] = { 6,  130 };   // left and right label X
    const int colValueX[2] = { 36, 160 };  // left and right number X
    const int rowY[2] = { 44, 92 };       // Row Y for lines

    if (uiPage != lastUiPage) {
        M5.Display.fillScreen(BLACK);

        M5.Display.setTextSize(3);
        M5.Display.setCursor(6, 6);
        M5.Display.print("Corners:");

        M5.Display.setTextSize(2);

        // Row 0 labels: FL, FR
        M5.Display.setCursor(colLabelX[0], rowY[0]);
        M5.Display.print("FL:");
        M5.Display.setCursor(colLabelX[1], rowY[0]);
        M5.Display.print("FR:");

        // Row 1 labels: RL, RR
        M5.Display.setCursor(colLabelX[0], rowY[1]);
        M5.Display.print("RL:");
        M5.Display.setCursor(colLabelX[1], rowY[1]);
        M5.Display.print("RR:");

        // force redraw of values
        for (int i = 0; i < 4; i++) prevCornerWeights[i] = -9999.f;

        lastUiPage = uiPage;
    }

    // Value updates (FL & FR on row 0, RL & RR on row 1)
    for (int i = 0; i < 4; i++) {

        if (fabs(cornerWeights[i] - prevCornerWeights[i]) > WEIGHT_EPS) {

            int col = (i % 2);     // 0=left, 1=right
            int row = (i / 2);     // 0=top, 1=bottom

            // erase old value area
            M5.Display.fillRect(colValueX[col], rowY[row]-6, 90, 26, BLACK);

            // print new value in selected unit (value then optional unit omitted here for compact UI)
            M5.Display.setTextSize(2);
            M5.Display.setCursor(colValueX[col], rowY[row]);
            float displayed = toDisplayWeight(cornerWeights[i]);
            M5.Display.printf("%6.1f", displayed);

            prevCornerWeights[i] = cornerWeights[i];
        }
    }
}

void drawPagePercentages() {
    float totalKg = cornerWeights[0] + cornerWeights[1] + cornerWeights[2] + cornerWeights[3];
    float front = (totalKg > 0.001f) ? ((cornerWeights[0] + cornerWeights[1]) / totalKg * 100.0f) : 0.0f;
    float rear  = (totalKg > 0.001f) ? ((cornerWeights[2] + cornerWeights[3]) / totalKg * 100.0f) : 0.0f;
    float cross = (totalKg > 0.001f) ? ((cornerWeights[0] + cornerWeights[3]) / totalKg * 100.0f) : 0.0f;

    if (uiPage != lastUiPage) {
        M5.Display.fillScreen(BLACK);
        M5.Display.setTextSize(3);
        M5.Display.setCursor(6,6);
        M5.Display.print("Distribution:");
        M5.Display.setTextSize(2);
        M5.Display.setCursor(6, 40);  M5.Display.print("Front:");
        M5.Display.setCursor(6, 72);  M5.Display.print("Rear:");
        M5.Display.setCursor(6, 104); M5.Display.print("Cross:");
        // reset prevs
        prevFrontPct = prevRearPct = prevCrossPct = -9999.f;
        lastUiPage = uiPage;
    }

    const int x = 130;
    if (fabs(front - prevFrontPct) > 0.05f) {
        M5.Display.fillRect(x, 40-4, 80, 26, BLACK);
        M5.Display.setTextSize(2);
        M5.Display.setCursor(x, 40);
        M5.Display.printf("%.1f%%", front);
        prevFrontPct = front;
    }
    if (fabs(rear - prevRearPct) > 0.05f) {
        M5.Display.fillRect(x, 72-4, 80, 26, BLACK);
        M5.Display.setTextSize(2);
        M5.Display.setCursor(x, 72);
        M5.Display.printf("%.1f%%", rear);
        prevRearPct = rear;
    }
    if (fabs(cross - prevCrossPct) > 0.05f) {
        M5.Display.fillRect(x, 104-4, 80, 26, BLACK);
        M5.Display.setTextSize(2);
        M5.Display.setCursor(x, 104);
        M5.Display.printf("%.1f%%", cross);
        prevCrossPct = cross;
    }
}

void drawMainLCD() {
    switch (uiPage) {
        case 0: drawPageAssigned(); break;
        case 1: drawPageCorners(); break;
        case 2: drawPagePercentages(); break;
        default: drawPageAssigned(); break;
    }
}

void drawDiagLCD() {
    static float prevLocal = -9999;
    static int prevRSSI = 9999;
    static String prevIP = "";
    static float prevBattV = -9999;
    static int prevBattPct = -9999;

    float localKg = isnan(hubSmoothed) ? 0.0f : hubSmoothed;
    float dispWeight = toDisplayWeight(localKg);

    IPAddress ip = (WiFi.status() == WL_CONNECTED)
        ? WiFi.localIP()
        : WiFi.softAPIP();
    String ipStr = ip.toString();

    float v = M5.Power.getBatteryVoltage() / 1000.0f;
    int pct = constrain(map((int)(v * 1000), 3300, 4200, 0, 100), 0, 100);

    const int xLabel = 6;
    const int xValue = 70;
    const int line1 = 10;
    const int lineSpace = 26;
    const int valueHeight = 25;
    const int valueWidth  = 200;

    if (hubMode != MODE_DIAG || diag_firstDraw) {
        diag_firstDraw = false;

        M5.Display.fillScreen(BLACK);

        M5.Display.setTextSize(3);
        M5.Display.setCursor(xLabel, line1);
        M5.Display.setTextColor(WHITE);
        M5.Display.print("Diag");

        M5.Display.setTextSize(2);

        M5.Display.setCursor(xLabel, line1 + lineSpace);
        M5.Display.setTextColor(WHITE);
        M5.Display.print("Local:");

        M5.Display.setCursor(xLabel, line1 + lineSpace * 2);
        M5.Display.print("Ch/RSSI:");

        M5.Display.setCursor(xLabel, line1 + lineSpace * 3);
        M5.Display.print("IP:");

        M5.Display.setCursor(xLabel, line1 + lineSpace * 4);
        M5.Display.print("Batt:");

        prevLocal = prevRSSI = prevBattPct = -9999;
        prevIP = "";
    }

    if (fabs(localKg - prevLocal) > 0.02f) {
        M5.Display.fillRect(xValue, line1 + lineSpace - 2, valueWidth, valueHeight, BLACK);
        M5.Display.setCursor(xValue, line1 + lineSpace);
        M5.Display.setTextColor(WHITE);
        M5.Display.printf("%.2f", dispWeight);
        M5.Display.print(" ");
        M5.Display.print(unitLabel());
        prevLocal = localKg;
    }

    if (WiFi.RSSI() != prevRSSI) {
        M5.Display.fillRect(xValue, line1 + lineSpace * 2 - 2, valueWidth, valueHeight, BLACK);
        M5.Display.setCursor(xValue, line1 + lineSpace * 2);
        M5.Display.setTextColor(WHITE);
        M5.Display.printf("%d  %d", DEFAULT_CHANNEL, WiFi.RSSI());
        prevRSSI = WiFi.RSSI();
    }

    if (ipStr != prevIP) {
        M5.Display.fillRect(xValue, line1 + lineSpace * 3 - 2, valueWidth + 40, valueHeight, BLACK);
        M5.Display.setCursor(xValue, line1 + lineSpace * 3);
        M5.Display.setTextColor(WHITE);
        M5.Display.print(ipStr);
        prevIP = ipStr;
    }

    if (fabs(v - prevBattV) > 0.01f || pct != prevBattPct) {
        M5.Display.fillRect(xValue, line1 + lineSpace * 4 - 2, valueWidth + 40, valueHeight, BLACK);
        M5.Display.setCursor(xValue, line1 + lineSpace * 4);
        M5.Display.setTextColor(WHITE);
        M5.Display.printf("%.2fV (%d%%)", v, pct);
        prevBattV = v;
        prevBattPct = pct;
    }
}

void drawCornerSelectScreen() {
    static int prevSelection = -1;
    static bool prevAssigned[4] = {false, false, false, false};
    static bool prevPending[4] = {false, false, false, false};

    const int x = 10;
    const int baseY = 40;       // top of list (below heading)
    const int rowH = 20;        // height per line (font size 2)
    const int fullWidth = 240;

    if (hubMode != MODE_CORNER_SELECT || cs_firstDraw) {
        cs_firstDraw = false; // consume the full-draw request
        for (int i = 0; i < 4; ++i) { prevAssigned[i] = !cornerAssigned[i]; prevPending[i] = ! (identPending && pendingIdentifyIndex == i); }
        prevSelection = -1;

        M5.Display.fillScreen(BLACK);

        M5.Display.setTextSize(2);
        M5.Display.setCursor(10, 10);
        M5.Display.setTextColor(WHITE);
        M5.Display.print("Select Corner:");

        M5.Display.setCursor(10, 120);
        M5.Display.print("Select A, Confirm B");

        for (int i = 0; i < 4; i++) {
            M5.Display.setCursor(x, baseY + i * rowH);
            M5.Display.setTextColor(i == cornerSelection ? YELLOW : WHITE);

            if (identPending && pendingIdentifyIndex == i)
                M5.Display.printf("%s (* pending)", cornerNames[i]);
            else if (cornerAssigned[i])
                M5.Display.printf("%s (Assigned)", cornerNames[i]);
            else
                M5.Display.printf("%s ( )", cornerNames[i]);

            prevAssigned[i] = cornerAssigned[i];
            prevPending[i] = (identPending && pendingIdentifyIndex == i);
        }

        prevSelection = cornerSelection;
        return;
    }

    for (int i = 0; i < 4; i++) {
        bool thisPending = (identPending && pendingIdentifyIndex == i);
        bool rowChanged = (
            i == cornerSelection ||
            i == prevSelection ||
            cornerAssigned[i] != prevAssigned[i] ||
            thisPending != prevPending[i]
        );

        if (rowChanged) {
            M5.Display.fillRect(0, baseY + i * rowH - 1, fullWidth, rowH + 2, BLACK);

            M5.Display.setCursor(x, baseY + i * rowH);
            M5.Display.setTextColor(i == cornerSelection ? YELLOW : WHITE);

            if (thisPending)
                M5.Display.printf("%s (* pending)", cornerNames[i]);
            else if (cornerAssigned[i])
                M5.Display.printf("%s (Assigned)", cornerNames[i]);
            else
                M5.Display.printf("%s ( )", cornerNames[i]);

            prevAssigned[i] = cornerAssigned[i];
            prevPending[i] = thisPending;
        }
    }

    prevSelection = cornerSelection;
}

// ---------------- setup / loop ----------------

void setup() {
  Serial.begin(115200);

  m5::M5Unified::config_t cfg{}; // zero-initialize config struct
  M5.begin(cfg);

  Wire.begin();
  scale.begin();

  M5.Display.setBrightness(128);
  M5.Display.setRotation(1);
  M5.Display.fillScreen(BLACK);
  M5.Display.setTextColor(WHITE);
  M5.Display.setTextSize(2);
  M5.Display.setCursor(6,6);
  M5.Display.println("RaceScales Hub");

  ledcSetup(0, 2000, 8);
  ledcAttachPin(BUZZER_PIN, 0);

  loadMap();

  // load UI units
  prefs.begin(PREF_NS_UI, true);
  String u = prefs.getString(KEY_UNIT, "kg");
  prefs.end();
  if (u.equalsIgnoreCase("lb")) unitMode = UNIT_LB;
  else unitMode = UNIT_KG;

  // ensure calibration list loaded (no-op)
  // loadCalibration entries are read by helpers on demand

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
      M5.Display.setCursor(6,30);
      M5.Display.printf("STA:%s", ssid.c_str());
    }
  }

  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onEspNowRecv);
    Serial.println("esp_now_init OK");
  } else {
    Serial.println("esp_now_init FAILED");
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
  server.on("/wifi", handleWifiPage);
  server.on("/savewifi", HTTP_POST, handleSaveWifi);
  server.on("/units", handleUnits);
  server.on("/set_units", handleSetUnits);

  // Calibration endpoints & page
  server.on("/cal", [](void){ server.send(200, "text/html", makeCalPage()); });
  server.on("/cal_get", handleCalGet);
  server.on("/cal_zero", handleCalZero);
  server.on("/cal_span", handleCalSpan);
  server.on("/cal_reset", handleCalReset);

  server.begin();

  lastUiPage = -1;
  uiPage = 0;
  assigned_firstDraw = true;
  cs_firstDraw = true;
  diag_firstDraw = true;
  drawMainLCD();
}

void loop() {
  M5.update();
  server.handleClient();
  unsigned long now = millis();

  // ---------------- BUTTON A (short = cycle selection, long = enter/exit corner-select) ----------------
  static unsigned long aPress = 0;
  static bool aLongDone = false;

  if (M5.BtnA.wasPressed()) {
      aPress = millis();
      aLongDone = false;
  }

  if (M5.BtnA.isPressed() && !aLongDone) {
      if (millis() - aPress > 1200) {   // long press threshold
          aLongDone = true;

          if (hubMode == MODE_CORNER_SELECT) {
              // LONG PRESS A while in Corner Select → EXIT back to main
              hubMode = MODE_MAIN;

              assigned_firstDraw = true;
              lastUiPage = -1;

              cs_firstDraw = true;
              M5.Display.fillScreen(BLACK);
              drawMainLCD();
          }
          else if (hubMode == MODE_MAIN) {
              // LONG PRESS A from main → ENTER Corner Select
              hubMode = MODE_CORNER_SELECT;
              cs_firstDraw = true;
              M5.Display.fillScreen(BLACK);
              drawCornerSelectScreen();
          }

          return;   // stop processing A after long press
      }
  }

  if (M5.BtnA.wasReleased()) {
      if (!aLongDone) {
          // SHORT PRESS A
          if (hubMode == MODE_CORNER_SELECT) {
              // cycle corner highlight
              cornerSelection = (cornerSelection + 1) % 4;
              cs_firstDraw = true;
              drawCornerSelectScreen();
          } else if (hubMode == MODE_MAIN) {
              // in main mode: cycle UI pages
              uiPage = (uiPage + 1) % 3;
              lastUiPage = -1;
              M5.Display.fillScreen(BLACK);
              drawMainLCD();
          }
      }
      aLongDone = false;
  }

  // ---------------- BUTTON B (short = confirm, long = diag toggle) ----------------
  static unsigned long bPress = 0;
  static bool bLongDone = false;

  if (M5.BtnB.wasPressed()) {
      bPress = millis();
      bLongDone = false;
  }

  if (M5.BtnB.isPressed() && !bLongDone) {
      if (millis() - bPress > 1200) {   // long press threshold
          bLongDone = true;

          // **** TOGGLE DIAG MODE ON LONG PRESS ****
          if (!diagMode) {
              diagMode = true;
              hubMode = MODE_DIAG;
              diag_firstDraw = true;
              M5.Display.fillScreen(BLACK);
              drawDiagLCD();
          } else {
              diagMode = false;
              hubMode = MODE_MAIN;
              assigned_firstDraw = true;
              M5.Display.fillScreen(BLACK);
              drawMainLCD();
          }

          return;   // <<< IMPORTANT: prevents redraw override
      }
  }

  if (M5.BtnB.wasReleased()) {
      if (!bLongDone) {

          // ---------------- SHORT PRESS LOGIC ----------------

          if (hubMode == MODE_CORNER_SELECT) {

              // ----- CASE 1: pending MAC belongs to selected corner -----
              if (identPending && pendingMac.length() > 0 &&
                  pendingIdentifyIndex == cornerSelection)
              {
                  assignCornerMacFromString(cornerSelection, pendingMac);
                  identPending = false;
                  pendingMac = "";
                  pendingIdentifyIndex = -1;

                  M5.Display.fillScreen(BLACK);
                  M5.Display.setCursor(6,40);
                  M5.Display.setTextSize(2);
                  M5.Display.setTextColor(GREEN);
                  M5.Display.printf("Assigned %s", cornerNames[cornerSelection]);
                  delay(700);

                  cs_firstDraw = true;
                  drawCornerSelectScreen();
              }

              // ----- CASE 2: no pending MAC -> assign HUB MAC -----
              else {
                  assignCornerMacFromLocal(cornerSelection);

                  M5.Display.fillScreen(BLACK);
                  M5.Display.setCursor(6,40);
                  M5.Display.setTextSize(2);
                  M5.Display.setTextColor(GREEN);
                  M5.Display.printf("Assigned HUB %s", cornerNames[cornerSelection]);
                  delay(700);

                  cs_firstDraw = true;
                  drawCornerSelectScreen();

                  lastUiPage = -1; // ensure assigned page updates later
              }
          }

          // ---------------- NOT IN CORNER-SELECT → TARE ACTION ----------------
          else {
              M5.Display.fillScreen(BLACK);
              M5.Display.setCursor(20, 40);
              M5.Display.setTextSize(2);
              M5.Display.setTextColor(YELLOW);
              M5.Display.println("Taring...");

              tareOffset = hubSmoothed;
              delay(400);

              M5.Display.fillScreen(BLACK);
              M5.Display.setCursor(20, 40);
              M5.Display.setTextSize(2);
              M5.Display.setTextColor(GREEN);
              M5.Display.println("Tare Saved");

              delay(600);

              assigned_firstDraw = true;
              drawMainLCD();
          }
      }
      bLongDone = false;
  }

  static unsigned long lastUpdateLocal = 0;
  float v = scale.weight();
  if (!isnan(hubSmoothed)) hubSmoothed = ALPHA * v + (1 - ALPHA) * hubSmoothed;
  else hubSmoothed = v;

  if (now - lastUpdateLocal >= REFRESH_MS) {
    if (hubMode == MODE_DIAG) drawDiagLCD();
    else if (hubMode == MODE_CORNER_SELECT) drawCornerSelectScreen();
    else drawMainLCD();
    lastUpdateLocal = now;
  }

  // if identifyTarget waiting and a recent espnow packet exists, capture it
  if (identifyTarget >= 0 && !identPending) {
    if (millis() - lastEspNowTs <= RECENT_MAC_WINDOW_MS) {
      char macStr[32];
      sprintf(macStr, "%02X:%02X:%02X:%02X:%02X:%02X",
              lastEspNowMac[0], lastEspNowMac[1], lastEspNowMac[2],
              lastEspNowMac[3], lastEspNowMac[4], lastEspNowMac[5]);
      pendingMac = String(macStr);
      identPending = true;
      pendingIdentifyIndex = identifyTarget;
      identifyTarget = -1;
      discoveryMode = false;
      Serial.printf("Captured recent MAC for identify: %s\n", macStr);
      M5.Display.fillScreen(BLACK);
      M5.Display.setCursor(6,40);
      M5.Display.setTextSize(2);
      M5.Display.setTextColor(GREEN);
      M5.Display.printf("Identified %s", pendingMac.c_str());
      delay(600);
      cs_firstDraw = true;
      drawCornerSelectScreen();
    } else {
      if (millis() - identifyStartMillis > IDENTIFY_TIMEOUT_MS) {
        identifyTarget = -1;
        identPending = false;
        pendingMac = "";
        pendingIdentifyIndex = -1;
        discoveryMode = false;
        M5.Display.fillScreen(BLACK);
        M5.Display.setTextSize(2);
        M5.Display.setCursor(6,40);
        M5.Display.setTextColor(RED);
        M5.Display.println("Identify timeout");
        delay(600);
        cs_firstDraw = true;
        drawCornerSelectScreen();
      }
    }
  }

  delay(10);
} // end loop

// Optional migration helper to move old per-corner calibration to per-MAC (call from setup() if needed)
void migrateOldCalibrationIfPresent() {
  // Check for old keys "slope0..slope3" etc. If present, map to assigned corner macs.
  prefs.begin("cal", true);
  bool present = false;
  for (int i=0;i<4;i++) {
    float os = prefs.getFloat(("slope"+String(i)).c_str(), NAN);
    float oi = prefs.getFloat(("inter"+String(i)).c_str(), NAN);
    if (!isnan(os) && !isnan(oi)) present = true;
  }
  prefs.end();
  if (!present) return;
  for (int i=0;i<4;i++) {
    prefs.begin("cal", true);
    float os = prefs.getFloat(("slope"+String(i)).c_str(), NAN);
    float oi = prefs.getFloat(("inter"+String(i)).c_str(), NAN);
    prefs.end();
    if (!isnan(os) && !isnan(oi)) {
      char buf[32];
      sprintf(buf, "%02X:%02X:%02X:%02X:%02X:%02X",
              cornerMacs[i][0],cornerMacs[i][1],cornerMacs[i][2],
              cornerMacs[i][3],cornerMacs[i][4],cornerMacs[i][5]);
      String macStr = String(buf);
      if (macStr.length() > 0) {
        saveCalibrationForMac(macStr, os, oi);
        prefs.begin("cal", false);
        prefs.remove(("slope"+String(i)).c_str());
        prefs.remove(("inter"+String(i)).c_str());
        prefs.end();
      }
    }
  }
}

