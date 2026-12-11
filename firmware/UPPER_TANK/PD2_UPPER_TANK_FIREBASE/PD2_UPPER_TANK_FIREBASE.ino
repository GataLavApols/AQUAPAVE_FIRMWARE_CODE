#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include <EEPROM.h>
#include <Firebase_ESP_Client.h>
#include <addons/TokenHelper.h>
#include "water_model_params_10s.h"

#define FIREBASE_URL "https://aquapave-database-default-rtdb.asia-southeast1.firebasedatabase.app/"
#define FIREBASE_API_KEY "AIzaSyBIec4v7Wziad-FgxmCysgwdFlm7W7mcfo"

FirebaseData fbdo;
FirebaseData fbdoControl;   // separate object for reading the dashboard override
FirebaseAuth auth;
FirebaseConfig config;
bool firebaseInitialized = false;

const char* AP_SSID = "WaterLevel-Setup";
const char* HOSTNAME = "waterlevel";
const byte DNS_PORT = 53;
const unsigned long CONNECT_TIMEOUT_MS = 15000;
const unsigned long RESET_HOLD_MS = 3000;
const unsigned long RECONNECT_INTERVAL_MS = 10000;
const unsigned long PORTAL_GRACE_MS = 300000;
const unsigned long PORTAL_RETRY_MS = 120000;

WebServer server(80);
DNSServer dnsServer;
Preferences prefs;

bool portalMode = false;
bool connectingNew = false;
bool attemptFromUser = false;
bool pendingConnect = false;
bool mdnsStarted = false;
bool wasUp = false;
String networkOptions = "";
String savedSsid = "";
String savedPass = "";
String pendingSsid = "";
String pendingPass = "";
String lastError = "";
unsigned long pendingConnectAtMs = 0;
unsigned long connectStartMs = 0;
unsigned long portalDoneMs = 0;
unsigned long lastPortalRetryMs = 0;
unsigned long lastReconnectMs = 0;

#define TRIG_PIN         33
#define ECHO_PIN        4
#define FLOW_SENSOR_PIN 18
#define RELAY_PIN       23
#define RESET_PIN        0

#define LED_RED     25
#define LED_YELLOW  26
#define LED_GREEN   27

#define ULTRA_SAMPLES 5
float distanceBuffer[ULTRA_SAMPLES];
int distanceIndex = 0;
bool distanceBufferPrimed = false;

unsigned long lastSampleMs = 0;
unsigned long lastUpdateMs = 0;
const unsigned long SAMPLE_INTERVAL_MS = 1000;

volatile unsigned long pulseCount = 0;
const float FLOW_CALIBRATION_FACTOR = 5.63f;

void IRAM_ATTR pulseCounter() {
  pulseCount++;
}

const float TANK_HEIGHT_CM = 32.8f;
const int N_LAGS = 10;
const int HISTORY_SIZE = N_LAGS + 1;
const int ROLLING_WINDOW = 3;
const float ZERO_WATER_THRESHOLD_CM = 2.0f;

float latestWaterLevel = 0.0f;
float latestWaterLevelCm = 0.0f;
float latestDistanceCm = 0.0f;
float latestWaterRateCmPerSec = 0.0f;
float latestWaterFlowLmin = 0.0f;
float latestPredictedWaterLevel10s = 0.0f;

float initialWaterLevelCm = -1.0f;
bool predictionReady = false;
bool systemEnabled = true;

float waterHistory[HISTORY_SIZE] = {0};
float flowHistory[HISTORY_SIZE] = {0};
int historyCount = 0;

const float RELAY_TRIGGER_PERCENT = 70.0f;        // Activate relay at/above this water level (%)
const unsigned long RELAY_ON_DURATION_MS = 20000; // Once activated, stay on for 20 seconds
const int RELAY_MAX_MISSES = 5;
const unsigned long RELAY_INTERVAL_MS = 60;

bool valveOpen = false;
bool valveOverride = false;   // set from the dashboard: forces the valve open regardless of level
const char* VALVE_OVERRIDE_PATH = "/aquapave/control/upper_tank/valveOverride";
unsigned long valveOpenedAtMs = 0;
int relayMisses = 0;
int relayFilled = 0;
int relayIndex = 0;
float relaySamples[3];
unsigned long lastRelayMs = 0;

const char* PAGE_HEAD = R"rawliteral(<!DOCTYPE html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>WiFi Setup</title><style>body{font-family:sans-serif;max-width:420px;margin:2rem auto;padding:0 1rem}input,button{width:100%;padding:.7rem;margin:.4rem 0;box-sizing:border-box;font-size:1rem}button{background:#0a84ff;color:#fff;border:0;border-radius:6px}a{display:block;text-align:center;margin-top:1rem}#st{padding:12px;border-radius:8px;background:#eee;margin:12px 0;word-break:break-all}#st.ok{background:#d9f7d9}#st.err{background:#fbdada}#st:empty{display:none}</style></head><body>)rawliteral";

const char* STATUS_SCRIPT = R"rawliteral(<script>var st=document.getElementById('st'),t;function poll(){fetch('/status').then(function(r){return r.json()}).then(function(j){if(j.connected){st.className='ok';st.textContent='Connected to '+j.ssid+'. IP address: '+j.ip+' (or '+j.host+')';clearInterval(t)}else if(j.connecting){st.className='';st.textContent='Connecting...'}else if(j.error){st.className='err';st.textContent=j.error;clearInterval(t)}else{st.className='';st.textContent=''}}).catch(function(){if(st.textContent!=='')st.textContent='Waiting for the setup network to reconnect...'})}poll();t=setInterval(poll,2000)</script>)rawliteral";

float clampFloat(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

float readDistanceCmUltrasonic() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000);
  if (duration == 0) {
    Serial.println("Ultrasonic timeout");
    return TANK_HEIGHT_CM;
  }
  return duration * 0.01715f;
}

float readDistanceCmUltrasonicFiltered() {
  float raw = readDistanceCmUltrasonic();

  if (!distanceBufferPrimed) {
    for (int i = 0; i < ULTRA_SAMPLES; i++) {
      distanceBuffer[i] = raw;
    }
    distanceBufferPrimed = true;
  } else {
    distanceBuffer[distanceIndex] = raw;
    distanceIndex = (distanceIndex + 1) % ULTRA_SAMPLES;
  }

  float sum = 0;
  for (int i = 0; i < ULTRA_SAMPLES; i++) {
    sum += distanceBuffer[i];
  }
  return sum / ULTRA_SAMPLES;
}

float readWaterFlowLmin(float intervalSeconds) {
  noInterrupts();
  unsigned long pulses = pulseCount;
  pulseCount = 0;
  interrupts();

  if (intervalSeconds <= 0.0f) return 0.0f;
  return (pulses / intervalSeconds) / FLOW_CALIBRATION_FACTOR;
}

void pushHistory(float waterLevelCm, float flowLmin) {
  if (historyCount < HISTORY_SIZE) {
    waterHistory[historyCount] = waterLevelCm;
    flowHistory[historyCount] = flowLmin;
    historyCount++;
  } else {
    for (int i = 0; i < HISTORY_SIZE - 1; i++) {
      waterHistory[i] = waterHistory[i + 1];
      flowHistory[i] = flowHistory[i + 1];
    }
    waterHistory[HISTORY_SIZE - 1] = waterLevelCm;
    flowHistory[HISTORY_SIZE - 1] = flowLmin;
  }
}

float getWaterLag(int lag) {
  if (historyCount <= lag) return 0.0f;
  return waterHistory[historyCount - 1 - lag];
}

float getFlowLag(int lag) {
  if (historyCount <= lag) return 0.0f;
  return flowHistory[historyCount - 1 - lag];
}

float computeWaterRollingMean() {
  if (historyCount < ROLLING_WINDOW + 1) return 0.0f;
  float sum = 0.0f;
  for (int i = 1; i <= ROLLING_WINDOW; i++) {
    sum += waterHistory[historyCount - 1 - i];
  }
  return sum / ROLLING_WINDOW;
}

float computeWaterRollingStd() {
  if (historyCount < ROLLING_WINDOW + 1) return 0.0f;
  float mean = computeWaterRollingMean();
  float acc = 0.0f;
  for (int i = 1; i <= ROLLING_WINDOW; i++) {
    float d = waterHistory[historyCount - 1 - i] - mean;
    acc += d * d;
  }
  return sqrt(acc / ROLLING_WINDOW);
}

float computeFlowRollingMean() {
  if (historyCount < ROLLING_WINDOW + 1) return 0.0f;
  float sum = 0.0f;
  for (int i = 1; i <= ROLLING_WINDOW; i++) {
    sum += flowHistory[historyCount - 1 - i];
  }
  return sum / ROLLING_WINDOW;
}

void scaleFeatures(const float input[], float scaled[], int size) {
  for (int i = 0; i < size; i++) {
    scaled[i] = (FEATURE_SCALES[i] == 0.0f) ? 0.0f :
                (input[i] - FEATURE_MEANS[i]) / FEATURE_SCALES[i];
  }
}

float predictLinear10s(const float scaledInput[]) {
  float y = LINEAR_INTERCEPT;
  for (int i = 0; i < INPUT_SIZE; i++) {
    y += scaledInput[i] * LINEAR_WEIGHTS[i];
  }
  return y;
}

bool buildFeatureVector(float features[INPUT_SIZE]) {
  if (historyCount < HISTORY_SIZE) return false;

  int idx = 0;

  features[idx++] = latestWaterLevelCm;
  features[idx++] = latestWaterRateCmPerSec;
  features[idx++] = latestWaterFlowLmin;

  for (int i = 1; i <= N_LAGS; i++) {
    features[idx++] = getWaterLag(i);
  }

  for (int i = 1; i <= N_LAGS; i++) {
    features[idx++] = getFlowLag(i);
  }

  features[idx++] = computeWaterRollingMean();
  features[idx++] = computeWaterRollingStd();
  features[idx++] = computeFlowRollingMean();

  return (idx == INPUT_SIZE);
}

float postProcessPrediction(float rawPrediction) {
  if (latestWaterLevelCm < ZERO_WATER_THRESHOLD_CM || latestDistanceCm >= TANK_HEIGHT_CM) {
    return 0.0f;
  }
  return clampFloat(rawPrediction, 0.0f, TANK_HEIGHT_CM);
}

void valveRelayOn() {
  digitalWrite(RELAY_PIN, LOW);
  pinMode(RELAY_PIN, OUTPUT);
}

void valveRelayOff() {
  pinMode(RELAY_PIN, INPUT);
}

float relayReadOnce() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 25000);
  if (duration == 0) return -1.0f;
  return duration * 0.0343f / 2.0f;
}

void relayTask() {
  unsigned long now = millis();

  // Manual override from the dashboard: hold the valve open, skip the level logic.
  if (valveOverride) {
    valveOpen = true;
    valveOpenedAtMs = now;
    valveRelayOn();
    return;
  }

  // Active cycle: keep the relay on for the full 20 s, then release it.
  if (valveOpen && now - valveOpenedAtMs >= RELAY_ON_DURATION_MS) {
    valveOpen = false;
  }

  float d = relayReadOnce();

  if (d > 0) {
    relayMisses = 0;
    relaySamples[relayIndex] = d;
    relayIndex = (relayIndex + 1) % 3;
    if (relayFilled < 3) relayFilled++;

    float m;
    if (relayFilled == 3) {
      float lo = min(relaySamples[0], min(relaySamples[1], relaySamples[2]));
      float hi = max(relaySamples[0], max(relaySamples[1], relaySamples[2]));
      m = relaySamples[0] + relaySamples[1] + relaySamples[2] - lo - hi;
    } else {
      m = d;
    }

    float levelPercent = clampFloat((TANK_HEIGHT_CM - m) / TANK_HEIGHT_CM * 100.0f, 0.0f, 100.0f);

    // Start a new 20 s cycle only when idle and the level has reached 70%.
    // If the level is still >= 70% after a cycle ends, a new cycle starts.
    if (!valveOpen && levelPercent >= RELAY_TRIGGER_PERCENT) {
      valveOpen = true;
      valveOpenedAtMs = now;
    }
  } else if (++relayMisses >= RELAY_MAX_MISSES) {
    // Lost the sensor: don't start new cycles, but let an active cycle finish its 20 s.
    relayFilled = 0;
    relayIndex = 0;
  }

  if (valveOpen) {
    valveRelayOn();
  } else {
    valveRelayOff();
  }
}

String htmlEscape(const String& s) {
  String out;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '&') out += "&amp;";
    else if (c == '<') out += "&lt;";
    else if (c == '>') out += "&gt;";
    else if (c == '"') out += "&quot;";
    else if (c == '\'') out += "&#39;";
    else out += c;
  }
  return out;
}

String jsonEscape(const String& s) {
  String out;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') out += '\\';
    if ((unsigned char)c >= 32) out += c;
  }
  return out;
}

void clearCredentials() {
  prefs.begin("wifi", false);
  prefs.clear();
  prefs.end();
}

void saveCredentials(const String& ssid, const String& pass) {
  prefs.begin("wifi", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();
  savedSsid = ssid;
  savedPass = pass;
}

void handleResetButton() {
  static unsigned long pressedAt = 0;
  if (digitalRead(RESET_PIN) == LOW) {
    if (pressedAt == 0) {
      pressedAt = millis();
    } else if (millis() - pressedAt >= RESET_HOLD_MS) {
      clearCredentials();
      delay(200);
      ESP.restart();
    }
  } else {
    pressedAt = 0;
  }
}

void pushToFirebase() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (!Firebase.ready()) {
    Serial.println("[Firebase] Not ready yet, waiting for auth token.");
    return;
  }

  FirebaseJson json;
  json.set("tankHeightCm", TANK_HEIGHT_CM);
  json.set("waterLevel", latestWaterLevel);
  json.set("waterLevelCm", latestWaterLevelCm);
  json.set("distanceCm", latestDistanceCm);
  json.set("waterFlowLmin", latestWaterFlowLmin);
  json.set("waterRateCmPerSec", latestWaterRateCmPerSec);
  json.set("predictionReady", predictionReady);

  if (predictionReady) {
    json.set("predictedWaterLevel10s", latestPredictedWaterLevel10s);
  } else {
    json.set("predictedWaterLevel10s", "null");
  }

  json.set("valveOpen", valveOpen);
  json.set("valveOverride", valveOverride);
  json.set("systemEnabled", systemEnabled);
  json.set("serverTimestamp/.sv", "timestamp");

  if (!Firebase.RTDB.setJSON(&fbdo, "/aquapave/upper_tank", &json)) {
    Serial.print("[Firebase] Push failed: ");
    Serial.println(fbdo.errorReason());
  }
}

void pollValveOverride() {
  if (WiFi.status() != WL_CONNECTED || !Firebase.ready()) return;

  if (Firebase.RTDB.getBool(&fbdoControl, VALVE_OVERRIDE_PATH)) {
    bool requested = fbdoControl.to<bool>();
    if (requested != valveOverride) {
      valveOverride = requested;
      Serial.print("[Override] Valve override ");
      Serial.println(valveOverride ? "ON" : "OFF");
      if (!valveOverride) {
        // Leaving override: close now and let the automatic logic take over again.
        valveOpen = false;
        valveRelayOff();
      }
    }
  } else if (fbdoControl.httpCode() == 404 || fbdoControl.dataType() == "null") {
    // Path not created yet -> no override.
    if (valveOverride) {
      valveOverride = false;
      valveOpen = false;
      valveRelayOff();
    }
  }
}

void onConnected() {
  Serial.print("Connected! IP Address: ");
  Serial.println(WiFi.localIP());

  if (!mdnsStarted && MDNS.begin(HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
    mdnsStarted = true;
  }

  if (!firebaseInitialized) {
    config.api_key = FIREBASE_API_KEY;
    config.database_url = FIREBASE_URL;
    config.token_status_callback = tokenStatusCallback;

    if (Firebase.signUp(&config, &auth, "", "")) {
      Serial.println("[Firebase] Anonymous sign-up OK.");
    } else {
      Serial.print("[Firebase] Sign-up failed: ");
      Serial.println(config.signer.signupError.message.c_str());
    }

    Firebase.begin(&config, &auth);
    Firebase.reconnectWiFi(true);
    firebaseInitialized = true;
    Serial.println("[Firebase] Realtime Database initialized.");
  }
}

bool connectSaved() {
  prefs.begin("wifi", false);
  savedSsid = prefs.getString("ssid", "");
  savedPass = prefs.getString("pass", "");
  prefs.end();

  if (savedSsid.length() == 0) return false;

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.begin(savedSsid.c_str(), savedPass.c_str());

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < CONNECT_TIMEOUT_MS) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();

  return WiFi.status() == WL_CONNECTED;
}

void scanNetworks() {
  int n = WiFi.scanNetworks();
  networkOptions = "";
  for (int i = 0; i < n; i++) {
    networkOptions += "<option value=\"" + htmlEscape(WiFi.SSID(i)) + "\">";
  }
  WiFi.scanDelete();
}

void startConnect(const String& ssid, const String& pass, bool fromUser) {
  pendingSsid = ssid;
  pendingPass = pass;
  attemptFromUser = fromUser;
  connectingNew = true;
  connectStartMs = millis();
  WiFi.setHostname(HOSTNAME);
  WiFi.begin(ssid.c_str(), pass.c_str());
}

void startPortal() {
  portalMode = true;

  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID);
  delay(500);

  scanNetworks();

  dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());

  Serial.println(WiFi.softAPIP());
}

void stopPortal() {
  dnsServer.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  portalMode = false;
  wasUp = true;
}

void portalTask() {
  dnsServer.processNextRequest();

  bool up = WiFi.status() == WL_CONNECTED;

  if (pendingConnect && (long)(millis() - pendingConnectAtMs) >= 0) {
    pendingConnect = false;
    startConnect(pendingSsid, pendingPass, true);
    return;
  }

  if (connectingNew) {
    if (up) {
      connectingNew = false;
      lastError = "";
      saveCredentials(pendingSsid, pendingPass);
      portalDoneMs = millis();
      onConnected();
    } else if (millis() - connectStartMs > CONNECT_TIMEOUT_MS) {
      connectingNew = false;
      WiFi.disconnect();
      if (attemptFromUser) {
        lastError = "Could not connect. Check the password and try again.";
      }
    }
    return;
  }

  if (up) {
    if (millis() - portalDoneMs > PORTAL_GRACE_MS) stopPortal();
    return;
  }

  if (savedSsid.length() && WiFi.softAPgetStationNum() == 0 && millis() - lastPortalRetryMs > PORTAL_RETRY_MS) {
    lastPortalRetryMs = millis();
    startConnect(savedSsid, savedPass, false);
  }
}

void handlePortalRoot() {
  if (server.hasArg("rescan")) scanNetworks();

  String html = PAGE_HEAD;
  html += "<h2>WiFi Setup</h2><div id=\"st\"></div><form method=\"POST\" action=\"/save\">";
  html += "<input name=\"ssid\" list=\"nets\" placeholder=\"Network name\" required>";
  html += "<datalist id=\"nets\">" + networkOptions + "</datalist>";
  html += "<input name=\"pass\" type=\"password\" placeholder=\"Password\">";
  html += "<button type=\"submit\">Connect</button></form>";
  html += "<a href=\"/?rescan=1\">Rescan networks</a>";
  html += STATUS_SCRIPT;
  html += "</body></html>";

  server.send(200, "text/html", html);
}

void handleSave() {
  if (!portalMode) {
    server.send(403, "text/plain", "Forbidden");
    return;
  }

  String ssid = server.arg("ssid");
  String pass = server.arg("pass");

  if (ssid.length() == 0) {
    server.send(400, "text/plain", "Network name required");
    return;
  }

  pendingSsid = ssid;
  pendingPass = pass;
  pendingConnect = true;
  pendingConnectAtMs = millis() + 2000;
  lastError = "";

  String html = PAGE_HEAD;
  html += "<h2>WiFi Setup</h2><div id=\"st\">Connecting...</div>";
  html += "<p>If this page stops updating, rejoin the setup network. The IP address is also printed in the Serial Monitor.</p>";
  html += "<a href=\"/\">Back</a>";
  html += STATUS_SCRIPT;
  html += "</body></html>";

  server.send(200, "text/html", html);
}

void handleStatus() {
  bool up = WiFi.status() == WL_CONNECTED;
  String json = "{\"connected\":";
  json += up ? "true" : "false";
  json += ",\"connecting\":";
  json += (connectingNew || pendingConnect) ? "true" : "false";
  json += ",\"ssid\":\"";
  json += up ? jsonEscape(WiFi.SSID()) : String("");
  json += "\",\"ip\":\"";
  json += up ? WiFi.localIP().toString() : String("");
  json += "\",\"host\":\"";
  json += String(HOSTNAME) + ".local";
  json += "\",\"error\":\"";
  json += jsonEscape(lastError);
  json += "\"}";

  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "application/json", json);
}

void handlePortalRedirect() {
  if (portalMode) {
    server.sendHeader("Location", "http://" + WiFi.softAPIP().toString() + "/", true);
    server.send(302, "text/plain", "");
  } else {
    server.send(404, "text/plain", "Not found");
  }
}

void handleRoot() {
  if (portalMode) {
    handlePortalRoot();
    return;
  }
  server.send(200, "text/plain", "ESP32 water level API");
}

void handleLatestSensorData() {
  String json = "{";
  json += "\"timestamp\":" + String((unsigned long long)millis()) + ",";
  json += "\"tankHeightCm\":" + String(TANK_HEIGHT_CM, 2) + ",";
  json += "\"zeroWaterThresholdCm\":" + String(ZERO_WATER_THRESHOLD_CM, 2) + ",";
  json += "\"waterLevel\":" + String(latestWaterLevel, 4) + ",";
  json += "\"waterLevelCm\":" + String(latestWaterLevelCm, 2) + ",";
  json += "\"distanceCm\":" + String(latestDistanceCm, 2) + ",";
  json += "\"waterFlowLmin\":" + String(latestWaterFlowLmin, 2) + ",";
  json += "\"waterRateCmPerSec\":" + String(latestWaterRateCmPerSec, 4) + ",";
  json += "\"predictionReady\":" + String(predictionReady ? "true" : "false") + ",";

  if (predictionReady) {
    json += "\"predictedWaterLevel10s\":" + String(latestPredictedWaterLevel10s, 2);
  } else {
    json += "\"predictedWaterLevel10s\":null";
  }

  json += "}";

  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "application/json", json);
}

void WaterLevelLEDs() {
  digitalWrite(LED_RED, LOW);
  digitalWrite(LED_YELLOW, LOW);
  digitalWrite(LED_GREEN, LOW);

  float waterLevelPercent = latestWaterLevel * 100.0f;

  if (waterLevelPercent >= 70.0f && waterLevelPercent < 99.0f) {
    digitalWrite(LED_RED, HIGH);
  }
  else if (waterLevelPercent >= 30.0f && waterLevelPercent < 70.0f) {
    digitalWrite(LED_YELLOW, HIGH);
  }
  else if (waterLevelPercent >= 0.0f && waterLevelPercent < 30.0f) {
    digitalWrite(LED_GREEN, HIGH);
  }
}

void setSystemEnabled(bool enabled) {
  systemEnabled = enabled;
  if (!systemEnabled) {
    digitalWrite(LED_RED, LOW);
    digitalWrite(LED_YELLOW, LOW);
    digitalWrite(LED_GREEN, LOW);
  } else {
    WaterLevelLEDs();
  }
}

void handleSystemPower() {
  if (!server.hasArg("on")) {
    server.send(400, "text/plain", "Missing 'on' query parameter (use on=1 or on=0).");
    return;
  }

  String onArg = server.arg("on");
  bool enabled = (onArg == "1" || onArg == "true" || onArg == "on");

  setSystemEnabled(enabled);

  String json = "{\"systemEnabled\":";
  json += enabled ? "true" : "false";
  json += "}";
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "application/json", json);
}

void updateSensors(unsigned long now) {
  float dt = (now - lastUpdateMs) / 1000.0f;
  lastUpdateMs = now;
  if (dt <= 0.0f) dt = SAMPLE_INTERVAL_MS / 1000.0f;

  float previousWaterLevelCm = latestWaterLevelCm;

  latestDistanceCm = readDistanceCmUltrasonicFiltered();
  latestWaterLevelCm = TANK_HEIGHT_CM - latestDistanceCm;
  latestWaterLevelCm = clampFloat(latestWaterLevelCm, 0.0f, TANK_HEIGHT_CM);
  latestWaterLevel = latestWaterLevelCm / TANK_HEIGHT_CM;

  if (initialWaterLevelCm < 0.0f) {
    initialWaterLevelCm = latestWaterLevelCm;
  }

  latestWaterFlowLmin = readWaterFlowLmin(dt);

  if (historyCount == 0) {
    latestWaterRateCmPerSec = 0.0f;
  } else {
    latestWaterRateCmPerSec = (latestWaterLevelCm - previousWaterLevelCm) / dt;
  }

  pushHistory(latestWaterLevelCm, latestWaterFlowLmin);

  float features[INPUT_SIZE];
  float scaled[INPUT_SIZE];

  if (latestWaterLevelCm < ZERO_WATER_THRESHOLD_CM || latestDistanceCm >= TANK_HEIGHT_CM) {
    latestPredictedWaterLevel10s = 0.0f;
    predictionReady = false;
  }
  else if (buildFeatureVector(features)) {
    scaleFeatures(features, scaled, INPUT_SIZE);
    float rawPrediction = predictLinear10s(scaled);
    latestPredictedWaterLevel10s = postProcessPrediction(rawPrediction);
    predictionReady = true;
  }
  else {
    latestPredictedWaterLevel10s = 0.0f;
    predictionReady = false;
  }

  Serial.println("------ Water Readings ------");
  Serial.print("Distance (cm): "); Serial.println(latestDistanceCm, 2);
  Serial.print("Water Level (cm): "); Serial.println(latestWaterLevelCm, 2);
  Serial.print("Water Flow (L/min): "); Serial.println(latestWaterFlowLmin, 2);

  if (predictionReady) {
    Serial.print("Predicted Level (10s): ");
    Serial.println(latestPredictedWaterLevel10s, 2);
  } else {
    Serial.println("Prediction warming up...");
  }
  Serial.println("---------------------------");

  pushToFirebase();
  pollValveOverride();
}

void setup() {
  Serial.begin(115200);
  Serial.println("SETUP STARTED");
  delay(2000);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  valveRelayOff();

  pinMode(FLOW_SENSOR_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(FLOW_SENSOR_PIN), pulseCounter, RISING);

  pinMode(LED_RED, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);

  pinMode(RESET_PIN, INPUT_PULLUP);

  if (connectSaved()) {
    wasUp = true;
    onConnected();
  } else {
    startPortal();
  }

  server.on("/", handleRoot);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/api/sensors/latest", HTTP_GET, handleLatestSensorData);
  server.on("/api/system/power", HTTP_GET, handleSystemPower);
  server.onNotFound(handlePortalRedirect);
  server.begin();

  unsigned long startMs = millis();
  lastUpdateMs = startMs - SAMPLE_INTERVAL_MS;
  updateSensors(startMs);
  WaterLevelLEDs();
  lastSampleMs = startMs;
}

void loop() {
  handleResetButton();

  if (portalMode) {
    portalTask();
  } else {
    bool up = WiFi.status() == WL_CONNECTED;
    if (up && !wasUp) onConnected();
    wasUp = up;
    if (!up && millis() - lastReconnectMs >= RECONNECT_INTERVAL_MS) {
      lastReconnectMs = millis();
      WiFi.reconnect();
    }
  }

  server.handleClient();

  if (systemEnabled) {
    unsigned long now = millis();
    if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
      lastSampleMs += SAMPLE_INTERVAL_MS;
      if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) lastSampleMs = now;
      updateSensors(now);
      WaterLevelLEDs();
      lastRelayMs = millis();
    }
    if (millis() - lastRelayMs >= RELAY_INTERVAL_MS) {
      lastRelayMs = millis();
      relayTask();
    }
  } else if (valveOpen) {
    valveOpen = false;
    valveRelayOff();
  }

  delay(1);
}