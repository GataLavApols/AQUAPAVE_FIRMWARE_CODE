#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include <EEPROM.h>
#include <math.h>
#include <Firebase_ESP_Client.h>
#include <addons/TokenHelper.h>

#define FIREBASE_URL "https://aquapave-database-default-rtdb.asia-southeast1.firebasedatabase.app/"
#define FIREBASE_API_KEY "AIzaSyBIec4v7Wziad-FgxmCysgwdFlm7W7mcfo"

FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;
bool firebaseInitialized = false;

const char* AP_SSID = "WaterQuality-Setup";
const char* HOSTNAME = "waterquality";
const byte DNS_PORT = 53;
const unsigned long CONNECT_TIMEOUT_MS = 15000;
const unsigned long RESET_HOLD_MS = 3000;
const unsigned long RECONNECT_INTERVAL_MS = 10000;
const unsigned long IP_SHOW_MS = 20000;
const unsigned long IP_TIMEOUT_MS = 120000;

WebServer server(80);
DNSServer dnsServer;
Preferences prefs;

bool portalMode = false;
String networkOptions = "";

String pendingSsid = "";
String pendingPass = "";
String lastError = "";
bool pendingConnect = false;
bool connectingNew = false;
unsigned long pendingConnectAtMs = 0;
unsigned long connectStartMs = 0;
unsigned long connectedAtMs = 0;
unsigned long ipServedAtMs = 0;

#define RESET_PIN       0
#define PH_PIN          35
#define TURBIDITY_PIN   34
#define TDS_PIN         32
#define TRIG_PIN        4
#define ECHO_PIN        33

#define ADC_RESOLUTION  4095.0
#define VREF            3300.0

#define TDS_MIN_V  0.02f
#define TURB_MIN_V 0.10f

#define TURB_SAMPLES 500          // 500 x 10 ms = 5 s window
#define TURB_SAMPLE_INTERVAL_MS 10
#define TURB_TRIM_COUNT 100
#define TURB_MV_MIN 100
#define TURB_MV_MAX 3100
#define TURB_DEFAULT_SLOPE      -1.38874f
#define TURB_DEFAULT_INTERCEPT  2436.725f
#define TURB_FILTER_ALPHA       0.1f
#define TURB_UPDATE_INTERVAL_MS 800
#define TURB_STABLE_WINDOW      15
#define TURB_STABLE_MV          5.0f
#define TURB_WARMUP_MS          30000
#define TURB_MIN_SEPARATION     30.0f
#define TURB_MAX_NTU            1000.0f   // max NTU accepted by calibration commands
#define TURB_REPORT_MAX_NTU     50.0f     // value sent to dashboard / ML is clamped to this

int turbReadings[TURB_SAMPLES];
int turbSampleIndex = 0;
unsigned long lastTurbSampleMs = 0;

// -- turbidity live filter + calibration (runtime values, saved in namespace "turb") --
float turbSlope = TURB_DEFAULT_SLOPE;
float turbIntercept = TURB_DEFAULT_INTERCEPT;
float turbFiltered = 0.0f;
bool turbFilterReady = false;
float turbHistory[TURB_STABLE_WINDOW];
int turbHistoryCount = 0;
int turbHistoryIndex = 0;
unsigned long lastTurbUpdateMs = 0;
bool turbPoint1Set = false;
float turbPoint1Mv = 0.0f;
float turbPoint1Ntu = 0.0f;

// -- TDS sensor + calibration (runtime values, saved in namespace "tdscal") --
#define TDS_SAMPLES            300   // 300 x 10 ms = 3 s window
#define TDS_SAMPLE_INTERVAL_MS 10
#define TDS_TRIM               60
#define TDS_MIN_RAW_EC         50.0f
#define TDS_MIN_K              0.25f
#define TDS_MAX_K              4.0f

int tdsReadings[TDS_SAMPLES];
int tdsSampleIndex = 0;
unsigned long lastTdsSampleMs = 0;
#define TDS_MIN_SEPARATION_EC  50.0f

float tdsK = 1.0f;     // slope
float tdsB = 0.0f;     // offset (uS/cm), non-zero after a two-point calibration
float tempC = 25.0f;
bool tdsPoint1Set = false;
float tdsPoint1Raw = 0.0f;
float tdsPoint1Ec = 0.0f;

// -- pH sensor + calibration --
// Recalibrated values: 37.329 pH/V -> 0.037329 pH/mV, intercept -59.680
#define PH_SAMPLES            100   // 100 x 20 ms = 2 s window
#define PH_TRIM               20
#define PH_SAMPLE_INTERVAL_MS 20
#define PH_MV_MIN             100
#define PH_MV_MAX             3100
#define PH_MIN_SEPARATION_MV  100
#define PH_DEFAULT_SLOPE     0.037329f
#define PH_DEFAULT_INTERCEPT  -59.680f

int phReadings[PH_SAMPLES];
int phSampleIndex = 0;
unsigned long lastPhSampleMs = 0;

float phSlope = PH_DEFAULT_SLOPE;
float phIntercept = PH_DEFAULT_INTERCEPT;
bool phPoint1Set = false;
float phPoint1Mv = 0.0f;
float phPoint1Ph = 0.0f;

#define TANK_HEIGHT_CM 32.8f

unsigned long lastSampleMs = 0;
const unsigned long SAMPLE_INTERVAL_MS = 3000;

float latestPH = 7.0f;
float latestPHVoltage = 0.0f;
float latestTurbidity = 0.0f;
float latestTurbidityVoltage = 0.0f;
float latestTDS = 0.0f;
float latestTDSVoltage = 0.0f;
float latestWaterLevel = 0.0f;

bool systemEnabled = true;
bool liveMode = false;

const char* PAGE_HEAD = R"rawliteral(<!DOCTYPE html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>WiFi Setup</title><style>body{font-family:sans-serif;max-width:420px;margin:2rem auto;padding:0 1rem}input,button{width:100%;padding:.7rem;margin:.4rem 0;box-sizing:border-box;font-size:1rem}button{background:#0a84ff;color:#fff;border:0;border-radius:6px}a{display:block;text-align:center;margin-top:1rem}#st{padding:12px;border-radius:8px;background:#eee;margin:12px 0;word-break:break-all}#st.ok{background:#d9f7d9}#st.err{background:#fbdada}#st:empty{display:none}</style></head><body>)rawliteral";

const char* STATUS_SCRIPT = R"rawliteral(<script>var st=document.getElementById('st'),t;function poll(){fetch('/status').then(function(r){return r.json()}).then(function(j){if(j.connected){st.className='ok';st.textContent='Connected to '+j.ssid+'. IP address: '+j.ip+' (or '+j.host+')';clearInterval(t)}else if(j.connecting){st.className='';st.textContent='Connecting...'}else if(j.error){st.className='err';st.textContent=j.error;clearInterval(t)}else{st.className='';st.textContent=''}}).catch(function(){if(st.textContent!=='')st.textContent='Waiting for the setup network to reconnect...'})}poll();t=setInterval(poll,2000)</script>)rawliteral";

float clampFloat(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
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

void handleResetButton() {
  static unsigned long pressedAt = 0;
  if (digitalRead(RESET_PIN) == LOW) {
    if (pressedAt == 0) {
      pressedAt = millis();
    } else if (millis() - pressedAt >= RESET_HOLD_MS) {
      clearCredentials();
      Serial.println("WiFi credentials cleared");
      delay(200);
      ESP.restart();
    }
  } else {
    pressedAt = 0;
  }
}

bool connectSaved() {
  prefs.begin("wifi", true);
  String ssid = prefs.getString("ssid", "");
  String pass = prefs.getString("pass", "");
  prefs.end();

  if (ssid.length() == 0) return false;

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.begin(ssid.c_str(), pass.c_str());

  Serial.print("Connecting to WiFi");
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
  bool up = WiFi.status() == WL_CONNECTED && connectedAtMs != 0;
  if (up && ipServedAtMs == 0) ipServedAtMs = millis();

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
  server.sendHeader("Location", "http://" + WiFi.softAPIP().toString() + "/", true);
  server.send(302, "text/plain", "");
}

void portalTask() {
  if (pendingConnect && (long)(millis() - pendingConnectAtMs) >= 0) {
    pendingConnect = false;
    connectingNew = true;
    connectStartMs = millis();
    WiFi.setHostname(HOSTNAME);
    WiFi.begin(pendingSsid.c_str(), pendingPass.c_str());
    return;
  }

  if (connectingNew) {
    if (WiFi.status() == WL_CONNECTED) {
      connectingNew = false;
      lastError = "";
      prefs.begin("wifi", false);
      prefs.putString("ssid", pendingSsid);
      prefs.putString("pass", pendingPass);
      prefs.end();
      connectedAtMs = millis();
      Serial.println(WiFi.localIP());
    } else if (millis() - connectStartMs > CONNECT_TIMEOUT_MS) {
      connectingNew = false;
      WiFi.disconnect();
      lastError = "Could not connect. Check the password and try again.";
    }
    return;
  }

  if (connectedAtMs != 0) {
    bool shown = ipServedAtMs != 0 && millis() - ipServedAtMs > IP_SHOW_MS;
    bool expired = millis() - connectedAtMs > IP_TIMEOUT_MS;
    if (shown || expired) {
      delay(200);
      ESP.restart();
    }
  }
}

void startPortal() {
  portalMode = true;

  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID);
  delay(500);

  scanNetworks();

  dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());

  server.on("/", HTTP_GET, handlePortalRoot);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/status", HTTP_GET, handleStatus);
  server.onNotFound(handlePortalRedirect);
  server.begin();

  Serial.print("Setup portal started. Connect to \"");
  Serial.print(AP_SSID);
  Serial.print("\" and open ");
  Serial.println(WiFi.softAPIP());
}

float readWaterLevelCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000);

  float distanceCm = duration * 0.01715f;
  float waterLevelCm = TANK_HEIGHT_CM - distanceCm;

  if (duration == 0 || waterLevelCm < 0) {
    waterLevelCm = 0;
  }

  return waterLevelCm;
}

float readVoltageMilliVolts(uint8_t pin, int samples = 10) {
  uint32_t sum = 0;
  for (int i = 0; i < samples; i++) {
    sum += analogRead(pin);
    delay(5);
  }
  float avg = sum / (float)samples;
  return (avg / ADC_RESOLUTION) * VREF;
}

float readVoltageVolts(uint8_t pin, int samples = 10) {
  return readVoltageMilliVolts(pin, samples) / 1000.0f;
}

void initPhSampling() {
  for (int i = 0; i < PH_SAMPLES; i++) {
    phReadings[i] = analogReadMilliVolts(PH_PIN);
  }
  phSampleIndex = 0;
  lastPhSampleMs = millis();
}

void samplePH() {
  if (millis() - lastPhSampleMs > PH_SAMPLE_INTERVAL_MS) {
    lastPhSampleMs = millis();
    phReadings[phSampleIndex++] = analogReadMilliVolts(PH_PIN);
    if (phSampleIndex == PH_SAMPLES) phSampleIndex = 0;
  }
}

float averagePhMilliVolts() {
  static int sorted[PH_SAMPLES];
  for (int i = 0; i < PH_SAMPLES; i++) sorted[i] = phReadings[i];
  for (int i = 1; i < PH_SAMPLES; i++) {
    int key = sorted[i];
    int j = i - 1;
    while (j >= 0 && sorted[j] > key) {
      sorted[j + 1] = sorted[j];
      j--;
    }
    sorted[j + 1] = key;
  }
  long sum = 0;
  for (int i = PH_TRIM; i < PH_SAMPLES - PH_TRIM; i++) sum += sorted[i];
  return sum / (float)(PH_SAMPLES - 2 * PH_TRIM);
}

// -- pH calibration persistence (namespace "ph", keys "slope" / "icpt") --
void printPhCalibration() {
  Serial.print("Calibration -> slope: ");
  Serial.print(phSlope * 1000.0f, 3);
  Serial.print(" pH/V  intercept: ");
  Serial.println(phIntercept, 3);
}

void loadPhCalibration() {
  prefs.begin("ph", true);
  phSlope = prefs.getFloat("slope", PH_DEFAULT_SLOPE);
  phIntercept = prefs.getFloat("icpt", PH_DEFAULT_INTERCEPT);
  prefs.end();
  printPhCalibration();
}

void savePhCalibration() {
  prefs.begin("ph", false);
  prefs.putFloat("slope", phSlope);
  prefs.putFloat("icpt", phIntercept);
  prefs.end();
  Serial.println("Calibration saved.");
}

void handlePhCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  float voltage = averagePhMilliVolts();

  if (cmd.startsWith("cal1 ") || cmd.startsWith("cal2 ")) {
    float refPh = cmd.substring(5).toFloat();
    if (refPh <= 0 || refPh > 14) {
      Serial.println("Invalid pH value");
      return;
    }
    if (voltage < PH_MV_MIN || voltage > PH_MV_MAX) {
      Serial.println("No valid reading, check probe");
      return;
    }

    if (cmd.startsWith("cal1 ")) {
      phPoint1Mv = voltage;
      phPoint1Ph = refPh;
      phPoint1Set = true;
      Serial.print("Point 1 saved: ");
      Serial.print((int)voltage);
      Serial.print(" mV = pH ");
      Serial.println(refPh, 2);
    } else {
      if (!phPoint1Set) {
        Serial.println("Run cal1 first");
        return;
      }
      if (fabs(voltage - phPoint1Mv) < PH_MIN_SEPARATION_MV) {
        Serial.println("Points too close, use a different solution");
        return;
      }

      float newSlope = (refPh - phPoint1Ph) / (voltage - phPoint1Mv);
      if (newSlope <= 0) {
        Serial.println("Invalid slope, check readings");
        return;
      }

      phSlope = newSlope;
      phIntercept = phPoint1Ph - phSlope * phPoint1Mv;
      phPoint1Set = false;
      savePhCalibration();
      printPhCalibration();
      applyCalibrationNow();
    }
  } else if (cmd.startsWith("offset ")) {
    float shift = cmd.substring(7).toFloat();
    phIntercept += shift;
    savePhCalibration();
    printPhCalibration();
    applyCalibrationNow();
  } else if (cmd == "clear") {
    phSlope = PH_DEFAULT_SLOPE;
    phIntercept = PH_DEFAULT_INTERCEPT;
    phPoint1Set = false;
    prefs.begin("ph", false);
    prefs.clear();
    prefs.end();
    Serial.println("Calibration cleared, defaults restored.");
    printPhCalibration();
    applyCalibrationNow();
  } else {
    Serial.println("Unknown command (use: cal1 <pH>, cal2 <pH>, offset <delta>, clear)");
  }
}

float readPHValue() {
  float mv = averagePhMilliVolts();
  latestPHVoltage = mv;

  if (mv < PH_MV_MIN || mv > PH_MV_MAX) return latestPH;

  float ph = phSlope * mv + phIntercept;

  return clampFloat(ph, 0.0f, 14.0f);
}

void initTurbiditySampling() {
  for (int i = 0; i < TURB_SAMPLES; i++) {
    turbReadings[i] = analogReadMilliVolts(TURBIDITY_PIN);
  }
  turbSampleIndex = 0;
  lastTurbSampleMs = millis();
}

void sampleTurbidity() {
  if (millis() - lastTurbSampleMs > TURB_SAMPLE_INTERVAL_MS) {
    lastTurbSampleMs = millis();
    turbReadings[turbSampleIndex++] = analogReadMilliVolts(TURBIDITY_PIN);
    if (turbSampleIndex == TURB_SAMPLES) turbSampleIndex = 0;
  }
}

float averageTurbidityMilliVolts() {
  static int sorted[TURB_SAMPLES];
  for (int i = 0; i < TURB_SAMPLES; i++) sorted[i] = turbReadings[i];
  for (int i = 1; i < TURB_SAMPLES; i++) {
    int key = sorted[i];
    int j = i - 1;
    while (j >= 0 && sorted[j] > key) {
      sorted[j + 1] = sorted[j];
      j--;
    }
    sorted[j + 1] = key;
  }
  long sum = 0;
  for (int i = TURB_TRIM_COUNT; i < TURB_SAMPLES - TURB_TRIM_COUNT; i++) sum += sorted[i];
  return sum / (float)(TURB_SAMPLES - 2 * TURB_TRIM_COUNT);
}

float readTurbidityValue() {
  // Uses the live filtered voltage + the CURRENT slope/intercept, so calibration
  // changes show up on the very next read.
  if (!turbFilterReady) return latestTurbidity;
  float ntu = turbSlope * turbFiltered + turbIntercept;
  return clampFloat(ntu, 0.0f, TURB_REPORT_MAX_NTU);
}

// ================= TDS =================
void initTdsSampling() {
  for (int i = 0; i < TDS_SAMPLES; i++) {
    tdsReadings[i] = analogReadMilliVolts(TDS_PIN);
  }
  tdsSampleIndex = 0;
  lastTdsSampleMs = millis();
}

void sampleTds() {
  if (millis() - lastTdsSampleMs > TDS_SAMPLE_INTERVAL_MS) {
    lastTdsSampleMs = millis();
    tdsReadings[tdsSampleIndex++] = analogReadMilliVolts(TDS_PIN);
    if (tdsSampleIndex == TDS_SAMPLES) tdsSampleIndex = 0;
  }
}

float averageTdsMilliVolts() {
  static int sorted[TDS_SAMPLES];
  for (int i = 0; i < TDS_SAMPLES; i++) sorted[i] = tdsReadings[i];
  for (int i = 1; i < TDS_SAMPLES; i++) {
    int key = sorted[i];
    int j = i - 1;
    while (j >= 0 && sorted[j] > key) {
      sorted[j + 1] = sorted[j];
      j--;
    }
    sorted[j + 1] = key;
  }
  long sum = 0;
  for (int i = TDS_TRIM; i < TDS_SAMPLES - TDS_TRIM; i++) sum += sorted[i];
  return sum / (float)(TDS_SAMPLES - 2 * TDS_TRIM);
}

// EC before the calibration factor, with temperature compensation
float tdsEcRaw(float mv) {
  float volt = mv / 1000.0f;
  float comp = 1.0f + 0.02f * (tempC - 25.0f);
  float cv = volt / comp;
  float ec = 133.42f * cv * cv * cv - 255.86f * cv * cv + 857.39f * cv;
  return ec > 0 ? ec : 0;
}

// Calibrated EC (uS/cm). K and B are applied live.
float tdsCalibratedEc(float mv) {
  if (mv < TDS_MIN_V * 1000.0f) return 0.0f;
  float ec = tdsEcRaw(mv) * tdsK + tdsB;
  return ec > 0 ? ec : 0;
}

float readTDSValue() {
  float mv = averageTdsMilliVolts();
  latestTDSVoltage = mv;
  return clampFloat(tdsCalibratedEc(mv) * 0.5f, 0.0f, 2000.0f);
}

void loadTdsCalibration() {
  prefs.begin("tdscal", true);
  tdsK = prefs.getFloat("k", 1.0f);
  tdsB = prefs.getFloat("b", 0.0f);
  prefs.end();
}

void saveTdsCalibration() {
  prefs.begin("tdscal", false);
  prefs.putFloat("k", tdsK);
  prefs.putFloat("b", tdsB);
  prefs.end();
}

// ================= Turbidity live filter + calibration =================
void loadTurbCalibration() {
  prefs.begin("turb", true);
  turbSlope = prefs.getFloat("slope", TURB_DEFAULT_SLOPE);
  turbIntercept = prefs.getFloat("icpt", TURB_DEFAULT_INTERCEPT);
  prefs.end();
}

void saveTurbCalibration() {
  prefs.begin("turb", false);
  prefs.putFloat("slope", turbSlope);
  prefs.putFloat("icpt", turbIntercept);
  prefs.end();
}

void updateTurbidityFilter() {
  if (millis() - lastTurbUpdateMs < TURB_UPDATE_INTERVAL_MS) return;
  lastTurbUpdateMs = millis();

  float avg = averageTurbidityMilliVolts();
  bool valid = avg >= TURB_MV_MIN && avg <= TURB_MV_MAX;
  if (valid) {
    if (!turbFilterReady) {
      turbFiltered = avg;
      turbFilterReady = true;
    } else {
      turbFiltered += TURB_FILTER_ALPHA * (avg - turbFiltered);
    }
    turbHistory[turbHistoryIndex] = turbFiltered;
    turbHistoryIndex = (turbHistoryIndex + 1) % TURB_STABLE_WINDOW;
    if (turbHistoryCount < TURB_STABLE_WINDOW) turbHistoryCount++;
    latestTurbidityVoltage = turbFiltered;
  } else {
    turbFilterReady = false;
    turbHistoryCount = 0;
    turbHistoryIndex = 0;
    latestTurbidityVoltage = avg;
  }
}

float turbSpreadMv() {
  if (turbHistoryCount == 0) return 0.0f;
  float highest = turbHistory[0];
  float lowest = turbHistory[0];
  for (int i = 1; i < turbHistoryCount; i++) {
    if (turbHistory[i] > highest) highest = turbHistory[i];
    if (turbHistory[i] < lowest) lowest = turbHistory[i];
  }
  return highest - lowest;
}

bool turbIsStable() {
  return millis() >= TURB_WARMUP_MS && turbHistoryCount >= TURB_STABLE_WINDOW &&
         turbSpreadMv() <= TURB_STABLE_MV;
}

// ================= Serial command handling =================
bool parseNumber(String text, float &value) {
  text.trim();
  if (text.length() == 0) return false;
  char first = text.charAt(0);
  if (!(isDigit(first) || first == '.' || first == '-')) return false;
  value = text.toFloat();
  return true;
}

void splitCommand(const String& line, String& name, String& arg) {
  String s = line;
  s.trim();
  int sp = s.indexOf(' ');
  if (sp < 0) {
    name = s;
    arg = "";
  } else {
    name = s.substring(0, sp);
    arg = s.substring(sp + 1);
    arg.trim();
  }
  name.toLowerCase();
}

// Re-reads every sensor with the new calibration, prints the result and pushes
// it to Firebase right away (no waiting for the next 3 s cycle, no reboot).
void applyCalibrationNow() {
  latestPH = readPHValue();
  latestTurbidity = readTurbidityValue();
  latestTDS = readTDSValue();
  Serial.printf(">> Now reads: pH %.2f | Turbidity %.2f NTU | TDS %.0f ppm\n",
                latestPH, latestTurbidity, latestTDS);
  pushToFirebase();
}

void printTurbCalibration() {
  Serial.printf(">> Turbidity slope: %.3f NTU/V  intercept: %.3f\n", turbSlope * 1000.0f, turbIntercept);
}

void printStatus() {
  Serial.println();
  Serial.println("---------- Calibration status ----------");
  printPhCalibration();
  printTurbCalibration();
  Serial.printf(">> Turbidity: %.0f mV, spread %.1f mV, %s\n",
                turbFiltered, turbSpreadMv(),
                !turbFilterReady ? "no signal" :
                millis() < TURB_WARMUP_MS ? "warming up" :
                turbIsStable() ? "stable" : "settling");
  Serial.printf(">> TDS: K = %.5f  B = %.2f  temp = %.1f C  (%.0f mV)\n", tdsK, tdsB, tempC, averageTdsMilliVolts());
  Serial.println("----------------------------------------");
  Serial.println();
}

void printHelp() {
  Serial.println();
  Serial.println("==================== COMMANDS ====================");
  Serial.println("pH:");
  Serial.println("  ph cal1 <pH>      point 1 (e.g. ph cal1 7.00)");
  Serial.println("  ph cal2 <pH>      point 2, computes + saves slope/intercept");
  Serial.println("  ph offset <d>     shift intercept by d");
  Serial.println("  ph clear          restore defaults");
  Serial.println("Turbidity (wait for 'stable' in live mode, or add 'force' to cal1/cal2/adj):");
  Serial.println("  turb cal1 <NTU>   point 1");
  Serial.println("  turb cal2 <NTU>   point 2, computes + saves slope/intercept");
  Serial.println("  turb adj <NTU>    one-point fix, keeps slope");
  Serial.println("  ... force         skip the stability check, e.g. turb cal2 0 force");
  Serial.println("  turb offset <d>   shift intercept by d");
  Serial.println("  turb clear        restore defaults");
  Serial.println("TDS (use two different solutions, e.g. 84 and 1413 uS/cm):");
  Serial.println("  tds cal1 <uS>     point 1 (add 'ppm' for ppm: tds cal1 412 ppm)");
  Serial.println("  tds cal2 <uS>     point 2, computes + saves slope K and offset B");
  Serial.println("  tds ec <uS>       one-point fix (sets K, resets B to 0)");
  Serial.println("  tds ppm <ppm>     one-point fix from a ppm meter");
  Serial.println("  tds temp <C>      solution temperature");
  Serial.println("  tds clear         reset K to 1.0 and B to 0");
  Serial.println("General:");
  Serial.println("  live on|off       1 line/second with all sensors while calibrating");
  Serial.println("  show              print all calibration values");
  Serial.println("  help              this list");
  Serial.println("(bare cal1/cal2/offset/clear still work and apply to pH)");
  Serial.println("==================================================");
  Serial.println();
}

void handleTurbCommand(String cmd) {
  String name, arg;
  splitCommand(cmd, name, arg);

  if (name == "cal1" || name == "cal2" || name == "adj") {
    // Optional trailing "force" skips the stability check (e.g. turb cal2 0 force)
    bool force = arg.endsWith("force");
    if (force) {
      arg = arg.substring(0, arg.length() - 5);
      arg.trim();
    }
    float refNtu;
    if (!parseNumber(arg, refNtu) || refNtu < 0 || refNtu > TURB_MAX_NTU) {
      Serial.println(">> Invalid NTU value");
      return;
    }
    if (!turbFilterReady) {
      Serial.println(">> No valid reading, check sensor");
      return;
    }
    if (!turbIsStable()) {
      if (!force) {
        Serial.println(">> Not stable yet. Wait for 'stable' (use: live on), or add 'force', e.g. turb cal2 0 force");
        return;
      }
      Serial.printf(">> WARNING: forcing calibration while not stable (spread %.0f mV)\n", turbSpreadMv());
    }

    if (name == "cal1") {
      turbPoint1Mv = turbFiltered;
      turbPoint1Ntu = refNtu;
      turbPoint1Set = true;
      Serial.printf(">> Point 1 saved: %.0f mV = %.2f NTU\n", turbFiltered, refNtu);
    } else if (name == "cal2") {
      if (!turbPoint1Set) {
        Serial.println(">> Run turb cal1 first");
        return;
      }
      if (fabs(turbFiltered - turbPoint1Mv) < TURB_MIN_SEPARATION) {
        Serial.println(">> Points too close, use a different solution");
        return;
      }
      float newSlope = (refNtu - turbPoint1Ntu) / (turbFiltered - turbPoint1Mv);
      if (newSlope >= 0) {
        Serial.println(">> Invalid slope, voltage should drop as turbidity rises");
        return;
      }
      turbSlope = newSlope;
      turbIntercept = turbPoint1Ntu - turbSlope * turbPoint1Mv;
      turbPoint1Set = false;
      saveTurbCalibration();
      Serial.println(">> Turbidity calibration saved");
      printTurbCalibration();
      applyCalibrationNow();
    } else {  // adj
      float shift = refNtu - (turbSlope * turbFiltered + turbIntercept);
      turbIntercept += shift;
      saveTurbCalibration();
      Serial.printf(">> Adjusted by %.2f NTU\n", shift);
      printTurbCalibration();
      applyCalibrationNow();
    }
  } else if (name == "offset") {
    float shift;
    if (!parseNumber(arg, shift)) {
      Serial.println(">> Invalid offset value");
      return;
    }
    turbIntercept += shift;
    saveTurbCalibration();
    Serial.println(">> Offset applied");
    printTurbCalibration();
    applyCalibrationNow();
  } else if (name == "clear") {
    turbSlope = TURB_DEFAULT_SLOPE;
    turbIntercept = TURB_DEFAULT_INTERCEPT;
    turbPoint1Set = false;
    prefs.begin("turb", false);
    prefs.clear();
    prefs.end();
    Serial.println(">> Turbidity calibration cleared, defaults restored");
    printTurbCalibration();
    applyCalibrationNow();
  } else {
    Serial.println(">> Unknown turb command. Type help.");
  }
}

bool parseTdsReference(String arg, float &ec) {
  arg.trim();
  bool isPpm = arg.endsWith("ppm");
  if (isPpm) arg = arg.substring(0, arg.length() - 3);
  float v;
  if (!parseNumber(arg, v) || !(v > 0)) return false;
  ec = isPpm ? v * 2.0f : v;
  return true;
}

// One-point: scales the curve (K only) and clears the offset.
void calibrateTds(float refEc) {
  float mv = averageTdsMilliVolts();
  float raw = tdsEcRaw(mv);
  if (raw < TDS_MIN_RAW_EC) {
    Serial.printf(">> ERROR: sensor reads only %.1f uS/cm at %.1f mV. Check the probe is in the solution and the wiring.\n", raw, mv);
    return;
  }
  float k = refEc / raw;
  if (k < TDS_MIN_K || k > TDS_MAX_K) {
    Serial.printf(">> ERROR: factor %.4f is out of range (%.2f to %.2f). Check the solution value, temperature and wiring.\n", k, TDS_MIN_K, TDS_MAX_K);
    return;
  }
  tdsK = k;
  tdsB = 0.0f;
  tdsPoint1Set = false;
  saveTdsCalibration();
  Serial.printf(">> One-point calibration at %.1f mV. Reference: %.1f uS/cm (%.1f ppm)\n", mv, refEc, refEc * 0.5f);
  Serial.printf(">> K = %.5f  B = 0  (saved to flash)\n", tdsK);
  applyCalibrationNow();
}

void handleTdsCommand(String cmd) {
  String name, arg;
  splitCommand(cmd, name, arg);
  float val = arg.length() ? arg.toFloat() : NAN;

  if (name == "cal1" || name == "cal2") {
    float refEc;
    if (!parseTdsReference(arg, refEc)) {
      Serial.println(">> ERROR: enter the EC, e.g. tds cal1 84   or   tds cal1 42 ppm");
      return;
    }
    float mv = averageTdsMilliVolts();
    float raw = tdsEcRaw(mv);
    if (raw < TDS_MIN_RAW_EC) {
      Serial.printf(">> ERROR: sensor reads only %.1f uS/cm at %.1f mV. Check the probe and wiring.\n", raw, mv);
      return;
    }
    if (name == "cal1") {
      tdsPoint1Raw = raw;
      tdsPoint1Ec = refEc;
      tdsPoint1Set = true;
      Serial.printf(">> Point 1 saved: raw %.1f uS/cm (%.0f mV) = %.1f uS/cm\n", raw, mv, refEc);
    } else {
      if (!tdsPoint1Set) {
        Serial.println(">> Run tds cal1 first");
        return;
      }
      if (fabs(raw - tdsPoint1Raw) < TDS_MIN_SEPARATION_EC) {
        Serial.println(">> Points too close, use a different solution");
        return;
      }
      float newK = (refEc - tdsPoint1Ec) / (raw - tdsPoint1Raw);
      if (newK < TDS_MIN_K || newK > TDS_MAX_K) {
        Serial.printf(">> ERROR: slope %.4f is out of range (%.2f to %.2f). Check solution values and wiring.\n", newK, TDS_MIN_K, TDS_MAX_K);
        return;
      }
      tdsK = newK;
      tdsB = tdsPoint1Ec - tdsK * tdsPoint1Raw;
      tdsPoint1Set = false;
      saveTdsCalibration();
      Serial.printf(">> TDS two-point calibration saved. K = %.5f  B = %.2f\n", tdsK, tdsB);
      applyCalibrationNow();
    }
  } else if (name == "ec") {
    if (!(val > 0)) {
      Serial.println(">> ERROR: enter the EC in uS/cm, e.g. tds ec 1413");
      return;
    }
    calibrateTds(val);
  } else if (name == "ppm") {
    if (!(val > 0)) {
      Serial.println(">> ERROR: enter the meter ppm, e.g. tds ppm 412");
      return;
    }
    calibrateTds(val * 2.0f);
  } else if (name == "temp") {
    if (!(val >= 0.0f && val <= 60.0f)) {
      Serial.println(">> ERROR: enter a temperature between 0 and 60, e.g. tds temp 27.5");
      return;
    }
    tempC = val;
    Serial.printf(">> Temperature set to %.1f C\n", tempC);
    applyCalibrationNow();
  } else if (name == "clear") {
    tdsK = 1.0f;
    tdsB = 0.0f;
    tdsPoint1Set = false;
    saveTdsCalibration();
    Serial.println(">> TDS calibration reset (K = 1.0, B = 0)");
    applyCalibrationNow();
  } else {
    Serial.println(">> Unknown tds command. Type help.");
  }
}

void handleSerialCommand(String line) {
  line.trim();
  if (line.length() == 0) return;

  String name, arg;
  splitCommand(line, name, arg);
  String lowerArg = arg;
  lowerArg.toLowerCase();

  if (name == "ph") {
    handlePhCommand(lowerArg);
  } else if (name == "turb") {
    handleTurbCommand(lowerArg);
  } else if (name == "tds") {
    handleTdsCommand(lowerArg);
  } else if (name == "live") {
    if (lowerArg == "on" || lowerArg == "1") liveMode = true;
    else if (lowerArg == "off" || lowerArg == "0") liveMode = false;
    else liveMode = !liveMode;
    Serial.println(liveMode ? ">> Live mode ON (1 line/second)" : ">> Live mode OFF");
  } else if (name == "show") {
    printStatus();
  } else if (name == "help") {
    printHelp();
  } else if (name == "cal1" || name == "cal2" || name == "offset" || name == "clear") {
    String lower = line;
    lower.toLowerCase();
    Serial.println(">> (applying to pH)");
    handlePhCommand(lower);
  } else {
    Serial.println(">> Unknown command. Type help.");
  }
}

void printLiveLine() {
  static unsigned long lastLiveMs = 0;
  if (millis() - lastLiveMs < 1000) return;
  lastLiveMs = millis();

  float phMv = averagePhMilliVolts();
  float ph = readPHValue();
  float turbNtu = turbFilterReady ? max(0.0f, turbSlope * turbFiltered + turbIntercept) : 0.0f;
  const char* turbState = !turbFilterReady ? "no signal" :
                          millis() < TURB_WARMUP_MS ? "warming up" :
                          turbIsStable() ? "stable" : "settling";
  float tdsMv = averageTdsMilliVolts();
  float ec = tdsCalibratedEc(tdsMv);

  Serial.printf("[live] pH %.2f (%.0f mV) | Turb %.2f NTU (%.0f mV, spread %.0f, %s) | TDS %.0f ppm / %.0f uS (%.0f mV, K %.4f, B %.1f)\n",
                ph, phMv, turbNtu, turbFiltered, turbSpreadMv(), turbState,
                ec * 0.5f, ec, tdsMv, tdsK, tdsB);
}

float weights[4] = {-0.71863848, -0.56566994, 0.73802914, -1.28926102};
float bias = 88.73732907365545;

float mean_vals[4] = {249.621741, 4.99600086, 7.25006217, 2.75361437};
float scale_vals[4] = {144.26961376, 2.87686273, 0.72235594, 1.29209535};

float predictEfficiency(float tds, float turb, float ph, float level) {
  float x1 = (tds - mean_vals[0]) / scale_vals[0];
  float x2 = (turb - mean_vals[1]) / scale_vals[1];
  float x3 = (ph - mean_vals[2]) / scale_vals[2];
  float x4 = (level - mean_vals[3]) / scale_vals[3];

  return (weights[0]*x1) +
         (weights[1]*x2) +
         (weights[2]*x3) +
         (weights[3]*x4) +
         bias;
}

float sigmoid(float z) {
  return 1.0 / (1.0 + exp(-z));
}

int predictClass(float tds, float turb, float ph, float level) {
  float z = predictEfficiency(tds, turb, ph, level);
  float prob = sigmoid(z);
  return (prob >= 0.5) ? 1 : 0;
}

int predictFinalClass(float tds, float turb, float ph, float level) {
  if (tds < 600.0f &&
      turb < 5.0f &&
      ph >= 6.5f && ph <= 8.5f) {
    return 0;
  }

  return predictClass(tds, turb, ph, level);
}

void handleLatestSensorData() {
  float efficiency = predictEfficiency(latestTDS, latestTurbidity, latestPH, latestWaterLevel);
  int prediction = predictFinalClass(latestTDS, latestTurbidity, latestPH, latestWaterLevel);

  String json = "{";
  json += "\"timestamp\":" + String((unsigned long long)millis()) + ",";
  json += "\"turbidity\":" + String(latestTurbidity, 2) + ",";
  json += "\"ph\":" + String(latestPH, 2) + ",";
  json += "\"tds\":" + String(latestTDS, 0) + ",";
  json += "\"waterLevelCm\":" + String(latestWaterLevel, 2) + ",";
  json += "\"efficiency\":" + String(efficiency, 4) + ",";
  json += "\"prediction\":" + String(prediction);
  json += "}";

  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", json);
}

void handleRoot() {
  server.send(200, "text/plain", "ESP32 Water Quality API with ML");
}

void handleSystemPower() {
  if (!server.hasArg("on")) {
    server.send(400, "text/plain", "Missing 'on' query parameter (use on=1 or on=0).");
    return;
  }

  String onArg = server.arg("on");
  bool enabled = (onArg == "1" || onArg == "true" || onArg == "on");
  systemEnabled = enabled;

  String json = "{\"systemEnabled\":";
  json += enabled ? "true" : "false";
  json += "}";
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Cache-Control", "no-cache");
  server.send(200, "application/json", json);
}

void initFirebase() {
  if (firebaseInitialized) return;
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

void pushToFirebase() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (!Firebase.ready()) {
    Serial.println("[Firebase] Not ready yet, waiting for auth token.");
    return;
  }

  float efficiency = predictEfficiency(latestTDS, latestTurbidity, latestPH, latestWaterLevel);
  int prediction = predictFinalClass(latestTDS, latestTurbidity, latestPH, latestWaterLevel);

  FirebaseJson json;
  json.set("turbidity", latestTurbidity);
  json.set("ph", latestPH);
  json.set("tds", latestTDS);
  json.set("waterLevelCm", latestWaterLevel);
  json.set("efficiency", efficiency);
  json.set("prediction", prediction);
  json.set("serverTimestamp", "{.sv:\"timestamp\"}");

  if (Firebase.RTDB.setJSON(&fbdo, "/aquapave/filter", &json)) {
    Serial.println("[Firebase] Filter telemetry pushed successfully.");
  } else {
    Serial.print("[Firebase] Push failed: ");
    Serial.println(fbdo.errorReason());
  }
}

void updateSensors() {
  latestPH = readPHValue();
  latestTurbidity = readTurbidityValue();
  latestTDS = readTDSValue();
  latestWaterLevel = readWaterLevelCm();

  if (liveMode) {  // calibrating: the [live] line replaces the verbose block
    pushToFirebase();
    return;
  }

  Serial.println("------ Water Quality ------");
  Serial.print("pH: "); Serial.println(latestPH, 2);
  Serial.print("pH Voltage (mV): "); Serial.println(latestPHVoltage, 0);
  if (latestPHVoltage < PH_MV_MIN || latestPHVoltage > PH_MV_MAX) {
    Serial.println("pH probe: no signal, holding last value");
  }
  Serial.print("Turbidity: "); Serial.println(latestTurbidity, 2);
  Serial.print("Turbidity Voltage (mV): "); Serial.println(latestTurbidityVoltage, 0);
  if (latestTurbidityVoltage < TURB_MV_MIN || latestTurbidityVoltage > TURB_MV_MAX) {
    Serial.println("Turbidity sensor: out of range, holding last value");
  }
  Serial.print("TDS: "); Serial.println(latestTDS, 0);
  Serial.print("Water Level (cm): "); Serial.println(latestWaterLevel, 2);

  float efficiency = predictEfficiency(latestTDS, latestTurbidity, latestPH, latestWaterLevel);
  int prediction = predictFinalClass(latestTDS, latestTurbidity, latestPH, latestWaterLevel);

  Serial.print("Predicted Efficiency: ");
  Serial.println(efficiency);

  Serial.print("Prediction: ");
  if (prediction == 1) {
    Serial.println("CHANGE FILTER");
  } else {
    Serial.println("FILTER OKAY");
  }

  Serial.println("---------------------------");

  pushToFirebase();
}

void setup() {
  Serial.begin(115200);
  delay(2000);

  EEPROM.begin(32);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  analogSetPinAttenuation(PH_PIN, ADC_11db);
  analogSetPinAttenuation(TURBIDITY_PIN, ADC_11db);
  analogSetPinAttenuation(TDS_PIN, ADC_11db);
  loadPhCalibration();
  loadTurbCalibration();
  loadTdsCalibration();
  initPhSampling();
  initTurbiditySampling();
  initTdsSampling();

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(RESET_PIN, INPUT_PULLUP);

  if (!connectSaved()) {
    startPortal();
    return;
  }

  Serial.println("Type 'help' for calibration commands.");
  Serial.println("Connected!");
  Serial.print("IP Address: ");
  Serial.println(WiFi.localIP());

  if (MDNS.begin(HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
    Serial.print("Hostname: ");
    Serial.print(HOSTNAME);
    Serial.println(".local");
  }

  initFirebase();

  server.on("/", handleRoot);
  server.on("/api/sensors/latest", HTTP_GET, handleLatestSensorData);
  server.on("/api/system/power", HTTP_GET, handleSystemPower);
  server.begin();

  Serial.println("Server started!");

  updateSensors();
}

void loop() {
  handleResetButton();

  if (portalMode) {
    portalTask();
    dnsServer.processNextRequest();
    server.handleClient();
    return;
  }

  static unsigned long lastReconnectMs = 0;
  if (WiFi.status() != WL_CONNECTED && millis() - lastReconnectMs >= RECONNECT_INTERVAL_MS) {
    lastReconnectMs = millis();
    WiFi.reconnect();
  }

  samplePH();
  sampleTurbidity();
  sampleTds();
  updateTurbidityFilter();

  if (Serial.available()) {
    handleSerialCommand(Serial.readStringUntil('\n'));
  }

  if (liveMode) printLiveLine();

  server.handleClient();

  if (systemEnabled && millis() - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    lastSampleMs = millis();
    updateSensors();
  }
}