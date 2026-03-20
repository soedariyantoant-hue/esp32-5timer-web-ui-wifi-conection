#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <RTClib.h>
#include <Preferences.h>
#include <Update.h>
#include <vector>
#include <FS.h>
#include <SPIFFS.h>
#include <esp_task_wdt.h>

// ================= PIN DEFINITIONS =================
#define SDA_PIN 21
#define SCL_PIN 22
#define RELAY_COUNT 5
#define MAX_LOG_SIZE 500
#define WDT_TIMEOUT 8

// ================= RELAY PINS =================
const int relayPins[RELAY_COUNT] = {27, 26, 25, 33, 32};
const char* defaultRelayNames[RELAY_COUNT] = {"Relay 1 (D27)", "Relay 2 (D26)", "Relay 3 (D25)", "Relay 4 (D33)", "Relay 5 (D32)"};

// ================= WIFI CONFIG =================
const char* ssid = "ESP32_SCADA_MASTER";
const char* password = "12345678";

// ================= LOGIN CREDENTIALS =================
const char* adminUser = "admin";
const char* adminPass = "1234";
const char* operatorUser = "operator";
const char* operatorPass = "1111";

// ================= STRUCTURES =================
struct Schedule {
  int onH, onM, offH, offM;
  bool enabled;
  String name;
  
  Schedule() : onH(0), onM(0), offH(0), offM(0), enabled(false), name("") {}
};

struct LogEntry {
  String timestamp;
  int channel;
  bool state;
  String source;
};

struct PatternSchedule {
  int startHour, startMinute;
  int stopHour, stopMinute;
  bool enabled;
  
  PatternSchedule() : startHour(7), startMinute(0), stopHour(18), stopMinute(30), enabled(false) {}
};

struct SystemStatus {
  bool rtcOk;
  bool patternActive;
  bool timerOnlyMode;
  unsigned long uptime;
  size_t freeHeap;
  uint32_t loopCount;
  int wifiClients;
  
  SystemStatus() : rtcOk(false), patternActive(false), timerOnlyMode(false), 
                   uptime(0), freeHeap(0), loopCount(0), wifiClients(0) {}
};

// ================= GLOBAL VARIABLES =================
bool relayState[RELAY_COUNT] = {false};
unsigned long relayRuntime[RELAY_COUNT] = {0};
String relayNames[RELAY_COUNT];

Schedule schedules[RELAY_COUNT];
int lastTriggerMinute[RELAY_COUNT] = {-1, -1, -1, -1, -1};
bool lastTriggerState[RELAY_COUNT] = {false, false, false, false, false}; // Untuk tracking state terakhir

PatternSchedule patternSched;
bool patternActive = false;
unsigned long patternStartSeconds = 0;

RTC_DS3231 rtc;
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
Preferences prefs;
SystemStatus sysStatus;
std::vector<LogEntry> logs;

unsigned long lastRuntimeUpdate = 0;
unsigned long lastSecond = 0;
unsigned long lastHealthCheck = 0;
unsigned long lastNotify = 0;

// ================= FUNCTION PROTOTYPES =================
void initRTC();
void initRelays();
void initWiFi();
void initWebServer();
void initSPIFFS();
void loadAllConfigs();
void saveAllConfigs();
void setRelay(int channel, bool state, const String& source = "manual");
void checkTimers();
void updatePatternMode();
void checkPatternSchedule();
void updateRuntime();
void addLog(int channel, bool state, const String& source);
void notifyClients();
void onWebSocketEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, 
                      AwsEventType type, void *arg, uint8_t *data, size_t len);
bool authenticateAdmin(AsyncWebServerRequest *request);
bool authenticateOperator(AsyncWebServerRequest *request);
bool authenticateAny(AsyncWebServerRequest *request);
void saveSchedules();
void loadSchedules();
void savePatternSchedule();
void loadPatternSchedule();
String formatTime(unsigned long seconds);
String getCurrentDateTime();
void checkSystemHealth();
int countEnabledSchedules();

// ================= INITIALIZATION FUNCTIONS =================
void initRTC() {
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  
  if (rtc.begin()) {
    if (rtc.lostPower()) {
      Serial.println("RTC lost power, setting to compile time");
      rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    }
    
    DateTime now = rtc.now();
    if (now.year() >= 2020 && now.year() <= 2030) {
      sysStatus.rtcOk = true;
      Serial.printf("RTC OK. Current time: %02d/%02d/%04d %02d:%02d:%02d\n",
                    now.day(), now.month(), now.year(),
                    now.hour(), now.minute(), now.second());
    } else {
      Serial.println("RTC returned invalid year!");
      sysStatus.rtcOk = false;
    }
  } else {
    Serial.println("RTC TIDAK DITEMUKAN!");
    sysStatus.rtcOk = false;
  }
}

void initRelays() {
  Serial.println("Initializing relays...");
  for (int i = 0; i < RELAY_COUNT; i++) {
    pinMode(relayPins[i], OUTPUT);
    digitalWrite(relayPins[i], LOW);
    relayNames[i] = defaultRelayNames[i];
    Serial.printf("  Relay %d: pin %d\n", i + 1, relayPins[i]);
  }
}

void initWiFi() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password);
  Serial.print("AP IP address: ");
  Serial.println(WiFi.softAPIP());
  Serial.print("AP SSID: ");
  Serial.println(ssid);
  Serial.print("AP Password: ");
  Serial.println(password);
}

void initSPIFFS() {
  if (!SPIFFS.begin(true)) {
    Serial.println("SPIFFS Mount Failed! But continuing without it...");
  } else {
    Serial.println("SPIFFS mounted successfully");
  }
}

// ================= CONFIGURATION MANAGEMENT =================
void loadSchedules() {
  prefs.begin("scada", true);
  for (int i = 0; i < RELAY_COUNT; i++) {
    schedules[i].onH = prefs.getInt(("onH" + String(i)).c_str(), 0);
    schedules[i].onM = prefs.getInt(("onM" + String(i)).c_str(), 0);
    schedules[i].offH = prefs.getInt(("offH" + String(i)).c_str(), 0);
    schedules[i].offM = prefs.getInt(("offM" + String(i)).c_str(), 0);
    schedules[i].enabled = prefs.getBool(("en" + String(i)).c_str(), false);
    schedules[i].name = prefs.getString(("name" + String(i)).c_str(), defaultRelayNames[i]);
    
    // Reset last trigger
    lastTriggerMinute[i] = -1;
    lastTriggerState[i] = false;
  }
  prefs.end();
  
  // Print loaded schedules for debugging
  Serial.println("Loaded schedules:");
  for (int i = 0; i < RELAY_COUNT; i++) {
    if (schedules[i].enabled) {
      Serial.printf("  Relay %d: ON %02d:%02d - OFF %02d:%02d\n", 
                    i+1, schedules[i].onH, schedules[i].onM, 
                    schedules[i].offH, schedules[i].offM);
    }
  }
}

void saveSchedules() {
  prefs.begin("scada", false);
  for (int i = 0; i < RELAY_COUNT; i++) {
    prefs.putInt(("onH" + String(i)).c_str(), schedules[i].onH);
    prefs.putInt(("onM" + String(i)).c_str(), schedules[i].onM);
    prefs.putInt(("offH" + String(i)).c_str(), schedules[i].offH);
    prefs.putInt(("offM" + String(i)).c_str(), schedules[i].offM);
    prefs.putBool(("en" + String(i)).c_str(), schedules[i].enabled);
    prefs.putString(("name" + String(i)).c_str(), schedules[i].name);
  }
  prefs.end();
}

void loadPatternSchedule() {
  prefs.begin("scada", true);
  patternSched.startHour = prefs.getInt("pStartH", 7);
  patternSched.startMinute = prefs.getInt("pStartM", 0);
  patternSched.stopHour = prefs.getInt("pStopH", 18);
  patternSched.stopMinute = prefs.getInt("pStopM", 30);
  patternSched.enabled = prefs.getBool("pEn", false);
  prefs.end();
  
  Serial.printf("Pattern loaded: %02d:%02d - %02d:%02d, Enabled: %s\n", 
                patternSched.startHour, patternSched.startMinute,
                patternSched.stopHour, patternSched.stopMinute,
                patternSched.enabled ? "YES" : "NO");
}

void savePatternSchedule() {
  prefs.begin("scada", false);
  prefs.putInt("pStartH", patternSched.startHour);
  prefs.putInt("pStartM", patternSched.startMinute);
  prefs.putInt("pStopH", patternSched.stopHour);
  prefs.putInt("pStopM", patternSched.stopMinute);
  prefs.putBool("pEn", patternSched.enabled);
  prefs.end();
  
  Serial.printf("Pattern saved: %02d:%02d - %02d:%02d, Enabled: %s\n", 
                patternSched.startHour, patternSched.startMinute,
                patternSched.stopHour, patternSched.stopMinute,
                patternSched.enabled ? "YES" : "NO");
}

void loadAllConfigs() {
  loadSchedules();
  loadPatternSchedule();
  
  if (!sysStatus.rtcOk) {
    for (int i = 0; i < RELAY_COUNT; i++) {
      schedules[i].enabled = false;
    }
    patternSched.enabled = false;
  }
}

// ================= RELAY CONTROL =================
void setRelay(int channel, bool state, const String& source) {
  if (channel < 0 || channel >= RELAY_COUNT) return;
  if (relayState[channel] == state) return;
  
  digitalWrite(relayPins[channel], state ? HIGH : LOW);
  relayState[channel] = state;
  
  addLog(channel, state, source);
  
  Serial.printf("Relay %d (%s) -> %s via %s\n", 
                channel + 1, relayNames[channel].c_str(), 
                state ? "ON" : "OFF", source.c_str());
  
  notifyClients();
}

void addLog(int channel, bool state, const String& source) {
  if (!sysStatus.rtcOk) return;
  
  LogEntry entry;
  entry.timestamp = getCurrentDateTime();
  entry.channel = channel;
  entry.state = state;
  entry.source = source;
  
  logs.push_back(entry);
  
  while (logs.size() > MAX_LOG_SIZE) {
    logs.erase(logs.begin());
  }
}

String getCurrentDateTime() {
  if (!sysStatus.rtcOk) return "RTC Error";
  
  DateTime now = rtc.now();
  char buffer[20];
  sprintf(buffer, "%04d-%02d-%02d %02d:%02d:%02d",
          now.year(), now.month(), now.day(),
          now.hour(), now.minute(), now.second());
  return String(buffer);
}

// ================= TIMER FUNCTIONS - PERBAIKAN =================
void checkTimers() {
  if (!sysStatus.rtcOk) return;
  
  DateTime now = rtc.now();
  int currentHour = now.hour();
  int currentMinute = now.minute();
  int currentTimeInMinutes = currentHour * 60 + currentMinute;
  
  for (int i = 0; i < RELAY_COUNT; i++) {
    if (!schedules[i].enabled) continue;
    
    int onTime = schedules[i].onH * 60 + schedules[i].onM;
    int offTime = schedules[i].offH * 60 + schedules[i].offM;
    
    // Logika untuk jadwal yang melewati tengah malam
    bool shouldBeOn;
    if (onTime < offTime) {
      // Jadwal normal dalam satu hari
      shouldBeOn = (currentTimeInMinutes >= onTime && currentTimeInMinutes < offTime);
    } else {
      // Jadwal melewati tengah malam (misal ON 22:00, OFF 06:00)
      shouldBeOn = (currentTimeInMinutes >= onTime || currentTimeInMinutes < offTime);
    }
    
    // Cek apakah perlu mengubah state
    if (shouldBeOn != lastTriggerState[i]) {
      if (shouldBeOn) {
        // Waktunya ON
        if (!relayState[i]) {
          setRelay(i, true, "timer");
          Serial.printf("Timer ON: Relay %d at %02d:%02d\n", i+1, currentHour, currentMinute);
        }
      } else {
        // Waktunya OFF
        if (relayState[i]) {
          setRelay(i, false, "timer");
          Serial.printf("Timer OFF: Relay %d at %02d:%02d\n", i+1, currentHour, currentMinute);
        }
      }
      lastTriggerState[i] = shouldBeOn;
    }
    
    // Logika untuk trigger per menit (untuk keperluan logging)
    if (currentMinute != lastTriggerMinute[i]) {
      if (currentHour == schedules[i].onH && currentMinute == schedules[i].onM) {
        Serial.printf("Timer ON time reached for Relay %d\n", i+1);
      }
      if (currentHour == schedules[i].offH && currentMinute == schedules[i].offM) {
        Serial.printf("Timer OFF time reached for Relay %d\n", i+1);
      }
      lastTriggerMinute[i] = currentMinute;
    }
  }
}

void updatePatternMode() {
  if (!patternSched.enabled || !patternActive || !sysStatus.rtcOk) return;
  
  DateTime now = rtc.now();
  unsigned long currentSeconds = now.unixtime();
  
  if (patternStartSeconds == 0) {
    patternStartSeconds = currentSeconds;
  }
  
  unsigned long elapsedSeconds = (currentSeconds >= patternStartSeconds) ? 
                                 (currentSeconds - patternStartSeconds) : 
                                 (currentSeconds + (0xFFFFFFFF - patternStartSeconds));
  
  unsigned long elapsedMinutes = elapsedSeconds / 60;
  
  int flipPhase = (elapsedMinutes / 45) % 2;
  bool r1_state = (flipPhase == 0);
  bool r2_state = (flipPhase == 1);
  
  if (relayState[0] != r1_state) setRelay(0, r1_state, "pattern");
  if (relayState[1] != r2_state) setRelay(1, r2_state, "pattern");
  
  int rotatePhase = (elapsedMinutes / 20) % 3;
  bool r3_state = (rotatePhase == 0);
  bool r4_state = (rotatePhase == 1);
  bool r5_state = (rotatePhase == 2);
  
  if (relayState[2] != r3_state) setRelay(2, r3_state, "pattern");
  if (relayState[3] != r4_state) setRelay(3, r4_state, "pattern");
  if (relayState[4] != r5_state) setRelay(4, r5_state, "pattern");
}

void checkPatternSchedule() {
  if (!sysStatus.rtcOk) return;
  
  if (!patternSched.enabled) {
    if (patternActive) {
      patternActive = false;
      patternStartSeconds = 0;
      for (int i = 0; i < RELAY_COUNT; i++) {
        if (relayState[i]) setRelay(i, false, "pattern_off");
      }
      Serial.println("Pattern disabled - all relays OFF");
    }
    return;
  }
  
  DateTime now = rtc.now();
  int currentMinutes = now.hour() * 60 + now.minute();
  int startMinutes = patternSched.startHour * 60 + patternSched.startMinute;
  int stopMinutes = patternSched.stopHour * 60 + patternSched.stopMinute;
  
  bool inSchedule;
  if (startMinutes <= stopMinutes) {
    inSchedule = (currentMinutes >= startMinutes && currentMinutes < stopMinutes);
  } else {
    inSchedule = (currentMinutes >= startMinutes || currentMinutes < stopMinutes);
  }
  
  if (inSchedule && !patternActive) {
    patternActive = true;
    patternStartSeconds = now.unixtime();
    updatePatternMode();
    Serial.printf("Pattern STARTED at %02d:%02d\n", now.hour(), now.minute());
  } else if (!inSchedule && patternActive) {
    patternActive = false;
    patternStartSeconds = 0;
    for (int i = 0; i < RELAY_COUNT; i++) {
      if (relayState[i]) setRelay(i, false, "pattern_off");
    }
    Serial.printf("Pattern STOPPED at %02d:%02d\n", now.hour(), now.minute());
  }
}

void updateRuntime() {
  unsigned long now = millis();
  if (now - lastRuntimeUpdate >= 1000) {
    for (int i = 0; i < RELAY_COUNT; i++) {
      if (relayState[i]) relayRuntime[i]++;
    }
    lastRuntimeUpdate = now;
  }
}

// ================= WEBSOCKET FUNCTIONS =================
void notifyClients() {
  unsigned long now = millis();
  if (now - lastNotify < 2000) return;
  lastNotify = now;
  
  JsonDocument doc;
  
  doc["uptime"] = sysStatus.uptime;
  doc["freeHeap"] = sysStatus.freeHeap;
  doc["mode"] = sysStatus.timerOnlyMode;
  doc["rtcOk"] = sysStatus.rtcOk;
  doc["wifiClients"] = WiFi.softAPgetStationNum();
  
  if (sysStatus.rtcOk) {
    DateTime now = rtc.now();
    char dateStr[11], timeStr[9];
    sprintf(dateStr, "%02d/%02d/%04d", now.day(), now.month(), now.year());
    sprintf(timeStr, "%02d:%02d:%02d", now.hour(), now.minute(), now.second());
    doc["date"] = dateStr;
    doc["time"] = timeStr;
  } else {
    doc["date"] = "RTC Error";
    doc["time"] = "--:--:--";
  }
  
  doc["patternEnabled"] = patternSched.enabled;
  doc["patternActive"] = patternActive;
  doc["patternStart"] = String(patternSched.startHour) + ":" + 
                       (patternSched.startMinute < 10 ? "0" : "") + String(patternSched.startMinute);
  doc["patternStop"] = String(patternSched.stopHour) + ":" + 
                      (patternSched.stopMinute < 10 ? "0" : "") + String(patternSched.stopMinute);
  
  JsonArray relay = doc["relay"].to<JsonArray>();
  JsonArray runtime = doc["runtime"].to<JsonArray>();
  JsonArray names = doc["names"].to<JsonArray>();
  JsonArray schedule = doc["schedule"].to<JsonArray>();
  
  for (int i = 0; i < RELAY_COUNT; i++) {
    relay.add(relayState[i]);
    runtime.add(relayRuntime[i]);
    names.add(relayNames[i]);
    
    JsonObject s = schedule.add<JsonObject>();
    s["onH"] = schedules[i].onH;
    s["onM"] = schedules[i].onM;
    s["offH"] = schedules[i].offH;
    s["offM"] = schedules[i].offM;
    s["en"] = schedules[i].enabled;
    s["name"] = schedules[i].name;
  }
  
  int onCount = 0;
  for (int i = 0; i < RELAY_COUNT; i++) {
    if (relayState[i]) onCount++;
  }
  doc["statsOn"] = onCount;
  doc["statsSchedActive"] = countEnabledSchedules();
  
  String output;
  serializeJson(doc, output);
  ws.textAll(output);
}

int countEnabledSchedules() {
  int count = 0;
  for (int i = 0; i < RELAY_COUNT; i++) {
    if (schedules[i].enabled) count++;
  }
  return count;
}

void onWebSocketEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, 
                      AwsEventType type, void *arg, uint8_t *data, size_t len) {
  switch (type) {
    case WS_EVT_CONNECT:
      Serial.printf("WebSocket client #%u connected from %s\n", 
                    client->id(), client->remoteIP().toString().c_str());
      notifyClients();
      break;
    case WS_EVT_DISCONNECT:
      Serial.printf("WebSocket client #%u disconnected\n", client->id());
      break;
    default:
      break;
  }
}

// ================= AUTHENTICATION =================
bool authenticateAdmin(AsyncWebServerRequest *request) {
  return request->authenticate(adminUser, adminPass);
}

bool authenticateOperator(AsyncWebServerRequest *request) {
  return request->authenticate(operatorUser, operatorPass);
}

bool authenticateAny(AsyncWebServerRequest *request) {
  return authenticateAdmin(request) || authenticateOperator(request);
}

// ================= WEB SERVER ROUTES =================
void initWebServer() {
  // WebSocket
  ws.onEvent(onWebSocketEvent);
  server.addHandler(&ws);
  
  // Main page with embedded HTML
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (!authenticateAny(request)) {
      return request->requestAuthentication();
    }
    
    String html = R"rawliteral(
<!DOCTYPE html>
<html lang="id">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>ESP32 SCADA MASTER</title>
    <style>
        * { margin:0; padding:0; box-sizing:border-box; font-family:'Segoe UI',sans-serif; }
        body { background:linear-gradient(135deg,#667eea 0%,#764ba2 100%); min-height:100vh; padding:20px; }
        .container { max-width:1400px; margin:0 auto; }
        
        .header { 
            background:white; 
            border-radius:20px; 
            padding:20px; 
            margin-bottom:20px; 
            box-shadow:0 10px 30px rgba(0,0,0,0.2); 
            display:flex; 
            justify-content:space-between; 
            align-items:center; 
            flex-wrap:wrap; 
            gap:15px; 
        }
        .logo h1 { color:#333; font-size:24px; }
        .logo p { color:#666; font-size:14px; }
        
        .connection-status {
            padding:8px 15px;
            border-radius:25px;
            font-size:14px;
            font-weight:bold;
            display:flex;
            align-items:center;
            gap:8px;
        }
        .connection-status.connected { background:#4CAF50; color:white; }
        .connection-status.disconnected { background:#f44336; color:white; }
        .status-dot {
            width:10px;
            height:10px;
            border-radius:50%;
            background:white;
            animation:pulse 2s infinite;
        }
        @keyframes pulse { 0% { opacity:1; } 50% { opacity:0.5; } }
        
        .datetime { 
            background:linear-gradient(135deg,#667eea 0%,#764ba2 100%); 
            color:white; 
            padding:15px 25px; 
            border-radius:15px; 
            text-align:center; 
        }
        .datetime .date { font-size:16px; opacity:0.9; }
        .datetime .time { font-size:28px; font-weight:bold; margin-top:5px; }
        
        .stats-grid { 
            display:grid; 
            grid-template-columns:repeat(auto-fit,minmax(200px,1fr)); 
            gap:20px; 
            margin-bottom:20px; 
        }
        .stat-card { 
            background:white; 
            border-radius:15px; 
            padding:20px; 
            box-shadow:0 5px 15px rgba(0,0,0,0.1); 
            display:flex; 
            align-items:center; 
            gap:15px; 
            transition:transform 0.3s;
        }
        .stat-card:hover { transform:translateY(-5px); }
        .stat-icon { 
            width:50px; 
            height:50px; 
            border-radius:12px; 
            display:flex; 
            align-items:center; 
            justify-content:center; 
            font-size:24px; 
        }
        .stat-icon.online { background:#4CAF50; color:white; }
        .stat-icon.total { background:#2196F3; color:white; }
        .stat-icon.timer { background:#FF9800; color:white; }
        .stat-icon.heap { background:#9C27B0; color:white; }
        .stat-info h3 { color:#666; font-size:14px; font-weight:normal; }
        .stat-info .value { color:#333; font-size:24px; font-weight:bold; }
        
        .relay-grid { 
            display:grid; 
            grid-template-columns:repeat(auto-fit,minmax(350px,1fr)); 
            gap:20px; 
            margin-bottom:20px; 
        }
        .relay-card { 
            background:white; 
            border-radius:20px; 
            padding:20px; 
            box-shadow:0 10px 30px rgba(0,0,0,0.15); 
            border-left:5px solid #ddd; 
            transition:all 0.3s; 
        }
        .relay-card:hover { transform:translateY(-5px); box-shadow:0 15px 40px rgba(0,0,0,0.2); }
        .relay-card.active { border-left-color:#4CAF50; }
        .relay-card.inactive { border-left-color:#f44336; }
        
        .relay-header { 
            display:flex; 
            justify-content:space-between; 
            align-items:center; 
            margin-bottom:15px; 
        }
        .relay-name { font-size:18px; font-weight:bold; color:#333; }
        .relay-badge { 
            padding:5px 10px; 
            border-radius:20px; 
            font-size:12px; 
            font-weight:bold; 
        }
        .badge-on { background:#4CAF50; color:white; }
        .badge-off { background:#f44336; color:white; }
        
        .relay-status { 
            font-size:32px; 
            font-weight:bold; 
            text-align:center; 
            padding:15px; 
            border-radius:15px; 
            margin-bottom:15px; 
        }
        .status-on { background:rgba(76,175,80,0.1); color:#4CAF50; }
        .status-off { background:rgba(244,67,54,0.1); color:#f44336; }
        
        .relay-runtime { 
            text-align:center; 
            color:#666; 
            margin-bottom:15px; 
            font-size:14px; 
        }
        
        .relay-controls { 
            display:grid; 
            grid-template-columns:1fr 1fr; 
            gap:10px; 
            margin-bottom:15px; 
        }
        .btn-on, .btn-off { 
            padding:12px; 
            border:none; 
            border-radius:10px; 
            font-size:14px; 
            font-weight:bold; 
            cursor:pointer; 
            transition:opacity 0.3s; 
        }
        .btn-on { background:#4CAF50; color:white; }
        .btn-off { background:#f44336; color:white; }
        .btn-on:disabled, .btn-off:disabled { opacity:0.5; cursor:not-allowed; }
        
        .schedule-section { 
            background:#f8f9fa; 
            border-radius:15px; 
            padding:15px; 
            margin-top:15px;
            border:1px solid #e0e0e0;
        }
        .schedule-title { 
            font-size:16px; 
            font-weight:bold; 
            margin-bottom:15px; 
            color:#333;
            display:flex;
            align-items:center;
            gap:8px;
        }
        .schedule-title i { color:#2196F3; }
        
        .time-input-group {
            background:white;
            border-radius:10px;
            padding:12px;
            margin-bottom:12px;
            border:1px solid #ddd;
        }
        .time-label {
            font-size:13px;
            color:#666;
            margin-bottom:5px;
            display:block;
        }
        .time-input {
            width:100%;
            padding:10px;
            border:2px solid #e0e0e0;
            border-radius:8px;
            font-size:16px;
            font-weight:bold;
            color:#333;
            transition:border 0.3s;
        }
        .time-input:focus {
            border-color:#2196F3;
            outline:none;
        }
        
        .schedule-toggle {
            display:flex;
            align-items:center;
            gap:10px;
            margin:15px 0;
            padding:10px;
            background:white;
            border-radius:8px;
            border:1px solid #e0e0e0;
        }
        .schedule-toggle input[type="checkbox"] {
            width:20px;
            height:20px;
            cursor:pointer;
        }
        .schedule-toggle label {
            font-weight:bold;
            color:#333;
            cursor:pointer;
            flex:1;
        }
        .schedule-status {
            font-size:12px;
            padding:3px 8px;
            border-radius:12px;
        }
        .status-enabled { background:#4CAF50; color:white; }
        .status-disabled { background:#999; color:white; }
        
        .btn-save-schedule {
            width:100%;
            padding:12px;
            background:#2196F3;
            color:white;
            border:none;
            border-radius:8px;
            font-weight:bold;
            font-size:14px;
            cursor:pointer;
            display:flex;
            align-items:center;
            justify-content:center;
            gap:8px;
            transition:background 0.3s;
        }
        .btn-save-schedule:hover { background:#1976D2; }
        
        .schedule-preview {
            margin-top:10px;
            font-size:13px;
            color:#666;
            text-align:center;
            padding:8px;
            background:#e3f2fd;
            border-radius:5px;
        }
        
        .control-panel { 
            background:white; 
            border-radius:20px; 
            padding:20px; 
            margin-bottom:20px; 
            box-shadow:0 10px 30px rgba(0,0,0,0.15); 
        }
        .panel-title { 
            font-size:18px; 
            font-weight:bold; 
            margin-bottom:20px; 
            display:flex;
            align-items:center;
            gap:10px;
        }
        .button-group { 
            display:flex; 
            flex-wrap:wrap; 
            gap:10px; 
            margin-bottom:20px; 
        }
        .action-btn { 
            padding:12px 20px; 
            border:none; 
            border-radius:10px; 
            font-size:14px; 
            font-weight:bold; 
            cursor:pointer; 
            display:inline-flex; 
            align-items:center; 
            gap:8px; 
            transition:all 0.3s; 
        }
        .action-btn:hover { 
            transform:translateY(-2px);
            box-shadow:0 5px 15px rgba(0,0,0,0.2);
        }
        .btn-primary { background:#2196F3; color:white; }
        .btn-success { background:#4CAF50; color:white; }
        .btn-warning { background:#FF9800; color:white; }
        .btn-danger { background:#f44336; color:white; }
        .btn-info { background:#00BCD4; color:white; }
        
        .pattern-panel { 
            background:#f5f5f5; 
            border-radius:15px; 
            padding:15px; 
            margin-top:15px;
            border:2px solid #2196F3;
        }
        .pattern-panel h4 { 
            margin-bottom:10px; 
            color:#333;
            display:flex;
            align-items:center;
            gap:8px;
        }
        .pattern-panel h4 i { color:#2196F3; }
        .pattern-controls { 
            display:flex; 
            flex-wrap:wrap; 
            gap:15px; 
            align-items:center; 
            margin:15px 0;
            background:white;
            padding:15px;
            border-radius:10px;
        }
        .pattern-controls label {
            display:flex;
            align-items:center;
            gap:5px;
            font-weight:bold;
        }
        .pattern-controls input[type="time"] { 
            padding:10px; 
            border:2px solid #ddd; 
            border-radius:8px;
            font-size:14px;
        }
        .pattern-controls input[type="time"]:focus { border-color:#2196F3; }
        .pattern-controls input[type="checkbox"] {
            width:20px;
            height:20px;
            cursor:pointer;
            margin-right:5px;
        }
        .pattern-status { 
            margin-top:10px; 
            padding:15px; 
            border-radius:8px; 
            font-weight:bold;
            font-size:16px;
            display:flex;
            align-items:center;
            gap:10px;
        }
        .pattern-active { 
            background:rgba(76,175,80,0.1); 
            color:#4CAF50;
            border-left:5px solid #4CAF50;
        }
        .pattern-inactive { 
            background:rgba(244,67,54,0.1); 
            color:#f44336;
            border-left:5px solid #f44336;
        }
        
        .logs-section { 
            background:white; 
            border-radius:20px; 
            padding:20px; 
            max-height:400px; 
            overflow-y:auto; 
        }
        .logs-header {
            display:flex;
            justify-content:space-between;
            align-items:center;
            margin-bottom:15px;
            position:sticky;
            top:0;
            background:white;
            padding:10px 0;
        }
        .log-entry { 
            padding:10px; 
            border-bottom:1px solid #eee; 
            display:grid; 
            grid-template-columns:auto 1fr auto auto; 
            gap:10px; 
            font-size:13px; 
            transition:background 0.3s;
        }
        .log-entry:hover { background:#f5f5f5; }
        .log-time { color:#666; }
        .log-channel { font-weight:bold; }
        .log-state { 
            padding:3px 8px; 
            border-radius:12px; 
            font-size:11px; 
            font-weight:bold;
        }
        .log-on { background:#4CAF50; color:white; }
        .log-off { background:#f44336; color:white; }
        .log-source { color:#999; font-style:italic; }
        
        .loading { 
            display:none; 
            position:fixed; 
            top:0; 
            left:0; 
            right:0; 
            bottom:0; 
            background:rgba(0,0,0,0.5); 
            justify-content:center; 
            align-items:center; 
            z-index:1000; 
        }
        .loading.active { display:flex; }
        .spinner { 
            width:50px; 
            height:50px; 
            border:5px solid #f3f3f3; 
            border-top:5px solid #3498db; 
            border-radius:50%; 
            animation:spin 1s linear infinite; 
        }
        @keyframes spin { 0% { transform:rotate(0deg); } 100% { transform:rotate(360deg); } }
        
        .notification { 
            position:fixed; 
            top:20px; 
            right:20px; 
            padding:15px 20px; 
            background:white; 
            border-radius:10px; 
            box-shadow:0 5px 15px rgba(0,0,0,0.2); 
            display:none; 
            align-items:center; 
            gap:10px; 
            z-index:1001; 
            animation:slideIn 0.3s; 
        }
        .notification.show { display:flex; }
        .notification.success { border-left:5px solid #4CAF50; }
        .notification.error { border-left:5px solid #f44336; }
        .notification.warning { border-left:5px solid #FF9800; }
        .notification.info { border-left:5px solid #2196F3; }
        @keyframes slideIn { 
            from { transform:translateX(100%); opacity:0; } 
            to { transform:translateX(0); opacity:1; } 
        }
    </style>
</head>
<body>
    <div class="container">
        <div class="header">
            <div class="logo">
                <h1>ESP32 SCADA MASTER</h1>
                <p>Pattern Mode 07:00 - 18:30 | Flip-Flop & Rotating</p>
            </div>
            <div style="display:flex; gap:10px; align-items:center;">
                <div class="connection-status connected" id="connectionStatus">
                    <span class="status-dot"></span> Connected
                </div>
                <div class="datetime">
                    <div class="date" id="currentDate">--/--/----</div>
                    <div class="time" id="currentTime">--:--:--</div>
                </div>
            </div>
        </div>

        <div class="stats-grid">
            <div class="stat-card">
                <div class="stat-icon online"><i class="fas fa-plug"></i></div>
                <div class="stat-info">
                    <h3>Relay ON</h3>
                    <div class="value" id="statsOn">0/5</div>
                </div>
            </div>
            <div class="stat-card">
                <div class="stat-icon total"><i class="fas fa-chart-line"></i></div>
                <div class="stat-info">
                    <h3>Total Runtime</h3>
                    <div class="value" id="totalRuntime">00:00:00</div>
                </div>
            </div>
            <div class="stat-card">
                <div class="stat-icon timer"><i class="fas fa-clock"></i></div>
                <div class="stat-info">
                    <h3>Schedule Active</h3>
                    <div class="value" id="schedActive">0</div>
                </div>
            </div>
            <div class="stat-card">
                <div class="stat-icon heap"><i class="fas fa-memory"></i></div>
                <div class="stat-info">
                    <h3>Free Heap</h3>
                    <div class="value" id="freeHeap">0 KB</div>
                </div>
            </div>
        </div>

        <div class="relay-grid" id="relayGrid"></div>

        <div class="control-panel">
            <div class="panel-title">
                <i class="fas fa-tools"></i> System Controls
            </div>
            <div class="button-group">
                <button class="action-btn btn-primary" onclick="syncTime()">
                    <i class="fas fa-sync"></i> Sync Time
                </button>
                <button class="action-btn btn-success" onclick="backupConfig()">
                    <i class="fas fa-download"></i> Backup
                </button>
                <label class="action-btn btn-info">
                    <i class="fas fa-upload"></i> Restore
                    <input type="file" id="restoreFile" style="display:none;" onchange="restoreConfig()">
                </label>
                <button class="action-btn btn-success" onclick="exportLogs()">
                    <i class="fas fa-file-csv"></i> Export Logs
                </button>
                <button class="action-btn btn-warning" onclick="clearLogs()">
                    <i class="fas fa-trash"></i> Clear Logs
                </button>
                <button class="action-btn btn-primary" onclick="resetRuntime()">
                    <i class="fas fa-hourglass"></i> Reset Runtime
                </button>
                <button class="action-btn btn-danger" onclick="factoryReset()">
                    <i class="fas fa-redo"></i> Factory Reset
                </button>
            </div>

            <div class="pattern-panel">
                <h4><i class="fas fa-repeat"></i> Pattern Mode (07:00 - 18:30)</h4>
                <div class="pattern-controls">
                    <div style="display:flex; gap:15px; flex-wrap:wrap;">
                        <label>
                            <i class="fas fa-play" style="color:#4CAF50;"></i> Start:
                            <input type="time" id="patternStart" value="07:00">
                        </label>
                        <label>
                            <i class="fas fa-stop" style="color:#f44336;"></i> Stop:
                            <input type="time" id="patternStop" value="18:30">
                        </label>
                    </div>
                    <div style="display:flex; gap:15px; align-items:center;">
                        <label style="display:flex; align-items:center; gap:5px;">
                            <input type="checkbox" id="patternEnable"> 
                            <strong>Enable Pattern</strong>
                        </label>
                        <button class="action-btn btn-primary" onclick="savePattern()">
                            <i class="fas fa-save"></i> SAVE PATTERN
                        </button>
                    </div>
                </div>
                <div class="pattern-status" id="patternStatus">
                    <i class="fas fa-info-circle"></i>
                    Status: <span id="patternActive">Inactive</span>
                </div>
                <div style="margin-top:10px; font-size:12px; color:#666; background:#e3f2fd; padding:8px; border-radius:5px;">
                    <i class="fas fa-info-circle"></i> 
                    Relay 1 & 2: Flip-flop 45 menit | Relay 3,4,5: Rotating 20 menit
                </div>
            </div>
        </div>

        <div class="logs-section">
            <div class="logs-header">
                <h3><i class="fas fa-history"></i> Activity Logs</h3>
                <span id="logCount">(0)</span>
            </div>
            <div id="logContainer"></div>
        </div>
    </div>

    <div class="loading" id="loading">
        <div class="spinner"></div>
    </div>

    <div class="notification" id="notification">
        <i class="fas fa-info-circle"></i>
        <span id="notificationMessage"></span>
    </div>

    <script src="https://kit.fontawesome.com/a076d05399.js" crossorigin="anonymous"></script>
    
    <script>
        // ==================== GLOBAL VARIABLES ====================
        let socket;
        let logs = [];
        let isEditing = false;
        let lastUpdate = 0;
        let updateInterval = 3000;

        // ==================== WEBSOCKET ====================
        function connectWebSocket() {
            socket = new WebSocket('ws://' + window.location.host + '/ws');
            
            socket.onopen = function() { 
                console.log('WebSocket connected'); 
                updateConnectionStatus(true);
            };
            
            socket.onmessage = function(event) {
                try {
                    const data = JSON.parse(event.data);
                    let now = Date.now();
                    if (!isEditing && (now - lastUpdate > updateInterval)) {
                        updateUI(data);
                        lastUpdate = now;
                    }
                } catch(e) { 
                    console.error('Error parsing message:', e); 
                }
            };
            
            socket.onclose = function() { 
                updateConnectionStatus(false);
                setTimeout(connectWebSocket, 5000); 
            };
            
            socket.onerror = function(error) {
                console.error('WebSocket error:', error);
                updateConnectionStatus(false);
            };
        }
        
        // ==================== UI UPDATE ====================
        function updateConnectionStatus(connected) {
            let status = document.getElementById('connectionStatus');
            if(connected) {
                status.className = 'connection-status connected';
                status.innerHTML = '<span class="status-dot"></span> Connected';
            } else {
                status.className = 'connection-status disconnected';
                status.innerHTML = '<span class="status-dot"></span> Disconnected';
            }
        }

        function updateUI(data) {
            document.getElementById('currentDate').innerText = data.date || '--/--/----';
            document.getElementById('currentTime').innerText = data.time || '--:--:--';
            document.getElementById('statsOn').innerText = (data.statsOn || 0) + '/5';
            
            if (data.runtime) {
                let total = data.runtime.reduce((a,b) => a + b, 0);
                let h = Math.floor(total/3600);
                let m = Math.floor((total%3600)/60);
                let s = total%60;
                document.getElementById('totalRuntime').innerText = 
                    `${h.toString().padStart(2,'0')}:${m.toString().padStart(2,'0')}:${s.toString().padStart(2,'0')}`;
            }
            
            document.getElementById('schedActive').innerText = data.statsSchedActive || 0;
            
            if (data.freeHeap) {
                document.getElementById('freeHeap').innerText = Math.round(data.freeHeap/1024) + ' KB';
            }

            // Update pattern status only
            let patternActiveSpan = document.getElementById('patternActive');
            let patternStatus = document.getElementById('patternStatus');
            if (data.patternActive) {
                patternActiveSpan.innerText = 'ACTIVE';
                patternStatus.className = 'pattern-status pattern-active';
            } else {
                patternActiveSpan.innerText = 'Inactive';
                patternStatus.className = 'pattern-status pattern-inactive';
            }

            renderRelayCards(data);
        }

        function renderRelayCards(data) {
            let html = '';
            for(let i=0; i<5; i++) {
                let state = data.relay ? data.relay[i] : false;
                let rt = data.runtime ? data.runtime[i] : 0;
                let sched = data.schedule ? data.schedule[i] : {};
                let name = data.names ? data.names[i] : 'Relay ' + (i+1);
                
                let rh = Math.floor(rt/3600);
                let rm = Math.floor((rt%3600)/60);
                let rs = rt%60;
                let runtimeStr = `${rh}h ${rm}m ${rs}s`;
                
                let onTimeStr = `${(sched.onH||0).toString().padStart(2,'0')}:${(sched.onM||0).toString().padStart(2,'0')}`;
                let offTimeStr = `${(sched.offH||0).toString().padStart(2,'0')}:${(sched.offM||0).toString().padStart(2,'0')}`;
                
                html += `
                    <div class="relay-card ${state ? 'active' : 'inactive'}" id="relay-${i}">
                        <div class="relay-header">
                            <span class="relay-name">${name}</span>
                            <span class="relay-badge ${state ? 'badge-on' : 'badge-off'}">${state ? 'ON' : 'OFF'}</span>
                        </div>
                        <div class="relay-status ${state ? 'status-on' : 'status-off'}">${state ? 'RUNNING' : 'STOPPED'}</div>
                        <div class="relay-runtime"><i class="fas fa-hourglass-half"></i> Runtime: ${runtimeStr}</div>
                        <div class="relay-controls">
                            <button class="btn-on" onclick="controlRelay(${i},1)" ${state ? 'disabled' : ''}><i class="fas fa-power-off"></i> ON</button>
                            <button class="btn-off" onclick="controlRelay(${i},0)" ${!state ? 'disabled' : ''}><i class="fas fa-power-off"></i> OFF</button>
                        </div>
                        
                        <div class="schedule-section">
                            <div class="schedule-title">
                                <i class="fas fa-clock"></i> Jadwal Timer Relay ${i+1}
                            </div>
                            
                            <div class="time-input-group">
                                <label class="time-label"><i class="fas fa-play" style="color:#4CAF50;"></i> Waktu ON:</label>
                                <input type="time" class="time-input" id="on${i}" value="${onTimeStr}" 
                                       onfocus="setEditing(true)" onblur="setEditing(false)">
                            </div>
                            
                            <div class="time-input-group">
                                <label class="time-label"><i class="fas fa-stop" style="color:#f44336;"></i> Waktu OFF:</label>
                                <input type="time" class="time-input" id="off${i}" value="${offTimeStr}"
                                       onfocus="setEditing(true)" onblur="setEditing(false)">
                            </div>
                            
                            <div class="schedule-toggle">
                                <input type="checkbox" id="en${i}" ${sched.en ? 'checked' : ''} 
                                       onchange="setEditing(true); setTimeout(() => setEditing(false), 2000)">
                                <label for="en${i}">Aktifkan Jadwal</label>
                                <span class="schedule-status ${sched.en ? 'status-enabled' : 'status-disabled'}">
                                    ${sched.en ? 'AKTIF' : 'NONAKTIF'}
                                </span>
                            </div>
                            
                            <div class="schedule-preview" id="preview${i}">
                                <i class="fas fa-info-circle"></i> 
                                ON: ${onTimeStr} | OFF: ${offTimeStr}
                                ${sched.en ? '✓ Jadwal aktif' : '✗ Jadwal nonaktif'}
                            </div>
                            
                            <button class="btn-save-schedule" onclick="saveSchedule(${i})">
                                <i class="fas fa-save"></i> SIMPAN JADWAL
                            </button>
                        </div>
                    </div>
                `;
            }
            document.getElementById('relayGrid').innerHTML = html;
        }

        function setEditing(editing) {
            isEditing = editing;
        }

        async function controlRelay(ch, state) {
            if(!confirm(`Yakin ingin ${state ? 'MENGHIDUPKAN' : 'MEMATIKAN'} Relay ${ch+1}?`)) return;
            
            try {
                document.getElementById('loading').classList.add('active');
                let res = await fetch('/api/relay/control', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/x-www-form-urlencoded'},
                    body: `channel=${ch}&state=${state}`
                });
                let data = await res.json();
                if(data.success) {
                    showNotification('Relay ' + (ch+1) + ' ' + (state?'ON':'OFF'), 'success');
                } else {
                    showNotification('Error: ' + (data.error || 'Unknown error'), 'error');
                }
            } catch(e) { 
                showNotification('Error: ' + e, 'error'); 
            } finally {
                document.getElementById('loading').classList.remove('active');
            }
        }

        async function saveSchedule(ch) {
            let onTime = document.getElementById('on'+ch).value;
            let offTime = document.getElementById('off'+ch).value;
            let enabled = document.getElementById('en'+ch).checked ? 1 : 0;
            
            if(!onTime || !offTime) {
                showNotification('Harap isi waktu ON dan OFF', 'warning');
                return;
            }
            
            let onParts = onTime.split(':');
            let offParts = offTime.split(':');
            
            let onH = parseInt(onParts[0]);
            let onM = parseInt(onParts[1]);
            let offH = parseInt(offParts[0]);
            let offM = parseInt(offParts[1]);
            
            if(onH < 0 || onH > 23 || onM < 0 || onM > 59 || offH < 0 || offH > 23 || offM < 0 || offM > 59) {
                showNotification('Waktu tidak valid', 'error');
                return;
            }
            
            try {
                document.getElementById('loading').classList.add('active');
                let res = await fetch('/api/schedule/set', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/x-www-form-urlencoded'},
                    body: `channel=${ch}&onH=${onH}&onM=${onM}&offH=${offH}&offM=${offM}&enabled=${enabled}`
                });
                let data = await res.json();
                if(data.success) {
                    showNotification('Jadwal Relay ' + (ch+1) + ' tersimpan', 'success');
                    let preview = document.getElementById('preview'+ch);
                    if(preview) {
                        let status = enabled ? '✓ Jadwal aktif' : '✗ Jadwal nonaktif';
                        preview.innerHTML = `<i class="fas fa-info-circle"></i> ON: ${onTime} | OFF: ${offTime} ${status}`;
                    }
                } else {
                    showNotification('Error: ' + (data.error || 'Unknown error'), 'error');
                }
            } catch(e) { 
                showNotification('Error: ' + e, 'error'); 
            } finally {
                document.getElementById('loading').classList.remove('active');
            }
        }

        async function savePattern() {
            let start = document.getElementById('patternStart').value;
            let stop = document.getElementById('patternStop').value;
            let enabled = document.getElementById('patternEnable').checked ? 1 : 0;
            
            if(!start || !stop) {
                showNotification('Harap isi waktu start dan stop', 'warning');
                return;
            }
            
            let startParts = start.split(':');
            let stopParts = stop.split(':');
            
            let startH = parseInt(startParts[0]);
            let startM = parseInt(startParts[1]);
            let stopH = parseInt(stopParts[0]);
            let stopM = parseInt(stopParts[1]);
            
            if(startH < 0 || startH > 23 || startM < 0 || startM > 59 || 
               stopH < 0 || stopH > 23 || stopM < 0 || stopM > 59) {
                showNotification('Waktu tidak valid', 'error');
                return;
            }
            
            try {
                document.getElementById('loading').classList.add('active');
                let res = await fetch('/api/pattern/set', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/x-www-form-urlencoded'},
                    body: `startH=${startH}&startM=${startM}&stopH=${stopH}&stopM=${stopM}&enabled=${enabled}`
                });
                let data = await res.json();
                
                if(data.success) {
                    showNotification('Pattern saved successfully', 'success');
                } else {
                    showNotification('Error: ' + (data.error || 'Unknown error'), 'error');
                }
            } catch(e) { 
                showNotification('Error: ' + e, 'error'); 
            } finally {
                document.getElementById('loading').classList.remove('active');
            }
        }

        async function syncTime() {
            let d = new Date();
            try {
                document.getElementById('loading').classList.add('active');
                let res = await fetch('/api/time/sync', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/x-www-form-urlencoded'},
                    body: `year=${d.getFullYear()}&month=${d.getMonth()+1}&day=${d.getDate()}&hour=${d.getHours()}&minute=${d.getMinutes()}&second=${d.getSeconds()}`
                });
                let data = await res.json();
                if(data.success) {
                    showNotification('Time synced', 'success');
                } else {
                    showNotification('Error: ' + (data.error || 'Unknown error'), 'error');
                }
            } catch(e) { 
                showNotification('Error: ' + e, 'error'); 
            } finally {
                document.getElementById('loading').classList.remove('active');
            }
        }

        function backupConfig() { 
            window.open('/api/backup', '_blank');
            showNotification('Downloading backup...', 'info');
        }

        function exportLogs() { 
            window.open('/api/logs/export', '_blank');
            showNotification('Downloading logs...', 'info');
        }

        async function restoreConfig() {
            let file = document.getElementById('restoreFile').files[0];
            if(!file) {
                showNotification('Pilih file terlebih dahulu', 'warning');
                return;
            }
            
            let reader = new FileReader();
            reader.onload = async function(e) {
                try {
                    document.getElementById('loading').classList.add('active');
                    let res = await fetch('/api/restore', {
                        method: 'POST',
                        headers: {'Content-Type': 'application/json'},
                        body: e.target.result
                    });
                    let data = await res.json();
                    if(data.success) {
                        showNotification('Restore successful', 'success');
                    } else {
                        showNotification('Error: ' + (data.error || 'Unknown error'), 'error');
                    }
                } catch(e) { 
                    showNotification('Error: ' + e, 'error'); 
                } finally {
                    document.getElementById('loading').classList.remove('active');
                    document.getElementById('restoreFile').value = '';
                }
            };
            reader.readAsText(file);
        }

        async function clearLogs() {
            if(!confirm('Yakin ingin menghapus semua logs?')) return;
            
            try {
                document.getElementById('loading').classList.add('active');
                let res = await fetch('/api/logs/clear', {method:'POST'});
                let data = await res.json();
                if(data.success) {
                    showNotification('Logs cleared', 'success');
                    loadLogs();
                } else {
                    showNotification('Error: ' + (data.error || 'Unknown error'), 'error');
                }
            } catch(e) { 
                showNotification('Error: ' + e, 'error'); 
            } finally {
                document.getElementById('loading').classList.remove('active');
            }
        }

        async function resetRuntime() {
            if(!confirm('Yakin ingin mereset semua counter runtime?')) return;
            
            try {
                document.getElementById('loading').classList.add('active');
                let res = await fetch('/api/runtime/reset', {method:'POST'});
                let data = await res.json();
                if(data.success) {
                    showNotification('Runtime reset', 'success');
                } else {
                    showNotification('Error: ' + (data.error || 'Unknown error'), 'error');
                }
            } catch(e) { 
                showNotification('Error: ' + e, 'error'); 
            } finally {
                document.getElementById('loading').classList.remove('active');
            }
        }

        async function factoryReset() {
            if(!confirm('⚠️ PERINGATAN! Semua data akan terhapus!\n\nLanjutkan?')) return;
            if(!confirm('Ketik "RESET" untuk konfirmasi final:')) return;
            
            try {
                document.getElementById('loading').classList.add('active');
                let res = await fetch('/api/factory-reset', {method:'POST'});
                let data = await res.json();
                if(data.success) {
                    showNotification('Resetting...', 'warning');
                    setTimeout(() => window.location.reload(), 2000);
                } else {
                    showNotification('Error: ' + (data.error || 'Unknown error'), 'error');
                    document.getElementById('loading').classList.remove('active');
                }
            } catch(e) { 
                showNotification('Error: ' + e, 'error'); 
                document.getElementById('loading').classList.remove('active');
            }
        }

        function showNotification(msg, type = 'info') {
            let notif = document.getElementById('notification');
            document.getElementById('notificationMessage').innerText = msg;
            notif.className = 'notification show ' + type;
            setTimeout(() => notif.classList.remove('show'), 3000);
        }

        async function loadLogs() {
            try {
                let res = await fetch('/api/logs?limit=100');
                let data = await res.json();
                if(data.logs) {
                    logs = data.logs;
                    let html = '';
                    logs.slice().reverse().forEach(log => {
                        html += `<div class="log-entry">
                            <span class="log-time">${log.time || '--'}</span>
                            <span class="log-channel">Relay ${log.channel || 0}</span>
                            <span class="log-state ${log.state === 'ON' ? 'log-on' : 'log-off'}">${log.state || 'OFF'}</span>
                            <span class="log-source">${log.source || 'unknown'}</span>
                        </div>`;
                    });
                    document.getElementById('logContainer').innerHTML = html;
                    document.getElementById('logCount').innerText = '(' + logs.length + ')';
                }
            } catch(e) { 
                console.error('Error loading logs:', e); 
            }
        }

        connectWebSocket();
        loadLogs();
        setInterval(loadLogs, 30000);
        
        document.getElementById('patternStart').addEventListener('focus', () => setEditing(true));
        document.getElementById('patternStart').addEventListener('blur', () => setTimeout(() => setEditing(false), 2000));
        document.getElementById('patternStop').addEventListener('focus', () => setEditing(true));
        document.getElementById('patternStop').addEventListener('blur', () => setTimeout(() => setEditing(false), 2000));
        document.getElementById('patternEnable').addEventListener('change', () => {
            setEditing(true);
            setTimeout(() => setEditing(false), 3000);
        });
    </script>
</body>
</html>
)rawliteral";

    request->send(200, "text/html", html);
  });
  
  // API Endpoints
  server.on("/api/relay/control", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (!authenticateAny(request)) return request->requestAuthentication();
    if (patternActive || sysStatus.timerOnlyMode) return request->send(403, "application/json", "{\"error\":\"System locked\"}");
    if (!request->hasParam("channel", true) || !request->hasParam("state", true)) return request->send(400, "application/json", "{\"error\":\"Missing parameters\"}");
    
    int channel = request->getParam("channel", true)->value().toInt();
    bool state = request->getParam("state", true)->value().toInt() ? true : false;
    
    if (channel < 0 || channel >= RELAY_COUNT) return request->send(400, "application/json", "{\"error\":\"Invalid channel\"}");
    
    setRelay(channel, state, "manual");
    request->send(200, "application/json", "{\"success\":true}");
  });
  
  server.on("/api/schedule/set", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (!authenticateAdmin(request)) return request->requestAuthentication();
    
    if (!request->hasParam("channel", true) || !request->hasParam("onH", true) || !request->hasParam("onM", true) || 
        !request->hasParam("offH", true) || !request->hasParam("offM", true) || !request->hasParam("enabled", true)) {
      return request->send(400, "application/json", "{\"error\":\"Missing parameters\"}");
    }
    
    int channel = request->getParam("channel", true)->value().toInt();
    if (channel < 0 || channel >= RELAY_COUNT) return request->send(400, "application/json", "{\"error\":\"Invalid channel\"}");
    
    schedules[channel].onH = constrain(request->getParam("onH", true)->value().toInt(), 0, 23);
    schedules[channel].onM = constrain(request->getParam("onM", true)->value().toInt(), 0, 59);
    schedules[channel].offH = constrain(request->getParam("offH", true)->value().toInt(), 0, 23);
    schedules[channel].offM = constrain(request->getParam("offM", true)->value().toInt(), 0, 59);
    schedules[channel].enabled = request->getParam("enabled", true)->value().toInt() ? true : false;
    
    // Reset last trigger state for this channel
    lastTriggerState[channel] = false;
    
    saveSchedules();
    request->send(200, "application/json", "{\"success\":true}");
  });
  
  server.on("/api/pattern/set", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (!authenticateAdmin(request)) {
      return request->requestAuthentication();
    }
    
    if (!request->hasParam("startH", true) || !request->hasParam("startM", true) ||
        !request->hasParam("stopH", true) || !request->hasParam("stopM", true) || !request->hasParam("enabled", true)) {
      return request->send(400, "application/json", "{\"error\":\"Missing parameters\"}");
    }
    
    int startH = request->getParam("startH", true)->value().toInt();
    int startM = request->getParam("startM", true)->value().toInt();
    int stopH = request->getParam("stopH", true)->value().toInt();
    int stopM = request->getParam("stopM", true)->value().toInt();
    int enabled = request->getParam("enabled", true)->value().toInt();
    
    patternSched.startHour = constrain(startH, 0, 23);
    patternSched.startMinute = constrain(startM, 0, 59);
    patternSched.stopHour = constrain(stopH, 0, 23);
    patternSched.stopMinute = constrain(stopM, 0, 59);
    patternSched.enabled = enabled ? true : false;
    
    savePatternSchedule();
    notifyClients();
    
    request->send(200, "application/json", "{\"success\":true}");
  });
  
  server.on("/api/time/sync", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (!authenticateAdmin(request)) return request->requestAuthentication();
    if (!sysStatus.rtcOk) return request->send(500, "application/json", "{\"error\":\"RTC not available\"}");
    if (!request->hasParam("year", true) || !request->hasParam("month", true) || !request->hasParam("day", true) ||
        !request->hasParam("hour", true) || !request->hasParam("minute", true) || !request->hasParam("second", true)) {
      return request->send(400, "application/json", "{\"error\":\"Missing parameters\"}");
    }
    
    int y = request->getParam("year", true)->value().toInt();
    int m = request->getParam("month", true)->value().toInt();
    int d = request->getParam("day", true)->value().toInt();
    int h = request->getParam("hour", true)->value().toInt();
    int min = request->getParam("minute", true)->value().toInt();
    int s = request->getParam("second", true)->value().toInt();
    
    if (y < 2020 || y > 2030 || m < 1 || m > 12 || d < 1 || d > 31 ||
        h < 0 || h > 23 || min < 0 || min > 59 || s < 0 || s > 59) {
      return request->send(400, "application/json", "{\"error\":\"Invalid date/time\"}");
    }
    
    rtc.adjust(DateTime(y, m, d, h, min, s));
    request->send(200, "application/json", "{\"success\":true}");
  });
  
  server.on("/api/logs", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (!authenticateAny(request)) return request->requestAuthentication();
    
    JsonDocument doc;
    JsonArray logsArray = doc["logs"].to<JsonArray>();
    
    int limit = request->hasParam("limit") ? request->getParam("limit")->value().toInt() : 100;
    limit = constrain(limit, 1, MAX_LOG_SIZE);
    
    int startIndex = logs.size() > limit ? logs.size() - limit : 0;
    
    for (size_t i = startIndex; i < logs.size(); i++) {
      JsonObject logObj = logsArray.add<JsonObject>();
      logObj["time"] = logs[i].timestamp;
      logObj["channel"] = logs[i].channel + 1;
      logObj["state"] = logs[i].state ? "ON" : "OFF";
      logObj["source"] = logs[i].source;
    }
    
    doc["total"] = logs.size();
    
    String output;
    serializeJson(doc, output);
    request->send(200, "application/json", output);
  });
  
  server.on("/api/logs/clear", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (!authenticateAdmin(request)) return request->requestAuthentication();
    logs.clear();
    request->send(200, "application/json", "{\"success\":true}");
  });
  
  server.on("/api/logs/export", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (!authenticateAny(request)) return request->requestAuthentication();
    
    String csv = "Timestamp,Channel,State,Source\n";
    for (const auto& log : logs) {
      csv += log.timestamp + "," + String(log.channel + 1) + "," + (log.state ? "ON" : "OFF") + "," + log.source + "\n";
    }
    
    AsyncWebServerResponse *response = request->beginResponse(200, "text/csv", csv);
    response->addHeader("Content-Disposition", "attachment; filename=relay_logs_" + String(millis()) + ".csv");
    request->send(response);
  });
  
  server.on("/api/runtime/reset", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (!authenticateAdmin(request)) return request->requestAuthentication();
    for (int i = 0; i < RELAY_COUNT; i++) relayRuntime[i] = 0;
    request->send(200, "application/json", "{\"success\":true}");
  });
  
  server.on("/api/status", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (!authenticateAny(request)) return request->requestAuthentication();
    
    JsonDocument doc;
    doc["uptime"] = millis() / 1000;
    doc["freeHeap"] = ESP.getFreeHeap();
    doc["rtcOk"] = sysStatus.rtcOk;
    doc["patternActive"] = patternActive;
    doc["timerOnlyMode"] = sysStatus.timerOnlyMode;
    doc["wifiClients"] = WiFi.softAPgetStationNum();
    doc["logsCount"] = logs.size();
    
    String output;
    serializeJson(doc, output);
    request->send(200, "application/json", output);
  });
  
  server.on("/api/backup", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (!authenticateAdmin(request)) return request->requestAuthentication();
    
    JsonDocument doc;
    
    JsonArray schedArray = doc["schedules"].to<JsonArray>();
    for (int i = 0; i < RELAY_COUNT; i++) {
      JsonObject s = schedArray.add<JsonObject>();
      s["index"] = i;
      s["name"] = schedules[i].name;
      s["onH"] = schedules[i].onH;
      s["onM"] = schedules[i].onM;
      s["offH"] = schedules[i].offH;
      s["offM"] = schedules[i].offM;
      s["enabled"] = schedules[i].enabled;
    }
    
    JsonArray runtimeArray = doc["runtime"].to<JsonArray>();
    for (int i = 0; i < RELAY_COUNT; i++) runtimeArray.add(relayRuntime[i]);
    
    JsonObject pattern = doc["pattern"].to<JsonObject>();
    pattern["startH"] = patternSched.startHour;
    pattern["startM"] = patternSched.startMinute;
    pattern["stopH"] = patternSched.stopHour;
    pattern["stopM"] = patternSched.stopMinute;
    pattern["enabled"] = patternSched.enabled;
    
    doc["timerOnlyMode"] = sysStatus.timerOnlyMode;
    doc["backupTime"] = getCurrentDateTime();
    doc["version"] = "3.2";
    
    String output;
    serializeJsonPretty(doc, output);
    
    AsyncWebServerResponse *response = request->beginResponse(200, "application/json", output);
    response->addHeader("Content-Disposition", "attachment; filename=scada_backup_" + String(millis()) + ".json");
    request->send(response);
  });
  
  server.on("/api/restore", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (!authenticateAdmin(request)) return request->requestAuthentication();
    if (!request->hasParam("body", true)) return request->send(400, "application/json", "{\"error\":\"No data\"}");
    
    String body = request->getParam("body", true)->value();
    JsonDocument doc;
    DeserializationError error = deserializeJson(doc, body);
    
    if (error) return request->send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
    
    if (doc["schedules"].is<JsonArray>()) {
      for (JsonObject s : doc["schedules"].as<JsonArray>()) {
        int idx = s["index"] | -1;
        if (idx >= 0 && idx < RELAY_COUNT) {
          schedules[idx].name = s["name"] | defaultRelayNames[idx];
          schedules[idx].onH = s["onH"] | 0;
          schedules[idx].onM = s["onM"] | 0;
          schedules[idx].offH = s["offH"] | 0;
          schedules[idx].offM = s["offM"] | 0;
          schedules[idx].enabled = s["enabled"] | false;
        }
      }
      saveSchedules();
    }
    
    if (doc["runtime"].is<JsonArray>()) {
      JsonArray rt = doc["runtime"];
      for (int i = 0; i < RELAY_COUNT && i < rt.size(); i++) {
        relayRuntime[i] = rt[i].as<unsigned long>();
      }
    }
    
    if (doc["pattern"].is<JsonObject>()) {
      JsonObject p = doc["pattern"];
      patternSched.startHour = p["startH"] | patternSched.startHour;
      patternSched.startMinute = p["startM"] | patternSched.startMinute;
      patternSched.stopHour = p["stopH"] | patternSched.stopHour;
      patternSched.stopMinute = p["stopM"] | patternSched.stopMinute;
      patternSched.enabled = p["enabled"] | patternSched.enabled;
      savePatternSchedule();
    }
    
    sysStatus.timerOnlyMode = doc["timerOnlyMode"] | false;
    
    // Reset last trigger states
    for (int i = 0; i < RELAY_COUNT; i++) {
      lastTriggerState[i] = false;
    }
    
    request->send(200, "application/json", "{\"success\":true}");
  });
  
  server.on("/api/factory-reset", HTTP_POST, [](AsyncWebServerRequest *request) {
    if (!authenticateAdmin(request)) return request->requestAuthentication();
    
    prefs.begin("scada", false);
    prefs.clear();
    prefs.end();
    
    logs.clear();
    
    for (int i = 0; i < RELAY_COUNT; i++) {
      relayRuntime[i] = 0;
    }
    
    patternSched.startHour = 7;
    patternSched.startMinute = 0;
    patternSched.stopHour = 18;
    patternSched.stopMinute = 30;
    patternSched.enabled = false;
    
    for (int i = 0; i < RELAY_COUNT; i++) {
      schedules[i].onH = 0;
      schedules[i].onM = 0;
      schedules[i].offH = 0;
      schedules[i].offM = 0;
      schedules[i].enabled = false;
      schedules[i].name = defaultRelayNames[i];
      lastTriggerState[i] = false;
    }
    
    request->send(200, "application/json", "{\"success\":true,\"message\":\"Resetting in 1 second\"}");
    delay(1000);
    ESP.restart();
  });
  
  server.begin();
  Serial.println("Web server started on port 80");
}

// ================= UTILITY FUNCTIONS =================
String formatTime(unsigned long seconds) {
  unsigned long hours = seconds / 3600;
  unsigned long minutes = (seconds % 3600) / 60;
  unsigned long secs = seconds % 60;
  
  char buffer[20];
  sprintf(buffer, "%02lu:%02lu:%02lu", hours, minutes, secs);
  return String(buffer);
}

void checkSystemHealth() {
  unsigned long now = millis();
  sysStatus.uptime = now / 1000;
  sysStatus.wifiClients = WiFi.softAPgetStationNum();
  
  if (now - lastHealthCheck >= 5000) {
    sysStatus.freeHeap = ESP.getFreeHeap();
    sysStatus.loopCount++;
    
    Serial.printf("Uptime: %lus | Free heap: %d bytes | Logs: %d | WiFi clients: %d\n", 
                  sysStatus.uptime, sysStatus.freeHeap, logs.size(), sysStatus.wifiClients);
    Serial.printf("Pattern: %s | Active: %s | RTC: %s\n",
                  patternSched.enabled ? "ENABLED" : "disabled",
                  patternActive ? "ACTIVE" : "inactive",
                  sysStatus.rtcOk ? "OK" : "ERROR");
    
    // Print active schedules for debugging
    for (int i = 0; i < RELAY_COUNT; i++) {
      if (schedules[i].enabled) {
        Serial.printf("  Timer %d: %02d:%02d - %02d:%02d | State: %s\n", 
                      i+1, schedules[i].onH, schedules[i].onM, 
                      schedules[i].offH, schedules[i].offM,
                      lastTriggerState[i] ? "ON" : "OFF");
      }
    }
    
    if (sysStatus.freeHeap < 20000) {
      Serial.println("⚠️ Low memory! Trimming logs...");
      if (logs.size() > 100) {
        logs.erase(logs.begin(), logs.begin() + (logs.size() - 100));
      }
    }
    
    lastHealthCheck = now;
  }
  
  esp_task_wdt_reset();
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("\n\n╔════════════════════════════════════╗");
  Serial.println("║    ESP32 SCADA MASTER 3.2         ║");
  Serial.println("║    Pattern Mode 07:00 - 18:30     ║");
  Serial.println("╚════════════════════════════════════╝\n");
  
  esp_task_wdt_config_t wdt_config = {
    .timeout_ms = WDT_TIMEOUT * 1000,
    .idle_core_mask = 0,
    .trigger_panic = true
  };
  esp_task_wdt_init(&wdt_config);
  esp_task_wdt_add(NULL);
  
  Serial.println("🔧 Initializing components...");
  
  initSPIFFS();
  initRTC();
  initRelays();
  loadAllConfigs();
  initWiFi();
  initWebServer();
  
  Serial.println("\n✅ System ready!");
  Serial.printf("📡 AP IP: %s\n", WiFi.softAPIP().toString().c_str());
  Serial.printf("📊 Free heap: %d bytes\n", ESP.getFreeHeap());
  Serial.printf("⏰ Pattern: %02d:%02d - %02d:%02d %s\n",
                patternSched.startHour, patternSched.startMinute,
                patternSched.stopHour, patternSched.stopMinute,
                patternSched.enabled ? "✅ ENABLED" : "❌ disabled");
  Serial.println("🔄 Relay 1 & 2: Flip-flop 45 menit");
  Serial.println("🔄 Relay 3,4,5: Rotating 20 menit");
  Serial.println("=====================================");
}

// ================= MAIN LOOP =================
void loop() {
  ws.cleanupClients();
  
  if (sysStatus.rtcOk) {
    checkTimers();
    checkPatternSchedule();
    if (patternActive) {
      updatePatternMode();
    }
  }
  
  updateRuntime();
  
  unsigned long now = millis();
  if (now - lastSecond >= 1000) {
    notifyClients();
    lastSecond = now;
  }
  
  checkSystemHealth();
  delay(10);
}
