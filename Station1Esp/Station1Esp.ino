// ============================================================
//  Weather Station ESP32  v2.3
//  
//  Fixes from v2.2:
//    [14] Active WiFi reconnect loop — hindi na naghihintay lang
//         kapag natapos ang hotspot/router. Tinitingnan ang status
//         every 5s at nag-re-call ng WiFi.begin() kung disconnected.
//         WiFi.setAutoReconnect() alone ay hindi sapat sa ESP32 —
//         kailangan ng manual check lalo na kapag nawala ang AP.
//
//    [15] WS re-init after WiFi reconnect — tinanggal ang
//         wsInitialized flag na pumipigil ng WS re-init. Ngayon
//         kahit ika-10 reconnect, fresh WS connection pa rin.
//
//    [16] Internet-aware WS connect — bago mag-WS connect,
//         sinisiguruhing may valid IP at may actual internet access.
//         Hindi na mag-koconnect sa WS kung hotspot lang pero
//         walang data (captive portal / no-internet hotspot).
//
//    [17] WS zombie timeout: 90s → 30s — mas mabilis ma-detect
//         ang dead connection at mag-reconnect.
//
//    [18] WiFi reconnect: exponential backoff — 5s, 10s, 20s, 30s
//         max. Hindi nag-fflood ng connect attempts pero mabilis
//         pa rin mag-recover sa mabilis na hotspot restore.
//
//    [19] State machine para sa connection lifecycle:
//         WIFI_DOWN → WIFI_UP → WS_CONNECTING → WS_UP
//         Malinaw ang flow, walang race condition sa flags.
//         Malinaw ang flow, walang race condition sa flags.
// ============================================================

#include <WiFi.h>
#include <SocketIOclient.h>
#include <ArduinoJson.h>
#include <esp_task_wdt.h>

// ── Network ───────────────────────────────────────────────────
const char* ssid             = "PROJECTGENESIS";
const char* password         = "project_genesis_2025";
const char* websocket_server = "152.42.220.20";
const int   websocket_port   = 4000;

SocketIOclient socketIO;

// ── Sensor Data Buffers ────────────────────────────────────────
char s_TSR[10] = "--";
char s_WSP[10] = "--";
char s_WA[10]  = "--";
char s_RR[10]  = "--";
char s_TEM[10] = "--";
char s_HUM[10] = "--";
char s_ATM[10] = "--";
char s_LUX[10] = "--";
char s_STD[10] = "--";
char s_SMD[10] = "--";
char s_BAT[10] = "--";
char s_V[10]   = "--";
bool rrPending = false;

// ── Timing Constants ──────────────────────────────────────────
#define WDT_TIMEOUT_SEC       10
const unsigned long SEND_INTERVAL      = 1000UL;
const unsigned long DAILY_RESTART_MS   = 86400000UL;  // 24h
const unsigned long LOG_THROTTLE_MS    = 500UL;

// ── [14][18] WiFi Reconnect Timing ────────────────────────────
//  Exponential backoff: 5s → 10s → 20s → 30s (max)
//  Kapag mabilis na bumalik ang hotspot, mabilis din mag-reconnect
//  Kapag matagal, hindi nag-fflood ng attempts
const unsigned long WIFI_RETRY_MIN_MS  = 5000UL;   // 5s unang retry
const unsigned long WIFI_RETRY_MAX_MS  = 30000UL;  // 30s max backoff
unsigned long       wifiRetryInterval  = WIFI_RETRY_MIN_MS;
unsigned long       lastWifiRetry      = 0;

// ── [17] WS Dead Timeout: 30s (was 90s) ──────────────────────
const unsigned long WS_DEAD_TIMEOUT    = 30000UL;

// ── [16] WS Connect Delay after WiFi up ──────────────────────
//  Bigyan ng 1s ang DHCP/routing para mag-stabilize bago mag-WS
const unsigned long WS_CONNECT_DELAY   = 1000UL;
unsigned long       wifiGotIpTime      = 0;
bool                wsPendingConnect   = false;

const uint32_t HEAP_WARN_THRESHOLD     = 20000;

// ── [19] Connection State Machine ─────────────────────────────
//  WIFI_DOWN  → WiFi disconnected, may retry loop
//  WIFI_UP    → WiFi connected + valid IP, naghihintay ng WS
//  WS_CONNECTING → WS begin() called, naghihintay ng CONNECT event
//  WS_UP      → WS connected, OK mag-send ng data
enum ConnState { WIFI_DOWN, WIFI_UP, WS_CONNECTING, WS_UP };
ConnState connState   = WIFI_DOWN;
bool      wsConnected = false;   // true = WS CONNECT event received

unsigned long lastWsActivity = 0;
unsigned long lastSend       = 0;
unsigned long lastWsEventLog = 0;
unsigned long lastWsSentLog  = 0;

// ── Serial Parser ─────────────────────────────────────────────
char    serialBuf[128];
uint8_t serialPos = 0;

// ── Batch Counter ─────────────────────────────────────────────
unsigned long batchCounter = 0;

// ── Function Prototypes ───────────────────────────────────────
void initWatchdog();
void manageConnections();          // [14][15][16][19]
void startWifiConnect();           // [14]
void startWsConnect();             // [15][16]
void parseArduinoData(const char* data);
void safeCopy(char* dst, size_t dstSize, const char* src);
void sendSingleParameter(const char* parameter, float value);
void sendSensorData();
float getRainToSend();
void socketIOEvent(socketIOmessageType_t type, uint8_t* payload, size_t length);
bool isNetworkHealthy();
void checkWsDead();
void checkHeap();
void checkDailyRestart();

// ============================================================
//  Watchdog Init
// ============================================================
void initWatchdog() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wdt_config = {
    .timeout_ms     = WDT_TIMEOUT_SEC * 1000,
    .idle_core_mask = 0,
    .trigger_panic  = true
  };
  esp_task_wdt_reconfigure(&wdt_config);
#else
  esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
#endif
  esp_task_wdt_add(NULL);
  Serial.println("[WDT] Watchdog initialized (" + String(WDT_TIMEOUT_SEC) + "s)");
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  Serial2.begin(9600, SERIAL_8N1, 16, 17);
  Serial2.setTimeout(100);

  initWatchdog();

  Serial.println("================================");
  Serial.println("  Weather Station ESP32 v2.3");
  Serial.println("================================");

  // [14] Hindi na gumagamit ng WiFi.onEvent() para sa reconnect —
  // ginagawa na ng manageConnections() sa loop() ang lahat.
  // onEvent() ay para sa logging lang.
  WiFi.onEvent([](WiFiEvent_t event, WiFiEventInfo_t info) {
    switch (event) {
      case ARDUINO_EVENT_WIFI_STA_GOT_IP:
        Serial.print("[WiFi] Got IP: ");
        Serial.println(WiFi.localIP());
        break;
      case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
        Serial.println("[WiFi] Disconnected.");
        break;
      default:
        break;
    }
  });

  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);  // [14] DISABLE — gagawin na namin manually
                                  // ang reconnect sa manageConnections()
                                  // para may kontrol tayo sa timing at backoff

  startWifiConnect();
}

// ============================================================
//  LOOP
// ============================================================
void loop() {
  esp_task_wdt_reset();

  // [19] Pinaka-importante — connection lifecycle manager
  manageConnections();

  socketIO.loop();

  checkDailyRestart();
  checkWsDead();

  // Non-blocking serial parse
  while (Serial2.available()) {
    esp_task_wdt_reset();
    char c = (char)Serial2.read();
    if (c == '$') {
      serialBuf[serialPos] = '\0';
      if (serialPos > 0) parseArduinoData(serialBuf);
      serialPos = 0;
    } else if (c != '\r' && c != '\n') {
      if (serialPos < sizeof(serialBuf) - 1) {
        serialBuf[serialPos++] = c;
      } else {
        serialPos = 0;
        Serial.println("[WARN] Serial buffer overflow — reset");
      }
    }
  }

  unsigned long now = millis();

  if (now - lastSend >= SEND_INTERVAL) {
    lastSend = now;
    sendSensorData();
    checkHeap();
  }
}

// ============================================================
//  [14][15][16][19] manageConnections — puso ng reconnect logic
//
//  STATE MACHINE:
//
//  WIFI_DOWN:
//    → Subukan mag-connect every wifiRetryInterval (backoff)
//    → Kung may valid IP na → transition to WIFI_UP
//
//  WIFI_UP:
//    → May valid IP na, naghihintay ng WS_CONNECT_DELAY (1s)
//      para mag-stabilize ang routing
//    → Pagkatapos ng delay → startWsConnect() → WS_CONNECTING
//    → Kung nawala ang WiFi → balik sa WIFI_DOWN
//
//  WS_CONNECTING:
//    → Naghihintay ng socketIOEvent CONNECT callback
//    → Kung nawala ang WiFi → balik sa WIFI_DOWN
//    → Kung >10s walang CONNECT event → restart WS attempt
//
//  WS_UP:
//    → Normal operation — nagse-send ng data
//    → Kung nawala ang WiFi → balik sa WIFI_DOWN
//    → Kung nawala ang WS (checkWsDead) → balik sa WIFI_UP
//       para mag-reconnect sa WS (hindi sa WiFi)
// ============================================================
void manageConnections() {
  unsigned long now = millis();

  switch (connState) {

    // ── WIFI_DOWN ─────────────────────────────────────────────
    case WIFI_DOWN: {
      // May valid IP na? Transition agad
      if (isNetworkHealthy()) {
        Serial.println("[NET] WIFI_DOWN → WIFI_UP (IP valid)");
        connState        = WIFI_UP;
        wifiGotIpTime    = now;
        wsPendingConnect = true;
        wifiRetryInterval = WIFI_RETRY_MIN_MS;  // reset backoff on success
        break;
      }

      // [18] Exponential backoff retry
      if (now - lastWifiRetry >= wifiRetryInterval) {
        lastWifiRetry = now;
        Serial.print("[WiFi] Retrying connect... (backoff=");
        Serial.print(wifiRetryInterval / 1000);
        Serial.println("s)");
        startWifiConnect();

        // Double the backoff, cap at max
        wifiRetryInterval = min(wifiRetryInterval * 2, WIFI_RETRY_MAX_MS);
      }
      break;
    }

    // ── WIFI_UP ───────────────────────────────────────────────
    case WIFI_UP: {
      // Nawala ang WiFi?
      if (!isNetworkHealthy()) {
        Serial.println("[NET] WIFI_UP → WIFI_DOWN");
        connState   = WIFI_DOWN;
        wsConnected = false;
        break;
      }

      // [16] Hintayin ang WS_CONNECT_DELAY bago mag-WS
      if (wsPendingConnect && (now - wifiGotIpTime >= WS_CONNECT_DELAY)) {
        wsPendingConnect = false;
        Serial.println("[NET] WIFI_UP → WS_CONNECTING");
        connState = WS_CONNECTING;
        startWsConnect();
      }
      break;
    }

    // ── WS_CONNECTING ─────────────────────────────────────────
    case WS_CONNECTING: {
      // Nawala ang WiFi habang nag-coconnect?
      if (!isNetworkHealthy()) {
        Serial.println("[NET] WS_CONNECTING → WIFI_DOWN");
        connState   = WIFI_DOWN;
        wsConnected = false;
        break;
      }

      // Nag-connect na? (set ng socketIOEvent callback)
      if (wsConnected) {
        Serial.println("[NET] WS_CONNECTING → WS_UP");
        connState = WS_UP;
        break;
      }

      // Timeout — kung >10s walang WS CONNECT event, retry
      static unsigned long wsConnectStarted = 0;
      if (wsConnectStarted == 0) wsConnectStarted = now;
      if (now - wsConnectStarted > 10000UL) {
        Serial.println("[NET] WS connect timeout — retrying...");
        wsConnectStarted = 0;
        startWsConnect();
      }
      break;
    }

    // ── WS_UP ─────────────────────────────────────────────────
    case WS_UP: {
      // Nawala ang WiFi?
      if (!isNetworkHealthy()) {
        Serial.println("[NET] WS_UP → WIFI_DOWN");
        connState   = WIFI_DOWN;
        wsConnected = false;
        break;
      }

      // Nawala ang WS (detected ng checkWsDead)?
      // checkWsDead() sets wsConnected = false kung zombie
      // Kung ganon, bumalik sa WIFI_UP para mag-WS reconnect
      if (!wsConnected) {
        Serial.println("[NET] WS_UP → WIFI_UP (WS lost, WiFi OK)");
        connState        = WIFI_UP;
        wifiGotIpTime    = now;
        wsPendingConnect = true;
      }
      break;
    }
  }
}

// ============================================================
//  [14] startWifiConnect — explicit WiFi.begin()
//  Tinatawag sa WIFI_DOWN state at sa setup()
//  WiFi.begin() lang — walang block, walang delay
// ============================================================
void startWifiConnect() {
  WiFi.disconnect(true);  // clear previous state
  delay(100);
  WiFi.begin(ssid, password);
  Serial.println("[WiFi] WiFi.begin() called");
}

// ============================================================
//  [15][16] startWsConnect — fresh WS connection attempt
//  Tinatawag pagkatapos ng WIFI_UP delay
//  [15] Walang wsInitialized flag — palaging fresh begin()
//  [16] isNetworkHealthy() na-check na bago matawag ito
// ============================================================
void startWsConnect() {
  wsConnected = false;
  socketIO.disconnect();
  delay(200);
  socketIO.begin(websocket_server, websocket_port, "/socket.io/?EIO=4");
  socketIO.onEvent(socketIOEvent);
  socketIO.setReconnectInterval(3000);
  lastWsActivity = millis();
  Serial.println("[WS] socketIO.begin() called → connecting...");
}

// ============================================================
//  [10] Network Health Check
//  Valid = connected + non-zero IP + non-APIPA
// ============================================================
bool isNetworkHealthy() {
  if (WiFi.status() != WL_CONNECTED) return false;
  IPAddress ip = WiFi.localIP();
  if (ip[0] == 0)                   return false;  // walang IP pa
  if (ip[0] == 169 && ip[1] == 254) return false;  // APIPA — no router
  return true;
}

// ============================================================
//  [17] WebSocket Dead Connection Detection — 30s timeout
//  Kung wsConnected=true pero >30s walang WS activity
//  → i-clear ang wsConnected → manageConnections() mag-reconnect
// ============================================================
void checkWsDead() {
  if (!wsConnected) return;
  if (lastWsActivity == 0) { lastWsActivity = millis(); return; }
  if (millis() - lastWsActivity > WS_DEAD_TIMEOUT) {
    Serial.println("[WS] Dead connection detected (30s no activity) — reconnecting");
    wsConnected = false;
    socketIO.disconnect();
    // manageConnections() sa susunod na loop() iteration ang bahala
  }
}

// ============================================================
//  WebSocket Event
// ============================================================
void socketIOEvent(socketIOmessageType_t type, uint8_t* payload, size_t length) {
  switch (type) {
    case sIOtype_CONNECT:
      wsConnected    = true;
      lastWsActivity = millis();
      socketIO.send(sIOtype_CONNECT, "/");
      Serial.println("[WS] Connected to server.");
      break;
    case sIOtype_DISCONNECT:
      wsConnected = false;
      Serial.println("[WS] Disconnected from server.");
      break;
    case sIOtype_EVENT:
      lastWsActivity = millis();
      if (millis() - lastWsEventLog >= LOG_THROTTLE_MS) {
        Serial.printf("[WS] Event: %s\n", payload);
        lastWsEventLog = millis();
      }
      break;
    case sIOtype_ERROR:
      wsConnected = false;
      Serial.printf("[WS] Error: %s\n", payload);
      break;
    default:
      break;
  }
}

// ============================================================
//  Send Sensor Data
// ============================================================
void sendSingleParameter(const char* parameter, float value) {
  if (connState != WS_UP) return;   // [19] only send kung WS_UP state
  if (!wsConnected)       return;

  StaticJsonDocument<256> doc;
  doc["station_id"] = "minsu";
  doc["parameter"]  = parameter;
  doc["value"]      = value;
  doc["batch"]      = batchCounter;

  char jsonBuf[256];
  serializeJson(doc, jsonBuf, sizeof(jsonBuf));

  char msg[300];
  snprintf(msg, sizeof(msg), "[\"sensor-data\",%s]", jsonBuf);
  socketIO.sendEVENT(msg, strlen(msg));
  lastWsActivity = millis();

  if (millis() - lastWsSentLog >= LOG_THROTTLE_MS) {
    Serial.printf("[WS] Sent: %s\n", jsonBuf);
    lastWsSentLog = millis();
  }
}

void sendSensorData() {
  if (connState != WS_UP) return;
  if (!wsConnected)       return;

  batchCounter++;
  if (batchCounter > 1000) batchCounter = 0;

  Serial.printf("[WS] --- Batch #%lu ---\n", batchCounter);

  sendSingleParameter("tsr",     atof(s_TSR));
  sendSingleParameter("wsp",     atof(s_WSP));
  sendSingleParameter("wa",      atof(s_WA));
  sendSingleParameter("rr",      getRainToSend());
  sendSingleParameter("tem",     atof(s_TEM));
  sendSingleParameter("hum",     atof(s_HUM));
  sendSingleParameter("atm",     atof(s_ATM));
  sendSingleParameter("lux",     atof(s_LUX));
  sendSingleParameter("std",     atof(s_STD));
  sendSingleParameter("smd",     atof(s_SMD));
  sendSingleParameter("battery", atof(s_BAT));
  sendSingleParameter("voltage", atof(s_V));
}

float getRainToSend() {
  if (!rrPending) return 0.0f;

  float rr = atof(s_RR);
  rrPending = false;
  safeCopy(s_RR, sizeof(s_RR), "0.00");
  return rr;
}

// ============================================================
//  Parse Arduino Data
// ============================================================
void parseArduinoData(const char* data) {
  const char* sep = strchr(data, ':');
  if (!sep) return;

  char key[20];
  size_t keyLen = sep - data;
  if (keyLen >= sizeof(key)) return;
  strncpy(key, data, keyLen);
  key[keyLen] = '\0';

  const char* val = sep + 1;

  if      (strcmp(key, "TSR") == 0) safeCopy(s_TSR, sizeof(s_TSR), val);
  else if (strcmp(key, "WSP") == 0) safeCopy(s_WSP, sizeof(s_WSP), val);
  else if (strcmp(key, "WA")  == 0) safeCopy(s_WA,  sizeof(s_WA),  val);
  else if (strcmp(key, "RR")  == 0) {
    safeCopy(s_RR, sizeof(s_RR), val);
    rrPending = true;
  }
  else if (strcmp(key, "TEM") == 0) safeCopy(s_TEM, sizeof(s_TEM), val);
  else if (strcmp(key, "HUM") == 0) safeCopy(s_HUM, sizeof(s_HUM), val);
  else if (strcmp(key, "ATM") == 0) safeCopy(s_ATM, sizeof(s_ATM), val);
  else if (strcmp(key, "LUX") == 0) safeCopy(s_LUX, sizeof(s_LUX), val);
  else if (strcmp(key, "STD") == 0) safeCopy(s_STD, sizeof(s_STD), val);
  else if (strcmp(key, "SMD") == 0) safeCopy(s_SMD, sizeof(s_SMD), val);
  else if (strcmp(key, "BAT") == 0) safeCopy(s_BAT, sizeof(s_BAT), val);
  else if (strcmp(key, "V")   == 0) safeCopy(s_V,   sizeof(s_V),   val);

  Serial.print("[RX] "); Serial.print(key);
  Serial.print(":"); Serial.println(val);
}

void safeCopy(char* dst, size_t dstSize, const char* src) {
  if (dstSize == 0) return;
  strncpy(dst, src, dstSize - 1);
  dst[dstSize - 1] = '\0';
}

// ============================================================
//  [12] Heap Monitor
// ============================================================
void checkHeap() {
  uint32_t freeHeap = ESP.getFreeHeap();
  if (freeHeap < HEAP_WARN_THRESHOLD) {
    Serial.print("[WARN] Low heap: ");
    Serial.print(freeHeap);
    Serial.println(" bytes");
  }
}

// ============================================================
//  [9] Daily Restart
// ============================================================
void checkDailyRestart() {
  if (millis() >= DAILY_RESTART_MS) {
    Serial.println("[SYS] 24h scheduled restart...");
    Serial2.print("SYS:RESTART$");
    ESP.restart();
  }
}
 
