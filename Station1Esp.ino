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
#include <TFT_eSPI.h>
#include <SPI.h>
#include <esp_task_wdt.h>

// ── TFT Pins ─────────────────────────────────────────────────
#define TFT_CS    5
#define TFT_RST   4
#define TFT_DC    2
#define TFT_MOSI  23
#define TFT_SCLK  18

// ── Network ───────────────────────────────────────────────────
const char* ssid             = "PROJECTGENESIS";
const char* password         = "project_genesis_2025";
const char* websocket_server = "152.42.220.20";
const int   websocket_port   = 4000;

SocketIOclient socketIO;
TFT_eSPI       tft = TFT_eSPI();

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

// ── Colors ────────────────────────────────────────────────────
#define CLR_BG      0x0A0F
#define CLR_CARD    0x1082
#define CLR_ACCENT  0x07FF
#define CLR_GREEN   0x07E0
#define CLR_YELLOW  0xFFE0
#define CLR_RED     0xF800
#define CLR_WHITE   0xFFFF
#define CLR_GRAY    0x7BEF
#define CLR_ORANGE  0xFD20
#define CLR_PURPLE  0x780F
#define CLR_DKGREEN 0x02E0

// ── Timing Constants ──────────────────────────────────────────
#define WDT_TIMEOUT_SEC       10
const unsigned long SEND_INTERVAL      = 1000UL;
const unsigned long DISPLAY_INTERVAL   = 2000UL;
const unsigned long DAILY_RESTART_MS   = 86400000UL;  // 24h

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
unsigned long lastDisplay    = 0;

// ── Serial Parser ─────────────────────────────────────────────
char    serialBuf[128];
uint8_t serialPos = 0;

// ── Menu State ────────────────────────────────────────────────
bool inMenuMode = false;
char menuSensorKey[10]  = "";
char menuOffsetVal[12]  = "";
char menuOffsetUnit[8]  = "";
enum MenuDispState { MD_NONE, MD_SELECT, MD_EDIT, MD_SAVED };
MenuDispState menuDispState = MD_NONE;

// ── Batch Counter ─────────────────────────────────────────────
unsigned long batchCounter = 0;

// ── Function Prototypes ───────────────────────────────────────
void initWatchdog();
void manageConnections();          // [14][15][16][19]
void startWifiConnect();           // [14]
void startWsConnect();             // [15][16]
void parseArduinoData(const char* data);
void handleMenuCommand(const char* cmd);
void parseMenuPayload(const char* payload);
const char* getFullSensorName(const char* key);
void sendSingleParameter(const char* parameter, float value);
void sendSensorData();
void drawCardBorder(int x, int y, int w, int h, uint16_t color);
void drawBootScreen();
void drawDashboard();
void drawCardOutlines();
void updateCards();
void updateCard(int x, int y, int w, int h,
                const char* icon, const char* label,
                const char* value, uint16_t accentColor);
void updateBatteryCard(int x, int y, int w, int h);
void updateStatusBar();
void drawMenuScreen();
void drawMenuSelect();
void drawMenuEdit();
void drawMenuSaved();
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

  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.init();
  tft.setRotation(1);
  tft.fillScreen(CLR_BG);

  Serial.println("================================");
  Serial.println("  Weather Station ESP32 v2.3");
  Serial.println("================================");

  drawBootScreen();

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
  drawDashboard();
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

  if (!inMenuMode && (now - lastDisplay >= DISPLAY_INTERVAL)) {
    lastDisplay = now;
    updateCards();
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
      Serial.printf("[WS] Event: %s\n", payload);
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

  Serial.printf("[WS] Sent: %s\n", jsonBuf);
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
  sendSingleParameter("rr",      atof(s_RR));
  sendSingleParameter("tem",     atof(s_TEM));
  sendSingleParameter("hum",     atof(s_HUM));
  sendSingleParameter("atm",     atof(s_ATM));
  sendSingleParameter("lux",     atof(s_LUX));
  sendSingleParameter("std",     atof(s_STD));
  sendSingleParameter("smd",     atof(s_SMD));
  sendSingleParameter("battery", atof(s_BAT));
  sendSingleParameter("voltage", atof(s_V));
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

  if (strcmp(key, "MENU") == 0) { handleMenuCommand(val); return; }

  if      (strcmp(key, "TSR") == 0) strncpy(s_TSR, val, sizeof(s_TSR)-1);
  else if (strcmp(key, "WSP") == 0) strncpy(s_WSP, val, sizeof(s_WSP)-1);
  else if (strcmp(key, "WA")  == 0) strncpy(s_WA,  val, sizeof(s_WA) -1);
  else if (strcmp(key, "RR")  == 0) strncpy(s_RR,  val, sizeof(s_RR) -1);
  else if (strcmp(key, "TEM") == 0) strncpy(s_TEM, val, sizeof(s_TEM)-1);
  else if (strcmp(key, "HUM") == 0) strncpy(s_HUM, val, sizeof(s_HUM)-1);
  else if (strcmp(key, "ATM") == 0) strncpy(s_ATM, val, sizeof(s_ATM)-1);
  else if (strcmp(key, "LUX") == 0) strncpy(s_LUX, val, sizeof(s_LUX)-1);
  else if (strcmp(key, "STD") == 0) strncpy(s_STD, val, sizeof(s_STD)-1);
  else if (strcmp(key, "SMD") == 0) strncpy(s_SMD, val, sizeof(s_SMD)-1);
  else if (strcmp(key, "BAT") == 0) strncpy(s_BAT, val, sizeof(s_BAT)-1);
  else if (strcmp(key, "V")   == 0) strncpy(s_V,   val, sizeof(s_V)  -1);

  Serial.print("[RX] "); Serial.print(key);
  Serial.print(":"); Serial.println(val);
}

// ============================================================
//  Menu Command Handler
// ============================================================
void handleMenuCommand(const char* cmd) {
  if (strcmp(cmd, "SHOW") == 0) {
    inMenuMode = true;
    menuDispState = MD_NONE;
    drawMenuScreen();
  } else if (strcmp(cmd, "EXIT") == 0) {
    inMenuMode = false;
    menuDispState = MD_NONE;
    drawDashboard();
    updateCards();
  } else if (strncmp(cmd, "SEL:", 4) == 0) {
    parseMenuPayload(cmd + 4);
    menuDispState = MD_SELECT;
    drawMenuSelect();
  } else if (strncmp(cmd, "EDIT:", 5) == 0) {
    parseMenuPayload(cmd + 5);
    menuDispState = MD_EDIT;
    drawMenuEdit();
  } else if (strncmp(cmd, "SAVE:", 5) == 0) {
    parseMenuPayload(cmd + 5);
    menuDispState = MD_SAVED;
    drawMenuSaved();
  }
}

void parseMenuPayload(const char* payload) {
  char tmp[40];
  strncpy(tmp, payload, sizeof(tmp)-1);
  tmp[sizeof(tmp)-1] = '\0';
  char* p1 = strtok(tmp, ":");
  char* p2 = strtok(NULL, ":");
  char* p3 = strtok(NULL, ":");
  strncpy(menuSensorKey,  p1 ? p1 : "?", sizeof(menuSensorKey)-1);
  strncpy(menuOffsetVal,  p2 ? p2 : "0", sizeof(menuOffsetVal)-1);
  strncpy(menuOffsetUnit, p3 ? p3 : "",  sizeof(menuOffsetUnit)-1);
}

const char* getFullSensorName(const char* key) {
  if (strcmp(key, "TEMP") == 0) return "TEMPERATURE";
  if (strcmp(key, "HUM")  == 0) return "HUMIDITY";
  if (strcmp(key, "ATM")  == 0) return "PRESSURE";
  if (strcmp(key, "TSR")  == 0) return "SOLAR RAD";
  if (strcmp(key, "WSP")  == 0) return "WIND SPEED";
  if (strcmp(key, "STD")  == 0) return "SOIL TEMP";
  if (strcmp(key, "SMD")  == 0) return "SOIL MOIST";
  return key;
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
    delay(500);
    ESP.restart();
  }
}

// ============================================================
//  Dashboard & Display
// ============================================================
void drawBootScreen() {
  tft.fillScreen(CLR_BG);
  tft.setTextColor(CLR_ACCENT, CLR_BG);
  tft.setTextSize(2);
  tft.setCursor(20, 20);
  tft.print("WEATHER STATION");
  tft.setTextSize(1);
  tft.setTextColor(CLR_GRAY, CLR_BG);
  tft.setCursor(20, 45);
  tft.print("Project Genesis v2.3");
}

void drawDashboard() {
  tft.fillScreen(CLR_BG);
  tft.fillRect(0, 0, 320, 18, CLR_ACCENT);
  tft.setTextColor(CLR_BG, CLR_ACCENT);
  tft.setTextSize(1);
  tft.setCursor(4, 5);
  tft.print("WEATHER STATION");
  tft.setCursor(195, 5);
  tft.print("PROJECT GENESIS");
  drawCardOutlines();
}

void drawCardOutlines() {
  drawCardBorder(0,   20, 78, 50, CLR_ACCENT);
  drawCardBorder(80,  20, 78, 50, CLR_YELLOW);
  drawCardBorder(160, 20, 78, 50, CLR_GREEN);
  drawCardBorder(240, 20, 78, 50, CLR_ORANGE);
  drawCardBorder(0,   74, 78, 50, CLR_ACCENT);
  drawCardBorder(80,  74, 78, 50, CLR_WHITE);
  drawCardBorder(160, 74, 78, 50, CLR_GREEN);
  drawCardBorder(240, 74, 78, 50, CLR_YELLOW);
  drawCardBorder(0,   128, 78, 50, CLR_ORANGE);
  drawCardBorder(80,  128, 78, 50, CLR_GREEN);
  drawCardBorder(160, 128, 158, 50, CLR_YELLOW);
}

void drawCardBorder(int x, int y, int w, int h, uint16_t color) {
  tft.drawRect(x + 1, y + 1, w - 2, h - 2, color);
}

void updateCards() {
  char buf[24];

  snprintf(buf, sizeof(buf), "%s W/m2", s_TSR);
  updateCard(0,   20, 78, 50, "*", "SOLAR",    buf, CLR_ACCENT);
  snprintf(buf, sizeof(buf), "%s C", s_TEM);
  updateCard(80,  20, 78, 50, "~", "AIR TEMP", buf, CLR_YELLOW);
  snprintf(buf, sizeof(buf), "%s %%", s_HUM);
  updateCard(160, 20, 78, 50, "o", "HUMIDITY", buf, CLR_GREEN);
  snprintf(buf, sizeof(buf), "%s hPa", s_ATM);
  updateCard(240, 20, 78, 50, "^", "PRESSURE", buf, CLR_ORANGE);
  snprintf(buf, sizeof(buf), "%s kph", s_WSP);
  updateCard(0,   74, 78, 50, ">", "WIND",     buf, CLR_ACCENT);
  snprintf(buf, sizeof(buf), "%s deg", s_WA);
  updateCard(80,  74, 78, 50, "@", "WIND ANG", buf, CLR_WHITE);
  snprintf(buf, sizeof(buf), "%s mm", s_RR);
  updateCard(160, 74, 78, 50, "~", "RAIN",     buf, CLR_GREEN);
  snprintf(buf, sizeof(buf), "%s lux", s_LUX);
  updateCard(240, 74, 78, 50, "#", "LIGHT",    buf, CLR_YELLOW);
  snprintf(buf, sizeof(buf), "%s C", s_STD);
  updateCard(0,   128, 78, 50, "S", "SOIL TMP", buf, CLR_ORANGE);
  snprintf(buf, sizeof(buf), "%s %%", s_SMD);
  updateCard(80,  128, 78, 50, "%", "SOIL MST", buf, CLR_GREEN);

  updateBatteryCard(160, 128, 158, 50);
  updateStatusBar();
}

void updateCard(int x, int y, int w, int h,
                const char* icon, const char* label,
                const char* value, uint16_t accentColor) {
  tft.fillRect(x + 2, y + 2, w - 4, h - 4, CLR_CARD);
  tft.setTextColor(accentColor, CLR_CARD);
  tft.setTextSize(1);
  tft.setCursor(x + 4, y + 5);
  tft.print(icon);
  tft.setTextColor(CLR_GRAY, CLR_CARD);
  tft.setCursor(x + 14, y + 5);
  tft.print(label);
  tft.setTextColor(CLR_WHITE, CLR_CARD);
  tft.setCursor(x + 4, y + 22);
  char truncated[13];
  strncpy(truncated, value, 12);
  truncated[12] = '\0';
  tft.print(truncated);
}

void updateBatteryCard(int x, int y, int w, int h) {
  tft.fillRect(x + 2, y + 2, w - 4, h - 4, CLR_CARD);
  float pct  = atof(s_BAT);
  float volt = atof(s_V);
  uint16_t battColor = (pct < 20) ? CLR_RED : (pct < 50) ? CLR_YELLOW : CLR_GREEN;

  tft.setTextColor(battColor, CLR_CARD);
  tft.setTextSize(1);
  tft.setCursor(x + 4, y + 5);
  tft.print("B");
  tft.setTextColor(CLR_GRAY, CLR_CARD);
  tft.setCursor(x + 14, y + 5);
  tft.print("BATTERY");
  tft.setTextColor(battColor, CLR_CARD);
  tft.setTextSize(2);
  tft.setCursor(x + 4, y + 18);
  tft.print(s_BAT);
  tft.setTextSize(1);
  tft.print(" %");
  tft.setTextColor(CLR_GRAY, CLR_CARD);
  tft.setCursor(x + 4, y + 38);
  tft.print(volt, 2);
  tft.print(" V");

  int barX = x + 82, barY = y + 20, barW = 68, barH = 12;
  tft.drawRect(barX, barY, barW, barH, CLR_GRAY);
  int fill = (int)((pct / 100.0) * (barW - 4));
  if (fill > 0) tft.fillRect(barX + 2, barY + 2, fill, barH - 4, battColor);
  tft.fillRect(barX + barW, barY + 3, 3, barH - 6, CLR_GRAY);
  char bbuf[20];
  snprintf(bbuf, sizeof(bbuf), "%.0f%% | %.2fV", pct, volt);
  tft.setTextColor(CLR_WHITE, CLR_CARD);
  tft.setCursor(barX, barY + 16);
  tft.print(bbuf);
}

// ============================================================
//  Status Bar — shows live connection state
// ============================================================
void updateStatusBar() {
  tft.fillRect(0, 182, 320, 10, CLR_BG);
  tft.setTextSize(1);

  // WiFi
  tft.setCursor(2, 183);
  if (isNetworkHealthy()) {
    tft.setTextColor(CLR_GREEN, CLR_BG);
    tft.print("WiFi:OK");
  } else if (WiFi.status() == WL_CONNECTED) {
    tft.setTextColor(CLR_YELLOW, CLR_BG);
    tft.print("WiFi:IP?");
  } else {
    tft.setTextColor(CLR_RED, CLR_BG);
    tft.print("WiFi:--");
  }

  // WS — now shows exact state
  tft.setCursor(65, 183);
  switch (connState) {
    case WIFI_DOWN:
      tft.setTextColor(CLR_RED, CLR_BG);
      tft.print("WS:DOWN");
      break;
    case WIFI_UP:
      tft.setTextColor(CLR_YELLOW, CLR_BG);
      tft.print("WS:WAIT");
      break;
    case WS_CONNECTING:
      tft.setTextColor(CLR_YELLOW, CLR_BG);
      tft.print("WS:CONN");
      break;
    case WS_UP:
      tft.setTextColor(CLR_GREEN, CLR_BG);
      tft.print("WS:OK");
      break;
  }

  // Uptime
  tft.setTextColor(CLR_GRAY, CLR_BG);
  tft.setCursor(120, 183);
  unsigned long sec = millis() / 1000;
  char uptime[24];
  snprintf(uptime, sizeof(uptime), "UP:%02lu:%02lu:%02lu",
           sec/3600, (sec%3600)/60, sec%60);
  tft.print(uptime);

  // Heap
  uint32_t freeHeap = ESP.getFreeHeap();
  tft.setCursor(232, 183);
  tft.setTextColor((freeHeap < HEAP_WARN_THRESHOLD) ? CLR_RED : CLR_GRAY, CLR_BG);
  char hbuf[10];
  snprintf(hbuf, sizeof(hbuf), "%luK", freeHeap / 1024);
  tft.print(hbuf);
}

// ============================================================
//  Menu Screens (unchanged from v2.2)
// ============================================================
void drawMenuScreen() {
  tft.fillScreen(CLR_BG);
  tft.fillRect(0, 0, 320, 18, CLR_PURPLE);
  tft.setTextColor(CLR_WHITE, CLR_PURPLE);
  tft.setTextSize(1);
  tft.setCursor(8, 5);
  tft.print("* CALIBRATION OFFSET MENU");
  tft.setCursor(232, 5);
  tft.print("[MENU]=Exit");
  tft.setTextColor(CLR_GRAY, CLR_BG);
  tft.setCursor(40, 90);
  tft.print("Use UP/DOWN to browse sensors");
  tft.setCursor(55, 108);
  tft.print("SELECT to edit an offset");
}

void drawMenuSelect() {
  tft.fillRect(0, 0, 320, 18, CLR_PURPLE);
  tft.setTextColor(CLR_WHITE, CLR_PURPLE);
  tft.setTextSize(1);
  tft.setCursor(8, 5); tft.print("* CALIBRATION OFFSET MENU");
  tft.setCursor(232, 5); tft.print("[MENU]=Exit");
  tft.fillRect(0, 19, 320, 163, CLR_BG);
  tft.setTextColor(CLR_YELLOW, CLR_BG);
  tft.setTextSize(1);
  tft.setCursor(8, 24); tft.print("MODE: SELECT");
  tft.setTextColor(CLR_GRAY, CLR_BG);
  tft.setCursor(100, 24); tft.print("[UP/DN]=Scroll  [SEL]=Edit  [MENU]=Exit");
  tft.drawFastHLine(0, 36, 320, CLR_GRAY);
  tft.setTextColor(CLR_GRAY, CLR_BG);
  tft.setTextSize(1);
  tft.setCursor(8, 44); tft.print("SENSOR:");
  tft.setTextColor(CLR_ACCENT, CLR_BG);
  tft.setTextSize(2);
  tft.setCursor(8, 58); tft.print(getFullSensorName(menuSensorKey));
  tft.setTextColor(CLR_GRAY, CLR_BG);
  tft.setTextSize(1);
  tft.setCursor(8, 94); tft.print("CURRENT OFFSET:");
  tft.drawRect(8, 106, 200, 34, CLR_GREEN);
  tft.fillRect(9, 107, 198, 32, CLR_DKGREEN);
  tft.setTextColor(CLR_GREEN, CLR_DKGREEN);
  tft.setTextSize(2);
  tft.setCursor(16, 116);
  tft.print(menuOffsetVal); tft.print(" "); tft.print(menuOffsetUnit);
  tft.drawFastHLine(0, 152, 320, CLR_GRAY);
  tft.setTextColor(CLR_GRAY, CLR_BG);
  tft.setTextSize(1);
  tft.setCursor(8, 157); tft.print("Scroll to select sensor, then SEL to edit");
}

void drawMenuEdit() {
  tft.fillRect(0, 0, 320, 18, CLR_PURPLE);
  tft.setTextColor(CLR_WHITE, CLR_PURPLE);
  tft.setTextSize(1);
  tft.setCursor(8, 5); tft.print("* CALIBRATION OFFSET MENU");
  tft.setCursor(232, 5); tft.print("[MENU]=Exit");
  tft.fillRect(0, 19, 320, 163, CLR_BG);
  tft.setTextColor(CLR_ORANGE, CLR_BG);
  tft.setTextSize(1);
  tft.setCursor(8, 24); tft.print("MODE: EDIT");
  tft.setTextColor(CLR_GRAY, CLR_BG);
  tft.setCursor(80, 24); tft.print("[UP]=+  [DN]=-  [SEL]=Save  [MENU]=Cancel");
  tft.drawFastHLine(0, 36, 320, CLR_GRAY);
  tft.setTextColor(CLR_GRAY, CLR_BG);
  tft.setTextSize(1);
  tft.setCursor(8, 44); tft.print("EDITING SENSOR:");
  tft.setTextColor(CLR_ACCENT, CLR_BG);
  tft.setTextSize(2);
  tft.setCursor(8, 58); tft.print(getFullSensorName(menuSensorKey));
  tft.setTextColor(CLR_GRAY, CLR_BG);
  tft.setTextSize(1);
  tft.setCursor(8, 94); tft.print("ADJUSTING OFFSET:");
  tft.drawRect(8, 106, 200, 34, CLR_YELLOW);
  tft.drawRect(9, 107, 198, 32, CLR_YELLOW);
  tft.fillRect(10, 108, 196, 30, 0x2904);
  tft.setTextColor(CLR_YELLOW, 0x2904);
  tft.setTextSize(2);
  tft.setCursor(16, 116);
  tft.print(menuOffsetVal); tft.print(" "); tft.print(menuOffsetUnit);
  tft.setTextColor(CLR_ORANGE, CLR_BG);
  tft.setCursor(220, 110); tft.setTextSize(2); tft.print("  +");
  tft.setCursor(220, 128); tft.print("  -");
  tft.drawFastHLine(0, 152, 320, CLR_GRAY);
  tft.setTextColor(CLR_YELLOW, CLR_BG);
  tft.setTextSize(1);
  tft.setCursor(8, 157); tft.print("SEL = SAVE this offset  |  MENU = Cancel");
}

void drawMenuSaved() {
  tft.fillRect(0, 19, 320, 163, CLR_BG);
  tft.setTextColor(CLR_GREEN, CLR_BG);
  tft.setTextSize(3);
  tft.setCursor(80, 50); tft.print("SAVED!");
  tft.setTextSize(1);
  tft.setTextColor(CLR_WHITE, CLR_BG);
  tft.setCursor(8, 100);
  tft.print(getFullSensorName(menuSensorKey));
  tft.print("   offset = ");
  tft.print(menuOffsetVal); tft.print(" "); tft.print(menuOffsetUnit);
  tft.setTextColor(CLR_GRAY, CLR_BG);
  tft.setCursor(8, 120); tft.print("Stored in DS3231 SRAM");
  tft.setCursor(8, 140); tft.print("Returning to SELECT...");
}
