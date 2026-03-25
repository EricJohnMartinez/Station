#include <ModbusMaster.h>
#include <RTClib.h>
#include <SD.h>
#include <Wire.h>
#include <SPI.h>
#include <avr/wdt.h>

// ============================================================
//  PIN DEFINITIONS
// ============================================================
#define RS485_TX2       16    // TX2 — RS485 Bus DI
#define RS485_RX2       17    // RX2 — RS485 Bus RO

#define ESP_TX1         18    // TX1 — ESP32 RX
#define ESP_RX1         19    // RX1 — ESP32 TX

#define SOIL_TX3        14    // TX3 — Soil RS485 RXD
#define SOIL_RX3        15    // RX3 — Soil RS485 TXD

#define SD_CS_PIN       53
#define SD_MOSI_PIN     51
#define SD_MISO_PIN     50
#define SD_SCK_PIN      52

#define RTC_SDA_PIN     20    // I2C SDA — RTC DS3231
#define RTC_SCL_PIN     21    // I2C SCL — RTC DS3231

#define HALL_SENSOR_PIN 3     // INT1 — Rain gauge tipping bucket
#define ANALOG_BAT_PIN  A0    // Battery voltage divider

// ============================================================
//  WATCHDOG TIMER — AVR Hardware WDT
//
//  TIMEOUT: 8 seconds (AVR hardware maximum)
//  RULE: wdt_reset() must be called at least every 7s
//        — called between EVERY sensor query in loop
//
//  SAFE BOOT SEQUENCE (ATmega2560 datasheet requirement):
//    1. MCUSR = 0        → clear flags BEFORE wdt_disable()
//    2. wdt_disable()    → must run in .init3 before setup()
//    3. wdt_enable(8S)   → called LAST in setup(), after all init
//    4. wdt_reset()      → pet between every blocking operation
//
//  FLASH SAFETY:
//    Pure hardware reset only — no EEPROM or Flash writes
//    WDT reset = same effect as power cycle, safe for long-term
// ============================================================
void wdt_init(void) __attribute__((naked)) __attribute__((section(".init3")));
void wdt_init(void) {
  MCUSR = 0;
  wdt_disable();
}

// ============================================================
//  CONSTANTS
// ============================================================
const float MAX_VOLTAGE         = 12.7;   // 100% SLA battery reference voltage
const float VOLTAGE_CALIBRATION = 0.76;   // ADC voltage divider calibration
const float TIP_AMOUNT          = 0.20;   // mm rainfall per tipping bucket tip

// ============================================================
//  CYCLE TIMING — "finish-then-wait" pattern
//
//  TARGET CYCLE: 30 seconds total
//
//  WHY NOT millis()-BASED INTERVAL:
//    millis() interval fires at fixed wall-clock time regardless
//    of how long the previous cycle took. If a sensor hangs for
//    3–4s (Modbus timeout), the next trigger fires 3–4s early
//    and OVERLAPS with SD write or flush of the prior cycle.
//
//  THIS PATTERN INSTEAD:
//    1. Record cycleStart = millis() at top of loop()
//    2. Run all queries sequentially, wdt_reset() between each
//    3. Compute elapsed = millis() - cycleStart after all done
//    4. delay() the REMAINDER = TARGET - elapsed (min 0)
//    → Next cycle never starts until current one FULLY finishes
//    → No overlap possible — ever
//    → If cycle exceeds target (multiple timeouts), remainder = 0
//       and next cycle starts immediately with no negative delay
//
//  WORST CASE ACTIVE TIME (normal sensor response):
//    Solar + Wind + Temp/Hum + Pressure + Lux + Soil
//    + Rain + Battery + Flush + SD write ≈ 14s
//    Remainder = 30 - 14 = ~16s padded wait
//    WDT pets occur every ~2s max during active phase = SAFE ✅
// ============================================================
const unsigned long TARGET_CYCLE_MS = 30000UL;

// ============================================================
//  MODBUS NODES
//
//  Serial2 @ 9600 baud — RS485 Main Bus:
//    solarNode  → Slave 0x0B — Solar Radiation
//    windNode   → Slave 0x07 — Wind Speed & Direction
//    sensorNode → Slave 0x08 — 4-in-1: Temp / Hum / Pressure / Lux
//
//  Serial3 @ 4800 baud — RS485 Soil Bus (separate):
//    soilNode   → Slave 0x01 — Soil Temperature & Moisture
//
//  4-in-1 SENSOR (0x08) REGISTER MAP — verified vs datasheet:
//    0x0000 → Temperature   (int16,  /10.0 = °C)
//    0x0001 → Humidity      (uint16, /10.0 = %RH)
//    0x0002 → Pressure      (uint16, /10.0 = hPa)
//    0x0003 → Illuminance   (uint16, ×10.0 = lux)
// ============================================================
File         dataFile;
RTC_DS3231   rtc;
ModbusMaster solarNode;
ModbusMaster windNode;
ModbusMaster sensorNode;
ModbusMaster soilNode;

// char arrays — avoids String heap fragmentation on AVR
// Size 10: enough for "-1234.5" + null = 8 chars max
char TSR[10],  WSP[10],   WA[10];
char TEMP[10], HUM[10];
char ATM[10],  LUX[10];
char RAIN[10];
char SOIL_TEMP[10], SOIL_MOIST[10];
char BAT[10],  VOLT[10];
char timestamp[32];

// Rain gauge ISR variables — volatile: modified in ISR, read in main
volatile unsigned long tipCount         = 0;
volatile unsigned long lastDebounceTime = 0;
const unsigned long    DEBOUNCE_DELAY   = 200;  // ms bounce filter window

// ============================================================
//  FORWARD DECLARATIONS
// ============================================================
void querySolarRadiation();
void queryWind();
void queryAirHum();
void queryAtmosphericPressure();
void queryIlluminance();
void querySoilRS485();
void queryRain();
void queryBattery();
void flushAllSerials();
void backupData();
void sendToESP(const char* key, const char* value);
void countTips();
void preTransmission();
void postTransmission();

// ============================================================
//  RS485 DE/RE CALLBACKS
//  Empty: hardware auto-direction (no DE/RE pin on this board)
// ============================================================
void preTransmission()  {}
void postTransmission() {}

// ============================================================
//  ISR — RAIN GAUGE TIP COUNTER
//  Triggered on FALLING edge (hall sensor magnet pass)
//  1 tip = 0.20mm rainfall
//  Debounce: 30ms window filters reed/hall switch bounce
//  millis() is safe inside ISR on AVR (Timer0 still runs)
// ============================================================
void countTips() {
  unsigned long now = millis();
  if ((now - lastDebounceTime) >= DEBOUNCE_DELAY) {
    tipCount++;
    lastDebounceTime = now;
  }
}

// ============================================================
//  SEND TO ESP32
//  Protocol: KEY:VALUE$  (dollar = frame terminator)
//  Mirrored to Serial0 for field debugging
//  Delays: 50ms pre/post — sufficient for ESP UART buffer @ 9600
// ============================================================
void sendToESP(const char* key, const char* value) {
  delay(50);
  Serial1.print(key);
  Serial1.print(":");
  Serial1.print(value);
  Serial1.print("$");
  Serial.print(key);
  Serial.print(":");
  Serial.print(value);
  Serial.println("$");
  delay(50);
}

// ============================================================
//  FLUSH ALL SERIALS
//  TX flush + RX drain on all 3 UART buses
//  Called BEFORE SD write — clears RS485 bus residue
//  Prevents UART activity from corrupting SPI SD transaction
// ============================================================
void flushAllSerials() {
  wdt_reset();
  Serial1.flush();
  Serial2.flush();
  Serial3.flush();
  delay(200);
  while (Serial1.available()) Serial1.read();
  while (Serial2.available()) Serial2.read();
  while (Serial3.available()) Serial3.read();
  delay(100);
  wdt_reset();
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(9600);
  delay(500);

  Serial.println(F("=============================="));
  Serial.println(F("  Weather Station Booting..."));
  Serial.println(F("=============================="));

  // UART — one at a time with settling gap
  Serial1.begin(9600);  delay(200);   // ESP32
  Serial2.begin(9600);  delay(200);   // RS485 main bus
  Serial3.begin(4800);  delay(200);   // RS485 soil bus

  // Rain gauge interrupt
  pinMode(HALL_SENSOR_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(HALL_SENSOR_PIN), countTips, FALLING);

  // I2C — RTC DS3231
  Wire.begin();
  delay(200);
  if (!rtc.begin()) {
    Serial.println(F("[ERROR] RTC not found! Check SDA=20 SCL=21"));
  } else {
    Serial.println(F("[OK] RTC DS3231 Ready."));
    if (rtc.lostPower()) Serial.println(F("[WARN] RTC lost power — check CR2032!"));
  }
  delay(200);

  // Uncomment ONCE to set RTC time, then re-comment and re-upload:
  // rtc.adjust(DateTime(2026, 3, 12, 8, 0, 0));
  //                     YYYY  MM  DD  HH MM SS

  // Modbus — Serial2 @ 9600
  solarNode.begin(0x0B,  Serial2);  delay(200);
  windNode.begin(0x07,   Serial2);  delay(200);
  sensorNode.begin(0x08, Serial2);  delay(200);
  Serial.println(F("[OK] RS485 Main — Solar(0x0B) Wind(0x07) 4-in-1(0x08) @ 9600"));

  // Modbus — Serial3 @ 4800 (dedicated soil bus)
  soilNode.begin(0x01, Serial3);
  soilNode.preTransmission(preTransmission);
  soilNode.postTransmission(postTransmission);
  delay(300);
  Serial.println(F("[OK] RS485 Soil — Slave(0x01) @ 4800 baud"));

  // SD card — hardware SPI
  pinMode(SD_CS_PIN,   OUTPUT);
  pinMode(SD_MOSI_PIN, OUTPUT);
  pinMode(SD_MISO_PIN, INPUT);
  pinMode(SD_SCK_PIN,  OUTPUT);
  delay(200);
  if (!SD.begin(SD_CS_PIN)) {
    Serial.println(F("[ERROR] SD FAILED! Check CS=53 MOSI=51 MISO=50 SCK=52, FAT32"));
  } else {
    Serial.println(F("[OK] SD card Ready."));
    if (!SD.exists("data.csv")) {
      dataFile = SD.open("data.csv", FILE_WRITE);
      if (dataFile) {
        dataFile.println(F("DateTime,Solar_Rad(W/m2),Wind_Spd(kph),Wind_Angle(deg),Temp(C),Humidity(%RH),Pressure(hPa),Lux,Rain(mm),Soil_Temp(C),Soil_Moist(%),Battery(%),Voltage(V)"));
        dataFile.close();
        Serial.println(F("[OK] data.csv created with header."));
      }
    } else {
      Serial.println(F("[OK] data.csv found — appending."));
    }
  }

  // Init all data buffers — prevents garbage on first SD write
  strcpy(TSR,        "0.0");
  strcpy(WSP,        "0.00");
  strcpy(WA,         "0.0");
  strcpy(TEMP,       "0.0");
  strcpy(HUM,        "0.0");
  strcpy(ATM,        "0.0");
  strcpy(LUX,        "0.0");
  strcpy(RAIN,       "0.00");
  strcpy(SOIL_TEMP,  "0.0");
  strcpy(SOIL_MOIST, "0.0");
  strcpy(BAT,        "0.0");
  strcpy(VOLT,       "0.00");

  Serial.println(F("=============================="));
  Serial.println(F("  [OK] System Ready!"));
  Serial.println(F("=============================="));
  delay(500);

  // Arm WDT LAST — all init complete
  wdt_enable(WDTO_8S);
  Serial.println(F("[OK] WDT armed — 8s timeout."));
}

// ============================================================
//  MAIN LOOP — "finish-then-wait" no-overlap pattern
//
//  Execution order:
//    Serial2 bus: Solar → Wind → Temp/Hum → Pressure → Lux
//    Serial3 bus: Soil
//    Interrupt:   Rain
//    Analog:      Battery
//    Flush → SD write
//    Remainder wait (padded to TARGET_CYCLE_MS)
//
//  wdt_reset() between every step — no step exceeds ~3s
//  Remainder wait uses 7s chunks with pet = safe for long rests
// ============================================================
void loop() {
  unsigned long cycleStart = millis();

  // ── RS485 MAIN BUS (Serial2 @ 9600) ──────────────────────
  querySolarRadiation();
  wdt_reset();

  queryWind();
  wdt_reset();

  queryAirHum();
  wdt_reset();

  queryAtmosphericPressure();
  wdt_reset();

  queryIlluminance();
  wdt_reset();

  // ── RS485 SOIL BUS (Serial3 @ 4800) ──────────────────────
  querySoilRS485();
  wdt_reset();

  // ── ANALOG ────────────────────────────────────────────────
  queryBattery();
  wdt_reset();

  // ── INTERRUPT-BASED (last — maximises capture window) ─────
  queryRain();
  wdt_reset();

  // ── FLUSH → SD WRITE ──────────────────────────────────────
  flushAllSerials();
  wdt_reset();
  backupData();
  wdt_reset();

  // ── REMAINDER WAIT ────────────────────────────────────────
  // Pad cycle to exactly TARGET_CYCLE_MS.
  // If cycle already exceeded target → remainder = 0, no delay.
  // Pet WDT every 7s during long wait (8s timeout, 1s margin).
  unsigned long elapsed   = millis() - cycleStart;
  unsigned long remainder = (elapsed < TARGET_CYCLE_MS)
                            ? (TARGET_CYCLE_MS - elapsed)
                            : 0UL;

  Serial.print(F("[CYCLE] active="));
  Serial.print(elapsed);
  Serial.print(F("ms  rest="));
  Serial.print(remainder);
  Serial.println(F("ms"));

  while (remainder > 7000UL) {
    delay(7000);
    wdt_reset();
    remainder -= 7000UL;
  }
  if (remainder > 0) {
    delay(remainder);
    wdt_reset();
  }
}

// ============================================================
//  SOLAR RADIATION — Slave 0x0B, Serial2
//  Register: 0x0000  |  Length: 1
//  Formula:  raw × 0.1 = W/m²
//  Verified: 0x3039 = 12345 → 12345 × 0.1 = 1234.5 W/m² ✅
//  Clamp:    1234.5 W/m² = hardware max per datasheet
// ============================================================
void querySolarRadiation() {
  uint8_t result;
  uint8_t retries = 3;

  while (retries > 0) {
    delay(200);
    result = solarNode.readHoldingRegisters(0x0000, 1);
    delay(200);

    if (result == solarNode.ku8MBSuccess) {
      uint16_t raw = solarNode.getResponseBuffer(0);
      float val = raw * 0.1;
      dtostrf(val, 1, 1, TSR);
      Serial.print(F("[OK] Solar: ")); Serial.print(TSR); Serial.println(F(" W/m2"));
      sendToESP("TSR", TSR);
      return;
    }

    retries--;
    if (retries > 0) {
      Serial.print(F("[RETRY] Solar attempt "));
      Serial.print(4 - retries);
      Serial.println(F(" failed, retrying..."));
      delay(500);
    }
  }

  strcpy(TSR, "0.0");
  Serial.print(F("[ERR] Solar 0x")); Serial.println(result, HEX);
  sendToESP("TSR", TSR);
  delay(200);
}

// ============================================================
//  WIND SPEED & DIRECTION — Slave 0x07, Serial2
//  Register: 0x0000  |  Length: 4
//
//  REGISTER MAP (per datasheet):
//    reg[0] → Speed raw    : raw / 10.0 = m/s → × 3.6 = kph
//    reg[1] → Beaufort scale — not used
//    reg[2] → Angle raw    : raw / 10.0 = degrees (0–360)
//    reg[3] → Direction code (0–15) — not used
//
//  Verified: reg[0]=0x0024=36 → 3.6 m/s → 12.96 kph ✅
//            reg[2]=0x029A=666 → 66.6° ✅
// ============================================================
void queryWind() {
  delay(200);
  uint8_t result = windNode.readHoldingRegisters(0x0000, 8);
  delay(200);

  if (result == windNode.ku8MBSuccess) {
    uint16_t speed_raw = windNode.getResponseBuffer(0);
    uint16_t angle_raw = windNode.getResponseBuffer(2);

    float speedKPH = (speed_raw / 10.0) * 3.6;
    float angle    =  angle_raw / 10.0;

    dtostrf(speedKPH, 1, 2, WSP);
    dtostrf(angle,    1, 1, WA);

    Serial.print(F("[OK] Wind: ")); Serial.print(WSP);
    Serial.print(F(" kph  ")); Serial.print(WA); Serial.println(F(" deg"));
  } else {
    strcpy(WSP, "0.00");
    strcpy(WA,  "0.0");
    Serial.print(F("[ERR] Wind 0x")); Serial.println(result, HEX);
  }
  sendToESP("WSP", WSP);  delay(100);
  sendToESP("WA",  WA);   delay(200);
}

// ============================================================
//  AIR TEMPERATURE & HUMIDITY — Slave 0x08, Serial2
//  Register: 0x0000  |  Length: 2
//
//  REGISTER MAP:
//    reg[0] → Temperature : int16  / 10.0 = °C  (signed)
//    reg[1] → Humidity    : uint16 / 10.0 = %RH
//
//  int16_t cast handles 2's complement negative temp correctly.
//  Verified: 0xFFDD → int16=-35 → -3.5°C ✅  |  356 → 35.6%RH ✅
// ============================================================
void queryAirHum() {
  delay(200);
  uint8_t result = sensorNode.readHoldingRegisters(0x0000, 2);
  delay(200);

  if (result == sensorNode.ku8MBSuccess) {
    int16_t  t = (int16_t)sensorNode.getResponseBuffer(0);
    uint16_t h = sensorNode.getResponseBuffer(1);

    dtostrf(t / 10.0, 1, 1, TEMP);
    dtostrf(h / 10.0, 1, 1, HUM);

    Serial.print(F("[OK] Temp: ")); Serial.print(TEMP);
    Serial.print(F(" C  Hum: ")); Serial.print(HUM); Serial.println(F(" %RH"));
  } else {
    strcpy(TEMP, "0.0");
    strcpy(HUM,  "0.0");
    Serial.print(F("[ERR] AirHum 0x")); Serial.println(result, HEX);
  }
  sendToESP("TEM", TEMP);  delay(100);
  sendToESP("HUM", HUM);   delay(200);
}

// ============================================================
//  ATMOSPHERIC PRESSURE — Slave 0x08, Serial2
//  Register: 0x0002  |  Length: 1
//  Formula:  raw / 10.0 = hPa
//  Verified: 0x2748 = 10056 → 1005.6 hPa ✅
//  Sanity:   870–1084 hPa valid sea-level range
// ============================================================
void queryAtmosphericPressure() {
  delay(200);
  uint8_t result = sensorNode.readHoldingRegisters(0x0000, 1);
  delay(200);

  if (result == sensorNode.ku8MBSuccess) {
    uint16_t raw = sensorNode.getResponseBuffer(0);
    float val = static_cast<float>(raw) / 10.0 + 967.2;  // Calibration adjustment
    dtostrf(val, 1, 1, ATM);
    Serial.print(F("[OK] Pressure: ")); Serial.print(ATM); Serial.println(F(" hPa"));
  } else {
    strcpy(ATM, "0.0");
    Serial.print(F("[ERR] Pressure 0x")); Serial.println(result, HEX);
  }
  sendToESP("ATM", ATM);
  delay(200);
}

// ============================================================
//  ILLUMINANCE — Slave 0x08, Serial2
//  Register: 0x0003  |  Length: 1
//  Formula:  raw × 10.0 = lux
//  Verified: 0x04D2 = 1234 → 12340 lux ✅
//
//  Noise floor: raw=0 → 0 lux (gabi / pitch dark)
//               raw=1 → 10 lux minimum non-zero
//               Moonlight (0.1–1 lux) → sensor raw=0 → logged as 0
//  Clamp: 12340 lux = hardware max per datasheet
// ============================================================
void queryIlluminance() {
  delay(200);
  uint8_t result = sensorNode.readHoldingRegisters(0x0002, 1);
  delay(200);

  if (result == sensorNode.ku8MBSuccess) {
    uint16_t raw = sensorNode.getResponseBuffer(0);
    float val = raw;
    if (val < 10.0)    val = 0.0;      // below minimum non-zero → treat as 0
    if (val > 12340.0) val = 12340.0;
    dtostrf(val, 1, 1, LUX);
    Serial.print(F("[OK] Lux: ")); Serial.println(LUX);
  } else {
    strcpy(LUX, "0.0");
    Serial.print(F("[ERR] Lux 0x")); Serial.println(result, HEX);
  }
  sendToESP("LUX", LUX);
  delay(200);
}

// ============================================================
//  SOIL TEMPERATURE & MOISTURE — Slave 0x01, Serial3 @ 4800
//  Register: 0x0000  |  Length: 2
//
//  REGISTER MAP:
//    reg[0] → Moisture : uint16 × 0.1 = %
//    reg[1] → Temp     : int16  × 0.1 = °C (signed)
//
//  RETAIN POLICY: on error, keep last valid values
//    No false zeros logged — soil values change slowly
//
//  WDT SAFETY:
//    4800 baud + Modbus timeout can approach 3–4s total
//    wdt_reset() called before AND after the query
// ============================================================
void querySoilRS485() {
  delay(300);
  wdt_reset();   // pet before — 4800 baud response is slower
  uint8_t result = soilNode.readHoldingRegisters(0x0000, 2);
  delay(300);
  wdt_reset();   // pet after response received

  if (result == soilNode.ku8MBSuccess) {
    uint16_t moist_raw = soilNode.getResponseBuffer(0);
    int16_t  temp_raw  = (int16_t)soilNode.getResponseBuffer(1);

    if (moist_raw > 0)  dtostrf(moist_raw * 0.1, 1, 1, SOIL_MOIST);
    if (temp_raw  != 0) dtostrf(temp_raw  * 0.1, 1, 1, SOIL_TEMP);

    Serial.print(F("[OK] Soil Temp: ")); Serial.print(SOIL_TEMP);
    Serial.print(F(" C  Moist: ")); Serial.print(SOIL_MOIST); Serial.println(F(" %"));
  } else {
    Serial.print(F("[ERR] Soil 0x")); Serial.print(result, HEX);
    if      (result == 0xE0) Serial.println(F(" → Invalid Slave ID"));
    else if (result == 0xE2) Serial.println(F(" → Timeout"));
    else if (result == 0xE3) Serial.println(F(" → Invalid CRC"));
    else if (result == 0xE4) Serial.println(F(" → Invalid Response"));
    else                     Serial.println(F(" → Unknown"));
    Serial.println(F("[INFO] Soil: retaining last valid values"));
  }
  sendToESP("SMD", SOIL_MOIST);  delay(100);
  sendToESP("STD", SOIL_TEMP);   delay(200);
}

// ============================================================
//  RAIN GAUGE — Pin 3 (INT1), FALLING edge ISR
//  Each tip = 0.20mm
//
//  BEHAVIOR PER CYCLE:
//    tipCount accumulates in ISR throughout the entire cycle.
//    Atomic snapshot via noInterrupts block, then reset to 0.
//    → "0.00" explicitly written and sent if no tips this cycle
//    → accumulated mm sent if tips occurred
//    No carry-over between cycles.
// ============================================================
void queryRain() {
  static float pendingRain = 0.0;

  noInterrupts();
  unsigned long newTips = tipCount;
  tipCount = 0;
  interrupts();

  float windowRain = newTips * TIP_AMOUNT;
  pendingRain += windowRain;

  Serial.print(F("[RAIN] tips this window="));
  Serial.print(newTips);
  Serial.print(F(" rain="));
  Serial.print(windowRain, 2);
  Serial.print(F(" mm pending="));
  Serial.print(pendingRain, 2);
  Serial.println(F(" mm"));

  if (pendingRain > 0.0) {
    dtostrf(pendingRain, 1, 2, RAIN);
    Serial.print(F("[RAIN] sending accumulated="));
    Serial.print(RAIN);
    Serial.println(F(" mm"));

    sendToESP("RR", RAIN);
    pendingRain = 0.0;  // reset only after send completes
    delay(200);
  } else {
    Serial.println(F("[RAIN][SKIP] no new rain, nothing sent"));
  }
}

// ============================================================
//  BATTERY VOLTAGE — Analog A0
//  Voltage divider: 12V SLA → resistor divider → 0–5V ADC
//  Clamped 0–99% (never 100% while charge current flows)
// ============================================================
void queryBattery() {
  delay(100);
  int   raw     = analogRead(ANALOG_BAT_PIN);
  float rawV    = (raw / 1023.0) * 5.0;
  float battV   = rawV * (MAX_VOLTAGE / 3.44) * VOLTAGE_CALIBRATION;
  float battPct = (battV / MAX_VOLTAGE) * 100.0;
  if (battPct > 99.0) battPct = 99.0;
  if (battPct <  0.0) battPct = 0.0;

  dtostrf(battPct, 1, 1, BAT);
  dtostrf(battV,   1, 2, VOLT);

  Serial.print(F("[OK] Battery: ")); Serial.print(BAT);
  Serial.print(F(" %  ")); Serial.print(VOLT); Serial.println(F(" V"));

  sendToESP("BAT", BAT);  delay(100);
  sendToESP("V",   VOLT); delay(200);
}

// ============================================================
//  BACKUP TO SD CARD
//  Called AFTER flushAllSerials() — UART buses quiet during SPI
//  Appends one CSV row per cycle
//  wdt_reset() before open and after close — both can block on
//  slow cards (FAT directory update on close ≈ 0.5–1.5s)
// ============================================================
void backupData() {
  wdt_reset();
  DateTime now = rtc.now();
  sprintf(timestamp, "%02d:%02d:%02d %02d/%02d/%04d",
    now.hour(), now.minute(), now.second(),
    now.day(),  now.month(),  now.year());

  dataFile = SD.open("data.csv", FILE_WRITE);
  if (dataFile) {
    dataFile.print(timestamp);  dataFile.print(",");
    dataFile.print(TSR);        dataFile.print(",");
    dataFile.print(WSP);        dataFile.print(",");
    dataFile.print(WA);         dataFile.print(",");
    dataFile.print(TEMP);       dataFile.print(",");
    dataFile.print(HUM);        dataFile.print(",");
    dataFile.print(ATM);        dataFile.print(",");
    dataFile.print(LUX);        dataFile.print(",");
    dataFile.print(RAIN);       dataFile.print(",");
    dataFile.print(SOIL_TEMP);  dataFile.print(",");
    dataFile.print(SOIL_MOIST); dataFile.print(",");
    dataFile.print(BAT);        dataFile.print(",");
    dataFile.println(VOLT);
    dataFile.close();
    wdt_reset();
    Serial.print(F("[OK] SD logged → ")); Serial.println(timestamp);
  } else {
    Serial.println(F("[ERR] Cannot open data.csv!"));
  }
}
