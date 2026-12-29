#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <U8g2lib.h>
#include <Adafruit_BME680.h>

#include "air_quality.h"
#include "pms_parser.h"
#include "scd4x.h"
#include "screen.h"

// -------------------- WiFi ---------------------
const char* WIFI_SSID = "YOUR_SSID";
const char* WIFI_PASS = "YOUR_PASSWORD";

WebServer server(80);

// -------------------- Pins ---------------------
// Set per board in platformio.ini. The OLED, BME688 and SCD43 share one I2C bus,
// because the ESP32-C3 has only one I2C controller.
const int I2C_SDA    = PIN_I2C_SDA;
const int I2C_SCL    = PIN_I2C_SCL;
const int PMS_RX_PIN = PIN_PMS_RX;   // <- PMSA003 TX
const int PMS_TX_PIN = PIN_PMS_TX;   // -> PMSA003 RX (optional)

// -------------------- Timing -------------------
const uint32_t BME_INTERVAL_MS   = 5000;
const uint32_t PMS_WARMUP_MS     = 30000;           // fan spin-up, from Plantower's manual
const uint32_t PMS_TIMEOUT_MS    = 10000;           // it sends at least every 2.3 s
const uint32_t GAS_WARMUP_MS     = 5UL * 60 * 1000;
const uint32_t BME_TIMEOUT_MS    = 30000;
const uint32_t CO2_POLL_MS       = 1000;            // it has a new reading every 5 s
const uint32_t CO2_TIMEOUT_MS    = 30000;
const uint32_t TREND_INTERVAL_MS = 60000;
const uint32_t SAVE_INTERVAL_MS  = 60UL * 60 * 1000;
const uint32_t BLINK_MS          = 500;

// -------------------- Devices ------------------
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
Adafruit_BME680 bme(&Wire);   // also drives the BME688
Preferences prefs;

struct WireBus {
  bool write(uint8_t addr, const uint8_t* data, int len) {
    Wire.beginTransmission(addr);
    Wire.write(data, len);
    return Wire.endTransmission() == 0;
  }
  bool read(uint8_t addr, uint8_t* data, int len) {
    if (Wire.requestFrom((int)addr, len) != len) return false;
    for (int i = 0; i < len; i++) data[i] = Wire.read();
    return true;
  }
  void wait(uint32_t ms) { delay(ms); }
} wireBus;
Scd4x<WireBus> scd(wireBus);   // optional SCD40, SCD41 or SCD43

// -------------------- State --------------------
PmsParser pms;
GasIndex gas;
Trend trend;

bool pmSeen = false;
bool pmWarm = false;   // latched, so millis() wrapping after 49 days does not restart it
uint32_t pmLastMs = 0;

bool bmeStarted = false;
bool bmeSeen = false;
uint32_t bmeLastMs = 0;
uint32_t bmeStartMs = 0;
float temperature = 0, humidity = 0, gasOhms = 0, vocIndex = 0;
bool gasSeen = false;
uint32_t gasLastMs = 0;

bool co2Fitted = false;   // latched once it has answered, so losing it later is a fault
bool co2Seen = false;
uint32_t co2LastMs = 0;    // last reading, or last try at starting it
uint16_t co2Ppm = 0;

bool co2Ok() { return co2Seen && millis() - co2LastMs < CO2_TIMEOUT_MS; }
bool pmOk()  { return pmSeen && pmWarm && millis() - pmLastMs < PMS_TIMEOUT_MS; }
bool bmeOk() { return bmeSeen && millis() - bmeLastMs < BME_TIMEOUT_MS; }
bool gasOk() { return gasSeen && millis() - gasLastMs < BME_TIMEOUT_MS; }

AirQualityState currentState() {
  return overallState(pmOk(), pms.reading().pm2_5, gasOk(), vocIndex,
                      co2Fitted, co2Ok(), co2Ppm);
}

// -------------------- SCD43 --------------------
void startCo2() {
  co2Seen = false;
  co2LastMs = millis();
  if (scd.begin()) co2Fitted = true;
  else Serial.println(co2Fitted ? F("SCD43 has stopped answering") : F("No SCD43, so no CO2 reading"));
}

void readCo2() {
  if (scd.poll(co2Ppm)) {
    co2Seen = true;
    co2LastMs = millis();
  } else if (millis() - co2LastMs >= CO2_TIMEOUT_MS) {
    startCo2();
  }
}

// -------------------- BME688 -------------------
bool startBme() {
  // Pimoroni's board is 0x76, or 0x77 with its ADDR trace cut
  if (!bme.begin(0x76) && !bme.begin(0x77)) return false;
  bme.setTemperatureOversampling(BME680_OS_8X);
  bme.setHumidityOversampling(BME680_OS_2X);
  bme.setPressureOversampling(BME680_OS_4X);
  bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
  bme.setGasHeater(320, 150);  // 320 C for 150 ms
  bmeStartMs = millis();
  gasSeen = false;
  return true;
}

void readBme() {
  if (!bmeStarted || (bmeSeen && !bmeOk())) {
    bmeSeen = false;
    bmeStarted = startBme();
    if (!bmeStarted) {
      Serial.println(F("BME688 not found at 0x76 or 0x77"));
      return;
    }
  }
  if (!bme.performReading()) {
    Serial.println(F("BME688 reading failed"));
    if (!bmeSeen) bmeStarted = false;  // never worked since it started, so start over
    return;
  }
  uint32_t now = millis();
  temperature = bme.temperature;
  humidity = bme.humidity;
  gasOhms = bme.gas_resistance;
  bmeSeen = true;
  bmeLastMs = now;
  if (co2Ok()) scd.setPressure(bme.pressure);

  // The heater needs a few minutes; learning from it earlier would skew the baseline
  if (gasOhms <= 0 || now - bmeStartMs < GAS_WARMUP_MS) return;
  float dtHours = (gasOk() ? now - gasLastMs : BME_INTERVAL_MS) / 3600000.0f;
  vocIndex = gas.update(gasOhms, temperature, humidity, dtHours);
  gasSeen = true;
  gasLastMs = now;
}

// -------------------- HTTP JSON ----------------
// Readings that aren't available are null, so a fault never looks like clean air.
String num(bool ok, float v, int decimals) { return ok ? String(v, decimals) : String("null"); }

const char* stateName(AirQualityState s) {
  switch (s) {
    case AQ_GOOD:      return "GOOD";
    case AQ_MODERATE:  return "MODERATE";
    case AQ_WARNING:   return "WARNING";
    case AQ_DANGEROUS: return "DANGEROUS";
    default:           return "UNKNOWN";
  }
}

void handleDataRequest() {
  const PmsReading& p = pms.reading();
  String json = "{";
  json += "\"pm1_0\":" + num(pmOk(), p.pm1_0, 1);
  json += ",\"pm2_5\":" + num(pmOk(), p.pm2_5, 1);
  json += ",\"pm10\":" + num(pmOk(), p.pm10, 1);
  json += ",\"temperature\":" + num(bmeOk(), temperature, 1);
  json += ",\"humidity\":" + num(bmeOk(), humidity, 1);
  json += ",\"gas_resistance_ohms\":" + num(bmeOk(), gasOhms, 0);
  json += ",\"voc_index\":" + num(gasOk(), vocIndex, 0);
  json += ",\"co2_ppm\":" + num(co2Ok(), co2Ppm, 0);
  json += ",\"voc_learned\":" + String(gas.learned() ? "true" : "false");
  json += ",\"air_quality\":\"" + String(stateName(currentState())) + "\"";
  json += ",\"uptime_ms\":" + String(millis()) + "}";
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", json);
}

// -------------------- Screen -------------------
void splash(const char* line) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x12_tf);
  u8g2.drawStr(0, 12, "Air quality monitor");
  u8g2.drawStr(0, 28, line);
  u8g2.sendBuffer();
}

void updateScreen() {
  ScreenData d;
  d.state = currentState();
  d.pmOk = pmOk();
  d.pmWarming = !pmWarm;
  d.pm2_5 = pms.reading().pm2_5;
  d.gasOk = gasOk();
  d.gasWarming = bmeOk() && !d.gasOk;
  d.gasLearned = gas.learned();
  d.gasIndex = vocIndex;
  d.co2Fitted = co2Fitted;
  d.co2Ok = co2Ok();
  d.co2 = co2Ppm;
  d.climateOk = bmeOk();
  d.temperature = temperature;
  d.humidity = humidity;
  d.blinkOff = d.state >= AQ_WARNING && (millis() / BLINK_MS) % 2;
  drawScreen(u8g2, d, trend);
}

void logReadings() {
  Serial.printf("PM2.5=%s ug/m3, CO2=%s ppm, gas=%s (%.0f ohm, baseline %.0f after %.1f h), T=%s C, RH=%s %%, %s\n",
                num(pmOk(), pms.reading().pm2_5, 0).c_str(), num(co2Ok(), co2Ppm, 0).c_str(), num(gasOk(), vocIndex, 0).c_str(),
                gasOhms, gas.baseline(), gas.hours(),
                num(bmeOk(), temperature, 1).c_str(), num(bmeOk(), humidity, 0).c_str(),
                stateName(currentState()));
}

// -------------------- setup / loop -------------
void setup() {
  Serial.begin(115200);
  delay(200);

  Wire.begin(I2C_SDA, I2C_SCL);
  u8g2.begin();
  Serial1.begin(9600, SERIAL_8N1, PMS_RX_PIN, PMS_TX_PIN);

  prefs.begin("aqi", false);
  gas.restore(prefs.getFloat("gas_base", 0), prefs.getFloat("gas_hours", 0));

  splash("Connecting WiFi...");
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) delay(250);
  String ip = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("No WiFi");
  Serial.println(ip);

  server.on("/", handleDataRequest);
  server.begin();
  splash(ip.c_str());
  delay(1500);
  startCo2();
}

void loop() {
  static uint32_t lastBme = 0, lastTrend = 0, lastSave = 0, lastDraw = 0, lastCo2 = 0;
  static bool first = true;
  uint32_t now = millis();
  if (now >= PMS_WARMUP_MS) pmWarm = true;

  // Take every waiting frame, so the reading is always the newest
  while (Serial1.available()) {
    if (pms.feed(Serial1.read())) {
      pmSeen = true;
      pmLastMs = millis();
    }
  }

  if (first || now - lastBme >= BME_INTERVAL_MS) {
    lastBme = now;
    readBme();
    logReadings();
  }
  if (now - lastCo2 >= CO2_POLL_MS) {
    lastCo2 = now;
    readCo2();
  }
  if (now - lastTrend >= TREND_INTERVAL_MS) {
    lastTrend = now;
    trend.add(pmOk() ? pms.reading().pm2_5 : NAN);
  }
  if (now - lastSave >= SAVE_INTERVAL_MS && gasSeen) {
    lastSave = now;
    prefs.putFloat("gas_base", gas.baseline());
    prefs.putFloat("gas_hours", gas.hours());
  }
  if (first || now - lastDraw >= BLINK_MS) {
    lastDraw = now;
    updateScreen();
  }
  first = false;

  server.handleClient();
  delay(10);
}
