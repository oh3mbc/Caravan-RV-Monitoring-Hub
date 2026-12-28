#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <PubSubClient.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <time.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <math.h>
#include <stdlib.h>

#include "config.h"
#include "display_fonts.h"
#include "privacy_indicator.h"
#include "protect_privacy.h"

TFT_eSPI display;
XPT2046_Touchscreen touch(Config::TOUCHSCREEN_CS, Config::TOUCH_IRQ);
WebServer server(80);
Preferences preferences;
ProtectPrivacy protectPrivacy;
WiFiClient mqttNetwork;
PubSubClient mqttClient(mqttNetwork);

bool portalMode = false;
bool touchWasDown = false;
bool touchEventHandled = false;
unsigned long touchPressStartedAt = 0;
unsigned long bootAddressUntil = 0;
bool bootButtonHeld = false;
bool bootButtonResetTriggered = false;
unsigned long bootButtonHeldSince = 0;
constexpr int MAX_MONITORED_RUUVI = 4;
constexpr unsigned long BOOT_ADDRESS_DISPLAY_MS = 5000;
constexpr uint32_t SHELLY_POLL_MS = 10000;
constexpr uint32_t SHELLY_HTTP_TIMEOUT_MS = 2000;
constexpr float DEFAULT_SHELLY_CHARGING_THRESHOLD = 13.2f;
constexpr float MIN_SHELLY_CHARGING_THRESHOLD = 0.1f;
constexpr float MAX_SHELLY_CHARGING_THRESHOLD = 30.0f;
constexpr uint32_t RUUVI_DISCOVERY_SCAN_SECONDS = 5;
constexpr int MAX_SENSO4S_DEVICES = 2;
constexpr int MAX_DISCOVERED_SENSO4S = 20;
constexpr uint8_t SENSO4S_BASIC_MODEL_NIBBLE = 8;
constexpr int MAX_SENSO4S_CANDIDATES =
  MAX_DISCOVERED_SENSO4S + MAX_SENSO4S_DEVICES;
constexpr int MAX_DISCOVERED_BLE_DEVICES = 32;
constexpr int MAX_PROTECT_CAMERAS = 8;
constexpr int MAX_VISIBLE_PROTECT_CAMERAS = ProtectPrivacy::MAX_SELECTABLE_CAMERAS;
constexpr uint32_t PROTECT_STATUS_INTERVAL_MS = 20000;
constexpr uint32_t PROTECT_STATUS_MAX_AGE_MS = 300000;
constexpr size_t MAX_RUUVI_NAME_LENGTH = 7;
constexpr uint8_t SENSO4S_ANOMALY_TEMPERATURE = 1 << 0;
constexpr uint8_t SENSO4S_ANOMALY_INCLINE = 1 << 1;
constexpr uint8_t SENSO4S_ANOMALY_MOTION = 1 << 2;
unsigned long lastRuuviScan = 0;
unsigned long lastTimeSync = 0;
unsigned long lastClockCheck = 0;
unsigned long lastDisplayPageChange = 0;
unsigned long lastShellyPoll = 0;
int displayPageIndex = 0;
String renderedTime;
String renderedDate;
String renderedWeekday;
String renderedWifiStatus;
String configuredSsid;
String configuredPassword;
String shellyBatteryIp;
String mqttHost;
String mqttUsername;
String mqttPassword;
uint16_t mqttPort = 1883;
uint32_t lastMqttAttempt = 0;
uint32_t lastMqttPublish = 0;
uint32_t lastMqttDiscovery = 0;
bool mqttDiscoveryPending = false;
bool mqttAvailable = false;
float shellyChargingThreshold = DEFAULT_SHELLY_CHARGING_THRESHOLD;
String ruuviMac = "aa:bb:cc:dd:ee:ff";
String discoveredRuuvies[10];
uint8_t discoveredRuuviFormats[10] = {};
int discoveredRuuviCount = 0;
String monitoredRuuvies[MAX_MONITORED_RUUVI];
String monitoredRuuviNames[MAX_MONITORED_RUUVI];
uint8_t monitoredRuuviMasks[MAX_MONITORED_RUUVI] = {};
uint8_t monitoredAirDisplayMasks[MAX_MONITORED_RUUVI] = {};
uint8_t monitoredRuuviFormats[MAX_MONITORED_RUUVI] = {};
int monitoredRuuviCount = 0;
int monitoredRuuviIndex = 0;
String configRuuvies[10];
uint8_t configRuuviFormats[10] = {};
int configRuuviCount = 0;
String monitoredSenso4sIdentifiers[MAX_SENSO4S_DEVICES];
String monitoredSenso4sNames[MAX_SENSO4S_DEVICES];
int monitoredSenso4sCount = 0;
int discoveredSenso4sCount = 0;
BLEScan* bleScan = nullptr;
bool ruuviDiscoveryScanReady = false;
struct DiscoveredBleDevice {
  String address;
  String name;
  int rssi = 0;
};
DiscoveredBleDevice discoveredBleDevices[MAX_DISCOVERED_BLE_DEVICES];
int discoveredBleDeviceCount = 0;
String protectCameraNames[MAX_PROTECT_CAMERAS];
String protectCameraStatuses[MAX_PROTECT_CAMERAS];
String protectStatusCameraIds[MAX_PROTECT_CAMERAS];
uint32_t protectStatusUpdatedAt[MAX_PROTECT_CAMERAS] = {};
uint32_t protectStatusRevision = 0;
uint8_t protectStatusRetryCounts[MAX_PROTECT_CAMERAS] = {};
int protectStatusIndex = 0;
int protectStatusCameraCount = -1;
bool protectStatusWifiConnected = false;
unsigned long nextProtectStatusUpdate = 0;
String protectActionMessage;
int pressedProtectButton = -1;
bool touchCalibrated = false;
bool touchCalibrationActive = false;
int touchCalibrationStep = 0;
String touchCalibrationMessage;
int touchRawX[4] = {};
int touchRawY[4] = {};

bool authenticateWebConfig(WebServer& webServer) {
  String username = configuredSsid.isEmpty() ? "admin" : configuredSsid;
  String password = configuredSsid.isEmpty() ? "admin" : configuredPassword;
  if (webServer.authenticate(username.c_str(), password.c_str())) return true;
  webServer.requestAuthentication();
  return false;
}

constexpr uint8_t FIELD_TEMPERATURE = 1 << 0;
constexpr uint8_t FIELD_HUMIDITY = 1 << 1;
constexpr uint8_t FIELD_PRESSURE = 1 << 2;
constexpr uint8_t FIELD_PM25 = 1 << 3;
constexpr uint8_t FIELD_CO2 = 1 << 4;
constexpr uint8_t CORE_FIELDS = FIELD_TEMPERATURE | FIELD_HUMIDITY | FIELD_PRESSURE;
constexpr uint8_t BTHOME_FORMAT = 7;
constexpr uint8_t BTHOME_FIELDS = FIELD_TEMPERATURE | FIELD_HUMIDITY;
constexpr uint8_t AIR_FIELDS = CORE_FIELDS | FIELD_PM25 | FIELD_CO2;
constexpr uint8_t AIR_DISPLAY_SCORE = 1 << 0;
constexpr uint8_t AIR_DISPLAY_VOC = 1 << 1;
constexpr uint8_t AIR_DISPLAY_NOX = 1 << 2;
constexpr uint8_t AIR_DISPLAY_ABS_HUMIDITY = 1 << 3;
constexpr uint8_t AIR_DISPLAY_DEFAULT = AIR_DISPLAY_SCORE | AIR_DISPLAY_VOC |
  AIR_DISPLAY_NOX | AIR_DISPLAY_ABS_HUMIDITY;

struct RuuviReading {
  float temperature = 0;
  float humidity = 0;
  float pm25 = -1;
  uint32_t pressure = 0;
  uint16_t co2 = 0xffff;
  uint16_t vocIndex = 0xffff;
  uint16_t noxIndex = 0xffff;
  uint16_t batteryVoltageMv = 0;
  uint8_t batteryPercent = 0;
  uint8_t format = 0;
  uint32_t lastUpdatedMs = 0;
  bool temperatureAvailable = false;
  bool humidityAvailable = false;
  bool pressureAvailable = false;
  bool batteryAvailable = false;
  bool batteryPercentAvailable = false;
  bool valid = false;
};
RuuviReading ruuviReadings[MAX_MONITORED_RUUVI];

struct Senso4sReading {
  String identifier;
  int gasLevelPercent = -1;
  uint8_t batteryPercent = 0;
  uint8_t usageMode = 5;
  uint8_t errorCode = 0;
  uint8_t anomalyMask = 0;
  int rssi = 0;
  uint32_t lastUpdatedMs = 0;
  bool isPlusModel = false;
  bool needsCalibration = false;
  bool hasError = false;
  bool batteryAvailable = false;
  bool valid = false;
};
Senso4sReading monitoredSenso4sReadings[MAX_SENSO4S_DEVICES];
Senso4sReading discoveredSenso4s[MAX_DISCOVERED_SENSO4S];
static const char* senso4sUsageModeName(uint8_t mode);

struct ShellyBatteryReading {
  float voltage = 0;
  uint32_t lastUpdatedMs = 0;
  bool valid = false;
};
ShellyBatteryReading shellyBatteryReading;

static int findMonitoredSenso4s(const String& identifier) {
  for (int i = 0; i < monitoredSenso4sCount; i++) {
    if (monitoredSenso4sIdentifiers[i].equalsIgnoreCase(identifier)) return i;
  }
  return -1;
}

static int findDiscoveredSenso4s(const String& identifier) {
  for (int i = 0; i < discoveredSenso4sCount; i++) {
    if (discoveredSenso4s[i].identifier == identifier) return i;
  }
  return -1;
}

static uint8_t decodeSenso4sAnomalies(uint8_t flags) {
  uint8_t result = 0;
  if (flags & 0x01) result |= SENSO4S_ANOMALY_TEMPERATURE;
  if (flags & 0x02) result |= SENSO4S_ANOMALY_INCLINE;
  if (flags & 0x04) result |= SENSO4S_ANOMALY_MOTION;
  return result;
}

static bool isValidSenso4sIdentifier(const String& identifier) {
  if (identifier.length() != 17) return false;
  for (int i = 0; i < 17; i++) {
    char value = identifier[i];
    if (i == 2 || i == 5 || i == 8 || i == 11 || i == 14) {
      if (value != ':') return false;
    } else if (!((value >= '0' && value <= '9') ||
                 (value >= 'A' && value <= 'F'))) {
      return false;
    }
  }
  return true;
}

static bool isKnownSenso4sAddress(const uint8_t* addressBytes,
                                  const String& address) {
  if (address.length() != 17) return false;
  uint8_t parsedAddress[6] = {};
  int byteIndex = 0;
  for (int i = 0; i < address.length(); i++) {
    if (address[i] == ':') continue;
    char high = address[i++];
    char low = address[i];
    auto hexValue = [](char value) -> int {
      if (value >= '0' && value <= '9') return value - '0';
      if (value >= 'A' && value <= 'F') return value - 'A' + 10;
      if (value >= 'a' && value <= 'f') return value - 'a' + 10;
      return -1;
    };
    int highValue = hexValue(high);
    int lowValue = hexValue(low);
    if (highValue < 0 || lowValue < 0 || byteIndex >= 6) return false;
    parsedAddress[byteIndex++] = (highValue << 4) | lowValue;
  }
  if (byteIndex != 6) return false;
  bool forward = true;
  bool reversed = true;
  for (int i = 0; i < 6; i++) {
    forward &= addressBytes[i] == parsedAddress[i];
    reversed &= addressBytes[i] == parsedAddress[5 - i];
  }
  return forward || reversed;
}

static int heardMonitoredSenso4sCount() {
  int count = 0;
  for (int i = 0; i < monitoredSenso4sCount; i++) {
    if (monitoredSenso4sReadings[i].valid) count++;
  }
  return count;
}

static int findMonitoredRuuvi(const String& mac) {
  for (int i = 0; i < monitoredRuuviCount; i++) {
    if (monitoredRuuvies[i] == mac) return i;
  }
  return -1;
}

static void buildRuuviCandidates() {
  configRuuviCount = 0;
  for (int i = 0; i < discoveredRuuviCount && configRuuviCount < 10; i++) {
    configRuuvies[configRuuviCount] = discoveredRuuvies[i];
    configRuuviFormats[configRuuviCount++] = discoveredRuuviFormats[i];
  }
  for (int i = 0; i < monitoredRuuviCount && configRuuviCount < 10; i++) {
    bool found = false;
    for (int j = 0; j < configRuuviCount; j++) {
      if (configRuuvies[j] == monitoredRuuvies[i]) found = true;
    }
    if (!found) {
      configRuuvies[configRuuviCount] = monitoredRuuvies[i];
      configRuuviFormats[configRuuviCount++] = monitoredRuuviFormats[i];
    }
  }
}

static uint8_t fieldsForFormat(uint8_t format) {
  if (format == 6) return AIR_FIELDS;
  if (format == BTHOME_FORMAT) return BTHOME_FIELDS;
  return CORE_FIELDS;
}

static int findHeardInsideRuuvi() {
  for (int i = 0; i < monitoredRuuviCount; i++) {
    if (monitoredRuuviFormats[i] == 6 && ruuviReadings[i].valid) return i;
  }
  return -1;
}

static bool isDefaultAirName(const String& name) {
  return name.isEmpty() || name.equalsIgnoreCase("Ruuvi Air") ||
    (name.length() == 5 && name.startsWith("Tag ") &&
     name[4] >= '1' && name[4] <= '4');
}

static String ruuviDisplayName(int index) {
  String name = monitoredRuuviNames[index];
  if (monitoredRuuviFormats[index] == 6) {
    return isDefaultAirName(name) ? "" : name;
  }
  return name.isEmpty() ? "Tag " + String(index + 1) : name;
}

static int countRegularRuuvies() {
  int count = 0;
  for (int i = 0; i < monitoredRuuviCount; i++) {
    if (monitoredRuuviFormats[i] != 6) count++;
  }
  return count;
}

static int ruuviSensorPageCount() {
  int insideIndex = findHeardInsideRuuvi();
  int regularPages = (countRegularRuuvies() + 2) / 3;
  return regularPages + (insideIndex >= 0 ? 1 : 0);
}

static int sensorPageCount() {
  return ruuviSensorPageCount() +
    ((heardMonitoredSenso4sCount() > 0 || !shellyBatteryIp.isEmpty()) ? 1 : 0);
}

static bool hasControlledCameras() {
  return protectPrivacy.controlledCameraCount() > 0;
}

static int protectPageCount() {
  return hasControlledCameras() ? 1 : 0;
}

static int protectPageIndex() {
  return hasControlledCameras() ? sensorPageCount() : -1;
}

static int clockPageIndex() {
  return sensorPageCount() + protectPageCount();
}

static int displayPageCount() {
  return sensorPageCount() + protectPageCount() + 1;
}

static String measurementText(uint8_t field, const RuuviReading& reading) {
  switch (field) {
    case FIELD_TEMPERATURE: return String(reading.temperature, 1) + "C";
    case FIELD_HUMIDITY: return String(reading.humidity, 1) + "%";
    case FIELD_PRESSURE: return String(reading.pressure / 100) + "hPa";
    case FIELD_PM25: return String(reading.pm25, 1) + " µg/m³";
    case FIELD_CO2: return String(reading.co2) + " ppm";
    default: return "";
  }
}

static bool measurementAvailable(uint8_t field, const RuuviReading& reading) {
  if (!reading.valid) return false;
  if (field == FIELD_PRESSURE) return reading.pressure != 0;
  if (field == FIELD_PM25) return reading.pm25 >= 0;
  if (field == FIELD_CO2) return reading.co2 != 0xffff;
  return field == FIELD_TEMPERATURE || field == FIELD_HUMIDITY;
}

static void drawRuuviRows();
static void drawProtectPage();
static void drawTouchCalibrationPage();
static void drawSetupPortalPage();
static void drawBootingAddressScreen();
static void refreshProtectCameraStatuses();
static void updatePrivacyIndicator();
static void beginTouchCalibration();
static bool mapTouchPoint(const TS_Point& point, int& x, int& y);
static TS_Point stableTouchPoint();
static void handleTouchPoint(const TS_Point& point);

static void advanceDisplayPage() {
  if (touchCalibrationActive) return;
  int pageCount = displayPageCount();
  if (pageCount > 1) displayPageIndex = (displayPageIndex + 1) % pageCount;
  else displayPageIndex = 0;
  lastDisplayPageChange = millis();
  drawRuuviRows();
}

static String escapeHtml(const String& value) {
  String escaped;
  escaped.reserve(value.length());
  for (size_t i = 0; i < value.length(); i++) {
    switch (value[i]) {
      case '&': escaped += "&amp;"; break;
      case '<': escaped += "&lt;"; break;
      case '>': escaped += "&gt;"; break;
      case '"': escaped += "&quot;"; break;
      case '\'': escaped += "&#39;"; break;
      default: escaped += value[i]; break;
    }
  }
  return escaped;
}

static String truncateUtf8(const String& value, size_t maxCharacters) {
  size_t offset = 0;
  size_t characterCount = 0;
  while (offset < value.length() && characterCount < maxCharacters) {
    uint8_t lead = static_cast<uint8_t>(value[offset]);
    size_t sequenceLength = 1;
    if (lead >= 0xc2 && lead <= 0xdf) sequenceLength = 2;
    else if (lead >= 0xe0 && lead <= 0xef) sequenceLength = 3;
    else if (lead >= 0xf0 && lead <= 0xf4) sequenceLength = 4;
    if (offset + sequenceLength > value.length()) break;
    bool validSequence = true;
    for (size_t i = 1; i < sequenceLength; i++) {
      if ((static_cast<uint8_t>(value[offset + i]) & 0xc0) != 0x80) {
        validSequence = false;
        break;
      }
    }
    if (!validSequence) sequenceLength = 1;
    offset += sequenceLength;
    characterCount++;
  }
  return value.substring(0, offset);
}

static void drawDisplayText(const String& text, int x, int y, const uint8_t* font,
                            uint16_t color, uint8_t datum) {
  display.setTextDatum(datum);
  display.setTextColor(color, TFT_BLACK);
  display.loadFont(font);
  display.drawString(text, x, y);
  display.unloadFont();
}

static void drawTimeValue() {
  struct tm now;
  String currentTime;
  if (getLocalTime(&now)) {
    char text[16];
    strftime(text, sizeof(text), "%H:%M", &now);
    currentTime = text;
  } else {
    currentTime = "SYNC";
  }
  if (currentTime == renderedTime) return;
  renderedTime = currentTime;
  display.fillRect(0, 34, 240, 96, TFT_BLACK);
  drawDisplayText(currentTime, 120, 76, ClockMono72, TFT_WHITE, MC_DATUM);
}

static void drawDateValue() {
  struct tm now;
  String currentDate;
  if (getLocalTime(&now)) {
    char text[16];
    strftime(text, sizeof(text), "%d.%m.%Y", &now);
    currentDate = text;
  } else {
    currentDate = "No time";
  }
  if (currentDate == renderedDate) return;
  renderedDate = currentDate;
  drawDisplayText(currentDate, 120, 160, PanelMono36, TFT_WHITE, MC_DATUM);
}

static void drawClockBottom() {
  struct tm now;
  String currentWeekday;
  if (getLocalTime(&now)) {
    char text[16];
    strftime(text, sizeof(text), "%A", &now);
    currentWeekday = text;
  } else {
    currentWeekday = "No weekday";
  }

  String currentStatus = WiFi.status() == WL_CONNECTED ? "" : "WiFi offline";
  if (currentWeekday == renderedWeekday && currentStatus == renderedWifiStatus) return;

  display.fillRect(0, 213, 240, 107, TFT_BLACK);
  renderedWeekday = currentWeekday;
  renderedWifiStatus = currentStatus;
  drawDisplayText(currentWeekday, 120, currentStatus.isEmpty() ? 266 : 240,
                  currentStatus.isEmpty() ? PanelMono36 : PanelMono24,
                  TFT_WHITE, MC_DATUM);
  if (!currentStatus.isEmpty()) {
    drawDisplayText(currentStatus, 120, 292, PanelMono24, TFT_GREEN, MC_DATUM);
  }
}

static void drawClockPage() {
  display.fillScreen(TFT_BLACK);
  renderedTime = "";
  renderedDate = "";
  renderedWeekday = "";
  renderedWifiStatus = "";
  drawDisplayText("CLOCK", 120, 18, PanelMono24, TFT_WHITE, MC_DATUM);
  drawTimeValue();
  drawDateValue();
  drawClockBottom();
}

static void drawBatteryIndicator(const String& value, int y) {
  if (value.isEmpty()) return;
  drawDisplayText(value, 224, y, PanelMono16,
                  display.color565(64, 144, 255), MR_DATUM);
}

static void drawSensorBattery(const RuuviReading& reading, int y) {
  if (reading.batteryPercentAvailable) {
    drawBatteryIndicator(String(reading.batteryPercent) + "%", y);
  } else if (reading.batteryAvailable) {
    drawBatteryIndicator(String(reading.batteryVoltageMv / 1000.0f, 2) + "V", y);
  }
}

static void drawSensorSegment(int index, int topY, int bottomY) {
  const RuuviReading& reading = ruuviReadings[index];
  uint8_t mask = monitoredRuuviMasks[index];
  uint8_t fields[] = {
    FIELD_TEMPERATURE, FIELD_HUMIDITY, FIELD_PRESSURE, FIELD_PM25, FIELD_CO2
  };
  uint8_t visibleFields[5];
  int fieldCount = 0;
  for (uint8_t field : fields) {
    if ((mask & field) && measurementAvailable(field, reading)) {
      visibleFields[fieldCount++] = field;
    }
  }

  display.loadFont(PanelMono20);
  int nameHeight = display.fontHeight();
  display.unloadFont();
  int nameY = topY + nameHeight / 2;
  drawDisplayText(ruuviDisplayName(index), 12, nameY,
                  PanelMono20, TFT_WHITE, ML_DATUM);
  drawSensorBattery(reading, nameY);
  int valuesTop = topY + nameHeight;
  int valuesHeight = bottomY - valuesTop;
  if (fieldCount == 0) {
    drawDisplayText("WAIT", 120, valuesTop + valuesHeight / 2,
                    PanelMono20, TFT_YELLOW, MC_DATUM);
    return;
  }

  const uint8_t* fonts[] = {PanelMono36, PanelMono24, PanelMono20, PanelMono16};
  const uint8_t* valueFont = PanelMono16;
  int valueHeight = 0;
  for (const uint8_t* font : fonts) {
    display.loadFont(font);
    int height = display.fontHeight();
    bool fits = height * fieldCount <= valuesHeight;
    for (int i = 0; fits && i < fieldCount; i++) {
      fits = display.textWidth(measurementText(visibleFields[i], reading)) <= 224;
    }
    display.unloadFont();
    if (fits) {
      valueFont = font;
      valueHeight = height;
      break;
    }
  }
  if (valueHeight == 0) {
    Serial.println("Environment readings do not fit in their display area");
    display.loadFont(valueFont);
    valueHeight = display.fontHeight();
    display.unloadFont();
  }

  int firstY = valuesTop + (valuesHeight - valueHeight * fieldCount) / 2 +
    valueHeight / 2;
  for (int i = 0; i < fieldCount; i++) {
    uint8_t field = visibleFields[i];
    String value = measurementText(field, reading);
    int y = firstY + i * valueHeight;
    drawDisplayText(value, 120, y, valueFont,
                    field == FIELD_TEMPERATURE ? TFT_GREEN : TFT_YELLOW, MC_DATUM);
  }
}

static int indoorAirQualityScore(const RuuviReading& reading) {
  if (reading.pm25 < 0 || reading.co2 == 0xffff) return -1;

  float pm25 = reading.pm25;
  if (pm25 < 0) pm25 = 0;
  if (pm25 > 60) pm25 = 60;
  float co2 = reading.co2;
  if (co2 < 420) co2 = 420;
  if (co2 > 2300) co2 = 2300;

  float particulateDelta = pm25 * (100.0f / 60.0f);
  float carbonDioxideDelta = (co2 - 420.0f) * (100.0f / 1880.0f);
  float score = 100.0f - sqrtf(
    particulateDelta * particulateDelta +
    carbonDioxideDelta * carbonDioxideDelta);
  if (score < 0) score = 0;
  if (score > 100) score = 100;
  return (int)lroundf(score);
}

static uint16_t indoorAirQualityColor(int score) {
  if (score < 0) score = 0;
  if (score > 100) score = 100;
  uint8_t red = (uint8_t)(255 - (score * 255 / 100));
  uint8_t green = (uint8_t)(score * 255 / 100);
  return display.color565(red, green, 0);
}

static float absoluteHumidity(const RuuviReading& reading) {
  if (reading.temperature <= -100 || reading.temperature > 100 ||
      reading.humidity < 0 || reading.humidity > 100) return -1;
  float saturationPressure = 6.112f * expf(
    (17.67f * reading.temperature) / (reading.temperature + 243.5f));
  return 216.7f * (reading.humidity / 100.0f * saturationPressure) /
    (273.15f + reading.temperature);
}

static void drawAirReadingRow(int row, int firstY, int rowHeight,
                              const String& value,
                              uint16_t valueColor, const uint8_t* valueFont) {
  int y = firstY + row * rowHeight;
  drawDisplayText(value, 120, y, valueFont, valueColor, MC_DATUM);
}

static void drawAirQualityScore(int score) {
  uint16_t scoreColor = score >= 0
    ? indoorAirQualityColor(score)
    : TFT_YELLOW;

  String scoreText = score >= 0 ? String(score) : "N/A";
  drawDisplayText(scoreText, 120, 72,
                  PanelMono36, scoreColor, MC_DATUM);
}

static void drawInsidePanel(int airIndex) {
  const RuuviReading& reading = ruuviReadings[airIndex];
  uint8_t airDisplayMask = monitoredAirDisplayMasks[airIndex];
  bool showScore = (airDisplayMask & AIR_DISPLAY_SCORE) != 0;
  String name = ruuviDisplayName(airIndex);
  drawDisplayText("AIR QUALITY", 120, 18, PanelMono24, TFT_WHITE, MC_DATUM);
  if (!name.isEmpty()) {
    drawDisplayText(name, 12, 42, PanelMono16,
                    display.color565(90, 205, 190), ML_DATUM);
  }
  drawSensorBattery(reading, 42);
  float absHumidity = absoluteHumidity(reading);
  String absoluteHumidityText = absHumidity >= 0
    ? String(absHumidity, 0) + " g/m³"
    : "--";
  const uint8_t fields[] = {
    FIELD_CO2, FIELD_PM25, FIELD_TEMPERATURE, FIELD_HUMIDITY, FIELD_PRESSURE
  };
  String values[8];
  uint16_t colors[8];
  int rowCount = 0;
  for (uint8_t field : fields) {
    if (!(monitoredRuuviMasks[airIndex] & field)) continue;
    String value = "--";
    if (field == FIELD_TEMPERATURE) {
      value = String(reading.temperature, 1) + " °C";
    } else if (field == FIELD_HUMIDITY) {
      value = String(reading.humidity, 0) + "%";
    } else if (field == FIELD_PRESSURE && reading.pressure != 0) {
      value = String(reading.pressure / 100) + " hPa";
    } else if (field == FIELD_PM25 && reading.pm25 >= 0) {
      value = String(reading.pm25, 1) + " µg/m³";
    } else if (field == FIELD_CO2 && reading.co2 != 0xffff) {
      value = String(reading.co2) + " ppm";
    }
    values[rowCount] = value;
    colors[rowCount++] = field == FIELD_TEMPERATURE ? TFT_GREEN : TFT_YELLOW;
  }
  if (airDisplayMask & AIR_DISPLAY_VOC) {
    values[rowCount] = reading.vocIndex != 0xffff
      ? String(reading.vocIndex)
      : "--";
    colors[rowCount++] = TFT_WHITE;
  }
  if (airDisplayMask & AIR_DISPLAY_NOX) {
    values[rowCount] = reading.noxIndex != 0xffff
      ? String(reading.noxIndex)
      : "--";
    colors[rowCount++] = TFT_WHITE;
  }
  if (airDisplayMask & AIR_DISPLAY_ABS_HUMIDITY) {
    values[rowCount] = absoluteHumidityText;
    colors[rowCount++] = TFT_WHITE;
  }

  int firstListY = showScore ? 112 : 80;
  int lastListY = 300;
  int firstY = rowCount > 1 ? firstListY : (firstListY + lastListY) / 2;
  int rowHeight = rowCount > 1
    ? (lastListY - firstListY) / (rowCount - 1) : 36;
  if (rowHeight > 36) rowHeight = 36;
  const uint8_t* fonts[] = {PanelMono36, PanelMono24, PanelMono20, PanelMono16};
  const int fontHeights[] = {36, 24, 20, 16};
  const uint8_t* valueFont = PanelMono16;
  for (int i = 0; i < 4; i++) {
    if (rowCount > 1 && fontHeights[i] > rowHeight) continue;
    display.loadFont(fonts[i]);
    bool fits = true;
    for (int row = 0; row < rowCount; row++) {
      if (display.textWidth(values[row]) > 224) {
        fits = false;
        break;
      }
    }
    display.unloadFont();
    if (fits) {
      valueFont = fonts[i];
      break;
    }
  }
  if (showScore) drawAirQualityScore(indoorAirQualityScore(reading));
  for (int row = 0; row < rowCount; row++) {
    drawAirReadingRow(row, firstY, rowHeight, values[row], colors[row], valueFont);
  }
}

static const uint8_t* resourceValueFont(const String& text, int maxHeight) {
  const uint8_t* fonts[] = {PanelMono36, PanelMono24, PanelMono20, PanelMono16};
  for (const uint8_t* font : fonts) {
    display.loadFont(font);
    bool fits = display.fontHeight() <= maxHeight &&
      display.textWidth(text) <= 224;
    display.unloadFont();
    if (fits) return font;
  }
  Serial.println("Resources reading does not fit in its display area");
  return PanelMono16;
}

static void drawSenso4sPage() {
  drawDisplayText("RESOURCES", 120, 18, PanelMono24, TFT_WHITE, MC_DATUM);
  display.loadFont(PanelMono24);
  int titleHeight = display.fontHeight();
  display.unloadFont();
  constexpr int resourcesTop = 34;
  int availableHeight = 320 - resourcesTop;
  int scaleHeight = availableHeight / (monitoredSenso4sCount + 1);
  for (int i = 0; i < monitoredSenso4sCount; i++) {
    const Senso4sReading& reading = monitoredSenso4sReadings[i];
    String level = reading.valid && reading.gasLevelPercent >= 0
      ? String(reading.gasLevelPercent) + "%"
      : "--";
    int scaleTop = resourcesTop + i * scaleHeight;
    int nameY = scaleTop + titleHeight / 2;
    drawDisplayText(monitoredSenso4sNames[i], 12, nameY,
                    PanelMono24, TFT_WHITE, ML_DATUM);
    if (reading.valid && reading.batteryAvailable) {
      drawBatteryIndicator(String(reading.batteryPercent) + "%", nameY);
    }
    int valueAreaHeight = scaleHeight - titleHeight;
    drawDisplayText(level, 120, scaleTop + titleHeight + valueAreaHeight / 2,
                    resourceValueFont(level, valueAreaHeight),
                    reading.valid && reading.gasLevelPercent >= 0
                      ? TFT_GREEN : TFT_LIGHTGREY,
                    MC_DATUM);
  }

  int batteryTop = resourcesTop + monitoredSenso4sCount * scaleHeight;
  drawDisplayText("RV BATTERY", 120, batteryTop + titleHeight / 2,
                  PanelMono24, TFT_WHITE, MC_DATUM);
  int batteryValuesTop = batteryTop + titleHeight;
  int batteryValueHeight = (320 - batteryValuesTop) / 2;
  String voltage = shellyBatteryReading.valid
    ? String(shellyBatteryReading.voltage, 2) + "V"
    : "--";
  drawDisplayText(voltage, 120, batteryValuesTop + batteryValueHeight / 2,
                  resourceValueFont(voltage, batteryValueHeight),
                  shellyBatteryReading.valid ? TFT_GREEN : TFT_LIGHTGREY,
                  MC_DATUM);
  bool charging = shellyBatteryReading.valid &&
    shellyBatteryReading.voltage >= shellyChargingThreshold;
  String chargingStatus = !shellyBatteryReading.valid ? "Battery --"
    : charging ? "Charging" : "Not charging";
  uint16_t chargingColor = !shellyBatteryReading.valid
    ? TFT_LIGHTGREY
    : charging ? TFT_GREEN : TFT_RED;
  drawDisplayText(chargingStatus, 120,
                  batteryValuesTop + batteryValueHeight + batteryValueHeight / 2,
                  resourceValueFont(chargingStatus, batteryValueHeight),
                  chargingColor, MC_DATUM);
}

static void drawProtectPage() {
  display.fillScreen(TFT_BLACK);
  drawDisplayText("SECURITY", 120, 18, PanelMono24, TFT_WHITE, MC_DATUM);
  drawDisplayText(protectPrivacy.controlModeLabel(), 120, 43,
                  PanelMono16, TFT_YELLOW, MC_DATUM);

  int cameraCount = protectPrivacy.controlledCameraCount();
  if (cameraCount > MAX_PROTECT_CAMERAS) cameraCount = MAX_PROTECT_CAMERAS;
  if (cameraCount == 0) {
    drawDisplayText("No cameras selected", 120, 105,
                    PanelMono16, TFT_LIGHTGREY, MC_DATUM);
  }
  int visibleCount = cameraCount;
  if (visibleCount > MAX_VISIBLE_PROTECT_CAMERAS) {
    visibleCount = MAX_VISIBLE_PROTECT_CAMERAS;
    drawDisplayText(String(visibleCount) + "/" + String(cameraCount),
                    228, 18, PanelMono16, TFT_YELLOW, MR_DATUM);
  }
  for (int row = 0; row < visibleCount; row++) {
    int i = row;
    String name = protectCameraNames[i].isEmpty()
      ? protectPrivacy.controlledCameraId(i)
      : protectCameraNames[i];
    if (name.isEmpty()) name = "Camera";
    size_t maxNameCharacters = 17;
    String displayName = truncateUtf8(name, maxNameCharacters);
    display.loadFont(PanelMono20);
    while (maxNameCharacters > 0 && display.textWidth(displayName) > 224) {
      displayName = truncateUtf8(name, --maxNameCharacters);
    }
    display.unloadFont();

    String state = "WAITING";
    uint16_t stateColor = TFT_YELLOW;
    if (protectCameraStatuses[i].startsWith("Privacy on")) {
      state = "PRIVACY ON";
      stateColor = display.color565(80, 220, 110);
    } else if (protectCameraStatuses[i].startsWith("Privacy off")) {
      state = "PRIVACY OFF";
      stateColor = display.color565(64, 144, 255);
    } else if (protectCameraStatuses[i].startsWith("Status retrying")) {
      state = "RETRYING";
      stateColor = TFT_YELLOW;
    } else if (protectCameraStatuses[i].startsWith("Mixed state")) {
      state = "MIXED STATE";
      stateColor = TFT_ORANGE;
    } else if (protectCameraStatuses[i].startsWith("Status unavailable") ||
               protectCameraStatuses[i].startsWith("Status incomplete")) {
      state = "UNAVAILABLE";
      stateColor = TFT_RED;
    }

    int rowY = 70 + row * 54;
    drawDisplayText(displayName, 8, rowY, PanelMono20, TFT_WHITE, ML_DATUM);
    drawDisplayText(state, 120, rowY + 26,
                    PanelMono24, stateColor, MC_DATUM);
  }

  if (!protectActionMessage.isEmpty()) {
    drawDisplayText(truncateUtf8(protectActionMessage, 29), 120, 229,
                    PanelMono16, TFT_YELLOW, MC_DATUM);
  }

  uint16_t onColor = !touchCalibrated ? TFT_DARKGREY
    : display.color565(pressedProtectButton == 0 ? 230 : 150,
                       pressedProtectButton == 0 ? 75 : 45,
                       pressedProtectButton == 0 ? 75 : 45);
  uint16_t offColor = !touchCalibrated ? TFT_DARKGREY
    : display.color565(pressedProtectButton == 1 ? 35 : 20,
                       pressedProtectButton == 1 ? 185 : 115,
                       pressedProtectButton == 1 ? 120 : 80);
  uint16_t autoColor = !touchCalibrated ? TFT_DARKGREY
    : display.color565(pressedProtectButton == 2 ? 80 : 45,
                       pressedProtectButton == 2 ? 125 : 75,
                       pressedProtectButton == 2 ? 210 : 135);
  display.fillRoundRect(4, 240, 74, 40, 6, onColor);
  display.fillRoundRect(83, 240, 74, 40, 6, offColor);
  display.fillRoundRect(162, 240, 74, 40, 6, autoColor);
  if (pressedProtectButton >= 0) {
    int buttonX = pressedProtectButton * 79 + 4;
    display.drawRoundRect(buttonX, 240, 74, 40, 6, TFT_WHITE);
  }
  drawDisplayText("PRIV ON", 41, 260, PanelMono16, TFT_WHITE, MC_DATUM);
  drawDisplayText("PRIV OFF", 120, 260, PanelMono16, TFT_WHITE, MC_DATUM);
  drawDisplayText("AUTO", 199, 260, PanelMono16, TFT_WHITE, MC_DATUM);
}

static void drawTouchCalibrationPage() {
  display.fillScreen(TFT_BLACK);
  drawDisplayText("TOUCH SETUP", 120, 18, PanelMono24, TFT_WHITE, MC_DATUM);
  drawDisplayText("Touch the target", 120, 48,
                  PanelMono16, TFT_LIGHTGREY, MC_DATUM);
  drawDisplayText(String(touchCalibrationStep + 1) + " / 4",
                  120, 72, PanelMono16, TFT_YELLOW, MC_DATUM);
  if (!touchCalibrationMessage.isEmpty()) {
    drawDisplayText(truncateUtf8(touchCalibrationMessage, 28), 120, 105,
                    PanelMono16, TFT_RED, MC_DATUM);
  }

  static const int targetX[] = {20, 220, 20, 220};
  static const int targetY[] = {20, 20, 300, 300};
  int x = targetX[touchCalibrationStep];
  int y = targetY[touchCalibrationStep];
  display.drawCircle(x, y, 10, TFT_CYAN);
  display.drawFastHLine(x - 15, y, 31, TFT_CYAN);
  display.drawFastVLine(x, y - 15, 31, TFT_CYAN);
}

static int drawPortalCredential(const char* label, const String& value, int y) {
  const size_t maxCharactersPerLine = 24;
  String prefix = String(label) + ": ";
  size_t offset = 0;
  bool firstLine = true;
  do {
    String linePrefix = firstLine ? prefix : "  ";
    size_t available = maxCharactersPerLine - linePrefix.length();
    String part = truncateUtf8(value.substring(offset), available);
    drawDisplayText(linePrefix + part, 120, y, PanelMono16, TFT_WHITE, MC_DATUM);
    offset += part.length();
    y += 18;
    firstLine = false;
  } while (offset < value.length());
  return y;
}

static void drawSetupPortalPage() {
  display.fillScreen(TFT_BLACK);
  drawDisplayText("WIFI SETUP", 120, 18, PanelMono24, TFT_WHITE, MC_DATUM);
  drawDisplayText("Access point active", 120, 45,
                  PanelMono16, TFT_GREEN, MC_DATUM);
  drawDisplayText("SSID: " + String(Config::AP_SSID), 120, 76,
                  PanelMono16, TFT_WHITE, MC_DATUM);
  drawDisplayText("AP pass: " + String(Config::AP_PASSWORD), 120, 98,
                  PanelMono16, TFT_WHITE, MC_DATUM);
  drawDisplayText("http://192.168.4.1", 120, 122,
                  PanelMono16, TFT_CYAN, MC_DATUM);
  drawDisplayText("WEB CONFIG LOGIN", 120, 154,
                  PanelMono16, TFT_YELLOW, MC_DATUM);

  String username = configuredSsid.isEmpty() ? "admin" : configuredSsid;
  String password = configuredSsid.isEmpty() ? "admin" : configuredPassword;
  int y = drawPortalCredential("User", username, 176);
  drawPortalCredential("Pass", password, y + 2);
}

static void drawBootingAddressScreen() {
  String ip = portalMode ? WiFi.softAPIP().toString()
                         : WiFi.localIP().toString();
  display.fillScreen(TFT_BLACK);
  drawDisplayText("Booting", 120, 130, PanelMono36, TFT_WHITE, MC_DATUM);
  drawDisplayText("http://", 120, 178,
                  PanelMono16, TFT_CYAN, MC_DATUM);
  drawDisplayText(ip, 120, 215,
                  PanelMono24, TFT_CYAN, MC_DATUM);
}

static void drawRuuviRows() {
  if (bootAddressUntil != 0 && millis() < bootAddressUntil) return;
  if (touchCalibrationActive) {
    drawTouchCalibrationPage();
    return;
  }
  if (portalMode) {
    drawSetupPortalPage();
    return;
  }
  display.setTextSize(1);
  display.fillScreen(TFT_BLACK);
  int insideIndex = findHeardInsideRuuvi();
  int ruuviPageCount = ruuviSensorPageCount();
  int protectPage = protectPageIndex();
  int clockPage = clockPageIndex();
  if (displayPageIndex < 0 || displayPageIndex >= displayPageCount()) displayPageIndex = 0;
  if (protectPage >= 0 &&
      displayPageIndex >= protectPage &&
      displayPageIndex < clockPage) {
    drawProtectPage();
    return;
  }
  if (displayPageIndex == clockPage) {
    drawClockPage();
    return;
  }
  if ((heardMonitoredSenso4sCount() > 0 || !shellyBatteryIp.isEmpty()) &&
      displayPageIndex == ruuviPageCount) {
    drawSenso4sPage();
    return;
  }

  if (insideIndex >= 0 && displayPageIndex == 0) {
    drawInsidePanel(insideIndex);
    return;
  }

  drawDisplayText("ENVIRONMENT", 120, 18, PanelMono24, TFT_WHITE, MC_DATUM);
  int environmentPageIndex = displayPageIndex - (insideIndex >= 0 ? 1 : 0);
  int firstSensor = environmentPageIndex * 3;
  int visibleSensors = countRegularRuuvies() - firstSensor;
  if (visibleSensors > 3) visibleSensors = 3;
  constexpr int environmentTop = 34;
  constexpr int environmentHeight = 320 - environmentTop;
  int sensorHeight = visibleSensors > 0 ? environmentHeight / visibleSensors : 0;
  int row = 0;
  int regularIndex = 0;
  for (int i = 0; i < monitoredRuuviCount; i++) {
    if (i == insideIndex || monitoredRuuviFormats[i] == 6) continue;
    if (regularIndex++ < firstSensor) continue;
    int top = environmentTop + row * sensorHeight;
    int bottom = top + sensorHeight;
    drawSensorSegment(i, top, bottom);
    row++;
    if (row >= visibleSensors) break;
  }
}

static long touchCalibrationDeterminant() {
  long dx1 = ((touchRawX[1] - touchRawX[0]) +
              (touchRawX[3] - touchRawX[2])) / 2;
  long dy1 = ((touchRawY[1] - touchRawY[0]) +
              (touchRawY[3] - touchRawY[2])) / 2;
  long dx2 = ((touchRawX[2] - touchRawX[0]) +
              (touchRawX[3] - touchRawX[1])) / 2;
  long dy2 = ((touchRawY[2] - touchRawY[0]) +
              (touchRawY[3] - touchRawY[1])) / 2;
  return dx1 * dy2 - dx2 * dy1;
}

static void loadTouchCalibration() {
  if (!preferences.begin("touch", true)) return;
  bool stored = preferences.getBool("valid", false);
  for (int i = 0; i < 4; i++) {
    String xKey = "x" + String(i);
    String yKey = "y" + String(i);
    touchRawX[i] = preferences.getInt(xKey.c_str(), -1);
    touchRawY[i] = preferences.getInt(yKey.c_str(), -1);
  }
  preferences.end();
  long determinant = touchCalibrationDeterminant();
  touchCalibrated = stored && (determinant > 50000 || determinant < -50000);
  if (stored && !touchCalibrated) {
    Serial.println("Touch: saved calibration is invalid");
  }
}

static bool saveTouchCalibration() {
  if (!preferences.begin("touch", false)) return false;
  bool stored = true;
  for (int i = 0; i < 4; i++) {
    String xKey = "x" + String(i);
    String yKey = "y" + String(i);
    stored = preferences.putInt(xKey.c_str(), touchRawX[i]) > 0 && stored;
    stored = preferences.putInt(yKey.c_str(), touchRawY[i]) > 0 && stored;
  }
  stored = preferences.putBool("valid", stored) && stored;
  preferences.end();
  return stored;
}

static void beginTouchCalibration() {
  touchCalibrationActive = true;
  touchCalibrationStep = 0;
  touchCalibrationMessage = "";
  drawTouchCalibrationPage();
}

static void finishTouchCalibration() {
  long determinant = touchCalibrationDeterminant();
  if (determinant <= 50000 && determinant >= -50000) {
    touchCalibrationStep = 0;
    touchCalibrationMessage = "Try again; targets were too close";
    drawTouchCalibrationPage();
    return;
  }
  if (!saveTouchCalibration()) {
    touchCalibrationStep = 0;
    touchCalibrationMessage = "Could not save calibration";
    drawTouchCalibrationPage();
    return;
  }

  touchCalibrated = true;
  touchCalibrationActive = false;
  touchCalibrationMessage = "";
  protectActionMessage = "Touch calibrated";
  int protectIndex = protectPageIndex();
  displayPageIndex = protectIndex >= 0 ? protectIndex : 0;
  lastDisplayPageChange = millis();
  drawRuuviRows();
}

static void captureTouchCalibrationPoint(const TS_Point& initialPoint) {
  long sumX = initialPoint.x;
  long sumY = initialPoint.y;
  int samples = 1;
  for (int i = 0; i < 4; i++) {
    delay(3);
    if (!touch.touched()) break;
    TS_Point sample = touch.getPoint();
    sumX += sample.x;
    sumY += sample.y;
    samples++;
  }
  touchRawX[touchCalibrationStep] = sumX / samples;
  touchRawY[touchCalibrationStep] = sumY / samples;
  touchCalibrationStep++;
  if (touchCalibrationStep >= 4) {
    finishTouchCalibration();
  } else {
    touchCalibrationMessage = "";
    drawTouchCalibrationPage();
  }
}

static bool mapTouchPoint(const TS_Point& point, int& x, int& y) {
  if (!touchCalibrated) return false;
  float dx1 = ((touchRawX[1] - touchRawX[0]) +
               (touchRawX[3] - touchRawX[2])) / 2.0f;
  float dy1 = ((touchRawY[1] - touchRawY[0]) +
               (touchRawY[3] - touchRawY[2])) / 2.0f;
  float dx2 = ((touchRawX[2] - touchRawX[0]) +
               (touchRawX[3] - touchRawX[1])) / 2.0f;
  float dy2 = ((touchRawY[2] - touchRawY[0]) +
               (touchRawY[3] - touchRawY[1])) / 2.0f;
  float determinant = dx1 * dy2 - dx2 * dy1;
  if (determinant > -50000.0f && determinant < 50000.0f) return false;

  float rawX = static_cast<float>(point.x - touchRawX[0]);
  float rawY = static_cast<float>(point.y - touchRawY[0]);
  float horizontal = (rawX * dy2 - rawY * dx2) / determinant;
  float vertical = (dx1 * rawY - dy1 * rawX) / determinant;
  x = static_cast<int>(20.0f + horizontal * 200.0f);
  y = static_cast<int>(20.0f + vertical * 280.0f);
  return x >= 0 && x < 240 && y >= 0 && y < 320;
}

static TS_Point stableTouchPoint() {
  TS_Point first = touch.getPoint();
  long sumX = first.x;
  long sumY = first.y;
  long sumZ = first.z;
  int samples = 1;
  for (int i = 0; i < 2; i++) {
    delay(12);
    if (!touch.touched()) break;
    TS_Point sample = touch.getPoint();
    sumX += sample.x;
    sumY += sample.y;
    sumZ += sample.z;
    samples++;
  }
  return TS_Point(sumX / samples, sumY / samples, sumZ / samples);
}

static void invalidateProtectCameraStatuses() {
  for (int i = 0; i < MAX_PROTECT_CAMERAS; i++) {
    protectCameraStatuses[i] = "Status pending";
    protectStatusUpdatedAt[i] = 0;
    protectStatusRetryCounts[i] = 0;
  }
  protectStatusIndex = 0;
  nextProtectStatusUpdate = 0;
  updatePrivacyIndicator();
}

static void handleTouchPoint(const TS_Point& point) {
  if (touchCalibrationActive) {
    captureTouchCalibrationPoint(point);
    return;
  }
  if (portalMode) return;

  int protectPage = protectPageIndex();
  if (protectPage >= 0 &&
      displayPageIndex >= protectPage &&
      displayPageIndex < clockPageIndex()) {
    if (!touchCalibrated) return;
    int x = 0;
    int y = 0;
    if (!mapTouchPoint(point, x, y)) return;
    if (y >= 232 && y < 288 && x < 80) {
      pressedProtectButton = 0;
      protectActionMessage = "Applying privacy ON";
      drawProtectPage();
      invalidateProtectCameraStatuses();
      String error;
      bool success = protectPrivacy.setManualPrivacy(true, error);
      protectActionMessage = success ? "Privacy forced on" :
        (error.indexOf("will retry") >= 0 ? "ON pending; retrying" : "Privacy ON failed");
      if (!success) Serial.println(("Protect LCD: " + error).c_str());
    } else if (y >= 232 && y < 288 && x < 160) {
      pressedProtectButton = 1;
      protectActionMessage = "Applying privacy OFF";
      drawProtectPage();
      invalidateProtectCameraStatuses();
      String error;
      bool success = protectPrivacy.setManualPrivacy(false, error);
      protectActionMessage = success ? "Privacy forced off" :
        (error.indexOf("will retry") >= 0 ? "OFF pending; retrying" : "Privacy OFF failed");
      if (!success) Serial.println(("Protect LCD: " + error).c_str());
    } else if (y >= 232 && y < 288) {
      pressedProtectButton = 2;
      protectActionMessage = "Returning to automatic";
      drawProtectPage();
      invalidateProtectCameraStatuses();
      String error;
      bool success = protectPrivacy.setAutomaticMode(error);
      protectActionMessage = success ? "Automatic mode selected" : "AUTO failed";
      if (!success) Serial.println(("Protect LCD: " + error).c_str());
    } else {
      advanceDisplayPage();
      return;
    }

    pressedProtectButton = -1;
    lastDisplayPageChange = millis();
    drawProtectPage();
    return;
  }
  advanceDisplayPage();
}

static void refreshProtectCameraStatuses() {
  bool wifiConnected = WiFi.status() == WL_CONNECTED;
  if (protectStatusWifiConnected != wifiConnected) {
    protectStatusWifiConnected = wifiConnected;
    invalidateProtectCameraStatuses();
  }
  if (portalMode || touchCalibrationActive || bootAddressUntil != 0) return;

  int cameraCount = protectPrivacy.controlledCameraCount();
  bool camerasChanged = protectStatusCameraCount != cameraCount;
  for (int i = 0; i < cameraCount && !camerasChanged; i++) {
    camerasChanged = protectStatusCameraIds[i] != protectPrivacy.controlledCameraId(i);
  }
  uint32_t revision = protectPrivacy.cameraStatusRevision();
  if (camerasChanged || protectStatusRevision != revision) {
    protectStatusCameraCount = cameraCount;
    protectStatusRevision = revision;
    for (int i = 0; i < MAX_PROTECT_CAMERAS; i++) {
      protectStatusCameraIds[i] = i < cameraCount
        ? protectPrivacy.controlledCameraId(i) : "";
      protectCameraNames[i] = "";
    }
    invalidateProtectCameraStatuses();
    if (displayPageIndex >= displayPageCount()) displayPageIndex = 0;
    if (camerasChanged) drawRuuviRows();
  }
  if (cameraCount == 0 || protectPrivacy.bluetoothScanBusy()) return;

  unsigned long now = millis();
  if (static_cast<int32_t>(now - nextProtectStatusUpdate) < 0) return;
  if (protectStatusIndex >= cameraCount) {
    protectStatusIndex = 0;
    nextProtectStatusUpdate = now + PROTECT_STATUS_INTERVAL_MS;
    return;
  }

  String name;
  String status;
  bool statusAvailable =
    protectPrivacy.getCameraStatus(protectStatusIndex, name, status);
  protectCameraNames[protectStatusIndex] = name;
  if (!statusAvailable && protectStatusRetryCounts[protectStatusIndex] == 0) {
    protectStatusRetryCounts[protectStatusIndex] = 1;
    protectCameraStatuses[protectStatusIndex] = "Status retrying";
    protectStatusUpdatedAt[protectStatusIndex] = 0;
    nextProtectStatusUpdate = millis() + 5000;
    if (displayPageIndex == protectPageIndex()) drawProtectPage();
    return;
  }
  protectStatusRetryCounts[protectStatusIndex] = 0;
  protectCameraStatuses[protectStatusIndex] = status;
  protectStatusUpdatedAt[protectStatusIndex] = millis();
  protectStatusIndex++;
  unsigned long refreshedAt = millis();
  nextProtectStatusUpdate = refreshedAt + PROTECT_STATUS_INTERVAL_MS;
  if (protectStatusIndex >= cameraCount) {
    protectStatusIndex = 0;
  }
  if (displayPageIndex == protectPageIndex()) drawProtectPage();
}

static void updatePrivacyIndicator() {
  PrivacyIndicatorColor color = PrivacyIndicatorColor::Blue;
  int count = protectPrivacy.controlledCameraCount();
  if (!portalMode && WiFi.status() == WL_CONNECTED && count > 0) {
    CameraPrivacyState states[MAX_PROTECT_CAMERAS] = {};
    uint32_t now = millis();
    for (int i = 0; i < count; i++) {
      bool fresh = protectStatusCameraIds[i] == protectPrivacy.controlledCameraId(i) &&
        now - protectStatusUpdatedAt[i] <= PROTECT_STATUS_MAX_AGE_MS;
      if (fresh && protectCameraStatuses[i].startsWith("Privacy on")) {
        states[i] = CameraPrivacyState::On;
      } else if (fresh && (protectCameraStatuses[i].startsWith("Privacy off") ||
                           protectCameraStatuses[i].startsWith("Mixed state"))) {
        states[i] = CameraPrivacyState::Off;
      }
    }
    color = selectPrivacyIndicator(states, count);
  }
  static int lastColor = -1;
  if (lastColor == static_cast<int>(color)) return;
  digitalWrite(Config::LED_RED_PIN, HIGH);
  digitalWrite(Config::LED_GREEN_PIN, HIGH);
  digitalWrite(Config::LED_BLUE_PIN, HIGH);
  if (color == PrivacyIndicatorColor::Red) digitalWrite(Config::LED_RED_PIN, LOW);
  else if (color == PrivacyIndicatorColor::Green) digitalWrite(Config::LED_GREEN_PIN, LOW);
  else digitalWrite(Config::LED_BLUE_PIN, LOW);
  lastColor = static_cast<int>(color);
}

void drawLiveStatus() {
  display.fillScreen(TFT_BLACK);
  displayPageIndex = 0;
  lastDisplayPageChange = millis();
  if (touchCalibrationActive) drawTouchCalibrationPage();
  else drawRuuviRows();
}

static void syncTime() {
  if (WiFi.status() != WL_CONNECTED) return;
  configTzTime(Config::TIMEZONE, Config::NTP_SERVER);
  struct tm now;
  for (int attempt = 0; attempt < 10 && !getLocalTime(&now); attempt++) delay(500);
  lastTimeSync = millis();
}

static bool parseBTHomeV2Data(const String& data, RuuviReading& reading) {
  const size_t dataLength = data.length();
  if (dataLength < 1) return false;

  uint8_t deviceInfo = static_cast<uint8_t>(data[0]);
  if ((deviceInfo & 0x01) || ((deviceInfo >> 5) & 0x07) != 2) return false;

  RuuviReading decoded;
  decoded.format = BTHOME_FORMAT;
  bool hasTemperature = false;
  bool hasHumidity = false;
  size_t offset = 1;
  while (offset < dataLength) {
    uint8_t objectId = static_cast<uint8_t>(data[offset++]);
    size_t objectLength = 0;
    switch (objectId) {
      case 0x00:
        objectLength = 1;
        break;
      case 0x01:
        objectLength = 1;
        break;
      case 0x02:
      case 0x03:
        objectLength = 2;
        break;
      default:
        return false;
    }
    if (offset + objectLength > dataLength) return false;

    if (objectId == 0x00) {
      offset += objectLength;
    } else if (objectId == 0x01) {
      uint8_t battery = static_cast<uint8_t>(data[offset]);
      if (battery > 100) return false;
      decoded.batteryPercent = battery;
      decoded.batteryPercentAvailable = true;
      offset += objectLength;
    } else {
      uint16_t rawValue =
        static_cast<uint8_t>(data[offset]) |
        (static_cast<uint16_t>(static_cast<uint8_t>(data[offset + 1])) << 8);
      offset += objectLength;
      if (objectId == 0x02) {
        if (rawValue == 0x8000) return false;
        decoded.temperature = static_cast<int16_t>(rawValue) * 0.01f;
        hasTemperature = true;
      } else {
        if (rawValue == 0xffff || rawValue > 10000) return false;
        decoded.humidity = rawValue * 0.01f;
        hasHumidity = true;
      }
    }
  }

  if (!hasTemperature || !hasHumidity) return false;
  decoded.temperatureAvailable = true;
  decoded.humidityAvailable = true;
  decoded.valid = true;
  reading = decoded;
  return true;
}

static bool parseBTHomeV2Device(BLEAdvertisedDevice& device,
                                RuuviReading& reading) {
  if (!device.haveServiceData()) return false;
  BLEUUID bthomeServiceUuid(static_cast<uint16_t>(0xfcd2));
  for (int i = 0; i < device.getServiceDataCount(); i++) {
    if (device.getServiceDataUUID(i).equals(bthomeServiceUuid)) {
      return parseBTHomeV2Data(device.getServiceData(i), reading);
    }
  }
  return false;
}

static void decodeRuuvi(BLEAdvertisedDevice& device) {
  if (!device.haveManufacturerData()) return;
  String address = device.getAddress().toString().c_str();
  address.toLowerCase();
  int readingIndex = -1;
  for (int i = 0; i < monitoredRuuviCount; i++) {
    if (monitoredRuuvies[i] == address) {
      readingIndex = i;
      break;
    }
  }
  if (readingIndex < 0) return;
  RuuviReading& reading = ruuviReadings[readingIndex];
  bool wasValid = reading.valid;

  String data = device.getManufacturerData();
  if (data.length() < 4 || (uint8_t)data[0] != 0x99 || (uint8_t)data[1] != 0x04) return;
  uint8_t format = (uint8_t)data[2];
  if (format != 3 && format != 5 && format != 6) return;
  reading.format = format;
  reading.batteryAvailable = false;
  reading.batteryPercentAvailable = false;
  monitoredRuuviFormats[readingIndex] = format;

  if (format == 6 && data.length() >= 22) {
    uint16_t rawTemperature =
      ((uint8_t)data[3] << 8) | (uint8_t)data[4];
    uint16_t rawHumidity = ((uint8_t)data[5] << 8) | (uint8_t)data[6];
    uint16_t rawPressure = ((uint8_t)data[7] << 8) | (uint8_t)data[8];
    uint16_t rawPm25 = ((uint8_t)data[9] << 8) | (uint8_t)data[10];
    uint16_t rawCo2 = ((uint8_t)data[11] << 8) | (uint8_t)data[12];
    uint8_t flags = (uint8_t)data[18];
    uint16_t rawVoc = ((uint8_t)data[13] << 1) | ((flags >> 6) & 0x01);
    uint16_t rawNox = ((uint8_t)data[14] << 1) | ((flags >> 7) & 0x01);
    reading.temperatureAvailable = rawTemperature != 0x8000;
    reading.humidityAvailable = rawHumidity != 0xffff;
    reading.pressureAvailable = rawPressure != 0xffff;
    if (rawTemperature != 0x8000) {
      reading.temperature = static_cast<int16_t>(rawTemperature) * 0.005f;
    }
    if (rawHumidity != 0xffff) reading.humidity = rawHumidity * 0.0025f;
    if (rawPressure != 0xffff) reading.pressure = rawPressure + 50000;
    reading.pm25 = rawPm25 == 0xffff ? -1 : rawPm25 * 0.1f;
    reading.co2 = rawCo2;
    reading.vocIndex = rawVoc == 0x01ff ? 0xffff : rawVoc;
    reading.noxIndex = rawNox == 0x01ff ? 0xffff : rawNox;
    reading.valid = true;
    reading.lastUpdatedMs = millis();
  } else if (format == 5 && data.length() >= 18) {
    uint16_t rawTemperature =
      ((uint8_t)data[3] << 8) | (uint8_t)data[4];
    uint16_t rawHumidity = ((uint8_t)data[5] << 8) | (uint8_t)data[6];
    uint16_t rawPressure = ((uint8_t)data[7] << 8) | (uint8_t)data[8];
    reading.temperatureAvailable = rawTemperature != 0x8000;
    reading.humidityAvailable = rawHumidity != 0xffff;
    reading.pressureAvailable = rawPressure != 0xffff;
    if (rawTemperature != 0x8000) {
      reading.temperature = static_cast<int16_t>(rawTemperature) * 0.005f;
    }
    if (rawHumidity != 0xffff) reading.humidity = rawHumidity * 0.0025f;
    if (rawPressure != 0xffff) reading.pressure = rawPressure + 50000;
    uint16_t rawPowerInfo = ((uint8_t)data[15] << 8) | (uint8_t)data[16];
    uint16_t encodedVoltage = rawPowerInfo >> 5;
    if (encodedVoltage != 0x07ff) {
      reading.batteryVoltageMv = 1600 + encodedVoltage;
      reading.batteryAvailable = true;
    }
    reading.pm25 = -1;
    reading.co2 = 0xffff;
    reading.vocIndex = 0xffff;
    reading.noxIndex = 0xffff;
    reading.valid = true;
    reading.lastUpdatedMs = millis();
  } else if (format == 3 && data.length() >= 14) {
    reading.temperatureAvailable = true;
    reading.humidityAvailable = true;
    reading.pressureAvailable = true;
    reading.temperature = (uint8_t)data[4] + (uint8_t)data[5] / 100.0f;
    if ((uint8_t)data[4] & 0x80) reading.temperature = -reading.temperature;
    reading.humidity = (uint8_t)data[3] * 0.5f;
    reading.pressure = (((uint8_t)data[6] << 8) | (uint8_t)data[7]) + 50000;
    if (data.length() >= 16) {
      uint16_t batteryVoltageMv = ((uint8_t)data[14] << 8) | (uint8_t)data[15];
      if (batteryVoltageMv != 0) {
        reading.batteryVoltageMv = batteryVoltageMv;
        reading.batteryAvailable = true;
      }
    }
    reading.pm25 = -1;
    reading.co2 = 0xffff;
    reading.vocIndex = 0xffff;
    reading.noxIndex = 0xffff;
    reading.valid = true;
    reading.lastUpdatedMs = millis();
  }
  if (!wasValid && reading.valid) {
    Serial.printf("Ruuvi: sensor %d received format %u measurements\n",
                  readingIndex + 1, format);
  }
}

static void decodeBTHome(BLEAdvertisedDevice& device) {
  String address = device.getAddress().toString().c_str();
  address.toLowerCase();
  for (int i = 0; i < monitoredRuuviCount; i++) {
    if (monitoredRuuvies[i] != address ||
        monitoredRuuviFormats[i] != BTHOME_FORMAT) continue;

    RuuviReading reading;
    if (!parseBTHomeV2Device(device, reading)) return;
    bool wasValid = ruuviReadings[i].valid;
    reading.lastUpdatedMs = millis();
    ruuviReadings[i] = reading;
    if (!wasValid) {
      Serial.printf("BTHome: sensor %d received temperature and humidity\n", i + 1);
    }
    return;
  }
}

static void decodeSenso4s(BLEAdvertisedDevice& device, bool discoveryOnly) {
  if (!device.haveManufacturerData()) return;

  String data = device.getManufacturerData();
  size_t offset = 0;
  if (data.length() >= 2 &&
      ((uint8_t)data[0] == 0xcc && (uint8_t)data[1] == 0x09)) {
    offset = 2;
  } else if (data.length() >= 2 &&
             (uint8_t)data[0] == 0x59 && (uint8_t)data[1] == 0x00) {
    offset = 2;
  }
  if (data.length() < offset + 12) return;

  const uint8_t* payload =
    reinterpret_cast<const uint8_t*>(data.c_str() + offset);
  uint8_t model = payload[0] >> 4;
  if (model > SENSO4S_BASIC_MODEL_NIBBLE || payload[4] > 100) return;

  String deviceAddress = device.getAddress().toString().c_str();
  deviceAddress.toLowerCase();
  String deviceName = device.haveName()
    ? String(device.getName().c_str())
    : "";
  if (offset == 0 &&
      !deviceName.equalsIgnoreCase("SENSO4S") &&
      !isKnownSenso4sAddress(payload + 6, deviceAddress)) return;

  String identifier;
  for (int i = 6; i < 12; i++) {
    if (i > 6) identifier += ":";
    char byteText[3];
    snprintf(byteText, sizeof(byteText), "%02X", payload[i]);
    identifier += byteText;
  }

  Senso4sReading reading;
  reading.identifier = identifier;
  reading.gasLevelPercent = payload[1] <= 100 ? payload[1] : -1;
  reading.batteryPercent = payload[4];
  reading.batteryAvailable = true;
  reading.isPlusModel = model != SENSO4S_BASIC_MODEL_NIBBLE;
  reading.usageMode = payload[0] & 0x0f;
  if (reading.usageMode < 1 || reading.usageMode > 5 ||
      (!reading.isPlusModel && reading.usageMode == 3)) {
    reading.usageMode = 5;
  }
  if (reading.isPlusModel) {
    reading.anomalyMask = decodeSenso4sAnomalies(model);
  }
  if (payload[1] == 0xff) {
    reading.needsCalibration = true;
  } else if (payload[1] == 0xfc || payload[1] == 0xfe) {
    reading.hasError = true;
    reading.errorCode = payload[1];
  } else if (payload[1] >= 241 && payload[1] <= 247) {
    reading.anomalyMask |= decodeSenso4sAnomalies(payload[1] - 240);
  }
  reading.rssi = device.getRSSI();
  reading.valid = true;
  reading.lastUpdatedMs = millis();

  if (discoveryOnly) {
    int discoveredIndex = findDiscoveredSenso4s(identifier);
    if (discoveredIndex < 0 && discoveredSenso4sCount < MAX_DISCOVERED_SENSO4S) {
      discoveredIndex = discoveredSenso4sCount++;
    }
    if (discoveredIndex >= 0) discoveredSenso4s[discoveredIndex] = reading;
  }

  int monitoredIndex = findMonitoredSenso4s(identifier);
  if (monitoredIndex >= 0) {
    monitoredSenso4sReadings[monitoredIndex] = reading;
  }
}

static void processRuuviScanResults(BLEScanResults& results,
                                    bool discoveryOnly) {
  if (discoveryOnly) discoveredRuuviCount = 0;
  if (discoveryOnly) discoveredSenso4sCount = 0;
  if (discoveryOnly) discoveredBleDeviceCount = 0;
  for (int i = 0; i < results.getCount(); i++) {
    BLEAdvertisedDevice device = results.getDevice(i);
    String address = device.getAddress().toString().c_str();
    address.toLowerCase();
    protectPrivacy.observeBleAddress(address);
    if (discoveryOnly && discoveredBleDeviceCount < MAX_DISCOVERED_BLE_DEVICES) {
      int found = -1;
      for (int j = 0; j < discoveredBleDeviceCount; j++) {
        if (discoveredBleDevices[j].address == address) found = j;
      }
      if (found < 0) found = discoveredBleDeviceCount++;
      discoveredBleDevices[found].address = address;
      discoveredBleDevices[found].name =
        device.haveName() ? String(device.getName().c_str()) : "";
      discoveredBleDevices[found].rssi = device.getRSSI();
    }
    decodeSenso4s(device, discoveryOnly);
    if (discoveryOnly && discoveredRuuviCount < 10) {
      uint8_t format = 0;
      if (device.haveManufacturerData()) {
        String data = device.getManufacturerData();
        if (data.length() >= 3 &&
            (uint8_t)data[0] == 0x99 && (uint8_t)data[1] == 0x04) {
          uint8_t candidateFormat = (uint8_t)data[2];
          if (candidateFormat == 3 || candidateFormat == 5 ||
              candidateFormat == 6) {
            format = candidateFormat;
          }
        }
      }
      if (format == 0) {
        RuuviReading bthomeReading;
        if (parseBTHomeV2Device(device, bthomeReading)) {
          format = BTHOME_FORMAT;
        }
      }
      if (format != 0) {
        String address = device.getAddress().toString().c_str();
        address.toLowerCase();
        int foundAt = -1;
        for (int j = 0; j < discoveredRuuviCount; j++) {
          if (discoveredRuuvies[j] == address) foundAt = j;
        }
        if (foundAt < 0) {
          foundAt = discoveredRuuviCount++;
          discoveredRuuvies[foundAt] = address;
        }
        discoveredRuuviFormats[foundAt] = format;
        int monitoredAt = findMonitoredRuuvi(address);
        if (monitoredAt >= 0) monitoredRuuviFormats[monitoredAt] = format;
      }
    }
    if (!discoveryOnly) {
      decodeRuuvi(device);
      decodeBTHome(device);
    }
  }
  bleScan->clearResults();
  protectPrivacy.bleScanComplete();
  if (!discoveryOnly) lastRuuviScan = millis();
}

static const char* senso4sUsageModeName(uint8_t mode) {
  switch (mode) {
    case 1: return "BBQ";
    case 2: return "Camping";
    case 3: return "Caravanning";
    case 4: return "Heating";
    default: return "Household";
  }
}

static bool refreshBleScan() {
  if (!BLEDevice::getInitialized()) return false;
  bleScan = BLEDevice::getScan();
  return bleScan != nullptr;
}

static void scanRuuvi(bool discoveryOnly) {
  if (!refreshBleScan()) {
    Serial.println("BLE scan skipped because Bluetooth is not initialized");
    lastRuuviScan = millis();
    protectPrivacy.bleScanComplete();
    return;
  }
  bleScan->setActiveScan(true);
  bleScan->setInterval(100);
  bleScan->setWindow(99);
  BLEScanResults* results = bleScan->start(3, false);
  if (results == nullptr) {
    Serial.println("BLE scan did not return results");
    return;
  }
  processRuuviScanResults(*results, discoveryOnly);
}

static void pollShellyBattery() {
  if (shellyBatteryIp.isEmpty()) return;
  if (lastShellyPoll != 0 &&
      millis() - lastShellyPoll < SHELLY_POLL_MS) return;
  lastShellyPoll = millis();
  auto markUnavailable = []() {
    bool wasValid = shellyBatteryReading.valid;
    shellyBatteryReading.valid = false;
    if (wasValid && displayPageIndex == ruuviSensorPageCount()) {
      drawRuuviRows();
    }
  };

  if (WiFi.status() != WL_CONNECTED) {
    markUnavailable();
    return;
  }

  WiFiClient client;
  HTTPClient http;
  http.setTimeout(SHELLY_HTTP_TIMEOUT_MS);
  String url = "http://" + shellyBatteryIp + "/status";
  if (!http.begin(client, url)) {
    Serial.println("Shelly UNI: could not start HTTP request");
    markUnavailable();
    return;
  }

  int responseCode = http.GET();
  if (responseCode != HTTP_CODE_OK) {
    Serial.printf("Shelly UNI: HTTP request failed (%d)\n", responseCode);
    http.end();
    markUnavailable();
    return;
  }

  StaticJsonDocument<128> filter;
  filter["adcs"][0]["voltage"] = true;
  StaticJsonDocument<256> status;
  DeserializationError error = deserializeJson(
    status, http.getStream(), DeserializationOption::Filter(filter));
  http.end();
  if (error) {
    Serial.printf("Shelly UNI: invalid status JSON (%s)\n", error.c_str());
    markUnavailable();
    return;
  }

  JsonVariantConst voltageValue = status["adcs"][0]["voltage"];
  if (!voltageValue.is<float>()) {
    Serial.println("Shelly UNI: ADC voltage is missing from status");
    markUnavailable();
    return;
  }

  float voltage = voltageValue.as<float>();
  if (!isfinite(voltage) || voltage < 0) {
    Serial.println("Shelly UNI: ADC voltage is invalid");
    markUnavailable();
    return;
  }

  shellyBatteryReading.voltage = voltage;
  shellyBatteryReading.lastUpdatedMs = millis();
  shellyBatteryReading.valid = true;
  if (displayPageIndex == ruuviSensorPageCount()) drawRuuviRows();
}

static String mqttId(const String& value) {
  String id = value;
  id.replace(":", "");
  id.toLowerCase();
  return id;
}

static String mqttBase() {
  return "caravan_hub/" + mqttId(WiFi.macAddress());
}

static bool mqttSendJson(const String& topic, const JsonDocument& doc) {
  if (doc.overflowed()) {
    Serial.println("MQTT: JSON document overflow");
    return false;
  }
  String payload;
  serializeJson(doc, payload);
  if (!mqttClient.publish(topic.c_str(), payload.c_str(), false)) {
    Serial.println("MQTT: publish failed");
    return false;
  }
  return true;
}

static bool mqttDiscover(const String& id, const String& name,
                         const String& stateTopic, const char* field,
                         const char* label, const char* unit,
                         const char* deviceClass) {
  String uniqueId = mqttId(WiFi.macAddress()) + "_" + id + "_" + field;
  String topic = "homeassistant/sensor/" + uniqueId + "/config";
  StaticJsonDocument<1024> doc;
  doc["name"] = name + " " + label;
  doc["unique_id"] = uniqueId;
  doc["state_topic"] = stateTopic;
  doc["value_template"] = String("{{ value_json.") + field + " }}";
  doc["availability_topic"] = mqttBase() + "/availability";
  doc["expire_after"] = 180;
  if (unit != nullptr) {
    doc["unit_of_measurement"] = unit;
    doc["state_class"] = "measurement";
  }
  if (deviceClass != nullptr) doc["device_class"] = deviceClass;
  JsonObject device = doc.createNestedObject("device");
  device["identifiers"][0] = "caravan_hub_" + mqttId(WiFi.macAddress());
  device["name"] = "Caravan RV Monitoring Hub";
  device["manufacturer"] = "Caravan RV Monitoring Hub";
  return mqttSendJson(topic, doc);
}

static bool publishMqttDiscovery() {
  bool ok = true;
  for (int i = 0; i < monitoredRuuviCount; i++) {
    String id = "sensor_" + mqttId(monitoredRuuvies[i]);
    String topic = mqttBase() + "/" + id + "/state";
    String name = ruuviDisplayName(i);
    if (name.isEmpty()) name = "Ruuvi Air";
    auto add = [&](const char* field, const char* label, const char* unit,
                   const char* deviceClass) {
      if (!mqttDiscover(id, name, topic, field, label, unit, deviceClass)) ok = false;
    };
    add("temperature", "Temperature", "°C", "temperature");
    add("humidity", "Humidity", "%", "humidity");
    if (monitoredRuuviFormats[i] != BTHOME_FORMAT) {
      add("pressure", "Pressure", "hPa", "pressure");
    }
    if (monitoredRuuviFormats[i] == 6) {
      add("pm25", "PM2.5", "µg/m³", "pm25");
      add("co2", "CO2", "ppm", "carbon_dioxide");
      add("voc", "VOC index", nullptr, nullptr);
      add("nox", "NOx index", nullptr, nullptr);
    } else if (monitoredRuuviFormats[i] == BTHOME_FORMAT) {
      add("battery_percent", "Battery", "%", "battery");
    } else {
      add("battery_voltage", "Battery voltage", "V", "voltage");
    }
  }
  for (int i = 0; i < monitoredSenso4sCount; i++) {
    String id = "scale_" + mqttId(monitoredSenso4sIdentifiers[i]);
    String topic = mqttBase() + "/" + id + "/state";
    if (!mqttDiscover(id, monitoredSenso4sNames[i], topic, "gas",
                      "Gas level", "%", nullptr)) ok = false;
    if (!mqttDiscover(id, monitoredSenso4sNames[i], topic, "battery",
                      "Battery", "%", "battery")) ok = false;
  }
  if (!shellyBatteryIp.isEmpty()) {
    String topic = mqttBase() + "/rv_battery/state";
    if (!mqttDiscover("rv_battery", "RV battery", topic, "voltage",
                      "Voltage", "V", "voltage")) ok = false;
    if (!mqttDiscover("rv_battery", "RV battery", topic, "charging",
                      "Charging status", nullptr, nullptr)) ok = false;
  }
  return ok;
}

static void publishMqttReadings() {
  uint32_t now = millis();
  for (int i = 0; i < monitoredRuuviCount; i++) {
    const RuuviReading& reading = ruuviReadings[i];
    if (!reading.valid || now - reading.lastUpdatedMs > 300000) continue;
    StaticJsonDocument<384> doc;
    doc["temperature"] = nullptr;
    doc["humidity"] = nullptr;
    doc["pressure"] = nullptr;
    doc["pm25"] = nullptr;
    doc["co2"] = nullptr;
    doc["voc"] = nullptr;
    doc["nox"] = nullptr;
    doc["battery_percent"] = nullptr;
    doc["battery_voltage"] = nullptr;
    if (reading.temperatureAvailable) doc["temperature"] = reading.temperature;
    if (reading.humidityAvailable) doc["humidity"] = reading.humidity;
    if (reading.pressureAvailable) doc["pressure"] = reading.pressure / 100.0f;
    if (reading.pm25 >= 0) doc["pm25"] = reading.pm25;
    if (reading.co2 != 0xffff) doc["co2"] = reading.co2;
    if (reading.vocIndex != 0xffff) doc["voc"] = reading.vocIndex;
    if (reading.noxIndex != 0xffff) doc["nox"] = reading.noxIndex;
    if (reading.batteryPercentAvailable) doc["battery_percent"] = reading.batteryPercent;
    if (reading.batteryAvailable) doc["battery_voltage"] = reading.batteryVoltageMv / 1000.0f;
    mqttSendJson(mqttBase() + "/sensor_" + mqttId(monitoredRuuvies[i]) + "/state", doc);
  }
  for (int i = 0; i < monitoredSenso4sCount; i++) {
    const Senso4sReading& reading = monitoredSenso4sReadings[i];
    if (!reading.valid || now - reading.lastUpdatedMs > 300000) continue;
    StaticJsonDocument<128> doc;
    doc["gas"] = nullptr;
    doc["battery"] = nullptr;
    if (reading.gasLevelPercent >= 0) doc["gas"] = reading.gasLevelPercent;
    if (reading.batteryAvailable) doc["battery"] = reading.batteryPercent;
    mqttSendJson(mqttBase() + "/scale_" +
                 mqttId(monitoredSenso4sIdentifiers[i]) + "/state", doc);
  }
  if (!shellyBatteryIp.isEmpty()) {
    StaticJsonDocument<128> doc;
    doc["voltage"] = nullptr;
    doc["charging"] = nullptr;
    if (shellyBatteryReading.valid && now - shellyBatteryReading.lastUpdatedMs <= 30000) {
      doc["voltage"] = shellyBatteryReading.voltage;
      doc["charging"] = shellyBatteryReading.voltage >= shellyChargingThreshold
        ? "Charging" : "Not charging";
    }
    mqttSendJson(mqttBase() + "/rv_battery/state", doc);
  }
}

static void mqttMessage(char* topic, byte* payload, unsigned int length) {
  if (strcmp(topic, "homeassistant/status") == 0 &&
      length == 6 && memcmp(payload, "online", 6) == 0) {
    mqttDiscoveryPending = true;
    lastMqttDiscovery = 0;
  }
}

static void mqttLoop() {
  if (portalMode || mqttHost.isEmpty() || WiFi.status() != WL_CONNECTED) return;
  if (!mqttClient.connected()) {
    uint32_t now = millis();
    if (lastMqttAttempt != 0 && now - lastMqttAttempt < 30000) return;
    lastMqttAttempt = now;
    mqttClient.setServer(mqttHost.c_str(), mqttPort);
    String clientId = "caravan_" + mqttId(WiFi.macAddress());
    String availability = mqttBase() + "/availability";
    if (!mqttClient.connect(clientId.c_str(),
                            mqttUsername.isEmpty() ? nullptr : mqttUsername.c_str(),
                            mqttUsername.isEmpty() ? nullptr : mqttPassword.c_str(),
                            availability.c_str(), 0, true, "offline")) {
      Serial.printf("MQTT: connection failed (%d)\n", mqttClient.state());
      return;
    }
    if (!mqttClient.subscribe("homeassistant/status") ||
        !mqttClient.publish(availability.c_str(), "online", true)) {
      Serial.println("MQTT: failed to initialize connection");
      mqttClient.disconnect();
      return;
    }
    mqttDiscoveryPending = true;
    lastMqttDiscovery = 0;
    lastMqttPublish = 0;
  }
  mqttClient.loop();
  if (mqttDiscoveryPending &&
      (lastMqttDiscovery == 0 || millis() - lastMqttDiscovery >= 30000)) {
    lastMqttDiscovery = millis();
    if (publishMqttDiscovery()) mqttDiscoveryPending = false;
  }
  if (lastMqttPublish == 0 || millis() - lastMqttPublish >= 60000) {
    lastMqttPublish = millis();
    publishMqttReadings();
  }
}

void handleRoot() {
  if (!authenticateWebConfig(server)) return;
  String currentSsid = WiFi.status() == WL_CONNECTED ? WiFi.SSID() : configuredSsid;
  if (portalMode) {
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.send(200, "text/html", "");
    server.sendContent(String(F(
      "<!doctype html><html><head><meta charset='utf-8'>"
      "<meta name='viewport' content='width=device-width,initial-scale=1'>"
      "<title>Wi-Fi setup</title><style>"
      "body{font-family:system-ui,sans-serif;max-width:520px;margin:2rem auto;"
      "padding:0 1rem;color:#17212b;background:#eef2f6}"
      "form{margin:1rem 0;padding:1.25rem;background:#fff;border:1px solid "
      "#dce5eb;border-radius:12px}"
      "label{display:block;margin:.8rem 0}"
      "input:not([type=checkbox]){display:block;box-sizing:border-box;width:100%;"
      "margin-top:.35rem;padding:.7rem;border:1px solid #cbd6dd;border-radius:8px;"
      "font:inherit}"
      "button{padding:.7rem 1rem;border:0;border-radius:8px;background:#0f766e;"
      "color:#fff;font:inherit;font-weight:650}"
      "</style></head><body><h1>Connect to Wi-Fi</h1>"
      "<p>Enter your Wi-Fi network details, save them, then reboot the device "
      "to connect.</p><form action='/wifi' method='post'>"
      "<label>Network name (SSID)<input name='ssid' value='")));
    if (!configuredSsid.isEmpty()) {
      server.sendContent(escapeHtml(configuredSsid));
    }
    server.sendContent(String(F(
      "' required autocomplete='off'></label>"
      "<label>Password<input name='password' type='password' "
      "autocomplete='new-password'></label>"
      "<label><input name='clear_password' type='checkbox' value='1'> "
      "Use an open network</label>"
      "<button type='submit'>Save Wi-Fi settings</button></form>"
      "<form action='/system/reboot' method='post'>"
      "<button type='submit'>Reboot device</button></form>"
      "</body></html>")));
    server.sendContent("");
    return;
  }
  buildRuuviCandidates();
  String selectedRuuviList;
  String nearbyRuuviList;
  int newRuuviCandidateCount = 0;
  for (int i = 0; i < configRuuviCount; i++) {
    String index = String(i);
    String mac = configRuuvies[i];
    int monitoredIndex = findMonitoredRuuvi(mac);
    bool selected = monitoredIndex >= 0;
    uint8_t format = configRuuviFormats[i];
    uint8_t available = fieldsForFormat(format);
    uint8_t selectedFields = selected ? monitoredRuuviMasks[monitoredIndex] : available;
    uint8_t selectedAirFields = selected
      ? monitoredAirDisplayMasks[monitoredIndex]
      : AIR_DISPLAY_DEFAULT;
    String name = selected
      ? monitoredRuuviNames[monitoredIndex]
      : (format == 6 ? "" : "Tag " + String(i + 1));
    if (format == 6 && isDefaultAirName(name)) name = "";
    String ruuviCandidateHtml = "<fieldset><legend>" + mac + "</legend>"
      "<input type='hidden' name='mac" + index + "' value='" + mac + "'>"
      "<input type='hidden' name='format" + index + "' value='" + String(format) + "'>"
      "<label><input type='checkbox' name='monitor" + index + "' value='1'" +
      (selected ? " checked" : "") + "> Monitor</label><br>"
      "<label>Name <input name='name" + index + "' maxlength='" +
      String(MAX_RUUVI_NAME_LENGTH) + "' value='" +
      escapeHtml(name) + "'" +
      "></label><span>Measurements to display:</span>"
      "<div class='measurement-options'>";
    auto addField = [&](uint8_t bit, const char* field, const char* label) {
      if (!(available & bit)) return;
      ruuviCandidateHtml += "<label class='measurement-option'><input type='checkbox' name='" +
        String(field) + index +
        "' value='1'" + ((selectedFields & bit) ? " checked" : "") + "> " +
        label + "</label> ";
    };
    addField(FIELD_TEMPERATURE, "temp", "Temperature");
    addField(FIELD_HUMIDITY, "humidity", "Humidity");
    addField(FIELD_PRESSURE, "pressure", "Pressure");
    addField(FIELD_PM25, "pm25", "PM2.5");
    addField(FIELD_CO2, "co2", "CO2");
    if (format == BTHOME_FORMAT) {
      ruuviCandidateHtml += "<small>Battery level is shown automatically.</small>";
    }
    if (format == 6) {
      auto addAirField = [&](uint8_t bit, const char* field,
                             const char* label) {
        ruuviCandidateHtml += "<label class='measurement-option'><input type='checkbox' name='" +
          String(field) + index + "' value='1'" +
          ((selectedAirFields & bit) ? " checked" : "") + "> " +
          label + "</label> ";
      };
      addAirField(AIR_DISPLAY_SCORE, "airscore", "Air quality score");
      addAirField(AIR_DISPLAY_VOC, "voc", "VOC index");
      addAirField(AIR_DISPLAY_NOX, "nox", "NOx index");
      addAirField(AIR_DISPLAY_ABS_HUMIDITY, "abshumidity",
                  "Absolute humidity");
    }
    ruuviCandidateHtml += "</div></fieldset>";
    String& targetList = selected ? selectedRuuviList : nearbyRuuviList;
    targetList += ruuviCandidateHtml;
    if (!selected) newRuuviCandidateCount++;
  }
  if (selectedRuuviList.isEmpty()) selectedRuuviList = "<p>No sensors selected.</p>";
  if (newRuuviCandidateCount == 0) {
    nearbyRuuviList = "<p>No new sensors found. Scan to discover nearby devices.</p>";
  }
  String ruuviList = "<div class='presence-list'>" + selectedRuuviList + "</div>"
    "<details><summary>Nearby Ruuvi devices (" +
    String(newRuuviCandidateCount) + ")</summary><div class='presence-list'>" +
    nearbyRuuviList + "</div></details>";

  String selectedSenso4sList;
  String nearbySenso4sList;
  int senso4sCandidateCount = 0;
  int newSenso4sCandidateCount = 0;
  auto addSenso4sCandidate = [&](const String& identifier,
                                 const Senso4sReading& candidate) {
    int monitoredIndex = findMonitoredSenso4s(identifier);
    bool selected = monitoredIndex >= 0;
    String index = String(senso4sCandidateCount++);
    String name = selected
      ? monitoredSenso4sNames[monitoredIndex]
      : "Scale " + String(senso4sCandidateCount);
    String senso4sCandidateHtml = "<fieldset><legend>Senso4s scale " +
      identifier.substring(12) + "</legend>"
      "<input type='hidden' name='senso_mac" + index + "' value='" +
      identifier + "'>"
      "<label><input type='checkbox' name='senso_monitor" + index +
      "' value='1'" + (selected ? " checked" : "") + "> Monitor</label><br>"
      "<label>Name <input name='senso_name" + index + "' maxlength='" +
      String(MAX_RUUVI_NAME_LENGTH) + "' value='" + escapeHtml(name) +
      "'></label>";
    String gasStatus = candidate.gasLevelPercent >= 0
      ? String(candidate.gasLevelPercent) + "%"
      : candidate.needsCalibration ? "Calibration required"
      : candidate.hasError ? "Error 0x" + String(candidate.errorCode, HEX)
      : "Unavailable";
    senso4sCandidateHtml +=
      "<span>Gas: " + gasStatus + ", battery: " +
      (candidate.batteryAvailable ? String(candidate.batteryPercent) + "%" : "not available") +
      ", signal: " + String(candidate.rssi) + " dBm</span>";
    if (selected) {
      String statusHtml;
      if (candidate.needsCalibration) {
        statusHtml += "<p><strong>Calibration required</strong></p>";
      }
      if (candidate.hasError) {
        statusHtml += "<p><strong>Device error 0x" +
          String(candidate.errorCode, HEX) + "</strong></p>";
      }
      if (candidate.anomalyMask != 0) {
        statusHtml += "<p><strong>Plus anomaly: ";
        bool separator = false;
        const uint8_t anomalyBits[] = {
          SENSO4S_ANOMALY_TEMPERATURE,
          SENSO4S_ANOMALY_INCLINE,
          SENSO4S_ANOMALY_MOTION
        };
        const char* anomalyNames[] = {"temperature", "incline", "motion"};
        for (int anomaly = 0; anomaly < 3; anomaly++) {
          if (!(candidate.anomalyMask & anomalyBits[anomaly])) continue;
          if (separator) statusHtml += ", ";
          statusHtml += anomalyNames[anomaly];
          separator = true;
        }
        statusHtml += "</strong></p>";
      }
      senso4sCandidateHtml += statusHtml +
        "<p>Mode: " + String(senso4sUsageModeName(candidate.usageMode)) +
        (candidate.isPlusModel ? " (Plus)" : " (Basic)") +
        "</p></fieldset>";
    } else {
      senso4sCandidateHtml += "</fieldset>";
    }
    if (selected) {
      selectedSenso4sList += senso4sCandidateHtml;
    } else {
      nearbySenso4sList += senso4sCandidateHtml;
      newSenso4sCandidateCount++;
    }
  };
  for (int i = 0; i < discoveredSenso4sCount; i++) {
    addSenso4sCandidate(discoveredSenso4s[i].identifier, discoveredSenso4s[i]);
  }
  for (int i = 0; i < monitoredSenso4sCount; i++) {
    bool found = false;
    for (int j = 0; j < discoveredSenso4sCount; j++) {
      if (discoveredSenso4s[j].identifier.equalsIgnoreCase(
            monitoredSenso4sIdentifiers[i])) {
        found = true;
        break;
      }
    }
    if (!found) {
      addSenso4sCandidate(monitoredSenso4sIdentifiers[i],
                          monitoredSenso4sReadings[i]);
    }
  }
  if (selectedSenso4sList.isEmpty()) {
    selectedSenso4sList = "<p>No Senso4s scales selected.</p>";
  }
  if (newSenso4sCandidateCount == 0) {
    nearbySenso4sList = "<p>No new Senso4s scales found. Scan to discover nearby devices.</p>";
  }
  String senso4sList = "<div class='presence-list'>" + selectedSenso4sList + "</div>"
    "<details><summary>Nearby Senso4s scales (" +
    String(newSenso4sCandidateCount) + ")</summary><div class='presence-list'>" +
    nearbySenso4sList + "</div></details>";

  int newBleCandidateCount = 0;
  for (int i = 0; i < discoveredBleDeviceCount; i++) {
    if (!protectPrivacy.isBleAddressSelected(discoveredBleDevices[i].address)) {
      newBleCandidateCount++;
    }
  }
  String bleCandidatesHtml = "<details><summary>Nearby BLE devices (" +
    String(newBleCandidateCount) + ")</summary>"
    "<p>Select discovered devices to add them to BLE presence monitoring.</p>"
    "<div id='ble-candidates' class='presence-list'>";
  for (int i = 0; i < discoveredBleDeviceCount; i++) {
    const DiscoveredBleDevice& device = discoveredBleDevices[i];
    if (protectPrivacy.isBleAddressSelected(device.address)) continue;
    bleCandidatesHtml += "<label class='presence-item'><input type='checkbox' "
      "name='ble_address' value='" + escapeHtml(device.address) + "'> " +
      escapeHtml(device.address) +
      (device.name.isEmpty() ? "" : " | " + escapeHtml(device.name)) +
      " | " + String(device.rssi) + " dBm</label>";
  }
  if (newBleCandidateCount == 0) {
    bleCandidatesHtml += "<p>No new nearby BLE devices found.</p>";
  }
  bleCandidatesHtml += "</div></details>";

  String protectHtml = protectPrivacy.settingsHtml(bleCandidatesHtml);

  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.send(200, "text/html", "");
  server.sendContent(String(F(
    "<!doctype html><html><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<meta name='color-scheme' content='light'>"
    "<title>Ruuvi LCD setup</title><style>")));
  server.sendContent_P(PSTR(R"CSS(
    :root{font-family:system-ui,-apple-system,"Segoe UI",sans-serif;color:#17212b;background:#eef2f6}
    *{box-sizing:border-box}
    body{margin:0;background:linear-gradient(145deg,#f7f9fc,#e8eef4);line-height:1.5}
    .page{width:min(920px,100%);margin:0 auto;padding:30px 18px 56px}
    .page-header{margin:0 0 22px}
    .eyebrow{color:#0f766e;font-size:.76rem;font-weight:750;letter-spacing:.13em;text-transform:uppercase}
    h1{margin:.25rem 0;font-size:clamp(1.8rem,5vw,2.4rem);line-height:1.15;letter-spacing:-.035em;color:#10212b}
    h2{margin:0 0 .8rem;font-size:1.35rem;letter-spacing:-.02em;color:#132b35}
    h3{margin:1.25rem 0 .35rem;font-size:1.05rem;color:#173c42}
    p{color:#52616b}
    form{margin:16px 0;padding:22px;background:#fff;border:1px solid #dce5eb;border-radius:16px;box-shadow:0 8px 24px #17212b0c}
    label{display:block;margin:.75rem 0;color:#25343e}
    .measurement-options{display:flex;flex-wrap:nowrap;gap:.75rem;align-items:center;overflow-x:auto;margin:.25rem 0 .5rem;white-space:nowrap}
    .measurement-options label.measurement-option{display:inline-flex;flex:0 0 auto;align-items:center;gap:.25rem;margin:0;color:#25343e}
    .measurement-options input[type=checkbox]{flex:0 0 auto;margin:0}
    .presence-list{margin:.55rem 0}
    label.presence-item{display:flex;align-items:flex-start;gap:.45rem;margin:.3rem 0;padding:.6rem .7rem;border:1px solid #dce5eb;border-radius:9px;background:#fff}
    label.presence-item input[type=checkbox]{flex:0 0 auto;margin:.18rem 0 0}
    input:not([type=checkbox]):not([type=hidden]),textarea{display:block;width:100%;max-width:100%;margin-top:.35rem;padding:.7rem .8rem;border:1px solid #cbd6dd;border-radius:9px;background:#fbfcfd;color:#15232c;font:inherit}
    input:focus,textarea:focus{outline:3px solid #14b8a633;border-color:#0f8b82}
    input[type=checkbox]{width:1.05rem;height:1.05rem;margin:0 .5rem 0 0;vertical-align:-.15rem;accent-color:#0f766e}
    fieldset{margin:.8rem 0;padding:.85rem 1rem;border:1px solid #dce5eb;border-radius:12px;background:#f8fafb}
    legend{padding:0 .35rem;color:#38515b;font-weight:650}
    button{min-height:42px;margin:.45rem .35rem .45rem 0;padding:.6rem 1rem;border:0;border-radius:9px;background:#0f766e;color:#fff;font:inherit;font-weight:650;cursor:pointer;transition:background .15s,transform .15s}
    button:hover{background:#0b5f59;transform:translateY(-1px)}
    button.danger{background:#b42318}
    button.danger:hover{background:#8f1d14}
    button:focus-visible{outline:3px solid #14b8b4;outline-offset:2px}
    button:disabled{opacity:.6;cursor:wait;transform:none}
    details{margin:.6rem 0;padding:.8rem 1rem;border:1px solid #dce5eb;border-radius:10px;background:#f8fafb}
    summary{color:#28525a;font-weight:650;cursor:pointer}
    small{color:#64737d}
    @media(max-width:560px){.page{padding:20px 12px 36px}form{padding:16px;border-radius:13px}button{width:100%;margin:.4rem 0}}
  )CSS"));
  server.sendContent(String(F(
    "</style></head><body><main class='page'>"
    "<header class='page-header'><div class='eyebrow'>ESP32 sensor dashboard</div>"
    "<h1>Nearby sensors</h1><p>Manage sensors, privacy presence, and network settings.</p>"
    "</header>")));
  server.sendContent(String(F(
    "<h2>Wi-Fi setup</h2>"
    "<form action='/wifi' method='post'>"
    "<p>Leave fields blank to keep the saved credentials.</p>"
    "<label>SSID<br><input name='ssid' value='")));
  if (!currentSsid.isEmpty()) {
    server.sendContent(escapeHtml(currentSsid));
  }
  server.sendContent(String(F(
    "' placeholder='SSID'></label><br>"
    "<label>Password<br><input name='password' type='password' "
    "placeholder='Use saved password'></label><br>"
    "<label><input name='clear_password' type='checkbox' value='1'> "
    "Use an open network</label><br><br>"
    "<button type='submit'>Save WiFi settings</button></form>")));
  server.sendContent(String(F(
    "<form action='/battery' method='post'>"
    "<h3>RV battery (Shelly UNI)</h3>"
    "<p>Enter the Shelly UNI's IPv4 address. Leave blank to disable. "
    "The hub reads its ADC voltage over the local network and compares it "
    "with the charging threshold below.</p>"
    "<label>Shelly UNI IP address<br><input name='shelly_ip' maxlength='15' "
    "value='")));
  if (!shellyBatteryIp.isEmpty()) {
    server.sendContent(escapeHtml(shellyBatteryIp));
  }
  server.sendContent(String(F(
    "' placeholder='192.168.1.50'></label>"
    "<label>Charging threshold (V)<br><input name='shelly_threshold' "
    "type='number' min='0.1' max='30' step='0.1' value='")));
  server.sendContent(String(shellyChargingThreshold, 1));
  server.sendContent(String(F(
    "'></label>"
    "<button type='submit'>Save battery monitor</button></form>")));
  server.sendContent(String(F(
    "<form action='/mqtt' method='post'><h3>Home Assistant MQTT</h3>"
    "<p>Use a trusted network: MQTT credentials and readings are sent "
    "without encryption. Leave the host blank to disable MQTT.</p>"
    "<label>Broker hostname or IPv4 address<input name='host' maxlength='253' value='")));
  if (!mqttHost.isEmpty()) {
    server.sendContent(escapeHtml(mqttHost));
  }
  server.sendContent(String(F("'></label><label>Port<input name='port' type='number' "
    "min='1' max='65535' value='")));
  server.sendContent(String(mqttPort));
  server.sendContent(String(F("'></label><label>Username<input name='username' maxlength='64' value='")));
  if (!mqttUsername.isEmpty()) {
    server.sendContent(escapeHtml(mqttUsername));
  }
  server.sendContent(String(F(
    "'></label><label>Password<input name='password' type='password' maxlength='128' "
    "placeholder='Leave blank to keep saved password' autocomplete='new-password'></label>"
    "<label><input name='clear_password' type='checkbox' value='1'> Clear saved password</label>"
    "<p>Connection: ")));
  server.sendContent(mqttHost.isEmpty() ? "disabled" :
                     mqttClient.connected() ? "connected" : "not connected");
  server.sendContent(String(F(
    "</p><button type='submit'>Save MQTT settings</button></form>")));
  server.sendContent(String(F(
    "<button type='button' onclick='scanNearby(this)'>Scan nearby (Classic Bluetooth, then BLE)</button>"
    "<p id='nearby-scan-status'></p>"
    "<script>async function scanNearby(button){"
    "const status=document.getElementById('nearby-scan-status');button.disabled=true;"
    "try{status.textContent='Scanning Classic Bluetooth...';"
    "const start=await fetch('/privacy/classic-scan',{method:'POST'});"
    "if(!start.ok&&start.status!==409)throw new Error(await start.text());"
    "const started=Date.now();let complete=false;"
    "while(Date.now()-started<15000){await new Promise(resolve=>setTimeout(resolve,750));"
    "const response=await fetch('/privacy/classic-devices');"
    "if(!response.ok)throw new Error(await response.text());"
    "const result=await response.json();if(!result.scanning){complete=true;break}}"
    "if(!complete)throw new Error('Classic Bluetooth scan timed out.');"
    "status.textContent='Scanning BLE...';"
    "const ble=await fetch('/ruuvi/scan');if(!ble.ok)throw new Error(await ble.text());"
    "const bleStarted=Date.now();let bleComplete=false;"
    "while(Date.now()-bleStarted<20000){"
    "await new Promise(resolve=>setTimeout(resolve,500));"
    "const response=await fetch('/ruuvi/scan-status');"
    "if(!response.ok)throw new Error(await response.text());"
    "const result=await response.json();if(!result.scanning){bleComplete=true;break}}"
    "if(!bleComplete)throw new Error('BLE scan timed out.');"
    "const page=await fetch('/',{cache:'no-store'});"
    "if(!page.ok)throw new Error('Could not reload settings page: '+page.status);"
    "const markup=await page.text();"
    "if(!markup.includes('</main></body></html>'))"
    "throw new Error('Settings page response was incomplete.');"
    "window.location.replace('/?refresh='+Date.now())"
    "}catch(e){status.textContent=e.message;button.disabled=false}}"
    "</script>"
    "<form action='/ruuvi' method='post'>"
    "<h3>Sensors</h3>"
    "<p>Choose up to four devices (maximum three Environment sensors), names, and measurements. Compatible devices appear together in this list.</p>")));
  server.sendContent(ruuviList);
  server.sendContent(String(F(
    "<h3>Senso4s scales</h3>"
    "<p>Select up to two scales to monitor and assign each a name. Use the Senso4s app for scale setup and calibration; this hub only monitors advertisements.</p>")));
  server.sendContent(senso4sList);
  server.sendContent(String(F("<button type='submit'>Save sensor settings</button></form>")));
  server.sendContent(protectHtml);
  server.sendContent(String(F(
    "<form action='/touch/calibrate' method='post'>"
    "<h3>LCD touchscreen</h3>"
    "<p>Start calibration here, then touch the four targets shown on the LCD.</p>"
    "<button type='submit'>Calibrate touchscreen</button></form>"
    "<h2>Device actions</h2>"
    "<form action='/system/reboot' method='post'>"
    "<button type='submit'>Reboot</button></form>"
    "<form action='/system/factory-reset' method='post' "
    "onsubmit=\"return confirm('Factory reset erases all saved settings and reboots the device. Continue?');\">"
    "<button class='danger' type='submit'>Factory reset</button></form>"
    "</main></body></html>")));
  server.sendContent("");
}

void handleWifi() {
  if (!authenticateWebConfig(server)) return;
  String ssid = server.hasArg("ssid") ? server.arg("ssid") : "";
  ssid.trim();
  if (ssid.isEmpty()) ssid = configuredSsid;
  if (ssid.isEmpty()) {
    server.send(400, "text/plain", "Enter an SSID to configure Wi-Fi");
    return;
  }

  String password = configuredPassword;
  if (server.hasArg("clear_password")) {
    password = "";
  } else if (server.hasArg("password") && !server.arg("password").isEmpty()) {
    password = server.arg("password");
  }

  if (!preferences.begin("iot", false)) {
    server.send(500, "text/plain", "Could not open WiFi settings for saving");
    return;
  }
  bool ssidSaved = preferences.putString("ssid", ssid) == ssid.length();
  bool passwordSaved =
    preferences.putString("password", password) == password.length();
  preferences.end();

  if (!ssidSaved || !passwordSaved) {
    server.send(500, "text/plain", "Could not save all WiFi settings");
    return;
  }
  server.send(200, "text/plain",
              "WiFi settings saved. Reboot the device to apply them.");
}

void handleShellyBatteryConfig() {
  if (!authenticateWebConfig(server)) return;
  String address = server.hasArg("shelly_ip") ? server.arg("shelly_ip") : "";
  address.trim();
  String thresholdText = server.hasArg("shelly_threshold")
    ? server.arg("shelly_threshold") : "";
  thresholdText.trim();
  char* thresholdEnd = nullptr;
  float threshold = strtof(thresholdText.c_str(), &thresholdEnd);
  if (thresholdText.isEmpty() || thresholdEnd == thresholdText.c_str() ||
      *thresholdEnd != '\0' || !isfinite(threshold) ||
      threshold < MIN_SHELLY_CHARGING_THRESHOLD ||
      threshold > MAX_SHELLY_CHARGING_THRESHOLD) {
    server.send(400, "text/plain",
      "Charging threshold must be between 0.1 and 30.0 volts");
    return;
  }

  IPAddress parsedAddress;
  if (address.length() > 15 ||
      (!address.isEmpty() &&
       (!parsedAddress.fromString(address) ||
        parsedAddress == IPAddress(0, 0, 0, 0)))) {
    server.send(400, "text/plain", "Enter a valid Shelly UNI IPv4 address");
    return;
  }
  if (!address.isEmpty()) address = parsedAddress.toString();

  if (!preferences.begin("iot", false)) {
    server.send(500, "text/plain", "Could not open battery monitor settings");
    return;
  }
  bool addressSaved = preferences.putString("shelly_ip", address) > 0 &&
    preferences.getString("shelly_ip", "") == address;
  bool thresholdSaved =
    preferences.putFloat("shelly_threshold", threshold) == sizeof(float) &&
    preferences.getFloat("shelly_threshold", DEFAULT_SHELLY_CHARGING_THRESHOLD) ==
      threshold;
  preferences.end();
  if (!addressSaved || !thresholdSaved) {
    server.send(500, "text/plain", "Could not save battery monitor settings");
    return;
  }

  shellyBatteryIp = address;
  shellyChargingThreshold = threshold;
  shellyBatteryReading = ShellyBatteryReading();
  lastShellyPoll = 0;
  mqttDiscoveryPending = true;
  lastMqttDiscovery = 0;
  lastMqttPublish = 0;
  server.send(200, "text/html",
    "<p>Battery monitor settings saved.</p><p><a href='/'>Back</a></p>");
  drawRuuviRows();
}

void handleMqttConfig() {
  if (!authenticateWebConfig(server)) return;
  String host = server.arg("host");
  host.trim();
  String username = server.arg("username");
  String portText = server.arg("port");
  portText.trim();
  char* end = nullptr;
  long port = strtol(portText.c_str(), &end, 10);
  if (host.length() > 253 || username.length() > 64 ||
      portText.isEmpty() || end == portText.c_str() || *end != '\0' ||
      port < 1 || port > 65535) {
    server.send(400, "text/plain", "Invalid MQTT host, username, or port");
    return;
  }
  for (size_t i = 0; i < host.length(); i++) {
    char c = host[i];
    if (!isalnum(static_cast<unsigned char>(c)) && c != '.' && c != '-') {
      server.send(400, "text/plain", "Enter an MQTT hostname or IPv4 address");
      return;
    }
  }
  String password = mqttPassword;
  if (server.hasArg("clear_password")) password = "";
  else if (!server.arg("password").isEmpty()) password = server.arg("password");
  if (password.length() > 128) {
    server.send(400, "text/plain", "MQTT password is too long");
    return;
  }
  if (!preferences.begin("iot", false)) {
    server.send(500, "text/plain", "Could not open MQTT settings");
    return;
  }
  preferences.putString("mqtt_host", host);
  preferences.putUShort("mqtt_port", static_cast<uint16_t>(port));
  preferences.putString("mqtt_user", username);
  preferences.putString("mqtt_pass", password);
  bool saved = preferences.getString("mqtt_host") == host &&
    preferences.getUShort("mqtt_port") == port &&
    preferences.getString("mqtt_user") == username &&
    preferences.getString("mqtt_pass") == password;
  preferences.end();
  if (!saved) {
    server.send(500, "text/plain", "Could not save MQTT settings");
    return;
  }
  if (mqttClient.connected()) {
    if (!mqttClient.publish((mqttBase() + "/availability").c_str(), "offline", true)) {
      Serial.println("MQTT: failed to publish offline status");
    }
    mqttClient.disconnect();
  }
  mqttHost = host;
  mqttPort = static_cast<uint16_t>(port);
  mqttUsername = username;
  mqttPassword = password;
  lastMqttAttempt = 0;
  mqttDiscoveryPending = true;
  lastMqttDiscovery = 0;
  server.send(200, "text/html",
    "<p>MQTT settings saved.</p><p><a href='/'>Back</a></p>");
}

void handleReboot() {
  if (!authenticateWebConfig(server)) return;
  server.send(200, "text/plain", "Rebooting...");
  delay(500);
  ESP.restart();
}

static bool performFactoryReset(String& error) {
  if (!protectPrivacy.prepareForFactoryReset(error)) {
    return false;
  }

  const char* namespaces[] = {"iot", "touch", "protect"};
  for (const char* nameSpace : namespaces) {
    if (!preferences.begin(nameSpace, false)) {
      error = "Could not open " + String(nameSpace) +
        " settings; factory reset stopped";
      return false;
    }
    bool cleared = preferences.clear();
    preferences.end();
    if (!cleared) {
      error = "Could not clear " + String(nameSpace) +
        " settings; factory reset stopped";
      return false;
    }
  }

  error = "";
  return true;
}

void handleFactoryReset() {
  if (!authenticateWebConfig(server)) return;
  String error;
  if (!performFactoryReset(error)) {
    server.send(500, "text/plain", error);
    return;
  }
  server.send(200, "text/plain", "Factory reset complete. Rebooting...");
  delay(500);
  ESP.restart();
}

static void checkBootButton() {
  if (digitalRead(Config::BOOT_BUTTON_PIN) != LOW) {
    bootButtonHeld = false;
    bootButtonResetTriggered = false;
    return;
  }
  if (!bootButtonHeld) {
    bootButtonHeld = true;
    bootButtonHeldSince = millis();
  }
  if (bootButtonResetTriggered ||
      millis() - bootButtonHeldSince < Config::FACTORY_RESET_HOLD_MS) {
    return;
  }

  bootButtonResetTriggered = true;
  Serial.println("BOOT held for 5 seconds; starting factory reset");
  String error;
  if (!performFactoryReset(error)) {
    Serial.println(error.c_str());
    display.fillScreen(TFT_BLACK);
    drawDisplayText("RESET FAILED", 120, 130, PanelMono24, TFT_RED, MC_DATUM);
    drawDisplayText("See serial log", 120, 165, PanelMono16, TFT_WHITE, MC_DATUM);
    return;
  }

  display.fillScreen(TFT_BLACK);
  drawDisplayText("FACTORY RESET", 120, 130, PanelMono24, TFT_WHITE, MC_DATUM);
  drawDisplayText("Release BOOT", 120, 165, PanelMono16, TFT_LIGHTGREY, MC_DATUM);
  Serial.println("Factory reset complete; release BOOT to reboot");
  while (digitalRead(Config::BOOT_BUTTON_PIN) == LOW) delay(20);
  delay(250);
  ESP.restart();
}

void handleRuuvi() {
  if (!authenticateWebConfig(server)) return;
  String newMacs[MAX_MONITORED_RUUVI];
  String newNames[MAX_MONITORED_RUUVI];
  uint8_t newMasks[MAX_MONITORED_RUUVI] = {};
  uint8_t newAirDisplayMasks[MAX_MONITORED_RUUVI] = {};
  uint8_t newFormats[MAX_MONITORED_RUUVI] = {};
  String newSenso4sIdentifiers[MAX_SENSO4S_DEVICES];
  String newSenso4sNames[MAX_SENSO4S_DEVICES];
  int newSenso4sCount = 0;
  int newCount = 0;
  int newRegularCount = 0;

  for (int i = 0; i < 10; i++) {
    String index = String(i);
    String macKey = "mac" + index;
    if (!server.hasArg(macKey) || !server.hasArg("monitor" + index)) continue;
    if (newCount >= MAX_MONITORED_RUUVI) {
      server.send(400, "text/plain", "Monitor up to four sensors");
      return;
    }
    String mac = server.arg(macKey);
    mac.trim();
    mac.toLowerCase();
    if (mac.length() != 17) {
      server.send(400, "text/plain", "Invalid Ruuvi MAC address");
      return;
    }

    uint8_t format = server.hasArg("format" + index)
      ? (uint8_t)server.arg("format" + index).toInt()
      : 0;
    if (format != 6 && ++newRegularCount > 3) {
      server.send(400, "text/plain", "Monitor up to three Environment sensors");
      return;
    }
    uint8_t available = fieldsForFormat(format);
    uint8_t mask = 0;
    if (server.hasArg("temp" + index)) mask |= FIELD_TEMPERATURE;
    if (server.hasArg("humidity" + index)) mask |= FIELD_HUMIDITY;
    if (server.hasArg("pressure" + index)) mask |= FIELD_PRESSURE;
    if (server.hasArg("pm25" + index)) mask |= FIELD_PM25;
    if (server.hasArg("co2" + index)) mask |= FIELD_CO2;
    mask &= available;
    uint8_t airDisplayMask = 0;
    if (format == 6) {
      if (server.hasArg("airscore" + index)) airDisplayMask |= AIR_DISPLAY_SCORE;
      if (server.hasArg("voc" + index)) airDisplayMask |= AIR_DISPLAY_VOC;
      if (server.hasArg("nox" + index)) airDisplayMask |= AIR_DISPLAY_NOX;
      if (server.hasArg("abshumidity" + index)) {
        airDisplayMask |= AIR_DISPLAY_ABS_HUMIDITY;
      }
    }
    if (mask == 0 && airDisplayMask == 0) {
      server.send(400, "text/plain",
                  "Select at least one display item for each monitored sensor");
      return;
    }

    String name = server.hasArg("name" + index) ? server.arg("name" + index) : "";
    name.trim();
    if (format == 6 && isDefaultAirName(name)) {
      name = "";
    } else if (name.isEmpty()) {
      name = "Tag " + String(newCount + 1);
    }
    if (!name.isEmpty()) name = truncateUtf8(name, MAX_RUUVI_NAME_LENGTH);

    newMacs[newCount] = mac;
    newNames[newCount] = name;
    newMasks[newCount] = mask;
    newAirDisplayMasks[newCount] = airDisplayMask;
    newFormats[newCount] = format;
    newCount++;
  }

  for (int i = 0; i < MAX_SENSO4S_CANDIDATES; i++) {
    String index = String(i);
    String macKey = "senso_mac" + index;
    if (!server.hasArg(macKey) || !server.hasArg("senso_monitor" + index)) continue;
    String identifier = server.arg(macKey);
    identifier.trim();
    identifier.toUpperCase();
    if (!isValidSenso4sIdentifier(identifier)) {
      server.send(400, "text/plain", "Invalid Senso4s identifier");
      return;
    }

    bool duplicate = false;
    for (int j = 0; j < newSenso4sCount; j++) {
      if (newSenso4sIdentifiers[j] == identifier) duplicate = true;
    }
    if (duplicate) continue;
    if (newSenso4sCount >= MAX_SENSO4S_DEVICES) {
      server.send(400, "text/plain", "Monitor up to two Senso4s scales");
      return;
    }
    String nameKey = "senso_name" + index;
    String name = server.hasArg(nameKey) ? server.arg(nameKey) : "";
    name.trim();
    if (name.isEmpty()) name = "Scale " + String(newSenso4sCount + 1);
    name = truncateUtf8(name, MAX_RUUVI_NAME_LENGTH);

    newSenso4sIdentifiers[newSenso4sCount] = identifier;
    newSenso4sNames[newSenso4sCount] = name;
    newSenso4sCount++;
  }

  static String previousIdentifiers[MAX_SENSO4S_DEVICES];
  static Senso4sReading previousReadings[MAX_SENSO4S_DEVICES];
  for (int i = 0; i < MAX_SENSO4S_DEVICES; i++) {
    previousIdentifiers[i] = "";
    previousReadings[i] = Senso4sReading();
  }
  for (int i = 0; i < monitoredSenso4sCount; i++) {
    previousIdentifiers[i] = monitoredSenso4sIdentifiers[i];
    previousReadings[i] = monitoredSenso4sReadings[i];
  }

  monitoredRuuviCount = newCount;
  for (int i = 0; i < monitoredRuuviCount; i++) {
    monitoredRuuvies[i] = newMacs[i];
    monitoredRuuviNames[i] = newNames[i];
    monitoredRuuviMasks[i] = newMasks[i];
    monitoredAirDisplayMasks[i] = newAirDisplayMasks[i];
    monitoredRuuviFormats[i] = newFormats[i];
  }
  ruuviMac = monitoredRuuviCount > 0 ? monitoredRuuvies[0] : "";
  monitoredRuuviIndex = 0;
  displayPageIndex = 0;
  lastDisplayPageChange = millis();
  for (int i = 0; i < MAX_MONITORED_RUUVI; i++) ruuviReadings[i] = RuuviReading();

  monitoredSenso4sCount = newSenso4sCount;
  for (int i = 0; i < MAX_SENSO4S_DEVICES; i++) {
    monitoredSenso4sIdentifiers[i] =
      i < monitoredSenso4sCount ? newSenso4sIdentifiers[i] : "";
    monitoredSenso4sNames[i] =
      i < monitoredSenso4sCount ? newSenso4sNames[i] : "";
    monitoredSenso4sReadings[i] = Senso4sReading();
    if (i >= monitoredSenso4sCount) continue;

    int previousIndex = -1;
    for (int j = 0; j < MAX_SENSO4S_DEVICES; j++) {
      if (previousIdentifiers[j].equalsIgnoreCase(
            monitoredSenso4sIdentifiers[i])) {
        previousIndex = j;
        break;
      }
    }
    if (previousIndex >= 0) {
      monitoredSenso4sReadings[i] = previousReadings[previousIndex];
    }
    int discoveredIndex = findDiscoveredSenso4s(monitoredSenso4sIdentifiers[i]);
    if (discoveredIndex >= 0) {
      monitoredSenso4sReadings[i] = discoveredSenso4s[discoveredIndex];
    }
  }

  if (!preferences.begin("iot", false)) {
    server.send(500, "text/plain", "Could not open sensor settings for saving");
    return;
  }
  for (int i = 0; i < monitoredRuuviCount; i++) {
    preferences.putString(("mac" + String(i)).c_str(), monitoredRuuvies[i]);
    preferences.putString(("name" + String(i)).c_str(), monitoredRuuviNames[i]);
    preferences.putUChar(("mask" + String(i)).c_str(), monitoredRuuviMasks[i]);
    preferences.putUChar(("airmask" + String(i)).c_str(),
                         monitoredAirDisplayMasks[i]);
    preferences.putUChar(("format" + String(i)).c_str(), monitoredRuuviFormats[i]);
  }
  preferences.putString("ruuvi_mac", ruuviMac);
  preferences.putInt("ruuvi_count", monitoredRuuviCount);
  preferences.putInt("senso_count", monitoredSenso4sCount);
  for (int i = 0; i < monitoredSenso4sCount; i++) {
    preferences.putString(("senso_mac" + String(i)).c_str(),
                          monitoredSenso4sIdentifiers[i]);
    preferences.putString(("senso_name" + String(i)).c_str(),
                          monitoredSenso4sNames[i]);
  }
  preferences.end();
  mqttDiscoveryPending = true;
  lastMqttDiscovery = 0;
  lastMqttPublish = 0;
  server.send(200, "text/html",
    "<p>Saved " + String(monitoredRuuviCount) + " sensor(s) and " +
    String(monitoredSenso4sCount) + " Senso4s scale(s).</p>" +
    "</p><p><a href='/'>Back</a></p>");
  drawRuuviRows();
}

void handleRuuviScan() {
  if (!authenticateWebConfig(server)) return;
  if (protectPrivacy.bluetoothScanBusy()) {
    server.send(409, "application/json",
                "{\"error\":\"Classic Bluetooth scan is running\"}");
    return;
  }
  if (!refreshBleScan()) {
    server.send(503, "application/json",
                "{\"error\":\"Bluetooth is not initialized\"}");
    return;
  }
  bleScan->setActiveScan(true);
  bleScan->setInterval(100);
  bleScan->setWindow(99);
  ruuviDiscoveryScanReady = false;
  BLEScanResults* results =
    bleScan->start(RUUVI_DISCOVERY_SCAN_SECONDS, false);
  if (results == nullptr) {
    server.send(500, "application/json",
                "{\"error\":\"BLE scan did not return results\"}");
    return;
  }
  processRuuviScanResults(*results, true);
  ruuviDiscoveryScanReady = true;
  server.send(200, "application/json", "{\"scanning\":false}");
}

void handleRuuviScanStatus() {
  if (!authenticateWebConfig(server)) return;
  if (!ruuviDiscoveryScanReady) {
    server.send(409, "application/json",
                "{\"error\":\"No BLE discovery scan has completed\"}");
    return;
  }

  String json = "{\"scanning\":false,\"devices\":[";
  for (int i = 0; i < discoveredRuuviCount; i++) {
    if (i > 0) json += ",";
    json += "\"" + discoveredRuuvies[i] + "\"";
  }
  json += "],\"senso4s\":[";
  for (int i = 0; i < discoveredSenso4sCount; i++) {
    if (i > 0) json += ",";
    const Senso4sReading& reading = discoveredSenso4s[i];
    json += "{\"id\":\"" + reading.identifier +
      "\",\"gas\":" + String(reading.gasLevelPercent) +
      ",\"battery\":" +
      (reading.batteryAvailable ? String(reading.batteryPercent) : "null") +
      ",\"rssi\":" + String(reading.rssi) + "}";
  }
  json += "],\"count\":" + String(discoveredRuuviCount) +
    ",\"senso4s_count\":" + String(discoveredSenso4sCount) + "}";
  server.send(200, "application/json", json);
}

void handleStatus() {
  if (!authenticateWebConfig(server)) return;
  RuuviReading reading = monitoredRuuviCount > 0
    ? ruuviReadings[monitoredRuuviIndex % monitoredRuuviCount]
    : ruuviReadings[0];
  String sensoStatus = "[";
  for (int i = 0; i < monitoredSenso4sCount; i++) {
    if (i > 0) sensoStatus += ",";
    const Senso4sReading& senso = monitoredSenso4sReadings[i];
    sensoStatus += "{\"id\":\"" + monitoredSenso4sIdentifiers[i] +
      "\",\"gas_level\":" + String(senso.gasLevelPercent) +
      ",\"battery_percent\":" +
      (senso.batteryAvailable ? String(senso.batteryPercent) : "null") +
      ",\"needs_calibration\":" +
      String(senso.needsCalibration ? "true" : "false") +
      ",\"has_error\":" + String(senso.hasError ? "true" : "false") +
      ",\"error_code\":" +
      (senso.hasError ? String(senso.errorCode) : "null") +
      ",\"anomaly_flags\":" + String(senso.anomalyMask) +
      ",\"rssi\":" + String(senso.rssi) + "}";
  }
  sensoStatus += "]";
  server.send(200, "application/json",
    "{\"uptime_ms\":" + String(millis()) +
    ",\"heap\":" + String(ESP.getFreeHeap()) +
    ",\"wifi_connected\":" + String(WiFi.status() == WL_CONNECTED ? "true" : "false") +
    ",\"ssid\":\"" + configuredSsid +
    "\",\"ip\":\"" + (portalMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString()) +
    "\",\"rssi\":" + String(WiFi.RSSI()) +
    ",\"ruuvi_count\":" + String(monitoredRuuviCount) +
    ",\"ruuvi_valid\":" + String(reading.valid ? "true" : "false") +
    ",\"temperature\":" + String(reading.temperature, 2) +
    ",\"humidity\":" + String(reading.humidity, 2) +
    ",\"pressure\":" + String(reading.pressure) +
    ",\"pm25\":" + String(reading.pm25, 1) +
    ",\"co2\":" + String(reading.co2) +
    ",\"voc\":" + String(reading.vocIndex) +
    ",\"nox\":" + String(reading.noxIndex) +
    ",\"shelly_battery_ip\":\"" + shellyBatteryIp +
    "\",\"shelly_battery_threshold\":" +
    String(shellyChargingThreshold, 1) +
    ",\"shelly_battery_voltage\":" +
    (shellyBatteryReading.valid
      ? String(shellyBatteryReading.voltage, 2) : "null") +
    ",\"shelly_battery_valid\":" +
    String(shellyBatteryReading.valid ? "true" : "false") +
    ",\"senso4s\":" + sensoStatus +
    ",\"discovered_count\":" + String(discoveredRuuviCount) + "}");
}

void handleTouchCalibration() {
  if (!authenticateWebConfig(server)) return;
  beginTouchCalibration();
  server.send(200, "text/html",
    "<!doctype html><html><body><h1>Touchscreen calibration started</h1>"
    "<p>Touch each of the four targets shown on the LCD. The display will "
    "return to its dashboard after calibration is saved.</p>"
    "<p><a href='/'>Back to configuration</a></p></body></html>");
}

void setupWebServer() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/wifi", HTTP_POST, handleWifi);
  server.on("/battery", HTTP_POST, handleShellyBatteryConfig);
  server.on("/mqtt", HTTP_POST, handleMqttConfig);
  server.on("/system/reboot", HTTP_POST, handleReboot);
  server.on("/system/factory-reset", HTTP_POST, handleFactoryReset);
  server.on("/ruuvi", HTTP_POST, handleRuuvi);
  server.on("/ruuvi/scan", HTTP_GET, handleRuuviScan);
  server.on("/ruuvi/scan-status", HTTP_GET, handleRuuviScanStatus);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/touch/calibrate", HTTP_POST, handleTouchCalibration);
  protectPrivacy.registerRoutes(server);
  server.begin();
}

void startPortal() {
  portalMode = true;
  WiFi.mode(WIFI_AP);
  WiFi.softAP(Config::AP_SSID, Config::AP_PASSWORD);
  drawBootingAddressScreen();
  BLEDevice::init("");
  bleScan = BLEDevice::getScan();
  Serial.println("Open http://192.168.4.1");
}

void connectWifi() {
  preferences.begin("iot", true);
  configuredSsid = preferences.getString("ssid", "");
  configuredPassword = preferences.getString("password", "");
  mqttHost = preferences.getString("mqtt_host", "");
  mqttPort = preferences.getUShort("mqtt_port", 1883);
  mqttUsername = preferences.getString("mqtt_user", "");
  mqttPassword = preferences.getString("mqtt_pass", "");
  shellyBatteryIp = preferences.isKey("shelly_ip")
    ? preferences.getString("shelly_ip") : "";
  shellyChargingThreshold = preferences.isKey("shelly_threshold")
    ? preferences.getFloat("shelly_threshold",
                           DEFAULT_SHELLY_CHARGING_THRESHOLD)
    : DEFAULT_SHELLY_CHARGING_THRESHOLD;
  if (!isfinite(shellyChargingThreshold) ||
      shellyChargingThreshold < MIN_SHELLY_CHARGING_THRESHOLD ||
      shellyChargingThreshold > MAX_SHELLY_CHARGING_THRESHOLD) {
    Serial.println("Shelly charging threshold invalid; using 13.2 V");
    shellyChargingThreshold = DEFAULT_SHELLY_CHARGING_THRESHOLD;
  }
  ruuviMac = preferences.getString("ruuvi_mac", ruuviMac);
  bool hasSavedRuuviCount = preferences.isKey("ruuvi_count");
  monitoredRuuviCount = preferences.getInt("ruuvi_count", 0);
  if (monitoredRuuviCount > MAX_MONITORED_RUUVI) monitoredRuuviCount = MAX_MONITORED_RUUVI;
  if (!hasSavedRuuviCount && monitoredRuuviCount == 0 &&
      ruuviMac.length() == 17 &&
      ruuviMac != "aa:bb:cc:dd:ee:ff") {
    monitoredRuuviCount = 1;
    monitoredRuuvies[0] = ruuviMac;
  }
  int savedCount = monitoredRuuviCount;
  monitoredRuuviCount = 0;
  int regularCount = 0;
  for (int i = 0; i < savedCount; i++) {
    String index = String(i);
    String mac = preferences.getString(("mac" + index).c_str(),
                                       i == 0 ? ruuviMac : "");
    if (mac.isEmpty()) break;
    uint8_t format = preferences.getUChar(("format" + index).c_str(), 0);
    if (format != 6 && regularCount >= 3) continue;

    int target = monitoredRuuviCount++;
    monitoredRuuvies[target] = mac;
    monitoredRuuviNames[target] = preferences.getString(
      ("name" + index).c_str(), "Tag " + String(i + 1));
    monitoredRuuviNames[target] =
      truncateUtf8(monitoredRuuviNames[target], MAX_RUUVI_NAME_LENGTH);
    monitoredRuuviFormats[target] = format;
    monitoredRuuviMasks[target] = preferences.getUChar(
      ("mask" + index).c_str(), fieldsForFormat(format));
    monitoredRuuviMasks[target] &= fieldsForFormat(format);
    monitoredAirDisplayMasks[target] = format == 6
      ? preferences.getUChar(("airmask" + index).c_str(), AIR_DISPLAY_DEFAULT)
      : 0;
    monitoredAirDisplayMasks[target] &= AIR_DISPLAY_DEFAULT;
    if (format != 6) regularCount++;
  }
  ruuviMac = monitoredRuuviCount > 0 ? monitoredRuuvies[0] : "";
  int savedSenso4sCount = preferences.getInt("senso_count", 0);
  if (savedSenso4sCount > MAX_SENSO4S_DEVICES) {
    savedSenso4sCount = MAX_SENSO4S_DEVICES;
  }
  monitoredSenso4sCount = 0;
  for (int i = 0; i < savedSenso4sCount; i++) {
    String identifier = preferences.getString(
      ("senso_mac" + String(i)).c_str(), "");
    identifier.toUpperCase();
    if (!isValidSenso4sIdentifier(identifier)) continue;
    int target = monitoredSenso4sCount++;
    monitoredSenso4sIdentifiers[target] = identifier;
    monitoredSenso4sNames[target] = preferences.getString(
      ("senso_name" + String(i)).c_str(), "Scale " + String(target + 1));
    monitoredSenso4sNames[target].trim();
    if (monitoredSenso4sNames[target].isEmpty()) {
      monitoredSenso4sNames[target] = "Scale " + String(target + 1);
    }
    monitoredSenso4sNames[target] =
      truncateUtf8(monitoredSenso4sNames[target], MAX_RUUVI_NAME_LENGTH);
    monitoredSenso4sReadings[target] = Senso4sReading();
    monitoredSenso4sReadings[target].identifier = identifier;
  }
  preferences.end();

  if (configuredSsid.isEmpty()) {
    startPortal();
    return;
  }

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(Config::HOSTNAME);
  WiFi.begin(configuredSsid.c_str(), configuredPassword.c_str());

  unsigned long started = millis();
  while (WiFi.status() != WL_CONNECTED &&
         millis() - started < Config::WIFI_CONNECT_TIMEOUT_MS) {
    delay(250);
  }

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Wi-Fi connection failed; starting setup portal");
    startPortal();
  } else {
    Serial.printf("Connected: %s\n", WiFi.localIP().toString().c_str());
    drawBootingAddressScreen();
  }
}

void setup() {
  Serial.begin(Config::SERIAL_BAUD);
  pinMode(Config::BOOT_BUTTON_PIN, INPUT_PULLUP);
  digitalWrite(Config::LED_RED_PIN, HIGH);
  digitalWrite(Config::LED_GREEN_PIN, HIGH);
  digitalWrite(Config::LED_BLUE_PIN, HIGH);
  pinMode(Config::LED_RED_PIN, OUTPUT);
  pinMode(Config::LED_GREEN_PIN, OUTPUT);
  pinMode(Config::LED_BLUE_PIN, OUTPUT);
  updatePrivacyIndicator();
  pinMode(Config::BACKLIGHT_PIN, OUTPUT);
  digitalWrite(Config::BACKLIGHT_PIN, HIGH);

  display.init();
  display.setRotation(0);
  display.fillScreen(TFT_BLACK);
  display.setTextColor(TFT_WHITE, TFT_BLACK);
  drawDisplayText("Booting", 120, 150, PanelMono36, TFT_WHITE, MC_DATUM);

  SPI.begin(Config::TOUCH_CLK, Config::TOUCH_MISO, Config::TOUCH_MOSI,
            Config::TOUCHSCREEN_CS);
  touch.begin();
  touch.setRotation(0);
  loadTouchCalibration();

  connectWifi();
  setupWebServer();
  mqttAvailable = mqttClient.setBufferSize(1024);
  if (!mqttAvailable) Serial.println("MQTT: could not allocate message buffer");
  mqttClient.setCallback(mqttMessage);
  mqttClient.setSocketTimeout(2);
  if (WiFi.status() == WL_CONNECTED) {
    syncTime();
  }
  if (!portalMode) {
    BLEDevice::init("");
    bleScan = BLEDevice::getScan();
  }
  protectPrivacy.begin();
  drawLiveStatus();
  if (portalMode || WiFi.status() == WL_CONNECTED) {
    bootAddressUntil = millis() + BOOT_ADDRESS_DISPLAY_MS;
    lastDisplayPageChange = bootAddressUntil;
    drawBootingAddressScreen();
  }
}

void loop() {
  checkBootButton();

  bool touched = touch.touched();
  if (!touched) {
    touchWasDown = false;
    touchEventHandled = false;
  } else {
    if (!touchWasDown) {
      touchWasDown = true;
      touchPressStartedAt = millis();
      touchEventHandled = bootAddressUntil != 0;
    }
    if (!touchEventHandled && bootAddressUntil == 0 &&
        millis() - touchPressStartedAt >= 20) {
      TS_Point point = stableTouchPoint();
      if (point.z > 20) {
        handleTouchPoint(point);
        touchEventHandled = true;
      }
    }
  }

  if (bootAddressUntil != 0 && millis() >= bootAddressUntil) {
    bootAddressUntil = 0;
    lastDisplayPageChange = millis();
    drawRuuviRows();
  }

  server.handleClient();
  pollShellyBattery();
  if (mqttAvailable) mqttLoop();

  if (WiFi.status() == WL_CONNECTED &&
      millis() - lastTimeSync >= Config::TIME_SYNC_MS) {
    syncTime();
  }

  bool bleMonitoringConfigured =
    monitoredRuuviCount > 0 || monitoredSenso4sCount > 0;
  if (!portalMode && !protectPrivacy.bluetoothScanBusy() &&
      (protectPrivacy.shouldScanBle() ||
       (bleMonitoringConfigured &&
        (millis() - lastRuuviScan >= Config::RUUVI_SCAN_MS ||
         lastRuuviScan == 0)))) {
    scanRuuvi(false);
    drawRuuviRows();
  }
  protectPrivacy.loop();
  refreshProtectCameraStatuses();
  updatePrivacyIndicator();
  if (!portalMode && !touchCalibrationActive && bootAddressUntil == 0 &&
      displayPageCount() > 1 &&
      millis() - lastDisplayPageChange >= Config::DISPLAY_PAGE_MS) {
    advanceDisplayPage();
  }

  if (!portalMode && bootAddressUntil == 0 &&
      millis() - lastClockCheck >= 1000) {
    lastClockCheck = millis();
    int clockPage = clockPageIndex();
    if (displayPageIndex == clockPage) {
      drawTimeValue();
      drawDateValue();
      drawClockBottom();
    }
  }

  delay(10);
}
