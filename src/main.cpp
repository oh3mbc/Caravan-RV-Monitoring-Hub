#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <time.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <math.h>

#include "config.h"
#include "display_fonts.h"
#include "protect_privacy.h"

TFT_eSPI display;
XPT2046_Touchscreen touch(Config::TOUCH_CS, Config::TOUCH_IRQ);
WebServer server(80);
Preferences preferences;
ProtectPrivacy protectPrivacy;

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
constexpr uint32_t RUUVI_DISCOVERY_SCAN_SECONDS = 5;
constexpr int MAX_SENSO4S_DEVICES = 2;
constexpr int MAX_DISCOVERED_SENSO4S = 20;
constexpr int MAX_SENSO4S_CANDIDATES =
  MAX_DISCOVERED_SENSO4S + MAX_SENSO4S_DEVICES;
constexpr int MAX_DISCOVERED_BLE_DEVICES = 32;
constexpr int MAX_PROTECT_CAMERAS = 8;
constexpr int PROTECT_CAMERAS_PER_PAGE = 4;
constexpr size_t MAX_RUUVI_NAME_LENGTH = 7;
unsigned long lastRuuviScan = 0;
unsigned long lastTimeSync = 0;
unsigned long lastClockCheck = 0;
unsigned long lastDisplayPageChange = 0;
int displayPageIndex = 0;
String renderedTime;
String renderedDate;
String renderedWeekday;
String renderedWifiStatus;
String configuredSsid;
String configuredPassword;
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
int protectStatusIndex = 0;
int protectStatusCameraCount = -1;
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
  uint8_t format = 0;
  bool batteryAvailable = false;
  bool valid = false;
};
RuuviReading ruuviReadings[MAX_MONITORED_RUUVI];

struct Senso4sReading {
  String identifier;
  uint8_t gasLevelPercent = 0;
  uint8_t batteryPercent = 0;
  int rssi = 0;
  bool batteryAvailable = false;
  bool valid = false;
};
Senso4sReading monitoredSenso4sReadings[MAX_SENSO4S_DEVICES];
Senso4sReading discoveredSenso4s[MAX_DISCOVERED_SENSO4S];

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
  return format == 6 ? AIR_FIELDS : CORE_FIELDS;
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
  if (monitoredRuuviFormats[index] == 6 && isDefaultAirName(name)) {
    return "Ruuvi Air";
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
  if (insideIndex < 0) {
    return countRegularRuuvies() > 0 ? 1 : 0;
  }
  return 1 + (countRegularRuuvies() > 0 ? 1 : 0);
}

static int sensorPageCount() {
  return ruuviSensorPageCount() + (heardMonitoredSenso4sCount() > 0 ? 1 : 0);
}

static bool hasControlledCameras() {
  return protectPrivacy.controlledCameraCount() > 0;
}

static int protectPageCount() {
  int cameraCount = protectPrivacy.controlledCameraCount();
  if (cameraCount > MAX_PROTECT_CAMERAS) cameraCount = MAX_PROTECT_CAMERAS;
  return (cameraCount + PROTECT_CAMERAS_PER_PAGE - 1) /
    PROTECT_CAMERAS_PER_PAGE;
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

static uint8_t primaryFieldFor(const RuuviReading& reading, uint8_t mask) {
  if (!reading.valid) return 0;
  if (mask & FIELD_TEMPERATURE) return FIELD_TEMPERATURE;
  if (mask & FIELD_HUMIDITY) return FIELD_HUMIDITY;
  if ((mask & FIELD_PRESSURE) && reading.pressure != 0) return FIELD_PRESSURE;
  if ((mask & FIELD_PM25) && reading.pm25 >= 0) return FIELD_PM25;
  if ((mask & FIELD_CO2) && reading.co2 != 0xffff) return FIELD_CO2;
  return 0;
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

static const char* measurementName(uint8_t field) {
  switch (field) {
    case FIELD_TEMPERATURE: return "Temperature";
    case FIELD_HUMIDITY: return "Humidity";
    case FIELD_PRESSURE: return "Pressure";
    case FIELD_PM25: return "PM2.5";
    case FIELD_CO2: return "CO2";
    default: return "Unknown";
  }
}

static uint16_t primaryColorFor(const RuuviReading& reading, uint8_t field) {
  if (!reading.valid || field == 0) return TFT_YELLOW;
  return field == FIELD_TEMPERATURE ? TFT_GREEN : TFT_YELLOW;
}

static void drawRuuviRows();
static void drawProtectPage();
static void drawTouchCalibrationPage();
static void drawSetupPortalPage();
static void drawBootingAddressScreen();
static void refreshProtectCameraStatuses();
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
  drawDisplayText(currentTime, 120, 53, ClockMono72, TFT_WHITE, MC_DATUM);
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
  drawTimeValue();
  drawDateValue();
  drawClockBottom();
}

static int secondaryFieldsFor(const RuuviReading& reading, uint8_t mask,
                              uint8_t primaryField, uint8_t* secondaryFields) {
  if (!reading.valid) return 0;
  const uint8_t fields[] = {
    FIELD_TEMPERATURE, FIELD_HUMIDITY, FIELD_PRESSURE, FIELD_PM25, FIELD_CO2
  };
  int count = 0;
  for (uint8_t field : fields) {
    if (!(mask & field) || field == primaryField ||
        !measurementAvailable(field, reading)) continue;
    secondaryFields[count++] = field;
  }
  return count;
}

static String joinedMeasurements(const RuuviReading& reading,
                                 const uint8_t* fields, int start, int end) {
  String text;
  for (int i = start; i < end; i++) {
    if (!text.isEmpty()) text += "   ";
    text += measurementText(fields[i], reading);
  }
  return text;
}

static void drawSensorSegment(int index, int centerY) {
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

  drawDisplayText(ruuviDisplayName(index), 120, centerY - 38,
                  PanelMono20, TFT_WHITE, MC_DATUM);
  if (reading.batteryAvailable) {
    drawDisplayText(String(reading.batteryVoltageMv / 1000.0f, 2) + "V",
                    224, centerY - 38, PanelMono16,
                    display.color565(64, 144, 255), MR_DATUM);
  }
  if (fieldCount == 0) {
    drawDisplayText("WAIT", 224, centerY, PanelMono24, TFT_YELLOW, MR_DATUM);
    return;
  }

  for (int i = 0; i < fieldCount; i++) {
    uint8_t field = visibleFields[i];
    int y = centerY - 14 + i * 27;
    drawDisplayText(measurementName(field), 16, y, PanelMono16,
                    TFT_LIGHTGREY, ML_DATUM);
    drawDisplayText(measurementText(field, reading), 224, y, PanelMono24,
                    field == FIELD_TEMPERATURE ? TFT_GREEN : TFT_YELLOW, MR_DATUM);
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
                              const char* label, const String& value,
                              uint16_t valueColor, const uint8_t* valueFont) {
  int y = firstY + row * rowHeight;
  drawDisplayText(label, 12, y, PanelMono16, TFT_LIGHTGREY, ML_DATUM);
  drawDisplayText(value, 228, y, valueFont, valueColor, MR_DATUM);
  display.drawFastHLine(8, y + rowHeight / 2, 224,
                        display.color565(35, 44, 45));
}

static void drawAirQualityScore(int score) {
  const uint32_t arcStart = 45;
  const uint32_t arcEnd = 315;
  const uint16_t trackColor = display.color565(35, 44, 45);
  uint16_t scoreColor = score >= 0
    ? indoorAirQualityColor(score)
    : TFT_YELLOW;

  display.drawSmoothArc(120, 88, 30, 24, arcStart, arcEnd,
                        trackColor, TFT_BLACK, true);
  if (score >= 0) {
    uint32_t filledEnd = arcStart + ((uint32_t)score * 270) / 100;
    for (int i = 0; i < score; i++) {
      uint32_t segmentStart = arcStart + ((uint32_t)i * 270) / 100;
      uint32_t segmentEnd = arcStart + ((uint32_t)(i + 1) * 270) / 100;
      if (i + 1 < score) segmentEnd++;
      if (segmentEnd > filledEnd) segmentEnd = filledEnd;
      int colorScore = i * 100 / 99;
      display.drawSmoothArc(120, 88, 30, 24, segmentStart, segmentEnd,
                            indoorAirQualityColor(colorScore), TFT_BLACK, true);
    }
  }

  String scoreText = score >= 0 ? String(score) : "N/A";
  drawDisplayText(scoreText, 120, 86, PanelMono20, scoreColor, MC_DATUM);
  const char* grade = score >= 90 ? "Excellent"
    : score >= 80 ? "Good"
    : score >= 50 ? "Moderate"
    : score >= 10 ? "Poor"
    : score >= 0 ? "Very Poor"
    : "Score N/A";
  drawDisplayText(grade, 120, 126, PanelMono16, scoreColor, MC_DATUM);
}

static void drawInsidePanel(int airIndex) {
  const RuuviReading& reading = ruuviReadings[airIndex];
  uint8_t airDisplayMask = monitoredAirDisplayMasks[airIndex];
  bool showScore = (airDisplayMask & AIR_DISPLAY_SCORE) != 0;
  drawDisplayText("Air quality", 120, 15, PanelMono24, TFT_WHITE, MC_DATUM);
  drawDisplayText(ruuviDisplayName(airIndex), 120, 37, PanelMono16,
                  display.color565(90, 205, 190), MC_DATUM);
  if (showScore) drawAirQualityScore(indoorAirQualityScore(reading));

  float absHumidity = absoluteHumidity(reading);
  String absoluteHumidityText = absHumidity >= 0
    ? String(absHumidity, 0) + " g/m³"
    : "--";
  const uint8_t fields[] = {
    FIELD_TEMPERATURE, FIELD_HUMIDITY, FIELD_PRESSURE, FIELD_PM25, FIELD_CO2
  };
  int rowCount = 0;
  for (uint8_t field : fields) {
    if (monitoredRuuviMasks[airIndex] & field) rowCount++;
  }
  if (airDisplayMask & AIR_DISPLAY_VOC) rowCount++;
  if (airDisplayMask & AIR_DISPLAY_NOX) rowCount++;
  if (airDisplayMask & AIR_DISPLAY_ABS_HUMIDITY) rowCount++;

  int firstListY = showScore ? 148 : 80;
  int lastListY = 288;
  int firstY = rowCount > 1
    ? firstListY
    : (firstListY + lastListY) / 2;
  int rowHeight = rowCount > 1
    ? (lastListY - firstListY) / (rowCount - 1)
    : 32;
  if (rowHeight > 32) rowHeight = 32;
  const uint8_t* valueFont = rowHeight >= 27 ? PanelMono24 : PanelMono20;
  int row = 0;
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
    drawAirReadingRow(row++, firstY, rowHeight,
                      measurementName(field), value,
                      field == FIELD_TEMPERATURE ? TFT_GREEN : TFT_YELLOW,
                      valueFont);
  }
  if (airDisplayMask & AIR_DISPLAY_VOC) {
    String value = reading.vocIndex != 0xffff
      ? String(reading.vocIndex)
      : "--";
    drawAirReadingRow(row++, firstY, rowHeight, "VOC index", value,
                      TFT_WHITE, valueFont);
  }
  if (airDisplayMask & AIR_DISPLAY_NOX) {
    String value = reading.noxIndex != 0xffff
      ? String(reading.noxIndex)
      : "--";
    drawAirReadingRow(row++, firstY, rowHeight, "NOx index", value,
                      TFT_WHITE, valueFont);
  }
  if (airDisplayMask & AIR_DISPLAY_ABS_HUMIDITY) {
    drawAirReadingRow(row, firstY, rowHeight, "Abs. humidity",
                      absoluteHumidityText, TFT_WHITE, valueFont);
  }
}

static void drawSenso4sPage() {
  int displayedCount = heardMonitoredSenso4sCount();
  int row = 0;
  for (int i = 0; i < monitoredSenso4sCount; i++) {
    const Senso4sReading& reading = monitoredSenso4sReadings[i];
    if (!reading.valid) continue;

    int centerY = displayedCount == 1 ? 160 : 80 + row * 160;
    drawDisplayText(monitoredSenso4sNames[i],
                    120, centerY - 38, PanelMono20, TFT_WHITE, MC_DATUM);
    drawDisplayText(String(reading.gasLevelPercent) + "%",
                    120, centerY + 2, PanelMono36, TFT_GREEN, MC_DATUM);
    if (reading.batteryAvailable) {
      drawDisplayText("Battery " + String(reading.batteryPercent) + "%",
                      120, centerY + 44, PanelMono16,
                      display.color565(64, 144, 255), MC_DATUM);
    }
    row++;
  }
}

static void drawProtectPage() {
  display.fillScreen(TFT_BLACK);
  drawDisplayText("PROTECT", 120, 18, PanelMono24, TFT_WHITE, MC_DATUM);
  drawDisplayText(protectPrivacy.controlModeLabel(), 120, 43,
                  PanelMono16, TFT_YELLOW, MC_DATUM);
  display.drawFastHLine(8, 56, 224, TFT_DARKGREY);

  int cameraCount = protectPrivacy.controlledCameraCount();
  if (cameraCount > MAX_PROTECT_CAMERAS) cameraCount = MAX_PROTECT_CAMERAS;
  int pageCount = protectPageCount();
  int cameraPage = displayPageIndex - protectPageIndex();
  if (cameraPage < 0 || cameraPage >= pageCount) cameraPage = 0;
  int firstCamera = cameraPage * PROTECT_CAMERAS_PER_PAGE;
  if (cameraCount == 0) {
    drawDisplayText("No cameras selected", 120, 105,
                    PanelMono16, TFT_LIGHTGREY, MC_DATUM);
  } else if (pageCount > 1) {
    drawDisplayText("Tap list for more", 120, 63,
                    PanelMono16, TFT_CYAN, MC_DATUM);
  }
  int visibleCount = cameraCount - firstCamera;
  if (visibleCount > PROTECT_CAMERAS_PER_PAGE) {
    visibleCount = PROTECT_CAMERAS_PER_PAGE;
  }
  for (int row = 0; row < visibleCount; row++) {
    int i = firstCamera + row;
    String name = protectCameraNames[i].isEmpty()
      ? protectPrivacy.controlledCameraId(i)
      : protectCameraNames[i];
    if (name.isEmpty()) name = "Camera";
    name = truncateUtf8(name, 17);

    String state = "WAITING";
    uint16_t stateColor = TFT_YELLOW;
    if (protectCameraStatuses[i].startsWith("Privacy on")) {
      state = "PRIVACY ON";
      stateColor = display.color565(80, 220, 110);
    } else if (protectCameraStatuses[i].startsWith("Privacy off")) {
      state = "PRIVACY OFF";
      stateColor = display.color565(64, 144, 255);
    } else if (protectCameraStatuses[i].startsWith("Mixed state")) {
      state = "MIXED STATE";
      stateColor = TFT_ORANGE;
    } else if (protectCameraStatuses[i].startsWith("Status unavailable") ||
               protectCameraStatuses[i].startsWith("Status incomplete")) {
      state = "UNAVAILABLE";
      stateColor = TFT_RED;
    }

    int rowY = 78 + row * 37;
    drawDisplayText(name, 120, rowY, PanelMono16, TFT_WHITE, MC_DATUM);
    drawDisplayText(state, 120, rowY + 18,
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
  if (heardMonitoredSenso4sCount() > 0 && displayPageIndex == ruuviPageCount) {
    drawSenso4sPage();
    return;
  }

  if (displayPageIndex == 0) {
    if (insideIndex >= 0) {
      drawInsidePanel(insideIndex);
    } else {
      int row = 0;
      for (int i = 0; i < monitoredRuuviCount; i++) {
        if (monitoredRuuviFormats[i] == 6) continue;
        int sectionCenter = ((row * 2 + 1) * 320) / 6;
        drawSensorSegment(i, sectionCenter);
        row++;
      }
    }
    return;
  }

  int row = 0;
  for (int i = 0; i < monitoredRuuviCount; i++) {
    if (i == insideIndex || monitoredRuuviFormats[i] == 6) continue;
    int sectionCenter = ((row * 2 + 1) * 320) / 6;
    drawSensorSegment(i, sectionCenter);
    row++;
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
      String error;
      bool success = protectPrivacy.setManualPrivacy(true, error);
      protectActionMessage = success ? "Privacy forced on" :
        (error.indexOf("will retry") >= 0 ? "ON pending; retrying" : "Privacy ON failed");
      if (success) {
        for (int i = 0; i < protectPrivacy.controlledCameraCount(); i++) {
          protectCameraStatuses[i] = "Privacy on; microphone muted";
        }
      }
      if (!success) Serial.println(("Protect LCD: " + error).c_str());
    } else if (y >= 232 && y < 288 && x < 160) {
      pressedProtectButton = 1;
      protectActionMessage = "Applying privacy OFF";
      drawProtectPage();
      String error;
      bool success = protectPrivacy.setManualPrivacy(false, error);
      protectActionMessage = success ? "Privacy forced off" :
        (error.indexOf("will retry") >= 0 ? "OFF pending; retrying" : "Privacy OFF failed");
      if (success) {
        for (int i = 0; i < protectPrivacy.controlledCameraCount(); i++) {
          protectCameraStatuses[i] = "Status pending";
        }
      }
      if (!success) Serial.println(("Protect LCD: " + error).c_str());
    } else if (y >= 232 && y < 288) {
      pressedProtectButton = 2;
      protectActionMessage = "Returning to automatic";
      drawProtectPage();
      String error;
      bool success = protectPrivacy.setAutomaticMode(error);
      protectActionMessage = success ? "Automatic mode selected" : "AUTO failed";
      if (success) {
        for (int i = 0; i < protectPrivacy.controlledCameraCount(); i++) {
          protectCameraStatuses[i] = "Status pending";
        }
      }
      if (!success) Serial.println(("Protect LCD: " + error).c_str());
    } else if (protectPageCount() > 1 && y < 232) {
      int nextPage = displayPageIndex + 1;
      if (nextPage >= clockPageIndex()) nextPage = protectPageIndex();
      displayPageIndex = nextPage;
      lastDisplayPageChange = millis();
      drawProtectPage();
      return;
    } else {
      advanceDisplayPage();
      return;
    }

    pressedProtectButton = -1;
    protectStatusIndex = 0;
    nextProtectStatusUpdate = millis() + 5000;
    lastDisplayPageChange = millis();
    drawProtectPage();
    return;
  }
  advanceDisplayPage();
}

static void refreshProtectCameraStatuses() {
  if (portalMode || touchCalibrationActive || bootAddressUntil != 0) return;

  int cameraCount = protectPrivacy.controlledCameraCount();
  if (protectStatusCameraCount != cameraCount) {
    protectStatusCameraCount = cameraCount;
    protectStatusIndex = 0;
    nextProtectStatusUpdate = 0;
    for (int i = 0; i < MAX_PROTECT_CAMERAS; i++) {
      protectCameraNames[i] = "";
      protectCameraStatuses[i] = "";
    }
    if (displayPageIndex >= displayPageCount()) displayPageIndex = 0;
    drawRuuviRows();
  }
  if (cameraCount == 0 ||
      displayPageIndex < protectPageIndex() ||
      displayPageIndex >= clockPageIndex()) return;

  unsigned long now = millis();
  if (static_cast<int32_t>(now - nextProtectStatusUpdate) < 0) return;
  if (protectStatusIndex >= cameraCount) {
    protectStatusIndex = 0;
    nextProtectStatusUpdate = now + 30000;
    return;
  }

  String name;
  String status;
  protectPrivacy.getCameraStatus(protectStatusIndex, name, status);
  protectCameraNames[protectStatusIndex] = name;
  protectCameraStatuses[protectStatusIndex] = status;
  protectStatusIndex++;
  unsigned long refreshedAt = millis();
  nextProtectStatusUpdate = refreshedAt + 5000;
  if (protectStatusIndex >= cameraCount) {
    protectStatusIndex = 0;
    nextProtectStatusUpdate = refreshedAt + 30000;
  }
  drawProtectPage();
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

  String data = device.getManufacturerData();
  if (data.length() < 4 || (uint8_t)data[0] != 0x99 || (uint8_t)data[1] != 0x04) return;
  uint8_t format = (uint8_t)data[2];
  if (format != 3 && format != 5 && format != 6) return;
  reading.format = format;
  reading.batteryAvailable = false;
  monitoredRuuviFormats[readingIndex] = format;

  if (format == 6 && data.length() >= 22) {
    int16_t rawTemperature = ((uint8_t)data[3] << 8) | (uint8_t)data[4];
    uint16_t rawHumidity = ((uint8_t)data[5] << 8) | (uint8_t)data[6];
    uint16_t rawPressure = ((uint8_t)data[7] << 8) | (uint8_t)data[8];
    uint16_t rawPm25 = ((uint8_t)data[9] << 8) | (uint8_t)data[10];
    uint16_t rawCo2 = ((uint8_t)data[11] << 8) | (uint8_t)data[12];
    uint8_t flags = (uint8_t)data[18];
    uint16_t rawVoc = ((uint8_t)data[13] << 1) | ((flags >> 6) & 0x01);
    uint16_t rawNox = ((uint8_t)data[14] << 1) | ((flags >> 7) & 0x01);
    if (rawTemperature != 0x8000) reading.temperature = rawTemperature * 0.005f;
    if (rawHumidity != 0xffff) reading.humidity = rawHumidity * 0.0025f;
    if (rawPressure != 0xffff) reading.pressure = rawPressure + 50000;
    reading.pm25 = rawPm25 == 0xffff ? -1 : rawPm25 * 0.1f;
    reading.co2 = rawCo2;
    reading.vocIndex = rawVoc == 0x01ff ? 0xffff : rawVoc;
    reading.noxIndex = rawNox == 0x01ff ? 0xffff : rawNox;
    reading.valid = true;
  } else if (format == 5 && data.length() >= 18) {
    int16_t rawTemperature = ((uint8_t)data[3] << 8) | (uint8_t)data[4];
    uint16_t rawHumidity = ((uint8_t)data[5] << 8) | (uint8_t)data[6];
    uint16_t rawPressure = ((uint8_t)data[7] << 8) | (uint8_t)data[8];
    if (rawTemperature != 0x8000) reading.temperature = rawTemperature * 0.005f;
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
  } else if (format == 3 && data.length() >= 14) {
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
  }
}

static void decodeSenso4s(BLEAdvertisedDevice& device, bool discoveryOnly) {
  if (!device.haveManufacturerData()) return;

  String data = device.getManufacturerData();
  if (data.length() < 14 || (uint8_t)data[0] != 0xcc ||
      (uint8_t)data[1] != 0x09) return;

  uint8_t model = (uint8_t)data[2] >> 4;
  uint8_t gasLevel = (uint8_t)data[3];
  uint8_t battery = (uint8_t)data[6];
  if (model > 8 || gasLevel > 100) return;

  String identifier;
  for (int i = 8; i < 14; i++) {
    if (i > 8) identifier += ":";
    char byteText[3];
    snprintf(byteText, sizeof(byteText), "%02X", (uint8_t)data[i]);
    identifier += byteText;
  }

  Senso4sReading reading;
  reading.identifier = identifier;
  reading.gasLevelPercent = gasLevel;
  reading.batteryPercent = battery;
  reading.batteryAvailable = battery <= 100;
  reading.rssi = device.getRSSI();
  reading.valid = true;

  if (discoveryOnly) {
    int discoveredIndex = findDiscoveredSenso4s(identifier);
    if (discoveredIndex < 0 && discoveredSenso4sCount < MAX_DISCOVERED_SENSO4S) {
      discoveredIndex = discoveredSenso4sCount++;
    }
    if (discoveredIndex >= 0) discoveredSenso4s[discoveredIndex] = reading;
  }

  int monitoredIndex = findMonitoredSenso4s(identifier);
  if (monitoredIndex >= 0) monitoredSenso4sReadings[monitoredIndex] = reading;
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
    if (discoveryOnly && device.haveManufacturerData() && discoveredRuuviCount < 10) {
      String data = device.getManufacturerData();
      if (data.length() >= 3 && (uint8_t)data[0] == 0x99 && (uint8_t)data[1] == 0x04) {
        uint8_t format = (uint8_t)data[2];
        if (format != 3 && format != 5 && format != 6) continue;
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
    if (!discoveryOnly) decodeRuuvi(device);
  }
  bleScan->clearResults();
  protectPrivacy.bleScanComplete();
  if (!discoveryOnly) lastRuuviScan = millis();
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
  processRuuviScanResults(*results, discoveryOnly);
}

void handleRoot() {
  if (!authenticateWebConfig(server)) return;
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
    String ruuviCandidateHtml = "<fieldset><legend>" + mac + " (format " + String(format) + ")</legend>"
      "<input type='hidden' name='mac" + index + "' value='" + mac + "'>"
      "<input type='hidden' name='format" + index + "' value='" + String(format) + "'>"
      "<label><input type='checkbox' name='monitor" + index + "' value='1'" +
      (selected ? " checked" : "") + "> Monitor</label><br>"
      "<label>Name <input name='name" + index + "' maxlength='" +
      String(MAX_RUUVI_NAME_LENGTH) + "' value='" +
      escapeHtml(name) + "'" + (format == 6 ? " placeholder='Ruuvi Air'" : "") +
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
  if (selectedRuuviList.isEmpty()) selectedRuuviList = "<p>No Ruuvi sensors selected.</p>";
  if (newRuuviCandidateCount == 0) {
    nearbyRuuviList = "<p>No new Ruuvi devices found. Scan to discover nearby devices.</p>";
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
    String senso4sCandidateHtml = "<fieldset><legend>Senso4s cylinder " +
      identifier.substring(12) + "</legend>"
      "<input type='hidden' name='senso_mac" + index + "' value='" +
      identifier + "'>"
      "<label><input type='checkbox' name='senso_monitor" + index +
      "' value='1'" + (selected ? " checked" : "") + "> Monitor</label><br>"
      "<label>Name <input name='senso_name" + index + "' maxlength='" +
      String(MAX_RUUVI_NAME_LENGTH) + "' value='" + escapeHtml(name) +
      "'></label><br>"
      "<span>Gas: " + String(candidate.gasLevelPercent) +
      "%, battery: " +
      (candidate.batteryAvailable ? String(candidate.batteryPercent) + "%" : "not available") +
      ", signal: " + String(candidate.rssi) + " dBm</span></fieldset>";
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

  String currentSsid = WiFi.status() == WL_CONNECTED ? WiFi.SSID() : configuredSsid;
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
    "<h3>Ruuvi sensors</h3>"
    "<p>Choose up to four devices (maximum three regular tags), names, and measurements. Expand nearby devices to add sensors.</p>")));
  server.sendContent(ruuviList);
  server.sendContent(String(F(
    "<h3>Senso4s scales</h3>"
    "<p>Select up to two scales and assign each a name. Expand nearby scales to add them; signal strength helps identify nearby units.</p>")));
  server.sendContent(senso4sList);
  server.sendContent(String(F("<button type='submit'>Save sensor settings</button></form>")));
  server.sendContent(protectHtml);
  server.sendContent(String(F(
    "<form action='/touch/calibrate' method='post'>"
    "<h3>LCD touchscreen</h3>"
    "<p>Start calibration here, then touch the four targets shown on the LCD.</p>"
    "<button type='submit'>Calibrate touchscreen</button></form>"
    "<h2>Wi-Fi setup</h2>"
    "<form action='/wifi' method='post'>"
    "<p>Leave fields blank to keep the saved credentials.</p>"
    "<label>SSID<br><input name='ssid' value='")));
  server.sendContent(escapeHtml(currentSsid));
  server.sendContent(String(F(
    "' placeholder='SSID'></label><br>"
    "<label>Password<br><input name='password' type='password' placeholder='Use saved password'></label><br>"
    "<label><input name='clear_password' type='checkbox' value='1'> Use an open network</label><br><br>"
    "<button type='submit'>Save WiFi settings</button></form>"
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
      server.send(400, "text/plain", "Monitor up to four Ruuvi sensors");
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
      server.send(400, "text/plain", "Monitor up to three regular RuuviTags");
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

  String previousSenso4sIdentifiers[MAX_SENSO4S_DEVICES];
  Senso4sReading previousSenso4sReadings[MAX_SENSO4S_DEVICES];
  for (int i = 0; i < monitoredSenso4sCount; i++) {
    previousSenso4sIdentifiers[i] = monitoredSenso4sIdentifiers[i];
    previousSenso4sReadings[i] = monitoredSenso4sReadings[i];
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

    int discoveredIndex = findDiscoveredSenso4s(monitoredSenso4sIdentifiers[i]);
    if (discoveredIndex >= 0) {
      monitoredSenso4sReadings[i] = discoveredSenso4s[discoveredIndex];
      continue;
    }
    for (int j = 0; j < MAX_SENSO4S_DEVICES; j++) {
      if (previousSenso4sIdentifiers[j].equalsIgnoreCase(
            monitoredSenso4sIdentifiers[i])) {
        monitoredSenso4sReadings[i] = previousSenso4sReadings[j];
        break;
      }
    }
  }

  preferences.begin("iot", false);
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
  server.send(200, "text/html",
    "<p>Saved " + String(monitoredRuuviCount) + " Ruuvi sensor(s) and " +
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
    server.send(502, "application/json",
                "{\"error\":\"BLE scan returned no results\"}");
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
  pinMode(Config::BACKLIGHT_PIN, OUTPUT);
  digitalWrite(Config::BACKLIGHT_PIN, HIGH);

  display.init();
  display.setRotation(0);
  display.fillScreen(TFT_BLACK);
  display.setTextColor(TFT_WHITE, TFT_BLACK);
  drawDisplayText("Booting", 120, 150, PanelMono36, TFT_WHITE, MC_DATUM);

  SPI.begin(Config::TOUCH_CLK, Config::TOUCH_MISO, Config::TOUCH_MOSI, Config::TOUCH_CS);
  touch.begin();
  touch.setRotation(0);
  loadTouchCalibration();

  connectWifi();
  setupWebServer();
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
