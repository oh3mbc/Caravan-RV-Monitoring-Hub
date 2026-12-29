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
#include <nvs.h>
#include <math.h>
#include <stdlib.h>

#include "config.h"
#include "air_readings.h"
#include "battery_voltage.h"
#include "display_fonts.h"
#include "lcd_layout.h"
#include "lcd_selection.h"
#include "privacy_indicator.h"
#include "protect_privacy.h"
#include "senso4s_slots.h"
#include "web_response.h"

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
constexpr char SHELLY_THRESHOLD_KEY[] = "shelly_thresh";
static_assert(sizeof(SHELLY_THRESHOLD_KEY) <= NVS_KEY_NAME_MAX_SIZE,
              "Shelly threshold NVS key is too long");
constexpr float MIN_SHELLY_CHARGING_THRESHOLD = 0.1f;
constexpr float MAX_SHELLY_CHARGING_THRESHOLD = 30.0f;
constexpr uint32_t RUUVI_DISCOVERY_SCAN_SECONDS = 5;
constexpr int MAX_SENSO4S_DEVICES = SENSO4S_SLOT_COUNT;
constexpr int MAX_DISCOVERED_SENSO4S = 20;
constexpr uint8_t SENSO4S_BASIC_MODEL_NIBBLE = 8;
constexpr int MAX_SENSO4S_CANDIDATES =
  MAX_DISCOVERED_SENSO4S + MAX_SENSO4S_DEVICES;
constexpr int MAX_DISCOVERED_BLE_DEVICES = 32;
constexpr int MAX_PROTECT_CAMERAS = 8;
constexpr int MAX_LCD_DEVICES = LCD_DEVICE_LIMIT;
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
String lcdEnvironmentIds[MAX_LCD_DEVICES];
String lcdCameraIds[MAX_LCD_DEVICES];
bool lcdEnvironmentConfigured = false;
bool lcdCameraConfigured = false;
int portalDisplayPage = 0;
bool portalSinglePage = false;
String configRuuvies[10];
uint8_t configRuuviFormats[10] = {};
int configRuuviCount = 0;
String monitoredSenso4sIdentifiers[MAX_SENSO4S_DEVICES];
String monitoredSenso4sNames[MAX_SENSO4S_DEVICES];
uint8_t monitoredSenso4sSlots[MAX_SENSO4S_DEVICES] = {};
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
bool protectStatusRefreshPending = false;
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

constexpr uint8_t BTHOME_FORMAT = 7;
constexpr uint8_t BTHOME_FIELDS = FIELD_TEMPERATURE | FIELD_HUMIDITY;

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

static int findMonitoredRuuvi(const String& mac) {
  for (int i = 0; i < monitoredRuuviCount; i++) {
    if (monitoredRuuvies[i] == mac) return i;
  }
  return -1;
}

static void buildRuuviCandidates() {
  configRuuviCount = 0;
  for (int i = 0; i < monitoredRuuviCount && configRuuviCount < 10; i++) {
    configRuuvies[configRuuviCount] = monitoredRuuvies[i];
    configRuuviFormats[configRuuviCount++] = monitoredRuuviFormats[i];
  }
  for (int i = 0; i < discoveredRuuviCount && configRuuviCount < 10; i++) {
    bool found = false;
    for (int j = 0; j < configRuuviCount; j++) {
      if (configRuuvies[j] == discoveredRuuvies[i]) found = true;
    }
    if (!found) {
      configRuuvies[configRuuviCount] = discoveredRuuvies[i];
      configRuuviFormats[configRuuviCount++] = discoveredRuuviFormats[i];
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

static String ruuviDisplayName(int index) {
  if (monitoredRuuviFormats[index] == 6) return "Air quality";
  String name = monitoredRuuviNames[index];
  return name.isEmpty() ? "Tag " + String(index + 1) : name;
}

static bool lcdEnvironmentSelected(int index) {
  if (monitoredRuuviFormats[index] == 6) return false;
  int earlier = 0;
  int total = 0;
  for (int i = 0; i < monitoredRuuviCount; i++) {
    if (monitoredRuuviFormats[i] != 6) total++;
  }
  for (int i = 0; i < index; i++) {
    if (monitoredRuuviFormats[i] != 6) earlier++;
  }
  return lcdDeviceSelected(monitoredRuuvies[index], lcdEnvironmentIds,
                           lcdEnvironmentConfigured, earlier, total);
}

static bool lcdCameraSelected(int index) {
  return lcdDeviceSelected(protectPrivacy.controlledCameraId(index), lcdCameraIds,
                           lcdCameraConfigured, index,
                           protectPrivacy.controlledCameraCount());
}

static int countRegularRuuvies() {
  int count = 0;
  for (int i = 0; i < monitoredRuuviCount; i++) {
    if (lcdEnvironmentSelected(i)) count++;
  }
  return count;
}

static int ruuviSensorPageCount() {
  int insideIndex = findHeardInsideRuuvi();
  int regularPages = countRegularRuuvies() > 0 ? 1 : 0;
  return regularPages + (insideIndex >= 0 ? 1 : 0);
}

static int sensorPageCount() {
  return ruuviSensorPageCount() +
    ((monitoredSenso4sCount > 0 || !shellyBatteryIp.isEmpty()) ? 1 : 0);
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
    case FIELD_HUMIDITY: return String(reading.humidity, 0) + "%";
    case FIELD_PRESSURE: return String(reading.pressure / 100) + "hPa";
    case FIELD_PM25: return String(reading.pm25, 1) + " µg/m³";
    case FIELD_CO2: return String(reading.co2) + " ppm";
    default: return "";
  }
}

static bool measurementAvailable(uint8_t field, const RuuviReading& reading) {
  if (!reading.valid) return false;
  if (field == FIELD_TEMPERATURE) return reading.temperatureAvailable;
  if (field == FIELD_HUMIDITY) return reading.humidityAvailable;
  if (field == FIELD_PRESSURE) return reading.pressureAvailable && reading.pressure != 0;
  if (field == FIELD_PM25) return reading.pm25 >= 0;
  if (field == FIELD_CO2) return reading.co2 != 0xffff;
  return false;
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

static int largeTextWidth(const String& text) {
  display.loadFont(PanelMono36);
  int width = display.textWidth(text);
  display.unloadFont();
  return width;
}

static String shortenedName(const String& name, int maxWidth) {
  if (largeTextWidth(name) <= maxWidth) return name;
  for (size_t count = name.length(); count > 0; count--) {
    String shortened = truncateUtf8(name, count - 1) + ".";
    if (largeTextWidth(shortened) <= maxWidth) return shortened;
  }
  Serial.println("LCD: name does not fit");
  return "";
}

static String sensorBatteryText(const RuuviReading& reading) {
  if (reading.batteryAvailable) return String(reading.batteryVoltageMv / 1000.0f, 1) + "V";
  if (reading.batteryPercentAvailable) {
    return String(estimateCoinCellMillivolts(reading.batteryPercent) / 1000.0f, 1) + "V";
  }
  return "";
}

static void drawNameAndBattery(const String& name, const String& battery, int y) {
  int nameWidth = 224;
  if (!battery.isEmpty()) {
    display.loadFont(PanelMono24);
    nameWidth -= display.textWidth(battery) + 8;
    display.unloadFont();
  }
  if (!name.isEmpty()) {
    drawDisplayText(shortenedName(name, nameWidth), 8, y,
                    PanelMono36, TFT_WHITE, ML_DATUM);
  }
  if (!battery.isEmpty()) {
    drawDisplayText(battery, 232, y, PanelMono24,
                    display.color565(64, 144, 255), MR_DATUM);
  }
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
  display.fillRect(0, 0, 240, 94, TFT_BLACK);
  drawDisplayText(currentTime, 120, 52, ClockMono72, TFT_WHITE, MC_DATUM);
}

static void drawClockDetails() {
  struct tm now;
  String currentDate;
  String currentWeekday;
  if (getLocalTime(&now)) {
    char date[16];
    char weekday[16];
    strftime(date, sizeof(date), "%d.%m.%Y", &now);
    strftime(weekday, sizeof(weekday), "%A", &now);
    currentDate = date;
    currentWeekday = weekday;
  } else {
    currentDate = "No time";
    currentWeekday = "No weekday";
  }

  String currentStatus = WiFi.status() == WL_CONNECTED ? "" : "WiFi offline";
  if (currentDate == renderedDate && currentWeekday == renderedWeekday &&
      currentStatus == renderedWifiStatus) return;

  display.fillRect(0, 94, 240, 226, TFT_BLACK);
  renderedDate = currentDate;
  renderedWeekday = currentWeekday;
  renderedWifiStatus = currentStatus;
  drawDisplayText(currentDate, 120, currentStatus.isEmpty() ? 179 : 120,
                  PanelMono36, TFT_WHITE, MC_DATUM);
  drawDisplayText(currentWeekday, 120, currentStatus.isEmpty() ? 282 : 174,
                  PanelMono36, TFT_WHITE, MC_DATUM);
  if (!currentStatus.isEmpty()) {
    drawDisplayText("WiFi", 120, 238, PanelMono36, TFT_GREEN, MC_DATUM);
    drawDisplayText("offline", 120, 297, PanelMono36, TFT_GREEN, MC_DATUM);
  }
}

static void drawClockPage() {
  display.fillScreen(TFT_BLACK);
  renderedTime = "";
  renderedDate = "";
  renderedWeekday = "";
  renderedWifiStatus = "";
  drawTimeValue();
  drawClockDetails();
}

static void drawSensorSegment(int index, int topY) {
  const RuuviReading& reading = ruuviReadings[index];
  uint8_t mask = monitoredRuuviMasks[index];
  bool showTemp = (mask & FIELD_TEMPERATURE) != 0;
  bool showHumidity = (mask & FIELD_HUMIDITY) != 0;
  bool showPressure = (mask & FIELD_PRESSURE) != 0;
  int y = topY + 22;
  drawNameAndBattery(ruuviDisplayName(index), sensorBatteryText(reading), y);
  y += 45;
  if (showTemp || showHumidity) {
    const uint8_t fields[] = { FIELD_TEMPERATURE, FIELD_HUMIDITY };
    for (uint8_t field : fields) {
      if (!(mask & field)) continue;
      bool available = measurementAvailable(field, reading);
      String value = available ? measurementText(field, reading) : "--";
      int maxWidth = showTemp && showHumidity ? 112 : 224;
      if (available && field == FIELD_TEMPERATURE && largeTextWidth(value) > maxWidth) {
        value = String(reading.temperature, 0) + "C";
      }
      if (largeTextWidth(value) > maxWidth) {
        Serial.println("LCD: environment measurement does not fit");
        value = "--";
      }
      bool paired = showTemp && showHumidity;
      int x = paired ? (field == FIELD_TEMPERATURE ? 4 : 236) : 120;
      uint8_t datum = paired
        ? (field == FIELD_TEMPERATURE ? ML_DATUM : MR_DATUM) : MC_DATUM;
      drawDisplayText(value, x, y, PanelMono36,
                      field == FIELD_TEMPERATURE ? TFT_GREEN : TFT_YELLOW, datum);
    }
    y += 45;
  }
  if (showPressure) {
    String value = measurementAvailable(FIELD_PRESSURE, reading)
      ? measurementText(FIELD_PRESSURE, reading) : "--";
    drawDisplayText(value, 120, y, PanelMono36, TFT_YELLOW, MC_DATUM);
  } else if (!showTemp && !showHumidity) {
    drawDisplayText("WAIT", 120, y, PanelMono36, TFT_YELLOW, MC_DATUM);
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
  if (!reading.temperatureAvailable || !reading.humidityAvailable ||
      reading.temperature <= -100 || reading.temperature > 100 ||
      reading.humidity < 0 || reading.humidity > 100) return -1;
  float saturationPressure = 6.112f * expf(
    (17.67f * reading.temperature) / (reading.temperature + 243.5f));
  return 216.7f * (reading.humidity / 100.0f * saturationPressure) /
    (273.15f + reading.temperature);
}

static void drawInsidePanel(int airIndex) {
  const RuuviReading& reading = ruuviReadings[airIndex];
  if (airReadingCount(monitoredRuuviMasks[airIndex],
                      monitoredAirDisplayMasks[airIndex]) > AIR_READING_LIMIT) {
    Serial.println("LCD: too many air quality readings");
    return;
  }
  String battery = sensorBatteryText(reading);
  const uint8_t fields[] = {
    FIELD_CO2, FIELD_PM25, FIELD_TEMPERATURE, FIELD_HUMIDITY, FIELD_PRESSURE
  };
  String values[7];
  uint16_t colors[7];
  int rowCount = 0;
  int score = indoorAirQualityScore(reading);
  values[rowCount] = score >= 0 ? String(score) : "N/A";
  colors[rowCount++] = score >= 0 ? indoorAirQualityColor(score) : TFT_YELLOW;
  for (uint8_t field : fields) {
    if (!(monitoredRuuviMasks[airIndex] & field)) continue;
    bool available = measurementAvailable(field, reading);
    String value = available ? measurementText(field, reading) : "--";
    if (available && largeTextWidth(value) > 224 && field == FIELD_PM25) {
      value = String(reading.pm25, 0) + " µg/m³";
    }
    if (available && largeTextWidth(value) > 224 && field == FIELD_PM25) {
      value = "PM " + String(reading.pm25, 0);
    }
    if (rowCount >= 7 || largeTextWidth(value) > 224) {
      Serial.println("LCD: air quality reading does not fit");
      return;
    }
    values[rowCount] = value;
    colors[rowCount++] = field == FIELD_TEMPERATURE ? TFT_GREEN : TFT_YELLOW;
  }
  uint8_t airMask = monitoredAirDisplayMasks[airIndex];
  if (airMask & AIR_DISPLAY_VOC) {
    values[rowCount] = reading.vocIndex != 0xffff
      ? "VOC " + String(reading.vocIndex) : "VOC --";
    colors[rowCount++] = TFT_YELLOW;
  }
  if (airMask & AIR_DISPLAY_NOX) {
    values[rowCount] = reading.noxIndex != 0xffff
      ? "NOx " + String(reading.noxIndex) : "NOx --";
    colors[rowCount++] = TFT_YELLOW;
  }
  if (airMask & AIR_DISPLAY_ABS_HUMIDITY) {
    float humidity = absoluteHumidity(reading);
    String value = humidity >= 0 ? String(humidity, 0) + " g/m³" : "--";
    if (largeTextWidth(value) > 224) value = "AH " + String(humidity, 0);
    values[rowCount] = value;
    colors[rowCount++] = TFT_YELLOW;
  }
  bool showBattery = !battery.isEmpty();
  if (rowCount + (showBattery ? 1 : 0) + 1 > 7) {
    Serial.println("LCD: air quality rows do not fit");
    return;
  }
  display.loadFont(ClockMono72);
  int largeScoreHeight = display.fontHeight();
  display.unloadFont();
  int scoreHeight = lcdAirScoreHeight(score >= 0, rowCount,
                                      showBattery, largeScoreHeight);
  int top = 0;
  drawDisplayText("Air quality", 120, top + 22, PanelMono36, TFT_WHITE, MC_DATUM);
  top += 45;
  if (showBattery) {
    drawNameAndBattery("", battery, top + 22);
    top += 45;
  }
  const uint8_t* scoreFont = score >= 0 && scoreHeight == largeScoreHeight
    ? ClockMono72 : PanelMono36;
  drawDisplayText(values[0], 120, top + scoreHeight / 2,
                  scoreFont, colors[0], MC_DATUM);
  top += scoreHeight;
  for (int row = 1; row < rowCount; row++) {
    drawDisplayText(values[row], 120, top + 22, PanelMono36, colors[row], MC_DATUM);
    top += 45;
  }
}

static void drawSenso4sPage() {
  bool hasScaleBattery = false;
  for (int i = 0; i < monitoredSenso4sCount; i++) {
    hasScaleBattery |= monitoredSenso4sReadings[i].valid &&
      monitoredSenso4sReadings[i].batteryAvailable;
  }
  bool charging = shellyBatteryReading.valid &&
    shellyBatteryReading.voltage >= shellyChargingThreshold;
  int y = 22;
  if (monitoredSenso4sCount) {
    drawDisplayText("Gas L", 4, y, PanelMono36, TFT_WHITE, ML_DATUM);
    drawDisplayText("Gas R", 236, y, PanelMono36, TFT_WHITE, MR_DATUM);
    y += 45;
    for (int slot = 0; slot < SENSO4S_SLOT_COUNT; slot++) {
      int index = findSenso4sSlot(monitoredSenso4sSlots, monitoredSenso4sCount, slot);
      bool available = index >= 0 && monitoredSenso4sReadings[index].valid &&
        monitoredSenso4sReadings[index].gasLevelPercent >= 0;
      String level = available
        ? String(monitoredSenso4sReadings[index].gasLevelPercent) + "%" : "--";
      drawDisplayText(level, slot == 0 ? 4 : 236, y, PanelMono36,
                      available ? TFT_GREEN : TFT_LIGHTGREY,
                      slot == 0 ? ML_DATUM : MR_DATUM);
    }
    y += 45;
    if (hasScaleBattery) {
      for (int slot = 0; slot < SENSO4S_SLOT_COUNT; slot++) {
        int index = findSenso4sSlot(monitoredSenso4sSlots, monitoredSenso4sCount, slot);
        bool available = index >= 0 && monitoredSenso4sReadings[index].valid &&
          monitoredSenso4sReadings[index].batteryAvailable;
        String battery = available
          ? String(estimateScaleBatteryMillivolts(
              monitoredSenso4sReadings[index].batteryPercent) / 1000.0f, 1) + "V"
          : "--";
        drawDisplayText(battery, slot == 0 ? 4 : 236, y,
                        PanelMono24, display.color565(64, 144, 255),
                        slot == 0 ? ML_DATUM : MR_DATUM);
      }
      y += 45;
    }
  }
  String voltage = shellyBatteryReading.valid
    ? String(shellyBatteryReading.voltage, 1) + "V"
    : "--";
  if (largeTextWidth(voltage) > 224) {
    Serial.println("LCD: RV battery voltage does not fit");
    voltage = "OVERRANGE";
  }
  int statusRows = !shellyBatteryReading.valid ? 0 : charging ? 1 : 2;
  int batteryRows = 2 + statusRows;
  y = 320 - batteryRows * 45 + 22;
  drawDisplayText("RV Battery", 120, y, PanelMono36, TFT_WHITE, MC_DATUM);
  y += 45;
  drawDisplayText(voltage, 120, y, PanelMono36,
                  shellyBatteryReading.valid ? TFT_GREEN : TFT_LIGHTGREY,
                  MC_DATUM);
  if (!shellyBatteryReading.valid) return;
  y += 45;
  String chargingStatus = charging ? "Charging" : "Not";
  uint16_t chargingColor = charging ? TFT_GREEN : TFT_RED;
  drawDisplayText(chargingStatus, 120, y, PanelMono36, chargingColor, MC_DATUM);
  if (shellyBatteryReading.valid && !charging) {
    drawDisplayText("charging", 120, y + 45, PanelMono36, chargingColor, MC_DATUM);
  }
}

static void drawProtectPage() {
  display.fillScreen(TFT_BLACK);
  int cameraCount = protectPrivacy.controlledCameraCount();
  if (cameraCount > MAX_PROTECT_CAMERAS) cameraCount = MAX_PROTECT_CAMERAS;
  int visibleCount = 0;
  for (int i = 0; i < cameraCount; i++) {
    if (lcdCameraSelected(i)) visibleCount++;
  }
  String mode = protectPrivacy.controlModeLabel();
  bool onSelected = mode == "FORCED ON";
  bool offSelected = mode == "FORCED OFF";
  bool autoSelected = mode == "AUTOMATIC";
  int row = 0;
  for (int i = 0; i < cameraCount; i++) {
    if (!lcdCameraSelected(i)) continue;
    String name = protectCameraNames[i].isEmpty()
      ? protectPrivacy.controlledCameraName(i)
      : protectCameraNames[i];
    if (name.isEmpty()) name = "Camera";

    String state = "WAIT";
    uint16_t stateColor = TFT_YELLOW;
    if (protectCameraStatuses[i].startsWith("Privacy on")) {
      state = "PRIV ON";
      stateColor = display.color565(80, 220, 110);
    } else if (protectCameraStatuses[i].startsWith("Privacy off")) {
      state = "PRIV OFF";
      stateColor = display.color565(64, 144, 255);
    } else if (protectCameraStatuses[i].startsWith("Status retrying")) {
      state = "RETRY";
      stateColor = TFT_YELLOW;
    } else if (protectCameraStatuses[i].startsWith("Mixed state")) {
      state = "MIXED";
      stateColor = TFT_ORANGE;
    } else if (protectCameraStatuses[i].startsWith("Status unavailable") ||
               protectCameraStatuses[i].startsWith("Status incomplete")) {
      state = "NO DATA";
      stateColor = TFT_RED;
    }

    int rowY = 22 + row * 90;
    drawDisplayText(shortenedName(name, 224), 8, rowY,
                    PanelMono36, TFT_WHITE, ML_DATUM);
    drawDisplayText(state, 120, rowY + 45, PanelMono36, stateColor, MC_DATUM);
    row++;
  }
  if (visibleCount == 0) {
    drawDisplayText("NO LCD", 120, 22, PanelMono36, TFT_LIGHTGREY, MC_DATUM);
    drawDisplayText("CAMERAS", 120, 67, PanelMono36, TFT_LIGHTGREY, MC_DATUM);
  }

  if (!protectActionMessage.isEmpty()) {
    drawDisplayText(protectActionMessage, 120, 247,
                    PanelMono36, TFT_YELLOW, MC_DATUM);
  }

  uint16_t onColor = !touchCalibrated ? (onSelected ? TFT_LIGHTGREY : TFT_DARKGREY)
    : display.color565(onSelected ? 35 : 20,
                       onSelected ? 185 : 115,
                       onSelected ? 120 : 80);
  uint16_t offColor = !touchCalibrated ? (offSelected ? TFT_LIGHTGREY : TFT_DARKGREY)
    : display.color565(offSelected ? 230 : 150,
                       offSelected ? 75 : 45,
                       offSelected ? 75 : 45);
  uint16_t autoColor = !touchCalibrated ? (autoSelected ? TFT_LIGHTGREY : TFT_DARKGREY)
    : display.color565(autoSelected ? 80 : 45,
                       autoSelected ? 125 : 75,
                       autoSelected ? 210 : 135);
  const int buttonX[] = {4, 68, 140};
  const int buttonWidth[] = {60, 68, 96};
  display.fillRoundRect(buttonX[0], 270, buttonWidth[0], 45, 6, onColor);
  display.fillRoundRect(buttonX[1], 270, buttonWidth[1], 45, 6, offColor);
  display.fillRoundRect(buttonX[2], 270, buttonWidth[2], 45, 6, autoColor);
  if (pressedProtectButton >= 0) {
    display.drawRoundRect(buttonX[pressedProtectButton], 270,
                          buttonWidth[pressedProtectButton], 45, 6, TFT_WHITE);
  }
  drawDisplayText("ON", 34, 292, PanelMono36, TFT_WHITE, MC_DATUM);
  drawDisplayText("OFF", 102, 292, PanelMono36, TFT_WHITE, MC_DATUM);
  drawDisplayText("AUTO", 188, 292, PanelMono36, TFT_WHITE, MC_DATUM);
}

static void drawTouchCalibrationPage() {
  display.fillScreen(TFT_BLACK);
  drawDisplayText("TOUCH", 120, 22, PanelMono36, TFT_LIGHTGREY, MC_DATUM);
  drawDisplayText("TARGET", 120, 67, PanelMono36, TFT_LIGHTGREY, MC_DATUM);
  drawDisplayText(String(touchCalibrationStep + 1) + "/4",
                  120, 112, PanelMono36, TFT_YELLOW, MC_DATUM);
  if (!touchCalibrationMessage.isEmpty()) {
    drawDisplayText(touchCalibrationMessage, 120, 157,
                    PanelMono36, TFT_RED, MC_DATUM);
  }

  static const int targetX[] = {20, 220, 20, 220};
  static const int targetY[] = {20, 20, 300, 300};
  int x = targetX[touchCalibrationStep];
  int y = targetY[touchCalibrationStep];
  display.drawCircle(x, y, 10, TFT_CYAN);
  display.drawFastHLine(x - 15, y, 31, TFT_CYAN);
  display.drawFastVLine(x, y - 15, 31, TFT_CYAN);
}

static String portalLine(const String& remaining) {
  for (size_t count = remaining.length(); count > 0; count--) {
    String part = truncateUtf8(remaining, count);
    if (largeTextWidth(part) <= 224) return part;
  }
  Serial.println("LCD: setup credential cannot be displayed");
  return "";
}

static const char* const portalLabels[] = {
  "AP SSID", "AP PASS", "ADDRESS", "WEB USER", "WEB PASS"
};

static int renderPortalPages(bool draw, const String (&values)[5]) {
  int page = 0;
  for (int item = 0; item < 5; item++) {
    String remaining = values[item];
    int line = 0;
    do {
      if (line == 0 && draw && page == portalDisplayPage) {
        drawDisplayText(portalLabels[item], 120, 22, PanelMono36, TFT_YELLOW, MC_DATUM);
      }
      String part = portalLine(remaining);
      if (part.isEmpty() && !remaining.isEmpty()) return page + 1;
      if (draw && page == portalDisplayPage) {
        drawDisplayText(part, 120, 67 + line * 45, PanelMono36, TFT_WHITE, MC_DATUM);
      }
      remaining = remaining.substring(part.length());
      line++;
      if (line == 6 && !remaining.isEmpty()) {
        page++;
        line = 0;
      }
    } while (!remaining.isEmpty());
    page++;
  }
  return page;
}

static bool drawCompactPortalPage(const String (&values)[5]) {
  bool useSmallFont[5] = {};
  display.loadFont(PanelMono24);
  for (int i = 0; i < 5; i++) {
    useSmallFont[i] = display.textWidth(values[i]) > 224;
  }
  display.unloadFont();
  display.loadFont(PanelMono16);
  bool fits = true;
  for (int i = 0; i < 5; i++) {
    if (useSmallFont[i] && display.textWidth(values[i]) > 224) fits = false;
  }
  display.unloadFont();
  if (!fits) {
    Serial.println("LCD: setup credentials need multiple pages");
    return false;
  }

  display.fillScreen(TFT_BLACK);
  for (int i = 0; i < 5; i++) {
    drawDisplayText(portalLabels[i], 120, 11 + i * 64,
                    PanelMono16, TFT_YELLOW, MC_DATUM);
    drawDisplayText(values[i], 120, 39 + i * 64,
                    useSmallFont[i] ? PanelMono16 : PanelMono24,
                    TFT_WHITE, MC_DATUM);
  }
  return true;
}

static void drawSetupPortalPage() {
  String username = configuredSsid.isEmpty() ? "admin" : configuredSsid;
  String password = configuredSsid.isEmpty() ? "admin" : configuredPassword;
  String values[] = {String(Config::AP_SSID), String(Config::AP_PASSWORD),
                     WiFi.softAPIP().toString(), username,
                     password.isEmpty() ? "(open)" : password};
  portalSinglePage = configuredSsid.isEmpty() && drawCompactPortalPage(values);
  if (portalSinglePage) return;
  int pages = renderPortalPages(false, values);
  if (portalDisplayPage >= pages) portalDisplayPage = 0;
  display.fillScreen(TFT_BLACK);
  renderPortalPages(true, values);
}

static void drawBootingScreen(const String& ip) {
  display.fillScreen(TFT_BLACK);
  drawDisplayText("Caravan RV", 120, 32, PanelMono36, TFT_WHITE, MC_DATUM);
  drawDisplayText("Monitoring", 120, 96, PanelMono36, TFT_WHITE, MC_DATUM);
  drawDisplayText("Hub", 120, 160, PanelMono36, TFT_WHITE, MC_DATUM);
  drawDisplayText("Booting", 120, 224, PanelMono36, TFT_WHITE, MC_DATUM);
  if (!ip.isEmpty()) {
    drawDisplayText(ip, 120, 288, PanelMono24, TFT_CYAN, MC_DATUM);
  }
}

static void drawBootingAddressScreen() {
  drawBootingScreen(portalMode ? WiFi.softAPIP().toString()
                              : WiFi.localIP().toString());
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
  if ((monitoredSenso4sCount > 0 || !shellyBatteryIp.isEmpty()) &&
      displayPageIndex == ruuviPageCount) {
    drawSenso4sPage();
    return;
  }

  if (insideIndex >= 0 && displayPageIndex == 0) {
    drawInsidePanel(insideIndex);
    return;
  }

  int visibleSensors = countRegularRuuvies();
  int sensorHeight = visibleSensors > 0 ? 320 / visibleSensors : 0;
  int row = 0;
  for (int i = 0; i < monitoredRuuviCount; i++) {
    if (!lcdEnvironmentSelected(i)) continue;
    int top = row * sensorHeight;
    drawSensorSegment(i, top);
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
    Serial.println("Touch: targets were too close; try again");
    touchCalibrationMessage = "RETRY";
    drawTouchCalibrationPage();
    return;
  }
  if (!saveTouchCalibration()) {
    touchCalibrationStep = 0;
    Serial.println("Touch: could not save calibration");
    touchCalibrationMessage = "SAVE ERROR";
    drawTouchCalibrationPage();
    return;
  }

  touchCalibrated = true;
  touchCalibrationActive = false;
  touchCalibrationMessage = "";
  protectActionMessage = "TOUCH OK";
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
  protectStatusRefreshPending = true;
  updatePrivacyIndicator();
}

static void handleTouchPoint(const TS_Point& point) {
  if (touchCalibrationActive) {
    captureTouchCalibrationPoint(point);
    return;
  }
  if (portalMode) {
    if (!portalSinglePage) {
      portalDisplayPage++;
      lastDisplayPageChange = millis();
      drawSetupPortalPage();
    }
    return;
  }

  int protectPage = protectPageIndex();
  if (protectPage >= 0 &&
      displayPageIndex >= protectPage &&
      displayPageIndex < clockPageIndex()) {
    if (!touchCalibrated) return;
    int x = 0;
    int y = 0;
    if (!mapTouchPoint(point, x, y)) return;
    if (y >= 270 && y < 315 && x >= 4 && x < 64) {
      pressedProtectButton = 0;
      protectActionMessage = "ON WAIT";
      invalidateProtectCameraStatuses();
      drawProtectPage();
      String error;
      bool success = protectPrivacy.setManualPrivacy(true, error);
      protectActionMessage = success ? "ON OK" :
        (error.indexOf("will retry") >= 0 ? "ON RETRY" : "ON FAILED");
      if (!success) Serial.println(("Protect LCD: " + error).c_str());
    } else if (y >= 270 && y < 315 && x >= 68 && x < 136) {
      pressedProtectButton = 1;
      protectActionMessage = "OFF WAIT";
      invalidateProtectCameraStatuses();
      drawProtectPage();
      String error;
      bool success = protectPrivacy.setManualPrivacy(false, error);
      protectActionMessage = success ? "OFF OK" :
        (error.indexOf("will retry") >= 0 ? "OFF RETRY" : "OFF FAILED");
      if (!success) Serial.println(("Protect LCD: " + error).c_str());
    } else if (y >= 270 && y < 315 && x >= 140 && x < 236) {
      pressedProtectButton = 2;
      protectActionMessage = "AUTO WAIT";
      invalidateProtectCameraStatuses();
      drawProtectPage();
      String error;
      bool success = protectPrivacy.setAutomaticMode(error);
      protectActionMessage = success ? "AUTO OK" : "AUTO FAIL";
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
    protectStatusRefreshPending = false;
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
  if (protectStatusIndex >= cameraCount) {
    protectStatusIndex = 0;
    protectStatusRefreshPending = false;
  }
  nextProtectStatusUpdate = refreshedAt +
    (protectStatusRefreshPending ? 0 : PROTECT_STATUS_INTERVAL_MS);
  if (displayPageIndex == protectPageIndex()) drawProtectPage();
}

static void updatePrivacyIndicator() {
  PrivacyIndicatorColor color = PrivacyIndicatorColor::Off;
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
  String selectedRuuviList[2];
  String nearbyRuuviList[2];
  int newRuuviCandidateCount[2] = {};
  int ruuviCandidateCount[2] = {};
  for (int i = 0; i < configRuuviCount; i++) {
    String index = String(i);
    String mac = configRuuvies[i];
    int monitoredIndex = findMonitoredRuuvi(mac);
    bool selected = monitoredIndex >= 0;
    uint8_t format = configRuuviFormats[i];
    int category = format == BTHOME_FORMAT ? 1 : 0;
    ruuviCandidateCount[category]++;
    uint8_t available = fieldsForFormat(format);
    uint8_t selectedFields = selected ? monitoredRuuviMasks[monitoredIndex]
      : format == 6 ? AIR_FIELDS_DEFAULT : available;
    uint8_t selectedAirFields = selected
      ? monitoredAirDisplayMasks[monitoredIndex]
      : 0;
    String ruuviCandidateHtml = "<fieldset><legend>" +
      (format == 6 ? "Air quality (" + mac + ")" : mac) + "</legend>"
      "<input type='hidden' name='mac" + index + "' value='" + mac + "'>"
      "<input type='hidden' name='format" + index + "' value='" + String(format) + "'>"
      "<label><input type='checkbox' " +
      (format != 6 ? "class='environment-monitor' " : "") +
      "name='monitor" + index + "' value='1'" +
      (selected ? " checked" : "") + "> Monitor</label><br>";
    if (format != 6) {
      String name = selected ? monitoredRuuviNames[monitoredIndex]
                             : "Tag " + String(i + 1);
      ruuviCandidateHtml += "<label>Name <input name='name" + index + "' maxlength='" +
        String(MAX_RUUVI_NAME_LENGTH) + "' value='" + escapeHtml(name) +
        "'></label>";
    }
    auto addField = [&](uint8_t bit, const char* field, const char* label) {
      if (!(available & bit)) return;
      ruuviCandidateHtml += "<label class='measurement-option'><input type='checkbox' name='" +
        String(field) + index +
        "' value='1'" + ((selectedFields & bit) ? " checked" : "") + "> " +
        label + "</label> ";
    };
    if (format == 6) {
      ruuviCandidateHtml += "<p>The score is always shown. Choose up to four readings; "
        "selecting another removes the oldest selection. Other measurements remain "
        "available to Home Assistant. Saved selections start in the order listed.</p>"
        "<div class='air-readings'>"
        "<span class='air-reading-count' aria-live='polite'>" +
        String(airReadingCount(selectedFields, selectedAirFields)) + " / 4 selected</span>"
        "<div class='measurement-options'>";
    } else {
      ruuviCandidateHtml += "<span>Measurements to display:</span>"
        "<div class='measurement-options'>";
    }
    addField(FIELD_TEMPERATURE, "temp", "Temperature");
    addField(FIELD_HUMIDITY, "humidity", "Humidity");
    addField(FIELD_PRESSURE, "pressure", "Pressure");
    addField(FIELD_PM25, "pm25", "PM2.5");
    addField(FIELD_CO2, "co2", "CO2");
    if (format == BTHOME_FORMAT) {
      ruuviCandidateHtml += "<small>Battery level is shown automatically.</small>";
    }
    if (format == 6) {
      auto addAirField = [&](uint8_t bit, const char* field, const char* label) {
        ruuviCandidateHtml += "<label class='measurement-option'><input type='checkbox' name='" +
          String(field) + index + "' value='1'" +
          ((selectedAirFields & bit) ? " checked" : "") + "> " + label + "</label> ";
      };
      addAirField(AIR_DISPLAY_VOC, "voc", "VOC index");
      addAirField(AIR_DISPLAY_NOX, "nox", "NOx index");
      addAirField(AIR_DISPLAY_ABS_HUMIDITY, "abshumidity", "Absolute humidity");
    }
    ruuviCandidateHtml += format == 6 ? "</div></div>" : "</div>";
    ruuviCandidateHtml += "</fieldset>";
    String& targetList = selected ? selectedRuuviList[category] : nearbyRuuviList[category];
    targetList += ruuviCandidateHtml;
    if (!selected) newRuuviCandidateCount[category]++;
  }
  String ruuviLists[2];
  for (int category = 0; category < 2; category++) {
    if (selectedRuuviList[category].isEmpty()) {
      selectedRuuviList[category] = "<p>No sensors selected.</p>";
    }
    if (newRuuviCandidateCount[category] == 0) {
      nearbyRuuviList[category] =
        "<p>No new sensors found. Scan to discover nearby devices.</p>";
    }
    ruuviLists[category] =
      "<div class='presence-list'>" + selectedRuuviList[category] + "</div>"
      "<details><summary>Nearby " + String(category == 0 ? "Ruuvi" : "BTHome") +
      " devices (" + String(newRuuviCandidateCount[category]) +
      ")</summary><div class='presence-list'>" + nearbyRuuviList[category] +
      "</div></details>";
  }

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
      "<label>Display position <select name='senso_slot" + index + "'>"
      "<option value='none'" + (!selected ? " selected" : "") + ">Not monitored</option>"
      "<option value='left'" +
      (selected && monitoredSenso4sSlots[monitoredIndex] == 0 ? " selected" : "") +
      ">Gas L (left)</option><option value='right'" +
      (selected && monitoredSenso4sSlots[monitoredIndex] == 1 ? " selected" : "") +
      ">Gas R (right)</option></select></label>"
      "<label>Device name <input name='senso_name" + index + "' maxlength='" +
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
    "<p>Select discovered devices to add them to BLE presence monitoring. "
    "The scan list holds up to 32 devices.</p>"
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

  String page = server.hasArg("page") ? server.arg("page") : "home";
  if (page != "networking" && page != "ruuvi" && page != "bthome" &&
      page != "senso4s" && page != "presence" && page != "protect" &&
      page != "battery" && page != "system") page = "home";
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.send(200, "text/html", "");
  server.sendContent(String(F(
    "<!doctype html><html><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<meta name='color-scheme' content='light'>"
    "<title>Caravan RV Monitoring Hub</title><style>")));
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
    input:not([type=checkbox]):not([type=hidden]),textarea,select{display:block;width:100%;max-width:100%;margin-top:.35rem;padding:.7rem .8rem;border:1px solid #cbd6dd;border-radius:9px;background:#fbfcfd;color:#15232c;font:inherit}
    input:focus,textarea:focus,select:focus{outline:3px solid #14b8a633;border-color:#0f8b82}
    input[type=checkbox]{width:1.05rem;height:1.05rem;margin:0 .5rem 0 0;vertical-align:-.15rem;accent-color:#0f766e}
    fieldset{min-width:0;margin:.8rem 0;padding:.85rem 1rem;border:1px solid #dce5eb;border-radius:12px;background:#f8fafb}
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
    nav{display:flex;flex-wrap:wrap;gap:.5rem;margin-bottom:1.2rem}
    nav a{padding:.5rem .75rem;border-radius:8px;background:#fff;color:#0b5f59;text-decoration:none}
    .nav-toggle-input,.nav-toggle-label{display:none}
    .setup-page,.sensor-form,.protect-form{display:none}
    body[data-page=home] .page-home,body[data-page=networking] .page-networking,
    body[data-page=ruuvi] .page-ruuvi,body[data-page=bthome] .page-bthome,
    body[data-page=senso4s] .page-senso4s,body[data-page=presence] .page-presence,
    body[data-page=protect] .page-protect,body[data-page=battery] .page-battery,
    body[data-page=system] .page-system{display:block}
    body[data-page=ruuvi] .sensor-form,body[data-page=bthome] .sensor-form,
    body[data-page=senso4s] .sensor-form,body[data-page=presence] .protect-form,
    body[data-page=protect] .protect-form{display:block}
    @media(max-width:560px){
      .page{padding:20px 12px 36px}
      form{padding:16px;border-radius:13px}
      button{width:100%;margin:.4rem 0}
      legend{max-width:100%;overflow-wrap:anywhere}
      .presence-item,summary{overflow-wrap:anywhere}
      .measurement-options{flex-wrap:wrap;white-space:normal;overflow-x:visible}
      .measurement-options label.measurement-option{flex:0 1 auto}
      .nav-toggle-input{display:block;position:absolute;width:1px;height:1px;opacity:0}
      .nav-toggle-label{display:flex;align-items:center;justify-content:space-between;min-height:44px;margin:0 0 .5rem;padding:.5rem .75rem;border:1px solid #dce5eb;border-radius:8px;background:#fff;color:#0b5f59;font-weight:650;cursor:pointer}
      .nav-toggle-label::after{content:'+'}
      .nav-toggle-input:checked+.nav-toggle-label::after{content:'-'}
      .nav-toggle-input:focus-visible+.nav-toggle-label{outline:3px solid #14b8b4;outline-offset:2px}
      .nav-toggle-input:not(:checked)+.nav-toggle-label+nav{display:none}
      nav a{min-height:44px;display:flex;align-items:center}
    }
  )CSS"));
  server.sendContent("</style></head><body data-page='" + page + "'><main class='page'>");
  server.sendContent(String(F(
    "<header class='page-header'><div class='eyebrow'>Caravan RV Monitoring Hub</div>"
    "<h1>Setup</h1><p>Manage sensors, privacy presence, and network settings.</p>"
    "</header><input type='checkbox' id='nav-toggle' class='nav-toggle-input'>"
    "<label for='nav-toggle' class='nav-toggle-label'>Setup pages</label>"
    "<nav aria-label='Setup pages'>"
    "<a href='/'>Home</a><a href='/?page=networking'>Networking</a>"
    "<a href='/?page=presence'>Presence monitoring</a>"
    "<a href='/?page=protect'>UniFi Protect</a>"
    "<a href='/?page=battery'>RV battery</a>"
    "<a href='/?page=system'>Display &amp; system</a>")));
  if (ruuviCandidateCount[0] > 0) {
    server.sendContent("<a href='/?page=ruuvi'>Ruuvi</a>");
  }
  if (ruuviCandidateCount[1] > 0) {
    server.sendContent("<a href='/?page=bthome'>BTHome</a>");
  }
  if (senso4sCandidateCount > 0) {
    server.sendContent("<a href='/?page=senso4s'>Senso4s</a>");
  }
  server.sendContent("</nav>");
  server.sendContent(String(F(
    "<div class='setup-page page-networking'>"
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
    "</div><div class='setup-page page-battery'>"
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
    "</div><div class='setup-page page-networking'>"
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
    "</p><button type='submit'>Save MQTT settings</button></form></div>")));
  server.sendContent(String(F(
    "<section class='setup-page page-home'><h2>Nearby devices</h2>"
    "<button type='button' onclick='scanNearby(this)'>Scan nearby (Classic Bluetooth, then BLE)</button>"
    "<p id='nearby-scan-status'></p></section>"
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
    "<form class='sensor-form' action='/ruuvi' method='post'>"
    "<section class='setup-page page-ruuvi'><h2>Ruuvi sensors</h2>"
    "<p>Choose sensors and their displayed measurements. Up to four sensors "
    "can be monitored in total, including at most two Environment sensors across "
    "Ruuvi and BTHome. Selecting a third replaces the oldest selection.</p>"
    "<p class='environment-count' aria-live='polite'></p>")));
  server.sendContent(ruuviLists[0]);
  server.sendContent(String(F(
    "<button type='submit'>Save sensor settings</button></section>"
    "<section class='setup-page page-bthome'><h2>BTHome sensors</h2>"
    "<p>Choose sensors and their displayed measurements. Up to four sensors "
    "can be monitored in total, including at most two Environment sensors across "
    "Ruuvi and BTHome. Selecting a third replaces the oldest selection.</p>"
    "<p class='environment-count' aria-live='polite'></p>")));
  server.sendContent(ruuviLists[1]);
  server.sendContent(String(F(
    "<button type='submit'>Save sensor settings</button></section>")));
  server.sendContent(String(F(
    "<script>const environmentBoxes=Array.from(document.querySelectorAll('.environment-monitor'));"
    "let environmentOrder=environmentBoxes.filter(box=>box.checked);"
    "function updateEnvironmentCount(){document.querySelectorAll('.environment-count').forEach(count=>"
    "count.textContent=environmentOrder.length+' / 2 Environment sensors selected'"
    "+(environmentOrder.length>2?' - reduce to two before saving.':''))}"
    "environmentBoxes.forEach(box=>box.addEventListener('change',()=>{"
    "environmentOrder=environmentOrder.filter(item=>item!==box);"
    "if(box.checked){environmentOrder.push(box);"
    "while(environmentOrder.length>2)environmentOrder.shift().checked=false}"
    "updateEnvironmentCount()}));updateEnvironmentCount();"
    "document.querySelector('.sensor-form').addEventListener('submit',e=>{"
    "if(environmentOrder.length>2){e.preventDefault();"
    "alert('Select at most two Environment sensors across Ruuvi and BTHome before saving.')}});"
    "document.querySelectorAll('.air-readings').forEach(group=>{"
    "const boxes=Array.from(group.querySelectorAll('input[type=checkbox]'));"
    "const count=group.querySelector('.air-reading-count');"
    "let order=boxes.filter(box=>box.checked);"
    "function update(){count.textContent=order.length+' / 4 selected'}"
    "boxes.forEach(box=>box.addEventListener('change',()=>{"
    "order=order.filter(item=>item!==box);"
    "if(box.checked)order.push(box);"
    "while(order.length>4)order.shift().checked=false;"
    "update()}));update()});</script>")));
  server.sendContent(String(F(
    "<section class='setup-page page-senso4s'><h2>Senso4s scales</h2>"
    "<p>Choose Gas L or Gas R for each scale to monitor. Device names are used "
    "in Home Assistant. Use the Senso4s app for setup and calibration; this hub "
    "only monitors advertisements.</p>")));
  server.sendContent(senso4sList);
  server.sendContent(String(F("<button type='submit'>Save sensor settings</button></section></form>")));
  server.sendContent(protectHtml);
  server.sendContent(String(F(
    "<div class='setup-page page-system'>"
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
    "</div></main></body></html>")));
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
  sendSaveResponse(server, "WiFi settings saved. Reboot the device to apply them.");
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
  bool addressSaved = address.isEmpty()
    ? (!preferences.isKey("shelly_ip") ||
       (preferences.remove("shelly_ip") && !preferences.isKey("shelly_ip")))
    : (preferences.putString("shelly_ip", address) == address.length() &&
       preferences.getString("shelly_ip", "") == address);
  bool thresholdSaved =
    preferences.putFloat(SHELLY_THRESHOLD_KEY, threshold) == sizeof(float) &&
    preferences.getFloat(SHELLY_THRESHOLD_KEY, DEFAULT_SHELLY_CHARGING_THRESHOLD) ==
      threshold;
  preferences.end();
  if (!addressSaved || !thresholdSaved) {
    Serial.printf("Battery monitor settings save failed: IP=%s threshold=%s\n",
                  addressSaved ? "ok" : "failed",
                  thresholdSaved ? "ok" : "failed");
    server.send(500, "text/plain",
      "Could not save all battery monitor settings; some values may have been stored. Retry.");
    return;
  }

  shellyBatteryIp = address;
  shellyChargingThreshold = threshold;
  shellyBatteryReading = ShellyBatteryReading();
  lastShellyPoll = 0;
  mqttDiscoveryPending = true;
  lastMqttDiscovery = 0;
  lastMqttPublish = 0;
  sendSaveResponse(server, "Battery monitor settings saved.");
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
  sendSaveResponse(server, "MQTT settings saved.");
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
    drawDisplayText("RESET", 120, 22, PanelMono36, TFT_RED, MC_DATUM);
    drawDisplayText("FAILED", 120, 67, PanelMono36, TFT_RED, MC_DATUM);
    drawDisplayText("SEE LOG", 120, 112, PanelMono36, TFT_WHITE, MC_DATUM);
    return;
  }

  display.fillScreen(TFT_BLACK);
  drawDisplayText("RELEASE", 120, 22, PanelMono36, TFT_LIGHTGREY, MC_DATUM);
  drawDisplayText("BOOT", 120, 67, PanelMono36, TFT_LIGHTGREY, MC_DATUM);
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
  uint8_t newSenso4sSlots[MAX_SENSO4S_DEVICES] = {};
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
    if (format != 6 && ++newRegularCount > MAX_LCD_DEVICES) {
      server.send(400, "text/plain", "Monitor up to two Environment sensors");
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
      if (server.hasArg("voc" + index)) airDisplayMask |= AIR_DISPLAY_VOC;
      if (server.hasArg("nox" + index)) airDisplayMask |= AIR_DISPLAY_NOX;
      if (server.hasArg("abshumidity" + index)) {
        airDisplayMask |= AIR_DISPLAY_ABS_HUMIDITY;
      }
      if (airReadingCount(mask, airDisplayMask) > AIR_READING_LIMIT) {
        server.send(400, "text/plain", "Select up to four Air quality readings");
        return;
      }
    }
    if (format != 6 && mask == 0) {
      server.send(400, "text/plain",
                  "Select at least one display item for each monitored sensor");
      return;
    }

    String name;
    if (format != 6) {
      name = server.hasArg("name" + index) ? server.arg("name" + index) : "";
      name.trim();
      if (name.isEmpty()) name = "Tag " + String(newCount + 1);
      name = truncateUtf8(name, MAX_RUUVI_NAME_LENGTH);
    }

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
    if (!server.hasArg(macKey)) continue;
    String slotKey = "senso_slot" + index;
    if (!server.hasArg(slotKey)) {
      server.send(400, "text/plain", "Missing Senso4s display position; reload the settings page");
      return;
    }
    String slotValue = server.arg(slotKey);
    if (slotValue == "none") continue;
    if (slotValue != "left" && slotValue != "right") {
      server.send(400, "text/plain", "Invalid Senso4s display position");
      return;
    }
    int slot = slotValue == "left" ? 0 : 1;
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
    if (duplicate) {
      server.send(400, "text/plain", "A Senso4s scale can only be selected once");
      return;
    }
    if (newSenso4sCount >= MAX_SENSO4S_DEVICES) {
      server.send(400, "text/plain", "Monitor up to two Senso4s scales");
      return;
    }
    if (findSenso4sSlot(newSenso4sSlots, newSenso4sCount, slot) >= 0) {
      server.send(400, "text/plain", "Choose a different position for each Senso4s scale");
      return;
    }
    String nameKey = "senso_name" + index;
    String name = server.hasArg(nameKey) ? server.arg(nameKey) : "";
    name.trim();
    if (name.isEmpty()) name = "Scale " + String(newSenso4sCount + 1);
    name = truncateUtf8(name, MAX_RUUVI_NAME_LENGTH);

    newSenso4sIdentifiers[newSenso4sCount] = identifier;
    newSenso4sNames[newSenso4sCount] = name;
    newSenso4sSlots[newSenso4sCount] = static_cast<uint8_t>(slot);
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
    monitoredSenso4sSlots[i] =
      i < monitoredSenso4sCount ? newSenso4sSlots[i] : 0;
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
  bool airSelectionsSaved = true;
  for (int i = 0; i < monitoredRuuviCount; i++) {
    preferences.putString(("mac" + String(i)).c_str(), monitoredRuuvies[i]);
    preferences.putString(("name" + String(i)).c_str(), monitoredRuuviNames[i]);
    bool maskSaved = preferences.putUChar(("mask" + String(i)).c_str(),
                                          monitoredRuuviMasks[i]) > 0;
    bool airMaskSaved = preferences.putUChar(("airmask" + String(i)).c_str(),
                                             monitoredAirDisplayMasks[i]) > 0;
    preferences.putUChar(("format" + String(i)).c_str(), monitoredRuuviFormats[i]);
    bool markerSaved = preferences.putBool(("aircfg" + String(i)).c_str(), true) > 0;
    airSelectionsSaved = maskSaved && airMaskSaved && markerSaved && airSelectionsSaved;
  }
  preferences.putString("ruuvi_mac", ruuviMac);
  preferences.putInt("ruuvi_count", monitoredRuuviCount);
  preferences.putInt("senso_count", monitoredSenso4sCount);
  bool slotsSaved = true;
  for (int i = 0; i < monitoredSenso4sCount; i++) {
    preferences.putString(("senso_mac" + String(i)).c_str(),
                          monitoredSenso4sIdentifiers[i]);
    preferences.putString(("senso_name" + String(i)).c_str(),
                          monitoredSenso4sNames[i]);
    slotsSaved = preferences.putUChar(("senso_slot" + String(i)).c_str(),
                                      monitoredSenso4sSlots[i]) > 0 && slotsSaved;
  }
  preferences.end();
  if (!airSelectionsSaved) {
    Serial.println("Ruuvi: could not save display selections");
    server.send(500, "text/plain", "Could not save sensor display selections");
    return;
  }
  if (!slotsSaved) {
    Serial.println("Senso4s: could not save display positions");
    server.send(500, "text/plain", "Could not save Senso4s display positions");
    return;
  }
  mqttDiscoveryPending = true;
  lastMqttDiscovery = 0;
  lastMqttPublish = 0;
  sendSaveResponse(server,
    "Saved " + String(monitoredRuuviCount) + " sensor(s) and " +
    String(monitoredSenso4sCount) + " Senso4s scale(s).");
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
    "<!doctype html><html><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'></head>"
    "<body><h1>Touchscreen calibration started</h1>"
    "<p id='s'>Touch each of the four targets shown on the LCD. This page "
    "returns to the main page after calibration is saved.</p>"
    "<p><a href='/'>Back to configuration</a></p><script>"
    "function poll(){fetch('/touch/status',{cache:'no-store'})"
    ".then(r=>r.json()).then(d=>{if(d.active){setTimeout(poll,1000);return}"
    "document.getElementById('s').textContent="
    "'Calibration saved. Returning to the main page in 5 seconds.';"
    "setTimeout(()=>location.replace('/'),5000)})"
    ".catch(()=>setTimeout(poll,2000))}poll();"
    "</script></body></html>");
}

void handleTouchCalibrationStatus() {
  if (!authenticateWebConfig(server)) return;
  server.send(200, "application/json",
    touchCalibrationActive ? "{\"active\":true}" : "{\"active\":false}");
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
  server.on("/touch/status", HTTP_GET, handleTouchCalibrationStatus);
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
  lcdEnvironmentConfigured = preferences.getBool("lcd_env_set", false);
  lcdCameraConfigured = preferences.getBool("lcd_cam_set", false);
  for (int i = 0; i < MAX_LCD_DEVICES; i++) {
    lcdEnvironmentIds[i] = preferences.getString(("lcd_env" + String(i)).c_str(), "");
    lcdCameraIds[i] = preferences.getString(("lcd_cam" + String(i)).c_str(), "");
  }
  mqttHost = preferences.getString("mqtt_host", "");
  mqttPort = preferences.getUShort("mqtt_port", 1883);
  mqttUsername = preferences.getString("mqtt_user", "");
  mqttPassword = preferences.getString("mqtt_pass", "");
  shellyBatteryIp = preferences.isKey("shelly_ip")
    ? preferences.getString("shelly_ip") : "";
  shellyChargingThreshold = preferences.isKey(SHELLY_THRESHOLD_KEY)
    ? preferences.getFloat(SHELLY_THRESHOLD_KEY,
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
    if (format == 6 && !preferences.getBool(("aircfg" + index).c_str(), false)) {
      monitoredRuuviMasks[target] = AIR_FIELDS_DEFAULT;
      monitoredAirDisplayMasks[target] = 0;
    }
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
    String slotKey = "senso_slot" + String(i);
    int preferredSlot = preferences.isKey(slotKey.c_str())
      ? preferences.getUChar(slotKey.c_str(), target) : target;
    int slot = resolveSenso4sSlot(preferredSlot, monitoredSenso4sSlots, target);
    if (slot != preferredSlot) {
      Serial.println("Senso4s: invalid or duplicate saved position; using available slot");
    }
    monitoredSenso4sSlots[target] = static_cast<uint8_t>(slot);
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
  display.setTextColor(TFT_WHITE, TFT_BLACK);
  drawBootingScreen("");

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
  if (portalMode && !portalSinglePage && !touchCalibrationActive && bootAddressUntil == 0 &&
      millis() - lastDisplayPageChange >= Config::DISPLAY_PAGE_MS) {
    portalDisplayPage++;
    lastDisplayPageChange = millis();
    drawSetupPortalPage();
  }

  if (!portalMode && bootAddressUntil == 0 &&
      millis() - lastClockCheck >= 1000) {
    lastClockCheck = millis();
    int clockPage = clockPageIndex();
    if (displayPageIndex == clockPage) {
      drawTimeValue();
      drawClockDetails();
    }
  }

  delay(10);
}
