#include "protect_privacy.h"
#include "web_response.h"

#include <ArduinoJson.h>
#include <BLEDevice.h>
#include <HTTPClient.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <esp_gap_bt_api.h>
#include <ping/ping_sock.h>
#include <lwip/inet.h>
#include <cstring>

namespace {
constexpr unsigned long BLE_SCAN_INTERVAL_MS = 10000;
constexpr unsigned long CLASSIC_SCAN_INTERVAL_MS = 20000;
constexpr unsigned long IP_PING_INTERVAL_MS = 2500;
constexpr unsigned long PRESENCE_CHECK_INTERVAL_MS = 5000;
constexpr uint8_t MISSES_BEFORE_RESTORE = 4;
constexpr unsigned long BLUETOOTH_PRESENCE_MS = 25000;
constexpr unsigned long IP_PRESENCE_MS = 40000;
constexpr unsigned long PROTECT_SESSION_TTL_MS = 5 * 60 * 1000;
constexpr unsigned long PRIVACY_RETRY_INITIAL_MS = 5000;
constexpr unsigned long PRIVACY_RETRY_MAX_MS = 5 * 60 * 1000;
constexpr unsigned long RETRY_AFTER_MAX_MS = 30 * 60 * 1000;
constexpr char MISSING_JSON_VALUE[] = "__missing__";

enum class HttpLineResult {
  Ok,
  TimedOut,
  Closed,
  Incomplete,
  TooLong
};

HttpLineResult readHttpLine(WiFiClientSecure& client, String& line,
                            unsigned long timeoutMs) {
  line = "";
  unsigned long started = millis();
  while (millis() - started < timeoutMs) {
    while (client.available()) {
      int value = client.read();
      if (value < 0) break;
      if (value == '\n') return HttpLineResult::Ok;
      if (value != '\r') {
        if (line.length() >= 1024) return HttpLineResult::TooLong;
        line += static_cast<char>(value);
      }
    }
    if (!client.connected()) {
      return line.isEmpty() ? HttpLineResult::Closed
                            : HttpLineResult::Incomplete;
    }
    delay(1);
  }
  return HttpLineResult::TimedOut;
}

const char* httpLineResultName(HttpLineResult result) {
  switch (result) {
    case HttpLineResult::Ok: return "complete line";
    case HttpLineResult::TimedOut: return "timed out";
    case HttpLineResult::Closed: return "connection closed";
    case HttpLineResult::Incomplete: return "connection closed mid-line";
    case HttpLineResult::TooLong: return "line exceeded 1024 bytes";
  }
  return "unknown read error";
}

String escapeHtml(const String& value) {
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

bool validMac(const String& value) {
  if (value.length() != 17) return false;
  for (int i = 0; i < 17; i++) {
    if (i == 2 || i == 5 || i == 8 || i == 11 || i == 14) {
      if (value[i] != ':') return false;
    } else if (!isxdigit(value[i])) {
      return false;
    }
  }
  return true;
}

bool validCameraId(const String& value) {
  if (value.isEmpty() || value.length() > 64) return false;
  for (size_t i = 0; i < value.length(); i++) {
    char ch = value[i];
    if (!isalnum(static_cast<unsigned char>(ch)) &&
        ch != '-' && ch != '_') return false;
  }
  return true;
}

bool validProtectHost(const String& value) {
  if (value.isEmpty()) return true;
  int colon = value.indexOf(':');
  if (colon >= 0) {
    if (colon == 0 || colon != value.lastIndexOf(':')) return false;
    String port = value.substring(colon + 1);
    if (port.isEmpty()) return false;
    for (size_t i = 0; i < port.length(); i++) {
      if (!isDigit(port[i])) return false;
    }
    long portNumber = port.toInt();
    if (portNumber < 1 || portNumber > 65535) return false;
  }
  for (size_t i = 0; i < (colon < 0 ? value.length() : colon); i++) {
    char ch = value[i];
    if (!isalnum(ch) && ch != '.' && ch != '-') return false;
  }
  return true;
}

bool parseList(const String& csv, String* output, int capacity,
               int& count, bool macAddresses, bool cameraIds) {
  count = 0;
  int start = 0;
  while (start < csv.length()) {
    int end = csv.indexOf(',', start);
    if (end < 0) end = csv.length();
    String item = csv.substring(start, end);
    item.trim();
    if (!item.isEmpty()) {
      if (macAddresses) {
        item.toLowerCase();
        if (!validMac(item)) return false;
      } else if (cameraIds && !validCameraId(item)) {
        return false;
      }

      bool duplicate = false;
      for (int i = 0; i < count; i++) {
        if (output[i].equalsIgnoreCase(item)) duplicate = true;
      }
      if (!duplicate) {
        if (count >= capacity) return false;
        output[count++] = item;
      }
    }
    start = end + 1;
  }
  return true;
}

String joinList(const String* values, int count) {
  String joined;
  for (int i = 0; i < count; i++) {
    if (i > 0) joined += ",";
    joined += values[i];
  }
  return joined;
}

String getHeaderCookie(const String& header) {
  if (header.isEmpty()) return "";
  int semicolon = header.indexOf(';');
  return semicolon < 0 ? header : header.substring(0, semicolon);
}

String getStringIfPresent(Preferences& preferences, const char* key,
                          const String& fallback = "") {
  return preferences.isKey(key) ? preferences.getString(key) : fallback;
}

class ProtectJsonReader {
public:
  ProtectJsonReader(WiFiClient& input, size_t length)
      : input_(input), length_(length) {}

  bool findCameras(JsonArray cameras, size_t& count, bool& found) {
    found = false;
    if (!expect('{')) return false;
    while (true) {
      if (!skipWhitespace()) return false;
      if (consume('}')) return true;
      String key;
      if (!readString(key) || !expect(':')) return false;
      if (key == "cameras") {
        found = true;
        return parseCameraCollection(cameras, count);
      }
      if (!skipValue() || !skipWhitespace()) return false;
      if (consume(',')) continue;
      if (consume('}')) return true;
      return false;
    }
  }

  size_t position() const { return position_; }
  size_t cameraEntries() const { return cameraEntries_; }
  size_t invalidCameraIds() const { return invalidCameraIds_; }

private:
  bool peek(char& value) {
    if (!hasPeek_) {
      if (position_ >= length_) return false;
      unsigned long started = millis();
      while (!input_.available()) {
        if (!input_.connected() || millis() - started >= 10000) return false;
        delay(1);
      }
      int next = input_.read();
      if (next < 0) return false;
      peeked_ = static_cast<char>(next);
      hasPeek_ = true;
    }
    value = peeked_;
    return true;
  }

  bool consume(char expected) {
    char value;
    return peek(value) && value == expected && get(value);
  }

  bool get(char& value) {
    if (!peek(value)) return false;
    hasPeek_ = false;
    position_++;
    return true;
  }

  bool skipWhitespace() {
    char value;
    while (peek(value) && value <= ' ') get(value);
    return true;
  }

  bool expect(char expected) {
    return skipWhitespace() && consume(expected);
  }

  bool appendCodePoint(String& value, uint32_t point) {
    if (point >= 0xD800 && point <= 0xDFFF) point = 0xFFFD;
    if (point <= 0x7F) {
      value += static_cast<char>(point);
    } else if (point <= 0x7FF) {
      value += static_cast<char>(0xC0 | (point >> 6));
      value += static_cast<char>(0x80 | (point & 0x3F));
    } else {
      value += static_cast<char>(0xE0 | (point >> 12));
      value += static_cast<char>(0x80 | ((point >> 6) & 0x3F));
      value += static_cast<char>(0x80 | (point & 0x3F));
    }
    return true;
  }

  bool readHexCodePoint(uint32_t& point) {
    point = 0;
    for (int i = 0; i < 4; i++) {
      char value;
      if (!get(value)) return false;
      int digit = value >= '0' && value <= '9' ? value - '0' :
        value >= 'a' && value <= 'f' ? value - 'a' + 10 :
        value >= 'A' && value <= 'F' ? value - 'A' + 10 : -1;
      if (digit < 0) return false;
      point = (point << 4) | static_cast<uint32_t>(digit);
    }
    return true;
  }

  bool readString(String& result) {
    if (!expect('"')) return false;
    result = "";
    char value;
    while (get(value)) {
      if (value == '"') return true;
      if (value != '\\') {
        result += value;
        continue;
      }
      if (!get(value)) return false;
      switch (value) {
        case '"': result += '"'; break;
        case '\\': result += '\\'; break;
        case '/': result += '/'; break;
        case 'b': result += '\b'; break;
        case 'f': result += '\f'; break;
        case 'n': result += '\n'; break;
        case 'r': result += '\r'; break;
        case 't': result += '\t'; break;
        case 'u': {
          uint32_t point;
          if (!readHexCodePoint(point)) return false;
          appendCodePoint(result, point);
          break;
        }
        default: return false;
      }
    }
    return false;
  }

  bool skipValue() {
    if (!skipWhitespace()) return false;
    char first;
    if (!peek(first)) return false;
    if (first == '"') {
      String ignored;
      return readString(ignored);
    }
    if (first == '{' || first == '[') {
      int depth = 0;
      bool inString = false;
      bool escaped = false;
      char value;
      while (get(value)) {
        if (inString) {
          if (escaped) escaped = false;
          else if (value == '\\') escaped = true;
          else if (value == '"') inString = false;
          continue;
        }
        if (value == '"') inString = true;
        else if (value == '{' || value == '[') depth++;
        else if (value == '}' || value == ']') {
          if (--depth == 0) return true;
          if (depth < 0) return false;
        }
      }
      return false;
    }

    size_t start = position_;
    while (peek(first)) {
      char value = first;
      if (value <= ' ' || value == ',' || value == '}' || value == ']') break;
      if (!get(value)) return false;
    }
    return position_ > start;
  }

  bool addCamera(JsonArray cameras, size_t& count, const String& id,
                 const String& name, const String& type) {
    cameraEntries_++;
    if (!validCameraId(id)) {
      invalidCameraIds_++;
      return true;
    }
    if (count < 32) {
      JsonObject camera = cameras.createNestedObject();
      camera["id"] = id;
      camera["name"] = name.isEmpty() ? id : name;
      if (!type.isEmpty()) camera["type"] = type;
    }
    count++;
    return true;
  }

  bool parseCameraObject(const String& fallbackId, JsonArray cameras,
                         size_t& count) {
    if (!expect('{')) return false;
    String id = fallbackId;
    String name;
    String type;
    while (true) {
      if (!skipWhitespace()) return false;
      if (consume('}')) return addCamera(cameras, count, id, name, type);

      String key;
      if (!readString(key) || !expect(':')) return false;
      if (key == "id" || key == "_id" || key == "cameraId" ||
          key == "name" || key == "type" || key == "model") {
        if (!skipWhitespace()) return false;
        char next;
        if (peek(next) && next == '"') {
          String value;
          if (!readString(value)) return false;
          if (key == "id" || key == "_id" || key == "cameraId") id = value;
          else if (key == "name") name = value;
          else type = value;
        } else if (!skipValue()) {
          return false;
        }
      } else if (!skipValue()) {
        return false;
      }

      if (!skipWhitespace()) return false;
      if (consume(',')) continue;
      if (consume('}')) return addCamera(cameras, count, id, name, type);
      return false;
    }
  }

  bool parseCameraCollection(JsonArray cameras, size_t& count) {
    if (!skipWhitespace()) return false;
    char first;
    if (!peek(first)) return false;
    if (first == 'n') {
      const char nullValue[] = "null";
      for (size_t i = 0; i < sizeof(nullValue) - 1; i++) {
        char value;
        if (!get(value) || value != nullValue[i]) return false;
      }
      return true;
    }
    if (!get(first)) return false;
    char collectionType = first;
    if (collectionType == '{') {
      while (true) {
        if (!skipWhitespace()) return false;
        if (consume('}')) return true;
        String id;
        if (!readString(id) || !expect(':') ||
            !parseCameraObject(id, cameras, count) || !skipWhitespace()) {
          return false;
        }
        if (consume(',')) continue;
        return consume('}');
      }
    }
    if (collectionType == '[') {
      while (true) {
        if (!skipWhitespace()) return false;
        if (consume(']')) return true;
        if (!parseCameraObject("", cameras, count) || !skipWhitespace()) return false;
        if (consume(',')) continue;
        return consume(']');
      }
    }
    return false;
  }

  WiFiClient& input_;
  size_t length_;
  size_t position_ = 0;
  size_t cameraEntries_ = 0;
  size_t invalidCameraIds_ = 0;
  bool hasPeek_ = false;
  char peeked_ = '\0';
};
}

ProtectPrivacy* ProtectPrivacy::instance_ = nullptr;

void ProtectPrivacy::begin() {
  instance_ = this;
  loadSettings();
  esp_err_t result = esp_bt_gap_register_callback(onClassicGapEvent);
  if (result == ESP_OK) {
    bluetoothReady_ = true;
  } else {
    Serial.printf("Protect: Classic Bluetooth callback registration failed: %s\n",
                  esp_err_to_name(result));
  }
}

void ProtectPrivacy::registerRoutes(WebServer& webServer) {
  server_ = &webServer;
  webServer.on("/privacy", HTTP_POST, [this]() { handleSave(); });
  webServer.on("/privacy/cameras", HTTP_GET, [this]() { handleCameraScan(); });
  webServer.on("/privacy/classic-scan", HTTP_POST,
               [this]() { handleClassicScanRequest(); });
  webServer.on("/privacy/classic-devices", HTTP_GET,
               [this]() { handleClassicDevices(); });
}

void ProtectPrivacy::loadSettings() {
  preferences_.begin("protect", true);
  host_ = getStringIfPresent(preferences_, "host");
  username_ = getStringIfPresent(preferences_, "user");
  password_ = getStringIfPresent(preferences_, "pass");
  String ipCsv = preferences_.isKey("ip_addrs")
    ? getStringIfPresent(preferences_, "ip_addrs")
    : getStringIfPresent(preferences_, "ip_addr");
  String cameraCsv = getStringIfPresent(preferences_, "cams");
  String bleCsv = getStringIfPresent(preferences_, "ble_macs");
  String classicCsv = getStringIfPresent(preferences_, "bt_macs");
  uint8_t savedOverrideMode = preferences_.getUChar("manual_mode", 0);
  preferences_.end();

  if (savedOverrideMode <= static_cast<uint8_t>(OverrideMode::PrivacyOff)) {
    overrideMode_ = static_cast<OverrideMode>(savedOverrideMode);
  } else {
    Serial.println("Protect: invalid saved manual override mode; using automatic");
  }
  manualOverridePending_ = overrideMode_ != OverrideMode::Automatic;
  if (!parseList(cameraCsv, cameraIds_, MAX_CAMERAS, cameraCount_, false, true)) {
    cameraCount_ = 0;
    Serial.println("Protect: saved camera list is invalid");
  }
  if (preferences_.begin("protect", true)) {
    for (int i = 0; i < cameraCount_; i++) {
      String key = "cam_name" + String(i);
      cameraNames_[i] = getStringIfPresent(preferences_, key.c_str());
    }
    preferences_.end();
  }
  if (!parseList(bleCsv, bleAddresses_, MAX_PRESENCE_ADDRESSES,
                 bleAddressCount_, true, false)) {
    bleAddressCount_ = 0;
    Serial.println("Protect: saved BLE address list is invalid");
  }
  if (!parseList(classicCsv, classicAddresses_, MAX_PRESENCE_ADDRESSES,
                 classicAddressCount_, true, false)) {
    classicAddressCount_ = 0;
    Serial.println("Protect: saved Classic Bluetooth list is invalid");
  }
  bleEnabled_ = bleAddressCount_ > 0;
  classicEnabled_ = classicAddressCount_ > 0;
  if (!parseList(ipCsv, ipAddresses_, MAX_PRESENCE_ADDRESSES,
                 ipAddressCount_, false, false)) {
    ipAddressCount_ = 0;
    Serial.println("Protect: saved IP target list is invalid");
  } else {
    for (int i = 0; i < ipAddressCount_; i++) {
      ip_addr_t parsedAddress;
      if (!ipaddr_aton(ipAddresses_[i].c_str(), &parsedAddress)) {
        ipAddressCount_ = 0;
        Serial.println("Protect: saved IP target is invalid");
        break;
      }
    }
  }
  ipEnabled_ = ipAddressCount_ > 0;
}

bool ProtectPrivacy::saveSettings() {
  if (!preferences_.begin("protect", false)) return false;
  auto putStringChecked = [this](const char* key, const String& value) {
    preferences_.putString(key, value);
    return preferences_.isKey(key) &&
      preferences_.getString(key, "\x01") == value;
  };
  bool stored = true;
  stored = putStringChecked("host", host_) && stored;
  stored = putStringChecked("user", username_) && stored;
  stored = putStringChecked("pass", password_) && stored;
  stored = preferences_.putBool("ble", bleEnabled_) && stored;
  stored = preferences_.putBool("classic", classicEnabled_) && stored;
  stored = preferences_.putBool("ip_on", ipEnabled_) && stored;
  stored = preferences_.putUChar(
    "manual_mode", static_cast<uint8_t>(overrideMode_)) > 0 && stored;
  stored = putStringChecked("ip_addrs",
    joinList(ipAddresses_, ipAddressCount_)) && stored;
  stored = putStringChecked("ip_addr",
    ipAddressCount_ > 0 ? ipAddresses_[0] : "") && stored;
  stored = putStringChecked("cams", joinList(cameraIds_, cameraCount_)) && stored;
  for (int i = 0; i < MAX_CAMERAS; i++) {
    String key = "cam_name" + String(i);
    String name = i < cameraCount_ ? cameraNames_[i] : "";
    stored = putStringChecked(key.c_str(), name) && stored;
  }
  stored = putStringChecked("ble_macs",
    joinList(bleAddresses_, bleAddressCount_)) && stored;
  stored = putStringChecked("bt_macs",
    joinList(classicAddresses_, classicAddressCount_)) && stored;
  preferences_.end();
  return stored;
}

int ProtectPrivacy::controlledCameraCount() const {
  return cameraCount_;
}

String ProtectPrivacy::controlledCameraId(int index) const {
  if (index < 0 || index >= cameraCount_) return "";
  return cameraIds_[index];
}

String ProtectPrivacy::controlledCameraName(int index) const {
  if (index < 0 || index >= cameraCount_) return "";
  return cameraNames_[index].isEmpty() ? cameraIds_[index] : cameraNames_[index];
}

uint32_t ProtectPrivacy::cameraStatusRevision() const {
  return cameraStatusRevision_;
}

bool ProtectPrivacy::isBleAddressSelected(const String& address) const {
  for (int i = 0; i < bleAddressCount_; i++) {
    if (bleAddresses_[i].equalsIgnoreCase(address)) return true;
  }
  return false;
}

bool ProtectPrivacy::getCameraStatus(int index, String& name, String& status) {
  if (index < 0 || index >= cameraCount_) {
    name = "";
    status = "Status unavailable: invalid camera";
    return false;
  }
  name = cameraNames_[index].isEmpty()
    ? cameraIds_[index] : cameraNames_[index];
  if (WiFi.status() != WL_CONNECTED) {
    status = "Status unavailable: Wi-Fi is offline";
    return false;
  }
  if (host_.isEmpty() || username_.isEmpty() || password_.isEmpty()) {
    status = "Status unavailable: configure Protect credentials first";
    return false;
  }

  DynamicJsonDocument camera(8192);
  String response;
  if (!getCamera(cameraIds_[index], camera, response)) {
    status = response.isEmpty()
      ? "Status unavailable: Protect request failed"
      : "Status unavailable: " + response;
    return false;
  }

  String reportedName = camera["name"] | "";
  if (!reportedName.isEmpty()) name = reportedName;
  bool hasZoneData = camera["privacyZones"].is<JsonArray>();
  JsonArray zones = camera["privacyZones"].as<JsonArray>();
  int micVolume = camera["micVolume"] | -1;
  if (!hasZoneData || micVolume < 0) {
    Serial.printf("Protect: camera %s status incomplete (privacyZones=%s, micVolume=%d)\n",
                  cameraIds_[index].c_str(),
                  hasZoneData ? "present" : "missing", micVolume);
    status = "Status incomplete: privacy data is missing";
    return false;
  }
  if (zones.size() > 0 && micVolume == 0) {
    status = "Privacy on; microphone muted";
  } else if (zones.size() == 0 && micVolume > 0) {
    status = "Privacy off; microphone volume " + String(micVolume);
  } else {
    status = "Mixed state: " + String(zones.size()) +
      " privacy zone(s), microphone volume " + String(micVolume);
  }
  return true;
}

String ProtectPrivacy::controlModeLabel() const {
  if (overrideMode_ == OverrideMode::PrivacyOn) return "FORCED ON";
  if (overrideMode_ == OverrideMode::PrivacyOff) return "FORCED OFF";
  return "AUTOMATIC";
}

bool ProtectPrivacy::setManualPrivacy(bool enabled, String& error) {
  if (cameraCount_ == 0) {
    error = "Select at least one controlled camera first";
    return false;
  }
  OverrideMode previousMode = overrideMode_;
  bool previousPending = manualOverridePending_;
  overrideMode_ = enabled ? OverrideMode::PrivacyOn : OverrideMode::PrivacyOff;
  manualOverridePending_ = true;
  resetPrivacyRetry();
  if (!saveSettings()) {
    overrideMode_ = previousMode;
    manualOverridePending_ = previousPending;
    error = "Could not save the requested override mode";
    return false;
  }

  bool applied = enabled ? enablePrivacy() : disablePrivacy();
  if (!applied) {
    schedulePrivacyRetry();
    error = enabled ? "Privacy-on override saved; camera updates will retry"
                    : "Privacy-off override saved; camera restore will retry";
    return false;
  }
  manualOverridePending_ = false;
  resetPrivacyRetry();
  error = "";
  return true;
}

bool ProtectPrivacy::setAutomaticMode(String& error) {
  overrideMode_ = OverrideMode::Automatic;
  manualOverridePending_ = false;
  consecutiveMisses_ = 0;
  lastPresenceCheck_ = 0;
  resetPrivacyRetry();
  if (!saveSettings()) {
    error = "Automatic mode selected, but the mode could not be saved";
    return false;
  }
  error = "";
  return true;
}

bool ProtectPrivacy::prepareForFactoryReset(String& error) {
  if (!disablePrivacy()) {
    error = "Could not restore saved Protect camera settings; factory reset was not performed";
    return false;
  }
  error = "";
  return true;
}

String ProtectPrivacy::settingsHtml(const String& bleCandidatesHtml) const {
  String bleListHtml;
  for (int i = 0; i < bleAddressCount_; i++) {
    bleListHtml += "<label class='presence-item'><input type='checkbox' "
      "name='ble_address' value='" + escapeHtml(bleAddresses_[i]) +
      "' checked> " + escapeHtml(bleAddresses_[i]) + "</label>";
  }
  if (bleAddressCount_ == 0) {
    bleListHtml = "<p>No BLE addresses selected yet.</p>";
  }

  String classicListHtml;
  for (int i = 0; i < classicAddressCount_; i++) {
    classicListHtml += "<label class='presence-item'><input type='checkbox' "
      "name='classic_address' value='" + escapeHtml(classicAddresses_[i]) +
      "' checked> " + escapeHtml(classicAddresses_[i]) + "</label>";
  }
  int newClassicCandidateCount = 0;
  String classicCandidatesHtml;
  for (int i = 0; i < classicCandidateCount_; i++) {
    bool alreadyListed = false;
    for (int j = 0; j < classicAddressCount_; j++) {
      if (classicCandidates_[i].address.equalsIgnoreCase(classicAddresses_[j])) {
        alreadyListed = true;
        break;
      }
    }
    if (alreadyListed) continue;
    newClassicCandidateCount++;
    classicCandidatesHtml += "<label class='presence-item'><input type='checkbox' "
      "name='classic_address' value='" +
      escapeHtml(classicCandidates_[i].address) + "'> " +
      escapeHtml(classicCandidates_[i].address) +
      (classicCandidates_[i].name.isEmpty()
        ? "" : " | " + escapeHtml(classicCandidates_[i].name)) +
      " | " + String(classicCandidates_[i].rssi) + " dBm</label>";
  }
  if (classicAddressCount_ == 0) {
    classicListHtml = "<p>No Classic Bluetooth devices selected.</p>";
  }
  if (newClassicCandidateCount == 0) {
    classicCandidatesHtml = "<p>No new Classic Bluetooth devices found.</p>";
  }

  String ipAddressesCsv = escapeHtml(joinList(ipAddresses_, ipAddressCount_));

  String cameraListHtml;
  for (int i = 0; i < cameraCount_; i++) {
    String cameraName = cameraNames_[i].isEmpty()
      ? cameraIds_[i] : cameraNames_[i];
    cameraListHtml += "<label class='presence-item'><input type='checkbox' "
      "name='camera_id' value='" + escapeHtml(cameraIds_[i]) +
      "' data-camera-name='" + escapeHtml(cameraName) +
      "' checked> " + escapeHtml(cameraName) + " (ID: " +
      escapeHtml(cameraIds_[i]) +
      ")</label>";
  }
  if (cameraCount_ == 0) {
    cameraListHtml = "<p>Discover cameras to choose which ones to control.</p>";
  }

  String cameraLimitWarning = cameraCount_ > MAX_SELECTABLE_CAMERAS
    ? "<p>More than two cameras are currently selected. All remain controlled "
      "until you save a selection of at most two.</p>"
    : "";
  String html =
    "<form class='protect-form' id='protect-form' action='/privacy' method='post'>"
    "<section class='setup-page page-protect'>"
    "<h2>UniFi Protect privacy</h2>"
    "<p>Controller state: <strong>" +
    String(privacyActive_ ? "privacy active" : "inactive") +
    "</strong>; selected cameras: " + String(cameraCount_) + ".</p>"
    + cameraLimitWarning +
    "<label>Protect console host (IP or DNS name, optional :port)<br><input "
    "name='host' maxlength='120' placeholder='192.168.1.1' value='" +
    escapeHtml(host_) + "'></label><br>"
    "<label>Protect username<br><input name='username' maxlength='120' "
    "value='" + escapeHtml(username_) + "'></label><br>"
    "<label>Protect password<br><input name='password' type='password' "
    "maxlength='120' placeholder='Leave blank to keep saved password'></label> "
    "<label><input type='checkbox' name='clear_password' value='1'> Clear saved password</label><br>"
    "</section>"
    "<section class='setup-page page-presence'><h2>Presence monitoring</h2>"
    "<p>When any enabled presence source is detected, selected cameras enter "
    "full-frame privacy and mute their microphones. Four consecutive misses "
    "restore saved camera settings. Select cameras on the UniFi Protect page "
    "before enabling a presence source.</p>"
    "<fieldset><legend>BLE presence</legend>"
    "<p>Select monitored devices. No BLE devices are scanned when none are selected.</p>"
    "<div id='ble-address-list' class='presence-list'>" + bleListHtml + "</div>" +
    bleCandidatesHtml + "</fieldset>"
    "<fieldset><legend>Classic Bluetooth presence</legend>"
    "<p>Selected devices are listed above. Expand nearby devices to add one; "
    "no Classic Bluetooth scan runs without a selected address. "
    "The scan list holds up to 32 devices.</p>"
    "<div id='classic-address-list' class='presence-list'>" + classicListHtml + "</div>"
    "<details><summary>Nearby Classic Bluetooth devices (" +
    String(newClassicCandidateCount) + ")</summary>"
    "<div id='classic-candidates' class='presence-list'>" +
    classicCandidatesHtml + "</div>"
    "</details>"
    "</fieldset>"
    "<fieldset><legend>IP ping presence</legend>"
    "<label>IP addresses (comma-separated)<br><input name='ip_addresses' "
    "maxlength='600' value='" + ipAddressesCsv +
    "' placeholder='192.168.1.50, 192.168.1.51'></label>"
    "<p>Leave empty for no IP pings. Up to twelve addresses are supported.</p>"
    "</fieldset><button type='submit'>Save presence settings</button></section>"
    "<section class='setup-page page-protect'>"
    "<fieldset><legend>Protect cameras (select up to two)</legend>"
    "<p>Selecting a third camera replaces the oldest selection.</p>"
    "<input type='hidden' name='camera_names' id='camera-names' value='{}'>"
    "<button type='button' onclick='discoverProtectCameras(this)'>"
    "Discover cameras</button>"
    "<p id='protect-camera-status'>Select or discover cameras to control.</p>"
    "<p id='protect-camera-count' aria-live='polite'></p>"
    "<div id='protect-cameras' class='presence-list'>" + cameraListHtml + "</div>"
    "<script>let cameraOrder=Array.from(document.querySelectorAll(\"#protect-cameras input[name='camera_id']:checked\"),x=>x.value);"
    "function updateCameraCount(){document.getElementById('protect-camera-count').textContent="
    "cameraOrder.length+' / 2 cameras selected'+(cameraOrder.length>2?' - reduce to two before saving.':'')}"
    "updateCameraCount();"
    "async function discoverProtectCameras(button){"
    "const box=document.getElementById('protect-cameras');"
    "const status=document.getElementById('protect-camera-status');"
    "const selected=new Set();"
    "const selectedNames=new Map();"
    "box.querySelectorAll(\"input[name='camera_id']\").forEach(x=>selectedNames.set(x.value,x.dataset.cameraName||''));"
    "box.querySelectorAll(\"input[name='camera_id']:checked\").forEach(x=>selected.add(x.value));"
    "button.disabled=true;status.textContent='Discovering Protect cameras...';"
    "try{const r=await fetch('/privacy/cameras');const d=await r.json();"
    "if(!r.ok)throw new Error(d.error||'Camera discovery failed');"
    "box.textContent='';const found=new Set();"
    "const appendCamera=(id,name,checked)=>{const label=document.createElement('label');"
    "label.className='presence-item';const input=document.createElement('input');"
    "input.type='checkbox';input.name='camera_id';input.value=id;input.checked=checked;"
    "input.dataset.cameraName=name;"
    "label.appendChild(input);label.appendChild(document.createTextNode(' '+name+' (ID: '+id+')'));"
    "box.appendChild(label)};"
    "for(const c of d.cameras){found.add(c.id);"
    "appendCamera(c.id,c.name||'Unnamed camera',selected.has(c.id))}"
    "selected.forEach(id=>{if(!found.has(id))appendCamera(id,selectedNames.get(id)||'Saved camera',true)});"
    "status.textContent=d.cameras.length+' cameras found. Select up to two.';"
    "}catch(e){status.textContent=e.message}finally{button.disabled=false}}"
    "document.getElementById('protect-form').addEventListener('submit',e=>{"
    "const names={};const box=document.getElementById('protect-cameras');"
    "const selected=box.querySelectorAll(\"input[name='camera_id']:checked\");"
    "if(selected.length>2){e.preventDefault();"
    "document.getElementById('protect-camera-status').textContent='Select no more than two cameras.';"
    "alert('Select at most two cameras on the UniFi Protect page before saving.');return}"
    "selected.forEach(x=>names[x.value]=x.dataset.cameraName||'');"
    "document.getElementById('camera-names').value=JSON.stringify(names)});"
    "document.getElementById('protect-cameras').addEventListener('change',e=>{"
    "const box=document.getElementById('protect-cameras');"
    "const input=e.target;if(input.name!=='camera_id')return;"
    "cameraOrder=cameraOrder.filter(id=>id!==input.value);"
    "if(input.checked){cameraOrder.push(input.value);"
    "while(cameraOrder.length>2){const oldest=cameraOrder.shift();"
    "box.querySelectorAll(\"input[name='camera_id']\").forEach(x=>{if(x.value===oldest)x.checked=false})}}"
    "updateCameraCount()});"
    "</script></fieldset>"
    "<button type='submit'>Save Protect settings</button>"
    "<p>Credentials are sent over plain HTTP on the local network and stored "
    "in device NVS. Use only on a trusted LAN; do not expose this page to the "
    "internet.</p></section></form>";
  return html;
}

bool ProtectPrivacy::shouldScanBle() const {
  return bleEnabled_ && bleAddressCount_ > 0 &&
    !classicScanInProgress_ &&
    (lastBleScan_ == 0 || millis() - lastBleScan_ >= BLE_SCAN_INTERVAL_MS);
}

bool ProtectPrivacy::bluetoothScanBusy() const {
  return classicScanInProgress_;
}

void ProtectPrivacy::bleScanComplete() {
  lastBleScan_ = millis();
}

void ProtectPrivacy::observeBleAddress(const String& address) {
  String normalized = address;
  normalized.toLowerCase();
  for (int i = 0; i < bleAddressCount_; i++) {
    if (normalized == bleAddresses_[i]) {
      lastBleSeen_ = millis();
      return;
    }
  }
}

bool ProtectPrivacy::isPresenceConfigured() const {
  return (bleEnabled_ && bleAddressCount_ > 0) ||
    (classicEnabled_ && classicAddressCount_ > 0) ||
    (ipEnabled_ && ipAddressCount_ > 0);
}

bool ProtectPrivacy::isPresent(unsigned long now) const {
  if ((bleEnabled_ && bleAddressCount_ > 0 && lastBleSeen_ > 0 &&
       now - lastBleSeen_ < BLUETOOTH_PRESENCE_MS) ||
    (classicEnabled_ && classicAddressCount_ > 0 && lastClassicSeen_ > 0 &&
     now - lastClassicSeen_ < BLUETOOTH_PRESENCE_MS)) return true;
  if (!ipEnabled_) return false;
  for (int i = 0; i < ipAddressCount_; i++) {
    if (lastIpSeen_[i] > 0 && now - lastIpSeen_[i] < IP_PRESENCE_MS) {
      return true;
    }
  }
  return false;
}

bool ProtectPrivacy::privacyRetryDue(unsigned long now) const {
  return nextPrivacyAttempt_ == 0 ||
    static_cast<int32_t>(now - nextPrivacyAttempt_) >= 0;
}

void ProtectPrivacy::schedulePrivacyRetry() {
  unsigned long delayMs = privacyRetryDelayMs_;
  if (protectRetryAfterMs_ > delayMs) delayMs = protectRetryAfterMs_;
  protectRetryAfterMs_ = 0;
  nextPrivacyAttempt_ = millis() + delayMs;
  if (privacyRetryDelayMs_ >= PRIVACY_RETRY_MAX_MS / 2) {
    privacyRetryDelayMs_ = PRIVACY_RETRY_MAX_MS;
  } else {
    privacyRetryDelayMs_ *= 2;
  }
  Serial.printf("Protect: retry scheduled in %lu seconds\n", delayMs / 1000);
}

void ProtectPrivacy::resetPrivacyRetry() {
  nextPrivacyAttempt_ = 0;
  privacyRetryDelayMs_ = PRIVACY_RETRY_INITIAL_MS;
  protectRetryAfterMs_ = 0;
}

void ProtectPrivacy::loop() {
  if (pingFinished_ && pingSession_ != nullptr) {
    esp_ping_delete_session(pingSession_);
    pingSession_ = nullptr;
    pingFinished_ = false;
  }

  unsigned long now = millis();
  if (classicEnabled_ && classicAddressCount_ > 0 && bluetoothReady_ &&
      !classicScanInProgress_ &&
      (lastClassicScan_ == 0 ||
       now - lastClassicScan_ >= CLASSIC_SCAN_INTERVAL_MS)) {
    startClassicScan();
  }
  if (ipEnabled_ && ipAddressCount_ > 0 && pingSession_ == nullptr &&
      (lastPing_ == 0 || now - lastPing_ >= IP_PING_INTERVAL_MS)) {
    startIpPing();
  }
  if (overrideMode_ != OverrideMode::Automatic) {
    if (cameraCount_ == 0) return;
    bool desiredPrivacy = overrideMode_ == OverrideMode::PrivacyOn;
    if (manualOverridePending_ && privacyRetryDue(now)) {
      bool success = desiredPrivacy ? enablePrivacy() : disablePrivacy();
      if (!success) {
        schedulePrivacyRetry();
        Serial.println("Protect: manual camera override failed; will retry");
      } else {
        manualOverridePending_ = false;
        resetPrivacyRetry();
      }
    }
    return;
  }
  if (now - lastPresenceCheck_ < PRESENCE_CHECK_INTERVAL_MS) return;
  lastPresenceCheck_ = now;

  if (!isPresenceConfigured()) {
    consecutiveMisses_ = MISSES_BEFORE_RESTORE;
    if (!privacyRetryDue(now)) return;
    if (!disablePrivacy()) {
      schedulePrivacyRetry();
      Serial.println("Protect: camera restoration will be retried");
    } else {
      resetPrivacyRetry();
    }
    return;
  }

  if (isPresent(now)) {
    consecutiveMisses_ = 0;
    if (!privacyActive_ && privacyRetryDue(now)) {
      if (!enablePrivacy()) {
        schedulePrivacyRetry();
        Serial.println("Protect: privacy activation failed; will retry");
      } else {
        resetPrivacyRetry();
      }
    }
    return;
  }

  if (consecutiveMisses_ < MISSES_BEFORE_RESTORE) consecutiveMisses_++;
  if (consecutiveMisses_ >= MISSES_BEFORE_RESTORE && privacyRetryDue(now)) {
    if (!disablePrivacy()) {
      schedulePrivacyRetry();
      Serial.println("Protect: camera restoration will be retried");
    } else {
      resetPrivacyRetry();
    }
  }
}

void ProtectPrivacy::startClassicScan() {
  esp_err_t result = esp_bt_gap_start_discovery(
    ESP_BT_INQ_MODE_GENERAL_INQUIRY, 4, 0);
  if (result == ESP_OK) {
    classicScanInProgress_ = true;
    lastClassicScan_ = millis();
  } else {
    Serial.printf("Protect: Classic Bluetooth scan failed: %s\n",
                  esp_err_to_name(result));
    lastClassicScan_ = millis();
  }
}

void ProtectPrivacy::startIpPing() {
  if (WiFi.status() != WL_CONNECTED) {
    lastPing_ = millis();
    return;
  }
  if (ipAddressCount_ == 0) return;
  if (ipPingIndex_ >= ipAddressCount_) ipPingIndex_ = 0;
  activeIpPingIndex_ = ipPingIndex_;
  ipPingIndex_ = (ipPingIndex_ + 1) % ipAddressCount_;
  ip_addr_t target;
  if (!ipaddr_aton(ipAddresses_[activeIpPingIndex_].c_str(), &target)) {
    Serial.println("Protect: configured presence target is not a valid IP");
    lastPing_ = millis();
    return;
  }

  esp_ping_config_t config = ESP_PING_DEFAULT_CONFIG();
  config.count = 1;
  config.interval_ms = 1000;
  config.timeout_ms = 1500;
  config.target_addr = target;
  esp_ping_callbacks_t callbacks = {};
  callbacks.cb_args = this;
  callbacks.on_ping_success = onPingSuccess;
  callbacks.on_ping_timeout = onPingTimeout;
  callbacks.on_ping_end = onPingEnd;

  esp_err_t result = esp_ping_new_session(&config, &callbacks, &pingSession_);
  if (result != ESP_OK) {
    pingSession_ = nullptr;
    Serial.printf("Protect: could not create IP ping session: %s\n",
                  esp_err_to_name(result));
    lastPing_ = millis();
    return;
  }
  result = esp_ping_start(pingSession_);
  if (result != ESP_OK) {
    Serial.printf("Protect: could not start IP ping session: %s\n",
                  esp_err_to_name(result));
    esp_ping_delete_session(pingSession_);
    pingSession_ = nullptr;
  }
  lastPing_ = millis();
}

void ProtectPrivacy::onPingSuccess(esp_ping_handle_t, void* args) {
  ProtectPrivacy* self = static_cast<ProtectPrivacy*>(args);
  if (self->activeIpPingIndex_ >= 0 &&
      self->activeIpPingIndex_ < self->ipAddressCount_) {
    self->lastIpSeen_[self->activeIpPingIndex_] = millis();
  }
}

void ProtectPrivacy::onPingTimeout(esp_ping_handle_t, void* args) {
  (void)args;
}

void ProtectPrivacy::onPingEnd(esp_ping_handle_t, void* args) {
  ProtectPrivacy* self = static_cast<ProtectPrivacy*>(args);
  self->pingFinished_ = true;
}

void ProtectPrivacy::onClassicGapEvent(esp_bt_gap_cb_event_t event,
                                       esp_bt_gap_cb_param_t* param) {
  if (instance_ == nullptr || param == nullptr) return;
  if (event == ESP_BT_GAP_DISC_RES_EVT) {
    char address[18];
    snprintf(address, sizeof(address), "%02x:%02x:%02x:%02x:%02x:%02x",
      param->disc_res.bda[0], param->disc_res.bda[1], param->disc_res.bda[2],
      param->disc_res.bda[3], param->disc_res.bda[4], param->disc_res.bda[5]);
    String found(address);
    String name;
    int rssi = 0;
    for (int i = 0; i < param->disc_res.num_prop; i++) {
      esp_bt_gap_dev_prop_t& property = param->disc_res.prop[i];
      if (property.type == ESP_BT_GAP_DEV_PROP_BDNAME && property.val != nullptr) {
        char nameBuffer[ESP_BT_GAP_MAX_BDNAME_LEN + 1] = {};
        size_t length = property.len;
        if (length > ESP_BT_GAP_MAX_BDNAME_LEN) {
          length = ESP_BT_GAP_MAX_BDNAME_LEN;
        }
        memcpy(nameBuffer, property.val, length);
        name = String(nameBuffer);
      } else if (property.type == ESP_BT_GAP_DEV_PROP_RSSI &&
                 property.val != nullptr && property.len >= sizeof(int8_t)) {
        rssi = *static_cast<int8_t*>(property.val);
      }
    }
    int candidateIndex = -1;
    for (int i = 0; i < instance_->classicCandidateCount_; i++) {
      if (instance_->classicCandidates_[i].address.equalsIgnoreCase(found)) {
        candidateIndex = i;
        break;
      }
    }
    if (candidateIndex < 0 &&
        instance_->classicCandidateCount_ < 32) {
      candidateIndex = instance_->classicCandidateCount_++;
    }
    if (candidateIndex >= 0) {
      instance_->classicCandidates_[candidateIndex].address = found;
      instance_->classicCandidates_[candidateIndex].name = name;
      instance_->classicCandidates_[candidateIndex].rssi = rssi;
    }
    for (int i = 0; i < instance_->classicAddressCount_; i++) {
      if (found.equalsIgnoreCase(instance_->classicAddresses_[i])) {
        instance_->lastClassicSeen_ = millis();
        break;
      }
    }
  } else if (event == ESP_BT_GAP_DISC_STATE_CHANGED_EVT &&
             param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED) {
    instance_->classicScanInProgress_ = false;
  }
}

void ProtectPrivacy::handleSave() {
  if (!authenticateWebConfig(*server_)) return;
  String newHost = server_->arg("host");
  String newUsername = server_->arg("username");
  newHost.trim();
  newUsername.trim();
  if (!validProtectHost(newHost)) {
    server_->send(400, "text/plain", "Invalid Protect host or port");
    return;
  }
  String newPassword = password_;
  if (server_->hasArg("clear_password")) newPassword = "";
  else if (server_->hasArg("password") && !server_->arg("password").isEmpty()) {
    newPassword = server_->arg("password");
  }

  String newCameras[MAX_CAMERAS];
  String newBleAddresses[MAX_PRESENCE_ADDRESSES];
  String newClassicAddresses[MAX_PRESENCE_ADDRESSES];
  String newIpAddresses[MAX_PRESENCE_ADDRESSES];
  int newCameraCount = 0;
  int newBleCount = 0;
  int newClassicCount = 0;
  int newIpCount = 0;
  auto collectArguments = [this](const char* name) {
    String values;
    for (int i = 0; i < server_->args(); i++) {
      if (server_->argName(i) != name) continue;
      if (!values.isEmpty()) values += ',';
      values += server_->arg(i);
    }
    return values;
  };
  String submittedCameraIds = server_->arg("camera_ids");
  if (!server_->hasArg("camera_ids")) {
    submittedCameraIds = collectArguments("camera_id");
  }
  if (!parseList(submittedCameraIds, newCameras, MAX_SELECTABLE_CAMERAS,
                 newCameraCount, false, true)) {
    server_->send(400, "text/plain", "Invalid camera list (maximum two)");
    return;
  }
  String newCameraNames[MAX_CAMERAS];
  DynamicJsonDocument cameraNameDocument(2048);
  if (server_->hasArg("camera_names")) {
    DeserializationError nameParseError = deserializeJson(
      cameraNameDocument, server_->arg("camera_names"));
    if (nameParseError || !cameraNameDocument.is<JsonObject>()) {
      server_->send(400, "text/plain", "Invalid camera-name data");
      return;
    }
  }
  JsonObject cameraNameMap = cameraNameDocument.as<JsonObject>();
  for (int i = 0; i < newCameraCount; i++) {
    newCameraNames[i] = cameraNameMap[newCameras[i]] | "";
    if (newCameraNames[i].isEmpty()) {
      for (int j = 0; j < cameraCount_; j++) {
        if (cameraIds_[j] == newCameras[i]) {
          newCameraNames[i] = cameraNames_[j];
          break;
        }
      }
    }
    if (newCameraNames[i].isEmpty()) newCameraNames[i] = newCameras[i];
  }
  String submittedBleAddresses = collectArguments("ble_address");
  if (!server_->hasArg("ble_address")) {
    submittedBleAddresses = server_->arg("ble_addresses");
  }
  if (!parseList(submittedBleAddresses, newBleAddresses,
                 MAX_PRESENCE_ADDRESSES, newBleCount, true, false)) {
    server_->send(400, "text/plain", "Invalid BLE address list (maximum twelve)");
    return;
  }
  String submittedClassicAddresses = collectArguments("classic_address");
  if (!server_->hasArg("classic_address")) {
    submittedClassicAddresses = server_->arg("classic_addresses");
  }
  if (!parseList(submittedClassicAddresses, newClassicAddresses,
                 MAX_PRESENCE_ADDRESSES, newClassicCount, true, false)) {
    server_->send(400, "text/plain",
                  "Invalid Classic Bluetooth address list (maximum twelve)");
    return;
  }

  String submittedIpAddresses = server_->hasArg("ip_addresses")
    ? server_->arg("ip_addresses") : collectArguments("ip_address");
  if (!parseList(submittedIpAddresses, newIpAddresses,
                 MAX_PRESENCE_ADDRESSES, newIpCount, false, false)) {
    server_->send(400, "text/plain", "Invalid IP target list (maximum twelve)");
    return;
  }
  for (int i = 0; i < newIpCount; i++) {
    ip_addr_t parsedAddress;
    if (!ipaddr_aton(newIpAddresses[i].c_str(), &parsedAddress)) {
      server_->send(400, "text/plain", "Enter a valid IP address for ping");
      return;
    }
  }
  if (newCameraCount > 0 &&
      (newHost.isEmpty() || newUsername.isEmpty() || newPassword.isEmpty())) {
    server_->send(400, "text/plain",
                  "Protect host, username, password, and camera IDs are required");
    return;
  }

  bool credentialsChanged = newHost != host_ || newUsername != username_ ||
    newPassword != password_;
  bool newBleEnabled = newBleCount > 0;
  bool newClassicEnabled = newClassicCount > 0;
  bool newIpEnabled = newIpCount > 0;
  if ((newBleEnabled && newBleCount == 0) ||
      (newClassicEnabled && newClassicCount == 0)) {
    server_->send(400, "text/plain",
                  "Each enabled presence source needs at least one target");
    return;
  }
  if (((newBleEnabled && newBleCount > 0) ||
       (newClassicEnabled && newClassicCount > 0) ||
       (newIpEnabled && newIpCount > 0)) &&
      newCameraCount == 0) {
    server_->send(400, "text/plain",
                  "Select at least one camera before enabling a presence source");
    return;
  }
  if (privacyActive_ && !disablePrivacy()) {
    server_->send(502, "text/plain",
                  "Could not restore camera settings; Protect settings were not changed");
    return;
  }
  if (credentialsChanged) {
    for (int i = 0; i < MAX_CAMERAS; i++) {
      String snapshotId;
      preferences_.begin("protect", true);
      snapshotId = getStringIfPresent(
        preferences_, ("orig_id" + String(i)).c_str());
      preferences_.end();
      if (!snapshotId.isEmpty() && !restoreCamera(snapshotId)) {
        server_->send(502, "text/plain",
                      "Could not restore saved camera settings; credentials were not changed");
        return;
      }
    }
  } else {
    for (int i = 0; i < cameraCount_; i++) {
      bool retained = false;
      for (int j = 0; j < newCameraCount; j++) {
        if (cameraIds_[i] == newCameras[j]) retained = true;
      }
      if (!retained && !restoreCamera(cameraIds_[i])) {
        server_->send(502, "text/plain",
                      "Could not restore a removed camera; settings were not changed");
        return;
      }
    }
  }

  host_ = newHost;
  username_ = newUsername;
  password_ = newPassword;
  if (credentialsChanged) {
    protectSessionCookie_ = "";
    protectCsrfToken_ = "";
    protectSessionStarted_ = 0;
  }
  resetPrivacyRetry();
  cameraCount_ = newCameraCount;
  bleAddressCount_ = newBleCount;
  classicAddressCount_ = newClassicCount;
  ipAddressCount_ = newIpCount;
  for (int i = 0; i < cameraCount_; i++) {
    cameraIds_[i] = newCameras[i];
    cameraNames_[i] = newCameraNames[i];
  }
  manualOverridePending_ = overrideMode_ != OverrideMode::Automatic;
  resetPrivacyRetry();
  for (int i = 0; i < bleAddressCount_; i++) bleAddresses_[i] = newBleAddresses[i];
  for (int i = 0; i < classicAddressCount_; i++) {
    classicAddresses_[i] = newClassicAddresses[i];
  }
  for (int i = 0; i < ipAddressCount_; i++) ipAddresses_[i] = newIpAddresses[i];
  for (int i = 0; i < MAX_PRESENCE_ADDRESSES; i++) lastIpSeen_[i] = 0;
  ipPingIndex_ = 0;
  activeIpPingIndex_ = 0;
  bleEnabled_ = newBleEnabled;
  classicEnabled_ = newClassicEnabled;
  ipEnabled_ = newIpEnabled;
  consecutiveMisses_ = 0;
  lastBleSeen_ = 0;
  lastClassicSeen_ = 0;
  if (!saveSettings()) {
    Serial.println("Protect: failed to save settings to NVS");
    server_->send(500, "text/plain",
                  "Settings are active but could not be saved to NVS");
    return;
  }
  sendSaveResponse(*server_, "Protect privacy settings saved.");
}

void ProtectPrivacy::handleCameraScan() {
  if (!authenticateWebConfig(*server_)) return;
  if (WiFi.status() != WL_CONNECTED) {
    server_->send(503, "application/json", "{\"error\":\"Wi-Fi is offline\"}");
    return;
  }
  if (host_.isEmpty() || username_.isEmpty() || password_.isEmpty()) {
    server_->send(400, "application/json",
                  "{\"error\":\"Save Protect host and credentials first\"}");
    return;
  }

  DynamicJsonDocument output(12000);
  JsonArray cameras = output.createNestedArray("cameras");
  size_t count = 0;
  bool found = false;
  String response;
  int statusCode = 0;
  if (!protectRequest("GET", "/proxy/protect/api/bootstrap", "", response,
                      statusCode, &cameras, &count, &found)) {
    DynamicJsonDocument errorDocument(512);
    errorDocument["error"] = response.isEmpty()
      ? "Protect request failed without an HTTP response"
      : response;
    errorDocument["http_status"] = statusCode;
    String errorJson;
    serializeJson(errorDocument, errorJson);
    server_->send(502, "application/json", errorJson);
    return;
  }

  if (!found || count == 0) {
    server_->send(502, "application/json",
      "{\"error\":\"Protect bootstrap contained no cameras\"}");
    return;
  }
  String json;
  serializeJson(output, json);
  server_->send(200, "application/json", json);
}

void ProtectPrivacy::handleClassicScanRequest() {
  if (!authenticateWebConfig(*server_)) return;
  if (!bluetoothReady_) {
    server_->send(503, "text/plain", "Classic Bluetooth is unavailable");
    return;
  }
  if (classicScanInProgress_) {
    server_->send(409, "text/plain", "A Classic Bluetooth scan is already running");
    return;
  }
  classicCandidateCount_ = 0;
  startClassicScan();
  if (!classicScanInProgress_) {
    server_->send(502, "text/plain", "Could not start Classic Bluetooth scan");
    return;
  }
  server_->send(202, "text/plain", "Classic Bluetooth scan started");
}

void ProtectPrivacy::handleClassicDevices() {
  if (!authenticateWebConfig(*server_)) return;
  DynamicJsonDocument output(8000);
  output["scanning"] = classicScanInProgress_;
  JsonArray devices = output.createNestedArray("devices");
  for (int i = 0; i < classicCandidateCount_; i++) {
    JsonObject device = devices.createNestedObject();
    device["address"] = classicCandidates_[i].address;
    device["name"] = classicCandidates_[i].name;
    device["rssi"] = classicCandidates_[i].rssi;
  }
  String json;
  serializeJson(output, json);
  server_->send(200, "application/json", json);
}

bool ProtectPrivacy::protectRequest(const String& method, const String& path,
                                   const String& payload, String& response,
                                   int& statusCode, JsonArray* cameraOutput,
                                   size_t* cameraCount, bool* camerasFound,
                                   DynamicJsonDocument* cameraSettingsOutput) {
  bool wasInitialized = BLEDevice::getInitialized();
  if (wasInitialized && !pauseBluetoothForProtect()) {
    statusCode = 0;
    response = "Could not pause Bluetooth before connecting to Protect";
    return false;
  }

  bool success = protectRequestWithBluetoothPaused(
    method, path, payload, response, statusCode, cameraOutput,
    cameraCount, camerasFound, cameraSettingsOutput);
  if (wasInitialized && !resumeBluetoothAfterProtect()) {
    if (!response.isEmpty()) response += "; ";
    response += "Bluetooth could not be restarted after the Protect request";
    Serial.println("Protect: Bluetooth could not be restarted after API request");
    return false;
  }
  return success;
}

bool ProtectPrivacy::pauseBluetoothForProtect() {
  if (classicScanInProgress_) {
    esp_err_t result = esp_bt_gap_cancel_discovery();
    if (result != ESP_OK) {
      Serial.printf("Protect: could not stop Classic Bluetooth discovery: %s\n",
                    esp_err_to_name(result));
      return false;
    }
    unsigned long started = millis();
    while (classicScanInProgress_ && millis() - started < 2000) delay(10);
    if (classicScanInProgress_) {
      Serial.println("Protect: Classic Bluetooth scan did not stop");
      return false;
    }
  }
  BLEDevice::deinit(false);
  bluetoothReady_ = false;
  return true;
}

bool ProtectPrivacy::resumeBluetoothAfterProtect() {
  BLEDevice::init("");
  BLEDevice::getScan();
  esp_err_t result = esp_bt_gap_register_callback(onClassicGapEvent);
  if (result != ESP_OK) {
    Serial.printf("Protect: Classic Bluetooth callback re-registration failed: %s\n",
                  esp_err_to_name(result));
    bluetoothReady_ = false;
    return false;
  }
  bluetoothReady_ = true;
  return BLEDevice::getInitialized();
}

bool ProtectPrivacy::protectRequestWithBluetoothPaused(
                                   const String& method, const String& path,
                                   const String& payload, String& response,
                                   int& statusCode, JsonArray* cameraOutput,
                                   size_t* cameraCount, bool* camerasFound,
                                   DynamicJsonDocument* cameraSettingsOutput) {
  if (WiFi.status() != WL_CONNECTED || host_.isEmpty() ||
      username_.isEmpty() || password_.isEmpty()) {
    statusCode = 0;
    if (WiFi.status() != WL_CONNECTED) {
      response = "ESP32 is not connected to Wi-Fi";
    } else {
      response = "Protect host, username, or password is missing; save settings first";
    }
    return false;
  }

  String baseUrl = "https://" + host_;
  uint16_t port = 443;
  String loginHost = host_;
  int colon = host_.lastIndexOf(':');
  if (colon > 0) {
    uint32_t parsedPort = host_.substring(colon + 1).toInt();
    if (parsedPort == 0 || parsedPort > 65535) {
      statusCode = 0;
      response = "Invalid Protect console port";
      return false;
    }
    port = static_cast<uint16_t>(parsedPort);
    loginHost = host_.substring(0, colon);
  }
  String cookie;
  String csrf;
  bool reuseSession = !protectSessionCookie_.isEmpty() &&
    millis() - protectSessionStarted_ < PROTECT_SESSION_TTL_MS;
  if (reuseSession) {
    cookie = protectSessionCookie_;
    csrf = protectCsrfToken_;
  } else {
    protectSessionCookie_ = "";
    protectCsrfToken_ = "";
    protectSessionStarted_ = 0;
  WiFiClientSecure loginClient;
  loginClient.setInsecure();
  loginClient.setTimeout(10000);
  if (!loginClient.connect(loginHost.c_str(), port, 10000)) {
    char errorBuffer[192] = {};
    int sslError = loginClient.lastError(errorBuffer, sizeof(errorBuffer));
    statusCode = 0;
    response = "Could not connect to Protect console at " + loginHost +
      ":" + String(port);
    if (sslError != 0 && errorBuffer[0] != '\0') {
      response += " (" + String(errorBuffer) + ")";
    }
    Serial.printf("Protect: %s\n", response.c_str());
    return false;
  }

  DynamicJsonDocument credentials(512);
  credentials["username"] = username_;
  credentials["password"] = password_;
  credentials["rememberMe"] = false;
  String loginBody;
  serializeJson(credentials, loginBody);
  size_t requestBytesWritten = 0;
  requestBytesWritten += loginClient.print("POST /api/auth/login HTTP/1.1\r\n");
  requestBytesWritten += loginClient.print("Host: " + host_ + "\r\n");
  requestBytesWritten += loginClient.print("Accept: application/json\r\n");
  requestBytesWritten += loginClient.print("Accept-Encoding: identity\r\n");
  requestBytesWritten += loginClient.print("Origin: https://" + host_ + "\r\n");
  requestBytesWritten += loginClient.print("Referer: https://" + host_ + "/\r\n");
  requestBytesWritten += loginClient.print("User-Agent: ESP32-UniFi-Privacy-Monitor\r\n");
  requestBytesWritten += loginClient.print("Content-Type: application/json\r\n");
  requestBytesWritten += loginClient.print("Connection: keep-alive\r\n");
  requestBytesWritten += loginClient.print("Content-Length: " + String(loginBody.length()) + "\r\n\r\n");
  requestBytesWritten += loginClient.print(loginBody);

  String statusLine;
  HttpLineResult statusLineResult =
    readHttpLine(loginClient, statusLine, 10000);
  HttpLineResult lineResult = statusLineResult;
  statusLine.trim();
  int versionSeparator = statusLine.indexOf(' ');
  int statusEnd = versionSeparator < 0
    ? -1
    : statusLine.indexOf(' ', versionSeparator + 1);
  if (versionSeparator >= 0) {
    String statusText = statusLine.substring(versionSeparator + 1,
      statusEnd < 0 ? statusLine.length() : statusEnd);
    statusCode = statusText.toInt();
  }
  int loginBodyLength = 0;
  bool headersComplete = false;
  while (lineResult == HttpLineResult::Ok &&
         (loginClient.connected() || loginClient.available())) {
    String line;
    lineResult = readHttpLine(loginClient, line, 10000);
    if (lineResult != HttpLineResult::Ok) break;
    line.trim();
    if (line.isEmpty()) {
      headersComplete = true;
      break;
    }
    int separator = line.indexOf(':');
    if (separator <= 0) continue;
    String headerName = line.substring(0, separator);
    String headerValue = line.substring(separator + 1);
    headerName.toLowerCase();
    headerValue.trim();
    if (headerName == "set-cookie") {
      String pair = getHeaderCookie(headerValue);
      if (!pair.isEmpty()) {
        if (!cookie.isEmpty()) cookie += "; ";
        cookie += pair;
      }
    } else if (headerName == "x-csrf-token") {
      csrf = headerValue;
    } else if (headerName == "content-length") {
      loginBodyLength = headerValue.toInt();
    } else if (headerName == "retry-after") {
      long retryAfterSeconds = headerValue.toInt();
      if (retryAfterSeconds > 0) {
        unsigned long seconds = static_cast<unsigned long>(retryAfterSeconds);
        protectRetryAfterMs_ =
          seconds > RETRY_AFTER_MAX_MS / 1000
            ? RETRY_AFTER_MAX_MS : seconds * 1000;
      }
    }
  }
  for (int i = 0; headersComplete && i < loginBodyLength; i++) {
    unsigned long started = millis();
    while (!loginClient.available() && loginClient.connected() &&
           millis() - started < 10000) {
      delay(1);
    }
    if (!loginClient.available()) break;
    loginClient.read();
  }
  bool loginConnected = loginClient.connected();
  int loginBuffered = loginClient.available();
  loginClient.stop();
  if (statusCode == 0) {
    if (statusLineResult == HttpLineResult::Ok && statusLine.isEmpty()) {
      response = "Protect returned an empty HTTP status line";
    } else if (statusLineResult != HttpLineResult::Ok) {
      response = String("Could not read Protect login status line: ") +
        httpLineResultName(statusLineResult);
    } else {
      response = "Unexpected Protect login status line: " + statusLine;
    }
    Serial.printf("Protect: %s (request bytes=%u, connected=%d, buffered=%d, free heap=%u)\n",
      response.c_str(), static_cast<unsigned>(requestBytesWritten),
      loginConnected, loginBuffered,
      static_cast<unsigned>(ESP.getFreeHeap()));
    return false;
  }
  if (!headersComplete || statusCode < 200 || statusCode >= 300 ||
      cookie.isEmpty()) {
    response = statusCode == 429
      ? "Protect login was rate limited (HTTP 429)"
      : "Protect login failed or returned no authentication cookie "
        "(HTTP " + String(statusCode) + ")";
    if (!headersComplete && lineResult != HttpLineResult::Ok) {
      response += "; response headers " + String(httpLineResultName(lineResult));
    }
    Serial.printf("Protect: %s\n", response.c_str());
    return false;
  }
  protectSessionCookie_ = cookie;
  protectCsrfToken_ = csrf;
  protectSessionStarted_ = millis();
  }

  WiFiClientSecure client;
  client.setInsecure();
  client.setTimeout(10000);
  HTTPClient request;
  if (!request.begin(client, baseUrl + path)) {
    statusCode = 0;
    response = "Could not initialize the HTTPS request to Protect";
    return false;
  }
  request.setTimeout(15000);
  const char* responseHeaderKeys[] = {
    "Content-Length", "Transfer-Encoding", "Content-Type", "Retry-After"
  };
  request.collectHeaders(responseHeaderKeys, 3);
  request.addHeader("Accept", "application/json");
  request.addHeader("Accept-Encoding", "identity");
  request.addHeader("Origin", baseUrl);
  request.addHeader("Referer", baseUrl + "/");
  request.addHeader("User-Agent", "ESP32-UniFi-Privacy-Monitor");
  request.addHeader("Cookie", cookie);
  request.addHeader("Connection", "close");
  if (!csrf.isEmpty()) request.addHeader("X-CSRF-Token", csrf);
  if (!payload.isEmpty()) request.addHeader("Content-Type", "application/json");
  if (method == "GET") statusCode = request.GET();
  else statusCode = request.sendRequest(method.c_str(), payload);
  int declaredLength = request.getSize();
  String transferEncoding = request.header("Transfer-Encoding");
  String contentType = request.header("Content-Type");
  long retryAfterValue = request.header("Retry-After").toInt();
  if (retryAfterValue > 0) {
    unsigned long retryAfterSeconds =
      static_cast<unsigned long>(retryAfterValue);
    protectRetryAfterMs_ =
      retryAfterSeconds > RETRY_AFTER_MAX_MS / 1000
        ? RETRY_AFTER_MAX_MS : retryAfterSeconds * 1000;
  }
  if (statusCode == 401 || statusCode == 403) {
    protectSessionCookie_ = "";
    protectCsrfToken_ = "";
    protectSessionStarted_ = 0;
  }
  if (cameraSettingsOutput != nullptr) {
    if (statusCode < 200 || statusCode >= 300) {
      response = request.getString();
      request.end();
      return false;
    }
    if (declaredLength <= 0 || !transferEncoding.isEmpty()) {
      response = "Protect camera response has unsupported framing "
        "(Content-Length " + String(declaredLength) +
        ", Transfer-Encoding " +
        (transferEncoding.isEmpty() ? "none" : transferEncoding) + ")";
      request.end();
      return false;
    }
    WiFiClient* stream = request.getStreamPtr();
    if (stream == nullptr) {
      response = "Could not access the Protect camera response stream";
      request.end();
      return false;
    }
    StaticJsonDocument<128> filter;
    filter["name"] = true;
    filter["privacyZones"] = true;
    filter["micVolume"] = true;
    DeserializationError parseError = deserializeJson(
      *cameraSettingsOutput, *stream, DeserializationOption::Filter(filter));
    request.end();
    if (parseError) {
      response = "Could not parse Protect camera response (" +
        String(parseError.c_str()) + ")";
      return false;
    }
    return true;
  }
  if (cameraOutput != nullptr) {
    if (cameraCount == nullptr || camerasFound == nullptr) {
      response = "Camera parser output was not initialized";
      request.end();
      return false;
    }
    if (statusCode < 200 || statusCode >= 300) {
      response = request.getString();
      request.end();
      return false;
    }
    if (declaredLength <= 0 || !transferEncoding.isEmpty()) {
      response = "Protect bootstrap response has unsupported framing "
        "(Content-Length " + String(declaredLength) +
        ", Transfer-Encoding " +
        (transferEncoding.isEmpty() ? "none" : transferEncoding) + ")";
      request.end();
      return false;
    }
    WiFiClient* stream = request.getStreamPtr();
    if (stream == nullptr) {
      response = "Could not access the Protect bootstrap response stream";
      request.end();
      return false;
    }
    ProtectJsonReader reader(*stream, static_cast<size_t>(declaredLength));
    bool parsed = reader.findCameras(*cameraOutput, *cameraCount,
                                     *camerasFound);
    size_t parsedBytes = reader.position();
    request.end();
    if (!parsed) {
      response = "Could not parse Protect bootstrap at byte " +
        String(parsedBytes) + " of " + String(declaredLength);
      Serial.printf("Protect: bootstrap camera parse failed at byte %u of %d\n",
        static_cast<unsigned>(parsedBytes), declaredLength);
      return false;
    }
    if (!*camerasFound || *cameraCount == 0) {
      response = "Protect bootstrap had no usable cameras (found=" +
        String(*camerasFound ? 1 : 0) + ", entries=" +
        String(reader.cameraEntries()) + ", invalid IDs=" +
        String(reader.invalidCameraIds()) + ")";
      Serial.printf("Protect: %s\n", response.c_str());
      return false;
    }
    return true;
  }

  response = request.getString();
  request.end();
  if (method == "GET" && statusCode >= 200 && statusCode < 300 &&
      response.isEmpty()) {
    response = "Protect returned HTTP " + String(statusCode) +
      " with an empty response body (Content-Length " +
      String(declaredLength) + ", Transfer-Encoding " +
      (transferEncoding.isEmpty() ? "none" : transferEncoding) +
      ", Content-Type " + (contentType.isEmpty() ? "none" : contentType) +
      ")";
    Serial.printf("Protect: GET %s returned HTTP %d with an empty body "
                  "(Content-Length=%d, Transfer-Encoding=%s, Content-Type=%s)\n",
      path.c_str(), statusCode, declaredLength,
      transferEncoding.isEmpty() ? "none" : transferEncoding.c_str(),
      contentType.isEmpty() ? "none" : contentType.c_str());
    return false;
  }
  return statusCode >= 200 && statusCode < 300;
}

bool ProtectPrivacy::getCamera(const String& cameraId,
                               DynamicJsonDocument& camera,
                               String& response) {
  int statusCode = 0;
  bool success = protectRequest("GET",
    "/proxy/protect/api/cameras/" + cameraId, "", response, statusCode,
    nullptr, nullptr, nullptr, &camera);
  if (!success) {
    Serial.printf("Protect: camera %s GET failed with HTTP %d: %s\n",
                  cameraId.c_str(), statusCode, response.c_str());
  }
  return success;
}

bool ProtectPrivacy::patchCamera(const String& cameraId,
                                const String& payload) {
  cameraStatusRevision_++;
  String response;
  int statusCode = 0;
  bool success = protectRequest("PATCH",
    "/proxy/protect/api/cameras/" + cameraId, payload, response, statusCode);
  if (!success) {
    Serial.printf("Protect: camera %s PATCH failed with HTTP %d: %s\n",
                  cameraId.c_str(), statusCode, response.c_str());
  }
  return success;
}

int ProtectPrivacy::snapshotIndex(const String& cameraId) {
  preferences_.begin("protect", true);
  for (int i = 0; i < MAX_CAMERAS; i++) {
    String key = "orig_id" + String(i);
    if (preferences_.isKey(key.c_str()) &&
        preferences_.getString(key.c_str()) == cameraId) {
      preferences_.end();
      return i;
    }
  }
  preferences_.end();
  return -1;
}

bool ProtectPrivacy::setCameraPrivacy(const String& cameraId, bool enable) {
  int index = snapshotIndex(cameraId);
  if (!enable) return restoreCamera(cameraId);

  if (index < 0) {
    DynamicJsonDocument camera(8192);
    String cameraResponse;
    if (!getCamera(cameraId, camera, cameraResponse)) return false;

    String zones = MISSING_JSON_VALUE;
    String mic = MISSING_JSON_VALUE;
    if (camera.containsKey("privacyZones")) {
      zones = "";
      serializeJson(camera["privacyZones"], zones);
    }
    if (camera.containsKey("micVolume")) {
      mic = "";
      serializeJson(camera["micVolume"], mic);
    }

    index = -1;
    preferences_.begin("protect", false);
    for (int i = 0; i < MAX_CAMERAS; i++) {
      String key = "orig_id" + String(i);
      if (!preferences_.isKey(key.c_str())) {
        index = i;
        break;
      }
    }
    if (index < 0) {
      preferences_.end();
      Serial.println("Protect: no storage slot for original camera settings");
      return false;
    }
    String suffix = String(index);
    bool stored = preferences_.putString(("orig_id" + suffix).c_str(), cameraId) > 0;
    stored = preferences_.putString(("orig_zone" + suffix).c_str(), zones) > 0 && stored;
    stored = preferences_.putString(("orig_mic" + suffix).c_str(), mic) > 0 && stored;
    preferences_.end();
    if (!stored) {
      preferences_.begin("protect", false);
      preferences_.remove(("orig_id" + suffix).c_str());
      preferences_.remove(("orig_zone" + suffix).c_str());
      preferences_.remove(("orig_mic" + suffix).c_str());
      preferences_.end();
      Serial.printf("Protect: failed to persist original settings for %s\n",
                    cameraId.c_str());
      return false;
    }
  }

  return patchCamera(cameraId,
    "{\"privacyZones\":[{\"id\":1,\"name\":\"Privacy\","
    "\"color\":\"#000000\",\"points\":[[0,0],[1,0],[1,1],[0,1]]}],"
    "\"micVolume\":0}");
}

bool ProtectPrivacy::restoreCamera(const String& cameraId) {
  int index = snapshotIndex(cameraId);
  if (index < 0) {
    DynamicJsonDocument camera(8192);
    String cameraResponse;
    if (!getCamera(cameraId, camera, cameraResponse)) return false;
    if (!camera["privacyZones"].is<JsonArray>() ||
        !camera.containsKey("micVolume")) {
      Serial.printf("Protect: cannot restore %s without saved settings; "
                    "camera state is incomplete\n", cameraId.c_str());
      return false;
    }

    int micVolume = camera["micVolume"] | -1;
    if (micVolume < 0) {
      Serial.printf("Protect: cannot restore %s without saved settings; "
                    "microphone volume is invalid\n", cameraId.c_str());
      return false;
    }
    JsonArray zones = camera["privacyZones"].as<JsonArray>();
    if (zones.size() == 0 && micVolume > 0) return true;

    Serial.printf("Protect: no saved settings for %s; clearing privacy "
                  "zones and setting microphone volume to 100\n",
                  cameraId.c_str());
    return patchCamera(cameraId,
      "{\"privacyZones\":[],\"micVolume\":100}");
  }

  preferences_.begin("protect", true);
  String suffix = String(index);
  String zoneKey = "orig_zone" + suffix;
  String micKey = "orig_mic" + suffix;
  String zones = getStringIfPresent(preferences_, zoneKey.c_str(),
                                    MISSING_JSON_VALUE);
  String mic = getStringIfPresent(preferences_, micKey.c_str(),
                                  MISSING_JSON_VALUE);
  preferences_.end();

  String payload = "{";
  bool addComma = false;
  if (zones != MISSING_JSON_VALUE) {
    payload += "\"privacyZones\":" + zones;
    addComma = true;
  }
  if (mic != MISSING_JSON_VALUE) {
    if (addComma) payload += ",";
    payload += "\"micVolume\":" + mic;
  }
  payload += "}";

  if (!patchCamera(cameraId, payload)) return false;
  preferences_.begin("protect", false);
  preferences_.remove(("orig_id" + suffix).c_str());
  preferences_.remove(("orig_zone" + suffix).c_str());
  preferences_.remove(("orig_mic" + suffix).c_str());
  preferences_.end();
  return true;
}

bool ProtectPrivacy::enablePrivacy() {
  bool success = true;
  for (int i = 0; i < cameraCount_; i++) {
    if (!setCameraPrivacy(cameraIds_[i], true)) success = false;
  }
  if (success) {
    privacyActive_ = cameraCount_ > 0;
    Serial.println("Protect: privacy enabled");
  }
  return success;
}

bool ProtectPrivacy::disablePrivacy() {
  bool success = true;
  for (int i = 0; i < cameraCount_; i++) {
    if (!restoreCamera(cameraIds_[i])) success = false;
  }
  for (int i = 0; i < MAX_CAMERAS; i++) {
    preferences_.begin("protect", true);
    String savedId = getStringIfPresent(
      preferences_, ("orig_id" + String(i)).c_str());
    preferences_.end();
    if (!savedId.isEmpty() && !restoreCamera(savedId)) success = false;
  }
  if (success) {
    if (privacyActive_) Serial.println("Protect: original camera settings restored");
    privacyActive_ = false;
  }
  return success;
}
