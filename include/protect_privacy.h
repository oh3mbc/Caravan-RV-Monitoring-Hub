#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>
#include <WebServer.h>
#include <Preferences.h>
#include <esp_gap_bt_api.h>
#include <ping/ping_sock.h>

bool authenticateWebConfig(WebServer& webServer);
class ProtectPrivacy {
public:
  static constexpr int MAX_SELECTABLE_CAMERAS = 2;
  void begin();
  void registerRoutes(WebServer& webServer);
  String settingsHtml(const String& bleCandidatesHtml) const;
  bool shouldScanBle() const;
  bool bluetoothScanBusy() const;
  void bleScanComplete();
  void observeBleAddress(const String& address);
  int controlledCameraCount() const;
  String controlledCameraId(int index) const;
  String controlledCameraName(int index) const;
  uint32_t cameraStatusRevision() const;
  bool isBleAddressSelected(const String& address) const;
  bool getCameraStatus(int index, String& name, String& status);
  String controlModeLabel() const;
  bool setManualPrivacy(bool enabled, String& error);
  bool setAutomaticMode(String& error);
  bool prepareForFactoryReset(String& error);
  void loop();

private:
  static constexpr int MAX_CAMERAS = 8;
  static constexpr int MAX_PRESENCE_ADDRESSES = 12;
  enum class OverrideMode : uint8_t {
    Automatic,
    PrivacyOn,
    PrivacyOff
  };

  WebServer* server_ = nullptr;
  Preferences preferences_;
  String host_;
  String username_;
  String password_;
  String protectSessionCookie_;
  String protectCsrfToken_;
  String cameraIds_[MAX_CAMERAS];
  String cameraNames_[MAX_CAMERAS];
  int cameraCount_ = 0;
  uint32_t cameraStatusRevision_ = 0;
  String bleAddresses_[MAX_PRESENCE_ADDRESSES];
  int bleAddressCount_ = 0;
  String classicAddresses_[MAX_PRESENCE_ADDRESSES];
  int classicAddressCount_ = 0;
  String ipAddresses_[MAX_PRESENCE_ADDRESSES];
  int ipAddressCount_ = 0;
  bool bleEnabled_ = false;
  bool classicEnabled_ = false;
  bool ipEnabled_ = false;
  OverrideMode overrideMode_ = OverrideMode::Automatic;
  bool classicScanInProgress_ = false;
  bool bluetoothReady_ = false;
  bool privacyActive_ = false;
  bool manualOverridePending_ = false;
  bool pingFinished_ = false;
  esp_ping_handle_t pingSession_ = nullptr;
  unsigned long lastBleScan_ = 0;
  unsigned long lastClassicScan_ = 0;
  unsigned long lastPing_ = 0;
  unsigned long lastBleSeen_ = 0;
  unsigned long lastClassicSeen_ = 0;
  unsigned long lastIpSeen_[MAX_PRESENCE_ADDRESSES] = {};
  int ipPingIndex_ = 0;
  int activeIpPingIndex_ = 0;
  unsigned long lastPresenceCheck_ = 0;
  unsigned long protectSessionStarted_ = 0;
  unsigned long nextPrivacyAttempt_ = 0;
  unsigned long privacyRetryDelayMs_ = 5000;
  unsigned long protectRetryAfterMs_ = 0;
  uint8_t consecutiveMisses_ = 0;
  struct ClassicCandidate {
    String address;
    String name;
    int rssi = 0;
  };
  ClassicCandidate classicCandidates_[32];
  int classicCandidateCount_ = 0;

  void loadSettings();
  bool saveSettings();
  void handleSave();
  void handleCameraScan();
  void handleClassicScanRequest();
  void handleClassicDevices();
  bool enablePrivacy();
  bool disablePrivacy();
  bool setCameraPrivacy(const String& cameraId, bool enable);
  bool restoreCamera(const String& cameraId);
  int snapshotIndex(const String& cameraId);
  bool protectRequest(const String& method, const String& path,
                      const String& payload, String& response,
                      int& statusCode, JsonArray* cameraOutput = nullptr,
                      size_t* cameraCount = nullptr,
                      bool* camerasFound = nullptr,
                      DynamicJsonDocument* cameraSettingsOutput = nullptr);
  bool protectRequestWithBluetoothPaused(const String& method,
                      const String& path, const String& payload,
                      String& response, int& statusCode,
                      JsonArray* cameraOutput, size_t* cameraCount,
                      bool* camerasFound,
                      DynamicJsonDocument* cameraSettingsOutput);
  bool pauseBluetoothForProtect();
  bool resumeBluetoothAfterProtect();
  bool getCamera(const String& cameraId, DynamicJsonDocument& camera,
                 String& response);
  bool patchCamera(const String& cameraId, const String& payload);
  bool isPresenceConfigured() const;
  bool isPresent(unsigned long now) const;
  bool privacyRetryDue(unsigned long now) const;
  void schedulePrivacyRetry();
  void resetPrivacyRetry();
  void startClassicScan();
  void startIpPing();
  static void onPingSuccess(esp_ping_handle_t handle, void* args);
  static void onPingTimeout(esp_ping_handle_t handle, void* args);
  static void onPingEnd(esp_ping_handle_t handle, void* args);
  static void onClassicGapEvent(esp_bt_gap_cb_event_t event,
                                esp_bt_gap_cb_param_t* param);
  static ProtectPrivacy* instance_;
};
