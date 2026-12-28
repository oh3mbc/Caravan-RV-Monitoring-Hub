#pragma once

#include <Arduino.h>

namespace Config {
inline constexpr char AP_SSID[] = "ESP32-IoT";
inline constexpr char AP_PASSWORD[] = "iotsetup123";
inline constexpr char HOSTNAME[] = "esp32-iot";
inline constexpr char NTP_SERVER[] = "fi.pool.ntp.org";
inline constexpr char TIMEZONE[] = "EET-2EEST,M3.5.0/3,M10.5.0/4";

inline constexpr int BACKLIGHT_PIN = 21;
inline constexpr int LED_RED_PIN = 4;
inline constexpr int LED_GREEN_PIN = 16;
inline constexpr int LED_BLUE_PIN = 17;
inline constexpr int TOUCHSCREEN_CS = 33;
inline constexpr int TOUCH_IRQ = 36;
inline constexpr int TOUCH_MOSI = 32;
inline constexpr int TOUCH_MISO = 39;
inline constexpr int TOUCH_CLK = 25;
inline constexpr int SD_CS = 5;
inline constexpr int BOOT_BUTTON_PIN = 0;

inline constexpr uint32_t SERIAL_BAUD = 115200;
inline constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;
inline constexpr uint32_t RUUVI_SCAN_MS = 30000;
inline constexpr uint32_t TIME_SYNC_MS = 7200000;
inline constexpr uint32_t DISPLAY_PAGE_MS = 10000;
inline constexpr uint32_t FACTORY_RESET_HOLD_MS = 5000;
}
