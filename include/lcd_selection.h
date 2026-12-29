#pragma once

constexpr int LCD_DEVICE_LIMIT = 2;

template <typename Text>
constexpr bool lcdDeviceSelected(const Text& id,
                                 const Text (&selected)[LCD_DEVICE_LIMIT],
                                 bool configured, int defaultIndex,
                                 int deviceCount) {
  if (deviceCount <= LCD_DEVICE_LIMIT) return true;
  if (!configured) return defaultIndex >= 0 && defaultIndex < LCD_DEVICE_LIMIT;
  if (id.length() == 0) return false;
  for (const Text& saved : selected) {
    if (saved.length() != 0 && saved == id) return true;
  }
  return false;
}
