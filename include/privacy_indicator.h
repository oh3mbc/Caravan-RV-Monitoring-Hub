#pragma once

#include <stddef.h>

enum class CameraPrivacyState { Unknown, On, Off };
enum class PrivacyIndicatorColor { Off, Red, Green };

constexpr PrivacyIndicatorColor selectPrivacyIndicator(
    const CameraPrivacyState* states, size_t count) {
  if (count == 0) return PrivacyIndicatorColor::Off;
  bool allOn = true;
  for (size_t i = 0; i < count; i++) {
    if (states[i] == CameraPrivacyState::Off) return PrivacyIndicatorColor::Red;
    if (states[i] != CameraPrivacyState::On) allOn = false;
  }
  return allOn ? PrivacyIndicatorColor::Green : PrivacyIndicatorColor::Off;
}
