#pragma once

#include <stddef.h>

enum class CameraPrivacyState { Unknown, On, Off };
enum class PrivacyIndicatorColor { Blue, Red, Green };

constexpr PrivacyIndicatorColor selectPrivacyIndicator(
    const CameraPrivacyState* states, size_t count) {
  if (count == 0) return PrivacyIndicatorColor::Blue;
  bool allOn = true;
  for (size_t i = 0; i < count; i++) {
    if (states[i] == CameraPrivacyState::Off) return PrivacyIndicatorColor::Red;
    if (states[i] != CameraPrivacyState::On) allOn = false;
  }
  return allOn ? PrivacyIndicatorColor::Green : PrivacyIndicatorColor::Blue;
}
