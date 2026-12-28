#include "privacy_indicator.h"

constexpr CameraPrivacyState allOn[] = {
  CameraPrivacyState::On, CameraPrivacyState::On, CameraPrivacyState::On
};
constexpr CameraPrivacyState mixed[] = {
  CameraPrivacyState::On, CameraPrivacyState::Off
};
constexpr CameraPrivacyState unknown[] = {
  CameraPrivacyState::On, CameraPrivacyState::Unknown
};
constexpr CameraPrivacyState offAndUnknown[] = {
  CameraPrivacyState::Unknown, CameraPrivacyState::Off
};

static_assert(selectPrivacyIndicator(nullptr, 0) == PrivacyIndicatorColor::Blue);
static_assert(selectPrivacyIndicator(allOn, 1) == PrivacyIndicatorColor::Green);
static_assert(selectPrivacyIndicator(allOn, 3) == PrivacyIndicatorColor::Green);
static_assert(selectPrivacyIndicator(mixed, 2) == PrivacyIndicatorColor::Red);
static_assert(selectPrivacyIndicator(offAndUnknown, 1) == PrivacyIndicatorColor::Blue);
static_assert(selectPrivacyIndicator(unknown, 2) == PrivacyIndicatorColor::Blue);
static_assert(selectPrivacyIndicator(offAndUnknown, 2) == PrivacyIndicatorColor::Red);
