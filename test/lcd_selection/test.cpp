#include "lcd_selection.h"

struct TestId {
  const char* value;

  constexpr unsigned length() const {
    unsigned n = 0;
    while (value[n]) n++;
    return n;
  }

  constexpr bool operator==(const TestId& other) const {
    unsigned i = 0;
    while (value[i] && value[i] == other.value[i]) i++;
    return value[i] == other.value[i];
  }
};

constexpr TestId chosen[] = {{"camera-c"}, {"camera-a"}};
constexpr TestId none[] = {{""}, {""}};

static_assert(lcdDeviceSelected(TestId{"camera-b"}, none, true, 1, 2));
static_assert(lcdDeviceSelected(TestId{"camera-a"}, none, true, 0, 1));
static_assert(lcdDeviceSelected(TestId{"camera-a"}, chosen, false, 0, 3));
static_assert(lcdDeviceSelected(TestId{"camera-b"}, chosen, false, 1, 3));
static_assert(!lcdDeviceSelected(TestId{"camera-c"}, chosen, false, 2, 3));
static_assert(lcdDeviceSelected(TestId{"camera-c"}, chosen, true, 0, 3));
static_assert(lcdDeviceSelected(TestId{"camera-a"}, chosen, true, 2, 3));
static_assert(!lcdDeviceSelected(TestId{"camera-b"}, chosen, true, 1, 3));
static_assert(!lcdDeviceSelected(TestId{"camera-a"}, none, true, 0, 3));
static_assert(!lcdDeviceSelected(TestId{""}, none, true, 0, 3));
