#pragma once

#include <stdint.h>

constexpr int estimateCoinCellMillivolts(uint8_t percent) {
  return 2000 + 10 * percent;
}

constexpr int estimateScaleBatteryMillivolts(uint8_t percent) {
  return 3000 + 15 * percent;
}
