#include "battery_voltage.h"

static_assert(estimateCoinCellMillivolts(0) == 2000);
static_assert(estimateCoinCellMillivolts(50) == 2500);
static_assert(estimateCoinCellMillivolts(100) == 3000);
static_assert(estimateScaleBatteryMillivolts(0) == 3000);
static_assert(estimateScaleBatteryMillivolts(50) == 3750);
static_assert(estimateScaleBatteryMillivolts(100) == 4500);
