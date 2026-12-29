#include "air_readings.h"

static_assert(airReadingCount(0, AIR_DISPLAY_SCORE) == 0);
static_assert(airReadingCount(AIR_FIELDS_DEFAULT, 0) == 4);
static_assert(airReadingCount(FIELD_CO2 | FIELD_PM25,
                              AIR_DISPLAY_VOC | AIR_DISPLAY_NOX) == 4);
static_assert(airReadingCount(AIR_FIELDS_DEFAULT, AIR_DISPLAY_ABS_HUMIDITY) == 5);
static_assert(airReadingCount(AIR_FIELDS, AIR_DISPLAY_DEFAULT) == 8);
