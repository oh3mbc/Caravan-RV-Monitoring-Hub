#pragma once

#include <stdint.h>

constexpr uint8_t FIELD_TEMPERATURE = 1 << 0;
constexpr uint8_t FIELD_HUMIDITY = 1 << 1;
constexpr uint8_t FIELD_PRESSURE = 1 << 2;
constexpr uint8_t FIELD_PM25 = 1 << 3;
constexpr uint8_t FIELD_CO2 = 1 << 4;
constexpr uint8_t CORE_FIELDS = FIELD_TEMPERATURE | FIELD_HUMIDITY | FIELD_PRESSURE;
constexpr uint8_t AIR_FIELDS = CORE_FIELDS | FIELD_PM25 | FIELD_CO2;
constexpr uint8_t AIR_FIELDS_DEFAULT =
  FIELD_CO2 | FIELD_PM25 | FIELD_TEMPERATURE | FIELD_HUMIDITY;
constexpr int AIR_READING_LIMIT = 4;
constexpr uint8_t AIR_DISPLAY_SCORE = 1 << 0;
constexpr uint8_t AIR_DISPLAY_VOC = 1 << 1;
constexpr uint8_t AIR_DISPLAY_NOX = 1 << 2;
constexpr uint8_t AIR_DISPLAY_ABS_HUMIDITY = 1 << 3;
constexpr uint8_t AIR_DISPLAY_DEFAULT = AIR_DISPLAY_SCORE | AIR_DISPLAY_VOC |
  AIR_DISPLAY_NOX | AIR_DISPLAY_ABS_HUMIDITY;

constexpr int airReadingCount(uint8_t fields, uint8_t airFields) {
  uint8_t selected = (fields & AIR_FIELDS) |
    ((airFields & (AIR_DISPLAY_VOC | AIR_DISPLAY_NOX |
                   AIR_DISPLAY_ABS_HUMIDITY)) << 4);
  int count = 0;
  while (selected) {
    count += selected & 1;
    selected >>= 1;
  }
  return count;
}
