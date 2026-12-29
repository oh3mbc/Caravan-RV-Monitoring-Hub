#pragma once

constexpr int lcdAirScoreHeight(bool available, int measurementRows,
                                bool showName, int largeHeight) {
  constexpr int rowHeight = 45;
  constexpr int screenHeight = 320;
  int otherHeight = (measurementRows + (showName ? 1 : 0)) * rowHeight;
  return available && otherHeight + largeHeight <= screenHeight
    ? largeHeight : rowHeight;
}
