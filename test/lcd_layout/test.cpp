#include "lcd_layout.h"

static_assert(lcdAirScoreHeight(true, 4, true, 84) == 84);
static_assert(lcdAirScoreHeight(true, 5, false, 84) == 84);
static_assert(lcdAirScoreHeight(true, 5, true, 84) == 45);
static_assert(lcdAirScoreHeight(false, 4, true, 84) == 45);
