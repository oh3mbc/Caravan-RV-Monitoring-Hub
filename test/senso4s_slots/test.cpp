#include "senso4s_slots.h"

constexpr uint8_t rightOnly[] = {1};
constexpr uint8_t reversed[] = {1, 0};

static_assert(findSenso4sSlot(rightOnly, 1, 0) == -1);
static_assert(findSenso4sSlot(rightOnly, 1, 1) == 0);
static_assert(findSenso4sSlot(reversed, 2, 0) == 1);
static_assert(findSenso4sSlot(reversed, 2, 1) == 0);
static_assert(resolveSenso4sSlot(0, nullptr, 0) == 0);
static_assert(resolveSenso4sSlot(1, nullptr, 0) == 1);
static_assert(resolveSenso4sSlot(1, rightOnly, 1) == 0);
static_assert(resolveSenso4sSlot(5, rightOnly, 1) == 0);
static_assert(resolveSenso4sSlot(0, reversed, 2) == -1);
