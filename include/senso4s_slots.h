#pragma once

#include <stdint.h>

constexpr int SENSO4S_SLOT_COUNT = 2;

constexpr int findSenso4sSlot(const uint8_t* slots, int count, int slot) {
  for (int i = 0; i < count; i++) {
    if (slots[i] == slot) return i;
  }
  return -1;
}

constexpr int resolveSenso4sSlot(int preferred, const uint8_t* slots, int count) {
  if (preferred >= 0 && preferred < SENSO4S_SLOT_COUNT &&
      findSenso4sSlot(slots, count, preferred) < 0) return preferred;
  for (int slot = 0; slot < SENSO4S_SLOT_COUNT; slot++) {
    if (findSenso4sSlot(slots, count, slot) < 0) return slot;
  }
  return -1;
}
