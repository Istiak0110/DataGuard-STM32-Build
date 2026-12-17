#pragma once
#include "Arduino.h"

struct TwoWire {
  void setSDA(uint32_t) {}
  void setSCL(uint32_t) {}
  void setClock(uint32_t) {}
  void begin() {}
  void end() {}
  void beginTransmission(uint8_t) {}
  size_t write(uint8_t) { return 1; }
  size_t write(const uint8_t *, size_t count) { return count; }
  uint8_t endTransmission() { return 0; }
};
inline TwoWire Wire;
