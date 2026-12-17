#pragma once
#include "Arduino.h"

struct SPIClass {
  void setMOSI(uint32_t) {}
  void setMISO(uint32_t) {}
  void setSCLK(uint32_t) {}
  void begin() {}
};
inline SPIClass SPI;
