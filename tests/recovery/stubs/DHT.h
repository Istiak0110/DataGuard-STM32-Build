#pragma once
#include "Arduino.h"

#define DHT22 22

inline float fakeTemperature = 22.3f;
inline float fakeHumidity = 70.8f;

struct DHT {
  DHT(uint32_t, int) {}
  void begin() {}
  float readTemperature() { return fakeTemperature; }
  float readHumidity() { return fakeHumidity; }
};
