#pragma once
#include "Adafruit_GFX.h"
#include "Wire.h"

#define SSD1306_PAGEADDR 0x22
#define SSD1306_COLUMNADDR 0x21
#define SSD1306_SWITCHCAPVCC 0x02
#define SSD1306_WHITE 1

struct Adafruit_SSD1306 : Print {
  uint8_t frame[1024] = {};

  Adafruit_SSD1306(uint8_t, uint8_t, TwoWire *, int, uint32_t, uint32_t) {}
  bool begin(uint8_t, uint8_t, bool, bool) { return true; }
  void clearDisplay() { text.clear(); }
  void setTextColor(uint16_t) {}
  void setTextSize(uint8_t) {}
  void setTextWrap(bool) {}
  void setCursor(int16_t, int16_t) { text += "\n"; }
  uint8_t *getBuffer() { return frame; }
};
