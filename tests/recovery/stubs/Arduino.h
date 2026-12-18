// Minimal Arduino stand-ins, so the real sketch runs on a PC.
#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <string>
#include <type_traits>

class __FlashStringHelper;
#define F(text) (reinterpret_cast<const __FlashStringHelper *>(text))

enum { PA4 = 4, PA5, PA6, PA7, PA9 = 9, PA10, PB0 = 16, PB6 = 22, PB7, PC13 = 45 };
enum { LOW = 0, HIGH = 1, OUTPUT = 1 };

struct Halted {};

inline uint32_t fakeMillis = 0;
inline uint32_t millis() { return fakeMillis; }
inline uint32_t micros() { return fakeMillis * 1000UL; }

// halt() ends every blink cycle with delay(2000).
inline void delay(uint32_t ms) {
  if (ms == 2000) throw Halted{};
  fakeMillis += ms;
}

inline void pinMode(uint32_t, uint32_t) {}
inline void digitalWrite(uint32_t, uint32_t) {}

struct Print {
  std::string text;

  void print(const char *s) { text += s; }
  void print(const __FlashStringHelper *s) { text += reinterpret_cast<const char *>(s); }
  void print(double value, int digits) {
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%.*f", digits, value);
    text += buffer;
  }
  template <class T, class = std::enable_if_t<std::is_integral_v<T>>>
  void print(T value) { text += std::to_string(value); }

  void println() { text += "\n"; }
  template <class T>
  void println(T value) { print(value); println(); }
};

struct Uart : Print {
  Uart(uint32_t, uint32_t) {}
  void begin(unsigned long) {}
  void flush() {}
};
