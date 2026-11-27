#include <Arduino.h>
#include <stdint.h>

// DataGuard v0.7: STM32F103C8 toolchain + CRC compatibility smoke test.
// This is a compile test; no board, sensor, or SD card is required.
// Record format follows DataGuard v0.4/v0.6: 32 bytes, CRC over bytes 0..27.

static uint32_t crc32(const uint8_t *data, size_t count) {
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0; i < count; ++i) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 1U) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
    }
  }
  return crc ^ 0xFFFFFFFFUL;
}

static void put16(uint8_t *p, uint16_t x) {
  p[0] = (uint8_t)x;
  p[1] = (uint8_t)(x >> 8);
}

static void put32(uint8_t *p, uint32_t x) {
  p[0] = (uint8_t)x;
  p[1] = (uint8_t)(x >> 8);
  p[2] = (uint8_t)(x >> 16);
  p[3] = (uint8_t)(x >> 24);
}

static uint8_t record[32];

void setup() {
  Serial.begin(115200);
  const uint8_t vector[] = {'1','2','3','4','5','6','7','8','9'};
  if (crc32(vector, sizeof(vector)) != 0xCBF43926UL) {
    Serial.println("DATAGUARD CRC SELF-TEST FAIL");
    return;
  }

  for (uint8_t i = 0; i < sizeof(record); ++i) record[i] = 0;
  record[0] = 'D'; record[1] = 'G'; record[2] = 'R'; record[3] = '1';
  record[4] = 1; // format version
  put32(record + 8, 1); // sequence
  put32(record + 12, 2500); // uptime ms
  put16(record + 16, (uint16_t)(int16_t)240); // 24.0 C
  put16(record + 18, 400); // 40.0% RH
  put32(record + 20, 1); // sample attempt
  put32(record + 24, 0); // sensor errors
  put32(record + 28, crc32(record, 28));
  Serial.println("DATAGUARD CRC SELF-TEST PASS");
}

void loop() {
  // The smoke-test sketch intentionally performs no hardware operations.
}
