#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <DHT.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

// DataGuard v0.7.1: STM32F103C8 compile integration.
// Intended wiring (NOT verified on physical hardware):
// DHT22 DATA PB0; microSD CS PA4, SCK PA5, MISO PA6, MOSI PA7.
// Power physical modules only at appropriate 3.3 V logic levels.
// This prototype does not guarantee power-loss durability or FAT32.

static const uint32_t SAMPLE_MS = 2500UL;
static const uint8_t RECORD_SIZE = 32;
static const uint8_t MAX_SEGMENTS = 20;
static const uint32_t MAX_U32 = 0xFFFFFFFFUL;
static const uint32_t SD_CS_PIN = PA4;
static const uint32_t DHT_DATA_PIN = PB0;
static DHT dht(DHT_DATA_PIN, DHT22);

static uint32_t lastId = 0;
static uint32_t attempts = 0;
static uint32_t sensorErrors = 0;
static uint32_t missedDeadlines = 0;
static uint32_t nextDeadline = 0;
static char activeFile[13];

static void halt(const __FlashStringHelper *message) {
  Serial.print(F("FATAL: "));
  Serial.println(message);
  while (true) { delay(1000); }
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

static uint32_t get32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint32_t crc32(const uint8_t *data, size_t count) {
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0; i < count; ++i) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 1UL) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
    }
  }
  return crc ^ 0xFFFFFFFFUL;
}

static bool validRecord(const uint8_t *r) {
  if (r[0] != 'D' || r[1] != 'G' || r[2] != 'R' || r[3] != '1') return false;
  if (r[4] != 1 || r[5] != 0 || r[6] != 0 || r[7] != 0) return false;
  return get32(r + 28) == crc32(r, 28);
}

static void buildRecord(uint8_t *r, uint32_t id, uint32_t uptime,
                        int16_t temp10, uint16_t humidity10) {
  memset(r, 0, RECORD_SIZE);
  r[0] = 'D'; r[1] = 'G'; r[2] = 'R'; r[3] = '1';
  r[4] = 1;
  put32(r + 8, id);
  put32(r + 12, uptime);
  put16(r + 16, (uint16_t)temp10);
  put16(r + 18, humidity10);
  put32(r + 20, attempts);
  put32(r + 24, sensorErrors);
  put32(r + 28, crc32(r, 28));
}

static void filenameFor(uint8_t idx, char *out) {
  out[0] = 'D'; out[1] = 'G';
  out[2] = (char)('0' + idx / 10);
  out[3] = (char)('0' + idx % 10);
  out[4] = '.'; out[5] = 'B'; out[6] = 'I'; out[7] = 'N'; out[8] = '\0';
}

// Read every complete record. Preserve any incomplete tail in its old segment.
// Abort on corrupt complete records or sequence gaps: do not silently discard data.
static void scanSegment(const char *name) {
  File f = SD.open(name, FILE_READ);
  if (!f) halt(F("Cannot open existing segment"));
  const uint32_t length = f.size();
  const uint32_t count = length / RECORD_SIZE;
  const uint8_t trailing = (uint8_t)(length % RECORD_SIZE);
  uint8_t rec[RECORD_SIZE];
  for (uint32_t n = 0; n < count; ++n) {
    if (f.read(rec, RECORD_SIZE) != RECORD_SIZE || !validRecord(rec)) {
      f.close();
      halt(F("Damaged complete record"));
    }
    if (lastId == MAX_U32 || get32(rec + 8) != lastId + 1UL) {
      f.close();
      halt(F("Sequence gap or duplicate"));
    }
    lastId = get32(rec + 8);
  }
  f.close();
  Serial.print(F("SCAN ")); Serial.print(name);
  Serial.print(F(" records=")); Serial.print(count);
  Serial.print(F(" trailing_bytes=")); Serial.println(trailing);
}

static void recover() {
  lastId = 0;
  uint8_t nextIndex = MAX_SEGMENTS;
  char name[13];
  for (uint8_t i = 0; i < MAX_SEGMENTS; ++i) {
    filenameFor(i, name);
    if (!SD.exists(name)) { nextIndex = i; break; }
    scanSegment(name);
  }
  if (nextIndex == MAX_SEGMENTS) halt(F("Segment limit reached"));
  for (uint8_t i = (uint8_t)(nextIndex + 1); i < MAX_SEGMENTS; ++i) {
    filenameFor(i, name);
    if (SD.exists(name)) halt(F("Segment numbering gap"));
  }
  if (lastId == MAX_U32) halt(F("Sequence exhausted"));
  filenameFor(nextIndex, activeFile);
  File out = SD.open(activeFile, FILE_WRITE);
  if (!out) halt(F("Cannot create next segment"));
  out.close();
  Serial.print(F("RECOVERED last_id=")); Serial.print(lastId);
  Serial.print(F(" next_segment=")); Serial.println(activeFile);
}

static void appendRecord(const uint8_t *record, uint32_t expectedId) {
  File out = SD.open(activeFile, FILE_WRITE);
  if (!out) halt(F("Open for append failed"));
  uint32_t offset = out.size();
  if (offset % RECORD_SIZE != 0 || offset > MAX_U32 - RECORD_SIZE) {
    out.close(); halt(F("Invalid append position"));
  }
  if (!out.seek(offset)) { out.close(); halt(F("Append seek failed")); }
  size_t written = out.write(record, RECORD_SIZE);
  out.close();
  if (written != RECORD_SIZE) halt(F("Short write"));

  File in = SD.open(activeFile, FILE_READ);
  if (!in) halt(F("Readback open failed"));
  if (in.size() != offset + RECORD_SIZE || !in.seek(offset)) {
    in.close(); halt(F("Readback offset or size invalid"));
  }
  uint8_t readback[RECORD_SIZE];
  int received = in.read(readback, RECORD_SIZE);
  in.close();
  if (received != RECORD_SIZE || memcmp(record, readback, RECORD_SIZE) != 0 ||
      !validRecord(readback) || get32(readback + 8) != expectedId) {
    halt(F("Readback or CRC mismatch"));
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("DataGuard v0.7.1 STM32 integration"));
  const uint8_t check[] = {'1','2','3','4','5','6','7','8','9'};
  if (crc32(check, sizeof(check)) != 0xCBF43926UL) halt(F("CRC golden test"));
  Serial.println(F("PASS CRC golden vector"));

  dht.begin();
  pinMode(SD_CS_PIN, OUTPUT);
  // STM32F103 SPI1 defaults: SCK PA5, MISO PA6, MOSI PA7.
  // Verify actual physical-board routing before attaching hardware.
  if (!SD.begin(SD_CS_PIN)) halt(F("SD initialization"));
  recover();
  nextDeadline = millis() + SAMPLE_MS;
  Serial.println(F("Logging started"));
}

void loop() {
  uint32_t now = millis();
  if ((int32_t)(now - nextDeadline) < 0) return;
  uint32_t missed = (now - nextDeadline) / SAMPLE_MS;
  missedDeadlines += missed;
  nextDeadline += (missed + 1UL) * SAMPLE_MS;
  ++attempts;

  float temperature = dht.readTemperature();
  float humidity = dht.readHumidity();
  if (isnan(temperature) || isnan(humidity) || temperature < -40.0f ||
      temperature > 80.0f || humidity < 0.0f || humidity > 100.0f) {
    ++sensorErrors;
    Serial.print(F("SENSOR_ERROR count=")); Serial.println(sensorErrors);
    return;
  }
  if (lastId == MAX_U32) halt(F("Sequence exhausted"));
  uint32_t id = lastId + 1UL;
  uint8_t record[RECORD_SIZE];
  buildRecord(record, id, now,
              (int16_t)roundf(temperature * 10.0f),
              (uint16_t)roundf(humidity * 10.0f));
  appendRecord(record, id);
  lastId = id;
  Serial.print(F("CRC PASS id=")); Serial.print(lastId);
  Serial.print(F(" segment=")); Serial.print(activeFile);
  Serial.print(F(" missed=")); Serial.println(missedDeadlines);
}
