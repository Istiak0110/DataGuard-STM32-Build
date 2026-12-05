
// ============================================================
// DataGuard v0.7.3
// STM32F103C8T6 Blue Pill
// Binary CRC32 Data Logger
// LED Diagnostics + Explicit SPI Configuration
// ============================================================

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <DHT.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

// ============================================================
// 1. HARDWARE CONFIGURATION
// ============================================================

// DHT22:
// VCC  -> 3.3V
// DATA -> PB0
// GND  -> GND

// MicroSD SPI:
// CS   -> PA4
// SCK  -> PA5
// MISO -> PA6
// MOSI -> PA7
// GND  -> GND
// VCC  -> Appropriate module supply voltage

// Onboard Green LED:
// PC13 (Active LOW)

static const uint32_t SAMPLE_MS = 2500UL;
static const uint8_t RECORD_SIZE = 32;
static const uint8_t MAX_SEGMENTS = 20;
static const uint32_t MAX_U32 = 0xFFFFFFFFUL;

static const uint32_t SD_CS_PIN = PA4;
static const uint32_t SD_SCK_PIN = PA5;
static const uint32_t SD_MISO_PIN = PA6;
static const uint32_t SD_MOSI_PIN = PA7;

static const uint32_t DHT_DATA_PIN = PB0;
static const uint32_t DIAG_LED = PC13;

static DHT dht(DHT_DATA_PIN, DHT22);

// ============================================================
// 2. SYSTEM VARIABLES
// ============================================================

static uint32_t lastId = 0;
static uint32_t attempts = 0;
static uint32_t sensorErrors = 0;
static uint32_t missedDeadlines = 0;
static uint32_t nextDeadline = 0;

static char activeFile[13];

static uint8_t diagnosticStage = 1;

// ============================================================
// 3. LED FAILURE DIAGNOSTICS
// ============================================================

// 1 blink  = CRC/startup failure
// 2 blinks = MicroSD initialization failure
// 3 blinks = Recovery/file creation failure
// 4 blinks = Runtime fatal error
// Solid ON = Startup in progress or stalled
// OFF      = Startup and recovery completed

static void halt(const __FlashStringHelper *message) {

  (void)message;

  digitalWrite(DIAG_LED, HIGH);

  delay(1000);

  while (true) {

    for (uint8_t i = 0; i < diagnosticStage; i++) {

      digitalWrite(DIAG_LED, LOW);
      delay(250);

      digitalWrite(DIAG_LED, HIGH);
      delay(250);
    }

    delay(2000);
  }
}

// ============================================================
// 4. BINARY ENCODING UTILITIES
// ============================================================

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

  return (uint32_t)p[0] |
         ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}

// ============================================================
// 5. CRC32 INTEGRITY ENGINE
// ============================================================

static uint32_t crc32(
  const uint8_t *data,
  size_t count
) {

  uint32_t crc = 0xFFFFFFFFUL;

  for (size_t i = 0; i < count; ++i) {

    crc ^= data[i];

    for (uint8_t bit = 0; bit < 8; ++bit) {

      crc = (crc & 1UL)
            ? ((crc >> 1) ^ 0xEDB88320UL)
            : (crc >> 1);
    }
  }

  return crc ^ 0xFFFFFFFFUL;
}

// ============================================================
// 6. RECORD VALIDATION
// ============================================================

static bool validRecord(const uint8_t *r) {

  if (r[0] != 'D' ||
      r[1] != 'G' ||
      r[2] != 'R' ||
      r[3] != '1') {

    return false;
  }

  if (r[4] != 1 ||
      r[5] != 0 ||
      r[6] != 0 ||
      r[7] != 0) {

    return false;
  }

  return get32(r + 28) == crc32(r, 28);
}

// ============================================================
// 7. BUILD 32-BYTE BINARY RECORD
// ============================================================

static void buildRecord(
  uint8_t *r,
  uint32_t id,
  uint32_t uptime,
  int16_t temp10,
  uint16_t humidity10
) {

  memset(r, 0, RECORD_SIZE);

  r[0] = 'D';
  r[1] = 'G';
  r[2] = 'R';
  r[3] = '1';

  r[4] = 1;

  put32(r + 8, id);
  put32(r + 12, uptime);

  put16(r + 16, (uint16_t)temp10);
  put16(r + 18, humidity10);

  put32(r + 20, attempts);
  put32(r + 24, sensorErrors);

  put32(r + 28, crc32(r, 28));
}

// ============================================================
// 8. SEGMENT FILE NAMING
// ============================================================

static void filenameFor(uint8_t idx, char *out) {

  out[0] = 'D';
  out[1] = 'G';

  out[2] = (char)('0' + idx / 10);
  out[3] = (char)('0' + idx % 10);

  out[4] = '.';
  out[5] = 'B';
  out[6] = 'I';
  out[7] = 'N';

  out[8] = '\0';
}

// ============================================================
// 9. EXISTING SEGMENT SCANNING
// ============================================================

static void scanSegment(const char *name) {

  File f = SD.open(name, FILE_READ);

  if (!f) {

    halt(F("Cannot open existing segment"));
  }

  const uint32_t length = f.size();
  const uint32_t count = length / RECORD_SIZE;

  uint8_t rec[RECORD_SIZE];

  for (uint32_t n = 0; n < count; ++n) {

    if (f.read(rec, RECORD_SIZE) != RECORD_SIZE ||
        !validRecord(rec)) {

      f.close();

      halt(F("Damaged complete record"));
    }

    if (lastId == MAX_U32 ||
        get32(rec + 8) != lastId + 1UL) {

      f.close();

      halt(F("Sequence gap or duplicate"));
    }

    lastId = get32(rec + 8);
  }

  // Any incomplete trailing bytes are preserved
  // in the original segment.

  f.close();
}

// ============================================================
// 10. RECOVERY AND NEW SEGMENT CREATION
// ============================================================

static void recover() {

  lastId = 0;

  uint8_t nextIndex = MAX_SEGMENTS;

  char name[13];

  for (uint8_t i = 0; i < MAX_SEGMENTS; ++i) {

    filenameFor(i, name);

    if (!SD.exists(name)) {

      nextIndex = i;
      break;
    }

    scanSegment(name);
  }

  if (nextIndex == MAX_SEGMENTS) {

    halt(F("Segment limit reached"));
  }

  for (
    uint8_t i = (uint8_t)(nextIndex + 1);
    i < MAX_SEGMENTS;
    ++i
  ) {

    filenameFor(i, name);

    if (SD.exists(name)) {

      halt(F("Segment numbering gap"));
    }
  }

  if (lastId == MAX_U32) {

    halt(F("Sequence exhausted"));
  }

  filenameFor(nextIndex, activeFile);

  File out = SD.open(activeFile, FILE_WRITE);

  if (!out) {

    halt(F("Cannot create next segment"));
  }

  out.close();
}

// ============================================================
// 11. VERIFIED RECORD APPEND
// ============================================================

static void appendRecord(
  const uint8_t *record,
  uint32_t expectedId
) {

  File out = SD.open(activeFile, FILE_WRITE);

  if (!out) {

    halt(F("Open for append failed"));
  }

  uint32_t offset = out.size();

  if (offset % RECORD_SIZE != 0 ||
      offset > MAX_U32 - RECORD_SIZE) {

    out.close();

    halt(F("Invalid append position"));
  }

  if (!out.seek(offset)) {

    out.close();

    halt(F("Append seek failed"));
  }

  size_t written = out.write(record, RECORD_SIZE);

  out.close();

  if (written != RECORD_SIZE) {

    halt(F("Short write"));
  }

  // Read back the newly written record.

  File in = SD.open(activeFile, FILE_READ);

  if (!in) {

    halt(F("Readback open failed"));
  }

  if (in.size() != offset + RECORD_SIZE ||
      !in.seek(offset)) {

    in.close();

    halt(F("Readback offset or size invalid"));
  }

  uint8_t readback[RECORD_SIZE];

  int received = in.read(readback, RECORD_SIZE);

  in.close();

  if (received != RECORD_SIZE ||
      memcmp(record, readback, RECORD_SIZE) != 0 ||
      !validRecord(readback) ||
      get32(readback + 8) != expectedId) {

    halt(F("Readback or CRC mismatch"));
  }
}

// ============================================================
// 12. SYSTEM INITIALIZATION
// ============================================================

void setup() {

  // Initialize onboard diagnostic LED.

  pinMode(DIAG_LED, OUTPUT);

  digitalWrite(DIAG_LED, LOW);

  // ----------------------------------------------------------
  // STAGE 1: CRC32 SELF-TEST
  // ----------------------------------------------------------

  diagnosticStage = 1;

  const uint8_t check[] = {

    '1', '2', '3', '4', '5',
    '6', '7', '8', '9'
  };

  if (crc32(check, sizeof(check)) != 0xCBF43926UL) {

    halt(F("CRC golden test"));
  }

  // Initialize DHT22.

  dht.begin();

  // ----------------------------------------------------------
  // STAGE 2: MICROSD INITIALIZATION
  // UPDATED IN v0.7.3
  // ----------------------------------------------------------

  diagnosticStage = 2;

  // Keep the MicroSD card deselected
  // before initializing the SPI bus.

  pinMode(SD_CS_PIN, OUTPUT);

  digitalWrite(SD_CS_PIN, HIGH);

  // Explicit STM32 SPI1 pin configuration.

  SPI.setMOSI(SD_MOSI_PIN);
  SPI.setMISO(SD_MISO_PIN);
  SPI.setSCLK(SD_SCK_PIN);

  SPI.begin();

  // Allow additional MicroSD startup time.

  delay(500);

  // Initialize MicroSD card.

  if (!SD.begin(SD_CS_PIN)) {

    halt(F("SD initialization"));
  }

  // ----------------------------------------------------------
  // STAGE 3: DATA RECOVERY
  // ----------------------------------------------------------

  diagnosticStage = 3;

  recover();

  // ----------------------------------------------------------
  // STAGE 4: NORMAL RUNTIME
  // ----------------------------------------------------------

  diagnosticStage = 4;

  nextDeadline = millis() + SAMPLE_MS;

  // Startup and file creation completed.

  digitalWrite(DIAG_LED, HIGH);
}

// ============================================================
// 13. MAIN DATA LOGGING LOOP
// ============================================================

void loop() {

  uint32_t now = millis();

  if ((int32_t)(now - nextDeadline) < 0) {

    return;
  }

  uint32_t missed =
    (now - nextDeadline) / SAMPLE_MS;

  missedDeadlines += missed;

  nextDeadline += (missed + 1UL) * SAMPLE_MS;

  ++attempts;

  // Read environmental sensor.

  float temperature = dht.readTemperature();
  float humidity = dht.readHumidity();

  // Validate sensor readings.

  if (isnan(temperature) ||
      isnan(humidity) ||
      temperature < -40.0f ||
      temperature > 80.0f ||
      humidity < 0.0f ||
      humidity > 100.0f) {

    ++sensorErrors;

    return;
  }

  // Prevent sequence overflow.

  if (lastId == MAX_U32) {

    halt(F("Sequence exhausted"));
  }

  uint32_t id = lastId + 1UL;

  uint8_t record[RECORD_SIZE];

  // Build the binary data record.

  buildRecord(
    record,
    id,
    now,
    (int16_t)roundf(temperature * 10.0f),
    (uint16_t)roundf(humidity * 10.0f)
  );

  // Write and verify the record.

  appendRecord(record, id);

  // Advance sequence only after successful verification.

  lastId = id;
}

// ============================================================
// END OF DATAGUARD v0.7.3
// ============================================================
