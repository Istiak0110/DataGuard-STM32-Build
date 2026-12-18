
// ============================================================
// DataGuard v0.10.0
// STM32F103C8T6 Blue Pill
// Binary CRC32 Data Logger
// LED Diagnostics + Explicit SPI Configuration
// SSD1306 OLED Status Display + UART Text Output
// Recovery flags damaged records and gaps, then resumes
// Save policy: per-record or periodic (SAVE_EVERY)
// ============================================================

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <DHT.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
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

// SSD1306 OLED 128x64 (optional):
// VCC  -> 3.3V
// GND  -> GND
// SCL  -> PB6
// SDA  -> PB7

// UART text output (optional), 115200 baud:
// PA9  -> CP2102 RXD
// GND  -> CP2102 GND

// Onboard Green LED:
// PC13 (Active LOW)

static const uint32_t SAMPLE_MS = 2500UL;

// Save policy: how many records wait in RAM before one
// verified save to the card.
// 1  = per-record saving, every reading is saved at once.
// 10 = periodic saving, one save every 10 readings (25 s).
// The CI build makes one firmware for each value by
// changing only the number on the #define line below.

#ifndef DG_SAVE_EVERY
#define DG_SAVE_EVERY 1
#endif

static const uint8_t SAVE_EVERY = DG_SAVE_EVERY;

static_assert(
  DG_SAVE_EVERY >= 1 && DG_SAVE_EVERY <= 50,
  "DG_SAVE_EVERY must be 1 to 50"
);

static const uint8_t RECORD_SIZE = 32;
static const uint8_t MAX_SEGMENTS = 20;
static const uint32_t MAX_U32 = 0xFFFFFFFFUL;

static const uint32_t SD_CS_PIN = PA4;
static const uint32_t SD_SCK_PIN = PA5;
static const uint32_t SD_MISO_PIN = PA6;
static const uint32_t SD_MOSI_PIN = PA7;

static const uint32_t DHT_DATA_PIN = PB0;
static const uint32_t DIAG_LED = PC13;

static const uint32_t OLED_SCL_PIN = PB6;
static const uint32_t OLED_SDA_PIN = PB7;
static const uint32_t OLED_I2C_HZ = 400000UL;
static const uint8_t OLED_WIDTH = 128;
static const uint8_t OLED_HEIGHT = 64;

// Samples to wait before looking for a missing OLED again.
static const uint32_t OLED_RETRY_SAMPLES = 4UL;

// The default Serial of this board is USART2 on PA2,
// so USART1 is selected by its pins. RX is not used.
static const uint32_t UART_TX_PIN = PA9;
static const uint32_t UART_RX_PIN = PA10;
static const uint32_t UART_BAUD = 115200UL;

static DHT dht(DHT_DATA_PIN, DHT22);

static Uart uartLog(UART_RX_PIN, UART_TX_PIN);

static Adafruit_SSD1306 oled(
  OLED_WIDTH,
  OLED_HEIGHT,
  &Wire,
  -1,
  OLED_I2C_HZ,
  OLED_I2C_HZ
);

// ============================================================
// 2. SYSTEM VARIABLES
// ============================================================

static uint32_t lastId = 0;
static uint32_t attempts = 0;
static uint32_t sensorErrors = 0;
static uint32_t missedDeadlines = 0;
static uint32_t nextDeadline = 0;

static char activeFile[13];

// Recovery results, counted once at startup.

static uint8_t segmentsFound = 0;
static uint8_t missingFiles = 0;
static uint32_t goodRecords = 0;
static uint32_t damagedRecords = 0;
static uint32_t missingIds = 0;
static uint32_t duplicateIds = 0;
static uint32_t partialTails = 0;

static uint8_t diagnosticStage = 1;

// Records built but not yet on the card. lastId above counts
// only records that are saved and verified.

static uint8_t pending[SAVE_EVERY][RECORD_SIZE];
static uint8_t pendingCount = 0;

// Timing results, also readable over SWD without UART.

static uint32_t recoveryMs = 0;
static uint32_t readyMs = 0;
static uint32_t lastSaveUs = 0;
static uint32_t maxSaveUs = 0;
static uint32_t savesDone = 0;

static bool oledReady = false;
static uint8_t oledAddress = 0;

// ============================================================
// OLED STATUS DISPLAY (ADDED IN v0.8.0)
// ============================================================

// The display is optional and never stops logging.
// After the first I2C error it is switched off, so a loose
// wire costs one short timeout instead of one per transfer.

static bool oledAnswers(uint8_t address) {

  Wire.beginTransmission(address);

  return Wire.endTransmission() == 0;
}

// Sends the frame buffer and stops at the first I2C error.
// Adafruit's display() does not report errors.

static void flushDisplay() {

  const uint8_t window[] = {

    0x00,
    SSD1306_PAGEADDR, 0, (OLED_HEIGHT / 8) - 1,
    SSD1306_COLUMNADDR, 0, OLED_WIDTH - 1
  };

  Wire.beginTransmission(oledAddress);
  Wire.write(window, sizeof(window));

  if (Wire.endTransmission() != 0) {

    oledReady = false;
    return;
  }

  const uint8_t *frame = oled.getBuffer();
  const uint16_t total = (uint16_t)OLED_WIDTH * OLED_HEIGHT / 8;
  const uint8_t chunk = 16;

  for (uint16_t i = 0; i < total; i += chunk) {

    Wire.beginTransmission(oledAddress);
    Wire.write((uint8_t)0x40);
    Wire.write(frame + i, chunk);

    if (Wire.endTransmission() != 0) {

      oledReady = false;
      return;
    }
  }
}

static void startDisplay() {

  oledReady = false;

  Wire.setSDA(OLED_SDA_PIN);
  Wire.setSCL(OLED_SCL_PIN);
  Wire.begin();
  Wire.setClock(OLED_I2C_HZ);

  if (oledAnswers(0x3C)) {

    oledAddress = 0x3C;

  } else if (oledAnswers(0x3D)) {

    oledAddress = 0x3D;

  } else {

    return;
  }

  oledReady = oled.begin(
    SSD1306_SWITCHCAPVCC,
    oledAddress,
    false,
    false
  );

  if (!oledReady) {

    return;
  }

  // Replace the random pixels the OLED shows after power-up.

  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  oled.println(F("DataGuard v0.10.0"));
  oled.println(F("Starting..."));
  oled.print(F("Save every "));
  oled.println(SAVE_EVERY);

  flushDisplay();
}

static void showHalt(const __FlashStringHelper *message) {

  if (!oledReady) {

    return;
  }

  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextWrap(true);
  oled.setCursor(0, 0);

  oled.setTextSize(2);
  oled.println(F("STOPPED"));

  oled.setTextSize(1);
  oled.print(F("Stage "));
  oled.println(diagnosticStage);
  oled.println(message);

  if (diagnosticStage == 2) {

    oled.println(F("Check SD 5V + card,"));
    oled.println(F("then press RESET"));
  }

  flushDisplay();
}

static void showReading(
  bool valid,
  float temperature,
  float humidity
) {

  if (!oledReady) {

    if (attempts % OLED_RETRY_SAMPLES != 0) {

      return;
    }

    Wire.end();
    startDisplay();

    if (!oledReady) {

      return;
    }
  }

  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextWrap(false);

  oled.setTextSize(1);
  oled.setCursor(0, 0);

  if (damagedRecords != 0 ||
      missingIds != 0 ||
      duplicateIds != 0) {

    oled.print(activeFile);
    oled.print(F("  Bad "));
    oled.print(damagedRecords);
    oled.print(F(" Gap "));
    oled.print(missingIds + duplicateIds);

  } else {

    oled.print(F("DataGuard  "));
    oled.print(activeFile);
  }

  oled.setTextSize(2);
  oled.setCursor(0, 12);

  if (valid) {

    oled.print(F("T "));
    oled.print(temperature, 1);
    oled.print(F(" C"));

    oled.setCursor(0, 30);
    oled.print(F("H "));
    oled.print(humidity, 1);
    oled.print(F(" %"));

  } else {

    oled.print(F("DHT22"));
    oled.setCursor(0, 30);
    oled.print(F("NO DATA"));
  }

  oled.setTextSize(1);
  oled.setCursor(0, 48);
  oled.print(F("Saved "));
  oled.print(lastId);

  if (SAVE_EVERY > 1) {

    oled.print(F(" Wait "));
    oled.print(pendingCount);
    oled.print(F("/"));
    oled.print(SAVE_EVERY);
  }

  oled.setCursor(0, 56);
  oled.print(F("Err "));
  oled.print(sensorErrors);
  oled.print(F("  Missed "));
  oled.print(missedDeadlines);

  flushDisplay();
}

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

  digitalWrite(DIAG_LED, HIGH);

  showHalt(message);

  delay(1000);

  while (true) {

    uartLog.print(F("STOPPED at stage "));
    uartLog.print(diagnosticStage);
    uartLog.print(F(": "));
    uartLog.println(message);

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

// Damaged records and gaps are counted, never repaired or
// deleted, and logging resumes after the highest used ID.
// A read error still halts, because the last ID is unknown.

static void scanSegment(const char *name) {

  File f = SD.open(name, FILE_READ);

  if (!f) {

    halt(F("Cannot open existing segment"));
  }

  const uint32_t length = f.size();
  const uint32_t count = length / RECORD_SIZE;

  uint8_t rec[RECORD_SIZE];

  for (uint32_t n = 0; n < count; ++n) {

    if (f.read(rec, RECORD_SIZE) != RECORD_SIZE) {

      f.close();

      halt(F("Cannot read existing segment"));
    }

    if (lastId == MAX_U32) {

      f.close();

      halt(F("Sequence exhausted"));
    }

    const uint32_t expectedId = lastId + 1UL;

    if (!validRecord(rec)) {

      // The damaged record keeps its ID, so no later
      // record can reuse it.

      ++damagedRecords;

      lastId = expectedId;

      continue;
    }

    const uint32_t id = get32(rec + 8);

    ++goodRecords;

    if (id < expectedId) {

      ++duplicateIds;

      continue;
    }

    missingIds += id - expectedId;

    lastId = id;
  }

  // Any incomplete trailing bytes are preserved
  // in the original segment.

  if (length % RECORD_SIZE != 0) {

    ++partialTails;
  }

  f.close();
}

// ============================================================
// 10. RECOVERY AND NEW SEGMENT CREATION
// ============================================================

static void recover() {

  lastId = 0;

  uint8_t nextIndex = 0;

  char name[13];

  for (uint8_t i = 0; i < MAX_SEGMENTS; ++i) {

    filenameFor(i, name);

    if (!SD.exists(name)) {

      continue;
    }

    missingFiles += i - nextIndex;

    nextIndex = (uint8_t)(i + 1);

    ++segmentsFound;

    scanSegment(name);
  }

  // Always continue after the highest existing file.

  if (nextIndex == MAX_SEGMENTS) {

    halt(F("Segment limit reached"));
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

static void printRecovery() {

  uartLog.print(F("Recovery: files "));
  uartLog.print(segmentsFound);
  uartLog.print(F(", good records "));
  uartLog.print(goodRecords);
  uartLog.print(F(", damaged "));
  uartLog.print(damagedRecords);
  uartLog.print(F(", missing IDs "));
  uartLog.print(missingIds);
  uartLog.print(F(", duplicate IDs "));
  uartLog.print(duplicateIds);
  uartLog.print(F(", partial tails "));
  uartLog.print(partialTails);
  uartLog.print(F(", missing files "));
  uartLog.println(missingFiles);

  uartLog.print(F("Logging to "));
  uartLog.print(activeFile);
  uartLog.print(F(", next ID "));
  uartLog.println(lastId + 1UL);
}

// ============================================================
// 11. VERIFIED BATCH APPEND (UPDATED IN v0.10.0)
// ============================================================

// Writes count records in one open/write/close, then reads
// every one back. With SAVE_EVERY 1 this is the same single
// record append as v0.9.0.

static void appendRecords(
  const uint8_t *records,
  uint8_t count,
  uint32_t firstId
) {

  const uint32_t bytes = (uint32_t)count * RECORD_SIZE;

  File out = SD.open(activeFile, FILE_WRITE);

  if (!out) {

    halt(F("Open for append failed"));
  }

  uint32_t offset = out.size();

  if (offset % RECORD_SIZE != 0 ||
      offset > MAX_U32 - bytes) {

    out.close();

    halt(F("Invalid append position"));
  }

  if (!out.seek(offset)) {

    out.close();

    halt(F("Append seek failed"));
  }

  size_t written = out.write(records, bytes);

  out.close();

  if (written != bytes) {

    halt(F("Short write"));
  }

  // Read back every newly written record.

  File in = SD.open(activeFile, FILE_READ);

  if (!in) {

    halt(F("Readback open failed"));
  }

  if (in.size() != offset + bytes ||
      !in.seek(offset)) {

    in.close();

    halt(F("Readback offset or size invalid"));
  }

  uint8_t readback[RECORD_SIZE];

  for (uint8_t i = 0; i < count; ++i) {

    const uint8_t *record =
      records + (uint32_t)i * RECORD_SIZE;

    int received = in.read(readback, RECORD_SIZE);

    if (received != RECORD_SIZE ||
        memcmp(record, readback, RECORD_SIZE) != 0 ||
        !validRecord(readback) ||
        get32(readback + 8) != firstId + i) {

      in.close();

      halt(F("Readback or CRC mismatch"));
    }
  }

  in.close();
}

// Saves all waiting records and times the save.

static void saveWaiting() {

  const uint32_t firstId = lastId + 1UL;

  const uint32_t started = micros();

  appendRecords(&pending[0][0], pendingCount, firstId);

  lastSaveUs = micros() - started;

  if (lastSaveUs > maxSaveUs) {

    maxSaveUs = lastSaveUs;
  }

  ++savesDone;

  // Advance the sequence only after the whole batch
  // is verified on the card.

  lastId += pendingCount;

  pendingCount = 0;

  uartLog.print(F("saved "));
  uartLog.print(firstId);
  uartLog.print(F(".."));
  uartLog.print(lastId);
  uartLog.print(F(" to "));
  uartLog.print(activeFile);
  uartLog.print(F(" in "));
  uartLog.print(lastSaveUs);
  uartLog.println(F(" us"));
}

// ============================================================
// 12. SYSTEM INITIALIZATION
// ============================================================

void setup() {

  // Initialize onboard diagnostic LED.

  pinMode(DIAG_LED, OUTPUT);

  digitalWrite(DIAG_LED, LOW);

  uartLog.begin(UART_BAUD);

  uartLog.println();
  uartLog.println(F("DataGuard v0.10.0"));

  if (SAVE_EVERY == 1) {

    uartLog.println(F("Policy: per-record, save every 1 record"));

  } else {

    uartLog.print(F("Policy: periodic, save every "));
    uartLog.print(SAVE_EVERY);
    uartLog.println(F(" records"));
  }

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

  // Start the OLED first, so an SD failure can be shown.

  startDisplay();

  // Initialize MicroSD card.

  if (!SD.begin(SD_CS_PIN)) {

    halt(F("SD initialization"));
  }

  // ----------------------------------------------------------
  // STAGE 3: DATA RECOVERY
  // ----------------------------------------------------------

  diagnosticStage = 3;

  // Recovery time: from the card being ready until the
  // next segment exists and logging can start.

  const uint32_t recoveryStart = millis();

  recover();

  recoveryMs = millis() - recoveryStart;

  printRecovery();

  // ----------------------------------------------------------
  // STAGE 4: NORMAL RUNTIME
  // ----------------------------------------------------------

  diagnosticStage = 4;

  readyMs = millis();

  uartLog.print(F("Recovery time "));
  uartLog.print(recoveryMs);
  uartLog.print(F(" ms, logging from "));
  uartLog.print(readyMs);
  uartLog.println(F(" ms after reset"));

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

    uartLog.print(F("DHT22 read failed, errors "));
    uartLog.print(sensorErrors);
    uartLog.print(F(" of "));
    uartLog.println(attempts);

    showReading(false, 0.0f, 0.0f);

    return;
  }

  // Prevent sequence overflow. Waiting records already
  // own the IDs after lastId.

  if (MAX_U32 - lastId <= (uint32_t)pendingCount) {

    halt(F("Sequence exhausted"));
  }

  const uint32_t id = lastId + pendingCount + 1UL;

  // Build the binary data record in the waiting buffer.

  buildRecord(
    pending[pendingCount],
    id,
    now,
    (int16_t)roundf(temperature * 10.0f),
    (uint16_t)roundf(humidity * 10.0f)
  );

  ++pendingCount;

  // The record exists only in RAM here. The line is fully
  // sent before any save starts, so the laptop log also
  // lists the records that a power cut destroys.

  uartLog.print(F("ID "));
  uartLog.print(id);
  uartLog.print(F("  T "));
  uartLog.print(temperature, 1);
  uartLog.print(F(" C  H "));
  uartLog.print(humidity, 1);
  uartLog.print(F(" %  waiting "));
  uartLog.print(pendingCount);
  uartLog.print(F(" of "));
  uartLog.println(SAVE_EVERY);
  uartLog.flush();

  // Write and verify when the batch is full. With
  // SAVE_EVERY 1 this happens for every record.

  if (pendingCount == SAVE_EVERY) {

    saveWaiting();
  }

  showReading(true, temperature, humidity);
}

// ============================================================
// END OF DATAGUARD v0.10.0
// ============================================================
