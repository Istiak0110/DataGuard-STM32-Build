// DataGuard SD card diagnostic (raw SPI, no SD library, no DHT22, no OLED).
// Talks to the card with the standard SPI-mode initialisation commands and
// stores what the card answered in RAM, so it can be read with the ST-Link:
//
//   STM32_Programmer_CLI.exe -c port=SWD freq=4000 mode=HOTPLUG -r32 0x20004800 64
//
// Wiring: CS PA4, SCK PA5, MISO PA6, MOSI PA7. The test repeats every 5 s,
// so a card can also be inserted after power-up.
#include <Arduino.h>
#include <SPI.h>

static const uint32_t SD_CS_PIN   = PA4;
static const uint32_t SD_SCK_PIN  = PA5;
static const uint32_t SD_MISO_PIN = PA6;
static const uint32_t SD_MOSI_PIN = PA7;

static volatile uint32_t * const R = (volatile uint32_t *)0x20004800;

// R[] layout (32-bit words)
//  0 magic 0xD1A60001 while running, 0xD1A600FF when a run has finished
//  1 step reached (1=idle read,2=CMD0,3=CMD8,4=ACMD41,5=CMD58,6=read block 0,7=all OK)
//  2 four bytes read with CS high while sending 0xFF (first byte = lowest byte)
//  3 CMD0 R1   (0x01 = card answered, 0xFF = no answer)
//  4 CMD0 attempts used
//  5 CMD8 R1   (0x01 = SD v2 card, 0x05 = old card, 0xFF = no answer)
//  6 CMD8 echo (0x000001AA expected)
//  7 ACMD41 final R1 (0x00 = card ready)
//  8 ACMD41 tries
//  9 CMD58 R1
// 10 OCR register
// 11 CMD17 R1
// 12 data token (0xFE expected)
// 13 bytes 510,511 of block 0 as 16-bit value (0x55AA expected for a formatted card)
// 14 run counter
// 15 SPI clock in Hz
// Line test on MISO (PA6), done once at start-up before SPI is enabled.
// Each value = number of "1" readings out of 64 samples:
// 16 CS high, internal pull-up on MISO
// 17 CS high, internal pull-down on MISO
// 18 CS low,  internal pull-up on MISO
// 19 CS low,  internal pull-down on MISO
// Reading guide: pull-up and pull-down counts that DIFFER (64 vs 0) mean the
// MISO line is floating (not driven by the module). Equal counts mean the module
// drives or holds the line, so power, ground and the MISO wire reach the module.

static void csLow()  { digitalWrite(SD_CS_PIN, LOW); }
static void csHigh() { digitalWrite(SD_CS_PIN, HIGH); SPI.transfer(0xFF); }

static uint8_t sendCmd(uint8_t c, uint32_t arg, uint8_t crc) {
  SPI.transfer(0xFF);
  SPI.transfer((uint8_t)(0x40 | c));
  SPI.transfer((uint8_t)(arg >> 24));
  SPI.transfer((uint8_t)(arg >> 16));
  SPI.transfer((uint8_t)(arg >> 8));
  SPI.transfer((uint8_t)arg);
  SPI.transfer(crc);
  uint8_t r = 0xFF;
  for (uint8_t i = 0; i < 10; ++i) {
    r = SPI.transfer(0xFF);
    if (!(r & 0x80)) break;
  }
  return r;
}

static void runTest() {
  for (uint8_t i = 1; i < 14; ++i) R[i] = 0;
  R[0] = 0xD1A60001UL;

  // Step 1: idle line. 80+ clocks with CS high, record what MISO shows.
  csHigh();
  uint32_t idle = 0;
  for (uint8_t i = 0; i < 10; ++i) {
    uint8_t b = SPI.transfer(0xFF);
    if (i < 4) idle |= ((uint32_t)b) << (8 * i);
  }
  R[2] = idle;
  R[1] = 1;

  // Step 2: CMD0 (go idle). Expect R1 = 0x01.
  uint8_t r1 = 0xFF;
  uint8_t tries = 0;
  for (; tries < 10; ++tries) {
    csLow();
    r1 = sendCmd(0, 0, 0x95);
    csHigh();
    if (r1 == 0x01) { ++tries; break; }
    delay(10);
  }
  R[3] = r1;
  R[4] = tries;
  R[1] = 2;
  if (r1 != 0x01) { R[0] = 0xD1A600FFUL; return; }

  // Step 3: CMD8 (interface condition).
  csLow();
  r1 = sendCmd(8, 0x1AA, 0x87);
  uint32_t echo = 0;
  for (uint8_t i = 0; i < 4; ++i) echo = (echo << 8) | SPI.transfer(0xFF);
  csHigh();
  R[5] = r1;
  R[6] = echo;
  R[1] = 3;
  bool v2 = (r1 == 0x01);
  if (r1 == 0xFF) { R[0] = 0xD1A600FFUL; return; }

  // Step 4: ACMD41 until the card leaves idle.
  uint16_t n = 0;
  for (; n < 1000; ++n) {
    csLow();
    sendCmd(55, 0, 0x65);
    r1 = sendCmd(41, v2 ? 0x40000000UL : 0UL, 0x77);
    csHigh();
    if (r1 == 0x00) break;
    delay(1);
  }
  R[7] = r1;
  R[8] = n;
  R[1] = 4;
  if (r1 != 0x00) { R[0] = 0xD1A600FFUL; return; }

  // Step 5: CMD58 (read OCR).
  csLow();
  r1 = sendCmd(58, 0, 0xFD);
  uint32_t ocr = 0;
  for (uint8_t i = 0; i < 4; ++i) ocr = (ocr << 8) | SPI.transfer(0xFF);
  csHigh();
  R[9] = r1;
  R[10] = ocr;
  R[1] = 5;

  // Step 6: read block 0 (the partition table / boot sector).
  csLow();
  r1 = sendCmd(17, 0, 0xFF);
  R[11] = r1;
  if (r1 != 0x00) { csHigh(); R[0] = 0xD1A600FFUL; return; }
  uint8_t token = 0xFF;
  for (uint16_t i = 0; i < 5000; ++i) {
    token = SPI.transfer(0xFF);
    if (token != 0xFF) break;
  }
  R[12] = token;
  uint8_t b510 = 0, b511 = 0;
  if (token == 0xFE) {
    for (uint16_t i = 0; i < 512; ++i) {
      uint8_t b = SPI.transfer(0xFF);
      if (i == 510) b510 = b;
      if (i == 511) b511 = b;
    }
    SPI.transfer(0xFF);
    SPI.transfer(0xFF);
  }
  csHigh();
  R[13] = ((uint32_t)b510 << 8) | b511;
  R[1] = 6;
  if (token == 0xFE) R[1] = 7;
  R[0] = 0xD1A600FFUL;
}

static uint32_t sampleMiso(uint32_t mode) {
  pinMode(SD_MISO_PIN, mode);
  delay(2);
  uint32_t ones = 0;
  for (uint8_t i = 0; i < 64; ++i) {
    ones += digitalRead(SD_MISO_PIN) ? 1 : 0;
    delayMicroseconds(50);
  }
  return ones;
}

void setup() {
  pinMode(SD_CS_PIN, OUTPUT);
  digitalWrite(SD_CS_PIN, HIGH);
  delay(500);                      // let the module power up

  // MISO line test (SPI not enabled yet)
  digitalWrite(SD_CS_PIN, HIGH);
  R[16] = sampleMiso(INPUT_PULLUP);
  R[17] = sampleMiso(INPUT_PULLDOWN);
  digitalWrite(SD_CS_PIN, LOW);
  R[18] = sampleMiso(INPUT_PULLUP);
  R[19] = sampleMiso(INPUT_PULLDOWN);
  digitalWrite(SD_CS_PIN, HIGH);
  pinMode(SD_MISO_PIN, INPUT);
  SPI.setMOSI(SD_MOSI_PIN);
  SPI.setMISO(SD_MISO_PIN);
  SPI.setSCLK(SD_SCK_PIN);
  SPI.begin();
  SPI.beginTransaction(SPISettings(250000, MSBFIRST, SPI_MODE0));
  R[14] = 0;
  R[15] = 250000;
}

void loop() {
  runTest();
  R[14] = R[14] + 1;
  delay(5000);
}
