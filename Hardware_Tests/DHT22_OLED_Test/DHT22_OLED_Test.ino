// DataGuard hardware test: DHT22 + SSD1306 OLED (no SD card needed)
// Wiring (Blue Pill):
//   DHT22 : VCC -> 3.3V, GND -> G, DATA -> PB0
//   OLED  : VCC -> 3.3V, GND -> G, SDA -> PB7, SCL -> PB6
// Optional serial monitor: Blue Pill PA9 (TX) -> CP2102 RX, 115200 baud, common GND.
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>

static const uint32_t DHT_PIN = PB0;
static const uint32_t SDA_PIN = PB7;
static const uint32_t SCL_PIN = PB6;
static const uint8_t  OLED_W = 128;
static const uint8_t  OLED_H = 64;      // change to 32 if your OLED is 128x32
static const uint32_t SAMPLE_MS = 2500;

static DHT dht(DHT_PIN, DHT22);
static Adafruit_SSD1306 oled(OLED_W, OLED_H, &Wire, -1);

static bool oledOk = false;
static uint8_t oledAddr = 0;
static uint32_t okCount = 0, failCount = 0;
static uint32_t nextSample = 0;

static uint8_t scanI2C() {
  uint8_t first = 0;
  Serial.println(F("I2C scan:"));
  for (uint8_t a = 1; a < 127; ++a) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.print(F("  device at 0x"));
      Serial.println(a, HEX);
      if (!first && (a == 0x3C || a == 0x3D)) first = a;
    }
  }
  if (!first) Serial.println(F("  no OLED found at 0x3C/0x3D"));
  return first;
}

void setup() {
  pinMode(PC13, OUTPUT);
  digitalWrite(PC13, HIGH);
  Serial.begin(115200);
  delay(300);
  Serial.println(F("DataGuard DHT22 + OLED test"));

  Wire.setSDA(SDA_PIN);
  Wire.setSCL(SCL_PIN);
  Wire.begin();

  oledAddr = scanI2C();
  if (oledAddr) {
    oledOk = oled.begin(SSD1306_SWITCHCAPVCC, oledAddr);
  }
  if (oledOk) {
    oled.clearDisplay();
    oled.setTextSize(1);
    oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(0, 0);
    oled.println(F("OLED OK"));
    oled.print(F("addr 0x"));
    oled.println(oledAddr, HEX);
    oled.println(F("Waiting for DHT22..."));
    oled.display();
  }

  dht.begin();
  nextSample = millis() + 2000;   // DHT22 needs ~2 s after power-up
}

void loop() {
  if ((int32_t)(millis() - nextSample) < 0) return;
  nextSample += SAMPLE_MS;

  float t = dht.readTemperature();
  float h = dht.readHumidity();
  bool good = !(isnan(t) || isnan(h) || t < -40.0f || t > 80.0f || h < 0.0f || h > 100.0f);
  if (good) ++okCount; else ++failCount;

  if (good) {
    Serial.print(F("T=")); Serial.print(t, 1);
    Serial.print(F(" C  H=")); Serial.print(h, 1);
  } else {
    Serial.print(F("DHT22 READ FAILED"));
  }
  Serial.print(F("  ok=")); Serial.print(okCount);
  Serial.print(F(" fail=")); Serial.println(failCount);

  if (oledOk) {
    oled.clearDisplay();
    oled.setCursor(0, 0);
    oled.println(F("DataGuard sensor test"));
    if (good) {
      oled.print(F("Temp: ")); oled.print(t, 1); oled.println(F(" C"));
      oled.print(F("Hum : ")); oled.print(h, 1); oled.println(F(" %"));
    } else {
      oled.println(F("DHT22: NO DATA"));
      oled.println(F("check DATA wire PB0"));
    }
    oled.print(F("ok ")); oled.print(okCount);
    oled.print(F("  fail ")); oled.println(failCount);
    oled.print(F("up ")); oled.print(millis() / 1000UL); oled.println(F(" s"));
    oled.display();
  }
  digitalWrite(PC13, good ? LOW : HIGH);
}
