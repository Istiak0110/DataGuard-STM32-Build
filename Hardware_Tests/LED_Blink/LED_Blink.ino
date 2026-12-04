/*
 * DataGuard - Hardware Test 01
 * STM32 Blue Pill LED Blink Test
 *
 * Target: STM32F103C8T6
 * LED: PC13 (Active LOW)
 *
 * Pattern: Two short flashes followed
 * by a two-second pause.
 */

#include <Arduino.h>

#define TEST_LED PC13

void setup() {
  pinMode(TEST_LED, OUTPUT);
  digitalWrite(TEST_LED, HIGH);
}

void loop() {
  // First flash
  digitalWrite(TEST_LED, LOW);
  delay(200);
  digitalWrite(TEST_LED, HIGH);
  delay(200);

  // Second flash
  digitalWrite(TEST_LED, LOW);
  delay(200);
  digitalWrite(TEST_LED, HIGH);

  // Long pause
  delay(2000);
}
