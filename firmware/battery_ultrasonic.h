// Battery voltage and two HC-SR04 ultrasonics for the rover's Arduino DUE (3.3 V logic!).
// Wiring and how to test: integration/battery.md and integration/ultrasonic.md.
//
// Serial, alongside the existing 'v' / 'e' / 'c' (and 'l' / 'h') lines (rover_master_node.py):
//   out  b <volts>                 battery, twice a second
//   out  u <left cm> <right cm>    ultrasonics, ~8 times a second; -1 = no echo (nothing in range)
//                                  one sensor (US_COUNT 1): u <cm> -1
//
// Add to the main sketch:
//   #include "battery_ultrasonic.h"
//   setup():   battery_setup();  ultrasonic_setup();
//   loop():    battery_update(); ultrasonic_update();
// Neither blocks: the echoes are timed by pin interrupts, so the motor loop and encoders keep
// their timing (pulseIn() would stall loop() for up to 25 ms per sensor).
//
// Pins below are suggestions on the Due's free double row (22-53) and A1. Change them if the
// main sketch already uses them.
#pragma once
#include <Arduino.h>

// ---------------------------------------------------------------- battery
// The rover's battery: 6S LiPo (Multistar), 22.2 V nominal, 25.2 V full.
// Divider: battery + -> 100k -> A1 -> 12k -> GND, 100 nF from A1 to GND.
// A1 sees battery * 12 / 112: a full 25.2 V pack reads 2.70 V, and 30.8 V would be needed to reach
// the Due's 3.3 V limit (NEVER put more than 3.3 V on a Due pin). Don't use a smaller top resistor.
const uint8_t BATTERY_PIN = A1;
const float BATTERY_DIVIDER = (100.0f + 12.0f) / 12.0f;
// Calibrate once: compare the 'b' value with a multimeter on the battery and set
// BATTERY_CAL = multimeter / reported (resistors are 1-5 % off).
const float BATTERY_CAL = 1.000f;
const unsigned long BATTERY_REPORT_MS = 500;

static float battery_filtered = -1.0f;
static unsigned long battery_last_report = 0;

inline void battery_setup() {
  analogReadResolution(12);  // Due: 0..4095 over 0..3.3 V
}

inline void battery_update() {
  float v = analogRead(BATTERY_PIN) * (3.3f / 4095.0f) * BATTERY_DIVIDER * BATTERY_CAL;
  // smooth out motor noise; the battery itself changes slowly
  battery_filtered = battery_filtered < 0 ? v : battery_filtered + 0.05f * (v - battery_filtered);
  unsigned long now = millis();
  if (now - battery_last_report >= BATTERY_REPORT_MS) {
    battery_last_report = now;
    Serial.print("b ");
    Serial.println(battery_filtered, 2);
  }
}

// ---------------------------------------------------------------- ultrasonics
// HC-SR04 runs on 5 V. TRIG takes the Due's 3.3 V fine. ECHO is 5 V: put a divider on it
// (ECHO -> 1k -> Due pin -> 1.8k -> GND, 5 V becomes 3.2 V) or it will damage the Due.
// Plan 1: one sensor in the middle -> US_COUNT 1 (wired to the first pair, D22/D23).
// Plan 2: one in front of each front wheel -> US_COUNT 2 (left D22/D23, right D24/D25).
#ifndef US_COUNT
#define US_COUNT 2
#endif
const uint8_t US_TRIG[2] = {22, 24};  // left (or the only one), right
const uint8_t US_ECHO[2] = {23, 25};
const unsigned long US_TIMEOUT_US = 25000;  // ~4.3 m round trip; past this = no echo
const unsigned long US_GAP_MS = 60;         // one sensor at a time, 60 ms apart, so they don't hear each other

static volatile unsigned long us_rise[2] = {0, 0};
static volatile unsigned long us_width[2] = {0, 0};
static volatile bool us_done[2] = {false, false};
static int us_cm[2] = {-1, -1};
static uint8_t us_turn = 0;
static unsigned long us_fired_ms = 0;
static bool us_waiting = false;
static uint8_t us_reports = 0;

inline void us_isr(uint8_t i) {
  if (digitalRead(US_ECHO[i])) {
    us_rise[i] = micros();
  } else if (us_rise[i]) {
    us_width[i] = micros() - us_rise[i];
    us_done[i] = true;
  }
}
inline void us_isr0() { us_isr(0); }
inline void us_isr1() { us_isr(1); }

inline void ultrasonic_setup() {
  for (uint8_t i = 0; i < US_COUNT; i++) {
    pinMode(US_TRIG[i], OUTPUT);
    digitalWrite(US_TRIG[i], LOW);
    pinMode(US_ECHO[i], INPUT);
  }
  attachInterrupt(digitalPinToInterrupt(US_ECHO[0]), us_isr0, CHANGE);
  if (US_COUNT > 1) attachInterrupt(digitalPinToInterrupt(US_ECHO[1]), us_isr1, CHANGE);
}

inline void ultrasonic_update() {
  unsigned long now = millis();
  if (us_waiting) {
    uint8_t i = us_turn;
    if (us_done[i]) {
      unsigned long w = us_width[i];
      us_cm[i] = (w > 0 && w < US_TIMEOUT_US) ? (int)(w / 58UL) : -1;  // 58 us per cm, there and back
      us_waiting = false;
    } else if (now - us_fired_ms > US_TIMEOUT_US / 1000 + 5) {
      us_cm[i] = -1;
      us_waiting = false;
    }
    if (!us_waiting) {
      if (US_COUNT > 1) us_turn ^= 1;
      if (++us_reports == US_COUNT) {  // every sensor fresh: report (-1 for an unused slot)
        if (US_COUNT == 1) us_cm[1] = -1;
        us_reports = 0;
        Serial.print("u ");
        Serial.print(us_cm[0]);
        Serial.print(' ');
        Serial.println(us_cm[1]);
      }
    }
    return;
  }
  if (now - us_fired_ms < US_GAP_MS) return;
  uint8_t i = us_turn;
  us_done[i] = false;
  us_rise[i] = 0;
  digitalWrite(US_TRIG[i], HIGH);
  delayMicroseconds(10);
  digitalWrite(US_TRIG[i], LOW);
  us_fired_ms = now;
  us_waiting = true;
}
