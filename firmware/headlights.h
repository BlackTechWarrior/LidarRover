// Headlights for the rover's Arduino Mega: OFF / ON / AUTO from a light sensor.
//
// Wiring: logic-level MOSFET (IRLZ44N / IRLB8721) gate on pin 45 through 100 ohm, 10k gate
// pull-down, lights on the battery side through an inline fuse. LDR divider on A0, mounted
// facing up and shaded from the lights' own beam (or AUTO turns itself off and flickers).
//
// Serial, alongside the existing 'v' / 'e' / 'c' lines (rover_master_node.py):
//   in   l <0|1|2>          OFF / ON / AUTO
//   out  h <on 0|1> <ldr>   state and raw A0 reading, twice a second
//
// Add to the main sketch:
//   #include "headlights.h"
//   setup():                 headlights_setup();
//   loop():                  headlights_update();
//   where it reads a header: else if (header == 'l') headlights_set(Serial.parseInt());
//
// Calibrate in the dark lab: watch the 'h' lines with the lights off, then on, and set
// DARK_ON below the dark reading and BRIGHT_OFF above (dark reading + the lights' own glow).
// The gap between them has to be bigger than what the lights add, or AUTO oscillates.
#pragma once
#include <Arduino.h>

const uint8_t HEADLIGHT_PIN = 45;  // Timer5: pins 9/10 are Timer2, which NewPing uses
const uint8_t LDR_PIN = A0;
// analogRead is higher when brighter (LDR to 5 V, fixed resistor to GND); flip the
// comparisons below if the divider is wired the other way round
const int DARK_ON = 300;           // AUTO turns on below this...
const int BRIGHT_OFF = 450;        // ...and off above this
const unsigned long HOLD_MS = 1500;    // light level must stay past a threshold this long
const unsigned long REPORT_MS = 500;

enum HeadlightMode : uint8_t { HEADLIGHTS_OFF = 0, HEADLIGHTS_ON = 1, HEADLIGHTS_AUTO = 2 };

static HeadlightMode headlight_mode = HEADLIGHTS_AUTO;  // AUTO from power-up
static bool headlights_on = false;
static unsigned long headlight_since = 0;   // when the reading crossed the threshold
static unsigned long headlight_reported = 0;
static int headlight_ldr = 0;

static void headlights_write(bool on) {
  headlights_on = on;
  digitalWrite(HEADLIGHT_PIN, on ? HIGH : LOW);  // full on / off: PWM dimming bands the camera
}

void headlights_setup() {
  pinMode(HEADLIGHT_PIN, OUTPUT);
  headlights_write(false);
}

void headlights_set(long mode) {
  if (mode < HEADLIGHTS_OFF || mode > HEADLIGHTS_AUTO) return;
  headlight_mode = (HeadlightMode)mode;
  headlight_since = 0;
  if (headlight_mode != HEADLIGHTS_AUTO) headlights_write(headlight_mode == HEADLIGHTS_ON);
}

void headlights_update() {
  unsigned long now = millis();
  headlight_ldr = analogRead(LDR_PIN);

  if (headlight_mode == HEADLIGHTS_AUTO) {
    bool want_change = headlights_on ? headlight_ldr > BRIGHT_OFF : headlight_ldr < DARK_ON;
    if (!want_change) {
      headlight_since = 0;
    } else if (headlight_since == 0) {
      headlight_since = now;
    } else if (now - headlight_since >= HOLD_MS) {
      headlights_write(!headlights_on);
      headlight_since = 0;
    }
  }

  if (now - headlight_reported >= REPORT_MS) {
    headlight_reported = now;
    Serial.print("h ");
    Serial.print(headlights_on ? 1 : 0);
    Serial.print(' ');
    Serial.println(headlight_ldr);
  }
}
