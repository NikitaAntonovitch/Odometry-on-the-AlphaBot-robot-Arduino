#pragma once
// Host fake of the TRSensors library for lab2_stage6_trsensors.
// The calibrate()/readCalibrated()/readLine() maths below are a line-by-line
// transcription of the real library (TRSensors/TRSensors/TRSensors.cpp):
//  - calibrate(): 10x AnalogRead, per-call min/max, then the record step:
//      min_this > calibratedMax -> calibratedMax = min_this
//      max_this < calibratedMin -> calibratedMin = max_this
//    Constructor seeds calibratedMin=1023 / calibratedMax=0.
//    NOTE: with a constant sensor signal this seeds min=max=same value,
//    i.e. a collapsed span - exactly the 24.11 "no line" bench bug when
//    the old 400-loop closed in ~0.3 s before the hand sweep started.
//  - readCalibrated(): denominator = max-min; 0 denominator -> x=0;
//    x = (v-min)*1000/denominator clamped 0..1000.
//  - readLine(): 1000-v inversion when !white_line, on-line test any
//    value > 300, average only values > 50, weights i*1000, lost
//    sentinels -1 / 4001 with side memory in static last_value.
//
// Bench model (09-11 / 24-11 measurements): dark line raw ~400 (LOW),
// background raw ~900..960 (HIGH, per-channel spread). The operator's
// hand sweep is SLOW: at any instant the strip sits on one surface mix,
// so during calibration each channel sees the line during its own
// sub-window of the sweep and the background otherwise.

#include "Arduino.h"

// bench-raw constants shared with the test program
static const unsigned int FAKE_LINE_RAW = 400;                      // dark line (LOW)
static const unsigned int FAKE_BG_RAW[5] = { 937, 900, 960, 920, 947 }; // background (HIGH)

#define NSENSORS_STUB 5

class TRSensors {
public:
  // test scenario: what the "ADC" sees
  //   sweepStartMs/sweepDurationMs - when the hand sweep crosses the strip
  //     during CALIBRATION (each channel sees the line for duration/5 ms)
  //   linePos - where the line is for readCalibrated/readLine (-1 = none)
  struct Scenario {
    unsigned long sweepStartMs;
    unsigned long sweepDurationMs;
    int linePos;
    unsigned char whiteLine;
  };

  Scenario scenario;

  unsigned char _numSensors;
  unsigned int calibratedMin[NSENSORS_STUB];
  unsigned int calibratedMax[NSENSORS_STUB];

  TRSensors() {
    _numSensors = NSENSORS_STUB;
    for (int i = 0; i < NSENSORS_STUB; i++) {
      calibratedMin[i] = 1023;
      calibratedMax[i] = 0;
    }
    scenario.sweepStartMs = 0;
    scenario.sweepDurationMs = 0;   // 0 = never in sweep -> static background
    scenario.linePos = -1;
    scenario.whiteLine = 0;
  }

  // raw value channel i returns during CALIBRATION at sim time millis():
  // the line is over channel i during its fifth of the sweep window
  unsigned int calibRaw(uint8_t i) {
    unsigned long now = millis();
    unsigned long since = now - scenario.sweepStartMs;   // unsigned: wrap-safe
    if (scenario.sweepDurationMs > 0 && since < scenario.sweepDurationMs) {
      unsigned long slot = scenario.sweepDurationMs / NSENSORS_STUB;
      if (since / slot == i) return FAKE_LINE_RAW;
    }
    return FAKE_BG_RAW[i];
  }

  void AnalogRead(unsigned int *sensor_values) {
    for (int i = 0; i < (int)_numSensors; i++)
      sensor_values[i] = calibRaw((uint8_t)i);
  }

  void calibrate() {
    int i;
    unsigned int sensor_values[NSENSORS_STUB];
    unsigned int max_sensor_values[NSENSORS_STUB];
    unsigned int min_sensor_values[NSENSORS_STUB];

    int j;
    for (j = 0; j < 10; j++) {
      AnalogRead(sensor_values);
      for (i = 0; i < (int)_numSensors; i++) {
        if (j == 0 || max_sensor_values[i] < sensor_values[i])
          max_sensor_values[i] = sensor_values[i];
        if (j == 0 || min_sensor_values[i] > sensor_values[i])
          min_sensor_values[i] = sensor_values[i];
      }
    }

    for (i = 0; i < (int)_numSensors; i++) {
      if (min_sensor_values[i] > calibratedMax[i])
        calibratedMax[i] = min_sensor_values[i];
      if (max_sensor_values[i] < calibratedMin[i])
        calibratedMin[i] = max_sensor_values[i];
    }
  }

  void readCalibrated(unsigned int *sensor_values) {
    int i;
    // the real readCalibrated() re-reads the ADC; here the "strip view"
    // comes from the line scene: dark line raw 400 under linePos, background
    // otherwise (bench 09-11: line LOW 170-350, background HIGH 700-900)
    for (i = 0; i < (int)_numSensors; i++)
      sensor_values[i] = (i == scenario.linePos) ? FAKE_LINE_RAW : FAKE_BG_RAW[i];

    for (i = 0; i < (int)_numSensors; i++) {
      unsigned int denominator;

      denominator = calibratedMax[i] - calibratedMin[i];

      signed int x = 0;
      if (denominator != 0)
        x = (((signed long)sensor_values[i]) - calibratedMin[i])
            * 1000 / denominator;
      if (x < 0)
        x = 0;
      else if (x > 1000)
        x = 1000;
      sensor_values[i] = x;
    }
  }

  int readLine(unsigned int *sensor_values, unsigned char white_line = 0) {
    unsigned char i, on_line = 0;
    unsigned long avg;
    unsigned int sum;
    static int last_value = 0;   // side memory, as in the real library

    readCalibrated(sensor_values);

    avg = 0;
    sum = 0;

    for (i = 0; i < _numSensors; i++) {
      int value = sensor_values[i];

      if (!white_line)
        value = 1000 - value;
      sensor_values[i] = value;
      if (value > 300) {
        on_line = 1;
      }

      if (value > 50) {
        avg += (long)(value) * (i * 1000);
        sum += value;
      }
    }

    if (!on_line) {
      if (last_value < (_numSensors - 1) * 1000 / 2)
        return -1;
      else
        return (_numSensors - 1) * 1000 + 1;
    }

    last_value = avg / sum;
    return last_value;
  }
};
