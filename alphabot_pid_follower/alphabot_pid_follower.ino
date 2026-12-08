#include "TRSensors.h"

#define NUM_SENSORS 5

const int L_PWM = 5, L_FWD = A0, L_BWD = A1, R_PWM = 6, R_FWD = A3, R_BWD = A2;
const float KP = 0.045, KI = 0.0001, KD = 0.04;
const int BASE_PWM = 135, LOOP_MS = 10;

// ===== NEW: minimum acceptable (max - min) per sensor, raw 0-1023 =====
const int MIN_RANGE = 300;   // tune this after looking at your real min/max values
// ===== END NEW =====

TRSensors trs = TRSensors();
unsigned int sensorValues[NUM_SENSORS];
unsigned long stepTime;
float iTerm = 0, prevE = 0, inner = -85;
int dir = 1, lostCnt = 0;
bool searching = false;

void setMotors(int l, int r) {
  int tl = -r, tr = -l;   // motor wiring is crossed on this board
  digitalWrite(L_FWD, tl > 0); digitalWrite(L_BWD, tl < 0);
  digitalWrite(R_FWD, tr > 0); digitalWrite(R_BWD, tr < 0);
  analogWrite(L_PWM, min(abs(tl), 255));
  analogWrite(R_PWM, min(abs(tr), 255));
}

// ===== NEW: calibration check =====
// Returns true only if every sensor saw a big enough difference between black and white
bool calibrationOK() {
  for (int i = 0; i < NUM_SENSORS; i++)
    if ((int)trs.calibratedMax[i] - (int)trs.calibratedMin[i] < MIN_RANGE) return false;
  return true;
}

// ===== NEW: calibration sweep (replaces the old 24-step loop in setup) =====
void runCalibration() {
  // trs.resetCalibration();  // uncomment ONLY if your TRSensors library has it,
                              // otherwise you get a compile error
  for (int i = 0; i < 60; i++) {                    // wider sweep, 60 steps
    int phase = i % 30;
    int d = (phase < 8 || phase >= 23) ? 1 : -1;    // symmetric sweep around the start
    setMotors(d * 105, -d * 105); delay(40);
    setMotors(0, 0);              delay(20);
    trs.calibrate();
    trs.calibrate();                                // 2 calls per stop = more samples
  }
}
// ===== END NEW =====

void setup() {
  pinMode(L_PWM, OUTPUT); pinMode(L_FWD, OUTPUT); pinMode(L_BWD, OUTPUT);
  pinMode(R_PWM, OUTPUT); pinMode(R_FWD, OUTPUT); pinMode(R_BWD, OUTPUT);

  Serial.begin(115200);
  delay(1500);

  // ===== NEW: calibrate up to 3 times until the check passes =====
  int tries = 0;
  do { runCalibration(); tries++; } while (!calibrationOK() && tries < 3);
  // ===== END NEW =====

  for (int i = 0; i < NUM_SENSORS; i++) { Serial.print(trs.calibratedMin[i]); Serial.print(' '); }
  Serial.println();
  for (int i = 0; i < NUM_SENSORS; i++) { Serial.print(trs.calibratedMax[i]); Serial.print(' '); }
  Serial.println();

  // ===== NEW: stop the robot if calibration failed =====
  if (!calibrationOK()) {
    Serial.println("CAL FAIL");
    setMotors(0, 0);
    while (1);            // halt forever
  }
  Serial.println("CAL OK");
  // ===== END NEW =====

  delay(1000);
  stepTime = millis();
  setMotors(120, 120);  // forward
  delay(800);
  setMotors(0, 0);
}

void loop() {
  while (millis() - stepTime < LOOP_MS) {}
  stepTime += LOOP_MS;

  //int e = trs.readLine(sensorValues) - 2000;
  int pos = trs.readLine(sensorValues);
  int e = pos - 2000;

  bool lost = true;
  for (int i = 0; i < NUM_SENSORS; i++)
    if (sensorValues[i] > 200) { lost = false; break; }   // any sensor sees the line
      if (lost) {
        if (searching) {
          if (++lostCnt >= 5) {
            dir = (e > 0) ? 1 : -1;     // e is ±2000 = last side the line was seen on
            inner = -85;
            iTerm = 0; prevE = 0;
            searching = true;
          }
          return;
        }
      inner = min(145.0f, inner + 0.8f);
      setMotors(dir > 0 ? 150 : (int)inner, dir > 0 ? (int)inner : 150);

  } else {
    if (searching) { iTerm = 0; prevE = e; searching = false; }
    lostCnt = 0;
    iTerm = constrain(iTerm + KI * e, -25.0f, 25.0f);
    float u = KP * e + iTerm + KD * (e - prevE);
    prevE = e;
    setMotors(constrain(BASE_PWM + (int)u, 0, 255), constrain(BASE_PWM - (int)u, 0, 255));
  }
}