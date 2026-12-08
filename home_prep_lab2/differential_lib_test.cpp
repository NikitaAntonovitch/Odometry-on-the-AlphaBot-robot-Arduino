// differential_lib_test.cpp - old sensor layer (lab2_stage6_track, 21.11
// teacher-fixed computePosition) vs new library path (lab2_stage6_trsensors,
// trs.readLine) fed IDENTICAL scenarios. Proves the refactor preserves
// behaviour on the operating envelope and quantifies the two boundary zones
// where the library's thresholds differ from ours.
//
// copied VERBATIM (arduino bits stripped):
//   TRSensors::readCalibrated + readLine  (TRSensors.cpp 144-236)
//   old sketch: computePosition, readError, lineLost  (stage6 2026-11-21)
//   new sketch: readError, lineLost                    (2026-11-22 refactor)
//   pidStep + pidReset (both sketches identical since 21.11 D-fix)
//
// scenarios inject RAW adc values (0..1023) straight into AnalogRead's slot;
// both paths share the SAME calibration arrays, so any difference comes from
// the position/lost-line logic alone.
//
// BOARD CONVENTION (bench 09-11, HW-VERIFIED): dark line -> raw LOW (~200),
// background -> raw HIGH (~800). After calibration: cal(line)~0 (calMin end),
// cal(background)~1000 (calMax end). Stored/inverted values (1000-v):
// line ~1000, background ~0. white_line=0 -> library inverts (our track);
// white_line=1 -> no inversion (bright/reflective line at the calMax end).
//
// build: PATH='/c/msys64/ucrt64/bin:$PATH' g++ -O1 -std=c++11 -Wall -Wextra
//        -o differential_lib_test.exe differential_lib_test.cpp

#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstdint>

static const uint8_t NUM_SENSORS = 5;
static const int SETPOINT = 2000;
static const int LOST_LIMIT = 2000;
static const int ON_LINE_CAL_MIN = 300;   // old crossing test threshold
static const int CROSSING_THRESHOLD = 3;
static const int PWM_MAX = 255;
static const float PID_D_FILTER_ALPHA = 0.25f;
static const float PID_DT_SCALE = 50.0f;

// ===== injected raw adc + shared calibration =====
static unsigned int g_raw[NUM_SENSORS];      // test writes here
static unsigned int g_calMin[NUM_SENSORS];
static unsigned int g_calMax[NUM_SENSORS];

static void mockAnalogRead(unsigned int* v) {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) v[i] = g_raw[i];
}

// ============ LIBRARY PATH (verbatim TRSensors.cpp) ============
static void lib_readCalibrated(unsigned int* sensor_values) {
  mockAnalogRead(sensor_values);
  for (int i = 0; i < NUM_SENSORS; i++) {
    unsigned int denominator = g_calMax[i] - g_calMin[i];
    signed int x = 0;
    if (denominator != 0)
      x = (((signed long)sensor_values[i]) - g_calMin[i]) * 1000 / denominator;
    if (x < 0) x = 0;
    else if (x > 1000) x = 1000;
    sensor_values[i] = x;
  }
}

// verbatim readLine: static last_value INSIDE, returns -1/4001 when lost
static int lib_readLine(unsigned int* sensor_values, unsigned char white_line) {
  unsigned char i, on_line = 0;
  unsigned long avg;
  unsigned int sum;
  static int last_value = 0; // assume initially that the line is left.

  lib_readCalibrated(sensor_values);

  avg = 0;
  sum = 0;
  for (i = 0; i < NUM_SENSORS; i++) {
    int value = sensor_values[i];
    if (!white_line) value = 1000 - value;
    sensor_values[i] = value;
    if (value > 300) on_line = 1;
    if (value > 50) {
      avg += (long)(value) * (i * 1000);
      sum += value;
    }
  }

  if (!on_line) {
    if (last_value < (NUM_SENSORS - 1) * 1000 / 2) return -1;
    else return (NUM_SENSORS - 1) * 1000 + 1;
  }

  last_value = avg / sum;
  return last_value;
}

// ===== NEW sketch path (lab2_stage6_trsensors.ino, verbatim) =====
static int new_readError(unsigned int* sensorValues, unsigned char whiteLine) {
  int e = lib_readLine(sensorValues, whiteLine) - SETPOINT;   // signed int
  return e;
}
static bool new_lineLost(int e) {
  return abs(e) > LOST_LIMIT;
}

// ============ OLD sketch path (lab2_stage6_track 21.11, verbatim) ============
static bool lineDarkFlag = true;
static int  lineLostSumMin = 250;
static int  lastGoodError = 0;
static bool lineVisibleNow = false;

static long old_computePosition(unsigned int* sensorValues, bool& lineVisible) {
  lib_readCalibrated(sensorValues);   // old code called trs.readCalibrated

  long sum = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    int v = (int)sensorValues[i];
    if (lineDarkFlag) v = 1000 - v;
    if (v < 0) v = 0;
    sensorValues[i] = (unsigned int)v;
    sum += v;
  }

  if (sum < lineLostSumMin) {
    lineVisible = false;
    return -1;
  }

  long weighted = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    weighted += (long)sensorValues[i] * ((long)i * 1000);
  }
  lineVisible = true;
  return weighted / sum;
}

static int old_readError(unsigned int* sensorValues) {
  bool visible = false;
  long pos = old_computePosition(sensorValues, visible);   // local ref, as the sketch does
  lineVisibleNow = visible;
  if (!visible) return lastGoodError;
  int e = (int)(pos - SETPOINT);
  lastGoodError = e;
  return e;
}
static bool old_lineLost(int /*e*/) {
  return !lineVisibleNow;
}

// crossing test (identical in both sketches, runs on the stored values)
static bool isCrossing(unsigned int* sensorValues) {
  uint8_t onLine = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if ((int)sensorValues[i] >= ON_LINE_CAL_MIN) onLine++;
  }
  return onLine >= CROSSING_THRESHOLD;
}

// ============ PID (verbatim from both sketches - identical since 21.11) =====
static float integral = 0.0f, filteredError = 0.0f, prevFilteredError = 0.0f;
static bool filterSeeded = false;
static float kp = 0.25f, ki = 0.0f, kd = 0.05f, iLimit = 1000.0f;

static void pidReset() {
  integral = filteredError = prevFilteredError = 0.0f;
  filterSeeded = false;
}
static int pidStep(int error) {
  float p = kp * (float)error;
  float d = 0.0f;
  if (!filterSeeded) {
    filteredError = (float)error;
    prevFilteredError = filteredError;
    filterSeeded = true;
  } else {
    filteredError += PID_D_FILTER_ALPHA * ((float)error - filteredError);
    d = kd * (filteredError - prevFilteredError) * PID_DT_SCALE;
    prevFilteredError = filteredError;
  }
  float uPre = p + integral + d;
  bool atPosRail = (uPre >= PWM_MAX);
  bool atNegRail = (uPre <= -PWM_MAX);
  bool windPos = atPosRail && (ki * (float)error > 0);
  bool windNeg = atNegRail && (ki * (float)error < 0);
  if (!windPos && !windNeg) {
    integral += ki * (float)error;
    if (integral >  iLimit) integral =  iLimit;
    if (integral < -iLimit) integral = -iLimit;
  }
  long u = (long)(p + integral + d);
  if (u >  PWM_MAX) u =  PWM_MAX;
  if (u < -PWM_MAX) u = -PWM_MAX;
  return (int)u;
}

// ===== helpers =====
static int g_pass = 0, g_fail = 0, g_diff = 0;
static void check(const char* name, bool ok) {
  printf("%-52s %s\n", name, ok ? "PASS" : "FAIL");
  ok ? g_pass++ : g_fail++;
}
static void noteDiff(const char* name) {
  printf("%-52s EXPECTED-DIFF (declared)\n", name);
  g_diff++;
}
// nominal calibration: line raw ~200 (dark), background raw ~800 (bright)
static void nominalCal() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { g_calMin[i] = 200; g_calMax[i] = 800; }
}
// set the 5 raw adc values explicitly (line scene = which sensors sit low)
static void setRaw5(int r0, int r1, int r2, int r3, int r4) {
  g_raw[0] = r0; g_raw[1] = r1; g_raw[2] = r2; g_raw[3] = r3; g_raw[4] = r4;
}

int main() {
  unsigned int svOld[NUM_SENSORS], svNew[NUM_SENSORS];

  printf("=== differential: old computePosition() vs library readLine() ===\n\n");

  // nominal calibration: min=200 (line), max=800 (background).
  // stored values (white_line=0 / lineDarkFlag=1): line 200 -> cal 0 -> 1000,
  // background 800 -> cal 1000 -> 0. Clean scenes are EXACT on both paths.

  // 1. centred
  nominalCal(); setRaw5(800, 800, 200, 800, 800);
  int eo = old_readError(svOld); bool lo = old_lineLost(eo);
  int en = new_readError(svNew, 0);  bool ln = new_lineLost(en);
  check("1 centred: both visible, e==0", !lo && !ln && eo == 0 && en == 0);
  bool arrEq = true; for (int i = 0; i < 5; i++) if (svOld[i] != svNew[i]) arrEq = false;
  check("1 centred: stored arrays identical", arrEq);

  // 2. line under IR1 (idx0)
  nominalCal(); setRaw5(200, 800, 800, 800, 800);
  eo = old_readError(svOld); lo = old_lineLost(eo);
  en = new_readError(svNew, 0); ln = new_lineLost(en);
  check("2 line under IR1: e==-2000 both, side L", !lo && !ln && eo == -2000 && en == -2000);

  // 3. line under IR5 (idx4)
  nominalCal(); setRaw5(800, 800, 800, 800, 200);
  eo = old_readError(svOld); lo = old_lineLost(eo);
  en = new_readError(svNew, 0); ln = new_lineLost(en);
  check("3 line under IR5: e==+2000 both, side R", !lo && !ln && eo == 2000 && en == 2000);

  // 4. line straddling idx1/idx2 (raw 500/300 -> stored 500/834)
  nominalCal(); setRaw5(800, 500, 300, 800, 800);
  eo = old_readError(svOld); lo = old_lineLost(eo);
  en = new_readError(svNew, 0); ln = new_lineLost(en);
  check("4 straddle 1/2: both visible, same e", !lo && !ln && eo == en);
  printf("   old e=%d new e=%d (expected -375)\n", eo, en);

  // 5. line straddling idx2/idx3 (raw 300/500 -> stored 834/500)
  nominalCal(); setRaw5(800, 800, 300, 500, 800);
  eo = old_readError(svOld); lo = old_lineLost(eo);
  en = new_readError(svNew, 0); ln = new_lineLost(en);
  check("5 straddle 2/3: both visible, same e", !lo && !ln && eo == en);
  printf("   old e=%d new e=%d (expected +375)\n", eo, en);

  // 6. lost line: pure background residual raw 790 -> stored 17 each
  nominalCal();
  setRaw5(800, 200, 800, 800, 800);                    // seed: line LEFT (idx1)
  old_readError(svOld); new_readError(svNew, 0);
  setRaw5(790, 790, 790, 790, 790);                    // lost
  eo = old_readError(svOld); lo = old_lineLost(eo);
  en = new_readError(svNew, 0); ln = new_lineLost(en);
  check("6 lost (sum<250, max<300): both lost", lo && ln);
  check("6 lost: side agrees (both LEFT)", (eo < 0) && (en < 0));
  printf("   old keeps lastGoodError e=%d, new sentinel e=%d\n", eo, en);

  // 6b. lost after last seen RIGHT
  nominalCal(); setRaw5(800, 800, 800, 200, 800);      // seed: line RIGHT (idx3)
  old_readError(svOld); new_readError(svNew, 0);
  setRaw5(790, 790, 790, 790, 790);                    // lost
  eo = old_readError(svOld); en = new_readError(svNew, 0);
  lo = old_lineLost(eo); ln = new_lineLost(en);
  check("6b lost after RIGHT: both lost, side agrees", lo && ln && (eo > 0) && (en > 0));
  printf("   old e=%d new e=%d\n", eo, en);

  // 7. crossing stripe: line + 2 more sensors dark (raw 400 -> stored 667)
  nominalCal(); setRaw5(200, 200, 400, 800, 800);
  eo = old_readError(svOld); lo = old_lineLost(eo);
  en = new_readError(svNew, 0); ln = new_lineLost(en);
  arrEq = true; for (int i = 0; i < 5; i++) if (svOld[i] != svNew[i]) arrEq = false;
  check("7 crossing 3-wide: both visible, same e", !lo && !ln && eo == en);
  check("7 crossing: arrays identical, isCrossing==true", arrEq && isCrossing(svOld) && isCrossing(svNew));
  printf("   e=%d\n", eo);

  // 8. crossing stripe 4-wide
  nominalCal(); setRaw5(200, 200, 400, 400, 800);
  eo = old_readError(svOld);
  en = new_readError(svNew, 0);
  check("8 crossing 4-wide: same e, isCrossing==true", eo == en && isCrossing(svOld) && isCrossing(svNew));
  printf("   e=%d\n", eo);

  // 9. DECLARED DIFF A: sum>=250 but no stored value >300 -> old visible,
  //    new LOST. raw 767 -> stored 55 each: sum 275 (>=250), max 55 (<300).
  nominalCal();
  setRaw5(800, 200, 800, 800, 800);                    // seed a valid read first
  old_readError(svOld); new_readError(svNew, 0);
  setRaw5(767, 767, 767, 767, 767);
  eo = old_readError(svOld); lo = old_lineLost(eo);
  en = new_readError(svNew, 0); ln = new_lineLost(en);
  printf("   zone A: old visible=%d e=%d | new lost=%d e=%d\n", !lo, eo, ln, en);
  if (!lo && ln) noteDiff("9 sum250..max300 zone: old visible vs new LOST");
  else check("9 zone A behaved as declared", false);

  // 10. DECLARED DIFF B: background residual stored 40 (<=50): the library
  //     EXCLUDES it from the average, the old path includes it.
  //     raw [776,800,200,800,800] -> stored [40,0,1000,0,0]
  nominalCal(); setRaw5(776, 800, 200, 800, 800);
  eo = old_readError(svOld); lo = old_lineLost(eo);
  en = new_readError(svNew, 0); ln = new_lineLost(en);
  printf("   zone B: old e=%d new e=%d (diff %d)\n", eo, en, en - eo);
  if (!lo && !ln && abs(en - eo) <= 100) noteDiff("10 residual exclusion shifts e slightly (both visible)");
  else check("10 residual exclusion within +-100", false);

  // 11. full sweep idx0 -> idx4: clean line, both paths agree exactly
  {
    nominalCal();
    bool allOk = true; int lastOld = 0, lastNew = 0;
    int expect[5] = { -2000, -1000, 0, 1000, 2000 };
    for (int s = 0; s < 5; s++) {
      int r[5] = { 800, 800, 800, 800, 800 };
      r[s] = 200;
      setRaw5(r[0], r[1], r[2], r[3], r[4]);
      lastOld = old_readError(svOld); old_lineLost(lastOld);
      lastNew = new_readError(svNew, 0); new_lineLost(lastNew);
      if (lastOld != lastNew || lastOld != expect[s]) allOk = false;
    }
    check("11 sweep IR1..IR5: e identical AND == expected", allOk);
    printf("   final: old e=%d new e=%d\n", lastOld, lastNew);
  }

  // 12. PID equivalence: same e sequence (both paths agree) -> same u sequence
  {
    // scenes: centred -> off-left -> off-right -> back; all clean
    int scenes[8][5] = {
      {800,800,200,800,800}, {800,500,300,800,800}, {800,300,500,800,800},
      {200,800,800,800,800}, {800,800,800,200,800}, {800,800,200,800,800},
      {800,200,800,800,800}, {800,800,200,800,800} };
    int uOld[8], uNew[8];
    pidReset();
    for (int s = 0; s < 8; s++) {
      setRaw5(scenes[s][0], scenes[s][1], scenes[s][2], scenes[s][3], scenes[s][4]);
      uOld[s] = pidStep(old_readError(svOld));
    }
    pidReset();
    for (int s = 0; s < 8; s++) {
      setRaw5(scenes[s][0], scenes[s][1], scenes[s][2], scenes[s][3], scenes[s][4]);
      uNew[s] = pidStep(new_readError(svNew, 0));
    }
    bool allEq = true;
    for (int s = 0; s < 8; s++) if (uOld[s] != uNew[s]) allEq = false;
    check("12 PID u-sequence identical on both error paths", allEq);
    printf("   u[0] old=%d new=%d, u[7] old=%d new=%d\n",
           uOld[0], uNew[0], uOld[7], uNew[7]);
  }

  // 13. bright line (white_line=1): line raw HIGH (reflective) on dark floor.
  //     calMin=100 (floor), calMax=700 (line): line -> cal 1000, floor -> 0.
  //     old: lineDarkFlag=false (no invert); new: whiteLine=1 (no invert).
  {
    for (uint8_t i = 0; i < NUM_SENSORS; i++) { g_calMin[i] = 100; g_calMax[i] = 700; }
    setRaw5(100, 100, 700, 100, 100);
    lineDarkFlag = false;
    eo = old_readError(svOld); lo = old_lineLost(eo);
    en = new_readError(svNew, 1); ln = new_lineLost(en);
    check("13 bright line (white_line=1): same e=0 both", !lo && !ln && eo == 0 && en == 0);
    printf("   old e=%d new e=%d\n", eo, en);
    lineDarkFlag = true;                         // restore dark-line default
    nominalCal();
  }

  // 14. sign/type sanity of the new path
  {
    nominalCal(); setRaw5(200, 800, 800, 800, 800);
    new_readError(svNew, 0);                     // seed last_value LEFT
    setRaw5(790, 790, 790, 790, 790);
    en = new_readError(svNew, 0);
    check("14 lost-left sentinel is signed: e==-2001, no unsigned wrap", en == -2001);
    check("14 lineLost(-2001) == true", new_lineLost(-2001) == true);
    check("14 lineLost(1999)/(-1999) == false (in-range kept)", !new_lineLost(1999) && !new_lineLost(-1999));
  }

  // 15. lost -> visible recovery: both paths resume the same error
  {
    nominalCal(); setRaw5(800, 800, 200, 800, 800);      // centred
    old_readError(svOld); new_readError(svNew, 0);
    setRaw5(790, 790, 790, 790, 790);                    // both lost
    old_readError(svOld); new_readError(svNew, 0);
    setRaw5(800, 800, 800, 800, 200);                    // line IR5
    eo = old_readError(svOld); en = new_readError(svNew, 0);
    check("15 recovery after lost: same e=+2000 both", eo == 2000 && en == 2000);
  }

  printf("\n=== SUMMARY: %d passed, %d failed, %d declared diffs ===\n",
         g_pass, g_fail, g_diff);
  printf("declared diffs = library threshold semantics (on-line test: any\n");
  printf("stored value > 300; average excludes values <= 50) replacing our\n");
  printf("sum<250 / full-average. Not behaviour changes on the operating\n");
  printf("envelope: clean line, lost line, crossings and recovery all match.\n");
  return g_fail == 0 ? 0 : 1;
}
