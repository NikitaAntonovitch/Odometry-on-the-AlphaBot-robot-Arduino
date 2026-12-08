// calib_gate_test.cpp - host-side harness for lab2_stage6_trsensors (ISS LAB2)
// Verifies the four bench-fix changes WITHOUT hardware:
//   1. old count-based calibration (400 x calibrate, no delay) with a sweep
//      starting at 0.5 s  -> all spans 0 (the "no line at all" bug)
//   2. new 10 s time-based window, same sweep -> every span >= 150, gate OK
//   3. collapsed calibration (min == max == 937) -> gate false, 'E' REFUSED
//   4. one channel with zero span -> gate false
//   5. span 90 on all channels -> gate false (150 threshold)
//   6. good calibration, strip centred -> readLine 2000, error 0, not lost
//   7. strip moved left/right -> error sign flips, side follows (incl. +-2001
//      lost sentinels with the library's side memory)
//   8. white_line inverted -> robot "finds" a centred line on bare background
//      (lost=0 does NOT prove polarity) and steers the WRONG way
//   9. baseSpeed clamp: 50/84 clamp to 85 + one-shot WARN, 85/90 drive; the
//      inner wheel lands at exactly 0 (true stop), pins never negative;
//      'b' command clamps into [PWM_MIN, PWM_MAX] with a note
//  10. millis() rollover across the calibration window: no hang, no early exit
//  +T11/T12 boot-path integration: setup() prints the SPAN line on the
//      EEPROM-load branch (OK and INVALID cases), per-channel WARN moved
//      there, stored base 50 comes back clamped to 85.
//
// The sketch is included directly; millis()/delay()/Serial/EEPROM and
// TRSensors are host stubs (stubs/*.h). The fake TRSensors transcribes the
// REAL library math line-by-line (min/max record step, 0..1000 rescale,
// 1000-v inversion, weights, lost sentinels).

#include "stubs/Arduino.h"
#include "stubs/EEPROM.h"
#include "stubs/TRSensors.h"

// forward declarations: the .ino relies on the Arduino IDE's automatic
// prototype generation, which a plain C++ translation unit does not do
void printValues(const char* label, unsigned int* v);
void motorsStop();
void driveWheels(int leftSpeed, int rightSpeed);
void pidReset();

#include "../lab2_stage6_trsensors/lab2_stage6_trsensors.ino"

// ---- globals required by the stubs ----
unsigned long g_simMs = 0;
unsigned long g_simUs = 0;
uint8_t g_pinLevel[24] = {0};
int     g_pinPWM[24];
HostSerial Serial;
HostEEPROM EEPROM;
uint8_t g_eeprom[EEPROM_SIZE_HOST] = {0};

// ---- tiny assert framework ----
static int g_pass = 0, g_fail = 0;
static void check(bool ok, const char* what) {
  printf("    [%s] %s\n", ok ? "PASS" : "FAIL", what);
  if (ok) g_pass++; else g_fail++;
}
static void section(const char* s) { printf("\n%s\n", s); }

// span of channel i as the sketch's gate sees it
static int spanOf(uint8_t i) { return (int)trs.calibratedMax[i] - (int)trs.calibratedMin[i]; }

static void resetPins() { for (int i = 0; i < 24; i++) g_pinPWM[i] = -1; }

// save/restore the good calibration arrays between tests
static unsigned int savedMin[NSENSORS_STUB], savedMax[NSENSORS_STUB];
static void saveGood() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { savedMin[i] = trs.calibratedMin[i]; savedMax[i] = trs.calibratedMax[i]; }
}
static void restoreGood() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { trs.calibratedMin[i] = savedMin[i]; trs.calibratedMax[i] = savedMax[i]; }
}

// the OLD count-based calibration loop (the pre-fix body): 400 calls, no
// delay, no time check. On the board this closed in ~0.30 s (~0.75 ms per
// trs.calibrate()), i.e. before a sweep starting at 0.5 s even began.
static void oldCountBasedCalibration() {
  for (int i = 0; i < 400; i++) trs.calibrate();
}

static void setCollapsed937() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { trs.calibratedMin[i] = 937; trs.calibratedMax[i] = 937; }
}

int main() {
  printf("=== calib_gate_test: lab2_stage6_trsensors host harness ===\n");
  printf("bench model: LINE_RAW=%u  BG_RAW=937,900,960,920,947\n", FAKE_LINE_RAW);

  // ================= T1: old count-based loop, sweep starts at 0.5 s =================
  section("T1  OLD count-based calibration (400 x calibrate, no delay), sweep starts at 0.5 s");
  {
    g_simMs = 0; g_simUs = 0;
    trs = TRSensors();
    trs.scenario.sweepStartMs = 500;         // operator starts sweeping at 0.5 s
    trs.scenario.sweepDurationMs = 2000;
    oldCountBasedCalibration();              // 400 calls land at t=0 (board: ~0.30 s)
    printf("    MIN: "); for (uint8_t i = 0; i < NUM_SENSORS; i++) printf("%u ", trs.calibratedMin[i]);
    printf("\n    MAX: "); for (uint8_t i = 0; i < NUM_SENSORS; i++) printf("%u ", trs.calibratedMax[i]);
    printf("\n    SPAN: "); for (uint8_t i = 0; i < NUM_SENSORS; i++) printf("%d ", spanOf(i));
    printf("\n    (board wall time for the old loop: ~0.30 s < 0.5 s sweep start - same outcome)\n");
    bool allCollapsed = true;
    for (uint8_t i = 0; i < NUM_SENSORS; i++) if (spanOf(i) != 0) allCollapsed = false;
    check(allCollapsed, "old loop: all five spans == 0 (bench: MIN 937 everywhere)");
    check(trs.calibratedMin[0] == 937 && trs.calibratedMax[0] == 937, "min == max == 937 on ch0 (bench value)");
    check(!calibrationLooksValid(), "calibrationLooksValid() false on the collapsed result");
  }

  // ================= T2: new 10 s window, same sweep =================
  section("T2  NEW 10 s time-based window, same sweep starting at 0.5 s");
  {
    g_simMs = 0; g_simUs = 0;
    trs = TRSensors();
    trs.scenario.sweepStartMs = 500;
    trs.scenario.sweepDurationMs = 2000;
    unsigned long t0 = millis();
    runCalibration();                        // patched body: window + delay(2)
    unsigned long elapsed = millis() - t0;   // unsigned: rollover-safe by construction
    printf("    elapsed ms (unsigned): %lu\n", elapsed);
    printf("    SPAN: "); for (uint8_t i = 0; i < NUM_SENSORS; i++) printf("%d ", spanOf(i));
    printf("\n");
    check(elapsed >= 10000 && elapsed <= 10100, "window really spans ~10 s (not 400 counts)");
    bool allWide = true;
    for (uint8_t i = 0; i < NUM_SENSORS; i++) if (spanOf(i) < 150) allWide = false;
    check(allWide, "every span >= 150 after the sweep");
    check(calibrationLooksValid(), "calibrationLooksValid() true");
    check(spanOf(0) == 537 && spanOf(1) == 500 && spanOf(2) == 560 && spanOf(3) == 520 && spanOf(4) == 547,
          "spans match the model (537,500,560,520,547 - bench-realistic 460..569 range)");
    saveGood();
  }

  // ================= T3: collapsed calibration -> gate false, 'E' refused =================
  section("T3  collapsed calibration (min == max == 937): gate false, 'E' REFUSED");
  {
    setCollapsed937();
    check(!calibrationLooksValid(), "calibrationLooksValid() false at min==max==937");
    g_eeprom[0] = 0x00;                      // not 0xA8: proves nothing gets written
    Serial.clear();
    Serial.feed("E\n");
    readSerialCommands();
    printf("    serial output:\n");
    {
      std::string s = Serial.text();         // indent the dump for readability
      size_t p = 0;
      while (p < s.size()) {
        size_t nl = s.find('\n', p);
        if (nl == std::string::npos) nl = s.size();
        printf("      %.*s\n", (int)(nl - p), s.c_str() + p);
        p = nl + 1;
      }
    }
    check(Serial.contains("REFUSED - calibration invalid, run W and check SPAN"), "'E' prints the refusal");
    check(Serial.contains("SPAN 0..4: 0,0,0,0,0  INVALID - collapsed channel"), "refusal prints the collapsed spans");
    check(Serial.countOf("WARN ch") == 5, "per-channel WARN printed for all 5 collapsed channels");
    check(g_eeprom[0] != 0xA8, "EEPROM magic byte untouched (nothing saved)");
    restoreGood();
  }

  // ================= T4: one channel with zero span -> gate false =================
  section("T4  one channel with zero span (ch2: min == max) -> gate false");
  {
    restoreGood();
    trs.calibratedMin[2] = trs.calibratedMax[2];   // collapse ONLY ch2
    check(!calibrationLooksValid(), "gate false with a single collapsed channel");
    restoreGood();
    check(calibrationLooksValid(), "gate true again after restore (sanity)");
  }

  // ================= T5: span 90 everywhere -> gate false =================
  section("T5  span 90 on all channels (>=1 but < 150) -> gate false");
  {
    for (uint8_t i = 0; i < NUM_SENSORS; i++) { trs.calibratedMin[i] = 937; trs.calibratedMax[i] = 937 + 90; }
    printf("    ");
    printCalibrationSpans();
    check(!calibrationLooksValid(), "gate false at span 90 (threshold 150)");
    restoreGood();
  }

  // ================= T6: good calibration, strip centred =================
  section("T6  good calibration, line centred (under sensor 2)");
  {
    restoreGood();
    unsigned int vals[NSENSORS_STUB];
    trs.scenario.linePos = 2;
    int pos = trs.readLine(vals, 0);
    int e = pos - SETPOINT;
    printf("    readLine=%d error=%d\n", pos, e);
    check(pos >= 1999 && pos <= 2001, "readLine in 1999..2001 when centred");
    check(e >= -2 && e <= 2, "error within +-2");
    check(!lineLost(e), "not lost");
    check(vals[2] == 1000 && vals[0] == 0 && vals[4] == 0, "corrected values: line=1000, background=0 (dark line, 1000-v)");
  }

  // ================= T7: strip moved left and right =================
  section("T7  strip moved left/right: error sign flips, side follows");
  {
    restoreGood();
    unsigned int vals[NSENSORS_STUB];
    trs.scenario.linePos = 1;
    int eL = trs.readLine(vals, 0) - SETPOINT;
    trs.scenario.linePos = 3;
    int eR = trs.readLine(vals, 0) - SETPOINT;
    printf("    line under ch1: error=%d   line under ch3: error=%d\n", eL, eR);
    check(eL == -1000, "line left of centre -> error -1000");
    check(eR == +1000, "line right of centre -> error +1000");
    // lost sentinels + the library's side memory (static last_value inside readLine)
    trs.scenario.linePos = -1;               // strip lifted off the line entirely
    int eLostAfterRight = trs.readLine(vals, 0) - SETPOINT;   // last seen right
    trs.scenario.linePos = 1;  (void)trs.readLine(vals, 0);   // re-seed side = left
    trs.scenario.linePos = -1;               // lift off again - second lost read
    int eLostAfterLeft = trs.readLine(vals, 0) - SETPOINT;    // last seen left
    printf("    lost after right: error=%d   lost after left: error=%d\n", eLostAfterRight, eLostAfterLeft);
    check(eLostAfterRight == +2001, "lost sentinel +2001 (side R remembered) -> search right");
    check(eLostAfterLeft  == -2001, "lost sentinel -2001 (side L remembered) -> search left");
    trs.scenario.linePos = 2;
    (void)trs.readLine(vals, 0);             // re-centre for later tests
  }

  // ================= T8: white_line inverted - lost=0 does not prove polarity =================
  section("T8  white_line inverted (wrong polarity): 'found' on bare background, steering inverted");
  {
    restoreGood();
    unsigned int vals[NSENSORS_STUB];
    // (a) strip fully on background (no real line): correct polarity -> LOST;
    //     inverted polarity -> robot believes a perfectly centred line!
    trs.scenario.linePos = -1;
    int eCorrect = trs.readLine(vals, 0) - SETPOINT;          // white_line = 0 (correct)
    int posWrong = trs.readLine(vals, 1) - SETPOINT;          // white_line = 1 (inverted)
    printf("    bare background: correct polarity error=%d (lost=%d) | inverted error=%d (lost=%d)\n",
           eCorrect, lineLost(eCorrect) ? 1 : 0, posWrong, lineLost(posWrong) ? 1 : 0);
    check(lineLost(eCorrect), "correct polarity: background is LOST (sentinel)");
    check(!lineLost(posWrong) && posWrong == 0, "inverted polarity: error 0 and NOT lost on bare background - lost=0 proves nothing");
    // (b) true line under ch0: correct polarity steers hard left (-2000);
    //     inverted polarity reports the OPPOSITE side -> robot steers AWAY
    trs.scenario.linePos = 0;
    int eCorrectLine = trs.readLine(vals, 0) - SETPOINT;
    int eWrongLine   = trs.readLine(vals, 1) - SETPOINT;
    printf("    line under ch0: correct polarity error=%d | inverted error=%d\n", eCorrectLine, eWrongLine);
    check(eCorrectLine == -2000, "correct polarity: line at far left -> error -2000");
    check(eWrongLine > 0, "inverted polarity: error flips to the WRONG side (steers away from the line)");
    trs.scenario.linePos = 2;
    (void)trs.readLine(vals, 0);
  }

  // ================= T9: baseSpeed clamp replaces the hard-stop guard =================
  section("T9  baseSpeed clamp: 50/84 -> 85 + one-shot WARN; 85/90 drive; inner wheel never reverses");
  {
    driving = true; dryRun = false; trace = false;
    // 50: clamp fires, warn printed ONCE, tick DRIVES (compensated 141 = request 85)
    baseSpeed = 50;
    resetPins();
    Serial.clear();
    applyCorrection(0);
    printf("    base=50 -> ENA=%d ENB=%d (141 = dead-band-compensated request 85)\n", g_pinPWM[5], g_pinPWM[6]);
    check(baseSpeed == 85, "baseSpeed clamped 50 -> 85");
    check(Serial.contains("WARN baseSpeed raised to PWM_MIN=85"), "one-shot warning printed");
    check(g_pinPWM[5] == 141 && g_pinPWM[6] == 141, "tick drives both wheels at request 85 (old guard: motorsStop)");
    // 84: clamp fires again but the warn is one-shot (static flag)
    baseSpeed = 84;
    Serial.clear();
    applyCorrection(0);
    check(baseSpeed == 85, "baseSpeed clamped 84 -> 85");
    check(Serial.countOf("WARN baseSpeed raised") == 0, "warning NOT repeated (one-shot)");
    // 85 and 90: no clamp, drives at the request
    baseSpeed = 85; resetPins();
    applyCorrection(0);
    check(g_pinPWM[5] == 141 && g_pinPWM[6] == 141, "base 85 drives at request 85");
    baseSpeed = 90; resetPins();
    applyCorrection(0);
    check(g_pinPWM[5] == 145 && g_pinPWM[6] == 145, "base 90 drives at request 90 (145 = compensated)");
    // big corrections: |u| > base -> inner wheel at EXACTLY 0 (true stop), never negative
    baseSpeed = 85; resetPins();
    applyCorrection(2000);                   // u = -2000 -> clamped to -85 by +-base
    printf("    uIn=+2000 -> ENA=%d ENB=%d (left wheel true stop, right 170 req -> 198)\n", g_pinPWM[5], g_pinPWM[6]);
    check(g_pinPWM[5] == 0 && g_pinPWM[6] == 198, "inner wheel at true stop (0), outer at 170 request");
    resetPins();
    applyCorrection(-2000);                  // u = +2000 -> clamped to +85
    check(g_pinPWM[5] == 198 && g_pinPWM[6] == 0, "mirror: other wheel true-stops, no reverse anywhere");
    // 'b' command: clamps into [PWM_MIN, PWM_MAX] and notes rejections
    Serial.clear(); Serial.feed("b50\n");  readSerialCommands();
    check(baseSpeed == 85 && Serial.contains("baseSpeed=85") && Serial.contains("note:"), "'b50' -> 85 with a note");
    Serial.clear(); Serial.feed("b400\n"); readSerialCommands();
    check(baseSpeed == 255 && Serial.contains("note:"), "'b400' -> 255 (PWM_MAX) with a note");
    Serial.clear(); Serial.feed("b90\n");  readSerialCommands();
    check(baseSpeed == 90 && !Serial.contains("note:"), "'b90' accepted unchanged, no note");
    // stored-50 path: EEPROM load clamps baseS up to PWM_MIN before committing
    baseSpeed = 50;                          // craft a real block via the save path
    whiteLine = 0; SIGN_L = -1; SIGN_R = -1; kp = 0.25f; ki = 0.0f; kd = 0.05f;
    restoreGood();
    calibrationSaveToEEPROM();               // saves baseSpeed=50 with a valid CRC
    baseSpeed = 999;                         // prove load overwrites it
    bool loaded = calibrationLoadFromEEPROM();
    printf("    EEPROM stored base=50 -> loaded baseSpeed=%d (loaded=%d)\n", baseSpeed, loaded ? 1 : 0);
    check(loaded, "block with stored base 50 loads (CRC valid)");
    check(baseSpeed == 85, "stored 50 comes back clamped to PWM_MIN=85");
  }

  // ================= T10: millis() rollover across the calibration window =================
  section("T10  millis() rollover across the calibration window");
  {
    const unsigned long T0 = 0xFFFF0000UL;   // wraps 4096 ms in
    g_simMs = T0; g_simUs = 0;
    trs = TRSensors();
    trs.scenario.sweepStartMs = T0 + 500;
    trs.scenario.sweepDurationMs = 5000;     // sweep crosses the 32-bit wrap
    runCalibration();
    unsigned long elapsed = millis() - T0;   // unsigned subtraction: rollover-safe
    printf("    elapsed (wrapped) = %lu ms\n", elapsed);
    printf("    SPAN: "); for (uint8_t i = 0; i < NUM_SENSORS; i++) printf("%d ", spanOf(i));
    printf("\n");
    check(elapsed >= 10000 && elapsed <= 10100, "loop exits after the full window across the wrap (no hang, no early exit)");
    bool allWide = true;
    for (uint8_t i = 0; i < NUM_SENSORS; i++) if (spanOf(i) < 150) allWide = false;
    check(allWide, "all spans >= 150 across the wrap (sweep captured)");
    check(calibrationLooksValid(), "gate true across the wrap");
  }

  // ================= T11/T12: setup() boot-path integration =================
  section("T11  boot integration: good block in EEPROM -> setup() prints SPAN ... OK");
  {
    g_simMs = 0; g_simUs = 0;
    for (int i = 0; i < 39; i++) g_eeprom[i] = 0;   // whole v5 block incl. CRC
    restoreGood();
    baseSpeed = 90; whiteLine = 0; SIGN_L = -1; SIGN_R = -1;
    kp = 0.25f; ki = 0.0f; kd = 0.05f;
    calibrationSaveToEEPROM();               // write the good block (base 90)
    baseSpeed = 1;                           // prove setup() overwrites from EEPROM
    Serial.clear();
    setup();
    check(Serial.contains("EEPROM: calibration loaded"), "good block loaded at boot");
    check(Serial.contains("SPAN 0..4: 537,500,560,520,547  OK"), "setup() EEPROM branch prints the SPAN line (OK)");
    check(baseSpeed == 90, "base 90 loaded untouched");
  }
  section("T12  boot integration: COLLAPSED block (base 50) -> setup() loads, prints INVALID + 5 WARN, base -> 85");
  {
    g_simMs = 0; g_simUs = 0;
    for (int i = 0; i < 39; i++) g_eeprom[i] = 0;   // whole v5 block incl. CRC
    setCollapsed937();
    baseSpeed = 50;                          // the stored-50 trap
    calibrationSaveToEEPROM();               // collapsed block WITH valid CRC
    baseSpeed = 1;
    Serial.clear();
    setup();
    printf("    boot: loaded baseSpeed=%d\n", baseSpeed);
    check(Serial.contains("EEPROM: calibration loaded"), "collapsed-but-CRC-valid block still loads (gate is on 'E'/prints, not load)");
    check(Serial.contains("SPAN 0..4: 0,0,0,0,0  INVALID - collapsed channel"), "setup() EEPROM branch prints INVALID spans");
    check(Serial.countOf("WARN ch") == 5, "per-channel WARN moved into the load path (all 5)");
    check(baseSpeed == 85, "stored base 50 clamped to 85 by the load guard");
  }

  // ================= summary =================
  printf("\n=== SUMMARY: %d passed, %d failed ===\n", g_pass, g_fail);
  if (g_fail == 0) {
    printf("ALL HOST CHECKS PASS.\n");
    printf("Verified on host: time-based window, span gate + prints, 'E' gate,\n");
    printf("baseSpeed clamp (applyCorrection / 'b' / EEPROM load), sensor math\n");
    printf("vs the real library, lost sentinels + side memory, polarity trap,\n");
    printf("rollover safety, boot-path prints.\n");
    printf("NOT verified here (needs the physical robot): ADC timing vs TLC1543,\n");
    printf("real 10 s sweep ergonomics, motor dead band, search behaviour on the track.\n");
  }
  return g_fail == 0 ? 0 : 1;
}
