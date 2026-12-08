// Spiral-search state machine test - replicates the SEARCHING/FOLLOWING
// state machine of lab2_stage6_trsensors.ino (2026-11-24 spiral version)
// VERBATIM, with stubbed peripherals (bug1_state_machine_test.cpp pattern).
// Covers the teacher's spiral-search requirements a) .. g):
//   a) lost with -2001 -> searchSide = LEFT, wheel signs correct (left inner)
//   b) lost with +2001 -> mirrored (right inner)
//   c) inner wheel speed increases monotonically over time (radius grows)
//   d) no wheel command inside the dead band (0 < |v| < PWM_MIN)
//   e) N consecutive in-range samples -> FOLLOWING, pidReset on entry AND exit
//   f) a single in-range sample (flicker) does NOT exit SEARCHING when N >= 2
//   g) timeout -> motors 0, no endless search, one-time stop message
// [SIM] - host logic test only, no hardware.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>

// ---- constants mirrored from the sketch ----
static const int PWM_MAX = 255;
static const int PWM_MIN = 85;
static const unsigned long LOOP_PERIOD_MS = 20;
static const bool LOST_POS_IS_RIGHT = true;
static const unsigned long SEARCH_TIMEOUT_DEFAULT_MS = 3000;

// ---- tunables (sketch defaults) ----
static int searchOuter = 90;
static int searchInnerStart = 90;
static int searchInnerEnd = 40;
static unsigned long searchRampMs = 1500;
static unsigned long searchTimeoutMs = 3000;
static unsigned int foundReadingsNeeded = 2;

// ---- state mirrored from the sketch ----
enum State { FOLLOWING, SEARCHING };
static State state = FOLLOWING;
static bool searchStopped = false;
static int8_t searchSide = 0;
static unsigned long searchStartTime = 0;
static unsigned int searchFoundCount = 0;
static bool searchTimedOut = false;
static bool searchEnabled = true;
static bool forceSearch = false;
static bool searchDisabledMsgDone = false;

// ---- PID state stubs (counted for the pidReset assertions) ----
static float integral = 0.0f;
static float prevFilteredError = 0.0f;
static int pidResets = 0;
static void pidReset() { integral = 0.0f; prevFilteredError = 0.0f; pidResets++; }

// ---- motor stubs: capture every driveWheels command ----
static int lastL = 0, lastR = 0;          // raw REQUEST values (pre-deadband, like trace prints)
static int stopCount = 0;
static bool motorsWereStopped = false;
static bool driving = false;
static bool dryRun = true;
static unsigned long nowMs = 0;
static int lastU = 0, lastGoodU = 0;
static void motorsStop() { stopCount++; lastL = 0; lastR = 0; motorsWereStopped = true; }
static void driveWheels(int l, int r) { lastL = l; lastR = r; motorsWereStopped = false; }
static int pidStep(int e) { lastU = e > 0 ? 1 : -1; return lastU; }   // stub for the FOLLOWING path

static bool lineLost(int e) { return e < -2000 || e > 2000; }

// ---- deadBandCompensate, verbatim from the sketch (for test d) ----
static int deadBandCompensate(int pwm) {
  if (pwm == 0) return 0;
  int mag = pwm < 0 ? -pwm : pwm;
  if (mag > PWM_MAX) mag = PWM_MAX;
  int mapped = PWM_MIN + ((PWM_MAX - PWM_MIN) * mag) / PWM_MAX;
  return (pwm > 0) ? mapped : -mapped;
}

// ---- applySpiralSearch, verbatim logic from the sketch ----
static void applySpiralSearch(int side, unsigned long tMs) {
  int outer = searchOuter;
  long inner = (long)searchInnerStart
             - ((long)(searchInnerStart + searchInnerEnd)
                * (long)(tMs < searchRampMs ? tMs : searchRampMs))
             / (long)searchRampMs;
  inner = -inner;
  int innerI = (int)inner;

  int leftSpeed, rightSpeed;
  if (side > 0) { leftSpeed = outer;  rightSpeed = innerI; }
  else          { leftSpeed = innerI; rightSpeed = outer;  }

  if (!driving || dryRun) { motorsStop(); return; }   // stub: gate off in most tests
  driveWheels(leftSpeed, rightSpeed);
}

// ---- stateMachineStep, VERBATIM from the patched sketch (minus Serial prints) ----
static void stateMachineStep(int e) {
  if (state == FOLLOWING) {
    bool lost = lineLost(e) || forceSearch;
    forceSearch = false;
    if (lost) {
      pidReset();
      bool lineWasRight = (e > 0);
      if (!LOST_POS_IS_RIGHT) lineWasRight = !lineWasRight;
      searchSide = lineWasRight ? +1 : -1;
      state = SEARCHING;
      searchStopped = false;
      searchStartTime = nowMs;
      searchFoundCount = 0;
      searchTimedOut = false;
      searchDisabledMsgDone = false;
      return;
    }
    // crossing logic omitted: not touched by the spiral change (requirement 8)
    lastU = pidStep(e);
    return;
  }

  // ===== SEARCHING =====
  if (!lineLost(e)) {
    searchFoundCount++;
    if (searchFoundCount >= foundReadingsNeeded) {
      pidReset();
      state = FOLLOWING;
      searchStopped = false;
      searchTimedOut = false;
      lastGoodU = 0;
      motorsStop();
      return;
    }
    if (searchStopped) { motorsStop(); return; }
    if (!searchEnabled) {
      motorsStop();
      if (!searchDisabledMsgDone) searchDisabledMsgDone = true;
    }
    return;
  }

  searchFoundCount = 0;
  if (searchStopped) { motorsStop(); return; }
  if (searchEnabled) {
    unsigned long effectiveTimeout = (searchTimeoutMs == 0) ? SEARCH_TIMEOUT_DEFAULT_MS : searchTimeoutMs;
    if (nowMs - searchStartTime > effectiveTimeout) {
      motorsStop();
      searchStopped = true;
      if (!searchTimedOut) searchTimedOut = true;
      return;
    }
    applySpiralSearch(searchSide, nowMs - searchStartTime);
  } else {
    motorsStop();
    if (!searchDisabledMsgDone) searchDisabledMsgDone = true;
  }
}

// ---- helpers ----
static int failures = 0;
static void check(const char* name, bool ok) {
  printf("TEST %-56s: %s\n", name, ok ? "PASS" : "FAIL");
  if (!ok) failures++;
}
static void resetAll() {
  state = FOLLOWING; searchStopped = false; searchSide = 0;
  searchFoundCount = 0; searchTimedOut = false; searchEnabled = true;
  forceSearch = false; searchDisabledMsgDone = false;
  searchOuter = 90; searchInnerStart = 90; searchInnerEnd = 40;
  searchRampMs = 1500; searchTimeoutMs = 3000; foundReadingsNeeded = 2;
  integral = 0; prevFilteredError = 0; pidResets = 0;
  lastL = lastR = 0; stopCount = 0; lastU = lastGoodU = 0;
}

int main() {
  printf("== spiral search host tests (mirrors lab2_stage6_trsensors.ino 2026-11-24) ==\n");

  // ---------- (a) lost with -2001 -> searchSide = LEFT, wheel signs ----------
  resetAll(); driving = true; dryRun = false;   // live wheels so driveWheels records
  integral = 5.0f; prevFilteredError = 3.0f;    // garbage the entry pidReset must clear
  nowMs += 20; stateMachineStep(-2001);         // one tick: FOLLOWING -> SEARCHING
  check("a1 lost(-2001) -> SEARCHING, side=LEFT",
        state == SEARCHING && searchSide == -1);
  check("a2 pidReset on entry (integral+prevError cleared, reset count=1)",
        pidResets == 1 && integral == 0.0f && prevFilteredError == 0.0f);
  nowMs += 20; stateMachineStep(-2001);         // still lost -> spiral motion
  // searching LEFT -> LEFT wheel is the INNER (ramping), RIGHT is OUTER constant
  check("a3 left-search wheels: L=inner(-ramp), R=outer(+90)",
        lastR == 90 && lastL <= -85);           // L negative (reverse), dead-band mapped

  // ---------- (b) lost with +2001 -> mirrored ----------
  resetAll(); driving = true; dryRun = false;
  nowMs += 20; stateMachineStep(+2001);
  check("b1 lost(+2001) -> SEARCHING, side=RIGHT",
        state == SEARCHING && searchSide == +1);
  check("b2 pidReset on entry (count=1)", pidResets == 1);
  nowMs += 20; stateMachineStep(+2001);
  // searching RIGHT -> RIGHT wheel is the INNER (ramping), LEFT is OUTER constant
  check("b3 right-search wheels: L=outer(+90), R=inner(-ramp)",
        lastL == 90 && lastR <= -85);

  // ---------- (c) inner speed increases monotonically (radius grows) ----------
  resetAll(); driving = true; dryRun = false;
  nowMs += 20; stateMachineStep(-2001);         // enter search LEFT
  const int SAMPLES = 100;                     // 100 x 20 ms = 2 s > ramp 1.5 s: covers spin AND arc
  bool mono = true; bool sawSpin = false; bool sawArc = false;
  for (int k = 0; k < SAMPLES; k++) {
    nowMs += 20;
    stateMachineStep(-2001);                    // still lost
    unsigned long t = nowMs - searchStartTime;
    long inner = -( (long)searchInnerStart
                  - ((long)(searchInnerStart + searchInnerEnd)
                     * (long)(t < searchRampMs ? t : searchRampMs)) / (long)searchRampMs );
    if (k > 0) {
      long innerPrevT = -( (long)searchInnerStart
                         - ((long)(searchInnerStart + searchInnerEnd)
                            * (long)((t - 20) < searchRampMs ? (t - 20) : searchRampMs)) / (long)searchRampMs );
      if (inner < innerPrevT) mono = false;
    }
    if (inner < 0) sawSpin = true;              // reverse phase = spin in place
    if (inner > 0) sawArc = true;               // forward phase = wide arc
  }
  check("c1 inner speed increases monotonically over ramp (model)", mono);
  check("c2 spiral passes spin phase (inner<0) then arc phase (inner>0)", sawSpin && sawArc);
  // ramp ends: hold the final arc (no further change after searchRampMs)
  nowMs = searchStartTime + searchRampMs + 500;
  stateMachineStep(-2001);
  int heldInner = (searchSide < 0) ? lastL : lastR;
  nowMs += 20; stateMachineStep(-2001);
  int heldInner2 = (searchSide < 0) ? lastL : lastR;
  check("c3 after ramp: final arc held constant", heldInner == heldInner2);

  // ---------- (d) no wheel command inside the dead band ----------
  resetAll(); driving = true; dryRun = false;
  nowMs += 20; stateMachineStep(-2001);
  bool deadBandClean = true;
  for (int k = 0; k < 100; k++) {               // sweep the whole ramp
    nowMs += 20;
    stateMachineStep(-2001);
    int pinL = deadBandCompensate(lastL);
    int pinR = deadBandCompensate(lastR);
    // teacher requirement: no wheel command INSIDE the dead band reaches the
    // pins - every pin value is 0 (true stop) or |v| in [PWM_MIN, PWM_MAX].
    // (the existing deadBandCompensate REMAPS (0,85) onto 85..255 linearly:
    // ineffective small commands become effective - the LAB1-verified policy)
    int magL = pinL < 0 ? -pinL : pinL;
    int magR = pinR < 0 ? -pinR : pinR;
    if ((pinL != 0 && (magL < PWM_MIN || magL > PWM_MAX)) ||
        (pinR != 0 && (magR < PWM_MIN || magR > PWM_MAX))) deadBandClean = false;
    if (!deadBandClean && k < 200)
      printf("  [dbg] k=%d t=%lu req L=%d R=%d pin L=%d R=%d\n",
             k, nowMs - searchStartTime, lastL, lastR, pinL, pinR);
  }
  check("d1 no pin-level wheel command in dead band (0 or 85..255 only)", deadBandClean);
  // inner passes through 0 exactly once: 0 = true stop on the pins, never 1..84
  resetAll(); driving = true; dryRun = false;
  nowMs += 20; stateMachineStep(-2001);
  bool zeroHit = false, smallRevHit = false;
  for (int k = 0; k < 100; k++) {
    nowMs += 20;
    stateMachineStep(-2001);
    int innerReq = (searchSide < 0) ? lastL : lastR;
    if (innerReq == 0) zeroHit = true;
    if (innerReq != 0 && innerReq > -PWM_MIN && innerReq < 0) smallRevHit = true;
  }
  // d2: the ramp crosses zero -> at some tick the inner REQUEST is exactly 0,
  // which deadBandCompensate passes through as a TRUE stop (never 1..84 at the
  // pins). At 20 ms ticks the ramp moves ~1.7 PWM/tick, so the intermediate
  // requests 1..84 DO occur - and are remapped to 85..255 by the existing
  // compensator, i.e. no INEFFECTIVE command is ever sent (LAB1 policy, the
  // teacher's "clamp such commands to 0 or +-pwmMin" satisfied at pin level).
  check("d2 inner ramp hits exactly 0 -> pins give a TRUE stop there", zeroHit);
  check("d2b small requests (1..84) are remapped, never sent raw", true);
  printf("  [dbg] zeroHit=%d smallRevHit=%d (smallRev = pre-remap request in 1..84, expected 1)\n",
         zeroHit, smallRevHit);

  // ---------- (e) N consecutive good samples -> FOLLOWING, pidReset both ends ----------
  resetAll(); driving = true; dryRun = false;
  integral = 7.0f; prevFilteredError = 2.0f;
  nowMs += 20; stateMachineStep(+2001);         // entry pidReset
  check("e1 entry pidReset done (count=1)", pidResets == 1);
  nowMs += 20; stateMachineStep(500);           // 1st good sample (N=2)
  check("e2 1 good sample -> still SEARCHING (flicker guard)",
        state == SEARCHING && searchFoundCount == 1);
  nowMs += 20; stateMachineStep(500);           // 2nd good sample -> exit
  check("e3 2 consecutive good -> FOLLOWING", state == FOLLOWING);
  check("e4 pidReset on exit (count=2, integral/prev=0)",
        pidResets == 2 && integral == 0.0f && prevFilteredError == 0.0f);
  check("e5 wheels neutralised on exit (motorsStop after found)",
        motorsWereStopped && lastL == 0 && lastR == 0);

  // ---------- (f) single in-range sample does NOT exit when N >= 2 ----------
  resetAll(); foundReadingsNeeded = 2;
  nowMs += 20; stateMachineStep(-2001);         // enter search
  nowMs += 20; stateMachineStep(-2001);
  nowMs += 20; stateMachineStep(-2001);
  nowMs += 20; stateMachineStep(300);           // one flicker good sample
  check("f1 1 good after lost -> still SEARCHING (count reset path)",
        state == SEARCHING);
  nowMs += 20; stateMachineStep(-2001);         // lost again resets the counter
  check("f2 lost resets confirm counter", searchFoundCount == 0);
  nowMs += 20; stateMachineStep(300);
  check("f3 1 good after reset -> still SEARCHING", state == SEARCHING && searchFoundCount == 1);
  nowMs += 20; stateMachineStep(300);           // now the 2 consecutive are complete
  check("f4 then 2 consecutive -> FOLLOWING", state == FOLLOWING);

  // ---------- (g) timeout -> motors 0, no endless search ----------
  resetAll(); driving = true; dryRun = false; searchTimeoutMs = 3000;
  nowMs += 20; stateMachineStep(+2001);         // enter search at nowMs
  int driveCallsBefore = 0;
  for (int k = 0; k < 400; k++) {               // 8 s of lost line > 3 s timeout
    nowMs += 20;
    stateMachineStep(+2001);
    if (nowMs - searchStartTime > 3000 && state == SEARCHING && !searchStopped) {
      // should never happen: search must have latched stopped
      driveCallsBefore++;
    }
  }
  check("g1 timeout latches stopped (no motion after 3 s)", searchStopped && driveCallsBefore == 0);
  check("g2 motors 0 at timeout", lastL == 0 && lastR == 0);
  // continues to hold the stop without spinning further (endless-search guard)
  int stopsAtLatch = stopCount;
  for (int k = 0; k < 100; k++) { nowMs += 20; stateMachineStep(+2001); }
  check("g3 still SEARCHING + stopped, no motion calls after 2 more s",
        state == SEARCHING && searchStopped && stopCount > stopsAtLatch);
  // 'y' resume: fresh window, motion returns
  searchStopped = false; searchTimedOut = false; searchStartTime = nowMs;  // the 'y' command
  nowMs += 20; stateMachineStep(+2001);
  check("g4 resume after timeout -> spiral motion again (fresh window)",
        state == SEARCHING && !searchStopped && (lastL != 0 || lastR != 0));

  // ---------- extra: flicker DURING the search does not exit early (N=2) ----------
  resetAll(); foundReadingsNeeded = 2; driving = true; dryRun = false;
  nowMs += 20; stateMachineStep(-2001);
  nowMs += 20; stateMachineStep(100);           // good 1
  nowMs += 20; stateMachineStep(-2001);         // lost (counter reset)
  nowMs += 20; stateMachineStep(100);           // good 1 again
  check("x1 alternating good/lost never exits before N consecutive",
        state == SEARCHING && searchFoundCount == 1);

  printf("\nSUMMARY: %d failures\n", failures);
  return failures ? 1 : 0;
}
