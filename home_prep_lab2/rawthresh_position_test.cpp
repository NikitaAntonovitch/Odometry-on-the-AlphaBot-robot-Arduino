// host check of the raw-threshold position math (mirrors readError() in
// lab2_stage6_track.ino 2026-11-19) - verifies grey/white rejection and the
// lost-line sentinels. g++ -o rawtest rawtest.cpp && ./rawtest  (msys: add PATH)
#include <cstdio>

static const int NUM_SENSORS = 5;
static const int SETPOINT = 2000;
static const int LINE_LOST_MIN_WEIGHT = 30;

static int lineThresh = 600;
static int lastGoodLinePos = 2000;
static int lastLinePos = 0;

unsigned int raw[NUM_SENSORS];

int readError() {
  long sum = 0;
  long weighted = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    int w = lineThresh - (int)raw[i];
    if (w < 0) w = 0;
    sum += w;
    weighted += (long)w * (i * 1000);
  }
  if (sum < LINE_LOST_MIN_WEIGHT) {
    lastLinePos = (lastGoodLinePos < SETPOINT) ? -1 : 4001;
  } else {
    lastLinePos = (int)(weighted / sum);
    lastGoodLinePos = lastLinePos;
  }
  return lastLinePos - SETPOINT;
}

int run(const char* label, unsigned int a, unsigned int b, unsigned int c,
        unsigned int d, unsigned int e) {
  raw[0] = a; raw[1] = b; raw[2] = c; raw[3] = d; raw[4] = e;
  int err = readError();
  printf("%-34s raw=%4u,%4u,%4u,%4u,%4u linePos=%5d error=%5d\n",
         label, a, b, c, d, e, lastLinePos, err);
  return err;
}

int main() {
  int fails = 0;

  // 1. line centred under sensor 2 (black ~400, grey ~800, white ~980)
  int err = run("centred", 800, 800, 400, 800, 800);
  if (lastLinePos != 2000) { printf("  FAIL: expected 2000\n"); fails++; }
  else printf("  OK centred\n");

  // 2. line right of centre: sensor 3 dark, sensor 2 half-dark (narrow line)
  err = run("right-of-centre", 800, 800, 750, 420, 800);
  if (err <= 0) { printf("  FAIL: expected error>0 (side R)\n"); fails++; }
  else printf("  OK side=R (line right, error>0)\n");

  // 3. line left of centre
  err = run("left-of-centre", 800, 430, 760, 800, 800);
  if (err >= 0) { printf("  FAIL: expected error<0 (side L)\n"); fails++; }
  else printf("  OK side=L (line left, error<0)\n");

  // 4. GREY FLOOR ONLY - must read as lost, not as a fake line
  run("grey floor only", 800, 800, 800, 800, 800);
  if (lastLinePos != -1 && lastLinePos != 4001) { printf("  FAIL: expected sentinel\n"); fails++; }
  else printf("  OK grey-only = lost sentinel\n");

  // 5. WHITE STRIPE ONLY - must read as lost
  run("white stripe only", 980, 980, 980, 980, 980);
  if (lastLinePos != -1 && lastLinePos != 4001) { printf("  FAIL: expected sentinel\n"); fails++; }
  else printf("  OK white-only = lost sentinel\n");

  // 6. black line + grey floor mix: black must dominate, grey zero weight
  err = run("black on grey, off-centre right", 820, 810, 790, 430, 795);
  if (err <= 0) { printf("  FAIL: expected error>0\n"); fails++; }
  else printf("  OK grey ignored, black drives position\n");

  // 7. all-grey just below threshold edge: sum of small w must be >=30 or lost
  run("light grey 590 (=w10 each, sum50)", 590, 590, 590, 590, 590);
  if (lastLinePos != 2000) { printf("  FAIL: expected 2000 (symmetric)\n"); fails++; }
  else printf("  OK symmetric low-contrast -> centred (sum=50>30)\n");

  // 8. faint residue just under threshold, sum < 30 -> lost
  run("residue 595 (w5 each, sum25)", 595, 595, 595, 595, 595);
  if (lastLinePos != -1 && lastLinePos != 4001) { printf("  FAIL: expected sentinel\n"); fails++; }
  else printf("  OK sum<30 -> lost\n");

  // 9. sentinel side memory: after being lost while last seen LEFT -> -1
  run("left-of-centre again", 800, 430, 760, 800, 800);   // lastGood -> left
  run("lost after left", 990, 990, 990, 990, 990);
  if (lastLinePos != -1) { printf("  FAIL: expected -1 (last seen left)\n"); fails++; }
  else printf("  OK lost-after-left sentinel=-1\n");

  run("lost after right", 990, 990, 990, 990, 990);  // still -1? memory unchanged
  // set memory right explicitly:
  run("right-of-centre again", 800, 800, 750, 420, 800);
  run("lost after right", 990, 990, 990, 990, 990);
  if (lastLinePos != 4001) { printf("  FAIL: expected 4001 (last seen right)\n"); fails++; }
  else printf("  OK lost-after-right sentinel=4001\n");

  // 10. crossing simulation: wide dark stripe under 3+ sensors
  run("crossing stripe", 450, 450, 450, 800, 800);
  int onLine = 0;
  unsigned int r2[5] = {450, 450, 450, 800, 800};
  for (int i = 0; i < NUM_SENSORS; i++) if ((int)r2[i] < lineThresh) onLine++;
  if (onLine < 3) { printf("  FAIL: crossing not detected (onLine=%d)\n", onLine); fails++; }
  else printf("  OK crossing: 3 sensors raw<600\n");

  printf("\nSUMMARY: %s (%d fails)\n", fails == 0 ? "ALL PASS" : "FAILURES", fails);
  return fails == 0 ? 0 : 1;
}
