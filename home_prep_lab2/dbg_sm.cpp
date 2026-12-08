#include <cstdio>
int main() {
  // replicate the exact pidStep D-smoothing path manually
  int smoothedError = 0, prevError = 0;
  int es[5] = {0, 100, 100, 100, 100};
  for (int t = 0; t < 5; t++) {
    int e = es[t];
    smoothedError = (3 * smoothedError + e) / 4;
    float d = 1.0f * (float)(smoothedError - prevError);
    prevError = e;   // the sketch stores the RAW error, not the smoothed one
    printf("tick %d: sm=%d d=%d\n", t, smoothedError, (int)d);
  }
  return 0;
}
