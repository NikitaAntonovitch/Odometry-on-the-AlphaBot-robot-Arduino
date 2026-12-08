// Debug: prime the v5 EEPROM block, boot, and dump exactly what setup() printed
// and what the loader saw.
#include <string>
static void dumpTx(const char* tag) {
  printf("---- %s ----\n%s\n---- end ----\n", tag, Serial.tx.c_str());
}
int main() {
  // prime exactly like the test does
  uint8_t* m = EEPROM.mem;
  memset(m, 0, 64);
  m[0] = 0xA8;
  m[1] = 0;
  for (int i = 0; i < 5; i++) { m[2+i*2] = 200; m[3+i*2] = 0; }
  for (int i = 0; i < 5; i++) { m[12+i*2] = 800 & 0xFF; m[13+i*2] = (800 >> 8) & 0xFF; }
  m[22] = 0x01; m[23] = 0x01;
  float kp=0.25f, ki=0.0f, kd=0.05f; int base=90;
  memcpy(m+24, &kp, 4); memcpy(m+28, &ki, 4); memcpy(m+32, &kd, 4); memcpy(m+36, &base, 2);
  uint8_t crc = 0;
  for (int a = 1; a <= 37; a++) {
    crc ^= m[a];
    for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  m[38] = crc;
  printf("primed: m36=%02X m37=%02X crc=%02X\n", m[36], m[37], m[38]);
  // replicate the loader reads to see what the sketch will see
  unsigned int cmin0 = 0; EEPROM.get(2, cmin0);
  int baseS = 0; EEPROM.get(36, baseS);
  float kpS = 0; EEPROM.get(24, kpS);
  printf("loader-view: cmin0=%u baseS=%d kpS=%f\n", cmin0, baseS, kpS);
  setup();
  dumpTx("setup output");
  return 0;
}
