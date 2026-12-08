// Debug the two remaining mysteries: p-centred after boot, and rollover recording.
#include <string>
#include <vector>
static std::vector<std::string> splitLines(const std::string& s) {
  std::vector<std::string> out; std::string cur;
  for (char c : s) { if (c == '\n') { out.push_back(cur); cur.clear(); } else if (c != '\r') cur += c; }
  if (!cur.empty()) out.push_back(cur);
  return out;
}
static void sendLine(const char* cmd) {
  for (const char* p = cmd; *p; p++) Serial.rx.push_back(*p);
  Serial.rx.push_back('\n');
  loop();
}
static void runTicks(int n) { for (int i = 0; i < n; i++) { g_ms += 20; loop(); } }
static void setRaw(int a,int b,int c,int d,int e){ g_tlc_raw[0]=a;g_tlc_raw[1]=b;g_tlc_raw[2]=c;g_tlc_raw[3]=d;g_tlc_raw[4]=e;g_tlc_raw[5]=0; }

// CRC the way the LOADER does on the host: over the host-layout temporaries
static void primeHostLayout() {
  uint8_t* m = EEPROM.mem;
  memset(m, 0, 64);
  m[0] = 0xA8; m[1] = 0;
  unsigned int cmin[5] = {200,200,200,200,200};
  unsigned int cmax[5] = {800,800,800,800,800};
  for (int i = 0; i < 5; i++) { m[2+i*2] = 200; m[3+i*2] = 0; }
  for (int i = 0; i < 5; i++) { m[12+i*2] = 800 & 0xFF; m[13+i*2] = (800 >> 8) & 0xFF; }
  m[22] = 0x01; m[23] = 0x01;
  float kp=0.25f, ki=0.0f, kd=0.05f; int base=90;
  memcpy(m+24, &kp, 4); memcpy(m+28, &ki, 4); memcpy(m+32, &kd, 4); memcpy(m+36, &base, 2);
  uint8_t crc = 0;
  auto up = [&](uint8_t b){ crc ^= b; for (int k=0;k<8;k++) crc = (crc & 0x80) ? (uint8_t)((crc<<1)^0x07) : (uint8_t)(crc<<1); };
  up(m[1]);
  { uint8_t* p = (uint8_t*)cmin; for (int i = 0; i < 10; i++) up(p[i]); }   // HOST layout!
  { uint8_t* p = (uint8_t*)cmax; for (int i = 0; i < 10; i++) up(p[i]); }
  { uint8_t* p = (uint8_t*)&kp;  for (int i = 0; i < 4;  i++) up(p[i]); }
  { uint8_t* p = (uint8_t*)&ki;  for (int i = 0; i < 4;  i++) up(p[i]); }
  { uint8_t* p = (uint8_t*)&kd;  for (int i = 0; i < 4;  i++) up(p[i]); }
  { uint8_t* p = (uint8_t*)&base; for (int i = 0; i < 2; i++) up(p[i]); }
  up(m[22]); up(m[23]);
  m[38] = crc;
  printf("primed host-layout crc=%02X\n", crc);
}
int main() {
  printf("=== A: boot with host-layout CRC primer ===\n");
  Serial.tx.clear(); g_ms = 0;
  primeHostLayout();
  setup();
  bool ok = Serial.tx.find("EEPROM: calibration loaded") != std::string::npos;
  printf("boot accepted: %s\n", ok ? "YES" : "NO");
  if (!ok) { printf("%s\n", Serial.tx.c_str()); }
  // p centred
  setRaw(800,800,200,800,800);
  Serial.tx.clear();
  sendLine("M"); Serial.tx.clear();
  runTicks(3); sendLine("s"); Serial.tx.clear();
  sendLine("p");
  printf("p output:\n%s\n", Serial.tx.c_str());

  printf("=== B: rollover recording ===\n");
  Serial.tx.clear(); Serial.rx.clear(); g_ms = 0;
  for (int i=0;i<32;i++){g_pinPwm[i]=0;g_pinLevel[i]=0;g_pinDir[i]=0;}
  memset(EEPROM.mem,0,sizeof(EEPROM.mem));
  primeHostLayout();
  setup(); Serial.tx.clear();
  setRaw(800,800,200,800,800);
  sendLine("M"); Serial.tx.clear();
  runTicks(3); sendLine("s"); Serial.tx.clear();
  // drive
  g_serialAutoAdvanceMs = 20; sendLine("g"); g_serialAutoAdvanceMs = 0; runTicks(1);
  setRaw(800,800,800,800,800); runTicks(2);          // lost -> searching
  g_ms = 4294967290UL; runTicks(2);                  // timeout fires
  setRaw(800,800,200,800,800); runTicks(5);          // recover
  sendLine("s");
  printf("state before wrap-record: g_ms=%lu\n", g_ms);
  g_ms = 4294967290UL;
  for (int i=0;i<5;i++){ g_ms += 20; loop(); }
  sendLine("R");
  for (int i=0;i<170;i++){ g_ms += 20; loop(); }
  sendLine("R");
  Serial.tx.clear();
  sendLine("D");
  int rows = 0;
  for (const std::string& L : splitLines(Serial.tx))
    if (!L.empty() && L[0] >= '0' && L[0] <= '9') rows++;
  printf("rows=%d\n", rows);
  printf("first 6 lines of dump:\n");
  int k = 0;
  for (const std::string& L : splitLines(Serial.tx)) { printf("  |%s|\n", L.c_str()); if (++k >= 6) break; }
  return 0;
}
