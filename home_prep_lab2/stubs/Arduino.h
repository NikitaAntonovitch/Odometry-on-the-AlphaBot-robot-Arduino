#pragma once
// Minimal host-side Arduino stub for lab2_stage6_trsensors (ISS LAB2).
// Provides ONLY what the sketch uses: millis()/delay() simulated time
// (32-bit, wraps like the UNO), pin recorders, a capturing Serial, and
// F() passthrough. Host build only - never compiled for AVR.

#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cstdio>
#include <string>

// windows.h can leak min/max macros via transitively included headers
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif
#ifdef abs
#undef abs
#endif

#define F(x) (x)
#define PSTR(x) (x)
#define PROGMEM

#define HIGH 1
#define LOW  0
#define INPUT  0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define LED_BUILTIN 13

#define A0 14
#define A1 15
#define A2 16
#define A3 17
#define A4 18
#define A5 19

typedef uint8_t byte;

// ---- simulated time (32-bit unsigned, wraps at 2^32 ms like the UNO) ----
extern unsigned long g_simMs;   // whole milliseconds
extern unsigned long g_simUs;   // sub-millisecond remainder, < 1000

inline unsigned long millis() { return g_simMs + g_simUs / 1000UL; }
inline void delay(unsigned long ms) { g_simMs += ms; }
inline void advanceSimUs(unsigned long us) {
  g_simUs += us;
  g_simMs += g_simUs / 1000UL;
  g_simUs %= 1000UL;
}

// ---- pin recorders (the sketch's only pin side effects) ----
extern uint8_t g_pinLevel[24];
extern int     g_pinPWM[24];

inline void pinMode(uint8_t pin, uint8_t mode) { (void)pin; (void)mode; }
inline int  digitalRead(uint8_t pin) { return g_pinLevel[pin]; }
inline void digitalWrite(uint8_t pin, uint8_t v) { g_pinLevel[pin] = v; }
inline void analogWrite(uint8_t pin, int v) { g_pinPWM[pin] = v; }

// min/max (Arduino macros on AVR; inline templates here)
template <typename T> inline T min(T a, T b) { return (a < b) ? a : b; }
template <typename T> inline T max(T a, T b) { return (a > b) ? a : b; }

// ---- capturing Serial (subset of Print/Serial the sketch uses) ----
class HostSerial {
public:
  void begin(unsigned long) {}
  HostSerial& print(const char* s)      { m_out += s; return *this; }
  HostSerial& print(char c)             { m_out += c; return *this; }
  HostSerial& print(int v)              { char b[32]; snprintf(b, sizeof b, "%d", v);   m_out += b; return *this; }
  HostSerial& print(unsigned int v)     { char b[32]; snprintf(b, sizeof b, "%u", v);   m_out += b; return *this; }
  HostSerial& print(long v)             { char b[32]; snprintf(b, sizeof b, "%ld", v);  m_out += b; return *this; }
  HostSerial& print(unsigned long v)    { char b[32]; snprintf(b, sizeof b, "%lu", v);  m_out += b; return *this; }
  HostSerial& print(unsigned char v)    { char b[32]; snprintf(b, sizeof b, "%u", v);   m_out += b; return *this; }
  HostSerial& print(signed char v)      { char b[32]; snprintf(b, sizeof b, "%d", v);   m_out += b; return *this; }
  HostSerial& print(double v, int digits = 2) { char b[64]; snprintf(b, sizeof b, "%.*f", digits, v); m_out += b; return *this; }

  HostSerial& println()                 { m_out += "\n"; return *this; }
  HostSerial& println(const char* s)    { print(s);    return println(); }
  HostSerial& println(char c)           { print(c);    return println(); }
  HostSerial& println(int v)            { print(v);    return println(); }
  HostSerial& println(unsigned int v)   { print(v);    return println(); }
  HostSerial& println(long v)           { print(v);    return println(); }
  HostSerial& println(unsigned long v)  { print(v);    return println(); }
  HostSerial& println(unsigned char v)  { print(v);    return println(); }
  HostSerial& println(signed char v)    { print(v);    return println(); }
  HostSerial& println(double v, int digits = 2) { print(v, digits); return println(); }

  // harness-side rx queue: readSerialCommands() consumes it like the UART
  int available() { return (int)(m_rx.size() - m_rxPos); }
  int read()      { return m_rxPos < m_rx.size() ? (int)(unsigned char)m_rx[m_rxPos++] : -1; }
  void feed(const char* s) { m_rx += s; }

  // harness-side inspection of captured output
  void clear() { m_out.clear(); m_rx.clear(); m_rxPos = 0; }
  const std::string& text() const { return m_out; }
  bool contains(const char* s) const { return m_out.find(s) != std::string::npos; }
  int countOf(const char* s) const {
    int n = 0; size_t p = 0;
    while ((p = m_out.find(s, p)) != std::string::npos) { n++; p += 1; }
    return n;
  }

private:
  std::string m_out;
  std::string m_rx;
  size_t      m_rxPos = 0;
};
extern HostSerial Serial;
