#pragma once
// Host EEPROM stub: 1024 B array with EEPROM.get/put template semantics
// identical to the AVR library (byte-copy of T at the given address).
//
// AVR ABI NOTE: on the UNO int/unsigned int are 2 bytes; on this host they
// are 4. The sketch's v5 EEPROM layout (calibratedMin at addr 2..11,
// baseSpeed at 36..37, CRC at 38) is built on 2-byte ints, so put/get are
// specialized for int and unsigned int below to replicate the AVR
// little-endian 2-byte encoding. Without this the host round-trip would
// overlap fields and clobber the CRC - a stub artifact, not a sketch bug.
#include "Arduino.h"

static const int EEPROM_SIZE_HOST = 1024;
extern uint8_t g_eeprom[EEPROM_SIZE_HOST];

template <typename T> T &eeprom_ref(int addr) {
  return *reinterpret_cast<T *>(g_eeprom + addr);
}

// generic (1-byte and 4-byte non-int types: uint8_t, float, ...)
template <typename T> void eeprom_put_bytes(int addr, const T &t) {
  eeprom_ref<T>(addr) = t;
}
template <typename T> void eeprom_get_bytes(int addr, T &t) {
  t = eeprom_ref<T>(addr);
}

// AVR-compatible 2-byte little-endian encodings for int / unsigned int
template <typename T> void eeprom_put_16bit(int addr, T v) {
  unsigned short u = (unsigned short)v;         // truncate to AVR width
  g_eeprom[addr]     = (uint8_t)(u & 0xFF);
  g_eeprom[addr + 1] = (uint8_t)((u >> 8) & 0xFF);
}
template <typename T> void eeprom_get_16bit(int addr, T &v) {
  unsigned short u = (unsigned short)g_eeprom[addr]
                   | (unsigned short)((unsigned short)g_eeprom[addr + 1] << 8);
  v = (T)u;
}

struct HostEEPROM {
  template <typename T> void put(int addr, const T &t) const { eeprom_put_bytes(addr, t); }
  template <typename T> void get(int addr, T &t) const { eeprom_get_bytes(addr, t); }
  // specializations for the AVR 2-byte int types (int, unsigned int)
  void put(int addr, const int &t) const          { eeprom_put_16bit(addr, t); }
  void get(int addr, int &t) const                { eeprom_get_16bit(addr, t); }
  void put(int addr, const unsigned int &t) const { eeprom_put_16bit(addr, t); }
  void get(int addr, unsigned int &t) const       { eeprom_get_16bit(addr, t); }
  uint8_t read(int addr) const { return g_eeprom[addr]; }
  void write(int addr, uint8_t v) { g_eeprom[addr] = v; }
};
extern HostEEPROM EEPROM;
