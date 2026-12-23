// Lớp giả Arduino tối thiểu để chạy mega2560_plc.ino trên PC (chỉ dùng cho test).
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <time.h>
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define F(x) x
#define DEC 10
#define HEX 16
enum { A0 = 54, A1, A2, A3, A4, A5, A6, A7, A8, A9, A10, A11, A12, A13, A14, A15 };
extern int g_pin[100];
inline uint32_t millis() { timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint32_t)(t.tv_sec * 1000ull + t.tv_nsec / 1000000); }
inline uint32_t micros() { timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint32_t)(t.tv_sec * 1000000ull + t.tv_nsec / 1000); }
inline void delay(uint32_t ms) { timespec t{(time_t)(ms / 1000), (long)(ms % 1000) * 1000000}; nanosleep(&t, nullptr); }
inline void pinMode(int, int) {}
inline int digitalRead(int p) { return g_pin[p]; }
inline void digitalWrite(int p, int v) { g_pin[p] = v; }
inline void analogWrite(int, int) {}
inline int digitalPinToInterrupt(int p) { return p; }
#define CHANGE 1
#define RISING 3
#define FALLING 2
inline void attachInterrupt(int, void (*)(), int) {}
inline void noInterrupts() {}
inline void interrupts() {}
template <class T> T constrain(T x, T a, T b) { return x < a ? a : (x > b ? b : x); }
struct HostSerial {
  int fd = -1;
  void begin(uint32_t) {}
  int available(); int read();
  size_t write(uint8_t c) { return write(&c, 1); }
  size_t write(const uint8_t *b, size_t n);
  size_t write(const char *s) { return write((const uint8_t *)s, strlen(s)); }
  size_t print(const char *s) { return write(s); }
  size_t print(char c) { return write((uint8_t)c); }
  size_t print(unsigned long v) { char b[24]; snprintf(b, 24, "%lu", v); return write(b); }
  size_t print(unsigned v) { return print((unsigned long)v); }
  size_t print(int v) { char b[24]; snprintf(b, 24, "%d", v); return write(b); }
  size_t println() { return write("\n"); }
  template <class T> size_t println(T v) { size_t n = print(v); return n + write("\n"); }
  void flush() {}
  operator bool() { return true; }
};
typedef HostSerial Stream; typedef HostSerial Print; typedef HostSerial HardwareSerial;
extern HostSerial Serial, Serial1, Serial2;
