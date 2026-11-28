// host (PC) version of main/arduino_shim.h, so main/mazebot.cpp can run in the simulator.
// no hardware: sensors read white, motors do nothing, the link prints only when host_verbose is set.
#pragma once

#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PIN_ENA 21
#define PIN_IN1 19
#define PIN_IN2 18
#define PIN_IN3 22
#define PIN_IN4 23
#define PIN_ENB 4
#define PIN_SENSOR_1 25
#define PIN_SENSOR_2 33
#define PIN_SENSOR_3 32
#define PIN_SENSOR_4 35
#define PIN_SENSOR_5 34

#define LED_BUILTIN 2
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define LINK_MSG_LEN 320

inline uint32_t host_ms = 0;
inline bool host_verbose = false;

inline uint32_t millis() { return host_ms; }
inline uint32_t micros() { return host_ms * 1000u; }
inline void delay(uint32_t ms) { host_ms += ms; }
inline void vTaskDelay(uint32_t) {}

template <class T, class L, class H>
inline auto constrain(T x, L lo, H hi) -> decltype(x + lo + hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}

inline void pinMode(uint8_t, uint8_t) {}
inline int digitalRead(uint8_t) { return 1; }
inline void digitalWrite(uint8_t, int) {}
inline void analogWrite(uint8_t, int) {}
inline void motors_init(void) {}

class EepromShim {
public:
  template <class T> void put(int addr, const T& v) { memcpy(img_ + addr, &v, sizeof v); }
  template <class T> void get(int addr, T& v) { memcpy(&v, img_ + addr, sizeof v); }
  void commit() {}
private:
  uint8_t img_[2048] = {0};
};
inline EepromShim EEPROM;

class LinkIo {
public:
  void begin(uint32_t) {}
  int available() { return 0; }
  int read() { return -1; }
  void print(const char* s) { append(s); }
  void print(char c) { const char b[2] = {c, 0}; append(b); }
  void print(int v) { char b[12]; snprintf(b, sizeof b, "%d", v); append(b); }
  void println(const char* s) { append(s); println(); }
  void println() {
    if (host_verbose && buf_[0] != '@') printf("      | %s\n", buf_);
    len_ = 0;
    buf_[0] = '\0';
  }
private:
  void append(const char* s) {
    while (*s && len_ < sizeof buf_ - 1) buf_[len_++] = *s++;
    buf_[len_] = '\0';
  }
  char buf_[LINK_MSG_LEN];
  size_t len_ = 0;
};
