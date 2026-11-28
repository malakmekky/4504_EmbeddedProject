// arduino_shim.h - the few Arduino functions mazebot.cpp uses, on ESP-IDF.
// pins come from config.h, PWM is the LEDC set up in motors.c, EEPROM is kept in RAM and
// written to NVS flash on commit(), the text link is our BLE link (+ the USB monitor).
#pragma once

#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "nvs.h"

extern "C" {
#include "config.h"
#include "ble_link.h"
void motors_init(void);
}

#define LED_BUILTIN 2          // blue LED on the ESP32 DevKit
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1

inline uint32_t millis() { return (uint32_t)(esp_timer_get_time() / 1000); }
inline uint32_t micros() { return (uint32_t)esp_timer_get_time(); }
inline void delay(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

template <class T, class L, class H>
inline auto constrain(T x, L lo, H hi) -> decltype(x + lo + hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}

inline void pinMode(uint8_t pin, uint8_t mode) {
  gpio_config_t c = {};
  c.pin_bit_mask = 1ULL << pin;
  c.mode = mode == OUTPUT ? GPIO_MODE_OUTPUT : GPIO_MODE_INPUT;
  c.pull_up_en = GPIO_PULLUP_DISABLE;
  c.pull_down_en = GPIO_PULLDOWN_DISABLE;
  c.intr_type = GPIO_INTR_DISABLE;
  gpio_config(&c);
}
inline int digitalRead(uint8_t pin) { return gpio_get_level((gpio_num_t)pin); }
inline void digitalWrite(uint8_t pin, int level) { gpio_set_level((gpio_num_t)pin, level ? 1 : 0); }

// PWM on the two L298N enable pins (LEDC channels 0 / 1 from motors.c, 8 bit)
inline void analogWrite(uint8_t pin, int duty) {
  ledc_channel_t ch;
  if (pin == PIN_ENA) ch = LEDC_CHANNEL_0;
  else if (pin == PIN_ENB) ch = LEDC_CHANNEL_1;
  else return;
  if (duty < 0) duty = 0;
  if (duty > 255) duty = 255;
  ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, duty);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
}

// EEPROM: an image in RAM, loaded from NVS the first time, saved by commit()
class EepromShim {
public:
  template <class T> void put(int addr, const T& v) { load(); memcpy(img_ + addr, &v, sizeof v); }
  template <class T> void get(int addr, T& v) { load(); memcpy(&v, img_ + addr, sizeof v); }
  void commit() {
    nvs_handle_t h;
    if (nvs_open("mazebot", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_blob(h, "eeprom", img_, sizeof img_);
    nvs_commit(h);
    nvs_close(h);
  }
private:
  void load() {
    if (loaded_) return;
    loaded_ = true;
    memset(img_, 0xFF, sizeof img_);
    nvs_handle_t h;
    if (nvs_open("mazebot", NVS_READONLY, &h) != ESP_OK) return;
    size_t len = sizeof img_;
    nvs_get_blob(h, "eeprom", img_, &len);
    nvs_close(h);
  }
  uint8_t img_[2048];
  bool loaded_ = false;
};
inline EepromShim EEPROM;

// the text link: print / println go to the PC app over BLE and to the USB monitor,
// read() gives the command letters the app sent
class LinkIo {
public:
  void begin(uint32_t) {}
  int available() {
    if (pending_ < 0) {
      char c;
      if (link_get_key(&c)) pending_ = (unsigned char)c;
    }
    return pending_ >= 0 ? 1 : 0;
  }
  int read() {
    available();
    const int c = pending_;
    pending_ = -1;
    return c;
  }
  void print(const char* s) { append(s); }
  void print(char c) { const char b[2] = {c, 0}; append(b); }
  void print(int v) { char b[12]; snprintf(b, sizeof b, "%d", v); append(b); }
  void println(const char* s) { append(s); println(); }
  void println() {
    link_send("%s", buf_);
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
  int pending_ = -1;
};
