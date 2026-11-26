/*
util.h
arduino style helpers (millis, delay...) so the code looks like phase 0
*/
#pragma once

#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

static inline uint32_t millis(void) {
  return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

// needs FREERTOS_HZ=1000 in sdkconfig or it's 10 ms steps
static inline void delay_ms(uint32_t ms) {
  vTaskDelay(pdMS_TO_TICKS(ms));
}

static inline int constrain(int x, int lo, int hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}
