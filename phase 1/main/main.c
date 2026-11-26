/*
Embedded project - Phase 1 
Malak Mekky
Malak Taha
Jannah Hella
*/

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "ble_link.h"
#include "robot.h"

void app_main(void) {

  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    err = nvs_flash_init();
  }
  ESP_ERROR_CHECK(err);

  ble_link_init();

  xTaskCreatePinnedToCore(robot_task, "robot", 6144, NULL, 5, NULL, 1);
}
