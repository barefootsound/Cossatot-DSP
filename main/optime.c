#include "nvs.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "time.h"
#include "sys/time.h"
#include "esp_system.h"
#include <math.h>
#include <stdint.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* =========================================== */
/* =========== OP TIME FUNCTIONS ============= */
/* =========================================== */
uint32_t optime = 0;

void save_optime() {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);

  // save op time
  if (err != ESP_OK) {
    ESP_LOGE(DSP_TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err));
  } else {
    err = nvs_set_u32(my_handle, "OpTime", optime);
    if (err != ESP_OK) {
      ESP_LOGE(DSP_TAG, "Error (%s) saving operation time!\n",
               esp_err_to_name(err));
    }
    err = nvs_commit(my_handle);
    if (err != ESP_OK) {
      ESP_LOGE(DSP_TAG, "Error (%s) committing operation time!\n",
               esp_err_to_name(err));
    }
    nvs_close(my_handle);
  }
}

void load_optime() {
  nvs_handle_t my_handle;
  esp_err_t err = nvs_open("storage", NVS_READWRITE, &my_handle);

  // retrieve op time
  if (err != ESP_OK) {
    ESP_LOGE(DSP_TAG, "Error (%s) opening NVS handle!", esp_err_to_name(err));
  } else {
    err = nvs_get_u32(my_handle, "OpTime", &optime);
    switch (err) {
    case ESP_OK:
      ESP_LOGI(DSP_TAG, "Operation time loaded: %u seconds\n", optime);
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      ESP_LOGE(DSP_TAG, "Operation time not initialized.");
      save_optime();
      break;
    default:
      ESP_LOGE(DSP_TAG, "Error (%s) reading NVS!", esp_err_to_name(err));
    }
  }
  nvs_close(my_handle);
}

void reset_optime() {
  ESP_LOGI(DSP_TAG, "Resetting operation time counter...");
  optime = 0;
  save_optime();
}

void print_optime(uint32_t time) {
  uint32_t days, hours, minutes, seconds;
  days = time / (24 * 3600);
  time = time % (24 * 3600);
  hours = time / 3600;
  time %= 3600;
  minutes = time / 60;
  seconds = time % 60;
  ESP_LOGI(DSP_TAG, "Total operation time: %u days, %u hrs, %u min, %u s (%u)",
           days, hours, minutes, seconds, optime);
}

void optime_task() {
  while (1) {
    vTaskDelay(pdMS_TO_TICKS(1000)); // Delay for 1 second
    optime++;
    if (optime % 60 == 0) { // Store time every 300 seconds
      save_optime();
    }
  }
}

