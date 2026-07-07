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
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

extern uint32_t optime;

void save_optime();
void load_optime();
void reset_optime();
void print_optime(uint32_t time);
void optime_task();

