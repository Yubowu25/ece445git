#pragma once
#include "FreeRTOS.h"

// No scheduler is started in host tests: tests explicitly enqueue camera
// samples and advance stub::now before invoking the real firmware loop().
inline BaseType_t xTaskCreate(TaskFunction_t, const char*, std::uint32_t,
                              void*, UBaseType_t, TaskHandle_t*) {
  return stub::taskCreateSucceeds ? pdPASS : pdFALSE;
}
inline void vTaskPrioritySet(TaskHandle_t, UBaseType_t) {}
inline void vTaskDelay(TickType_t ticks) { stub::now += ticks; }
inline void vTaskDelete(TaskHandle_t) {}
