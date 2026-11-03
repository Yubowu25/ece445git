#pragma once
#include "../Arduino.h"
#include <cstdint>

typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef std::uint32_t TickType_t;
typedef void* TaskHandle_t;
typedef void (*TaskFunction_t)(void*);

constexpr BaseType_t pdTRUE = 1;
constexpr BaseType_t pdFALSE = 0;
constexpr BaseType_t pdPASS = 1;
constexpr TickType_t portMAX_DELAY = (std::numeric_limits<TickType_t>::max)();

inline TickType_t pdMS_TO_TICKS(std::uint32_t milliseconds) { return milliseconds; }
