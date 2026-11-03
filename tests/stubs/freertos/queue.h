#pragma once
#include "FreeRTOS.h"
#include <cstddef>
#include <cstring>
#include <new>
#include <vector>

struct StubQueue {
  std::vector<unsigned char> storage;
  bool full;
  explicit StubQueue(std::size_t size) : storage(size), full(false) {}
};
typedef StubQueue* QueueHandle_t;

inline QueueHandle_t xQueueCreate(UBaseType_t count, UBaseType_t itemSize) {
  if (!stub::queueCreateSucceeds || count != 1 || itemSize == 0) return nullptr;
  return new (std::nothrow) StubQueue(itemSize);
}
inline BaseType_t xQueueOverwrite(QueueHandle_t queue, const void* source) {
  if (queue == nullptr || source == nullptr) return pdFALSE;
  std::memcpy(queue->storage.data(), source, queue->storage.size());
  queue->full = true;
  return pdTRUE;
}
inline BaseType_t xQueueReceive(QueueHandle_t queue, void* destination, TickType_t) {
  if (queue == nullptr || destination == nullptr || !queue->full) return pdFALSE;
  std::memcpy(destination, queue->storage.data(), queue->storage.size());
  queue->full = false;
  return pdTRUE;
}
inline BaseType_t xQueueReset(QueueHandle_t queue) {
  if (queue == nullptr) return pdFALSE;
  queue->full = false;
  return pdPASS;
}
inline void vQueueDelete(QueueHandle_t queue) { delete queue; }
