#include "EventQueue.h"

#ifdef ESP_PLATFORM
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

struct EventQueue::Impl {
    QueueHandle_t handle;
};

EventQueue::EventQueue(size_t itemSize, size_t capacity) : impl(new Impl{xQueueCreate(capacity, itemSize)}) {}

EventQueue::~EventQueue() {
    vQueueDelete(impl->handle);
    delete impl;
}

bool EventQueue::push(const void *item) {
    return xQueueSend(impl->handle, item, 0) == pdTRUE;
}

bool EventQueue::pop(void *item) {
    return xQueueReceive(impl->handle, item, 0) == pdTRUE;
}
#else
#include <cstring>
#include <deque>
#include <vector>

struct EventQueue::Impl {
    size_t itemSize;
    size_t capacity;
    std::deque<std::vector<char>> items;
};

EventQueue::EventQueue(size_t itemSize, size_t capacity) : impl(new Impl{itemSize, capacity, {}}) {}

EventQueue::~EventQueue() {
    delete impl;
}

bool EventQueue::push(const void *item) {
    if (impl->items.size() >= impl->capacity)
        return false;
    const char *bytes = static_cast<const char *>(item);
    impl->items.emplace_back(bytes, bytes + impl->itemSize);
    return true;
}

bool EventQueue::pop(void *item) {
    if (impl->items.empty())
        return false;
    std::memcpy(item, impl->items.front().data(), impl->itemSize);
    impl->items.pop_front();
    return true;
}
#endif
