#pragma once
typedef void *QueueHandle_t;
QueueHandle_t xQueueCreate(unsigned length, unsigned item);
BaseType_t xQueueReceive(QueueHandle_t queue, void *item, TickType_t wait);
BaseType_t xQueueSendFromISR(QueueHandle_t queue, const void *item, BaseType_t *woken);
