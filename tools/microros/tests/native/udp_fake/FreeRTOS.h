#pragma once
#include <stddef.h>
#include <stdint.h>
typedef int32_t BaseType_t;
typedef uint32_t UBaseType_t;
#define ipconfigUDP_MAX_RX_PACKETS 0
#define configTICK_RATE_HZ 100
#define pdFREERTOS_ERRNO_EWOULDBLOCK 11
typedef uint32_t TickType_t;
typedef uint32_t EventBits_t;
typedef struct FakeEvents { EventBits_t bits; } *EventGroupHandle_t;
#define pdPASS 1
#define pdFAIL 0
#define pdTRUE 1
#define pdFALSE 0
#define pdFREERTOS_ERRNO_EINVAL 22
#define pdFREERTOS_ERRNO_EAGAIN 11
#define pdFREERTOS_ERRNO_EBUSY 16
#define pdFREERTOS_ERRNO_EINPROGRESS 119
