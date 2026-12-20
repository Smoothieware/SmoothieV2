#pragma once
#include <stdint.h>
typedef long BaseType_t;
typedef uint32_t TickType_t;
#define pdFALSE 0
#define pdMS_TO_TICKS(ms) (ms)
#define portYIELD_FROM_ISR(x) (void)(x)
