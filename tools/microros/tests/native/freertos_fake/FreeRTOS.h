#pragma once
#include <cstdint>
using BaseType_t = int32_t;
using TickType_t = uint32_t;
#define configTICK_RATE_HZ 1000
#define pdFALSE 0
extern BaseType_t fake_in_interrupt;
inline BaseType_t xPortIsInsideInterrupt() { return fake_in_interrupt; }
