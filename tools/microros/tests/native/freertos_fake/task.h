#pragma once
#include "FreeRTOS.h"
struct TimeOut_t { BaseType_t xOverflowCount; TickType_t xTimeOnEntering; };
#define taskSCHEDULER_RUNNING 2
extern BaseType_t fake_scheduler_state;
extern TimeOut_t fake_snapshot;
extern unsigned fake_snapshot_calls;
inline BaseType_t xTaskGetSchedulerState() { return fake_scheduler_state; }
inline void vTaskSetTimeOutState(TimeOut_t *snapshot) { ++fake_snapshot_calls; *snapshot = fake_snapshot; }
