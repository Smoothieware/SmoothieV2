#pragma once

#include <stdint.h>
#include "stm32h7xx.h"

#ifdef  __cplusplus
extern "C" {
#endif

void benchmark_timer_init(void);
inline uint32_t benchmark_timer_start(void) { return (DWT->CYCCNT); }
inline uint32_t benchmark_timer_elapsed(uint32_t since) { return DWT->CYCCNT - since; }
inline int benchmark_timer_wrapped(uint32_t since) { return since > DWT->CYCCNT; }
inline void benchmark_timer_reset() {DWT->CYCCNT= 0; }
// Busy wait for at least ns nanoseconds (valid up to about 10ms). The task can
// still be preempted, so only use it where a longer wait is harmless.
static inline void benchmark_timer_wait_ns(uint32_t ns)
{
    uint32_t st = DWT->CYCCNT;
    uint32_t cycles = (ns * (SystemCoreClock / 1000000U)) / 1000U + 1;
    while((DWT->CYCCNT - st) < cycles) ;
}
uint32_t benchmark_timer_as_ms(uint32_t ticks);
uint32_t benchmark_timer_as_us(uint32_t ticks);
float benchmark_timer_as_ns(uint32_t ticks);

#ifdef  __cplusplus
}
#endif
