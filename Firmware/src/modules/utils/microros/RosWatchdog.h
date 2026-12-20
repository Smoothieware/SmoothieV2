#pragma once
// Independent watchdog for the micro-ROS image (development and test builds).
//
// Why: on 2026-11-23/24 a stress run left the board silent (USB stuck, no
// network) and nothing reset it; only the standalone firmware's development
// build had a watchdog. The ROS task refreshes this counter on every loop
// pass, so a stall of the task, or of the whole chip, resets the board after
// about 28 s. It cannot be stopped once started: the flash loader
// (flashloader/Src/flash.c) refreshes it between sector erases, and no other
// code may block the ROS task for 28 s.
//
// Build with -DROS_WATCHDOG=0 to leave it off.
#ifndef ROS_WATCHDOG
#define ROS_WATCHDOG 1
#endif

#if ROS_WATCHDOG
#if __has_include("stm32h7xx.h")
#include "stm32h7xx.h"
#else
#include "stm32h743xx.h"
#endif

namespace RosWatchdog {
// LSI about 32 kHz, prescaler /256 gives 8 ms per count; 3500 counts is about 28 s
// (the register is 12 bits wide, 4095 counts is the longest possible).
inline void start()
{
    IWDG1->KR = 0xCCCCU;
    IWDG1->KR = 0x5555U;
    IWDG1->PR = 6U;
    IWDG1->RLR = 3500U;
    while (IWDG1->SR != 0U) { }
    IWDG1->KR = 0xAAAAU;
}
inline void feed() { IWDG1->KR = 0xAAAAU; }
}
#else
namespace RosWatchdog {
inline void start() {}
inline void feed() {}
}
#endif
