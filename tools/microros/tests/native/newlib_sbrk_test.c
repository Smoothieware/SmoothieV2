/* Exercise the actual heap extension implementation with a bounded fake heap. */
#include <stdio.h>
#include <stdint.h>
#include <limits.h>

char test_heap[128];
__asm__(".globl __HeapBase\n.set __HeapBase,test_heap\n"
        ".globl __HeapTop\n.set __HeapTop,test_heap+128\n");

static int scheduler_suspensions;
static int failures;
void vTaskSuspendAll(void) { ++scheduler_suspensions; }
int xTaskResumeAll(void) { return --scheduler_suspensions; }
void vApplicationMallocFailedHook(void) { ++failures; }

#define sbrk smoothie_test_sbrk
#define _sbrk smoothie_test__sbrk
#include "heap_useNewlib.c"

int main(void)
{
    if (smoothie_test_sbrk(8) != test_heap || scheduler_suspensions != 0) {
        fputs("successful heap extension did not restore scheduler\n", stderr);
        return 1;
    }
    /* Model the outer newlib malloc lock, which also suspends scheduling. */
    __malloc_lock(NULL);
    if (smoothie_test_sbrk(120) != (void *)-1 || failures != 1) {
        fputs("heap exhaustion did not report failure\n", stderr);
        return 1;
    }
    if (scheduler_suspensions != 1) {
        fputs("heap exhaustion did not preserve the outer scheduler lock\n", stderr);
        return 1;
    }
    __malloc_unlock(NULL);
    if (smoothie_test_sbrk(8) != test_heap + 8 || scheduler_suspensions != 0) {
        fputs("heap could not extend normally after exhaustion\n", stderr);
        return 1;
    }
    if (smoothie_test_sbrk(-17) != (void *)-1 || scheduler_suspensions != 0) {
        fputs("heap shrink crossed the lower heap boundary\n", stderr);
        return 1;
    }
    if (smoothie_test_sbrk(INT_MIN) != (void *)-1 ||
        smoothie_test_sbrk(INT_MAX) != (void *)-1 || scheduler_suspensions != 0) {
        fputs("extreme heap adjustment was accepted or left scheduler suspended\n", stderr);
        return 1;
    }
    if (smoothie_test_sbrk(-8) != test_heap + 16 ||
        smoothie_test_sbrk(8) != test_heap + 8 || scheduler_suspensions != 0) {
        fputs("valid heap shrink or subsequent extension failed\n", stderr);
        return 1;
    }
    return 0;
}
