#include <stdlib.h>
#include <errno.h>
#include <reent.h>
#include <stdint.h>
#include <stddef.h>
#include <limits.h>
extern void *_sbrk_r(struct _reent *, ptrdiff_t);
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;
static volatile int depth;
static volatile int failures;
void vTaskSuspendAll(void) { ++depth; }
int xTaskResumeAll(void) { return --depth; }
void vApplicationMallocFailedHook(void) { ++failures; }
static void finish(int result) {
    unsigned int args[2] = { 0x20026, (unsigned int)result };
    register unsigned int reason __asm__("r0") = 0x20;
    register unsigned int *argument __asm__("r1") = args;
    __asm__ volatile("bkpt 0xab" : : "r"(reason), "r"(argument) : "memory");
    for (;;) {}
}
static void run(void) {
    volatile void *first = malloc(32);
    if (!first || depth != 0) finish(1);
    errno = 0;
    volatile void *failed = malloc(1024 * 1024);
    if (failed || failures != 1) finish(2);
    if (depth != 0) finish(3);
    if (errno != ENOMEM) finish(5);
    struct _reent other = _REENT_INIT(other);
    if (!_malloc_r(&other, 16) || depth != 0) finish(8);
    errno = EDOM;
    if (_malloc_r(&other, 1024 * 1024) || other._errno != ENOMEM) finish(6);
    if (depth != 0) finish(7);
    if (errno != EDOM) finish(9);
    other._errno = 0;
    if (_sbrk_r(&other, INT_MIN) != (void *)-1 || other._errno != ENOMEM ||
        errno != EDOM || depth != 0) finish(10);
    volatile void *later = malloc(32);
    if (!later || depth != 0) finish(4);
    finish(0);
}
void reset(void) {
    uint32_t *source = &_sidata;
    for (uint32_t *dest = &_sdata; dest < &_edata;) *dest++ = *source++;
    for (uint32_t *dest = &_sbss; dest < &_ebss;) *dest++ = 0;
    run();
}
__attribute__((section(".vectors"),used))
void (* const vectors[])(void) = { (void (*)(void))0x20010000, reset };
