/* SD_read must only let DMA and cache maintenance touch whole 32-byte cache
 * lines that belong to the transfer, whatever buffer the caller passes. */
#include <stdio.h>
#include <string.h>
#include <malloc.h>

static void *test_memalign(size_t alignment, size_t size);
#define memalign test_memalign
#include "sd_diskio_dma_rtos.c"
#undef memalign

static int failures, dma_calls, largest_dma;
static size_t heap_limit = 1U << 20;
static const uint8_t *dma_start, *dma_end;

#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); failures++; } } while (0)

static void *test_memalign(size_t alignment, size_t size)
{
    return size > heap_limit ? NULL : memalign(alignment, size);
}
static uint8_t pattern(uint32_t block, unsigned i) { return (uint8_t)(block * 7U + i + (i >> 8)); }
void BSP_SD_IRQHandler(uint32_t instance) { (void)instance; }
int32_t BSP_SD_Init(uint32_t instance) { (void)instance; return BSP_ERROR_NONE; }
int32_t BSP_SD_GetCardState(uint32_t instance) { (void)instance; return SD_TRANSFER_OK; }
int32_t BSP_SD_ReadBlocks_DMA(uint32_t instance, uint32_t *data, uint32_t block, uint32_t count)
{
    uint8_t *out = (uint8_t *)data;
    (void)instance;
    CHECK(((uintptr_t)out & 31U) == 0);
    dma_start = out;
    dma_end = out + count * BLOCKSIZE;
    dma_calls++;
    if ((int)count > largest_dma) largest_dma = (int)count;
    for (uint32_t b = 0; b < count; b++)
        for (unsigned i = 0; i < BLOCKSIZE; i++) out[b * BLOCKSIZE + i] = pattern(block + b, i);
    return BSP_ERROR_NONE;
}
static void check_range(const uint32_t *addr, int32_t size)
{
    CHECK(((uintptr_t)addr & 31U) == 0 && (size & 31) == 0);
}
void SCB_CleanInvalidateDCache_by_Addr(uint32_t *addr, int32_t size) { check_range(addr, size); }
void SCB_InvalidateDCache_by_Addr(uint32_t *addr, int32_t size)
{
    check_range(addr, size);
    CHECK((const uint8_t *)addr == dma_start && (const uint8_t *)addr + size == dma_end);
}
void SCB_CleanDCache_by_Addr(uint32_t *addr, int32_t size) { (void)addr; (void)size; }
QueueHandle_t xQueueCreate(unsigned length, unsigned item) { static int q; (void)length; (void)item; return &q; }
BaseType_t xQueueReceive(QueueHandle_t queue, void *item, TickType_t wait)
{
    (void)queue; (void)wait;
    *(uint16_t *)item = READ_CPLT_MSG;
    return 1;
}
BaseType_t xQueueSendFromISR(QueueHandle_t queue, const void *item, BaseType_t *woken)
{
    (void)queue; (void)item; (void)woken; return 1;
}
TickType_t xTaskGetTickCount(void) { return 0; }

static void run(unsigned offset, unsigned count)
{
    static uint8_t memory[8 * 512 + 128] __attribute__((aligned(32)));
    uint8_t *buffer = memory + 32 + offset;
    memset(memory, 0xA5, sizeof memory);
    CHECK(SD_read(0, buffer, 100, count) == RES_OK);
    for (unsigned b = 0; b < count; b++)
        for (unsigned i = 0; i < 512; i++)
            if (buffer[b * 512 + i] != pattern(100 + b, i)) { CHECK(!"data"); return; }
    for (uint8_t *p = memory; p < buffer; p++) CHECK(*p == 0xA5);
    for (uint8_t *p = buffer + count * 512; p < memory + sizeof memory; p++) CHECK(*p == 0xA5);
}

int main(void)
{
    static const unsigned offsets[] = {0, 1, 2, 4, 8, 16, 28, 31};
    SD_initialize(0);
    for (unsigned o = 0; o < sizeof offsets / sizeof *offsets; o++)
        for (unsigned count = 1; count <= 8; count += 7) run(offsets[o], count);

    /* a multi-block read stays one transfer when the heap allows it */
    largest_dma = 0; run(4, 8); CHECK(largest_dma == 8);
    /* and still succeeds one block at a time when it does not */
    heap_limit = 512; dma_calls = 0; run(4, 8); CHECK(dma_calls == 8);
    heap_limit = 0;
    { static uint8_t b[600] __attribute__((aligned(32))); CHECK(SD_read(0, b + 4, 0, 1) == RES_ERROR); }

    printf("sd read: %d failures\n", failures);
    return failures != 0;
}
