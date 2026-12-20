/* Host stand-ins for the SD board support calls and cache maintenance. */
#pragma once
#include <stdint.h>
#define BSP_ERROR_NONE 0
#define SD_TRANSFER_OK 0
#define BLOCKSIZE 512U
int32_t BSP_SD_Init(uint32_t instance);
int32_t BSP_SD_GetCardState(uint32_t instance);
int32_t BSP_SD_ReadBlocks_DMA(uint32_t instance, uint32_t *data, uint32_t block, uint32_t count);
void BSP_SD_IRQHandler(uint32_t instance);
void SCB_CleanInvalidateDCache_by_Addr(uint32_t *addr, int32_t size);
void SCB_InvalidateDCache_by_Addr(uint32_t *addr, int32_t size);
void SCB_CleanDCache_by_Addr(uint32_t *addr, int32_t size);
