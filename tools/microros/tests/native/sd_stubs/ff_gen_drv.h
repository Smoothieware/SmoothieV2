/* Host stand-ins for the FatFs disk driver types used by sd_diskio_dma_rtos.c. */
#pragma once
#include <stdint.h>
typedef unsigned char BYTE;
typedef uint32_t DWORD;
typedef unsigned int UINT;
typedef unsigned short WORD;
typedef BYTE DSTATUS;
typedef enum { RES_OK = 0, RES_ERROR, RES_WRPRT, RES_NOTRDY, RES_PARERR } DRESULT;
#define STA_NOINIT 0x01
#define FF_MAX_SS 512
#define _USE_WRITE 0
#define _USE_IOCTL 0
typedef struct {
    DSTATUS (*disk_initialize)(BYTE);
    DSTATUS (*disk_status)(BYTE);
    DRESULT (*disk_read)(BYTE, BYTE *, DWORD, UINT);
} Diskio_drvTypeDef;
