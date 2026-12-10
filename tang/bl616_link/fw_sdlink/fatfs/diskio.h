/* diskio.h -- FatFs's low-level disk interface (the standard declarations of ChaN's FatFs R0.15 diskio.h, which carries
 * ChaN's FatFs licence), for the BL616 SD test: one drive, the microSD card on the BL616's SD host. */
#ifndef _DISKIO_DEFINED
#define _DISKIO_DEFINED
#include "ff.h"
typedef BYTE DSTATUS;
typedef enum { RES_OK = 0, RES_ERROR, RES_WRPRT, RES_NOTRDY, RES_PARERR } DRESULT;
DSTATUS disk_initialize (BYTE pdrv);
DSTATUS disk_status (BYTE pdrv);
DRESULT disk_read (BYTE pdrv, BYTE* buff, LBA_t sector, UINT count);
DRESULT disk_write (BYTE pdrv, const BYTE* buff, LBA_t sector, UINT count);
DRESULT disk_ioctl (BYTE pdrv, BYTE cmd, void* buff);
#define STA_NOINIT  0x01
#define STA_NODISK  0x02
#define STA_PROTECT 0x04
#define CTRL_SYNC        0
#define GET_SECTOR_COUNT 1
#define GET_SECTOR_SIZE  2
#define GET_BLOCK_SIZE   3
#define CTRL_TRIM        4
#endif
