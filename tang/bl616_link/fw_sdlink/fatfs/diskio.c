/* diskio.c -- FatFs on the microSD card through the FPGA (sd_link_top.v): sectors come over UART1 (main.c's link_sd_*).
 * One drive, read only. BSD, like common/. */
#include "diskio.h"

extern int link_sd_init (void);                                   /* main.c: 0 ok */
extern int link_sd_read (BYTE *buff, DWORD lba, UINT count);      /* main.c: 0 ok */

static DSTATUS stat = STA_NOINIT;

DSTATUS disk_initialize (BYTE pdrv)
{
    if (pdrv != 0) return STA_NOINIT;
    if (!(stat & STA_NOINIT)) return stat;
    if (link_sd_init () != 0) return STA_NOINIT;
    stat = 0;
    return stat;
}

DSTATUS disk_status (BYTE pdrv) { return pdrv ? STA_NOINIT : stat; }

DRESULT disk_read (BYTE pdrv, BYTE *buff, LBA_t sector, UINT count)
{
    if (pdrv != 0 || (stat & STA_NOINIT)) return RES_NOTRDY;
    while (count) {                                   /* at most 64 sectors (32 KB) per request */
        UINT n = count > 64 ? 64 : count;
        if (link_sd_read (buff, (DWORD)sector, n) != 0) return RES_ERROR;
        buff += 512u * n; sector += n; count -= n;
    }
    return RES_OK;
}

DRESULT disk_write (BYTE pdrv, const BYTE *buff, LBA_t sector, UINT count)
{
    (void)pdrv; (void)buff; (void)sector; (void)count;
    return RES_WRPRT;
}

DRESULT disk_ioctl (BYTE pdrv, BYTE cmd, void *buff)
{
    (void)buff;
    if (pdrv != 0 || (stat & STA_NOINIT)) return RES_NOTRDY;
    return cmd == CTRL_SYNC ? RES_OK : RES_PARERR;
}
