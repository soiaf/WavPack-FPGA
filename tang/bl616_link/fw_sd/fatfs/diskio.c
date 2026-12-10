/* diskio.c -- FatFs on the BL616's SD host (Bouffalo SDK bsp/common/sdh, Apache-2.0), one drive, read only. BSD, like common/.
 * The SDH driver moves data by DMA without cache maintenance, so FatFs's buffers and ours live in non-cached RAM (main.c). */
#include "diskio.h"
#include "sdh_sd.h"
#include "sdh_host.h"

struct sd_card_s sd_card;
static struct sdh_host_s sdh_host;
static DSTATUS stat = STA_NOINIT;
int sd_init_result;                    /* for the status line */

DSTATUS disk_initialize (BYTE pdrv)
{
    if (pdrv != 0) return STA_NOINIT;
    if (!(stat & STA_NOINIT)) return stat;
    sd_init_result = sdh_sd_card_init (&sd_card, &sdh_host);
    if (sd_init_result < 0) { sdh_host_deinit (&sdh_host); return STA_NOINIT; }   /* sd_card kept for the status line */
    stat = 0;
    return stat;
}

DSTATUS disk_status (BYTE pdrv) { return pdrv ? STA_NOINIT : stat; }

DRESULT disk_read (BYTE pdrv, BYTE *buff, LBA_t sector, UINT count)
{
    if (pdrv != 0 || (stat & STA_NOINIT)) return RES_NOTRDY;
    return sdh_sd_read_blocks (&sd_card, buff, (uint32_t)sector, count) < 0 ? RES_ERROR : RES_OK;
}

DRESULT disk_write (BYTE pdrv, const BYTE *buff, LBA_t sector, UINT count)
{
    (void)pdrv; (void)buff; (void)sector; (void)count;
    return RES_WRPRT;
}

DRESULT disk_ioctl (BYTE pdrv, BYTE cmd, void *buff)
{
    if (pdrv != 0 || (stat & STA_NOINIT)) return RES_NOTRDY;
    switch (cmd) {
    case CTRL_SYNC: return RES_OK;
    case GET_SECTOR_COUNT: *(LBA_t *)buff = sd_card.block_count; return RES_OK;
    case GET_SECTOR_SIZE: *(WORD *)buff = (WORD)sd_card.block_size; return RES_OK;
    case GET_BLOCK_SIZE: *(DWORD *)buff = 1; return RES_OK;
    default: return RES_PARERR;
    }
}
