// SPDX-License-Identifier: BSD-3-Clause
/* dsd_mkraw.c -- rewrites chosen blocks of a DSD .wv file in raw mode (mode 0: the DSD bytes stored as they are), for testing
 * the decoder's raw path. WavPack's encoder only picks raw mode when compression fails, so real files rarely have raw blocks
 * (and mono ones almost never). The decoded bytes and so the header CRC are unchanged; only the DSD sub-block and the block
 * size change. Blocks are counted from 0 in file order.
 *   cc -O2 -o dsd_mkraw dsd_mkraw.c ../c/dsd_ref.c -I../c -lm
 *   dsd_mkraw IN.wv OUT.wv BLOCK[,BLOCK...]        e.g. dsd_mkraw testfiles/dsd64_mono_chirp.wv m_raw.wv 1,2
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dsd_ref.h"

static uint32_t g32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
static void p32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }

int main(int argc, char **argv) {
    FILE *f, *o; uint8_t *d, *ob; long n, pos = 0, ol; int nblk = 0, nraw = 0; char sel[4096] = {0};
    static uint8_t dsd[2 * 1048576];
    if (argc != 4) { fprintf(stderr, "usage: dsd_mkraw IN.wv OUT.wv BLOCK[,BLOCK...]\n"); return 2; }
    { char *s = argv[3]; while (*s) { long b = strtol(s, &s, 10); if (b >= 0 && b < 4096) sel[b] = 1; if (*s) s++; } }
    if (!(f = fopen(argv[1], "rb"))) { perror(argv[1]); return 1; }
    fseek(f, 0, SEEK_END); n = ftell(f); rewind(f); d = malloc((size_t)n); if (fread(d, 1, (size_t)n, f) != (size_t)n) return 1; fclose(f);
    ob = malloc((size_t)n * 3 + 65536); ol = 0;
    while (pos + 32 <= n) {
        uint32_t ck, bs, flags, crc; long end, q, start = ol; const uint8_t *blob = NULL; int blen = 0;
        if (memcmp(d + pos, "wvpk", 4)) { ob[ol++] = d[pos++]; continue; }
        ck = g32(d + pos + 4); bs = g32(d + pos + 20); flags = g32(d + pos + 24); crc = g32(d + pos + 28);
        end = pos + 8 + ck; if (end > n) end = n;
        for (q = pos + 32; q + 2 <= end;) {
            int id = d[q]; long len, h = 2;
            if (id & 0x80) { len = (d[q + 1] | (d[q + 2] << 8) | (d[q + 3] << 16)) * 2L; h = 4; } else len = d[q + 1] * 2L;
            if ((id & 0x3f) == 0x0e) { blob = d + q + h; blen = (int)(len - ((id & 0x40) ? 1 : 0)); }
            q += h + len;
        }
        if (bs && blob && (flags & 0x80000000u) && nblk < 4096 && sel[nblk]) {
            int mode, ml, mono = (flags & (DSDR_MONO_FLAG | DSDR_FALSE_STEREO)) ? 1 : 0; uint32_t c2, k, nb = bs * (mono ? 1 : 2);
            if (bs > 1048576 || dsd_decode_block(blob, blen, bs, flags, crc, dsd, &mode, &ml, &c2) != 0) {
                fprintf(stderr, "block %d does not decode cleanly; left as it is\n", nblk); goto copy;
            }
            memcpy(ob + ol, d + pos, 32); ol += 32;                    /* header; ckSize patched below, CRC unchanged */
            for (q = pos + 32; q + 2 <= end;) {
                int id = d[q]; long len, h = 2;
                if (id & 0x80) { len = (d[q + 1] | (d[q + 2] << 8) | (d[q + 3] << 16)) * 2L; h = 4; } else len = d[q + 1] * 2L;
                if ((id & 0x3f) == 0x2f) { /* the old block checksum: recomputed below */ }
                else if ((id & 0x3f) != 0x0e) { memcpy(ob + ol, d + q, (size_t)(h + len)); ol += h + len; }
                else {
                    uint32_t dl = nb + 2, w = (dl + 1) / 2; int odd = dl & 1;
                    if (w > 255) { ob[ol++] = (uint8_t)(0x0e | 0x80 | (odd ? 0x40 : 0) | (id & 0x20)); ob[ol++] = (uint8_t)w; ob[ol++] = (uint8_t)(w >> 8); ob[ol++] = (uint8_t)(w >> 16); }
                    else { ob[ol++] = (uint8_t)(0x0e | (odd ? 0x40 : 0) | (id & 0x20)); ob[ol++] = (uint8_t)w; }
                    ob[ol++] = (uint8_t)ml; ob[ol++] = 0;               /* rate multiplier, mode 0 = raw */
                    for (k = 0; k < nb; k++) ob[ol++] = mono ? dsd[2 * k] : dsd[k];
                    if (odd) ob[ol++] = 0;
                }
                q += h + len;
            }
            {   /* a new ID_BLOCK_CHECKSUM, as libwavpack's block_add_checksum(): over the whole block (final ckSize, HAS_CHECKSUM
                   set) up to the checksum sub-block, csum = csum * 3 + each little-endian 16-bit word, from 0xFFFFFFFF */
                uint32_t cs = 0xFFFFFFFFu; long i;
                p32(ob + start + 4, (uint32_t)(ol - start - 8 + 6));
                p32(ob + start + 24, g32(ob + start + 24) | 0x10000000u);
                for (i = start; i + 1 < ol; i += 2) cs = cs * 3 + (uint32_t)(ob[i] | (ob[i + 1] << 8));
                ob[ol++] = 0x2f; ob[ol++] = 2; p32(ob + ol, cs); ol += 4;
            }
            printf("block %d: mode %d -> raw (%u bytes)\n", nblk, mode, nb); nraw++;
        } else {
        copy:
            ol = start; memcpy(ob + ol, d + pos, (size_t)(end - pos)); ol += end - pos;
        }
        if (bs && (flags & 0x80000000u)) nblk++;
        pos = end > pos ? end : pos + 1;
    }
    if (!(o = fopen(argv[2], "wb")) || fwrite(ob, 1, (size_t)ol, o) != (size_t)ol) { perror(argv[2]); return 1; }
    fclose(o);
    printf("%s: %d blocks, %d rewritten as raw\n", argv[2], nblk, nraw);
    return 0;
}
