// SPDX-License-Identifier: BSD-3-Clause
/* dsd_check.c -- runs common/c/dsd_ref.c over a DSD .wv file and reports it block by block; optionally writes the decoded DSD bytes
 * (interleaved L/R, as WavPack's OPEN_DSD_NATIVE) and the PCM (24-bit LE pairs) so they can be compared with another decoder.
 *   cc -O2 -o dsd_check dsd_check.c dsd_ref.c -lm
 *   dsd_check FILE.wv [--rate 44100] [--native out.dsd] [--pcm8 out.raw] [--pcm out.raw] [--wav out.wav]
 *     --pcm8: the fs/8 decimator output alone (WavPack's OPEN_DSD_AS_PCM, without its extrapolation of the first 6 samples)
 *     --pcm:  the full chain down to --rate (default 44100)
 *     --wav:  the same PCM as a 24-bit stereo WAV file: exactly what the FPGA plays (bit for bit), to listen to on a PC
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dsd_ref.h"

static uint32_t g32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

int main(int argc, char **argv) {
    const char *in = NULL, *fn = NULL, *fp8 = NULL, *fpcm = NULL, *fwav = NULL; uint32_t rate = 44100;
    FILE *f, *on = NULL, *o8 = NULL, *op = NULL, *ow = NULL;
    uint8_t *d; long n, pos = 0; int i, nblk = 0, nmute = 0, modes[4] = {0}, mult = -1; long frames = 0, pcmf = 0;
    static uint8_t dsd[2 * 1048576]; static int32_t pcm[2 * 1048576];
    dsd_pcm_t pc, p8;
    for (i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--rate") && i + 1 < argc) rate = (uint32_t)atol(argv[++i]);
        else if (!strcmp(argv[i], "--native") && i + 1 < argc) fn = argv[++i];
        else if (!strcmp(argv[i], "--pcm8") && i + 1 < argc) fp8 = argv[++i];
        else if (!strcmp(argv[i], "--pcm") && i + 1 < argc) fpcm = argv[++i];
        else if (!strcmp(argv[i], "--wav") && i + 1 < argc) fwav = argv[++i];
        else in = argv[i];
    }
    if (!in || !(f = fopen(in, "rb"))) { fprintf(stderr, "usage: dsd_check FILE.wv [--rate R] [--native F] [--pcm8 F] [--pcm F] [--wav OUT.wav]\n"); return 2; }
    fseek(f, 0, SEEK_END); n = ftell(f); rewind(f); d = malloc((size_t)n); if (fread(d, 1, (size_t)n, f) != (size_t)n) return 1; fclose(f);
    if (fn) on = fopen(fn, "wb");
    if (fp8) o8 = fopen(fp8, "wb");
    if (fpcm) op = fopen(fpcm, "wb");
    if (fwav) { static const uint8_t z[44] = {0}; ow = fopen(fwav, "wb"); if (ow) fwrite(z, 1, 44, ow); }   /* header written at the end */
    while (pos + 32 <= n) {
        uint32_t ck, bs, flags, crc; long end, q; const uint8_t *blob = NULL; int blen = 0;
        if (memcmp(d + pos, "wvpk", 4)) { pos++; continue; }
        ck = g32(d + pos + 4); bs = g32(d + pos + 20); flags = g32(d + pos + 24); crc = g32(d + pos + 28);
        end = pos + 8 + ck; if (end > n) end = n;
        for (q = pos + 32; q + 2 <= end;) {
            int id = d[q]; long len;
            if (id & 0x80) { len = (d[q + 1] | (d[q + 2] << 8) | (d[q + 3] << 16)) * 2L; q += 4; } else { len = d[q + 1] * 2L; q += 2; }
            if ((id & 0x3f) == 0x0e) { blob = d + q; blen = (int)(len - ((id & 0x40) ? 1 : 0)); }
            q += len;
        }
        if (bs && (flags & 0x800) && blob && (flags & 0x80000000u)) {          /* INITIAL_BLOCK: the first channel pair */
            int mode, ml, bad; uint32_t c2;
            if (bs > 1048576) { fprintf(stderr, "block too long\n"); return 1; }
            bad = dsd_decode_block(blob, blen, bs, flags, crc, dsd, &mode, &ml, &c2);
            if (nblk == 0) {
                uint32_t fs8 = 88200u << (ml > 0 ? ml - 0 : 0); mult = ml;
                /* header rate code 12 = 88200; DSD bytes/s per channel = header rate * 2^multiplier_log2 */
                fs8 = 88200u * (1u << ml);
                if (dsd_pcm_init(&pc, fs8, rate)) { fprintf(stderr, "rate %u not reachable from fs/8 = %u\n", rate, fs8); return 1; }
                dsd_pcm_init(&p8, fs8, fs8);
                printf("%s: DSD%u (fs/8 = %u Hz), %s, PCM out %u Hz\n", in, fs8 * 8 / 44100, fs8, (flags & 4) ? "mono" : "stereo", rate);
            }
            if (mode >= 0 && mode < 4) modes[mode]++;
            if (bad) { nmute++; printf("  block %d (index %u): %s (mode %d, crc %08X vs header %08X)\n", nblk, g32(d + pos + 16), bad == 1 ? "CRC MISMATCH (decoded in full; only its last frame muted)" : "ERROR (muted from the error on)", mode, c2, crc); }
            if (on) fwrite(dsd, 1, (size_t)bs * 2, on);
            if (o8) for (i = 0; i < (int)bs * 2; i++) { int32_t v = dsd_dec8(&p8, i & 1, dsd[i]); fwrite(&v, 3, 1, o8); }
            { int no = dsd_pcm_run(&pc, dsd, (int)bs, pcm); pcmf += no;
              for (i = 0; i < 2 * no; i++) {
                  uint8_t b3[3] = { (uint8_t)pcm[i], (uint8_t)(pcm[i] >> 8), (uint8_t)(pcm[i] >> 16) };
                  if (op) fwrite(b3, 1, 3, op);
                  if (ow) fwrite(b3, 1, 3, ow);
              } }
            frames += bs; nblk++;
        }
        pos = end > pos ? end : pos + 1;
    }
    if (nblk == 0) {
        fprintf(stderr, "error: no WavPack blocks in %s (give the DSD .wv file, not a .wav / .dsf / .dff)\n", in);
        if (ow) { fclose(ow); ow = NULL; remove(fwav); }
        return 1;
    }
    printf("  %d blocks (raw %d, fast %d, high %d), %d muted, %ld DSD bytes per channel, %ld PCM frames out\n", nblk, modes[0], modes[1], modes[3], nmute, frames, pcmf);
    (void)mult;
    if (on) fclose(on);
    if (o8) fclose(o8);
    if (op) fclose(op);
    if (ow) {                                        /* RIFF / WAVE, PCM, 2 channels, 24-bit */
        uint32_t data = (uint32_t)pcmf * 6, v[11]; uint8_t h[44]; int k;
        memcpy(h, "RIFF", 4); memcpy(h + 8, "WAVEfmt ", 8); memcpy(h + 36, "data", 4);
        v[0] = 36 + data; v[1] = 16; v[2] = 1 | (2u << 16); v[3] = rate; v[4] = rate * 6; v[5] = 6 | (24u << 16); v[6] = data;
        for (k = 0; k < 4; k++) { h[4 + k] = (uint8_t)(v[0] >> (8 * k)); h[16 + k] = (uint8_t)(v[1] >> (8 * k)); h[20 + k] = (uint8_t)(v[2] >> (8 * k));
                                  h[24 + k] = (uint8_t)(v[3] >> (8 * k)); h[28 + k] = (uint8_t)(v[4] >> (8 * k)); h[32 + k] = (uint8_t)(v[5] >> (8 * k));
                                  h[40 + k] = (uint8_t)(v[6] >> (8 * k)); }
        rewind(ow); fwrite(h, 1, 44, ow); fclose(ow);
        printf("  wrote %s: %ld frames, %u Hz, 24-bit stereo\n", fwav, pcmf, rate);
    }
    return nmute ? 1 : 0;
}
