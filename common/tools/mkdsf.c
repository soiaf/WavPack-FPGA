// SPDX-License-Identifier: BSD-3-Clause
/* mkdsf.c -- writes synthetic DSF files (DSD test material for the WavPack encoder).
 *   cc -O2 -o mkdsf mkdsf.c -lm
 *   mkdsf OUT.dsf MULT(64|128|256) CHANNELS(1|2) SECONDS KIND(tones|chirp|noise|quiet|random) [seed]
 * The modulator is a plain 2nd-order sigma-delta; good enough to give WavPack's DSD encoders realistic-looking bit streams.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>

static void w32(FILE *f, uint32_t v) { int i; for (i = 0; i < 4; i++) fputc((v >> (8 * i)) & 255, f); }
static void w64(FILE *f, uint64_t v) { int i; for (i = 0; i < 8; i++) fputc((int)((v >> (8 * i)) & 255), f); }

int main(int argc, char **argv) {
    FILE *f; int mult, ch, c, kind; double secs; uint32_t seed = 1;
    uint64_t nbits, nbytes, nblk, b, i;
    double fs, i1[2] = {0}, i2[2] = {0}, ph = 0;
    uint8_t *buf;
    if (argc < 6) { fprintf(stderr, "usage: mkdsf OUT.dsf 64|128|256 1|2 SECONDS tones|chirp|noise|quiet|random [seed]\n"); return 2; }
    mult = atoi(argv[2]); ch = atoi(argv[3]); secs = atof(argv[4]);
    kind = !strcmp(argv[5], "tones") ? 0 : !strcmp(argv[5], "chirp") ? 1 : !strcmp(argv[5], "noise") ? 2 : !strcmp(argv[5], "quiet") ? 3 : 4;
    if (argc > 6) seed = (uint32_t)atol(argv[6]);
    srand(seed);
    fs = 44100.0 * mult;
    nbits = (uint64_t)(secs * fs);
    nbytes = (nbits + 7) / 8;
    nblk = (nbytes + 4095) / 4096;
    buf = calloc((size_t)(nblk * 4096 * ch), 1);
    for (b = 0; b < nbits; b++) {
        double t = b / fs, x[2];
        for (c = 0; c < ch; c++) {
            double v;
            switch (kind) {
            case 0: v = 0.3 * sin(2 * M_PI * 440 * t + c) + 0.15 * sin(2 * M_PI * 3520 * t) + 0.05 * sin(2 * M_PI * 12000 * t * (c + 1)); break;
            case 1: ph += 2 * M_PI * (20 + 20000 * t / secs) / fs / ch; v = 0.45 * sin(ph); break;
            case 2: v = 0.4 * ((rand() / (double)RAND_MAX) - 0.5); break;
            case 3: v = 0.001 * sin(2 * M_PI * 1000 * t); break;
            default: v = 0; break;
            }
            x[c] = v;
        }
        for (c = 0; c < ch; c++) {
            int bit;
            if (kind == 4) bit = rand() & 1;
            else {
                double y = i2[c] >= 0 ? 1.0 : -1.0;
                bit = y > 0;
                i1[c] += x[c] - y;
                i2[c] += i1[c] - y;
            }
            {   uint64_t byte = b / 8, blk = byte / 4096, off = byte % 4096;
                if (bit) buf[(blk * ch + c) * 4096 + off] |= (uint8_t)(1u << (b & 7));   /* DSF: LSB first */
            }
        }
    }
    if (!(f = fopen(argv[1], "wb"))) return 1;
    fwrite("DSD ", 1, 4, f); w64(f, 28); w64(f, 28 + 52 + 12 + nblk * 4096 * ch); w64(f, 0);
    fwrite("fmt ", 1, 4, f); w64(f, 52); w32(f, 1); w32(f, 0); w32(f, ch == 1 ? 1 : 2); w32(f, (uint32_t)ch); w32(f, (uint32_t)fs);
    w32(f, 1); w64(f, nbits); w32(f, 4096); w32(f, 0);
    fwrite("data", 1, 4, f); w64(f, 12 + nblk * 4096 * ch);
    for (i = 0; i < nblk * 4096 * ch; i++) fputc(buf[i], f);
    fclose(f);
    return 0;
}
