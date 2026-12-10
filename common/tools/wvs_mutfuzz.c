// SPDX-License-Identifier: BSD-3-Clause
/* wvs_mutfuzz.c (BSD) -- a simple mutation fuzzer for the device's frame builder (wvs.c + the tiny decoder), under ASan/UBSan:
   wvs_mutfuzz SECONDS SEED file.wv ...: each round takes a seed file, applies 1-8 mutations (bit flips, random bytes, copied
   chunks, "interesting" 32-bit values, truncation, block-header fields), writes it to /dev/shm and builds the whole frame stream
   (PCM and native DSD). Build: gcc -O2 -fsanitize=address,undefined -fno-sanitize-recover=undefined
   -fno-sanitize=signed-integer-overflow,shift -Icommon/c common/tools/wvs_mutfuzz.c common/c/{wvs,unpack_cap,wputils_cap,bits,
   metadata,words,float,cap_none}.c -lm; run with ASAN_OPTIONS=detect_leaks=0. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>
#include "wvs.h"
#include "m2_proto.h"
static uint64_t rs; static uint32_t rnd(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (uint32_t)rs; }
static void rec(void *c, uint32_t i, uint32_t f, uint32_t crc, uint32_t n) {}
int main(int argc, char **argv) {
    int secs = atoi(argv[1]); rs = strtoull(argv[2], 0, 0) | 1;
    int nf = argc - 3; uint8_t **buf = malloc(nf * sizeof *buf); long *len = malloc(nf * sizeof *len);
    for (int i = 0; i < nf; i++) { FILE *f = fopen(argv[3 + i], "rb"); fseek(f, 0, 2); len[i] = ftell(f); rewind(f);
        buf[i] = malloc(len[i]); fread(buf[i], 1, len[i], f); fclose(f); }
    static uint8_t fr[8 + M2_MAXPL + 8]; uint8_t *m = malloc(1 << 22);
    char path[64]; snprintf(path, sizeof path, "/dev/shm/mfz_%d.wv", (int)(rs & 0xffff));
    long rounds = 0, opened = 0, streams = 0, frames = 0; time_t t0 = time(0);
    while (time(0) - t0 < secs) {
        int s = rnd() % nf; long n = len[s]; memcpy(m, buf[s], n);
        int k = 1 + rnd() % 8;
        while (k--) {
            long p = rnd() % n;
            switch (rnd() % 6) {
            case 0: m[p] ^= 1 << (rnd() % 8); break;
            case 1: m[p] = rnd(); break;
            case 2: { static const uint32_t iv[] = {0, 1, 0x7f, 0x80, 0xff, 0x7fff, 0x8000, 0xffff, 0x7fffffff, 0x80000000, 0xffffffff, 0x10000, 1024, 4096};
                      uint32_t v = iv[rnd() % 14]; if (p + 4 <= n) memcpy(m + p, &v, 4); break; }
            case 3: { long q = rnd() % n, l = 1 + rnd() % 64; if (p + l <= n && q + l <= n) memmove(m + p, m + q, l); break; }
            case 4: if (n > 64 && rnd() % 4 == 0) n = 32 + rnd() % (n - 32); break;
            case 5: { /* hit a block header field: blocks start at "wvpk" */ long q = p; while (q + 32 <= n && memcmp(m + q, "wvpk", 4)) q++;
                      if (q + 32 <= n) { int off = 4 + 4 * (rnd() % 7); m[q + off + rnd() % 4] = rnd(); } break; }
            }
        }
        FILE *f = fopen(path, "wb"); fwrite(m, 1, n, f); fclose(f);
        for (int dsd = 0; dsd < 2; dsd++) {
            wvs_opts_t o; wvs_default_opts(&o); o.fixed = 1; o.datamax = 1016; o.wvc = 0; o.dsd_native = dsd; o.silence = rnd() & 1;
            char msg[256];
            if (wvs_open(path, &o, rec, 0, msg, sizeof msg) == 0) {
                opened++; long c = 0; int r;
                while ((r = wvs_next(fr)) > 0) if (++c > 4000000) { fprintf(stderr, "runaway stream\n"); abort(); }
                streams += r == 0; frames += c;
            }
            wvs_close();
        }
        rounds++;
    }
    remove(path);
    printf("%ld rounds, %ld opened, %ld complete streams, %ld frames\n", rounds, opened, streams, frames);
    return 0;
}
