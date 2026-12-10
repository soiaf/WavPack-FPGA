// SPDX-License-Identifier: BSD-3-Clause
/* wp1check.c -- decodes a DSD .wv with the real libwavpack (5.9.0), ONE frame per WavpackUnpackSamples call, and writes
 * interleaved L/R bytes (mono duplicated): the ground truth for dsd_ref.c (compare with dsd_check FILE --native OUT).
 *   cc -O2 -I WavPack/include -o wp1check wp1check.c WavPack/build/libwavpack.a -lm     (github.com/dbry/WavPack, tag 5.9.0)
 * corrupt_dsd.py SRC DST SEED N damages N DSD payloads of a .wv (headers kept) for that comparison. */
#include <stdio.h>
#include <stdlib.h>
#include "wavpack.h"
int main(int argc, char **argv) {
    char err[80]; int32_t buf[16]; FILE *o; long n = 0; int nch;
    WavpackContext *wpc = WavpackOpenFileInput(argv[1], err, OPEN_DSD_NATIVE | OPEN_NO_CHECKSUM | OPEN_2CH_MAX, 0);
    if (!wpc) { fprintf(stderr, "%s\n", err); return 1; }
    nch = WavpackGetReducedChannels(wpc);
    o = fopen(argv[2], "wb");
    while (WavpackUnpackSamples(wpc, buf, 1) == 1) {
        int l = buf[0] & 255, r = (nch > 1 ? buf[1] : buf[0]) & 255;
        fputc(l, o); fputc(r, o); n++;
    }
    fclose(o);
    fprintf(stderr, "%s: %ld frames, %d crc errors\n", argv[1], n, WavpackGetNumErrors(wpc));
    return 0;
}
