// SPDX-License-Identifier: BSD-3-Clause
/* decorr_stage_vec.c -- random test vectors for the term pipeline's universal stage (common/rtl/core/decorr_stage.v), from
   wvdec.c's decorrelation (the RTL-faithful C model).

   cc -O2 -o decorr_stage_vec decorr_stage_vec.c && ./decorr_stage_vec SEED CASES > vec.hex

   Each case: a chain of 16 stages, num_terms of them carrying a term, run frame by frame (frame-major: each term on one frame
   at a time, so the weights are cut to 16 bits after every frame, as the RTL's 16-bit weight registers do). Words (hex, one per
   line): nt mono cross F | 16 x 20 config words | F x 4 inputs (a b ca cb) | F x 4 outputs | 16 x 18 end states (fields 2..19);
   the list ends with ffffffff. Value ranges keep the clipped weights inside 16 bits; the plain terms also get full 32-bit values (wvdec.c's
   CROSS_DECORR product is exact, as the RTL's). */
#define main wvdec_main
#include "../wvdec/wvdec.c"
#undef main

static uint64_t rs;
static uint32_t rnd32 (void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (uint32_t)(rs >> 11); }
static int32_t rr (int32_t lo, int32_t hi) { return lo + (int32_t)(rnd32 () % (uint32_t)(hi - lo + 1)); }
static int32_t rval (int wide) {
    switch (rnd32 () % 6) {
    case 0: return 0;
    case 1: return rr (-40, 40);
    case 2: return rr (-40000, 40000);
    case 3: return rr (-8388608, 8388607);
    case 4: return wide ? (int32_t)rnd32 () : rr (-(1 << 29), 1 << 29);
    default: return rr (-1000000, 1000000);
    }
}

int main (int argc, char **argv) {
    int cases = argc > 2 ? atoi (argv[2]) : 200, c;
    rs = 0x9E3779B97F4A7C15ull ^ (uint64_t)(argc > 1 ? atoll (argv[1]) : 1) * 0x2545F4914F6CDD1Dull;
    for (c = 0; c < cases; c++) {
        static const int terms[] = { 17, 18, 1, 2, 3, 4, 5, 6, 7, 8, -1, -2, -3 };
        int mono = rnd32 () % 4 == 0, cross = !mono && rnd32 () % 2, nt = rnd32 () % 17, F = rr (1, 40), wide = !cross && rnd32 () % 3 == 0;
        int s, f, i;
        DecorrPass dp[16];
        int32_t in[40][4], out[40][4];
        if (c % 7 == 0) nt = 16;
        for (s = 0; s < 16; s++) {
            DecorrPass *d = &dp[s];
            memset (d, 0, sizeof *d);
            d->term = (rnd32 () % 20 == 0) ? rr (-6, 20) : terms[rnd32 () % 13];
            if (mono && d->term < 0 && rnd32 () % 4) d->term = terms[rnd32 () % 10];
            d->delta = (rnd32 () % 8 == 0) ? rr (0, 300) : rr (0, 8);
            d->weight_A = (d->term < 0) ? rr (-1024, 1024) : (rnd32 () % 8 == 0 ? rr (-32768, 32767) : rr (-1200, 1200));
            d->weight_B = (d->term < 0) ? rr (-1024, 1024) : (rnd32 () % 8 == 0 ? rr (-32768, 32767) : rr (-1200, 1200));
            for (i = 0; i < 8; i++) { d->samples_A[i] = rval (wide); d->samples_B[i] = mono ? 0 : rval (wide); }
            if (wide && d->term < 0) d->delta = rr (0, 8);
        }
        for (f = 0; f < F; f++) {
            in[f][0] = rval (wide); in[f][1] = mono ? 0 : rval (wide);
            in[f][2] = cross ? rr (-3000, 3000) : (int32_t)rnd32 (); in[f][3] = cross ? rr (-3000, 3000) : (int32_t)rnd32 ();
            if (cross && rnd32 () % 4 == 0) { in[f][2] = rr (-(1 << 20), 1 << 20); in[f][3] = rr (-(1 << 20), 1 << 20); }
        }
        printf ("%08x\n%08x\n%08x\n%08x\n", nt, mono, cross, F);
        for (s = 0; s < 16; s++) {
            DecorrPass *d = &dp[s];
            printf ("%08x\n%08x\n%08x\n%08x\n", (uint32_t)d->term & 63, (uint32_t)d->delta & 0xffff, (uint32_t)d->weight_A, (uint32_t)d->weight_B);
            for (i = 0; i < 8; i++) printf ("%08x\n", (uint32_t)d->samples_A[i]);
            for (i = 0; i < 8; i++) printf ("%08x\n", (uint32_t)d->samples_B[i]);
        }
        for (f = 0; f < F; f++) for (i = 0; i < 4; i++) printf ("%08x\n", (uint32_t)in[f][i]);
        for (f = 0; f < F; f++) {
            int32_t b[2] = { in[f][0], in[f][1] }, d[2] = { in[f][2], in[f][3] };
            for (s = 0; s < nt; s++) {
                DecorrPass *p = &dp[s];
                /* the RTL's 6-bit term field: a term outside -32..31 never reaches it; 16-bit delta */
                if (mono) decorr_mono (p, b, 1);
                else if (cross && (p->term == -1 || p->term == -2)) decorr_stereo_x (p, b, d, 1);
                else decorr_stereo (p, b, 1);
                p->weight_A = (int16_t)p->weight_A; p->weight_B = (int16_t)p->weight_B;
            }
            out[f][0] = b[0]; out[f][1] = b[1]; out[f][2] = d[0]; out[f][3] = d[1];
        }
        for (f = 0; f < F; f++) for (i = 0; i < 4; i++) printf ("%08x\n", (uint32_t)out[f][i]);
        for (s = 0; s < 16; s++) {
            DecorrPass *d = &dp[s];
            printf ("%08x\n%08x\n", (uint32_t)(int32_t)(int16_t)d->weight_A, (uint32_t)(int32_t)(int16_t)d->weight_B);
            for (i = 0; i < 8; i++) printf ("%08x\n", (uint32_t)d->samples_A[i]);
            for (i = 0; i < 8; i++) printf ("%08x\n", (uint32_t)d->samples_B[i]);
        }
    }
    printf ("ffffffff\n");
    return 0;
}
