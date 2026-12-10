// SPDX-License-Identifier: BSD-3-Clause
/* src48_test.c -- the converter's model (src48.c): quality at each input rate, clock drift, and the RTL's test vectors
 *. BSD.
 *   src48_test            quality and drift checks (prints PASS / FAIL)
 *   src48_test --vec F    also writes F: the events for gbpk_src48_tb.v (pushes, ticks and the expected outputs)
 *   src48_test --rom F    writes the filter table as $readmemh hex
 *   src48_test --check F  replays the pack core's converter events (gbpk_tb.v +slog=F: R / T / P / O lines) through the model:
 *                         every output must be the model's */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "src48.h"

static s48_t S;
static int fails;
typedef struct { int fam, n; } rate_t;
static double fs_of (int fam, int n) { return (fam ? 192000.0 : 176400.0) / n; }

/* run: input tone(s) at fs_in (ppm: the input clock's error), out_n output frames; returns the outputs in o[] */
static void run_tone (int fam, int n, double ppm, const double *f, const double *a, int nt, int out_n, int16_t *o, int *restarts)
{
    double fs = fs_of (fam, n) * (1 + ppm * 1e-6), tin = 0, tout = 0; long k = 0;
    s48_init (&S, fam, n); S.restarts = 0;
    for (int m = 0; m < out_n;) {
        if (tin <= tout) {
            double v = 0; for (int j = 0; j < nt; j++) v += a[j] * sin (2 * M_PI * f[j] * k / fs);
            int32_t x = (int32_t)lrint (v * 8388607.0);
            s48_push (&S, x, -x); k++; tin = k / fs;
        } else {
            int16_t l, r; s48_tick (&S, &l, &r); o[m++] = l;
            if (abs (r + l) > 1) { if (fails < 5) printf ("  L / R not mirrored: %d %d\n", l, r); fails++; }
            tout = m / 48000.0;
        }
    }
    *restarts = (int)S.restarts;
}
/* SNR of o[from..to) against a tone at f (least-squares fit of a sine and a cosine and DC); the fitted amplitude in *amp */
/* the correction moves the output's frequency by parts per million while it settles; the fit's frequency is searched for
   (within +-20 ppm) so that this is not counted as noise */
static double snr1 (const int16_t *o, int from, int to, double f, double *amp);
static double snr (const int16_t *o, int from, int to, double f, double *amp)
{
    double best = -1e9, lo = f * (1 - 20e-6), hi = f * (1 + 20e-6), a;
    for (int it = 0; it < 40; it++) {          /* golden-section search */
        double m1 = lo + (hi - lo) * 0.382, m2 = lo + (hi - lo) * 0.618;
        if (snr1 (o, from, to, m1, &a) > snr1 (o, from, to, m2, &a)) hi = m2; else lo = m1;
    }
    best = snr1 (o, from, to, (lo + hi) / 2, amp);
    return best;
}
static double snr1 (const int16_t *o, int from, int to, double f, double *amp)
{
    double ss = 0, sc = 0, cc = 0, ys = 0, yc = 0, n = to - from;
    for (int i = from; i < to; i++) { double s = sin (2 * M_PI * f * i / 48000), c = cos (2 * M_PI * f * i / 48000); ss += s * s; cc += c * c; sc += s * c; ys += o[i] * s; yc += o[i] * c; }
    double det = ss * cc - sc * sc, A = (ys * cc - yc * sc) / det, B = (yc * ss - ys * sc) / det, e = 0, p = 0;
    for (int i = from; i < to; i++) { double y = A * sin (2 * M_PI * f * i / 48000) + B * cos (2 * M_PI * f * i / 48000); e += (o[i] - y) * (o[i] - y); p += y * y; }
    (void)n; *amp = sqrt (A * A + B * B);
    return 10 * log10 (p / (e + 1e-9));
}
static double rms (const int16_t *o, int from, int to) { double s = 0; for (int i = from; i < to; i++) s += (double)o[i] * o[i]; return sqrt (s / (to - from)); }

int main (int argc, char **argv)
{
    const char *vec = NULL, *rom = NULL, *chk = NULL;
    for (int a = 1; a + 1 < argc; a++) { if (!strcmp (argv[a], "--vec")) vec = argv[++a]; else if (!strcmp (argv[a], "--rom")) rom = argv[++a];
                                         else if (!strcmp (argv[a], "--check")) chk = argv[++a]; }
    if (chk) {
        FILE *f = fopen (chk, "r"); char c; unsigned a, b; long nt = 0, no = 0, nz = 0, bad = 0; int16_t el = 0, er = 0; int pend = 0;
        if (!f) { perror (chk); return 1; }
        s48_init (&S, 1, 4);                       /* the player's idle rate */
        while (fscanf (f, " %c %x %x", &c, &a, &b) == 3) {
            if (c == 'R') s48_init (&S, (int)(a != 0), (int)b);
            else if (c == 'P') s48_push (&S, (int32_t)(a << 8) >> 8, (int32_t)(b << 8) >> 8);
            else if (c == 'T') { s48_tick (&S, &el, &er); pend = 1; nt++; }
            else if (c == 'O') {
                if (!pend || (uint16_t)el != a || (uint16_t)er != b) { if (bad++ < 5) printf ("  output %ld: RTL %04x %04x, model %04x %04x\n", no, a, b, (uint16_t)el, (uint16_t)er); }
                if (a || b) nz++;
                pend = 0; no++;
            }
        }
        fclose (f);
        printf ("%s: %ld ticks, %ld outputs (%ld not silent), %ld differ from the model, %u restarts: %s\n", chk, nt, no, nz, bad, S.restarts,
                bad || !no || nt - no > 1 ? "FAIL" : "PASS");      /* (the simulation may stop during the last tick) */
        return bad || !no || nt - no > 1;
    }
    if (rom) {
        int32_t h[S48_NH]; s48_table (h); FILE *f = fopen (rom, "w");
        for (int j = 0; j < S48_NH; j++) fprintf (f, "%05x\n", (unsigned)h[j] & 0x3FFFF);
        fclose (f);
        printf ("rate constants (family, N: step, rho_np, gain):\n");
        for (int fam = 0; fam < 2; fam++) for (int n = 1; n <= 32; n++) {
            s48_rate_t r; s48_rate (fam, n, &r);
            double fs = fs_of (fam, n); if (fs < 6000) continue;
            printf ("  %d %2d (%6.0f Hz): %010llx %06x %05x\n", fam, n, fs, (unsigned long long)r.step, r.rho_np, r.gain);
        }
    }
    static int16_t o[48000 * 2];
    const rate_t rates[] = { {0, 4}, {0, 2}, {0, 1}, {1, 4}, {1, 2}, {1, 1}, {0, 8}, {1, 6}, {1, 3} };
    printf ("tones at 0.5 of full scale, 1 s each: SNR of the 48 kHz output (target > 80 dB), amplitude (16384 expected)\n");
    for (unsigned q = 0; q < sizeof rates / sizeof rates[0]; q++) {
        double fs = fs_of (rates[q].fam, rates[q].n);
        double tones[] = { 1000, 10000, 19000 };
        printf ("  %6.0f Hz:", fs);
        for (int t = 0; t < 3; t++) {
            double f = tones[t], a = 0.5, amp; int rs;
            if (f > fs * 0.42) continue;
            run_tone (rates[q].fam, rates[q].n, 0, &f, &a, 1, 48000, o, &rs);
            /* the worst of 0.1 s windows (the correction settles over seconds: a slow drift of a part per million is not noise) */
            double s = 1e9, am;
            for (int w = 9600; w + 4800 <= 48000; w += 4800) { double v = snr (o, w, w + 4800, f, &am); if (v < s) { s = v; amp = am; } }
            printf ("  %5.0f Hz %5.1f dB (%5.0f)", f, s, amp);
            /* passband: within 0.1 dB to 19 kHz (the cutoff is 0.92 of the lower Nyquist) */
            if (s < 80 || rs || fabs (20 * log10 (amp / 16383.5)) > (f > 18000 ? 0.5 : 0.1)) { printf (" FAIL"); fails++; }
        }
        /* above 48 kHz's band (input rates over 48 kHz): must not fold back */
        if (fs > 48000) {
            double f = fs > 100000 ? 50000 : 30000, a = 0.5, amp; int rs;
            run_tone (rates[q].fam, rates[q].n, 0, &f, &a, 1, 48000, o, &rs);
            double r = 20 * log10 (rms (o, 4800, 48000) / (16384 / sqrt (2.0)) + 1e-12);
            printf ("  %5.0f Hz: %6.1f dB", f, r);
            if (r > -70) { printf (" FAIL"); fails++; }
        }
        printf ("\n");
    }
    /* drift: the input clock 25 ppm fast / slow for 60 s: no restart, the distance stays in its window, the tone stays clean */
    printf ("clock drift (60 s, 44.1 kHz in, 1 kHz tone):\n");
    static int16_t lo[48000 * 60];
    for (int s = -1; s <= 1; s += 2) {
        double f = 1000, a = 0.5, amp; int rs;
        run_tone (0, 4, 25.0 * s, &f, &a, 1, 48000 * 60, lo, &rs);
        int64_t d = (int64_t)(((((uint64_t)S.wcount << 32) - S.p) & ((1ull << 48) - 1)) << 16) >> 16;
        double sn = snr (lo, 48000 * 59, 48000 * 60, f, &amp);
        printf ("  %+d ppm: restarts %d, distance at the end %.2f frames (target %d), step %.7f (nominal %.7f), last second SNR %.1f dB\n",
                25 * s, rs, d / 4294967296.0, S48_D, S.step_now / 4294967296.0, S.r.step / 4294967296.0, sn);
        if (rs || sn < 80) { printf ("  FAIL\n"); fails++; }
    }
    if (vec) {
        /* events: 'P l r' push, 'T l r' tick with the expected output, 'R fam n' rate change; 44.1 kHz then 96 kHz then 44.1
           again, music-like content (three tones and noise), the input +300 ppm so the correction moves */
        FILE *f = fopen (vec, "w"); unsigned long seed = 12345; int ev = 0;
        const rate_t seq[] = { {0, 4}, {1, 2}, {0, 1} };
        for (int q = 0; q < 3; q++) {
            double fs = fs_of (seq[q].fam, seq[q].n) * (1 + 300e-6), tin = 0, tout = 0; long k = 0;
            s48_init (&S, seq[q].fam, seq[q].n);
            fprintf (f, "R %d %d\n", seq[q].fam, seq[q].n); ev++;
            for (int m = 0; m < 3000;) {
                if (tin <= tout) {
                    seed = seed * 1103515245u + 12345u;
                    double v = 0.3 * sin (2 * M_PI * 440 * k / fs) + 0.2 * sin (2 * M_PI * 5000 * k / fs) + 0.3 * sin (2 * M_PI * 17000 * k / fs)
                             + 0.25 * (((seed >> 8) & 0xFFFF) / 32768.0 - 1.0);
                    if (v > 1.0) v = 1.0; if (v < -1.0) v = -1.0;          /* (24-bit samples, as the player's) */
                    int32_t l = (int32_t)lrint (v * 8388607.0), r = (int32_t)lrint (-0.7 * v * 8388607.0);
                    s48_push (&S, l, r); fprintf (f, "P %06x %06x\n", (unsigned)l & 0xFFFFFF, (unsigned)r & 0xFFFFFF); ev++;
                    k++; tin = k / fs;
                } else {
                    int16_t l, r; s48_tick (&S, &l, &r); fprintf (f, "T %04x %04x\n", (unsigned)l & 0xFFFF, (unsigned)r & 0xFFFF); ev++;
                    m++; tout = m / 48000.0;
                }
            }
        }
        fclose (f);
        printf ("%s: %d events\n", vec, ev);
    }
    printf (fails ? "FAIL (%d)\n" : "PASS\n", fails);
    return fails != 0;
}
