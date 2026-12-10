// SPDX-License-Identifier: BSD-3-Clause
/* src48.c -- the converter's integer model (src48.h). BSD. */
#include <math.h>
#include <string.h>
#include "src48.h"

static double bessel_i0 (double x)
{
    double s = 1, t = 1;
    for (int k = 1; k < 60; k++) { t *= (x / (2 * k)) * (x / (2 * k)); s += t; if (t < 1e-20 * s) break; }
    return s;
}
void s48_table (int32_t *h)
{
    double i0b = bessel_i0 (S48_BETA);
    for (int j = 0; j < S48_NH; j++) {
        double x = (double)j / S48_NP, v;
        double w = x / S48_NZ;
        v = (j == 0 ? 1.0 : sin (M_PI * x) / (M_PI * x)) * bessel_i0 (S48_BETA * sqrt (1 - w * w)) / i0b;
        h[j] = (int32_t)lrint (v * (1 << S48_HB));
    }
}
void s48_rate (int fam48, int n, s48_rate_t *r)
{
    double fs = (fam48 ? 192000.0 : 176400.0) / n;
    double rho = (fs > 48000.0 ? 48000.0 / fs : 1.0) * S48_RC;
    r->step = (uint64_t)llrint (fs / 48000.0 * 4294967296.0);
    r->rho_np = (uint32_t)lrint (rho * S48_NP * 65536.0);
    r->gain = (uint32_t)lrint (rho * 131072.0);
}
void s48_init (s48_t *s, int fam48, int n)
{
    s48_table (s->h);
    s48_rate (fam48, n, &s->r);
    memset (s->xl, 0, sizeof s->xl); memset (s->xr, 0, sizeof s->xr);
    s->wcount = 0; s->p = 0; s->run = 0; s->step_now = s->r.step;
}
void s48_push (s48_t *s, int32_t l, int32_t r)
{
    s->xl[s->wcount % S48_BUF] = l; s->xr[s->wcount % S48_BUF] = r; s->wcount++;
}
static int64_t sat (int64_t v, int64_t lo, int64_t hi) { return v < lo ? lo : v > hi ? hi : v; }
#define M48 ((1ull << 48) - 1)
void s48_tick (s48_t *s, int16_t *ol, int16_t *orr)
{
    *ol = *orr = 0;
    if (!s->run) {
        /* filling: start once D frames are in, with p D frames behind the newest */
        if (s->wcount >= S48_D) { s->run = 1; s->p = ((uint64_t)(uint16_t)(s->wcount - S48_D) << 32) & M48; }
        return;
    }
    /* distance from p to the input's end (16.32, signed) */
    int64_t d = (int64_t)(((((uint64_t)s->wcount << 32) - s->p) & M48) << 16) >> 16;
    if (d < ((int64_t)S48_DMIN << 32) || d > ((int64_t)S48_DMAX << 32)) {   /* lost: start again (the buffer is cleared) */
        memset (s->xl, 0, sizeof s->xl); memset (s->xr, 0, sizeof s->xr);
        s->wcount = 0; s->run = 0; s->restarts++;
        return;
    }
    uint32_t n = (uint32_t)(s->p >> 32) & 0xFFFF;
    uint32_t fr = (uint32_t)(s->p >> (32 - S48_FB)) & ((1u << S48_FB) - 1);
    int64_t al = 0, ar = 0;
    const int64_t lim = (int64_t)S48_NZ * S48_NP << 16;
    for (int wing = 0; wing < 2; wing++) {
        /* left wing: x[n - i], i = 0.. at (i + frac) rho NP; right wing: x[n + i], i = 1.. at (i - frac) rho NP */
        uint64_t f0 = wing == 0 ? fr : (1u << S48_FB) - fr;
        int64_t pos = (int64_t)((f0 * s->r.rho_np) >> S48_FB);
        for (uint32_t i = (uint32_t)wing; pos < lim; i++, pos += s->r.rho_np) {
            int32_t idx = (int32_t)(pos >> 16), f = (int32_t)((pos >> 6) & 1023);
            int32_t h1 = idx + 1 < S48_NH ? s->h[idx + 1] : 0;
            int32_t h = s->h[idx] + (int32_t)(((int64_t)(h1 - s->h[idx]) * f) >> 10);
            uint32_t k = (wing == 0 ? n - i : n + i) % S48_BUF;
            al += (int64_t)s->xl[k] * h; ar += (int64_t)s->xr[k] * h;
        }
    }
    /* scale by rho, to 16 bits */
    int64_t yl = ((al >> S48_HB) * (int64_t)s->r.gain) >> 17, yr = ((ar >> S48_HB) * (int64_t)s->r.gain) >> 17;
    *ol = (int16_t)sat ((yl + 128) >> 8, -32768, 32767); *orr = (int16_t)sat ((yr + 128) >> 8, -32768, 32767);
    /* advance, with the correction */
    int64_t step = (int64_t)s->r.step + ((d - ((int64_t)S48_D << 32)) >> S48_KS);
    s->step_now = (uint64_t)step;
    s->p = (s->p + (uint64_t)step) & M48;
}
