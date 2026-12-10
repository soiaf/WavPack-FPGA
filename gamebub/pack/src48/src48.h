// SPDX-License-Identifier: BSD-3-Clause
/* src48.h -- the Game Bub pack core's sample-rate converter to 48 kHz, as an integer model. BSD.
 * The RTL (gamebub/pack/rtl/gbpk_src48.v) computes exactly this; src48_test.c checks the quality and makes the RTL's vectors.
 *
 * Game Bub 1.1 takes a core's audio only as 16-bit samples at 48 kHz (AudioV0). The player (m5_core) plays each file at its own
 * rate, from its own audio clocks (45.158 / 49.153 MHz MMCMs); this converter takes those frames and makes 48 kHz ones:
 *   - band-limited interpolation (J. O. Smith's resampling method): a Kaiser-windowed sinc, NZ zero crossings each side,
 *     tabulated at NP points per crossing and interpolated linearly between them; stretched by rho = min(1, 48000 / fs_in) x RC
 *     so that, going down from 88.2 / 96 / 176.4 / 192 kHz, nothing above 48 kHz's band folds back (and going up from 44.1 kHz,
 *     the images stay out);
 *   - the output's time in input samples (p: 16.32 fixed point) advances by step per 48 kHz tick; step is the nominal
 *     fs_in / 48000 plus a slow correction from how far the newest input frame is ahead of p (target D): the player's clocks
 *     and the 48 kHz tick are from the same 50 MHz crystal but not in an exact ratio (the MMCMs: -2.5 and +11 ppm), so without it
 *     the buffer would slowly fill or empty. The correction's time constant is 2^KS ticks (11 s): a few ppm, inaudible.
 * Input: 24-bit samples (the player's 32-bit left-justified words >> 8). Output: 16-bit, rounded, saturated.
 */
#ifndef SRC48_H
#define SRC48_H
#include <stdint.h>

#ifndef S48_NZ
#define S48_NZ    16                  /* zero crossings each side */
#endif
#ifndef S48_NP
#define S48_NP    128                 /* table points per zero crossing */
#endif
#define S48_NH    (S48_NZ * S48_NP)   /* the table: 2048 x 18 bits, one block RAM (the point after the last is 0) */
#define S48_HB    16                  /* h(0) = 1 << S48_HB */
#ifndef S48_RC
#define S48_RC    0.92                /* the cutoff, relative to the lower of the two Nyquist frequencies */
#endif
#ifndef S48_BETA
#define S48_BETA  9.0                 /* the Kaiser window's beta */
#endif
#define S48_FB    18                  /* bits of p's fraction used for the filter position */
#define S48_BUF   256                 /* input frames held (a power of two) */
#define S48_D     128                 /* target distance from p to the input's end (frames; the filter reaches NZ / rho <= 70 each way) */
#define S48_DMIN  74                  /* outside [DMIN, DMAX]: start again (the input stopped, or a rate change) */
#define S48_DMAX  184
#define S48_KS    19                  /* correction: step += (distance - D) >> KS (in 2^-32 frames per tick) */

/* per input rate: the player's DUAL code (family 1 = 48 kHz: fs = 192000 / N, else 176400 / N) */
typedef struct {
    uint64_t step;                    /* fs_in / 48000, 8.32 fixed point */
    uint32_t rho_np;                  /* rho x NP, 16.16 (table points per input frame) */
    uint32_t gain;                    /* rho, 1.17 */
} s48_rate_t;

typedef struct {
    int32_t  h[S48_NH];
    s48_rate_t r;
    int32_t  xl[S48_BUF], xr[S48_BUF];
    uint16_t wcount;                  /* input frames written (mod 2^16) */
    uint64_t p;                       /* the output's time: 16.32 (mod 2^48) */
    int      run;                     /* 0: filling (the output is 0) */
    uint64_t step_now;                /* the step of the last tick (diagnostics) */
    uint32_t restarts;
} s48_t;

void    s48_table (int32_t *h);                                  /* the filter table (S48_NH entries) */
void    s48_rate (int fam48, int n, s48_rate_t *r);               /* the constants of one input rate */
void    s48_init (s48_t *s, int fam48, int n);                   /* (also a rate change: everything starts again) */
void    s48_push (s48_t *s, int32_t l, int32_t r);               /* one input frame (24-bit samples) */
void    s48_tick (s48_t *s, int16_t *l, int16_t *r);             /* one 48 kHz output frame */
#endif
