// SPDX-License-Identifier: BSD-3-Clause
/* rt.c -- what the compiler may call on RV32I (no multiply or divide instructions) and for block copies. BSD. */
#include <stdint.h>
#include <stddef.h>
unsigned int __mulsi3 (unsigned int a, unsigned int b) { unsigned int r = 0; while (b) { if (b & 1) r += a; a <<= 1; b >>= 1; } return r; }
static unsigned int udivmod (unsigned int n, unsigned int d, unsigned int *rem)
{
    unsigned int q = 0, r = 0;
    if (d == 0) { if (rem) *rem = n; return 0xFFFFFFFFu; }
    for (int i = 31; i >= 0; i--) { r = (r << 1) | ((n >> i) & 1u); if (r >= d) { r -= d; q |= 1u << i; } }
    if (rem) *rem = r;
    return q;
}
unsigned int __udivsi3 (unsigned int n, unsigned int d) { return udivmod (n, d, 0); }
unsigned int __umodsi3 (unsigned int n, unsigned int d) { unsigned int r; udivmod (n, d, &r); return r; }
int __divsi3 (int n, int d) { int s = (n < 0) ^ (d < 0); unsigned int q = udivmod (n < 0 ? -(unsigned)n : (unsigned)n, d < 0 ? -(unsigned)d : (unsigned)d, 0); return s ? -(int)q : (int)q; }
int __modsi3 (int n, int d) { unsigned int r; udivmod (n < 0 ? -(unsigned)n : (unsigned)n, d < 0 ? -(unsigned)d : (unsigned)d, &r); return n < 0 ? -(int)r : (int)r; }
void *memcpy (void *d, const void *s, size_t n) { uint8_t *a = d; const uint8_t *b = s; while (n--) *a++ = *b++; return d; }
void *memset (void *d, int c, size_t n) { uint8_t *a = d; while (n--) *a++ = (uint8_t)c; return d; }
