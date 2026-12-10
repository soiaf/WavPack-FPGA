// SPDX-License-Identifier: BSD-3-Clause
/* player_ref_test.c -- m5_player.c with DATA_REF frames against a mock FPGA whose decoder consumes slowly: no
 * DATA frame goes out, the number of references not yet consumed never exceeds REF_MAX (120: the FPGA's queue holds 128), and
 * the track plays to the end. Fragments of 2 sectors (many references). BSD.
 *   cc -O2 -Icommon/c -o player_ref_test common/tools/player_ref_test.c common/c/m5_player.c common/c/wvs.c common/c/unpack_cap.c
 *      common/c/wputils_cap.c common/c/bits.c common/c/metadata.c common/c/words.c common/c/float.c common/c/cap_none.c -lm
 *   ./player_ref_test testfiles/dsd256_tones.wv      (a file with more than 120 references) */
#include <stdio.h>
#include <string.h>
#include "m2_proto.h"
#include "m5_player.h"
static int map (void *c, int file, long off, uint32_t *lba, uint32_t *skip, long *run) {
    (void)c; (void)file; *lba = 1000 + (uint32_t)(off / 512); *skip = (uint32_t)(off % 512);
    *run = 1024 - off % 1024;            /* fragments of 2 sectors: many references */
    return 0;
}
static void status (uint32_t cons, uint32_t descs, uint8_t flags, uint32_t now) {
    uint8_t pl[96], f[120]; int n; memset (pl, 0, sizeof pl);
    m2_put32 (pl + 3, cons); m2_put32 (pl + 7, descs); pl[56] = flags; m2_put32 (pl + 72, 0x5FF);
    n = m2_frame_encode (f, M2_T_STATUS, 0, pl, 96); m5p_rx (f, n, now);
}
int main (int argc, char **argv) {
    wvs_opts_t o; uint8_t out[65536]; m5p_status_t st; uint32_t now = 0, sent = 0, cons = 0, blocks = 0, refs = 0, maxout = 0;
    uint32_t ends[100000]; int ne = 0, i, rounds = 0;
    wvs_default_opts (&o); o.refs = 1; wvs_set_mapper (map, NULL);
    if (m5p_start (argv[1], &o, 0)) { m5p_get (&st); printf ("start: %s\n", st.msg); return 1; }
    m5p_tx (out, sizeof out, now); status (0, 0, 0, now);         /* the RESET, confirmed */
    for (;;) {
        int n = m5p_tx (out, sizeof out, ++now), p = 0;
        while (p + 8 <= n) {
            uint8_t t = out[p + 1]; int len = out[p + 4] | (out[p + 5] << 8);
            if (t == M2_T_DREF) { sent += m2_get32 (out + p + 6 + 7); ends[ne++] = sent; refs++; }
            if (t == M2_T_DATA) { printf ("DATA frame in reference mode\n"); return 1; }
            if (t == M2_T_BLOCK) blocks++;
            p += 8 + len;
        }
        { uint32_t o2 = 0; for (i = 0; i < ne; i++) if (ends[i] > cons) o2++; if (o2 > maxout) maxout = o2; }
        /* the decoder lags: it consumes slowly, so the reference limit must hold the sender back */
        if (cons < sent) cons += (sent - cons) > 3000 ? 3000 : (sent - cons);
        m5p_get (&st);
        status (cons, blocks, (st.state == M5P_PLAYING && cons == sent && n == 0 && rounds > 10) ? 0x90 : 0, now);
        m5p_get (&st);
        if (st.state == M5P_DONE || st.state == M5P_ERROR) break;
        if (++rounds > 1000000) { printf ("no end\n"); return 1; }
    }
    printf ("%s: state %d (%s), %u references, %u bytes, %u blocks, at most %u references outstanding (limit 120)\n", argv[1], st.state, st.msg, refs, sent, blocks, maxout);
    return (st.state == M5P_DONE && maxout <= 120) ? 0 : 1;
}
