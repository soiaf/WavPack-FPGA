// SPDX-License-Identifier: BSD-3-Clause
/* pack_expect.c -- what the pack core must play. BSD.
 *   pack_expect [--trim START LEN] [--no-wvc] [--dsd-rate R] MANIFEST OUT.hex
 * MANIFEST: mkwvpak --manifest's lines "segment in_segment path". For every track t, the player's output from t to the end of
 * its segment (what a jump to t, or playing on from the segment's start when t is its first track, puts out): the frames and
 * the consumer CRC (m5_play's m_frames / m_crc: CRC-32 register, no final inversion, of the left-justified L, R words), from the
 * C reference decoder (common/c/wv_stream_gen.c), the tracks of a segment chained as the gapless player plays them.
 * OUT.hex: one line per track, "FRAMES CRC" in hex (for $readmemh: two words per track). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "wvgen.h"

int main (int argc, char **argv)
{
    double ts = 0, tl = 0; int wvc = 1; unsigned long dr = 44100; const char *man = NULL, *outp = NULL;
    for (int a = 1; a < argc; a++) {
        if (!strcmp (argv[a], "--trim") && a + 2 < argc) { ts = atof (argv[++a]); tl = atof (argv[++a]); }
        else if (!strcmp (argv[a], "--no-wvc")) wvc = 0;
        else if (!strcmp (argv[a], "--dsd-rate") && a + 1 < argc) dr = strtoul (argv[++a], NULL, 10);
        else if (!man) man = argv[a]; else outp = argv[a];
    }
    if (!man || !outp) { fprintf (stderr, "usage: pack_expect [--trim S L] [--no-wvc] [--dsd-rate R] MANIFEST OUT.hex\n"); return 2; }
    FILE *f = fopen (man, "r"); if (!f) { perror (man); return 1; }
    int n = 0, cap = 0, *seg = NULL; char **path = NULL; char line[4200];
    while (fgets (line, sizeof line, f)) {
        int s, k, o = 0; if (sscanf (line, "%d %d %n", &s, &k, &o) < 2 || !o) continue;
        line[strcspn (line, "\r\n")] = 0;
        if (n == cap) { cap = cap ? 2 * cap : 64; seg = realloc (seg, sizeof *seg * (size_t)cap); path = realloc (path, sizeof *path * (size_t)cap); }
        seg[n] = s; path[n] = strdup (line + o); n++;
    }
    fclose (f);
    wvgen_set_wvc (wvc); wvgen_set_dsd ((uint32_t)dr, 0); wvgen_set_trim (ts, tl);
    FILE *o = fopen (outp, "w"); if (!o) { perror (outp); return 1; }
    for (int t = 0; t < n; t++) {
        uint32_t cd = 0xFFFFFFFFu, cc = 0xFFFFFFFFu; long frames = 0;
        for (int k = t; k < n && seg[k] == seg[t]; k++) {
            wvgen_result_t r; memset (&r, 0, sizeof r);
            wvgen_set_crc_seed (cd, cc);
            if (wvgen_file2 (path[k], 512, 1, 0, &r)) { fprintf (stderr, "%s: %s\n", path[k], r.msg); return 1; }
            cd = r.crc_data; cc = r.crc_consumer; frames += r.frames;
        }
        fprintf (o, "%08lx %08x\n", (unsigned long)frames, cc);
        printf ("track %d (segment %d): %ld frames, consumer CRC %08x\n", t + 1, seg[t], frames, cc);
    }
    fclose (o);
    return 0;
}
