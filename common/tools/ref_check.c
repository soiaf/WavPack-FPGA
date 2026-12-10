// SPDX-License-Identifier: BSD-3-Clause
/* ref_check.c -- checks the stream builder's reference mode (wvs opts.refs, DATA_REF frames instead of DATA /
 * DATA2, for the Tang's card reader) against its normal mode, and writes the test files for the RTL simulation. BSD.
 *
 *   ref_check FILE.wv [--wvc] [--chunk N] [--dsd-native] [--len-s S] [--frag S] [--gap S] [--sread] [--out PREFIX]
 *
 * A disk image is made with the .wv (and the .wvc, --wvc) laid out in fragments of S sectors (--frag, default 7: an odd size
 * so references often start and end inside sectors and are cut at fragment ends) with --gap sectors of filler between them
 * (default 3), from sector 100 on. The stream is built twice with the same options: normally, and with references through a
 * mapper over that layout. The check:
 *   * the frames other than DATA / DATA2 / DATA_REF are the same, in the same order, with the same payloads;
 *   * the DATA bytes in order equal the bytes the references name in the image, read in order (and the same for DATA2);
 *   * every reference stays inside one fragment and skips less than a sector.
 * --out PREFIX writes PREFIX.ref.stream.hex (the reference stream, one byte per line, as the RTL testbenches read streams),
 * PREFIX.disk.hex (the image, one byte per line) and PREFIX.norm.stream.hex (the normal stream), and prints their sizes.
 * --sread: the reference stream also gets two SECTOR_READ frames (as the BL616's file system sends them between the stream's
 * frames): 3 sectors at the .wv's start after the START, 2 more after the fifth reference; "sectors=N" is printed (the SECTOR
 * frames the FPGA must answer with).
 * Exit status 0 = the same.  Build: cc -O2 -Icommon/c -o ref_check common/tools/ref_check.c common/c/wvs.c common/c/unpack_cap.c
 *   common/c/wputils_cap.c common/c/bits.c common/c/metadata.c common/c/words.c common/c/float.c common/c/cap_none.c -lm
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "m2_proto.h"
#include "wvs.h"

#define BASE_LBA 100L
static long FRAG = 7, GAP = 3;
typedef struct { uint8_t *b; long n; long start_lba; } file_t;
static file_t F[2];
static uint8_t *disk; static long disk_n;

static long frag_bytes (void) { return FRAG * 512L; }
static long file_lba (int k, long off) {                 /* the sector of byte off of file k */
    long frag = off / frag_bytes ();
    return F[k].start_lba + frag * (FRAG + GAP) + (off % frag_bytes ()) / 512;
}
static int map (void *ctx, int file, long off, uint32_t *lba, uint32_t *skip, long *run) {
    (void)ctx;
    if (file < 0 || file > 1 || !F[file].b || off < 0 || off >= F[file].n) return -1;
    *lba = (uint32_t)file_lba (file, off); *skip = (uint32_t)(off % 512);
    *run = frag_bytes () - off % frag_bytes ();
    if (*run > F[file].n - off) *run = F[file].n - off;
    return 0;
}
static int load (const char *path, file_t *f) {
    FILE *fp = fopen (path, "rb"); if (!fp) return -1;
    fseek (fp, 0, SEEK_END); f->n = ftell (fp); fseek (fp, 0, SEEK_SET);
    f->b = (uint8_t *)malloc ((size_t)f->n + 1);
    if (fread (f->b, 1, (size_t)f->n, fp) != (size_t)f->n) { fclose (fp); return -1; }
    fclose (fp); return 0;
}
static long sectors_for (long n) { long fr = (n + frag_bytes () - 1) / frag_bytes (); return fr * (FRAG + GAP); }

typedef struct { uint8_t *b; long n, cap; } buf_t;
static void put (buf_t *x, const uint8_t *p, long n) {
    if (x->n + n > x->cap) { x->cap = (x->n + n) * 2 + 4096; x->b = (uint8_t *)realloc (x->b, (size_t)x->cap); }
    memcpy (x->b + x->n, p, (size_t)n); x->n += n;
}
static void hexout (const char *name, const uint8_t *b, long n) {
    FILE *o = fopen (name, "w"); long i;
    if (!o) { fprintf (stderr, "cannot write %s\n", name); exit (2); }
    for (i = 0; i < n; i++) fprintf (o, "%02x\n", b[i]);
    fclose (o);
}

int main (int argc, char **argv) {
    const char *path = NULL, *out = NULL; wvs_opts_t o; int i, pass, errors = 0, sread = 0, nsec = 0;
    buf_t other[2] = { { 0 } }, data[2][2] = { { { 0 } } }, strm[2] = { { 0 } };
    long nref = 0, nframes[2] = { 0, 0 }, ndata = 0;
    wvs_default_opts (&o);
    for (i = 1; i < argc; i++) {
        if (!strcmp (argv[i], "--wvc")) o.wvc = 1;
        else if (!strcmp (argv[i], "--dsd-native")) o.dsd_native = 1;
        else if (!strcmp (argv[i], "--chunk") && i + 1 < argc) o.chunk = atoi (argv[++i]);
        else if (!strcmp (argv[i], "--frag") && i + 1 < argc) FRAG = atol (argv[++i]);
        else if (!strcmp (argv[i], "--gap") && i + 1 < argc) GAP = atol (argv[++i]);
        else if (!strcmp (argv[i], "--out") && i + 1 < argc) out = argv[++i];
        else if (!strcmp (argv[i], "--sread")) sread = 1;
        else if (!strcmp (argv[i], "--len-s") && i + 1 < argc) o.trim_len_s = atof (argv[++i]);
        else if (argv[i][0] != '-' && !path) path = argv[i];
        else { fprintf (stderr, "usage: ref_check FILE.wv [--wvc] [--chunk N] [--dsd-native] [--frag S] [--gap S] [--out PREFIX]\n"); return 2; }
    }
    if (!path || FRAG < 1 || GAP < 0) { fprintf (stderr, "usage: ref_check FILE.wv [...]\n"); return 2; }
    if (load (path, &F[0])) { fprintf (stderr, "cannot read %s\n", path); return 2; }
    if (o.wvc) { char cn[1040]; snprintf (cn, sizeof cn, "%sc", path); if (load (cn, &F[1])) F[1].b = NULL, F[1].n = 0; }
    /* the image: filler (a pattern unlike audio), then the files' fragments */
    F[0].start_lba = BASE_LBA; F[1].start_lba = BASE_LBA + sectors_for (F[0].n) + 5;
    disk_n = (F[1].start_lba + (F[1].b ? sectors_for (F[1].n) : 0) + 4) * 512L;
    disk = (uint8_t *)malloc ((size_t)disk_n);
    for (i = 0; i < disk_n; i++) disk[i] = (uint8_t)(0xE5 ^ (i * 7) ^ (i >> 9));
    { int k; long off; for (k = 0; k < 2; k++) if (F[k].b) for (off = 0; off < F[k].n; off++) disk[file_lba (k, off) * 512 + off % 512] = F[k].b[off]; }

    for (pass = 0; pass < 2; pass++) {
        uint8_t f[8 + M2_MAXPL + 8]; char msg[256]; int n;
        o.refs = pass;
        wvs_set_mapper (pass ? map : NULL, NULL);
        if (wvs_open (path, &o, NULL, NULL, msg, sizeof msg)) { fprintf (stderr, "open: %s\n", msg); return 2; }
        while ((n = wvs_next (f)) > 0) {
            uint8_t t = f[1]; uint16_t len = (uint16_t)(f[4] | (f[5] << 8));
            put (&strm[pass], f, n); nframes[pass]++;
            if (pass && sread && (nframes[1] == 3 || (t == M2_T_DREF && nref == 4))) {      /* after START; after the fifth reference */
                uint8_t sp[5], sf[16]; int sn, cnt = nframes[1] == 3 ? 3 : 2;
                uint32_t at = (uint32_t)file_lba (0, nframes[1] == 3 ? 0 : (F[0].n > 20000 ? 10000 : 0));
                m2_put32 (sp, at); sp[4] = (uint8_t)cnt;
                sn = m2_frame_encode (sf, M2_T_SREAD, 0x5A5A, sp, 5); put (&strm[1], sf, sn); nsec += cnt;
            }
            if (t == M2_T_DATA || t == M2_T_DATA2) { put (&data[pass][t == M2_T_DATA2], f + 6, len); ndata++; }
            else if (t == M2_T_DREF) {
                int k = f[6] == 2 ? 1 : 0; uint32_t lba = m2_get32 (f + 7), skip = (uint32_t)(f[11] | (f[12] << 8)), l = m2_get32 (f + 13);
                long at = (long)lba * 512 + (long)skip;
                if (!pass || len != M2_DREF_LEN || skip > 511 || l == 0 || at + (long)l > disk_n) { errors++; fprintf (stderr, "bad reference frame %ld\n", nframes[pass]); continue; }
                /* inside one fragment: the last byte's sector is in the same fragment as the first's */
                if ((lba - F[k].start_lba) / (FRAG + GAP) != (uint32_t)(((at + l - 1) / 512) - F[k].start_lba) / (FRAG + GAP)) { errors++; fprintf (stderr, "reference crosses a fragment end\n"); }
                put (&data[pass][k], disk + at, (long)l); nref++;
            } else {
                uint8_t h[3] = { t, (uint8_t)len, (uint8_t)(len >> 8) };
                put (&other[pass], h, 3); put (&other[pass], f + 6, len);
            }
        }
        if (n < 0) { fprintf (stderr, "pass %d: %s\n", pass, wvs_message ()); return 1; }
        wvs_close ();
    }
    if (other[0].n != other[1].n || memcmp (other[0].b, other[1].b, (size_t)other[0].n)) { errors++; printf ("the frames other than data differ\n"); }
    for (i = 0; i < 2; i++)
        if (data[0][i].n != data[1][i].n || (data[0][i].n && memcmp (data[0][i].b, data[1][i].b, (size_t)data[0][i].n))) {
            errors++; printf ("FIFO %d: the referenced bytes differ from the DATA%s bytes (%ld / %ld bytes)\n", i + 1, i ? "2" : "", data[1][i].n, data[0][i].n); }
    printf ("%s: %ld frames (%ld DATA / DATA2, %ld bytes + %ld) -> %ld frames (%ld DATA_REF), stream %ld -> %ld bytes; fragments of %ld sectors: %s\n",
            path, nframes[0], ndata, data[0][0].n, data[0][1].n, nframes[1], nref, strm[0].n, strm[1].n, FRAG, errors ? "DIFFERENT" : "SAME");
    if (out) {
        char nm[1100];
        snprintf (nm, sizeof nm, "%s.ref.stream.hex", out); hexout (nm, strm[1].b, strm[1].n);
        snprintf (nm, sizeof nm, "%s.norm.stream.hex", out); hexout (nm, strm[0].b, strm[0].n);
        snprintf (nm, sizeof nm, "%s.disk.hex", out); hexout (nm, disk, disk_n);
        printf ("wrote %s.ref.stream.hex (%ld bytes), %s.norm.stream.hex (%ld), %s.disk.hex (%ld)\n", out, strm[1].n, out, strm[0].n, out, disk_n);
        printf ("reflen=%ld normlen=%ld sectors=%d\n", strm[1].n, strm[0].n, nsec);
    }
    return errors ? 1 : 0;
}
