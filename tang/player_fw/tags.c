// SPDX-License-Identifier: BSD-3-Clause
/* tags.c -- title / artist / album of a .wv file for the Tang player, and UTF-8 to the HDMI terminal's Latin-1
 * cells. The reading follows the Game Bub player's gamebub/firmware/src/wavtags.rs: the APEv2 tag at the end of the file (or
 * before a 128-byte ID3v1 tag), else the ID3v1 tag's values. Every size in the tag is checked against the file before it is
 * used, so a damaged tag gives fewer (or no) values, never a long read. Reads through FatFs (on the BL616: the card through the
 * FPGA, fileio.c). BSD. */
#include <string.h>
#include "ff.h"
#include "tags.h"

#define MAX_ITEMS 256u
#define MAX_TAG   (16u << 20)

static uint32_t le32 (const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
static int ci_eq (const uint8_t *a, int n, const char *b)
{
    for (int i = 0; i < n; i++, b++) {
        int x = a[i], y = (unsigned char)*b;
        if (!y) return 0;
        if (x >= 'A' && x <= 'Z') x += 32;
        if (y >= 'A' && y <= 'Z') y += 32;
        if (x != y) return 0;
    }
    return !*b;
}
/* the length of the UTF-8 sequence starting with c (1 for a bad lead byte) */
static int u8_len (uint8_t c) { return c < 0xC0 ? 1 : c < 0xE0 ? 2 : c < 0xF0 ? 3 : c < 0xF8 ? 4 : 1; }
/* a value into o (TAG_BYTES): the first of several (NUL-separated), control characters as spaces, spaces trimmed at both ends,
   cut at a character boundary. latin1: the bytes are ISO 8859-1 (ID3v1) and become UTF-8. */
static void set_value (char *o, const uint8_t *b, int n, int latin1)
{
    int k = 0, i = 0;
    while (i < n && b[i] == ' ') i++;
    for (; i < n && b[i]; i++) {
        uint8_t c = b[i];
        if (c < 0x20 || c == 0x7F) c = ' ';
        if (latin1 && c >= 0x80) {
            if (k + 2 > TAG_BYTES - 1) break;
            o[k++] = (char)(0xC0 | (c >> 6)); o[k++] = (char)(0x80 | (c & 0x3F));
            continue;
        }
        if (!latin1 && c >= 0xC0) {                 /* a multi-byte character: all of it or none */
            int L = u8_len (c);
            if (k + L > TAG_BYTES - 1 || i + L > n) break;
            int ok = 1;
            for (int j = 1; j < L; j++) if ((b[i + j] & 0xC0) != 0x80) ok = 0;
            if (!ok) { o[k++] = '?'; continue; }
            memcpy (o + k, b + i, (size_t)L); k += L; i += L - 1;
            continue;
        }
        if (k + 1 > TAG_BYTES - 1) break;
        o[k++] = (char)c;
    }
    while (k > 0 && o[k - 1] == ' ') k--;
    o[k] = 0;
}

static FIL tf;
static uint8_t buf[256];
static int rd (FSIZE_t at, UINT n)
{
    UINT got;
    return f_lseek (&tf, at) == FR_OK && f_read (&tf, buf, n, &got) == FR_OK && got == n;
}
/* the APEv2 (or APEv1) tag whose footer ends at end */
static void read_ape (FSIZE_t end, tags_t *t)
{
    if (end < 32 || !rd (end - 32, 32) || memcmp (buf, "APETAGEX", 8)) return;
    uint32_t version = le32 (buf + 8), size = le32 (buf + 12), count = le32 (buf + 16);   /* size: the items + this footer */
    if ((version != 1000 && version != 2000) || size < 32 || size > end || size > MAX_TAG) return;
    FSIZE_t items_end = end - 32, pos = end - size;
    for (uint32_t i = 0; i < count && i < MAX_ITEMS; i++) {
        if (pos + 8 + 2 > items_end) break;
        /* the item header (value size, flags), then the key (ASCII, NUL-terminated) */
        UINT n = (UINT)((items_end - pos) < sizeof buf ? (items_end - pos) : sizeof buf);
        if (!rd (pos, n)) break;
        uint32_t vsize = le32 (buf), iflags = le32 (buf + 4);
        int klen = -1;
        for (UINT k = 8; k < n; k++) if (!buf[k]) { klen = (int)(k - 8); break; }
        if (klen <= 0) break;
        FSIZE_t vstart = pos + 8 + (FSIZE_t)klen + 1, vend = vstart + vsize;
        if (vend > items_end || vend < vstart) break;
        int text = version == 1000 || ((iflags >> 1) & 3) == 0;   /* APEv2 flags bits 1-2: 0 = UTF-8 text */
        char *slot = NULL;
        if (text) {
            if (ci_eq (buf + 8, klen, "Title")) slot = t->title;
            else if (ci_eq (buf + 8, klen, "Artist")) slot = t->artist;
            else if (ci_eq (buf + 8, klen, "Album")) slot = t->album;
        }
        if (slot && !slot[0]) {
            UINT m = vsize < TAG_BYTES ? (UINT)vsize : TAG_BYTES;    /* enough for the kept bytes */
            if (m && rd (vstart, m)) set_value (slot, buf, (int)m, 0);
        }
        pos = vend;
    }
}
void tags_read (const char *path, tags_t *t)
{
    tags_t id3;
    memset (t, 0, sizeof *t); memset (&id3, 0, sizeof id3);
    if (f_open (&tf, path, FA_READ) != FR_OK) return;
    FSIZE_t len = f_size (&tf), end = len;
    if (len >= 128 && rd (len - 128, 128) && !memcmp (buf, "TAG", 3)) {
        set_value (id3.title, buf + 3, 30, 1); set_value (id3.artist, buf + 33, 30, 1); set_value (id3.album, buf + 63, 30, 1);
        end = len - 128;
    }
    read_ape (end, t);
    f_close (&tf);
    if (!t->title[0]) memcpy (t->title, id3.title, sizeof id3.title);
    if (!t->artist[0]) memcpy (t->artist, id3.artist, sizeof id3.artist);
    if (!t->album[0]) memcpy (t->album, id3.album, sizeof id3.album);
}

/* ---------------- text for the terminal ---------------- */
/* Latin Extended-A (U+0100..U+017F): the base letters, two characters each (a space: one) */
static const char ext_a[] =
    "A a A a A a C c C c C c C c D d D d E e E e E e E e E e G g G g "
    "G g G g H h H h I i I i I i I i I i IJijJ j K k k L l L l L l L "
    "l L l N n N n N n 'nN n O o O o O o OEoeR r R r R r S s S s S s "
    "S s T t T t T t U u U u U u U u U u U u W w Y y Y Z z Z z Z z s ";
/* Latin-1 0xA0..0xFF folded to ASCII */
static const char l1_ascii[] =
    " !cL?Y|S\"ca<--R-o+23'uP.,1o>????"
    "AAAAAAACEEEEIIIIDNOOOOOxOUUUUYTsaaaaaaaceeeeiiiidnooooo/ouuuuyty";
uint8_t cell_ascii (uint8_t c) { return c >= 0xA0 ? (uint8_t)l1_ascii[c - 0xA0] : (c >= 0x20 && c < 0x7F) ? c : '?'; }
/* a code point as cells (up to 3) */
static int cp_cells (uint32_t cp, char *o)
{
    if (cp < 0x20) { o[0] = ' '; return 1; }
    if (cp < 0x7F || (cp >= 0xA0 && cp <= 0xFF)) { o[0] = (char)cp; return 1; }
    if (cp >= 0x100 && cp < 0x180) { const char *e = ext_a + 2 * (cp - 0x100); o[0] = e[0]; if (e[1] != ' ') { o[1] = e[1]; return 2; } return 1; }
    switch (cp) {
    case 0x2018: case 0x2019: case 0x201A: case 0x201B: case 0x2032: case 0x02BC: o[0] = '\''; return 1;
    case 0x201C: case 0x201D: case 0x201E: case 0x201F: case 0x2033: o[0] = '"'; return 1;
    case 0x2010: case 0x2011: case 0x2012: case 0x2013: case 0x2014: case 0x2015: case 0x2212: o[0] = '-'; return 1;
    case 0x2026: o[0] = o[1] = o[2] = '.'; return 3;
    case 0x2022: case 0x00B7: o[0] = (char)0xB7; return 1;
    case 0x2009: case 0x200A: case 0x202F: case 0x2002: case 0x2003: case 0x3000: o[0] = ' '; return 1;
    case 0x20AC: o[0] = 'E'; o[1] = 'U'; o[2] = 'R'; return 3;
    case 0x2122: o[0] = 'T'; o[1] = 'M'; return 2;
    case 0x0218: o[0] = 'S'; return 1;  case 0x0219: o[0] = 's'; return 1;   /* comma-below S / T (Romanian) */
    case 0x021A: o[0] = 'T'; return 1;  case 0x021B: o[0] = 't'; return 1;
    case 0x200B: case 0x200C: case 0x200D: case 0xFEFF: return 0;          /* zero-width: nothing */
    }
    o[0] = '?'; return 1;
}
int text_cells (const char *s, uint8_t *out, int n, int ascii)
{
    const uint8_t *p = (const uint8_t *)s;
    int k = 0;
    while (*p && k < n) {
        uint32_t cp; int L = u8_len (*p), ok = L > 1;
        for (int j = 1; ok && j < L; j++) if ((p[j] & 0xC0) != 0x80) ok = 0;
        if (!ok) { cp = *p; L = 1; if (cp >= 0x80 && cp < 0xA0) cp = '?'; }       /* not UTF-8: a Latin-1 byte */
        else if (L == 2) cp = ((uint32_t)(p[0] & 0x1F) << 6) | (p[1] & 0x3F);
        else if (L == 3) cp = ((uint32_t)(p[0] & 0x0F) << 12) | ((uint32_t)(p[1] & 0x3F) << 6) | (p[2] & 0x3F);
        else cp = ((uint32_t)(p[0] & 0x07) << 18) | ((uint32_t)(p[1] & 0x3F) << 12) | ((uint32_t)(p[2] & 0x3F) << 6) | (p[3] & 0x3F);
        p += L;
        char c[3]; int m = cp_cells (cp, c);
        for (int j = 0; j < m && k < n; j++) out[k++] = ascii ? cell_ascii ((uint8_t)c[j]) : (uint8_t)c[j];
    }
    return k;
}
