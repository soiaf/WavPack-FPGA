// SPDX-License-Identifier: BSD-3-Clause
/* wvpak.h -- the Game Bub pack file (.wvpak): a music collection prepared on a PC for the Game Bub's drop-in player
 * core. Built by mkwvpak.c, checked by wvpak_check.c, read by the core's pack reader.
 *
 * The pack holds the player's own link stream: the frames the player engine (common/c/m5_player.c, the code the ESP32 firmware,
 * the Tang's BL616 and the MiSTer's wvplayer run) sends while playing the whole collection through, byte for byte, gapless joins
 * included. The core feeds those bytes to m5_core as the ESP32 does today, so the original WavPack data is decoded in the FPGA;
 * nothing in the pack is decoded or converted.
 *
 * Layout (all numbers little-endian; offsets are from the start of the file):
 *   0       the header (WVPAK_HDR bytes, below)
 *   4096    the track table: ntracks entries of WVPAK_TRK bytes (below), in play order
 *   ...     the album table (right after it): nalbums entries of WVPAK_ALB bytes (below): the menu's first list
 *   ...     the covers (aligned to 4096): ncovers slots of WVPAK_COVER_SLOT bytes, each a 120 x 120 picture, RGB555
 *           ([14:10] red, [9:5] green, [4:0] blue), row by row, pixel i at slot + 2 i: the layout of the core's cover window, so
 *           one FileRead puts a cover straight on the screen
 *   ...     the stream (aligned to 16384): the frames, segment after segment
 *
 * A segment is what the engine sends between two RESETs: RESET, CONFIG, START, the first file's frames, then for each file joined
 * gaplessly (same format) its CONFIG and frames, and at the end CONTROL END. Playing on is reading on, except at a segment's end:
 * the next segment begins with a RESET, which empties the player at once, so the reader waits until the player has played out
 * (STATUS play flags: total known and done) before going past seg_end.
 * Jumping to a track: send its prologue (prologue_len bytes, in the entry), then read the stream from entry_off to seg_end.
 * For a segment's first track the prologue is empty and entry_off = seg_start (its own RESET). For a joined track the prologue is
 * RESET (sequence c - 1) and CONTROL START (sequence c - 1, the segment's START payload), where c is the sequence number of the
 * track's CONFIG at entry_off: the receiver's RESET sets the expected number to its own (stream_frame_rx.v), START is accepted with
 * it, and the stream goes on from the CONFIG (START before CONFIG is fine: m5_core takes them in either order).
 */
#ifndef WVPAK_H
#define WVPAK_H
#include <stdint.h>

#define WVPAK_MAGIC        "WVPAK\r\n\x1a"   /* 8 bytes */
#define WVPAK_VERSION      2u   /* 2: the album table; version 1 packs: rebuild them */
#define WVPAK_HDR          4096u
#define WVPAK_TRK          256u
#define WVPAK_ALB          128u
#define WVPAK_COVER_N      120u
#define WVPAK_COVER_SLOT   32768u
#define WVPAK_STREAM_ALIGN 16384u
#define WVPAK_PROLOGUE_MAX 31u
#define WVPAK_NO_COVER     0xFFFFFFFFu

/* header fields (byte offsets) */
#define WH_MAGIC        0    /* 8 bytes */
#define WH_VERSION      8    /* u32 */
#define WH_HDR_SIZE     12   /* u32 WVPAK_HDR */
#define WH_NTRACKS      16   /* u32 */
#define WH_TRK_SIZE     20   /* u32 WVPAK_TRK */
#define WH_TRK_OFF      24   /* u64 */
#define WH_NCOVERS      32   /* u32 */
#define WH_COVER_N      36   /* u32 120 */
#define WH_COVER_OFF    40   /* u64 */
#define WH_COVER_SLOT   48   /* u32 */
#define WH_NSEGS        52   /* u32 */
#define WH_STREAM_OFF   56   /* u64 */
#define WH_STREAM_LEN   64   /* u64 */
#define WH_DATAMAX      72   /* u32: the DATA payload size the stream was built with */
#define WH_DSD_RATE     76   /* u32: DSD played as PCM at this rate */
#define WH_FLAGS        80   /* u32: bit 0 correction files used */
#define WH_NALBUMS      84   /* u32 */
#define WH_MAX_FRAME    88   /* u32: the longest frame in the stream (bytes) */
#define WH_TOOL         96   /* 64 bytes: the tool's name and version, NUL-padded */
#define WH_NAME         160  /* 64 cells: the pack's name (Latin-1, space-padded) */
#define WH_ALB_OFF      224  /* u64: the album table */
#define WH_ALB_SIZE     232  /* u32: WVPAK_ALB */

/* track entry fields (byte offsets) */
#define WT_SEG_START    0    /* u64 */
#define WT_SEG_END      8    /* u64 */
#define WT_ENTRY_OFF    16   /* u64 */
#define WT_PRO_LEN      24   /* u8 */
#define WT_PROLOGUE     25   /* 31 bytes */
#define WT_COVER        56   /* u32: cover slot, or WVPAK_NO_COVER */
#define WT_FRAMES       60   /* u32: length in output frames (at WT_RATE) */
#define WT_SEG_FRAME    64   /* u32: the segment's frame count where this track starts (STATUS played frames tell the track) */
#define WT_RATE         68   /* u32: the rate the player outputs (DSD: the PCM rate it is played at) */
#define WT_BITS         72   /* u8 */
#define WT_CH           73   /* u8 */
#define WT_DSD          74   /* u8: 0 PCM, else DSD multiplier log2 + 1 (1 DSD64 ... 3 DSD256) */
#define WT_HYBRID       75   /* u8: bit 0 hybrid, bit 1 played lossless with its .wvc */
#define WT_SEG          76   /* u32: segment number */
#define WT_ALBUM        80   /* u32: album (folder) number */
#define WT_NUM          84   /* u16: track number in the album (from 1) */
#define WT_IN_SEG       86   /* u16: index in the segment (0 = its first track) */
#define WT_TITLE        88   /* 64 cells */
#define WT_ARTIST       152  /* 48 cells */
#define WT_ALBUMNAME    200  /* 48 cells (cells: Latin-1 0x20..0x7E / 0xA0..0xFF, space-padded) */
#define WT_NEXT_TRK     248  /* u32: the first track of the next segment (ntracks after the last): where playing on goes */
#define WT_TITLE_N      64

/* album entry fields (byte offsets): an album is a run of tracks from one folder */
#define WA_FIRST        0    /* u32: its first track */
#define WA_NTRACKS      4    /* u32 */
#define WA_COVER        8    /* u32: its first track's cover, or WVPAK_NO_COVER */
#define WA_SECONDS      12   /* u32: its length, seconds */
#define WA_NAME         16   /* 48 cells: the album (its first track's album tag, else the folder's name) */
#define WA_ARTIST       64   /* 48 cells: its first track's artist */
#define WT_ARTIST_N     48
#define WT_ALBUM_N      48

static inline void wp_put16 (uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void wp_put32 (uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static inline void wp_put64 (uint8_t *p, uint64_t v) { for (int i = 0; i < 8; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static inline uint32_t wp_get16 (const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8); }
static inline uint32_t wp_get32 (const uint8_t *p) { uint32_t v = 0; for (int i = 3; i >= 0; i--) v = (v << 8) | p[i]; return v; }
static inline uint64_t wp_get64 (const uint8_t *p) { uint64_t v = 0; for (int i = 7; i >= 0; i--) v = (v << 8) | p[i]; return v; }
#endif
