// SPDX-License-Identifier: BSD-3-Clause
/* wvs.h -- streaming frame builder: a .wv file (and its .wvc) to the PC->FPGA frame stream, one frame at a time,
 * in bounded memory. The device's version of wv_desc.c: the same stream byte for
 * byte (wv_desc.c is built on it), but the files are read with fopen / fseek / fread as the frames are needed instead of
 * being loaded whole, so a microcontroller with a few hundred KB of RAM can play files of any length from an SD card.
 * Memory: the tiny decoder's context (a few KB, static) plus about 3 KB here; no allocation per block.
 * One stream at a time (the tiny decoder keeps one global context). BSD, like the rest of common/.
 */
#ifndef WVS_H
#define WVS_H
#include <stdint.h>

typedef struct {
    int datamax;            /* DATA / DATA2 payload sizes: random 1..datamax (wv_desc / m5_host: 512, the stream generator's rule) */
    unsigned long seed;     /* ... with this seed (1; 0 counts as 1, as in wv_desc) */
    int fixed;              /* 1: every DATA / DATA2 frame carries datamax bytes (the device: fewer, fuller frames); 0: random sizes */
    int chunk;              /* frames per decoder chunk in the descriptors (512) */
    uint32_t dsd_rate;      /* DSD as PCM: 44100 / 88200 / 176400 */
    int dsd_native;         /* 1: native DSD output (CONFIG) */
    int silence;            /* 1: missing blocks play as silence descriptors; 0: skipped */
    double trim_start_s, trim_len_s;   /* play window (0, 0 = the whole file) */
    int wvc;                /* 1: use NAME.wvc next to NAME.wv for hybrid files (lossless) */
    int refs;               /* 1 (the Tang standalone player): the bitstream bytes go as DATA_REF frames (M2_T_DREF: where
                               they are on the card) instead of DATA / DATA2 frames carrying them; needs wvs_set_mapper. The other
                               frames are the same. */
} wvs_opts_t;

void wvs_default_opts (wvs_opts_t *o);

/* the record of one block as the FPGA should report it (BLOCK_DONE): index, flags (0, 0x20 silence, M5_BD_LOSSLESS), crc, frames */
typedef void (*wvs_record_fn) (void *ctx, uint32_t idx, uint32_t flags, uint32_t crc, uint32_t frames);

/* Open a file: 0 ok, 2 cannot be read / not supported (msg). For PCM the format is known at once (wvs_info); for DSD after the
   first block. `rec` (may be NULL) is called for every block descriptor as it is built. */
int wvs_open (const char *path, const wvs_opts_t *o, wvs_record_fn rec, void *rec_ctx, char *msg, int msglen);

/* The next frame, encoded (sync, type, seq, length, payload, CRC) into frame[] (room for 8 + M2_MAXPL + 8 bytes):
   > 0 its length; 0 = the stream is complete (the last frame was CONTROL END); < 0 = failed (wvs_message): fail code 1 (no playable
   blocks / damaged) or 2 (not supported). As wv_desc.c: a damaged block part-way ends the stream there (with END), not an error. */
int wvs_next (uint8_t *frame);

typedef struct {
    long rate; int bits, channels, hybrid, is_float, is_dsd, dsd_mult_log2, dsd_native, wpf;
    long frames;            /* frames put into descriptors so far (final when wvs_next has returned 0) */
    uint32_t total_samples; /* from the first block header (file units: PCM frames, DSD bytes per channel; 0xFFFFFFFF = unknown) */
    int wvc, wvc_used, wvc_lossy, wvc_bad; long wvc_bytes;   /* .wvc found; blocks lossless / sent lossy / damaged .wvc blocks */
    int ngap, gap_sil; double gap_s; char gaps[200];
    int dsd_modes[4];
    int nrec;
} wvs_info_t;
void wvs_info (wvs_info_t *i);
const char *wvs_message (void);

/* File read accounting (the device's feed measurement): with a microsecond clock set, the time spent in file reads is
   summed; wvs_io_stats returns it with the bytes and reads since the previous call, and starts over. */
void wvs_set_clock (uint64_t (*clock_us) (void));
/* Allocate the read cache now (else at the first open): the device calls it at start-up, while its heap is still in one
   piece (a later 13 KB block may no longer be there once file lists have been made). 0 ok, -1 no memory (reads then go to the
   file directly). */
int wvs_reserve (void);
/* The read cache's sizes (bytes: the .wv's window, the .wvc's, each small-read window), before it is made: 0 ok, -1 too late
   or not sensible. Defaults: the build's WVS_CACHE / WVS_CACHE_WVC / WVS_PEEK. Lets the firmware tune its memory without
   rebuilding this component. */
int wvs_cache_sizes (long wv, long wvc, long peek);
void wvs_io_stats (uint64_t *us, uint64_t *bytes, uint32_t *reads);
void wvs_close (void);
/* opts.refs: where a file's bytes are on the card. For file 0 (the .wv) or 1 (the .wvc) and a byte offset: the sector holding
   it, the offset within that sector, and how many bytes from there on are contiguous on the card (to the end of the file's
   fragment; at least 1). 0 ok, -1 not known (the stream then fails with a read error). */
typedef int (*wvs_map_fn) (void *ctx, int file, long off, uint32_t *lba, uint32_t *skip, long *run);
void wvs_set_mapper (wvs_map_fn map, void *ctx);
/* Add k to the sequence numbers of the frames not yet encoded (the device's player inserts its own CONTROL frames: with the
   builder's numbers shifted to match, its frames pass through without being encoded a second time). */
void wvs_seq_add (uint16_t k);

#endif
