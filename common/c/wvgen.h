// SPDX-License-Identifier: BSD-3-Clause
/* wvgen.h -- wv_stream_gen.c as a library: turn a .wv file into the PC->FPGA frame stream plus the expected results, in memory. */
#ifndef WVGEN_H
#define WVGEN_H
#include <stdint.h>
typedef struct {
    uint8_t  *stream; long slen;          /* RESET, CONFIG (PLAY), START, BLOCK + DATA frames, END: the generator's .stream.hex */
    uint32_t *out; long nout;             /* expected decoder output words (.out.hex); out = NULL when not stored (wvgen_file2) */
    uint32_t crc_data, crc_consumer;      /* CRC-32 of the output words, and of what the FPGA's consumer sees (left-justified L,R) */
    uint32_t *blk; int nblk;              /* per block: index, expected BLOCK_DONE flags, crc, frames (.blk.hex) */
    long rate, bits, wpf, frames, nchunk; /* .info */
    int channels, hybrid, is_float, chunk;/* file facts; chunk = frames per decode call that worked (512, 256, 128 or 64) */
    int is_dsd, dsd_mult_log2, dsd_bad, dsd_native, dsd_modes[4];   /* DSD files: 2 = DSD64, 3 = DSD128; muted blocks; blocks per mode (0 raw, 1 fast, 3 high) */
    char msg[256];                        /* why it failed */
    int ngap, gap_sil; double gap_s;      /* missing blocks: gaps found, played as silence (1) or skipped (0), their total length */
    char gaps[200];                       /* where the gaps start, in seconds ("7.50 s, 16.00 s, ...") */
    int chunk_min, nsmall;                /* smallest chunk any block needed; blocks that needed one smaller than 512 */
    int done, fail;                       /* incremental use: everything prepared (the fields above are final); failure code */
    int no_crcs;                          /* wv_desc (device builder): no reference decode, so crc_data / crc_consumer / out are not known */
    uint16_t *chunks;                     /* with wvgen_keep_chunks (1): compressed bytes each chunk used (0xFFFF = muted / skipped), nchunk of them; the caller frees */
    /* correction files: with wvgen_set_wvc (1) and NAME.wvc next to NAME.wv */
    int wvc;                              /* a .wvc was found and used */
    int wvc_used, wvc_missing, wvc_bad;   /* audio blocks decoded lossless / sent lossy (no matching .wvc block / a damaged one) */
    long wvc_bytes;                       /* correction bytes sent (DATA2) */
    uint16_t *chunks2;                    /* with wvgen_keep_chunks (1) and a .wvc: correction bytes each chunk used (0 = none), nchunk of them */
} wvgen_result_t;
/* 0 = ok; 1 = no chunk size fits (corrupt or unusual file); 2 = cannot be read / not supported (message in res->msg).
   datamax / seed: DATA frame sizes are random 1..datamax with this seed (512 / 1 = what gen_m5_cases.py uses). */
int wvgen_file (const char *path, int datamax, unsigned long seed, wvgen_result_t *res);
/* the same; store_out = 0 keeps only the CRCs (long files: no 4 bytes per sample in memory) */
int wvgen_file2 (const char *path, int datamax, unsigned long seed, int store_out, wvgen_result_t *res);
/* Incremental: wvgen_begin opens the file (0 ok, 2 cannot be read / not supported); each wvgen_more decodes blocks
   until at least min_bytes more of the stream exist and returns 0 (more to come; res->stream / slen and res->blk / nblk hold
   everything so far: the stream only grows, but its buffer may move), 1 (done: all fields final, the buffers belong to the
   caller) or -1 (failed part-way: res->msg, res->fail). The frames already in the stream are valid; the caller decides what to do
   with them. res->rate / bits / channels are known after wvgen_begin for PCM, after the first block for DSD. */
int wvgen_begin (const char *path, int datamax, unsigned long seed, int store_out, wvgen_result_t *res);
int wvgen_more (wvgen_result_t *res, long min_bytes);
/* DSD files: PCM output rate (44100 default, 88200, 176400) and the native-DSD output flag for the CONFIG frame */
void wvgen_set_dsd (uint32_t out_rate, int native);
/* missing blocks: 1 (default) = play a gap as silence (silence descriptor; needs STATUS capability bit 2), 0 = skip it */
void wvgen_set_silence (int ok);
/* play window: start_s seconds into the file, len_s seconds long (len_s <= 0: to the end); 0, 0 = the whole file.
   Blocks it cuts are decoded in full on the FPGA and put out only the window (sample-accurate seek). */
void wvgen_set_trim (double start_s, double len_s);
/* gapless chains: the next wvgen_begin starts its crc_data / crc_consumer from these states instead of 0xFFFFFFFF
   (the previous track's final values), so the results are the CRCs of the whole chain so far. Applies to one file only. */
void wvgen_set_crc_seed (uint32_t data, uint32_t consumer);
/* correction files: 1 = decode hybrid files losslessly with NAME.wvc when it exists next to NAME.wv (DATA2 frames and the
   descriptor's correction extension; needs STATUS capability bit 8), 0 (default) = the .wv alone. The CLI equivalent is --wvc. */
void wvgen_set_wvc (int on);
void wvdesc_set_wvc (int on);
/* wv_scan: 1 = keep the per-chunk byte counts in res->chunks (default 0: not kept) */
void wvgen_keep_chunks (int on);
/* chunk retry tests: every BLOCK descriptor asks for this many frames per chunk (0 = off, the default: the size that
   fits). Blocks whose chunks do not fit the FPGA's window at that size are expected with BLOCK_DONE flag 0x40 (retried smaller).
   The CLI equivalent is --fixed-chunk N. */
void wvgen_set_chunk (int frames);
/* wv_desc.c, the device's descriptor builder: the same stream WITHOUT decoding (fixed 512-frame chunks; expected
   BLOCK_DONE records from the block headers; no output CRCs: res->no_crcs = 1). Same calling pattern as wvgen_begin / wvgen_more.
   Uses the tiny decoder's global context: not interleaved with the wvgen_* calls. */
int wvdesc_begin (const char *path, int datamax, unsigned long seed, wvgen_result_t *res);
int wvdesc_more (wvgen_result_t *res, long min_bytes);
int wvdesc_file (const char *path, int datamax, unsigned long seed, wvgen_result_t *res);
void wvdesc_set_dsd (uint32_t out_rate, int native);
void wvdesc_set_silence (int ok);
void wvdesc_set_trim (double start_s, double len_s);
void wvdesc_set_chunk (int frames);   /* chunk size in the descriptors (default 512) */
#endif
