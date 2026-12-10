// SPDX-License-Identifier: BSD-3-Clause
/* m5_host.c -- PC side of the M5 hardware PLAY test.
 *
 * Streams each case (files from gen_m5_cases.py) to the FPGA with the M2 protocol (RESET, CONFIG with sample rate / bits /
 * channels, START, BLOCK + DATA frames, credit flow control, go-back-N).  The FPGA decodes in real time into its audio ring and the
 * "virtual consumer" (the I2S clocking logic without a DAC) takes frames at the real sample rate.  The consumer counts frames,
 * underruns and computes a CRC-32 over every frame; the 64-byte STATUS frame reports them.  PASS = consumer frame count and CRC equal
 * the values computed here from the C decoder's output (PREFIX.out.hex), zero underruns, BLOCK_DONE records and the decoder's own
 * output CRC equal.  Cases the FPGA must refuse (float, int32-special, more than 2 channels) pass when it reports "refused" and
 * plays nothing.  A PLAY case takes as long as the audio lasts.
 *
 * A CASE is either a generated case prefix (p\s12, pfull\flucky: the files from gen_m5_cases.py) or ANY .wv file: then the
 * stream and the expected results are made in memory by the same generator (common/c/wv_stream_gen.c as a library), so no
 * preprocessing is needed and the checks are the same.  Files no chunk size fits (and DSD256) are reported and skipped.
 * Long files: a .wv file starts playing after its first ~1 MB of stream is prepared (a fraction of a second); the rest
 * is prepared while it plays, ahead of the sender (and in any time the link leaves free), so the wait does not grow with the
 * length of the file. The checks are the same: the expected CRCs and totals are complete once the file is prepared, long before it
 * ends. Each block also gets its own chunk size (512 frames, smaller only for a block that needs it). --prepare-first prepares
 * each whole file first; --gapless and --check-gen always do.
 * Gapless by default: a list plays as segments. Consecutive tracks with an identical format (the CONFIG: sample rate,
 * bits, channels, DSD mode) in the same folder join in one stream with no RESET between them, so they play without a gap; a format
 * change, a new folder or the end of the list ends the segment (END), and the next segment starts with a RESET. Each next track is
 * prepared while the one before it plays, so playback still starts at once. The checks cover the whole segment as one stream
 * (CRCs chained across the tracks) and every track of it gets the segment's verdict. --gapless also joins across folders,
 * --no-gapless gives every track its own stream; a skip (--skip-after-s) skips the track that is playing and the next segment
 * starts with the track after it. Not joined: --start-s / --length-s and --rate (they are per file). Memory: what has been played
 * is freed, and the preparation runs at most 64 MB ahead, so an album does not have to fit in memory.
 * --gapless --prepare-first is the earlier gapless mode (every track prepared first, at most 64 tracks).
 * Testing without the board: m5_emu.c (POSIX) is a software board on a pseudo terminal (see its header).
 * A CASE may also be a DIRECTORY: every .wv file in it is played, in name order (--recursive: subdirectories too).  At the end
 * a summary lists each case as PASS / FAIL / SKIP (SKIP = a format this design does not play, e.g. DSD256).
 *   m5_host --check-gen FILE.wv PREFIX   compares the in-memory result with PREFIX.{stream,out,blk}.hex (no board needed)
 *
 * Build (Visual Studio Developer prompt, repository root):  build_host.bat     or by hand:
 *   cl /O2 /D_CRT_SECURE_NO_WARNINGS m5_host.c gen\wv_stream_gen.c gen\dsd_ref.c gen\unpack_cap.c gen\wputils_cap.c gen\bits.c gen\metadata.c gen\words.c gen\float.c
 * Build: host\\build_host.bat (Windows, Developer Command Prompt) or host/build_host.sh (Linux); the programs land in the repository root.
 * DSD files (.wv with DSD audio): prepared and checked with common/c/dsd_ref.c (decoded, decimated to PCM: --dsd-rate 44100 (default),
 * 88200 or 176400). --dsd-native plays the DSD bits themselves on the jack: 32 DSD bits per channel per word at DSD
 * rate / 32, checked bit-exact; only if the bitstream reports the native capability in STATUS (else PCM, with a message); the
 * board's volume does not apply to native DSD (a warning is printed). DSD64, DSD128 and DSD256 (75 MHz bitstreams
 * only, STATUS capability bit 7) are
 * sent and checked like PCM files; --dsd-skip skips them (for a bitstream without the DSD decoder).
 * Missing blocks (a jump in the block index, e.g. a damaged file): the gap is played as silence, as wvunpack does (zeros, or the DSD
 * idle pattern for DSD), with a silence descriptor the FPGA plays in its place; this needs a bitstream that reports the silence
 * capability (STATUS bit 2). With an older bitstream, or --gap-skip, the gap is skipped (the track is that much shorter)
 * and reported.
 * --start-s S / --length-s L: play only that part of each file, sample-accurate (blocks the window cuts are decoded in full on the
 * FPGA and put out only the window: descriptor skip / keep fields). --position prints the playing position about once a
 * second; in a gapless segment the host also reports each track change as it is heard. Both come from the consumer's frame count in STATUS
 * (frames actually played), so they work with every bitstream.
 * Link rate: without --baud the host finds it: it PINGs at 12 Mbaud (the Edge default) and then 3 Mbaud (the ULX3S, older Edge
 * builds) and uses the rate that answers.  --baud 12 / --baud 3 (Mbaud shorthand) or --baud 12000000 forces one.
 * Usage:  m5_host COM4 CASE|FILE.wv|DIR [...] [--recursive] [--under-ok] [--volume 0..23] [--bram] [--gapless] [--no-gapless] [--gap-skip] [--start-s S] [--length-s L] [--position] [--prepare-first] [--skip-after-s S] [--stall-at S --stall-for S [--stall-every S]] [--mhz 25] [--timeout-s T] [--rto-ms M] [--timeout-s T] [--baud B] [--device] [--chunk N] [--v]
 *         m5_host --check-device FILE.wv|DIR [...] [--recursive] [--gap-skip] [--start-s S] [--length-s L] [--dsd-rate N] [--dsd-native]
 *   --device: build the stream with the device's descriptor builder (common/c/wv_desc.c: block headers and metadata only, no decoding,
 *             fixed 512-frame chunks); the FPGA's per-block WavPack CRC checks remain, the output CRC comparisons are skipped.
 *   --check-device: no board; compares the device builder's stream with the checking generator's, file by file.
 *   Correction files: a hybrid NAME.wv with NAME.wvc next to it plays LOSSLESS (the correction bytes go in
 *             DATA2 frames to the FPGA's second FIFO) when the bitstream reports STATUS capability bit 8; otherwise, or with --no-wvc,
 *             the .wv plays lossy. Blocks without a matching, intact .wvc block play lossy and are reported. --fifo2 N: the
 *             second FIFO's credit window (default: the same as --fifo). --check-device compares the correction streams too.
 *   --chunk N (16..2048): every block descriptor asks for N frames per chunk. Chunks whose compressed data does not fit the
 *             decoder's 4096-byte window are decoded again by the FPGA with half the frames (chunk retry, STATUS capability bit 6, needed
 *             above 512); such blocks report BLOCK_DONE flag 0x40. The checking path predicts exactly which blocks; with --device it
 *             is information only. Default: 512 (--device) / the largest of 512, 256, 128, 64 that fits (checking path).
 */
#include <stdio.h>
#include <stdlib.h>
#include <limits.h>
#include <string.h>
#include <math.h>
#include "m2_sender.h"
#include "m2_serial.h"
#include "wvgen.h"           /* common/c (include path) */
#include <signal.h>
#ifndef _WIN32
#include <setjmp.h>
static sigjmp_buf g_gen_jmp;
static void gen_crash(int sig) { siglongjmp(g_gen_jmp, sig); }
#endif
/* Run the generator on one file; a crash inside the (C reference) decoder on a badly damaged file is caught and reported,
   so a folder run carries on with the next file. */
static char g_load_msg[256];       /* why the last .wv could not be prepared (for the summary) */
static int g_store_out = 0;
static int g_dsd_send = 1;
static uint32_t g_dsd_rate_opt = 44100; static int g_dsd_native_opt = 0;   /* --dsd-rate N (44100 / 88200 / 176400), --dsd-native */         /* --dsd-send: send DSD streams to the board (only for a bitstream with the DSD decoder) */        /* keep every expected word in memory (gapless and --check-gen need them) */
/* --device: build the stream with common/c/wv_desc.c, the device's builder (no reference decode: fixed 512-frame chunks,
   expected BLOCK_DONE records from the block headers, no output CRCs), instead of the checking generator */
#define CAP_DSD256   128u          /* DSD256: set by 75 MHz bitstreams only (the DSD decoder needs about 40-53 MHz) */
static uint32_t g_caps; static int g_caps_known;    /* STATUS capabilities (defined with the PING code below) */
static int g_device = 0;
static int g_no_wvc = 0;         /* --no-wvc: play hybrid files lossy even when NAME.wvc exists */
static uint8_t g_usb_batch[32768];  /* USB link: frames gathered into one write (send loop) */
static int g_wvc_on = 0;         /* correction files in use: not --no-wvc, and the bitstream has capability bit 8 (or no board: --check-device) */
static int g_fifo2 = 0;          /* --fifo2 N: credit window of the second FIFO (correction bytes); 0 = the same as --fifo */
static int g_chunk_req = 0;      /* --chunk N: frames per chunk in every descriptor (0 = 512 / the size that fits); the FPGA retries chunks that do not fit */
static int gb_begin(const char *p, wvgen_result_t *r) { return g_device ? wvdesc_begin(p, 512, 1, r) : wvgen_begin(p, 512, 1, g_store_out, r); }
static int gb_more(wvgen_result_t *r, long m) { return g_device ? wvdesc_more(r, m) : wvgen_more(r, m); }
static int gb_file(const char *p, wvgen_result_t *r) { return g_device ? wvdesc_file(p, 512, 1, r) : wvgen_file2(p, 512, 1, g_store_out, r); }
/* the same guard around the incremental calls: op 0 = begin, 1 = more */
static int g_inc = 0;              /* play .wv files while they are being prepared (default when playing; --prepare-first turns it off) */
static int gen_inc_call(int op, const char *path, wvgen_result_t *r, long min_bytes) {
    int rc;
#if defined(_MSC_VER)
    __try { rc = op ? gb_more(r, min_bytes) : gb_begin(path, r); }
    __except (EXCEPTION_EXECUTE_HANDLER) { rc = op ? -1 : 3; r->fail = 3; snprintf(r->msg, sizeof r->msg, "the reference decoder crashed on this file (exception 0x%08lX)", (unsigned long)GetExceptionCode()); }
#elif !defined(_WIN32)
    {
        void (*o1)(int) = signal(SIGSEGV, gen_crash), (*o2)(int) = signal(SIGBUS, gen_crash), (*o3)(int) = signal(SIGFPE, gen_crash);
        int sig = sigsetjmp(g_gen_jmp, 1);
        if (!sig) rc = op ? gb_more(r, min_bytes) : gb_begin(path, r);
        else { rc = op ? -1 : 3; r->fail = 3; snprintf(r->msg, sizeof r->msg, "the reference decoder crashed on this file (signal %d)", sig); }
        signal(SIGSEGV, o1); signal(SIGBUS, o2); signal(SIGFPE, o3);
    }
#else
    rc = op ? gb_more(r, min_bytes) : gb_begin(path, r);
#endif
    (void)path;
    return rc;
}
static int wvgen_guarded(const char *path, wvgen_result_t *r) {
    int rc;
    memset(r, 0, sizeof *r);
#if defined(_MSC_VER)
    __try { rc = gb_file(path, r); }
    __except (EXCEPTION_EXECUTE_HANDLER) { rc = 3; snprintf(r->msg, sizeof r->msg, "the reference decoder crashed on this file (exception 0x%08lX)", (unsigned long)GetExceptionCode()); }
#elif !defined(_WIN32)
    {
        void (*o1)(int) = signal(SIGSEGV, gen_crash), (*o2)(int) = signal(SIGBUS, gen_crash), (*o3)(int) = signal(SIGFPE, gen_crash);
        int sig = sigsetjmp(g_gen_jmp, 1);
        if (!sig) rc = gb_file(path, r);
        else { rc = 3; snprintf(r->msg, sizeof r->msg, "the reference decoder crashed on this file (signal %d)", sig); }
        signal(SIGSEGV, o1); signal(SIGBUS, o2); signal(SIGFPE, o3);
    }
#else
    rc = gb_file(path, r);
#endif
    return rc;
}

/* Crash report: on Windows an access violation outside the generator's guard would end m5_host silently. This
   prints the exception, its address in the executable, the last step m5_host was on, and (64-bit builds with the .pdb that
   host\build_host.bat writes next to the .exe) the call stack with source lines. */
static char g_crumb[200] = "starting";
#if defined(_MSC_VER)
#include <dbghelp.h>
#pragma comment(lib, "dbghelp.lib")
static LONG WINAPI crash_filter(EXCEPTION_POINTERS *ep) {
    HANDLE pr = GetCurrentProcess(), th = GetCurrentThread();
    char *base = (char *)GetModuleHandleA(NULL), *at = (char *)ep->ExceptionRecord->ExceptionAddress;
    printf("\nm5_host CRASHED: exception 0x%08lX at %p (m5_host.exe+0x%llX); last step: %s\n", (unsigned long)ep->ExceptionRecord->ExceptionCode,
           (void *)at, (unsigned long long)(at - base), g_crumb);
    if (ep->ExceptionRecord->ExceptionCode == EXCEPTION_ACCESS_VIOLATION && ep->ExceptionRecord->NumberParameters >= 2)
        printf("  (%s address %p)\n", ep->ExceptionRecord->ExceptionInformation[0] ? "writing" : "reading", (void *)ep->ExceptionRecord->ExceptionInformation[1]);
#if defined(_M_X64)
    {
        CONTEXT ctx = *ep->ContextRecord; STACKFRAME64 sf; int n;
        SymSetOptions(SYMOPT_LOAD_LINES | SYMOPT_UNDNAME); SymInitialize(pr, NULL, TRUE);
        memset(&sf, 0, sizeof sf);
        sf.AddrPC.Offset = ctx.Rip; sf.AddrPC.Mode = AddrModeFlat; sf.AddrFrame.Offset = ctx.Rbp; sf.AddrFrame.Mode = AddrModeFlat;
        sf.AddrStack.Offset = ctx.Rsp; sf.AddrStack.Mode = AddrModeFlat;
        for (n = 0; n < 24 && StackWalk64(IMAGE_FILE_MACHINE_AMD64, pr, th, &sf, &ctx, NULL, SymFunctionTableAccess64, SymGetModuleBase64, NULL); n++) {
            char sb[sizeof(SYMBOL_INFO) + 256]; SYMBOL_INFO *si = (SYMBOL_INFO *)sb; DWORD64 d = 0; IMAGEHLP_LINE64 ln; DWORD dl = 0;
            memset(sb, 0, sizeof sb); si->SizeOfStruct = sizeof(SYMBOL_INFO); si->MaxNameLen = 255;
            memset(&ln, 0, sizeof ln); ln.SizeOfStruct = sizeof ln;
            printf("  #%-2d m5_host.exe+0x%llX %s", n, (unsigned long long)(sf.AddrPC.Offset - (DWORD64)base), SymFromAddr(pr, sf.AddrPC.Offset, &d, si) ? si->Name : "?");
            if (SymGetLineFromAddr64(pr, sf.AddrPC.Offset, &dl, &ln)) printf("  (%s:%lu)", ln.FileName, (unsigned long)ln.LineNumber);
            printf("\n");
        }
    }
#endif
    printf("please include this output and the log in a bug report\n");
    fflush(stdout);
    return EXCEPTION_EXECUTE_HANDLER;
}
#endif
#define M4_T_BD      0x82

typedef struct {
    char name[256];
    uint8_t *stream; long slen;
    uint32_t *out; long nout;
    uint32_t *blk; int nblk;
    long rate, bits, wpf, frames; int expect_refuse;
    uint32_t crc_cons, crc_data; int have_crcs;   /* .wv cases: the expected CRCs computed while preparing (out == NULL) */
    int is_dsd;                                  /* DSD: the load is the DSD block decoder's busy time per PCM frame */
    uint32_t *pcm; double audio_s;          /* gapless: expected left-justified L/R words of all tracks (NULL = derive from out/bits/wpf); length of the audio in seconds */
    double t0_s;                            /* --start-s: where in the file the audio starts (for the position display) */
    int nparts; long *part_end; const char **part_name;   /* gapless: frames played at the end of each track (LONG_MAX: not known yet), and its name */
    int gen_active;                         /* a .wv file still being prepared while it plays */
    int no_crcs;                            /* --device: no reference decode, so no expected consumer / decoder output CRCs */
} m4_case_t;
static double g_start_s = 0, g_len_s = 0;   /* --start-s / --length-s: play only that part of each file (sample-accurate) */

static uint8_t *hex_bytes(const char *path, long *n) {
    FILE *f = fopen(path, "r"); long cap = 1 << 16, k = 0; uint8_t *b; unsigned v;
    if (!f) return NULL;
    b = (uint8_t *)malloc((size_t)cap);
    while (fscanf(f, "%x", &v) == 1) { if (k == cap) { cap *= 2; b = (uint8_t *)realloc(b, (size_t)cap); } b[k++] = (uint8_t)v; }
    fclose(f); *n = k; return b;
}
static uint32_t *hex_words(const char *path, long *n) {
    FILE *f = fopen(path, "r"); long cap = 1 << 16, k = 0; uint32_t *b; unsigned v;
    if (!f) return NULL;
    b = (uint32_t *)malloc((size_t)cap * 4);
    while (fscanf(f, "%x", &v) == 1) { if (k == cap) { cap *= 2; b = (uint32_t *)realloc(b, (size_t)cap * 4); } b[k++] = v; }
    fclose(f); *n = k; return b;
}
static int is_wv(const char *s) { size_t n = strlen(s); return n > 3 && (s[n - 3] == '.') && (s[n - 2] | 32) == 'w' && (s[n - 1] | 32) == 'v'; }
static void print_gaps(const wvgen_result_t *r) {
    if (!r->ngap) return;
    printf("  note: %d gap(s) of missing blocks, %.2f s in all, at %s: %s\n", r->ngap, r->gap_s, r->gaps,
           r->gap_sil ? "played as silence" : "skipped (the track plays that much shorter)");
}
/* a .wv file: run the stream generator in memory. Playing (g_inc), only the first part is prepared here (about 1 MB of stream,
   a fraction of a second); the play loop prepares the rest while it plays (prep_more), so playback starts at once whatever the
   length of the file. Otherwise (and with --gapless / --prepare-first) the whole file is prepared first. */
#define PREP_FIRST_BYTES (1L << 20)
static wvgen_result_t g_gres;      /* the file being prepared while it plays */
static int64_t g_prep_t0; static double g_prep_s;
static void case_from_res(m4_case_t *c, const wvgen_result_t *r, int final) {
    c->stream = r->stream; c->slen = r->slen; c->blk = r->blk; c->nblk = r->nblk;
    c->rate = r->rate; c->bits = r->bits; c->wpf = r->wpf; c->is_dsd = r->is_dsd;
    c->t0_s = g_start_s; c->no_crcs = r->no_crcs;       /* known from the start (the device builder): BLOCK_DONE records arrive while preparing */
    if (final) {
        c->out = r->out; c->nout = r->nout; c->crc_cons = r->crc_consumer; c->crc_data = r->crc_data; c->have_crcs = 1; c->no_crcs = r->no_crcs;
        c->frames = r->frames; c->audio_s = c->rate > 0 ? (double)c->frames / (double)c->rate : 0; c->gen_active = 0;
    } else c->gen_active = 1;
}
static void print_prep(const char *path, const m4_case_t *c, const wvgen_result_t *r, double secs) {
    char len[48], when[96], chk[64];
    if (r->done) { snprintf(len, sizeof len, "%.2f s", c->audio_s); snprintf(when, sizeof when, "prepared in %.2f s", secs); }
    else { snprintf(len, sizeof len, "length known when prepared"); snprintf(when, sizeof when, "first part prepared in %.2f s, the rest while it plays", secs); }
    if (r->is_dsd) {
        printf("%s: DSD%d %s, %s; %s%d blocks (raw %d, fast %d, high %d)%s; %s %ld Hz %s; %s%ld stream bytes (%s)\n", path,
               64 << (r->dsd_mult_log2 - 2), r->channels == 1 ? "mono" : "stereo", len, r->done ? "" : "so far ", c->nblk, r->dsd_modes[0], r->dsd_modes[1], r->dsd_modes[3],
               r->dsd_bad ? ", some blocks damaged (bad CRC / undecodable; muted from the error on)" : "", r->dsd_native ? "native DSD on the jack, words of 32 DSD bits at" : "PCM out", c->rate,
               r->dsd_native ? "per channel" : "24-bit", r->done ? "" : "so far ", c->slen, when);
        return;
    }
    if (r->nsmall) snprintf(chk, sizeof chk, "%d-frame chunks (%d block(s) need smaller ones, down to %d)", r->chunk, r->nsmall, r->chunk_min);
    else snprintf(chk, sizeof chk, "%d-frame chunks", r->chunk);
    printf("%s: %ld Hz, %ld-bit, %d channel(s)%s%s, %s; %s%d blocks, %s, %s%ld stream bytes (%s)\n", path, c->rate, c->bits,
           r->channels, r->hybrid ? ", hybrid" : "", r->is_float ? ", float (played as 24-bit)" : "", len, r->done ? "" : "so far ", c->nblk, chk,
           r->done ? "" : "so far ", c->slen, when);
    if (r->channels > 2) printf("  (multichannel file: the first channel pair is played)\n");
    if (r->wvc)
        printf("  correction file: %s%d block(s) lossless (%ld correction bytes)%s\n", r->done ? "" : "so far ", r->wvc_used, r->wvc_bytes,
               (r->wvc_missing || r->wvc_bad) ? "" : ", every block");
    if (r->wvc && (r->wvc_missing || r->wvc_bad))
        printf("  correction file: %d block(s) played LOSSY (%d without a matching .wvc block, %d with a damaged one)\n", r->wvc_missing + r->wvc_bad, r->wvc_missing, r->wvc_bad);
    if (r->hybrid && !r->wvc && !g_wvc_on && !g_no_wvc && !r->is_dsd) {
        size_t n = strlen(path); char cn[1040]; FILE *cf;
        snprintf(cn, sizeof cn, "%sc", path);
        if (n < 1000 && (cf = fopen(cn, "rb"))) {
            fclose(cf);
            printf("  note: %s exists, but this bitstream cannot decode correction files (STATUS capability bit 8): playing the .wv lossy\n", cn);
        }
    }
}
/* the end of a preparation (now, or later while playing): notes about the file */
static void print_prep_notes(const wvgen_result_t *r) {
    print_gaps(r);
    if (r->msg[0]) printf("  note: %s; the blocks before it are played\n", r->msg);
}
static int load_wv(m4_case_t *c, const char *path) {
    wvgen_result_t r; int rc;
    memset(c, 0, sizeof *c); snprintf(c->name, sizeof c->name, "%s", path);
    printf("%s: preparing ...\n", path); fflush(stdout);
    g_prep_t0 = m2_now_us();
    if (g_inc) {
        int m = 0;
        rc = gen_inc_call(0, path, &g_gres, 0);
        if (!rc) {
            do m = gen_inc_call(1, path, &g_gres, PREP_FIRST_BYTES); while (m == 0 && g_gres.slen < PREP_FIRST_BYTES);
            if (m < 0) rc = g_gres.fail ? g_gres.fail : 1;
        }
        r = g_gres;
        if (!rc && m == 0 && !r.is_dsd && r.wpf == 0) {      /* unclear words per frame (the CONFIG would be refused): prepare it all */
            do m = gen_inc_call(1, path, &g_gres, 1L << 30); while (m == 0);
            if (m < 0) rc = g_gres.fail ? g_gres.fail : 1;
            r = g_gres;
        }
    } else rc = wvgen_guarded(path, &r);
    if (rc) {
        int unsup = strstr(r.msg, "not supported") != NULL;
        { const char *m = strstr(r.msg, ": "); snprintf(g_load_msg, sizeof g_load_msg, "%s", (m && !strncmp(r.msg, path, strlen(path))) ? m + 2 : r.msg); }
        printf("%s: %s: %s\n", path, unsup ? "SKIPPED" : "cannot be played", r.msg);
        return unsup ? -1 : 0;
    }
    case_from_res(c, &r, r.done || !g_inc);
    g_prep_s = (m2_now_us() - g_prep_t0) / 1e6;
    print_prep(path, c, &r, g_prep_s);
    if (r.done || !g_inc) print_prep_notes(&r);
    if (r.is_dsd && r.dsd_mult_log2 >= 4 && g_dsd_send && g_caps_known && !(g_caps & CAP_DSD256)) {
        /* DSD256: only a 75 MHz bitstream decodes it in real time (STATUS capability bit 7) */
        snprintf(g_load_msg, sizeof g_load_msg, "DSD256 needs a 75 MHz bitstream (STATUS capability bit 7); this one would stall");
        printf("%s: SKIPPED: %s\n", path, g_load_msg);
        if (!c->gen_active) { free(r.stream); free(r.out); }
        free(r.blk); if (c->gen_active) memset(&g_gres, 0, sizeof g_gres);
        return -1;
    }
    if (r.is_dsd && !g_dsd_send) {          /* the FPGA has no DSD decoder yet: a DSD stream would be misread as PCM */
        snprintf(g_load_msg, sizeof g_load_msg, "DSD%d: prepared and checked on the PC; skipped (--dsd-skip)", 64 << (r.dsd_mult_log2 - 2));
        printf("%s: SKIPPED: %s\n", path, g_load_msg);
        if (!c->gen_active) { free(r.stream); free(r.out); }
        free(r.blk); if (c->gen_active) memset(&g_gres, 0, sizeof g_gres);
        return -1;
    }
    return 1;
}
static int load_case(m4_case_t *c, const char *pre) {
    char p[512]; long n; long nb;
    if (is_wv(pre)) return load_wv(c, pre);
    memset(c, 0, sizeof *c); snprintf(c->name, sizeof c->name, "%s", pre);
    snprintf(p, sizeof p, "%s.stream.hex", pre); c->stream = hex_bytes(p, &c->slen);
    snprintf(p, sizeof p, "%s.out.hex", pre);    c->out = hex_words(p, &c->nout);
    snprintf(p, sizeof p, "%s.blk.hex", pre);    c->blk = hex_words(p, &nb); c->nblk = (int)(nb / 4);
    (void)n;
    snprintf(p, sizeof p, "%s.info", pre);
    { FILE *f = fopen(p, "r"); char line[128]; if (f) { while (fgets(line, sizeof line, f)) { long v; if (sscanf(line, "rate=%ld", &v) == 1) c->rate = v; else if (sscanf(line, "bits=%ld", &v) == 1) c->bits = v;
        else if (sscanf(line, "wpf=%ld", &v) == 1) c->wpf = v; else if (sscanf(line, "frames=%ld", &v) == 1) c->frames = v; } fclose(f); } }
    c->audio_s = c->rate > 0 ? (double)c->frames / (double)c->rate : 0;
    if (c->rate <= 0 || c->bits <= 0) { fprintf(stderr, "%s.info lacks rate/bits (regenerate with gen_m5_cases.py)\n", pre); return 0; }
    if (!c->stream || !c->out || !c->blk) { fprintf(stderr, "cannot read %s.{stream,out,blk}.hex\n", pre); return 0; }
    return 1;
}

/* per BLOCK frame sent (in order): its payload and the CRC-32 of the header bytes stream_decoder loads (120 + 80 * nterms;
   0 = not a PCM block header, not checked) -- set by build_sender, checked against BLOCK_DONE's diagnostics */
static const uint8_t **g_bpl; static uint32_t *g_bhcrc, *g_bccrc; static int *g_bhok, *g_bcok; static long g_nb;   /* g_bccrc: first-chunk copy CRC */

/* ---------------- PLAY checker ---------------- */
typedef struct {
    const m4_case_t *c;
    int bd_seen, bd_bad_fields, bd_selfbad;   /* bd_selfbad: --device, blocks that failed their own WavPack checksum */ long bd_extra, up_seq_err; int exp_bd_seq;
    int have_status, have_play; m2_status_t st; long n_status;
    int64_t r_t0, r_t1; uint32_t r_f0, r_f1; int r_have;   /* playback rate measured from the consumer frame counter */
    int chk_bd_diag; long bd_hdr_bad, bd_copy_bad, bd_muted, bd_retried;  /* bd_retried: blocks with BLOCK_DONE flag 0x40 (a chunk decoded again smaller) */                     /* BLOCK_DONE diagnostics (capability bit 5) */
    uint32_t buf_crc, exp_buf_crc; int have_buf_crc, chk_buf_crc;   /* buffer CRC (STATUS [76:79]): the compressed bytes as the decoder read them back */
    uint32_t buf2_crc, data2_crc, cons2, exp_buf2_crc; long exp_data2; int have2; long bd_lossless;   /* FIFO 2 (STATUS [80:95]); blocks with BLOCK_DONE 0x80 */
    uint32_t p_frames, p_crc, p_under, p_pushed, p_work, p_maxc; int have_work; double p_work64;   /* p_work unwrapped (32-bit counter, 114 s at 37.5 MHz) */ unsigned p_level, p_min, p_flags, p_div, p_bits, p_ch;
} m4_up_t;
static int g_under_ok = 0;
static int g_prep_live = 0;          /* this file was being prepared while it played */
static uint32_t g_under_prep = 0;    /* underruns counted while it was still being prepared */
static uint32_t g_max_fill = 0;     /* peak of the FPGA's buffered-compressed-bytes counter seen in STATUS (SDRAM builds show megabytes here) */
static double g_skip_s = -1;   /* --skip-after-s S: abandon the FIRST case S seconds into its playback (a track skip); the next case's RESET must flush everything */
static double g_stall_at_s = -1, g_stall_s = 0, g_stall_every_s = 0;   /* --stall-at S --stall-for S [--stall-every S]: the PC stops sending (a simulated Windows hiccup) */
static int g_gapless = 0;          /* --gapless: join tracks across folders too; with --prepare-first: the old gapless mode (all the given cases as ONE
                                      stream, every track prepared before playing) */
static int g_no_gapless = 0;       /* --no-gapless: every track in its own stream (a RESET before each) */
static int g_old_gapless = 0;      /* --gapless --prepare-first */
static int g_check_device = 0;     /* --check-device FILE.wv | FOLDER ...: the device builder's stream == the checking generator's? (no board) */
static int g_volume = -1;          /* --volume N: jack attenuation step 0..23 (0 = loudest); -1 = leave the board's setting */
static long g_rate_override = 0;   /* --rate N: declare this sample rate in CONFIG instead of the file's (decoder load test: plays the same data faster) */
static double g_mhz = 37.5;     /* main clock of the bitstream (37.5 default build; use --mhz 25 for a 25 MHz build), for the decoder load figure */

static void up_init(m4_up_t *u, const m4_case_t *c) { memset(u, 0, sizeof *u); u->c = c; }

static void up_frame(m4_up_t *u, int64_t now, const m2_frame_t *fr, m2_sender_t *snd) {
    snprintf(g_crumb, sizeof g_crumb, "handling an uplink frame from the board (type %02X, %u bytes; %d BLOCK_DONE so far)", fr->type, fr->len, u->bd_seen);
    if (fr->type == M2_T_STATUS && fr->len >= M2_STATUS_LEN) {
        m2_status_decode(fr->pl, &u->st); u->have_status = 1; u->n_status++;
        if (fr->len >= 64) {
            const uint8_t *q = fr->pl + 40;
            u->p_frames = m2_get32(q); u->p_crc = m2_get32(q + 4); u->p_under = m2_get32(q + 8);
            u->p_level = q[12] | (q[13] << 8); u->p_min = q[14] | (q[15] << 8); u->p_flags = q[16]; u->p_div = q[17]; u->p_bits = q[18]; u->p_ch = q[19];
            u->p_pushed = m2_get32(q + 20); u->have_play = 1;
            if (fr->len >= 80) { u->buf_crc = m2_get32(fr->pl + 76); u->have_buf_crc = 1; }
            if (fr->len >= M5_STATUS_LEN_WVC) { u->cons2 = m2_get32(fr->pl + 80); u->data2_crc = m2_get32(fr->pl + 88); u->buf2_crc = m2_get32(fr->pl + 92); u->have2 = 1; }
            /* only this run's STATUS frames: one sent before the RESET took effect still shows the previous run's counters */
            if ((!snd || snd->reset_confirmed) && u->p_frames != 0 && (!u->r_have || u->p_frames > u->r_f1)) {
                if (!u->r_have) { u->r_have = 1; u->r_t0 = now; u->r_f0 = u->p_frames; }
                u->r_t1 = now; u->r_f1 = u->p_frames;
            }
            /* The work counter likewise only from this run's STATUS frames: a previous run's value taken as the base made the
               difference wrap when the FPGA cleared the counter (+2^32 clocks, e.g. 856 instead of 110 clocks per frame). */
            if (fr->len >= 72 && (!snd || snd->reset_confirmed)) {
                uint32_t w = m2_get32(q + 24);
                u->p_work64 = u->have_work ? u->p_work64 + (double)(uint32_t)(w - u->p_work) : (double)w;
                u->p_work = w; u->p_maxc = m2_get32(q + 28); u->have_work = 1;
            }
        }
        if (snd) {
            snd->st_have2 = fr->len >= M5_STATUS_LEN_WVC; snd->st_cons2 = snd->st_have2 ? m2_get32(fr->pl + 80) : 0;
            m2s_on_status(snd, now, &u->st);
        }
    } else if (snd && !snd->reset_confirmed) {
        /* uplink frames before the RESET confirmation belong to the previous run: ignore */
    } else if (fr->type == M4_T_BD && fr->len >= 16) {
        int i = u->bd_seen;
        if (i == 0)
            printf("  first BLOCK_DONE: %u bytes%s\n", fr->len, fr->len >= 32 ? (u->chk_bd_diag ? " (diagnostics checked)" : " (diagnostics present but capability bit 5 not seen: NOT checked)")
                                                                    : (u->chk_bd_diag ? " (capability bit 5 set but no diagnostics fields: NOT checked)" : " (no diagnostics)"));
        if (fr->seq != (uint16_t)u->exp_bd_seq) u->up_seq_err++;
        u->exp_bd_seq = fr->seq + 1;
        if (i < u->c->nblk) {
            const uint32_t *e = &u->c->blk[4 * i];
            /* flag 0x40 (chunk retried): expected exactly when the checking generator predicts it (--chunk N); the device builder
               cannot know in advance, so there it is information only */
            uint32_t gfl = m2_get32(fr->pl + 4), xfl = u->c->no_crcs ? (gfl & 0x40u) | (e[1] & ~0x40u) : e[1];
            if (gfl & 0x40u) u->bd_retried++;
            if (gfl & M5_BD_LOSSLESS) u->bd_lossless++;
            /* a damaged block may be reported as 0x02 (error) or 0x04 (mute): both mean it was silenced, and its decoder checksum then
               covers only part of the block, so only the label and the checksum may differ */
            int dmg = (gfl & 6u) && (xfl & 6u) && (gfl & ~6u) == (xfl & ~6u);
            /* --device: the builder does not decode, so it expects every block good; a block the FPGA found failing its own WavPack
               checksum (CRC mismatch 0x01, error 0x02, muted 0x04) is either damaged in the file or decoded wrongly, and only the
               checking path can tell which */
            int selfbad = u->c->no_crcs && (gfl & 7u) && (gfl & ~7u) == (xfl & ~7u) && m2_get32(fr->pl) == e[0] && m2_get32(fr->pl + 12) == e[3];
            if (selfbad) {
                u->bd_selfbad++;
                printf("  BLOCK %d: failed its own WavPack checksum (flags %02X): damaged in the file, or decoded wrongly - --device cannot tell;\n"
                       "  run without --device to check\n", i, gfl & 0xFF);
            } else if (m2_get32(fr->pl) != e[0] || (!dmg && (gfl != xfl || m2_get32(fr->pl + 8) != e[2])) || m2_get32(fr->pl + 12) != e[3]) {
                u->bd_bad_fields++;
                printf("  BLOCK_DONE %d mismatch: got idx %u flags %08X crc %08X frames %u | expected idx %u flags %08X crc %08X frames %u\n", i,
                       m2_get32(fr->pl), m2_get32(fr->pl + 4), m2_get32(fr->pl + 8), m2_get32(fr->pl + 12), e[0], e[1], e[2], e[3]);
                { int b; printf("  BLOCK_DONE %d raw (%u bytes):", i, fr->len); for (b = 0; b < fr->len && b < 64; b++) printf("%s%02X", (b % 4) ? "" : " ", fr->pl[b]); printf("\n"); }
            }
        } else u->bd_extra++;
        if (u->chk_bd_diag && fr->len >= 32 && i < g_nb) {
            uint32_t fl = m2_get32(fr->pl + 4), hc = m2_get32(fr->pl + 16), mp = m2_get32(fr->pl + 20), mv = m2_get32(fr->pl + 24), cc = m2_get32(fr->pl + 28);
            int hok = !g_bhok[i] || hc == g_bhcrc[i], cok = !g_bcok[i] || cc == g_bccrc[i];
            if (!cok) {
                u->bd_copy_bad++;
                printf("  BLOCK %d: COMPRESSED DATA DAMAGED between the buffer and the decoder core: the first chunk's bytes as copied into the core\n"
                       "  differ from those sent (copy CRC %08X, expected %08X)\n", i, cc, g_bccrc[i]);
            }
            if (!hok) {
                u->bd_hdr_bad++;
                printf("  BLOCK %d: HEADER DAMAGED on its way into the decoder: the header bytes it loaded differ from those sent (header CRC %08X,\n"
                       "  expected %08X) - a fault in the on-chip descriptor queue / its read path, not in the compressed data\n", i, hc, g_bhcrc[i]);
            }
            if ((fl & ~0xC4u) && !(fl & 0x28u) && i < u->c->nblk && (fl & 6u) && (u->c->blk[4 * i + 1] & 6u))
                printf("  BLOCK %d: damaged in the file and silenced (flags %02X), as predicted\n", i, fl & 0xFF);
            else if ((fl & ~0xC4u) && !(fl & 0x28u) && !u->c->no_crcs)      /* CRC mismatch / core error / hang, not muted (0x40 retried and 0x80 lossless are information): say what arrived intact */
                printf("  BLOCK %d: decoded wrongly (flags %02X); header %s, first chunk's data %s - the inputs reached the core %s\n", i, fl & 0xFF,
                       !g_bhok[i] ? "not checked" : hok ? "arrived intact" : "DAMAGED", !g_bcok[i] ? "not checked" : cok ? "arrived intact" : "DAMAGED",
                       (hok && cok) ? "intact, so the fault is inside the decoder core" : "damaged");
            if (fl & 4) {
                const uint8_t *h = g_bpl[i];
                u->bd_muted++;
                printf("  BLOCK %d: decoder MUTED at frame %u of the block on sample value %d (0x%08X); the block's mute limit is %d;\n"
                       "  header %s, first chunk's data %s\n", i, mp, (int32_t)mv, mv, g_bhok[i] ? (int32_t)m2_get32(h + 92) : 0,
                       !g_bhok[i] ? "not checked" : hok ? "arrived intact" : "DAMAGED", !g_bcok[i] ? "not checked" : cok ? "arrived intact" : "DAMAGED");
            }
        }
        u->bd_seen++;
    }
}

/* flag bits of play_flags: 0 play_mode, 1 cfg_ok, 2 cfg_refused, 3 play_en, 4 consumer done, 5 fin, 6 ring overflow, 7 total known */
static uint32_t expected_consumer_crc(const m4_case_t *c) {
    uint32_t crc = 0xFFFFFFFFu; long i;
    if (!c->out && !c->pcm && c->have_crcs) return c->crc_cons;
    for (i = 0; i < c->frames; i++) {
        uint32_t l, r; int k;
        if (c->pcm) { l = c->pcm[2 * i]; r = c->pcm[2 * i + 1]; }
        else if (c->wpf == 2) { l = c->out[2 * i] << (32 - c->bits); r = c->out[2 * i + 1] << (32 - c->bits); }
        else { l = c->out[i] << (32 - c->bits); r = l; }
        for (k = 0; k < 4; k++) crc = m2_crc32_update(crc, (uint8_t)(l >> (8 * k)));
        for (k = 0; k < 4; k++) crc = m2_crc32_update(crc, (uint8_t)(r >> (8 * k)));
    }
    return crc;
}
static uint32_t expected_data_crc(const m4_case_t *c) {
    uint32_t crc = 0xFFFFFFFFu; long i; int k;
    if (!c->out && c->have_crcs) return c->crc_data;
    for (i = 0; i < c->nout; i++) for (k = 0; k < 4; k++) crc = m2_crc32_update(crc, (uint8_t)(c->out[i] >> (8 * k)));
    return crc;
}

static void print_load(const m4_up_t *u, const m4_case_t *c) {
    if (u->have_work && u->p_pushed) {
        double cpf = u->p_work64 / (double)u->p_pushed;
        double load = cpf * (double)c->rate / (g_mhz * 1e6) * 100.0;
        if (c->is_dsd)
            printf("  DECODER LOAD: DSD block decoder busy %.1f clocks per PCM frame  -> %.1f%% of a %.1f MHz clock at %ld Hz;  longest block %u clocks\n",
                   cpf, load, g_mhz, c->rate, u->p_maxc);
        else
        printf("  DECODER LOAD: %.1f clocks per frame (%.0f per sample)  -> %.1f%% of a %.1f MHz clock at %ld Hz;  longest single chunk %u clocks\n",
               cpf, cpf / (c->wpf > 0 ? c->wpf : 1), load, g_mhz, c->rate, u->p_maxc);
        if (load > 100.0) printf("  => the decoder cannot keep up with real time at this rate on this clock\n");
    }
}

static int up_verdict(m4_up_t *u, const char *label, double secs, long rx_crc_fail) {
    const m4_case_t *c = u->c; int ok = 1;
    if (!u->have_play) { printf("  no 64-byte STATUS received (FPGA bitstream is not m5_top?)\n"); printf("M5 FAIL %s\n", label); return 0; }
    if (rx_crc_fail) printf("  note: %ld uplink frames failed their CRC (STATUS/BLOCK_DONE repeat, so this is harmless unless a BLOCK_DONE was lost)\n", rx_crc_fail);
    printf("  FPGA: play_flags %02X  step_hi %u  bits %u  channels %u  consumer frames %u  underruns %u  ring level %u (min %u)  frames pushed %u\n",
           u->p_flags, u->p_div, u->p_bits, u->p_ch, u->p_frames, u->p_under, u->p_level, u->p_min, u->p_pushed);
    print_load(u, c);
    printf("  buffered compressed data: peak %u bytes\n", g_max_fill);
    if (u->r_have && u->r_t1 - u->r_t0 > 2000000 && c->rate > 0) {
        double fr = (double)(u->r_f1 - u->r_f0) / ((double)(u->r_t1 - u->r_t0) / 1e6);
        printf("  playback rate measured by the PC: %.0f frames/s over %.1f s (%.2f %% of the %ld Hz %s)\n", fr, (u->r_t1 - u->r_t0) / 1e6,
               100.0 * fr / (double)c->rate, c->rate, c->is_dsd && c->bits == 32 ? "native DSD frame rate" : "sample rate");
    }
    if (c->expect_refuse) {
        if (!(u->p_flags & 4)) { printf("  FPGA did not report the format as refused (play_flags %02X)\n", u->p_flags); ok = 0; }
        if (u->p_flags & 8) { printf("  FPGA started playing a format it should refuse\n"); ok = 0; }
        if (u->p_frames) { printf("  consumer saw %u frames of a refused format\n", u->p_frames); ok = 0; }
        printf("%s %s (format refused as expected)  %.2f s\n", ok ? "M5 PASS" : "M5 FAIL", label, secs);
        return ok;
    }
    {
        uint32_t ec = c->no_crcs ? 0 : expected_consumer_crc(c), dc = c->no_crcs ? 0 : expected_data_crc(c);
        if (u->p_flags & 4) { printf("  FPGA refused a format it should play\n"); ok = 0; }
        if (u->p_frames != (uint32_t)c->frames) { printf("  consumer frames %u, expected %ld\n", u->p_frames, c->frames); ok = 0; }
        if (u->p_pushed != (uint32_t)c->frames) { printf("  frames pushed to the ring %u, expected %ld\n", u->p_pushed, c->frames); ok = 0; }
        if (c->no_crcs) printf("  consumer and decoder output CRCs: not checked (--device: no reference decode); every block's own WavPack CRC was\n"
                               "  checked by the FPGA (BLOCK_DONE)\n");
        else if (u->p_crc != ec) { printf("  consumer CRC %08X, expected %08X\n", u->p_crc, ec); ok = 0; }
        if (u->p_under) {
            printf("  %u UNDERRUNS (the decoder did not keep up with real time, or the PC could not feed it fast enough)\n", u->p_under);
            if (g_prep_live && g_under_prep && !g_device)
                printf("  %u of them while the PC was still preparing the file (decoding every block to check the FPGA's output): the PC\n"
                       "  probably fell behind, not the FPGA. Try --device (no decode on the PC) or --prepare-first (prepare all, then play)\n", g_under_prep);
            if (!g_under_ok) ok = 0;
        }
        if (u->p_flags & 0x40) { printf("  audio ring overflowed\n"); ok = 0; }
        if (u->chk_buf_crc && u->have_buf_crc && u->buf_crc != u->exp_buf_crc) {
            printf("  BUFFER INTEGRITY: the compressed data the decoder read back from the FPGA's buffer memory differs from what the link\n"
                   "  delivered (buffer CRC %08X, expected %08X) - a buffer memory fault, not a decoder or link error\n", u->buf_crc, u->exp_buf_crc);
            ok = 0;
        } else if (u->chk_buf_crc && u->have_buf_crc)
            printf("  buffer CRC %08X matches: the compressed data came through the FPGA's buffer memory intact\n", u->buf_crc);
        else
            printf("  buffer CRC not checked (this bitstream does not report it)\n");
        if (u->chk_bd_diag) {
            if (u->bd_hdr_bad) { printf("  %ld block header(s) damaged inside the FPGA before decoding\n", u->bd_hdr_bad); ok = 0; }
            if (u->bd_copy_bad) { printf("  %ld block(s) whose first chunk reached the decoder core damaged\n", u->bd_copy_bad); ok = 0; }
            if (!u->bd_hdr_bad && !u->bd_copy_bad) printf("  block headers and first chunks: all arrived intact in the decoder core (CRCs checked)\n");
        }
        if (!c->no_crcs && u->st.data_crc != dc) { printf("  FPGA decoder output CRC %08X, expected %08X\n", u->st.data_crc, dc); ok = 0; }
        if ((u->st.desc_crc & 0xFFFF) != (uint32_t)c->nblk) { printf("  FPGA blocks_done %u, expected %d\n", u->st.desc_crc & 0xFFFF, c->nblk); ok = 0; }
        if (u->bd_seen != c->nblk) { printf("  %d BLOCK_DONE records received, expected %d\n", u->bd_seen, c->nblk); ok = 0; }
        if (u->bd_bad_fields || u->bd_extra) ok = 0;
        if (u->bd_selfbad) {
            printf("  %d block(s) failed their own WavPack checksum: damaged in the file, or decoded wrongly; --device cannot tell which,\n"
                   "  run without --device (the PC then decodes the file and predicts damaged blocks)\n", u->bd_selfbad);
            ok = 0;
        }
        if (u->bd_retried) printf("  %ld block(s) needed a chunk decoded again with fewer frames (the window was too small for %s): %s\n", u->bd_retried,
                                  g_chunk_req ? "the requested chunk size" : "512 frames", c->no_crcs ? "handled by the FPGA" : "as predicted, output checked");
        if (u->st.drop_ovf) { printf("  FPGA dropped %u frames for lack of space\n", u->st.drop_ovf); ok = 0; }
        if (u->exp_data2 > 0) {            /* correction data (FIFO 2) */
            if (!u->have2) { printf("  correction data sent (%ld bytes) but the FPGA reports no FIFO 2 (96-byte STATUS)\n", u->exp_data2); ok = 0; }
            else if (u->buf2_crc != u->exp_buf2_crc) {
                printf("  CORRECTION DATA: FIFO 2 buffer CRC %08X differs from the %ld bytes sent (%08X)\n", u->buf2_crc, u->exp_data2, u->exp_buf2_crc);
                ok = 0;
            } else if (u->data2_crc != u->exp_buf2_crc) {
                printf("  CORRECTION DATA: the decoder consumed different FIFO 2 bytes (CRC %08X) from the %ld bytes sent (%08X)\n", u->data2_crc, u->exp_data2, u->exp_buf2_crc);
                ok = 0;
            } else printf("  correction data: %ld bytes through FIFO 2 intact; %ld block(s) decoded lossless\n", u->exp_data2, u->bd_lossless);
        }
        printf("%s %s  %.2f s  %ld frames (%.2f s of audio)  %d blocks  min ring level %u\n", ok ? "M5 PASS" : "M5 FAIL", label, secs, c->frames,
               c->audio_s, c->nblk, u->p_min);
    }
    return ok;
}

/* ---------------- build the sender's frame list from the generator's stream ----------------
   Frames are added as the stream grows (a .wv file that is still being prepared while it plays): each part's stream is parsed
   from where the last call stopped, and the expected results that depend on the frames (data / descriptor CRCs, each block's
   header and first-chunk CRCs) are updated frame by frame. */
static struct {
    m2_rxp_t rx; long pos;                  /* parser of the current part's stream, bytes of it used */
    long cd, cs, cd2;                       /* DATA bytes / BLOCK frames / DATA2 bytes so far */
    int dok;                                /* PCM payload accounting still valid (a DSD descriptor ends it) */
    long cc_left; long cc_blk;              /* first-chunk copy CRC of the current PCM block: bytes still to take */
    long nbcap;
    int cfg_idx; uint8_t cfg7;              /* the last CONFIG queued: its index in the frame list and its words per frame */
} g_feed;
static void blk_arrays_room(long n) {
    if (n < g_feed.nbcap) return;
    {
        long c = g_feed.nbcap ? g_feed.nbcap * 2 : 1024, o = g_feed.nbcap;
        while (c <= n) c *= 2;
        g_bpl = (const uint8_t **)realloc((void *)g_bpl, (size_t)c * sizeof *g_bpl); g_bhcrc = (uint32_t *)realloc(g_bhcrc, (size_t)c * 4);
        g_bhok = (int *)realloc(g_bhok, (size_t)c * sizeof(int)); g_bccrc = (uint32_t *)realloc(g_bccrc, (size_t)c * 4); g_bcok = (int *)realloc(g_bcok, (size_t)c * sizeof(int));
        memset(g_bpl + o, 0, (size_t)(c - o) * sizeof *g_bpl); memset(g_bhcrc + o, 0, (size_t)(c - o) * 4); memset(g_bhok + o, 0, (size_t)(c - o) * sizeof(int));
        memset(g_bccrc + o, 0, (size_t)(c - o) * 4); memset(g_bcok + o, 0, (size_t)(c - o) * sizeof(int));
        g_feed.nbcap = c;
    }
}
/* payloads the board has acknowledged are never sent again (a rewind goes back at most to the last acknowledged frame), so they are
   freed as playback goes (a block descriptor only after its BLOCK_DONE, whose diagnostics read it): the memory stays at what is
   queued ahead of the board instead of growing with the length of the segment. */
static int g_freed_to = 0;
static void sender_release(m2_sender_t *s, int bd_seen) {
    while (g_freed_to < s->acked_idx) {
        m2_sf_t *f = &s->F[g_freed_to];
        if (f->type == M2_T_BLOCK && f->cum_desc >= bd_seen) break;
        free(f->pl); f->pl = NULL; g_freed_to++;
    }
}
static void sender_begin(m2_sender_t *s, uint16_t seq0, uint32_t cb, uint32_t db, int fifo_cap, int desc_max, int64_t rto) {
    {   int k; for (k = 0; k < s->nf; k++) free(s->F[k].pl); free(s->F); }      /* the previous case's frames */
    g_freed_to = 0;
    memset(s, 0, sizeof *s);
    s->seq0 = seq0; s->cons_base = cb; s->desc_base = db; s->fifo_cap = fifo_cap; s->desc_max = desc_max; s->rto = rto;
    s->rewound_e = -1; s->cons_seen = cb; s->desc_seen = db;
    s->exp_data_crc = 0xFFFFFFFFu; s->exp_desc_crc = 0xFFFFFFFFu;
    s->cons2_base = s->cons2_seen = cb + 0x1000u; s->fifo2_cap = g_fifo2 ? g_fifo2 : fifo_cap; s->exp_data2_crc = 0xFFFFFFFFu;
    free((void *)g_bpl); free(g_bhcrc); free(g_bhok); free(g_bccrc); free(g_bcok);
    g_bpl = NULL; g_bhcrc = NULL; g_bhok = NULL; g_bccrc = NULL; g_bcok = NULL; g_nb = 0;
    memset(&g_feed, 0, sizeof g_feed); g_feed.dok = 1;
}
static void sender_add(m2_sender_t *s, m4_case_t *c, uint8_t type, uint8_t *p, uint16_t len) {
    int j; m2_sf_t *f;
    m2s_add(s, type, p, len);
    f = &s->F[s->nf - 1]; f->cum_data = g_feed.cd; f->cum_desc = g_feed.cs; f->cum_data2 = g_feed.cd2;
    if (type == M2_T_DATA2) {           /* correction bytes: FIFO 2 */
        g_feed.cd2 += len;
        for (j = 0; j < len; j++) s->exp_data2_crc = m2_crc32_update(s->exp_data2_crc, p[j]);
    }
    if (type == M2_T_DATA) {
        g_feed.cd += len;
        for (j = 0; j < len; j++) s->exp_data_crc = m2_crc32_update(s->exp_data_crc, p[j]);
        if (g_feed.cc_left > 0) {            /* the first bytes of the current PCM block: its first-chunk copy CRC */
            long m = len < g_feed.cc_left ? len : g_feed.cc_left, k;
            for (k = 0; k < m; k++) g_bccrc[g_feed.cc_blk] = m2_crc32_update(g_bccrc[g_feed.cc_blk], p[k]);
            g_feed.cc_left -= m;
            if (g_feed.cc_left == 0) g_bcok[g_feed.cc_blk] = 1;
        }
    }
    if (type == M2_T_BLOCK) {
        long i = g_feed.cs; int n, nt;
        for (j = 0; j < len; j++) s->exp_desc_crc = m2_crc32_update(s->exp_desc_crc, p[j]);
        blk_arrays_room(i + 1);
        g_bpl[i] = p; g_feed.cc_left = 0;
        if (len >= 120) {
            long pb = (long)m2_get32(p + 12), m = pb > 4096 ? 4096 : pb;
            nt = p[88] & 31; n = 120 + 80 * nt;
            if (nt > 16 || n > len) n = 120;        /* (nt 0 is a valid block without terms; its correction extension is loaded too:) */
            else if ((p[91] & 0x40) && n + M5_DESC_WVC_EXT <= len) n += M5_DESC_WVC_EXT;   /* the decoder loads the correction extension too */
            g_bhcrc[i] = 0xFFFFFFFFu; for (j = 0; j < n; j++) g_bhcrc[i] = m2_crc32_update(g_bhcrc[i], p[j]);
            g_bhok[i] = 1;
            if (g_feed.dok && m2_get32(p + 4) != 0 && pb != 0) { g_bccrc[i] = 0xFFFFFFFFu; g_feed.cc_left = m; g_feed.cc_blk = i; }
        } else if (len != 24) g_feed.dok = 0;      /* a DSD descriptor: no PCM payload accounting after it */
        g_feed.cs++; g_nb = g_feed.cs;
    }
    /* find out whether the FPGA must refuse this CONFIG (float / int32-special / not 1..2 channels) */
    if (type == M2_T_CONFIG && len >= 9 && ((p[8] & 3) || p[7] == 0 || p[7] > 2)) c->expect_refuse = 1;
    if (type == M2_T_CONFIG && len >= 8) { g_feed.cfg_idx = s->nf - 1; g_feed.cfg7 = p[7]; }
    s->total_data = g_feed.cd; s->total_blocks = g_feed.cs; s->total_data2 = g_feed.cd2;
}
/* the frames of part pi's stream from where the last call stopped to slen (gapless: the tracks' streams are chained, no RESET
   between them, START only once, END only at the very end) */
static void sender_feed(m2_sender_t *s, m4_case_t *c, const uint8_t *stream, long slen, int pi, int np) {
    m2_frame_t fr; long i;
    for (i = g_feed.pos; i < slen; i++) {
        if (m2_rxp_step(&g_feed.rx, stream[i], &fr) == 1 && fr.type != M2_T_RESET) {      /* the sender makes its own RESET */
            uint8_t *p;
            if (fr.type == M2_T_CONTROL && fr.len >= 1 && fr.pl[0] == 1 && pi > 0) continue;
            if (fr.type == M2_T_CONTROL && fr.len >= 1 && fr.pl[0] == 5 && pi < np - 1) continue;
            p = (uint8_t *)malloc(fr.len ? fr.len : 1); memcpy(p, fr.pl, fr.len);
            sender_add(s, c, fr.type, p, fr.len);
            if (fr.type == M2_T_CONFIG && g_volume >= 0 && pi == 0) {      /* SET_VOLUME (CONTROL cmd 6) right after the first CONFIG */
                uint8_t *v = (uint8_t *)malloc(5); v[0] = 6; v[1] = (uint8_t)g_volume; v[2] = v[3] = v[4] = 0;
                sender_add(s, c, M2_T_CONTROL, v, 5);
            }
        }
    }
    g_feed.pos = slen;
}
/* a .wv file that is playing while it is prepared: keep about 4 MB of stream ahead of the sender, a few ms of decoding per call.
   1 = the preparation just finished (the case's expected results are now complete), -1 = it failed, 0 = otherwise */
#define PREP_LEAD_BYTES (4L << 20)
#define PREP_STEP_BYTES (16L << 10)
#define PREP_IDLE_LEAD (64L << 20)        /* in idle time: at most this far ahead (the memory the queued frames take) */
static int prep_more(m2_sender_t *snd, m4_case_t *c, int idle) {
    long lead; int m;
    if (!c->gen_active) return 0;
    lead = snd->total_data - (snd->next_idx < snd->nf ? snd->F[snd->next_idx].cum_data : snd->total_data);
    if ((lead >= PREP_LEAD_BYTES && !idle) || lead >= PREP_IDLE_LEAD) return 0;   /* far enough ahead: only in otherwise idle time */
    m = gen_inc_call(1, c->name, &g_gres, PREP_STEP_BYTES);
    sender_feed(snd, c, g_gres.stream, g_gres.slen, 0, 1);
    c->stream = g_gres.stream; c->slen = g_gres.slen; c->blk = g_gres.blk; c->nblk = g_gres.nblk;
    if (m < 0) {
        printf("  PREPARATION FAILED part-way (after %d blocks): %s\n", g_gres.nblk, g_gres.msg);
        snprintf(g_load_msg, sizeof g_load_msg, "%s", g_gres.msg);
        c->gen_active = 0; c->stream = NULL;            /* the generator's buffer */
        return -1;
    }
    if (m == 1) {
        wvgen_result_t r = g_gres;
        case_from_res(c, &r, 1);
        memset(&g_gres, 0, sizeof g_gres);             /* the buffers are the case's now */
        printf("  prepared while playing, in %.2f s: %.2f s of audio, %d blocks, %ld stream bytes, %ld output words%s\n",
               (m2_now_us() - g_prep_t0) / 1e6, c->audio_s, c->nblk, c->slen, c->nout,
               r.nsmall ? "" : "");
        if (r.nsmall) printf("  (%d block(s) need chunks smaller than %d frames, down to %d)\n", r.nsmall, r.chunk, r.chunk_min);
        print_prep_notes(&r);
        /* the generator corrects the CONFIG's words per frame at the end when the whole file disagrees with its first block */
        if (snd->nf > 0 && snd->F[g_feed.cfg_idx].type == M2_T_CONFIG && c->slen >= 8 + 6 + 16 && g_feed.cfg7 != c->stream[8 + 6 + 7]) {   /* (the stream's CONFIG is corrected) */
            if (snd->next_idx <= g_feed.cfg_idx && snd->F[g_feed.cfg_idx].pl) snd->F[g_feed.cfg_idx].pl[7] = g_feed.cfg7 = c->stream[8 + 6 + 7];
            else { printf("  the file's words per frame differ from its first block's (already sent): cannot be played this way (try --prepare-first)\n"); return -1; }
        }
        return 1;
    }
    return 0;
}
static void build_sender(m2_sender_t *s, m4_case_t *c, const m4_case_t *parts, int np, uint16_t seq0, uint32_t cb, uint32_t db, int fifo_cap, int desc_max, int64_t rto) {
    int pi;
    sender_begin(s, seq0, cb, db, fifo_cap, desc_max, rto);
    for (pi = 0; pi < np; pi++) {
        memset(&g_feed.rx, 0, sizeof g_feed.rx); g_feed.pos = 0;
        sender_feed(s, c, parts[pi].stream, parts[pi].slen, pi, np);
    }
}

/* ---------------- gapless segments ----------------
   A list plays as segments: a segment starts with a RESET and carries consecutive tracks with an identical CONFIG (sample rate,
   bits, channels, DSD mode) in one stream, so they join with no gap. Each track is prepared while the one before it plays; the
   next file is opened when the current one is prepared, and joins if its CONFIG matches (and, unless --gapless, it is in the
   same folder); otherwise the segment ends (END) and the next one starts with that file. The expected results run on across the
   tracks: BLOCK_DONE records appended, frame / word totals added, and the CRCs chained (the generator starts each track's CRCs
   from the previous track's final ones), so the checks are exactly those of one long file. */
static int g_join = 0;             /* join tracks into segments (the default when playing; --no-gapless / --prepare-first: off) */
static int g_join_dirs = 0;        /* --gapless: join across folders too */
static const char **g_files; static int g_nfiles;
static struct {
    int on;                        /* this segment may take more tracks */
    int tr_active;                 /* the current track is still being prepared */
    int ntr, cap; long *part_end; const char **part_name; int *part_ci;
    int ci;                        /* file of the current (last) track */
    int next_ci;                   /* first file of the next segment (once closed) */
    uint8_t cfg[16];               /* the segment's CONFIG */
    int cfg_frame;                 /* index in the sender's list of the current track's CONFIG */
    long blk_copied, blk_cap;      /* the current track's BLOCK_DONE records already in the case's list; capacity of the list */
    long frames0, nout0;           /* totals of the finished tracks */
    double audio0;
} g_seg;
static int same_dir(const char *a, const char *b) {
    const char *x = a + strlen(a), *y = b + strlen(b);
    while (x > a && x[-1] != '/' && x[-1] != '\\') x--;
    while (y > b && y[-1] != '/' && y[-1] != '\\') y--;
    return (x - a) == (y - b) && !strncmp(a, b, (size_t)(x - a));
}
static void seg_blk_append(m4_case_t *c, const uint32_t *src, long from, long to) {
    long n = c->nblk + (to - from);
    if (n > g_seg.blk_cap) { g_seg.blk_cap = n * 2 + 1024; c->blk = (uint32_t *)realloc(c->blk, (size_t)g_seg.blk_cap * 16); }
    if (to > from) memcpy(c->blk + 4 * (size_t)c->nblk, src + 4 * (size_t)from, (size_t)(to - from) * 16);
    c->nblk = (int)n;
}
static void seg_add_track(int ci) {
    if (g_seg.ntr == g_seg.cap) {
        g_seg.cap = g_seg.cap ? g_seg.cap * 2 : 16;
        g_seg.part_end = (long *)realloc(g_seg.part_end, (size_t)g_seg.cap * sizeof(long));
        g_seg.part_name = (const char **)realloc((void *)g_seg.part_name, (size_t)g_seg.cap * sizeof(char *));
        g_seg.part_ci = (int *)realloc(g_seg.part_ci, (size_t)g_seg.cap * sizeof(int));
    }
    g_seg.part_end[g_seg.ntr] = LONG_MAX; g_seg.part_name[g_seg.ntr] = g_files[ci]; g_seg.part_ci[g_seg.ntr] = ci; g_seg.ntr++;
    g_seg.ci = ci;
}
static int find_cfg(const m2_sender_t *snd, int from) {
    int k; for (k = from; k < snd->nf; k++) if (snd->F[k].type == M2_T_CONFIG) return k;
    return -1;
}
/* the case now holds every track of the segment: END, final name and totals. 1 = closed */
static int seg_close(m2_sender_t *snd, m4_case_t *c, int next_ci, const char *why) {
    uint8_t *e = (uint8_t *)malloc(5); e[0] = 5; e[1] = e[2] = e[3] = e[4] = 0;
    sender_add(snd, c, M2_T_CONTROL, e, 5);
    g_seg.next_ci = next_ci; g_seg.on = 0; c->gen_active = 0;
    c->frames = g_seg.frames0; c->nout = g_seg.nout0; c->audio_s = g_seg.audio0;
    c->nparts = g_seg.ntr; c->part_end = g_seg.part_end; c->part_name = g_seg.part_name;
    if (g_seg.ntr > 1) {
        snprintf(c->name, sizeof c->name, "gapless segment of %d tracks: %s ... %s", g_seg.ntr, g_seg.part_name[0], g_seg.part_name[g_seg.ntr - 1]);
        printf("  segment complete (%s): %d tracks, %.2f s of audio, %d blocks\n", why, g_seg.ntr, c->audio_s, c->nblk);
    }
    return 1;
}
/* the current track has been prepared: its totals and CRCs (chained) join the case's */
static int seg_track_done(m2_sender_t *snd, m4_case_t *c, wvgen_result_t *r) {
    seg_blk_append(c, r->blk, g_seg.blk_copied, r->nblk); g_seg.blk_copied = r->nblk;
    g_seg.frames0 += r->frames; g_seg.nout0 += r->nout; g_seg.audio0 += r->rate > 0 ? (double)r->frames / (double)r->rate : 0;
    g_seg.part_end[g_seg.ntr - 1] = g_seg.frames0;
    c->crc_cons = r->crc_consumer; c->crc_data = r->crc_data; c->have_crcs = 1; c->no_crcs = r->no_crcs;
    c->frames = g_seg.frames0; c->nout = g_seg.nout0; c->audio_s = g_seg.audio0;
    c->nparts = g_seg.ntr; c->part_end = g_seg.part_end; c->part_name = g_seg.part_name;
    /* the generator corrects the CONFIG's words per frame at the end when the whole file disagrees with its first block */
    if (g_seg.cfg_frame >= 0 && r->slen >= 8 + 6 + 16 && g_feed.cfg7 != r->stream[8 + 6 + 7]) {
        if (snd->next_idx <= g_seg.cfg_frame && snd->F[g_seg.cfg_frame].pl && g_seg.ntr == 1) { snd->F[g_seg.cfg_frame].pl[7] = g_feed.cfg7 = r->stream[8 + 6 + 7]; g_seg.cfg[7] = r->stream[8 + 6 + 7]; }
        else { printf("  %s: its words per frame differ from its first block's (already sent): cannot be played this way (try --prepare-first)\n", g_files[g_seg.ci]); return -1; }
    }
    if (g_seg.ntr > 1 || r->nsmall || r->ngap || r->msg[0])
        printf("  track %d prepared: %s, %.2f s, %d blocks%s\n", g_seg.ntr, g_files[g_seg.ci], r->rate > 0 ? (double)r->frames / (double)r->rate : 0, r->nblk,
               g_seg.ntr == 1 ? "" : " (joined without a gap)");
    if (r->nsmall) printf("  (%d block(s) need chunks smaller than %d frames, down to %d)\n", r->nsmall, r->chunk, r->chunk_min);
    print_prep_notes(r);
    free(r->stream); free(r->out); free(r->blk); memset(&g_gres, 0, sizeof g_gres);
    g_seg.tr_active = 0;
    return 0;
}
/* start a segment with the case just loaded (load_wv) and fed (build_sender) */
static void seg_start(m2_sender_t *snd, m4_case_t *c, int ci) {
    uint32_t *own; int k;
    free(g_seg.part_end); free((void *)g_seg.part_name); free(g_seg.part_ci);
    memset(&g_seg, 0, sizeof g_seg);
    g_seg.on = 1; g_seg.next_ci = ci + 1;
    seg_add_track(ci);
    k = find_cfg(snd, 0); g_seg.cfg_frame = k;
    if (k >= 0 && snd->F[k].len >= 16) memcpy(g_seg.cfg, snd->F[k].pl, 16);
    own = (uint32_t *)malloc((size_t)(c->nblk + 1024) * 16); g_seg.blk_cap = c->nblk + 1024;
    if (c->nblk) memcpy(own, c->blk, (size_t)c->nblk * 16);
    g_seg.blk_copied = c->nblk;
    if (c->gen_active) { g_seg.tr_active = 1; c->stream = NULL; c->blk = own; }       /* the stream / blocks are still the generator's */
    else {                                                                         /* prepared in one go (a short file) */
        wvgen_result_t r; memset(&r, 0, sizeof r);
        r.stream = c->stream; r.slen = c->slen; r.blk = c->blk; r.nblk = c->nblk; r.frames = c->frames; r.nout = c->nout; r.rate = c->rate;
        r.crc_consumer = c->crc_cons; r.crc_data = c->crc_data; r.no_crcs = c->no_crcs;
        c->stream = NULL; c->blk = own; c->nblk = 0; g_seg.blk_copied = 0;
        g_gres = r;                    /* seg_track_done frees these */
        seg_track_done(snd, c, &g_gres);
        c->gen_active = 1;             /* the segment is still open */
    }
}
/* a little more of the segment: the current track, or the next file. 1 = the segment is now complete, -1 = failed, 0 = otherwise */
static int seg_more(m2_sender_t *snd, m4_case_t *c, int idle) {
    long lead; int m;
    if (!c->gen_active) return 0;
    lead = snd->total_data - (snd->next_idx < snd->nf ? snd->F[snd->next_idx].cum_data : snd->total_data);
    if ((lead >= PREP_LEAD_BYTES && !idle) || lead >= PREP_IDLE_LEAD) return 0;
    if (g_seg.tr_active) {
        m = gen_inc_call(1, g_files[g_seg.ci], &g_gres, PREP_STEP_BYTES);
        sender_feed(snd, c, g_gres.stream, g_gres.slen, g_seg.ntr - 1, INT_MAX);
        seg_blk_append(c, g_gres.blk, g_seg.blk_copied, g_gres.nblk); g_seg.blk_copied = g_gres.nblk;
        if (m < 0) {
            printf("  PREPARATION FAILED part-way (%s, after %d blocks): %s\n", g_files[g_seg.ci], g_gres.nblk, g_gres.msg);
            snprintf(g_load_msg, sizeof g_load_msg, "%s", g_gres.msg);
            free(g_gres.blk); memset(&g_gres, 0, sizeof g_gres); g_seg.tr_active = 0; c->gen_active = 0;
            return -1;
        }
        if (m == 1) {
            if (seg_track_done(snd, c, &g_gres) < 0) return -1;
            if (!g_seg.on) return seg_close(snd, c, g_seg.ci + 1, "end");
        }
        return 0;
    }
    /* the current track is prepared: does the next file join? */
    {
        int ni = g_seg.ci + 1, rc, k; uint8_t cfg[16]; m2_rxp_t rx; m2_frame_t fr; long i;
        if (!g_seg.on || ni >= g_nfiles) return seg_close(snd, c, ni, "end of the list");
        if (!g_join_dirs && !same_dir(g_files[ni], g_files[g_seg.part_ci[0]])) return seg_close(snd, c, ni, "next file is in another folder");
        wvgen_set_crc_seed(c->crc_data, c->crc_cons);
        g_prep_t0 = m2_now_us();
        rc = gen_inc_call(0, g_files[ni], &g_gres, 0);
        m = 0;
        if (!rc) do m = gen_inc_call(1, g_files[ni], &g_gres, 1); while (m == 0 && g_gres.nblk == 0);
        k = -1;
        if (!rc && m >= 0 && g_gres.slen > 0) {           /* its CONFIG: the stream starts RESET, CONFIG */
            memset(&rx, 0, sizeof rx);
            for (i = 0; i < g_gres.slen && i < 64; i++) if (m2_rxp_step(&rx, g_gres.stream[i], &fr) == 1 && fr.type == M2_T_CONFIG && fr.len >= 16) { memcpy(cfg, fr.pl, 16); k = 0; break; }
        }
        if (rc || m < 0 || k < 0 || memcmp(cfg, g_seg.cfg, 16) || (!g_gres.is_dsd && g_gres.wpf == 0)) {
            const char *why = (rc || m < 0 || k < 0) ? "next file cannot be prepared" : "next file has a different format";
            if (m == 1) { free(g_gres.stream); free(g_gres.out); }
            free(g_gres.blk); memset(&g_gres, 0, sizeof g_gres);
            return seg_close(snd, c, ni, why);
        }
        seg_add_track(ni);
        printf("  next track joins without a gap: %s\n", g_files[ni]);
        memset(&g_feed.rx, 0, sizeof g_feed.rx); g_feed.pos = 0;
        k = snd->nf;
        sender_feed(snd, c, g_gres.stream, g_gres.slen, g_seg.ntr - 1, INT_MAX);
        g_seg.cfg_frame = find_cfg(snd, k);
        g_seg.blk_copied = 0; g_seg.tr_active = 1;
        if (m == 1) {                                     /* prepared in one go */
            if (seg_track_done(snd, c, &g_gres) < 0) return -1;
        } else { seg_blk_append(c, g_gres.blk, 0, g_gres.nblk); g_seg.blk_copied = g_gres.nblk; }
        return 0;
    }
}

/* gapless: load every case and build one combined case (the expected PCM of all tracks, the BLOCK_DONE records and decoder output words in order) */
static int merge_cases(m4_case_t *m, m4_case_t *parts, char **names, int n) {
    int i; long nf = 0, no = 0, nb = 0, fo = 0, bo = 0, fp = 0; double secs = 0;
    memset(m, 0, sizeof *m);
    for (i = 0; i < n; i++) {
        if (!load_case(&parts[i], names[i])) return 0;
        nf += parts[i].frames; no += parts[i].nout; nb += parts[i].nblk; secs += parts[i].audio_s;
    }
    m->out = (uint32_t *)malloc((size_t)no * 4 + 4); m->blk = (uint32_t *)malloc((size_t)nb * 16 + 4); m->pcm = (uint32_t *)malloc((size_t)nf * 8 + 4);
    for (i = 0; i < n; i++) {
        const m4_case_t *c = &parts[i]; long k;
        memcpy(m->out + fo, c->out, (size_t)c->nout * 4); fo += c->nout;
        memcpy(m->blk + bo, c->blk, (size_t)c->nblk * 16); bo += 4L * c->nblk;
        for (k = 0; k < c->frames; k++) {
            uint32_t l, r;
            if (c->wpf == 2) { l = c->out[2 * k] << (32 - c->bits); r = c->out[2 * k + 1] << (32 - c->bits); }
            else { l = c->out[k] << (32 - c->bits); r = l; }
            m->pcm[2 * fp] = l; m->pcm[2 * fp + 1] = r; fp++;
        }
    }
    m->nout = no; m->nblk = (int)nb; m->frames = nf; m->audio_s = secs;
    { long e = 0; m->nparts = n; m->part_end = (long *)calloc((size_t)n, sizeof(long)); m->part_name = (const char **)calloc((size_t)n, sizeof(char *));
      for (i = 0; i < n; i++) { e += parts[i].frames; m->part_end[i] = e; m->part_name[i] = names[i]; } }
    m->rate = parts[0].rate; m->bits = parts[0].bits; m->wpf = parts[0].wpf;
    snprintf(m->name, sizeof m->name, "gapless(%d tracks: %s", n, names[0]);
    for (i = 1; i < n; i++) { size_t L = strlen(m->name); snprintf(m->name + L, sizeof m->name - L, "+%s", names[i]); }
    { size_t L = strlen(m->name); snprintf(m->name + L, sizeof m->name - L, ")"); }
    return 1;
}

/* ---------------- directories: collect the .wv files (sorted, case-insensitive) ---------------- */
static char **g_list; static int g_nlist, g_caplist;
static void list_add(const char *s) {
    if (g_nlist == g_caplist) { g_caplist = g_caplist ? 2 * g_caplist : 256; g_list = (char **)realloc(g_list, sizeof(char *) * (size_t)g_caplist); }
    g_list[g_nlist] = (char *)malloc(strlen(s) + 1); strcpy(g_list[g_nlist++], s);
}
static int ci_cmp(const void *a, const void *b) {
    const unsigned char *x = *(const unsigned char * const *)a, *y = *(const unsigned char * const *)b;
    for (;; x++, y++) {
        int cx = *x, cy = *y;
        if (cx >= 'A' && cx <= 'Z') cx += 32; if (cy >= 'A' && cy <= 'Z') cy += 32;
        if (cx == '\\') cx = '/'; if (cy == '\\') cy = '/';
        if (cx != cy || !cx) return cx - cy;
    }
}
#ifdef _WIN32
static int is_dir(const char *p) { DWORD a = GetFileAttributesA(p); return a != INVALID_FILE_ATTRIBUTES && (a & FILE_ATTRIBUTE_DIRECTORY); }
static void scan_dir(const char *dir, int recursive) {
    char pat[1024], full[1024]; WIN32_FIND_DATAA fd; HANDLE h;
    snprintf(pat, sizeof pat, "%s\\*", dir);
    h = FindFirstFileA(pat, &fd);
    if (h == INVALID_HANDLE_VALUE) return;
    do {
        if (!strcmp(fd.cFileName, ".") || !strcmp(fd.cFileName, "..")) continue;
        snprintf(full, sizeof full, "%s\\%s", dir, fd.cFileName);
        if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) { if (recursive) scan_dir(full, 1); }
        else if (is_wv(fd.cFileName)) list_add(full);
    } while (FindNextFileA(h, &fd));
    FindClose(h);
}
#else
#include <dirent.h>
#include <sys/stat.h>
static int is_dir(const char *p) { struct stat st; return stat(p, &st) == 0 && S_ISDIR(st.st_mode); }
static void scan_dir(const char *dir, int recursive) {
    DIR *d = opendir(dir); struct dirent *e; char full[1024];
    if (!d) return;
    while ((e = readdir(d))) {
        if (!strcmp(e->d_name, ".") || !strcmp(e->d_name, "..")) continue;
        snprintf(full, sizeof full, "%s/%s", dir, e->d_name);
        if (is_dir(full)) { if (recursive) scan_dir(full, 1); }
        else if (is_wv(e->d_name)) list_add(full);
    }
    closedir(d);
}
#endif

/* Capabilities the bitstream reports in STATUS payload bytes 72..75 (bitstreams before send 72 bytes: 0):
   bit 0 = DSD decoder, bit 1 = native DSD on the jack, bit 2 = silence descriptors, bit 3 = frame window.
   Read from the STATUS that answers PING. */
#define CAP_DSD        1u
#define CAP_DSD_NATIVE 2u
#define CAP_SILENCE    4u          /* silence descriptors (missing blocks are played as silence) */
#define CAP_RETRY     64u          /* chunk retry: a chunk that overruns the 4096-byte window is decoded again smaller */
#define CAP_BDDIAG    32u          /* BLOCK_DONE diagnostics: header CRC, mute position and value, first-chunk copy CRC (32-byte payload) */
#define CAP_BUFCRC    16u          /* buffer CRC in STATUS [76:79] (checks the compressed-data buffer memory) */
#define CAP_USB      512u          /* the link is USB through the Game Bub's MCU: longer resend timeout (500 ms) by default */
#define CAP_WINDOW     8u          /* frame window in block descriptors (--start-s / --length-s) */
static int g_gap_skip = 0;         /* --gap-skip: skip missing blocks instead of playing silence */
static int g_prep_first = 0;       /* --prepare-first: prepare each whole file before playing it */
static int g_position = 0;         /* --position: print the playing position about once a second */
static uint32_t g_caps = 0; static int g_caps_known = 0;

/* PING at one rate: 1 if a valid STATUS comes back within ~300 ms (also records the capabilities) */
static int probe_rate(const char *port, uint32_t baud) {
    m2_port *p = m2p_open(port, baud); uint8_t f[16], buf[512]; m2_rxp_t rx; m2_frame_t fr; int n, k, got = 0; int64_t t0;
    if (!p) return -1;
    memset(&rx, 0, sizeof rx);
    n = m2_frame_encode(f, M2_T_PING, 0, NULL, 0);
    t0 = m2_now_us();
    while (!got && m2_now_us() - t0 < 300000) {
        if ((m2_now_us() - t0) % 100000 < 2000 && m2p_write(p, f, n) < 0) break;      /* (re)send every ~100 ms */
        while ((k = m2p_read(p, buf, sizeof buf)) > 0) { int j; for (j = 0; j < k; j++) if (m2_rxp_step(&rx, buf[j], &fr) == 1 && fr.type == M2_T_STATUS) {
            got = 1; g_caps_known = 1; g_caps = fr.len >= 76 ? m2_get32(fr.pl + 72) : 0u; } }
        m2_sleep_us(1000);
    }
    m2p_close(p);
    return got;
}

/* ---------------- --check-device: the device builder (gen/wv_desc.c) against the checking generator, without a board ---------------- */
static const char *ftype_name(int t) {
    return t == M2_T_RESET ? "RESET" : t == M2_T_CONFIG ? "CONFIG" : t == M2_T_CONTROL ? "CONTROL" : t == M2_T_BLOCK ? "BLOCK" : t == M2_T_DATA ? "DATA" : "?";
}
/* the first frame where the two streams differ: its number, type and the first differing payload byte */
static void stream_diff(const uint8_t *a, long na, const uint8_t *b, long nb) {
    m2_rxp_t ra, rb; m2_frame_t fa, fb; long ia = 0, ib = 0, k = 0, nblk = -1;
    memset(&ra, 0, sizeof ra); memset(&rb, 0, sizeof rb);
    for (;;) {
        int ga = 0, gb = 0, j;
        while (ia < na && !ga) ga = m2_rxp_step(&ra, a[ia++], &fa) == 1;
        while (ib < nb && !gb) gb = m2_rxp_step(&rb, b[ib++], &fb) == 1;
        if (!ga || !gb) { printf("    the streams end differently after %ld frames (checking path %s, device %s)\n", k, ga ? "longer" : "ends", gb ? "longer" : "ends"); return; }
        if (fa.type == M2_T_BLOCK) nblk++;
        if (fa.type != fb.type || fa.len != fb.len || memcmp(fa.pl, fb.pl, fa.len) || fa.seq != fb.seq) {
            printf("    first difference: frame %ld (%s, block %ld): checking path %s %u bytes, device %s %u bytes", k, ftype_name(fa.type), nblk,
                   ftype_name(fa.type), fa.len, ftype_name(fb.type), fb.len);
            for (j = 0; j < fa.len && j < fb.len; j++) if (fa.pl[j] != fb.pl[j]) { printf("; payload byte %d: %02X / %02X", j, fa.pl[j], fb.pl[j]); break; }
            printf("\n");
            return;
        }
        k++;
    }
}
static int check_device_one(const char *path) {
    wvgen_result_t a, b; int ra, rb, same, k, ndam = 0, nrec_bad = 0;
    memset(&a, 0, sizeof a); memset(&b, 0, sizeof b);
    g_device = 0; ra = wvgen_guarded(path, &a);
    g_device = 1; rb = gb_file(path, &b);
    g_device = 0;
    if (ra || rb) {
        int agree = (ra != 0) == (rb != 0);
        printf("%-60s %s\n    checking path: %s\n    device:        %s\n", path, agree ? "BOTH REFUSE (same as the checking path)" : "DIFFERENT OUTCOME",
               ra ? a.msg : "prepared", rb ? b.msg : "prepared");
        free(a.stream); free(a.out); free(a.blk); free(b.stream); free(b.blk);
        if (!agree && ra && !rb) { printf("    expected: a damaged file; the device cannot see decode errors and leaves them to the FPGA (BLOCK_DONE errors)\n"); return 2; }
        return agree ? 0 : 1;
    }
    for (k = 0; k < a.nblk && k < b.nblk; k++) {
        uint32_t x[4]; const uint32_t *y = &b.blk[4 * k];
        memcpy(x, &a.blk[4 * k], 16); x[1] &= ~0x40u;          /* a chunk retry (--chunk N) is the FPGA's business: the device cannot predict it */
        if ((x[1] & ~M5_BD_LOSSLESS) != 0 && x[1] != 0x20 && x[0] == y[0] && x[3] == y[3]) ndam++;   /* a damaged block: the checking path knows its outcome */
        else if (memcmp(x, y, 16)) nrec_bad++;
    }
    same = a.slen == b.slen && !memcmp(a.stream, b.stream, (size_t)a.slen);
    {   /* correction files: say whether the stream is the lossless one */
        char wv[96] = "";
        if (a.wvc) snprintf(wv, sizeof wv, ", lossless with .wvc: %d block(s)%s", a.wvc_used, (a.wvc_missing || a.wvc_bad) ? ", some lossy" : "");
        else if (a.hybrid && !a.is_dsd) snprintf(wv, sizeof wv, ", hybrid lossy (%s)", g_no_wvc ? "--no-wvc" : "no .wvc found");
        printf("%-60s %s  (%ld bytes, %d blocks, %ld frames%s%s)\n", path, same && !nrec_bad && a.nblk == b.nblk && a.frames == b.frames && a.wpf == b.wpf ? "IDENTICAL" : "DIFFERENT",
               a.slen, a.nblk, a.frames, a.is_dsd ? ", DSD" : "", wv);
        if (a.wvc != b.wvc || a.wvc_used != b.wvc_used) printf("    correction file: checking path %d lossless block(s), device %d\n", a.wvc_used, b.wvc_used);
    }
    if (!same) {
        if (a.nsmall) printf("    expected: %d block(s) need chunks smaller than 512 frames, which the device's fixed 512 cannot play\n", a.nsmall);
        stream_diff(a.stream, a.slen, b.stream, b.slen);
    }
    if (a.nblk != b.nblk) printf("    BLOCK_DONE records: checking path %d, device %d\n", a.nblk, b.nblk);
    if (nrec_bad) printf("    %d expected BLOCK_DONE record(s) differ\n", nrec_bad);
    if (a.frames != b.frames || a.wpf != b.wpf || a.rate != b.rate || a.bits != b.bits)
        printf("    totals: frames %ld / %ld, words per frame %ld / %ld, rate %ld / %ld, bits %ld / %ld\n", a.frames, b.frames, a.wpf, b.wpf, a.rate, b.rate, a.bits, b.bits);
    if (ndam) printf("    note: %d damaged block(s): the checking path expects them to fail; the device only learns that from the FPGA\n", ndam);
    k = (same && !nrec_bad && a.nblk == b.nblk && a.frames == b.frames && a.wpf == b.wpf) ? 0 : 1;
    if (k && (ndam || a.msg[0])) {                 /* the checking path found damage by decoding: the device cannot match it exactly */
        printf("    expected: a damaged file%s%s%s; the device leaves decode errors to the FPGA\n", a.msg[0] ? " (" : "", a.msg[0] ? a.msg : "", a.msg[0] ? ")" : "");
        k = 2;
    }
    free(a.stream); free(a.out); free(a.blk); free(b.stream); free(b.blk);
    return k;
}
static int run_check_device(const char **files, int n) {
    int i, bad = 0;
    wvgen_set_silence(!g_gap_skip); wvdesc_set_silence(!g_gap_skip);
    wvgen_set_dsd(g_dsd_rate_opt, g_dsd_native_opt); wvdesc_set_dsd(g_dsd_rate_opt, g_dsd_native_opt);
    wvgen_set_trim(g_start_s, g_len_s); wvdesc_set_trim(g_start_s, g_len_s);
    wvgen_set_chunk(g_chunk_req); wvdesc_set_chunk(g_chunk_req ? g_chunk_req : 512);
    g_wvc_on = !g_no_wvc; wvgen_set_wvc(g_wvc_on); wvdesc_set_wvc(g_wvc_on);       /* NAME.wvc next to NAME.wv (--no-wvc: the .wv alone) */
    printf("--check-device: the device builder (gen/wv_desc.c, no decoding) against the checking generator, %d file(s)\n\n", n);
    int dam = 0;
    for (i = 0; i < n; i++) { int r = check_device_one(files[i]); if (r == 1) bad++; else if (r == 2) dam++; }
    printf("\n%s: %d file(s), %d different", bad ? "CHECK-DEVICE DIFFERENCES" : "CHECK-DEVICE ALL IDENTICAL", n, bad);
    if (dam) printf(", %d damaged file(s) differ as expected (decode errors are found by the FPGA)", dam);
    printf("\n");
    return bad ? 1 : 0;
}

int main(int argc, char **argv) {
    const char *port = NULL, *uplink = NULL; (void)uplink; const char **cases; int ncases = 0, recursive = 0, *dirs_at;
    char *res_kind, *res_join; double *res_secs; char **res_why;
    int fifo = 4000000, descs = 32, verbose = 0, wrap = 0, i, nfail = 0;
    uint32_t baud = 0; uint64_t seed = 1; double rto_ms = 40, timeout_s = 0; int rto_given = 0;
    m2_fault_t flt; memset(&flt, 0, sizeof flt);
#if defined(_MSC_VER)
    SetUnhandledExceptionFilter(crash_filter);
#endif
    if (argc == 4 && !strcmp(argv[1], "--check-gen")) {      /* in-memory generator == gen_m5_cases.py's files? */
        m4_case_t g, f; int same;
        g_store_out = 1;
        if (!load_wv(&g, argv[2]) || !load_case(&f, argv[3])) return 2;
        same = g.slen == f.slen && !memcmp(g.stream, f.stream, (size_t)g.slen) && g.nout == f.nout && !memcmp(g.out, f.out, (size_t)g.nout * 4) &&
               g.nblk == f.nblk && !memcmp(g.blk, f.blk, (size_t)g.nblk * 16) && g.rate == f.rate && g.bits == f.bits && g.wpf == f.wpf && g.frames == f.frames;
        printf("%s: %s %s.*  (stream %ld / %ld bytes, words %ld / %ld, blocks %d / %d)\n", same ? "IDENTICAL" : "DIFFERENT", argv[2], argv[3],
               g.slen, f.slen, g.nout, f.nout, g.nblk, f.nblk);
        return same ? 0 : 1;
    }
    for (i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (!strcmp(a, "--v")) { verbose = 1; continue; }
        if (!strcmp(a, "--recursive") || !strcmp(a, "-r")) { recursive = 1; continue; }
        if (!strcmp(a, "--dsd-native")) { g_dsd_native_opt = 1; continue; }
        if (!strcmp(a, "--dsd-send")) { g_dsd_send = 1; continue; }
        if (!strcmp(a, "--dsd-skip")) { g_dsd_send = 0; continue; }
        if (!strcmp(a, "--dsd-rate") && i + 1 < argc) { g_dsd_rate_opt = (uint32_t)atol(argv[++i]); continue; }
        if (!strcmp(a, "--wrap")) { wrap = 1; continue; }
        if (!strcmp(a, "--under-ok")) { g_under_ok = 1; continue; }
        if (!strcmp(a, "--rate") && i + 1 < argc) { g_rate_override = atol(argv[++i]); continue; }
        if (!strcmp(a, "--stall-at") && i + 1 < argc) { g_stall_at_s = atof(argv[++i]); continue; }
        if (!strcmp(a, "--stall-for") && i + 1 < argc) { g_stall_s = atof(argv[++i]); continue; }
        if (!strcmp(a, "--stall-every") && i + 1 < argc) { g_stall_every_s = atof(argv[++i]); continue; }
        if (!strcmp(a, "--skip-after-s") && i + 1 < argc) { g_skip_s = atof(argv[++i]); continue; }
        if (!strcmp(a, "--gapless")) { g_gapless = 1; continue; }
        if (!strcmp(a, "--no-gapless")) { g_no_gapless = 1; continue; }
        if (!strcmp(a, "--device")) { g_device = 1; continue; }
        if (!strcmp(a, "--chunk") && i + 1 < argc) { g_chunk_req = atoi(argv[++i]); if (g_chunk_req < 16 || g_chunk_req > 2048) { fprintf(stderr, "--chunk: 16 .. 2048 frames\n"); return 2; } continue; }
        if (!strcmp(a, "--check-device")) { g_check_device = 1; continue; }
        if (!strcmp(a, "--no-wvc")) { g_no_wvc = 1; continue; }
        if (!strcmp(a, "--gap-skip")) { g_gap_skip = 1; continue; }
        if (!strcmp(a, "--start-s") && i + 1 < argc) { g_start_s = atof(argv[++i]); continue; }
        if (!strcmp(a, "--length-s") && i + 1 < argc) { g_len_s = atof(argv[++i]); continue; }
        if (!strcmp(a, "--position")) { g_position = 1; continue; }
        if (!strcmp(a, "--prepare-first")) { g_prep_first = 1; continue; }
        if (!strcmp(a, "--bram")) { fifo = 65536; descs = 4; continue; }                /* bitstream built with: build_m5.bat FAMILY bram (64 KB on-chip FIFO, 4 block slots) */
        if (!strcmp(a, "--sdram")) { fifo = 4000000; descs = 32; continue; }          /* the default */           /* bitstream built with SDRAM buffering: credit window = ring (4 MB) + front FIFO; 32 block-descriptor slots (build_m5.bat sdram sets NS_LOG2=5) */
        if (!strcmp(a, "--volume") && i + 1 < argc) { g_volume = atoi(argv[++i]); if (g_volume < 0) g_volume = 0; if (g_volume > 23) g_volume = 23; continue; }
        if (!strcmp(a, "--mhz") && i + 1 < argc) { g_mhz = atof(argv[++i]); continue; }
        if (a[0] != '-') { if (!port && !uplink) port = a; else list_add(a); continue; }
        if (i + 1 >= argc) { fprintf(stderr, "missing value for %s\n", a); return 2; }
        if (!strcmp(a, "--rto-ms")) { rto_ms = atof(argv[++i]); rto_given = 1; }
        else if (!strcmp(a, "--timeout-s")) timeout_s = atof(argv[++i]);
        else if (!strcmp(a, "--baud")) { baud = (uint32_t)atoi(argv[++i]); if (baud > 0 && baud < 100) baud *= 1000000u; }
        else if (!strcmp(a, "--fifo")) fifo = atoi(argv[++i]);
        else if (!strcmp(a, "--fifo2")) g_fifo2 = atoi(argv[++i]);
        else if (!strcmp(a, "--descs")) descs = atoi(argv[++i]);
        else if (!strcmp(a, "--seed")) seed = (uint64_t)atoll(argv[++i]);
        else if (!strcmp(a, "--flip")) flt.p_flip = atof(argv[++i]);
        else if (!strcmp(a, "--drop")) flt.p_drop = atof(argv[++i]);
        else if (!strcmp(a, "--dup")) flt.p_dup = atof(argv[++i]);
        else if (!strcmp(a, "--ins")) flt.p_ins = atof(argv[++i]);
        else if (!strcmp(a, "--burst")) flt.p_burst = atof(argv[++i]);
        else { fprintf(stderr, "unknown option %s\n", a); return 2; }
    }
    if (g_check_device && port) {          /* no port in this mode: the first name is a file too */
        list_add(port); memmove(g_list + 1, g_list, sizeof(char *) * (size_t)(g_nlist - 1)); g_list[0] = (char *)malloc(strlen(port) + 1); strcpy(g_list[0], port); port = NULL;
    }
    /* expand directories (after all options are known, so --recursive may come anywhere) */
    {
        char **args = g_list; int nargs = g_nlist, k;
        g_list = NULL; g_nlist = g_caplist = 0;
        dirs_at = (int *)calloc((size_t)nargs + 1, sizeof(int)); (void)dirs_at;
        for (k = 0; k < nargs; k++) {
            if (is_dir(args[k])) {
                int first = g_nlist;
                scan_dir(args[k], recursive);
                qsort(g_list + first, (size_t)(g_nlist - first), sizeof(char *), ci_cmp);
                printf("%s: %d .wv file(s)%s\n", args[k], g_nlist - first, recursive ? " (with subdirectories)" : "");
            } else list_add(args[k]);
        }
        cases = (const char **)g_list; ncases = g_nlist;
    }
    if (g_check_device) return run_check_device(cases, ncases);
    if (g_device && g_gapless && g_prep_first) { fprintf(stderr, "--device cannot be combined with --gapless --prepare-first (that mode needs the decoded words)\n"); return 2; }
    g_old_gapless = g_gapless && g_prep_first;
    if (g_old_gapless) g_store_out = 1;     /* the old gapless checker builds one PCM image of all tracks */
    g_inc = port && !g_prep_first;          /* play each .wv file while the rest of it is prepared */
    if (g_old_gapless && ncases > 64) { fprintf(stderr, "--gapless --prepare-first takes at most 64 tracks\n"); return 2; }
    if (g_gapless && (g_start_s > 0 || g_len_s > 0)) { fprintf(stderr, "--start-s / --length-s cannot be combined with --gapless\n"); return 2; }
    /* gapless segments: consecutive tracks of the same format join (not with a play window or a rate override: those are per file) */
    g_join = g_inc && !g_no_gapless && g_start_s <= 0 && g_len_s <= 0 && g_rate_override <= 0 && ncases > 1;
    g_join_dirs = g_gapless; g_files = cases; g_nfiles = ncases;
    wvgen_set_trim(g_start_s, g_len_s); wvdesc_set_trim(g_start_s, g_len_s);
    wvgen_set_chunk(g_chunk_req); wvdesc_set_chunk(g_chunk_req ? g_chunk_req : 512);
    res_why = (char **)calloc((size_t)ncases + 1, sizeof(char *));
    res_kind = (char *)calloc((size_t)ncases + 1, 1); res_join = (char *)calloc((size_t)ncases + 1, 1); res_secs = (double *)calloc((size_t)ncases + 1, sizeof(double));
    setvbuf(stdout, NULL, _IONBF, 0);
    wvgen_set_dsd(g_dsd_rate_opt, g_dsd_native_opt); wvdesc_set_dsd(g_dsd_rate_opt, g_dsd_native_opt);       /* every line reaches the console / log at once, even if something dies */
    if ((!port && !uplink) || ncases == 0) { fprintf(stderr, "usage: m5_host COMx CASE [CASE...] [options]   (see top of m5_host.c)\n"); return 2; }

    {
        m2_port *p;
        if (!baud) {
            static const uint32_t try_rates[] = { 12000000u, 3000000u };
            int t, r = 0;
            for (t = 0; t < 2 && r != 1; t++) { r = probe_rate(port, try_rates[t]); if (r < 0) return 1; if (r == 1) baud = try_rates[t]; }
            if (!baud) { baud = 12000000u; printf("link: no answer to PING at 12 or 3 Mbaud (board not programmed / not reset?); trying 12 Mbaud\n"); }
            else printf("link: %u Mbaud (found by PING)\n", baud / 1000000u);
        } else if (port) {
            if (probe_rate(port, baud) < 0) return 1;          /* only to read the capabilities */
        }
        if (port && g_caps_known)
            printf("FPGA capabilities %02X:%s%s%s%s%s%s%s%s%s%s\n", g_caps, (g_caps & 1u) ? " DSD" : "", (g_caps & CAP_DSD_NATIVE) ? " native-DSD" : "",
                   (g_caps & CAP_SILENCE) ? " silence" : "", (g_caps & CAP_WINDOW) ? " frame-window" : "", (g_caps & CAP_BUFCRC) ? " buffer-CRC" : "",
                   (g_caps & CAP_BDDIAG) ? " block-diagnostics" : "", (g_caps & CAP_RETRY) ? " chunk-retry" : "", (g_caps & CAP_DSD256) ? " DSD256" : "",
                   (g_caps & M5_CAP_WVC) ? " correction-files" : "", (g_caps & CAP_USB) ? " USB-link" : "");
        /* USB link (Game Bub): the MCU moves bytes in bursts and the USB buffers queue them, so acknowledgements can
           take well over the UART's 40 ms; a 40 ms resend timeout then resends frames that were only queued (duplicates) */
        if (port && g_caps_known && (g_caps & CAP_USB)) {
            if (!rto_given) rto_ms = 500;
            printf("link: USB through the board's microcontroller (the baud rate does not apply); resend timeout %.0f ms\n", rto_ms);
        }
        /* correction files: only with a bitstream that has FIFO 2 and lossless decoding (capability bit 8) */
        g_wvc_on = port && !g_no_wvc && g_caps_known && (g_caps & M5_CAP_WVC);
        wvgen_set_wvc(g_wvc_on); wvdesc_set_wvc(g_wvc_on);
        if (port && g_caps_known && !(g_caps & CAP_BDDIAG))
            printf("  note: this bitstream does not report BLOCK_DONE diagnostics (capability bit 5): header / first-chunk checks are off\n");
        if (port && !g_caps_known) printf("FPGA capabilities: unknown (no STATUS answer to PING)\n");
        if (port && g_chunk_req > 512 && !(g_caps_known && (g_caps & CAP_RETRY))) {
            printf("--chunk %d: %s\n", g_chunk_req, g_caps_known ? "this bitstream cannot retry chunks that overrun the decoder's window (STATUS capability bit 6);"
                   " program a newer one, or use --chunk 512 or less" : "no answer to PING, so chunk-retry support is unknown");
            return 2;
        }
        /* missing blocks: silence only if the bitstream says it can play it (an older one would report a bad descriptor) */
        if (port) {
            int sil = !g_gap_skip && g_caps_known && (g_caps & CAP_SILENCE);
            wvgen_set_silence(sil); wvdesc_set_silence(sil);
            if (!g_gap_skip && !sil)
                printf("note: %s: missing blocks in damaged files will be skipped, not played as silence\n",
                       g_caps_known ? "this bitstream has no silence support (STATUS capability bit 2)" : "no answer to PING, so silence support is unknown");
        } else { wvgen_set_silence(!g_gap_skip); wvdesc_set_silence(!g_gap_skip); }
        /* a play window needs a bitstream that honours the descriptor's skip / keep fields (an older one plays whole blocks) */
        if (port && (g_start_s > 0 || g_len_s > 0) && !(g_caps_known && (g_caps & CAP_WINDOW))) {
            printf("--start-s / --length-s: %s\n", g_caps_known ? "this bitstream has no frame-window support (STATUS capability bit 3); program a newer one"
                                                                  : "no answer to PING, so frame-window support is unknown");
            return 1;
        }
        if (g_dsd_native_opt && port) {
            if (!g_caps_known || !(g_caps & CAP_DSD_NATIVE)) {
                /* an older bitstream would take the native CONFIG for 32-bit PCM and play the DSD bits as full-scale noise */
                printf("--dsd-native: %s; playing DSD as PCM instead\n", g_caps_known ? "this bitstream does not support native DSD (no capability bit)"
                                                                          : "no answer to PING, so native DSD support is unknown");
                g_dsd_native_opt = 0; wvgen_set_dsd(g_dsd_rate_opt, 0); wvdesc_set_dsd(g_dsd_rate_opt, 0);
            } else
                printf("WARNING: native DSD plays at the recording's own level (about 6 dB below PCM full scale); the board's volume does not apply. Turn the headphone level down before playing.\n");
        }
        p = m2p_open(port, baud);
        int ci;
        if (!p) return 1;
        static m4_case_t parts[64]; int nrun = g_old_gapless ? 1 : ncases;
        for (ci = 0; ci < nrun; ci++) {
            static m2_sender_t snd; static m2_rxp_t rx; m2_frame_t fr; m4_case_t c; m4_up_t up; m2_rng_t rf;
            uint8_t buf[2048], fbuf[8 + M2_MAXPL + 8], obuf[3 * (8 + M2_MAXPL + 8)];
            int stalled = 0, cur_track = -1, prep_idle = 0, seg_on = 0; int64_t last_pos = 0, last_prog = 0; uint32_t prog_f = 0; int prog_a = -1, prog_b = -1;
            int64_t t0, now, wire_free_at, rto_us = (int64_t)(rto_ms * 1000), t_done = 0;
            uint16_t seq0; uint32_t cb, db; long bytes_out = 0, quiet = 200; int ok = 1, finished = 0, skipped = 0, n;
            double tmo;
            res_kind[ci] = 'F';
            if (g_old_gapless) { if (!merge_cases(&c, parts, (char **)cases, ncases)) { nfail++; continue; } }
            else {
                int lr; g_load_msg[0] = 0; lr = load_case(&c, cases[ci]);
                if (lr <= 0 && g_load_msg[0]) { res_why[ci] = (char *)malloc(strlen(g_load_msg) + 1); strcpy(res_why[ci], g_load_msg); }
                if (lr == -1) { res_kind[ci] = 'S'; continue; }
                if (!lr) { nfail++; continue; }
            }
            rf.s = seed * 0xD1B54A32D192ED03ULL + 777 + (uint64_t)ci; { int k; for (k = 0; k < 8; k++) m2_rnd32(&rf); }
            seq0 = wrap ? 65530 : 0x1234; cb = wrap ? 0xFFFFFFFFu - 1000u : 0x10000u; db = wrap ? 0xFFFFFFFEu : 0x40u;
            g_max_fill = 0; g_prep_live = 0; g_under_prep = 0;
            seg_on = g_join && is_wv(cases[ci]);
            if (g_old_gapless) build_sender(&snd, &c, parts, ncases, seq0, cb, db, fifo, descs, rto_us);
            else if (seg_on) {                  /* a gapless segment: END only once the segment is complete */
                sender_begin(&snd, seq0, cb, db, fifo, descs, rto_us);
                sender_feed(&snd, &c, c.stream, c.slen, 0, INT_MAX);
                seg_start(&snd, &c, ci);
                if (c.expect_refuse) g_seg.on = 0;
            }
            else build_sender(&snd, &c, &c, 1, seq0, cb, db, fifo, descs, rto_us);
            if (g_rate_override > 0) {
                int k2;
                for (k2 = 0; k2 < snd.nf; k2++) if (snd.F[k2].type == M2_T_CONFIG && snd.F[k2].len >= 6) m2_put32(snd.F[k2].pl + 2, (uint32_t)g_rate_override);
                c.rate = g_rate_override;
                printf("  (sample rate declared to the FPGA overridden to %ld Hz: the audio is played that much faster)\n", g_rate_override);
            }
            up_init(&up, &c); memset(&rx, 0, sizeof rx);
            up.chk_buf_crc = g_caps_known && (g_caps & CAP_BUFCRC); up.chk_bd_diag = g_caps_known && (g_caps & CAP_BDDIAG); up.exp_buf_crc = snd.exp_data_crc;
            up.exp_buf2_crc = snd.exp_data2_crc; up.exp_data2 = snd.total_data2;
            tmo = timeout_s > 0 ? timeout_s : (c.gen_active ? 1e9 : 60.0 + c.audio_s * 1.5 + c.nout * 20e-6);   /* while preparing: set once prepared */
            if (!c.gen_active) printf("%s: %d frames, %ld data bytes, %ld blocks, %ld output words\n", c.name, snd.nf, snd.total_data, snd.total_blocks, c.nout);
            else printf("%s: playing while the rest is prepared (%d frames so far)\n", c.name, snd.nf);
            {   /* drop what the board sent while this case was being prepared (a long file takes seconds; the FTDI chip's 4 KB
                   buffer overflows meanwhile, which is harmless): read for 50 ms (the board keeps sending STATUS, so "until quiet" would
                   never end), forget the driver's error flags, restart the parser */
                uint8_t junk[2048]; int64_t q = m2_now_us();
                while (m2_now_us() - q < 50000) { if (m2p_read(p, junk, sizeof junk) <= 0) m2_sleep_us(1000); }
                m2p_comm_errors(p); memset(&rx, 0, sizeof rx);
            }
            t0 = now = m2_now_us(); wire_free_at = now;
            for (;;) {
                now = m2_now_us();
                if ((now - t0) > (int64_t)(tmo * 1e6)) { printf("  TIMEOUT after %.0f s (acked %d of %d frames, consumer frames %u of %ld, BLOCK_DONE %d of %d, uplink CRC failures %ld)\n",
                    tmo, snd.acked_idx, snd.nf, up.p_frames, c.frames, up.bd_seen, c.nblk, (long)(rx.crc_fail + rx.len_fail));
                    if (up.have_play)          /* what the FPGA's player was doing (for diagnosing a stall) */
                        printf("  FPGA player: play_mode %u cfg_ok %u refused %u play_en %u done %u stream_end %u ring_ovf %u total_known %u; "
                               "ring level %u, frames pushed %u, consumer frames %u, underruns %u, rate step %u, bits %u, ch %u; FIFO fill %u, state %u\n",
                               up.p_flags & 1, (up.p_flags >> 1) & 1, (up.p_flags >> 2) & 1, (up.p_flags >> 3) & 1, (up.p_flags >> 4) & 1,
                               (up.p_flags >> 5) & 1, (up.p_flags >> 6) & 1, (up.p_flags >> 7) & 1, up.p_level, up.p_pushed, up.p_frames, up.p_under,
                               up.p_div, up.p_bits, up.p_ch, (unsigned)up.st.fifo_fill, (unsigned)up.st.state);
                    print_load(&up, &c); ok = 0; break; }
                { unsigned ce = m2p_comm_errors(p);
                  if (ce) printf("  SERIAL DRIVER REPORTS receive error(s) %s%s%s%s at t=%.2f s (uplink byte ~%ld)\n", (ce & 1) ? "[driver queue overrun: host too slow] " : "", (ce & 2) ? "[adapter FIFO overrun] " : "",
                                 (ce & 8) ? "[framing error on the line] " : "", (ce & ~11u) ? "[other]" : "", (now - t0) / 1e6, rx.nbytes); }
                while ((n = m2p_read(p, buf, sizeof buf)) > 0) {
                    int k;
                    for (k = 0; k < n; k++) {
                        long cf = rx.crc_fail + rx.len_fail;
                        if (m2_rxp_step(&rx, buf[k], &fr) == 1) up_frame(&up, now, &fr, &snd);
                        if (rx.crc_fail + rx.len_fail != cf) {
                            int j;
                            printf("  UPLINK FRAME FAILED at uplink byte %ld (t=%.2f s, consumer frames=%u): type %02X seq %u len %u, crc got %04X in frame %04X\n    first bytes:",
                                   rx.nbytes, (now - t0) / 1e6, up.p_frames, rx.bad_hdr[1], rx.bad_hdr[2] | (rx.bad_hdr[3] << 8), rx.bad_hdr[4] | (rx.bad_hdr[5] << 8), rx.bad_got, rx.bad_exp);
                            for (j = 0; j < rx.bad_n && j < 24; j++) printf(" %02X", rx.bad_hdr[j]);
                            if (rx.bad_n >= 10) printf("\n    word_index field %u", (unsigned)(rx.bad_hdr[6] | (rx.bad_hdr[7] << 8) | (rx.bad_hdr[8] << 16) | ((unsigned)rx.bad_hdr[9] << 24)));
                            printf("\n");
                        }
                    }
                }
                if (n < 0) { printf("  serial read error\n"); ok = 0; break; }
                /* while the file / segment is still being prepared the total timeout is not known yet: fail if nothing moves for 60 s */
                if (up.p_frames != prog_f || snd.acked_idx != prog_a || up.bd_seen != prog_b || !last_prog) { prog_f = up.p_frames; prog_a = snd.acked_idx; prog_b = up.bd_seen; last_prog = now; }
                if (c.gen_active && timeout_s <= 0 && !stalled && now - last_prog > 60000000) {
                    printf("  TIMEOUT: no progress for 60 s (acked %d of %d frames so far, consumer frames %u, BLOCK_DONE %d)\n", snd.acked_idx, snd.nf, up.p_frames, up.bd_seen);
                    ok = 0; break;
                }
                {   /* a .wv file still being prepared: a little more of it (playback goes on meanwhile) */
                    int pm = seg_on ? seg_more(&snd, &c, prep_idle) : prep_more(&snd, &c, prep_idle); prep_idle = 0;
                    if (pm < 0) { ok = 0; break; }
                    if (pm == 1 && timeout_s <= 0) tmo = (now - t0) / 1e6 + 60.0 + c.audio_s * 1.5 + c.nout * 20e-6;
                }
                if (up.have_status && up.st.fifo_fill > g_max_fill) g_max_fill = up.st.fifo_fill;
                if (c.gen_active) { g_prep_live = 1; if (up.have_play) g_under_prep = up.p_under; }
                snprintf(g_crumb, sizeof g_crumb, "freeing acknowledged frames (up to frame %d, %d BLOCK_DONE)", snd.acked_idx, up.bd_seen);
                sender_release(&snd, up.bd_seen);
                snprintf(g_crumb, sizeof g_crumb, "main loop (frame %d of %d sent, %d acknowledged)", snd.next_idx, snd.nf, snd.acked_idx);
                if (verbose && up.have_status && (up.n_status % 100) == 1)
                    printf("  status: seq=%04X consumed=%u descs=%u fill=%u ok=%u bad=%u consumer=%u under=%u ring=%u bd=%d\n", up.st.expected_seq, up.st.consumed - cb,
                           up.st.descs - db, up.st.fifo_fill, up.st.frames_ok, up.st.frames_bad, up.p_frames, up.p_under, up.p_level, up.bd_seen);
                /* what is playing now (7b): the consumer's frame count in every STATUS is the number of frames actually played */
                if (seg_on) { c.nparts = g_seg.ntr; c.part_end = g_seg.part_end; c.part_name = g_seg.part_name; }
                if (snd.reset_confirmed && up.have_play && up.p_frames > 0 && !c.expect_refuse) {
                    long pf = (long)up.p_frames - 1, tstart = 0; int k = 0;
                    if (c.nparts > 1) { while (k < c.nparts - 1 && pf >= c.part_end[k]) k++; tstart = k ? c.part_end[k - 1] : 0; }
                    if (k != cur_track) {
                        if (c.nparts > 1 && c.gen_active) printf("  [%6.2f s] now playing track %d: %s\n", (now - t0) / 1e6, k + 1, c.part_name[k]);
                        else if (c.nparts > 1) printf("  [%6.2f s] now playing track %d/%d: %s\n", (now - t0) / 1e6, k + 1, c.nparts, c.part_name[k]);
                        cur_track = k;
                    }
                    if (g_position && c.rate > 0 && now - last_pos >= 1000000) {
                        double at = c.t0_s + (double)((long)up.p_frames - tstart) / (double)c.rate;
                        int known = c.nparts > 1 ? c.part_end[k] != LONG_MAX : !c.gen_active;
                        double len = !known ? 0 : c.nparts > 1 ? (double)(c.part_end[k] - tstart) / (double)c.rate : c.t0_s + (seg_on ? g_seg.audio0 : c.audio_s);
                        if (!known) printf("  position %d:%05.2f (length known once prepared)%s\n", (int)(at / 60), fmod(at, 60.0), c.nparts > 1 ? "  (this track)" : "");
                        else printf("  position %d:%05.2f / %d:%05.2f%s\n", (int)(at / 60), fmod(at, 60.0), (int)(len / 60), fmod(len, 60.0),
                               c.nparts > 1 ? "  (this track)" : "");
                        last_pos = now;
                    }
                }
                /* refused format: finished once STATUS says so and has been stable for a while.  PLAY: everything sent and acknowledged, all
                   BLOCK_DONEs in, the consumer has played every frame (done + total known) */
                if (snd.reset_confirmed && up.have_play && c.expect_refuse) {
                    if ((up.p_flags & 4) && now - t0 > 400000) { finished = 1; break; }
                } else if (!c.gen_active && snd.reset_confirmed && snd.acked_idx >= snd.nf && up.have_play && up.bd_seen >= c.nblk && (up.p_flags & 0x90) == 0x90 &&
                           (up.st.desc_crc & 0xFFFF) == (uint32_t)c.nblk && up.st.consumed == cb + (uint32_t)snd.total_data) {
                    if (!t_done) t_done = now;
                    if (up.n_status > 0 && now - t_done > 30000) { finished = 1; break; }       /* let one more STATUS arrive */
                }
                if (ci == 0 && ncases > 1 && g_skip_s > 0 && up.p_frames > 0 && (now - t0) / 1e6 >= g_skip_s) {
                    printf("  SKIP: abandoning %s at %.1f s: consumer has played %u of %ld frames, %u bytes of compressed data still buffered, %d of %d BLOCK_DONE\n",
                           c.name, (now - t0) / 1e6, up.p_frames, c.frames, up.have_status ? up.st.fifo_fill : 0, up.bd_seen, c.nblk);
                    skipped = 1; break;
                }
                (void)0;
                if (g_stall_s > 0) {      /* simulated PC stall: stop sending, keep reading STATUS (--stall-at defaults to 0) */
                    double el = (now - t0) / 1e6, ph = el - (g_stall_at_s < 0 ? 0 : g_stall_at_s);
                    int in_st = 0;
                    if (ph >= 0) { if (g_stall_every_s > 0) ph = fmod(ph, g_stall_every_s); in_st = (ph < g_stall_s); }
                    if (in_st && !stalled) { stalled = 1; printf("  [%.1f s] PC STALL begins: buffered compressed data %u bytes, underruns %u\n", el, up.have_status ? up.st.fifo_fill : 0, up.p_under); }
                    if (!in_st && stalled) { stalled = 0; printf("  [%.1f s] PC stall ends:   buffered compressed data %u bytes, underruns %u\n", el, up.have_status ? up.st.fifo_fill : 0, up.p_under); }
                    if (in_st) { m2_sleep_us(1000); continue; }
                }
                {   /* send while the wire is (nearly) free: 2 ms ahead, 10 ms while the file is still being prepared (the decoding between
                       passes takes a few ms) */
                    /* USB link: one write per frame is one USB transfer with its own completion (~0.5 ms), which held the
                       Game Bub's link to ~520 KB/s with DSD's ~260-byte frames; there the frames of up to 20 ms of wire time are
                       gathered and written at once */
                    int usb = g_caps_known && (g_caps & CAP_USB);
                    int64_t ahead = usb ? 20000 : c.gen_active ? 10000 : 2000; int sent = 0, werr = 0, bn = 0;
                    while (now + ahead >= wire_free_at) {
                        int len;
                        snprintf(g_crumb, sizeof g_crumb, "sending frame %d of %d (acknowledged %d, freed up to %d)", snd.next_idx, snd.nf, snd.acked_idx, g_freed_to);
                        len = m2s_next_frame(&snd, now, fbuf, 0);
                        int o = 0, k;
                        if (len <= 0) break;
                        for (k = 0; k < len; k++) {
                            if (bytes_out < quiet) obuf[o++] = fbuf[k];
                            else o += m2_fault_apply(&flt, &rf, fbuf[k], obuf + o);
                        }
                        bytes_out += len; sent++;
                        if (usb) {
                            if (bn + o > (int)sizeof g_usb_batch) { if (m2p_write(p, g_usb_batch, bn) < 0) { werr = 1; break; } bn = 0; }
                            memcpy(g_usb_batch + bn, obuf, (size_t)o); bn += o;
                        } else if (o > 0 && m2p_write(p, obuf, o) < 0) { werr = 1; break; }
                        if (wire_free_at < now) wire_free_at = now;
                        wire_free_at += (int64_t)o * 10 * 1000000 / baud;
                        if (!c.gen_active && !usb) break;      /* one frame per pass (UART) */
                    }
                    if (!werr && bn > 0 && m2p_write(p, g_usb_batch, bn) < 0) werr = 1;
                    if (werr) { printf("  serial write error\n"); ok = 0; break; }
                    if (!sent) { if (c.gen_active) prep_idle = 1; else m2_sleep_us(100); }   /* nothing to send: prepare more instead */
                }
            }
            if (skipped) {
                printf("  (track skipped: the next case starts with a RESET; listen: the old audio must stop at once, with no click)\n");
                if (seg_on) {                   /* skip the track that is playing; the next segment starts with the one after it */
                    int k, cur = cur_track < 0 ? 0 : cur_track;
                    if (g_seg.tr_active) { free(g_gres.blk); memset(&g_gres, 0, sizeof g_gres); }
                    for (k = 0; k <= cur && k < g_seg.ntr; k++) res_kind[g_seg.part_ci[k]] = 'K';
                    free(c.blk);
                    ci = g_seg.part_ci[cur];    /* the loop moves on to the next file */
                    continue;
                }
                if (c.gen_active) { c.stream = NULL; memset(&g_gres, 0, sizeof g_gres); }   /* the generator's buffer; the next file frees it */
                free(c.stream); free(c.out); free(c.blk);
                res_kind[ci] = 'K';
                continue;
            }
            if (finished) {
                double secs = (m2_now_us() - t0) / 1e6;
                up.exp_buf_crc = snd.exp_data_crc; up.exp_buf2_crc = snd.exp_data2_crc; up.exp_data2 = snd.total_data2;
                ok = up_verdict(&up, c.name, secs, rx.crc_fail + rx.len_fail);
                printf("  link: rewinds %d, FPGA frames ok=%u bad=%u seq_drop=%u, flags=%02X, final seq %04X; injected flip=%ld drop=%ld dup=%ld ins=%ld burst=%ld\n",
                       snd.rewinds, up.st.frames_ok, up.st.frames_bad, up.st.drop_seq, up.st.flags, up.st.expected_seq,
                       flt.n_flip, flt.n_drop, flt.n_dup, flt.n_ins, flt.n_burst);
            } else { ok = 0; printf("M5 FAIL %s (not finished)\n", c.name); }
            res_kind[ci] = ok ? 'P' : 'F'; res_secs[ci] = (m2_now_us() - t0) / 1e6;
            if (!ok && g_load_msg[0] && !res_why[ci]) { res_why[ci] = (char *)malloc(strlen(g_load_msg) + 1); strcpy(res_why[ci], g_load_msg); }
            if (seg_on) {                       /* every track of the segment gets its verdict */
                int k;
                for (k = 1; k < g_seg.ntr; k++) { res_kind[g_seg.part_ci[k]] = ok ? 'P' : 'F'; res_join[g_seg.part_ci[k]] = 1; }
                if (!ok) nfail += g_seg.ntr;
                if (g_seg.tr_active) { free(g_gres.blk); memset(&g_gres, 0, sizeof g_gres); }
                free(c.blk); free(c.out);
                ci = (c.gen_active ? g_seg.ci + 1 : g_seg.next_ci) - 1;      /* the loop moves on to the next segment's first file */
                continue;
            }
            if (!ok) nfail++;
            if (c.gen_active) { c.stream = NULL; memset(&g_gres, 0, sizeof g_gres); }
            free(c.stream); free(c.out); free(c.blk); free(c.pcm);
            free(c.part_end); free((void *)c.part_name);
            if (g_old_gapless) { int q; for (q = 0; q < ncases; q++) { free(parts[q].stream); free(parts[q].out); free(parts[q].blk); } }
        }
        m2p_close(p);
        if (nrun > 1) {
            int np = 0, ns = 0;
            printf("\nSummary:\n");
            for (ci = 0; ci < nrun; ci++) {
                const char *k = res_kind[ci] == 'P' ? "PASS" : res_kind[ci] == 'S' ? "SKIP" : res_kind[ci] == 'K' ? "SKIPPED (track skip)" : "FAIL";
                np += res_kind[ci] == 'P'; ns += res_kind[ci] == 'S';
                printf("  %-5s %s%s", k, g_old_gapless ? "gapless stream" : cases[ci], res_join[ci] ? "  (gapless with the previous track)" : "");
                if (res_secs[ci] > 0) printf("  (%.1f s)", res_secs[ci]);
                if (res_why[ci]) printf("  -- %.110s", res_why[ci]);
                printf("\n");
            }
            printf("  %d passed, %d failed, %d skipped (format not supported yet)\n", np, nfail, ns);
        }
        printf("%s: %d case(s), %d failed\n", nfail ? "M5 FAIL" : "M5 ALL PASS", nrun, nfail);
    }
    return nfail ? 1 : 0;
}
