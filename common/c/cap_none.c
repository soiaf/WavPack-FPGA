// SPDX-License-Identifier: BSD-3-Clause
/* cap_none.c -- for builds without the stream generator (wv_stream_gen.c), such as the device's player (m5_dev, the Game Bub
 * firmware): the tiny decoder's decode-capture hooks do nothing. The device only parses block metadata (wvs.c) and never decodes
 * samples, so these are never called; they only satisfy the linker. */
#include "wavpack.h"
void cap_call_begin (WavpackStream *wps, uint32_t flags, uint32_t sample_count) { (void)wps; (void)flags; (void)sample_count; }
void cap_call_end (WavpackStream *wps, int32_t *buffer, uint32_t nframes, uint32_t flags, uint32_t crc, int muted, int skipped)
{ (void)wps; (void)buffer; (void)nframes; (void)flags; (void)crc; (void)muted; (void)skipped; }
