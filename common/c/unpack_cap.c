////////////////////////////////////////////////////////////////////////////
//                           **** WAVPACK ****                            //
//                  Hybrid Lossless Wavefile Compressor                   //
//              Copyright (c) 1998 - 2006 Conifer Software.               //
//                          All Rights Reserved.                          //
//      Distributed under the BSD Software License (see license.txt)      //
////////////////////////////////////////////////////////////////////////////

// unpack.c

// This module actually handles the decompression of the audio data, except
// for the entropy decoding which is handled by the words.c module. For
// maximum efficiency, the conversion is isolated to tight loops that handle
// an entire buffer.

#include "wavpack.h"
extern void cap_call_begin (WavpackStream *wps, uint32_t flags, uint32_t sample_count);
extern void cap_call_end (WavpackStream *wps, int32_t *buffer, uint32_t nframes, uint32_t flags, uint32_t crc, int muted, int skipped);

#include <stdlib.h>
#include <string.h>

#define LOSSY_MUTE

///////////////////////////// executable code ////////////////////////////////

// This function initializes everything required to unpack a WavPack block
// and must be called before unpack_samples() is called to obtain audio data.
// It is assumed that the WavpackHeader has been read into the wps->wphdr
// (in the current WavpackStream). This is where all the metadata blocks are
// scanned up to the one containing the audio bitstream.

int unpack_init (WavpackContext *wpc)
{
    WavpackStream *wps = &wpc->stream;
    WavpackMetadata wpmd;

    if (wps->wphdr.block_samples && wps->wphdr.block_index != (uint32_t) -1)
        wps->sample_index = wps->wphdr.block_index;

    wps->mute_error = FALSE;
    wps->crc = 0xffffffff;
    CLEAR (wps->wvbits);
    CLEAR (wps->decorr_passes);
    CLEAR (wps->w);
    CLEAR (wps->wvcbits);
    CLEAR (wps->dc);
    wps->wvc_ok = 0;

    while (read_metadata_buff (wpc, &wpmd)) {
        if (!process_metadata (wpc, &wpmd)) {
            strcpy (wpc->error_message, "invalid metadata!");
            return FALSE;
        }

        if (wpmd.id == ID_WV_BITSTREAM)
            break;
    }

    if (wps->wphdr.block_samples && !bs_is_open (&wps->wvbits)) {
        strcpy (wpc->error_message, "invalid WavPack file!");
        return FALSE;
    }

    if (wps->wphdr.block_samples) {
        if ((wps->wphdr.flags & INT32_DATA) && wps->int32_sent_bits)
            wpc->lossy_blocks = TRUE;

        if ((wps->wphdr.flags & FLOAT_DATA) &&
            wps->float_flags & (FLOAT_EXCEPTIONS | FLOAT_ZEROS_SENT | FLOAT_SHIFT_SENT | FLOAT_SHIFT_SAME))
                wpc->lossy_blocks = TRUE;
    }

    wps->wv_crc = wps->wphdr.crc;

    if (wps->wphdr.block_samples)
        wvc_attach (wpc);

    return TRUE;
}

// This function initialzes the main bitstream for audio samples, which must
// be in the "wv" file.

int init_wv_bitstream (WavpackContext *wpc, WavpackMetadata *wpmd)
{
    WavpackStream *wps = &wpc->stream;

    if (wpmd->data)
        bs_open_read (&wps->wvbits, wpmd->data, (unsigned char *) wpmd->data + wpmd->byte_length, NULL, 0);
    else if (wpmd->byte_length)
        bs_open_read (&wps->wvbits, wpc->read_buffer, wpc->read_buffer + sizeof (wpc->read_buffer),
            wpc->infile, wpmd->byte_length + (wpmd->byte_length & 1));

    return TRUE;
}

// Read decorrelation terms from specified metadata block into the
// decorr_passes array. The terms range from -3 to 8, plus 17 & 18;
// other values are reserved and generate errors for now. The delta
// ranges from 0 to 7 with all values valid. Note that the terms are
// stored in the opposite order in the decorr_passes array compared
// to packing.

int read_decorr_terms (WavpackStream *wps, WavpackMetadata *wpmd)
{
    int termcnt = wpmd->byte_length;
    uchar *byteptr = wpmd->data;
    struct decorr_pass *dpp;

    if (termcnt > MAX_NTERMS)
        return FALSE;

    wps->num_terms = termcnt;

    for (dpp = wps->decorr_passes + termcnt - 1; termcnt--; dpp--) {
        dpp->term = (int)(*byteptr & 0x1f) - 5;
        dpp->delta = (*byteptr++ >> 5) & 0x7;

        if (!dpp->term || dpp->term < -3 || (dpp->term > MAX_TERM && dpp->term < 17) || dpp->term > 18)
            return FALSE;
    }

    return TRUE;
}

// Read decorrelation weights from specified metadata block into the
// decorr_passes array. The weights range +/-1024, but are rounded and
// truncated to fit in signed chars for metadata storage. Weights are
// separate for the two channels and are specified from the "last" term
// (first during encode). Unspecified weights are set to zero.

int read_decorr_weights (WavpackStream *wps, WavpackMetadata *wpmd)
{
    int termcnt = wpmd->byte_length, tcount;
    signed char *byteptr = wpmd->data;
    struct decorr_pass *dpp;

    if (!(wps->wphdr.flags & MONO_DATA))
        termcnt /= 2;

    if (termcnt > wps->num_terms)
        return FALSE;

    for (tcount = wps->num_terms, dpp = wps->decorr_passes; tcount--; dpp++)
        dpp->weight_A = dpp->weight_B = 0;

    while (--dpp >= wps->decorr_passes && termcnt--) {
        dpp->weight_A = restore_weight (*byteptr++);

        if (!(wps->wphdr.flags & MONO_DATA))
            dpp->weight_B = restore_weight (*byteptr++);
    }

    return TRUE;
}

// Read decorrelation samples from specified metadata block into the
// decorr_passes array. The samples are signed 32-bit values, but are
// converted to signed log2 values for storage in metadata. Values are
// stored for both channels and are specified from the "last" term
// (first during encode) with unspecified samples set to zero. The
// number of samples stored varies with the actual term value, so
// those must obviously come first in the metadata.

int read_decorr_samples (WavpackStream *wps, WavpackMetadata *wpmd)
{
    uchar *byteptr = wpmd->data;
    uchar *endptr = byteptr + wpmd->byte_length;
    struct decorr_pass *dpp;
    int tcount;

    for (tcount = wps->num_terms, dpp = wps->decorr_passes; tcount--; dpp++) {
        CLEAR (dpp->samples_A);
        CLEAR (dpp->samples_B);
    }

    if (wps->wphdr.version == 0x402 && (wps->wphdr.flags & HYBRID_FLAG)) {
        wps->dc.error [0] = exp2s ((short)(byteptr [0] + (byteptr [1] << 8)));      // used only with a .wvc (noise shaping)
        byteptr += 2;

        if (!(wps->wphdr.flags & MONO_DATA)) {
            wps->dc.error [1] = exp2s ((short)(byteptr [0] + (byteptr [1] << 8)));
            byteptr += 2;
        }
    }

    while (dpp-- > wps->decorr_passes && byteptr < endptr)
        if (dpp->term > MAX_TERM) {
            dpp->samples_A [0] = exp2s ((short)(byteptr [0] + (byteptr [1] << 8)));
            dpp->samples_A [1] = exp2s ((short)(byteptr [2] + (byteptr [3] << 8)));
            byteptr += 4;

            if (!(wps->wphdr.flags & MONO_DATA)) {
                dpp->samples_B [0] = exp2s ((short)(byteptr [0] + (byteptr [1] << 8)));
                dpp->samples_B [1] = exp2s ((short)(byteptr [2] + (byteptr [3] << 8)));
                byteptr += 4;
            }
        }
        else if (dpp->term < 0) {
            dpp->samples_A [0] = exp2s ((short)(byteptr [0] + (byteptr [1] << 8)));
            dpp->samples_B [0] = exp2s ((short)(byteptr [2] + (byteptr [3] << 8)));
            byteptr += 4;
        }
        else {
            int m = 0, cnt = dpp->term;

            while (cnt--) {
                dpp->samples_A [m] = exp2s ((short)(byteptr [0] + (byteptr [1] << 8)));
                byteptr += 2;

                if (!(wps->wphdr.flags & MONO_DATA)) {
                    dpp->samples_B [m] = exp2s ((short)(byteptr [0] + (byteptr [1] << 8)));
                    byteptr += 2;
                }

                m++;
            }
        }

    return byteptr == endptr;
}

// Read the int32 data from the specified metadata into the specified stream.
// This data is used for integer data that has more than 24 bits of magnitude
// or, in some cases, used to eliminate redundant bits from any audio stream.

int read_int32_info (WavpackStream *wps, WavpackMetadata *wpmd)
{
    int bytecnt = wpmd->byte_length;
    char *byteptr = wpmd->data;

    if (bytecnt != 4)
        return FALSE;

    wps->int32_sent_bits = *byteptr++;
    wps->int32_zeros = *byteptr++;
    wps->int32_ones = *byteptr++;
    wps->int32_dups = *byteptr;
    return TRUE;
}

// Read multichannel information from metadata. The first byte is the total
// number of channels and the following bytes represent the channel_mask
// as described for Microsoft WAVEFORMATEX.

int read_channel_info (WavpackContext *wpc, WavpackMetadata *wpmd)
{
    int bytecnt = wpmd->byte_length, shift = 0;
    char *byteptr = wpmd->data;
    uint32_t mask = 0;

    if (!bytecnt || bytecnt > 5)
        return FALSE;

    wpc->config.num_channels = *byteptr++;

    while (--bytecnt) {
        mask |= (uint32_t) *byteptr++ << shift;
        shift += 8;
    }

    wpc->config.channel_mask = mask;
    return TRUE;
}

// Read configuration information from metadata.

int read_config_info (WavpackContext *wpc, WavpackMetadata *wpmd)
{
    int bytecnt = wpmd->byte_length;
    uchar *byteptr = wpmd->data;

    if (bytecnt >= 3) {
        wpc->config.flags &= 0xff;
        wpc->config.flags |= (int32_t) *byteptr++ << 8;
        wpc->config.flags |= (int32_t) *byteptr++ << 16;
        wpc->config.flags |= (uint32_t) *byteptr << 24;
    }

    return TRUE;
}

// This monster actually unpacks the WavPack bitstream(s) into the specified
// buffer as 32-bit integers or floats (depending on orignal data). Lossy
// samples will be clipped to their original limits (i.e. 8-bit samples are
// clipped to -128/+127) but are still returned in int32_ts. It is up to the
// caller to potentially reformat this for the final output including any
// multichannel distribution, block alignment or endian compensation. The
// function unpack_init() must have been called and the entire WavPack block
// must still be visible (although wps->blockbuff will not be accessed again).
// For maximum clarity, the function is broken up into segments that handle
// various modes. This makes for a few extra infrequent flag checks, but
// makes the code easier to follow because the nesting does not become so
// deep. For maximum efficiency, the conversion is isolated to tight loops
// that handle an entire buffer. The function returns the total number of
// samples unpacked, which can be less than the number requested if an error
// occurs or the end of the block is reached.

#if defined(CPU_COLDFIRE) && !defined(SIMULATOR)
extern void decorr_stereo_pass_cont_mcf5249 (struct decorr_pass *dpp, int32_t *buffer, int32_t sample_count);
#elif defined(CPU_ARM) && !defined(SIMULATOR)
extern void decorr_stereo_pass_cont_arm (struct decorr_pass *dpp, int32_t *buffer, int32_t sample_count);
extern void decorr_stereo_pass_cont_arml (struct decorr_pass *dpp, int32_t *buffer, int32_t sample_count);
#else
static void decorr_stereo_pass_cont (struct decorr_pass *dpp, int32_t *buffer, int32_t sample_count);
#endif

static void decorr_mono_pass (struct decorr_pass *dpp, int32_t *buffer, int32_t sample_count);
static void decorr_stereo_pass (struct decorr_pass *dpp, int32_t *buffer, int32_t sample_count);
static void fixup_samples (WavpackStream *wps, int32_t *buffer, uint32_t sample_count);
static int32_t unpack_samples_wvc (WavpackContext *wpc, int32_t *buffer, uint32_t sample_count);

int32_t unpack_samples (WavpackContext *wpc, int32_t *buffer, uint32_t sample_count)
{
    WavpackStream *wps = &wpc->stream;
    uint32_t flags = wps->wphdr.flags, crc = wps->crc, i;
    int32_t mute_limit = (1L << ((flags & MAG_MASK) >> MAG_LSB)) + 2;
    struct decorr_pass *dpp;
    int32_t *bptr, *eptr;
    int tcount;
    int cap_muted = 0;

    if (wps->sample_index + sample_count > wps->wphdr.block_index + wps->wphdr.block_samples)
        sample_count = wps->wphdr.block_index + wps->wphdr.block_samples - wps->sample_index;

    cap_call_begin (wps, flags, sample_count);

    if (wps->mute_error) {
        memset (buffer, 0, sample_count * (flags & MONO_FLAG ? 4 : 8));
        wps->sample_index += sample_count;
        cap_call_end (wps, buffer, sample_count, flags, wps->crc, 1, 1);
        return sample_count;
    }

    if (wps->wvc_ok)
        return unpack_samples_wvc (wpc, buffer, sample_count);

    if (flags & HYBRID_FLAG)
        mute_limit *= 2;

    ///////////////////// handle version 4 mono data /////////////////////////

    if (flags & MONO_DATA) {
        eptr = buffer + sample_count;
        i = get_words (buffer, sample_count, flags, &wps->w, &wps->wvbits, NULL, NULL);

        for (tcount = wps->num_terms, dpp = wps->decorr_passes; tcount--; dpp++)
            decorr_mono_pass (dpp, buffer, sample_count);

        for (bptr = buffer; bptr < eptr; ++bptr) {
            if (labs (bptr [0]) > mute_limit) {
                i = bptr - buffer;
                break;
            }

            crc = crc * 3 + bptr [0];
        }
    }

    //////////////////// handle version 4 stereo data ////////////////////////

    else {
        eptr = buffer + (sample_count * 2);
        i = get_words (buffer, sample_count, flags, &wps->w, &wps->wvbits, NULL, NULL);

        if (sample_count < 16)
            for (tcount = wps->num_terms, dpp = wps->decorr_passes; tcount--; dpp++)
                decorr_stereo_pass (dpp, buffer, sample_count);
        else
            for (tcount = wps->num_terms, dpp = wps->decorr_passes; tcount--; dpp++) {
                decorr_stereo_pass (dpp, buffer, 8);
#if defined(CPU_COLDFIRE) && !defined(SIMULATOR)
                decorr_stereo_pass_cont_mcf5249 (dpp, buffer + 16, sample_count - 8);
#elif defined(CPU_ARM) && !defined(SIMULATOR)
                if (((flags & MAG_MASK) >> MAG_LSB) > 15)
                    decorr_stereo_pass_cont_arml (dpp, buffer + 16, sample_count - 8);
                else
                    decorr_stereo_pass_cont_arm (dpp, buffer + 16, sample_count - 8);
#else
                decorr_stereo_pass_cont (dpp, buffer + 16, sample_count - 8);
#endif
            }

        if (flags & JOINT_STEREO)
            for (bptr = buffer; bptr < eptr; bptr += 2) {
                bptr [0] += (bptr [1] -= (bptr [0] >> 1));

                if (labs (bptr [0]) > mute_limit || labs (bptr [1]) > mute_limit) {
                    i = (bptr - buffer) / 2;
                    break;
                }

                crc = (crc * 3 + bptr [0]) * 3 + bptr [1];
            }
        else
            for (bptr = buffer; bptr < eptr; bptr += 2) {
                if (labs (bptr [0]) > mute_limit || labs (bptr [1]) > mute_limit) {
                    i = (bptr - buffer) / 2;
                    break;
                }

                crc = (crc * 3 + bptr [0]) * 3 + bptr [1];
            }
    }

    if (i != sample_count) {
        memset (buffer, 0, sample_count * (flags & MONO_FLAG ? 4 : 8));
        wps->mute_error = TRUE;
        cap_muted = 1;
        i = sample_count;
    }

    fixup_samples (wps, buffer, i);

    if (flags & FALSE_STEREO) {
        int32_t *dptr = buffer + i * 2;
        int32_t *sptr = buffer + i;
        int32_t c = i;

        while (c--) {
            *--dptr = *--sptr;
            *--dptr = *sptr;
        }
    }

    wps->sample_index += i;
    wps->crc = crc;

    cap_call_end (wps, buffer, i, flags, crc, cap_muted, 0);
    return i;
}

static void decorr_stereo_pass (struct decorr_pass *dpp, int32_t *buffer, int32_t sample_count)
{
    int32_t delta = dpp->delta, weight_A = dpp->weight_A, weight_B = dpp->weight_B;
    int32_t *bptr, *eptr = buffer + (sample_count * 2), sam_A, sam_B;
    int m, k;

    switch (dpp->term) {

        case 17:
            for (bptr = buffer; bptr < eptr; bptr += 2) {
                sam_A = 2 * dpp->samples_A [0] - dpp->samples_A [1];
                dpp->samples_A [1] = dpp->samples_A [0];
                dpp->samples_A [0] = apply_weight (weight_A, sam_A) + bptr [0];
                update_weight (weight_A, delta, sam_A, bptr [0]);
                bptr [0] = dpp->samples_A [0];

                sam_A = 2 * dpp->samples_B [0] - dpp->samples_B [1];
                dpp->samples_B [1] = dpp->samples_B [0];
                dpp->samples_B [0] = apply_weight (weight_B, sam_A) + bptr [1];
                update_weight (weight_B, delta, sam_A, bptr [1]);
                bptr [1] = dpp->samples_B [0];
            }

            break;

        case 18:
            for (bptr = buffer; bptr < eptr; bptr += 2) {
                sam_A = (3 * dpp->samples_A [0] - dpp->samples_A [1]) >> 1;
                dpp->samples_A [1] = dpp->samples_A [0];
                dpp->samples_A [0] = apply_weight (weight_A, sam_A) + bptr [0];
                update_weight (weight_A, delta, sam_A, bptr [0]);
                bptr [0] = dpp->samples_A [0];

                sam_A = (3 * dpp->samples_B [0] - dpp->samples_B [1]) >> 1;
                dpp->samples_B [1] = dpp->samples_B [0];
                dpp->samples_B [0] = apply_weight (weight_B, sam_A) + bptr [1];
                update_weight (weight_B, delta, sam_A, bptr [1]);
                bptr [1] = dpp->samples_B [0];
            }

            break;

        default:
            for (m = 0, k = dpp->term & (MAX_TERM - 1), bptr = buffer; bptr < eptr; bptr += 2) {
                sam_A = dpp->samples_A [m];
                dpp->samples_A [k] = apply_weight (weight_A, sam_A) + bptr [0];
                update_weight (weight_A, delta, sam_A, bptr [0]);
                bptr [0] = dpp->samples_A [k];

                sam_A = dpp->samples_B [m];
                dpp->samples_B [k] = apply_weight (weight_B, sam_A) + bptr [1];
                update_weight (weight_B, delta, sam_A, bptr [1]);
                bptr [1] = dpp->samples_B [k];

                m = (m + 1) & (MAX_TERM - 1);
                k = (k + 1) & (MAX_TERM - 1);
            }

            if (m) {
                int32_t temp_samples [MAX_TERM];

                memcpy (temp_samples, dpp->samples_A, sizeof (dpp->samples_A));

                for (k = 0; k < MAX_TERM; k++, m++)
                    dpp->samples_A [k] = temp_samples [m & (MAX_TERM - 1)];

                memcpy (temp_samples, dpp->samples_B, sizeof (dpp->samples_B));

                for (k = 0; k < MAX_TERM; k++, m++)
                    dpp->samples_B [k] = temp_samples [m & (MAX_TERM - 1)];
            }

            break;

        case -1:
            for (bptr = buffer; bptr < eptr; bptr += 2) {
                sam_A = bptr [0] + apply_weight (weight_A, dpp->samples_A [0]);
                update_weight_clip (weight_A, delta, dpp->samples_A [0], bptr [0]);
                bptr [0] = sam_A;
                dpp->samples_A [0] = bptr [1] + apply_weight (weight_B, sam_A);
                update_weight_clip (weight_B, delta, sam_A, bptr [1]);
                bptr [1] = dpp->samples_A [0];
            }

            break;

        case -2:
            for (bptr = buffer; bptr < eptr; bptr += 2) {
                sam_B = bptr [1] + apply_weight (weight_B, dpp->samples_B [0]);
                update_weight_clip (weight_B, delta, dpp->samples_B [0], bptr [1]);
                bptr [1] = sam_B;
                dpp->samples_B [0] = bptr [0] + apply_weight (weight_A, sam_B);
                update_weight_clip (weight_A, delta, sam_B, bptr [0]);
                bptr [0] = dpp->samples_B [0];
            }

            break;

        case -3:
            for (bptr = buffer; bptr < eptr; bptr += 2) {
                sam_A = bptr [0] + apply_weight (weight_A, dpp->samples_A [0]);
                update_weight_clip (weight_A, delta, dpp->samples_A [0], bptr [0]);
                sam_B = bptr [1] + apply_weight (weight_B, dpp->samples_B [0]);
                update_weight_clip (weight_B, delta, dpp->samples_B [0], bptr [1]);
                bptr [0] = dpp->samples_B [0] = sam_A;
                bptr [1] = dpp->samples_A [0] = sam_B;
            }

            break;
    }

    dpp->weight_A = weight_A;
    dpp->weight_B = weight_B;
}

#if (!defined(CPU_COLDFIRE) && !defined(CPU_ARM)) || defined(SIMULATOR)

static void decorr_stereo_pass_cont (struct decorr_pass *dpp, int32_t *buffer, int32_t sample_count)
{
    int32_t delta = dpp->delta, weight_A = dpp->weight_A, weight_B = dpp->weight_B;
    int32_t *bptr, *tptr, *eptr = buffer + (sample_count * 2), sam_A, sam_B;
    int k, i;

    switch (dpp->term) {

        case 17:
            for (bptr = buffer; bptr < eptr; bptr += 2) {
                sam_A = 2 * bptr [-2] - bptr [-4];
                bptr [0] = apply_weight (weight_A, sam_A) + (sam_B = bptr [0]);
                update_weight (weight_A, delta, sam_A, sam_B);

                sam_A = 2 * bptr [-1] - bptr [-3];
                bptr [1] = apply_weight (weight_B, sam_A) + (sam_B = bptr [1]);
                update_weight (weight_B, delta, sam_A, sam_B);
            }

            dpp->samples_B [0] = bptr [-1];
            dpp->samples_A [0] = bptr [-2];
            dpp->samples_B [1] = bptr [-3];
            dpp->samples_A [1] = bptr [-4];
            break;

        case 18:
            for (bptr = buffer; bptr < eptr; bptr += 2) {
                sam_A = (3 * bptr [-2] - bptr [-4]) >> 1;
                bptr [0] = apply_weight (weight_A, sam_A) + (sam_B = bptr [0]);
                update_weight (weight_A, delta, sam_A, sam_B);

                sam_A = (3 * bptr [-1] - bptr [-3]) >> 1;
                bptr [1] = apply_weight (weight_B, sam_A) + (sam_B = bptr [1]);
                update_weight (weight_B, delta, sam_A, sam_B);
            }

            dpp->samples_B [0] = bptr [-1];
            dpp->samples_A [0] = bptr [-2];
            dpp->samples_B [1] = bptr [-3];
            dpp->samples_A [1] = bptr [-4];
            break;

        default:
            for (bptr = buffer, tptr = buffer - (dpp->term * 2); bptr < eptr; bptr += 2, tptr += 2) {
                bptr [0] = apply_weight (weight_A, tptr [0]) + (sam_A = bptr [0]);
                update_weight (weight_A, delta, tptr [0], sam_A);

                bptr [1] = apply_weight (weight_B, tptr [1]) + (sam_A = bptr [1]);
                update_weight (weight_B, delta, tptr [1], sam_A);
            }

            for (k = dpp->term - 1, i = 8; i--; k--) {
                dpp->samples_B [k & (MAX_TERM - 1)] = *--bptr;
                dpp->samples_A [k & (MAX_TERM - 1)] = *--bptr;
            }

            break;

        case -1:
            for (bptr = buffer; bptr < eptr; bptr += 2) {
                bptr [0] = apply_weight (weight_A, bptr [-1]) + (sam_A = bptr [0]);
                update_weight_clip (weight_A, delta, bptr [-1], sam_A);
                bptr [1] = apply_weight (weight_B, bptr [0]) + (sam_A = bptr [1]);
                update_weight_clip (weight_B, delta, bptr [0], sam_A);
            }

            dpp->samples_A [0] = bptr [-1];
            break;

        case -2:
            for (bptr = buffer; bptr < eptr; bptr += 2) {
                bptr [1] = apply_weight (weight_B, bptr [-2]) + (sam_A = bptr [1]);
                update_weight_clip (weight_B, delta, bptr [-2], sam_A);
                bptr [0] = apply_weight (weight_A, bptr [1]) + (sam_A = bptr [0]);
                update_weight_clip (weight_A, delta, bptr [1], sam_A);
            }

            dpp->samples_B [0] = bptr [-2];
            break;

        case -3:
            for (bptr = buffer; bptr < eptr; bptr += 2) {
                bptr [0] = apply_weight (weight_A, bptr [-1]) + (sam_A = bptr [0]);
                update_weight_clip (weight_A, delta, bptr [-1], sam_A);
                bptr [1] = apply_weight (weight_B, bptr [-2]) + (sam_A = bptr [1]);
                update_weight_clip (weight_B, delta, bptr [-2], sam_A);
            }

            dpp->samples_A [0] = bptr [-1];
            dpp->samples_B [0] = bptr [-2];
            break;
    }

    dpp->weight_A = weight_A;
    dpp->weight_B = weight_B;
}

#endif

static void decorr_mono_pass (struct decorr_pass *dpp, int32_t *buffer, int32_t sample_count)
{
    int32_t delta = dpp->delta, weight_A = dpp->weight_A;
    int32_t *bptr, *eptr = buffer + sample_count, sam_A;
    int m, k;

    switch (dpp->term) {

        case 17:
            for (bptr = buffer; bptr < eptr; bptr++) {
                sam_A = 2 * dpp->samples_A [0] - dpp->samples_A [1];
                dpp->samples_A [1] = dpp->samples_A [0];
                dpp->samples_A [0] = apply_weight (weight_A, sam_A) + bptr [0];
                update_weight (weight_A, delta, sam_A, bptr [0]);
                bptr [0] = dpp->samples_A [0];
            }

            break;

        case 18:
            for (bptr = buffer; bptr < eptr; bptr++) {
                sam_A = (3 * dpp->samples_A [0] - dpp->samples_A [1]) >> 1;
                dpp->samples_A [1] = dpp->samples_A [0];
                dpp->samples_A [0] = apply_weight (weight_A, sam_A) + bptr [0];
                update_weight (weight_A, delta, sam_A, bptr [0]);
                bptr [0] = dpp->samples_A [0];
            }

            break;

        default:
            for (m = 0, k = dpp->term & (MAX_TERM - 1), bptr = buffer; bptr < eptr; bptr++) {
                sam_A = dpp->samples_A [m];
                dpp->samples_A [k] = apply_weight (weight_A, sam_A) + bptr [0];
                update_weight (weight_A, delta, sam_A, bptr [0]);
                bptr [0] = dpp->samples_A [k];
                m = (m + 1) & (MAX_TERM - 1);
                k = (k + 1) & (MAX_TERM - 1);
            }

            if (m) {
                int32_t temp_samples [MAX_TERM];

                memcpy (temp_samples, dpp->samples_A, sizeof (dpp->samples_A));

                for (k = 0; k < MAX_TERM; k++, m++)
                    dpp->samples_A [k] = temp_samples [m & (MAX_TERM - 1)];
            }

            break;
    }

    dpp->weight_A = weight_A;
}


// This is a helper function for unpack_samples() that applies several final
// operations. First, if the data is 32-bit float data, then that conversion
// is done in the float.c module (whether lossy or lossless) and we return.
// Otherwise, if the extended integer data applies, then that operation is
// executed first. If the unpacked data is lossy (and not corrected) then
// it is clipped and shifted in a single operation. Otherwise, if it's
// lossless then the last step is to apply the final shift (if any).

static void fixup_samples (WavpackStream *wps, int32_t *buffer, uint32_t sample_count)
{
    uint32_t flags = wps->wphdr.flags;
    int shift = (flags & SHIFT_MASK) >> SHIFT_LSB;

    if (flags & FLOAT_DATA) {
        float_values (wps, buffer, (flags & MONO_FLAG) ? sample_count : sample_count * 2);
        return;
    }

    if (flags & INT32_DATA) {
        uint32_t count = (flags & MONO_FLAG) ? sample_count : sample_count * 2;
        int sent_bits = wps->int32_sent_bits & 0x1f, zeros = wps->int32_zeros & 0x1f;
        int ones = wps->int32_ones & 0x1f, dups = wps->int32_dups & 0x1f;
        int32_t *dptr = buffer;

        // as the library (WavPack 5.9.0 fixup_samples): without sent bits, the low bits are restored per value, for hybrid lossy
        // blocks too; only a 32-bit lossy block first turns up to 8 of them into the shift (2026-10-30: this copy made them all a
        // shift for lossy blocks, off by up to 2^n - 1 against the library; found by common/sim/difffuzz.py)
        if (!sent_bits && (zeros + ones + dups)) {
            if ((flags & HYBRID_FLAG) && !wps->wvc_ok && (flags & BYTES_STORED) == 3)
                while (shift < 8 && (zeros + ones + dups)) {
                    if (zeros) zeros--; else if (ones) ones--; else dups--;
                    shift++;
                }
            while (count--) {
                if (zeros)
                    *dptr <<= zeros;
                else if (ones)
                    *dptr = ((*dptr + 1) << ones) - 1;
                else if (dups)
                    *dptr = ((*dptr + (*dptr & 1)) << dups) - (*dptr & 1);

                dptr++;
            }
        }
        else
            shift += zeros + sent_bits + ones + dups;
    }

    if ((flags & HYBRID_FLAG) && !wps->wvc_ok) {           // hybrid lossy only: a .wvc block is exact, never clipped
        int32_t min_value, max_value, min_shifted, max_shifted;

        switch (flags & BYTES_STORED) {
            case 0:
                min_shifted = (min_value = -128 >> shift) << shift;
                max_shifted = (max_value = 127 >> shift) << shift;
                break;

            case 1:
                min_shifted = (min_value = -32768 >> shift) << shift;
                max_shifted = (max_value = 32767 >> shift) << shift;
                break;

            case 2:
                min_shifted = (min_value = -8388608 >> shift) << shift;
                max_shifted = (max_value = 8388607 >> shift) << shift;
                break;

            case 3:
            default:
                min_shifted = (min_value = (int32_t) 0x80000000 >> shift) << shift;
                max_shifted = (max_value = (int32_t) 0x7FFFFFFF >> shift) << shift;
                break;
        }

        if (!(flags & MONO_FLAG))
            sample_count *= 2;

        while (sample_count--) {
            if (*buffer < min_value)
                *buffer++ = min_shifted;
            else if (*buffer > max_value)
                *buffer++ = max_shifted;
            else
                *buffer++ <<= shift;
        }
    }
    else if (shift) {
        if (!(flags & MONO_FLAG))
            sample_count *= 2;

        while (sample_count--)
            *buffer++ <<= shift;
    }
}

// This function checks the crc value(s) for an unpacked block, returning the
// number of actual crc errors detected for the block. The block must be
// completely unpacked before this test is valid. For losslessly unpacked
// blocks of float or extended integer data the extended crc is also checked.
// Note that WavPack's crc is not a CCITT approved polynomial algorithm, but
// is a much simpler method that is virtually as robust for real world data.

int check_crc_error (WavpackContext *wpc)
{
    WavpackStream *wps = &wpc->stream;
    int result = 0;

    if (wps->crc != wps->wphdr.crc)
        ++result;

    return result;
}

/////////////////////////// hybrid lossless (.wvc) ////////////////////////////
//
// Added 2026-10-25, following WavPack 5.9.0 (open_utils.c read_wvc_block / match_wvc_header / WavpackVerifySingleBlock,
// decorr_utils.c read_shaping_info, unpack.c unpack_samples). The .wvc file is held in memory (WavpackSetCorrection).
// The reconstruction keeps this decoder's term-major structure (each decorrelation term runs over the whole buffer), which
// is also how the FPGA core works: the lossy decode is unchanged, and the corrections ride along in a second buffer.

static uint32_t le32 (const uchar *p) { return p [0] | (p [1] << 8) | (p [2] << 16) | ((uint32_t) p [3] << 24); }

// the block's own checksum (ID_BLOCK_CHECKSUM), as WavpackVerifySingleBlock: FALSE when the block is malformed or the
// checksum is present and wrong
static int wvc_block_ok (const uchar *blk, uint32_t blen)
{
    uint32_t bcount, meta_bc;
    const uchar *dp;

    if (blen < 32 || le32 (blk + 4) + 8 > blen || le32 (blk + 4) + 8 < 32)
        return FALSE;

    bcount = le32 (blk + 4) - 24;
    dp = blk + 32;

    while (bcount >= 2) {
        uchar meta_id = *dp++, c1 = *dp++;

        meta_bc = c1 << 1;
        bcount -= 2;

        if (meta_id & ID_LARGE) {
            if (bcount < 2)
                return FALSE;

            meta_bc += ((uint32_t) dp [0] << 9) + ((uint32_t) dp [1] << 17);
            dp += 2;
            bcount -= 2;
        }

        if (bcount < meta_bc)
            return FALSE;

        if ((meta_id & 0x3f) == (ID_OPTIONAL_DATA | 0xf)) {             // ID_BLOCK_CHECKSUM
            int wcount = (int)(dp - 2 - blk) >> 1;
            const uchar *csptr = blk;
            uint32_t csum = (uint32_t) -1;

            if ((meta_id & ID_ODD_SIZE) || meta_bc < 2 || meta_bc > 4)
                return FALSE;

            while (wcount--) {
                csum = (csum * 3) + csptr [0] + (csptr [1] << 8);
                csptr += 2;
            }

            if (meta_bc == 4) {
                if (le32 (dp) != csum)
                    return FALSE;
            }
            else {
                csum ^= csum >> 16;

                if (dp [0] != (csum & 0xff) || dp [1] != ((csum >> 8) & 0xff))
                    return FALSE;
            }
        }

        bcount -= meta_bc;
        dp += meta_bc;
    }

    return bcount == 0;
}

// not static (2026-10-27): wvs.c, the streaming frame builder, pairs .wvc blocks itself and applies their shaping data with it
int read_shaping_info (WavpackStream *wps, const uchar *byteptr, uint32_t byte_length)
{
    int mono = (wps->wphdr.flags & MONO_DATA) ? 1 : 0;

    if (byte_length == 2) {
        wps->dc.shaping_acc [0] = (uint32_t) restore_weight ((signed char) byteptr [0]) << 16;
        wps->dc.shaping_acc [1] = (uint32_t) restore_weight ((signed char) byteptr [1]) << 16;
        return TRUE;
    }
    else if (byte_length >= (uint32_t)(mono ? 4 : 8)) {
        wps->dc.error [0] = exp2s ((short)(byteptr [0] + (byteptr [1] << 8)));
        wps->dc.shaping_acc [0] = exp2s ((short)(byteptr [2] + (byteptr [3] << 8)));
        byteptr += 4;

        if (!mono) {
            wps->dc.error [1] = exp2s ((short)(byteptr [0] + (byteptr [1] << 8)));
            wps->dc.shaping_acc [1] = exp2s ((short)(byteptr [2] + (byteptr [3] << 8)));
            byteptr += 4;
        }

        if (byte_length == (uint32_t)(mono ? 6 : 12)) {
            wps->dc.shaping_delta [0] = exp2s ((short)(byteptr [0] + (byteptr [1] << 8)));

            if (!mono)
                wps->dc.shaping_delta [1] = exp2s ((short)(byteptr [2] + (byteptr [3] << 8)));
        }

        return TRUE;
    }

    return FALSE;
}

// Find the .wvc block that matches the current .wv block (same block index and sample count, first channel pair) and
// set up its correction bitstream and noise shaping state. Blocks before it are skipped; a later block is left for later
// (the .wv block then has no correction and decodes lossy, as in the library).
void wvc_attach (WavpackContext *wpc)
{
    WavpackStream *wps = &wpc->stream;
    uint32_t pos = wpc->wvc_scan;
    int again = 0;

    wps->wvc_pay_off = wps->wvc_pay_len = 0;

    if (!wpc->wvc_data || !wps->wphdr.block_samples || !(wps->wphdr.flags & HYBRID_FLAG) || !(wps->wphdr.flags & INITIAL_BLOCK))
        return;

    if (wpc->wvc_last_ok && wps->wphdr.block_index == wpc->wvc_last_idx) {     // the same block set up again (decoded again)
        pos = wpc->wvc_last_pos;
        again = 1;
    }

    while (pos + 32 <= wpc->wvc_len) {
        const uchar *h = wpc->wvc_data + pos;
        uint32_t blen, bidx, bsam, bflags;

        if (h [0] != 'w' || h [1] != 'v' || h [2] != 'p' || h [3] != 'k') {
            pos++;
            continue;
        }

        blen = le32 (h + 4) + 8;
        bidx = le32 (h + 16);
        bsam = le32 (h + 20);
        bflags = le32 (h + 24);

        if (blen < 32 || pos + blen > wpc->wvc_len) {          // truncated: nothing more to use
            pos = wpc->wvc_len;
            break;
        }

        if (bidx == wps->wphdr.block_index && bsam == wps->wphdr.block_samples && (bflags & INITIAL_BLOCK)) {
            const uchar *dp = h + 32, *ep = h + blen;

            wpc->wvc_scan = pos + blen;
            wpc->wvc_last_ok = 1; wpc->wvc_last_idx = bidx; wpc->wvc_last_pos = pos;

            if (bflags != wps->wphdr.flags || !wvc_block_ok (h, blen)) {
                if (!again) wpc->wvc_bad++;
                return;
            }

            while (dp + 2 <= ep) {
                uchar id = dp [0];
                uint32_t len = dp [1] << 1;

                dp += 2;

                if (id & ID_LARGE) {
                    len += ((uint32_t) dp [0] << 9) + ((uint32_t) dp [1] << 17);
                    dp += 2;
                }

                if (dp + len > ep)
                    break;

                switch (id & 0x3f) {
                    case ID_SHAPING_WEIGHTS:
                        if (!read_shaping_info (wps, dp, len - ((id & ID_ODD_SIZE) ? 1 : 0))) {
                            if (!again) wpc->wvc_bad++;
                            CLEAR (wps->dc);
                            return;
                        }

                        break;

                    case ID_WVC_BITSTREAM:
                        if (len && !(id & ID_ODD_SIZE)) {
                            bs_open_read (&wps->wvcbits, (uchar *) dp, (uchar *) dp + len, NULL, 0);
                            wps->wvc_pay_off = (uint32_t)(dp - wpc->wvc_data);
                            wps->wvc_pay_len = len;
                        }

                        break;
                }

                dp += len;
            }

            // a block without a correction bitstream (the main bitstream was exact) still decodes the lossless way:
            // corrections 0, noise shaping and the .wvc CRC apply (the library does the same)
            wps->wvc_ok = 1;
            wps->wphdr.crc = le32 (h + 28);         // the lossless CRC is the one to check
            if (!again) wpc->wvc_used++;
            return;
        }

        if ((int32_t)(bidx - wps->wphdr.block_index) > 0)  // a later block: this .wv block has none
            break;

        pos += blen;                                        // an earlier block (or another channel pair): skip it
    }

    if (again) {                                // the block was paired before but is not there now: cannot happen
        wpc->wvc_last_ok = 0;
        return;
    }

    wpc->wvc_scan = pos;
    wpc->wvc_missing++;
}

// Terms -1 and -2 with CROSS_DECORR: the lossy pass as decorr_stereo_pass, plus the change it makes to the corrections
// d (corrected value minus lossy value, interleaved like the buffer). The library predicts the corrected pair term by
// term with the lossy history and the weights before their update; for every other term that prediction adds exactly the
// lossy pass's own product, so d is unchanged, but -1 (B from A's new value) and -2 (A from B's new value) feed the other
// channel's *corrected* value into one product: one extra apply_weight per pair.
static void decorr_stereo_pass_x (struct decorr_pass *dpp, int32_t *buffer, int32_t *d, int32_t sample_count)
{
    int32_t delta = dpp->delta, weight_A = dpp->weight_A, weight_B = dpp->weight_B;
    int32_t *bptr, *eptr = buffer + (sample_count * 2), sam, corr, p_lossy, p_corr;

    if (dpp->term == -1)
        for (bptr = buffer; bptr < eptr; bptr += 2, d += 2) {
            sam = dpp->samples_A [0];
            p_lossy = apply_weight (weight_A, sam);
            update_weight_clip (weight_A, delta, sam, bptr [0]);
            sam = bptr [0] = bptr [0] + p_lossy;                    // A, lossy (its correction d [0] is unchanged)
            corr = sam + d [0];
            p_lossy = apply_weight (weight_B, sam);
            p_corr = apply_weight (weight_B, corr);
            d [1] += p_corr - p_lossy;
            update_weight_clip (weight_B, delta, sam, bptr [1]);
            bptr [1] = dpp->samples_A [0] = bptr [1] + p_lossy;
        }
    else
        for (bptr = buffer; bptr < eptr; bptr += 2, d += 2) {
            sam = dpp->samples_B [0];
            p_lossy = apply_weight (weight_B, sam);
            update_weight_clip (weight_B, delta, sam, bptr [1]);
            sam = bptr [1] = bptr [1] + p_lossy;                    // B, lossy (d [1] unchanged)
            corr = sam + d [1];
            p_lossy = apply_weight (weight_A, sam);
            p_corr = apply_weight (weight_A, corr);
            d [0] += p_corr - p_lossy;
            update_weight_clip (weight_A, delta, sam, bptr [0]);
            bptr [0] = dpp->samples_B [0] = bptr [0] + p_lossy;
        }

    dpp->weight_A = weight_A;
    dpp->weight_B = weight_B;
}

// noise shaping of one channel: returns the output value and updates the channel's state (unpack.c, hybrid lossless)
static int32_t shape (WavpackStream *wps, int ch, int32_t corrected, int32_t correction)
{
    int32_t shaping_weight = (wps->dc.shaping_acc [ch] += wps->dc.shaping_delta [ch]) >> 16;
    int32_t err = wps->dc.error [ch];
    int32_t temp = -apply_weight (shaping_weight, err);

    if ((wps->wphdr.flags & NEW_SHAPING) && shaping_weight < 0 && temp) {
        if (temp == err)
            temp = (temp < 0) ? temp + 1 : temp - 1;

        wps->dc.error [ch] = temp - correction;
    }
    else
        wps->dc.error [ch] = -correction;

    return corrected - temp;
}

static int32_t unpack_samples_wvc (WavpackContext *wpc, int32_t *buffer, uint32_t sample_count)
{
    static int32_t *cbuf;
    static uint32_t ccap;
    WavpackStream *wps = &wpc->stream;
    uint32_t flags = wps->wphdr.flags, crc = wps->crc, i, k;
    int32_t mute_limit = (1L << ((flags & MAG_MASK) >> MAG_LSB)) + 2;    // the lossless limit (no hybrid allowance)
    struct decorr_pass *dpp;
    int tcount, cap_muted = 0;

    if (ccap < sample_count * 2) {
        ccap = sample_count * 2;
        cbuf = (int32_t *) realloc (cbuf, ccap * sizeof (int32_t));
    }

    if (!bs_is_open (&wps->wvcbits))
        memset (cbuf, 0, sample_count * 2 * sizeof (int32_t));

    if (flags & MONO_DATA) {
        i = get_words (buffer, sample_count, flags, &wps->w, &wps->wvbits, bs_is_open (&wps->wvcbits) ? &wps->wvcbits : NULL, cbuf);

        for (tcount = wps->num_terms, dpp = wps->decorr_passes; tcount--; dpp++)
            decorr_mono_pass (dpp, buffer, sample_count);

        for (k = 0; k < i; k++) {
            int32_t v = buffer [k] + cbuf [k];

            if (flags & HYBRID_SHAPE)
                v = shape (wps, 0, v, cbuf [k]);

            if (labs (v) > mute_limit) {
                i = k;
                break;
            }

            crc = crc * 3 + v;
            buffer [k] = v;
        }
    }
    else {
        i = get_words (buffer, sample_count, flags, &wps->w, &wps->wvbits, bs_is_open (&wps->wvcbits) ? &wps->wvcbits : NULL, cbuf);

        for (tcount = wps->num_terms, dpp = wps->decorr_passes; tcount--; dpp++)
            if ((flags & CROSS_DECORR) && (dpp->term == -1 || dpp->term == -2))
                decorr_stereo_pass_x (dpp, buffer, cbuf, sample_count);
            else
                decorr_stereo_pass (dpp, buffer, sample_count);

        for (k = 0; k < i; k++) {
            int32_t l = buffer [2 * k], r = buffer [2 * k + 1];
            int32_t lc = l + cbuf [2 * k], rc = r + cbuf [2 * k + 1];

            if (flags & JOINT_STEREO) {
                lc += (rc -= (lc >> 1));
                l += (r -= (l >> 1));
            }

            if (flags & HYBRID_SHAPE) {
                l = shape (wps, 0, lc, lc - l);
                r = shape (wps, 1, rc, rc - r);
            }
            else {
                l = lc;
                r = rc;
            }

            if (labs (l) > mute_limit || labs (r) > mute_limit) {
                i = k;
                break;
            }

            crc = (crc * 3 + l) * 3 + r;
            buffer [2 * k] = l;
            buffer [2 * k + 1] = r;
        }
    }

    if (i != sample_count) {
        memset (buffer, 0, sample_count * (flags & MONO_FLAG ? 4 : 8));
        wps->mute_error = TRUE;
        cap_muted = 1;
        i = sample_count;
    }

    fixup_samples (wps, buffer, i);

    if (flags & FALSE_STEREO) {
        int32_t *dptr = buffer + i * 2;
        int32_t *sptr = buffer + i;
        int32_t c = i;

        while (c--) {
            *--dptr = *--sptr;
            *--dptr = *sptr;
        }
    }

    wps->sample_index += i;
    wps->crc = crc;

    cap_call_end (wps, buffer, i, flags, crc, cap_muted, 0);
    return i;
}
