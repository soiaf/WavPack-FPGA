// SPDX-License-Identifier: BSD-3-Clause
//! WavPack definitions, the player's limits, and the log / exp arithmetic (sections 1 to 3 of wvdec.c).

use crate::tables::{EXP2, LOG2, NBITS};

pub const BYTES_STORED: u32 = 3;
pub const MONO_FLAG: u32 = 4;
pub const HYBRID_FLAG: u32 = 8;
pub const JOINT_STEREO: u32 = 0x10;
pub const CROSS_DECORR: u32 = 0x20;
pub const HYBRID_SHAPE: u32 = 0x40;
pub const FLOAT_DATA: u32 = 0x80;
pub const INT32_DATA: u32 = 0x100;
pub const HYBRID_BITRATE: u32 = 0x200;
pub const HYBRID_BALANCE: u32 = 0x400;
pub const INITIAL_BLOCK: u32 = 0x800;
pub const SHIFT_LSB: u32 = 13;
pub const SHIFT_MASK: u32 = 0x1f << SHIFT_LSB;
pub const MAG_LSB: u32 = 18;
pub const MAG_MASK: u32 = 0x1f << MAG_LSB;
pub const SRATE_LSB: u32 = 23;
pub const SRATE_MASK: u32 = 0xf << SRATE_LSB;
pub const FALSE_STEREO: u32 = 0x4000_0000;
pub const NEW_SHAPING: u32 = 0x2000_0000;
pub const DSD_FLAG: u32 = 0x8000_0000;
pub const MONO_DATA: u32 = MONO_FLAG | FALSE_STEREO;

pub const ID_OPTIONAL_DATA: u8 = 0x20;
pub const ID_ODD_SIZE: u8 = 0x40;
pub const ID_LARGE: u8 = 0x80;
pub const ID_DUMMY: u8 = 0x0;
pub const ID_DECORR_TERMS: u8 = 0x2;
pub const ID_DECORR_WEIGHTS: u8 = 0x3;
pub const ID_DECORR_SAMPLES: u8 = 0x4;
pub const ID_ENTROPY_VARS: u8 = 0x5;
pub const ID_HYBRID_PROFILE: u8 = 0x6;
pub const ID_SHAPING_WEIGHTS: u8 = 0x7;
pub const ID_FLOAT_INFO: u8 = 0x8;
pub const ID_INT32_INFO: u8 = 0x9;
pub const ID_WV_BITSTREAM: u8 = 0xa;
pub const ID_WVC_BITSTREAM: u8 = 0xb;
pub const ID_WVX_BITSTREAM: u8 = 0xc;
pub const ID_CHANNEL_INFO: u8 = 0xd;
pub const ID_DSD_BLOCK: u8 = 0xe;
pub const ID_CONFIG_BLOCK: u8 = ID_OPTIONAL_DATA | 0x5;
pub const ID_SAMPLE_RATE: u8 = ID_OPTIONAL_DATA | 0x7;
pub const ID_BLOCK_CHECKSUM: u8 = ID_OPTIONAL_DATA | 0xf;

pub const MIN_STREAM_VERS: u32 = 0x402;
pub const MAX_STREAM_VERS: u32 = 0x410;
pub const MAX_NTERMS: usize = 16;
pub const MAX_TERM: usize = 8;

pub const SAMPLE_RATES: [u32; 15] = [6000, 8000, 9600, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000, 64000, 88200, 96000, 192000];

/// the player's limits (common/c/wvs.c, stream_decoder.v)
pub const GAP_MAX_S: u32 = 60; // a gap in the block numbering up to this long plays as silence; more: damaged
pub const BLOCK_MAX: u32 = 1 << 20; // a block with more frames than this is taken as damaged
pub const CORE_WIN: u32 = 4096; // the decode core's compressed-byte window
pub const CORE_PAD: u32 = 256; // 0xFF bytes the sequencer pads the window with at the end of a block's payload
pub const CHUNK_DEFAULT: u32 = 512; // frames per chunk the descriptors ask for
pub const CHUNK_MIN: u32 = 64; // the sequencer's retry halves a chunk down to this

/// little-endian reads that see 0 past the end of the data (the C version's reads there are of no consequence)
pub fn byte_at(d: &[u8], i: usize) -> u8 {
    d.get(i).copied().unwrap_or(0)
}
pub fn le16(d: &[u8], i: usize) -> u16 {
    byte_at(d, i) as u16 | (byte_at(d, i + 1) as u16) << 8
}
pub fn le32(d: &[u8], i: usize) -> u32 {
    le16(d, i) as u32 | (le16(d, i + 2) as u32) << 16
}

/// shifts as the RTL does them: a count of 32 or more gives 0 (left) or the sign (arithmetic right)
pub fn shl32(v: i32, n: i32) -> i32 {
    if n >= 32 { 0 } else { ((v as u32) << n) as i32 }
}
pub fn sar32(v: i32, n: i32) -> i32 {
    if n >= 32 { if v < 0 { -1 } else { 0 } } else { v >> n }
}

/// the bit length of v (0 for 0)
pub fn count_bits(v: u32) -> i32 {
    if v < 1 << 8 {
        NBITS[v as usize] as i32
    } else if v < 1 << 16 {
        NBITS[(v >> 8) as usize] as i32 + 8
    } else if v < 1 << 24 {
        NBITS[(v >> 16) as usize] as i32 + 16
    } else {
        NBITS[(v >> 24) as usize] as i32 + 24
    }
}

/// WavPack's 8.8 fixed-point log2 of a magnitude (words.c mylog2)
pub fn mylog2(avalue: u32) -> i32 {
    let a = avalue.wrapping_add(avalue >> 9);
    if a < 1 << 8 {
        let dbits = NBITS[a as usize] as i32;
        (dbits << 8) + LOG2[((a << (9 - dbits)) & 0xff) as usize] as i32
    } else {
        let dbits = count_bits(a);
        (dbits << 8) + LOG2[((a >> (dbits - 9)) & 0xff) as usize] as i32
    }
}

/// its inverse (words.c exp2s); a result shifted by 32 or more is 0, as the RTL's gw_exp2s gives it
pub fn exp2s(log: i32) -> i32 {
    let mag = log.unsigned_abs();
    let mut value = EXP2[(mag & 0xff) as usize] as u32 | 0x100;
    let sh = mag >> 8;
    value = if sh <= 9 { value >> (9 - sh) } else if sh - 9 >= 32 { 0 } else { value << (sh - 9) };
    if log < 0 { 0u32.wrapping_sub(value) as i32 } else { value as i32 }
}

/// a decorrelation weight from its 8-bit metadata form
pub fn restore_weight(weight: i8) -> i32 {
    let mut result = weight as i32 * 8;
    if result > 0 {
        result += (result + 64) >> 7;
    }
    result
}
