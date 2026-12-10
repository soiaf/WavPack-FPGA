// SPDX-License-Identifier: BSD-3-Clause
//! Host: a PCM block's set-up from its metadata (section 5 of wvdec.c; the tiny decoder's unpack_init). The PcmBlock it fills
//! in is what the FPGA's descriptor carries; the core then works on it chunk by chunk.

use crate::bits::Bits;
use crate::defs::*;

#[derive(Clone, Copy, Default)]
pub struct DecorrPass {
    pub term: i32,
    pub delta: i32,
    pub weight_a: i32,
    pub weight_b: i32,
    pub samples_a: [i32; MAX_TERM],
    pub samples_b: [i32; MAX_TERM],
}

#[derive(Clone, Copy, Default)]
pub struct EntropyChan {
    pub median: [u32; 3],
    pub slow_level: u32,
    pub error_limit: u32,
}

#[derive(Clone, Copy, Default)]
pub struct Words {
    pub bitrate_delta: [u32; 2],
    pub bitrate_acc: [u32; 2],
    pub holding_one: u32,
    pub zeros_acc: u32,
    pub holding_zero: i32,
    pub c: [EntropyChan; 2],
}

/// Everything one block's decoding needs and changes. Copied whole by the sequencer to undo a chunk.
#[derive(Clone, Copy)]
pub struct PcmBlock<'a> {
    pub flags: u32,
    pub index: u32,
    pub samples: u32,
    pub crc_expect: u32,
    pub num_terms: i32,
    pub dp: [DecorrPass; MAX_NTERMS], // in decoding order (the reverse of the metadata's)
    pub w: Words,
    pub wv: Bits<'a>,
    pub wvc: Bits<'a>,
    pub wvc_ok: bool, // decoded lossless with the matching .wvc block
    pub sh_acc: [i32; 2],
    pub sh_delta: [i32; 2],
    pub sh_err: [i32; 2], // noise shaping (correction files)
    pub i32_sent: u8,
    pub i32_zeros: u8,
    pub i32_ones: u8,
    pub i32_dups: u8,
    pub f_flags: u8,
    pub f_shift: u8,
    pub f_max_exp: u8,
    pub f_norm_exp: u8,
    pub wv_len: i32,     // the bitstream item's length (without an odd item's pad byte)
    pub meta_end: usize, // where the metadata reading stopped (the tiny decoder's file position)
    pub crc: u32,        // running block CRC
    pub muted: bool,     // the rest of the block is zeros
}

impl<'a> PcmBlock<'a> {
    pub fn new() -> Self {
        PcmBlock {
            flags: 0, index: 0, samples: 0, crc_expect: 0, num_terms: 0, dp: [DecorrPass::default(); MAX_NTERMS],
            w: Words::default(), wv: Bits::closed(), wvc: Bits::closed(), wvc_ok: false,
            sh_acc: [0; 2], sh_delta: [0; 2], sh_err: [0; 2],
            i32_sent: 0, i32_zeros: 0, i32_ones: 0, i32_dups: 0, f_flags: 0, f_shift: 0, f_max_exp: 0, f_norm_exp: 0,
            wv_len: 0, meta_end: 0, crc: 0, muted: false,
        }
    }
}

/// what persists from block to block in the tiny decoder (it does not clear these per block, so neither does the player)
#[derive(Clone, Copy, Default)]
pub struct Persist {
    pub num_terms: i32,
    pub i32_info: [u8; 4],
    pub f_info: [u8; 4],
    pub num_channels: u32,
    pub channel_mask: u32,
}

/// one metadata item: where its data is in the file (the tiny decoder skips items longer than its 1 KB buffer: data None)
struct Meta {
    len: i32,
    data: Option<usize>,
    off: usize, // where the data is (also for an item of length 0, whose C pointer is NULL)
}

fn s16(f: &[u8], o: i64) -> i32 {
    exp2s(le16(f, o as usize) as i16 as i32)
}
fn at(f: &[u8], o: i64) -> u8 {
    byte_at(f, o as usize)
}

// The readers follow the C version's integer arithmetic exactly, including what it does with an odd-size item of length 0
// (length -1): a negative count reads nothing, or, for the weights, carries on through every term.

fn read_terms(f: &[u8], b: &mut PcmBlock, ps: &mut Persist, m: &Meta) -> bool {
    let n = m.len;
    let d = m.off as i64;
    if n > MAX_NTERMS as i32 {
        return false;
    }
    ps.num_terms = n;
    b.num_terms = n;
    for i in 0..n.max(0) {
        let dp = &mut b.dp[(n - 1 - i) as usize];
        let x = at(f, d + i as i64);
        dp.term = (x & 0x1f) as i32 - 5;
        dp.delta = ((x >> 5) & 7) as i32;
        if dp.term == 0 || dp.term < -3 || (dp.term > MAX_TERM as i32 && dp.term < 17) || dp.term > 18 {
            return false;
        }
    }
    true
}

fn read_weights(f: &[u8], b: &mut PcmBlock, m: &Meta) -> bool {
    let mono = b.flags & MONO_DATA != 0;
    let mut n = m.len;
    let mut p = m.off as i64;
    if !mono {
        n /= 2;
    }
    if n > b.num_terms {
        return false;
    }
    for t in 0..b.num_terms.max(0) as usize {
        b.dp[t].weight_a = 0;
        b.dp[t].weight_b = 0;
    }
    let mut k = b.num_terms.max(0) as usize;
    loop {
        // while (--dpp >= decorr_passes && termcnt--)
        if k == 0 {
            break;
        }
        k -= 1;
        let old = n;
        n = n.wrapping_sub(1);
        if old == 0 {
            break;
        }
        b.dp[k].weight_a = restore_weight(at(f, p) as i8);
        p += 1;
        if !mono {
            b.dp[k].weight_b = restore_weight(at(f, p) as i8);
            p += 1;
        }
    }
    true
}

fn read_samples(f: &[u8], b: &mut PcmBlock, version: u32, m: &Meta) -> bool {
    let mono = b.flags & MONO_DATA != 0;
    let mut p = m.off as i64;
    let e = p + m.len as i64;
    for t in 0..b.num_terms.max(0) as usize {
        b.dp[t].samples_a = [0; MAX_TERM];
        b.dp[t].samples_b = [0; MAX_TERM];
    }
    if version == 0x402 && b.flags & HYBRID_FLAG != 0 {
        // noise shaping error state (used only with a .wvc)
        b.sh_err[0] = s16(f, p);
        p += 2;
        if !mono {
            b.sh_err[1] = s16(f, p);
            p += 2;
        }
    }
    let mut k = b.num_terms.max(0) as usize;
    while k > 0 && p < e {
        k -= 1;
        let dp = &mut b.dp[k];
        if dp.term > MAX_TERM as i32 {
            dp.samples_a[0] = s16(f, p);
            dp.samples_a[1] = s16(f, p + 2);
            p += 4;
            if !mono {
                dp.samples_b[0] = s16(f, p);
                dp.samples_b[1] = s16(f, p + 2);
                p += 4;
            }
        } else if dp.term < 0 {
            dp.samples_a[0] = s16(f, p);
            dp.samples_b[0] = s16(f, p + 2);
            p += 4;
        } else {
            for i in 0..dp.term.max(0) as usize {
                dp.samples_a[i] = s16(f, p);
                p += 2;
                if !mono {
                    dp.samples_b[i] = s16(f, p);
                    p += 2;
                }
            }
        }
    }
    p == e
}

fn read_entropy(f: &[u8], b: &mut PcmBlock, m: &Meta) -> bool {
    let p = m.off as i64;
    if m.len != if b.flags & MONO_DATA != 0 { 6 } else { 12 } {
        return false;
    }
    for j in 0..3 {
        b.w.c[0].median[j] = exp2s(le16(f, (p + 2 * j as i64) as usize) as i32) as u32;
    }
    if b.flags & MONO_DATA == 0 {
        for j in 0..3 {
            b.w.c[1].median[j] = exp2s(le16(f, (p + 6 + 2 * j as i64) as usize) as i32) as u32;
        }
    }
    true
}

fn read_hybrid(f: &[u8], b: &mut PcmBlock, m: &Meta) -> bool {
    let mono = b.flags & MONO_DATA != 0;
    let need: i32 = if mono { 2 } else { 4 };
    let mut p = m.off as i64;
    let e = p + m.len as i64;
    if m.data.is_none() || m.len < need * if b.flags & HYBRID_BITRATE != 0 { 2 } else { 1 } {
        return false;
    }
    if b.flags & HYBRID_BITRATE != 0 {
        b.w.c[0].slow_level = exp2s(le16(f, p as usize) as i32) as u32;
        p += 2;
        if !mono {
            b.w.c[1].slow_level = exp2s(le16(f, p as usize) as i32) as u32;
            p += 2;
        }
    }
    b.w.bitrate_acc[0] = (le16(f, p as usize) as u32) << 16;
    p += 2;
    if !mono {
        b.w.bitrate_acc[1] = (le16(f, p as usize) as u32) << 16;
        p += 2;
    }
    if p < e {
        if p + need as i64 > e {
            return false;
        }
        b.w.bitrate_delta[0] = s16(f, p) as u32;
        p += 2;
        if !mono {
            b.w.bitrate_delta[1] = s16(f, p) as u32;
            p += 2;
        }
        if p < e {
            return false;
        }
    } else {
        b.w.bitrate_delta = [0, 0];
    }
    true
}

/// Set up a PCM block from the metadata after its header at hdr (the tiny decoder's unpack_init: items in order up to the audio
/// bitstream, from the file, not bounded by the block's stated size). None: invalid metadata. Some(bits): 0 no bitstream,
/// 1 a bitstream the tiny decoder reads from the file, 2 one it holds in its 1 KB buffer.
pub fn pcm_setup<'a>(f: &'a [u8], hdr: usize, b: &mut PcmBlock<'a>, ps: &mut Persist) -> Option<u8> {
    let flen = f.len();
    let version = le16(f, hdr + 8) as u32;
    *b = PcmBlock::new();
    b.index = le32(f, hdr + 16);
    b.samples = le32(f, hdr + 20);
    b.flags = le32(f, hdr + 24);
    b.crc_expect = le32(f, hdr + 28);
    b.crc = 0xffff_ffff;
    b.num_terms = ps.num_terms;
    [b.i32_sent, b.i32_zeros, b.i32_ones, b.i32_dups] = ps.i32_info;
    [b.f_flags, b.f_shift, b.f_max_exp, b.f_norm_exp] = ps.f_info;
    let mut q = hdr + 32;
    loop {
        if q + 2 > flen {
            b.meta_end = q; // out of metadata: the caller checks for the bitstream
            return Some(0);
        }
        let mut id = f[q];
        let mut len = (f[q + 1] as i32) << 1;
        q += 2;
        if id & ID_LARGE != 0 {
            if q + 2 > flen {
                b.meta_end = q;
                return Some(0);
            }
            len += ((f[q] as i32) << 9) + ((f[q + 1] as i32) << 17);
            q += 2;
            id &= !ID_LARGE;
        }
        if id & ID_ODD_SIZE != 0 {
            id &= !ID_ODD_SIZE;
            len -= 1;
        }
        let need = (len + (len & 1)) as i64;
        let mut m = Meta { len, data: None, off: q };
        if len != 0 && len <= 1024 {
            if q as i64 + need > flen as i64 {
                b.meta_end = q;
                return Some(0);
            }
            m.data = Some(q);
        } else if len != 0 && id != ID_WV_BITSTREAM && q as i64 + need > flen as i64 {
            b.meta_end = q;
            return Some(0);
        }
        if id == ID_WV_BITSTREAM {
            // the audio bitstream: the player sends its full (even) length; past it the core's window is 0xFF
            let mut bits = 0;
            if len != 0 {
                let mut full = len as i64 + (len & 1) as i64;
                if q as i64 + full > flen as i64 {
                    full = flen as i64 - q as i64;
                }
                let full = full.max(0) as usize;
                b.wv = Bits::open(&f[q..q + full]);
                b.wv_len = len;
                bits = if len <= 1024 { 2 } else { 1 };
            }
            b.meta_end = q + if len != 0 && len <= 1024 { need as usize } else { 0 };
            return Some(bits);
        }
        q = (q as i64 + need) as usize;
        if m.data.is_none() && len != 0 && id != ID_WVC_BITSTREAM && id != ID_WVX_BITSTREAM {
            if id & ID_OPTIONAL_DATA == 0 {
                return None; // a skipped item may only be an optional one
            }
            continue;
        }
        let ok = match id {
            ID_DUMMY => true,
            ID_DECORR_TERMS => read_terms(f, b, ps, &m),
            ID_DECORR_WEIGHTS => read_weights(f, b, &m),
            ID_DECORR_SAMPLES => read_samples(f, b, version, &m),
            ID_ENTROPY_VARS => read_entropy(f, b, &m),
            ID_HYBRID_PROFILE => read_hybrid(f, b, &m),
            ID_FLOAT_INFO => {
                if len != 4 {
                    false
                } else {
                    let d = m.off;
                    ps.f_info = [byte_at(f, d), byte_at(f, d + 1), byte_at(f, d + 2), byte_at(f, d + 3)];
                    [b.f_flags, b.f_shift, b.f_max_exp, b.f_norm_exp] = ps.f_info;
                    true
                }
            }
            ID_INT32_INFO => {
                if len != 4 {
                    false
                } else {
                    let d = m.off;
                    ps.i32_info = [byte_at(f, d), byte_at(f, d + 1), byte_at(f, d + 2), byte_at(f, d + 3)];
                    [b.i32_sent, b.i32_zeros, b.i32_ones, b.i32_dups] = ps.i32_info;
                    true
                }
            }
            ID_CHANNEL_INFO => {
                if len == 0 || len > 5 {
                    false
                } else {
                    let d = m.off;
                    ps.num_channels = byte_at(f, d) as u32;
                    let mut mask = 0u32;
                    for k in 1..len.max(1) as usize {
                        mask |= (byte_at(f, d + k) as u32) << (8 * (k - 1));
                    }
                    ps.channel_mask = mask;
                    true
                }
            }
            ID_CONFIG_BLOCK | ID_SHAPING_WEIGHTS | ID_WVC_BITSTREAM | ID_WVX_BITSTREAM => true,
            _ => id & ID_OPTIONAL_DATA != 0,
        };
        if !ok {
            return None;
        }
    }
}
