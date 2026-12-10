// SPDX-License-Identifier: BSD-3-Clause
//! The DSD block decoder (section 12 of wvdec.c; dsd_core.v, its C model common/c/dsd_hw.c). All registers are 32-bit with
//! explicit wrap-around, as in the hardware.

use crate::defs::MONO_DATA;

pub const DSD_MUTE: u8 = 0x55; // the byte a muted DSD frame plays (dsd_core)
pub const DSD_SILENCE: u8 = 0x69; // DSD idle pattern: gaps and padding (stream_dsd)

const MAX_HISTORY_BITS: usize = 5;
const MAX_BYTES_PER_BIN: u32 = 1280;
const PTABLE_BINS: usize = 256;
const UP: u32 = 0x0100_00fe;
const DOWN: u32 = 0x0001_0000;
const VALUE_ONE: u32 = 1 << 20;

/// the range coder over the block's payload (p: the next byte)
struct RangeCoder<'a> {
    d: &'a [u8],
    p: usize,
    low: u32,
    high: u32,
    value: u32,
}

fn byte_ready(low: u32, high: u32) -> bool {
    (low ^ high) & 0xff00_0000 == 0
}

impl RangeCoder<'_> {
    /// shift in bytes while the top bytes of low and high agree; false if the data runs out (WavPack 5.9.0: an error)
    fn renorm(&mut self) -> bool {
        while byte_ready(self.high, self.low) {
            if self.p >= self.d.len() {
                return false;
            }
            self.value = self.value << 8 | self.d[self.p] as u32;
            self.p += 1;
            self.high = self.high << 8 | 0xff;
            self.low <<= 8;
        }
        true
    }
    fn load4(&mut self) {
        for _ in 0..4 {
            self.value = self.value << 8 | self.d[self.p] as u32;
            self.p += 1;
        }
    }
}

/// For 1 <= d < 2^16: L = ceil(log2 d), R = ceil(2^(32+L) / d), rp = R - 2^32; then floor(N / d) = ((N << 32) + N * rp) >> (32 + L)
/// for every 32-bit N. The hardware makes R with a bit-serial division at block start and divides with one multiply.
fn recip(d: u32) -> (u32, u32) {
    let mut l = 0;
    while (1u32 << l) < d {
        l += 1;
    }
    let num = 1u64 << (32 + l);
    let (mut q, mut rem) = (0u64, 0u64);
    for i in (0..=48).rev() {
        rem = rem << 1 | (num >> i) & 1;
        q <<= 1;
        if rem >= d as u64 {
            rem -= d as u64;
            q |= 1;
        }
    }
    if rem != 0 {
        q += 1;
    }
    ((q - (1u64 << 32)) as u32, l)
}

fn div(n: u32, rp: u32, l: u32) -> u32 {
    let lo = n as u64 * rp as u64;
    ((n as u64 + (lo >> 32)) >> l) as u32
}

/// the 32 cumulative probability tables (8192 x 16 bits), reused from block to block
pub struct DsdTables {
    sum: Box<[[u16; 256]; 1 << MAX_HISTORY_BITS]>,
}

impl DsdTables {
    pub fn new() -> Self {
        DsdTables { sum: Box::new([[0; 256]; 1 << MAX_HISTORY_BITS]) }
    }
}

/// fast mode (1): a range coder with byte probabilities per history bin. Returns (ok, frames done before an error).
fn fast(d: &[u8], mut bp: usize, frames: u32, stereo: bool, out: &mut [u8], crc: &mut u32, sum: &mut [[u16; 256]; 32]) -> (bool, u32) {
    let ep = d.len();
    let mut good = 0u32;
    if bp == ep {
        return (false, good);
    }
    let hb = d[bp] as usize;
    bp += 1;
    if bp == ep || hb > MAX_HISTORY_BITS {
        return (false, good);
    }
    let history_bins = 1usize << hb;
    let max_probability = d[bp] as u32;
    bp += 1;
    if max_probability < 0xff {
        // run-length coded probabilities, summed as they arrive
        let (mut idx, nent, mut run) = (0usize, 256 * history_bins, 0u32);
        while idx < nent && bp < ep {
            let code = d[bp] as u32;
            bp += 1;
            if code > max_probability {
                let mut z = code - max_probability;
                while idx < nent && z > 0 {
                    z -= 1;
                    if idx & 255 == 0 {
                        run = 0;
                    }
                    sum[idx >> 8][idx & 255] = run as u16;
                    idx += 1;
                }
            } else if code != 0 {
                if idx & 255 == 0 {
                    run = 0;
                }
                run = run.wrapping_add(code);
                sum[idx >> 8][idx & 255] = run as u16;
                idx += 1;
            } else {
                break;
            }
        }
        if idx < nent {
            return (false, good);
        }
        if bp < ep {
            let z = d[bp];
            bp += 1;
            if z != 0 {
                return (false, good);
            }
        }
    } else if ep - bp > 256 * history_bins {
        let mut run = 0u32;
        for idx in 0..256 * history_bins {
            if idx & 255 == 0 {
                run = 0;
            }
            run = run.wrapping_add(d[bp] as u32);
            bp += 1;
            sum[idx >> 8][idx & 255] = run as u16;
        }
    } else {
        return (false, good);
    }
    let mut tot = [0u32; 1 << MAX_HISTORY_BITS];
    let mut rp = [0u32; 1 << MAX_HISTORY_BITS];
    let mut ls = [0u32; 1 << MAX_HISTORY_BITS];
    let mut total = 0u32;
    for b in 0..history_bins {
        tot[b] = sum[b][255] as u32;
        total = total.wrapping_add(tot[b]);
        if tot[b] != 0 {
            (rp[b], ls[b]) = recip(tot[b]);
        }
    }
    if ep - bp < 4 || total > history_bins as u32 * MAX_BYTES_PER_BIN {
        return (false, good);
    }
    let mut r = RangeCoder { d, p: bp, low: 0, high: 0xffff_ffff, value: 0 };
    r.load4();
    let (mut p0, mut p1) = (0usize, 0usize);
    let n = frames * if stereo { 2 } else { 1 };
    for k in 0..n {
        good = if stereo { k >> 1 } else { k };
        if tot[p0] == 0 {
            return (false, good);
        }
        let mut mult = div(r.high.wrapping_sub(r.low), rp[p0], ls[p0]);
        if mult == 0 {
            // the range is too small for this bin: restart the coder
            if ep - r.p < 4 {
                return (false, good);
            }
            r.load4();
            r.low = 0;
            r.high = 0xffff_ffff;
            mult = div(r.high, rp[p0], ls[p0]);
            if mult == 0 {
                return (false, good);
            }
        }
        let v = r.value.wrapping_sub(r.low);
        // the smallest c with sum[c] * mult > V: an 8-step binary search
        let (mut c, mut plow) = (0usize, 0u32);
        for bit in (0..8).rev() {
            let t = c + (1 << bit) - 1;
            let pr = (sum[p0][t] as u64 * mult as u64) as u32;
            if pr <= v {
                c = t + 1;
                plow = pr;
            }
        }
        let phigh = (sum[p0][c] as u64 * mult as u64) as u32;
        if phigh <= v {
            return (false, good);
        }
        out[k as usize] = c as u8;
        let low_old = r.low;
        r.low = low_old.wrapping_add(plow);
        r.high = low_old.wrapping_add(phigh).wrapping_sub(1);
        *crc = crc.wrapping_add(*crc << 1).wrapping_add(c as u32);
        if !stereo {
            p0 = c & (history_bins - 1);
        } else {
            p0 = p1;
            p1 = c & (history_bins - 1);
        }
        if !r.renorm() {
            return (false, good);
        }
    }
    (true, frames)
}

/// one channel's noise-shaping filter state in high mode (32-bit registers)
#[derive(Clone, Copy, Default)]
struct Filter {
    value: u32,
    f0: u32,
    f1: u32,
    f2: u32,
    f3: u32,
    f4: u32,
    f5: u32,
    f6: u32,
    factor: u32,
    byte: u32,
}

fn asr(v: u32, n: u32) -> u32 {
    ((v as i32) >> n) as u32
}

/// WavPack's init_ptable, its loops stopping once value reaches DOWN (nothing changes after that)
fn ptable(table: &mut [u32; PTABLE_BINS], rate_i: i64) {
    let mut value: i32 = 0x808000;
    let mut rate = rate_i << 8;
    let down = DOWN as i32;
    let mut c = (rate + 128) >> 8;
    while c > 0 && value != down {
        c -= 1;
        value += (down - value) >> 8;
    }
    for i in 0..PTABLE_BINS / 2 {
        table[i] = value as u32;
        table[PTABLE_BINS - 1 - i] = (0x100ffff - value) as u32;
        if value > 0x010000 {
            rate += (rate * 20 + 128) >> 8;
            let mut c = (rate + 64) >> 7;
            while c > 0 && value != down {
                c -= 1;
                value += (down - value) >> 8;
            }
        }
    }
}

/// f6 * factor >> 2: the low 32 bits of the product, arithmetic shift
fn f6xf(f: &Filter) -> u32 {
    asr((f.f6 as i32 as i64).wrapping_mul(f.factor as i32 as i64) as u32, 2)
}

fn high_bit(r: &mut RangeCoder, ptable: &mut [u32; PTABLE_BINS], sp: &mut Filter) -> bool {
    let pi = ((sp.value >> 8) & 0xff) as usize;
    let pp = ptable[pi];
    let split = r.low.wrapping_add(((r.high.wrapping_sub(r.low)) >> 8).wrapping_mul(pp >> 16));
    if r.value <= split {
        r.high = split;
        ptable[pi] = pp.wrapping_add(asr(UP.wrapping_sub(pp), 8));
        sp.f0 = 0xffff_ffff;
    } else {
        r.low = split.wrapping_add(1);
        ptable[pi] = pp.wrapping_add(asr(DOWN.wrapping_sub(pp), 8));
        sp.f0 = 0;
    }
    if !r.renorm() {
        return false;
    }
    sp.value = sp.value.wrapping_add(sp.f6 << 3);
    sp.byte = sp.byte << 1 | (sp.f0 & 1);
    let t = sp.value.wrapping_sub(sp.f6 << 4);
    sp.factor = sp.factor.wrapping_add((asr(sp.value ^ sp.f0, 31) | 1) & asr(sp.value ^ t, 31));
    sp.f1 = sp.f1.wrapping_add(asr((sp.f0 & VALUE_ONE).wrapping_sub(sp.f1), 6));
    sp.f2 = sp.f2.wrapping_add(asr((sp.f0 & VALUE_ONE).wrapping_sub(sp.f2), 4));
    sp.f3 = sp.f3.wrapping_add(asr(sp.f2.wrapping_sub(sp.f3), 4));
    sp.f4 = sp.f4.wrapping_add(asr(sp.f3.wrapping_sub(sp.f4), 4));
    sp.value = asr(sp.f4.wrapping_sub(sp.f5), 4);
    sp.f5 = sp.f5.wrapping_add(sp.value);
    sp.f6 = sp.f6.wrapping_add(asr(sp.value.wrapping_sub(sp.f6), 3));
    sp.value = sp.f1.wrapping_sub(sp.f5).wrapping_add(f6xf(sp));
    true
}

/// high mode (3): one coded bit at a time against an adaptive probability from a noise-shaping filter's state
fn high(d: &[u8], mut bp: usize, frames: u32, stereo: bool, out: &mut [u8], crc: &mut u32) -> (bool, u32) {
    let ep = d.len();
    let nch = if stereo { 2 } else { 1 };
    let mut f = [Filter::default(); 2];
    let mut good = 0u32;
    if ep - bp < if stereo { 20 } else { 13 } {
        return (false, good);
    }
    let rate_i = d[bp] as i64;
    let rate_s = d[bp + 1];
    bp += 2;
    if rate_s != 20 {
        return (false, good);
    }
    let mut pt = [0u32; PTABLE_BINS];
    ptable(&mut pt, rate_i);
    for sp in f.iter_mut().take(nch) {
        sp.f1 = (d[bp] as u32) << 12;
        sp.f2 = (d[bp + 1] as u32) << 12;
        sp.f3 = (d[bp + 2] as u32) << 12;
        sp.f4 = (d[bp + 3] as u32) << 12;
        sp.f5 = (d[bp + 4] as u32) << 12;
        sp.f6 = 0;
        sp.factor = (d[bp + 5] as u16 | (d[bp + 6] as u16) << 8) as i16 as i32 as u32;
        bp += 7;
    }
    let mut r = RangeCoder { d, p: bp, low: 0, high: 0xffff_ffff, value: 0 };
    r.load4();
    for k in 0..frames {
        good = k;
        for sp in f.iter_mut().take(nch) {
            sp.value = sp.f1.wrapping_sub(sp.f5).wrapping_add(f6xf(sp));
        }
        for _ in 0..8 {
            for sp in f.iter_mut().take(nch) {
                if !high_bit(&mut r, &mut pt, sp) {
                    return (false, good);
                }
            }
        }
        for (ch, sp) in f.iter_mut().take(nch).enumerate() {
            let byte = (sp.byte & 0xff) as u8;
            out[if stereo { 2 * k as usize + ch } else { k as usize }] = byte;
            *crc = crc.wrapping_add(*crc << 1).wrapping_add(byte as u32);
            sp.factor = sp.factor.wrapping_sub(asr(sp.factor.wrapping_add(512), 10));
        }
    }
    (true, frames)
}

/// One DSD block (its ID_DSD_BLOCK payload) -> frames x 2 bytes, L R interleaved (mono duplicated, as the core emits it).
/// Returns (rc, mode): rc 0 decoded and the CRC matched; 1 CRC mismatch (only the final frame is muted: the core holds one
/// frame back until it knows); 2 undecodable: a bad header or table mutes the whole block, an error inside the data mutes the
/// frame where it happened and every frame after it. Muted frames are 0x55. mode 0 raw / 1 fast / 3 high (-1: unusable header).
pub fn dsd_block(blob: &[u8], frames: u32, flags: u32, hdr_crc: u32, out: &mut [u8], t: &mut DsdTables) -> (i32, i32) {
    let mono = flags & MONO_DATA != 0;
    let fr = frames as usize;
    let mut crc = 0xffff_ffffu32;
    let mut mode = -1;
    if blob.len() < 2 || blob[0] > 31 {
        out[..2 * fr].fill(DSD_MUTE);
        return (2, mode);
    }
    mode = blob[1] as i32;
    let bp = 2;
    let (ok, mut good) = match mode {
        0 => {
            let n = fr * if mono { 1 } else { 2 };
            if blob.len() - bp != n {
                out[..2 * fr].fill(DSD_MUTE);
                return (2, mode);
            }
            for k in 0..n {
                out[k] = blob[bp + k];
                crc = crc.wrapping_add(crc << 1).wrapping_add(out[k] as u32);
            }
            (true, frames)
        }
        1 => fast(blob, bp, frames, !mono, out, &mut crc, &mut t.sum),
        3 => high(blob, bp, frames, !mono, out, &mut crc),
        _ => {
            out[..2 * fr].fill(DSD_MUTE);
            return (2, mode);
        }
    };
    let mut rc = 0;
    if ok && crc != hdr_crc {
        good = frames - 1;
        rc = 1;
    } else if !ok {
        rc = 2;
    }
    if mono {
        for k in (0..good as usize).rev() {
            out[2 * k + 1] = out[k];
            out[2 * k] = out[k];
        }
    }
    out[2 * good as usize..2 * fr].fill(DSD_MUTE);
    (rc, mode)
}
