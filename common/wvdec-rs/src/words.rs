// SPDX-License-Identifier: BSD-3-Clause
//! Core: the entropy decoder (section 8 of wvdec.c; gw_decoder_common.v, words.c get_words). All the median and range
//! arithmetic is 32-bit unsigned with wrap-around, as in the core.

use crate::bits::Bits;
use crate::defs::*;
use crate::setup::Words;
use crate::tables::ONES_COUNT;

const LIMIT_ONES: u32 = 16;
const SLS: u32 = 8;
const SLO: u32 = 1 << (SLS - 1);

fn update_error_limit(w: &mut Words, flags: u32) {
    w.bitrate_acc[0] = w.bitrate_acc[0].wrapping_add(w.bitrate_delta[0]);
    let mut bitrate_0 = (w.bitrate_acc[0] as i32) >> 16;
    let el = |slow_log: i32, bitrate: i32| if slow_log - bitrate > -0x100 { exp2s(slow_log - bitrate + 0x100) as u32 } else { 0 };
    let slow_log = |c: &crate::setup::EntropyChan| (c.slow_level.wrapping_add(SLO) >> SLS) as i32;
    if flags & MONO_DATA != 0 {
        if flags & HYBRID_BITRATE != 0 {
            w.c[0].error_limit = el(slow_log(&w.c[0]), bitrate_0);
        } else {
            w.c[0].error_limit = exp2s(bitrate_0) as u32;
        }
    } else {
        w.bitrate_acc[1] = w.bitrate_acc[1].wrapping_add(w.bitrate_delta[1]);
        let mut bitrate_1 = (w.bitrate_acc[1] as i32) >> 16;
        if flags & HYBRID_BITRATE != 0 {
            let slow_log_0 = slow_log(&w.c[0]);
            let slow_log_1 = slow_log(&w.c[1]);
            if flags & HYBRID_BALANCE != 0 {
                let balance = (slow_log_1 - slow_log_0 + bitrate_1 + 1) >> 1;
                if balance > bitrate_0 {
                    bitrate_1 = bitrate_0 * 2;
                    bitrate_0 = 0;
                } else if -balance > bitrate_0 {
                    bitrate_0 *= 2;
                    bitrate_1 = 0;
                } else {
                    bitrate_1 = bitrate_0 + balance;
                    bitrate_0 -= balance;
                }
            }
            w.c[0].error_limit = el(slow_log_0, bitrate_0);
            w.c[1].error_limit = el(slow_log_1, bitrate_1);
        } else {
            w.c[0].error_limit = exp2s(bitrate_0) as u32;
            w.c[1].error_limit = exp2s(bitrate_1) as u32;
        }
    }
}

/// the Elias-gamma-like count used for zero runs and long escapes: up to 32 ones, a zero, then that many - 1 bits; None if bad
fn read_count(bs: &mut Bits) -> Option<u32> {
    let mut cbits = 0;
    while cbits < 33 && bs.getbit() != 0 {
        cbits += 1;
    }
    if cbits == 33 {
        return None;
    }
    if cbits < 2 {
        return Some(cbits);
    }
    let (mut mask, mut v) = (1u32, 0u32);
    cbits -= 1;
    while cbits != 0 {
        if bs.getbit() != 0 {
            v |= mask;
        }
        mask <<= 1;
        cbits -= 1;
    }
    Some(v | mask)
}

fn get_med(m: u32) -> u32 {
    (m >> 4).wrapping_add(1)
}

/// Decode the residuals of n frames into buf (interleaved for stereo); with a correction bitstream (cbs) also the
/// corrections into cbuf. Returns the frames decoded: fewer than n means the bitstream is damaged (the caller mutes).
pub fn get_words(buf: &mut [i32], n: u32, flags: u32, w: &mut Words, bs: &mut Bits, mut cbs: Option<&mut Bits>, cbuf: &mut [i32]) -> u32 {
    let mono = flags & MONO_DATA != 0;
    let total = if mono { n } else { n * 2 };
    let mut ch = 0usize;
    let mut out = 0usize;
    let mut k = 0u32;
    while k < total {
        if !mono {
            ch = (k & 1) as usize;
        }

        // zero runs: only while all medians are tiny
        if w.c[0].median[0] & !1 == 0 && w.holding_zero == 0 && w.holding_one == 0 && w.c[1].median[0] & !1 == 0 {
            if w.zeros_acc != 0 {
                w.zeros_acc -= 1;
                if w.zeros_acc != 0 {
                    let c = &mut w.c[ch];
                    c.slow_level = c.slow_level.wrapping_sub(c.slow_level.wrapping_add(SLO) >> SLS);
                    buf[out] = 0;
                    if cbs.is_some() {
                        cbuf[out] = 0;
                    }
                    out += 1;
                    k += 1;
                    continue;
                }
            } else {
                match read_count(bs) {
                    None => break,
                    Some(z) => w.zeros_acc = z,
                }
                if w.zeros_acc != 0 {
                    let c = &mut w.c[ch];
                    c.slow_level = c.slow_level.wrapping_sub(c.slow_level.wrapping_add(SLO) >> SLS);
                    w.c[0].median = [0; 3];
                    w.c[1].median = [0; 3];
                    buf[out] = 0;
                    if cbs.is_some() {
                        cbuf[out] = 0;
                    }
                    out += 1;
                    k += 1;
                    continue;
                }
            }
        }

        // the unary part: the number of ones, two values per count with the holding bits
        let mut ones_count: u32;
        if w.holding_zero != 0 {
            w.holding_zero = 0;
            ones_count = 0;
        } else {
            let next8;
            if bs.bc < 8 {
                bs.sr |= (bs.next_byte() as u32) << bs.bc;
                next8 = bs.sr & 0xff;
                bs.bc += 8;
            } else {
                next8 = bs.sr & 0xff;
            }
            if next8 == 0xff {
                bs.bc -= 8;
                bs.sr >>= 8;
                ones_count = 8;
                while ones_count < LIMIT_ONES + 1 && bs.getbit() != 0 {
                    ones_count += 1;
                }
                if ones_count == LIMIT_ONES + 1 {
                    break;
                }
                if ones_count == LIMIT_ONES {
                    match read_count(bs) {
                        None => break,
                        Some(v) => ones_count = v.wrapping_add(LIMIT_ONES),
                    }
                }
            } else {
                ones_count = ONES_COUNT[next8 as usize] as u32;
                bs.bc -= ones_count as i32 + 1;
                bs.sr >>= ones_count + 1;
            }
            if w.holding_one != 0 {
                w.holding_one = ones_count & 1;
                ones_count = (ones_count >> 1) + 1;
            } else {
                w.holding_one = ones_count & 1;
                ones_count >>= 1;
            }
            w.holding_zero = (!w.holding_one & 1) as i32;
        }

        if flags & HYBRID_FLAG != 0 && (mono || k & 1 == 0) {
            update_error_limit(w, flags);
        }

        // the range the count selects, from the medians (which adapt)
        let c = &mut w.c[ch];
        let (mut low, mut high);
        if ones_count == 0 {
            low = 0;
            high = get_med(c.median[0]).wrapping_sub(1);
            c.median[0] = c.median[0].wrapping_sub(c.median[0].wrapping_add(126) / 128 * 2);
        } else {
            low = get_med(c.median[0]);
            c.median[0] = c.median[0].wrapping_add(c.median[0].wrapping_add(128) / 128 * 5);
            if ones_count == 1 {
                high = low.wrapping_add(get_med(c.median[1])).wrapping_sub(1);
                c.median[1] = c.median[1].wrapping_sub(c.median[1].wrapping_add(62) / 64 * 2);
            } else {
                low = low.wrapping_add(get_med(c.median[1]));
                c.median[1] = c.median[1].wrapping_add(c.median[1].wrapping_add(64) / 64 * 5);
                if ones_count == 2 {
                    high = low.wrapping_add(get_med(c.median[2])).wrapping_sub(1);
                    c.median[2] = c.median[2].wrapping_sub(c.median[2].wrapping_add(30) / 32 * 2);
                } else {
                    // 32-bit wrap-around, as in the core (reference 15.7)
                    low = low.wrapping_add((ones_count.wrapping_sub(2)).wrapping_mul(get_med(c.median[2])));
                    high = low.wrapping_add(get_med(c.median[2])).wrapping_sub(1);
                    c.median[2] = c.median[2].wrapping_add(c.median[2].wrapping_add(32) / 32 * 5);
                }
            }
        }

        // the value inside the range: exact (lossless), or bisected down to the error limit (hybrid)
        let mut mid = high.wrapping_add(low).wrapping_add(1) >> 1;
        if c.error_limit == 0 {
            mid = bs.read_code(high.wrapping_sub(low)).wrapping_add(low);
        } else {
            while high.wrapping_sub(low) > c.error_limit {
                if bs.getbit() != 0 {
                    low = mid;
                    mid = high.wrapping_add(low).wrapping_add(1) >> 1;
                } else {
                    high = mid.wrapping_sub(1);
                    mid = high.wrapping_add(low).wrapping_add(1) >> 1;
                }
            }
        }

        let sign = bs.getbit();
        buf[out] = if sign != 0 { !mid as i32 } else { mid as i32 };
        if let Some(cb) = cbs.as_deref_mut() {
            cbuf[out] = if c.error_limit != 0 {
                let value = cb.read_code(high.wrapping_sub(low)).wrapping_add(low);
                if sign != 0 { mid.wrapping_sub(value) as i32 } else { value.wrapping_sub(mid) as i32 }
            } else {
                0
            };
        }
        out += 1;

        if flags & HYBRID_BITRATE != 0 {
            c.slow_level = c.slow_level.wrapping_sub(c.slow_level.wrapping_add(SLO) >> SLS).wrapping_add(mylog2(mid) as u32);
        }
        k += 1;
    }
    if mono { k } else { k / 2 }
}
