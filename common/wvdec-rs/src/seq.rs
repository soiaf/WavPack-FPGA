// SPDX-License-Identifier: BSD-3-Clause
//! Core post-processing (section 10 of wvdec.c; gw_postproc.v), the core on one chunk, and the chunk sequencer
//! (section 11; stream_decoder.v).

use crate::decorr::{apply_weight, decorr_mono, decorr_stereo, decorr_stereo_x};
use crate::defs::*;
use crate::setup::PcmBlock;
use crate::words::get_words;

/// |x| as the core's mute check computes it: 32-bit, so -2^31 stays negative
fn abs32(x: i32) -> i32 {
    x.wrapping_abs()
}

/// the mute limit: a value whose magnitude exceeds it means the block is damaged (2^MAG + 2, doubled for lossy hybrid)
fn mute_limit(b: &PcmBlock) -> i32 {
    let mut lim = (1u32 << ((b.flags & MAG_MASK) >> MAG_LSB)).wrapping_add(2);
    if b.flags & HYBRID_FLAG != 0 && !b.wvc_ok {
        lim = lim.wrapping_mul(2);
    }
    lim as i32
}

/// noise shaping of one channel (hybrid lossless): returns the output value and updates the channel's state
fn shape(b: &mut PcmBlock, ch: usize, corrected: i32, correction: i32) -> i32 {
    b.sh_acc[ch] = b.sh_acc[ch].wrapping_add(b.sh_delta[ch]);
    let weight = b.sh_acc[ch] >> 16;
    let err = b.sh_err[ch];
    let mut temp = apply_weight(weight, err as i64).wrapping_neg();
    if b.flags & NEW_SHAPING != 0 && weight < 0 && temp != 0 {
        if temp == err {
            temp = if temp < 0 { temp.wrapping_add(1) } else { temp.wrapping_sub(1) };
        }
        b.sh_err[ch] = temp.wrapping_sub(correction);
    } else {
        b.sh_err[ch] = correction.wrapping_neg();
    }
    corrected.wrapping_sub(temp)
}

/// the last step (fixup_samples): float to clipped 24-bit integers, or the int32 bit restoration, the hybrid clip, the shift
fn fixup(b: &PcmBlock, buf: &mut [i32]) {
    let flags = b.flags;
    let mut shift = ((flags & SHIFT_MASK) >> SHIFT_LSB) as i32;
    if flags & FLOAT_DATA != 0 {
        let fs = (b.f_max_exp as i32 - b.f_norm_exp as i32 + b.f_shift as i32).clamp(-32, 32);
        for v in buf.iter_mut() {
            let mut x = *v;
            if fs > 0 {
                x = shl32(x, fs);
            } else if fs < 0 {
                x = sar32(x, -fs); // a shift of 32: the RTL's result
            }
            *v = x.clamp(-8_388_608, 8_388_607);
        }
        return;
    }
    if flags & INT32_DATA != 0 {
        let sent = (b.i32_sent & 0x1f) as i32;
        let (mut zeros, mut ones, mut dups) = ((b.i32_zeros & 0x1f) as i32, (b.i32_ones & 0x1f) as i32, (b.i32_dups & 0x1f) as i32);
        if sent == 0 && zeros + ones + dups != 0 {
            // as libwavpack 5.9.0: the low bits are restored per value; only a 32-bit lossy block first turns up to 8 of them
            // into the shift
            if flags & HYBRID_FLAG != 0 && !b.wvc_ok && flags & BYTES_STORED == 3 {
                while shift < 8 && zeros + ones + dups != 0 {
                    if zeros != 0 {
                        zeros -= 1;
                    } else if ones != 0 {
                        ones -= 1;
                    } else {
                        dups -= 1;
                    }
                    shift += 1;
                }
            }
            for v in buf.iter_mut() {
                let x = *v;
                *v = if zeros != 0 {
                    shl32(x, zeros)
                } else if ones != 0 {
                    shl32(x.wrapping_add(1), ones).wrapping_sub(1)
                } else if dups != 0 {
                    shl32(x.wrapping_add(x & 1), dups).wrapping_sub(x & 1)
                } else {
                    x
                };
            }
        } else {
            shift += zeros + sent + ones + dups;
        }
    }
    if flags & HYBRID_FLAG != 0 && !b.wvc_ok {
        // lossy: clip to the container first
        let (lo, hi) = match flags & BYTES_STORED {
            0 => (-128, 127),
            1 => (-32768, 32767),
            2 => (-8_388_608, 8_388_607),
            _ => (i32::MIN, i32::MAX),
        };
        let (lo, hi) = (sar32(lo, shift), sar32(hi, shift));
        for v in buf.iter_mut() {
            *v = if *v < lo { shl32(lo, shift) } else if *v > hi { shl32(hi, shift) } else { shl32(*v, shift) };
        }
    } else if shift != 0 {
        for v in buf.iter_mut() {
            *v = shl32(*v, shift);
        }
    }
}

/// The decode core on one chunk of n frames: entropy decoding, each decorrelation term over the whole chunk, then
/// post-processing. out gets n frames (2 values per frame for stereo and false stereo). A chunk that hits damage is all zeros
/// and sets b.muted.
fn core_chunk(b: &mut PcmBlock, out: &mut [i32], n: u32, cb: &mut [i32]) {
    let flags = b.flags;
    let lim = mute_limit(b);
    let mono = flags & MONO_DATA != 0;
    let nu = n as usize;
    let mut crc = b.crc;

    if b.wvc_ok && !b.wvc.open {
        cb[..2 * nu].fill(0);
    }
    let mut i = {
        let use_wvc = b.wvc_ok && b.wvc.open;
        let (w, wv, wvc) = (&mut b.w, &mut b.wv, &mut b.wvc);
        get_words(out, n, flags, w, wv, if use_wvc { Some(wvc) } else { None }, cb)
    };

    for t in 0..b.num_terms.max(0) as usize {
        let dp = &mut b.dp[t];
        if mono {
            decorr_mono(dp, out, nu);
        } else if b.wvc_ok && flags & CROSS_DECORR != 0 && (dp.term == -1 || dp.term == -2) {
            decorr_stereo_x(dp, out, cb, nu);
        } else {
            decorr_stereo(dp, out, nu);
        }
    }

    if !b.wvc_ok {
        if mono {
            for k in 0..i as usize {
                if abs32(out[k]) > lim {
                    i = k as u32;
                    break;
                }
                crc = crc.wrapping_mul(3).wrapping_add(out[k] as u32);
            }
        } else {
            for k in 0..i as usize {
                let (a, bb) = (2 * k, 2 * k + 1);
                if flags & JOINT_STEREO != 0 {
                    out[bb] = out[bb].wrapping_sub(out[a] >> 1);
                    out[a] = out[a].wrapping_add(out[bb]);
                }
                if abs32(out[a]) > lim || abs32(out[bb]) > lim {
                    i = k as u32;
                    break;
                }
                crc = crc.wrapping_mul(3).wrapping_add(out[a] as u32).wrapping_mul(3).wrapping_add(out[bb] as u32);
            }
        }
    } else if mono {
        // hybrid lossless: add the corrections, shape, check
        for k in 0..i as usize {
            let mut v = out[k].wrapping_add(cb[k]);
            if flags & HYBRID_SHAPE != 0 {
                v = shape(b, 0, v, cb[k]);
            }
            if abs32(v) > lim {
                i = k as u32;
                break;
            }
            crc = crc.wrapping_mul(3).wrapping_add(v as u32);
            out[k] = v;
        }
    } else {
        for k in 0..i as usize {
            let (mut l, mut r) = (out[2 * k], out[2 * k + 1]);
            let (mut lc, mut rc) = (l.wrapping_add(cb[2 * k]), r.wrapping_add(cb[2 * k + 1]));
            if flags & JOINT_STEREO != 0 {
                rc = rc.wrapping_sub(lc >> 1);
                lc = lc.wrapping_add(rc);
                r = r.wrapping_sub(l >> 1);
                l = l.wrapping_add(r);
            }
            if flags & HYBRID_SHAPE != 0 {
                l = shape(b, 0, lc, lc.wrapping_sub(l));
                r = shape(b, 1, rc, rc.wrapping_sub(r));
            } else {
                l = lc;
                r = rc;
            }
            if abs32(l) > lim || abs32(r) > lim {
                i = k as u32;
                break;
            }
            crc = crc.wrapping_mul(3).wrapping_add(l as u32).wrapping_mul(3).wrapping_add(r as u32);
            out[2 * k] = l;
            out[2 * k + 1] = r;
        }
    }

    if i != n {
        // damage: the whole chunk is silent, and so is the rest of the block
        let words = if mono && flags & FALSE_STEREO == 0 { nu } else { 2 * nu };
        out[..words].fill(0);
        b.muted = true;
        i = n;
    }
    let iu = i as usize;
    fixup(b, &mut out[..if mono { iu } else { 2 * iu }]);
    if flags & FALSE_STEREO != 0 {
        // one channel decoded, two output
        for k in (0..iu).rev() {
            out[2 * k + 1] = out[k];
            out[2 * k] = out[k];
        }
    }
    b.crc = crc;
}

/// The sequencer on one block: chunks of `chunk` frames from the block's start. The core sees a window of at most 4096
/// compressed bytes per chunk (at the end of the payload: what is left plus up to 256 bytes of 0xFF). A chunk that needs more
/// than a window cut at 4096 bytes is undone and decoded again with half the frames (down to 64; the next chunk starts at the
/// full size again); one that still does not fit, or that runs past the padded end, is damage (muted). After a mute the rest
/// of the block is zeros. out gets samples x wpf values. Returns true if the block's CRC matched; counts retries.
pub fn sequencer_block(b: &mut PcmBlock, out: &mut [i32], wpf: usize, chunk: u32, cb: &mut [i32], retries: &mut u32) -> bool {
    let mut done = 0u32;
    while done < b.samples {
        let mut n = (b.samples - done).min(chunk);
        let at = done as usize * wpf;
        if b.muted {
            out[at..at + wpf * n as usize].fill(0);
            done += n;
            continue;
        }
        loop {
            let before = *b;
            let rem1 = b.wv.len().saturating_sub(before.wv.pos);
            core_chunk(b, &mut out[at..], n, cb);
            if b.muted {
                break;
            }
            let used1 = b.wv.pos.wrapping_sub(before.wv.pos);
            let cut = rem1 > CORE_WIN;
            let mut over = 0;
            if if cut { used1 > CORE_WIN } else { used1 > rem1 + CORE_PAD } {
                over = if cut { 1 } else { 2 };
            }
            if b.wvc_ok && b.wvc.open {
                let rem2 = b.wvc.len().saturating_sub(before.wvc.pos);
                let used2 = b.wvc.pos.wrapping_sub(before.wvc.pos);
                if if rem2 > CORE_WIN { used2 > CORE_WIN } else { used2 > rem2 + CORE_PAD } {
                    if rem2 > CORE_WIN {
                        if over == 0 {
                            over = 1;
                        }
                    } else {
                        over = 2;
                    }
                }
            }
            if over == 1 && n > CHUNK_MIN {
                // ran past a cut window: undo and retry with half the frames
                *b = before;
                n /= 2;
                *retries += 1;
                continue;
            }
            if over != 0 {
                // still too long at 64 frames, or past the end of the payload: damage
                out[at..at + wpf * n as usize].fill(0);
                b.muted = true;
            }
            break;
        }
        done += n;
    }
    !b.muted && b.crc == b.crc_expect
}
