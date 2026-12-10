// SPDX-License-Identifier: BSD-3-Clause
//! Core: decorrelation, one term over the whole chunk at a time (section 9 of wvdec.c; the nine decorr_*.v cores).

use crate::defs::MAX_TERM;
use crate::setup::DecorrPass;

/// (weight * sample + 512) >> 10 with a product wide enough never to overflow, as every decorr_* core computes it
pub fn apply_weight(weight: i32, sample: i64) -> i32 {
    ((weight as i64 * sample + 512) >> 10) as i32
}

fn update_weight(weight: &mut i32, delta: i32, source: i64, result: i32) {
    if source != 0 && result != 0 {
        *weight = weight.wrapping_add(if (source < 0) != (result < 0) { -delta } else { delta });
    }
}

fn update_weight_clip(weight: &mut i32, delta: i32, source: i32, result: i32) {
    if source != 0 && result != 0 {
        if (source ^ result) < 0 {
            *weight = weight.wrapping_sub(delta);
            if *weight < -1024 {
                *weight = -1024;
            }
        } else {
            *weight = weight.wrapping_add(delta);
            if *weight > 1024 {
                *weight = 1024;
            }
        }
    }
}

/// the term 17 / 18 prediction from the last two values (in the core 34 bits wide: no 32-bit wrap)
fn predict(term: i32, s0: i32, s1: i32) -> i64 {
    if term == 17 { 2 * s0 as i64 - s1 as i64 } else { (3 * s0 as i64 - s1 as i64) >> 1 }
}

/// rotate a history of the default terms so that it starts at index 0 again
fn rotate(s: &mut [i32; MAX_TERM], m: usize) {
    let t = *s;
    for i in 0..MAX_TERM {
        s[i] = t[(m + i) & (MAX_TERM - 1)];
    }
}

/// one stereo term over the whole chunk (buf interleaved A, B; n frames)
pub fn decorr_stereo(dp: &mut DecorrPass, buf: &mut [i32], n: usize) {
    let delta = dp.delta;
    let (mut wa, mut wb) = (dp.weight_a, dp.weight_b);
    let buf = &mut buf[..2 * n];
    match dp.term {
        17 | 18 => {
            for p in buf.chunks_exact_mut(2) {
                let pa = predict(dp.term, dp.samples_a[0], dp.samples_a[1]);
                dp.samples_a[1] = dp.samples_a[0];
                dp.samples_a[0] = apply_weight(wa, pa).wrapping_add(p[0]);
                update_weight(&mut wa, delta, pa, p[0]);
                p[0] = dp.samples_a[0];
                let pb = predict(dp.term, dp.samples_b[0], dp.samples_b[1]);
                dp.samples_b[1] = dp.samples_b[0];
                dp.samples_b[0] = apply_weight(wb, pb).wrapping_add(p[1]);
                update_weight(&mut wb, delta, pb, p[1]);
                p[1] = dp.samples_b[0];
            }
        }
        -1 => {
            for p in buf.chunks_exact_mut(2) {
                let sam_a = p[0].wrapping_add(apply_weight(wa, dp.samples_a[0] as i64));
                update_weight_clip(&mut wa, delta, dp.samples_a[0], p[0]);
                p[0] = sam_a;
                dp.samples_a[0] = p[1].wrapping_add(apply_weight(wb, sam_a as i64));
                update_weight_clip(&mut wb, delta, sam_a, p[1]);
                p[1] = dp.samples_a[0];
            }
        }
        -2 => {
            for p in buf.chunks_exact_mut(2) {
                let sam_b = p[1].wrapping_add(apply_weight(wb, dp.samples_b[0] as i64));
                update_weight_clip(&mut wb, delta, dp.samples_b[0], p[1]);
                p[1] = sam_b;
                dp.samples_b[0] = p[0].wrapping_add(apply_weight(wa, sam_b as i64));
                update_weight_clip(&mut wa, delta, sam_b, p[0]);
                p[0] = dp.samples_b[0];
            }
        }
        -3 => {
            for p in buf.chunks_exact_mut(2) {
                let sam_a = p[0].wrapping_add(apply_weight(wa, dp.samples_a[0] as i64));
                update_weight_clip(&mut wa, delta, dp.samples_a[0], p[0]);
                let sam_b = p[1].wrapping_add(apply_weight(wb, dp.samples_b[0] as i64));
                update_weight_clip(&mut wb, delta, dp.samples_b[0], p[1]);
                dp.samples_b[0] = sam_a;
                p[0] = sam_a;
                dp.samples_a[0] = sam_b;
                p[1] = sam_b;
            }
        }
        _ => {
            // terms 1 .. 8: the value term samples back, in a circular history
            let (mut m, mut k) = (0usize, (dp.term & (MAX_TERM as i32 - 1)) as usize);
            for p in buf.chunks_exact_mut(2) {
                let sam_a = dp.samples_a[m];
                dp.samples_a[k] = apply_weight(wa, sam_a as i64).wrapping_add(p[0]);
                update_weight(&mut wa, delta, sam_a as i64, p[0]);
                p[0] = dp.samples_a[k];
                let sam_b = dp.samples_b[m];
                dp.samples_b[k] = apply_weight(wb, sam_b as i64).wrapping_add(p[1]);
                update_weight(&mut wb, delta, sam_b as i64, p[1]);
                p[1] = dp.samples_b[k];
                m = (m + 1) & (MAX_TERM - 1);
                k = (k + 1) & (MAX_TERM - 1);
            }
            if m != 0 {
                rotate(&mut dp.samples_a, m);
                rotate(&mut dp.samples_b, m);
            }
        }
    }
    // weights are 16 bits wide (the tiny decoder's short, the RTL's registers)
    dp.weight_a = wa as i16 as i32;
    dp.weight_b = wb as i16 as i32;
}

/// Terms -1 and -2 in a hybrid lossless block with CROSS_DECORR: the lossy pass, plus the change it makes to the corrections
/// d (corrected minus lossy value, interleaved like buf): those terms feed the other channel's corrected value into one product.
/// As the RTL, that product is exact: w * (sam + d) without a 32-bit wrap of sam + d.
pub fn decorr_stereo_x(dp: &mut DecorrPass, buf: &mut [i32], d: &mut [i32], n: usize) {
    let delta = dp.delta;
    let (mut wa, mut wb) = (dp.weight_a, dp.weight_b);
    for (p, d) in buf[..2 * n].chunks_exact_mut(2).zip(d[..2 * n].chunks_exact_mut(2)) {
        if dp.term == -1 {
            let sam = dp.samples_a[0];
            let p_lossy = apply_weight(wa, sam as i64);
            update_weight_clip(&mut wa, delta, sam, p[0]);
            p[0] = p[0].wrapping_add(p_lossy);
            let sam = p[0];
            let p_lossy = apply_weight(wb, sam as i64);
            let p_corr = apply_weight(wb, sam as i64 + d[0] as i64);
            d[1] = d[1].wrapping_add(p_corr.wrapping_sub(p_lossy));
            update_weight_clip(&mut wb, delta, sam, p[1]);
            p[1] = p[1].wrapping_add(p_lossy);
            dp.samples_a[0] = p[1];
        } else {
            let sam = dp.samples_b[0];
            let p_lossy = apply_weight(wb, sam as i64);
            update_weight_clip(&mut wb, delta, sam, p[1]);
            p[1] = p[1].wrapping_add(p_lossy);
            let sam = p[1];
            let p_lossy = apply_weight(wa, sam as i64);
            let p_corr = apply_weight(wa, sam as i64 + d[1] as i64);
            d[0] = d[0].wrapping_add(p_corr.wrapping_sub(p_lossy));
            update_weight_clip(&mut wa, delta, sam, p[0]);
            p[0] = p[0].wrapping_add(p_lossy);
            dp.samples_b[0] = p[0];
        }
    }
    dp.weight_a = wa as i16 as i32;
    dp.weight_b = wb as i16 as i32;
}

pub fn decorr_mono(dp: &mut DecorrPass, buf: &mut [i32], n: usize) {
    let delta = dp.delta;
    let mut wa = dp.weight_a;
    let buf = &mut buf[..n];
    match dp.term {
        17 | 18 => {
            for p in buf.iter_mut() {
                let pa = predict(dp.term, dp.samples_a[0], dp.samples_a[1]);
                dp.samples_a[1] = dp.samples_a[0];
                dp.samples_a[0] = apply_weight(wa, pa).wrapping_add(*p);
                update_weight(&mut wa, delta, pa, *p);
                *p = dp.samples_a[0];
            }
        }
        _ => {
            let (mut m, mut k) = (0usize, (dp.term & (MAX_TERM as i32 - 1)) as usize);
            for p in buf.iter_mut() {
                let sam = dp.samples_a[m];
                dp.samples_a[k] = apply_weight(wa, sam as i64).wrapping_add(*p);
                update_weight(&mut wa, delta, sam as i64, *p);
                *p = dp.samples_a[k];
                m = (m + 1) & (MAX_TERM - 1);
                k = (k + 1) & (MAX_TERM - 1);
            }
            if m != 0 {
                rotate(&mut dp.samples_a, m);
            }
        }
    }
    dp.weight_a = wa as i16 as i32;
}
