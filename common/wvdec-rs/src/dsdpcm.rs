// SPDX-License-Identifier: BSD-3-Clause
//! DSD -> PCM (section 13 of wvdec.c; dsd_pcm.v, its C model common/c/dsd_ref.c): WavPack's fs/8 table decimator, then 0 to 4
//! half-band /2 stages, 24-bit.

use crate::tables::{DECM_FILTER, HB_S1411, HB_S176, HB_S352, HB_S705, HB_S88};

const HB_BUF: usize = 1024; // history per stage and channel (at least the longest stage, 143)

pub struct DsdPcm {
    conv: [[i32; 256]; 7],
    pre: bool,
    first: usize,
    count: usize, // the plan: DSD256's 1411.2 kHz stage first (pre), then stages first .. first+count-1
    delay: [[u8; 7]; 2], // fs/8 history per channel (starts at 0x55)
    hist: Box<[[[i32; HB_BUF]; 2]; 5]>, // half-band histories (start at 0): the newest input at [wp], older after it
    wp: [[usize; 2]; 5],
    pos: [[u32; 2]; 5], // inputs per stage and channel (an output after every second)
}

impl DsdPcm {
    /// fs8 = DSD bytes per second per channel (352800 DSD64, 705600 DSD128, 1411200 DSD256); None if out_rate is not offered
    pub fn new(fs8: u32, out_rate: u32) -> Option<DsdPcm> {
        let mut conv = [[0i32; 256]; 7];
        let fsum: f64 = DECM_FILTER.iter().map(|&x| x as f64).sum();
        let scale = ((1i32 << 23) - 1) as f64 / fsum * 16.0;
        for (i, &h) in DECM_FILTER.iter().enumerate() {
            // exactly decimate_dsd_init's tables (the RTL's ROMs are made from these)
            let t = (h as f64 * scale + 0.5).floor() as i32;
            if t != 0 {
                for (j, c) in conv[i >> 3].iter_mut().enumerate() {
                    if j & (0x80 >> (i & 7)) != 0 { *c += t } else { *c -= t }
                }
            }
        }
        let (pre, first, fs8) = match fs8 {
            1_411_200 => (true, 0, 705_600),
            705_600 => (false, 0, 705_600),
            352_800 => (false, 1, 352_800),
            _ => return None,
        };
        let (mut r, mut count) = (fs8, 0);
        while r > out_rate && first + count < 4 {
            r >>= 1;
            count += 1;
        }
        if r != out_rate {
            return None;
        }
        Some(DsdPcm {
            conv, pre, first, count,
            delay: [[0x55; 7]; 2],
            hist: Box::new([[[0; HB_BUF]; 2]; 5]),
            wp: [[HB_BUF - 143; 2]; 5],
            pos: [[0; 2]; 5],
        })
    }

    fn dec8(&mut self, ch: usize, byte: u8) -> i32 {
        let d = &mut self.delay[ch];
        let mut sum = 0i32;
        for i in 0..6 {
            d[i] = d[i + 1];
            sum += self.conv[i][d[i] as usize];
        }
        d[6] = byte;
        sum += self.conv[6][byte as usize];
        (sum + 8) >> 4
    }

    /// one half-band stage (0 705.6, 1 352.8, 2 176.4, 3 88.2, 4 1411.2 kHz input): push x; Some(y) on every second input.
    /// y = sat24 (floor ((sum h[k] * x[n-k] + 2^22) / 2^23)), taken as the RTL takes it: over the non-zero taps only, folded,
    /// plus the centre tap.
    fn hb_push(&mut self, st: usize, ch: usize, x: i32) -> Option<i32> {
        let tab: &[i32] = match st {
            0 => &HB_S705,
            1 => &HB_S352,
            2 => &HB_S176,
            3 => &HB_S88,
            _ => &HB_S1411,
        };
        let n = tab.len();
        let c = n / 2;
        let buf = &mut self.hist[st][ch];
        if self.wp[st][ch] == 0 {
            // keep the newest 142 inputs, at the top of the buffer
            buf.copy_within(0..142, HB_BUF - 142);
            self.wp[st][ch] = HB_BUF - 142;
        }
        self.wp[st][ch] -= 1;
        let w = self.wp[st][ch];
        buf[w] = x;
        let p = self.pos[st][ch];
        self.pos[st][ch] = p.wrapping_add(1);
        if p & 1 == 0 {
            return None;
        }
        let h = &buf[w..w + n];
        let mut acc = tab[c] as i64 * h[c] as i64;
        let mut k = if c & 1 != 0 { 0 } else { 1 }; // the non-zero taps sit at an odd distance from the centre
        while k < c {
            acc += tab[k] as i64 * (h[k] as i64 + h[n - 1 - k] as i64);
            k += 2;
        }
        let v = (acc + (1i64 << 22)).div_euclid(1 << 23); // floor
        Some(v.clamp(-8_388_608, 8_388_607) as i32)
    }

    /// n stereo DSD frames (L R bytes) -> PCM pairs appended to pcm; returns the PCM frames made
    pub fn run(&mut self, dsd: &[u8], pcm: &mut Vec<i32>) -> usize {
        let mut nout = 0;
        for fr in dsd.chunks_exact(2) {
            let mut v = [self.dec8(0, fr[0]), self.dec8(1, fr[1])];
            let mut have = true;
            if self.pre {
                let y0 = self.hb_push(4, 0, v[0]);
                let y1 = self.hb_push(4, 1, v[1]);
                match (y0, y1) {
                    (Some(a), Some(b)) => v = [a, b],
                    _ => have = false,
                }
            }
            let mut st = self.first;
            while st < self.first + self.count && have {
                let y0 = self.hb_push(st, 0, v[0]);
                let y1 = self.hb_push(st, 1, v[1]);
                match (y0, y1) {
                    (Some(a), Some(b)) => v = [a, b],
                    _ => have = false,
                }
                st += 1;
            }
            if have {
                pcm.push(v[0]);
                pcm.push(v[1]);
                nout += 1;
            }
        }
        nout
    }
}
