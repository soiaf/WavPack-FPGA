// SPDX-License-Identifier: BSD-3-Clause
//! Host: the blocks of the file (section 4 of wvdec.c; common/c/wvs.c next_block, the tiny decoder's header search).

use crate::defs::*;

#[derive(Clone, Copy, Default, Debug)]
pub struct Block {
    pub hdr_off: usize,
    pub end: usize, // the block's end (clipped to the file)
    pub index: u32,
    pub samples: u32,
    pub flags: u32,
    pub crc: u32,
    pub version: u32,
    pub pay_off: usize, // the audio bitstream (ID_WV_BITSTREAM, even length)
    pub pay_len: usize,
    pub ok: bool, // the bitstream (or DSD payload) is inside the block
    pub dsd_off: usize, // the DSD payload (ID_DSD_BLOCK)
    pub dsd_len: i64, // (an odd-size item of length 0 gives -1, as in the C version)
}

/// The next block at or after *scan: the scan looks for "wvpk" and follows the block's own size. ID_SAMPLE_RATE (a rate the
/// header's 4-bit code cannot express) is picked up on the way, the first one found.
pub fn next_block(f: &[u8], scan: &mut usize, custom_rate: &mut u32) -> Option<Block> {
    let flen = f.len();
    let mut p = *scan;
    while p + 32 <= flen {
        let h = &f[p..p + 32];
        if &h[0..4] != b"wvpk" {
            let mut k = 1;
            while k < 32 && h[k] != b'w' {
                k += 1;
            }
            p += k;
            continue;
        }
        let mut b = Block::default();
        let ck = le32(f, p + 4) as usize;
        b.hdr_off = p;
        b.version = le16(f, p + 8) as u32;
        b.index = le32(f, p + 16);
        b.samples = le32(f, p + 20);
        b.flags = le32(f, p + 24);
        b.crc = le32(f, p + 28);
        let mut end = p + 8 + ck;
        if ck < 24 || end > flen {
            end = flen;
        }
        let mut q = p + 32;
        while q + 2 <= end {
            let id = f[q];
            let len;
            if id & ID_LARGE != 0 {
                if q + 4 > end {
                    break;
                }
                len = (f[q + 1] as usize | (f[q + 2] as usize) << 8 | (f[q + 3] as usize) << 16) * 2;
                q += 4;
            } else {
                len = f[q + 1] as usize * 2;
                q += 2;
            }
            if id & 0x3f == ID_WV_BITSTREAM {
                b.pay_off = q;
                b.pay_len = len;
                b.ok = q + len <= end;
            }
            if id & 0x3f == ID_DSD_BLOCK {
                b.dsd_off = q;
                b.dsd_len = len as i64 - if id & ID_ODD_SIZE != 0 { 1 } else { 0 };
                b.ok = q + len <= end;
            }
            if id & 0x3f == ID_SAMPLE_RATE && *custom_rate == 0 && len >= 3 && q + 3 <= flen {
                *custom_rate = f[q] as u32 | (f[q + 1] as u32) << 8 | (f[q + 2] as u32) << 16
                    | if len >= 4 && q + 4 <= flen && id & ID_ODD_SIZE == 0 { (f[q + 3] as u32) << 24 } else { 0 };
            }
            q += len;
        }
        b.end = end;
        *scan = end;
        return Some(b);
    }
    *scan = flen;
    None
}

/// the tiny decoder's header test (wputils.c read_next_header): a header it accepts here
fn header_ok(h: &[u8]) -> bool {
    &h[0..4] == b"wvpk" && h[4] & 1 == 0 && h[6] < 16 && h[7] == 0 && h[9] == 4
        && h[8] as u32 >= (MIN_STREAM_VERS & 0xff) && h[8] as u32 <= (MAX_STREAM_VERS & 0xff)
}

/// ... and its search: the first acceptable header at or after p (within 1 MB)
pub fn find_header(f: &[u8], p: usize) -> Option<usize> {
    let mut q = p;
    while q + 32 <= f.len() && q - p <= 1_048_576 {
        if header_ok(&f[q..q + 32]) {
            return Some(q);
        }
        q += 1;
    }
    None
}
