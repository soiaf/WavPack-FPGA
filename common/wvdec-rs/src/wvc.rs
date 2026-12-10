// SPDX-License-Identifier: BSD-3-Clause
//! Host: the matching .wvc block (section 6 of wvdec.c; unpack_cap.c wvc_attach, wvs.c wvc_pair).

use crate::bits::Bits;
use crate::defs::*;
use crate::setup::PcmBlock;

pub struct Wvc<'a> {
    pub d: Option<&'a [u8]>,
    pub scan: usize,
    pub used: u32,
    pub missing: u32,
    pub bad: u32,
}

/// the .wvc block's own checksum (ID_BLOCK_CHECKSUM): false if the block is malformed or the checksum is wrong
fn block_ok(blk: &[u8], blen: u32) -> bool {
    let ck = le32(blk, 4);
    if blen < 32 || ck.wrapping_add(8) > blen || ck.wrapping_add(8) < 32 {
        return false;
    }
    let mut bcount = ck - 24;
    let mut dp = 32usize;
    while bcount >= 2 {
        let id = byte_at(blk, dp);
        let c1 = byte_at(blk, dp + 1);
        dp += 2;
        let mut bc = (c1 as u32) << 1;
        bcount -= 2;
        if id & ID_LARGE != 0 {
            if bcount < 2 {
                return false;
            }
            bc += ((byte_at(blk, dp) as u32) << 9) + ((byte_at(blk, dp + 1) as u32) << 17);
            dp += 2;
            bcount -= 2;
        }
        if bcount < bc {
            return false;
        }
        if id & 0x3f == ID_BLOCK_CHECKSUM {
            let words = (dp - 2) >> 1;
            let mut cs = 0xffff_ffffu32;
            if id & ID_ODD_SIZE != 0 || !(2..=4).contains(&bc) {
                return false;
            }
            for w in 0..words {
                cs = cs.wrapping_mul(3).wrapping_add(byte_at(blk, 2 * w) as u32 + ((byte_at(blk, 2 * w + 1) as u32) << 8));
            }
            if bc == 4 {
                if le32(blk, dp) != cs {
                    return false;
                }
            } else {
                cs ^= cs >> 16;
                if byte_at(blk, dp) as u32 != cs & 0xff || byte_at(blk, dp + 1) as u32 != (cs >> 8) & 0xff {
                    return false;
                }
            }
        }
        bcount -= bc;
        dp += bc as usize;
    }
    bcount == 0
}

fn read_shaping(b: &mut PcmBlock, p: &[u8], n: u32) -> bool {
    let mono = b.flags & MONO_DATA != 0;
    let s = |o: usize| exp2s(le16(p, o) as i16 as i32);
    if n == 2 {
        b.sh_acc[0] = ((restore_weight(byte_at(p, 0) as i8) as u32) << 16) as i32;
        b.sh_acc[1] = ((restore_weight(byte_at(p, 1) as i8) as u32) << 16) as i32;
        return true;
    }
    if n >= if mono { 4 } else { 8 } {
        b.sh_err[0] = s(0);
        b.sh_acc[0] = s(2);
        let mut o = 4;
        if !mono {
            b.sh_err[1] = s(4);
            b.sh_acc[1] = s(6);
            o = 8;
        }
        if n == if mono { 6 } else { 12 } {
            b.sh_delta[0] = s(o);
            if !mono {
                b.sh_delta[1] = s(o + 2);
            }
        }
        return true;
    }
    false
}

/// Find the .wvc block with the same index and length as this hybrid block: earlier blocks are skipped, a later one means this
/// block has none (it then decodes lossy). Sets wvc_ok, the correction bitstream and the shaping state, and replaces the CRC to
/// check with the .wvc header's (over the lossless values).
pub fn wvc_attach<'a>(c: &mut Wvc<'a>, b: &mut PcmBlock<'a>) {
    let d = match c.d {
        Some(d) => d,
        None => return,
    };
    if b.samples == 0 || b.flags & HYBRID_FLAG == 0 || b.flags & INITIAL_BLOCK == 0 {
        return;
    }
    let len = d.len();
    let mut pos = c.scan;
    while pos + 32 <= len {
        let h = &d[pos..];
        if &h[0..4] != b"wvpk" {
            pos += 1;
            continue;
        }
        let blen = le32(h, 4).wrapping_add(8);
        let (bidx, bsam, bfl) = (le32(h, 16), le32(h, 20), le32(h, 24));
        if blen < 32 || pos + blen as usize > len {
            pos = len; // truncated: nothing more to use
            break;
        }
        if bidx == b.index && bsam == b.samples && bfl & INITIAL_BLOCK != 0 {
            let blk = &d[pos..pos + blen as usize];
            c.scan = pos + blen as usize;
            if bfl != b.flags || !block_ok(blk, blen) {
                c.bad += 1;
                return;
            }
            let (mut dp, ep) = (32usize, blen as usize);
            while dp + 2 <= ep {
                let id = blk[dp];
                let mut l = (blk[dp + 1] as usize) << 1;
                dp += 2;
                if id & ID_LARGE != 0 {
                    l += ((byte_at(blk, dp) as usize) << 9) + ((byte_at(blk, dp + 1) as usize) << 17);
                    dp += 2;
                }
                if dp + l > ep {
                    break;
                }
                if id & 0x3f == ID_SHAPING_WEIGHTS {
                    let n = (l as u32).wrapping_sub(if id & ID_ODD_SIZE != 0 { 1 } else { 0 });
                    if !read_shaping(b, &d[pos + dp..], n) {
                        c.bad += 1;
                        b.sh_acc = [0; 2];
                        b.sh_delta = [0; 2];
                        b.sh_err = [0; 2];
                        return;
                    }
                } else if id & 0x3f == ID_WVC_BITSTREAM && l != 0 && id & ID_ODD_SIZE == 0 {
                    b.wvc = Bits::open(&blk[dp..dp + l]);
                }
                dp += l;
            }
            // a .wvc block without a correction bitstream still decodes the lossless way (corrections 0)
            b.wvc_ok = true;
            b.crc_expect = le32(h, 28);
            c.used += 1;
            return;
        }
        if (bidx.wrapping_sub(b.index) as i32) > 0 {
            break; // a later block: this one has none
        }
        pos += blen as usize;
    }
    c.scan = pos;
    c.missing += 1;
}
