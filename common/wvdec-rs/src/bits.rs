// SPDX-License-Identifier: BSD-3-Clause
//! Core: the bit reader (section 7 of wvdec.c; gw_bitreader.v). The bitstream's bytes, then 0xFF, as the sequencer pads the
//! core's window.

#[derive(Clone, Copy)]
pub struct Bits<'a> {
    pub buf: &'a [u8], // the bytes; past them the reader sees 0xFF
    pub pos: u32,      // bytes taken so far
    pub sr: u32,       // the shift register
    pub bc: i32,       // the number of valid bits in it
    pub cur: u8,       // the last byte taken
    pub open: bool,
    pub error: bool, // the reader went past the bytes
}

impl<'a> Bits<'a> {
    pub fn closed() -> Self {
        Bits { buf: &[], pos: 0, sr: 0, bc: 0, cur: 0, open: false, error: false }
    }
    pub fn open(buf: &'a [u8]) -> Self {
        Bits { buf, open: true, ..Bits::closed() }
    }
    pub fn len(&self) -> u32 {
        self.buf.len() as u32
    }

    pub fn next_byte(&mut self) -> u8 {
        let v = match self.buf.get(self.pos as usize) {
            Some(&b) => b,
            None => {
                self.error = true;
                0xff
            }
        };
        self.pos = self.pos.wrapping_add(1);
        self.cur = v;
        v
    }

    pub fn getbit(&mut self) -> u32 {
        let bit;
        if self.bc != 0 {
            self.bc -= 1;
            bit = self.sr & 1;
        } else {
            self.sr = self.next_byte() as u32;
            self.bc = 7;
            bit = self.sr & 1;
        }
        self.sr >>= 1;
        bit
    }

    /// nbits (0 .. 31) bits, least significant first; the bits above nbits in the result are not cleared (the caller masks)
    pub fn getbits(&mut self, nbits: i32) -> u32 {
        while nbits > self.bc {
            self.sr |= (self.next_byte() as u32) << self.bc;
            self.bc += 8;
        }
        let value = self.sr;
        if self.bc > 32 {
            // more than 32 bits were wanted at once: the register holds the newest byte's rest
            self.bc -= nbits;
            self.sr = (self.cur as u32) >> (8 - self.bc);
        } else {
            self.bc -= nbits;
            self.sr = if nbits >= 32 { 0 } else { self.sr >> nbits };
        }
        value
    }

    /// a value 0 .. maxcode in WavPack's minimum-redundancy code (words.c read_code)
    pub fn read_code(&mut self, maxcode: u32) -> u32 {
        let bitcount = crate::defs::count_bits(maxcode);
        let extras = ((1u64 << bitcount) - maxcode as u64 - 1) as u32;
        if bitcount == 0 {
            return 0;
        }
        let mut code = self.getbits(bitcount - 1) & (((1u64 << (bitcount - 1)) - 1) as u32);
        if code >= extras {
            code = (code << 1).wrapping_sub(extras);
            if self.getbit() != 0 {
                code = code.wrapping_add(1);
            }
        }
        code
    }
}
