// SPDX-License-Identifier: BSD-3-Clause
//! Outputs (section 14 of wvdec.c): WAV, Sony DSF, and the FPGA's output word stream (for checking).

use crate::dsd::DSD_SILENCE;
use std::fs::File;
use std::io::{self, BufWriter, Seek, SeekFrom, Write};

pub enum Kind {
    Wav,
    Dsf,
}

pub struct Out {
    f: BufWriter<File>,
    kind: Kind,
    pub channels: usize,
    bytes: usize, // WAV: container bytes and valid bits per sample
    bits: u32,
    rate: u32,
    frames: u64, // frames written (DSF: DSD bytes per channel)
    dsf_buf: [[u8; 4096]; 2],
    dsf_n: usize,
    pub words: Option<BufWriter<File>>,
    nat_w: [u32; 2], // native DSD words being packed
    nat_n: usize,
    rev: [u8; 256],
}

fn put_le(v: &mut Vec<u8>, x: u64, n: usize) {
    for i in 0..n {
        v.push((x >> (8 * i)) as u8);
    }
}

impl Out {
    pub fn create(path: &str, words: Option<&str>, kind: Kind, channels: usize, bytes: usize, bits: u32, rate: u32) -> io::Result<Out> {
        let mut rev = [0u8; 256];
        for (i, r) in rev.iter_mut().enumerate() {
            *r = (i as u8).reverse_bits();
        }
        let mut o = Out {
            f: BufWriter::with_capacity(1 << 16, File::create(path)?),
            kind, channels, bytes, bits, rate, frames: 0, dsf_buf: [[0; 4096]; 2], dsf_n: 0,
            words: match words {
                Some(w) => Some(BufWriter::with_capacity(1 << 16, File::create(w)?)),
                None => None,
            },
            nat_w: [0; 2], nat_n: 0, rev,
        };
        o.header()?;
        Ok(o)
    }

    fn header(&mut self) -> io::Result<()> {
        let h = match self.kind {
            Kind::Wav => self.wav_header(),
            Kind::Dsf => self.dsf_header(),
        };
        self.f.write_all(&h)
    }

    fn wav_header(&self) -> Vec<u8> {
        let ext = self.bytes > 2;
        let hl: u64 = if ext { 68 } else { 44 };
        let mut data = self.frames * (self.channels * self.bytes) as u64;
        if data > 0xffff_ffff - 60 {
            data = 0xffff_ffff - 60; // RIFF's limit
        }
        let mut h = Vec::with_capacity(68);
        h.extend_from_slice(b"RIFF");
        put_le(&mut h, hl - 8 + data + (data & 1), 4);
        h.extend_from_slice(b"WAVEfmt ");
        put_le(&mut h, if ext { 40 } else { 16 }, 4);
        put_le(&mut h, if ext { 0xfffe } else { 1 }, 2);
        put_le(&mut h, self.channels as u64, 2);
        put_le(&mut h, self.rate as u64, 4);
        put_le(&mut h, self.rate as u64 * (self.channels * self.bytes) as u64, 4);
        put_le(&mut h, (self.channels * self.bytes) as u64, 2);
        put_le(&mut h, (self.bytes * 8) as u64, 2);
        if ext {
            // WAVE_FORMAT_EXTENSIBLE: valid bits, channel mask, KSDATAFORMAT_SUBTYPE_PCM
            put_le(&mut h, 22, 2);
            put_le(&mut h, self.bits as u64, 2);
            put_le(&mut h, if self.channels == 1 { 4 } else { 3 }, 4);
            h.extend_from_slice(&[1, 0, 0, 0, 0, 0, 0x10, 0, 0x80, 0, 0, 0xaa, 0, 0x38, 0x9b, 0x71]);
        }
        h.extend_from_slice(b"data");
        put_le(&mut h, data, 4);
        h
    }

    /// the 92 bytes before a DSF file's sample data: DSD chunk, fmt chunk, data chunk header
    fn dsf_header(&self) -> Vec<u8> {
        let blocks = self.frames.div_ceil(4096);
        let data = blocks * 4096 * self.channels as u64;
        let mut h = Vec::with_capacity(92);
        h.extend_from_slice(b"DSD ");
        put_le(&mut h, 28, 8);
        put_le(&mut h, 92 + data, 8);
        put_le(&mut h, 0, 8);
        h.extend_from_slice(b"fmt ");
        put_le(&mut h, 52, 8);
        put_le(&mut h, 1, 4); // format version
        put_le(&mut h, 0, 4); // format: DSD raw
        put_le(&mut h, if self.channels == 1 { 1 } else { 2 }, 4);
        put_le(&mut h, self.channels as u64, 4);
        put_le(&mut h, self.rate as u64, 4);
        put_le(&mut h, 1, 4); // bits per sample 1: least significant bit first
        put_le(&mut h, self.frames * 8, 8);
        put_le(&mut h, 4096, 4);
        put_le(&mut h, 0, 4);
        h.extend_from_slice(b"data");
        put_le(&mut h, 12 + data, 8);
        h
    }

    pub fn word(&mut self, w: u32) -> io::Result<()> {
        match self.words.as_mut() {
            Some(f) => f.write_all(&w.to_le_bytes()),
            None => Ok(()),
        }
    }

    /// PCM frames: values in frames of wpf (the FPGA's words, masked); the file gets the first `channels` of each
    pub fn pcm(&mut self, v: &[i32], wpf: usize, word_mask: u32) -> io::Result<()> {
        let mut buf = Vec::with_capacity(v.len() * 4);
        for fr in v.chunks_exact(wpf) {
            for &x in fr {
                self.word(x as u32 & word_mask)?;
            }
            for &x in &fr[..self.channels] {
                if self.bytes == 1 {
                    buf.push(x.wrapping_add(128) as u8); // 8-bit WAV is unsigned
                } else {
                    buf.extend_from_slice(&(x as u32).to_le_bytes()[..self.bytes]);
                }
            }
            self.frames += 1;
        }
        self.f.write_all(&buf)
    }

    /// native DSD: frames of L R bytes. The FPGA's words: 4 bytes per channel, first byte in bits 31:24, L then R.
    pub fn dsd(&mut self, d: &[u8]) -> io::Result<()> {
        for fr in d.chunks_exact(2) {
            self.nat_w[0] = self.nat_w[0] << 8 | fr[0] as u32;
            self.nat_w[1] = self.nat_w[1] << 8 | fr[1] as u32;
            self.nat_n += 1;
            if self.nat_n == 4 {
                let (a, b) = (self.nat_w[0], self.nat_w[1]);
                self.word(a)?;
                self.word(b)?;
                self.nat_n = 0;
                self.nat_w = [0; 2];
            }
            for c in 0..self.channels {
                self.dsf_buf[c][self.dsf_n] = self.rev[fr[c] as usize];
            }
            self.dsf_n += 1;
            if self.dsf_n == 4096 {
                for c in 0..self.channels {
                    self.f.write_all(&self.dsf_buf[c])?;
                }
                self.dsf_n = 0;
            }
            self.frames += 1;
        }
        Ok(())
    }

    pub fn finish(mut self) -> io::Result<()> {
        match self.kind {
            Kind::Dsf => {
                while self.nat_n != 0 {
                    // the FPGA completes its last word with DSD silence
                    self.nat_w[0] = self.nat_w[0] << 8 | DSD_SILENCE as u32;
                    self.nat_w[1] = self.nat_w[1] << 8 | DSD_SILENCE as u32;
                    self.nat_n += 1;
                    if self.nat_n == 4 {
                        let (a, b) = (self.nat_w[0], self.nat_w[1]);
                        self.word(a)?;
                        self.word(b)?;
                        self.nat_n = 0;
                    }
                }
                if self.dsf_n != 0 {
                    // DSF: the last block padded with zeros
                    for c in 0..self.channels {
                        self.dsf_buf[c][self.dsf_n..].fill(0);
                        self.f.write_all(&self.dsf_buf[c])?;
                    }
                }
            }
            Kind::Wav => {
                if (self.frames * (self.channels * self.bytes) as u64) & 1 != 0 {
                    self.f.write_all(&[0])?;
                }
            }
        }
        self.f.seek(SeekFrom::Start(0))?;
        self.header()?;
        self.f.flush()?;
        if let Some(w) = self.words.as_mut() {
            w.flush()?;
        }
        Ok(())
    }
}
