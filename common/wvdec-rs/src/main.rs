// SPDX-License-Identifier: BSD-3-Clause
//! wvdec: a WavPack decoder that works the way the WavPack FPGA player does (a port of common/wvdec/wvdec.c; see its header and
//! common/wvdec/README.md). Same options, same outputs, same report:
//!
//!   wvdec [--dsd-pcm 44100|88200|176400] [--dsf] [--no-wvc] [--chunk N] [--words FILE] [-q] INPUT.wv [OUTPUT]
//!
//! Modules, in the player's order: blocks (host: block scan), setup (host: block set-up from the metadata = the descriptor),
//! wvc (host: the matching .wvc block), bits / words / decorr / seq (the decode core and the chunk sequencer), dsd (the DSD
//! block decoder), dsdpcm (the DSD -> PCM decimator), out (WAV, DSF, the FPGA's word stream).
//!
//! Algorithms after WavPack (Copyright (c) 1998 - 2024 David Bryant / Conifer Software), BSD licence: see common/c/license.txt.

mod bits;
mod blocks;
mod decorr;
mod defs;
mod dsd;
mod dsdpcm;
mod out;
mod seq;
mod setup;
mod tables;
mod words;
mod wvc;

use blocks::{find_header, next_block, Block};
use defs::*;
use dsd::{DsdTables, DSD_SILENCE};
use dsdpcm::DsdPcm;
use out::{Kind, Out};
use setup::{pcm_setup, PcmBlock, Persist};
use std::process::ExitCode;
use wvc::{wvc_attach, Wvc};

struct Options {
    input: String,
    output: String,
    words: Option<String>,
    dsf: bool,
    nowvc: bool,
    quiet: bool,
    chunk: u32,
    dsd_rate: u32,
}

#[derive(Default)]
struct Report {
    blocks: u32,
    crc_errors: u32,
    muted: u32,
    gaps: u32,
    retries: u32,
    gap_s: f64,
    stop: Option<&'static str>, // why the decoding ended early (None: the whole file)
    msg: String,
}

/// a decoding result: 0 clean, 1 decoded with errors, 2 not decodable
type Rc = u8;

fn io_fail(e: std::io::Error) -> Rc {
    eprintln!("wvdec: write error: {e}");
    2
}

// ------------------------------------------------------------------------------------------------------------------- PCM
fn decode_pcm<'a>(f: &'a [u8], b0: &Block, mut custom_rate: u32, wvc: &mut Wvc<'a>, op: &Options, rp: &mut Report) -> Rc {
    let flags0 = b0.flags;
    let rate = if flags0 & SRATE_MASK == SRATE_MASK {
        if custom_rate != 0 { custom_rate } else { 44100 }
    } else {
        SAMPLE_RATES[((flags0 & SRATE_MASK) >> SRATE_LSB) as usize]
    };
    let mut bytes = (flags0 & BYTES_STORED) as usize + 1;
    let mut bits = bytes as i32 * 8 - ((flags0 & SHIFT_MASK) >> SHIFT_LSB) as i32;
    if flags0 & FLOAT_DATA != 0 {
        bytes = 3; // float files are played as 24-bit integers
        bits = 24;
    }
    if bits < 1 || bits > bytes as i32 * 8 {
        bits = bytes as i32 * 8;
    }
    let wpf = if flags0 & MONO_FLAG != 0 { 1 } else { 2 };
    let channels = wpf;
    let mut o = match Out::create(&op.output, op.words.as_deref(), Kind::Wav, channels, bytes, bits as u32, rate) {
        Ok(o) => o,
        Err(e) => {
            eprintln!("wvdec: cannot write {}: {e}", op.output);
            return 2;
        }
    };
    let mut ps = Persist::default();
    let mut blk = PcmBlock::new();
    let (mut scan, mut next_idx, mut first) = (0usize, 0u32, true);
    let mut buf: Vec<i32> = Vec::new();
    let mut cb = vec![0i32; 2 * op.chunk as usize];
    let zeros = vec![0i32; 4096 * 2];

    while let Some(b) = next_block(f, &mut scan, &mut custom_rate) {
        if b.samples == 0 || b.flags & INITIAL_BLOCK == 0 {
            continue; // not audio, or not the first channel pair
        }
        if !first && b.index > next_idx {
            // a gap: silence, if it is plausible
            let mut gap = b.index - next_idx;
            if gap as u64 > GAP_MAX_S as u64 * rate as u64 {
                rp.stop = Some("a block's index jumps ahead by more than 60 s (damaged header?)");
                break;
            }
            rp.gaps += 1;
            rp.gap_s += gap as f64 / rate as f64;
            while gap > 0 {
                let n = gap.min(4096);
                if let Err(e) = o.pcm(&zeros[..n as usize * wpf], wpf, 0xffff_ffff) {
                    return io_fail(e);
                }
                gap -= n;
            }
        }
        if !first && b.index < next_idx {
            rp.stop = Some("a block's index goes backwards (damaged file?)");
            break;
        }
        if !b.ok {
            rp.stop = Some("a block is damaged or truncated");
            break;
        }
        if b.samples > BLOCK_MAX {
            rp.stop = Some("a block has an implausible length");
            break;
        }
        // the tiny decoder's view of the block: its header test from here, then the metadata
        let bopen = match find_header(f, b.hdr_off) {
            Some(h) if le32(f, h + 16) == b.index => pcm_setup(f, h, &mut blk, &mut ps),
            _ => None,
        };
        let bopen = match bopen {
            Some(x) if x != 0 => x,
            _ => {
                rp.stop = Some("a block's metadata cannot be read");
                break;
            }
        };
        // (wvs.c's cross-check: the length the tiny decoder sees, which leaves out an odd item's pad byte when it holds the
        // bitstream in its 1 KB buffer, against the scan's)
        let seen = if bopen == 1 { blk.wv_len as i64 + (blk.wv_len & 1) as i64 } else { blk.wv_len as i64 };
        if seen != b.pay_len as i64 {
            rp.stop = Some("a block's bitstream length does not match");
            break;
        }
        if !op.nowvc {
            wvc_attach(wvc, &mut blk);
        }
        if (if b.flags & MONO_FLAG != 0 { 1 } else { 2 }) != wpf {
            rp.stop = Some("the blocks change between mono and stereo (not supported)");
            break;
        }
        if b.flags & BYTES_STORED != flags0 & BYTES_STORED || (b.flags ^ flags0) & FLOAT_DATA != 0 {
            rp.stop = Some("the blocks change their sample format (not supported)");
            break;
        }
        let need = b.samples as usize * 2;
        if buf.len() < need {
            buf.resize(need, 0);
        }
        if !seq::sequencer_block(&mut blk, &mut buf, wpf, op.chunk, &mut cb, &mut rp.retries) {
            if blk.muted {
                rp.muted += 1;
            } else {
                rp.crc_errors += 1;
            }
        }
        if let Err(e) = o.pcm(&buf[..b.samples as usize * wpf], wpf, 0xffff_ffff) {
            return io_fail(e);
        }
        rp.blocks += 1;
        next_idx = b.index.wrapping_add(b.samples);
        first = false;
    }
    if let Err(e) = o.finish() {
        return io_fail(e);
    }
    if rp.blocks == 0 {
        rp.msg = format!("no playable blocks{}", rp.stop.map(|s| format!(": {s}")).unwrap_or_default());
        return 2;
    }
    let multi = ps.num_channels > 2;
    rp.msg = format!(
        "{rate} Hz, {bits}-bit{}, {} ch{}{}",
        if flags0 & FLOAT_DATA != 0 { " (from 32-bit float)" } else { "" },
        if multi { 2 } else { channels },
        if multi { " (first pair of a multichannel file)" } else { "" },
        if flags0 & HYBRID_FLAG != 0 { if wvc.used != 0 { ", hybrid + .wvc" } else { ", hybrid (lossy)" } } else { ", lossless" }
    );
    if rp.crc_errors != 0 || rp.muted != 0 || rp.stop.is_some() { 1 } else { 0 }
}

// ------------------------------------------------------------------------------------------------------------------- DSD
/// DSD frames through the decimator to the output. The FPGA's words are always L R (24-bit); a mono file's WAV gets one.
fn dsd_pcm_out(o: &mut Out, pcm: &mut DsdPcm, dsd: &[u8], pv: &mut Vec<i32>) -> std::io::Result<()> {
    pv.clear();
    pcm.run(dsd, pv);
    for &x in pv.iter() {
        o.word(x as u32 & 0xff_ffff)?;
    }
    let words = o.words.take();
    let r = if o.channels == 1 {
        let mono: Vec<i32> = pv.chunks_exact(2).map(|p| p[0]).collect();
        o.pcm(&mono, 1, 0xff_ffff)
    } else {
        o.pcm(pv, 2, 0xff_ffff)
    };
    o.words = words;
    r
}

fn decode_dsd(f: &[u8], b0: &Block, op: &Options, rp: &mut Report) -> Rc {
    let channels = if b0.flags & MONO_FLAG != 0 { 1 } else { 2 };
    if !b0.ok || b0.dsd_len < 1 {
        rp.stop = Some("the first block is damaged or truncated");
        return 2;
    }
    let ml: i32 = if f[b0.dsd_off] <= 31 { f[b0.dsd_off] as i32 } else { -1 };
    if (b0.flags & SRATE_MASK) >> SRATE_LSB != 12 || !(2..=4).contains(&ml) {
        rp.msg = format!("DSD rate not supported (multiplier 2^{ml}; DSD64, DSD128 and DSD256 are)");
        return 2;
    }
    let fs8 = 88200u32 << ml; // DSD bytes per second per channel
    let dsd_rate = fs8 * 8;
    let mut pcm = None;
    let created = if op.dsf {
        Out::create(&op.output, op.words.as_deref(), Kind::Dsf, channels, 1, 1, dsd_rate)
    } else {
        pcm = DsdPcm::new(fs8, op.dsd_rate);
        if pcm.is_none() || op.dsd_rate < 44100 || op.dsd_rate > 176400 {
            rp.msg = format!("PCM rate {} not available for DSD{} (choose 44100, 88200 or 176400)", op.dsd_rate, dsd_rate / 44100);
            return 2;
        }
        Out::create(&op.output, op.words.as_deref(), Kind::Wav, channels, 3, 24, op.dsd_rate)
    };
    let mut o = match created {
        Ok(o) => o,
        Err(e) => {
            eprintln!("wvdec: cannot write {}: {e}", op.output);
            return 2;
        }
    };
    let mut tables = DsdTables::new();
    let (mut scan, mut next_idx, mut first, mut custom) = (0usize, 0u32, true, 0u32);
    let mut dsd: Vec<u8> = Vec::new();
    let mut pv: Vec<i32> = Vec::new();

    while let Some(b) = next_block(f, &mut scan, &mut custom) {
        if b.samples == 0 || b.flags & INITIAL_BLOCK == 0 {
            continue;
        }
        if !b.ok || b.dsd_len == 0 {
            rp.stop = Some("a block is damaged or truncated");
            break;
        }
        if b.samples > BLOCK_MAX {
            rp.stop = Some("a block has an implausible length");
            break;
        }
        let n = b.samples as usize;
        if dsd.len() < 2 * n {
            dsd.resize(2 * n + 8192, 0);
        }
        if !first && b.index > next_idx {
            // a gap: DSD silence
            let mut gap = (b.index - next_idx) as usize;
            if gap as u64 > GAP_MAX_S as u64 * fs8 as u64 {
                rp.stop = Some("a block's index jumps ahead by more than 60 s (damaged header?)");
                break;
            }
            rp.gaps += 1;
            rp.gap_s += gap as f64 / fs8 as f64;
            while gap > 0 {
                let k = gap.min(dsd.len() / 2);
                dsd[..2 * k].fill(DSD_SILENCE);
                let r = match pcm.as_mut() {
                    None => o.dsd(&dsd[..2 * k]),
                    Some(p) => dsd_pcm_out(&mut o, p, &dsd[..2 * k], &mut pv),
                };
                if let Err(e) = r {
                    return io_fail(e);
                }
                gap -= k;
            }
        }
        // (a payload length of -1, an odd item of length 0, is an unusable block: the decoder mutes it)
        let blob = if b.dsd_len > 0 { &f[b.dsd_off..b.dsd_off + b.dsd_len as usize] } else { &f[0..0] };
        let (rc, _mode) = dsd::dsd_block(blob, b.samples, b.flags, b.crc, &mut dsd, &mut tables);
        if rc == 1 {
            rp.crc_errors += 1;
        } else if rc == 2 {
            rp.muted += 1;
        }
        let r = match pcm.as_mut() {
            None => o.dsd(&dsd[..2 * n]),
            Some(p) => dsd_pcm_out(&mut o, p, &dsd[..2 * n], &mut pv),
        };
        if let Err(e) = r {
            return io_fail(e);
        }
        rp.blocks += 1;
        next_idx = b.index.wrapping_add(b.samples);
        first = false;
    }
    if let Err(e) = o.finish() {
        return io_fail(e);
    }
    if rp.blocks == 0 {
        rp.msg = format!("no playable blocks{}", rp.stop.map(|s| format!(": {s}")).unwrap_or_default());
        return 2;
    }
    rp.msg = if op.dsf {
        format!("DSD{}, {channels} ch -> DSF", dsd_rate / 44100)
    } else {
        format!("DSD{}, {channels} ch -> PCM {} Hz 24-bit", dsd_rate / 44100, op.dsd_rate)
    };
    if rp.crc_errors != 0 || rp.muted != 0 || rp.stop.is_some() { 1 } else { 0 }
}

fn usage() -> ExitCode {
    eprintln!("usage: wvdec [--dsd-pcm 44100|88200|176400] [--dsf] [--no-wvc] [--chunk N] [--words FILE] [-q] INPUT.wv [OUTPUT]");
    ExitCode::from(2)
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut op = Options { input: String::new(), output: String::new(), words: None, dsf: false, nowvc: false, quiet: false, chunk: CHUNK_DEFAULT, dsd_rate: 44100 };
    let (mut input, mut output) = (None, None);
    let mut i = 0;
    while i < args.len() {
        let a = args[i].as_str();
        let next = args.get(i + 1);
        match a {
            "--dsd-pcm" if next.is_some() => {
                op.dsd_rate = next.unwrap().parse().unwrap_or(0);
                i += 1;
            }
            "--dsf" => op.dsf = true,
            "--no-wvc" => op.nowvc = true,
            "--chunk" if next.is_some() => {
                op.chunk = next.unwrap().parse().unwrap_or(0);
                i += 1;
            }
            "--words" if next.is_some() => {
                op.words = next.cloned();
                i += 1;
            }
            "-q" => op.quiet = true,
            _ if a.starts_with('-') && a.len() > 1 => return usage(),
            _ if input.is_none() => input = Some(a.to_string()),
            _ if output.is_none() => output = Some(a.to_string()),
            _ => return usage(),
        }
        i += 1;
    }
    let Some(inp) = input else { return usage() };
    if op.chunk < CHUNK_MIN || op.chunk > 2048 {
        return usage();
    }
    op.input = inp;
    let f = match std::fs::read(&op.input) {
        Ok(f) => f,
        Err(_) => {
            eprintln!("wvdec: cannot read {}", op.input);
            return ExitCode::from(2);
        }
    };

    // the first block: version, DSD or PCM, the format
    let (mut scan, mut custom) = (0usize, 0u32);
    let b0 = loop {
        let Some(b) = next_block(&f, &mut scan, &mut custom) else {
            eprintln!("wvdec: {}: no WavPack blocks found", op.input);
            return ExitCode::from(2);
        };
        if b.version < MIN_STREAM_VERS || b.version > MAX_STREAM_VERS {
            eprintln!("wvdec: {}: WavPack stream version 0x{:X} is not supported (4.0 and later are)", op.input, b.version);
            return ExitCode::from(2);
        }
        if b.samples != 0 && b.flags & INITIAL_BLOCK != 0 {
            break b;
        }
    };
    let is_dsd = b0.flags & DSD_FLAG != 0;
    // a PCM file is opened as the player opens it (WavpackOpenFileInput): from the start, every header the tiny decoder finds
    // up to the first audio block must have readable metadata, or the file is refused
    if !is_dsd {
        let mut ps = Persist::default();
        let mut pb = PcmBlock::new();
        let mut pos = 0usize;
        let mut ok = false;
        while let Some(p) = find_header(&f, pos) {
            pos = p;
            match pcm_setup(&f, pos, &mut pb, &mut ps) {
                None => break,
                Some(bo) => {
                    if pb.samples != 0 {
                        ok = bo != 0;
                        break;
                    }
                }
            }
            pos = if pb.meta_end > pos { pb.meta_end } else { pos + 32 };
        }
        if !ok {
            eprintln!("wvdec: {}: invalid metadata in the first blocks (not a playable WavPack file)", op.input);
            return ExitCode::from(2);
        }
    }
    op.output = output.unwrap_or_else(|| {
        let stem = op.input.strip_suffix(".wv").filter(|s| !s.is_empty()).unwrap_or(&op.input);
        format!("{stem}{}", if is_dsd && op.dsf { ".dsf" } else { ".wav" })
    });
    let wvc_data = if !is_dsd && !op.nowvc && b0.flags & HYBRID_FLAG != 0 { std::fs::read(format!("{}c", op.input)).ok() } else { None };
    let mut wvc = Wvc { d: wvc_data.as_deref(), scan: 0, used: 0, missing: 0, bad: 0 };
    let mut rp = Report::default();
    let rc = if is_dsd { decode_dsd(&f, &b0, &op, &mut rp) } else { decode_pcm(&f, &b0, custom, &mut wvc, &op, &mut rp) };
    if !op.quiet || rc == 2 {
        let mut s = format!("{}: {}", op.input, rp.msg);
        if rc < 2 {
            s += &format!("; {} blocks", rp.blocks);
            if wvc.d.is_some() {
                s += &format!(" (.wvc: {} lossless, {} without a .wvc block, {} damaged .wvc blocks)", wvc.used, wvc.missing, wvc.bad);
            }
            if rp.crc_errors != 0 {
                s += &format!(", {} CRC errors", rp.crc_errors);
            }
            if rp.muted != 0 {
                s += &format!(", {} damaged (muted from the error on)", rp.muted);
            }
            if rp.gaps != 0 {
                s += &format!(", {} gaps ({:.2} s of silence)", rp.gaps, rp.gap_s);
            }
            if rp.retries != 0 {
                s += &format!(", {} chunk retries", rp.retries);
            }
            if let Some(st) = rp.stop {
                s += &format!("; stopped early: {st}");
            }
            s += &format!(" -> {}", op.output);
        }
        eprintln!("{s}");
    }
    ExitCode::from(rc)
}
