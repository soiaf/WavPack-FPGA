// SPDX-License-Identifier: GPL-3.0-only
//! WavPack player (Tools), two modes on the same player bitstream (gamebub/fpga, register map in gamebub/fpga/rtl/gbwv_core.v):
//!
//! * **USB** ("WavPack player (USB)"): the PC's `m5_host`
//!   talks to the second USB serial port exactly as it talks to the Edge board's UART; this task only copies those bytes into the
//!   core's RX port and the core's uplink bytes back, without looking at them.
//! * **SD card** ("WavPack player (SD card)"): no PC. The player engine (the BSD C code of
//!   common/c, `m5_player.c` + `wvs.c`, compiled in as the ESP-IDF component `components/wavplayer`) reads the `.wv` (and `.wvc`)
//!   file from the SD card and builds the frame stream itself; this task moves its frames to the core and the core's uplink
//!   (STATUS, BLOCK_DONE) back to it, and runs the file browser and the play queue.
//!
//! In both modes the task also serves the DAC: when the core asks for a sample rate (DAC_REQ), the DAC's dividers are set for it
//! and the request acknowledged (the core holds playback until then).
use std::{
    ffi::{c_char, c_int, c_long, c_ulong, CStr, CString},
    io::Write,
    path::{Path, PathBuf},
    sync::{mpsc, Arc, Mutex},
    time::{Duration, Instant},
};

use esp_idf_svc::hal::units::Hertz;

use crate::device::{
    drivers::{fpga, usb::CdcStream},
    Device,
};
use crate::ui;

// title / artist / album from the file's APEv2 (or ID3v1) tag, for the now-playing text (PC test: gamebub/firmware/tagtest)
#[path = "wavtags.rs"]
mod tags;

/// The player bitstream on the SD card.
pub const BITSTREAM: &str = "/sdcard/wavplayer/wavplayer.bit";
/// The top of the SD card browser.
pub const SD_ROOT: &str = "/sdcard";

const REG_RX_PORT: u32 = 0x0000_0000;
const REG_TX_PORT: u32 = 0x0001_0000;
const REG_TX_READ_LIMIT: u32 = 0x0001_8004;
const REG_DAC_REQ: u32 = 0x0002_0000;
const REG_DAC_ACK: u32 = 0x0002_0004;
const REG_ID: u32 = 0x0002_0008;
const REG_STATUS: u32 = 0x0002_000C;
const REG_CAL_MASK: u32 = 0x0002_0010;
const REG_LINK: u32 = 0x0002_0014;
const ID: u32 = 0x5750_0002;
/// The player bitstream before the cover (interface version 1): still accepted, without a cover
const ID_V1: u32 = 0x5750_0001;
/// The cover (gbwv_core.v / gbwv_video.v, interface version 2): 120 x 120 RGB555 pixels, 16-bit writes, pixel i at 2 x i
const REG_COVER: u32 = 0x0003_0000;
const REG_COVER_CTRL: u32 = 0x0003_8000;
const REG_COVER_BG: u32 = 0x0003_8004;
const COVER: usize = 120;
/// The bitstream has the cover (set by load_player)
static COVER_HW: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
/// The "no cover" picture: two beamed eighth notes on a stave, 120 x 120, 16 levels, two pixels a byte (first in the low nibble);
/// made by gamebub/firmware/tools/make_cover_placeholder.py. 7,200 bytes of flash.
static COVER_NOTE: &[u8; COVER * COVER / 2] = include_bytes!("wavart_note.bin");
/// Its colours (RGB 8-bit): level 0 and level 15, blended between
const NOTE_BG: [u32; 3] = [0x26, 0x28, 0x2C];
const NOTE_FG: [u32; 3] = [0xE6, 0xE6, 0xE6];

fn rgb555(r: u32, g: u32, b: u32) -> u16 {
    (((r >> 3) << 10) | ((g >> 3) << 5) | (b >> 3)) as u16
}

/// Show the "no cover" picture: hidden while it is written (a row at a time: 240 bytes on the stack), then shown. The picture's
/// background (beside the cover) gets the same dark colour.
fn cover_placeholder(device: &mut Device) -> anyhow::Result<()> {
    device.fpga.write_u32(REG_COVER_CTRL, 0).map_err(fpga_err)?;
    let command = fpga::SpiCommand::new(fpga::FpgaSpiWordSize::Bits16);
    let mut row = [0u8; COVER * 2];
    for y in 0..COVER {
        for x in 0..COVER {
            let i = y * COVER + x;
            let v = ((COVER_NOTE[i / 2] >> ((i & 1) * 4)) & 0x0F) as u32;
            let c = |k: usize| (NOTE_BG[k] * (15 - v) + NOTE_FG[k] * v) / 15;
            row[x * 2..x * 2 + 2].copy_from_slice(&rgb555(c(0), c(1), c(2)).to_le_bytes());
        }
        device
            .fpga
            .spi_write(Some(MAX_CLOCK), command, REG_COVER + (y * COVER * 2) as u32, &row)
            .map_err(fpga_err)?;
    }
    let bg = rgb555(NOTE_BG[0], NOTE_BG[1], NOTE_BG[2]) as u32;
    device.fpga.write_u32(REG_COVER_BG, bg).map_err(fpga_err)?;
    device.fpga.write_u32(REG_COVER_CTRL, 1).map_err(fpga_err)?;
    Ok(())
}

const FIFO_SIZE: usize = 4096;
/// The read cache of the C engine (bytes): the .wv's window, the .wvc's, each small-read window
const CACHE_WV: c_long = 8192;
const CACHE_WVC: c_long = 4096;
const CACHE_PEEK: c_long = 512;
/// The core's RX FIFO (gbwv_core.v HOST_AW 12): RX_FREE equals this when it is empty.
const RX_FIFO_BYTES: usize = 4096;
/// One byte per 8-bit QSPI word: 2 nibbles, so 5 MB/s at 10 MHz (the core takes a word every 2 system clocks, 16.8 MHz).
const MAX_CLOCK: Hertz = Hertz(10_000_000);

fn status(text: String) {
    ui::send(ui::Message::WavPlayerStatus(text));
}

fn fpga_err(e: fpga::Error) -> anyhow::Error {
    anyhow::anyhow!("FPGA access: {e:?}")
}

fn rate_text(req: u32) -> String {
    let n = (req & 0x1F) + 1;
    let hz = if (req >> 30) & 1 != 0 { 49_152_000 } else { 45_158_400 } / (256 * n);
    format!("{}.{} kHz", hz / 1000, (hz % 1000) / 100)
}

/// Load the player bitstream from the SD card, check it, power the DAC and wait for the SDRAM calibration.
/// Returns the calibration result as text.
fn load_player() -> anyhow::Result<String> {
    if !Path::new(BITSTREAM).is_file() {
        anyhow::bail!("{BITSTREAM} not found on the SD card");
    }
    status("Loading the player...".to_string());
    crate::bitstream::program_fpga(Path::new(BITSTREAM));
    {
        let mut device = Device::lock();
        let id = device.fpga.read_u32(REG_ID).map_err(fpga_err)?;
        if id != ID && id != ID_V1 {
            anyhow::bail!("{BITSTREAM} is not the WavPack player (ID {id:08X})");
        }
        COVER_HW.store(id == ID, std::sync::atomic::Ordering::Relaxed);
        device.dac.set_power_down(0, false).map_err(|e| anyhow::anyhow!("DAC: {e}"))?;
    }
    // Wait for the player: the SDRAM calibration takes a few tens of milliseconds.
    let mut st = 0u32;
    for _ in 0..200 {
        st = Device::lock().fpga.read_u32(REG_STATUS).map_err(fpga_err)?;
        if st & (1 << 17) == 0 {
            break;
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    let mask = Device::lock().fpga.read_u32(REG_CAL_MASK).map_err(fpga_err)?;
    if st & (1 << 3) == 0 {
        anyhow::bail!("SDRAM calibration FAILED (status {st:08X}, passing {mask:08X})");
    }
    let cal = format!("SDRAM phase {} of 32 (passing {mask:08X})", (st >> 8) & 0x1F);
    log::info!("WavPack player up: status {st:08X}, {cal}");
    if COVER_HW.load(std::sync::atomic::Ordering::Relaxed) {
        let t0 = Instant::now();
        match cover_placeholder(&mut Device::lock()) {
            Ok(()) => log::info!("WavPack player: cover placeholder written in {} ms", t0.elapsed().as_millis()),
            Err(e) => log::error!("WavPack player: cover placeholder: {e}"),
        }
    }
    Ok(cal)
}

/// The DAC side of the core's rate handshake. `dac_ack`: the request toggle the DAC was last set for (None: not yet set, the DAC
/// still has the boot settings). Returns the new rate as text when the DAC was set.
fn serve_dac(device: &mut Device, link: u32, dac_ack: &mut Option<u32>) -> anyhow::Result<Option<String>> {
    if link & (1 << 31) == 0 && dac_ack.is_some() {
        return Ok(None);
    }
    let req = device.fpga.read_u32(REG_DAC_REQ).map_err(fpga_err)?;
    let n = (req & 0x1F) + 1;
    if let Err(e) = device.dac.set_i2s_rate(n) {
        log::error!("DAC set_i2s_rate({n}): {e}");
    }
    device.fpga.write_u32(REG_DAC_ACK, req & 0x8000_0000).map_err(fpga_err)?;
    *dac_ack = Some(req >> 31);
    let rate = rate_text(req);
    log::info!("DAC: {rate} (MCLK / fs {})", 128 * n);
    Ok(Some(rate))
}

/// Read up to `buf.len()` uplink bytes the core has waiting (`ready` from the LINK register).
fn read_uplink(device: &mut Device, ready: usize, buf: &mut [u8]) -> anyhow::Result<usize> {
    let count = ready.min(buf.len());
    if count == 0 {
        return Ok(0);
    }
    device.fpga.write_u32(REG_TX_READ_LIMIT, count as u32).map_err(fpga_err)?;
    let command = fpga::SpiCommand::new(fpga::FpgaSpiWordSize::Bits8);
    device
        .fpga
        .spi_read(Some(MAX_CLOCK), command, REG_TX_PORT, &mut buf[..count])
        .map_err(fpga_err)?;
    Ok(count)
}

/// Write bytes into the core's RX port (at most the RX free space the LINK register reported).
fn write_rx(device: &mut Device, data: &[u8]) -> anyhow::Result<()> {
    let command = fpga::SpiCommand::new(fpga::FpgaSpiWordSize::Bits8);
    device
        .fpga
        .spi_write(Some(MAX_CLOCK), command, REG_RX_PORT, data)
        .map_err(fpga_err)
}

// ------------------------------------------------------------------------------------------------------------------------------
// USB mode

pub fn start_task(cdc_interface: u32) {
    std::thread::Builder::new()
        .name("wavplayer".to_string())
        .stack_size(6 * 1024)
        .spawn(move || {
            let stream = CdcStream::new(cdc_interface);
            if let Err(e) = usb_task(stream) {
                log::error!("WavPack player: {e}");
                status(format!("Error: {e}"));
            }
        })
        .unwrap();
}

fn usb_task(mut stream: CdcStream) -> anyhow::Result<()> {
    let cal = load_player()?;

    let mut buf = vec![0u8; FIFO_SIZE];
    let mut dac_ack: Option<u32> = None;
    let mut rate = String::from("idle");
    let mut last_shown = String::new();
    let mut last_update = Instant::now();
    let mut up_bytes = 0u64;
    let mut rx_overflow = false;
    let mut down_bytes = 0u64;
    // Link measurement, shown once a second (screen and console log): where the copy loop spends its time.
    let mut m_start = Instant::now();
    let (mut m_in, mut m_out, mut m_passes, mut m_idle, mut m_writes, mut m_max) = (0u64, 0u64, 0u32, 0u32, 0u32, 0usize);
    let (mut t_link, mut t_tx, mut t_usb, mut t_fpga) = (Duration::ZERO, Duration::ZERO, Duration::ZERO, Duration::ZERO);
    let mut speed = String::from("measuring...");
    loop {
        let mut busy = false;
        let mut device = Device::lock();

        // One read gives everything this pass needs: DAC request pending, RX free space, TX bytes waiting.
        let t0 = Instant::now();
        let link = device.fpga.read_u32(REG_LINK).map_err(fpga_err)?;
        t_link += t0.elapsed();
        m_passes += 1;

        if let Some(r) = serve_dac(&mut device, link, &mut dac_ack)? {
            rate = r;
        }

        // FPGA -> USB
        let tx_ready = (link & 0x1FFF) as usize;
        if tx_ready > 0 {
            let t0 = Instant::now();
            let count = read_uplink(&mut device, tx_ready, &mut buf)?;
            drop(device);
            let _ = stream.write_all(&buf[..count]);
            let _ = stream.flush();
            up_bytes += count as u64;
            m_out += count as u64;
            busy = true;
            device = Device::lock();
            t_tx += t0.elapsed();
        }

        // USB -> FPGA: as much as the RX FIFO has room for (it only gains room since the LINK read)
        let rx_free = ((link >> 16) & 0x1FFF) as usize;
        if rx_free > 0 {
            let count = rx_free.min(buf.len());
            let mut got = 0;
            let t0 = Instant::now();
            while got < count {
                match stream.try_read(&mut buf[got..count]) {
                    Ok(n) if n > 0 => got += n,
                    _ => break,
                }
            }
            t_usb += t0.elapsed();
            if got > 0 {
                let t0 = Instant::now();
                write_rx(&mut device, &buf[..got])?;
                t_fpga += t0.elapsed();
                down_bytes += got as u64;
                m_in += got as u64;
                m_writes += 1;
                m_max = m_max.max(got);
                busy = true;
            }
        }
        drop(device);
        if !busy {
            m_idle += 1;
        }
        let el = m_start.elapsed();
        if el >= Duration::from_secs(1) {
            let pct = |t: Duration| (t.as_micros() * 100 / el.as_micros().max(1)) as u32;
            speed = format!(
                "PC->GB {} KB/s, GB->PC {} KB/s; {} passes/s ({} idle), {} B per write (max {})\ntime: link reg {}%, uplink {}%, USB read {}%, FPGA write {}%",
                m_in * 1000 / 1024 / el.as_millis().max(1) as u64,
                m_out * 1000 / 1024 / el.as_millis().max(1) as u64,
                m_passes, m_idle,
                if m_writes > 0 { m_in / m_writes as u64 } else { 0 },
                m_max,
                pct(t_link), pct(t_tx), pct(t_usb), pct(t_fpga)
            );
            log::info!("WavPack link: {}", speed.replace('\n', "; "));
            m_start = Instant::now();
            (m_in, m_out, m_passes, m_idle, m_writes, m_max) = (0, 0, 0, 0, 0, 0);
            (t_link, t_tx, t_usb, t_fpga) = (Duration::ZERO, Duration::ZERO, Duration::ZERO, Duration::ZERO);
        }

        if !rx_overflow && last_update.elapsed() > Duration::from_millis(500) {
            rx_overflow = Device::lock().fpga.read_u32(REG_STATUS).map_err(fpga_err)? & (1 << 16) != 0;
        }
        let text = format!(
            "Rate: {rate}\n{cal}\nFrom PC: {} KB, to PC: {} KB\n{speed}{}",
            down_bytes / 1024,
            up_bytes / 1024,
            if rx_overflow { "\nRX FIFO OVERFLOW (bytes lost)" } else { "" }
        );
        if text != last_shown && last_update.elapsed() > Duration::from_millis(500) {
            status(text.clone());
            last_shown = text;
            last_update = Instant::now();
        }
        if !busy {
            // TODO: wake on USB receive instead of polling
            std::thread::sleep(Duration::from_millis(1));
        }
    }
}

// ------------------------------------------------------------------------------------------------------------------------------
// The C player engine (common/c/m5_player.h, wvs.h). Declared by hand (no bindgen): the structures must match the C headers.

#[repr(C)]
struct WvsOpts {
    datamax: c_int,
    seed: c_ulong,
    fixed: c_int,
    chunk: c_int,
    dsd_rate: u32,
    dsd_native: c_int,
    silence: c_int,
    trim_start_s: f64,
    trim_len_s: f64,
    wvc: c_int,
}

#[repr(C)]
struct M5pStatus {
    state: c_int,
    paused: c_int,
    rate: c_long,
    bits: c_int,
    channels: c_int,
    is_dsd: c_int,
    dsd_mult_log2: c_int,
    hybrid: c_int,
    lossless: c_int,
    total_frames: u32,
    played_frames: u32,
    underruns: u32,
    blocks_done: u32,
    blocks_bad: u32,
    caps: u32,
    track: c_int,
    segment_files: c_int,
    msg: [c_char; 256],
}

const M5P_IDLE: c_int = 0;
const M5P_STARTING: c_int = 1;
const M5P_PLAYING: c_int = 2;
const M5P_DONE: c_int = 3;
const M5P_ERROR: c_int = 4;

extern "C" {
    fn wvs_default_opts(o: *mut WvsOpts);
    fn m5p_start(path: *const c_char, o: *const WvsOpts, now_ms: u32) -> c_int;
    fn m5p_rx(b: *const u8, n: c_int, now_ms: u32);
    fn m5p_tx(out: *mut u8, room: c_int, now_ms: u32) -> c_int;
    fn m5p_pause(on: c_int);
    fn m5p_stop();
    fn m5p_get(s: *mut M5pStatus);
    fn m5p_set_next(path: *const c_char);
    fn wvs_set_clock(clock_us: Option<unsafe extern "C" fn() -> u64>);
    fn wvs_io_stats(us: *mut u64, bytes: *mut u64, reads: *mut u32);
    fn wvs_reserve() -> c_int;
    fn wvs_cache_sizes(wv: c_long, wvc: c_long, peek: c_long) -> c_int;
    // memory diagnostics (components/wavplayer/heapwatch.c; stubs unless built with build_firmware.sh --diag)
    fn heapwatch_on(on: c_int) -> c_int;
    fn heapwatch_start();
    fn heapwatch_least() -> u32;
    fn heapwatch_rec(i: c_int, buf: *mut c_char, len: c_int) -> c_int;
    fn heapwatch_tasks(buf: *mut c_char, len: c_int) -> c_int;
    fn heapwatch_regions(buf: *mut c_char, len: c_int) -> c_int;
    // the album cover decoder (components/wavplayer/cover.c)
    fn cover_decode(
        path: *const c_char,
        offset: u32,
        length: u32,
        row: Option<unsafe extern "C" fn(*mut std::ffi::c_void, c_int, *const u16, c_int) -> c_int>,
        ctx: *mut std::ffi::c_void,
        tick: Option<unsafe extern "C" fn()>,
    ) -> c_int;
}

/// Where the cover on show came from: the note picture, or a JPEG (a file, or the image bytes inside one: offset, length;
/// length 0 = to the end of the file)
#[derive(Clone, PartialEq, Debug)]
enum CoverSrc {
    Placeholder,
    Jpeg(PathBuf, u64, u32),
}

/// The cover's rows into the core's COVER window as cover_decode finishes them (RGB555, 16-bit writes, row y at 240 x y)
unsafe extern "C" fn cover_row(_ctx: *mut std::ffi::c_void, y: c_int, px: *const u16, n: c_int) -> c_int {
    let bytes = std::slice::from_raw_parts(px as *const u8, n as usize * 2);
    let command = fpga::SpiCommand::new(fpga::FpgaSpiWordSize::Bits16);
    let addr = REG_COVER + (y as u32) * (COVER as u32) * 2;
    match Device::lock().fpga.spi_write(Some(MAX_CLOCK), command, addr, bytes) {
        Ok(()) => 0,
        Err(_) => 1,
    }
}

unsafe extern "C" fn cover_tick() {
    feed_tick();
}

/// The folder's cover image, if it has one (FAT matches names in any case): looked up once per folder
fn folder_cover(dir: &Path) -> Option<PathBuf> {
    for n in ["cover.jpg", "folder.jpg", "front.jpg", "cover.jpeg", "folder.jpeg", "front.jpeg"] {
        feed_tick(); // each lookup is a stat: it reads the folder (see scan_dir)
        let p = dir.join(n);
        if std::fs::metadata(&p).map(|m| m.is_file()).unwrap_or(false) {
            return Some(p);
        }
    }
    None
}

/// Show a cover: hidden while it is written. A JPEG that cannot be decoded (progressive, PNG, damaged ...) is followed by
/// `fallback` (the folder's image, after an embedded cover), then the note picture. The music keeps playing meanwhile
/// (cover_decode calls feed_tick).
fn show_cover(src: &CoverSrc, fallback: Option<&CoverSrc>) {
    if !COVER_HW.load(std::sync::atomic::Ordering::Relaxed) {
        return;
    }
    let t0 = Instant::now();
    let ok = match src {
        CoverSrc::Placeholder => false,
        CoverSrc::Jpeg(path, off, len) => {
            let _ = Device::lock().fpga.write_u32(REG_COVER_CTRL, 0);
            let cpath = CString::new(path.to_string_lossy().as_bytes()).unwrap_or_default();
            let off32 = (*off).min(u32::MAX as u64) as u32;
            let rc = unsafe { cover_decode(cpath.as_ptr(), off32, *len, Some(cover_row), std::ptr::null_mut(), Some(cover_tick)) };
            log::info!("WavPack SD: cover {} at {off} ({len} bytes): {rc} in {} ms", path.display(), t0.elapsed().as_millis());
            if rc == 0 {
                let _ = Device::lock().fpga.write_u32(REG_COVER_CTRL, 1);
            }
            rc == 0
        }
    };
    if !ok {
        if let Some(f) = fallback {
            return show_cover(f, None);
        }
        if let Err(e) = cover_placeholder(&mut Device::lock()) {
            log::error!("WavPack SD: cover placeholder: {e}");
        }
    }
}

/// a heapwatch text into a String (the C side formats into a buffer)
fn hw_text(f: impl FnOnce(*mut c_char, c_int) -> c_int) -> Option<String> {
    let mut b = [0u8; 640];
    let n = f(b.as_mut_ptr() as *mut c_char, b.len() as c_int);
    if n < 0 {
        return None;
    }
    Some(String::from_utf8_lossy(&b[..(n as usize).min(b.len())]).into_owned())
}

/// The engine's clock for its file read accounting
unsafe extern "C" fn clock_us() -> u64 {
    esp_idf_svc::sys::esp_timer_get_time() as u64
}

/// The least free stack this thread has had (FreeRTOS high-water mark, bytes)
fn stack_free() -> u32 {
    unsafe { esp_idf_svc::sys::uxTaskGetStackHighWaterMark(std::ptr::null_mut()) as u32 }
}

/// Diagnostic: the screen's renderer runs out of heap opening a large folder, and the crash log does not say why.
/// For a few seconds after each browser command, heap samples (free, largest block, least free since boot) go to
/// /sdcard/wavplayer/memlog.txt every 50 ms, each line synced to the card so that it survives the crash. Only when that file
/// already exists (create an empty one to turn the log on): the syncs are card writes, unwelcome while a DSD256 file plays.
struct MemLog {
    f: Option<std::fs::File>,
    t0: Instant,
    until: Instant,
    next: Instant,
    /// heapwatch.c is built in (build_firmware.sh --diag): every allocation is seen
    hw: bool,
    /// the next task stack / heap region lines (every 20 s)
    next_sys: Instant,
}

impl MemLog {
    fn new() -> Self {
        // only if the file is there: ESP-IDF's FAT driver opens with O_APPEND as "open always" (FatFS FA_OPEN_ALWAYS), so
        // an append-only open creates a missing file, and the log was on in every session (deleted, back)
        let path = format!("{SD_ROOT}/wavplayer/memlog.txt");
        let f = if Path::new(&path).is_file() { std::fs::OpenOptions::new().append(true).open(&path).ok() } else { None };
        let now = Instant::now();
        memwatch::ON.store(f.is_some(), std::sync::atomic::Ordering::Relaxed);
        let hw = f.is_some() && unsafe { heapwatch_on(1) } != 0;
        memwatch::SAMPLE.store(!hw, std::sync::atomic::Ordering::Relaxed);
        let mut m = MemLog { f, t0: now, until: now, next: now, hw, next_sys: now };
        m.line(if hw { "--- player started (heapwatch built in)" } else { "--- player started" });
        m.system();
        if hw {
            unsafe { heapwatch_start() };
        }
        m
    }
    /// the log is on (memlog.txt exists): the heap figures are shown on the screen too
    fn on(&self) -> bool {
        self.f.is_some()
    }
    fn line(&mut self, what: &str) {
        let Some(f) = self.f.as_mut() else { return };
        let (free, largest, least) = unsafe {
            use esp_idf_svc::sys;
            (
                sys::heap_caps_get_free_size(sys::MALLOC_CAP_8BIT),
                sys::heap_caps_get_largest_free_block(sys::MALLOC_CAP_8BIT),
                sys::heap_caps_get_minimum_free_size(sys::MALLOC_CAP_8BIT),
            )
        };
        use std::io::Write;
        // window: since the last event (memwatch: least free after any allocation, the Rust peak above the window's start, the
        // largest allocation, the largest growing reallocation, allocations)
        let _ = writeln!(
            f,
            "{:7} free {:6} largest {:6} least {:6} [{}{}] {what}",
            self.t0.elapsed().as_millis(),
            free,
            largest,
            least,
            if self.hw { format!("hw least {} ", unsafe { heapwatch_least() }) } else { String::new() },
            memwatch::read()
        );
        let _ = f.sync_all();
    }
    /// an event, and samples for the next 4 seconds
    /// raw lines (no figures in front)
    fn raw(&mut self, text: &str) {
        let Some(f) = self.f.as_mut() else { return };
        use std::io::Write;
        let _ = writeln!(f, "{text}");
        let _ = f.sync_all();
    }
    /// heapwatch: the window since the last event (its least, and what took it there; the allocations of 1 KB or more)
    fn window(&mut self) {
        if !self.hw {
            return;
        }
        let mut lines = Vec::new();
        for i in -1..64 {
            match hw_text(|b, n| unsafe { heapwatch_rec(i, b, n) }) {
                Some(t) => lines.push(t),
                None => break,
            }
        }
        self.raw(&lines.join("\n"));
    }
    /// every task's least free stack, and the heap by capability
    fn system(&mut self) {
        if self.f.is_none() {
            return;
        }
        let t = hw_text(|b, n| unsafe { heapwatch_tasks(b, n) }).unwrap_or_default();
        let r = hw_text(|b, n| unsafe { heapwatch_regions(b, n) }).unwrap_or_default();
        self.raw(&format!("{t}\n{r}"));
        self.next_sys = Instant::now() + Duration::from_secs(20);
    }
    fn event(&mut self, what: &str) {
        self.window();
        self.line(what);
        memwatch::start();
        if self.hw {
            unsafe { heapwatch_start() };
        }
        self.until = Instant::now() + Duration::from_secs(4);
    }
    fn tick(&mut self) {
        let now = Instant::now();
        if self.f.is_some() && now >= self.next_sys {
            self.system();
        }
        if now < self.until && now >= self.next {
            self.next = now + Duration::from_millis(50);
            self.line(".");
        }
    }
}

/// Diagnostic: what the screen's memory goes on. Every Rust allocation (the UI's renderer is Rust: Slint) goes
/// through this wrapper of the system allocator. It always keeps a byte count (one atomic add). While memlog.txt is on (`ON`),
/// it also keeps, per measurement window (`start` .. `read`): the least free heap seen right after an allocation (and, for a
/// reallocation that moved, while both blocks were held), the peak of the Rust bytes above the window's start, the largest
/// single allocation, the largest growing reallocation (old -> new size: Slint's per-glyph vector doubling shows here), and
/// the number of allocations. Not in the release path: with ON false the cost is one atomic add per allocation and free.
pub mod memwatch {
    use std::alloc::{GlobalAlloc, Layout, System};
    use std::sync::atomic::{AtomicBool, AtomicIsize, AtomicUsize, Ordering::Relaxed};

    pub static ON: AtomicBool = AtomicBool::new(false);
    /// sample the free heap after each Rust allocation (off when heapwatch.c is built in: it sees every allocation, exactly)
    pub static SAMPLE: AtomicBool = AtomicBool::new(true);
    static CUR: AtomicIsize = AtomicIsize::new(0); // Rust bytes held (since boot; only differences are meaningful)
    static BASE: AtomicIsize = AtomicIsize::new(0);
    static PEAK: AtomicIsize = AtomicIsize::new(0);
    static BIG: AtomicUsize = AtomicUsize::new(0);
    static GROW_OLD: AtomicUsize = AtomicUsize::new(0);
    static GROW_NEW: AtomicUsize = AtomicUsize::new(0);
    static HEAP_MIN: AtomicUsize = AtomicUsize::new(usize::MAX);
    static N: AtomicUsize = AtomicUsize::new(0);

    pub struct Watch;

    fn heap_free() -> usize {
        unsafe { esp_idf_svc::sys::heap_caps_get_free_size(esp_idf_svc::sys::MALLOC_CAP_8BIT) as usize }
    }

    // max / min by compare-exchange: the Xtensa LLVM backend fails on atomic fetch_max / fetch_min ("Undefined temporary
    // symbol", board build)
    fn raise(a: &AtomicUsize, v: usize) {
        let mut old = a.load(Relaxed);
        while v > old {
            match a.compare_exchange_weak(old, v, Relaxed, Relaxed) {
                Ok(_) => break,
                Err(x) => old = x,
            }
        }
    }
    fn lower(a: &AtomicUsize, v: usize) {
        let mut old = a.load(Relaxed);
        while v < old {
            match a.compare_exchange_weak(old, v, Relaxed, Relaxed) {
                Ok(_) => break,
                Err(x) => old = x,
            }
        }
    }

    fn note(size: usize, moved_from: usize) {
        let cur = CUR.load(Relaxed);
        let mut old = PEAK.load(Relaxed);
        while cur > old {
            match PEAK.compare_exchange_weak(old, cur, Relaxed, Relaxed) {
                Ok(_) => break,
                Err(x) => old = x,
            }
        }
        raise(&BIG, size);
        N.fetch_add(1, Relaxed);
        // after a moving reallocation the old block is already free again: it was held together with the new one
        if SAMPLE.load(Relaxed) {
            lower(&HEAP_MIN, heap_free().saturating_sub(moved_from));
        }
    }

    unsafe impl GlobalAlloc for Watch {
        unsafe fn alloc(&self, l: Layout) -> *mut u8 {
            let p = System.alloc(l);
            if !p.is_null() {
                CUR.fetch_add(l.size() as isize, Relaxed);
                if ON.load(Relaxed) {
                    note(l.size(), 0);
                }
            }
            p
        }
        unsafe fn alloc_zeroed(&self, l: Layout) -> *mut u8 {
            let p = System.alloc_zeroed(l);
            if !p.is_null() {
                CUR.fetch_add(l.size() as isize, Relaxed);
                if ON.load(Relaxed) {
                    note(l.size(), 0);
                }
            }
            p
        }
        unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
            System.dealloc(p, l);
            CUR.fetch_sub(l.size() as isize, Relaxed);
        }
        unsafe fn realloc(&self, p: *mut u8, l: Layout, new: usize) -> *mut u8 {
            let q = System.realloc(p, l, new);
            if !q.is_null() {
                CUR.fetch_add(new as isize - l.size() as isize, Relaxed);
                if ON.load(Relaxed) && new > l.size() {
                    if new > GROW_NEW.load(Relaxed) {
                        GROW_NEW.store(new, Relaxed);
                        GROW_OLD.store(l.size(), Relaxed);
                    }
                    note(new, if q != p { l.size() } else { 0 });
                }
            }
            q
        }
    }

    #[global_allocator]
    static A: Watch = Watch;

    /// a new measurement window from now
    pub fn start() {
        let cur = CUR.load(Relaxed);
        BASE.store(cur, Relaxed);
        PEAK.store(cur, Relaxed);
        BIG.store(0, Relaxed);
        GROW_OLD.store(0, Relaxed);
        GROW_NEW.store(0, Relaxed);
        N.store(0, Relaxed);
        HEAP_MIN.store(heap_free(), Relaxed);
    }

    /// the window so far: "least L rust +P big B grow O->N allocs K"
    pub fn read() -> String {
        format!(
            "least {} rust +{} big {} grow {}->{} allocs {}",
            HEAP_MIN.load(Relaxed),
            PEAK.load(Relaxed) - BASE.load(Relaxed),
            BIG.load(Relaxed),
            GROW_OLD.load(Relaxed),
            GROW_NEW.load(Relaxed),
            N.load(Relaxed)
        )
    }

    pub fn least() -> usize {
        HEAP_MIN.load(Relaxed)
    }
}

/// List names on the screen: LIST_NAME_CHARS, unless the memory test sets another length (MEMTEST_CHARS non-zero).
static MEMTEST_CHARS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
pub fn list_name_chars() -> usize {
    match MEMTEST_CHARS.load(std::sync::atomic::Ordering::Relaxed) {
        0 => LIST_NAME_CHARS,
        n => n,
    }
}

/// Diagnostic: opening a folder named _memtest while memlog.txt is on runs this instead. It shows made-up screens
/// one after another and logs, for each, the screen's memory cost: rows of the list (0-20) x name length (8-40 characters,
/// letters only) x status lines (1-4, 40 characters each). Each step starts from an empty list and a one-word status, waits for
/// the redraw, then measures the change and its redraw (memwatch window). About 2 minutes; the music, if any, is fed meanwhile.
fn memtest(ml: &mut MemLog) {
    use std::sync::atomic::Ordering::Relaxed;
    let settle = |ms: u64| {
        let t = Instant::now();
        while t.elapsed() < Duration::from_millis(ms) {
            feed_tick();
            std::thread::sleep(Duration::from_millis(5));
        }
    };
    let letters = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789";
    let name = |i: usize, n: usize| -> String { letters.chars().cycle().skip(i % 26).take(n).collect() };
    ml.line("--- memtest: rows, chars, status lines: free before, then the window of the change and its redraw");
    for lines in [1usize, 2, 4] {
        for rows in [0usize, 2, 4, 6, 8, 10, 12, 15, 20] {
            for chars in [8usize, 16, 24, 32, 40] {
                if rows == 0 && chars > 8 {
                    continue;
                }
                MEMTEST_CHARS.store(chars, Relaxed);
                // a known start: an empty list, a one-word status
                ui::send(ui::Message::WavPlayerList { path: "SD card: /_memtest".into(), entries: Arc::new(Vec::new()), selected: 0 });
                status("memtest".into());
                settle(300);
                let before = unsafe { esp_idf_svc::sys::heap_caps_get_free_size(esp_idf_svc::sys::MALLOC_CAP_8BIT) };
                memwatch::start();
                if ml.hw {
                    unsafe { heapwatch_start() };
                }
                let entries: Vec<(String, bool)> = (0..rows).map(|i| (name(i, chars), false)).collect();
                ui::send(ui::Message::WavPlayerList { path: "SD card: /_memtest".into(), entries: Arc::new(entries), selected: 0 });
                let st: Vec<String> = (0..lines).map(|k| name(k, 40)).collect();
                status(st.join("\n"));
                settle(500);
                let least = if ml.hw { (unsafe { heapwatch_least() }) as usize } else { memwatch::least() };
                ml.line(&format!(
                    "memtest rows {rows:2} chars {chars:2} lines {lines}: before {before} cost {} {}",
                    before as usize - least.min(before as usize),
                    memwatch::read()
                ));
                if ml.hw {
                    // what took it to its least
                    if let Some(t) = hw_text(|b, n| unsafe { heapwatch_rec(-1, b, n) }) {
                        ml.raw(&t);
                    }
                }
            }
        }
    }
    MEMTEST_CHARS.store(0, Relaxed);
    ml.line("--- memtest end");
    ml.system();
}

/// Free heap (and its largest block) and the player's least free stack, for the screen
fn memory_text() -> String {
    let (free, largest) = unsafe {
        use esp_idf_svc::sys;
        (
            sys::heap_caps_get_free_size(sys::MALLOC_CAP_8BIT) as u32,
            sys::heap_caps_get_largest_free_block(sys::MALLOC_CAP_8BIT) as u32,
        )
    };
    format!("heap {}K/{}K stack {}K", free / 1024, largest / 1024, stack_free() / 1024)
}

/// List names on the screen are cut to this many characters (ui/mod.rs). The screen's glyphs are what the renderer's memory
/// goes on (see short_text): the rows on screen count, not the folder's length (the list only draws what is visible).
/// About 54 KB of heap stays free while browsing, and each redraw of the list takes a transient ~95 bytes per glyph on screen
/// (the renderer's per-glyph vectors and their doubling). With the page at PAGE 8 (10 rows with the paging entries), 24
/// characters give 240 list glyphs, which leaves room for the status text and the tags' line while DSD256 plays; the heap
/// figures stay off the screen unless memlog.txt is on.
pub const LIST_NAME_CHARS: usize = 24;

/// At most `max` characters (char boundaries kept), with "..." when cut. Text on the screen is costly: the UI's software
/// renderer keeps one record per glyph in a vector that grows by doubling, and with the heap in pieces (no PSRAM) a screen
/// with many long names can run it out of memory.
pub fn short_text(t: &str, max: usize) -> std::borrow::Cow<'_, str> {
    if t.chars().count() <= max {
        return std::borrow::Cow::Borrowed(t);
    }
    let cut: String = t.chars().take(max.saturating_sub(3)).collect();
    std::borrow::Cow::Owned(cut + "...")
}

/// The SD player's status text always has this many lines (one more while memlog.txt is on: the heap figures), and the
/// screen shows it without wrapping (long lines are cut with "..."; the patch's tools.slint). Measured (memtest): the
/// renderer's cost goes in steps of glyphs redrawn at once (up to 128 / 256 / 512), and a status text that changed its number
/// of lines would move the list, so the whole screen (list and status, ~350 glyphs) would be redrawn together: the 257-512
/// step, ~45 KB. With a fixed height, a page change redraws the list (~220 glyphs) and a status update the status (~120-160): each
/// within 256, ~15 KB less at the worst moment.
const STATUS_LINES: usize = 4;
/// ... and each line at most this many characters (cut with "..." here: the screen clips, it does not elide). The longest
/// usual line, "0:00 / 0:00   24-bit stereo, hybrid + .wvc, lossless, out 192.0 kHz", is 66.
const STATUS_LINE_CHARS: usize = 66;

/// `text` as exactly `n` lines: extra lines joined onto the last one ("; "), missing ones added as a single space (an empty
/// last line may take no height)
fn fixed_lines(text: &str, n: usize) -> String {
    let mut v: Vec<&str> = text.split('\n').collect();
    let mut last = String::new();
    if v.len() > n {
        last = v[n - 1..].join("; ");
        v.truncate(n - 1);
    }
    let mut out: Vec<String> = v.iter().map(|l| if l.is_empty() { " ".to_string() } else { l.to_string() }).collect();
    if !last.is_empty() {
        out.push(last);
    }
    for l in out.iter_mut() {
        if l.chars().count() > STATUS_LINE_CHARS {
            *l = short_text(l, STATUS_LINE_CHARS).into_owned();
        }
    }
    while out.len() < n {
        out.push(" ".to_string());
    }
    out.join("\n")
}

fn now_ms() -> u32 {
    (unsafe { esp_idf_svc::sys::esp_timer_get_time() } / 1000) as u32
}

fn engine_status() -> M5pStatus {
    let mut s = std::mem::MaybeUninit::<M5pStatus>::zeroed();
    unsafe {
        m5p_get(s.as_mut_ptr());
        s.assume_init()
    }
}

// ------------------------------------------------------------------------------------------------------------------------------
// SD card mode

/// What the SD card screen asks the player task to do.
pub enum Command {
    /// A (list entry `index`): open a folder, or play the folder's files from this one on
    Open(usize),
    /// B: the parent folder
    Up,
    /// Start: pause / resume
    PauseResume,
    /// Select: stop (and forget the queue)
    Stop,
    /// Right: the next file in the queue
    Next,
    /// Left: back to the start of the file (or the previous file in its first 3 seconds)
    Prev,
}

static COMMANDS: Mutex<Option<mpsc::Sender<Command>>> = Mutex::new(None);

/// Send a command to the SD card player task (ignored when it is not running).
pub fn command(c: Command) {
    if let Some(tx) = COMMANDS.lock().unwrap().as_ref() {
        let _ = tx.send(c);
    }
}

pub fn start_sd_task() {
    let (tx, rx) = mpsc::channel();
    *COMMANDS.lock().unwrap() = Some(tx);
    // The player gets the second CPU core to itself, above the background threads: on the board (DSD256) a third of the loop's
    // time went nowhere it measured, most likely the UI thread (priority 10) taking the same core to redraw. ESP-IDF applies the
    // calling thread's pthread configuration to the next thread it creates; the default is restored after.
    unsafe {
        use esp_idf_svc::sys;
        let mut cfg = sys::esp_pthread_get_default_config();
        cfg.pin_to_core = 1 as _;
        cfg.prio = 8 as _;
        sys::esp_pthread_set_cfg(&cfg);
    }
    std::thread::Builder::new()
        .name("wavplayer-sd".to_string())
        // the C engine's frame buffers are static; this is for its call chain (a frame on the stack in places) and the Rust side
        // 16 KB: the stack comes from the same heap as the UI's renderer (no PSRAM), and running that heap out crashes the
        // firmware. About 5 KB is used at the ready screen; the least free stack is shown on the screen.
        .stack_size(16 * 1024)
        .spawn(move || {
            if let Err(e) = sd_task(rx) {
                log::error!("WavPack player (SD card): {e}");
                status(format!("Error: {e}"));
            }
        })
        .unwrap();
    unsafe {
        use esp_idf_svc::sys;
        let cfg = sys::esp_pthread_get_default_config();
        sys::esp_pthread_set_cfg(&cfg);
    }
}

/// A folder listing: (name, is a folder), one copy shared by the player task and the screen's list model (holding
/// a large folder's names several times over would take the heap the UI's renderer needs; the Game Bub has no PSRAM).
pub type Listing = Arc<Vec<(String, bool)>>;

/// Entries per page of a folder. A folder is shown a page at a time, with "previous" / "next" entries to move between pages:
/// drawing a whole large folder of long names would run the heap out, and the read cache is not to be cut for it. Only the
/// page's names are held, never the whole folder's. The renderer prepares every row of the list, not only those on screen,
/// and its per-glyph vector must stay under 512 entries (the step to 1,024 needs a ~28 KB block); 8 rows of 24 characters
/// keep the least free heap well clear while DSD256 plays.
const PAGE: usize = 8;
/// The play queue's window: the names of this many of the folder's files are held (see Queue). The engine joins up to 8 files
/// ahead of the one playing (gapless), and the one playing is shown: a move forward keeps QUEUE_BEHIND before the new file.
const QUEUE_WINDOW: usize = 24;
const QUEUE_BEHIND: usize = 12;

fn prev_text() -> String {
    format!("<< Previous {PAGE}")
}
fn next_text() -> String {
    format!("Next {PAGE} >>")
}

fn is_wv(name: &str) -> bool {
    name.len() > 3 && name[name.len() - 3..].eq_ignore_ascii_case(".wv")
}

/// names compared ignoring ASCII case, without allocating (sorting a large folder with to_lowercase() churned the heap), and
/// with runs of digits compared as numbers ("2 Intro" before "10 Outro"). From the left, the first
/// difference decides, as before: a number only counts where both names have one at the same place after the same text, so
/// a number later in a name never moves it past a name that differs earlier. Digits against a letter: digits first, as
/// before. Equal numbers ("2", "02") go on to the rest; entry_order's last step (the exact bytes) settles full ties. No
/// parsing, so any length of number works.
fn cmp_names(a: &str, b: &str) -> std::cmp::Ordering {
    use std::cmp::Ordering::Equal;
    let (a, b) = (a.as_bytes(), b.as_bytes());
    let (mut i, mut j) = (0, 0);
    while i < a.len() && j < b.len() {
        if a[i].is_ascii_digit() && b[j].is_ascii_digit() {
            // the two numbers: without leading zeros, the longer is larger; same length, the first different digit
            let (mut ie, mut je) = (i, j);
            while ie < a.len() && a[ie].is_ascii_digit() {
                ie += 1;
            }
            while je < b.len() && b[je].is_ascii_digit() {
                je += 1;
            }
            let (mut is, mut js) = (i, j);
            while is + 1 < ie && a[is] == b'0' {
                is += 1;
            }
            while js + 1 < je && b[js] == b'0' {
                js += 1;
            }
            let o = (ie - is).cmp(&(je - js)).then_with(|| a[is..ie].cmp(&b[js..je]));
            if o != Equal {
                return o;
            }
            (i, j) = (ie, je);
        } else {
            let o = a[i].to_ascii_lowercase().cmp(&b[j].to_ascii_lowercase());
            if o != Equal {
                return o;
            }
            i += 1;
            j += 1;
        }
    }
    (a.len() - i).cmp(&(b.len() - j))
}

/// The browser's order: folders first, then by name ignoring case (then exactly, so that the order is total)
fn entry_order(a: (&str, bool), b: (&str, bool)) -> std::cmp::Ordering {
    b.1.cmp(&a.1).then_with(|| cmp_names(a.0, b.0)).then_with(|| a.0.cmp(b.0))
}

/// Where a folder scan starts, in the browser's order
#[derive(Clone, Copy)]
enum ScanFrom<'a> {
    /// the first entries
    Start,
    /// the entries after this one (with it, when the flag is set)
    After(&'a str, bool, bool),
    /// the entries just before this one
    Before(&'a str, bool),
}

/// One pass over a folder: `n` consecutive entries of it in the browser's order, without holding the rest
struct Scan {
    items: Vec<(String, bool)>,
    /// entries ordered before items[0]
    before: usize,
    /// all the folder's entries (folders and .wv files; .wv files only for a files-only scan)
    total: usize,
    note: String,
}

/// Each pass reads the whole folder once and keeps the `n` entries nearest the starting point (an insertion into a sorted list
/// of at most n), so a page costs one read of the folder whatever its size. `files_only`: the .wv files only, by name (no
/// metadata per entry: this runs during play, to find the queue's next files; a folder named *.wv would fail to play).
fn scan_dir(dir: &Path, files_only: bool, from: ScanFrom, n: usize) -> Scan {
    let mut sc = Scan { items: Vec::with_capacity(n + 1), before: 0, total: 0, note: String::new() };
    let (mut seen, mut unknown) = (0usize, 0usize);
    let mut lower = 0usize; // Before: entries ordered before the starting entry
    // the firmware's own file browser reads folders with a trailing slash ("/sdcard/"), and the file kind with metadata()
    match std::fs::read_dir(dir.join("")) {
        Ok(rd) => {
            for e in rd {
                feed_tick(); // a long folder pass (310 entries: ~330 ms on the board) must not stop the music
                let e = match e {
                    Ok(e) => e,
                    Err(_) => {
                        unknown += 1;
                        continue;
                    }
                };
                seen += 1;
                let os = e.file_name();
                let name = os.to_string_lossy();
                if name.starts_with('.') {
                    continue;
                }
                // A name ending in .wv is taken as a file without asking the card: metadata() (a stat) searches the folder
                // for the name each time (seconds for a page of a large folder), so only the
                // other names (folders, mostly) are looked up. (A folder named *.wv would be listed as a file; playing it fails.)
                // (file_type() is not used: on the Game Bub it says "not a folder" for folders. The firmware's own browser uses
                // metadata() too.)
                let is_dir = if files_only || is_wv(&name) {
                    false
                } else {
                    match e.metadata() {
                        Ok(m) => m.is_dir(),
                        Err(_) => match e.file_type() {
                            Ok(t) => t.is_dir(),
                            Err(_) => {
                                unknown += 1;
                                false
                            }
                        },
                    }
                };
                if !(is_dir || is_wv(&name)) {
                    continue;
                }
                sc.total += 1;
                let me = (name.as_ref(), is_dir);
                let take = match from {
                    ScanFrom::Start => true,
                    ScanFrom::After(k, kd, incl) => {
                        let o = entry_order(me, (k, kd));
                        if o == std::cmp::Ordering::Greater || (incl && o == std::cmp::Ordering::Equal) {
                            true
                        } else {
                            sc.before += 1;
                            false
                        }
                    }
                    ScanFrom::Before(k, kd) => {
                        if entry_order(me, (k, kd)) == std::cmp::Ordering::Less {
                            lower += 1;
                            true
                        } else {
                            false
                        }
                    }
                };
                if !take {
                    continue;
                }
                let pos = sc.items.partition_point(|x| entry_order((&x.0, x.1), me) == std::cmp::Ordering::Less);
                match from {
                    // keep the n last of the entries before the starting one
                    ScanFrom::Before(..) => {
                        if sc.items.len() < n || pos > 0 {
                            sc.items.insert(pos, (name.into_owned(), is_dir));
                            if sc.items.len() > n {
                                sc.items.remove(0);
                            }
                        }
                    }
                    // keep the n first
                    _ => {
                        if pos < n {
                            sc.items.insert(pos, (name.into_owned(), is_dir));
                            sc.items.truncate(n);
                        }
                    }
                }
            }
            if sc.total == 0 {
                sc.note = format!("No folders or .wv files here ({seen} other entries, {unknown} unreadable)");
            }
        }
        Err(e) => sc.note = format!("Cannot read {}: {e}", dir.display()),
    }
    if let ScanFrom::Before(..) = from {
        sc.before = lower - sc.items.len();
    }
    sc.items.shrink_to_fit();
    sc
}

/// The page of a folder on the screen: its entries, with a "previous" entry first and a "next" entry last where there are more
struct Page {
    dir: PathBuf,
    entries: Listing,
    /// the folder's entries before this page's first
    before: usize,
    total: usize,
    has_prev: bool,
    has_next: bool,
    note: String,
}

enum Pick {
    Prev,
    Next,
    Entry(String, bool),
}

impl Page {
    fn load(dir: &Path, from: ScanFrom) -> Page {
        let mut sc = scan_dir(dir, false, from, PAGE);
        // a page that would start within the first PAGE entries starts at the top instead (the first page is always 1-PAGE)
        if sc.before > 0 && sc.before < PAGE && !matches!(from, ScanFrom::Start) {
            sc = scan_dir(dir, false, ScanFrom::Start, PAGE);
        }
        let has_prev = sc.before > 0;
        let has_next = sc.before + sc.items.len() < sc.total;
        let mut v = sc.items;
        if has_prev {
            v.insert(0, (prev_text(), false));
        }
        if has_next {
            v.push((next_text(), false));
        }
        log::info!(
            "WavPack player: {}: entries {}-{} of {} {}",
            dir.display(),
            sc.before + 1,
            sc.before + v.len(),
            sc.total,
            sc.note
        );
        Page {
            dir: dir.to_path_buf(),
            entries: Arc::new(v),
            before: sc.before,
            total: sc.total,
            has_prev,
            has_next,
            note: sc.note,
        }
    }
    /// the folder's entries shown (not the previous / next entries)
    fn real(&self) -> &[(String, bool)] {
        let e = &self.entries[..];
        let e = if self.has_prev { &e[1..] } else { e };
        if self.has_next { &e[..e.len() - 1] } else { e }
    }
    fn pick(&self, i: usize) -> Option<Pick> {
        if self.has_prev && i == 0 {
            return Some(Pick::Prev);
        }
        if self.has_next && i + 1 == self.entries.len() {
            return Some(Pick::Next);
        }
        self.entries.get(i).map(|e| Pick::Entry(e.0.clone(), e.1))
    }
    /// the list position of a real entry
    fn row_of(&self, k: usize) -> usize {
        k + self.has_prev as usize
    }
    fn range_text(&self) -> String {
        if self.has_prev || self.has_next {
            format!(" ({}-{} of {})", self.before + 1, self.before + self.real().len(), self.total)
        } else {
            String::new()
        }
    }
    fn send(&self, selected: usize) {
        // the path line: "SD card: /" at the top, else the folder and its parent only ("/wv/many", ".../Artist/Album"):
        // every character of it is redrawn on a page change (the renderer's cost goes with the characters redrawn)
        let shown = match self.dir.strip_prefix(SD_ROOT) {
            Ok(p) if p.as_os_str().is_empty() => format!("SD card: /{}", self.range_text()),
            Ok(p) => {
                let parts: Vec<String> = p.iter().map(|c| c.to_string_lossy().into_owned()).collect();
                let tail = if parts.len() > 2 { format!(".../{}", parts[parts.len() - 2..].join("/")) } else { format!("/{}", parts.join("/")) };
                format!("{}{}", short_text(&tail, 40), self.range_text())
            }
            Err(_) => self.dir.display().to_string(),
        };
        ui::send(ui::Message::WavPlayerList { path: shown, entries: self.entries.clone(), selected });
    }
}

/// The files being played: all the .wv files of the folder they were chosen in, in the browser's order, across its pages. Only a
/// window of their names is held; reaching outside it reads the folder again (a files-only pass, at most every dozen files).
struct Queue {
    dir: PathBuf,
    total: usize,
    /// the folder's file number of win[0]
    base: usize,
    win: Vec<String>,
}

impl Queue {
    fn empty() -> Self {
        Queue { dir: PathBuf::new(), total: 0, base: 0, win: Vec::new() }
    }
    /// the folder's files, from the one named (its file number is `base`)
    fn open(dir: &Path, name: &str) -> Self {
        let mut q = Queue { dir: dir.to_path_buf(), total: 0, base: 0, win: Vec::new() };
        q.fill(ScanFrom::After(name, false, true));
        q
    }
    fn fill(&mut self, from: ScanFrom) {
        let sc = scan_dir(&self.dir, true, from, QUEUE_WINDOW);
        self.total = sc.total;
        self.base = sc.before;
        self.win = sc.items.into_iter().map(|e| e.0).collect();
    }
    fn len(&self) -> usize {
        self.total
    }
    fn is_empty(&self) -> bool {
        self.total == 0
    }
    fn clear(&mut self) {
        *self = Queue::empty();
    }
    /// file i's name if it is in the window
    fn name(&self, i: usize) -> Option<&str> {
        i.checked_sub(self.base).and_then(|k| self.win.get(k)).map(|s| s.as_str())
    }
    /// file i's path, moving the window to it when needed. Moving forward keeps QUEUE_BEHIND files before i in the window
    /// (the one playing is still shown while the engine is given the files after it).
    fn path(&mut self, i: usize) -> Option<PathBuf> {
        if i >= self.total {
            return None;
        }
        if self.name(i).is_none() && !self.win.is_empty() {
            if i >= self.base + self.win.len() {
                let k = (i.saturating_sub(QUEUE_BEHIND).max(self.base) - self.base).min(self.win.len() - 1);
                let from = self.win[k].clone();
                self.fill(ScanFrom::After(&from, false, true));
                // jumped further than the window: walk on
                while self.name(i).is_none() && i >= self.base + self.win.len() && self.win.len() > 1 {
                    let last = self.win[self.win.len() - 1].clone();
                    self.fill(ScanFrom::After(&last, false, false));
                }
            } else {
                let k = (self.win.len() - 1).min(3);
                let to = self.win[k].clone();
                self.fill(ScanFrom::Before(&to, false));
            }
        }
        self.name(i).map(|n| self.dir.join(n))
    }
}

fn mmss(frames: u32, rate: c_long) -> String {
    if rate <= 0 {
        return "-:--".to_string();
    }
    let s = frames as u64 / rate as u64;
    format!("{}:{:02}", s / 60, s % 60)
}

fn channels_text(n: c_int) -> String {
    match n {
        1 => "mono".to_string(),
        2 => "stereo".to_string(),
        n => format!("{n} ch"),
    }
}

/// The now-playing text under the browser. With a tag: the title instead of the file name, and a line "artist - album"; both
/// cut to 30 characters like the name (every glyph on the screen costs the renderer memory: see LIST_NAME_CHARS).
fn now_playing(s: &M5pStatus, name: &str, tg: &tags::Tags, track: usize, tracks: usize, rate: &str) -> String {
    let msg = unsafe { CStr::from_ptr(s.msg.as_ptr()) }.to_string_lossy().into_owned();
    let state = match s.state {
        M5P_STARTING => "Starting",
        M5P_PLAYING if s.paused != 0 => "Paused",
        M5P_PLAYING => "Playing",
        M5P_DONE => "Finished",
        M5P_ERROR => "Error",
        _ => "Stopped",
    };
    let title = if tg.title.is_empty() { name } else { tg.title.as_str() };
    let mut t = format!("{state} {track}/{tracks}: {}", short_text(title, 30));
    let who = match (tg.artist.is_empty(), tg.album.is_empty()) {
        (false, false) => format!("{} - {}", tg.artist, tg.album),
        (false, true) => tg.artist.clone(),
        (true, false) => tg.album.clone(),
        (true, true) => String::new(),
    };
    if !who.is_empty() {
        t += "\n";
        t += &short_text(&who, 30);
    }
    if s.rate > 0 {
        let fmt = if s.is_dsd != 0 {
            format!("DSD{}", 16 << s.dsd_mult_log2.clamp(0, 8))
        } else {
            format!("{}-bit", s.bits)
        };
        let kind = if s.hybrid == 0 {
            "lossless"
        } else if s.lossless != 0 {
            "hybrid + .wvc, lossless"
        } else {
            "hybrid, lossy"
        };
        t += &format!(
            "\n{} / {}   {fmt} {}, {kind}, out {rate}",
            mmss(s.played_frames, s.rate),
            mmss(s.total_frames, s.rate),
            channels_text(s.channels)
        );
    }
    if s.underruns > 0 || s.blocks_bad > 0 {
        t += &format!("\nunderruns {}, damaged blocks {}", s.underruns, s.blocks_bad);
    }
    if !msg.is_empty() {
        t += &format!("\n{}", short_text(&msg, 80));
    }
    t
}

/// The now-playing screen's texts (the patch's tools.slint): each already wrapped to its lines (wrap_px), as the screen does
/// not wrap. Sent when something changed; the UI sets only the texts that differ.
#[derive(Clone, PartialEq, Default)]
pub struct NowPlaying {
    pub track: String,
    pub title: String,
    pub artist: String,
    pub album: String,
    pub time: String,
    pub progress: f32,
    pub format: String,
}

/// The now-playing column's text width: 120 UI pixels less 4 each side (tools.slint)
const NP_WIDTH: u32 = 112;

/// A character's advance in the UI's font (Ark Pixel 12px proportional, regular / bold; measured from the font files,
///). The font has no space glyph (the renderer's own advance: taken as 6, wider than likely, so lines wrap early
/// rather than clip); other characters outside ASCII as 7 (most Latin-1 letters are 6-7; a rare wider one, as Æ, may be
/// clipped at a line's end). Overestimates are harmless: the screen
/// clips a line that is too long, and a narrower guess only wraps a little earlier.
fn glyph_px(c: char, bold: bool) -> u32 {
    const R: [u8; 94] = [
        4, 6, 7, 6, 8, 7, 4, 6, 6, 6, 6, 4, 6, 4, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 4, 4, 5, 6, 5, 6, 8, 8, 7, 7, 7, 7, 7, 7, 7, 4,
        6, 7, 6, 8, 7, 8, 7, 8, 7, 7, 8, 7, 8, 10, 8, 8, 7, 6, 6, 6, 6, 6, 5, 6, 6, 6, 6, 6, 5, 6, 6, 4, 4, 6, 4, 8, 6, 6, 6, 6,
        5, 6, 5, 6, 6, 8, 6, 6, 6, 7, 4, 7, 6,
    ];
    let i = c as u32;
    let w = if (33..127).contains(&i) {
        R[(i - 33) as usize] as u32
    } else if c == ' ' {
        6
    } else {
        7
    };
    // the bold face is one pixel wider throughout (measured)
    w + bold as u32
}

/// `t` wrapped to at most `max_lines` lines of NP_WIDTH pixels (at spaces; a word wider than a line is broken), "..." at the
/// end when it does not fit.
fn wrap_px(t: &str, max_lines: usize, bold: bool) -> String {
    let w = |s: &str| s.chars().map(|c| glyph_px(c, bold)).sum::<u32>();
    let mut lines: Vec<String> = vec![String::new()];
    let mut cut = false;
    'words: for word in t.split_whitespace() {
        let cur = lines.last().map(|l| w(l)).unwrap_or(0);
        let sp = if cur > 0 { glyph_px(' ', bold) } else { 0 };
        if cur + sp + w(word) <= NP_WIDTH {
            let l = lines.last_mut().unwrap();
            if cur > 0 {
                l.push(' ');
            }
            l.push_str(word);
            continue;
        }
        if cur > 0 {
            if lines.len() == max_lines {
                cut = true;
                break;
            }
            lines.push(String::new());
        }
        for c in word.chars() {
            if w(lines.last().unwrap()) + glyph_px(c, bold) > NP_WIDTH {
                if lines.len() == max_lines {
                    cut = true;
                    break 'words;
                }
                lines.push(String::new());
            }
            lines.last_mut().unwrap().push(c);
        }
    }
    if cut {
        let dots = 3 * glyph_px('.', bold);
        let l = lines.last_mut().unwrap();
        while !l.is_empty() && w(l) + dots > NP_WIDTH {
            l.pop();
        }
        let n = l.trim_end().len();
        l.truncate(n);
        l.push_str("...");
    }
    lines.join("\n")
}

/// The now-playing screen's texts: "Track 4 of 10" (or the state), the title (the file name without a tag; 3 lines), artist
/// and album (2 lines each), elapsed / total and the progress, the format on two lines (or an error's message)
fn now_fields(s: &M5pStatus, name: &str, tg: &tags::Tags, track: usize, tracks: usize, stopped: bool) -> NowPlaying {
    let state = if stopped {
        "Stopped".to_string()
    } else {
        match s.state {
            M5P_PLAYING if s.paused != 0 => format!("Paused, {track} of {tracks}"),
            M5P_STARTING | M5P_PLAYING => format!("Track {track} of {tracks}"),
            M5P_DONE => "Finished".to_string(),
            M5P_ERROR => "Error".to_string(),
            _ => "Stopped".to_string(),
        }
    };
    let stem = if is_wv(name) { &name[..name.len() - 3] } else { name };
    let title = if tg.title.is_empty() { stem } else { tg.title.as_str() };
    let playing = !stopped && (s.state == M5P_STARTING || s.state == M5P_PLAYING) && s.rate > 0;
    let (time, progress) = if playing {
        let p = if s.total_frames > 0 { s.played_frames as f32 / s.total_frames as f32 } else { 0.0 };
        (format!("{} / {}", mmss(s.played_frames, s.rate), mmss(s.total_frames, s.rate)), p.clamp(0.0, 1.0))
    } else {
        (String::new(), 0.0)
    };
    let format = if !stopped && s.state == M5P_ERROR {
        let msg = unsafe { CStr::from_ptr(s.msg.as_ptr()) }.to_string_lossy().into_owned();
        wrap_px(&msg, 2, false)
    } else if playing {
        let first = if s.is_dsd != 0 {
            format!("DSD{}", 16 << s.dsd_mult_log2.clamp(0, 8))
        } else {
            let k = s.rate as u32;
            let khz = if k % 1000 == 0 { format!("{}", k / 1000) } else { format!("{}.{}", k / 1000, (k % 1000) / 100) };
            format!("{}-bit, {khz} kHz", s.bits)
        };
        let kind = if s.hybrid == 0 {
            "lossless"
        } else if s.lossless != 0 {
            "hybrid+wvc"
        } else {
            "lossy"
        };
        format!("{}\n{}, {kind}", wrap_px(&first, 1, false), channels_text(s.channels))
    } else {
        String::new()
    };
    NowPlaying {
        track: wrap_px(&state, 1, false),
        title: wrap_px(title, 3, true),
        artist: wrap_px(&tg.artist, 2, false),
        album: wrap_px(&tg.album, 2, false),
        time,
        progress,
        format,
    }
}

/// The feed: the player task's I/O with the core (DAC requests, the engine's uplink, its frames into the RX FIFO), and the
/// figures of the feed measurement. It lives in a thread-local of the player task so that a long pass over a folder
/// (scan_dir) can keep the core fed too (feed_tick): a pass over a large folder takes a third of a second, longer
/// than DSD256's buffer lasts without feeding.
struct Feed {
    buf: Vec<u8>,
    dac_ack: Option<u32>,
    rate: String,
    m_bytes: u64,
    m_passes: u32,
    m_waits: u32,
    // t_wait: the part of bus + link spent waiting for the device lock (the UI thread holds it while it draws the screen)
    t_link: Duration,
    t_build: Duration,
    t_bus: Duration,
    t_wait: Duration,
    /// the end of the last feed_tick
    last_tick: Instant,
    /// the end of the last pass, and the longest time between passes since the last measurement (memlog: how long the core
    /// went unfed; DSD256's buffer lasts ~0.5 s)
    last_pass: Instant,
    max_gap: Duration,
}

thread_local! {
    static FEED: std::cell::RefCell<Option<Feed>> = const { std::cell::RefCell::new(None) };
}

impl Feed {
    fn new() -> Self {
        Feed {
            buf: vec![0u8; FIFO_SIZE],
            dac_ack: None,
            rate: String::from("-"),
            m_bytes: 0,
            m_passes: 0,
            m_waits: 0,
            t_link: Duration::ZERO,
            t_build: Duration::ZERO,
            t_bus: Duration::ZERO,
            t_wait: Duration::ZERO,
            last_tick: Instant::now(),
            last_pass: Instant::now(),
            max_gap: Duration::ZERO,
        }
    }
    /// One pass: DAC requests, uplink to the engine, the engine's frames into the RX FIFO. True when there was (or may at once
    /// be) work: the caller polls again rather than sleeping.
    fn pass(&mut self) -> anyhow::Result<bool> {
        let mut busy = false;
        let link;
        let t0 = Instant::now();
        self.max_gap = self.max_gap.max(t0 - self.last_pass);
        self.m_passes += 1;
        {
            let tl = Instant::now();
            let mut device = Device::lock();
            self.t_wait += tl.elapsed();
            link = device.fpga.read_u32(REG_LINK).map_err(fpga_err)?;
            if let Some(r) = serve_dac(&mut device, link, &mut self.dac_ack)? {
                self.rate = r;
            }
            let n = read_uplink(&mut device, (link & 0x1FFF) as usize, &mut self.buf)?;
            if n > 0 {
                unsafe { m5p_rx(self.buf.as_ptr(), n as c_int, now_ms()) };
                busy = true;
            }
        }
        // the engine's frames into the RX FIFO (it only gains room since the LINK read). The frames are built here, outside the
        // device lock: building reads the SD card.
        let rx_free = ((link >> 16) & 0x1FFF) as usize;
        let t1 = Instant::now();
        self.t_link += t1 - t0;
        let mut sent = 0usize;
        if rx_free > 0 {
            let n = unsafe { m5p_tx(self.buf.as_mut_ptr(), rx_free.min(self.buf.len()) as c_int, now_ms()) };
            let t2 = Instant::now();
            self.t_build += t2 - t1;
            if n > 0 {
                let mut device = Device::lock();
                self.t_wait += t2.elapsed();
                write_rx(&mut device, &self.buf[..n as usize])?;
                drop(device);
                self.t_bus += t2.elapsed();
                sent = n as usize;
                self.m_bytes += sent as u64;
                busy = true;
            }
        }
        // The RX FIFO is only 4 KB (a few frames): while the core is still taking bytes out of it (not empty) and the engine had
        // nothing that fit, poll again at once instead of sleeping, or the feed is limited to a few KB per scheduler tick (too
        // slow for DSD256). Sleep only when the FIFO is empty and nothing was sent (end of file, or the SDRAM buffer is full).
        if sent == 0 && rx_free < RX_FIFO_BYTES {
            busy = true;
            self.m_waits += 1;
        }
        self.last_pass = Instant::now();
        Ok(busy)
    }
}

fn feed_rate() -> String {
    FEED.with(|f| f.borrow().as_ref().map(|f| f.rate.clone()).unwrap_or_default())
}

/// Called for each entry of a pass over a folder (scan_dir): at most every millisecond, feed the core until it has nothing to
/// do (its buffer is full again; at most 100 ms), so that a long folder pass gets slower instead of the music stopping. Errors
/// are left to the main loop's next pass. Does nothing outside the player task (no feed there). (Feeding for only a few ms
/// per call is not enough: a single slow entry, a stat taking tens of ms, leaves the core short.)
fn feed_tick() {
    FEED.with(|f| {
        let Ok(mut g) = f.try_borrow_mut() else { return };
        let Some(feed) = g.as_mut() else { return };
        if feed.last_tick.elapsed() < Duration::from_millis(1) {
            return;
        }
        let t0 = Instant::now();
        while t0.elapsed() < Duration::from_millis(100) {
            match feed.pass() {
                Ok(true) => {}
                _ => break,
            }
        }
        feed.last_tick = Instant::now();
    });
}

fn sd_task(commands: mpsc::Receiver<Command>) -> anyhow::Result<()> {
    let cal = load_player()?;
    unsafe { wvs_set_clock(Some(clock_us)) };
    // the read cache (13 KB in one block) now, while the heap is in one piece: after a large folder's listing
    // there may be no block that big left
    // Sizes: 8 KB for the .wv (DSD256 needs ~1.5 MB/s: ~200 reads a second), 4 KB for the .wvc, 512 bytes for the small reads.
    unsafe { wvs_cache_sizes(CACHE_WV, CACHE_WVC, CACHE_PEEK) };
    if unsafe { wvs_reserve() } != 0 {
        log::error!("WavPack player: no memory for the read cache");
    }

    let mut opts = std::mem::MaybeUninit::<WvsOpts>::zeroed();
    let opts = unsafe {
        wvs_default_opts(opts.as_mut_ptr());
        let mut o = opts.assume_init();
        o.wvc = 1; // NAME.wvc next to a hybrid NAME.wv: lossless
        o.fixed = 1; // full DATA frames
        o.datamax = 1016; // 1 KB frames: four fit the core's 4 KB RX FIFO (2 KB frames left half of it unused at times)
        o
    };

    let mut ml = MemLog::new();
    let mut page = Page::load(Path::new(SD_ROOT), ScanFrom::Start);
    page.send(0);
    ml.event("root listed");
    status(format!("Ready. {cal}"));

    let mut queue = Queue::empty(); // the files being played: the folder's .wv files
    let mut qpos: usize; // the queue entry playing (seg_base + status.track), set each pass
    let mut started = false; // a file has been started (the status shows it)
    FEED.with(|f| *f.borrow_mut() = Some(Feed::new()));
    let mut last_shown = String::new();
    let mut last_update = Instant::now();
    let mut rx_overflow = false;
    // feed measurement (to the log once a second): where the loop's time goes
    let mut m_start = Instant::now();
    let mut last_sleep = Instant::now();
    let mut m_sleeps = 0u32;

    // Gapless: the engine plays a segment, queue[seg_base] and the files that joined it (same format, no gap); the
    // one playing is queue[seg_base + status.track]. Each time a file joins (status.segment_files grows), it is given the one
    // after it; a file that does not join ends the segment, and it is started afresh (a short gap).
    let mut seg_base = 0usize;
    let (mut last_name, mut last_tracks) = (String::new(), 0usize); // shown after a stop / error (the queue is cleared then)
    let (mut tg, mut tags_for) = (tags::Tags::default(), PathBuf::new()); // the playing file's tag, and its path
    // the cover on show (load_player put the note picture up), and the folder whose cover image was last looked up
    let mut cover_now = CoverSrc::Placeholder;
    let (mut folder_for, mut folder_img): (PathBuf, Option<PathBuf>) = (PathBuf::new(), None);
    let mut seg_given = 0; // status.segment_files when the next file was last given
    // the now-playing screen: its texts as last sent; update_now: update the screen at once (a command changed something);
    // show_now: then switch to the now-playing screen (A started a track: after its cover is up)
    let mut np_sent = NowPlaying::default();
    let (mut update_now, mut show_now) = (false, false);
    // start queue[i] as a new segment; an open error shows in the status (state ERROR)
    let start = |i: usize, queue: &mut Queue| {
        let p = queue.path(i).unwrap_or_default();
        let path = CString::new(p.to_string_lossy().as_bytes()).unwrap_or_default();
        log::info!("WavPack player: {}", p.display());
        unsafe { m5p_start(path.as_ptr(), &opts, now_ms()) };
    };

    loop {
        // the screen's commands
        while let Ok(c) = commands.try_recv() {
            let s = engine_status();
            ml.event(match c {
                Command::Open(_) => "command: open",
                Command::Up => "command: up",
                _ => "command",
            });
            match c {
                Command::Open(i) => match page.pick(i) {
                    None => {}
                    // another page of the folder: the same paging entry stays selected, so that A again goes on (else the
                    // page's last / first entry)
                    Some(Pick::Prev) => {
                        let real = page.real();
                        let (k, kd) = (real[0].0.clone(), real[0].1);
                        page = Page::load(&page.dir, ScanFrom::Before(&k, kd));
                        let sel = if page.has_prev { 0 } else { page.row_of(page.real().len().saturating_sub(1)) };
                        page.send(sel);
                        ml.event(&format!("page sent: {} rows", page.entries.len()));
                    }
                    Some(Pick::Next) => {
                        let real = page.real();
                        let (k, kd) = (real[real.len() - 1].0.clone(), real[real.len() - 1].1);
                        page = Page::load(&page.dir, ScanFrom::After(&k, kd, false));
                        let sel = if page.has_next { page.entries.len() - 1 } else { page.row_of(0) };
                        page.send(sel);
                        ml.event(&format!("page sent: {} rows", page.entries.len()));
                    }
                    Some(Pick::Entry(name, true)) if ml.on() && name.eq_ignore_ascii_case("_memtest") => {
                        memtest(&mut ml);
                        page.send(0);
                        ml.event("memtest: page sent");
                    }
                    Some(Pick::Entry(name, true)) => {
                        let dir = page.dir.join(&name);
                        page = Page::load(&dir, ScanFrom::Start);
                        page.send(0);
                        ml.event(&format!("folder sent: {} rows of {}", page.entries.len(), page.total));
                    }
                    Some(Pick::Entry(name, false)) => {
                        queue = Queue::open(&page.dir, &name);
                        let first = queue.base;
                        start(first, &mut queue);
                        (seg_base, seg_given) = (first, 0);
                        started = true;
                        (update_now, show_now) = (true, true);
                    }
                },
                Command::Up => {
                    if page.dir != Path::new(SD_ROOT) {
                        let from = page.dir.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
                        let mut dir = page.dir.clone();
                        dir.pop();
                        // the page that holds the folder come from (at its top, or the first page)
                        page = Page::load(&dir, ScanFrom::After(&from, true, true));
                        let sel = page.entries.iter().position(|e| e.1 && e.0 == from).unwrap_or(0);
                        page.send(sel);
                        ml.event(&format!("page sent: {} rows", page.entries.len()));
                    }
                }
                Command::PauseResume => {
                    unsafe { m5p_pause(if s.paused != 0 { 0 } else { 1 }) };
                    update_now = true;
                }
                Command::Stop => {
                    unsafe { m5p_stop() };
                    queue.clear();
                    update_now = true;
                }
                Command::Next => {
                    qpos = seg_base + s.track.max(0) as usize;
                    if qpos + 1 < queue.len() {
                        qpos += 1;
                        start(qpos, &mut queue);
                        (seg_base, seg_given) = (qpos, 0);
                        update_now = true;
                    }
                }
                Command::Prev => {
                    if !queue.is_empty() {
                        qpos = (seg_base + s.track.max(0) as usize).min(queue.len() - 1);
                        let pos_s = if s.rate > 0 { s.played_frames as c_long / s.rate } else { 0 };
                        if pos_s < 3 && qpos > 0 {
                            qpos -= 1;
                        }
                        start(qpos, &mut queue);
                        (seg_base, seg_given) = (qpos, 0);
                        update_now = true;
                    }
                }
            }
        }

        // the core: DAC requests, uplink to the engine, frames to the RX FIFO
        let mut busy = FEED.with(|f| f.borrow_mut().as_mut().map(|f| f.pass()).unwrap_or(Ok(false)))?;
        // ... but give the idle tasks a tick now and then (task watchdog)
        if busy && last_sleep.elapsed() >= Duration::from_millis(100) {
            busy = false;
        }
        let el = m_start.elapsed();
        if el >= Duration::from_secs(1) {
            let (m_bytes, m_passes, m_waits, t_link, t_build, t_bus, t_wait, max_gap) = FEED.with(|f| {
                let mut g = f.borrow_mut();
                let f = g.as_mut().expect("feed");
                let r = (f.m_bytes, f.m_passes, f.m_waits, f.t_link, f.t_build, f.t_bus, f.t_wait, f.max_gap);
                f.max_gap = Duration::ZERO;
                (f.m_bytes, f.m_passes, f.m_waits) = (0, 0, 0);
                (f.t_link, f.t_build, f.t_bus, f.t_wait) = (Duration::ZERO, Duration::ZERO, Duration::ZERO, Duration::ZERO);
                r
            });
            let pct = |t: Duration| (t.as_micros() * 100 / el.as_micros().max(1)) as u32;
            let (mut io_us, mut io_bytes, mut io_reads) = (0u64, 0u64, 0u32);
            unsafe { wvs_io_stats(&mut io_us, &mut io_bytes, &mut io_reads) };
            let io = Duration::from_micros(io_us);
            // kept short: every line of text the screen draws costs the renderer heap
            let perf = format!(
                "{}KB/s card {}% build {}% bus {}% link {}% lock {}% sleeps {}\n{}",
                m_bytes * 1000 / 1024 / el.as_millis().max(1) as u64,
                pct(io),
                pct(t_build.saturating_sub(io)), pct(t_bus), pct(t_link), pct(t_wait),
                m_sleeps,
                memory_text()
            );
            log::info!(
                "WavPack SD: {}; card reads {} KB/s in {io_reads}; {m_passes} passes, {m_waits} FIFO waits",
                perf.replace('\n', "; "),
                io_bytes * 1000 / 1024 / el.as_millis().max(1) as u64
            );
            m_start = Instant::now();
            m_sleeps = 0;
            // memlog: the core went unfed for long (playing; a stall of the player task)
            if ml.on() && max_gap >= Duration::from_millis(20) && engine_status().state == M5P_PLAYING {
                ml.line(&format!("feed: longest gap {} ms in the last second", max_gap.as_millis()));
            }
        }

        // the next file for the engine to join; the end of a segment: the next file starts a new one
        let s = engine_status();
        if !queue.is_empty() && s.segment_files != seg_given && (s.state == M5P_STARTING || s.state == M5P_PLAYING) {
            seg_given = s.segment_files;
            let nx = seg_base + s.segment_files.max(1) as usize;
            match queue.path(nx) {
                Some(p) => {
                    let path = CString::new(p.to_string_lossy().as_bytes()).unwrap_or_default();
                    unsafe { m5p_set_next(path.as_ptr()) };
                }
                None => unsafe { m5p_set_next(std::ptr::null()) },
            }
        }
        qpos = seg_base + s.track.max(0) as usize;
        if s.state == M5P_DONE && seg_base + (s.segment_files.max(1) as usize) < queue.len() {
            qpos = seg_base + s.segment_files.max(1) as usize;
            start(qpos, &mut queue);
            (seg_base, seg_given) = (qpos, 0);
        } else if s.state == M5P_ERROR && !queue.is_empty() {
            unsafe { m5p_stop() }; // silence; the message stays on the screen
            queue.clear();
        }

        if update_now || last_update.elapsed() >= Duration::from_millis(1000) {
            update_now = false;
            if !rx_overflow {
                rx_overflow = Device::lock().fpga.read_u32(REG_STATUS).map_err(fpga_err)? & (1 << 16) != 0;
            }
            let mut text = if started {
                let name = queue.name(qpos).map(|n| n.to_string()).unwrap_or_else(|| last_name.clone());
                last_name = name.clone();
                // the tag: read once per track (a few small reads at the end of the file), kept while it plays
                if let Some(n) = queue.name(qpos) {
                    let p = queue.dir.join(n);
                    if p != tags_for {
                        // (on FAT, reaching the end of a large file walks its cluster chain: the time goes to the log)
                        let t0 = Instant::now();
                        tg = tags::read_path(&p);
                        log::info!("WavPack SD: tag of {} read in {} ms: {:?} / {:?} / {:?}", p.display(), t0.elapsed().as_millis(), tg.title, tg.artist, tg.album);
                        // the cover: the tag's own, else the folder's cover image, else the note picture; decoded only when it
                        // changes (an album's tracks share the folder's image)
                        if COVER_HW.load(std::sync::atomic::Ordering::Relaxed) {
                            if queue.dir != folder_for {
                                folder_for = queue.dir.clone();
                                folder_img = folder_cover(&folder_for);
                            }
                            let folder = match &folder_img {
                                Some(f) => CoverSrc::Jpeg(f.clone(), 0, 0),
                                None => CoverSrc::Placeholder,
                            };
                            let src = match tg.cover {
                                Some((off, len)) => CoverSrc::Jpeg(p.clone(), off, len),
                                None => folder.clone(),
                            };
                            log::info!("WavPack SD: cover for {}: {:?} (folder image {:?})", p.display(), src, folder_img);
                            if src != cover_now {
                                show_cover(&src, if src != folder { Some(&folder) } else { None });
                                cover_now = src;
                            }
                        }
                        tags_for = p;
                    }
                }
                let stopped = s.state == M5P_IDLE && queue.is_empty();
                let np = now_fields(&s, &name, &tg, qpos + 1, queue.len().max(last_tracks), stopped);
                if np != np_sent {
                    ui::send(ui::Message::WavPlayerNow(Box::new(np.clone())));
                    np_sent = np;
                }
                if show_now {
                    ui::send(ui::Message::WavPlayerShowNow);
                    show_now = false;
                }
                let mut t = now_playing(&s, &name, &tg, qpos + 1, queue.len().max(last_tracks), &feed_rate());
                if !queue.is_empty() {
                    last_tracks = queue.len();
                }
                // the feed measurement goes to the log only now: every glyph on the screen costs the renderer
                // memory; the heap figures too, unless the heap log is on (they are in the log every second)
                if ml.on() && (s.state == M5P_PLAYING || s.state == M5P_STARTING) {
                    t += "\n";
                    t += &memory_text();
                }
                t
            } else {
                let mem = if ml.on() { format!(" {}", memory_text()) } else { String::new() };
                if !page.note.is_empty() {
                    format!("{}.{mem}", page.note)
                } else {
                    format!("{} entries.{mem}", page.total)
                }
            };
            if s.state == M5P_IDLE && started && queue.is_empty() {
                text = "Stopped".to_string();
            }
            if rx_overflow {
                text += "\nRX FIFO OVERFLOW (bytes lost)";
            }
            let text = fixed_lines(&text, STATUS_LINES + ml.on() as usize);
            if text != last_shown {
                if Instant::now() < ml.until {
                    ml.line(&format!("status: {}", text.replace('\n', " | ")));
                }
                status(text.clone());
                last_shown = text;
            }
            last_update = Instant::now();
        }
        ml.tick();
        if !busy {
            std::thread::sleep(Duration::from_millis(1));
            last_sleep = Instant::now();
            m_sleeps += 1;
        }
    }
}
