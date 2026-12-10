// SPDX-License-Identifier: GPL-3.0-only
//! Title, artist and album of a .wv file for the now-playing text: its APEv2 tag (WavPack's own, at the end of the
//! file), else an ID3v1 tag (the last 128 bytes).
//!
//! Memory is what matters on the Game Bub (no PSRAM, ~60 KB of heap free while playing): the tag is read from the card in small
//! pieces with one 256-byte buffer on the stack. Nothing of it is kept except the three values, each cut to `TAG_CHARS`
//! characters (char boundaries kept); items that are not wanted, binary items above all (embedded cover art can be hundreds of
//! KB), are skipped by seeking. Every size in the tag is checked against the file before it is used, so a damaged tag gives
//! fewer (or no) values, never a large read or a panic. Pure std: tested on the PC (gamebub/firmware/tagtest).
use std::io::{Read, Seek, SeekFrom};

/// Each value is cut to this many characters (the now-playing text cuts further; every glyph on screen costs renderer memory).
pub const TAG_CHARS: usize = 40;
/// At most this many items are looked at, and only a tag of at most this many bytes (the APEv2 limit is 8 MB; real tags with
/// cover art stay well under it).
const MAX_ITEMS: u32 = 256;
const MAX_TAG: u64 = 16 << 20;

#[derive(Default, Clone, Debug, PartialEq, Eq)]
pub struct Tags {
    pub title: String,
    pub artist: String,
    pub album: String,
    /// The embedded front cover (APEv2 binary item "Cover Art (Front)"): where its image bytes start in the file, and how many
    /// (the item's value is a file name, NUL, then the image). Only located, never read here.
    pub cover: Option<(u64, u32)>,
}

/// The file's tags (empty if it has none or they cannot be read).
pub fn read_path(path: &std::path::Path) -> Tags {
    let mut t = Tags::default();
    if let Ok(mut f) = std::fs::File::open(path) {
        let _ = read(&mut f, &mut t);
    }
    t
}

fn le32(b: &[u8]) -> u32 {
    u32::from_le_bytes([b[0], b[1], b[2], b[3]])
}

/// The first value of a text item (APEv2 separates several values with NUL), trimmed and cut to TAG_CHARS characters.
fn text_value(b: &[u8]) -> String {
    let b = b.split(|&c| c == 0).next().unwrap_or(&[]);
    let s = String::from_utf8_lossy(b);
    let cut: String = s.trim().chars().take(TAG_CHARS).map(printable).collect();
    cut.trim_end().to_string()
}

/// Control characters (a newline in a title would add a line to the screen) become spaces.
fn printable(c: char) -> char {
    if c.is_control() { ' ' } else { c }
}

/// ID3v1 text: Latin-1, padded with NUL or spaces.
fn latin1_value(b: &[u8]) -> String {
    let b = b.split(|&c| c == 0).next().unwrap_or(&[]);
    let s: String = b.iter().map(|&c| printable(c as char)).collect();
    let cut: String = s.trim().chars().take(TAG_CHARS).collect();
    cut.trim_end().to_string()
}

pub fn read<R: Read + Seek>(f: &mut R, t: &mut Tags) -> std::io::Result<()> {
    let len = f.seek(SeekFrom::End(0))?;
    let mut buf = [0u8; 256];
    // an ID3v1 tag at the very end: its values are kept unless the APEv2 tag (before it) has them
    let mut end = len;
    let mut id3 = Tags::default();
    if len >= 128 {
        f.seek(SeekFrom::Start(len - 128))?;
        f.read_exact(&mut buf[..128])?;
        if &buf[..3] == b"TAG" {
            id3 = Tags {
                title: latin1_value(&buf[3..33]),
                artist: latin1_value(&buf[33..63]),
                album: latin1_value(&buf[63..93]),
                cover: None,
            };
            end = len - 128;
        }
    }
    let _ = read_ape(f, end, &mut buf, t);
    if t.title.is_empty() { t.title = id3.title; }
    if t.artist.is_empty() { t.artist = id3.artist; }
    if t.album.is_empty() { t.album = id3.album; }
    Ok(())
}

/// The APEv2 (or APEv1) tag whose footer ends at `end`.
fn read_ape<R: Read + Seek>(f: &mut R, end: u64, buf: &mut [u8; 256], t: &mut Tags) -> std::io::Result<()> {
    if end < 32 {
        return Ok(());
    }
    f.seek(SeekFrom::Start(end - 32))?;
    f.read_exact(&mut buf[..32])?;
    if &buf[..8] != b"APETAGEX" {
        return Ok(());
    }
    let version = le32(&buf[8..]);
    let size = le32(&buf[12..]) as u64; // the items and this footer (not the optional header)
    let count = le32(&buf[16..]);
    if (version != 1000 && version != 2000) || size < 32 || size > end || size > MAX_TAG {
        return Ok(());
    }
    let items_end = end - 32;
    let mut pos = end - size;
    for _ in 0..count.min(MAX_ITEMS) {
        if pos + 8 + 2 > items_end {
            break;
        }
        // the item header (value size, flags), then the key (ASCII, NUL-terminated, 2..255 characters)
        let n = (items_end - pos).min(buf.len() as u64) as usize;
        f.seek(SeekFrom::Start(pos))?;
        f.read_exact(&mut buf[..n])?;
        let vsize = le32(&buf[0..]) as u64;
        let iflags = le32(&buf[4..]);
        let Some(klen) = buf[8..n].iter().position(|&c| c == 0) else { break };
        let vstart = pos + 8 + klen as u64 + 1;
        let vend = vstart + vsize;
        if klen == 0 || vend > items_end {
            break;
        }
        // APEv1 has no item flags (all text); APEv2: bits 1-2 = 0 for UTF-8 text
        let text = version == 1000 || (iflags >> 1) & 3 == 0;
        if text {
            let key = &buf[8..8 + klen];
            let slot = if key.eq_ignore_ascii_case(b"Title") {
                Some(&mut t.title)
            } else if key.eq_ignore_ascii_case(b"Artist") {
                Some(&mut t.artist)
            } else if key.eq_ignore_ascii_case(b"Album") {
                Some(&mut t.album)
            } else {
                None
            };
            if let Some(slot) = slot {
                if slot.is_empty() {
                    // up to 4 bytes a character (UTF-8): enough for TAG_CHARS characters, never more than the buffer
                    let m = vsize.min((4 * TAG_CHARS) as u64).min(buf.len() as u64) as usize;
                    f.seek(SeekFrom::Start(vstart))?;
                    f.read_exact(&mut buf[..m])?;
                    // a multi-byte character cut by the read shows as one replacement character at most; drop it
                    let mut s = text_value(&buf[..m]);
                    if (m as u64) < vsize && s.ends_with('\u{FFFD}') {
                        s.pop();
                    }
                    *slot = s;
                }
            }
        } else if (iflags >> 1) & 3 == 1 && t.cover.is_none() && buf[8..8 + klen].eq_ignore_ascii_case(b"Cover Art (Front)") {
            // binary: a file name (at most 255 bytes here), NUL, then the image
            let m = vsize.min(buf.len() as u64) as usize;
            f.seek(SeekFrom::Start(vstart))?;
            f.read_exact(&mut buf[..m])?;
            if let Some(z) = buf[..m].iter().position(|&c| c == 0) {
                let img = vsize - z as u64 - 1;
                if img > 0 {
                    t.cover = Some((vstart + z as u64 + 1, img as u32));
                }
            }
        }
        pos = vend;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    // the largest single allocation and the most bytes held at once while a tag is read (this thread only)
    struct Count;
    thread_local! {
        static ON: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
        static NOW: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
        static PEAK: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
        static BIG: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    }
    unsafe impl std::alloc::GlobalAlloc for Count {
        unsafe fn alloc(&self, l: std::alloc::Layout) -> *mut u8 {
            let _ = ON.try_with(|on| if on.get() {
                NOW.with(|n| { n.set(n.get() + l.size()); PEAK.with(|p| p.set(p.get().max(n.get()))); });
                BIG.with(|b| b.set(b.get().max(l.size())));
            });
            std::alloc::System.alloc(l)
        }
        unsafe fn dealloc(&self, p: *mut u8, l: std::alloc::Layout) {
            let _ = ON.try_with(|on| if on.get() { NOW.with(|n| n.set(n.get().saturating_sub(l.size()))); });
            std::alloc::System.dealloc(p, l)
        }
    }
    #[global_allocator]
    static A: Count = Count;
    /// the tags of `file`, and (largest allocation, peak bytes held, bytes still held after) while reading them
    fn measured(file: &[u8]) -> (Tags, usize, usize, usize) {
        let mut c = Cursor::new(file);
        NOW.with(|n| n.set(0)); PEAK.with(|p| p.set(0)); BIG.with(|b| b.set(0));
        ON.with(|o| o.set(true));
        let mut t = Tags::default();
        let _ = read(&mut c, &mut t);
        ON.with(|o| o.set(false));
        let kept = t.clone();
        ON.with(|o| o.set(true));
        drop(t);                                   // everything allocated while reading is freed again: no leak
        ON.with(|o| o.set(false));
        (kept, BIG.with(|b| b.get()), PEAK.with(|p| p.get()), NOW.with(|n| n.get()))
    }

    fn item(key: &str, value: &[u8], flags: u32) -> Vec<u8> {
        let mut v = Vec::new();
        v.extend_from_slice(&(value.len() as u32).to_le_bytes());
        v.extend_from_slice(&flags.to_le_bytes());
        v.extend_from_slice(key.as_bytes());
        v.push(0);
        v.extend_from_slice(value);
        v
    }
    fn ape(items: &[Vec<u8>], header: bool) -> Vec<u8> {
        let body: Vec<u8> = items.concat();
        let size = body.len() as u32 + 32;
        let mut hf = |flags: u32| {
            let mut h = b"APETAGEX".to_vec();
            h.extend_from_slice(&2000u32.to_le_bytes());
            h.extend_from_slice(&size.to_le_bytes());
            h.extend_from_slice(&(items.len() as u32).to_le_bytes());
            h.extend_from_slice(&flags.to_le_bytes());
            h.extend_from_slice(&[0u8; 8]);
            h
        };
        let mut v = Vec::new();
        if header { v.extend(hf(0xA000_0000)); }
        v.extend(body);
        v.extend(hf(0x8000_0000));
        v
    }
    fn tags_of(file: Vec<u8>) -> Tags {
        let mut t = Tags::default();
        read(&mut Cursor::new(file), &mut t).unwrap();
        t
    }
    fn audio() -> Vec<u8> { let mut v = b"wvpk".to_vec(); v.resize(5000, 0x5a); v }

    #[test]
    fn plain() {
        let mut f = audio();
        f.extend(ape(&[item("Title", b"Angel Eyes", 0), item("Artist", b"Ella", 0), item("Album", b"Live", 0)], true));
        assert_eq!(tags_of(f), Tags { title: "Angel Eyes".into(), artist: "Ella".into(), album: "Live".into(), cover: None });
    }
    #[test]
    fn keys_any_case_cover_art_skipped_first_value() {
        let mut art = b"cover.jpg\0".to_vec();
        art.resize(300_000, 0xff);
        let mut f = audio();
        f.extend(ape(&[item("Cover Art (Front)", &art, 2), item("TITLE", b"One\0Two", 0), item("artist", b"  X  ", 0)], false));
        let t = tags_of(f);
        assert_eq!((t.title.as_str(), t.artist.as_str(), t.album.as_str()), ("One", "X", ""));
        // the cover's image bytes: after the audio, the item header (8), the key and its NUL, the file name and its NUL
        let start = 5000 + 8 + "Cover Art (Front)".len() as u64 + 1 + 10;
        assert_eq!(t.cover, Some((start, 300_000 - 10)));
    }
    #[test]
    fn utf8_and_cut() {
        let long = "é".repeat(100);
        let mut f = audio();
        f.extend(ape(&[item("Title", long.as_bytes(), 0), item("Album", "日本語のアルバム".as_bytes(), 0)], false));
        let t = tags_of(f);
        assert_eq!(t.title.chars().count(), TAG_CHARS);
        assert!(t.title.chars().all(|c| c == 'é'));
        let mut f = audio();
        f.extend(ape(&[item("Title", format!("{} tail", "a".repeat(TAG_CHARS - 1)).as_bytes(), 0)], false));
        assert_eq!(tags_of(f).title, "a".repeat(TAG_CHARS - 1));   // no trailing space after the cut
        assert_eq!(t.album, "日本語のアルバム");
    }
    #[test]
    fn memory_is_bounded() {
        // whatever the tag claims: no allocation over 1 KB, under 2 KB held at once, nothing left behind
        let mut files = Vec::new();
        let mut f = audio();
        f.extend(ape(&[item("Album", &vec![0xffu8; 1 << 20], 0), item("Title", &vec![0x80u8; 300_000], 0), item("Artist", &[0xc3; 5000], 0)], true));
        files.push(f);
        let mut f = audio();
        let mut it = item("Album", b"x", 0);
        it[0..4].copy_from_slice(&u32::MAX.to_le_bytes());
        f.extend(ape(&[it], false));
        files.push(f);
        let mut seed = 7u32;
        for _ in 0..2000 {
            let mut f = files[0].clone();
            let n = f.len();
            for _ in 0..4 { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; let p = n - 1 - (seed as usize % 200); f[p] = (seed >> 8) as u8; }
            files.push(f);
        }
        let (mut mb, mut mp) = (0, 0);
        for f in &files {
            let (_, big, peak, left) = measured(f);
            assert!(big <= 1024 && peak <= 2048 && left == 0, "largest {big}, peak {peak}, left {left}");
            (mb, mp) = (mb.max(big), mp.max(peak));
        }
        println!("{} tags: largest allocation {mb} bytes, most held at once {mp} bytes", files.len());
    }
    #[test]
    fn huge_claimed_sizes_and_control_characters() {
        // an album "1 MB long" that is really there: only TAG_CHARS characters are read and kept, the rest skipped
        let big = vec![b'x'; 1 << 20];
        let mut f = audio();
        f.extend(ape(&[item("Album", &big, 0), item("Title", b"Line one\nLine two\r\t!", 0)], false));
        let t = tags_of(f);
        assert_eq!(t.album, "x".repeat(TAG_CHARS));
        assert_eq!(t.title, "Line one Line two  !");
        // a value size that claims more than the file holds: the item (and the rest of the tag) is not used
        let mut f = audio();
        let mut it = item("Album", b"short", 0);
        it[0..4].copy_from_slice(&(1u32 << 20).to_le_bytes());
        f.extend(ape(&[item("Title", b"T", 0), it], false));
        let t = tags_of(f);
        assert_eq!((t.title.as_str(), t.album.as_str()), ("T", ""));
    }
    #[test]
    fn binary_title_ignored_and_id3_fallback() {
        let mut f = audio();
        f.extend(ape(&[item("Title", b"bin", 2), item("Album", b"From APE", 0)], false));
        let mut id3 = b"TAG".to_vec();
        let mut field = |s: &[u8]| { let mut v = s.to_vec(); v.resize(30, 0); v };
        id3.extend(field(b"Id3 Title")); id3.extend(field(b"Id3 Artist")); id3.extend(field(b"Id3 Album"));
        id3.resize(128, 0);
        id3[3 + 9] = 0xe9;                       // Latin-1 é after "Id3 Title"
        f.extend(id3);
        let t = tags_of(f);
        assert_eq!((t.title.as_str(), t.artist.as_str(), t.album.as_str()), ("Id3 Titleé", "Id3 Artist", "From APE"));
    }
    #[test]
    fn damaged_tags_never_panic() {
        // sizes beyond the file, an item running past the footer, no NUL in the key, count far too large, tiny files
        for f in [Vec::new(), b"APETAGEX".to_vec(), vec![0u8; 31]] { let _ = tags_of(f); }
        let mut good = audio();
        good.extend(ape(&[item("Title", b"T", 0), item("Artist", b"A", 0)], false));
        let n = good.len();
        let mut seed = 1u32;
        for _ in 0..20000 {
            let mut f = good.clone();
            for _ in 0..3 {
                seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5;
                let p = n - 1 - (seed as usize % 90);
                f[p] = (seed >> 8) as u8;
            }
            let t = tags_of(f);
            assert!(t.title.chars().count() <= TAG_CHARS && t.artist.chars().count() <= TAG_CHARS);
        }
        let mut f = audio();
        let mut tag = ape(&[item("Title", b"T", 0)], false);
        let k = tag.len() - 32;
        tag[k + 12..k + 16].copy_from_slice(&0xffff_fff0u32.to_le_bytes());   // size beyond the file
        f.extend(tag);
        assert_eq!(tags_of(f), Tags::default());
    }
}
