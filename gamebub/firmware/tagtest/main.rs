// SPDX-License-Identifier: GPL-3.0-only
// wavtags FILE.wv ...: what the player would show (title / artist / album), for checking real files on the PC.
fn main() {
    for a in std::env::args().skip(1) {
        let t = wavtags_test::read_path(std::path::Path::new(&a));
        println!("{a}\n  title  {:?}\n  artist {:?}\n  album  {:?}\n  cover  {:?}", t.title, t.artist, t.album, t.cover);
    }
}
