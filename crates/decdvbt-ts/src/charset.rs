//! DVB text character tables (EN 300 468 Annex A).
//!
//! The first byte of a text field selects its table:
//!
//! - 0x20 and up: the default table (figure A.1), which is ISO/IEC 6937
//!   with the euro sign. Its diacritics 0xC1 to 0xCF come before the letter.
//! - 0x01 to 0x0B: ISO/IEC 8859-5 to 8859-15.
//! - 0x10 0x00 nn: ISO/IEC 8859-nn.
//! - 0x11: ISO/IEC 10646 as UCS-2, big-endian.
//! - 0x15: UTF-8.
//! - 0x12, 0x13, 0x14 (KS X 1001, GB 2312, Big5): not supported. The bytes
//!   are read with the default table, so ASCII in them stays readable.
//!
//! Huffman-coded text (0x1F) is decoded in [`crate::psi::dvb_text`].
//!
//! The emphasis codes are dropped and the line break (0x8A) becomes a space.

use crate::charset_tables::{FIG_A1_HIGH, compose_a1, diacritic_a1, iso8859_high};

/// The text of a DVB text field, its table selected by its first byte.
/// Control codes are kept here; the caller removes them.
pub fn decode(b: &[u8]) -> String {
    match b.first() {
        None => String::new(),
        Some(&c @ 0x01..=0x0B) => iso8859(c + 4, &b[1..]),
        Some(0x10) if b.len() >= 3 => {
            let part = u16::from_be_bytes([b[1], b[2]]);
            match u8::try_from(part)
                .ok()
                .filter(|&p| iso8859_high(p).is_some())
            {
                Some(p) => iso8859(p, &b[3..]),
                None => default_table(&b[3..]),
            }
        }
        Some(0x11) => ucs2(&b[1..]),
        Some(0x15) => String::from_utf8_lossy(&b[1..]).into_owned(),
        Some(&c) if c < 0x20 => default_table(&b[1..]),
        Some(_) => default_table(b),
    }
}

/// A control byte (0x80..=0x9F): the line break as a space, the rest dropped.
fn control(c: u8, s: &mut String) {
    if c == 0x8A {
        s.push(' ');
    }
}

/// ISO/IEC 8859-`part`: ASCII below 0x80, the part's table from 0xA0.
fn iso8859(part: u8, b: &[u8]) -> String {
    let Some(high) = iso8859_high(part) else {
        return default_table(b);
    };
    let mut s = String::with_capacity(b.len());
    for &c in b {
        match c {
            0x00..=0x7F => s.push(c as char),
            0x80..=0x9F => control(c, &mut s),
            _ => s.push(high[usize::from(c - 0xA0)]),
        }
    }
    s
}

/// The default table, figure A.1.
fn default_table(b: &[u8]) -> String {
    let mut s = String::with_capacity(b.len());
    let mut i = 0;
    while i < b.len() {
        let c = b[i];
        i += 1;
        match c {
            0x00..=0x7F => s.push(c as char),
            0x80..=0x9F => control(c, &mut s),
            0xC1..=0xCF => match b.get(i).and_then(|&l| compose_a1(c, l)) {
                Some(ch) => {
                    s.push(ch);
                    i += 1;
                }
                // No precomposed letter: the letter, then the combining mark.
                None => {
                    if let Some(&l) = b.get(i).filter(|l| l.is_ascii_alphanumeric()) {
                        s.push(l as char);
                        i += 1;
                    }
                    if let Some(m) = diacritic_a1(c) {
                        s.push(m);
                    }
                }
            },
            _ => s.push(FIG_A1_HIGH[usize::from(c - 0xA0)]),
        }
    }
    s
}

/// UCS-2, big-endian. The control codes are 0xE080..=0xE09F.
fn ucs2(b: &[u8]) -> String {
    let mut s = String::with_capacity(b.len() / 2);
    // `as_chunks` cuts the bytes into [u8; 2] pairs (an odd last byte is left).
    for &p in b.as_chunks::<2>().0 {
        let u = u16::from_be_bytes(p);
        match u {
            0xE080..=0xE09F => control((u & 0xFF) as u8, &mut s),
            _ => s.push(char::from_u32(u32::from(u)).unwrap_or('\u{FFFD}')),
        }
    }
    s
}

#[cfg(test)]
mod tests {
    use super::decode;

    #[test]
    fn cyrillic_8859_5() {
        // "5 канал" as Ukrainian DVB-T2 sends it (issue 34).
        assert_eq!(
            decode(&[0x01, b'5', b' ', 0xDA, 0xD0, 0xDD, 0xD0, 0xDB]),
            "5 канал"
        );
        // The same with the three-byte selector.
        assert_eq!(
            decode(&[0x10, 0x00, 0x05, 0xDA, 0xD0, 0xDD, 0xD0, 0xDB]),
            "канал"
        );
    }

    #[test]
    fn other_8859_parts() {
        assert_eq!(decode(&[0x03, 0xE1, 0xE2]), "αβ"); // 8859-7, Greek
        assert_eq!(decode(&[0x05, 0xFD, 0xFE]), "ış"); // 8859-9, Turkish
        assert_eq!(decode(&[0x0B, 0xA4]), "€"); // 8859-15
        assert_eq!(decode(&[0x10, 0x00, 0x02, 0xB9]), "š"); // 8859-2
        assert_eq!(decode(&[0x10, 0x00, 0x01, 0xE9]), "é"); // 8859-1
    }

    #[test]
    fn default_table_figure_a1() {
        assert_eq!(decode(b"BBC One"), "BBC One");
        assert_eq!(decode(&[b'C', b'a', b'f', 0xC2, b'e']), "Café");
        assert_eq!(decode(&[0xC8, b'U', b'b', b'e', b'r']), "Über");
        assert_eq!(decode(&[0xCF, b's', b'e']), "še");
        assert_eq!(decode(&[0xA4, b'5']), "€5");
        assert_eq!(decode(&[0xFB]), "ß");
    }

    #[test]
    fn ucs2_and_utf8() {
        assert_eq!(decode(&[0x11, 0x04, 0x1A, 0x04, 0x30]), "Ка");
        assert_eq!(decode(b"\x15\xd0\x9a\xd0\xb0"), "Ка");
    }

    #[test]
    fn line_break_and_emphasis() {
        assert_eq!(decode(&[b'a', 0x86, b'b', 0x87, 0x8A, b'c']), "ab c");
        assert_eq!(decode(&[0x01, b'a', 0x8A, b'b']), "a b");
    }
}
