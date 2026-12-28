// made by CasualArclamp
//! A simulated flight as a recording:
//! `sonde_make OUT rs41|m10|m20 [FRAMES] [CN_DB] [OFFSET_HZ] [PPM]`
//!
//! 48 kS/s 16-bit I/Q: a WAV if OUT ends in `.wav`, else raw (`.cs16`).

use std::io::Write;

use declab_sonde::sim::{self, Air, Kind};

fn main() -> std::io::Result<()> {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let num = |i: usize, d: f64| a.get(i).and_then(|v| v.parse().ok()).unwrap_or(d);
    let kind = match a.get(1).map(String::as_str) {
        Some("rs41") => Kind::Rs41,
        Some("m10") => Kind::M10,
        Some("m20") => Kind::M20,
        _ => {
            eprintln!("sonde_make OUT rs41|m10|m20 [FRAMES] [CN_DB] [OFFSET_HZ] [PPM]");
            std::process::exit(2);
        }
    };
    let air = Air {
        cn_db: num(3, 20.0),
        offset_hz: num(4, 0.0),
        ppm: num(5, 0.0),
        seed: 1,
    };
    let iq = sim::flight(kind, num(2, 60.0) as usize, &air);
    let peak = iq.iter().map(|s| s.re.abs().max(s.im.abs())).fold(0.0, f32::max);
    let mut bytes = Vec::with_capacity(iq.len() * 4);
    for s in &iq {
        for v in [s.re, s.im] {
            bytes.extend_from_slice(&((v / peak * 30_000.0) as i16).to_le_bytes());
        }
    }
    let mut f = std::fs::File::create(&a[0])?;
    if a[0].ends_with(".wav") {
        let n = bytes.len() as u32;
        f.write_all(b"RIFF")?;
        f.write_all(&(n + 36).to_le_bytes())?;
        f.write_all(b"WAVEfmt ")?;
        for (v, len) in [(16, 4), (1, 2), (2, 2), (48_000, 4), (192_000, 4), (4, 2), (16, 2)] {
            f.write_all(&u32::to_le_bytes(v)[..len])?;
        }
        f.write_all(b"data")?;
        f.write_all(&n.to_le_bytes())?;
    }
    f.write_all(&bytes)
}
