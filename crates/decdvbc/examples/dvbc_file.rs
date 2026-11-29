// made by CasualArclamp
//! DVB-C from a cs8 file, a line each 50 ms: stage, MER, RS blocks.
//!
//! ```text
//! cargo run --release -p decdvbc --example dvbc_file -- FILE [RATE] [SYMBOL_RATE] [QAM] [SECONDS]
//! ```

use std::io::Read;

use decdvbc::qam::Order;
use decdvbc::rx::{Config, Receiver};
use num_complex::Complex32 as Iq;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let path = a.get(1).expect("FILE");
    let rate: f64 = a.get(2).map_or(10e6, |s| s.parse().unwrap());
    let sr: f64 = a.get(3).map_or(6.9e6, |s| s.parse().unwrap());
    let order = a.get(4).and_then(|s| Order::parse(s));
    let seconds: f64 = a.get(5).map_or(1e9, |s| s.parse().unwrap());
    let mut f = std::fs::File::open(path).expect("open");
    let mut rx = Receiver::new(Config {
        sample_rate: rate,
        symbol_rate: sr,
        order,
        inverted: None,
    });
    let chunk = (rate * 0.05) as usize;
    let mut raw = vec![0u8; 2 * chunk];
    let mut ts = Vec::new();
    let mut last = rx.status().outer;
    let (mut good, mut lost) = (0u64, 0u64);
    let t0 = std::time::Instant::now();
    for k in 0.. {
        if k as f64 * 0.05 >= seconds {
            break;
        }
        let n = f.read(&mut raw).unwrap_or(0) & !1;
        if n == 0 {
            break;
        }
        let x: Vec<Iq> = raw[..n]
            .as_chunks::<2>()
            .0
            .iter()
            .map(|c| Iq::new(f32::from(c[0] as i8), f32::from(c[1] as i8)))
            .collect();
        ts.clear();
        rx.push(&x, &mut ts);
        let s = rx.status();
        let o = s.outer;
        let d = |a: u64, b: u64| a.saturating_sub(b);
        let (c, fx, u) = (
            d(o.clean, last.clean),
            d(o.corrected, last.corrected),
            d(o.uncorrectable, last.uncorrectable),
        );
        good += c + fx;
        lost += u;
        println!(
            "{:6.2} s {:?} MER {:5.2} dB, carrier {:+7.0} Hz, clock {:+5.1} ppm, blocks clean {c:4} fixed {fx:4} lost {u:4}",
            k as f64 * 0.05,
            s.stage,
            s.mer_db,
            s.cfo_hz,
            s.clock_ppm
        );
        for l in rx.take_log() {
            println!("   {l}");
        }
        last = o;
    }
    println!(
        "blocks good {good} lost {lost} ({:.1} % good), {:.1} s",
        100.0 * good as f64 / (good + lost).max(1) as f64,
        t0.elapsed().as_secs_f64()
    );
}
