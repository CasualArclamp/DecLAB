// made by CasualArclamp
//! DVB-C sensitivity: the receiver against C/N, one constellation.
//!
//! ```text
//! cargo run --release -p decdvbc --example dvbc_sweep -- [QAM] [FROM_DB] [TO_DB] [STEP_DB] [SECONDS] [RATE]
//! ```
//!
//! Each C/N gets a new signal (carrier offset +60 kHz, clock +30 ppm, the
//! test stream) at RATE samples a second (default 10 MS/s), decoded with
//! the spectrum's sense found blind (and the constellation, for 64 and
//! 256-QAM). A line a C/N:
//! the lock, MER, RS blocks fixed and lost, test packets good and lost
//! after the lock, and the receiver's CPU time per second of signal.

use std::time::Instant;

use decdvbc::qam::Order;
use decdvbc::rx::{Config, Receiver, Stage};
use decdvbc::sim::{SimOptions, generate};
use decdvbt_mod::ts::{TS_LEN, TestStream, check_test_payload};
use num_complex::Complex32 as Iq;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let order = a
        .get(1)
        .and_then(|s| Order::parse(s))
        .unwrap_or(Order::Qam64);
    let from: f64 = a.get(2).map_or(28.0, |s| s.parse().unwrap());
    let to: f64 = a.get(3).map_or(20.0, |s| s.parse().unwrap());
    let step: f64 = a.get(4).map_or(0.5, |s| s.parse().unwrap());
    let seconds: f64 = a.get(5).map_or(1.0, |s| s.parse().unwrap());
    let rate: f64 = a.get(6).map_or(10e6, |s| s.parse().unwrap());
    println!(
        "{} at {:.1} MS/s, {seconds} s a point",
        order.name(),
        rate / 1e6
    );
    let mut cn = from;
    let mut k = 0u64;
    while (step > 0.0 && cn >= to - 1e-9) || (step < 0.0 && cn <= to + 1e-9) {
        let opts = SimOptions {
            order,
            sample_rate: rate,
            cn_db: Some(cn),
            cfo_hz: 60_000.0,
            clock_ppm: 30.0,
            seconds,
            seed: 100 + k,
            ..SimOptions::default()
        };
        let mut x: Vec<Iq> = Vec::new();
        generate::<()>(&opts, &mut TestStream::default(), |b| {
            x.extend_from_slice(b);
            Ok(())
        })
        .unwrap();
        let cfg = Config {
            sample_rate: rate,
            symbol_rate: opts.symbol_rate,
            // 64 and 256-QAM are found blind; the others are set.
            order: (!matches!(order, Order::Qam64 | Order::Qam256)).then_some(order),
            inverted: None,
        };
        let mut rx = Receiver::new(cfg);
        let mut ts = Vec::new();
        let t0 = Instant::now();
        for b in x.chunks(131_072) {
            rx.push(b, &mut ts);
        }
        let cpu = t0.elapsed().as_secs_f64() / seconds;
        let s = rx.status();
        let pk = ts.as_chunks::<TS_LEN>().0;
        let counters: Vec<u32> = pk
            .iter()
            .filter_map(|p| check_test_payload(&p[..]))
            .collect();
        // Test packets lost after the first good one: gaps in the counter.
        let lost: u64 = counters
            .windows(2)
            .map(|w| u64::from(w[1].wrapping_sub(w[0]).saturating_sub(1)))
            .sum();
        let flagged = pk.iter().filter(|p| p[1] & 0x80 != 0).count();
        let lock = if s.stage == Stage::Locked {
            "locked"
        } else {
            "no lock"
        };
        println!(
            "C/N {cn:5.1} dB: {lock:7} {} MER {:5.1} dB · RS {} fixed {} lost · packets {} good {} lost {} flagged · CPU {:.2} s/s",
            s.order.map_or("-", Order::name),
            s.mer_db,
            s.outer.corrected,
            s.outer.uncorrectable,
            counters.len(),
            lost,
            flagged,
            cpu
        );
        cn -= step;
        k += 1;
    }
}
