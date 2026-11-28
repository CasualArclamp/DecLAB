// made by CasualArclamp
//! A simulated DVB-C carrier for testing the `dvbc` decoder (EN 300 429),
//! written as cf32, or 8-bit IQ when OUT ends `.cs8`:
//!
//! ```text
//! cargo run --release -p declab-decoders --example dvbc_make -- OUT [QAM] [CN_DB] [SECONDS] [OFFSET_HZ] [PPM] [RATE] [SYMBOL_RATE] [TS] [inv]
//! QAM          16, 32, 64, 128 or 256 (default 64)
//! CN_DB        C/N, noise in the symbol rate's bandwidth (default 35; "-" for none)
//! SECONDS      default 4
//! OFFSET_HZ    carrier offset (default 50000)
//! PPM          the modulator's symbol clock error (default 20)
//! RATE         samples a second (default 10e6; 8e6 also works)
//! SYMBOL_RATE  default 6.9e6
//! TS           a transport stream file sent, looped, in place of the test
//!              packets ("-" for the test packets); it goes out at the
//!              channel's TS rate (printed), so make it constant-rate at that
//!              rate, e.g. `ffmpeg -i IN.ts -c copy -f mpegts -muxrate RATE OUT.ts`
//! inv          the spectrum turned over
//! ```
//!
//! The test packets (`decdvbt_mod::ts::TestStream`) carry a PAT, PMT, SDT
//! and NIT, and data packets the receiver can check one by one.

use std::io::Write;
use std::path::Path;

use decdvbc::Order;
use decdvbc::sim::{SimOptions, generate, ts_rate};
use decdvbt_mod::ts::{FileTs, TestStream, TsSource};

fn main() -> std::io::Result<()> {
    let a: Vec<String> = std::env::args().collect();
    let out = a.get(1).expect("OUT");
    let arg = |i: usize| a.get(i).map(String::as_str).filter(|s| *s != "-");
    let order = arg(2).map_or(Order::Qam64, |s| {
        Order::parse(s).expect("QAM: 16, 32, 64, 128 or 256")
    });
    let cn_db: Option<f64> = if a.get(3).map(String::as_str) == Some("-") {
        None
    } else {
        Some(arg(3).map_or(35.0, |s| s.parse().unwrap()))
    };
    let opts = SimOptions {
        order,
        cn_db,
        seconds: arg(4).map_or(4.0, |s| s.parse().unwrap()),
        cfo_hz: arg(5).map_or(50_000.0, |s| s.parse().unwrap()),
        clock_ppm: arg(6).map_or(20.0, |s| s.parse().unwrap()),
        sample_rate: arg(7).map_or(10e6, |s| s.parse().unwrap()),
        symbol_rate: arg(8).map_or(6.9e6, |s| s.parse().unwrap()),
        inverted: a.iter().skip(2).any(|s| s == "inv"),
        ..SimOptions::default()
    };
    let mut ts: Box<dyn TsSource> = match arg(9).filter(|s| *s != "inv") {
        Some(p) => Box::new(FileTs::open(Path::new(p)).map_err(std::io::Error::other)?),
        None => Box::new(TestStream::default()),
    };
    eprintln!("TS rate {:.0} bit/s", ts_rate(order, opts.symbol_rate));
    let cs8 = out.ends_with(".cs8");
    // cs8: full scale at 4 × the RMS of carrier and noise, room for peaks.
    let noise = opts.cn_db.map_or(0.0, |cn| {
        opts.sample_rate / (opts.symbol_rate * 10f64.powf(cn / 10.0))
    });
    let k = 127.0 / (4.0 * opts.level * (1.0 + noise as f32).sqrt());
    let mut file = std::io::BufWriter::new(std::fs::File::create(out)?);
    let mut bytes = Vec::new();
    generate(&opts, ts.as_mut(), |b| {
        bytes.clear();
        for y in b {
            if cs8 {
                let q = |v: f32| (v * k).round().clamp(-127.0, 127.0) as i8 as u8;
                bytes.extend_from_slice(&[q(y.re), q(y.im)]);
            } else {
                bytes.extend_from_slice(&y.re.to_le_bytes());
                bytes.extend_from_slice(&y.im.to_le_bytes());
            }
        }
        file.write_all(&bytes)
    })?;
    file.flush()?;
    eprintln!(
        "wrote {out}: {}, {:.3} MBd, {} s, C/N {}, offset {} Hz, clock {} ppm, {} S/s{}",
        order.name(),
        opts.symbol_rate / 1e6,
        opts.seconds,
        opts.cn_db.map_or("none".into(), |c| format!("{c} dB")),
        opts.cfo_hz,
        opts.clock_ppm,
        opts.sample_rate,
        if opts.inverted {
            ", spectrum inverted"
        } else {
            ""
        }
    );
    Ok(())
}
