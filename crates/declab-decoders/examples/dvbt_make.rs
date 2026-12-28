// made by CasualArclamp
//! A simulated DVB-T or DVB-T2 signal for testing the `dvbt` decoder, written
//! as cf32, or 8-bit IQ when OUT ends `.cs8`:
//!
//! ```text
//! cargo run --release -p declab-decoders --example dvbt_make -- OUT MODE [CN_DB] [SECONDS] [OFFSET_HZ] [PPM] [RATE] [TS]
//! MODE       DVB-T: qpsk-2/3-2k-1/32-250khz; DVB-T2: t2:2k-1/32-pp4-qpsk-2/3-short-rot-250khz
//!            (widths 125khz, 250khz, 333khz, 500khz, 1mhz, 1.7mhz, 5mhz to 8mhz)
//! CN_DB      C/N in the channel's width (default 25; "-" for none)
//! SECONDS    default 10
//! OFFSET_HZ  carrier offset (default 1000)
//! PPM        the modulator's clock error (default 5)
//! RATE       samples a second (default 2e6)
//! TS         a transport stream file sent, looped, in place of the test packets;
//!            it goes out at the channel's TS rate (printed)
//! ```

use std::io::Write;

use decdvbt_core::Iq;
use decdvbt_core::dvbt::Mode;
use decdvbt_mod::channel::Channel;
use decdvbt_mod::sim::{SimOptions, T2SimOptions, generate, generate_t2};
use decdvbt_mod::t2::T2Config;

fn main() -> Result<(), String> {
    let a: Vec<String> = std::env::args().collect();
    let out = a.get(1).ok_or("OUT MODE [CN_DB] [SECONDS] [OFFSET_HZ] [PPM] [RATE] [TS]")?;
    let mode = a.get(2).ok_or("MODE")?;
    let num = |i: usize, d: f64| a.get(i).map_or(Ok(d), |s| s.parse::<f64>().map_err(|e| format!("{s}: {e}")));
    let channel = Channel {
        cn_db: if a.get(3).is_some_and(|s| s == "-") { None } else { Some(num(3, 25.0)?) },
        cfo_hz: num(5, 1000.0)?,
        sco_ppm: num(6, 5.0)?,
        seed: 1,
        ..Default::default()
    };
    let (seconds, rate) = (num(4, 10.0)?, num(7, 2e6)?);
    let ts_file = a.get(8).map(Into::into);
    let cs8 = out.ends_with(".cs8");
    let mut file = std::io::BufWriter::new(std::fs::File::create(out).map_err(|e| format!("{out}: {e}"))?);
    let mut bytes = Vec::new();
    let sink = |b: &[Iq]| {
        bytes.clear();
        for y in b {
            if cs8 {
                bytes.extend([y.re, y.im].map(|v| (v * 127.0).round().clamp(-127.0, 127.0) as i8 as u8));
            } else {
                bytes.extend_from_slice(&y.re.to_le_bytes());
                bytes.extend_from_slice(&y.im.to_le_bytes());
            }
        }
        file.write_all(&bytes).map_err(|e| e.to_string())
    };
    let level_dbfs = -15.0;
    let (ts_rate, s) = if let Some(m) = mode.strip_prefix("t2:") {
        let cfg = T2Config::parse(m)?;
        let ts_rate = cfg.ts_rate_bps();
        let frames = (seconds / cfg.frame_s()).ceil() as usize;
        (ts_rate, generate_t2(&T2SimOptions { cfg, ts_file, frames, out_rate_hz: Some(rate), level_dbfs, channel }, sink)?)
    } else {
        let mode = Mode::parse(mode)?;
        let o = SimOptions { mode, cell_id: None, ts_file, seconds, out_rate_hz: Some(rate), level_dbfs, channel };
        (mode.bitrate_hp(), generate(&o, sink)?)
    };
    file.flush().map_err(|e| e.to_string())?;
    eprintln!("wrote {out}: {mode}, TS rate {ts_rate:.0} bit/s, {} samples at {rate} S/s, {} clipped", s.samples, s.clipped);
    Ok(())
}
