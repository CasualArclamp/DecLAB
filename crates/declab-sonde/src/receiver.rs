// made by CasualArclamp
//! One channel, listened to for every sonde at once.

use declab_core::Iq;

use crate::demod::{Finder, Hit, Spec};
use crate::{Telemetry, meteomodem, rs41};

/// The channel rate and width to feed: ten samples an RS41 symbol, five an
/// M10 chip.
pub const RATE: f64 = 48_000.0;
pub const BANDWIDTH_HZ: f64 = 24_000.0;

/// A frame received.
#[derive(Debug, Clone)]
pub struct Reception {
    pub telemetry: Telemetry,
    /// Seconds from the first sample to the frame's start.
    pub at_s: f64,
    /// Where the signal is, from the channel's centre, and its deviation.
    pub offset_hz: f64,
    pub deviation_hz: f64,
    /// From the soft bits' spread, dB: over about 10 is a clean signal.
    pub quality_db: f64,
}

/// The M10's sync word: the bits 0…0 11… before its first byte, as chips
/// (rs1729's `rawheader`). Its last pair is a '1', which the first bit is
/// coded against.
pub const M10_SYNC: &str = "10011001100110010100110010011001";

pub struct Receiver {
    rate: f64,
    rs41: Finder,
    m10: Finder,
    parser: rs41::Parser,
    /// The soft symbols of the last frame, ±1 on average, for a plot.
    pub symbols: Vec<f32>,
    /// Sync words seen, frames read.
    pub syncs: u64,
    pub frames: u64,
}

impl Receiver {
    pub fn new(rate: f64) -> Self {
        Receiver {
            rate,
            rs41: Finder::new(
                Spec {
                    baud: 4800.0,
                    sync: rs41::SYNC,
                    threshold: 0.6,
                    manchester: false,
                    lowpass_hz: Some(6500.0),
                },
                rate,
            ),
            m10: Finder::new(
                Spec {
                    baud: 9608.0, // 9616 for the M10, 9600 for the M20
                    sync: M10_SYNC,
                    threshold: 0.75,
                    manchester: true,
                    lowpass_hz: None,
                },
                rate,
            ),
            parser: rs41::Parser::default(),
            symbols: Vec::new(),
            syncs: 0,
            frames: 0,
        }
    }

    /// Whether nothing has come since the start (or [`restart`](Self::restart)).
    pub fn is_empty(&self) -> bool {
        self.rs41.iq.is_empty() && self.rs41.dropped == 0
    }

    /// Start again after a hole in the samples, keeping the calibrations.
    pub fn restart(&mut self) {
        self.rs41.reset();
        self.m10.reset();
    }

    pub fn reset(&mut self) {
        self.restart();
        self.parser.clear();
        self.symbols.clear();
        self.syncs = 0;
        self.frames = 0;
    }

    pub fn process(&mut self, iq: &[Iq], out: &mut Vec<Reception>) {
        self.rs41.push(iq);
        while let Some(mut hit) = self.rs41.find() {
            let Some(got) = self.read_rs41(&mut hit) else {
                break; // the rest of the frame has not come yet
            };
            self.done(hit, got, 0, out);
        }
        self.rs41.trim();

        self.m10.push(iq);
        while let Some(mut hit) = self.m10.find() {
            let Some(got) = self.read_m10(&mut hit) else {
                break;
            };
            self.done(hit, got, 1, out);
        }
        self.m10.trim();
    }

    /// `None`: wait for more. `Some(None)`: not a frame.
    #[allow(clippy::type_complexity)]
    fn read_rs41(&mut self, hit: &mut Hit) -> Option<Option<(Telemetry, Vec<f32>, usize)>> {
        let bits = rs41::FRAME * 8;
        if !self.rs41.has(hit, bits) {
            return None;
        }
        // The deviation is about 2.4 kHz.
        if !(1200.0..4000.0).contains(&hit.deviation_hz) {
            return Some(None);
        }
        let soft = self.rs41.soft_bits(hit, 0, bits);
        // 0xF0 at 0x38 (0x0F for the standard frame), by majority.
        let long: f32 = soft[0x38 * 8..0x39 * 8]
            .iter()
            .enumerate()
            .map(|(i, &s)| {
                let s = if rs41::MASK[0x38] >> i & 1 == 1 { -s } else { s };
                if i < 4 { -s } else { s }
            })
            .sum();
        if long > 0.0 {
            let bits = rs41::LONG_FRAME * 8;
            if !self.rs41.has(hit, bits) {
                return None;
            }
            let soft = self.rs41.soft_bits(hit, 0, bits);
            if let Some(t) = self.parser.frame(&soft) {
                return Some(Some((t, soft, bits)));
            }
        }
        Some(self.parser.frame(&soft).map(|t| (t, soft, bits)))
    }

    #[allow(clippy::type_complexity)]
    fn read_m10(&mut self, hit: &mut Hit) -> Option<Option<(Telemetry, Vec<f32>, usize)>> {
        let sync = M10_SYNC.len();
        if !self.m10.has(hit, sync + 16 * meteomodem::MAX_LEN) {
            return None;
        }
        if !(1000.0..9000.0).contains(&hit.deviation_hz.abs()) {
            return Some(None);
        }
        let read = |hit: &mut Hit, bytes: usize| {
            let soft = self.m10.soft_bits(hit, sync, 8 * bytes);
            let mut last = true;
            let f: Vec<u8> = soft
                .as_chunks::<8>()
                .0
                .iter()
                .map(|b| {
                    b.iter().fold(0, |v, &s| {
                        // A 1 is no change (differential coding).
                        let bit = s > 0.0;
                        let one = bit == last;
                        last = bit;
                        v << 1 | u8::from(one)
                    })
                })
                .collect();
            (f, soft)
        };
        // Length and type first: most false syncs end here.
        let (head, _) = read(&mut hit.clone(), 2);
        let Some(n) = meteomodem::frame_len(head[0], head[1]) else {
            return Some(None);
        };
        let (f, soft) = read(hit, n);
        Some(
            meteomodem::check(&f)
                .then(|| meteomodem::parse(&f))
                .flatten()
                .map(|t| (t, soft, sync + 16 * n)),
        )
    }

    fn done(
        &mut self,
        hit: Hit,
        got: Option<(Telemetry, Vec<f32>, usize)>,
        chain: usize,
        out: &mut Vec<Reception>,
    ) {
        let f = if chain == 0 {
            &mut self.rs41
        } else {
            &mut self.m10
        };
        self.syncs += 1;
        let Some((telemetry, mut soft, symbols)) = got else {
            f.advance(&hit, 1);
            return;
        };
        let at_s = (f.dropped as f64 + hit.start) / self.rate;
        f.advance(&hit, symbols);
        self.frames += 1;
        let n = soft.len() as f32;
        let mean = soft.iter().map(|s| s.abs()).sum::<f32>() / n;
        let var = soft.iter().map(|s| (s.abs() - mean).powi(2)).sum::<f32>() / n;
        soft.iter_mut().for_each(|s| *s /= mean.max(1e-20));
        self.symbols = soft;
        out.push(Reception {
            telemetry,
            at_s,
            offset_hz: hit.offset_hz,
            deviation_hz: hit.deviation_hz.abs(),
            quality_db: 10.0 * f64::from(mean * mean / var.max(1e-20)).log10(),
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::{self, Air};

    fn receive(iq: &[Iq]) -> Vec<Reception> {
        let mut rx = Receiver::new(RATE);
        let mut out = Vec::new();
        for c in iq.chunks(4_800) {
            rx.process(c, &mut out);
        }
        out
    }

    #[test]
    fn a_flight_of_each_sonde_decodes() {
        for kind in sim::Kind::ALL {
            let air = Air {
                cn_db: 15.0,
                offset_hz: 1300.0,
                ppm: 40.0,
                ..Air::default()
            };
            let got = receive(&sim::flight(kind, 10, &air));
            assert_eq!(got.len(), 10, "{kind:?}");
            for (i, r) in got.iter().enumerate() {
                let want = sim::state(i);
                let t = &r.telemetry;
                assert_eq!(t.serial, kind.serial(), "{kind:?}");
                assert!((t.lat.unwrap() - want.lat).abs() < 1e-5, "{t:?}");
                assert!((t.lon.unwrap() - want.lon).abs() < 1e-5, "{t:?}");
                assert!((t.altitude_m.unwrap() - want.alt).abs() < 0.1, "{t:?}");
                assert!((t.speed_ms.unwrap() - 15.0).abs() < 0.05, "{t:?}");
                assert!((t.climb_ms.unwrap() - 5.0).abs() < 0.05, "{t:?}");
                assert!((r.offset_hz - 1300.0).abs() < 60.0, "{r:?}");
            }
        }
    }

    #[test]
    fn an_rs41s_calibration_gives_its_measurements() {
        let got = receive(&sim::flight(sim::Kind::Rs41, 51, &Air::default()));
        assert!((got[0].deviation_hz - 2400.0).abs() < 250.0, "{:?}", got[0]);
        let t = &got.last().unwrap().telemetry;
        assert_eq!((t.model.as_str(), t.tx_khz), ("RS41-SG", Some(402_700)));
        assert!((t.temperature_c.unwrap() - sim::TEMPERATURE).abs() < 0.1, "{t:?}");
    }

    #[test]
    fn an_inverted_m10_decodes() {
        let iq: Vec<Iq> = sim::flight(sim::Kind::M10, 3, &Air::default())
            .iter()
            .map(|s| s.conj())
            .collect();
        assert_eq!(receive(&iq).len(), 3);
    }

    #[test]
    fn noise_makes_no_frames() {
        let iq = sim::noise(120 * RATE as usize, 1.0, 9);
        assert_eq!(receive(&iq).len(), 0);
    }

    /// Frames of 30 against C/N in the signal's bandwidth (see `sim`).
    #[test]
    #[ignore = "prints a table"]
    fn sensitivity() {
        for kind in sim::Kind::ALL {
            for cn_db in [5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0] {
                let air = Air { cn_db, offset_hz: 700.0, ppm: 20.0, ..Air::default() };
                let iq = sim::flight(kind, 30, &air);
                let mut rx = Receiver::new(RATE);
                let mut out = Vec::new();
                rx.process(&iq, &mut out);
                println!("{kind:?} {cn_db} dB: {} of 30 ({} syncs)", out.len(), rx.syncs);
            }
        }
    }
}
