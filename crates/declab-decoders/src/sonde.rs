// made by CasualArclamp
//! Radiosondes, the transmitters under weather balloons (400–406 MHz):
//! Vaisala RS41, Meteomodem M10 and M20, all listened for at once on one
//! channel. The receiver is `crates/declab-sonde`; this file wraps it.
//!
//! Scopes: "Symbols" is the last frame's soft symbols, "Altitude" the
//! height (up the side) against time (across, the whole flight so far).
//! The card is the last sonde heard; every sonde is in [`Sink::devices`];
//! every frame goes to the log.

use std::collections::VecDeque;

use declab_api::{
    Block, Card, Command, Decoder, DecoderFactory, DecoderInfo, Devices, Family, Gauge,
    HeardDevice, InputSpec, Iq, Lock, Sink,
};
use declab_sonde::receiver::{BANDWIDTH_HZ, RATE};
use declab_sonde::{Receiver, Reception, Telemetry};

/// Frames kept on the card.
const RECENT: usize = 5;
/// A sonde sends a frame a second: it is live, and the card locked, while
/// they come this recently.
const LIVE_S: f64 = 5.0;
/// Points of the "Altitude" scope: older ones are thinned out beyond this.
const ALTITUDES: usize = 2000;

pub struct Factory;

impl DecoderFactory for Factory {
    fn info(&self) -> DecoderInfo {
        DecoderInfo {
            id: "sonde",
            name: "Radiosondes",
            family: Family::Other,
            standard: "Vaisala RS41, Meteomodem M10/M20",
            summary: "Weather balloons on 400–406 MHz: position, height, temperature, humidity",
        }
    }

    fn input(&self, _source_rate: f64) -> InputSpec {
        InputSpec {
            sample_rate: Some(RATE),
            bandwidth_hz: BANDWIDTH_HZ,
            block_len: 4_800,
        }
    }

    fn create(&self) -> Box<dyn Decoder> {
        Box::new(Sonde::default())
    }

    fn default_scope(&self) -> &'static str {
        "Symbols"
    }
}

struct Sonde {
    rx: Receiver,
    new: Vec<Reception>,
    /// The sondes heard, and the model and serial each goes by.
    heard: Vec<HeardDevice>,
    heard_dirty: bool,
    latest: Option<Reception>,
    recent: VecDeque<(String, String)>,
    /// Time and height of the sonde on the card.
    altitudes: Vec<(f64, f64)>,
    now_s: f64,
    since_s: f64,
    /// Stream time at which the receiver was last started.
    rx_from_s: f64,
    since_report: usize,
    reports: u64,
}

impl Default for Sonde {
    fn default() -> Self {
        Sonde {
            rx: Receiver::new(RATE),
            new: Vec::new(),
            heard: Vec::new(),
            heard_dirty: true,
            latest: None,
            recent: VecDeque::new(),
            altitudes: Vec::new(),
            now_s: 0.0,
            since_s: 0.0,
            rx_from_s: 0.0,
            since_report: 0,
            reports: 0,
        }
    }
}

/// The measurements in one line: place, height, weather.
fn readings(t: &Telemetry) -> String {
    let mut v = Vec::new();
    if let (Some(lat), Some(lon)) = (t.lat, t.lon) {
        v.push(format!("{lat:.5}, {lon:.5}"));
    } else if t.encrypted {
        v.push("encrypted".into());
    } else {
        v.push("no GPS fix".into());
    }
    if let Some(a) = t.altitude_m {
        v.push(format!("{a:.0} m"));
    }
    if let Some(c) = t.climb_ms {
        v.push(format!("{c:+.1} m/s"));
    }
    if let Some(c) = t.temperature_c {
        v.push(format!("{c:.1} °C"));
    }
    if let Some(h) = t.humidity_pct {
        v.push(format!("{h:.0} %"));
    }
    v.join("  ")
}

/// Everything a frame said, labelled.
fn fields(t: &Telemetry) -> Vec<(String, String)> {
    let mut v = Vec::new();
    let mut put = |k: &str, x: Option<String>| {
        if let Some(x) = x {
            v.push((k.to_string(), x));
        }
    };
    put("time", t.time.as_ref().map(|s| format!("{s} UTC")));
    put(
        "position",
        t.lat
            .zip(t.lon)
            .map(|(lat, lon)| format!("{lat:.5}, {lon:.5}")),
    );
    put("altitude", t.altitude_m.map(|a| format!("{a:.0} m")));
    put("climb", t.climb_ms.map(|c| format!("{c:+.1} m/s")));
    put(
        "speed",
        t.speed_ms.map(|s| format!("{s:.1} m/s ({:.0} km/h)", s * 3.6)),
    );
    put("heading", t.heading_deg.map(|h| format!("{h:.0}°")));
    put("temperature", t.temperature_c.map(|c| format!("{c:.1} °C")));
    put("humidity", t.humidity_pct.map(|h| format!("{h:.0} %")));
    put("pressure", t.pressure_hpa.map(|p| format!("{p:.1} hPa")));
    put("satellites", t.satellites.map(|n| n.to_string()));
    put("battery", t.battery_v.map(|b| format!("{b:.1} V")));
    put(
        "set to",
        t.tx_khz.map(|f| format!("{:.2} MHz", f64::from(f) / 1e3)),
    );
    // Temperature and humidity wait for some of it.
    put(
        "calibration",
        t.calibration
            .filter(|&n| n < 51)
            .map(|n| format!("{n} of 51 parts")),
    );
    v
}

impl Sonde {
    fn take_frames(&mut self, centre_hz: f64, out: &mut Sink) {
        for r in std::mem::take(&mut self.new) {
            let t = &r.telemetry;
            let at_s = self.rx_from_s + r.at_s;
            let rf = centre_hz + r.offset_hz;
            let line = readings(t);
            out.log(format!(
                "{:.3} MHz  {} {}  #{}  {}{line}",
                rf / 1e6,
                t.model,
                t.serial,
                t.frame,
                t.time.as_ref().map_or(String::new(), |s| format!("{s}  ")),
            ));
            self.recent
                .push_front((format!("{} #{}", t.serial, t.frame), line.clone()));
            self.recent.truncate(RECENT);

            if self
                .latest
                .as_ref()
                .is_some_and(|l| l.telemetry.serial != t.serial)
            {
                self.altitudes.clear();
            }
            if let Some(a) = t.altitude_m {
                self.altitudes.push((at_s, a));
                if self.altitudes.len() > ALTITUDES {
                    // Every other one of the older half.
                    let mut i = 0;
                    self.altitudes.retain(|_| {
                        i += 1;
                        i > ALTITUDES / 2 || i % 2 == 0
                    });
                }
            }

            let i = match self.heard.iter().position(|d| d.id == t.serial) {
                Some(i) => i,
                None => {
                    self.heard.push(HeardDevice {
                        kind: "Radiosonde".into(),
                        id: t.serial.clone(),
                        first_s: at_s,
                        ..Default::default()
                    });
                    self.heard.len() - 1
                }
            };
            let d = &mut self.heard[i];
            // An RS41 says which kind it is in its calibration, later on.
            d.model = t.model.clone();
            d.readings = line;
            d.fields = fields(t);
            d.count += 1;
            d.last_s = at_s;
            d.freq_hz = rf;
            d.snr_db = r.quality_db as f32;
            self.heard_dirty = true;
            self.latest = Some(r);
        }
    }

    fn report(&mut self, centre_hz: f64, out: &mut Sink) {
        let last_s = self.heard.iter().map(|d| d.last_s).reduce(f64::max);
        out.lock = match last_s {
            Some(t) if self.now_s - t < LIVE_S => Lock::Locked,
            Some(_) => Lock::Synced,
            None => Lock::Searching,
        };

        // The last frame, oldest symbol at the left.
        let s = &self.rx.symbols;
        let step = (s.len() / 1200).max(1);
        let n = s.len().max(2) as f32 - 1.0;
        out.scopes.push((
            "Symbols",
            s.iter()
                .enumerate()
                .step_by(step)
                .map(|(i, &v)| Iq::new(2.0 * i as f32 / n - 1.0, (0.6 * v).clamp(-1.5, 1.5)))
                .collect(),
        ));
        let a = &self.altitudes;
        if let (Some(first), Some(last)) = (a.first(), a.last()) {
            let span = (last.0 - first.0).max(1.0);
            let (lo, hi) = a
                .iter()
                .fold((f64::MAX, f64::MIN), |(l, h), p| (l.min(p.1), h.max(p.1)));
            let range = (hi - lo).max(10.0);
            out.scopes.push((
                "Altitude",
                a.iter()
                    .map(|&(t, h)| {
                        Iq::new(
                            (2.0 * (t - first.0) / span - 1.0) as f32,
                            (1.6 * (h - lo) / range - 0.8) as f32,
                        )
                    })
                    .collect(),
            ));
        }

        out.measure("Frames", self.rx.frames as f64, "");
        out.measure("Sondes", self.heard.len() as f64, "");
        let pair = |k: &str, v: String| (k.to_string(), v);
        let (title, headline, gauge, mut details) = match &self.latest {
            Some(r) => {
                let t = &r.telemetry;
                let headline = match t.altitude_m {
                    Some(a) => format!("{a:.0} m"),
                    None if t.encrypted => "encrypted".into(),
                    None => "no GPS fix".into(),
                };
                let gauge = Gauge {
                    label: "Signal".into(),
                    value_db: r.quality_db as f32,
                    need_db: None,
                    need_label: String::new(),
                    range: (0.0, 25.0),
                };
                let mut d = fields(t);
                d.push(pair(
                    "frequency",
                    format!("{:.3} MHz", (centre_hz + r.offset_hz) / 1e6),
                ));
                d.push(pair("deviation", format!("{:.1} kHz", r.deviation_hz / 1e3)));
                if t.corrected > 0 {
                    d.push(pair("bytes corrected", t.corrected.to_string()));
                }
                (
                    format!("{} · {}", t.model, t.serial),
                    headline,
                    Some(gauge),
                    d,
                )
            }
            None => (
                "Radiosondes · RS41, M10, M20".to_string(),
                "listening".to_string(),
                None,
                Vec::new(),
            ),
        };
        details.push(pair("frames", self.rx.frames.to_string()));
        out.card = Some(Card {
            title,
            headline,
            gauge,
            details,
            text: self.recent.iter().cloned().collect(),
        });

        // When it changes, and each second for the "live" marks.
        self.reports += 1;
        if self.heard_dirty || self.reports.is_multiple_of(10) {
            self.heard_dirty = false;
            for d in &mut self.heard {
                d.live = self.now_s - d.last_s < LIVE_S;
            }
            let mut devices = self.heard.clone();
            devices.sort_by(|a, b| b.last_s.total_cmp(&a.last_s));
            out.devices = Some(Devices {
                now_s: self.now_s,
                since_s: self.since_s,
                devices,
            });
        }
    }
}

impl Decoder for Sonde {
    fn process(&mut self, block: &Block<'_>, out: &mut Sink) {
        if block.dropped_before > 0 {
            // A hole in the stream: the frame it fell in is lost, and the
            // receiver's clock starts again. The calibration is kept.
            self.rx.restart();
        }
        let start_s = block.first_sample as f64 / block.tuning.sample_rate;
        if self.rx.is_empty() {
            self.rx_from_s = start_s;
        }
        self.rx.process(block.iq, &mut self.new);
        self.now_s = start_s + block.iq.len() as f64 / block.tuning.sample_rate;
        self.take_frames(block.tuning.center_hz, out);
        self.since_report += block.iq.len();
        if self.since_report as f64 >= block.tuning.sample_rate / 10.0 {
            self.since_report = 0;
            self.report(block.tuning.center_hz, out);
        }
    }

    fn command(&mut self, _cmd: Command, _out: &mut Sink) {}

    fn reset(&mut self) {
        let now_s = self.now_s;
        *self = Sonde {
            now_s,
            since_s: now_s,
            ..Sonde::default()
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use declab_api::Tuning;
    use declab_sonde::sim::{Air, Kind, flight};

    #[test]
    fn a_simulated_flight_is_listed_and_logged() {
        let air = Air {
            offset_hz: 1000.0,
            ..Air::default()
        };
        let mut iq = flight(Kind::Rs41, 8, &air);
        iq.extend(flight(Kind::M20, 4, &air));
        let mut d = Sonde::default();
        let mut sink = Sink::default();
        let (mut logs, mut devices, mut card) = (Vec::new(), None, None);
        for (i, chunk) in iq.chunks(4_800).enumerate() {
            let block = Block {
                iq: chunk,
                tuning: Tuning {
                    center_hz: 402.7e6,
                    sample_rate: RATE,
                    generation: 0,
                },
                first_sample: (i * 4_800) as u64,
                dropped_before: 0,
                live: false,
            };
            d.process(&block, &mut sink);
            logs.append(&mut sink.log);
            devices = sink.devices.take().or(devices);
            card = sink.card.take().or(card);
            sink.clear();
        }
        assert_eq!(logs.len(), 12, "{logs:#?}");
        assert!(logs[0].starts_with("402.701 MHz  RS41 T0000001  #1000"), "{}", logs[0]);
        let devices = devices.unwrap().devices;
        assert_eq!(devices.len(), 2);
        assert_eq!((devices[0].model.as_str(), devices[0].count), ("M20", 4));
        assert_eq!((devices[1].id.as_str(), devices[1].count), ("T0000001", 8));
        // The time of the M20's first frame carries on from the RS41's.
        assert!((devices[0].first_s - 9.1).abs() < 0.05, "{}", devices[0].first_s);
        assert_eq!(card.unwrap().headline, "12015 m");
    }
}
