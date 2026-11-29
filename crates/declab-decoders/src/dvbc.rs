// made by CasualArclamp
//! DVB-C (EN 300 429): DecDVB-T's cable receiver (`decdvbt_rx::dvbc`,
//! tried on a live cable network) as a DecLAB decoder. Its transport stream
//! goes out as `Sink::ts` and through `decdvbt_ts::TsAnalyser`, as DVB-T's
//! does, so the services, their now/next and the player work the same.
//!
//! The decoder takes the radio's own samples (`InputSpec::sample_rate:
//! None`); the receiver takes them to two samples a symbol itself (a
//! half-band filter first where the rate allows). Found from the signal
//! unless set: the symbol rate (the cyclostationary line of |x|² within the
//! channel's width), the constellation (16 to 256-QAM, by the MER above
//! each order's floor) and the spectrum's sense. A lock needs Reed-Solomon
//! blocks that correct. The HackRF's DC spike must be gone first (the
//! host's front end takes it off); at 10 MS/s the HackRF's own filter cuts
//! a cable channel's edges, 20 MS/s does not.

use decdvbt_core::dvbc::Qam as Order;
use decdvbt_rx::dvbc::{DvbcAuto, DvbcState};
use decdvbt_ts::TsAnalyser;
use declab_api::{
    Block, Card, Command, Decoder, DecoderFactory, DecoderInfo, Family, Gauge, InputSpec, Lock,
    Service, Sink,
};

use crate::dvbt::ts_services;

/// The card and measurements, this often (seconds).
const REPORT_S: f64 = 1.0 / 30.0;
/// The services list from the TS tables, this often.
const SERVICES_S: f64 = 1.0;
/// The common symbol rates, for the panel.
pub const COMMON_SYMBOL_RATES: [f64; 4] = [6.9e6, 6.875e6, 6.952e6, 5.217e6];

pub struct Factory;

impl DecoderFactory for Factory {
    fn info(&self) -> DecoderInfo {
        DecoderInfo {
            id: "dvbc",
            name: "DVB-C",
            family: Family::Cable,
            standard: "EN 300 429",
            summary: "Cable TV: 16 to 256-QAM; symbol rate, constellation and spectrum found blind",
        }
    }

    fn input(&self, _source_rate: f64) -> InputSpec {
        // An 8 MHz cable channel; the radio's samples, untouched.
        InputSpec {
            sample_rate: None,
            bandwidth_hz: 8.0e6,
            block_len: 131_072,
        }
    }

    fn create(&self) -> Box<dyn Decoder> {
        Box::new(Dvbc::default())
    }

    #[cfg(feature = "ui")]
    fn panel(&self) -> Option<Box<dyn declab_api::Panel>> {
        Some(Box::new(panel::DvbcPanel::default()))
    }
}

/// A constellation as the setting spells it: "auto", "16" ... "256".
fn parse_order(v: &str) -> Option<Option<Order>> {
    if v == "auto" {
        Some(None)
    } else {
        Order::parse(v).map(Some)
    }
}

/// A symbol rate as the setting spells it, Hz: "" or "auto" for found.
fn parse_rate(v: &str) -> Option<Option<f64>> {
    if v.is_empty() || v == "auto" {
        Some(None)
    } else {
        v.parse::<f64>().ok().filter(|&r| r >= 1e5).map(Some)
    }
}

struct Dvbc {
    symbol_rate: Option<f64>,
    order: Option<Order>,
    rx: Option<DvbcAuto>,
    ts: Vec<u8>,
    analyser: TsAnalyser,
    samples: u64,
    rate: f64,
    report_at: u64,
    services_at: u64,
    ts_bytes: u64,
    stream_mbps: Option<f64>,
    last_services: Vec<Service>,
}

impl Default for Dvbc {
    fn default() -> Self {
        Dvbc {
            symbol_rate: None,
            order: None,
            rx: None,
            ts: Vec::new(),
            analyser: TsAnalyser::default(),
            samples: 0,
            rate: 0.0,
            report_at: 0,
            services_at: 0,
            ts_bytes: 0,
            stream_mbps: None,
            last_services: Vec::new(),
        }
    }
}

fn kv(k: &str, v: String) -> (String, String) {
    (k.to_string(), v)
}

impl Dvbc {
    fn report(&mut self, out: &mut Sink) {
        let Some(rx) = &self.rx else { return };
        let s = rx.status();
        out.lock = match s.state {
            DvbcState::Locked => Lock::Locked,
            DvbcState::Carrier => Lock::Synced,
            DvbcState::Searching | DvbcState::Equalising => Lock::Searching,
        };
        let order = s.qam.map_or("–", Order::name);
        let headline = match s.state {
            DvbcState::Searching => "finding the symbol rate".to_string(),
            DvbcState::Equalising => "opening the eye".to_string(),
            DvbcState::Carrier => format!("trying {order}"),
            DvbcState::Locked => order.to_string(),
        };
        let decided = matches!(s.state, DvbcState::Carrier | DvbcState::Locked);
        let how = |set: bool| if set { "" } else { " (auto)" };
        let mut details = Vec::new();
        if s.symbol_rate > 0.0 {
            details.push(kv(
                "symbol rate",
                format!(
                    "{:.4} MBd{}",
                    s.symbol_rate / 1e6,
                    how(self.symbol_rate.is_some())
                ),
            ));
        }
        details.push(kv(
            "constellation",
            format!("{order}{}", how(self.order.is_some())),
        ));
        if s.symbol_rate > 0.0 && self.rate < s.symbol_rate * 1.15 {
            details.push(kv(
                "sample rate",
                format!("{:.2} MS/s: too low for this rate", self.rate / 1e6),
            ));
        }
        if decided {
            details.push(kv(
                "spectrum",
                format!("{} (auto)", if s.inverted { "inverted" } else { "normal" }),
            ));
            details.push(kv("MER", format!("{:.1} dB", s.mer_db)));
            details.push(kv("carrier offset", format!("{:+.2} kHz", s.cfo_hz / 1e3)));
            details.push(kv("clock", format!("{:+.1} ppm", s.sco_ppm)));
        }
        if s.state == DvbcState::Locked {
            let o = &s.outer;
            if let Some(r) = self.stream_mbps {
                details.push(kv("stream", format!("{r:.2} Mbit/s")));
            }
            details.push(kv(
                "RS blocks",
                format!(
                    "{} fixed · {} lost",
                    o.corrected + o.uncorrectable,
                    o.uncorrectable
                ),
            ));
            details.push(kv("before RS", format!("{:.1e} BER", o.pre_rs_ber())));
            out.measure("MER", f64::from(s.mer_db), "dB");
        }
        out.card = Some(Card {
            title: if s.symbol_rate > 0.0 {
                format!("DVB-C · {:.3} MBd", s.symbol_rate / 1e6)
            } else {
                "DVB-C".into()
            },
            headline,
            gauge: decided.then(|| Gauge {
                label: "MER".into(),
                value_db: s.mer_db,
                need_db: s.qam.map(|q| q.required_es_n0_db() as f32),
                need_label: "QEF".into(),
                range: (10.0, 45.0),
            }),
            details,
            text: Vec::new(),
        });
        if let Some(r) = rx.receiver() {
            out.constellation.extend_from_slice(&r.scope());
        }
    }
}

impl Decoder for Dvbc {
    fn process(&mut self, block: &Block<'_>, out: &mut Sink) {
        let rate = block.tuning.sample_rate;
        if self.rate != rate {
            self.rate = rate;
            self.rx = None;
        }
        let (symbol_rate, order) = (self.symbol_rate, self.order);
        // The channel is the block's centre (the host tunes or shifts it there).
        let rx = self
            .rx
            .get_or_insert_with(|| DvbcAuto::new(rate, 0.0, symbol_rate, order));
        let before = rx.status();
        self.ts.clear();
        rx.push(block.iq);
        rx.take_ts(&mut self.ts);
        let now = rx.status();
        if now.state != before.state {
            out.log(format!(
                "{}{}",
                now.state.name(),
                if now.state == DvbcState::Locked {
                    format!(
                        ": {} at {:.4} MBd{}",
                        now.qam.map_or("?", Order::name),
                        now.symbol_rate / 1e6,
                        if now.inverted {
                            ", spectrum inverted"
                        } else {
                            ""
                        }
                    )
                } else {
                    String::new()
                }
            ));
        }
        let (packets, _) = self.ts.as_chunks::<188>();
        for p in packets {
            self.analyser.packet(p);
            out.ts.push(*p);
        }
        self.ts_bytes += self.ts.len() as u64;
        self.samples += block.iq.len() as u64;
        let every = |s: f64| (s * rate) as u64;
        if self.samples - self.report_at >= every(REPORT_S) {
            self.report_at = self.samples;
            self.report(out);
        }
        let since = self.samples - self.services_at;
        if since >= every(SERVICES_S) {
            self.services_at = self.samples;
            self.stream_mbps = Some(self.ts_bytes as f64 * 8.0 / (since as f64 / rate) / 1e6);
            self.ts_bytes = 0;
            ts_services(&mut self.analyser, &mut self.last_services, out);
        }
    }

    fn command(&mut self, cmd: Command, out: &mut Sink) {
        let Command::Set { key, value } = cmd else {
            return;
        };
        let value = value.trim();
        match key.as_str() {
            "symbol_rate" => {
                // Hz; empty or "auto": found from the signal.
                let Some(r) = parse_rate(value) else { return };
                if r == self.symbol_rate {
                    return;
                }
                self.symbol_rate = r;
                out.log(r.map_or("symbol rate: found from the signal".into(), |r| {
                    format!("symbol rate: {:.3} MBd", r / 1e6)
                }));
            }
            "qam" => {
                let Some(o) = parse_order(value) else { return };
                if o == self.order {
                    return;
                }
                self.order = o;
                out.log(format!(
                    "constellation: {}",
                    o.map_or("found from the signal", Order::name)
                ));
            }
            // (The spectrum's sense is always found: an old "inversion"
            // setting is let be.)
            _ => return,
        }
        // A new setting: a new receiver, made with the next block.
        self.rx = None;
    }

    fn reset(&mut self) {
        // A retune: the receiver starts again; the TS tables are the new
        // multiplex's. The settings stay.
        let (symbol_rate, order) = (self.symbol_rate, self.order);
        *self = Dvbc::default();
        self.symbol_rate = symbol_rate;
        self.order = order;
    }
}

/// The DVB-C settings panel: symbol rate and constellation, each found
/// from the signal unless set.
#[cfg(feature = "ui")]
mod panel {
    use declab_api::{Command, Panel};
    use egui::Ui;

    use super::{COMMON_SYMBOL_RATES, Order, parse_order, parse_rate};

    #[derive(Default)]
    pub struct DvbcPanel {
        /// kBd, as typed; empty: found from the signal.
        rate: String,
        order: Option<Order>,
    }

    impl DvbcPanel {
        fn set(key: &str, value: String) -> Command {
            Command::Set {
                key: key.into(),
                value,
            }
        }

        /// The symbol rate in Hz for the decoder ("auto" when empty or not
        /// a number).
        fn rate_hz(&self) -> String {
            self.rate
                .trim()
                .parse::<f64>()
                .map_or("auto".into(), |k| format!("{}", k * 1e3))
        }

        fn order_value(&self) -> String {
            self.order
                .map_or("auto".into(), |o| (1u32 << o.bits()).to_string())
        }
    }

    impl Panel for DvbcPanel {
        fn ui(&mut self, ui: &mut Ui, commands: &mut Vec<Command>) {
            ui.horizontal(|ui| {
                ui.label("Symbol rate, kBd");
                let typed = ui
                    .add(
                        egui::TextEdit::singleline(&mut self.rate)
                            .desired_width(80.0)
                            .hint_text("auto"),
                    )
                    .lost_focus();
                let mut picked = false;
                ui.menu_button("▾", |ui| {
                    if ui.button("auto (found)").clicked() {
                        self.rate.clear();
                        picked = true;
                    }
                    for r in COMMON_SYMBOL_RATES {
                        if ui.button(format!("{} kBd", r / 1e3)).clicked() {
                            self.rate = format!("{}", r / 1e3);
                            picked = true;
                        }
                    }
                });
                if typed || picked {
                    commands.push(Self::set("symbol_rate", self.rate_hz()));
                }
            });
            ui.add_space(4.0);
            ui.label("Constellation");
            let label = |o: Option<Order>| o.map_or("auto (found)", Order::name);
            let before = self.order;
            egui::ComboBox::from_id_salt("dvbc_qam")
                .selected_text(label(self.order))
                .width(220.0)
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.order, None, label(None));
                    for o in Order::ALL {
                        ui.selectable_value(&mut self.order, Some(o), label(Some(o)));
                    }
                });
            if self.order != before {
                commands.push(Self::set("qam", self.order_value()));
            }
            ui.add_space(4.0);
            ui.label(egui::RichText::new("The spectrum's sense is always found.").weak());
        }

        fn settings(&self) -> Vec<Command> {
            vec![
                Self::set("symbol_rate", self.rate_hz()),
                Self::set("qam", self.order_value()),
            ]
        }

        fn restore(&mut self, key: &str, value: &str) {
            match key {
                "symbol_rate" => {
                    self.rate = parse_rate(value)
                        .flatten()
                        .map_or(String::new(), |hz| format!("{}", hz / 1e3));
                }
                "qam" => self.order = parse_order(value).flatten(),
                _ => {}
            }
        }
    }
}

#[cfg(test)]
mod tests {
    //! The decoder end to end on a simulated channel, fed as the host feeds
    //! it from a file. The signals are `decdvbc`'s simulator's: a modulator
    //! written apart from the receiver's own (DecDVB-T's).
    use super::*;
    use decdvbc::Order as SimOrder;
    use decdvbc::sim::{SimOptions, generate};
    use decdvbt_mod::ts::TestStream;
    use declab_api::Tuning;

    fn run(opts: &SimOptions, commands: &[(&str, &str)]) -> (Lock, usize, Option<Card>) {
        let mut x = Vec::new();
        generate::<()>(opts, &mut TestStream::default(), |b| {
            x.extend_from_slice(b);
            Ok(())
        })
        .unwrap();
        let mut d = Dvbc::default();
        let mut out = Sink::default();
        for (k, v) in commands {
            d.command(
                Command::Set {
                    key: (*k).into(),
                    value: (*v).into(),
                },
                &mut out,
            );
        }
        let (mut lock, mut packets, mut card) = (Lock::Searching, 0, None);
        for (k, b) in x.chunks(131_072).enumerate() {
            let mut out = Sink::default();
            let block = Block {
                iq: b,
                tuning: Tuning {
                    center_hz: 0.0,
                    sample_rate: opts.sample_rate,
                    generation: 0,
                },
                first_sample: (k * 131_072) as u64,
                dropped_before: 0,
                live: false,
            };
            d.process(&block, &mut out);
            if out.card.is_some() {
                lock = out.lock;
                card = out.card;
            }
            packets += out.ts.len();
        }
        (lock, packets, card)
    }

    #[test]
    fn finds_rate_constellation_and_sense_blind() {
        let opts = SimOptions {
            order: SimOrder::Qam256,
            symbol_rate: 6.875e6,
            cn_db: Some(36.0),
            cfo_hz: 30_000.0,
            clock_ppm: 15.0,
            inverted: true,
            seconds: 1.0,
            ..SimOptions::default()
        };
        let (lock, packets, card) = run(&opts, &[]);
        assert_eq!(lock, Lock::Locked);
        assert!(packets > 8000, "{packets} packets");
        let card = card.unwrap();
        assert_eq!(card.headline, "256-QAM");
        assert!(card.title.contains("6.875"), "{}", card.title);
        assert!(
            card.details
                .iter()
                .any(|(k, v)| k == "spectrum" && v.starts_with("inverted"))
        );
    }

    #[test]
    fn the_wrong_symbol_rate_set_does_not_lock() {
        let opts = SimOptions {
            order: SimOrder::Qam64,
            symbol_rate: 5.217e6,
            cn_db: Some(36.0),
            seconds: 0.3,
            ..SimOptions::default()
        };
        let (lock, packets, _) = run(&opts, &[("symbol_rate", "6900000")]);
        assert_ne!(lock, Lock::Locked);
        assert_eq!(packets, 0);
    }

    #[test]
    fn settings_parse() {
        assert_eq!(parse_order("auto"), Some(None));
        assert_eq!(parse_order("128"), Some(Some(Order::Qam128)));
        assert_eq!(parse_order("100"), None);
        assert_eq!(parse_rate(""), Some(None));
        assert_eq!(parse_rate("auto"), Some(None));
        assert_eq!(parse_rate("6875000"), Some(Some(6.875e6)));
        assert_eq!(parse_rate("x"), None);
    }
}
