// made by CasualArclamp
//! DVB-C (EN 300 429): the receiver of `crates/decdvbc` as a DecLAB
//! decoder. Its transport stream goes out as `Sink::ts` and through
//! `decdvbt_ts::TsAnalyser`, as DVB-T's does, so the services, their
//! now/next and the player work the same.
//!
//! The decoder takes the radio's own samples (`InputSpec::sample_rate:
//! None`): the receiver's matched filter resamples to two samples a symbol
//! itself. The symbol rate must be set (6.900 MBd by default; 6.875, 6.952
//! and 5.217 MBd are also common in Europe). The constellation is found by
//! trying 64-QAM and then 256-QAM unless it is set, and the spectrum's
//! sense is found unless it is set.

use decdvbc::{Config, Order, Receiver, Stage};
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
/// The symbol rate when none is set: the most common in Europe.
pub const DEFAULT_SYMBOL_RATE: f64 = 6.9e6;

pub struct Factory;

impl DecoderFactory for Factory {
    fn info(&self) -> DecoderInfo {
        DecoderInfo {
            id: "dvbc",
            name: "DVB-C",
            family: Family::Cable,
            standard: "EN 300 429",
            summary: "Cable TV: 16 to 256-QAM, the constellation and the spectrum's sense found blind",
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

/// The spectrum's sense as the setting spells it: "auto", "normal",
/// "inverted".
fn parse_inversion(v: &str) -> Option<Option<bool>> {
    match v {
        "auto" => Some(None),
        "normal" | "off" | "0" => Some(Some(false)),
        "inverted" | "on" | "1" => Some(Some(true)),
        _ => None,
    }
}

struct Dvbc {
    symbol_rate: f64,
    order: Option<Order>,
    inverted: Option<bool>,
    rx: Option<Receiver>,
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
            symbol_rate: DEFAULT_SYMBOL_RATE,
            order: None,
            inverted: None,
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
    fn config(&self) -> Config {
        Config {
            sample_rate: self.rate,
            symbol_rate: self.symbol_rate,
            order: self.order,
            inverted: self.inverted,
        }
    }

    fn report(&mut self, out: &mut Sink) {
        let Some(rx) = &self.rx else { return };
        let s = rx.status();
        out.lock = match s.stage {
            Stage::Locked => Lock::Locked,
            Stage::Decision => Lock::Synced,
            Stage::Timing | Stage::Blind => Lock::Searching,
        };
        let order = s.order.map_or("–", Order::name);
        let headline = match s.stage {
            Stage::Timing => "searching".to_string(),
            Stage::Blind => "opening the eye".to_string(),
            Stage::Decision => format!("trying {order}"),
            Stage::Locked => order.to_string(),
        };
        let decided = matches!(s.stage, Stage::Decision | Stage::Locked);
        let how = |set: bool| if set { "" } else { " (auto)" };
        let mut details = vec![
            kv("symbol rate", format!("{:.3} MBd", self.symbol_rate / 1e6)),
            kv(
                "constellation",
                format!("{order}{}", how(self.order.is_some())),
            ),
        ];
        if self.rate < self.symbol_rate * 1.15 {
            details.push(kv(
                "sample rate",
                format!("{:.2} MS/s: too low for this rate", self.rate / 1e6),
            ));
        }
        if let Some(inv) = s.inverted.or(self.inverted) {
            details.push(kv(
                "spectrum",
                format!(
                    "{}{}",
                    if inv { "inverted" } else { "normal" },
                    how(self.inverted.is_some())
                ),
            ));
        }
        if decided {
            details.push(kv("MER", format!("{:.1} dB", s.mer_db)));
            details.push(kv("carrier offset", format!("{:+.2} kHz", s.cfo_hz / 1e3)));
        }
        details.push(kv("clock", format!("{:+.1} ppm", s.clock_ppm)));
        if s.stage == Stage::Locked {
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
            title: format!("DVB-C · {:.3} MBd", self.symbol_rate / 1e6),
            headline,
            gauge: decided.then(|| Gauge {
                label: "MER".into(),
                value_db: s.mer_db,
                need_db: s.order.map(Order::qef_cn_db),
                need_label: "QEF".into(),
                range: (10.0, 45.0),
            }),
            details,
            text: Vec::new(),
        });
        out.constellation.extend_from_slice(rx.scope());
    }
}

impl Decoder for Dvbc {
    fn process(&mut self, block: &Block<'_>, out: &mut Sink) {
        let rate = block.tuning.sample_rate;
        if self.rate != rate {
            self.rate = rate;
            self.rx = None;
        }
        let cfg = self.config();
        let rx = self.rx.get_or_insert_with(|| Receiver::new(cfg));
        self.ts.clear();
        rx.push(block.iq, &mut self.ts);
        out.log.extend(rx.take_log());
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
                // Hz; an empty value is the default.
                let r = if value.is_empty() {
                    Some(DEFAULT_SYMBOL_RATE)
                } else {
                    value.parse::<f64>().ok()
                };
                let Some(r) = r.filter(|&r| r >= 1e5) else {
                    return;
                };
                if r != self.symbol_rate {
                    self.symbol_rate = r;
                    out.log(format!("symbol rate: {:.3} MBd", r / 1e6));
                }
            }
            "qam" => {
                let Some(o) = parse_order(value) else { return };
                if o != self.order {
                    self.order = o;
                    out.log(format!(
                        "constellation: {}",
                        o.map_or("auto (64, then 256-QAM)", Order::name)
                    ));
                }
            }
            "inversion" => {
                let Some(i) = parse_inversion(value) else {
                    return;
                };
                if i != self.inverted {
                    self.inverted = i;
                    out.log(format!(
                        "spectrum: {}",
                        match i {
                            None => "auto",
                            Some(true) => "inverted",
                            Some(false) => "normal",
                        }
                    ));
                }
            }
            _ => return,
        }
        // A new setting: a new receiver, made with the next block.
        if self
            .rx
            .as_ref()
            .is_some_and(|r| r.config() != self.config())
        {
            self.rx = None;
        }
    }

    fn reset(&mut self) {
        // A retune: the receiver starts again; the TS tables are the new
        // multiplex's. The settings stay.
        let (symbol_rate, order, inverted) = (self.symbol_rate, self.order, self.inverted);
        *self = Dvbc::default();
        self.symbol_rate = symbol_rate;
        self.order = order;
        self.inverted = inverted;
    }
}

/// The DVB-C settings panel: symbol rate, constellation, spectrum.
#[cfg(feature = "ui")]
mod panel {
    use decdvbc::Order;
    use declab_api::{Command, Panel};
    use egui::Ui;

    use super::{DEFAULT_SYMBOL_RATE, parse_inversion, parse_order};

    /// Symbol rates common on European cable networks, kBd.
    const RATES: [(f64, &str); 4] = [
        (6900.0, "6900 kBd"),
        (6875.0, "6875 kBd"),
        (6952.0, "6952 kBd"),
        (5217.0, "5217 kBd"),
    ];

    pub struct DvbcPanel {
        /// kBd, as typed.
        rate: String,
        order: Option<Order>,
        inverted: Option<bool>,
    }

    impl Default for DvbcPanel {
        fn default() -> Self {
            DvbcPanel {
                rate: format!("{}", DEFAULT_SYMBOL_RATE / 1e3),
                order: None,
                inverted: None,
            }
        }
    }

    impl DvbcPanel {
        fn set(key: &str, value: String) -> Command {
            Command::Set {
                key: key.into(),
                value,
            }
        }

        /// The symbol rate in Hz for the decoder ("" when not a number: the
        /// default).
        fn rate_hz(&self) -> String {
            self.rate
                .trim()
                .parse::<f64>()
                .map_or(String::new(), |k| format!("{}", k * 1e3))
        }

        fn order_value(&self) -> String {
            self.order.map_or("auto".into(), |o| o.points().to_string())
        }

        fn inversion_value(&self) -> String {
            match self.inverted {
                None => "auto",
                Some(true) => "inverted",
                Some(false) => "normal",
            }
            .into()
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
                            .hint_text("6900"),
                    )
                    .lost_focus();
                let mut picked = false;
                ui.menu_button("▾", |ui| {
                    for (k, name) in RATES {
                        if ui.button(name).clicked() {
                            self.rate = format!("{k}");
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
            let label = |o: Option<Order>| o.map_or("auto (64, then 256-QAM)", Order::name);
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
            ui.label("Spectrum");
            let label = |i: Option<bool>| match i {
                None => "auto",
                Some(false) => "normal",
                Some(true) => "inverted",
            };
            let before = self.inverted;
            egui::ComboBox::from_id_salt("dvbc_inv")
                .selected_text(label(self.inverted))
                .width(220.0)
                .show_ui(ui, |ui| {
                    for i in [None, Some(false), Some(true)] {
                        ui.selectable_value(&mut self.inverted, i, label(i));
                    }
                });
            if self.inverted != before {
                commands.push(Self::set("inversion", self.inversion_value()));
            }
        }

        fn settings(&self) -> Vec<Command> {
            vec![
                Self::set("symbol_rate", self.rate_hz()),
                Self::set("qam", self.order_value()),
                Self::set("inversion", self.inversion_value()),
            ]
        }

        fn restore(&mut self, key: &str, value: &str) {
            match key {
                "symbol_rate" => {
                    if let Ok(hz) = value.parse::<f64>() {
                        self.rate = format!("{}", hz / 1e3);
                    }
                }
                "qam" => self.order = parse_order(value).flatten(),
                "inversion" => self.inverted = parse_inversion(value).flatten(),
                _ => {}
            }
        }
    }
}

#[cfg(test)]
mod tests {
    //! The decoder end to end on a simulated channel, fed as the host feeds
    //! it from a file.
    use super::*;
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
    fn decodes_256qam_at_another_symbol_rate() {
        let opts = SimOptions {
            order: Order::Qam256,
            symbol_rate: 6.875e6,
            cn_db: Some(36.0),
            cfo_hz: 30_000.0,
            clock_ppm: 15.0,
            seconds: 0.5,
            ..SimOptions::default()
        };
        let (lock, packets, card) = run(&opts, &[("symbol_rate", "6875000")]);
        assert_eq!(lock, Lock::Locked);
        assert!(packets > 8000, "{packets} packets");
        let card = card.unwrap();
        assert_eq!(card.headline, "256-QAM");
    }

    #[test]
    fn the_wrong_symbol_rate_does_not_lock() {
        let opts = SimOptions {
            order: Order::Qam64,
            symbol_rate: 5.217e6,
            cn_db: Some(36.0),
            seconds: 0.3,
            ..SimOptions::default()
        };
        let (lock, packets, _) = run(&opts, &[]);
        assert_ne!(lock, Lock::Locked);
        assert_eq!(packets, 0);
    }

    #[test]
    fn settings_parse() {
        assert_eq!(parse_order("auto"), Some(None));
        assert_eq!(parse_order("128"), Some(Some(Order::Qam128)));
        assert_eq!(parse_order("100"), None);
        assert_eq!(parse_inversion("inverted"), Some(Some(true)));
        assert_eq!(parse_inversion("x"), None);
    }
}
