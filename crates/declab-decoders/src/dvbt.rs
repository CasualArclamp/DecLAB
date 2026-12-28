// made by CasualArclamp
//! DVB-T and DVB-T2: DecDVB-T's receiver (`decdvbt_rx::auto::AutoReceiver`,
//! same author) as a DecLAB decoder. One entry in the wheel: the receiver
//! looks for both standards at once and decodes whichever it finds.
//!
//! The decoder takes the radio's own samples (`InputSpec::sample_rate:
//! None`): the receiver's FFT runs on them directly, which was DecDVB-T's
//! biggest single CPU saving. Its transport stream goes out as `Sink::ts`
//! and through `decdvbt_ts::TsAnalyser`, whose PSI/SI gives the services and
//! their now/next. The card is DecDVB-T's: the mode, the effective SNR
//! against the C/N the mode needs for quasi error free reception (EN 300 744
//! Table A.1 for DVB-T; the PLP's code for T2), and the mode's details.
//!
//! The channel's width sets every clock of the signal, so the receiver is
//! made for one width. Left on auto, the decoder tries 8, 7, 6 and 5 MHz in
//! turn ([`AUTO_WIDTHS`]), [`DWELL_S`] each, until one is followed; the
//! panel can also fix the width (1.7 MHz T2, 1 MHz DATV and the amateur
//! 125, 250, 333 and 500 kHz only that way).
//!
//! A width under 2 MHz has the host cut the channel out of the radio's band
//! (`Sink::channel_width_hz`): the receiver's FFT is as long as a symbol at
//! the rate it is fed, and a 125 kHz channel's symbol is 64 times an 8 MHz
//! one's.

use declab_api::{
    Block, Card, Command, Decoder, DecoderFactory, DecoderInfo, Family, Gauge, InputSpec, Iq, Lock,
    Service, Sink,
};
use declab_dsp::Decimator;
use decdvbt_core::dvbt::{Bandwidth, Mode};
use decdvbt_rx::auto::{AutoReceiver, Standard};
use decdvbt_rx::receiver::ReceiverStatus;
use decdvbt_rx::t2::plp::PlpParams;
use decdvbt_rx::t2::receiver::{FS_NATIVE, T2Status};
use decdvbt_ts::{TsAnalyser, service_type_name};

/// The card and measurements, this often (seconds): 60 a second, as the
/// GUI draws.
const REPORT_S: f64 = 1.0 / 60.0;
/// The equalised cells for the scope, this often: the receiver gathers them
/// only when asked (they cost a copy of a symbol).
const SCOPES_S: f64 = 1.0 / 15.0;
/// The services list from the TS tables, this often.
const SERVICES_S: f64 = 1.0;
/// Points kept for the scope.
const SCOPE_POINTS: usize = 6000;
/// The widths an auto search tries, in this order: the broadcast channels
/// (8 MHz UHF; 7 MHz VHF band III and Australia; 6 MHz the Americas' and
/// Taiwan's; 5 MHz EN 300 744 Annex G and DVB-T2's).
const AUTO_WIDTHS: [Bandwidth; 4] = [Bandwidth::Mhz8, Bandwidth::Mhz7, Bandwidth::Mhz6, Bandwidth::Mhz5];
/// How long an auto search gives each width with nothing followed (seconds):
/// time for both acquisitions to try several DVB-T2 frames (up to 250 ms
/// each) and DVB-T's 68-symbol TPS frame.
const DWELL_S: f64 = 2.0;
/// The channel cut out for the broadcast widths: an 8 MHz channel's 7.77 MHz
/// (T2 extended).
const WIDE_HZ: f64 = 7.77e6;

/// The channel to cut out for `width`: for a narrow one the signal's own rate
/// and a quarter, so that a signal tuned as far off as the acquisition
/// reaches (about 9 % of the rate either side) is still whole.
fn channel_hz(width: Option<Bandwidth>) -> f64 {
    match width {
        Some(w) if w.narrow() => 1.25 * w.sample_rate_hz(),
        _ => WIDE_HZ,
    }
}

/// A narrow channel's own filter: the receivers interpolate down to the
/// signal's rate with nothing to stop what lies outside it folding in, and a
/// narrow channel comes at three to six times that rate (T2 lost 6 dB so).
/// In the signal's rates: the carriers reach 0.42 either side (1705 of 2048),
/// and what folds onto them starts at 0.58; the rest is room for a carrier
/// offset. `None` where the radio's rate is already near the signal's.
fn channel_filter(rate: f64, width: Bandwidth) -> Option<(Decimator, f64)> {
    let native = width.sample_rate_hz();
    if !width.narrow() || rate < 1.2 * native {
        return None;
    }
    let decim = (rate / (1.2 * native)) as usize;
    let filter = Decimator::new(rate, 0.47 * native, 0.56 * native, decim);
    Some((filter, rate / decim as f64))
}

/// Samples a narrow channel's receiver is handed at a time.
const NARROW_PIECE: usize = 4096;

/// "18.10 Mbit/s", "77.8 kbit/s".
fn bit_rate(mbps: f64) -> String {
    if mbps < 1.0 { format!("{:.1} kbit/s", mbps * 1e3) } else { format!("{mbps:.2} Mbit/s") }
}

pub struct Factory;

impl DecoderFactory for Factory {
    fn info(&self) -> DecoderInfo {
        DecoderInfo {
            id: "dvbt",
            name: "DVB-T/T2",
            family: Family::Terrestrial,
            standard: "EN 300 744 / EN 302 755",
            summary: "Terrestrial TV, either standard and the channel's width found blind",
        }
    }

    fn input(&self, _source_rate: f64) -> InputSpec {
        // The radio's samples, untouched (with the channel centred): the
        // receiver's FFT leaves out what a narrower channel does not use.
        InputSpec { sample_rate: None, bandwidth_hz: WIDE_HZ, block_len: 131_072 }
    }

    fn create(&self) -> Box<dyn Decoder> {
        Box::new(Dvbt::default())
    }

    #[cfg(feature = "ui")]
    fn panel(&self) -> Option<Box<dyn declab_api::Panel>> {
        Some(Box::new(panel::DvbtPanel::default()))
    }
}

/// The PLPs a DVB-T2 multiplex's L1 lists, sent to the panel when they
/// change: (id, a line describing it).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PlpList(pub Vec<(u8, String)>);

/// One PLP from L1-post, described: "data 256-QAM 2/3 rotated".
fn describe_plp(c: &decdvbt_ofdm::t2::l1::PlpConfig) -> String {
    let kind = match c.plp_type {
        0 => "common",
        1 => "data (type 1)",
        2 => "data",
        _ => "other",
    };
    match PlpParams::from_l1(c) {
        Some(p) => format!("{kind} · {} {}{}", p.qam.name(), p.rate, if p.rotated { " rotated" } else { "" }),
        None => format!("{kind} · not decodable here"),
    }
}

#[derive(Default)]
struct Dvbt {
    rx: Option<AutoReceiver>,
    rate: f64,
    /// A narrow channel's filter ([`channel_filter`]), its output, and how
    /// many samples of that the receiver has had.
    filter: Option<Decimator>,
    filtered: Vec<Iq>,
    fed: u64,
    ts: Vec<u8>,
    analyser: TsAnalyser,
    /// Samples since the stream began, and when each report last went out.
    samples: u64,
    report_at: u64,
    scopes_at: u64,
    services_at: u64,
    /// Bytes of TS since the last services report, for the stream's rate.
    ts_bytes: u64,
    stream_mbps: Option<f64>,
    last_services: Vec<Service>,
    points: Vec<Iq>,
    /// The PLP asked for (None: the first data PLP); kept across a reset.
    plp: Option<u8>,
    last_plps: PlpList,
    /// The width asked for (None: search, [`AUTO_WIDTHS`]); kept across a reset.
    width_choice: Option<Bandwidth>,
    /// The width the receiver is made for (None: not chosen yet: the first
    /// to try). Kept across a reset, so a retune tries the last one first.
    width: Option<Bandwidth>,
    /// When (in samples) the receiver last followed a signal, or the width
    /// was last changed: the auto search moves on [`DWELL_S`] after it.
    followed_at: u64,
}

/// A width as the setting spells it: "auto" or "7", "1.7"...
fn parse_width(v: &str) -> Option<Option<Bandwidth>> {
    if v == "auto" { Some(None) } else { Bandwidth::parse(v).map(Some) }
}

impl Dvbt {
    fn report(&mut self, out: &mut Sink) {
        let Some(rx) = &mut self.rx else { return };
        let standard = rx.standard();
        let t = rx.dvbt().clone();
        let t2 = rx.dvbt2().clone();
        let (tracking, decoding) = match standard {
            Standard::Dvbt2 => (t2.tracking, t2.decoding),
            Standard::Dvbt => (t.tracking, t.decoding),
            Standard::Searching => (false, false),
        };
        out.lock = if decoding {
            Lock::Locked
        } else if tracking {
            Lock::Synced
        } else {
            Lock::Searching
        };
        let width = rx.bandwidth();
        let mut card = match standard {
            Standard::Dvbt2 => t2_card(&t2, self.stream_mbps),
            Standard::Dvbt => t_card(&t, width, self.stream_mbps),
            Standard::Searching => searching_card(&t, &t2),
        };
        let how = if self.width_choice.is_some() { "" } else if standard == Standard::Searching { " (trying, auto)" } else { " (auto)" };
        card.details.insert(0, kv("channel width", format!("{}{how}", width.name())));
        if decoding {
            let (snr, eff) = if standard == Standard::Dvbt2 { (t2.snr_db, t2.effective_snr_db) } else { (t.snr_db, t.effective_snr_db) };
            out.measure("MER", snr as f64, "dB");
            if eff.is_finite() {
                out.measure("effective SNR", eff as f64, "dB");
            }
        }
        out.card = Some(card);
        if !self.points.is_empty() {
            out.constellation.extend_from_slice(&self.points);
        }
        // The PLPs, for the panel, when they change.
        let plps = PlpList(
            t2.l1post.as_ref().map_or_else(Vec::new, |l| l.plps.iter().map(|c| (c.plp_id, describe_plp(c))).collect()),
        );
        if plps != self.last_plps {
            out.custom.push(Box::new(plps.clone()));
            self.last_plps = plps;
        }
    }

    fn services(&mut self, secs: f64, out: &mut Sink) {
        self.stream_mbps = Some(self.ts_bytes as f64 * 8.0 / secs / 1e6);
        self.ts_bytes = 0;
        ts_services(&mut self.analyser, &mut self.last_services, out);
    }
}

/// The services the TS tables list (in their LCN order) when they change,
/// and each one's now/next. DVB-C's decoder shares it.
pub(crate) fn ts_services(analyser: &mut TsAnalyser, last: &mut Vec<Service>, out: &mut Sink) {
    let report = analyser.report();
    let mut services: Vec<Service> = report
        .programmes
        .iter()
        .filter(|p| p.number != 0)
        .map(|p| Service {
            id: u32::from(p.number),
            name: p.name.clone().unwrap_or_default(),
            provider: p.provider.clone().unwrap_or_default(),
            kind: p.service_type.map_or("", service_type_name).to_string(),
        })
        .collect();
    services.sort_by_key(|s| {
        let p = report.programmes.iter().find(|p| u32::from(p.number) == s.id);
        (p.and_then(|p| p.lcn).unwrap_or(u16::MAX), s.id)
    });
    if services != *last {
        out.services = Some(services.clone());
        *last = services;
    }
    for p in &report.programmes {
        let mut line = String::new();
        if let Some(e) = &p.now {
            line = format!("Now: {}", e.name);
        }
        if let Some(e) = &p.next {
            line = format!("{line}{}Next: {}", if line.is_empty() { "" } else { " · " }, e.name);
        }
        if !line.is_empty() {
            out.text.push((u32::from(p.number), line));
        }
    }
}

impl Decoder for Dvbt {
    fn process(&mut self, block: &Block<'_>, out: &mut Sink) {
        let rate = block.tuning.sample_rate;
        let width = *self.width.get_or_insert(self.width_choice.unwrap_or(AUTO_WIDTHS[0]));
        if self.rx.is_none() || self.rate != rate || self.rx.as_ref().is_some_and(|r| r.bandwidth() != width) {
            let (filter, rx_rate) = channel_filter(rate, width).map_or((None, rate), |(f, r)| (Some(f), r));
            self.filter = filter;
            self.fed = 0;
            let mut rx = AutoReceiver::with_bandwidth(rx_rate, 0.0, width);
            rx.set_plp(self.plp);
            // From a radio the T2 FEC gives up a frame rather than hold the
            // worker when it is behind (a radio's samples do not wait); from
            // a file it waits, and nothing is lost.
            rx.set_realtime(block.live);
            self.rx = Some(rx);
            self.rate = rate;
        }
        let rx = self.rx.as_mut().expect("made above");
        let every = |s: f64| (s * rate) as u64;
        if self.samples - self.scopes_at >= every(SCOPES_S) {
            self.scopes_at = self.samples;
            rx.request_scopes();
        }
        match &mut self.filter {
            Some(f) => {
                self.filtered.clear();
                f.process(block.iq, &mut self.filtered);
                // In short pieces: a block from a slow radio or file can be
                // longer than a T2 frame, and the receiver looks back only a
                // little way for the start of the next one.
                for piece in self.filtered.chunks(NARROW_PIECE) {
                    rx.push(piece, self.fed);
                    self.fed += piece.len() as u64;
                }
            }
            None => rx.push(block.iq, block.first_sample),
        }
        self.ts.clear();
        rx.take_ts(&mut self.ts);
        if let Some(s) = rx.take_scopes() {
            self.points = decdvbt_rx::scope::thin(s.data.into_iter(), SCOPE_POINTS);
        }
        let followed = match rx.standard() {
            Standard::Dvbt => rx.dvbt().tracking,
            Standard::Dvbt2 => rx.dvbt2().tracking,
            Standard::Searching => false,
        };
        let (packets, _) = self.ts.as_chunks::<188>();
        for p in packets {
            self.analyser.packet(p);
            out.ts.push(*p);
        }
        self.ts_bytes += self.ts.len() as u64;
        self.samples += block.iq.len() as u64;
        if followed || self.width_choice.is_some() {
            self.followed_at = self.samples;
        } else if self.samples - self.followed_at >= every(DWELL_S) {
            // Nothing in this width: the next one (made on the next block).
            let k = AUTO_WIDTHS.iter().position(|&w| w == width).map_or(0, |k| (k + 1) % AUTO_WIDTHS.len());
            self.width = Some(AUTO_WIDTHS[k]);
            self.followed_at = self.samples;
        }

        if self.samples - self.report_at >= every(REPORT_S) {
            self.report_at = self.samples;
            self.report(out);
        }
        let since = self.samples - self.services_at;
        if since >= every(SERVICES_S) {
            self.services_at = self.samples;
            self.services(since as f64 / rate, out);
        }
    }

    fn command(&mut self, cmd: Command, out: &mut Sink) {
        if let Command::Set { key, value } = cmd {
            if key == "bandwidth" {
                let Some(choice) = parse_width(&value) else { return };
                if choice != self.width_choice {
                    self.width_choice = choice;
                    // A width asked for is made at once; auto starts from the
                    // one the receiver has.
                    if choice.is_some() {
                        self.width = choice;
                    }
                    self.followed_at = self.samples;
                    out.channel_width_hz = Some(channel_hz(choice));
                    out.log(format!("channel width: {}", choice.map_or("auto".into(), |w| w.name().to_string())));
                }
                return;
            }
            if key != "plp" {
                return;
            }
            self.plp = if value == "auto" { None } else { value.parse().ok() };
            if let Some(rx) = &mut self.rx {
                rx.set_plp(self.plp);
            }
            out.log(format!("PLP: {}", self.plp.map_or("the first data PLP".into(), |p| p.to_string())));
        }
    }

    fn reset(&mut self) {
        // A retune: the receiver starts looking again; the TS tables are the
        // new multiplex's. The PLP asked for stays.
        let (plp, width_choice, width) = (self.plp, self.width_choice, self.width);
        *self = Dvbt::default();
        self.plp = plp;
        self.width_choice = width_choice;
        self.width = width;
    }

    fn wants_threads(&self) -> usize {
        // The T2 receiver runs its FEC on threads of its own.
        2
    }
}

fn kv(k: &str, v: String) -> (String, String) {
    (k.to_string(), v)
}

/// The gauge: the effective SNR (else the MER) against the C/N the mode
/// needs, on DecDVB-T's 0-35 dB scale.
fn gauge(snr: f32, eff: f32, qef: Option<f32>) -> Gauge {
    let (value, label) = if eff.is_finite() { (eff, "effective SNR") } else { (snr, "MER") };
    Gauge { label: label.into(), value_db: value, need_db: qef, need_label: "QEF".into(), range: (0.0, 35.0) }
}

fn t_card(t: &ReceiverStatus, width: Bandwidth, mbps: Option<f64>) -> Card {
    let mut details = Vec::new();
    let mode = t.tps.map(|tps| {
        let mut m = Mode::uk(tps.modulation, tps.rate_hp);
        m.bandwidth = width;
        m.fft = tps.fft;
        m.guard = tps.guard;
        m.rate_lp = tps.rate_lp;
        m.alpha = tps.alpha;
        m
    });
    if let Some(m) = &mode {
        details.push(kv("FFT size", m.fft.name().to_string()));
        details.push(kv("guard", format!("{} ({:.0} µs)", m.guard.name(), m.guard_s() * 1e6)));
        details.push(kv("carriers", format!("{} ({} data)", m.fft.active_carriers(), m.fft.data_carriers())));
        details.push(kv("bit rate", bit_rate(m.bitrate_hp() / 1e6)));
    }
    if t.decoding {
        let o = &t.outer;
        details.push(kv("MER", format!("{:.1} dB", t.snr_db)));
        if let Some(r) = mbps {
            details.push(kv("stream", bit_rate(r)));
        }
        details.push(kv("RS blocks", format!("{} fixed · {} lost", o.corrected + o.uncorrectable, o.uncorrectable)));
        details.push(kv("before RS", format!("{:.1e} BER", o.pre_rs_ber())));
    }
    details.push(kv("carrier offset", format!("{:+.2} kHz", t.cfo_hz / 1e3)));
    details.push(kv("clock", format!("{:+.1} ppm", t.clock_ppm)));
    Card {
        title: "DVB-T".into(),
        headline: mode.map_or("–".into(), |m| format!("{} {}", m.modulation.name(), m.rate_hp.name())),
        gauge: t.decoding.then(|| gauge(t.snr_db, t.effective_snr_db, mode.and_then(|m| m.qef_cn_db()))),
        details,
        text: Vec::new(),
    }
}

fn t2_card(t2: &T2Status, mbps: Option<f64>) -> Card {
    let mut details = Vec::new();
    let fs = t2.bandwidth.map_or(FS_NATIVE, |b| b.sample_rate_hz());
    if let Some(m) = &t2.mode {
        let g = m.guard.samples(m.fft);
        details.push(kv("FFT size", format!("{}{}", m.fft, if m.extended { " ext" } else { "" })));
        details.push(kv("guard", format!("{} ({:.0} µs)", m.guard, g as f64 / fs * 1e6)));
        details.push(kv("pilots", m.pp.to_string()));
        details.push(kv("carriers", m.c_ps().to_string()));
    }
    if t2.plp.is_some() {
        details.push(kv("PLP", format!("{} · {} blocks a frame", t2.plp_id, t2.blocks_per_frame)));
    }
    if t2.decoding {
        details.push(kv("MER", format!("{:.1} dB", t2.snr_db)));
        if let Some(r) = mbps {
            details.push(kv("stream", bit_rate(r)));
        }
        let total = (t2.blocks_ok + t2.blocks_bad).max(1);
        details.push(kv(
            "LDPC blocks",
            format!(
                "{} lost of {} · {:.1} iterations",
                t2.blocks_bad,
                total,
                t2.ldpc_iterations as f64 / t2.blocks_ok.max(1) as f64
            ),
        ));
        details.push(kv("BCH fixes", t2.bch_corrected.to_string()));
    }
    details.push(kv("carrier offset", format!("{:+.2} kHz", t2.cfo_hz / 1e3)));
    Card {
        title: "DVB-T2".into(),
        headline: t2.plp.map_or("–".into(), |p| {
            format!("{} {}{}", p.qam.name(), p.rate, if p.rotated { " rotated" } else { "" })
        }),
        gauge: t2.decoding.then(|| gauge(t2.snr_db, t2.effective_snr_db, t2.plp.and_then(|p| p.qef_cn_db()))),
        details,
        text: Vec::new(),
    }
}

fn searching_card(t: &ReceiverStatus, t2: &T2Status) -> Card {
    let mut details = vec![
        kv("DVB-T tries", format!("{} (no prefix {}, not DVB-T {})", t.attempts, t.acq_no_prefix, t.acq_not_dvbt)),
        kv("DVB-T2 tries", format!("{} (no P1 {}, no L1 {})", t2.attempts, t2.acq_no_p1, t2.acq_no_l1)),
    ];
    if let Some(s1) = t2.p1_unsupported {
        details.push(kv("T2", format!("P1 S1 = {s1}: frames this receiver does not decode")));
    }
    Card { title: "DVB-T / T2".into(), headline: "searching".into(), gauge: None, details, text: Vec::new() }
}

/// The DVB-T/T2 settings panel: the channel's width, and which PLP of a T2
/// multiplex to decode.
#[cfg(feature = "ui")]
mod panel {
    use declab_api::{Command, Panel};
    use decdvbt_core::dvbt::Bandwidth;
    use egui::{RichText, Ui};

    use super::{PlpList, parse_width};

    /// The widths offered, widest first, with where each is used.
    const WIDTHS: [(Bandwidth, &str); 10] = [
        (Bandwidth::Mhz8, "8 MHz"),
        (Bandwidth::Mhz7, "7 MHz (VHF band III)"),
        (Bandwidth::Mhz6, "6 MHz"),
        (Bandwidth::Mhz5, "5 MHz"),
        (Bandwidth::Mhz1_7, "1.7 MHz (DVB-T2 only)"),
        (Bandwidth::Mhz1, "1 MHz (DATV, DVB-T only)"),
        (Bandwidth::Khz500, "500 kHz (DATV)"),
        (Bandwidth::Khz333, "333 kHz (DATV)"),
        (Bandwidth::Khz250, "250 kHz (DATV)"),
        (Bandwidth::Khz125, "125 kHz (DATV)"),
    ];

    fn width_value(w: Option<Bandwidth>) -> String {
        w.map_or("auto".into(), |w| w.token().trim_end_matches("mhz").to_string())
    }

    #[derive(Default)]
    pub struct DvbtPanel {
        /// The PLPs the running decoder last saw.
        plps: PlpList,
        /// None: the first data PLP.
        chosen: Option<u8>,
        /// The channel's width (None: searched for).
        width: Option<Bandwidth>,
    }

    impl Panel for DvbtPanel {
        fn receive(&mut self, msg: &(dyn std::any::Any + Send)) {
            if let Some(l) = msg.downcast_ref::<PlpList>() {
                self.plps = l.clone();
            }
        }

        fn ui(&mut self, ui: &mut Ui, commands: &mut Vec<Command>) {
            ui.label("Channel width");
            let wlabel = |w: Option<Bandwidth>| {
                w.map_or("auto (8, 7, 6, 5 MHz)", |w| WIDTHS.iter().find(|x| x.0 == w).map_or("?", |x| x.1))
            };
            let before = self.width;
            egui::ComboBox::from_id_salt("dvbt_width").selected_text(wlabel(self.width)).width(260.0).show_ui(ui, |ui| {
                ui.selectable_value(&mut self.width, None, wlabel(None));
                for (w, _) in WIDTHS {
                    ui.selectable_value(&mut self.width, Some(w), wlabel(Some(w)));
                }
            });
            if self.width != before {
                commands.push(Command::Set { key: "bandwidth".into(), value: width_value(self.width) });
            }
            ui.add_space(6.0);
            ui.label("DVB-T2 PLP (physical layer pipe)");
            let label = |c: Option<u8>| c.map_or("first data PLP".to_string(), |p| format!("PLP {p}"));
            let before = self.chosen;
            egui::ComboBox::from_id_salt("plp").selected_text(label(self.chosen)).width(260.0).show_ui(ui, |ui| {
                ui.selectable_value(&mut self.chosen, None, label(None));
                for (id, what) in &self.plps.0 {
                    ui.selectable_value(&mut self.chosen, Some(*id), format!("PLP {id} · {what}"));
                }
            });
            if self.chosen != before {
                let value = self.chosen.map_or("auto".to_string(), |p| p.to_string());
                commands.push(Command::Set { key: "plp".into(), value });
            }
            if self.plps.0.is_empty() {
                ui.label(RichText::new("The PLPs are listed once a T2 signal is read.").size(11.0).weak());
            }
        }

        fn settings(&self) -> Vec<Command> {
            vec![
                Command::Set { key: "bandwidth".into(), value: width_value(self.width) },
                Command::Set { key: "plp".into(), value: self.chosen.map_or("auto".into(), |p| p.to_string()) },
            ]
        }

        fn restore(&mut self, key: &str, value: &str) {
            match key {
                "plp" => self.chosen = value.parse().ok(),
                "bandwidth" => self.width = parse_width(value).flatten(),
                _ => {}
            }
        }
    }
}

#[cfg(test)]
mod tests {
    //! The width search end to end: a signal modulated in a channel narrower
    //! than 8 MHz, as a radio at 8 MS/s delivers it, must be found and
    //! decoded by the decoder left on auto (issue #11: 7, 6 and 5 MHz were
    //! never found).
    use super::*;
    use declab_api::Tuning;
    use decdvbt_mod::channel::Channel;
    use decdvbt_mod::sim::{SimOptions, T2SimOptions, generate, generate_t2};
    use decdvbt_mod::t2::T2Config;
    use decdvbt_fec::t2::l1::L1Mod;

    const RADIO_HZ: f64 = 8e6;

    fn channel() -> Channel {
        Channel { cn_db: Some(28.0), cfo_hz: 3_100.0, sco_ppm: 6.0, seed: 11, ..Default::default() }
    }

    /// Run `x` through a decoder starting its search at `first`: the width
    /// it settled on, its lock, and the packets out.
    fn decode(x: &[Iq], first: Bandwidth) -> (Bandwidth, Lock, usize) {
        run(Dvbt { width: Some(first), ..Dvbt::default() }, x, RADIO_HZ)
    }

    fn run(mut d: Dvbt, x: &[Iq], rate: f64) -> (Bandwidth, Lock, usize) {
        let (mut lock, mut packets) = (Lock::Searching, 0);
        for (k, b) in x.chunks(131_072).enumerate() {
            let mut out = Sink::default();
            let block = Block {
                iq: b,
                tuning: Tuning { center_hz: 0.0, sample_rate: rate, generation: 0 },
                first_sample: (k * 131_072) as u64,
                dropped_before: 0,
                live: false,
            };
            d.process(&block, &mut out);
            if out.card.is_some() {
                lock = out.lock;
            }
            packets += out.ts.len();
        }
        (d.rx.as_ref().unwrap().bandwidth(), lock, packets)
    }

    /// Every amateur width, both standards, set by hand as the panel does: a
    /// carrier offset of 4 % of the width, 20 ppm of clock error, and the
    /// rate a channel of [`channel_hz`] is cut to.
    #[test]
    fn the_amateur_widths_decode() {
        for w in [Bandwidth::Khz500, Bandwidth::Khz333, Bandwidth::Khz250, Bandwidth::Khz125] {
            let native = w.sample_rate_hz();
            let rate = native * 3.5;
            let channel = Channel {
                cn_db: Some(15.0),
                cfo_hz: 0.04 * w.mhz() * 1e6,
                sco_ppm: 20.0,
                seed: 5,
                ..Default::default()
            };
            let fixed = || {
                let mut d = Dvbt::default();
                let mut out = Sink::default();
                d.command(Command::Set { key: "bandwidth".into(), value: w.token().into() }, &mut out);
                assert_eq!(out.channel_width_hz, Some(1.25 * native));
                d
            };
            let mut x = Vec::new();
            let o = SimOptions {
                mode: Mode::parse(&format!("qpsk-2/3-2k-1/32-{}", w.token())).unwrap(),
                cell_id: None,
                ts_file: None,
                seconds: 9.0,
                out_rate_hz: Some(rate),
                level_dbfs: -18.0,
                channel: channel.clone(),
            };
            generate(&o, |b| {
                x.extend_from_slice(b);
                Ok(())
            })
            .unwrap();
            let (got, lock, packets) = run(fixed(), &x, rate);
            // What 9 s carries, less the TPS frame and the interleaver.
            let sent = o.mode.bitrate_hp() * o.seconds / 1504.0;
            println!("DVB-T {w}: {lock:?}, {packets} of {sent:.0} packets");
            assert_eq!((got, lock), (w, Lock::Locked), "DVB-T {w}");
            assert!(packets as f64 > 0.6 * sent, "DVB-T {w}: {packets} of {sent:.0}");

            let cfg = T2Config::parse(&format!("2k-1/32-pp4-qpsk-2/3-short-rot-ti=1-{}", w.token())).unwrap();
            let cfg = T2Config { l1_mod: L1Mod::Bpsk, ..cfg };
            let frames = (9.0 / cfg.frame_s()).ceil() as usize;
            let sent = cfg.ts_rate_bps() * 9.0 / 1504.0;
            let o = T2SimOptions { cfg, ts_file: None, frames, out_rate_hz: Some(rate), level_dbfs: -18.0, channel };
            x.clear();
            generate_t2(&o, |b| {
                x.extend_from_slice(b);
                Ok(())
            })
            .unwrap();
            let (got, lock, packets) = run(fixed(), &x, rate);
            println!("DVB-T2 {w}: {lock:?}, {packets} of {sent:.0} packets");
            assert_eq!((got, lock), (w, Lock::Locked), "DVB-T2 {w}");
            assert!(packets as f64 > 0.85 * sent, "DVB-T2 {w}: {packets} of {sent:.0}");
        }
    }

    #[test]
    fn seven_mhz_dvbt_is_found_after_eight() {
        let opts = SimOptions {
            mode: Mode::parse("64qam-2/3-8k-1/32-7mhz").unwrap(),
            cell_id: None,
            ts_file: None,
            seconds: 4.0,
            out_rate_hz: Some(RADIO_HZ),
            level_dbfs: -18.0,
            channel: channel(),
        };
        let mut x = Vec::new();
        generate(&opts, |b| {
            x.extend_from_slice(b);
            Ok(())
        })
        .unwrap();
        let (w, lock, packets) = decode(&x, Bandwidth::Mhz8);
        assert_eq!(w, Bandwidth::Mhz7);
        assert_eq!(lock, Lock::Locked);
        assert!(packets > 1000, "{packets} packets");
    }

    #[test]
    fn five_mhz_t2_is_found_after_six() {
        let cfg = T2Config::parse("8k-1/16-pp4-16qam-3/4-short-ext-5mhz").unwrap();
        let frames = (3.5 / cfg.frame_s()).ceil() as usize;
        let opts = T2SimOptions {
            cfg,
            ts_file: None,
            frames,
            out_rate_hz: Some(RADIO_HZ),
            level_dbfs: -18.0,
            channel: channel(),
        };
        let mut x = Vec::new();
        generate_t2(&opts, |b| {
            x.extend_from_slice(b);
            Ok(())
        })
        .unwrap();
        let (w, lock, packets) = decode(&x, Bandwidth::Mhz6);
        assert_eq!(w, Bandwidth::Mhz5);
        assert_eq!(lock, Lock::Locked);
        assert!(packets > 1000, "{packets} packets");
    }
}
