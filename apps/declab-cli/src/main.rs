// made by CasualArclamp
//! The DecLAB command line.
//!
//! ```text
//! declab list
//! declab selftest <decoder>
//! declab run <decoder> --file <capture> [--rate HZ] [--freq HZ] [--offset HZ]
//!                      [--bandwidth HZ] [--seconds S] [--realtime]
//! declab run <decoder> --radio hackrf|airspy|rtlsdr|pluto --freq HZ [--rate HZ] [--offset HZ]
//!                      [--gain AMP,LNA,VGA | DB | agc] [--ppm PPM] [--bias-tee] [--seconds S] [--record OUT.cs8|OUT.sigmf-meta] [--record-channel OUT.cf32|OUT.sigmf-meta]
//!                      [--set KEY=VALUE] [--ts OUT.ts] [--pcap OUT.pcap] [--card] [--udp ADDR:PORT] [--http ADDR:PORT]
//!                      [--auto-record DIR [--auto-record-hang S]]   (a WAV a transmission)
//!                      [--sound]   (runs are silent unless --sound)
//!                      [--pluto-uri auto|usb|ip:HOST] [--pluto-16bit]   (the Pluto, receive only)
//! declab run <decoder> --radio fobos --freq HZ [--rate HZ] [--gain LNA,VGA] [--fobos-ext-clock]
//! declab run <decoder> --radio sdrplay --freq HZ [--rate HZ] [--gain LNASTATE,IFGR] [--sdrplay-tuner-b]
//! declab run <decoder> --radio uhd --freq HZ [--rate HZ] [--gain DB] [--uhd-args ARGS] [--uhd-antenna RX2]
//! declab run <decoder> --radio remote --remote HOST[:PORT] --freq HZ --rate HZ [--remote-radio KEY]
//!                      [--remote-password-file FILE] [--remote-bits 8] [--remote-zstd] [--gain NAME=V,NAME=V]
//!                      (a radio behind DecSAT's decsat-server; its IQ is decoded here)
//! declab run <decoder> --net tcp://HOST:PORT|listen://ADDR:PORT|udp://ADDR:PORT
//!                      --rate HZ [--iq int8|uint8|int16|int32|float32] [--freq HZ] …
//! Any live source: [--decimate 2|4|8|16|32|64] divides its rate before the decoder.
//!                      (raw IQ from SDR++'s IQ Exporter, GNU Radio, an rtl_tcp server…)
//! ```
//!
//! `run` prints the decoder's lock and measurements once a second and plays
//! any audio it makes. A file is decoded as fast as the decoder goes unless
//! `--realtime` is given (which you want to listen to it).

use std::path::PathBuf;
use std::time::{Duration, Instant};

use anyhow::{Context, bail};
use declab_api::{Block, Iq, Sink, Tuning};
use declab_engine::{Host, HostOptions};
use declab_io::{IqFileReader, IqSource, name_hint, probe_capture};

fn main() -> anyhow::Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("list") | None => {
            for f in declab_decoders::ALL {
                let i = f.info();
                println!("{:<8} {:<12} {:<15} {}", i.id, i.name, i.family.label(), i.summary);
            }
            Ok(())
        }
        Some("selftest") => {
            let id = args.get(1).context("usage: declab selftest <decoder id>")?;
            selftest(id)
        }
        Some("run") => run(&args[1..]),
        Some(other) => bail!("unknown command {other:?} (try `list`, `selftest <id>` or `run <id> …`)"),
    }
}

/// `--name value` options, parsed loosely.
struct Opts<'a>(&'a [String]);

impl Opts<'_> {
    fn get(&self, name: &str) -> Option<&str> {
        self.0.iter().position(|a| a == name).and_then(|i| self.0.get(i + 1)).map(String::as_str)
    }

    fn flag(&self, name: &str) -> bool {
        self.0.iter().any(|a| a == name)
    }

    /// A frequency or rate: plain Hz, or with a k/M/G suffix ("98.8M").
    fn hz(&self, name: &str) -> anyhow::Result<Option<f64>> {
        let Some(v) = self.get(name) else { return Ok(None) };
        let (num, scale) = match v.chars().last() {
            Some('k' | 'K') => (&v[..v.len() - 1], 1e3),
            Some('M' | 'm') => (&v[..v.len() - 1], 1e6),
            Some('G' | 'g') => (&v[..v.len() - 1], 1e9),
            _ => (v, 1.0),
        };
        let n: f64 = num.parse().with_context(|| format!("{name} {v}: not a number"))?;
        Ok(Some(n * scale))
    }
}

fn run(args: &[String]) -> anyhow::Result<()> {
    let id = args.first().context("usage: declab run <decoder> --file <capture> | --radio <name>")?;
    let factory = declab_decoders::find(id).with_context(|| format!("no decoder {id:?} (see `declab list`)"))?;
    let o = Opts(&args[1..]);
    let seconds = o.get("--seconds").map(str::parse::<f64>).transpose().context("--seconds")?;

    let source: Box<dyn IqSource> = if let Some(path) = o.get("--file") {
        let path = PathBuf::from(path);
        let hint = name_hint(&path);
        // A SigMF or WAV header's values win over the file name's.
        let info = probe_capture(&path)?;
        let fmt = info.format.context("cannot tell the sample format from the file's extension (.cs8, .cs16, .cf32, .cu8, .wav, .sigmf-meta)")?;
        let rate = o.hz("--rate")?.or(info.sample_rate).or(hint.sample_rate).context("give --rate: the file name does not say")?;
        let mut r = IqFileReader::open(&path, fmt, rate, 131_072)?;
        if let Some(f) = o.hz("--freq")?.or(info.center_freq).or(hint.center_hz) {
            r = r.with_center_freq(f);
        }
        Box::new(r)
    } else if let Some(radio) = o.get("--radio") {
        open_radio(radio, &o)?
    } else if let Some(url) = o.get("--net") {
        open_net(url, &o)?
    } else {
        bail!("give --file <capture>, --radio hackrf|airspy|rtlsdr|pluto|fobos|sdrplay|uhd|remote or --net tcp://HOST:PORT");
    };
    // `--decimate N`: a live source's rate divided by 2 … 64 before the
    // engine (half-band filters, `declab_io::Decimate`).
    let source = match o.get("--decimate") {
        Some(d) => {
            let d: u32 = d
                .parse()
                .ok()
                .filter(|d| declab_io::DECIMATIONS.contains(d))
                .context("--decimate: 1, 2, 4, 8, 16, 32 or 64")?;
            if source.is_live() { declab_io::Decimate::wrap(source, d) } else { source }
        }
        None => source,
    };

    let live = source.is_live();
    let verbose = o.flag("--card");
    println!("{}  {:.3} MS/s", source.describe(), source.sample_rate() / 1e6);
    let mut host = Host::start(
        source,
        HostOptions {
            pace_files: o.flag("--realtime"),
            loop_files: false,
            waterfall: false,
            ..HostOptions::default()
        },
    );
    host.set_decoder(Some(factory));
    // Silent unless asked: a test run should not play through the speakers.
    host.set_volume(if o.flag("--sound") { 0.8 } else { 0.0 });
    // The stream out over the network, through the host's TS hub.
    let udp = o.get("--udp").map(str::parse).transpose().context("--udp ADDR:PORT")?;
    let tcp = o.get("--http").map(str::parse).transpose().context("--http ADDR:PORT")?;
    if udp.is_some() || tcp.is_some() {
        host.set_outputs(declab_engine::Outputs { udp, tcp, ..Default::default() });
    }
    if let Some(path) = o.get("--ts") {
        // The decoder's transport stream (DVB-T/T2).
        host.write_ts(Some(PathBuf::from(path)))?;
    }
    if let Some(path) = o.get("--pcap") {
        // The decoder's IP datagrams (DVB-S2 GSE) as a raw-IP PCAP.
        host.write_pcap(Some(PathBuf::from(path)))?;
    }
    if let Some(path) = o.get("--wav") {
        // The decoder's sound, as 16-bit PCM.
        host.write_audio(Some(PathBuf::from(path)))?;
    }
    if let Some(dir) = o.get("--auto-record") {
        // The sound a transmission a file (squelch open, a voice call).
        let d = declab_engine::AutoRecord::default();
        let hang_s = o.get("--auto-record-hang").map(str::parse::<f64>).transpose().context("--auto-record-hang")?;
        host.set_auto_record(Some(declab_engine::AutoRecord {
            dir: PathBuf::from(dir),
            hang_s: hang_s.unwrap_or(d.hang_s),
            ..d
        }));
    }
    let spec = factory.input(host.source_rate());
    let offset = o.hz("--offset")?.unwrap_or(0.0);
    let bandwidth = o.hz("--bandwidth")?.unwrap_or(spec.bandwidth_hz);
    if offset != 0.0 || bandwidth != spec.bandwidth_hz {
        host.set_channel(offset, bandwidth);
    }
    // A decoder setting, as its panel would send it: `--set symbol_rate=2000000`
    // (after the channel: a setting may ask for a narrower one).
    for (i, a) in o.0.iter().enumerate() {
        if a == "--set"
            && let Some((key, value)) = o.0.get(i + 1).and_then(|kv| kv.split_once('='))
        {
            host.command(declab_api::Command::Set { key: key.into(), value: value.into() });
        }
    }
    // A service by name, once the decoder lists it.
    let mut want_service = o.get("--service").map(str::to_lowercase);
    if let Some(path) = o.get("--record") {
        // The raw samples, as they come from the source (format from the extension).
        host.record(Some(PathBuf::from(path)));
    }
    if let Some(path) = o.get("--record-channel") {
        // Only the decoder's channel, as it is fed (cf32 at its rate).
        host.record_channel(Some(PathBuf::from(path))).context("--record-channel")?;
    }
    let t0 = Instant::now();
    let cpu0 = declab_engine::meter::process_cpu_seconds();
    let mut printed_log = 0u64;
    let mut last_text = String::new();
    let mut audio_said = false;
    loop {
        std::thread::sleep(Duration::from_millis(if live { 1000 } else { 250 }));
        let s = host.stats();
        let v = host.view();
        let ch = v.channel;
        let meas: Vec<String> = v
            .measurements
            .iter()
            .map(|m| format!("{} {:.2}{}{}", m.name, m.value, if m.unit.is_empty() { "" } else { " " }, m.unit))
            .collect();
        println!(
            "{:6.1} s  in {:5.1} dBFS{}  ch {:.0} kS/s (/{}{})  {:?}  {}  cpu {:.0}%{}{}",
            s.samples as f64 / s.sample_rate.max(1.0),
            s.rms_dbfs,
            if s.clip_percent > 0.1 { format!(" CLIP {:.1}%", s.clip_percent) } else { String::new() },
            ch.out_rate / 1e3,
            ch.decimation,
            ch.resample.map(|(u, d)| format!(" ×{u}/{d}")).unwrap_or_default(),
            v.lock,
            meas.join(", "),
            v.cpu_percent,
            if v.ts_packets > 0 { format!("  TS {} packets", v.ts_packets) } else { String::new() },
            if v.ip_packets > 0 { format!("  IP {} packets", v.ip_packets) } else { String::new() },
        );
        if let Some(c) = &v.card
            && verbose
        {
            println!("    card: {} | {} | {}", c.title, c.headline, c.details.iter().map(|(k, v)| format!("{k} {v}")).collect::<Vec<_>>().join(", "));
        }
        // The new lines are the deque's last `log_total - printed_log` (it
        // keeps only the latest 300: counting its length stopped the
        // printing once it was full).
        let new = (v.log_total - printed_log).min(v.log.len() as u64) as usize;
        for line in v.log.iter().skip(v.log.len() - new) {
            println!("    {line}");
        }
        printed_log = v.log_total;
        if let Some(t) = v.text.values().next()
            && *t != last_text
        {
            println!("    text: {t}");
            last_text = t.clone();
        }
        if let Some(name) = &want_service
            && let Some(sv) = v.services.iter().find(|s| s.name.to_lowercase().contains(name.as_str()))
        {
            println!("    selecting {} ({})", sv.name, sv.kind);
            host.command(declab_api::Command::SelectService(sv.id));
            want_service = None;
        }
        if !audio_said && let Some(a) = &v.audio {
            println!("    sound: {a}");
            audio_said = true;
        }
        if let Some(e) = &s.error {
            println!("    error: {e}");
        }
        if s.handoff_dropped > 0 {
            println!("    dropped: {} blocks (a decoder fell behind)", s.handoff_dropped);
        }
        if host.finished() || seconds.is_some_and(|lim| t0.elapsed().as_secs_f64() >= lim && live)
            || seconds.is_some_and(|lim| !live && s.samples as f64 / s.sample_rate.max(1.0) >= lim)
        {
            break;
        }
    }
    let cpu = declab_engine::meter::process_cpu_seconds() - cpu0;
    let st = host.stats();
    let v = host.view();
    let p = st.stages.percent;
    println!(
        "source thread (% of wall): read {:.1}, record {:.1}, front end {:.1}, spectrum {:.1}, hand-off {:.1}; decoder worker {:.0} %",
        p[0], p[1], p[2], p[3], p[4], v.cpu_percent
    );
    let wall = t0.elapsed().as_secs_f64();
    host.write_audio(None)?;
    host.set_auto_record(None);
    if v.recorded > 0 || v.record_error.is_some() {
        println!(
            "auto-record: {} recordings{}",
            v.recorded,
            v.record_error.as_ref().map_or(String::new(), |e| format!(" ({e})"))
        );
    }
    drop(host);
    println!("process CPU {:.0} % of one core on average over {wall:.1} s", 100.0 * cpu / wall.max(1e-3));
    Ok(())
}

#[cfg(feature = "hackrf")]
fn open_hackrf(o: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    use declab_io::{HackRfGains, HackRfSettings, HackRfSource};
    let mut gains = HackRfGains::default();
    if let Some(g) = o.get("--gain") {
        let p: Vec<u16> = g.split(',').map(str::parse).collect::<Result<_, _>>().context("--gain AMP,LNA,VGA")?;
        let [amp, lna, vga] = p[..] else { bail!("--gain AMP,LNA,VGA (e.g. 1,32,20)") };
        gains = HackRfGains { amp: amp != 0, lna_db: lna, vga_db: vga };
    }
    let s = HackRfSettings {
        center_hz: o.hz("--freq")?.context("--freq")? as u64,
        sample_rate: o.hz("--rate")?.unwrap_or(10e6) as u32,
        gains,
        bias_tee: o.flag("--bias-tee"),
    };
    Ok(Box::new(HackRfSource::open(s)?))
}

#[cfg(not(feature = "hackrf"))]
fn open_hackrf(_: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    bail!("built without the hackrf feature")
}

#[cfg(feature = "airspy")]
fn open_airspy(o: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    use declab_io::{AirspyGains, AirspySettings, AirspySource};
    let mut gains = AirspyGains::default();
    if let Some(g) = o.get("--gain") {
        let p: Vec<u8> = g.split(',').map(str::parse).collect::<Result<_, _>>().context("--gain LNA,MIXER,VGA")?;
        let [lna, mixer, vga] = p[..] else { bail!("--gain LNA,MIXER,VGA (each 0-15)") };
        gains = AirspyGains { lna, mixer, vga }.clamped();
    }
    let s = AirspySettings {
        center_hz: o.hz("--freq")?.context("--freq")? as u64,
        // An R2: 10 or 2.5 MS/s; a Mini: 6 or 3. The board takes its nearest.
        sample_rate: o.hz("--rate")?.unwrap_or(10e6) as u32,
        gains,
        bias_tee: o.flag("--bias-tee"),
        ..AirspySettings::default()
    };
    Ok(Box::new(AirspySource::open(s)?))
}

#[cfg(not(feature = "airspy"))]
fn open_airspy(_: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    bail!("built without the airspy feature")
}

#[cfg(feature = "rtlsdr")]
fn open_rtlsdr(o: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    use declab_io::{RtlGains, RtlSdrSource, RtlSettings};
    if let Some(r) = o.hz("--rate")?
        && (r - 2.048e6).abs() > 1.0
    {
        bail!("the RTL-SDR runs at 2.048 MS/s only");
    }
    let gains = match o.get("--gain") {
        // Rust note: `map_err(anyhow::Error::msg)` turns the parser's
        // `String` error into an anyhow one so `?` can pass it up.
        Some(g) => RtlGains::parse(g).map_err(anyhow::Error::msg)?,
        None => RtlGains::default(),
    };
    let ppm = match o.get("--ppm") {
        Some(p) => p.parse().context("--ppm PPM")?,
        None => 0.0,
    };
    let s = RtlSettings {
        center_hz: o.hz("--freq")?.context("--freq")? as u64,
        gains,
        ppm,
        bias_tee: o.flag("--bias-tee"),
        ..RtlSettings::default()
    };
    Ok(Box::new(RtlSdrSource::open(s)?))
}

#[cfg(not(feature = "rtlsdr"))]
fn open_rtlsdr(_: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    bail!("built without the rtlsdr feature")
}

/// The ADALM-PLUTO or Pluto+, receive only: `--pluto-uri` (auto: USB, else
/// 192.168.2.1; `ip:ADDRESS` for a Pluto+ on Ethernet), `--gain DB|agc`,
/// `--rate` (default 2.5 MS/s; 0.26-61.44 MS/s, though USB carries about
/// 6.8 MS/s at 16-bit), `--pluto-16bit` to refuse Tezuka's 8-bit IQ.
#[cfg(feature = "pluto")]
fn open_pluto(o: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    use declab_io::{EightBit, PlutoGain, PlutoSettings, PlutoSource};
    let gain = match o.get("--gain") {
        Some(g) if g.eq_ignore_ascii_case("agc") => PlutoGain::Agc,
        Some(g) => PlutoGain::Manual(g.parse().with_context(|| format!("--gain takes dB or agc for the Pluto, not {g:?}"))?),
        None => PlutoGain::default(),
    };
    let s = PlutoSettings {
        // Rust note: `parse()` goes through `PlutoUri`'s `FromStr`; its
        // error is a `String`, which `map_err` makes an anyhow error.
        uri: o.get("--pluto-uri").unwrap_or("auto").parse().map_err(anyhow::Error::msg)?,
        center_hz: o.hz("--freq")?.context("--freq")?,
        sample_rate: o.hz("--rate")?.unwrap_or(PLUTO_RATE),
        bandwidth: None,
        gain,
        eight_bit: if o.flag("--pluto-16bit") { EightBit::Off } else { EightBit::Auto },
    };
    let src = PlutoSource::open(s)?;
    let i = src.control().info().clone();
    println!("Pluto: {} over {}, firmware {}, {}-bit IQ", i.model, i.link, i.firmware, if i.eight_bit { 8 } else { 16 });
    Ok(Box::new(src))
}

/// The Pluto's default rate: wide enough for any narrowband decoder and
/// light on its USB link.
#[cfg(feature = "pluto")]
const PLUTO_RATE: f64 = 2.5e6;

#[cfg(not(feature = "pluto"))]
fn open_pluto(_: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    bail!("built without the pluto feature")
}

/// Two gain numbers, as `--gain A,B`.
#[cfg(any(feature = "fobos", feature = "sdrplay"))]
fn gain_pair(o: &Opts, what: &str) -> anyhow::Result<Option<(u8, u8)>> {
    let Some(g) = o.get("--gain") else { return Ok(None) };
    let p: Vec<u8> = g.split(',').map(str::parse).collect::<Result<_, _>>().with_context(|| format!("--gain {what}"))?;
    let [a, b] = p[..] else { bail!("--gain {what}") };
    Ok(Some((a, b)))
}

/// The RigExpert Fobos SDR, receive only (RigExpert's library is loaded at
/// run time): `--gain LNA,VGA` (LNA step 0-3, VGA step 0-31 of 2 dB),
/// `--rate` 8M to 50M, `--fobos-ext-clock` for 10 MHz on CLK IN.
#[cfg(feature = "fobos")]
fn open_fobos(o: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    use declab_io::{FobosGains, FobosSettings, FobosSource};
    let d = FobosSettings::default();
    let gains = gain_pair(o, "LNA,VGA (0-3, 0-31)")?.map_or(d.gains, |(lna, vga)| FobosGains { lna, vga }.snapped());
    let s = FobosSettings {
        center_hz: o.hz("--freq")?.context("--freq")? as u64,
        sample_rate: o.hz("--rate")?.unwrap_or(8e6) as u32,
        gains,
        external_clock: o.flag("--fobos-ext-clock"),
    };
    let src = FobosSource::open(s)?;
    let i = src.control().info().clone();
    println!("Fobos {}: hw {}, fw {}, {} {}", i.serial, i.hw_revision, i.fw_version, i.library, i.library_version);
    Ok(Box::new(src))
}

#[cfg(not(feature = "fobos"))]
fn open_fobos(_: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    bail!("built without the fobos feature")
}

/// An SDRplay RSP, receive only (SDRplay's API is loaded at run time):
/// `--gain LNASTATE,IFGR` (both reductions: LNA state 0 = most gain, IF gain
/// reduction 20-59 dB), `--rate` 2M to 10M, `--sdrplay-tuner-b` on an RSPduo.
#[cfg(feature = "sdrplay")]
fn open_sdrplay(o: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    use declab_io::{SdrplayGains, SdrplaySettings, SdrplaySource};
    let d = SdrplaySettings::default();
    let gains = gain_pair(o, "LNASTATE,IFGR (0-9, 20-59)")?.map_or(d.gains, |(lna, gr)| SdrplayGains { lna, gr }.snapped());
    let s = SdrplaySettings {
        center_hz: o.hz("--freq")?.context("--freq")? as u64,
        sample_rate: o.hz("--rate")?.unwrap_or(2e6) as u32,
        gains,
        tuner_b: o.flag("--sdrplay-tuner-b"),
    };
    let src = SdrplaySource::open(s)?;
    let i = src.control().info().clone();
    println!("SDRplay {} {}, tuner {}, API {:.2}", i.model, i.serial, i.tuner, i.api_version);
    Ok(Box::new(src))
}

#[cfg(not(feature = "sdrplay"))]
fn open_sdrplay(_: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    bail!("built without the sdrplay feature")
}

/// A USRP through UHD, receive only (uhd.dll is loaded at run time, Windows
/// only): `--uhd-args` picks the device (`serial=…`, `type=b200`, `addr=…`),
/// `--gain DB`, `--uhd-antenna RX2|TX/RX`.
#[cfg(all(windows, feature = "uhd"))]
fn open_uhd(o: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    use declab_io::{UhdSettings, UhdSource};
    let d = UhdSettings::default();
    let s = UhdSettings {
        device_args: o.get("--uhd-args").unwrap_or("").into(),
        center_hz: o.hz("--freq")?.context("--freq")?,
        rate: o.hz("--rate")?.unwrap_or(2e6),
        gain: o.get("--gain").map(str::parse).transpose().context("--gain DB")?.unwrap_or(d.gain),
        antenna: o.get("--uhd-antenna").map_or(d.antenna.clone(), String::from),
        ..d
    };
    Ok(Box::new(UhdSource::open(s)?))
}

#[cfg(not(all(windows, feature = "uhd")))]
fn open_uhd(_: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    bail!("built without the uhd feature (uhd.dll is loaded on Windows only)")
}

/// A radio behind DecSAT's `decsat-server`: `--remote HOST[:PORT]`, the
/// server's name for the radio in `--remote-radio` (its first if not given),
/// `--freq` and `--rate` for it, `--gain NAME=VALUE,…` by the server's stage
/// names. The password, if the server wants one, is read from
/// `--remote-password-file` (or the DECLAB_REMOTE_PASSWORD variable), so it
/// is not left in the shell's history. Receive only, as the server is.
#[cfg(feature = "remote")]
fn open_remote(o: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    use declab_io::remote::{ConnectOptions, IqParams, RadioRequest, RemoteIqSource};
    let password = match o.get("--remote-password-file") {
        Some(f) => Some(std::fs::read_to_string(f).with_context(|| format!("--remote-password-file {f}"))?.trim().to_string()),
        None => std::env::var("DECLAB_REMOTE_PASSWORD").ok(),
    };
    let mut gains = Vec::new();
    for part in o.get("--gain").unwrap_or("").split(',').filter(|p| !p.is_empty()) {
        let (name, v) = part.split_once('=').context("--gain NAME=VALUE,… for a remote radio")?;
        gains.push((name.to_string(), v.parse().with_context(|| format!("--gain {part}"))?));
    }
    let c = ConnectOptions {
        addr: o.get("--remote").context("give --remote HOST[:PORT]")?.into(),
        name: "declab".into(),
        password,
        takeover: o.flag("--remote-takeover"),
    };
    let radio = RadioRequest {
        key: o.get("--remote-radio").unwrap_or("").into(),
        center_hz: o.hz("--freq")?.context("--freq")?,
        sample_rate: o.hz("--rate")?.context("give --rate: one of the remote radio's rates")?,
        gains,
    };
    let p = IqParams {
        bits: o.get("--remote-bits").map(str::parse).transpose().context("--remote-bits 4|6|8|10|12|16")?.unwrap_or(8),
        zstd: if o.flag("--remote-zstd") { 1 } else { 0 },
        slice: None,
    };
    Ok(Box::new(RemoteIqSource::connect(&c, radio, p)?))
}

#[cfg(not(feature = "remote"))]
fn open_remote(_: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    bail!("built without the remote feature")
}

/// Raw IQ over the network. The stream carries no rate, so `--rate` is
/// required; `--freq` only labels the band (an rtl_tcp server is tuned to it).
fn open_net(url: &str, o: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    use declab_io::{NetIqSettings, NetIqSource, NetSample};
    let (mode, addr) = NetIqSettings::parse_url(url)?;
    let sample = match o.get("--iq") {
        Some(t) => NetSample::parse(t).with_context(|| format!("--iq {t}: int8, uint8, int16, int32 or float32"))?,
        None => NetSample::Cs8,
    };
    let s = NetIqSettings {
        mode,
        addr,
        sample,
        sample_rate: o.hz("--rate")?.context("give --rate: a network stream does not say its rate")?,
        center_hz: o.hz("--freq")?.unwrap_or(0.0),
    };
    Ok(Box::new(NetIqSource::open(s)?))
}

fn open_radio(name: &str, o: &Opts) -> anyhow::Result<Box<dyn IqSource>> {
    match name {
        "hackrf" => open_hackrf(o),
        // The HydraSDR RFOne speaks the Airspy R2's protocol.
        "airspy" | "hydrasdr" => open_airspy(o),
        "rtlsdr" | "rtl" => open_rtlsdr(o),
        "pluto" | "plutoplus" => open_pluto(o),
        "fobos" => open_fobos(o),
        "sdrplay" | "rsp" | "rspduo" => open_sdrplay(o),
        "uhd" | "usrp" => open_uhd(o),
        "remote" | "decsat" => open_remote(o),
        other => bail!("unknown radio {other:?} (hackrf, airspy, hydrasdr, rtlsdr, pluto, fobos, sdrplay, uhd or remote)"),
    }
}

fn selftest(id: &str) -> anyhow::Result<()> {
    let factory = declab_decoders::find(id).with_context(|| format!("no decoder {id:?}"))?;
    let spec = factory.input(20e6);
    let rate = spec.sample_rate.unwrap_or(20e6);
    let mut dec = factory.create();
    let mut sink = Sink::default();

    // White noise at -20 dBFS from a small xorshift, so no rand dependency.
    let mut state = 0x2545_f491_4f6c_dd1du64;
    let mut noise = || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state >> 40) as f32 / (1u64 << 24) as f32 - 0.5
    };
    let scale = 0.1 * 12f32.sqrt() / 2f32.sqrt();
    let mut iq = vec![Iq::default(); spec.block_len];
    let tuning = Tuning { center_hz: 0.0, sample_rate: rate, generation: 0 };

    let mut first = 0u64;
    while (first as f64) < rate {
        for s in iq.iter_mut() {
            *s = Iq::new(noise() * scale, noise() * scale);
        }
        let block = Block { iq: &iq, tuning, first_sample: first, dropped_before: 0, live: false };
        sink.clear();
        dec.process(&block, &mut sink);
        for m in &sink.measurements {
            println!("{:>10.0}  {:?}  {} = {:.2} {}", first, sink.lock, m.name, m.value, m.unit);
        }
        first += iq.len() as u64;
    }
    Ok(())
}
