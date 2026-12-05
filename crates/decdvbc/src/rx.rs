// made by CasualArclamp
//! The DVB-C receiver: the radio's samples in, transport packets out.
//!
//! ```text
//!  IQ â”€â–º matched filter + resampler to 2 samples a symbol (polyphase RRC)
//!     â”€â–º AGC â”€â–º Gardner timing loop (steers the resampler)
//!     â”€â–º T/2 equaliser: CMA (blind) â”€â–º carrier found from sâ´ â”€â–º decision directed
//!     â”€â–º carrier loop â”€â–º slicer â”€â–º differential code undone â”€â–º bytes
//!     â”€â–º outer decoder (DVB-T's: hunt, I = 12 deinterleaver, RS(204,188),
//!        energy dispersal) â”€â–º 188-byte packets
//! ```
//!
//! Blind start: the timing loop settles first, then the constant modulus
//! algorithm opens the eye whatever the carrier does (its cost has no
//! phase). The CMA's last 16384 outputs, raised to the fourth power, show a
//! line at four times the carrier offset (square and cross QAM both have
//! E[sâ´] < 0); its frequency and phase start the carrier loop, and the
//! equaliser goes over to decisions. The phase is then known to a quarter
//! turn, which the differential code of EN 300 429 clause 8 does not need.
//!
//! The constellation is tried in turn when not set (64-QAM, then 256-QAM):
//! each try has [`TRY_SYMBOLS`] for a Reed-Solomon block to correct. A
//! turned-over spectrum changes only the labels (the grid is symmetric), so
//! both readings run side by side until one gives a good block.

use decdvbt_rx::outer::{OuterDecoder, OuterStats};
use num_complex::Complex32 as Iq;
use rustfft::FftPlanner;

use crate::qam::{Constellation, Demapper, Order};
use crate::rrc::Polyphase;

/// Equaliser taps, half a symbol apart, and the tap that starts as 1.
const TAPS: usize = 16;
const CENTRE: usize = 8;
/// The matched filter's span either side, symbols, and its phases.
const MF_SPAN: f64 = 6.0;
const MF_PHASES: usize = 256;
/// Symbols for the timing loop alone, then for the CMA (the last
/// [`EST_SYMBOLS`] of them also feed the carrier estimate).
const TIMING_SYMBOLS: u64 = 8_000;
const CMA_SYMBOLS: u64 = 40_000;
const EST_SYMBOLS: usize = 16_384;
/// The sâ´ transform's length (zero padded): 4 Hz steps at 6.9 MBd, before
/// interpolation.
const EST_FFT: usize = 1 << 18;
/// Symbols a constellation is given to correct a block.
const TRY_SYMBOLS: u64 = 300_000;
/// Good blocks a reading must give in one try before it counts. On noise
/// RS(204,188) wrongly corrects about one block in 10^5, which at 34 000
/// blocks a second is a false block every few seconds; three in one try
/// (about 1100 blocks) do not come by chance.
const LOCK_BLOCKS: u32 = 3;
/// Symbols with no good block after which the lock is given up.
const LOST_SYMBOLS: u64 = 1_000_000;
/// CMA step sizes, first and after [`CMA_FAST`] symbols.
const CMA_MU: (f32, f32) = (2e-3, 4e-4);
const CMA_FAST: u64 = 15_000;
/// Decision-directed step size.
const DD_MU: f32 = 2e-4;
/// Loop bandwidths Ã— symbol period: timing (acquire, track) and carrier.
const TIMING_BN: (f64, f64) = (2e-3, 4e-4);
const CARRIER_BN: f64 = 3e-3;
/// The Gardner detector's slope near lock, per symbol of timing error, at
/// unit power (measured with roll-off 0.15: the test `gardner_slope`).
const GARDNER_SLOPE: f64 = 0.45;
/// The DC estimate's time constant, seconds.
const DC_SECONDS: f64 = 0.02;
/// Scope points kept (every other symbol).
const SCOPE: usize = 4096;

/// What the receiver is set to.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Config {
    pub sample_rate: f64,
    pub symbol_rate: f64,
    /// None: 64 then 256-QAM, tried in turn.
    pub order: Option<Order>,
    /// None: both readings tried.
    pub inverted: Option<bool>,
}

/// Where the receiver is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Stage {
    /// The timing loop settles.
    #[default]
    Timing,
    /// The CMA opens the eye.
    Blind,
    /// Decisions, waiting for a block that corrects.
    Decision,
    /// Blocks correct.
    Locked,
}

/// A snapshot for the card.
#[derive(Debug, Clone, Copy, Default)]
pub struct Status {
    pub stage: Stage,
    /// The constellation being decoded or tried.
    pub order: Option<Order>,
    /// The spectrum's sense, once a reading gave a good block.
    pub inverted: Option<bool>,
    pub mer_db: f32,
    pub cfo_hz: f64,
    /// The modulator's symbol clock against the setting.
    pub clock_ppm: f64,
    pub outer: OuterStats,
    pub symbols: u64,
}

/// One reading of the decisions (the spectrum one way or the other).
struct Path {
    inverted: bool,
    demap: Demapper,
    bytes: Vec<u8>,
    outer: OuterDecoder,
    /// Blocks that corrected in this reading.
    good: u32,
    /// When (symbols) a block last corrected, once [`LOCK_BLOCKS`] have.
    good_at: Option<u64>,
}

impl Path {
    fn new(order: Order, inverted: bool) -> Path {
        Path {
            inverted,
            demap: Demapper::new(order),
            bytes: Vec::with_capacity(16_384),
            outer: OuterDecoder::new(),
            good: 0,
            good_at: None,
        }
    }
}

/// PI loop gains for bandwidth `bn` Ã— update period, damping 0.707, a
/// detector of slope `kd` (Gardner F. M., Phaselock Techniques).
fn loop_gains(bn: f64, kd: f64) -> (f64, f64) {
    let zeta = std::f64::consts::FRAC_1_SQRT_2;
    let th = bn / (zeta + 0.25 / zeta);
    let d = 1.0 + 2.0 * zeta * th + th * th;
    (4.0 * zeta * th / d / kd, 4.0 * th * th / d / kd)
}

/// Î£ h[j]Â·x[j], `h.len()` a multiple of 8. Rust keeps a float sum in its
/// written order, which cannot use SIMD; eight sums side by side can, and
/// the compiler does.
#[inline]
fn dot_real(h: &[f32], x: &[f32]) -> f32 {
    let mut acc = [0f32; 8];
    for (hc, xc) in h.as_chunks::<8>().0.iter().zip(x.as_chunks::<8>().0) {
        for l in 0..8 {
            acc[l] += hc[l] * xc[l];
        }
    }
    acc.iter().sum()
}

/// Î£ w[j]Â·x[j], complex, in eight lanes as [`dot_real`].
#[inline]
fn dot_complex(w: &[Iq], x: &[Iq]) -> Iq {
    let (mut re, mut im) = ([0f32; 8], [0f32; 8]);
    for (wc, xc) in w.as_chunks::<8>().0.iter().zip(x.as_chunks::<8>().0) {
        for l in 0..8 {
            re[l] += wc[l].re * xc[l].re - wc[l].im * xc[l].im;
            im[l] += wc[l].re * xc[l].im + wc[l].im * xc[l].re;
        }
    }
    Iq::new(re.iter().sum(), im.iter().sum())
}

pub struct Receiver {
    cfg: Config,
    trials: Vec<Order>,
    trial: usize,
    cst: Constellation,
    // Matched filter and resampler.
    mf: Polyphase,
    /// The input not yet used, its real and imaginary parts apart (each
    /// filter sum is then two plain dot products, which vectorise).
    hist_re: Vec<f32>,
    hist_im: Vec<f32>,
    /// The input's DC (the radio's spike), once a block has been seen.
    dc: Option<Iq>,
    /// The next output's place in the input kept, samples.
    t: f64,
    /// Input samples between outputs (half a symbol), as set.
    step: f64,
    on_next: bool,
    // AGC.
    pow: f32,
    gain: f32,
    samples: u64,
    // Timing loop.
    prev_on: Iq,
    mid: Iq,
    integ: f64,
    tkp: f64,
    tki: f64,
    // Equaliser: the delay line twice over, newest at `di`.
    dl: Vec<Iq>,
    di: usize,
    w: Vec<Iq>,
    snapshot: Vec<Iq>,
    radius: f32,
    est: Vec<Iq>,
    // Carrier loop.
    /// e^(-jÎ¸), Î¸ the carrier's phase.
    rot: Iq,
    freq: f32,
    ckp: f32,
    cki: f32,
    // Progress.
    stage: Stage,
    count: u64,
    nsym: u64,
    paths: Vec<Path>,
    scratch: Vec<u8>,
    out: Vec<u8>,
    mer: f32,
    found_inverted: Option<bool>,
    /// Eye openings since the last lock (or start), for the log.
    tries: u64,
    scope: Vec<Iq>,
    scope_at: usize,
    log: Vec<String>,
}

impl Receiver {
    pub fn new(cfg: Config) -> Receiver {
        let trials = cfg
            .order
            .map_or_else(|| vec![Order::Qam64, Order::Qam256], |o| vec![o]);
        let sps_in = cfg.sample_rate / cfg.symbol_rate;
        let mf = Polyphase::new(sps_in, MF_SPAN, MF_PHASES);
        let (ckp, cki) = loop_gains(CARRIER_BN, 1.0);
        let mut r = Receiver {
            cfg,
            cst: Constellation::new(trials[0]),
            trials,
            trial: 0,
            t: mf.n as f64,
            mf,
            hist_re: Vec::new(),
            hist_im: Vec::new(),
            dc: None,
            step: sps_in / 2.0,
            on_next: true,
            pow: 0.0,
            gain: 1.0,
            samples: 0,
            prev_on: Iq::default(),
            mid: Iq::default(),
            integ: 0.0,
            tkp: 0.0,
            tki: 0.0,
            dl: vec![Iq::default(); 2 * TAPS],
            di: 0,
            w: Vec::new(),
            snapshot: Vec::new(),
            radius: 1.0,
            est: Vec::with_capacity(EST_SYMBOLS),
            rot: Iq::new(1.0, 0.0),
            freq: 0.0,
            ckp: ckp as f32,
            cki: cki as f32,
            stage: Stage::Timing,
            count: 0,
            nsym: 0,
            paths: Vec::new(),
            scratch: Vec::new(),
            out: Vec::new(),
            mer: 1.0,
            found_inverted: None,
            tries: 0,
            scope: Vec::with_capacity(SCOPE),
            scope_at: 0,
            log: Vec::new(),
        };
        r.set_timing(TIMING_BN.0);
        r.restart_equaliser();
        r
    }

    pub fn config(&self) -> Config {
        self.cfg
    }

    fn set_timing(&mut self, bn: f64) {
        // The detector's slope per input sample of error.
        let kd = GARDNER_SLOPE / (2.0 * self.step);
        (self.tkp, self.tki) = loop_gains(bn, kd);
    }

    fn restart_equaliser(&mut self) {
        self.w = vec![Iq::default(); TAPS];
        self.w[CENTRE] = Iq::new(1.0, 0.0);
        self.radius = self.cst.cma_radius();
        self.est.clear();
        self.mer = 1.0;
    }

    fn new_paths(&mut self) {
        let order = self.cst.order;
        self.paths = match self.cfg.inverted {
            Some(inv) => vec![Path::new(order, inv)],
            None => vec![Path::new(order, false), Path::new(order, true)],
        };
    }

    /// Lines for the log since the last call.
    pub fn take_log(&mut self) -> Vec<String> {
        std::mem::take(&mut self.log)
    }

    /// Recent equalised symbols, carrier removed.
    pub fn scope(&self) -> &[Iq] {
        &self.scope
    }

    pub fn status(&self) -> Status {
        let chosen = self
            .paths
            .iter()
            .find(|p| p.good_at.is_some())
            .or(self.paths.first());
        Status {
            stage: self.stage,
            order: Some(self.cst.order),
            inverted: self.found_inverted,
            mer_db: -10.0 * self.mer.max(1e-9).log10(),
            cfo_hz: f64::from(self.freq) * self.cfg.symbol_rate / std::f64::consts::TAU,
            clock_ppm: -self.integ / (2.0 * self.step) * 1e6,
            outer: chosen.map_or_else(OuterStats::default, |p| p.outer.stats),
            symbols: self.nsym,
        }
    }

    /// Take samples; whole transport packets (188 bytes each) go to `ts`.
    pub fn push(&mut self, x: &[Iq], ts: &mut Vec<u8>) {
        // The radio's DC spike (a HackRF's is strong) is a line in the
        // middle of the channel that the CMA cannot open the eye through:
        // the block's mean, smoothed over DC_SECONDS, is taken off. The
        // notch it makes is a few hundred hertz wide.
        if !x.is_empty() {
            let mean = x.iter().sum::<Iq>() / x.len() as f32;
            let k = 1.0 - (-(x.len() as f64) / (DC_SECONDS * self.cfg.sample_rate)).exp();
            self.dc = match self.dc {
                None => mean,
                Some(dc) => dc + (mean - dc) * k as f32,
            }
            .into();
        }
        let dc = self.dc.unwrap_or_default();
        self.hist_re.extend(x.iter().map(|s| s.re - dc.re));
        self.hist_im.extend(x.iter().map(|s| s.im - dc.im));
        let n = self.mf.n;
        let lead = n / 2 - 1;
        loop {
            let i = self.t as usize;
            if i + n - lead > self.hist_re.len() {
                break;
            }
            let taps = self.mf.phase(self.t - i as f64);
            let acc = Iq::new(
                dot_real(taps, &self.hist_re[i - lead..i - lead + n]),
                dot_real(taps, &self.hist_im[i - lead..i - lead + n]),
            );
            self.t += self.step;
            self.sample(acc);
        }
        let keep_from = (self.t as usize).saturating_sub(lead);
        self.hist_re.drain(..keep_from);
        self.hist_im.drain(..keep_from);
        self.t -= keep_from as f64;
        self.flush();
        ts.append(&mut self.out);
    }

    /// One output of the resampler, half a symbol after the last.
    #[inline]
    fn sample(&mut self, raw: Iq) {
        let p = raw.norm_sqr();
        if self.pow == 0.0 {
            self.pow = p.max(1e-20);
        }
        let a = if self.samples < 40_000 { 2e-3 } else { 2e-5 };
        self.pow += a * (p - self.pow);
        self.gain = 1.0 / self.pow.max(1e-20).sqrt();
        self.samples += 1;
        let y = raw * self.gain;
        self.di = if self.di == 0 { TAPS - 1 } else { self.di - 1 };
        self.dl[self.di] = y;
        self.dl[self.di + TAPS] = y;
        if self.on_next {
            // Gardner: the sample between two symbols against their
            // difference.
            let e = f64::from(((self.prev_on - y) * self.mid.conj()).re);
            self.prev_on = y;
            // The clock term held within ±1000 ppm, and a step's correction
            // within a quarter of a sample: noise alone must never walk the
            // resampler backwards past the samples it keeps.
            let max = 2e-3 * self.step;
            self.integ = (self.integ + self.tki * e).clamp(-max, max);
            self.t += (self.tkp * e + self.integ).clamp(-0.25, 0.25);
            self.symbol();
        } else {
            self.mid = y;
        }
        self.on_next = !self.on_next;
    }

    fn symbol(&mut self) {
        self.nsym += 1;
        self.count += 1;
        let xs = &self.dl[self.di..self.di + TAPS];
        let y = dot_complex(&self.w, xs);
        match self.stage {
            Stage::Timing => {
                if self.count >= TIMING_SYMBOLS {
                    self.stage = Stage::Blind;
                    self.count = 0;
                }
            }
            Stage::Blind => {
                // CMA: w -= Î¼ (|y|Â² - R) y x*.
                let mu = if self.count < CMA_FAST {
                    CMA_MU.0
                } else {
                    CMA_MU.1
                };
                let g = y * (mu * (y.norm_sqr() - self.radius));
                for (w, x) in self.w.iter_mut().zip(xs) {
                    *w -= g * x.conj();
                }
                if self.count + EST_SYMBOLS as u64 > CMA_SYMBOLS {
                    self.est.push(y);
                }
                self.keep_scope(y);
                if self.count >= CMA_SYMBOLS {
                    self.estimate();
                    self.snapshot = self.w.clone();
                    self.stage = Stage::Decision;
                    self.count = 0;
                    self.set_timing(TIMING_BN.1);
                    self.new_paths();
                }
            }
            Stage::Decision | Stage::Locked => {
                let rot = self.rot;
                let z = y * rot;
                let label = self.cst.slice(z);
                let d = self.cst.point(label);
                let err = d - z;
                // Phase error â‰ˆ angle of z from its decision.
                let pe = (z * d.conj()).im / d.norm_sqr();
                self.freq += self.cki * pe;
                // The phasor turned by -(freq + kpÂ·pe): a small angle, so
                // cos â‰ˆ 1 - aÂ²/2 and sin â‰ˆ a, its length put right now and
                // then.
                let a = self.freq + self.ckp * pe;
                self.rot *= Iq::new(1.0 - 0.5 * a * a, -a);
                if self.count.is_multiple_of(256) {
                    self.rot /= self.rot.norm();
                }
                // Once locked the taps change slowly: every other symbol is
                // enough, at twice the step.
                let locked = self.stage == Stage::Locked;
                if !locked || self.count.is_multiple_of(2) {
                    let g = err * rot.conj() * if locked { 2.0 * DD_MU } else { DD_MU };
                    for (w, x) in self.w.iter_mut().zip(xs) {
                        *w += g * x.conj();
                    }
                }
                self.mer += (err.norm_sqr() - self.mer) * (1.0 / 4096.0);
                self.keep_scope(z);
                for p in &mut self.paths {
                    let l = if p.inverted {
                        self.cst.slice(z.conj())
                    } else {
                        label
                    };
                    p.demap.push(l, &mut p.bytes);
                }
                if self.paths.first().is_some_and(|p| p.bytes.len() >= 8192) {
                    self.flush();
                }
            }
        }
    }

    fn keep_scope(&mut self, z: Iq) {
        if !self.nsym.is_multiple_of(2) {
            return;
        }
        if self.scope.len() < SCOPE {
            self.scope.push(z);
        } else {
            self.scope[self.scope_at] = z;
            self.scope_at = (self.scope_at + 1) % SCOPE;
        }
    }

    /// The carrier's frequency and phase from the CMA's outputs: the line
    /// of yâ´ at four times the offset, then its phase against E[sâ´].
    fn estimate(&mut self) {
        let k = self.est.len();
        let mut buf = vec![Iq::default(); EST_FFT];
        for (b, y) in buf.iter_mut().zip(&self.est) {
            let y2 = y * y;
            *b = y2 * y2;
        }
        FftPlanner::<f32>::new()
            .plan_fft_forward(EST_FFT)
            .process(&mut buf);
        let (peak, _) = buf
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.norm_sqr().total_cmp(&b.1.norm_sqr()))
            .expect("bins");
        let mag = |i: usize| buf[i % EST_FFT].norm();
        let (l, c, r) = (mag(peak + EST_FFT - 1), mag(peak), mag(peak + 1));
        let frac = if 2.0 * c - l - r > 0.0 {
            0.5 * (r - l) / (2.0 * c - l - r)
        } else {
            0.0
        };
        let mut bin = peak as f64 + f64::from(frac);
        if bin > EST_FFT as f64 / 2.0 {
            bin -= EST_FFT as f64;
        }
        let w = (std::f64::consts::TAU * bin / EST_FFT as f64 / 4.0) as f32;
        // The phase of the line at the block's first symbol.
        let mut ph = Iq::default();
        for (n, y) in self.est.iter().enumerate() {
            let a = -4.0 * w * n as f32;
            let y2 = y * y;
            ph += y2 * y2 * Iq::new(a.cos(), a.sin());
        }
        let th0 = (ph / self.cst.fourth).arg() / 4.0;
        self.freq = w;
        let theta = (f64::from(th0) + f64::from(w) * k as f64) as f32;
        self.rot = Iq::from_polar(1.0, -theta);
        self.est.clear();
        // Each try is about 43 ms: log the first for each constellation,
        // then one in a hundred.
        self.tries += 1;
        if self.tries <= self.trials.len() as u64 || self.tries.is_multiple_of(100) {
            self.log.push(format!(
                "DVB-C: eye open, carrier {:+.1} kHz, trying {}{}",
                f64::from(w) * self.cfg.symbol_rate / std::f64::consts::TAU / 1e3,
                self.cst.order.name(),
                if self.tries > self.trials.len() as u64 {
                    format!(" (try {}, no good block yet)", self.tries)
                } else {
                    String::new()
                }
            ));
        }
    }

    /// Bytes to the outer decoders; the lock is judged by their blocks.
    fn flush(&mut self) {
        let now = self.nsym;
        for p in &mut self.paths {
            let before = p.outer.stats.clean + p.outer.stats.corrected;
            self.scratch.clear();
            p.outer.push(&p.bytes, &mut self.scratch);
            p.bytes.clear();
            let after = p.outer.stats.clean + p.outer.stats.corrected;
            p.good = p.good.saturating_add((after - before) as u32);
            if after > before && p.good >= LOCK_BLOCKS {
                p.good_at = Some(now);
            }
            if p.good_at.is_some() {
                self.out.extend_from_slice(&self.scratch);
            }
        }
        // A reading that gave a good block settles the spectrum's sense.
        if self.paths.len() > 1
            && let Some(k) = self.paths.iter().position(|p| p.good_at.is_some())
        {
            let p = self.paths.swap_remove(k);
            self.paths = vec![p];
        }
        match self.stage {
            Stage::Decision => {
                if let Some(p) = self.paths.iter().find(|p| p.good_at.is_some()) {
                    self.found_inverted = Some(p.inverted);
                    self.stage = Stage::Locked;
                    self.tries = 0;
                    self.log.push(format!(
                        "DVB-C: locked, {}{}",
                        self.cst.order.name(),
                        if p.inverted {
                            ", spectrum inverted"
                        } else {
                            ""
                        }
                    ));
                } else if self.count >= TRY_SYMBOLS {
                    // Not this one: the next constellation, from the eye the
                    // CMA opened.
                    self.trial = (self.trial + 1) % self.trials.len();
                    self.cst = Constellation::new(self.trials[self.trial]);
                    self.w = self.snapshot.clone();
                    self.radius = self.cst.cma_radius();
                    self.mer = 1.0;
                    self.stage = Stage::Blind;
                    self.count = CMA_SYMBOLS - EST_SYMBOLS as u64;
                    self.paths.clear();
                }
            }
            Stage::Locked => {
                let last = self
                    .paths
                    .iter()
                    .filter_map(|p| p.good_at)
                    .max()
                    .unwrap_or(0);
                if now - last > LOST_SYMBOLS {
                    self.log.push("DVB-C: lock lost, starting again".into());
                    self.reacquire();
                }
            }
            _ => {}
        }
    }

    /// Back to the blind start, the timing kept; the constellation that last
    /// locked is tried first.
    fn reacquire(&mut self) {
        self.stage = Stage::Blind;
        self.count = 0;
        self.paths.clear();
        self.found_inverted = None;
        self.set_timing(TIMING_BN.0);
        self.restart_equaliser();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::{SimOptions, generate};
    use decdvbt_mod::ts::{TS_LEN, TestStream, check_test_payload};

    fn signal(opts: &SimOptions) -> Vec<Iq> {
        let mut x = Vec::new();
        generate::<()>(opts, &mut TestStream::default(), |b| {
            x.extend_from_slice(b);
            Ok(())
        })
        .unwrap();
        x
    }

    /// Packets out: (good test packets in sequence, flagged or broken ones).
    fn decode(x: &[Iq], cfg: Config) -> (Receiver, usize, usize) {
        let mut rx = Receiver::new(cfg);
        let mut ts = Vec::new();
        for b in x.chunks(100_000) {
            rx.push(b, &mut ts);
        }
        let pk = ts.as_chunks::<TS_LEN>().0;
        let good = pk
            .iter()
            .filter(|p| check_test_payload(&p[..]).is_some())
            .count();
        let bad = pk.iter().filter(|p| p[1] & 0x80 != 0).count();
        (rx, good, bad)
    }

    fn cfg(opts: &SimOptions) -> Config {
        Config {
            sample_rate: opts.sample_rate,
            symbol_rate: opts.symbol_rate,
            order: None,
            inverted: None,
        }
    }

    #[test]
    fn locks_on_64qam_with_offsets() {
        let opts = SimOptions {
            order: Order::Qam64,
            cn_db: Some(32.0),
            cfo_hz: 85_000.0,
            clock_ppm: 40.0,
            seconds: 0.4,
            ..SimOptions::default()
        };
        let (rx, good, bad) = decode(&signal(&opts), cfg(&opts));
        let s = rx.status();
        assert_eq!(s.stage, Stage::Locked, "{s:?}");
        assert_eq!(s.order, Some(Order::Qam64));
        assert_eq!(s.inverted, Some(false));
        assert!(good > 5000, "{good} good packets");
        assert_eq!(bad, 0);
        assert!((s.cfo_hz - 85_000.0).abs() < 500.0, "{s:?}");
        assert!((s.clock_ppm - 40.0).abs() < 10.0, "{s:?}");
    }

    #[test]
    fn finds_256qam_inverted_at_8_msps() {
        let opts = SimOptions {
            order: Order::Qam256,
            sample_rate: 8e6,
            cn_db: Some(38.0),
            cfo_hz: -40_000.0,
            clock_ppm: -25.0,
            inverted: true,
            seconds: 0.5,
            ..SimOptions::default()
        };
        let (rx, good, bad) = decode(&signal(&opts), cfg(&opts));
        let s = rx.status();
        assert_eq!(s.stage, Stage::Locked, "{s:?}");
        assert_eq!(s.order, Some(Order::Qam256));
        assert_eq!(s.inverted, Some(true));
        assert!(good > 5000, "{good} good packets");
        assert_eq!(bad, 0);
    }

    #[test]
    fn every_order_decodes_when_set() {
        for order in Order::ALL {
            let opts = SimOptions {
                order,
                cn_db: Some(40.0),
                cfo_hz: 12_000.0,
                seconds: 0.25,
                ..SimOptions::default()
            };
            let c = Config {
                order: Some(order),
                inverted: Some(false),
                ..cfg(&opts)
            };
            let (rx, good, bad) = decode(&signal(&opts), c);
            assert_eq!(
                rx.status().stage,
                Stage::Locked,
                "{order:?}: {:?}",
                rx.status()
            );
            assert!(good > 1000, "{order:?}: {good} good packets");
            assert_eq!(bad, 0, "{order:?}");
        }
    }

    #[test]
    fn a_dc_spike_is_removed() {
        // A HackRF's DC spike, 3 dB above the whole channel's power, with the
        // carrier 20 kHz from it (PR 33's recordings had one).
        let opts = SimOptions {
            order: Order::Qam256,
            cn_db: Some(36.0),
            cfo_hz: 20_000.0,
            seconds: 0.5,
            ..SimOptions::default()
        };
        let mut x = signal(&opts);
        let rms = (x.iter().map(|s| s.norm_sqr()).sum::<f32>() / x.len() as f32).sqrt();
        let dc = Iq::new(1.0, 0.6) * (rms * 1.41 / 1.166);
        for s in &mut x {
            *s += dc;
        }
        let (rx, good, bad) = decode(&x, cfg(&opts));
        let s = rx.status();
        assert_eq!(s.stage, Stage::Locked, "{s:?}");
        assert_eq!(s.order, Some(Order::Qam256));
        assert!(good > 5000, "{good} good packets");
        assert_eq!(bad, 0);
    }

    #[test]
    fn noise_alone_never_locks() {
        let opts = SimOptions {
            level: 0.0,
            cn_db: None,
            seconds: 0.3,
            ..SimOptions::default()
        };
        let mut x = signal(&opts);
        let mut rng = decdvbt_mod::rng::Rng::new(9);
        for s in &mut x {
            let (a, b) = rng.gaussian_pair();
            *s = Iq::new(a as f32, b as f32) * 0.1;
        }
        let (rx, good, _) = decode(&x, cfg(&opts));
        assert_ne!(rx.status().stage, Stage::Locked);
        assert_eq!(good, 0);
    }

    /// Where the receiver's time goes: the resampler's sums alone, then the
    /// whole receiver, per second of a 10 MS/s signal.
    #[test]
    #[ignore]
    fn cpu_parts() {
        let opts = SimOptions {
            cn_db: Some(30.0),
            seconds: 1.0,
            ..SimOptions::default()
        };
        let x = signal(&opts);
        let mf = Polyphase::new(opts.sample_rate / opts.symbol_rate, MF_SPAN, MF_PHASES);
        let t0 = std::time::Instant::now();
        let mut t = mf.n as f64;
        let step = opts.sample_rate / opts.symbol_rate / 2.0;
        let re: Vec<f32> = x.iter().map(|s| s.re).collect();
        let im: Vec<f32> = x.iter().map(|s| s.im).collect();
        let mut acc = Iq::default();
        while (t as usize) + mf.n < x.len() {
            let i = t as usize;
            let (a, b) = (i + 1 - mf.n / 2, i + 1 - mf.n / 2 + mf.n);
            let h = mf.phase(t - i as f64);
            acc += Iq::new(dot_real(h, &re[a..b]), dot_real(h, &im[a..b]));
            t += step;
        }
        println!(
            "resampler: {:.3} s ({} taps) {acc}",
            t0.elapsed().as_secs_f64(),
            mf.n
        );
        let t0 = std::time::Instant::now();
        let (rx, good, _) = decode(&x, cfg(&opts));
        println!(
            "receiver: {:.3} s, {good} packets, {:?}",
            t0.elapsed().as_secs_f64(),
            rx.status().stage
        );
    }

    /// The Gardner detector's mean output against a fixed timing error, at
    /// 2 samples a symbol. With the "on" outputs at the symbols the slope is
    /// -[`GARDNER_SLOPE`] a symbol; with them half way between, the sign
    /// turns over (the unstable point). Which one this run shows depends on
    /// `mf.n`, where the first output lands.
    #[test]
    #[ignore]
    fn gardner_slope() {
        let opts = SimOptions {
            sample_rate: 13.8e6,
            seconds: 0.05,
            ..SimOptions::default()
        };
        let x = signal(&opts);
        for off in [-0.1, -0.05, 0.0, 0.05, 0.1] {
            let rx = Receiver::new(cfg(&opts));
            let mut sum = 0.0;
            let mut n = 0;
            // Run the filter by hand: outputs at 2 a symbol, offset `off`
            // symbols.
            let mf = &rx.mf;
            let lead = mf.n / 2 - 1;
            let mut t = mf.n as f64 + off * 2.0 * rx.step;
            let mut outs = Vec::new();
            while (t as usize) + mf.n < x.len() {
                let i = t as usize;
                let taps = mf.phase(t - i as f64);
                let mut acc = Iq::default();
                for (h, s) in taps.iter().zip(&x[i - lead..]) {
                    acc += s * h;
                }
                outs.push(acc);
                t += rx.step;
            }
            let p = outs.iter().map(|s| s.norm_sqr()).sum::<f32>() / outs.len() as f32;
            for k in (2..outs.len()).step_by(2) {
                sum += f64::from(((outs[k - 2] - outs[k]) * outs[k - 1].conj()).re / p);
                n += 1;
            }
            println!("offset {off:+.2} symbol: mean {:+.4}", sum / n as f64);
        }
    }
}
