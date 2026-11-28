// made by CasualArclamp
//! A DVB-C test signal: transport packets through the outer coder (DVB-T's,
//! the same in EN 300 429 clause 7), the byte to m-tuple conversion and the
//! differential code (clause 8), the constellation and the square-root
//! raised cosine (clause 9), then a channel: the radio's sample rate, a
//! carrier offset, a symbol clock offset, a turned-over spectrum and white
//! noise.
//!
//! C/N is the carrier's power over the noise in a bandwidth of the symbol
//! rate (so C/N = Es/N0).

use decdvbt_mod::outer::OuterEncoder;
use decdvbt_mod::rng::Rng;
use decdvbt_mod::ts::{TS_LEN, TsSource};
use num_complex::Complex32 as Iq;

use crate::qam::{Constellation, Mapper, Order};
use crate::rrc::pulse;

/// What to make.
#[derive(Debug, Clone)]
pub struct SimOptions {
    pub order: Order,
    /// Symbols a second, as the modulator is set (6.9 MBd by default).
    pub symbol_rate: f64,
    /// The modulator's clock error: it sends at symbol_rate × (1 + ppm/10⁶).
    pub clock_ppm: f64,
    /// Samples a second out.
    pub sample_rate: f64,
    /// None: no noise.
    pub cn_db: Option<f64>,
    pub cfo_hz: f64,
    /// The spectrum turned over (an odd number of mixers above the band).
    pub inverted: bool,
    pub seconds: f64,
    /// The carrier's RMS out (full scale 1).
    pub level: f32,
    pub seed: u64,
}

impl Default for SimOptions {
    fn default() -> Self {
        SimOptions {
            order: Order::Qam64,
            symbol_rate: 6.9e6,
            clock_ppm: 0.0,
            sample_rate: 10e6,
            cn_db: None,
            cfo_hz: 0.0,
            inverted: false,
            seconds: 1.0,
            level: 0.25,
            seed: 1,
        }
    }
}

/// The pulse's span either side of its peak, symbols, and its table's steps
/// a symbol.
const SPAN: f64 = 10.0;
const STEPS: usize = 1024;
/// Samples handed to the sink at a time.
const BLOCK: usize = 65_536;

/// The bytes the TS source gives as interleaved RS blocks, then symbols.
struct Symbols<'a> {
    ts: &'a mut dyn TsSource,
    outer: OuterEncoder,
    mapper: Mapper,
    cst: Constellation,
    bytes: Vec<u8>,
    labels: Vec<u16>,
}

impl Symbols<'_> {
    fn more(&mut self, out: &mut Vec<Iq>) {
        let mut pkt = [0u8; TS_LEN];
        self.ts.next_packet(&mut pkt);
        self.bytes.clear();
        self.outer.push_packet(&pkt, &mut self.bytes);
        self.labels.clear();
        self.mapper.push(&self.bytes, &mut self.labels);
        out.extend(self.labels.iter().map(|&l| self.cst.point(l)));
    }
}

/// Make the signal; it goes to `sink` a block at a time.
pub fn generate<E>(
    opts: &SimOptions,
    ts: &mut dyn TsSource,
    mut sink: impl FnMut(&[Iq]) -> Result<(), E>,
) -> Result<(), E> {
    let mut src = Symbols {
        ts,
        outer: OuterEncoder::default(),
        mapper: Mapper::new(opts.order),
        cst: Constellation::new(opts.order),
        bytes: Vec::new(),
        labels: Vec::new(),
    };
    let table: Vec<f32> = (0..=2 * SPAN as usize * STEPS)
        .map(|i| pulse(i as f64 / STEPS as f64 - SPAN, SPAN) as f32)
        .collect();
    // E|y|² for unit-power symbols is the pulse's energy ∫g².
    let energy: f64 = table
        .iter()
        .map(|&g| f64::from(g) * f64::from(g))
        .sum::<f64>()
        / STEPS as f64;
    let gain = opts.level / energy.sqrt() as f32;
    let sigma = opts.cn_db.map_or(0.0, |cn| {
        // Noise over the whole sample rate, scaled from the symbol rate's
        // bandwidth.
        let n = f64::from(opts.level).powi(2) * opts.sample_rate
            / (opts.symbol_rate * 10f64.powf(cn / 10.0));
        (n / 2.0).sqrt()
    });
    let rs = opts.symbol_rate * (1.0 + opts.clock_ppm * 1e-6);
    let per_sample = rs / opts.sample_rate;
    let w = std::f64::consts::TAU * opts.cfo_hz / opts.sample_rate;
    let mut rng = Rng::new(opts.seed);

    // syms[i] is symbol `base + i`.
    let mut syms: Vec<Iq> = Vec::new();
    let mut base = 0usize;
    let total = (opts.seconds * opts.sample_rate) as usize;
    let mut out = Vec::with_capacity(BLOCK);
    let mut n = 0usize;
    while n < total {
        out.clear();
        while out.len() < BLOCK && n < total {
            let u = n as f64 * per_sample;
            let k0 = (u - SPAN).ceil().max(0.0) as usize;
            let k1 = (u + SPAN).floor() as usize;
            while base + syms.len() <= k1 {
                src.more(&mut syms);
            }
            if k0 > base + 4096 {
                syms.drain(..k0 - base);
                base = k0;
            }
            let mut y = Iq::new(0.0, 0.0);
            for k in k0..=k1 {
                // Table position of u - k, linearly between steps.
                let x = (u - k as f64 + SPAN) * STEPS as f64;
                let i = x as usize;
                let f = (x - i as f64) as f32;
                let g = table[i] + f * (table[(i + 1).min(table.len() - 1)] - table[i]);
                y += syms[k - base] * g;
            }
            y *= gain;
            if opts.inverted {
                y = y.conj();
            }
            let ph = w * n as f64;
            y *= Iq::new(ph.cos() as f32, ph.sin() as f32);
            if sigma > 0.0 {
                let (a, b) = rng.gaussian_pair();
                y += Iq::new((a * sigma) as f32, (b * sigma) as f32);
            }
            out.push(y);
            n += 1;
        }
        sink(&out)?;
    }
    Ok(())
}

/// The useful bit rate of a channel: m bits a symbol, 188 of each 204 bytes.
pub fn ts_rate(order: Order, symbol_rate: f64) -> f64 {
    symbol_rate * f64::from(order.bits()) * 188.0 / 204.0
}
