// made by CasualArclamp
//! Finds a frame by its sync word and demodulates it.
//!
//! **Sync.** The FM discriminator's phase, averaged over a symbol, is
//! correlated with the sync word at every sample. The correlation is
//! normalised, with the mean taken out, so level and tuning offset do not
//! matter. The fit also gives the tuning offset and the deviation.
//!
//! **Symbols.** Each symbol is correlated with both tones (the matched
//! filter for FSK), not sliced from the discriminator: that is what gains
//! at low C/N. The phase is continuous, so three symbols together tell more
//! about the middle one than it does alone: the decision takes the best of
//! the eight three-symbol patterns.

use declab_core::Iq;
use std::f64::consts::TAU;

/// Bits the tuning offset is measured over.
const PILOT: usize = 256;

/// The transmitters round their pulses (GFSK) and our filters round them
/// more, so the average over a symbol shows the deviation about a quarter
/// low. Found with the simulator (BT 0.5): uncorrected, the RS41 needs 3 dB
/// more signal.
const SHAPE: f64 = 1.33;

/// What a receiver chain listens for.
pub struct Spec {
    /// Symbols (Manchester: chips) a second.
    pub baud: f64,
    /// The sync word, one character a symbol, '1' the higher tone.
    pub sync: &'static str,
    /// The least correlation taken for a sync word.
    pub threshold: f32,
    /// Two chips a bit.
    pub manchester: bool,
    /// Low-pass filter (Hz) before the discriminator, if the channel is
    /// wider than the signal.
    pub lowpass_hz: Option<f64>,
}

/// A sync word found: where, and what the signal is like there.
#[derive(Debug, Clone, Copy)]
pub struct Hit {
    /// Sample (of the buffer) at which the sync word starts.
    pub start: f64,
    pub score: f32,
    /// Hz; the deviation is negative when the signal is inverted.
    pub offset_hz: f64,
    pub deviation_hz: f64,
}

/// One protocol's buffer and sync search. Samples stay until
/// [`advance`](Self::advance) passes them.
pub struct Finder {
    spec: Spec,
    rate: f64,
    /// Samples a symbol.
    pub sps: f64,
    sync: Vec<f32>,
    sync_sum: f32,
    /// The channel as it came, and its discriminator's phase (cycles)
    /// after each sample.
    pub iq: Vec<Iq>,
    phase: Vec<f64>,
    fir: Vec<f32>,
    /// Filter memory: the last `fir.len()` − 1 input samples come first.
    tail: Vec<Iq>,
    last: Iq,
    scan: usize,
    /// Samples dropped from the front so far.
    pub dropped: u64,
}

/// A Hamming-windowed low-pass filter with an odd number of taps.
fn lowpass(cut: f64, taps: usize) -> Vec<f32> {
    let mid = (taps / 2) as f64;
    let h: Vec<f64> = (0..taps)
        .map(|i| {
            let x = i as f64 - mid;
            let s = if x == 0.0 {
                2.0 * cut
            } else {
                (TAU * cut * x).sin() / (std::f64::consts::PI * x)
            };
            s * (0.54 + 0.46 * (std::f64::consts::PI * x / mid).cos())
        })
        .collect();
    let sum: f64 = h.iter().sum();
    h.iter().map(|v| (v / sum) as f32).collect()
}

impl Finder {
    pub fn new(spec: Spec, rate: f64) -> Self {
        let sync: Vec<f32> = spec
            .sync
            .bytes()
            .map(|b| if b == b'1' { 1.0 } else { -1.0 })
            .collect();
        let fir = spec
            .lowpass_hz
            .map_or(Vec::new(), |f| lowpass(f / rate, 33));
        let mut f = Finder {
            sps: rate / spec.baud,
            sync_sum: sync.iter().sum(),
            sync,
            spec,
            rate,
            iq: Vec::new(),
            phase: Vec::new(),
            tail: Vec::new(),
            last: Iq::default(),
            fir,
            scan: 0,
            dropped: 0,
        };
        f.reset();
        f
    }

    pub fn reset(&mut self) {
        self.iq.clear();
        self.phase.clear();
        // Half a filter of zeros, so that its delay cancels out.
        self.tail = vec![Iq::default(); self.fir.len() / 2];
        self.last = Iq::default();
        self.scan = 0;
        self.dropped = 0;
    }

    pub fn push(&mut self, iq: &[Iq]) {
        self.iq.extend_from_slice(iq);
        let filtered;
        let z: &[Iq] = if self.fir.is_empty() {
            iq
        } else {
            self.tail.extend_from_slice(iq);
            filtered = self
                .tail
                .windows(self.fir.len())
                .map(|w| {
                    // The filter is symmetric: fold it, half the products.
                    let n = w.len();
                    let mid = n / 2;
                    let mut s = w[mid] * self.fir[mid];
                    for i in 0..mid {
                        s += (w[i] + w[n - 1 - i]) * self.fir[i];
                    }
                    s
                })
                .collect::<Vec<Iq>>();
            let keep = self.tail.len() - (self.fir.len() - 1).min(self.tail.len());
            self.tail.drain(..keep);
            &filtered
        };
        let mut p = self.phase.last().copied().unwrap_or(0.0);
        for &s in z {
            p += f64::from((s * self.last.conj()).arg()) / TAU;
            self.phase.push(p);
            self.last = s;
        }
    }

    /// Phase at a fractional sample.
    #[inline]
    fn phase_at(&self, t: f64) -> f64 {
        let i = t as usize;
        let f = t - i as f64;
        self.phase[i] + f * (self.phase[i + 1] - self.phase[i])
    }

    /// The correlation with a sync word starting at sample `n`, the
    /// deviation and the offset (cycles a symbol).
    fn fit(&self, n: usize) -> (f32, f64, f64) {
        let len = self.sync.len() as f64;
        let (mut sx, mut sxx, mut sxh) = (0.0f64, 0.0f64, 0.0f64);
        let mut a = self.phase_at(n as f64);
        for (k, &h) in self.sync.iter().enumerate() {
            let b = self.phase_at(n as f64 + (k + 1) as f64 * self.sps);
            let x = b - a;
            a = b;
            sx += x;
            sxx += x * x;
            sxh += x * f64::from(h);
        }
        let sh = f64::from(self.sync_sum);
        let cov = sxh - sx * sh / len;
        let var_x = (sxx - sx * sx / len).max(1e-12);
        let var_h = len - sh * sh / len;
        let dev = cov / var_h;
        let score = cov / (var_x * var_h).sqrt();
        (score as f32, dev, (sx - dev * sh) / len)
    }

    /// The next sync word, once all of it is in the buffer.
    pub fn find(&mut self) -> Option<Hit> {
        let span = (self.sync.len() as f64 * self.sps).ceil() as usize + 2;
        // Room for the search for the peak, one symbol on.
        let ahead = span + self.sps.ceil() as usize + 1;
        while self.scan + ahead < self.phase.len() {
            let (s, ..) = self.fit(self.scan);
            if s.abs() < self.spec.threshold {
                self.scan += 1;
                continue;
            }
            // The best within a symbol, and the peak between the samples.
            let (mut best, mut top) = (self.scan, s.abs());
            for n in self.scan + 1..=self.scan + self.sps as usize {
                let v = self.fit(n).0.abs();
                if v > top {
                    (best, top) = (n, v);
                }
            }
            let (score, dev, off) = self.fit(best);
            let mut start = best as f64;
            if best > 0 {
                let l = self.fit(best - 1).0.abs();
                let r = self.fit(best + 1).0.abs();
                let curve = l - 2.0 * top + r;
                if curve < 0.0 {
                    start += f64::from((0.5 * (l - r) / curve).clamp(-0.5, 0.5));
                }
            }
            self.scan = best;
            return Some(Hit {
                start,
                score,
                offset_hz: off * self.spec.baud,
                deviation_hz: dev * self.spec.baud * SHAPE,
            });
        }
        None
    }

    /// Whether `symbols` from the start of `hit` have arrived.
    pub fn has(&self, hit: &Hit, symbols: usize) -> bool {
        hit.start + (symbols + 2) as f64 * self.sps + 2.0 < self.iq.len() as f64
    }

    /// Continue the search `symbols` after `hit`, and drop what is before.
    pub fn advance(&mut self, hit: &Hit, symbols: usize) {
        self.scan = self
            .scan
            .max((hit.start + symbols as f64 * self.sps) as usize)
            .max(hit.start as usize + 1);
    }

    /// Drop the samples already searched (call it now and then).
    pub fn trim(&mut self) {
        let n = self.scan.saturating_sub(1).min(self.phase.len());
        if n > 24_000 {
            self.iq.drain(..n);
            self.phase.drain(..n);
            self.scan -= n;
            self.dropped += n as u64;
        }
    }

    /// One symbol against one tone (`w` radians a sample from the offset),
    /// phase counted from the symbol's start `t`.
    fn tone(&self, t: f64, off: f64, w: f64) -> Iq {
        let end = t + self.sps;
        // Sample n stands for n − ½ to n + ½; the ones at the edges count
        // in part.
        let first = (t + 0.5).floor().max(0.0) as usize;
        let last = ((end + 0.5).floor() as usize).min(self.iq.len() - 1);
        let step = Iq::from_polar(1.0, -(off + w) as f32);
        // The offset's phase runs on through the frame; the tone's starts
        // afresh each symbol.
        let begin = -(off * first as f64 + w * (first as f64 - t));
        let mut r = Iq::from_polar(1.0, (begin % TAU) as f32);
        let mut sum = Iq::default();
        for (n, &s) in (first..).zip(&self.iq[first..=last]) {
            let lo = (n as f64 - 0.5).max(t);
            let hi = (n as f64 + 0.5).min(end);
            sum += s * r * (hi - lo).max(0.0) as f32;
            r *= step;
        }
        sum
    }

    /// `bits` soft bits (positive is 1) from `skip` symbols after the start
    /// of `hit`.
    ///
    /// For Manchester a bit is two chips, 1 low then high, 0 high then low
    /// (as the sync word is written).
    ///
    /// Two passes: the sync word alone gives the offset to a few hundred
    /// hertz only, so the first pass over up to [`PILOT`] bits measures
    /// what is left of it from the phase from bit to bit.
    /// `hit` gets the better offset.
    pub fn soft_bits(&self, hit: &mut Hit, skip: usize, bits: usize) -> Vec<f32> {
        let (_, turn) = self.pass(hit, skip, bits.min(PILOT));
        let chips = if self.spec.manchester { 2.0 } else { 1.0 };
        hit.offset_hz += f64::from(turn.arg()) / TAU * self.spec.baud / chips;
        self.pass(hit, skip, bits).0
    }

    /// The soft bits, and the mean turn of the phase over a bit that the
    /// offset leaves.
    fn pass(&self, hit: &Hit, skip: usize, bits: usize) -> (Vec<f32>, Iq) {
        let k = TAU / self.rate;
        let off = hit.offset_hz * k;
        let w = hit.deviation_hz * k;
        let turn = Iq::from_polar(1.0, -(w * self.sps) as f32);
        let chips = if self.spec.manchester { 2 } else { 1 };
        let mut t = hit.start + skip as f64 * self.sps;
        let quarter = 0.25 * self.sps;
        // Each bit's correlation with a 0 and with a 1.
        let mut c: Vec<[Iq; 2]> = Vec::with_capacity(bits);
        for _ in 0..bits {
            let mut sym = [[Iq::default(); 2]; 2];
            for s in sym.iter_mut().take(chips) {
                *s = [self.tone(t, off, -w), self.tone(t, off, w)];
                // Timing: the tone that won, a quarter symbol early and late.
                let win = if s[1].norm_sqr() > s[0].norm_sqr() {
                    w
                } else {
                    -w
                };
                let early = self.tone(t - quarter, off, win).norm();
                let late = self.tone(t + quarter, off, win).norm();
                let e = f64::from((late - early) / (late + early).max(1e-20));
                t += self.sps * (1.0 + 0.05 * e);
            }
            c.push(if chips == 1 {
                sym[0]
            } else {
                // The second chip starts where the first one's phase ended.
                [
                    sym[0][1] + sym[1][0] * turn,
                    sym[0][0] + sym[1][1] * turn.conj(),
                ]
            });
        }
        // The phase a bit moves on by: none for Manchester.
        let step = if chips == 1 {
            [turn.conj(), turn]
        } else {
            [Iq::new(1.0, 0.0); 2]
        };
        let none = [Iq::default(); 2];
        let soft: Vec<f32> = (0..bits)
            .map(|i| {
                let a = if i > 0 { c[i - 1] } else { none };
                let z = c.get(i + 1).copied().unwrap_or(none);
                let mut best = [0.0f32; 2];
                for p in 0..8usize {
                    let (x, y, n) = (p & 1, p >> 1 & 1, p >> 2);
                    let s = a[x] + (c[i][y] + z[n] * step[y]) * step[x];
                    best[y] = best[y].max(s.norm());
                }
                best[1] - best[0]
            })
            .collect();
        let won = |i: usize| usize::from(soft[i] > 0.0);
        let left = (1..bits)
            .map(|i| c[i][won(i)] * (c[i - 1][won(i - 1)] * step[won(i - 1)].conj()).conj())
            .sum();
        (soft, left)
    }
}
