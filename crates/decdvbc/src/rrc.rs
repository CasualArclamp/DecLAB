// made by CasualArclamp
//! The square-root raised cosine of EN 300 429 clause 9 (roll-off 0.15), in
//! the forms the modulator and the receiver need: a fine table to read at
//! any time offset, and a polyphase bank for a resampler.

/// EN 300 429 clause 9: the roll-off factor.
pub const ROLL_OFF: f64 = 0.15;

/// The square-root raised cosine at `u` symbol periods from its peak.
pub fn rrc(u: f64, alpha: f64) -> f64 {
    use std::f64::consts::PI;
    if u.abs() < 1e-9 {
        return 1.0 - alpha + 4.0 * alpha / PI;
    }
    let edge = 1.0 / (4.0 * alpha);
    if (u.abs() - edge).abs() < 1e-9 {
        return alpha / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * alpha)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * alpha)).cos());
    }
    let num = (PI * u * (1.0 - alpha)).sin() + 4.0 * alpha * u * (PI * u * (1.0 + alpha)).cos();
    num / (PI * u * (1.0 - (4.0 * alpha * u).powi(2)))
}

/// The pulse cut to ±`span` symbols, its outer half tapered by a raised
/// cosine (a Tukey window: a Hann taper over the whole span widens the
/// pulse and leaves about 1 % of a symbol in its neighbours).
pub fn pulse(u: f64, span: f64) -> f64 {
    let a = u.abs();
    if a >= span {
        return 0.0;
    }
    let w = if a <= span / 2.0 {
        1.0
    } else {
        0.5 + 0.5 * (std::f64::consts::PI * (2.0 * a / span - 1.0)).cos()
    };
    rrc(u, ROLL_OFF) * w
}

/// A polyphase bank of the pulse for a resampler whose input has `sps`
/// samples a symbol: phase p's taps give the output at a fraction p/P of an
/// input sample after the newest-but-`n/2 - 1` sample.
pub struct Polyphase {
    taps: Vec<f32>,
    /// Taps a phase.
    pub n: usize,
    pub phases: usize,
}

impl Polyphase {
    pub fn new(sps: f64, span: f64, phases: usize) -> Polyphase {
        // A multiple of 8 taps (the outer ones near zero), so the
        // resampler's sums run in 8 lanes.
        let n = ((2.0 * span * sps).ceil() as usize + 1).next_multiple_of(8);
        let half = (n / 2) as f64 - 1.0;
        let mut taps = Vec::with_capacity((phases + 1) * n);
        // Scaled so one phase sums to about 1 (unit gain at DC).
        let gain: f64 = (0..n).map(|j| pulse((half - j as f64) / sps, span)).sum();
        for p in 0..=phases {
            let mu = p as f64 / phases as f64;
            for j in 0..n {
                taps.push((pulse((mu + half - j as f64) / sps, span) / gain) as f32);
            }
        }
        Polyphase { taps, n, phases }
    }

    /// The taps for fraction `mu` (0 ≤ mu < 1), the nearest phase. Tap j
    /// goes with input sample `floor(t) - n/2 + 1 + j`.
    #[inline]
    pub fn phase(&self, mu: f64) -> &[f32] {
        // `+ 0.5` and a cast, not `round()`: without SSE4.1 that is a call
        // into the C library, at 14 million outputs a second.
        let p = (mu * self.phases as f64 + 0.5) as usize;
        &self.taps[p * self.n..(p + 1) * self.n]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_cascade_is_nyquist() {
        // Two pulses in cascade give the raised cosine: near zero at every
        // whole symbol but the middle one.
        let step = 1.0 / 64.0;
        let rc = |k: f64| -> f64 {
            let mut s = 0.0;
            let mut u = -12.0;
            while u <= 12.0 {
                s += pulse(u, 12.0) * pulse(k - u, 12.0) * step;
                u += step;
            }
            s
        };
        let peak = rc(0.0);
        for k in 1..6 {
            assert!(
                (rc(k as f64) / peak).abs() < 0.01,
                "symbol {k}: {}",
                rc(k as f64) / peak
            );
        }
    }

    #[test]
    fn the_formula_is_continuous_at_its_special_points() {
        let e = 1.0 / (4.0 * ROLL_OFF);
        assert!((rrc(e, ROLL_OFF) - rrc(e + 1e-6, ROLL_OFF)).abs() < 1e-4);
        assert!((rrc(0.0, ROLL_OFF) - rrc(1e-6, ROLL_OFF)).abs() < 1e-4);
    }
}
