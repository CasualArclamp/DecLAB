// made by CasualArclamp
//! Vaisala RS41 frames.
//!
//! Layout, whitening and calibration: rs1729/RS `demod/mod/rs41mod.c`
//! (zilog80, GPL-3.0); the pressure and the full humidity formula are
//! DF9DQ's, through it. A frame is 320 bytes (518 with extra sensors),
//! exclusive-ored with a 64-byte mask, least significant bit first:
//!
//! | Bytes | |
//! |---|---|
//! | 0x000–0x007 | header |
//! | 0x008–0x037 | parity of two interleaved Reed–Solomon codes, 24 bytes each |
//! | 0x038 | 0x0F, or 0xF0 for the long frame |
//! | 0x039– | blocks: identity, length, data, CRC-16 |

use std::collections::HashMap;

use decdvbt_fec::rs::ReedSolomon;

use crate::time::{LEAP_S, utc};
use crate::{Telemetry, course};

pub const FRAME: usize = 320;
pub const LONG_FRAME: usize = 518;
/// The first 8 bytes on the air, after whitening, lowest tone '0'.
pub const SYNC: &str = "0000100001101101010100111000100001000100011010010100100000011111";
pub const HEADER: [u8; 8] = [0x86, 0x35, 0xF4, 0x40, 0x93, 0xDF, 0x1A, 0x60];

#[rustfmt::skip]
pub const MASK: [u8; 64] = [
    0x96, 0x83, 0x3E, 0x51, 0xB1, 0x49, 0x08, 0x98, 0x32, 0x05, 0x59, 0x0E, 0xF9, 0x44, 0xC6, 0x26,
    0x21, 0x60, 0xC2, 0xEA, 0x79, 0x5D, 0x6D, 0xA1, 0x54, 0x69, 0x47, 0x0C, 0xDC, 0xE8, 0x5C, 0xF1,
    0xF7, 0x76, 0x82, 0x7F, 0x07, 0x99, 0xA2, 0x2C, 0x93, 0x7C, 0x30, 0x63, 0xF5, 0x10, 0x2E, 0x61,
    0xD0, 0xBC, 0xB4, 0xB6, 0x06, 0xAA, 0xF4, 0x23, 0x78, 0x6E, 0x3B, 0xAE, 0xBF, 0x7B, 0x4C, 0xC1,
];

const PARITY: usize = 24;
const MESSAGE_AT: usize = 0x38;

/// Block identities, and where each is in a standard frame.
const STATUS: u8 = 0x79;
const PTU: u8 = 0x7A;
/// Temperature and humidity only, of an RS41-SGM that is not encrypted.
const TU: u8 = 0x7F;
const GPS_TIME: u8 = 0x7C;
const GPS_POSITION: u8 = 0x7B;
/// Position, date and time in one (firmware from 2023 on).
const POSITION_TIME: u8 = 0x82;
const ENCRYPTED: u8 = 0x80;
const PLACES: [usize; 6] = [0x39, 0x65, 0x93, 0xB5, 0x112, 0x12B];

/// CRC-16, polynomial 0x1021, from 0xFFFF.
pub fn crc16(data: &[u8]) -> u16 {
    data.iter().fold(0xFFFF, |mut c: u16, &b| {
        c ^= u16::from(b) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                c << 1 ^ 0x1021
            } else {
                c << 1
            };
        }
        c
    })
}

/// Which byte of a frame is byte `i` of codeword `cw` as [`ReedSolomon`]
/// takes it, highest power first. The sonde sends the lowest power first.
fn place(cw: usize, i: usize, k: usize) -> usize {
    if i < k {
        MESSAGE_AT + 2 * (k - 1 - i) + cw
    } else {
        8 + PARITY * cw + (k + PARITY - 1 - i)
    }
}

/// Put the parity into a frame.
pub fn encode(frame: &mut [u8]) {
    let k = (frame.len() - MESSAGE_AT) / 2;
    let rs = ReedSolomon::new(k + PARITY, k);
    for cw in 0..2 {
        let mut b: Vec<u8> = (0..rs.n).map(|i| frame[place(cw, i, k)]).collect();
        rs.encode(&mut b);
        for (i, &v) in b.iter().enumerate() {
            frame[place(cw, i, k)] = v;
        }
    }
}

/// Correct a frame (header included, whitening off) with the soft bits it
/// was sliced from. The bytes corrected, `None` if a codeword failed; the
/// one that did not is still put right.
///
/// A codeword that fails is tried again with its least reliable bits
/// turned over, one more each time.
fn correct(frame: &mut [u8], soft: &[f32]) -> Option<u32> {
    let k = (frame.len() - MESSAGE_AT) / 2;
    let rs = ReedSolomon::new(k + PARITY, k);
    let mut fixed = Some(0);
    for cw in 0..2 {
        let clean: Vec<u8> = (0..rs.n).map(|i| frame[place(cw, i, k)]).collect();
        let mut weak: Vec<(f32, usize, u8)> = Vec::new();
        let mut found = None;
        for turned in 0..=12usize {
            if turned == 1 {
                weak = (0..rs.n * 8)
                    .map(|b| {
                        let at = place(cw, b / 8, k) * 8 + b % 8;
                        (soft[at].abs(), b / 8, 1 << (b % 8))
                    })
                    .collect();
                weak.sort_by(|a, b| a.0.total_cmp(&b.0));
            }
            let mut b = clean.clone();
            for &(_, i, bit) in weak.iter().take(turned) {
                b[i] ^= bit;
            }
            if rs.decode(&mut b).is_ok() {
                found = Some(b);
                break;
            }
        }
        match found {
            Some(b) => {
                let n = b.iter().zip(&clean).filter(|(a, b)| a != b).count();
                fixed = fixed.map(|f| f + n as u32);
                for (i, &v) in b.iter().enumerate() {
                    frame[place(cw, i, k)] = v;
                }
            }
            None => fixed = None,
        }
    }
    fixed
}

fn le(b: &[u8], n: usize) -> u32 {
    b[..n].iter().rev().fold(0, |v, &x| v << 8 | u32::from(x))
}

fn i16_at(b: &[u8], at: usize) -> f64 {
    f64::from(le(&b[at..], 2) as i16)
}

/// The calibration a sonde sends in 51 parts of 16 bytes, one a frame.
#[derive(Clone)]
struct Calibration {
    bytes: [u8; 51 * 16],
    have: [bool; 51],
}

impl Default for Calibration {
    fn default() -> Self {
        Calibration {
            bytes: [0; 51 * 16],
            have: [false; 51],
        }
    }
}

impl Calibration {
    fn has(&self, at: usize, len: usize) -> bool {
        self.have[at / 16..=(at + len - 1) / 16].iter().all(|&h| h)
    }

    /// `N` floats from byte `at`, if all of them have come.
    fn floats<const N: usize>(&self, at: usize) -> Option<[f64; N]> {
        self.has(at, 4 * N).then(|| {
            std::array::from_fn(|i| f64::from(f32::from_bits(le(&self.bytes[at + 4 * i..], 4))))
        })
    }
}

/// Reads frames, and remembers each sonde's calibration.
#[derive(Default)]
pub struct Parser {
    sondes: HashMap<String, Calibration>,
}

impl Parser {
    /// A frame from its soft bits (the header included, positive is 1):
    /// 320 or 518 bytes of them. `None` if it is not one.
    pub fn frame(&mut self, soft: &[f32]) -> Option<Telemetry> {
        let mut f: Vec<u8> = soft
            .as_chunks::<8>()
            .0
            .iter()
            .zip(MASK.iter().cycle())
            .map(|(b, m)| {
                b.iter()
                    .rev()
                    .fold(0, |v, &s| v << 1 | u8::from(s > 0.0))
                    ^ m
            })
            .collect();
        let fixed = correct(&mut f, soft);
        let mut t = self.parse(&f)?;
        t.corrected = fixed.unwrap_or(0);
        Some(t)
    }

    /// The blocks whose CRC is right. `None` without the status block: no
    /// serial number, nothing to hang the rest on.
    pub fn parse(&mut self, f: &[u8]) -> Option<Telemetry> {
        let mut blocks: Vec<(u8, &[u8])> = Vec::new();
        let mut at = PLACES[0];
        while at + 4 <= f.len() {
            let len = f[at + 1] as usize;
            let end = at + 2 + len;
            if end + 2 <= f.len() && len > 0 && crc16(&f[at + 2..end]) as u32 == le(&f[end..], 2) {
                blocks.push((f[at], &f[at + 2..end]));
                at = end + 2;
            } else if let Some(&p) = PLACES.iter().find(|&&p| p > at) {
                // A damaged block: go on at the next standard place.
                at = p;
            } else {
                break;
            }
        }
        let block = |id: u8, len: usize| {
            blocks
                .iter()
                .find(|b| b.0 == id && b.1.len() >= len)
                .map(|b| b.1)
        };

        let s = block(STATUS, 40)?;
        let serial = std::str::from_utf8(&s[2..10])
            .ok()
            .filter(|n| n.bytes().all(|b| b.is_ascii_alphanumeric()))?
            .to_string();
        let cal = self.sondes.entry(serial.clone()).or_default();
        let part = s[0x17] as usize;
        if part < cal.have.len() {
            cal.bytes[part * 16..][..16].copy_from_slice(&s[0x18..0x28]);
            cal.have[part] = true;
        }
        let mut t = Telemetry {
            model: "RS41".into(),
            serial,
            frame: le(s, 2),
            battery_v: Some(f64::from(s[0x0A]) / 10.0),
            calibration: Some(cal.have.iter().filter(|&&h| h).count() as u32),
            encrypted: blocks.iter().any(|b| b.0 == ENCRYPTED),
            ..Default::default()
        };
        if cal.has(0, 16) {
            // Steps of 10 kHz: two bits, then a byte of 40 kHz.
            let b = &cal.bytes;
            t.tx_khz = Some(400_000 + u32::from(b[2] >> 6) * 10 + u32::from(b[3]) * 40);
        }
        if cal.has(0x218, 10) {
            let name: String = cal.bytes[0x218..0x222]
                .iter()
                .take_while(|&&b| (0x21..0x7F).contains(&b))
                .map(|&b| b as char)
                .collect();
            if name.starts_with("RS41") {
                t.model = name;
            }
        }

        if let Some(b) = block(GPS_TIME, 6) {
            let (week, ms) = (le(b, 2), le(&b[2..], 4));
            if week > 0 && ms < 604_800_000 {
                t.time = Some(utc(week, ms / 1000, LEAP_S));
            }
        }
        if let Some(b) = block(GPS_POSITION, 19) {
            position(&mut t, b);
            t.satellites = Some(u32::from(b[18]));
        }
        if let Some(b) = block(POSITION_TIME, 26) {
            position(&mut t, b);
            if le(&b[18..], 2) > 2000 {
                t.time = Some(format!(
                    "{:04}-{:02}-{:02} {:02}:{:02}:{:02}",
                    le(&b[18..], 2),
                    b[20],
                    b[21],
                    b[22],
                    b[23],
                    b[24]
                ));
            }
        }
        if let Some(b) = block(PTU, 40).or_else(|| block(TU, 27)) {
            measurements(&mut t, b, cal);
        }
        Some(t)
    }

    pub fn clear(&mut self) {
        self.sondes.clear();
    }
}

/// Position and velocity: earth-centred, cm and cm/s.
fn position(t: &mut Telemetry, b: &[u8]) {
    let x: [f64; 3] = std::array::from_fn(|i| f64::from(le(&b[4 * i..], 4) as i32) / 100.0);
    let v: [f64; 3] = std::array::from_fn(|i| i16_at(b, 12 + 2 * i) / 100.0);
    let (lat, lon, alt) = geodetic(x);
    // Without a fix the position is the earth's centre.
    if !(-1000.0..=80_000.0).contains(&alt) {
        return;
    }
    let ((sp, cp), (sl, cl)) = (lat.sin_cos(), lon.sin_cos());
    let north = -v[0] * sp * cl - v[1] * sp * sl + v[2] * cp;
    let east = -v[0] * sl + v[1] * cl;
    let up = v[0] * cp * cl + v[1] * cp * sl + v[2] * sp;
    let (speed, heading) = course(east, north);
    t.lat = Some(lat.to_degrees());
    t.lon = Some(lon.to_degrees());
    t.altitude_m = Some(alt);
    t.speed_ms = Some(speed);
    t.heading_deg = Some(heading);
    t.climb_ms = Some(up);
}

/// WGS 84.
const A: f64 = 6_378_137.0;
const B: f64 = 6_356_752.314_245_18;

/// Latitude, longitude (radians) and height of an earth-centred position
/// (Bowring's formula).
fn geodetic(x: [f64; 3]) -> (f64, f64, f64) {
    let e2 = (A * A - B * B) / (A * A);
    let ee2 = (A * A - B * B) / (B * B);
    let p = x[0].hypot(x[1]);
    let t = (x[2] * A).atan2(p * B);
    let lat = (x[2] + ee2 * B * t.sin().powi(3)).atan2(p - e2 * A * t.cos().powi(3));
    let r = A / (1.0 - e2 * lat.sin().powi(2)).sqrt();
    (lat, x[1].atan2(x[0]), p / lat.cos() - r)
}

/// The inverse, for the simulator (degrees in).
pub fn earth_centred(lat: f64, lon: f64, alt: f64) -> [f64; 3] {
    let (lat, lon) = (lat.to_radians(), lon.to_radians());
    let e2 = (A * A - B * B) / (A * A);
    let r = A / (1.0 - e2 * lat.sin().powi(2)).sqrt();
    [
        (r + alt) * lat.cos() * lon.cos(),
        (r + alt) * lat.cos() * lon.sin(),
        (r * (1.0 - e2) + alt) * lat.sin(),
    ]
}

/// Where a count is between the two reference counts measured with it.
fn ratio(b: &[u8], i: usize) -> Option<f64> {
    let m = |k: usize| f64::from(le(&b[9 * i + 3 * k..], 3));
    let (f, f1, f2) = (m(0), m(1), m(2));
    (f2 != f1 && f != 0.0).then(|| (f - f1) / (f2 - f1))
}

/// Counters to temperature, humidity and pressure. Each needs its part of
/// the calibration, so they appear one after another in the first minute.
fn measurements(t: &mut Telemetry, b: &[u8], cal: &Calibration) {
    // A platinum resistor between two reference resistors.
    let kelvinless = |i: usize, co: usize, ct: usize| -> Option<f64> {
        let [r1, r2] = cal.floats::<2>(61)?;
        let p = cal.floats::<3>(co)?;
        let c = cal.floats::<3>(ct)?;
        let r = (r1 + ratio(b, i)? * (r2 - r1)) * c[0];
        let v = (p[0] + p[1] * r + p[2] * r * r + c[1]) * (1.0 + c[2]);
        (-120.0..=80.0).contains(&v).then_some(v)
    };
    let air = kelvinless(0, 77, 89);
    let sensor = kelvinless(2, 293, 305);
    t.temperature_c = air;

    // The pressure sensor of an RS41-SGP; its name says that there is one.
    if b.len() >= 40 && cal.has(0x218, 8) && cal.bytes[0x21F] == b'P' {
        t.pressure_hpa = ratio(b, 3)
            .zip(cal.floats::<18>(606))
            .map(|(x, c)| pressure(x, &c, i16_at(b, 38) * 0.01))
            .filter(|p| (0.1..1200.0).contains(p));
    }
    let Some((air, x)) = air.zip(ratio(b, 1)) else {
        return;
    };
    t.humidity_pct = (|| {
        let caps = cal.floats::<2>(69)?;
        let h = cal.floats::<2>(117)?;
        let m = cal.floats::<42>(125)?;
        let cp = cal.floats::<3>(678)?;
        let ct = cal.floats::<12>(698)?;
        let p = t.pressure_hpa.or(t.altitude_m.map(standard_pressure));
        Some(humidity(x, air, sensor?, p, caps, h, &m, cp, &ct))
    })();
}

/// The polynomial of an RS41-SGP's pressure sensor: `c` as the sonde sends
/// it, 7, 4, 4 and 3 coefficients of its temperature `t`'s powers 0 to 3.
fn pressure(x: f64, c: &[f64; 18], t: f64) -> f64 {
    let a = c[6] / x;
    // Coefficient of a^j·t^k; the last columns are shorter.
    let at = |j: usize, k: usize| match (k, j) {
        (0, 0..6) => c[j],
        (1, 0..4) => c[7 + j],
        (2, 0..4) => c[11 + j],
        (3, 0..3) => c[15 + j],
        _ => 0.0,
    };
    (0..6)
        .rev()
        .fold(0.0, |s, j| s * a + (0..4).rev().fold(0.0, |q, k| q * t + at(j, k)))
}

/// Saturation pressure of water vapour, Pa (Hyland and Wexler, over
/// liquid).
fn saturation(c: f64) -> f64 {
    let t = c + 273.15;
    (-5800.2206 / t + 1.391_499_3 + 6.545_967_3 * t.ln() - 4.864_023_9e-2 * t
        + 4.176_476_8e-5 * t * t
        - 1.445_209_3e-8 * t * t * t)
        .exp()
}

/// The pressure (hPa) of the standard atmosphere at a height, for an RS41
/// with no pressure sensor.
fn standard_pressure(h: f64) -> f64 {
    let (p, t, lapse, base) = match h {
        ..=11_000.0 => (1013.25, 288.15, -0.0065, 0.0),
        ..=20_000.0 => (226.321, 216.65, 0.0, 11_000.0),
        ..=32_000.0 => (54.7489, 216.65, 0.001, 20_000.0),
        _ => (8.6802, 228.65, 0.0028, 32_000.0),
    };
    let k = 9.80665 * 0.028_964_4 / 8.314_46;
    if lapse == 0.0 {
        p * (-k * (h - base) / t).exp()
    } else {
        p * (1.0 + lapse * (h - base) / t).powf(-k / lapse)
    }
}

/// DF9DQ's humidity: the capacitor's polynomial at the sensor's
/// temperature, corrected for pressure, then brought to the air's
/// temperature (the sensor is heated).
#[allow(clippy::too_many_arguments)] // one formula, its coefficients as sent
fn humidity(
    x: f64,
    air: f64,
    sensor: f64,
    hpa: Option<f64>,
    caps: [f64; 2],
    h: [f64; 2],
    m: &[f64; 42],
    cp: [f64; 3],
    ct: &[f64; 12],
) -> f64 {
    let cap = caps[0] + (caps[1] - caps[0]) * x;
    let mut c = (cap / h[0] - 1.0) * h[1];
    let t = (sensor - 20.0) / 180.0;
    if let Some(p) = hpa {
        let bar = p / 1000.0;
        let mut power = 1.0;
        let mut fix = 0.0;
        for j in 0..3 {
            let bp = cp[j] * (bar / (1.0 + cp[j] * bar) - power / (1.0 + cp[j]));
            power *= c;
            fix += bp * ct[4 * j..4 * j + 4].iter().rev().fold(0.0, |s, v| s * t + v);
        }
        c -= fix;
    }
    let mut rh = m
        .chunks(6)
        .rev()
        .fold(0.0, |s, row| s * c + row.iter().rev().fold(0.0, |q, v| q * t + v));
    if hpa.is_none() && air < -40.0 {
        rh += (air + 40.0) / 12.0;
    }
    (rh * saturation(sensor) / saturation(air)).clamp(0.0, 100.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::unhex;

    /// A real frame printed in rs1729/RS `ecc/ecc.txt` (K1930293).
    const REAL: &str = "8635f44093df1a602c87e0fa0521e8943d9cef4c7a67393f6d39fb546461f2111b6447ab79a746c80350cda5344157f8c0c12234f46902220f792816174b313933303239331a00000300000a00002f0007322ce53e31991abf12dada3eb68468c16755d51c7a2a15310216060245f302000d08a31607821e08bb210219060243f302000000000000000000000000000000220d7c1e0807d03cdc071fd81ddb19d70a8d0eb602b60cb518d40692ff00ff00ff001c277d59b8d83301ff0f881f0f38f4fe18b283038735ff000000003eb8ff4947201e6e3aff55415f13fc6e005440440cf100009e9f7406f85800832b631719d70010bebc172a8b00000000000000000000000000000000000000000000a48b7b15366181193ef05d07e1245b1be0f721f801f60804107b0b76110000000000000000000000000000000000ecc7";

    fn soft(frame: &[u8]) -> Vec<f32> {
        frame
            .iter()
            .zip(MASK.iter().cycle())
            .flat_map(|(b, m)| (0..8).map(move |i| if (b ^ m) >> i & 1 == 1 { 1.0 } else { -1.0 }))
            .collect()
    }

    #[test]
    fn the_sync_word_is_the_whitened_header() {
        let s: String = soft(&HEADER)
            .iter()
            .map(|&s| if s > 0.0 { '1' } else { '0' })
            .collect();
        assert_eq!(s, SYNC);
    }

    #[test]
    fn a_real_frame_decodes() {
        let f = unhex(REAL);
        assert_eq!(f.len(), FRAME);
        let t = Parser::default().frame(&soft(&f)).unwrap();
        assert_eq!(t.corrected, 0, "its parity is right as it stands");
        assert_eq!((t.serial.as_str(), t.frame), ("K1930293", 5910));
        assert_eq!(t.satellites, Some(8));
        // 28 km up and falling fast: after the balloon burst.
        assert_eq!(t.time.as_deref(), Some("2014-07-07 12:37:36"));
        assert!((t.altitude_m.unwrap() - 28_410.0).abs() < 1.0);
        assert!((t.climb_ms.unwrap() + 36.2).abs() < 0.1);
    }

    #[test]
    fn our_encoder_makes_a_real_frames_parity() {
        let f = unhex(REAL);
        let mut g = f.clone();
        g[8..0x38].fill(0);
        encode(&mut g);
        assert_eq!(f, g);
    }

    #[test]
    fn errors_are_corrected() {
        let f = unhex(REAL);
        let mut s = soft(&f);
        for i in 0..24 {
            s[(20 + 12 * i + i % 2) * 8 + i % 8] *= -0.9;
        }
        let t = Parser::default().frame(&s).unwrap();
        assert_eq!((t.serial.as_str(), t.corrected), ("K1930293", 24));
    }
}
