// made by CasualArclamp
//! A simulated flight of each sonde, for the tests, the example and the
//! pictures. The place is made up (the middle of the North Sea) and so are
//! the serial numbers.

use std::f64::consts::TAU;

use declab_core::Iq;

use crate::receiver::{M10_SYNC, RATE};
use crate::{meteomodem, rs41};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Rs41,
    M10,
    M20,
}

impl Kind {
    pub const ALL: [Kind; 3] = [Kind::Rs41, Kind::M10, Kind::M20];

    pub fn serial(self) -> &'static str {
        match self {
            Kind::Rs41 => "T0000001",
            Kind::M10 => "603-2-10042",
            Kind::M20 => "508-3-10042",
        }
    }
}

/// How it arrives.
#[derive(Debug, Clone, Copy)]
pub struct Air {
    /// Signal to noise in the symbol rate's bandwidth (4800 Hz, or the
    /// Manchester chips' 9600 Hz), dB.
    pub cn_db: f64,
    pub offset_hz: f64,
    /// The sonde's symbol clock error.
    pub ppm: f64,
    pub seed: u64,
}

impl Default for Air {
    fn default() -> Self {
        Air {
            cn_db: 20.0,
            offset_hz: 0.0,
            ppm: 0.0,
            seed: 1,
        }
    }
}

/// Air temperature the simulated RS41's sensor shows.
pub const TEMPERATURE: f64 = -25.0;

pub struct State {
    pub lat: f64,
    pub lon: f64,
    pub alt: f64,
}

/// Where the balloon is at frame `i` (one a second): up at 5 m/s, east at
/// 15 m/s.
pub fn state(i: usize) -> State {
    let lat: f64 = 56.0;
    State {
        lat,
        lon: 3.0 + 15.0 * i as f64 / (111_320.0 * lat.to_radians().cos()),
        alt: 12_000.0 + 5.0 * i as f64,
    }
}

pub fn unhex(s: &str) -> Vec<u8> {
    (0..s.len() / 2)
        .map(|i| u8::from_str_radix(&s[2 * i..2 * i + 2], 16).expect("hex"))
        .collect()
}

/// GPS week and second of week of frame `i`.
const WEEK: u32 = 2400;
fn second(i: usize) -> u32 {
    300_000 + i as u32
}

/// The parts of an RS41's calibration that the decoder uses, with typical
/// values (sondehub-decoders' README lists a sonde's).
fn calibration() -> Vec<u8> {
    let mut c = vec![0u8; 51 * 16];
    // 402.70 MHz: 67 × 40 kHz + 2 × 10 kHz.
    c[2] = 2 << 6;
    c[3] = 67;
    let mut put = |at: usize, v: &[f32]| {
        for (i, x) in v.iter().enumerate() {
            c[at + 4 * i..][..4].copy_from_slice(&x.to_le_bytes());
        }
    };
    put(61, &[750.0, 1100.0]);
    put(69, &[0.0, 47.0]);
    for at in [77, 293] {
        put(at, &[-243.9108, 0.187_654, 8.2e-6]);
    }
    for at in [89, 305] {
        put(at, &[1.24, -0.16, 0.008]);
    }
    put(117, &[45.0, 5.0]);
    // The humidity polynomial: 42 % whatever the sensor says.
    put(125, &[42.0]);
    c[0x218..0x21F].copy_from_slice(b"RS41-SG");
    c
}

fn rs41_frame(i: usize) -> Vec<u8> {
    let mut f = vec![0u8; rs41::FRAME];
    f[..8].copy_from_slice(&rs41::HEADER);
    f[0x38] = 0x0F;
    let mut at = 0x39;
    let mut block = |id: u8, data: &[u8]| {
        f[at] = id;
        f[at + 1] = data.len() as u8;
        f[at + 2..][..data.len()].copy_from_slice(data);
        at += 2 + data.len();
        f[at..at + 2].copy_from_slice(&rs41::crc16(data).to_le_bytes());
        at += 2;
    };
    let mut s = [0u8; 0x28];
    s[..2].copy_from_slice(&(1000 + i as u16).to_le_bytes());
    s[2..10].copy_from_slice(Kind::Rs41.serial().as_bytes());
    s[10] = 28;
    s[0x16] = 0x32;
    s[0x17] = (i % 51) as u8;
    s[0x18..].copy_from_slice(&calibration()[i % 51 * 16..][..16]);
    block(0x79, &s);

    // The counts of the temperature: solve the sensor's formula for R.
    let (p, c) = ([-243.9108, 0.187_654, 8.2e-6], [1.24, -0.16, 0.008]);
    let y = TEMPERATURE / (1.0 + c[2]) - c[1] - p[0];
    let r = (-p[1] + f64::sqrt(p[1] * p[1] + 4.0 * p[2] * y)) / (2.0 * p[2]) / c[0];
    let (lo, hi) = (133_000.0, 194_000.0);
    let main = lo + (r - 750.0) / 350.0 * (hi - lo);
    let counts = [
        [main, lo, hi],
        [540_000.0, 492_000.0, 552_000.0],
        [main, lo, hi],
        [0.0; 3],
    ];
    let mut m = [0u8; 42];
    for (k, v) in counts.iter().flatten().enumerate() {
        m[3 * k..][..3].copy_from_slice(&(*v as u32).to_le_bytes()[..3]);
    }
    block(0x7A, &m);

    let mut g = [0u8; 30];
    g[..2].copy_from_slice(&(WEEK as u16).to_le_bytes());
    g[2..6].copy_from_slice(&(second(i) * 1000).to_le_bytes());
    block(0x7C, &g);
    block(0x7D, &[0; 89]);

    let st = state(i);
    let x = rs41::earth_centred(st.lat, st.lon, st.alt);
    // Up and east, turned into earth-centred axes.
    let (sp, cp) = st.lat.to_radians().sin_cos();
    let (sl, cl) = st.lon.to_radians().sin_cos();
    let (e, u) = (15.0, 5.0);
    let v = [-e * sl + u * cp * cl, e * cl + u * cp * sl, u * sp];
    let mut b = [0u8; 21];
    for k in 0..3 {
        b[4 * k..][..4].copy_from_slice(&((x[k] * 100.0).round() as i32).to_le_bytes());
        b[12 + 2 * k..][..2].copy_from_slice(&((v[k] * 100.0).round() as i16).to_le_bytes());
    }
    b[18] = 9;
    block(0x7B, &b);
    block(0x76, &[0; 17]);
    rs41::encode(&mut f);
    f
}

fn m10_frame(i: usize) -> Vec<u8> {
    let mut f = vec![0u8; 0x65];
    let st = state(i);
    f[0] = 0x64;
    f[1] = 0x9F;
    f[2] = 0x20;
    f[0x04..0x06].copy_from_slice(&3000i16.to_be_bytes());
    f[0x08..0x0A].copy_from_slice(&1000i16.to_be_bytes());
    f[0x0A..0x0E].copy_from_slice(&(second(i) * 1000).to_be_bytes());
    let deg = 4_294_967_296.0 / 360.0;
    f[0x0E..0x12].copy_from_slice(&((st.lat * deg) as i32).to_be_bytes());
    f[0x12..0x16].copy_from_slice(&((st.lon * deg) as i32).to_be_bytes());
    f[0x16..0x1A].copy_from_slice(&((st.alt * 1000.0) as i32).to_be_bytes());
    f[0x1E] = 9;
    f[0x1F] = 18;
    f[0x20..0x22].copy_from_slice(&(WEEK as u16).to_be_bytes());
    f[0x32..0x35].copy_from_slice(&[0x40, 0x9C, 0x05]);
    f[0x35..0x38].copy_from_slice(&[0x00, 0x90, 0x05]);
    f[0x3E] = 1;
    f[0x3F..0x41].copy_from_slice(&(0xA000u16 + 2400).to_le_bytes());
    f[0x45..0x47].copy_from_slice(&900u16.to_le_bytes());
    f[0x5D] = 2;
    f[0x5F] = 0x63;
    f[0x60..0x62].copy_from_slice(&(1u16 << 13 | 42).to_le_bytes());
    f[0x62] = i as u8;
    finish(f)
}

fn m20_frame(i: usize) -> Vec<u8> {
    let mut f = vec![0u8; 0x46];
    let st = state(i);
    f[0] = 0x45;
    f[1] = 0x20;
    f[0x02..0x04].copy_from_slice(&24_000u16.to_le_bytes());
    f[0x04..0x06].copy_from_slice(&(4096u16 + 2400).to_le_bytes());
    f[0x06..0x08].copy_from_slice(&1500u16.to_le_bytes());
    f[0x08..0x0B].copy_from_slice(&((st.alt * 100.0) as i32).to_be_bytes()[1..]);
    f[0x0B..0x0D].copy_from_slice(&1500i16.to_be_bytes());
    f[0x0F..0x12].copy_from_slice(&second(i).to_be_bytes()[1..]);
    let sn = 1u32 << 23 | 42 << 10 | 2 << 7 | (5 * 12 + 7);
    f[0x12..0x15].copy_from_slice(&sn.to_le_bytes()[..3]);
    f[0x15] = i as u8;
    f[0x18..0x1A].copy_from_slice(&500i16.to_be_bytes());
    f[0x1A..0x1C].copy_from_slice(&(WEEK as u16).to_be_bytes());
    f[0x1C..0x20].copy_from_slice(&((st.lat * 1e6) as i32).to_be_bytes());
    f[0x20..0x24].copy_from_slice(&((st.lon * 1e6) as i32).to_be_bytes());
    f[0x26] = 0xE0;
    f[0x2F..0x31].copy_from_slice(&22_000u16.to_le_bytes());
    f[0x43] = 4;
    finish(f)
}

fn finish(mut f: Vec<u8>) -> Vec<u8> {
    let n = f.len() - 2;
    let c = meteomodem::checksum(&f[..n]);
    f[n..].copy_from_slice(&c.to_be_bytes());
    f
}

/// Frame `i` of a flight, as bytes.
pub fn frame(kind: Kind, i: usize) -> Vec<u8> {
    match kind {
        Kind::Rs41 => rs41_frame(i),
        Kind::M10 => m10_frame(i),
        Kind::M20 => m20_frame(i),
    }
}

/// The symbols (true: the higher tone) of a frame on the air, a short
/// preamble first, and their rate.
pub fn symbols(kind: Kind, frame: &[u8]) -> (Vec<bool>, f64) {
    if kind == Kind::Rs41 {
        let mut s: Vec<bool> = (0..40).map(|i| i % 2 == 0).collect();
        for (b, m) in frame.iter().zip(rs41::MASK.iter().cycle()) {
            s.extend((0..8).map(|i| (b ^ m) >> i & 1 == 1));
        }
        return (s, 4800.0);
    }
    // 1100…, then the sync word, then Manchester (0 is high, low) with a
    // change of bit for each 0.
    let mut s: Vec<bool> = "110011001100110011001100110011001"
        .bytes()
        .chain(M10_SYNC.bytes())
        .map(|b| b == b'1')
        .collect();
    let mut bit = true;
    for b in frame {
        for i in (0..8).rev() {
            if b >> i & 1 == 0 {
                bit = !bit;
            }
            s.extend([!bit, bit]);
        }
    }
    s.extend([true, false, true, false]);
    (s, if kind == Kind::M10 { 9616.0 } else { 9600.0 })
}

/// GFSK (BT 0.5) of symbols at [`RATE`], amplitude 1.
pub fn modulate(symbols: &[bool], baud: f64, deviation: f64, offset: f64) -> Vec<Iq> {
    let sps = RATE / baud;
    // Work eight times over, so that the edges fall where they should.
    const OVER: usize = 8;
    let n = (symbols.len() as f64 * sps) as usize * OVER;
    let nrz: Vec<f64> = (0..n)
        .map(|i| {
            let k = (i as f64 / (sps * OVER as f64)) as usize;
            if symbols[k.min(symbols.len() - 1)] { 1.0 } else { -1.0 }
        })
        .collect();
    let sigma = 2f64.ln().sqrt() / (TAU * 0.5) * sps * OVER as f64;
    let half = (3.0 * sigma).ceil() as i64;
    let g: Vec<f64> = (-half..=half)
        .map(|i| (-0.5 * (i as f64 / sigma).powi(2)).exp())
        .collect();
    let sum: f64 = g.iter().sum();
    let mut phase = 0.0;
    let mut out = Vec::with_capacity(n / OVER);
    for i in 0..n {
        let f: f64 = g
            .iter()
            .enumerate()
            .map(|(k, w)| w * nrz[(i as i64 + k as i64 - half).clamp(0, n as i64 - 1) as usize])
            .sum::<f64>()
            / sum;
        phase += TAU * (f * deviation + offset) / (RATE * OVER as f64);
        if i % OVER == 0 {
            out.push(Iq::from_polar(1.0, (phase % TAU) as f32));
        }
    }
    out
}

/// Complex Gaussian noise of a power.
pub fn noise(n: usize, power: f64, seed: u64) -> Vec<Iq> {
    let mut s = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
    let mut uniform = move || {
        s ^= s >> 12;
        s ^= s << 25;
        s ^= s >> 27;
        ((s.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 + 1.0) / (1u64 << 53) as f64
    };
    (0..n)
        .map(|_| {
            let r = (-uniform().ln() * power).sqrt();
            Iq::from_polar(r as f32, (TAU * uniform()) as f32)
        })
        .collect()
}

/// `frames` seconds of a flight at [`RATE`], a frame a second.
pub fn flight(kind: Kind, frames: usize, air: &Air) -> Vec<Iq> {
    let second = RATE as usize;
    // The RS41 swings 2.4 kHz; the M10 and M20 about 4.8.
    let (deviation, width) = match kind {
        Kind::Rs41 => (2400.0, 4800.0),
        _ => (4800.0, 9600.0),
    };
    let power = 10f64.powf(-air.cn_db / 10.0) * RATE / width;
    let mut iq = noise((frames + 1) * second, power, air.seed);
    for i in 0..frames {
        let (s, baud) = symbols(kind, &frame(kind, i));
        let burst = modulate(&s, baud * (1.0 + air.ppm * 1e-6), deviation, air.offset_hz);
        for (a, b) in iq[i * second + second / 10..].iter_mut().zip(burst) {
            *a += b;
        }
    }
    iq
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The start of an M10 on the air as `m10m20mod.c` prints it: sync, then
    /// 64 9F 20.
    #[test]
    fn an_m10_starts_as_rs1729_heard_it() {
        const HEARD: &str = "11001100110011001010011001001100110101001101001101001101010101010011010011001100";
        let (s, _) = symbols(Kind::M10, &[0x64, 0x9F, 0x20]);
        let s: String = s.iter().map(|&b| if b { '1' } else { '0' }).collect();
        assert!(s.contains(HEARD), "{s}");
    }
}
