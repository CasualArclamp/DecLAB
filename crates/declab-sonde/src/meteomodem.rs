// made by CasualArclamp
//! Meteomodem M10 and M20 frames.
//!
//! Layouts, checksum and sensor formulas: rs1729/RS `demod/mod/m10m20mod.c`
//! (zilog80, GPL-3.0); the M20's humidity formula is DF9DQ's. GPS values
//! are big-endian, sensor values little-endian. Byte 0 is the length (the
//! bytes after it), byte 1 the type, the last two the checksum.

use crate::time::{LEAP_S, utc};
use crate::{Telemetry, course};

const M10: u8 = 0x9F;
/// The M10 with a GTop GPS receiver.
const M10_PLUS: u8 = 0xAF;
/// Satellite signal levels, every tenth frame of an M10.
const M10_LEVELS: u8 = 0x49;
const M20: u8 = 0x20;

/// The longest frame: an M10 with extra sensors.
pub const MAX_LEN: usize = 0x76 + 1;

/// One byte into the checksum (`update_checkM10`): a linear map.
fn check_byte(c: u16, b: u8) -> u16 {
    let b = b.rotate_right(1);
    let b = b ^ (b >> 2);
    let lo = c as u8;
    let t6 = (c ^ (c >> 2) ^ (c >> 4)) & 1;
    let t7 = ((c >> 1) ^ (c >> 3) ^ (c >> 5)) & 1;
    let t = (lo & 0x3F) | (t6 << 6) as u8 | (t7 << 7) as u8;
    let s = (c >> 7) as u8;
    let s = s ^ (s >> 2);
    u16::from(lo) << 8 | u16::from(b ^ t ^ s)
}

pub fn checksum(bytes: &[u8]) -> u16 {
    bytes.iter().fold(0, |c, &b| check_byte(c, b))
}

/// The length of a frame from its first two bytes, if they can be one.
pub fn frame_len(b0: u8, b1: u8) -> Option<usize> {
    let ok = match b1 {
        M10 | M10_PLUS | M10_LEVELS => (0x64..MAX_LEN as u8).contains(&b0),
        M20 => (0x43..=0x6F).contains(&b0),
        _ => false,
    };
    ok.then_some(b0 as usize + 1)
}

fn be(b: &[u8], at: usize, n: usize) -> u32 {
    b[at..at + n].iter().fold(0, |v, &x| v << 8 | u32::from(x))
}

fn be_i32(b: &[u8], at: usize) -> f64 {
    f64::from(be(b, at, 4) as i32)
}

fn be_i24(b: &[u8], at: usize) -> f64 {
    f64::from((be(b, at, 3) << 8) as i32 >> 8)
}

fn be_i16(b: &[u8], at: usize) -> f64 {
    f64::from(be(b, at, 2) as i16)
}

fn le(b: &[u8], at: usize, n: usize) -> u32 {
    b[at..at + n]
        .iter()
        .rev()
        .fold(0, |v, &x| v << 8 | u32::from(x))
}

/// Whether a frame (its length included) passes the checksum.
pub fn check(f: &[u8]) -> bool {
    f.len() > 2 && checksum(&f[..f.len() - 2]) == be(f, f.len() - 2, 2) as u16
}

/// Parse a frame that passed [`check`]. `None` for one with no telemetry.
pub fn parse(f: &[u8]) -> Option<Telemetry> {
    frame_len(f[0], f[1]).filter(|&n| n == f.len())?;
    let mut t = match f[1] {
        M10 => m10(f),
        M10_PLUS => m10_plus(f),
        M20 => m20(f),
        _ => return None,
    };
    // Without a fix a sonde sends its defaults: 90° north, or 0, 0.
    let (lat, lon) = (t.lat.unwrap_or(0.0), t.lon.unwrap_or(0.0));
    if lat.abs() > 89.9 || lon.abs() > 180.0 || (lat == 0.0 && lon == 0.0) {
        t.lat = None;
        t.lon = None;
        t.altitude_m = None;
        t.speed_ms = None;
        t.heading_deg = None;
        t.climb_ms = None;
        t.time = None;
    }
    Some(t)
}

fn velocity(t: &mut Telemetry, east: f64, north: f64, up: f64) {
    let (speed, heading) = course(east, north);
    t.speed_ms = Some(speed);
    t.heading_deg = Some(heading);
    t.climb_ms = Some(up);
}

/// The GPS week with the receiver's 1024-week rollover undone: no M10 or
/// M20 flew before week 1304 (2005).
fn week(f: &[u8], at: usize) -> Option<u32> {
    let w = be(f, at, 2);
    match w {
        0..1304 => Some(w + 1024),
        1304..=4000 => Some(w),
        _ => None,
    }
}

/// What both kinds of M10 share: serial number and sensors.
fn m10_common(f: &[u8]) -> Telemetry {
    let v = le(f, 0x60, 2);
    let t_air = thermistor(f[0x3E], le(f, 0x3F, 2) as i32 - 0xA000);
    Telemetry {
        model: "M10".into(),
        serial: format!(
            "{:X}{:02}-{:X}-{}{:04}",
            f[0x5F] >> 4,
            f[0x5F] & 15,
            f[0x5D] & 15,
            v >> 13,
            v & 0x1FFF
        ),
        frame: u32::from(f[0x62]),
        temperature_c: t_air,
        humidity_pct: t_air.and_then(|t| m10_humidity(f, t)),
        // 113 k over 200 k, a 10-bit converter with a 2.5 V reference.
        battery_v: Some(2.709 * f64::from(le(f, 0x45, 2)) * 2.5 / 1023.0).filter(|&v| v > 0.5),
        ..Default::default()
    }
}

/// The M10 with a Trimble receiver: bytes 0x02–0x2D are its packet 0x8F-20.
fn m10(f: &[u8]) -> Telemetry {
    let mut t = m10_common(f);
    // Degrees are 2³² to the circle.
    let deg = 360.0 / 4_294_967_296.0;
    t.lat = Some(be_i32(f, 0x0E) * deg);
    t.lon = Some(be_i32(f, 0x12) * deg);
    t.altitude_m = Some(be_i32(f, 0x16) / 1000.0);
    velocity(
        &mut t,
        be_i16(f, 0x04) / 200.0,
        be_i16(f, 0x06) / 200.0,
        be_i16(f, 0x08) / 200.0,
    );
    let ms = be(f, 0x0A, 4);
    t.satellites = Some(u32::from(f[0x1E]));
    if ms < 604_800_000 && f[0x1F] > 0 {
        t.time = week(f, 0x20).map(|w| utc(w, ms / 1000, i64::from(f[0x1F])));
    }
    t
}

/// The M10 with a GTop receiver: its time is UTC already.
fn m10_plus(f: &[u8]) -> Telemetry {
    let mut t = m10_common(f);
    t.model = "M10+".into();
    t.lat = Some(be_i32(f, 0x04) / 1e6);
    t.lon = Some(be_i32(f, 0x08) / 1e6);
    t.altitude_m = Some(be_i24(f, 0x0C) / 100.0);
    velocity(
        &mut t,
        be_i16(f, 0x0F) / 100.0,
        be_i16(f, 0x11) / 100.0,
        be_i16(f, 0x13) / 100.0,
    );
    let (hms, dmy) = (be(f, 0x15, 3), be(f, 0x18, 3));
    if hms < 240_000 && (10_100..=311_299).contains(&dmy) {
        t.time = Some(format!(
            "20{:02}-{:02}-{:02} {:02}:{:02}:{:02}",
            dmy % 100,
            dmy / 100 % 100,
            dmy / 10_000,
            hms / 10_000,
            hms / 100 % 100,
            hms % 100
        ));
    }
    t
}

fn m20(f: &[u8]) -> Telemetry {
    let sn = le(f, 0x12, 3);
    let ym = sn & 0x7F;
    // The converter's range is in the bits above its twelve.
    let adc = le(f, 0x04, 2) as i32;
    let (range, adc) = match adc {
        8192.. => (2, adc - 8192),
        4096.. => (1, adc - 4096),
        _ => (0, adc),
    };
    // The firmware's version is before the checksum; from 7 on the
    // pressure has a third byte where the block check was.
    let fw = f[f.len() - 3];
    let p0 = if (7..=0x20).contains(&fw) { f[0x16] } else { 0 };
    let p = f64::from(le(f, 0x24, 2) << 8 | u32::from(p0)) / 4096.0;
    let mut t = Telemetry {
        model: "M20".into(),
        serial: format!(
            "{}{:02}-{}-{}{:04}",
            ym / 12,
            ym % 12 + 1,
            (sn >> 7 & 7) + 1,
            sn >> 23 & 1,
            sn >> 10 & 0x1FFF
        ),
        frame: u32::from(f[0x15]),
        lat: Some(be_i32(f, 0x1C) / 1e6),
        lon: Some(be_i32(f, 0x20) / 1e6),
        altitude_m: Some(be_i24(f, 0x08) / 100.0),
        temperature_c: thermistor(range, adc),
        humidity_pct: m20_humidity(f),
        pressure_hpa: (p > 0.0 && p <= 2560.0).then_some(p),
        battery_v: Some(f64::from(f[0x26]) * 3.3 / 255.0).filter(|&v| v > 0.5),
        ..Default::default()
    };
    velocity(
        &mut t,
        be_i16(f, 0x0B) / 100.0,
        be_i16(f, 0x0D) / 100.0,
        be_i16(f, 0x18) / 100.0,
    );
    let s = be(f, 0x0F, 3);
    if s < 604_800 {
        t.time = week(f, 0x1A).map(|w| utc(w, s, LEAP_S));
    }
    t
}

/// Steinhart–Hart: 1/T is a cubic in ln R.
fn steinhart(p: [f64; 4], r: f64) -> f64 {
    let l = r.ln();
    1.0 / (p[0] + l * (p[1] + l * (p[2] + l * p[3]))) - 273.15
}

/// The air temperature sensor (a Shibaura PB5-41E, rs1729 thinks): its
/// divider has three ranges.
fn thermistor(range: u8, adc: i32) -> Option<f64> {
    let (series, parallel) = match range {
        0 => (12.1e3, f64::INFINITY),
        1 => (36.5e3, 330e3),
        2 => (475e3, 2e6),
        _ => return None,
    };
    if !(1..4095).contains(&adc) {
        return None;
    }
    let x = f64::from(4095 - adc) / f64::from(adc);
    let r = series / (x - series / parallel);
    if r <= 0.0 {
        return None;
    }
    let p = [
        1.073_035_16e-3,
        2.412_967_33e-4,
        2.267_441_54e-6,
        6.528_551_81e-8,
    ];
    Some(steinhart(p, r)).filter(|t| (-120.0..=60.0).contains(t))
}

/// Relative humidity from the U.P.S.I. capacitor's frequency against its
/// 55 % reference; the temperature correction is rs1729's, by experiment.
fn m10_humidity(f: &[u8], t: f64) -> Option<f64> {
    let (reference, count) = (le(f, 0x32, 3), le(f, 0x35, 3));
    if reference == 0 || count == 0 {
        return None;
    }
    let mut rh = (f64::from(count) / f64::from(reference) - 0.8955) / 0.002;
    if t < 0.0 {
        rh -= t / 5.5;
    }
    if t < -30.0 {
        rh *= 1.0 + (-30.0 - t) / 75.0;
    }
    Some(rh.clamp(0.0, 100.0))
}

/// DF9DQ's formula (ra-firmware, through rs1729).
fn m20_humidity(f: &[u8]) -> Option<f64> {
    if f.len() < 0x31 {
        return None;
    }
    let (count, cal) = (le(f, 0x02, 2), le(f, 0x2F, 2));
    let adc = le(f, 0x06, 2);
    if count >= 48_000 || !(1..4095).contains(&adc) {
        return None;
    }
    // The sensor's own temperature: an NTC of 2.2 k at 25 °C, B = 3650.
    let r = 22.1e3 * f64::from(adc) / f64::from(4095 - adc);
    let t = 1.0 / (1.0 / 298.15 + (r / 2.2e3).ln() / 3650.0) - 273.15;
    let x = (f64::from(count) + 80_000.0) * 6.4e8 / (f64::from(cal) + 80_000.0)
        * (1.0 - 5.8e-4 * (t - 25.0));
    let x = 4.16e9 / x;
    let rh = ((10.087 * x - 211.62) * x + 1388.2) * x - 2797.0;
    (rh > -20.0 && rh < 120.0).then(|| rh.clamp(0.0, 100.0))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::unhex;

    /// Frames of real sondes, from the projecthorus/radiosonde_auto_rx
    /// sample recordings (the M10 had no GPS fix),
    /// as printed in dividebysandwich/sdroxide's tests.
    const M10_REAL: &str = "649f2000000000000000000046503ffffff400000000000249f00000000500120800000000000000000000000000a77bc6719997092a8c09010027240000001aa5f209f2096303125a0b0100070013000000000000e50f1a008201ff00021483dc229e017c01";
    const M20_REAL: &str = "4520eb58a405c10100244a0001000007fb4cf634044b0590ffff08abfdee33ef08444895283fd44501100000fd34227254f609e3288e0000bbe21d580020005e0199f7043302";

    #[test]
    fn real_frames_pass_the_checksum() {
        // The M10's has a byte after the frame.
        assert!(check(&unhex(M10_REAL)[..0x65]));
        assert!(check(&unhex(M20_REAL)));
        let mut bad = unhex(M20_REAL);
        bad[9] ^= 4;
        assert!(!check(&bad));
    }

    #[test]
    fn real_frames_parse() {
        let m = parse(&unhex(M10_REAL)[..0x65]).unwrap();
        assert_eq!((m.lat, m.time), (None, None));
        assert_eq!(m.serial, "803-2-10732");
        assert!((m.temperature_c.unwrap() - 23.6).abs() < 0.1);
        let m = parse(&unhex(M20_REAL)).unwrap();
        // On the ground before a launch: air pressure and temperature fit.
        assert_eq!(m.serial, "911-2-00269");
        assert_eq!(m.time.as_deref(), Some("2022-07-23 01:17:46"));
        assert!((m.altitude_m.unwrap() - 92.9).abs() < 0.01);
        assert!((m.pressure_hpa.unwrap() - 1010.5).abs() < 0.1);
        assert!((m.temperature_c.unwrap() - 19.7).abs() < 0.1);
    }
}
