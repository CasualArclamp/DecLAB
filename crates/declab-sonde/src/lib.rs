// made by CasualArclamp
//! Radiosondes, the transmitters under weather balloons (400–406 MHz):
//! Vaisala RS41, Meteomodem M10 and M20.
//!
//! The frame layouts, the checksums and the sensor formulas come from
//! rs1729/RS (zilog80, <https://github.com/rs1729/RS>, GPL-3.0:
//! `rs41mod.c`, `m10m20mod.c`), which in turn credits DF9DQ (ra-firmware)
//! for parts of the calibration. The demodulator ([`demod`]) is our own.

pub mod demod;
pub mod meteomodem;
pub mod receiver;
pub mod rs41;
pub mod sim;
pub mod time;

pub use receiver::{Receiver, Reception};

/// What one frame said. A field the frame did not carry is `None`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Telemetry {
    /// "RS41-SGP", "M10", "M20"…
    pub model: String,
    pub serial: String,
    /// The sonde's frame counter.
    pub frame: u32,
    /// UTC, "YYYY-MM-DD HH:MM:SS".
    pub time: Option<String>,
    pub lat: Option<f64>,
    pub lon: Option<f64>,
    /// Metres above the WGS 84 ellipsoid (not above sea level).
    pub altitude_m: Option<f64>,
    /// Over the ground, m/s, and its heading.
    pub speed_ms: Option<f64>,
    pub heading_deg: Option<f64>,
    /// Up is positive, m/s.
    pub climb_ms: Option<f64>,
    pub temperature_c: Option<f64>,
    pub humidity_pct: Option<f64>,
    pub pressure_hpa: Option<f64>,
    pub battery_v: Option<f64>,
    pub satellites: Option<u32>,
    /// The frequency the sonde says it is set to.
    pub tx_khz: Option<u32>,
    /// Calibration received (RS41), of 51 parts: temperature and humidity
    /// need some of them.
    pub calibration: Option<u32>,
    /// The measurements are encrypted (RS41-SGM).
    pub encrypted: bool,
    /// Bytes the error correction repaired (RS41).
    pub corrected: u32,
}

/// Speed over the ground and heading from east and north, m/s.
pub(crate) fn course(east: f64, north: f64) -> (f64, f64) {
    (
        east.hypot(north),
        east.atan2(north).to_degrees().rem_euclid(360.0),
    )
}
