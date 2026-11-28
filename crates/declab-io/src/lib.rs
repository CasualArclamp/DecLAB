// made by CasualArclamp
//! IQ input and output for DecLAB (from DecDVB-T's Airspy branch).
//!
//! Everything upstream of the demodulator talks to an [`IqSource`]: an IQ file
//! (replay), the live HackRF One, Airspy R2, RTL-SDR, ADALM-PLUTO, Fobos SDR,
//! SDRplay RSP or USRP, IQ over the network ([`net`]) or a radio behind a
//! DecSAT server ([`remote`]). Recording goes out through [`IqFileWriter`].

pub mod decimate;
pub mod file;
pub mod net;
pub mod raw_stream;
pub mod rtlsdr_proto;
pub mod sigmf;
pub mod wav;

#[cfg(feature = "rtlsdr")]
pub mod rtlsdr;
#[cfg(feature = "rtlsdr")]
mod usb;

#[cfg(feature = "airspy")]
pub mod airspy;
#[cfg(feature = "hackrf")]
pub mod hackrf;
#[cfg(feature = "pluto")]
pub mod pluto;

#[cfg(feature = "fobos")]
pub mod fobos;
#[cfg(feature = "remote")]
pub mod remote;
#[cfg(feature = "sdrplay")]
pub mod sdrplay;
#[cfg(all(windows, feature = "uhd"))]
pub mod uhd;

pub use net::{NetIqControl, NetIqSettings, NetIqSource, NetMode, NetSample};
pub use decimate::{DECIMATIONS, Decimate, snap_decimation};
pub use file::{IqFileReader, IqFileWriter, NameHint, format_from_path, name_hint};
pub use rtlsdr_proto::{RtlGains, RtlSettings};
pub use sigmf::{SigmfInfo, is_sigmf_path};
pub use wav::{CaptureInfo, WavIq, probe_capture};

#[cfg(feature = "rtlsdr")]
pub use rtlsdr::{RtlInfo, RtlSdrControl, RtlSdrSource, rtlsdr_info};

#[cfg(feature = "airspy")]
pub use airspy::{
    AirspyControl, AirspyGains, AirspyInfo, AirspyPreset, AirspySettings, AirspySource, airspy_info,
};
#[cfg(feature = "pluto")]
pub use pluto::{
    EightBit, PlutoControl, PlutoGain, PlutoInfo, PlutoSettings, PlutoSource, PlutoUri,
};
#[cfg(feature = "hackrf")]
pub use hackrf::{HackRfControl, HackRfGains, HackRfSettings, HackRfSource};

#[cfg(feature = "fobos")]
pub use fobos::{FOBOS_RATES, FobosControl, FobosGains, FobosInfo, FobosSettings, FobosSource};
#[cfg(feature = "remote")]
pub use remote::{RemoteControl, RemoteIqSource};
#[cfg(feature = "sdrplay")]
pub use sdrplay::{
    SDRPLAY_RATES, SdrplayControl, SdrplayGains, SdrplayInfo, SdrplaySettings, SdrplaySource,
};
#[cfg(all(windows, feature = "uhd"))]
pub use uhd::{UhdControl, UhdSettings, UhdSource};

use declab_core::{Iq, Result};

/// A source of baseband complex samples.
///
/// Rust note: this is a plain trait object interface rather than an iterator so
/// that implementations can fill a caller-owned buffer and avoid allocating per
/// block — at 15 MS/s the allocator would otherwise dominate.
pub trait IqSource: Send {
    /// Fill `out` with up to its capacity worth of samples. Returns the number
    /// of samples written; `Ok(0)` means end of stream.
    ///
    /// Implementations clear `out` first and push into it, so the caller can
    /// reuse one `Vec` for the whole run.
    fn read(&mut self, out: &mut Vec<Iq>) -> Result<usize>;

    /// Sample rate in Hz.
    fn sample_rate(&self) -> f64;

    /// RF centre frequency in Hz, if known (0.0 for a plain baseband file).
    fn center_freq(&self) -> f64 {
        0.0
    }

    /// Human-readable description for the GUI/CLI status line.
    fn describe(&self) -> String;

    /// Start again from the beginning, for looping a capture. Returns
    /// `Ok(false)` for sources that cannot rewind (a live radio).
    fn rewind(&mut self) -> Result<bool> {
        Ok(false)
    }

    /// Retune to `hz`. `Ok(false)` for a source with no tuner (a file).
    fn retune(&mut self, _hz: f64) -> Result<bool> {
        Ok(false)
    }

    /// Whether a retune moves what the source receives. A network stream is
    /// live but tuned at its sender (except rtl_tcp's).
    fn can_retune(&self) -> bool {
        self.is_live()
    }

    /// Whether the source paces itself in real time (a radio does; a file
    /// would otherwise be read as fast as the disk allows).
    fn is_live(&self) -> bool {
        false
    }
}
