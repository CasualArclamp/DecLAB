// made by CasualArclamp
//! DVB-C, ETSI EN 300 429 (ITU-T J.83 Annex A): a cable channel's QAM
//! carrier to transport packets, and a test modulator.
//!
//! - [`qam`]: the constellations, byte to m-tuple conversion and the
//!   differential code (clauses 8 and 9).
//! - [`rrc`]: the square-root raised cosine, roll-off 0.15 (clause 9).
//! - [`rx`]: the receiver: matched filter, timing, equaliser, carrier,
//!   slicer, and DVB-T's outer decoder (clause 7 is EN 300 744 clause 4.3).
//! - [`sim`]: a test signal with noise, carrier and clock offsets.

pub mod qam;
pub mod rrc;
pub mod rx;
pub mod sim;

pub use qam::Order;
pub use rx::{Config, Receiver, Stage, Status};
