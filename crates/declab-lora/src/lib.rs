// made by CasualArclamp
//! LoRa, and the two meshes that use it most: Meshtastic and MeshCore.
//!
//! - [`codec`]: LoRa's coding chain (gray, interleaver, Hamming, header,
//!   whitening, CRC), ported from gr-lora_sdr (GPL-3.0-or-later).
//! - [`receiver`]: CSS demodulation, DecLAB's own: one channel split into
//!   the ten sub-GHz bandwidths' branches (7.8 to 500 kHz), every
//!   spreading factor 7–12 watched in
//!   each, so the presets are found by themselves.
//! - [`meshtastic`]: the radio header, AES-CTR with the channel's key (the
//!   default public key built in), and the protobuf payloads (text,
//!   position, node info, telemetry …), field numbers from
//!   meshtastic/protobufs (GPL-3.0).
//! - [`meshcore`]: the packet header, route and path, adverts, and group
//!   text on the Public channel (MeshCore, MIT).
//! - [`lorawan`]: LoRaWAN's MAC header, read in clear on sync word 0x34.
//! - [`region`]: the LoRaWAN Regional Parameters' channel plans and data
//!   rates, and Meshtastic's regions: which channel a frame was sent on.
//! - [`sim`]: a LoRa modulator and packets of both kinds, for tests and
//!   the simulator.

pub mod codec;
pub mod crypto;
pub mod lorawan;
pub mod meshcore;
pub mod meshtastic;
mod mt_names;
pub mod proto;
pub mod receiver;
pub mod region;
pub mod sim;

pub use receiver::{Receiver, RxFrame};

/// The channel keys a receiver reads the meshes with.
#[derive(Clone)]
pub struct Keys {
    pub meshtastic: Vec<meshtastic::Channel>,
    pub meshcore: Vec<meshcore::Channel>,
}

impl Default for Keys {
    /// Every Meshtastic preset's default channel, and MeshCore's Public.
    fn default() -> Self {
        Keys {
            meshtastic: meshtastic::default_channels(),
            meshcore: vec![meshcore::Channel::public()],
        }
    }
}

/// What a frame's payload is, by its sync word.
#[derive(Debug, Clone)]
pub enum Payload {
    Meshtastic(meshtastic::Packet),
    MeshCore(meshcore::Packet),
    LoRaWan(lorawan::Frame),
    /// Another sync word, or a payload that did not parse.
    Other,
}

pub fn decode_payload(sync: Option<u8>, bytes: &[u8], keys: &Keys) -> Payload {
    match sync {
        Some(meshtastic::SYNC_WORD) => {
            meshtastic::decode(bytes, &keys.meshtastic).map_or(Payload::Other, Payload::Meshtastic)
        }
        Some(meshcore::SYNC_WORD) => {
            meshcore::decode(bytes, &keys.meshcore).map_or(Payload::Other, Payload::MeshCore)
        }
        Some(lorawan::SYNC_WORD) => lorawan::parse(bytes).map_or(Payload::Other, Payload::LoRaWan),
        _ => Payload::Other,
    }
}
