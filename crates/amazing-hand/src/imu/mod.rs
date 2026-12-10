//! Replay of a three-IMU hand recording on the Amazing Hand.
//!
//! The wearable this is built for has three nodes: one on the wrist, one ring
//! on the index finger's proximal phalanx and one on the thumb's. Each node
//! runs a Mahony filter and streams an orientation quaternion at about
//! 104 Hz. The wrist collects the rings over BLE and sends one packet per
//! wrist sample to the PC ([`wire`]), where `collector.py` records sessions as
//! `wrist.csv`, `index.csv` and `thumb.csv` ([`recording`]).
//!
//! The replay turns those quaternions into finger poses and servo targets:
//!
//! 1. [`mapping`]: each ring relative to the wrist, measured from the flat-hand
//!    calibration pose, split into flexion, abduction and twist in the ring's
//!    own axes (+X lateral, +Y distal, +Z dorsal), the same convention as
//!    `hand-vis.py`.
//! 2. [`replay::Player`]: resampling to a fixed output tick, stale-data hold,
//!    smoothing, joint limits, rate limits and the ramp from the hand's pose
//!    to the first frame. It takes time as an input (one call per tick), so
//!    tests run without a clock and the CLI, Studio and a device all share it.
//!
//! The middle and ring fingers carry no sensor; by default they copy the
//! index finger's curl.

pub mod filter;
pub mod mapping;
pub mod quat;
pub mod recording;
pub mod replay;
pub mod synth;
pub mod wire;

use std::fmt;

pub use mapping::{Calibration, Mapping};
pub use quat::Quat;
pub use recording::Recording;
pub use replay::{Player, Settings, Tick};

/// One of the three wearable nodes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Node {
    /// Wrist node (`xiao-imu-w`), the BLE hub.
    Wrist,
    /// Ring on the index finger's proximal phalanx (`ring0` on the wire).
    Index,
    /// Ring on the thumb's proximal phalanx (`ring1` on the wire).
    Thumb,
}

impl Node {
    /// All nodes, wrist first.
    pub const ALL: [Node; 3] = [Node::Wrist, Node::Index, Node::Thumb];

    /// Lowercase name, as in the session file names.
    pub fn as_str(self) -> &'static str {
        match self {
            Node::Wrist => "wrist",
            Node::Index => "index",
            Node::Thumb => "thumb",
        }
    }

    /// Position in [`Node::ALL`].
    pub fn idx(self) -> usize {
        self as usize
    }
}

impl fmt::Display for Node {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}
