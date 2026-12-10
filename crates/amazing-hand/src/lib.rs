//! Cross-platform driver for the Amazing Hand.
//!
//! The Amazing Hand (Pollen Robotics, also sold by Seeed Studio) has four
//! fingers, each moved by two Feetech bus servos: SCS0009 on the original hand,
//! STS3215 on the Enhanced version. This crate talks to those servos from
//! Windows, Linux or macOS, either directly through a USB bus-servo adapter or
//! through the nRF54L15 firmware in `firmware/`.
//!
//! Layers, bottom up:
//! * [`transport`]: moves bytes (serial port, nRF54L15 bridge, or simulator).
//! * [`bus`]: Feetech requests on top of a transport (ping, read, write, sync write).
//! * [`config`] and [`gesture`]: hand layout, calibration and the pose library.
//! * [`hand`]: finger-level control and the demo loop.
//! * [`imu`]: replay of a wrist and two finger-ring IMU recording on the hand.
//!
//! ```no_run
//! use amazing_hand::{bus::Bus, config::Config, hand::Hands, transport::SerialTransport};
//! # fn main() -> Result<(), amazing_hand::Error> {
//! let config = Config::default_right();
//! let port = SerialTransport::open("/dev/ttyUSB0", 1_000_000)?;
//! let mut hands = Hands::new(Bus::new(Box::new(port)), config);
//! hands.torque(true)?;
//! hands.run_gesture("victory")?;
//! # Ok(()) }
//! ```

#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod bus;
pub mod config;
pub mod gesture;
pub mod hand;
pub mod imu;
pub mod sim;
pub mod transport;

mod error;

pub use error::Error;
pub use feetech::Model;

/// Result alias used across the crate.
pub type Result<T, E = Error> = std::result::Result<T, E>;
