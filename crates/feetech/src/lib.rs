//! Feetech bus-servo protocol, independent of any I/O.
//!
//! This crate only turns requests into bytes and bytes into replies. It has no
//! allocator and no serial code, so the same logic can run on a PC, in tests and
//! on a microcontroller. The wire format follows Feetech's own SCServo SDK as
//! published in Robot-Maker-SAS/FeetechServo (`SCS.cpp`):
//!
//! ```text
//! request: 0xFF 0xFF ID LEN INSTR PARAM... CHECKSUM
//! reply:   0xFF 0xFF ID LEN ERROR PARAM... CHECKSUM
//! LEN      = number of PARAM bytes + 2
//! CHECKSUM = !(ID + LEN + INSTR/ERROR + sum(PARAM)) (8-bit, wrapping)
//! ```
//!
//! [`packet`] builds and parses frames, [`model`] holds the register map and the
//! unit conversions for the two servos the Amazing Hand uses.

#![cfg_attr(not(feature = "std"), no_std)]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod model;
pub mod packet;

pub use model::{Endian, Model};
pub use packet::{Error, Instruction, Status, BROADCAST_ID};
