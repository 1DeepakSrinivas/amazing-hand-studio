//! Packets the wrist node sends to the PC over BLE.
//!
//! Layouts follow `imu_packet.h` as decoded by `hand-vis.py`: all fields
//! little endian, a CRC-8/MAXIM over every byte before the last.
//!
//! | Version | Size | Per node |
//! | --- | --- | --- |
//! | 3 | 63 B | quaternion, gyro, calib byte |
//! | 4 | 81 B | v3 plus gravity-removed acceleration |
//! | 5 | 84 B | v4 plus ring FIFO drop and host send-failure counters |
//!
//! Header (12 B): version, flags, ring0 seq, ring1 seq (u8 each), wrist seq
//! (u32), wrist uptime in ms (u32). Then wrist, ring0 (index), ring1 (thumb).
//! Footer: ring0 age, ring1 age (u16 ms, 0xFFFF = never seen), link mask
//! (bit 0 index, bit 1 thumb), the v5 counters, CRC.

use super::Node;
use crate::{Error, Result};

/// Quaternion components are int16 x 0.0001.
pub const QUAT_SCALE: f32 = 0.0001;
/// Angular rate is int16 x 0.001 rad/s.
pub const GYRO_SCALE: f32 = 0.001;
/// Linear acceleration is int16 x 0.001 m/s^2.
pub const ACCEL_SCALE: f32 = 0.001;
/// Ring age meaning "never seen".
pub const AGE_NEVER: u16 = 0xFFFF;

/// Header flag: ring0 (index) sample is new in this packet.
pub const FLAG_RING0_NEW: u8 = 0x02;
/// Header flag: ring1 (thumb) sample is new in this packet.
pub const FLAG_RING1_NEW: u8 = 0x04;
/// v5 header flag: ring0 seq is the ring's own per-sample counter.
pub const FLAG_RING0_SEQ_ORIGIN: u8 = 0x20;
/// v5 header flag: ring1 seq is the ring's own per-sample counter.
pub const FLAG_RING1_SEQ_ORIGIN: u8 = 0x40;

/// Per-node byte: the node finished its gyro-bias calibration.
pub const DEV_CALIB_DONE: u8 = 0x01;
/// Per-node byte: tremor detected.
pub const DEV_TREMOR: u8 = 0x02;
/// Per-node byte: still phase (bias calibration) running.
pub const DEV_STILL_PHASE: u8 = 0x10;
/// Per-node byte (v4+): acceleration is valid.
pub const DEV_ACCEL_VALID: u8 = 0x20;
/// Per-node byte (v5): orientation is unusable for this sample.
pub const DEV_SAMPLE_INVALID: u8 = 0x40;

/// Size of a packet of each supported version.
pub fn size_of(version: u8) -> Option<usize> {
    match version {
        3 => Some(63),
        4 => Some(81),
        5 => Some(84),
        _ => None,
    }
}

/// One node's data in a packet.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct NodeData {
    /// Orientation `[w, x, y, z]`, as sent (not renormalized).
    pub quat: [f32; 4],
    /// Bias-corrected angular rate, rad/s, sensor frame.
    pub gyro: [f32; 3],
    /// Gravity-removed acceleration, m/s^2, sensor frame (v4+, when valid).
    pub accel: Option<[f32; 3]>,
    /// Status byte (`DEV_*` flags; bits 2-3 are the motion class).
    pub calib: u8,
}

/// A decoded packet.
#[derive(Clone, Debug, PartialEq)]
pub struct Packet {
    /// Wire version (3, 4 or 5).
    pub version: u8,
    /// Header flags (`FLAG_*`).
    pub flags: u8,
    /// Ring sequence counters, index then thumb.
    pub ring_seq: [u8; 2],
    /// Wrist packet counter.
    pub wrist_seq: u32,
    /// Wrist uptime when the packet was built, ms.
    pub wrist_ms: u32,
    /// Wrist, index ring, thumb ring.
    pub nodes: [NodeData; 3],
    /// Age of each ring's sample at the wrist, ms ([`AGE_NEVER`]: never seen).
    pub ring_age_ms: [u16; 2],
    /// Bit 0: index ring linked; bit 1: thumb ring linked.
    pub link_mask: u8,
    /// v5: wrist FIFO drops per ring and failed host sends (wrapping u8).
    pub counters: Option<[u8; 3]>,
}

impl Packet {
    /// The data of one node.
    pub fn node(&self, n: Node) -> &NodeData {
        &self.nodes[n.idx()]
    }

    /// A ring is linked and has been seen. The wrist is always live.
    pub fn live(&self, n: Node) -> bool {
        match ring(n) {
            None => true,
            Some(i) => self.link_mask & (1 << i) != 0 && self.ring_age_ms[i] != AGE_NEVER,
        }
    }

    /// The node's orientation is unusable (v5 `SAMPLE_INVALID`).
    pub fn invalid(&self, n: Node) -> bool {
        self.version >= 5 && self.node(n).calib & DEV_SAMPLE_INVALID != 0
    }

    /// This packet carries a new sample for the node (the wrist always does).
    /// Rings repeat their last sample when nothing new arrived.
    pub fn fresh(&self, n: Node) -> bool {
        let new = match ring(n) {
            None => true,
            Some(0) => self.flags & FLAG_RING0_NEW != 0,
            Some(_) => self.flags & FLAG_RING1_NEW != 0,
        };
        new && self.live(n) && !self.invalid(n)
    }

    /// Age of the node's sample, ms (0 for the wrist).
    pub fn age_ms(&self, n: Node) -> u16 {
        ring(n).map_or(0, |i| self.ring_age_ms[i])
    }

    /// Encode (for tests, fixtures and the replay bridge). Uses the version
    /// in `self.version`; v3 drops the acceleration.
    pub fn encode(&self) -> Result<Vec<u8>> {
        let size = size_of(self.version).ok_or_else(|| {
            Error::Invalid(format!("IMU packet v{} is not supported", self.version))
        })?;
        let mut b = Vec::with_capacity(size);
        b.extend_from_slice(&[self.version, self.flags, self.ring_seq[0], self.ring_seq[1]]);
        b.extend_from_slice(&self.wrist_seq.to_le_bytes());
        b.extend_from_slice(&self.wrist_ms.to_le_bytes());
        let q16 = |v: f32, scale: f32| {
            ((v / scale).round().clamp(-32768.0, 32767.0) as i16).to_le_bytes()
        };
        for n in &self.nodes {
            for v in n.quat {
                b.extend_from_slice(&q16(v, QUAT_SCALE));
            }
            for v in n.gyro {
                b.extend_from_slice(&q16(v, GYRO_SCALE));
            }
            if self.version >= 4 {
                for v in n.accel.unwrap_or_default() {
                    b.extend_from_slice(&q16(v, ACCEL_SCALE));
                }
            }
            b.push(n.calib);
        }
        b.extend_from_slice(&self.ring_age_ms[0].to_le_bytes());
        b.extend_from_slice(&self.ring_age_ms[1].to_le_bytes());
        b.push(self.link_mask);
        if self.version >= 5 {
            b.extend_from_slice(&self.counters.unwrap_or_default());
        }
        b.push(crc8_maxim(&b));
        debug_assert_eq!(b.len(), size);
        Ok(b)
    }
}

fn ring(n: Node) -> Option<usize> {
    match n {
        Node::Wrist => None,
        Node::Index => Some(0),
        Node::Thumb => Some(1),
    }
}

/// CRC-8/MAXIM (Dallas): polynomial 0x31 reflected, initial value 0.
pub fn crc8_maxim(data: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0x8C
            } else {
                crc >> 1
            };
        }
    }
    crc
}

/// Why a packet was rejected.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reject {
    /// Length and version byte do not name a supported layout (a firmware
    /// and host mismatch, not link corruption).
    Unsupported,
    /// The CRC does not match.
    Crc,
}

/// Decode one packet.
pub fn decode(data: &[u8]) -> std::result::Result<Packet, Reject> {
    let version = *data.first().ok_or(Reject::Unsupported)?;
    if size_of(version) != Some(data.len()) {
        return Err(Reject::Unsupported);
    }
    let (body, crc) = data.split_at(data.len() - 1);
    if crc8_maxim(body) != crc[0] {
        return Err(Reject::Crc);
    }
    let mut r = Reader { b: data, at: 0 };
    let (version, flags, s0, s1) = (r.u8(), r.u8(), r.u8(), r.u8());
    let wrist_seq = r.u32();
    let wrist_ms = r.u32();
    let mut nodes = [NodeData::default(); 3];
    for n in &mut nodes {
        n.quat = [0; 4].map(|_| r.i16() as f32 * QUAT_SCALE);
        n.gyro = [0; 3].map(|_| r.i16() as f32 * GYRO_SCALE);
        let accel = (version >= 4).then(|| [0; 3].map(|_| r.i16() as f32 * ACCEL_SCALE));
        n.calib = r.u8();
        n.accel = accel.filter(|_| n.calib & DEV_ACCEL_VALID != 0);
    }
    let ring_age_ms = [r.u16(), r.u16()];
    let link_mask = r.u8();
    let counters = (version >= 5).then(|| [r.u8(), r.u8(), r.u8()]);
    Ok(Packet {
        version,
        flags,
        ring_seq: [s0, s1],
        wrist_seq,
        wrist_ms,
        nodes,
        ring_age_ms,
        link_mask,
        counters,
    })
}

struct Reader<'a> {
    b: &'a [u8],
    at: usize,
}

impl Reader<'_> {
    fn take<const N: usize>(&mut self) -> [u8; N] {
        let out: [u8; N] = self.b[self.at..self.at + N]
            .try_into()
            .expect("length checked");
        self.at += N;
        out
    }
    fn u8(&mut self) -> u8 {
        self.take::<1>()[0]
    }
    fn u16(&mut self) -> u16 {
        u16::from_le_bytes(self.take())
    }
    fn i16(&mut self) -> i16 {
        i16::from_le_bytes(self.take())
    }
    fn u32(&mut self) -> u32 {
        u32::from_le_bytes(self.take())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(version: u8) -> Packet {
        let node = |k: f32| NodeData {
            quat: [0.6, 0.0, 0.8 * k.signum(), 0.0],
            gyro: [0.1 * k, -0.2, 0.3],
            accel: (version >= 4).then_some([1.0, -2.0, 0.5 * k]),
            calib: DEV_CALIB_DONE | if version >= 4 { DEV_ACCEL_VALID } else { 0 },
        };
        Packet {
            version,
            flags: FLAG_RING0_NEW,
            ring_seq: [7, 200],
            wrist_seq: 123_456,
            wrist_ms: 98_765,
            nodes: [node(1.0), node(-1.0), node(2.0)],
            ring_age_ms: [4, AGE_NEVER],
            link_mask: 0b01,
            counters: (version >= 5).then_some([1, 2, 3]),
        }
    }

    #[test]
    fn crc_matches_the_maxim_check_value() {
        // CRC-8/MAXIM check value for "123456789".
        assert_eq!(crc8_maxim(b"123456789"), 0xA1);
    }

    #[test]
    fn round_trips_every_version() {
        for v in [3, 4, 5] {
            let p = sample(v);
            let bytes = p.encode().unwrap();
            assert_eq!(bytes.len(), size_of(v).unwrap());
            let back = decode(&bytes).unwrap();
            assert_eq!(back.version, v);
            assert_eq!(back.wrist_seq, 123_456);
            assert_eq!(back.wrist_ms, 98_765);
            assert_eq!(back.ring_seq, [7, 200]);
            assert_eq!(back.ring_age_ms, [4, AGE_NEVER]);
            assert_eq!(back.counters, p.counters);
            for (a, b) in back.nodes.iter().zip(&p.nodes) {
                for i in 0..4 {
                    assert!((a.quat[i] - b.quat[i]).abs() < 1e-4);
                }
                assert!((a.gyro[0] - b.gyro[0]).abs() < 1e-3);
                assert_eq!(a.accel.is_some(), v >= 4);
            }
        }
    }

    #[test]
    fn v5_byte_positions() {
        let bytes = sample(5).encode().unwrap();
        assert_eq!(bytes[0], 5);
        assert_eq!(&bytes[4..8], &123_456u32.to_le_bytes());
        // Wrist qw at offset 12.
        assert_eq!(i16::from_le_bytes([bytes[12], bytes[13]]), 6000);
        // Footer: ring ages at 75 and 77, mask at 79, counters 80..83, CRC 83.
        assert_eq!(u16::from_le_bytes([bytes[75], bytes[76]]), 4);
        assert_eq!(u16::from_le_bytes([bytes[77], bytes[78]]), AGE_NEVER);
        assert_eq!(bytes[79], 0b01);
        assert_eq!(&bytes[80..83], &[1, 2, 3]);
        assert_eq!(bytes[83], crc8_maxim(&bytes[..83]));
    }

    #[test]
    fn freshness_and_liveness() {
        let p = sample(5);
        assert!(p.fresh(Node::Wrist));
        assert!(p.fresh(Node::Index));
        // Thumb: not linked and never seen.
        assert!(!p.live(Node::Thumb));
        assert!(!p.fresh(Node::Thumb));
        let mut q = p.clone();
        q.nodes[1].calib |= DEV_SAMPLE_INVALID;
        assert!(q.invalid(Node::Index));
        assert!(!q.fresh(Node::Index));
    }

    #[test]
    fn rejects_bad_packets() {
        let mut bytes = sample(5).encode().unwrap();
        bytes[20] ^= 0xFF;
        assert_eq!(decode(&bytes), Err(Reject::Crc));
        // Right size, wrong version byte.
        let mut wrong = sample(5).encode().unwrap();
        wrong[0] = 4;
        assert_eq!(decode(&wrong), Err(Reject::Unsupported));
        // The legacy 88-byte v1 frame is not decoded.
        assert_eq!(decode(&[1u8; 88]), Err(Reject::Unsupported));
        assert_eq!(decode(&[]), Err(Reject::Unsupported));
    }
}
