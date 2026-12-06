//! Frame encoding and decoding.

use core::fmt;

/// ID that addresses every servo on the bus. Servos never answer it, except to PING.
pub const BROADCAST_ID: u8 = 0xFE;

/// Bytes every frame starts with.
pub const HEADER: [u8; 2] = [0xFF, 0xFF];

/// Smallest possible frame: header, id, length, instruction or error, checksum.
pub const MIN_FRAME_LEN: usize = 6;

/// Largest frame the 8-bit length field allows.
pub const MAX_FRAME_LEN: usize = 4 + 255;

/// Instruction codes (Feetech `INST.h`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Instruction {
    /// Ask a servo to answer with an empty status packet.
    Ping = 0x01,
    /// Read `n` bytes starting at an address.
    Read = 0x02,
    /// Write bytes starting at an address.
    Write = 0x03,
    /// Buffer a write until [`Instruction::Action`].
    RegWrite = 0x04,
    /// Apply buffered [`Instruction::RegWrite`] writes.
    Action = 0x05,
    /// Restore factory settings.
    Recovery = 0x06,
    /// Reset the servo.
    Reset = 0x0A,
    /// Read the same block from several servos (STS only).
    SyncRead = 0x82,
    /// Write the same block to several servos in one frame.
    SyncWrite = 0x83,
}

/// Protocol errors. None of them carry heap data, so they work without `std`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The output buffer cannot hold the frame.
    BufferTooSmall,
    /// The request would not fit the 8-bit length field.
    TooLong,
    /// No `0xFF 0xFF` header was found.
    NoHeader,
    /// A header was found but the frame is not complete yet.
    Truncated,
    /// The length field is impossible (below 2).
    BadLength(u8),
    /// The checksum does not match.
    Checksum {
        /// Checksum computed over the received bytes.
        expected: u8,
        /// Checksum byte that was received.
        got: u8,
    },
    /// The reply came from another servo than the one addressed.
    WrongId {
        /// ID the request was sent to.
        expected: u8,
        /// ID found in the reply.
        got: u8,
    },
    /// The reply carries a different number of bytes than requested.
    WrongParamLen {
        /// Number of bytes that was asked for.
        expected: usize,
        /// Number of bytes received.
        got: usize,
    },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::BufferTooSmall => write!(f, "output buffer too small"),
            Error::TooLong => write!(f, "request too long for one frame"),
            Error::NoHeader => write!(f, "no 0xFF 0xFF header in reply"),
            Error::Truncated => write!(f, "reply is incomplete"),
            Error::BadLength(l) => write!(f, "invalid length field {l}"),
            Error::Checksum { expected, got } => {
                write!(
                    f,
                    "checksum mismatch (expected 0x{expected:02X}, got 0x{got:02X})"
                )
            }
            Error::WrongId { expected, got } => {
                write!(f, "reply from servo {got}, expected servo {expected}")
            }
            Error::WrongParamLen { expected, got } => {
                write!(f, "reply carries {got} bytes, expected {expected}")
            }
        }
    }
}

#[cfg(feature = "std")]
impl std::error::Error for Error {}

/// Feetech checksum: bitwise NOT of the 8-bit sum of `bytes`.
///
/// `bytes` is everything between the header and the checksum itself.
pub fn checksum(bytes: &[u8]) -> u8 {
    !bytes.iter().fold(0u8, |acc, b| acc.wrapping_add(*b))
}

/// Encode one request frame into `out` and return its length.
pub fn encode(
    id: u8,
    instruction: Instruction,
    params: &[u8],
    out: &mut [u8],
) -> Result<usize, Error> {
    if params.len() > 253 {
        return Err(Error::TooLong);
    }
    let total = MIN_FRAME_LEN + params.len();
    if out.len() < total {
        return Err(Error::BufferTooSmall);
    }
    out[0] = HEADER[0];
    out[1] = HEADER[1];
    out[2] = id;
    out[3] = (params.len() + 2) as u8;
    out[4] = instruction as u8;
    out[5..5 + params.len()].copy_from_slice(params);
    out[total - 1] = checksum(&out[2..total - 1]);
    Ok(total)
}

/// Encode a READ of `len` bytes at `addr`.
pub fn encode_read(id: u8, addr: u8, len: u8, out: &mut [u8]) -> Result<usize, Error> {
    encode(id, Instruction::Read, &[addr, len], out)
}

/// Encode a WRITE (or REG_WRITE) of `data` at `addr`.
pub fn encode_write(
    id: u8,
    instruction: Instruction,
    addr: u8,
    data: &[u8],
    out: &mut [u8],
) -> Result<usize, Error> {
    if data.len() > 252 {
        return Err(Error::TooLong);
    }
    let mut params = [0u8; 253];
    params[0] = addr;
    params[1..1 + data.len()].copy_from_slice(data);
    encode(id, instruction, &params[..1 + data.len()], out)
}

/// Encode a SYNC_WRITE frame.
///
/// `data` holds `ids.len()` blocks of `block_len` bytes, one block per servo, in
/// the same order as `ids`. Servos do not reply to SYNC_WRITE.
pub fn encode_sync_write(
    addr: u8,
    block_len: u8,
    ids: &[u8],
    data: &[u8],
    out: &mut [u8],
) -> Result<usize, Error> {
    let block = block_len as usize;
    if data.len() != ids.len() * block {
        return Err(Error::WrongParamLen {
            expected: ids.len() * block,
            got: data.len(),
        });
    }
    let n_params = 2 + ids.len() * (block + 1);
    if n_params > 253 {
        return Err(Error::TooLong);
    }
    let total = MIN_FRAME_LEN + n_params;
    if out.len() < total {
        return Err(Error::BufferTooSmall);
    }
    out[0] = HEADER[0];
    out[1] = HEADER[1];
    out[2] = BROADCAST_ID;
    out[3] = (n_params + 2) as u8;
    out[4] = Instruction::SyncWrite as u8;
    out[5] = addr;
    out[6] = block_len;
    let mut i = 7;
    for (n, id) in ids.iter().enumerate() {
        out[i] = *id;
        out[i + 1..i + 1 + block].copy_from_slice(&data[n * block..(n + 1) * block]);
        i += 1 + block;
    }
    out[total - 1] = checksum(&out[2..total - 1]);
    Ok(total)
}

/// Encode a SYNC_READ of `len` bytes at `addr` from every servo in `ids`.
///
/// Matches `SCS::syncReadPacketTx` in Feetech's SDK:
/// `FF FF FE (n+4) 82 addr len id... checksum`. Each servo then answers with
/// an ordinary status packet, in the order of `ids`. Only the STS/SMS series
/// supports it (see `Model::supports_sync_read`).
pub fn encode_sync_read(addr: u8, len: u8, ids: &[u8], out: &mut [u8]) -> Result<usize, Error> {
    let n_params = 2 + ids.len();
    if n_params > 253 {
        return Err(Error::TooLong);
    }
    let total = MIN_FRAME_LEN + n_params;
    if out.len() < total {
        return Err(Error::BufferTooSmall);
    }
    out[0] = HEADER[0];
    out[1] = HEADER[1];
    out[2] = BROADCAST_ID;
    out[3] = (n_params + 2) as u8;
    out[4] = Instruction::SyncRead as u8;
    out[5] = addr;
    out[6] = len;
    out[7..7 + ids.len()].copy_from_slice(ids);
    out[total - 1] = checksum(&out[2..total - 1]);
    Ok(total)
}

/// Bytes a SYNC_READ of `len` bytes from `n_ids` servos produces when every
/// servo answers: one status packet of `6 + len` bytes each.
pub fn sync_read_reply_len(n_ids: usize, len: u8) -> usize {
    n_ids * (MIN_FRAME_LEN + len as usize)
}

/// Decode the status packets that answer a SYNC_READ.
///
/// `each` is called with the index in `ids` and the packet, for every servo
/// that answered. Servos that did not answer are skipped, as the SDK's
/// `syncReadPacketRx` does, but answers must come in the order of `ids` and
/// carry exactly `len` bytes. Returns how many servos answered.
pub fn decode_sync_read<'a>(
    buf: &'a [u8],
    ids: &[u8],
    len: u8,
    mut each: impl FnMut(usize, Status<'a>),
) -> Result<usize, Error> {
    let mut rest = buf;
    let mut next = 0;
    let mut count = 0;
    while !rest.is_empty() {
        let (status, used) = match decode_status(rest) {
            Ok(v) => v,
            // Trailing noise after the last packet is ignored.
            Err(Error::NoHeader) => break,
            Err(e) => return Err(e),
        };
        let index = match ids[next..].iter().position(|&id| id == status.id) {
            Some(i) => next + i,
            None => {
                return Err(Error::WrongId {
                    expected: ids.get(next).copied().unwrap_or(BROADCAST_ID),
                    got: status.id,
                })
            }
        };
        if status.params.len() != len as usize {
            return Err(Error::WrongParamLen {
                expected: len as usize,
                got: status.params.len(),
            });
        }
        each(index, status);
        count += 1;
        next = index + 1;
        rest = &rest[used..];
    }
    Ok(count)
}

/// Number of reply bytes a request sent to `id` will produce (0 = no reply).
///
/// Broadcast frames get no reply, except PING. READ replies carry the bytes
/// asked for; everything else gets an empty status packet.
pub fn expected_reply_len(id: u8, instruction: Instruction, read_len: u8) -> usize {
    match instruction {
        Instruction::SyncWrite | Instruction::SyncRead => 0,
        Instruction::Ping => MIN_FRAME_LEN,
        _ if id == BROADCAST_ID => 0,
        Instruction::Read => MIN_FRAME_LEN + read_len as usize,
        _ => MIN_FRAME_LEN,
    }
}

/// A decoded status (reply) packet, borrowing its parameters from the input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status<'a> {
    /// ID of the servo that answered.
    pub id: u8,
    /// Servo error/status byte (0 means no fault).
    pub error: u8,
    /// Parameter bytes (the data, for a READ).
    pub params: &'a [u8],
}

/// Decode the first status packet found in `buf`.
///
/// Leading noise before the header is skipped, as the SDK's `checkHead` does.
/// Returns the packet and the number of bytes consumed, including the noise.
pub fn decode_status(buf: &[u8]) -> Result<(Status<'_>, usize), Error> {
    let start = buf
        .windows(2)
        .position(|w| w == HEADER)
        .ok_or(if buf.last() == Some(&0xFF) {
            Error::Truncated
        } else {
            Error::NoHeader
        })?;
    // A run of 0xFF bytes is allowed before the real header.
    let mut s = start;
    while s + 2 < buf.len() && buf[s + 2] == 0xFF {
        s += 1;
    }
    let frame = &buf[s..];
    if frame.len() < 4 {
        return Err(Error::Truncated);
    }
    let len = frame[3];
    if len < 2 {
        return Err(Error::BadLength(len));
    }
    let total = 4 + len as usize;
    if frame.len() < total {
        return Err(Error::Truncated);
    }
    let expected = checksum(&frame[2..total - 1]);
    let got = frame[total - 1];
    if expected != got {
        return Err(Error::Checksum { expected, got });
    }
    let status = Status {
        id: frame[2],
        error: frame[4],
        params: &frame[5..total - 1],
    };
    Ok((status, s + total))
}

/// Decode a reply and check that it comes from `id` and carries `n_params` bytes.
pub fn decode_reply(buf: &[u8], id: u8, n_params: usize) -> Result<Status<'_>, Error> {
    let (status, _) = decode_status(buf)?;
    if id != BROADCAST_ID && status.id != id {
        return Err(Error::WrongId {
            expected: id,
            got: status.id,
        });
    }
    if status.params.len() != n_params {
        return Err(Error::WrongParamLen {
            expected: n_params,
            got: status.params.len(),
        });
    }
    Ok(status)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn checksum_matches_sdk_example() {
        // PING id 1: FF FF 01 02 01 FB (Feetech manual example).
        assert_eq!(checksum(&[0x01, 0x02, 0x01]), 0xFB);
    }

    #[test]
    fn encodes_ping() {
        let mut out = [0u8; 8];
        let n = encode(1, Instruction::Ping, &[], &mut out).unwrap();
        assert_eq!(&out[..n], &[0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB]);
    }

    #[test]
    fn encodes_read_position() {
        // READ 2 bytes at 56 from id 1.
        let mut out = [0u8; 16];
        let n = encode_read(1, 56, 2, &mut out).unwrap();
        assert_eq!(&out[..n], &[0xFF, 0xFF, 0x01, 0x04, 0x02, 0x38, 0x02, 0xBE]);
    }

    #[test]
    fn encodes_write_torque() {
        let mut out = [0u8; 16];
        let n = encode_write(1, Instruction::Write, 40, &[1], &mut out).unwrap();
        // id+len+instr+addr+data = 1+4+3+40+1 = 49 -> !49 = 0xCE
        assert_eq!(&out[..n], &[0xFF, 0xFF, 0x01, 0x04, 0x03, 0x28, 0x01, 0xCE]);
    }

    #[test]
    fn encodes_sync_write_like_sdk() {
        // Two servos, one byte each (torque on).
        let mut out = [0u8; 32];
        let n = encode_sync_write(40, 1, &[1, 2], &[1, 1], &mut out).unwrap();
        let expected_len = 7 + 2 * 2 + 1;
        assert_eq!(n, expected_len);
        assert_eq!(&out[..7], &[0xFF, 0xFF, 0xFE, 0x08, 0x83, 0x28, 0x01]);
        assert_eq!(&out[7..11], &[1, 1, 2, 1]);
        assert_eq!(out[n - 1], checksum(&out[2..n - 1]));
    }

    #[test]
    fn sync_write_rejects_mismatched_data() {
        let mut out = [0u8; 32];
        assert_eq!(
            encode_sync_write(40, 2, &[1, 2], &[0, 0, 0], &mut out),
            Err(Error::WrongParamLen {
                expected: 4,
                got: 3
            })
        );
    }

    #[test]
    fn encode_reports_small_buffer() {
        let mut out = [0u8; 5];
        assert_eq!(
            encode(1, Instruction::Ping, &[], &mut out),
            Err(Error::BufferTooSmall)
        );
    }

    #[test]
    fn decodes_status_after_noise() {
        let reply = [0x00, 0x13, 0xFF, 0xFF, 0x01, 0x04, 0x00, 0x01, 0xFF, 0xFA];
        let (s, used) = decode_status(&reply).unwrap();
        assert_eq!(s.id, 1);
        assert_eq!(s.error, 0);
        assert_eq!(s.params, &[0x01, 0xFF]);
        assert_eq!(used, reply.len());
    }

    #[test]
    fn decodes_with_extra_leading_ff() {
        let mut out = [0u8; 8];
        let n = encode(3, Instruction::Ping, &[], &mut out).unwrap();
        let mut buf = [0xFFu8; 9];
        buf[1..1 + n].copy_from_slice(&out[..n]);
        let (s, _) = decode_status(&buf[..1 + n]).unwrap();
        assert_eq!(s.id, 3);
    }

    #[test]
    fn detects_bad_checksum() {
        let reply = [0xFF, 0xFF, 0x01, 0x02, 0x00, 0x00];
        assert!(matches!(decode_status(&reply), Err(Error::Checksum { .. })));
    }

    #[test]
    fn detects_truncation_and_missing_header() {
        assert_eq!(
            decode_status(&[0xFF, 0xFF, 0x01, 0x04, 0x00]).unwrap_err(),
            Error::Truncated
        );
        assert_eq!(decode_status(&[0x01, 0x02]).unwrap_err(), Error::NoHeader);
        assert_eq!(decode_status(&[]).unwrap_err(), Error::NoHeader);
        assert_eq!(decode_status(&[0x00, 0xFF]).unwrap_err(), Error::Truncated);
    }

    #[test]
    fn decode_reply_checks_id_and_length() {
        let reply = [0xFF, 0xFF, 0x02, 0x02, 0x00, !(0x02u8 + 0x02)];
        assert_eq!(decode_reply(&reply, 2, 0).unwrap().id, 2);
        assert_eq!(
            decode_reply(&reply, 1, 0),
            Err(Error::WrongId {
                expected: 1,
                got: 2
            })
        );
        assert_eq!(
            decode_reply(&reply, 2, 1),
            Err(Error::WrongParamLen {
                expected: 1,
                got: 0
            })
        );
    }

    #[test]
    fn reply_lengths() {
        assert_eq!(expected_reply_len(1, Instruction::Ping, 0), 6);
        assert_eq!(expected_reply_len(BROADCAST_ID, Instruction::Ping, 0), 6);
        assert_eq!(expected_reply_len(1, Instruction::Read, 2), 8);
        assert_eq!(expected_reply_len(BROADCAST_ID, Instruction::Write, 0), 0);
        assert_eq!(
            expected_reply_len(BROADCAST_ID, Instruction::SyncWrite, 0),
            0
        );
    }

    fn status_frame(id: u8, params: &[u8]) -> ([u8; 16], usize) {
        let mut out = [0u8; 16];
        // A status packet has the same layout as a request, with the error
        // byte (0 here) where the instruction goes.
        out[0] = 0xFF;
        out[1] = 0xFF;
        out[2] = id;
        out[3] = (params.len() + 2) as u8;
        out[4] = 0;
        out[5..5 + params.len()].copy_from_slice(params);
        let n = MIN_FRAME_LEN + params.len();
        out[n - 1] = checksum(&out[2..n - 1]);
        (out, n)
    }

    #[test]
    fn encodes_sync_read_like_sdk() {
        // Read present position (56, 2 bytes) from servos 1, 2 and 3.
        let mut out = [0u8; 16];
        let n = encode_sync_read(56, 2, &[1, 2, 3], &mut out).unwrap();
        assert_eq!(n, 11);
        assert_eq!(
            &out[..10],
            &[0xFF, 0xFF, 0xFE, 0x07, 0x82, 0x38, 0x02, 1, 2, 3]
        );
        // FE+07+82+38+02+01+02+03 = 0x1C7 -> 0xC7, !0xC7 = 0x38
        assert_eq!(out[10], 0x38);
        assert_eq!(sync_read_reply_len(3, 2), 24);
        assert_eq!(
            expected_reply_len(BROADCAST_ID, Instruction::SyncRead, 2),
            0
        );
    }

    #[test]
    fn decodes_sync_read_replies_in_order() {
        let mut buf = [0u8; 64];
        let mut n = 0;
        for (id, p) in [(1u8, [0x00, 0x08]), (3, [0xFF, 0x07])] {
            let (f, len) = status_frame(id, &p);
            buf[n..n + len].copy_from_slice(&f[..len]);
            n += len;
        }
        let mut seen = [None; 3];
        let count = decode_sync_read(&buf[..n], &[1, 2, 3], 2, |i, s| {
            seen[i] = Some((s.id, s.params[0], s.params[1]));
        })
        .unwrap();
        assert_eq!(count, 2);
        assert_eq!(seen, [Some((1, 0x00, 0x08)), None, Some((3, 0xFF, 0x07))]);
    }

    #[test]
    fn sync_read_rejects_out_of_order_and_bad_length() {
        let (f3, n3) = status_frame(3, &[0, 0]);
        let (f1, n1) = status_frame(1, &[0, 0]);
        let mut buf = [0u8; 32];
        buf[..n3].copy_from_slice(&f3[..n3]);
        buf[n3..n3 + n1].copy_from_slice(&f1[..n1]);
        assert_eq!(
            decode_sync_read(&buf[..n3 + n1], &[1, 3], 2, |_, _| {}),
            Err(Error::WrongId {
                expected: BROADCAST_ID,
                got: 1
            })
        );
        let (f, n) = status_frame(1, &[0]);
        assert_eq!(
            decode_sync_read(&f[..n], &[1], 2, |_, _| {}),
            Err(Error::WrongParamLen {
                expected: 2,
                got: 1
            })
        );
        assert_eq!(decode_sync_read(&[], &[1], 2, |_, _| {}), Ok(0));
    }

    #[test]
    fn roundtrip_any_params() {
        let mut out = [0u8; MAX_FRAME_LEN];
        for len in [0usize, 1, 7, 100, 253] {
            let params: [u8; 253] = core::array::from_fn(|i| (i * 7) as u8);
            let n = encode(9, Instruction::Write, &params[..len], &mut out).unwrap();
            let (s, used) = decode_status(&out[..n]).unwrap();
            assert_eq!(used, n);
            assert_eq!(s.id, 9);
            assert_eq!(s.params, &params[..len]);
        }
    }
}
