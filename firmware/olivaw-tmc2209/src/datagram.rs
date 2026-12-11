//! Datagrams and their CRC.

/// First byte of every datagram.
const SYNC: u8 = 0x05;
/// Set on the register byte of a write.
const WRITE_BIT: u8 = 0x80;
/// The address the driver uses for the master in its replies.
const MASTER: u8 = 0xFF;

/// Length of a write datagram.
pub const WRITE_LEN: usize = 8;
/// Length of a read request.
pub const READ_REQUEST_LEN: usize = 4;
/// Length of the driver's reply to a read request.
pub const READ_REPLY_LEN: usize = 8;

/// CRC-8, polynomial x^8 + x^2 + x + 1, each byte taken least significant bit first.
#[must_use]
pub fn crc8(data: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &byte in data {
        for bit in 0..8 {
            let feedback = ((crc >> 7) ^ (byte >> bit)) & 1;
            crc <<= 1;
            if feedback == 1 {
                crc ^= 0x07;
            }
        }
    }
    crc
}

/// Write `value` to register `reg` of the driver at `addr` (0 to 3).
#[must_use]
pub fn write(addr: u8, reg: u8, value: u32) -> [u8; WRITE_LEN] {
    let v = value.to_be_bytes();
    let mut d = [SYNC, addr, reg | WRITE_BIT, v[0], v[1], v[2], v[3], 0];
    d[7] = crc8(&d[..7]);
    d
}

/// Ask the driver at `addr` for register `reg`.
#[must_use]
pub fn read_request(addr: u8, reg: u8) -> [u8; READ_REQUEST_LEN] {
    let mut d = [SYNC, addr, reg & !WRITE_BIT, 0];
    d[3] = crc8(&d[..3]);
    d
}

/// Why a reply was rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReplyError {
    /// Fewer than eight bytes.
    TooShort,
    /// Does not start with the sync byte and the master address.
    BadHeader,
    /// Answers a different register than the one asked for.
    WrongRegister,
    /// The CRC does not match: noise on the line, or two drivers with the same address.
    BadCrc,
}

/// The value in the driver's reply to a read of `reg`.
///
/// # Errors
///
/// [`ReplyError`] says which check failed. A reply that fails any of them carries no information.
pub fn parse_reply(reg: u8, reply: &[u8]) -> Result<u32, ReplyError> {
    let Some(d) = reply.first_chunk::<READ_REPLY_LEN>() else {
        return Err(ReplyError::TooShort);
    };
    if d[0] & 0x0F != SYNC || d[1] != MASTER {
        return Err(ReplyError::BadHeader);
    }
    if d[2] != reg {
        return Err(ReplyError::WrongRegister);
    }
    if crc8(&d[..7]) != d[7] {
        return Err(ReplyError::BadCrc);
    }
    Ok(u32::from_be_bytes([d[3], d[4], d[5], d[6]]))
}
