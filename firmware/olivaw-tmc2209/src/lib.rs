//! TMC2209 over its single-wire UART: the bytes, not the wire.
//!
//! This crate builds and checks datagrams and computes register values. It does no I/O: the board
//! crate sends the bytes. The layout and the worked numbers are in `docs/derivations/05-steps.md`;
//! they were checked against the open-source TMCStepper library, **not against a real driver**.
#![no_std]
#![forbid(unsafe_code)]

mod current;
mod datagram;
pub mod reg;

pub use current::{CurrentSetting, current_scale, current_setting, rms_ma};
pub use datagram::{
    READ_REPLY_LEN, READ_REQUEST_LEN, ReplyError, WRITE_LEN, crc8, parse_reply, read_request, write,
};
