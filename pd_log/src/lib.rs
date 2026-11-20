//! USB PD message logging shared by a rePort sink and Portwright's UCPD2 source, so a pair harness can line up one
//! exchange from both ends.
//!
//! - [`Record`]: one message as logged (direction, SOP, device and host time, outcome, raw bytes). `no_std`, no
//!   alloc, `Copy`, so a firmware can hold one in a ring buffer.
//! - Feature `std` adds: [`Decoder`] (usbpd's parser, tracking each source's last `Source_Capabilities` so a
//!   `Request`'s PDO kind resolves), [`Line`] (a record plus its decode), JSON lines in and out
//!   ([`read_lines`], [`write_line`]), and [`merge_logs`].
#![cfg_attr(not(feature = "std"), no_std)]
#![warn(missing_docs)]

mod record;

#[cfg(feature = "std")]
mod decode;
#[cfg(feature = "std")]
mod jsonl;
#[cfg(feature = "std")]
mod merge;

pub use record::{Direction, MAX_PAYLOAD, MAX_SOURCE_LEN, Outcome, RawFrame, Record, Sop, Source, TooLong};

#[cfg(feature = "std")]
pub use decode::{Decoder, Line};
#[cfg(feature = "std")]
pub use jsonl::{JsonlError, read_lines, write_line};
#[cfg(feature = "std")]
pub use merge::merge_logs;
