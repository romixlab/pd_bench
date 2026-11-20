//! The raw record: what both a rePort sink and Portwright's source log for one USB PD message, before decode.

/// Largest raw message this crate records: header + 7 data objects (USB PD 3.2 Table 6.1), the same budget as
/// [`fusb302`'s `MAX_MESSAGE_LEN`](https://docs.rs/fusb302) and usbpd's `MAX_DATA_MESSAGE_SIZE`. Extended
/// messages (chunked, EPR Source_Capabilities) don't fit and are out of scope for now.
pub const MAX_PAYLOAD: usize = 30;

/// Longest [`Source`] label, inline.
pub const MAX_SOURCE_LEN: usize = 16;

/// Which way a message went, relative to the port that logged it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "std", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "std", serde(rename_all = "snake_case"))]
pub enum Direction {
    /// Received from the partner.
    Rx,
    /// Sent to the partner.
    Tx,
}

/// SOP* type of a message (USB PD 3.2 Table 5 / fusb302 Table 42's RX tokens).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "std", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "std", serde(rename_all = "snake_case"))]
pub enum Sop {
    /// SOP: the port partner.
    Sop,
    /// SOP': a cable plug.
    Sop1,
    /// SOP'': a second cable plug (active cables with one marker per end).
    Sop2,
    /// SOP' Debug.
    Sop1Debug,
    /// SOP'' Debug.
    Sop2Debug,
}

/// What became of a message, alongside its [`Direction`] (so `Tx` + `HardReset` reads "hard reset sent", `Rx` +
/// `HardReset` reads "hard reset received").
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "std", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "std", serde(rename_all = "snake_case"))]
pub enum Outcome {
    /// Rx: a good message, GoodCRC auto-acked. Tx: GoodCRC came back.
    Ok,
    /// Tx only: retried until giving up without a GoodCRC.
    RetryFail,
    /// Rx only: discarded (CRC mismatch, too long, noise).
    Discarded,
    /// A hard reset, sent or received.
    HardReset,
}

/// A short label naming which device logged a record (`"report"`, `"portwright"`), inline and `Copy`: no
/// allocation, so firmware can hold one too. Any label reads back: logs from before 20 Nov 2026 say `"donguru"`.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Source([u8; MAX_SOURCE_LEN]);

impl Source {
    /// Build a label from a string, keeping its first `MAX_SOURCE_LEN` bytes (never splitting a UTF-8
    /// character), so a caller's string can never make this panic.
    pub fn new(s: &str) -> Self {
        let mut end = s.len().min(MAX_SOURCE_LEN);
        while end > 0 && !s.is_char_boundary(end) {
            end -= 1;
        }
        let mut bytes = [0u8; MAX_SOURCE_LEN];
        bytes[..end].copy_from_slice(&s.as_bytes()[..end]);
        Self(bytes)
    }

    /// The label as a string (the bytes past the first `\0`, which `new` never writes into, are never read).
    pub fn as_str(&self) -> &str {
        let end = self.0.iter().position(|&b| b == 0).unwrap_or(MAX_SOURCE_LEN);
        core::str::from_utf8(&self.0[..end]).unwrap_or("")
    }
}

impl From<&str> for Source {
    fn from(s: &str) -> Self {
        Self::new(s)
    }
}

impl core::fmt::Debug for Source {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(self.as_str())
    }
}

impl core::fmt::Display for Source {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(self.as_str())
    }
}

/// A message's raw bytes (header + data objects, no CRC, no SOP tokens): inline up to [`MAX_PAYLOAD`], no
/// allocation.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct RawFrame {
    len: u8,
    bytes: [u8; MAX_PAYLOAD],
}

/// A buffer too long for [`RawFrame::new`] (longer than [`MAX_PAYLOAD`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TooLong;

impl RawFrame {
    /// Build a frame from a message's bytes. `Err(TooLong)` if `bytes` is longer than [`MAX_PAYLOAD`]; the
    /// caller's input never makes this panic.
    pub fn new(bytes: &[u8]) -> Result<Self, TooLong> {
        if bytes.len() > MAX_PAYLOAD {
            return Err(TooLong);
        }
        let mut buf = [0u8; MAX_PAYLOAD];
        buf[..bytes.len()].copy_from_slice(bytes);
        Ok(Self {
            len: bytes.len() as u8,
            bytes: buf,
        })
    }

    /// The message's bytes.
    pub fn as_slice(&self) -> &[u8] {
        &self.bytes[..self.len as usize]
    }
}

impl core::fmt::Debug for RawFrame {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_list().entries(self.as_slice()).finish()
    }
}

/// One USB PD message as logged by either side, before decode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "std", derive(serde::Serialize, serde::Deserialize))]
pub struct Record {
    /// Which device logged it.
    pub source: Source,
    /// Sent or received.
    pub direction: Direction,
    /// SOP* type.
    pub sop: Sop,
    /// Device time of the message in microseconds (the logger's own clock, e.g. an INT edge's device time), if
    /// the logger has one.
    #[cfg_attr(feature = "std", serde(default, skip_serializing_if = "Option::is_none"))]
    pub device_time_us: Option<u64>,
    /// Host time (UTC) the message was logged, as microseconds since the Unix epoch: a plain integer, so the
    /// `no_std` core stays free of a date crate and two logs still line up in [`crate::merge_logs`].
    pub host_time_us: u64,
    /// What became of the message.
    pub outcome: Outcome,
    /// Raw bytes (header + data objects, no CRC, no SOP tokens).
    pub raw: RawFrame,
}

#[cfg(feature = "std")]
mod serde_impls {
    use std::fmt::Write as _;
    use std::string::String;

    use serde::de::Error as _;

    use super::{MAX_PAYLOAD, RawFrame, Source};

    impl serde::Serialize for Source {
        fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
            serializer.serialize_str(self.as_str())
        }
    }

    impl<'de> serde::Deserialize<'de> for Source {
        fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
            let s = String::deserialize(deserializer)?;
            Ok(Source::new(&s))
        }
    }

    impl serde::Serialize for RawFrame {
        fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
            let mut hex = String::with_capacity(self.as_slice().len() * 2);
            for b in self.as_slice() {
                let _ = write!(hex, "{b:02x}");
            }
            serializer.serialize_str(&hex)
        }
    }

    impl<'de> serde::Deserialize<'de> for RawFrame {
        fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
            let s = String::deserialize(deserializer)?;
            if !s.len().is_multiple_of(2) {
                return Err(D::Error::custom("odd-length hex string"));
            }
            let n = s.len() / 2;
            if n > MAX_PAYLOAD {
                return Err(D::Error::custom(format!(
                    "{n} bytes is longer than MAX_PAYLOAD ({MAX_PAYLOAD})"
                )));
            }
            let mut bytes = [0u8; MAX_PAYLOAD];
            for i in 0..n {
                bytes[i] = u8::from_str_radix(&s[i * 2..i * 2 + 2], 16).map_err(D::Error::custom)?;
            }
            Ok(RawFrame { len: n as u8, bytes })
        }
    }
}
