//! Decode a [`Record`]'s raw bytes with usbpd's parser.

use std::collections::HashMap;
use std::string::String;

use usbpd::protocol_layer::message::data::Data;
use usbpd::protocol_layer::message::data::source_capabilities::SourceCapabilities;
use usbpd::protocol_layer::message::header::{Header, MessageType};
use usbpd::protocol_layer::message::{Message, Payload};

use crate::Record;

/// Decodes raw PD bytes into [`Message`]s, remembering each source's last `Source_Capabilities` so that a
/// `Request`'s PDO kind (fixed, battery, PPS, ...) resolves instead of coming back `Unknown`
/// ([`Data::parse_message`] needs that context; it's lost once the bytes are just a `Request`'s 4 bytes).
#[derive(Debug, Default)]
pub struct Decoder {
    last_caps: HashMap<String, SourceCapabilities>,
}

impl Decoder {
    /// A decoder with no capabilities remembered yet.
    pub fn new() -> Self {
        Self::default()
    }

    /// Decode a record's raw bytes. `None` if they don't parse (too short, an unsupported or chunked extended
    /// message, a reserved specification revision).
    pub fn decode(&mut self, record: &Record) -> Option<Message> {
        let bytes = record.raw.as_slice();
        if bytes.len() < 2 {
            return None;
        }
        let header = Header::from_bytes(&bytes[..2]).ok()?;
        let message = Message::new(header);
        let payload = &bytes[2..];

        let message = match header.message_type() {
            MessageType::Control(_) => message,
            MessageType::Extended(_) => Message::from_bytes(bytes).ok()?,
            MessageType::Data(message_type) => {
                let caps = self.last_caps.get(record.source.as_str());
                Data::parse_message(message, message_type, payload, &caps).ok()?
            }
        };

        if let Some(Payload::Data(Data::SourceCapabilities(caps))) = &message.payload {
            self.last_caps.insert(record.source.as_str().to_string(), caps.clone());
        }

        Some(message)
    }
}

/// One line of a `pd_log` JSON lines file: a [`Record`] plus its decode. Raw bytes stay the ground truth: a
/// log written by an older decoder re-decodes when read with [`crate::read_lines`] followed by
/// [`Decoder::decode`], since `message` only caches the result.
#[derive(Debug, Clone)]
#[cfg_attr(feature = "std", derive(serde::Serialize, serde::Deserialize))]
pub struct Line {
    /// The raw record.
    #[cfg_attr(feature = "std", serde(flatten))]
    pub record: Record,
    /// Its decode, or `None` if the raw bytes didn't parse.
    #[cfg_attr(feature = "std", serde(default, skip_serializing_if = "Option::is_none"))]
    pub message: Option<Message>,
}

impl Line {
    /// Decode `record` with `decoder`, producing a line ready for [`crate::write_line`].
    pub fn decode(record: Record, decoder: &mut Decoder) -> Self {
        let message = decoder.decode(&record);
        Self { record, message }
    }
}
