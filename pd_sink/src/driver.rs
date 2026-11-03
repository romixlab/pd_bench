//! usbpd's `Driver` over a [`SinkPhy`]: logs every message and turns a detach into a restart of the engine.

use pd_log::{Direction, MAX_PAYLOAD, Outcome, RawFrame, Record, Sop};
use usbpd::protocol_layer::message::header::ControlMessageType;
use usbpd_traits::{Driver, DriverRxError, DriverTxError};

use crate::clock::Clock;
use crate::contract::Revision;
use crate::phy::{PhyRxError, PhyTxError, SinkPhy};
use crate::sink::{Event, Shared};

/// One engine's driver, from an attach to the detach.
pub(crate) struct LoggedDriver<'a, P, C> {
    phy: &'a mut P,
    shared: &'a Shared<C>,
    /// `wait_for_vbus` came back once: the next one follows a hard reset.
    attached: bool,
    /// The source's first message after a hard reset, read while waiting for it, for the next `receive`.
    held: Option<Result<([u8; MAX_PAYLOAD], usize), DriverRxError>>,
}

impl<'a, P: SinkPhy, C: Clock> LoggedDriver<'a, P, C> {
    pub(crate) fn new(phy: &'a mut P, shared: &'a Shared<C>) -> Self {
        Self {
            phy,
            shared,
            attached: false,
            held: None,
        }
    }

    /// Receive from the PHY, log, and tell the sink what it means.
    async fn receive_logged(&mut self, buffer: &mut [u8]) -> Result<usize, DriverRxError> {
        match self.phy.receive(buffer).await {
            Ok(n) => {
                let bytes = &buffer[..n.min(buffer.len())];
                self.log(Direction::Rx, Outcome::Ok, bytes);
                if let [lo, ..] = bytes
                    && let Some(rev) = Revision::from_bits(lo >> 6)
                {
                    self.shared.source_revision.set(rev);
                }
                if control_type(bytes) == Some(ControlMessageType::SoftReset) {
                    self.shared.emit(Event::SoftReset {
                        direction: Direction::Rx,
                    });
                }
                Ok(n)
            }
            Err(PhyRxError::HardReset) => {
                self.log(Direction::Rx, Outcome::HardReset, &[]);
                self.shared.emit(Event::HardReset {
                    direction: Direction::Rx,
                });
                Err(DriverRxError::HardReset)
            }
            Err(PhyRxError::Discarded) => Err(DriverRxError::Discarded),
            Err(PhyRxError::Detached) => {
                // The engine can't be told; the sink drops it on this notice and starts a new one.
                self.shared.detached.notify_one();
                core::future::pending().await
            }
        }
    }

    fn log(&self, direction: Direction, outcome: Outcome, bytes: &[u8]) {
        self.log_at(direction, outcome, bytes, None);
    }

    /// [`log`](Self::log) with the host time taken earlier, or now without one.
    fn log_at(&self, direction: Direction, outcome: Outcome, bytes: &[u8], host_time_us: Option<u64>) {
        let s = self.shared;
        let record = Record {
            source: s.log_source,
            direction,
            sop: Sop::Sop,
            device_time_us: s.clock.device_time_us(),
            host_time_us: host_time_us.unwrap_or_else(|| s.clock.host_time_us()),
            outcome,
            // A PHY hands over at most MAX_PAYLOAD bytes; anything longer is cut there.
            raw: RawFrame::new(&bytes[..bytes.len().min(MAX_PAYLOAD)]).expect("cut to MAX_PAYLOAD"),
        };
        s.emit(Event::Message(record));
    }
}

/// A control message's type, from its header (USB PD 3.2 Table 6.1: no data objects, not extended).
fn control_type(bytes: &[u8]) -> Option<ControlMessageType> {
    let h = u16::from_le_bytes([*bytes.first()?, *bytes.get(1)?]);
    let control = h & 0x8000 == 0 && (h >> 12) & 0b111 == 0;
    control.then(|| ControlMessageType::from((h & 0x1f) as u8))
}

impl<P: SinkPhy, C: Clock> Driver for LoggedDriver<'_, P, C> {
    const HAS_AUTO_GOOD_CRC: bool = true;
    const HAS_AUTO_RETRY: bool = true;

    /// The first time: the attach. After a hard reset (the engine's PE_SNK_Transition_to_default, USB PD 3.2
    /// §8.3.3.3.9): wait until VBUS is back at vSafe5V before the engine starts SinkWaitCapTimer. A PHY that sees
    /// VBUS detaches and attaches again on its own; one that doesn't (the ZY12PDN) takes the source's first message,
    /// its Source_Capabilities, as the sign, up to [`SinkConfig::hard_reset_wait`](crate::SinkConfig).
    async fn wait_for_vbus(&mut self) {
        self.phy.wait_attached().await;
        if !core::mem::replace(&mut self.attached, true) {
            self.shared.emit(Event::Attached);
            return;
        }
        let mut buf = [0u8; MAX_PAYLOAD];
        let wait = self.shared.hard_reset_wait;
        if let Ok(r) = tokio::time::timeout(wait, self.receive_logged(&mut buf)).await {
            self.held = Some(r.map(|n| (buf, n)));
        }
    }

    async fn receive(&mut self, buffer: &mut [u8]) -> Result<usize, DriverRxError> {
        match self.held.take() {
            Some(Ok((buf, n))) => {
                let n = n.min(buffer.len());
                buffer[..n].copy_from_slice(&buf[..n]);
                Ok(n)
            }
            Some(Err(e)) => Err(e),
            None => self.receive_logged(buffer).await,
        }
    }

    async fn transmit(&mut self, data: &[u8]) -> Result<(), DriverTxError> {
        // The host time of a sent message is when it went to the chip, not when the GoodCRC was read back (SINK-4).
        let clock = &self.shared.clock;
        let mut written = None;
        let result = self.phy.transmit(data, || written = Some(clock.host_time_us())).await;
        // Anything but a GoodCRC is RetryFail: pd_log has no outcome for "not sent".
        let outcome = if result.is_ok() {
            Outcome::Ok
        } else {
            Outcome::RetryFail
        };
        self.log_at(Direction::Tx, outcome, data, written);
        match result {
            Ok(()) => {
                if control_type(data) == Some(ControlMessageType::SoftReset) {
                    self.shared.emit(Event::SoftReset {
                        direction: Direction::Tx,
                    });
                }
                Ok(())
            }
            Err(PhyTxError::HardReset) => {
                self.log(Direction::Rx, Outcome::HardReset, &[]);
                self.shared.emit(Event::HardReset {
                    direction: Direction::Rx,
                });
                Err(DriverTxError::HardReset)
            }
            Err(_) => Err(DriverTxError::Discarded),
        }
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), DriverTxError> {
        match self.phy.transmit_hard_reset().await {
            Ok(()) => {
                self.log(Direction::Tx, Outcome::HardReset, &[]);
                self.shared.emit(Event::HardReset {
                    direction: Direction::Tx,
                });
                Ok(())
            }
            Err(PhyTxError::HardReset) => {
                self.log(Direction::Rx, Outcome::HardReset, &[]);
                self.shared.emit(Event::HardReset {
                    direction: Direction::Rx,
                });
                Err(DriverTxError::HardReset)
            }
            // usbpd tries again at once.
            Err(_) => Err(DriverTxError::Discarded),
        }
    }
}
