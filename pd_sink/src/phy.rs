//! The PHY under the sink: usbpd's `Driver` plus a detach.

use std::future::Future;
use std::time::Duration;

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::I2c;
use fusb302::{Fusb302, InterruptLine, RxError, TxError};

/// Why [`SinkPhy::receive`] returned no message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhyRxError {
    /// Nothing usable came (a bad CRC, a message too long, a bus error). The engine asks again.
    Discarded,
    /// Hard Reset signalling came in.
    HardReset,
    /// The source went away. The sink restarts its engine and waits for the next attach.
    Detached,
}

/// Why [`SinkPhy::transmit`] or [`SinkPhy::transmit_hard_reset`] did not get through.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhyTxError {
    /// The partner sent no GoodCRC after all retries.
    NoGoodCrc,
    /// Hard Reset signalling came in instead.
    HardReset,
    /// Not sent, or no outcome (a busy line, a timeout, a bus error).
    Failed,
}

/// A sink PHY: what usbpd's `Driver` does, and a `receive` that also says when the source went away. The chip
/// sends and checks GoodCRC and does its own retries (a PHY that doesn't is not supported).
pub trait SinkPhy {
    /// Wait until a source is attached, and get ready to talk to it.
    fn wait_attached(&mut self) -> impl Future<Output = ()>;

    /// Receive one SOP message (header + data objects) into `buf` and return its length. Must be safe to cancel
    /// while it waits: usbpd drops it when a timer runs out.
    fn receive(&mut self, buf: &mut [u8]) -> impl Future<Output = Result<usize, PhyRxError>>;

    /// Send one SOP message and wait for its GoodCRC. Call `written` once the message is handed to the chip (the
    /// TX FIFO written), before the wait: the log's time of the message.
    fn transmit(&mut self, data: &[u8], written: impl FnOnce()) -> impl Future<Output = Result<(), PhyTxError>>;

    /// Send Hard Reset signalling.
    fn transmit_hard_reset(&mut self) -> impl Future<Output = Result<(), PhyTxError>>;
}

impl<I2C: I2c, D: DelayNs, P: InterruptLine> SinkPhy for Fusb302<I2C, D, P> {
    async fn wait_attached(&mut self) {
        Fusb302::wait_for_vbus(self).await
    }

    async fn receive(&mut self, buf: &mut [u8]) -> Result<usize, PhyRxError> {
        match Fusb302::receive(self, buf).await {
            Ok(n) => Ok(n),
            Err(RxError::HardReset) => Err(PhyRxError::HardReset),
            Err(RxError::Detached) => Err(PhyRxError::Detached),
            Err(RxError::TooLong) => Err(PhyRxError::Discarded),
            // The engine asks again at once: back off a poll interval, as fusb302's own Driver impl does.
            Err(RxError::I2c(_)) => {
                let us = self.config().poll_interval_us;
                tokio::time::sleep(Duration::from_micros(u64::from(us))).await;
                Err(PhyRxError::Discarded)
            }
        }
    }

    async fn transmit(&mut self, data: &[u8], written: impl FnOnce()) -> Result<(), PhyTxError> {
        Fusb302::transmit_with(self, data, written).await.map_err(tx_error)
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), PhyTxError> {
        Fusb302::transmit_hard_reset(self).await.map_err(tx_error)
    }
}

fn tx_error<E>(e: TxError<E>) -> PhyTxError {
    match e {
        TxError::NoGoodCrc => PhyTxError::NoGoodCrc,
        TxError::HardReset => PhyTxError::HardReset,
        TxError::I2c(_) | TxError::Collision | TxError::Timeout | TxError::InvalidLength => PhyTxError::Failed,
    }
}
