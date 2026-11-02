//! `no_std` driver for the onsemi FUSB302 / FUSB302B USB Type-C port controller with USB PD BMC PHY, over any
//! [`embedded_hal_async::i2c::I2c`] bus, with an optional INT_N line ([`embedded_hal_async::digital::Wait`]).
//!
//! Built to keep I2C round trips down, for buses where each transaction is expensive (an I2C bridge over USB, a
//! shared bus on an MCU):
//!
//! - A received message costs **at most 2 transactions**: the status block 0x3C-0x42 and the first RX FIFO bytes in
//!   one, the rest of the message and its CRC in a second. A control message (Accept, PS_RDY, GoodCRC) and, at the
//!   default [`speculative_read_len`](Config::speculative_read_len), a Source_Capabilities with up to 2 PDOs fit the
//!   first. Bytes read past the end of a short message are kept for the next.
//! - A transmitted message costs **1 transaction** to put it on the wire: tokens, header, data, JAM_CRC, EOP, TXOFF
//!   and TXON in one FIFO write. The oscillator stays on. The status read that learns I_TXSENT also drains the
//!   GoodCRC from the RX FIFO.
//! - Clear-on-read interrupt registers are read once, in the status block, and their bits kept until acted on.
//! - Registers are written from shadow copies, never read-modify-write; small register updates (the GoodCRC
//!   revision when the partner's revision is learned) ride along at the end of the next read transaction.
//! - [`Stats`] counts transactions per received and transmitted message, so tests hold the driver to the budget.
//! - A board whose VBUS pin is not wired attaches and detaches from CC alone ([`VbusSense::None`]). That costs a poll,
//!   apart from the message path, which it leaves as it is.
//!
//! It implements [`usbpd_traits::Driver`] for the [`usbpd`](https://github.com/elagil/usbpd) policy engines, with
//! the chip's automatic GoodCRC and retries. The `sim` feature adds [`sim`], a register-level FUSB302 model that
//! implements the same I2C trait, for host tests of this driver and of code built on it.
//!
//! Register facts cite the FUSB302B datasheet (onsemi FUSB302B/D, Rev. 5, August 2021) by table or section; see
//! [`regs`].
//!
//! ```no_run
//! # async fn example<I: embedded_hal_async::i2c::I2c, D: embedded_hal_async::delay::DelayNs,
//! #     W: embedded_hal_async::digital::Wait>(i2c: I, delay: D, int_n: W) {
//! use fusb302::{Config, Fusb302, IntPin};
//! let mut fusb = Fusb302::new(i2c, delay, IntPin(int_n), Config::default());
//! fusb.init().await.ok();
//! let attach = fusb.wait_attached().await.ok();
//! let mut buf = [0u8; 30];
//! let n = fusb.receive(&mut buf).await.ok();
//! # }
//! ```
#![no_std]
#![warn(missing_docs)]

mod crc;
mod driver;
mod int;
pub mod regs;
#[cfg(feature = "sim")]
pub mod sim;

pub use crc::crc32;
pub use driver::{
    Attach, CcPin, Config, DataRole, Error, Fusb302, GoodCrcRevision, MAX_MESSAGE_LEN, PowerRole, RpLevel, RxError,
    SpecRevision, Stats, Status, TxError, VbusSense,
};
pub use int::{IntPin, InterruptLine, NoIntPin};
