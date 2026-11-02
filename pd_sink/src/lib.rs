//! A USB PD sink for a PC-driven bench: [usbpd](https://github.com/elagil/usbpd)'s sink policy engine on tokio,
//! over a PHY such as the [`fusb302`] driver.
//!
//! - [`PdSink`] runs the policy engine across attach, detach and hard resets, and restarts it after a detach
//!   (usbpd's `Driver` trait has no word for one; [`SinkPhy::receive`] has).
//! - [`Policy`] picks what to request from a `Source_Capabilities`: the most power, a fixed voltage, or a PPS
//!   voltage and current (usbpd repeats a PPS request every 5 s as keep-alive, tPPSRequest at most 10 s). It can be
//!   changed while the sink runs ([`SinkControl::set_policy`]), and the sink then requests again.
//! - Every message received and sent goes into a [`pd_log::Record`] with host time and, where the caller's
//!   [`Clock`] has one, the device time (an INT edge's time from the I2C bridge).
//! - [`Event`]s say what happened: attach, messages, capabilities, requests, contract, hard and soft reset, detach.
//!   The current [`Contract`] is also in a `watch` channel ([`SinkControl::contract`]).
//! - A request delay ([`SinkControl::set_request_delay`]): hold the `Request` back after a `Source_Capabilities`,
//!   to test a source against a late Request (past tSenderResponse, USB PD 3.2 §6.6.2).
//!
//! ```no_run
//! # async fn example<I: embedded_hal_async::i2c::I2c, W: embedded_hal_async::digital::Wait>(i2c: I, int_n: W) {
//! use fusb302::{Config, Fusb302, IntPin, VbusSense};
//! use pd_sink::{PdSink, Policy, SinkConfig, SystemClock, TokioDelay};
//!
//! let cfg = Config { vbus_sense: VbusSense::None, ..Config::default() };
//! let mut fusb = Fusb302::new(i2c, TokioDelay, IntPin(int_n), cfg);
//! fusb.init().await.ok();
//! let sink_cfg = SinkConfig { policy: Policy::Fixed { voltage_mv: 9_000, current_ma: None }, ..SinkConfig::default() };
//! let (mut sink, mut events) = PdSink::new(fusb, SystemClock, sink_cfg);
//! tokio::join!(sink.run(), async {
//!     while let Some(event) = events.recv().await {
//!         println!("{event:?}");
//!     }
//! });
//! # }
//! ```
#![warn(missing_docs)]

mod clock;
mod contract;
mod dpm;
mod driver;
mod phy;
mod policy;
mod sink;
mod timer;

pub use clock::{Clock, SystemClock};
pub use contract::{Contract, ContractKind, Revision};
pub use phy::{PhyRxError, PhyTxError, SinkPhy};
pub use policy::{Choice, Policy, choose};
pub use sink::{Error, Event, PdSink, SinkConfig, SinkControl};
pub use timer::{TokioDelay, TokioTimer};

/// usbpd's types that appear in this crate's API (capabilities, requests), for callers that look into them.
pub use usbpd;
