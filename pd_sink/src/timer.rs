//! tokio time for usbpd's timers and for a PHY driver's delays.

use std::time::Duration;

/// usbpd's [`Timer`](usbpd::timers::Timer) on tokio time, so tests can run it on paused time.
#[derive(Debug, Clone, Copy, Default)]
pub struct TokioTimer;

impl usbpd::timers::Timer for TokioTimer {
    async fn after_millis(milliseconds: u64) {
        tokio::time::sleep(Duration::from_millis(milliseconds)).await
    }
}

/// An [`embedded_hal_async::delay::DelayNs`] on tokio time, for the PHY driver (its poll and settle times). tokio
/// sleeps in whole milliseconds, rounding up.
#[derive(Debug, Clone, Copy, Default)]
pub struct TokioDelay;

impl embedded_hal_async::delay::DelayNs for TokioDelay {
    async fn delay_ns(&mut self, ns: u32) {
        tokio::time::sleep(Duration::from_nanos(u64::from(ns))).await
    }
}
