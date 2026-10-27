//! The FUSB302's INT_N output: open drain, active low, low while any unmasked interrupt bit is set (Table 3 pin
//! description; Table 22 INT_MASK). The driver reads every clear-on-read register in one status read, so INT_N is
//! high again afterwards unless something new happened.

use core::future::Future;

/// How the driver learns that the chip wants attention.
pub trait InterruptLine {
    /// `true` for a real INT_N line, `false` when the driver has to poll.
    const PRESENT: bool;

    /// Resolve once INT_N is low, at once if it already is. `false` when the line could not be read: the driver then
    /// falls back to one poll interval.
    fn wait_low(&mut self) -> impl Future<Output = bool>;
}

/// No INT_N wire: the driver polls the status block every [`Config::poll_interval_us`](crate::Config).
#[derive(Debug, Default, Clone, Copy)]
pub struct NoIntPin;

impl InterruptLine for NoIntPin {
    const PRESENT: bool = false;

    async fn wait_low(&mut self) -> bool {
        false
    }
}

/// INT_N on a pin with [`embedded_hal_async::digital::Wait`] (an MCU EXTI, a rePort `ww_gpio` event, the simulator).
#[derive(Debug)]
pub struct IntPin<P>(pub P);

impl<P: embedded_hal_async::digital::Wait> InterruptLine for IntPin<P> {
    const PRESENT: bool = true;

    async fn wait_low(&mut self) -> bool {
        self.0.wait_for_low().await.is_ok()
    }
}
