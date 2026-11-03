//! Where a log record's times come from.

use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};

/// Times for a [`pd_log::Record`]: asked right after a message was received; for a sent one the host time when
/// its TX FIFO write returned, the device time after its outcome came.
pub trait Clock {
    /// Host time (UTC) in microseconds since the Unix epoch.
    fn host_time_us(&self) -> u64;

    /// Device time of the message in microseconds, if the caller has one: on an I2C bridge, the time of the last
    /// INT_N edge (I_CRC_CHK for a received message, I_TXSENT for a sent one). `None` by default.
    fn device_time_us(&self) -> Option<u64> {
        None
    }
}

/// The system clock for host time, no device time.
#[derive(Debug, Clone, Copy, Default)]
pub struct SystemClock;

impl Clock for SystemClock {
    fn host_time_us(&self) -> u64 {
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_micros() as u64)
            .unwrap_or(0)
    }
}

impl<C: Clock + ?Sized> Clock for Arc<C> {
    fn host_time_us(&self) -> u64 {
        (**self).host_time_us()
    }

    fn device_time_us(&self) -> Option<u64> {
        (**self).device_time_us()
    }
}

impl<C: Clock + ?Sized> Clock for &C {
    fn host_time_us(&self) -> u64 {
        (**self).host_time_us()
    }

    fn device_time_us(&self) -> Option<u64> {
        (**self).device_time_us()
    }
}
