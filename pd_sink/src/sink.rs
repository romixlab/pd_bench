//! The sink: usbpd's engine run across attach and detach, with its events and controls.

use std::cell::Cell;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;

use embassy_futures::select::{Either, select};
use pd_log::{Direction, Record};
use tokio::sync::{Notify, mpsc, watch};
use usbpd::protocol_layer::message::data::source_capabilities::SourceCapabilities;
use usbpd::sink::policy_engine::{Error as EngineError, Sink};

use crate::clock::Clock;
use crate::contract::{Contract, Revision};
use crate::dpm::Dpm;
use crate::driver::LoggedDriver;
use crate::phy::SinkPhy;
use crate::policy::{Choice, Policy};
use crate::timer::TokioTimer;

/// Settings of a [`PdSink`].
#[derive(Debug, Clone)]
pub struct SinkConfig {
    /// What to request.
    pub policy: Policy,
    /// Hold the Request back this long after a Source_Capabilities (0: answer at once). A source expects it
    /// within tSenderResponse (27-33 ms, USB PD 3.2 Table 6.68) of its GoodCRC.
    pub request_delay: Duration,
    /// The label of this sink's [`Record`]s (`"report"`), at most [`pd_log::MAX_SOURCE_LEN`] bytes.
    pub log_source: String,
    /// After a hard reset, wait up to this long for the source's first message before the engine starts its
    /// SinkWaitCapTimer (310-620 ms, Table 6.68). Without VBUS sense that message is the only sign of VBUS back at
    /// vSafe5V, and the source takes up to about 2.2 s for it: tPSHardReset 35 ms, tSafe0V 650 ms, tSrcRecover 1 s,
    /// tSrcTurnOn 275 ms, tFirstSourceCap 250 ms (USB PD 3.2 Tables 7.25, 6.68). Shorter, and the sink sends a
    /// hard reset of its own into the source's recovery.
    pub hard_reset_wait: Duration,
}

impl Default for SinkConfig {
    fn default() -> Self {
        Self {
            policy: Policy::default(),
            request_delay: Duration::ZERO,
            log_source: "sink".into(),
            hard_reset_wait: Duration::from_millis(2_500),
        }
    }
}

/// What the sink did, in order.
#[derive(Debug, Clone)]
pub enum Event {
    /// A source is attached; the engine waits for its capabilities.
    Attached,
    /// A message received or sent, or a hard reset, as logged. GoodCRCs are not logged: the chip sends and checks
    /// them itself.
    Message(Record),
    /// The source's capabilities, as the engine got them.
    SourceCapabilities(SourceCapabilities),
    /// The sink is about to send this request.
    Requested {
        /// The policy it came from.
        policy: Policy,
        /// The request, and whether the policy's PDO was missing.
        choice: Choice,
    },
    /// The source accepted the request and sent PS_RDY.
    Contract(Contract),
    /// Hard Reset signalling: the contract is gone, the source returns to vSafe5V and sends its capabilities again.
    HardReset {
        /// `Rx`: the source sent it; `Tx`: the sink did.
        direction: Direction,
    },
    /// A Soft_Reset was received or sent (and acknowledged); the contract stays.
    SoftReset {
        /// Who sent the Soft_Reset.
        direction: Direction,
    },
    /// The source went away; the engine starts over and waits for the next attach.
    Detached,
}

/// Why [`PdSink::run`] stopped.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Error {
    /// No answer after nHardResetCount hard resets (USB PD 3.2 §8.3.3.3.8).
    PartnerUnresponsive,
    /// The engine went to ErrorRecovery: the port must detach (USB Type-C 2.0 §4.5.2.2.2), which this PHY can't.
    ReconnectionRequired,
    /// Any other engine error, as usbpd formats it.
    Engine(String),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::PartnerUnresponsive => f.write_str("the source does not answer, even to hard resets"),
            Error::ReconnectionRequired => f.write_str("error recovery: the port must be detached"),
            Error::Engine(e) => write!(f, "policy engine error: {e}"),
        }
    }
}

impl std::error::Error for Error {}

/// What the engine's driver and policy manager share with the sink.
pub(crate) struct Shared<C> {
    pub(crate) clock: C,
    pub(crate) log_source: pd_log::Source,
    events: mpsc::UnboundedSender<Event>,
    pub(crate) detached: Notify,
    /// The revision in the source's last message header.
    pub(crate) source_revision: Cell<Revision>,
    pub(crate) contract: watch::Sender<Option<Contract>>,
    pub(crate) request_delay_us: Arc<AtomicU64>,
    pub(crate) hard_reset_wait: Duration,
}

impl<C> Shared<C> {
    pub(crate) fn emit(&self, event: Event) {
        // Nobody listening is fine.
        let _ = self.events.send(event);
    }

    pub(crate) fn request_delay(&self) -> Duration {
        Duration::from_micros(self.request_delay_us.load(Ordering::Relaxed))
    }
}

/// Changes a running [`PdSink`] and watches its contract; cheap to clone, usable from any task.
#[derive(Debug, Clone)]
pub struct SinkControl {
    policy: Arc<watch::Sender<Policy>>,
    contract: watch::Receiver<Option<Contract>>,
    request_delay_us: Arc<AtomicU64>,
}

impl SinkControl {
    /// Change the policy. With a contract in force the sink requests again at once; otherwise the policy applies to
    /// the next Source_Capabilities.
    pub fn set_policy(&self, policy: Policy) {
        self.policy.send_replace(policy);
    }

    /// The current policy.
    pub fn policy(&self) -> Policy {
        *self.policy.borrow()
    }

    /// Change the request delay (see [`SinkConfig::request_delay`]). It applies to answers to a
    /// Source_Capabilities, not to a request after [`set_policy`](Self::set_policy).
    pub fn set_request_delay(&self, delay: Duration) {
        self.request_delay_us
            .store(delay.as_micros().min(u128::from(u64::MAX)) as u64, Ordering::Relaxed);
    }

    /// The contract in force (`None` before the first, after a hard reset or a detach), as a `watch` channel.
    pub fn contract(&self) -> watch::Receiver<Option<Contract>> {
        self.contract.clone()
    }
}

/// A USB PD sink: usbpd's sink policy engine over a [`SinkPhy`], with policies, events and a log.
pub struct PdSink<P, C> {
    phy: P,
    shared: Shared<C>,
    policy: Arc<watch::Sender<Policy>>,
}

impl<P: SinkPhy, C: Clock> PdSink<P, C> {
    /// A sink over `phy` (initialised, e.g. [`fusb302::Fusb302::init`]), logging with `clock`'s times. The events
    /// come out of the receiver; drop it if they are not wanted, or they pile up.
    pub fn new(phy: P, clock: C, cfg: SinkConfig) -> (Self, mpsc::UnboundedReceiver<Event>) {
        let (events, rx) = mpsc::unbounded_channel();
        let (contract, _) = watch::channel(None);
        let sink = PdSink {
            phy,
            shared: Shared {
                clock,
                log_source: pd_log::Source::new(&cfg.log_source),
                events,
                detached: Notify::new(),
                source_revision: Cell::new(Revision::Rev3_x),
                contract,
                request_delay_us: Arc::new(AtomicU64::new(0)),
                hard_reset_wait: cfg.hard_reset_wait,
            },
            policy: Arc::new(watch::Sender::new(cfg.policy)),
        };
        sink.control().set_request_delay(cfg.request_delay);
        (sink, rx)
    }

    /// A handle to change the policy and the request delay, and to watch the contract, while [`run`](Self::run)
    /// runs.
    pub fn control(&self) -> SinkControl {
        SinkControl {
            policy: self.policy.clone(),
            contract: self.shared.contract.subscribe(),
            request_delay_us: self.shared.request_delay_us.clone(),
        }
    }

    /// The PHY, e.g. for [`fusb302::Fusb302::stats`] (while `run` is not running).
    pub fn phy(&self) -> &P {
        &self.phy
    }

    /// The PHY, mutably.
    pub fn phy_mut(&mut self) -> &mut P {
        &mut self.phy
    }

    /// Give back the PHY and the clock.
    pub fn into_parts(self) -> (P, C) {
        (self.phy, self.shared.clock)
    }

    /// Run the sink: wait for a source, negotiate, keep the contract, and after a detach start over. Returns only
    /// on an engine error. Safe to cancel: the PHY stays with the sink (a half-read message stays in a fusb302).
    pub async fn run(&mut self) -> Result<(), Error> {
        loop {
            let detached = {
                let driver = LoggedDriver::new(&mut self.phy, &self.shared);
                let dpm = Dpm::new(&self.shared, self.policy.subscribe());
                let mut engine = Sink::<_, TokioTimer, _>::new(driver, dpm);
                match select(engine.run(), self.shared.detached.notified()).await {
                    Either::First(Ok(_)) => Err(Error::Engine("role swap on a sink-only port".into())),
                    Either::First(Err(e)) => Err(engine_error(e)),
                    Either::Second(()) => Ok(()),
                }
            };
            self.shared.contract.send_replace(None);
            detached?;
            self.shared.emit(Event::Detached);
        }
    }
}

fn engine_error(e: EngineError) -> Error {
    match e {
        EngineError::PortPartnerUnresponsive => Error::PartnerUnresponsive,
        EngineError::ReconnectionRequired => Error::ReconnectionRequired,
        EngineError::Protocol(p) => Error::Engine(format!("{p:?}")),
    }
}
