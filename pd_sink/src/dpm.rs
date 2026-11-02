//! usbpd's device policy manager: the policy, the request delay and the contract state.

use tokio::sync::watch;
use usbpd::protocol_layer::message::data::request::PowerSource;
use usbpd::protocol_layer::message::data::source_capabilities::SourceCapabilities;
use usbpd::sink::device_policy_manager::{
    DevicePolicyManager, DrpDevicePolicyManager, EprDevicePolicyManager, Event as DpmEvent, SinkDpm,
};

use crate::contract::Contract;
use crate::policy::{Policy, choose};
use crate::sink::{Event, Shared};

pub(crate) struct Dpm<'a, C> {
    shared: &'a Shared<C>,
    policy: watch::Receiver<Policy>,
    /// The capabilities the last request was made of.
    caps: Option<SourceCapabilities>,
}

impl<'a, C> Dpm<'a, C> {
    pub(crate) fn new(shared: &'a Shared<C>, policy: watch::Receiver<Policy>) -> Self {
        Self {
            shared,
            policy,
            caps: None,
        }
    }

    fn choose(&mut self, caps: &SourceCapabilities) -> PowerSource {
        let policy = *self.policy.borrow_and_update();
        let choice = choose(&policy, caps);
        self.caps = Some(caps.clone());
        self.shared.emit(Event::Requested { policy, choice });
        choice.request
    }
}

impl<C> DevicePolicyManager for Dpm<'_, C> {
    async fn request(&mut self, caps: &SourceCapabilities) -> PowerSource {
        self.shared.emit(Event::SourceCapabilities(caps.clone()));
        let delay = self.shared.request_delay();
        if !delay.is_zero() {
            tokio::time::sleep(delay).await;
        }
        self.choose(caps)
    }

    async fn transition_power(&mut self, accepted: &PowerSource) {
        let contract = Contract::new(accepted, self.caps.as_ref(), self.shared.source_revision.get());
        self.shared.contract.send_replace(Some(contract));
        self.shared.emit(Event::Contract(contract));
    }

    async fn hard_reset(&mut self) {
        self.shared.contract.send_replace(None);
    }

    /// Cancel safe: `watch::Receiver::changed` is.
    async fn get_event(&mut self, caps: &SourceCapabilities) -> DpmEvent {
        if self.policy.changed().await.is_err() {
            // The sink holds the sender: this never happens, and if it did, there would be nothing to ask for.
            return core::future::pending().await;
        }
        DpmEvent::RequestPower(self.choose(caps))
    }
}

impl<C> EprDevicePolicyManager for Dpm<'_, C> {}
impl<C> DrpDevicePolicyManager for Dpm<'_, C> {}
impl<C> SinkDpm for Dpm<'_, C> {}
