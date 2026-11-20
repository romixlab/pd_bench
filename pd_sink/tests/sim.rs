//! The sink against fusb302's simulated chip, with the test playing the source. tokio's paused time: every timer
//! (usbpd's, the driver's polls, the source's) runs on the test clock, so the outcomes depend on nothing real.

use std::time::Duration;

use fusb302::sim::{Sim, SimI2c, SimIntPin, WireMessage};
use fusb302::{CcPin, Config, Fusb302, IntPin, RpLevel, VbusSense};
use pd_log::{Decoder, Direction, Outcome, Record};
use pd_sink::usbpd::protocol_layer::message::Payload;
use pd_sink::usbpd::protocol_layer::message::data::Data;
use pd_sink::usbpd::protocol_layer::message::data::request::PowerSource;
use pd_sink::usbpd::protocol_layer::message::header::{ControlMessageType, DataMessageType, MessageType};
use pd_sink::{Clock, Contract, ContractKind, Event, PdSink, Policy, Revision, SinkConfig, TokioDelay};
use tokio::sync::mpsc::UnboundedReceiver;
use tokio::time::{Instant, sleep, timeout};

type Phy<'a> = Fusb302<SimI2c<'a>, TokioDelay, IntPin<SimIntPin<'a>>>;

const MS: Duration = Duration::from_millis(1);

/// Host time on tokio's (paused) clock, device time made up from it: deterministic.
struct TestClock(Instant);

impl Clock for TestClock {
    fn host_time_us(&self) -> u64 {
        self.0.elapsed().as_micros() as u64
    }

    fn device_time_us(&self) -> Option<u64> {
        Some(self.0.elapsed().as_micros() as u64 + 1_000_000)
    }
}

const SOURCE_CAPS: u8 = 0x01;
const REQUEST: u8 = 0x02;
const ACCEPT: u8 = 0x03;
const PS_RDY: u8 = 0x06;
const SOFT_RESET: u8 = 0x0d;

fn fixed_pdo(mv: u32, ma: u32) -> u32 {
    ((mv / 50) << 10) | (ma / 10)
}

fn pps_pdo(min_mv: u32, max_mv: u32, ma: u32) -> u32 {
    (0b11 << 30) | ((max_mv / 100) << 17) | ((min_mv / 100) << 8) | (ma / 50)
}

/// The test's source: builds its messages (USB PD 3.2 Table 6.1: Source, DFP, Revision 3.x) and reads what the
/// sink sent.
struct Source<'a> {
    sim: &'a Sim,
    id: u8,
}

impl<'a> Source<'a> {
    fn new(sim: &'a Sim) -> Self {
        Self { sim, id: 0 }
    }

    fn send(&mut self, msg_type: u8, objects: &[u32]) {
        let h: u16 = u16::from(msg_type)
            | (1 << 5)
            | (0b10 << 6)
            | (1 << 8)
            | (u16::from(self.id) << 9)
            | ((objects.len() as u16) << 12);
        let mut bytes = h.to_le_bytes().to_vec();
        for o in objects {
            bytes.extend_from_slice(&o.to_le_bytes());
        }
        self.sim.partner_sends(&bytes);
        self.id = (self.id + 1) % 8;
    }

    /// After a hard reset or a soft reset both MessageIDCounters start over (§6.8.1, §6.8.3).
    fn reset_ids(&mut self) {
        self.id = 0;
    }

    /// The next message the sink sent, within `ms`.
    async fn sent(&self, ms: u64) -> WireMessage {
        timeout(Duration::from_millis(ms), async {
            loop {
                if let Some(m) = self.sim.take_sent() {
                    return m;
                }
                sleep(MS).await;
            }
        })
        .await
        .expect("the sink sent nothing in time")
    }
}

fn msg_type(m: &WireMessage) -> u8 {
    (m.header() & 0x1f) as u8
}

fn rdo(m: &WireMessage) -> u32 {
    assert_eq!(msg_type(m), REQUEST, "not a Request: {m:?}");
    u32::from_le_bytes(m.bytes()[2..6].try_into().unwrap())
}

/// Collects every event while the test waits for one it wants.
struct Events {
    rx: UnboundedReceiver<Event>,
    seen: Vec<Event>,
}

impl Events {
    async fn until<T>(&mut self, ms: u64, mut want: impl FnMut(&Event) -> Option<T>) -> T {
        timeout(Duration::from_millis(ms), async {
            loop {
                let e = self.rx.recv().await.expect("sink gone");
                let hit = want(&e);
                self.seen.push(e);
                if let Some(t) = hit {
                    return t;
                }
            }
        })
        .await
        .expect("event did not come in time")
    }

    /// The attach (tCCDebounce from CC alone).
    async fn attached(&mut self) {
        self.until(300, |e| matches!(e, Event::Attached).then_some(())).await
    }

    async fn contract(&mut self, ms: u64) -> Contract {
        self.until(ms, |e| match e {
            Event::Contract(c) => Some(*c),
            _ => None,
        })
        .await
    }

    fn records(&mut self) -> Vec<Record> {
        while let Ok(e) = self.rx.try_recv() {
            self.seen.push(e);
        }
        self.seen
            .iter()
            .filter_map(|e| match e {
                Event::Message(r) => Some(*r),
                _ => None,
            })
            .collect()
    }
}

/// A ZY12PDN-like board: VBUS pin not wired, attach from CC.
fn board(sim: &Sim) -> Phy<'_> {
    sim.set_vbus_wired(false);
    let cfg = Config {
        vbus_sense: VbusSense::None,
        ..Config::default()
    };
    Fusb302::new(sim.i2c(), TokioDelay, IntPin(sim.int_pin()), cfg)
}

async fn sink<'a>(sim: &'a Sim, policy: Policy) -> (PdSink<Phy<'a>, TestClock>, Events) {
    let mut phy = board(sim);
    phy.init().await.unwrap();
    let cfg = SinkConfig {
        policy,
        log_source: "report".into(),
        ..SinkConfig::default()
    };
    let (sink, rx) = PdSink::new(phy, TestClock(Instant::now()), cfg);
    (sink, Events { rx, seen: Vec::new() })
}

/// Run the sink until `script` (the source) is done; the sink must not stop first.
async fn with_sink<P: pd_sink::SinkPhy, C: Clock, T>(sink: &mut PdSink<P, C>, script: impl Future<Output = T>) -> T {
    tokio::select! {
        r = sink.run() => panic!("the sink stopped: {r:?}"),
        t = script => t,
    }
}

/// Source_Capabilities, Request, Accept, PS_RDY: the source's half. Returns the Request's RDO.
async fn negotiate(src: &mut Source<'_>, pdos: &[u32]) -> u32 {
    src.send(SOURCE_CAPS, pdos);
    let req = src.sent(30).await;
    src.send(ACCEPT, &[]);
    sleep(30 * MS).await;
    src.send(PS_RDY, &[]);
    rdo(&req)
}

fn decoded(records: &[Record]) -> Vec<(Direction, Outcome, Option<MessageType>)> {
    let mut d = Decoder::new();
    records
        .iter()
        .map(|r| (r.direction, r.outcome, d.decode(r).map(|m| m.header.message_type())))
        .collect()
}

fn data(t: DataMessageType) -> Option<MessageType> {
    Some(MessageType::Data(t))
}

fn control(t: ControlMessageType) -> Option<MessageType> {
    Some(MessageType::Control(t))
}

#[tokio::test(start_paused = true)]
async fn fixed_5v_without_vbus_sense() {
    let sim = Sim::new();
    let (mut sink, mut events) = sink(&sim, Policy::default()).await;
    let contract = sink.control().contract();
    sim.attach_source(CcPin::Cc2, RpLevel::Current3A0);
    let mut src = Source::new(&sim);
    let (rdo, c) = with_sink(&mut sink, async {
        events.attached().await;
        let rdo = negotiate(&mut src, &[fixed_pdo(5_000, 3_000), fixed_pdo(9_000, 2_000)]).await;
        (rdo, events.contract(50).await)
    })
    .await;

    // Object position 1, 3 A (Table 6.21).
    assert_eq!((rdo >> 28, (rdo >> 10) & 0x3ff), (1, 300));
    assert_eq!(
        c,
        Contract {
            object_position: 1,
            kind: ContractKind::Fixed,
            voltage_mv: 5_000,
            current_ma: 3_000,
            revision: Revision::Rev3_x,
            rdo,
        }
    );
    assert_eq!(*contract.borrow(), Some(c));

    // Every message is in the log, in order, with both times.
    let records = events.records();
    assert_eq!(
        decoded(&records),
        [
            (Direction::Rx, Outcome::Ok, data(DataMessageType::SourceCapabilities)),
            (Direction::Tx, Outcome::Ok, data(DataMessageType::Request)),
            (Direction::Rx, Outcome::Ok, control(ControlMessageType::Accept)),
            (Direction::Rx, Outcome::Ok, control(ControlMessageType::PsRdy)),
        ]
    );
    assert!(
        records
            .iter()
            .all(|r| r.source.as_str() == "report" && r.device_time_us.is_some())
    );
    assert!(records.windows(2).all(|w| w[0].host_time_us <= w[1].host_time_us));

    // The I2C budget (FUSB-13): a 2-PDO Source_Capabilities in 1 transaction, the Request in 1.
    let s = sink.phy().stats();
    assert_eq!((s.rx_messages, s.max_rx_transactions, s.rx_second_reads), (3, 1, 0));
    assert_eq!((s.tx_messages, s.max_tx_transactions), (1, 1));
}

#[tokio::test(start_paused = true)]
async fn highest_power_and_a_fixed_voltage() {
    for (policy, position, mv) in [
        (Policy::HighestPower, 3, 15_000),
        (
            Policy::Fixed {
                voltage_mv: 9_000,
                current_ma: Some(1_000),
            },
            2,
            9_000,
        ),
    ] {
        let sim = Sim::new();
        let (mut sink, mut events) = sink(&sim, policy).await;
        sim.attach_source(CcPin::Cc1, RpLevel::Current3A0);
        let mut src = Source::new(&sim);
        let pdos = [
            fixed_pdo(5_000, 3_000),
            fixed_pdo(9_000, 3_000),
            fixed_pdo(15_000, 3_000),
        ];
        let c = with_sink(&mut sink, async {
            events.attached().await;
            negotiate(&mut src, &pdos).await;
            events.contract(50).await
        })
        .await;
        assert_eq!((c.object_position, c.voltage_mv), (position, mv), "{policy:?}");
    }
}

#[tokio::test(start_paused = true)]
async fn pps_with_its_keep_alive() {
    let sim = Sim::new();
    let policy = Policy::Pps {
        voltage_mv: 9_000,
        current_ma: Some(2_000),
    };
    let (mut sink, mut events) = sink(&sim, policy).await;
    sim.attach_source(CcPin::Cc1, RpLevel::Current3A0);
    let mut src = Source::new(&sim);
    let pdos = [fixed_pdo(5_000, 3_000), pps_pdo(3_300, 11_000, 3_000)];
    let (first, c, gap, second) = with_sink(&mut sink, async {
        events.attached().await;
        let first = negotiate(&mut src, &pdos).await;
        let c = events.contract(50).await;
        let t0 = Instant::now();
        // The keep-alive: the same request again, before tPPSRequest (10 s) is out.
        let again = src.sent(10_000).await;
        let gap = t0.elapsed();
        src.send(ACCEPT, &[]);
        src.send(PS_RDY, &[]);
        events.contract(50).await;
        (first, c, gap, rdo(&again))
    })
    .await;
    // Object position 2, 9 V in 20 mV, 2 A in 50 mA (Table 6.25).
    assert_eq!((first >> 28, (first >> 9) & 0xfff, first & 0x7f), (2, 450, 40));
    assert_eq!((c.kind, c.voltage_mv, c.current_ma), (ContractKind::Pps, 9_000, 2_000));
    assert_eq!(second, first);
    assert!(
        gap >= Duration::from_secs(4) && gap < Duration::from_secs(10),
        "{gap:?}"
    );
}

#[tokio::test(start_paused = true)]
async fn a_hard_reset_from_the_source_ends_the_contract_and_it_comes_back() {
    let sim = Sim::new();
    let (mut sink, mut events) = sink(&sim, Policy::default()).await;
    let contract = sink.control().contract();
    sim.attach_source(CcPin::Cc1, RpLevel::Current3A0);
    let mut src = Source::new(&sim);
    let pdos = [fixed_pdo(5_000, 3_000)];
    with_sink(&mut sink, async {
        events.attached().await;
        negotiate(&mut src, &pdos).await;
        events.contract(50).await;
        sim.partner_hard_reset();
        events
            .until(50, |e| {
                matches!(
                    e,
                    Event::HardReset {
                        direction: Direction::Rx
                    }
                )
                .then_some(())
            })
            .await;
        // tSafe0V, tSrcRecover, tSrcTurnOn, tFirstSourceCap: a slow source starts over after 2 s (VBUS is not
        // wired, so no detach either), and the sink waits for it instead of resetting it again.
        sleep(Duration::from_millis(2_000)).await;
        assert_eq!(*contract.borrow(), None);
        src.reset_ids();
        negotiate(&mut src, &pdos).await;
        events.contract(50).await;
    })
    .await;
    assert!(contract.borrow().is_some());
    let log = decoded(&events.records());
    assert_eq!(log.iter().filter(|r| r.1 == Outcome::HardReset).count(), 1);
    assert_eq!(
        log.iter().filter(|r| r.2 == control(ControlMessageType::PsRdy)).count(),
        2
    );
    assert!(!events.seen.iter().any(|e| matches!(e, Event::Detached)));
}

#[tokio::test(start_paused = true)]
async fn no_capabilities_make_the_sink_send_a_hard_reset() {
    let sim = Sim::new();
    let (mut sink, mut events) = sink(&sim, Policy::default()).await;
    sim.attach_source(CcPin::Cc1, RpLevel::Current3A0);
    let mut src = Source::new(&sim);
    let pdos = [fixed_pdo(5_000, 3_000)];
    let waited = with_sink(&mut sink, async {
        events.attached().await;
        let t0 = Instant::now();
        // SinkWaitCapTimer (tTypeCSinkWaitCap 310-620 ms, Table 6.68) runs out.
        events
            .until(1_000, |e| {
                matches!(
                    e,
                    Event::HardReset {
                        direction: Direction::Tx
                    }
                )
                .then_some(())
            })
            .await;
        let waited = t0.elapsed();
        src.reset_ids();
        negotiate(&mut src, &pdos).await;
        events.contract(50).await;
        waited
    })
    .await;
    assert!(
        waited >= Duration::from_millis(310) && waited <= Duration::from_millis(620),
        "{waited:?}"
    );
    let log = decoded(&events.records());
    assert_eq!(log[0], (Direction::Tx, Outcome::HardReset, None));
}

#[tokio::test(start_paused = true)]
async fn a_soft_reset_keeps_the_contract() {
    let sim = Sim::new();
    let (mut sink, mut events) = sink(&sim, Policy::default()).await;
    let contract = sink.control().contract();
    sim.attach_source(CcPin::Cc1, RpLevel::Current3A0);
    let mut src = Source::new(&sim);
    with_sink(&mut sink, async {
        events.attached().await;
        negotiate(&mut src, &[fixed_pdo(5_000, 3_000)]).await;
        events.contract(50).await;
        src.reset_ids();
        src.send(SOFT_RESET, &[]);
        let accept = src.sent(30).await;
        assert_eq!(msg_type(&accept), ACCEPT);
        events
            .until(10, |e| {
                matches!(
                    e,
                    Event::SoftReset {
                        direction: Direction::Rx
                    }
                )
                .then_some(())
            })
            .await;
    })
    .await;
    assert!(contract.borrow().is_some());
}

#[tokio::test(start_paused = true)]
async fn after_a_detach_the_sink_starts_over() {
    let sim = Sim::new();
    let (mut sink, mut events) = sink(&sim, Policy::default()).await;
    let contract = sink.control().contract();
    sim.attach_source(CcPin::Cc1, RpLevel::Current3A0);
    let mut src = Source::new(&sim);
    let pdos = [fixed_pdo(5_000, 3_000)];
    with_sink(&mut sink, async {
        events.attached().await;
        negotiate(&mut src, &pdos).await;
        events.contract(50).await;
        sim.detach();
        // cc_poll_us until the first look, then tPDDebounce.
        events.until(100, |e| matches!(e, Event::Detached).then_some(())).await;
        assert_eq!(*contract.borrow(), None);
        sim.attach_source(CcPin::Cc2, RpLevel::Current1A5);
        src.reset_ids();
        events.attached().await;
        negotiate(&mut src, &pdos).await;
        events.contract(50).await;
    })
    .await;
    assert!(contract.borrow().is_some());
    assert_eq!(sink.phy().attached().map(|a| a.cc), Some(CcPin::Cc2));
}

#[tokio::test(start_paused = true)]
async fn the_request_delay_holds_the_request_back() {
    let sim = Sim::new();
    let (mut sink, mut events) = sink(&sim, Policy::default()).await;
    sink.control().set_request_delay(Duration::from_millis(40));
    sim.attach_source(CcPin::Cc1, RpLevel::Current3A0);
    let mut src = Source::new(&sim);
    let late = with_sink(&mut sink, async {
        events.attached().await;
        src.send(SOURCE_CAPS, &[fixed_pdo(5_000, 3_000)]);
        let t0 = Instant::now();
        let req = src.sent(100).await;
        assert_eq!(msg_type(&req), REQUEST);
        t0.elapsed()
    })
    .await;
    // Past tSenderResponse (27-33 ms): the source would give up on it.
    assert!(late >= Duration::from_millis(40), "{late:?}");
}

#[tokio::test(start_paused = true)]
async fn a_new_policy_requests_again() {
    let sim = Sim::new();
    let (mut sink, mut events) = sink(&sim, Policy::default()).await;
    let control = sink.control();
    sim.attach_source(CcPin::Cc1, RpLevel::Current3A0);
    let mut src = Source::new(&sim);
    let pdos = [fixed_pdo(5_000, 3_000), fixed_pdo(9_000, 3_000)];
    let c = with_sink(&mut sink, async {
        events.attached().await;
        negotiate(&mut src, &pdos).await;
        events.contract(50).await;
        control.set_policy(Policy::Fixed {
            voltage_mv: 9_000,
            current_ma: None,
        });
        let req = src.sent(30).await;
        assert_eq!(rdo(&req) >> 28, 2);
        src.send(ACCEPT, &[]);
        src.send(PS_RDY, &[]);
        events.contract(50).await
    })
    .await;
    assert_eq!(c.voltage_mv, 9_000);
}

#[tokio::test(start_paused = true)]
async fn a_policy_the_source_cannot_meet_falls_back_to_5v() {
    let sim = Sim::new();
    let policy = Policy::Fixed {
        voltage_mv: 20_000,
        current_ma: None,
    };
    let (mut sink, mut events) = sink(&sim, policy).await;
    sim.attach_source(CcPin::Cc1, RpLevel::Current3A0);
    let mut src = Source::new(&sim);
    let c = with_sink(&mut sink, async {
        events.attached().await;
        negotiate(&mut src, &[fixed_pdo(5_000, 2_000), fixed_pdo(9_000, 3_000)]).await;
        events.contract(50).await
    })
    .await;
    assert_eq!((c.object_position, c.voltage_mv, c.current_ma), (1, 5_000, 2_000));
    let fallback = events.seen.iter().find_map(|e| match e {
        Event::Requested { choice, .. } => Some(choice.fallback),
        _ => None,
    });
    assert_eq!(fallback, Some(true));
    let caps = events.seen.iter().find_map(|e| match e {
        Event::SourceCapabilities(c) => Some(c.pdos().len()),
        _ => None,
    });
    assert_eq!(caps, Some(2));
}

#[tokio::test(start_paused = true)]
async fn the_log_decodes_the_request_against_the_capabilities() {
    let sim = Sim::new();
    let (mut sink, mut events) = sink(&sim, Policy::default()).await;
    sim.attach_source(CcPin::Cc1, RpLevel::Current3A0);
    let mut src = Source::new(&sim);
    with_sink(&mut sink, async {
        events.attached().await;
        negotiate(&mut src, &[fixed_pdo(5_000, 3_000)]).await;
        events.contract(50).await;
    })
    .await;
    let records = events.records();
    let mut d = Decoder::new();
    let messages: Vec<_> = records.iter().filter_map(|r| d.decode(r)).collect();
    assert!(matches!(
        messages[1].payload,
        Some(Payload::Data(Data::Request(PowerSource::FixedVariableSupply(_))))
    ));
}

#[tokio::test(start_paused = true)]
async fn with_vbus_sense_a_hard_reset_is_a_detach_and_an_attach() {
    let sim = Sim::new();
    let mut phy = Fusb302::new(sim.i2c(), TokioDelay, IntPin(sim.int_pin()), Config::default());
    phy.init().await.unwrap();
    let (mut sink, rx) = PdSink::new(phy, TestClock(Instant::now()), SinkConfig::default());
    let mut events = Events { rx, seen: Vec::new() };
    sim.attach_source(CcPin::Cc1, RpLevel::Current3A0);
    let mut src = Source::new(&sim);
    let pdos = [fixed_pdo(5_000, 3_000)];
    let c = with_sink(&mut sink, async {
        events.attached().await;
        negotiate(&mut src, &pdos).await;
        events.contract(50).await;
        // The source's hard reset: Hard Reset signalling, VBUS to vSafe0V and back (§7.1.5).
        sim.partner_hard_reset();
        sleep(50 * MS).await;
        sim.set_vbus(false);
        events.until(50, |e| matches!(e, Event::Detached).then_some(())).await;
        sleep(Duration::from_secs(1)).await;
        sim.set_vbus(true);
        events.attached().await;
        src.reset_ids();
        negotiate(&mut src, &pdos).await;
        events.contract(50).await
    })
    .await;
    assert_eq!(c.voltage_mv, 5_000);
    assert!(events.seen.iter().any(|e| matches!(
        e,
        Event::HardReset {
            direction: Direction::Rx
        }
    )));
}

/// SINK-3: the sink's own hard reset after a Request and a Soft_Reset got no GoodCRC, and the chip loses its supply
/// as the source takes VBUS away (the ZY12PDN's rail dips when VBUS goes): its registers are back at their reset
/// values, the measure block off, BC_LVL 00. The sink sees a detach, then must find the chip reset, configure it
/// again and attach.
#[tokio::test(start_paused = true)]
async fn a_chip_reset_after_the_sinks_hard_reset_is_a_detach_and_an_attach() {
    let sim = Sim::new();
    let (mut sink, mut events) = sink(&sim, Policy::default()).await;
    let contract = sink.control().contract();
    sim.attach_source(CcPin::Cc1, RpLevel::Default);
    let mut src = Source::new(&sim);
    let pdos = [fixed_pdo(5_000, 500)];
    with_sink(&mut sink, async {
        events.attached().await;
        negotiate(&mut src, &pdos).await;
        events.contract(50).await;
        // The source stops acknowledging (FW-56 on Portwright) and offers again.
        sim.set_partner_acks(false);
        src.reset_ids();
        src.send(SOURCE_CAPS, &pdos);
        events
            .until(200, |e| {
                matches!(
                    e,
                    Event::HardReset {
                        direction: Direction::Tx
                    }
                )
                .then_some(())
            })
            .await;
        sim.set_vbus(false);
        sim.power_on_reset();
        sim.set_partner_acks(true);
        events.until(100, |e| matches!(e, Event::Detached).then_some(())).await;
        events.attached().await;
        src.reset_ids();
        negotiate(&mut src, &pdos).await;
        events.contract(50).await;
    })
    .await;
    assert!(contract.borrow().is_some());
    let log = decoded(&events.records());
    assert!(log.contains(&(Direction::Tx, Outcome::RetryFail, data(DataMessageType::Request))));
    assert!(log.contains(&(
        Direction::Tx,
        Outcome::RetryFail,
        control(ControlMessageType::SoftReset)
    )));
    assert_eq!(sink.phy().stats().chip_resets, 1);
}

/// A PHY whose TX outcome comes 4 ms after the message went out, as over rePort's I2C (a confirm read 2-4 ms later).
struct SlowConfirm<P>(P);

impl<P: pd_sink::SinkPhy> pd_sink::SinkPhy for SlowConfirm<P> {
    async fn wait_attached(&mut self) {
        self.0.wait_attached().await
    }

    async fn receive(&mut self, buf: &mut [u8]) -> Result<usize, pd_sink::PhyRxError> {
        self.0.receive(buf).await
    }

    async fn transmit(&mut self, data: &[u8], written: impl FnOnce()) -> Result<(), pd_sink::PhyTxError> {
        let r = self.0.transmit(data, written).await;
        sleep(4 * MS).await;
        r
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), pd_sink::PhyTxError> {
        self.0.transmit_hard_reset().await
    }
}

/// SINK-4: a sent message's host time is when it went to the chip, not when its GoodCRC was read back: in a merged
/// log the Request sits before the source's Accept, not after it.
#[tokio::test(start_paused = true)]
async fn a_sent_message_has_the_host_time_it_went_out() {
    let sim = Sim::new();
    let mut phy = board(&sim);
    phy.init().await.unwrap();
    let t0 = Instant::now();
    let cfg = SinkConfig {
        log_source: "report".into(),
        ..SinkConfig::default()
    };
    let (mut sink, rx) = PdSink::new(SlowConfirm(phy), TestClock(t0), cfg);
    let mut events = Events { rx, seen: Vec::new() };
    sim.attach_source(CcPin::Cc1, RpLevel::Current3A0);
    let mut src = Source::new(&sim);
    let seen_us = with_sink(&mut sink, async {
        events.attached().await;
        src.send(SOURCE_CAPS, &[fixed_pdo(5_000, 3_000)]);
        src.sent(30).await;
        let seen_us = t0.elapsed().as_micros() as u64;
        src.send(ACCEPT, &[]);
        sleep(30 * MS).await;
        src.send(PS_RDY, &[]);
        events.contract(50).await;
        seen_us
    })
    .await;
    let records = events.records();
    let req = records
        .iter()
        .find(|r| r.direction == Direction::Tx)
        .expect("the Request is logged");
    // The source saw the Request within a poll of the test (1 ms) of the FIFO write; the confirm came 4 ms later.
    assert!(req.host_time_us <= seen_us, "{} > {seen_us}", req.host_time_us);
    assert!(req.host_time_us + 1_000 >= seen_us, "{} vs {seen_us}", req.host_time_us);
    assert_eq!(req.outcome, Outcome::Ok);
}
