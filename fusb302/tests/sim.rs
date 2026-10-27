//! Host tests of the driver against the simulated FUSB302 (feature `sim`).

use fusb302::sim::{Sim, SimDelay, SimI2c, SimIntPin};
use fusb302::{
    CcPin, Config, Error, Fusb302, GoodCrcRevision, IntPin, NoIntPin, RpLevel, RxError, SpecRevision, TxError, regs,
};
use futures::executor::block_on;
use futures::join;

type Drv<'a> = Fusb302<SimI2c<'a>, SimDelay<'a>, IntPin<SimIntPin<'a>>>;

fn driver(sim: &Sim) -> Drv<'_> {
    driver_with(sim, Config::default())
}

fn driver_with(sim: &Sim, cfg: Config) -> Drv<'_> {
    Fusb302::new(sim.i2c(), sim.delay(), IntPin(sim.int_pin()), cfg)
}

/// PD message header (USB PD 3.2 §6.2.1.1): type, data objects, MessageID, revision bits, roles of a source/DFP.
fn header(msg_type: u8, ndo: u8, id: u8, rev: u8) -> [u8; 2] {
    let h: u16 = u16::from(msg_type)
        | (1 << 5)
        | (u16::from(rev) << 6)
        | (1 << 8)
        | (u16::from(id) << 9)
        | (u16::from(ndo) << 12);
    h.to_le_bytes()
}

/// Source_Capabilities (data type 1) with `n` fixed PDOs.
fn source_caps(n: u8, id: u8, rev: u8) -> Vec<u8> {
    let mut m = header(0x01, n, id, rev).to_vec();
    for i in 0..n {
        // Fixed supply, 5 V * (i + 1), 3 A.
        let pdo: u32 = (u32::from(i + 1) * 100) << 10 | 300;
        m.extend_from_slice(&pdo.to_le_bytes());
    }
    m
}

/// Sink-side Request (data type 2, 1 data object), sink/UFP roles.
fn request(id: u8) -> Vec<u8> {
    let h: u16 = 0x02 | (2 << 6) | (u16::from(id) << 9) | (1 << 12);
    let mut m = h.to_le_bytes().to_vec();
    m.extend_from_slice(&0x1304_B12Cu32.to_le_bytes());
    m
}

const ACCEPT: u8 = 0x03;

/// Let the other future of a `join!` run once (wakes itself, unlike `pending!`).
async fn yield_now() {
    let mut yielded = false;
    futures::future::poll_fn(|cx| {
        if yielded {
            std::task::Poll::Ready(())
        } else {
            yielded = true;
            cx.waker().wake_by_ref();
            std::task::Poll::Pending
        }
    })
    .await
}

/// Init, then a source on `cc` and attach: the state every PD test starts from.
fn attached(sim: &Sim, cfg: Config, cc: CcPin) -> Drv<'_> {
    let mut d = driver_with(sim, cfg);
    block_on(d.init()).unwrap();
    sim.attach_source(cc, RpLevel::Current3A0);
    block_on(d.wait_attached()).unwrap();
    d.reset_stats();
    d
}

#[test]
fn init_configures_an_unattached_sink() {
    let sim = Sim::new();
    let mut d = driver(&sim);
    let id = block_on(d.init()).unwrap();
    assert_eq!(id, 0x91);
    // Reset, Device ID, configuration, status read.
    assert_eq!(sim.counters().transactions, 4);
    assert_eq!(sim.reg(regs::addr::POWER), regs::power::ALL);
    assert_eq!(sim.reg(regs::addr::CONTROL0) & regs::control0::INT_MASK, 0);
    let sw0 = sim.reg(regs::addr::SWITCHES0);
    assert_eq!(sw0 & (regs::switches0::PDWN1 | regs::switches0::PDWN2), 0x03);
    assert_eq!(sw0 & (regs::switches0::PU_EN1 | regs::switches0::PU_EN2), 0);
    assert_eq!(sim.reg(regs::addr::SWITCHES1) & regs::switches1::AUTO_CRC, 0);
    let c3 = sim.reg(regs::addr::CONTROL3);
    assert_ne!(c3 & regs::control3::AUTO_RETRY, 0);
    assert_eq!(
        c3 & (regs::control3::AUTO_SOFTRESET | regs::control3::AUTO_HARDRESET),
        0
    );
    assert!(!sim.int_low());
}

#[test]
fn init_refuses_an_unknown_device() {
    let sim = Sim::new();
    sim.set_device_id(0x00);
    let mut d = driver(&sim);
    assert_eq!(block_on(d.init()), Err(Error::UnknownDevice(0x00)));
}

#[test]
fn attach_finds_the_cc_pin_and_rp_level() {
    for (cc, rp) in [(CcPin::Cc1, RpLevel::Default), (CcPin::Cc2, RpLevel::Current1A5)] {
        let sim = Sim::new();
        let mut d = driver(&sim);
        block_on(d.init()).unwrap();
        sim.attach_source(cc, rp);
        let a = block_on(d.wait_attached()).unwrap();
        assert_eq!((a.cc, a.rp), (cc, rp));
        let sw1 = sim.reg(regs::addr::SWITCHES1);
        let (meas, txcc) = match cc {
            CcPin::Cc1 => (regs::switches0::MEAS_CC1, regs::switches1::TXCC1),
            CcPin::Cc2 => (regs::switches0::MEAS_CC2, regs::switches1::TXCC2),
        };
        assert_eq!(sw1 & (regs::switches1::TXCC1 | regs::switches1::TXCC2), txcc);
        assert_ne!(sw1 & regs::switches1::AUTO_CRC, 0);
        assert_eq!(sim.reg(regs::addr::SWITCHES0) & 0x0C, meas);
    }
}

#[test]
fn attach_without_rp_is_no_cc() {
    let sim = Sim::new();
    let mut d = driver(&sim);
    block_on(d.init()).unwrap();
    assert_eq!(block_on(d.attach()), Err(Error::NoCc));
}

#[test]
fn wait_attached_waits_for_the_source() {
    let sim = Sim::new();
    let mut d = driver(&sim);
    block_on(d.init()).unwrap();
    let (a, ()) = block_on(async {
        join!(d.wait_attached(), async {
            // Let the driver block on INT_N first.
            for _ in 0..3 {
                yield_now().await;
            }
            sim.attach_source(CcPin::Cc2, RpLevel::Current3A0);
        })
    });
    assert_eq!(a.unwrap().cc, CcPin::Cc2);
}

#[test]
fn receive_a_data_message_in_two_transactions() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    let caps = source_caps(4, 0, 1);
    let t0 = sim.counters().transactions;
    sim.partner_sends(&caps);
    let mut buf = [0u8; 64];
    let n = block_on(d.receive(&mut buf)).unwrap();
    assert_eq!(&buf[..n], &caps[..]);
    assert_eq!(sim.counters().transactions - t0, 2);
    assert_eq!(d.stats().last_rx_transactions, 2);
    assert_eq!(sim.rx_fifo_len(), 0);
    assert!(!sim.int_low());
}

#[test]
fn receive_a_control_message_in_one_transaction() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    let accept = header(ACCEPT, 0, 1, 1);
    let t0 = sim.counters().transactions;
    sim.partner_sends(&accept);
    let mut buf = [0u8; 30];
    let n = block_on(d.receive(&mut buf)).unwrap();
    assert_eq!(&buf[..n], &accept[..]);
    assert_eq!(sim.counters().transactions - t0, 1);
    assert_eq!(d.stats().last_rx_transactions, 1);
}

#[test]
fn receive_waits_on_int_n_without_bus_traffic() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    let caps = source_caps(2, 0, 1);
    let t0 = sim.counters().transactions;
    let mut buf = [0u8; 30];
    let (r, ()) = block_on(async {
        join!(d.receive(&mut buf), async {
            for _ in 0..10 {
                yield_now().await;
            }
            // Nothing on the bus while the driver waited on INT_N.
            assert_eq!(sim.counters().transactions, t0);
            sim.partner_sends(&caps);
        })
    });
    assert_eq!(r.unwrap(), caps.len());
    assert_eq!(sim.counters().transactions - t0, 2);
}

#[test]
fn two_queued_messages_both_arrive() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    let caps = source_caps(3, 0, 1);
    let accept = header(ACCEPT, 0, 1, 1);
    sim.partner_sends(&caps);
    sim.partner_sends(&accept);
    let mut buf = [0u8; 30];
    let n = block_on(d.receive(&mut buf)).unwrap();
    assert_eq!(&buf[..n], &caps[..]);
    let t0 = sim.counters().transactions;
    let n = block_on(d.receive(&mut buf)).unwrap();
    assert_eq!(&buf[..n], &accept[..]);
    // The second was known from the first's Status1 read: one transaction, no wait.
    assert_eq!(sim.counters().transactions - t0, 1);
    assert_eq!(sim.rx_fifo_len(), 0);
}

#[test]
fn polling_without_int_n_holds_the_budget() {
    let sim = Sim::new();
    let mut d = Fusb302::new(sim.i2c(), sim.delay(), NoIntPin, Config::default());
    block_on(d.init()).unwrap();
    sim.attach_source(CcPin::Cc1, RpLevel::Default);
    block_on(d.wait_attached()).unwrap();
    let caps = source_caps(5, 0, 1);
    sim.partner_sends(&caps);
    let mut buf = [0u8; 30];
    let n = block_on(d.receive(&mut buf)).unwrap();
    assert_eq!(&buf[..n], &caps[..]);
    assert_eq!(d.stats().last_rx_transactions, 2);
    let req = request(0);
    block_on(d.transmit(&req)).unwrap();
    assert_eq!(d.stats().last_tx_transactions, 1);
}

#[test]
fn without_speculation_the_fifo_is_read_after_the_status() {
    let sim = Sim::new();
    let cfg = Config {
        speculative_fifo_read: false,
        ..Config::default()
    };
    let mut d = attached(&sim, cfg, CcPin::Cc1);
    let caps = source_caps(2, 0, 1);
    sim.partner_sends(&caps);
    let mut buf = [0u8; 30];
    let n = block_on(d.receive(&mut buf)).unwrap();
    assert_eq!(&buf[..n], &caps[..]);
    assert_eq!(d.stats().last_rx_transactions, 3);
    assert_eq!(sim.counters().rx_empty_reads, 0);
}

#[test]
fn transmit_is_one_fifo_write() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc2);
    let req = request(0);
    let t0 = sim.counters().transactions;
    block_on(d.transmit(&req)).unwrap();
    let sent = sim.take_sent().unwrap();
    assert_eq!(sent.bytes(), &req[..]);
    assert_eq!(sim.counters().tx_malformed, 0);
    let s = d.stats();
    assert_eq!(s.last_tx_transactions, 1);
    // One status read learns I_TXSENT and drains the partner's GoodCRC.
    assert_eq!(s.last_tx_confirm_transactions, 1);
    assert_eq!(sim.counters().transactions - t0, 2);
    assert_eq!(s.rx_good_crc, 1);
    assert_eq!(sim.rx_fifo_len(), 0);
    // The oscillator stays on (Table 27).
    assert_eq!(sim.reg(regs::addr::POWER), regs::power::ALL);
}

#[test]
fn transmit_reports_missing_goodcrc() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    sim.set_partner_acks(false);
    assert_eq!(block_on(d.transmit(&request(0))), Err(TxError::NoGoodCrc));
}

#[test]
fn transmit_refuses_bad_lengths() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    assert_eq!(block_on(d.transmit(&[0x41])), Err(TxError::InvalidLength));
    assert_eq!(block_on(d.transmit(&[0; 31])), Err(TxError::InvalidLength));
    assert_eq!(sim.counters().tx_messages, 0);
}

#[test]
fn message_waiting_during_transmit_is_kept() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    let caps = source_caps(1, 0, 1);
    // The partner's message sits in the RX FIFO, ahead of the GoodCRC for our TX.
    sim.partner_sends(&caps);
    block_on(d.transmit(&request(0))).unwrap();
    let mut buf = [0u8; 30];
    let n = block_on(d.receive(&mut buf)).unwrap();
    assert_eq!(&buf[..n], &caps[..]);
    // The GoodCRC behind it is drained and dropped, not delivered.
    sim.partner_sends(&header(ACCEPT, 0, 1, 1));
    let n = block_on(d.receive(&mut buf)).unwrap();
    assert_eq!(&buf[..n], &header(ACCEPT, 0, 1, 1)[..]);
    assert_eq!(d.stats().rx_good_crc, 1);
}

#[test]
fn goodcrc_revision_follows_the_partner() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    assert_eq!(d.goodcrc_revision(), SpecRevision::Rev2);
    // A PD 3.x source: its first message is acknowledged with the default 2.0, everything after with 3.x.
    sim.partner_sends(&source_caps(2, 0, 2));
    let mut buf = [0u8; 30];
    block_on(d.receive(&mut buf)).unwrap();
    // The Switches1/Control3 update rode along on the second RX transaction.
    assert_eq!(d.stats().last_rx_transactions, 2);
    assert_eq!(d.goodcrc_revision(), SpecRevision::Rev3);
    assert_eq!(sim.reg(regs::addr::SWITCHES1) & regs::switches1::SPECREV_MASK, 2 << 5);
    // nRetryCount = 2 for PD 3.x (USB PD 3.2 Table 6.70).
    assert_eq!(sim.reg(regs::addr::CONTROL3) & regs::control3::N_RETRIES_MASK, 2 << 1);
    let first = sim.take_goodcrc().unwrap();
    assert_eq!((first.header() >> 6) & 3, 1);
    assert_eq!(first.header() & 0x1F, 0x01);
    assert_eq!((first.header() >> 8) & 1, 0, "sink");
    sim.partner_sends(&header(ACCEPT, 0, 1, 2));
    block_on(d.receive(&mut buf)).unwrap();
    let second = sim.take_goodcrc().unwrap();
    assert_eq!((second.header() >> 6) & 3, 2);
    assert_eq!((second.header() >> 9) & 7, 1, "MessageID of the Accept");
}

#[test]
fn goodcrc_revision_can_be_fixed() {
    let sim = Sim::new();
    let cfg = Config {
        goodcrc_revision: GoodCrcRevision::Fixed(SpecRevision::Rev2),
        ..Config::default()
    };
    let mut d = attached(&sim, cfg, CcPin::Cc1);
    sim.partner_sends(&source_caps(2, 0, 2));
    let mut buf = [0u8; 30];
    block_on(d.receive(&mut buf)).unwrap();
    assert_eq!(d.goodcrc_revision(), SpecRevision::Rev2);
    // The retry count still follows the link.
    assert_eq!(sim.reg(regs::addr::CONTROL3) & regs::control3::N_RETRIES_MASK, 2 << 1);
}

#[test]
fn hard_reset_received_while_waiting() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    sim.partner_sends(&source_caps(1, 0, 1));
    sim.partner_hard_reset();
    let mut buf = [0u8; 30];
    assert_eq!(block_on(d.receive(&mut buf)), Err(RxError::HardReset));
    // Everything received before is void: the FIFO is flushed.
    assert_eq!(sim.rx_fifo_len(), 0);
    assert_eq!(d.stats().hard_resets_received, 1);
    sim.partner_sends(&source_caps(1, 0, 1));
    assert!(block_on(d.receive(&mut buf)).is_ok());
}

#[test]
fn hard_reset_received_fails_a_transmit() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    // The partner's Hard Reset comes in while our message is in flight: the status read after the FIFO write sees it.
    sim.partner_hard_reset();
    assert_eq!(block_on(d.transmit(&request(0))), Err(TxError::HardReset));
}

#[test]
fn transmit_hard_reset() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    block_on(d.transmit_hard_reset()).unwrap();
    assert_eq!(sim.counters().hard_resets_sent, 1);
    assert_eq!(sim.reg(regs::addr::CONTROL3) & regs::control3::SEND_HARD_RESET, 0);
}

#[test]
fn message_racing_a_speculative_read_is_kept_by_its_crc() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    let accept = header(ACCEPT, 0, 3, 1);
    let caps = source_caps(2, 4, 1);
    let mut buf = [0u8; 30];
    for msg in [&accept[..], &caps[..]] {
        // Arrives after the status block read found the FIFO empty, before the FIFO bytes are read.
        sim.partner_sends_during_next_transaction(msg);
        sim.partner_sends(&header(0x06, 0, 0, 1)); // something to wake the driver: a Ping before it
        let n = block_on(d.receive(&mut buf)).unwrap();
        assert_eq!(buf[0] & 0x1F, 0x06);
        assert_eq!(n, 2);
        let n = block_on(d.receive(&mut buf)).unwrap();
        assert_eq!(&buf[..n], msg);
    }
    assert_eq!(d.stats().rx_race_dropped, 0);
}

#[test]
fn speculative_read_of_an_empty_fifo_is_harmless() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    let req = request(0);
    // The status read after this TX finds the GoodCRC; a second look finds the FIFO empty.
    block_on(d.transmit(&req)).unwrap();
    sim.partner_hard_reset();
    let mut buf = [0u8; 30];
    assert_eq!(block_on(d.receive(&mut buf)), Err(RxError::HardReset));
    sim.partner_sends(&header(ACCEPT, 0, 1, 1));
    assert_eq!(block_on(d.receive(&mut buf)).unwrap(), 2);
    let s = d.stats();
    assert_eq!((s.rx_desync, s.rx_crc_mismatch, s.rx_race_dropped), (0, 0, 0));
}

#[test]
fn a_failed_second_transaction_resumes() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    let caps = source_caps(4, 0, 1);
    sim.partner_sends(&caps);
    let mut buf = [0u8; 30];
    // The first transaction goes through, the second fails: the half-read message stays in the driver.
    sim.fail_transaction_after(1);
    let r = block_on(d.receive(&mut buf));
    assert!(matches!(r, Err(RxError::I2c(_))));
    let n = block_on(d.receive(&mut buf)).unwrap();
    assert_eq!(&buf[..n], &caps[..]);
}

#[test]
fn detach_and_reattach() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    sim.detach();
    let mut buf = [0u8; 30];
    block_on(async {
        futures::future::select(Box::pin(d.receive(&mut buf)), futures::future::ready(())).await;
    });
    // The next status read sees VBUS gone.
    block_on(async {
        futures::future::select(Box::pin(d.receive(&mut buf)), futures::future::ready(())).await;
    });
    assert_eq!(d.attached(), None);
    sim.attach_source(CcPin::Cc2, RpLevel::Default);
    let a = block_on(d.wait_attached()).unwrap();
    assert_eq!(a.cc, CcPin::Cc2);
}

#[test]
fn usbpd_driver_trait() {
    use usbpd_traits::{Driver, DriverRxError};
    let sim = Sim::new();
    let mut d = driver(&sim);
    block_on(d.init()).unwrap();
    sim.attach_source(CcPin::Cc1, RpLevel::Current3A0);
    block_on(Driver::wait_for_vbus(&mut d));
    assert!(d.attached().is_some());
    let caps = source_caps(3, 0, 2);
    sim.partner_sends(&caps);
    let mut buf = [0u8; 64];
    let n = block_on(Driver::receive(&mut d, &mut buf)).unwrap();
    assert_eq!(&buf[..n], &caps[..]);
    block_on(Driver::transmit(&mut d, &request(0))).unwrap();
    assert!(block_on(Driver::transmit(&mut d, &[0])).is_err());
    sim.partner_hard_reset();
    assert!(matches!(
        block_on(Driver::receive(&mut d, &mut buf)),
        Err(DriverRxError::HardReset)
    ));
    block_on(Driver::transmit_hard_reset(&mut d)).unwrap();
    // A message longer than the caller's buffer is discarded, not truncated.
    sim.partner_sends(&caps);
    let mut small = [0u8; 4];
    assert!(matches!(
        block_on(Driver::receive(&mut d, &mut small)),
        Err(DriverRxError::Discarded)
    ));
}
