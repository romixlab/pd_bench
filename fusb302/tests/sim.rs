//! Host tests of the driver against the simulated FUSB302 (feature `sim`).

use core::future::Future;
use core::pin::pin;
use fusb302::sim::{Sim, SimDelay, SimI2c, SimIntPin};

use fusb302::{
    CcPin, Config, Error, Fusb302, GoodCrcRevision, IntPin, NoIntPin, RpLevel, RxError, SpecRevision, TxError,
    VbusSense, regs,
};
use futures::executor::block_on;
use futures::future::{Either, select};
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

const MS: u64 = 1_000_000;

fn no_vbus() -> Config {
    Config {
        vbus_sense: VbusSense::None,
        ..Config::default()
    }
}

/// A board that doesn't wire the VBUS pin, attached through CC.
fn attached_by_cc(sim: &Sim, cfg: Config, cc: CcPin) -> Drv<'_> {
    sim.set_vbus_wired(false);
    attached(sim, cfg, cc)
}

/// Run until simulated time `t_ns`. The time only moves through a driver delay in the same `join!`: a driver that
/// waits on INT_N alone stops the clock, and this gives up.
async fn until(sim: &Sim, t_ns: u64) {
    let mut stopped = 0;
    while sim.time_ns() < t_ns && stopped < 1000 {
        let t = sim.time_ns();
        yield_now().await;
        stopped = if sim.time_ns() == t { stopped + 1 } else { 0 };
    }
}

/// Run `fut` for `ms` of simulated time; `None` if it is still going then (it is dropped, as a timeout would).
fn run_for<F: Future>(sim: &Sim, ms: u64, fut: F) -> Option<F::Output> {
    let end = sim.time_ns() + ms * MS;
    block_on(async {
        match select(pin!(fut), pin!(until(sim, end))).await {
            Either::Left((r, _)) => Some(r),
            Either::Right(_) => None,
        }
    })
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
    assert_eq!(d.stats().rx_second_reads, 1);
    assert_eq!(sim.rx_fifo_len(), 0);
    assert!(!sim.int_low());
}

#[test]
fn source_capabilities_of_1_and_2_pdos_take_one_transaction() {
    for pdos in [1, 2] {
        let sim = Sim::new();
        let mut d = attached(&sim, Config::default(), CcPin::Cc1);
        let caps = source_caps(pdos, 0, 1);
        let t0 = sim.counters().transactions;
        sim.partner_sends(&caps);
        let mut buf = [0u8; 30];
        let n = block_on(d.receive(&mut buf)).unwrap();
        assert_eq!(&buf[..n], &caps[..]);
        assert_eq!(sim.counters().transactions - t0, 1);
        assert_eq!(d.stats().last_rx_transactions, 1);
        assert_eq!(d.stats().rx_second_reads, 0);
    }
}

#[test]
fn every_message_size_holds_the_budget_at_every_read_length() {
    for len in 0..=40 {
        let cfg = Config {
            speculative_read_len: len,
            ..Config::default()
        };
        for pdos in 0..=7u8 {
            let sim = Sim::new();
            let mut d = attached(&sim, cfg, CcPin::Cc1);
            let msg = match pdos {
                0 => header(ACCEPT, 0, 0, 1).to_vec(),
                _ => source_caps(pdos, 0, 1),
            };
            let t0 = sim.counters().transactions;
            sim.partner_sends(&msg);
            let mut buf = [0u8; 30];
            let n = block_on(d.receive(&mut buf)).unwrap();
            assert_eq!(&buf[..n], &msg[..]);
            let one = 7 + 4 * usize::from(pdos) <= usize::from(len).clamp(7, 35);
            let txns = if one { 1 } else { 2 };
            assert_eq!(sim.counters().transactions - t0, txns, "len {len}, {pdos} PDOs");
            assert_eq!(d.stats().rx_second_reads, txns - 1);
            assert_eq!(d.stats().max_rx_transactions, txns as u8);
            assert_eq!(sim.rx_fifo_len(), 0);
        }
    }
}

#[test]
fn first_transaction_read_len_is_what_the_bus_must_carry() {
    let cfg = |speculative_read_len| Config {
        speculative_read_len,
        ..Config::default()
    };
    assert_eq!(Config::default().first_transaction_read_len(), 7 + 15 + 1);
    assert_eq!(cfg(0).first_transaction_read_len(), 7 + 7 + 1);
    assert_eq!(cfg(200).first_transaction_read_len(), 7 + 35 + 1);
}

#[test]
fn a_read_past_the_end_keeps_the_messages_behind_it() {
    let ping = header(0x06, 0, 0, 1);
    let accept = header(ACCEPT, 0, 1, 1);
    let queue = [
        accept.to_vec(),
        source_caps(7, 2, 1),
        ping.to_vec(),
        source_caps(3, 3, 1),
    ];
    for len in 7..=35 {
        let sim = Sim::new();
        let cfg = Config {
            speculative_read_len: len,
            ..Config::default()
        };
        let mut d = attached(&sim, cfg, CcPin::Cc1);
        for m in &queue {
            sim.partner_sends(m);
        }
        let mut buf = [0u8; 30];
        for m in &queue {
            let n = block_on(d.receive(&mut buf)).unwrap();
            assert_eq!(&buf[..n], &m[..], "first read of {len}");
        }
        assert_eq!(sim.rx_fifo_len(), 0);
        let s = d.stats();
        assert_eq!(
            (s.rx_desync, s.rx_crc_mismatch, s.rx_race_dropped),
            (0, 0, 0),
            "len {len}"
        );
        assert!(s.max_rx_transactions <= 2, "first read of {len}");
        // Nothing left behind: the next message comes in by itself.
        sim.partner_sends(&ping);
        assert_eq!(block_on(d.receive(&mut buf)).unwrap(), 2);
    }
}

#[test]
fn what_an_empty_fifo_reads_as_is_no_message() {
    // Whatever the chip returns past the last byte (the datasheet doesn't say), even something that looks like a
    // SOP token: no message, no desync, no flush.
    for byte in [0x00, 0xE0, 0xFF, 0xE1] {
        let sim = Sim::new();
        sim.set_empty_fifo_byte(byte);
        let mut d = attached(&sim, Config::default(), CcPin::Cc1);
        let mut buf = [0u8; 30];
        sim.partner_sends(&header(ACCEPT, 0, 1, 1));
        assert_eq!(block_on(d.receive(&mut buf)).unwrap(), 2);
        let t0 = sim.counters().transactions;
        // Waits on INT_N without a look at the bus: a carried "message" would have been handed over here.
        block_on(async {
            select(pin!(d.receive(&mut buf)), futures::future::ready(())).await;
        });
        assert_eq!(sim.counters().transactions, t0);
        let caps = source_caps(1, 2, 1);
        sim.partner_sends(&caps);
        assert_eq!(block_on(d.receive(&mut buf)).unwrap(), caps.len());
        let s = d.stats();
        assert_eq!((s.rx_desync, s.rx_crc_mismatch, s.rx_race_dropped), (0, 0, 0));
    }
}

#[test]
fn a_failed_read_of_a_carried_message_resumes() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    let caps = source_caps(4, 1, 1);
    sim.partner_sends(&header(ACCEPT, 0, 0, 1));
    sim.partner_sends(&caps);
    let mut buf = [0u8; 30];
    assert_eq!(block_on(d.receive(&mut buf)).unwrap(), 2);
    sim.fail_transaction_after(0);
    assert!(matches!(block_on(d.receive(&mut buf)), Err(RxError::I2c(_))));
    let n = block_on(d.receive(&mut buf)).unwrap();
    assert_eq!(&buf[..n], &caps[..]);
}

#[test]
fn transmits_keep_a_held_message_and_what_was_read_past_it() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    let accept = header(ACCEPT, 0, 0, 1);
    let caps = source_caps(3, 1, 1);
    sim.partner_sends(&accept);
    sim.partner_sends(&caps);
    // Nobody calls receive: the first status read holds the Accept and the start of the next message.
    block_on(d.transmit(&request(0))).unwrap();
    block_on(d.transmit(&request(1))).unwrap();
    let mut buf = [0u8; 30];
    let n = block_on(d.receive(&mut buf)).unwrap();
    assert_eq!(&buf[..n], &accept[..]);
    let n = block_on(d.receive(&mut buf)).unwrap();
    assert_eq!(&buf[..n], &caps[..]);
    sim.partner_sends(&header(0x06, 0, 2, 1));
    assert_eq!(block_on(d.receive(&mut buf)).unwrap(), 2);
    assert_eq!(buf[0] & 0x1F, 0x06);
    assert_eq!(d.stats().rx_good_crc, 2);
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
    let caps = source_caps(4, 0, 1);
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
    let mut buf = [0u8; 30];
    for (pdos, txns) in [(2, 2), (3, 3)] {
        let caps = source_caps(pdos, 0, 1);
        sim.partner_sends(&caps);
        let n = block_on(d.receive(&mut buf)).unwrap();
        assert_eq!(&buf[..n], &caps[..]);
        assert_eq!(d.stats().last_rx_transactions, txns);
    }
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
    sim.partner_sends(&source_caps(3, 0, 2));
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
fn goodcrc_revision_after_a_one_transaction_message_rides_on_the_tx_confirm() {
    let sim = Sim::new();
    let mut d = attached(&sim, Config::default(), CcPin::Cc1);
    sim.partner_sends(&source_caps(2, 0, 2));
    let mut buf = [0u8; 30];
    block_on(d.receive(&mut buf)).unwrap();
    assert_eq!(d.stats().last_rx_transactions, 1);
    assert_eq!(d.goodcrc_revision(), SpecRevision::Rev3);
    assert_eq!(sim.reg(regs::addr::SWITCHES1) & regs::switches1::SPECREV_MASK, 1 << 5);
    block_on(d.transmit(&request(0))).unwrap();
    assert_eq!(d.stats().last_tx_transactions, 1);
    assert_eq!(d.stats().last_tx_confirm_transactions, 1);
    assert_eq!(sim.reg(regs::addr::SWITCHES1) & regs::switches1::SPECREV_MASK, 2 << 5);
}

#[test]
fn goodcrc_revision_can_be_fixed() {
    let sim = Sim::new();
    let cfg = Config {
        goodcrc_revision: GoodCrcRevision::Fixed(SpecRevision::Rev2),
        ..Config::default()
    };
    let mut d = attached(&sim, cfg, CcPin::Cc1);
    sim.partner_sends(&source_caps(3, 0, 2));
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
    // I_VBUSOK wakes the waiting receive, and it ends.
    assert_eq!(run_for(&sim, 10, d.receive(&mut buf)), Some(Err(RxError::Detached)));
    assert_eq!(d.attached(), None);
    sim.attach_source(CcPin::Cc2, RpLevel::Default);
    let a = block_on(d.wait_attached()).unwrap();
    assert_eq!(a.cc, CcPin::Cc2);
}

#[test]
fn without_vbus_attach_comes_from_cc_after_the_debounce() {
    for (cc, rp) in [(CcPin::Cc1, RpLevel::Default), (CcPin::Cc2, RpLevel::Current3A0)] {
        let sim = Sim::new();
        sim.set_vbus_wired(false);
        let mut d = driver_with(&sim, no_vbus());
        block_on(d.init()).unwrap();
        let t0 = sim.time_ns();
        sim.attach_source(cc, rp);
        let a = block_on(d.wait_attached()).unwrap();
        assert_eq!((a.cc, a.rp), (cc, rp));
        assert!(sim.time_ns() - t0 >= 100 * MS, "tCCDebounce");
        assert!(sim.time_ns() - t0 <= 200 * MS, "tCCDebounce");
        assert!(!d.status().vbus_ok());
        let txcc = match cc {
            CcPin::Cc1 => regs::switches1::TXCC1,
            CcPin::Cc2 => regs::switches1::TXCC2,
        };
        let sw1 = sim.reg(regs::addr::SWITCHES1);
        assert_eq!(sw1 & (regs::switches1::TXCC1 | regs::switches1::TXCC2), txcc);
        assert_ne!(sw1 & regs::switches1::AUTO_CRC, 0);
    }
}

#[test]
fn with_vbus_sense_chip_an_unwired_vbus_never_attaches() {
    let sim = Sim::new();
    sim.set_vbus_wired(false);
    // Polling, so time goes by: the wait on INT_N would stop the simulated clock.
    let mut d = Fusb302::new(sim.i2c(), sim.delay(), NoIntPin, Config::default());
    block_on(d.init()).unwrap();
    sim.attach_source(CcPin::Cc1, RpLevel::Current3A0);
    assert!(run_for(&sim, 300, d.wait_attached()).is_none());
    assert_eq!(d.attached(), None);
}

#[test]
fn init_without_vbus_masks_i_vbusok() {
    let sim = Sim::new();
    let mut d = driver_with(&sim, no_vbus());
    block_on(d.init()).unwrap();
    assert_ne!(sim.reg(regs::addr::MASK) & regs::mask::M_VBUSOK, 0);
}

#[test]
fn an_rp_that_goes_away_restarts_the_attach_debounce() {
    let sim = Sim::new();
    sim.set_vbus_wired(false);
    let mut d = driver_with(&sim, no_vbus());
    block_on(d.init()).unwrap();
    let t0 = sim.time_ns();
    sim.attach_source(CcPin::Cc1, RpLevel::Default);
    let (a, ()) = block_on(async {
        join!(d.wait_attached(), async {
            until(&sim, t0 + 50 * MS).await;
            sim.set_rp(false);
            // Longer than a sampling period, so a sample lands in it.
            until(&sim, t0 + 80 * MS).await;
            sim.set_rp(true);
        })
    });
    assert_eq!(a.unwrap().cc, CcPin::Cc1);
    assert!(sim.time_ns() - t0 >= 180 * MS);
}

#[test]
fn signalling_during_the_attach_debounce_does_not_restart_it() {
    let sim = Sim::new();
    sim.set_vbus_wired(false);
    let mut d = driver_with(&sim, no_vbus());
    block_on(d.init()).unwrap();
    let t0 = sim.time_ns();
    sim.attach_source(CcPin::Cc1, RpLevel::Default);
    let (a, ()) = block_on(async {
        join!(d.wait_attached(), async {
            until(&sim, t0 + 50 * MS).await;
            sim.set_cc_activity(true);
            until(&sim, t0 + 80 * MS).await;
            sim.set_cc_activity(false);
        })
    });
    assert!(a.is_ok());
    // BC_LVL read 0 in there: taken at face value it would have meant 80 + 100 ms at least.
    assert!(sim.time_ns() - t0 < 180 * MS);
}

#[test]
fn without_vbus_detach_comes_from_cc_after_the_debounce() {
    let sim = Sim::new();
    let mut d = attached_by_cc(&sim, no_vbus(), CcPin::Cc1);
    let mut buf = [0u8; 30];
    sim.set_rp(false);
    // One cc_poll_us until the first look, then pd_debounce_us: not before.
    assert_eq!(run_for(&sim, 35, d.receive(&mut buf)).map(|r| r.is_ok()), None);
    assert!(d.attached().is_some());
    assert_eq!(run_for(&sim, 25, d.receive(&mut buf)), Some(Err(RxError::Detached)));
    assert_eq!(d.attached(), None);
    // Said once: the next receive waits.
    assert_eq!(run_for(&sim, 100, d.receive(&mut buf)), None);
    // No more GoodCRCs, and no need of any further wake-up to say so.
    assert_eq!(sim.reg(regs::addr::SWITCHES1) & regs::switches1::AUTO_CRC, 0);
    assert_eq!(sim.reg(regs::addr::SWITCHES1) & 0x03, 0);
    // The source comes back the other way round.
    sim.detach();
    sim.attach_source(CcPin::Cc2, RpLevel::Current1A5);
    let a = block_on(d.wait_attached()).unwrap();
    assert_eq!((a.cc, a.rp), (CcPin::Cc2, RpLevel::Current1A5));
    let caps = source_caps(2, 0, 1);
    sim.partner_sends(&caps);
    assert_eq!(block_on(d.receive(&mut buf)).unwrap(), caps.len());
}

#[test]
fn detach_works_without_an_int_line_too() {
    let sim = Sim::new();
    sim.set_vbus_wired(false);
    let mut d = Fusb302::new(sim.i2c(), sim.delay(), NoIntPin, no_vbus());
    block_on(d.init()).unwrap();
    sim.attach_source(CcPin::Cc2, RpLevel::Default);
    block_on(d.wait_attached()).unwrap();
    let mut buf = [0u8; 30];
    sim.set_rp(false);
    assert_eq!(run_for(&sim, 40, d.receive(&mut buf)), Some(Err(RxError::Detached)));
    assert_eq!(d.attached(), None);
}

#[test]
fn a_short_rp_gap_is_no_detach() {
    let sim = Sim::new();
    let mut d = attached_by_cc(&sim, no_vbus(), CcPin::Cc1);
    let mut buf = [0u8; 30];
    for _ in 0..3 {
        sim.set_rp(false);
        // Long enough for the look at CC to see it, shorter than that look plus pd_debounce_us.
        assert_eq!(run_for(&sim, 30, d.receive(&mut buf)).map(|r| r.is_ok()), None);
        sim.set_rp(true);
        assert_eq!(run_for(&sim, 30, d.receive(&mut buf)).map(|r| r.is_ok()), None);
    }
    assert!(d.attached().is_some());
}

#[test]
fn pd_signalling_is_no_detach() {
    let sim = Sim::new();
    let mut d = attached_by_cc(&sim, no_vbus(), CcPin::Cc1);
    let mut buf = [0u8; 30];
    // BC_LVL reads 0 all through, far longer than the debounce: ACTIVITY says it means nothing (Table 37).
    sim.set_cc_activity(true);
    assert_eq!(run_for(&sim, 100, d.receive(&mut buf)).map(|r| r.is_ok()), None);
    assert!(d.attached().is_some());
    assert!(!sim.int_low(), "BC_LVL changes don't wake the driver");
    sim.set_cc_activity(false);
    assert_eq!(run_for(&sim, 100, d.receive(&mut buf)).map(|r| r.is_ok()), None);
    assert!(d.attached().is_some());
}

#[test]
fn messages_during_the_detach_debounce_end_it() {
    let sim = Sim::new();
    let mut d = attached_by_cc(&sim, no_vbus(), CcPin::Cc1);
    let mut buf = [0u8; 30];
    // BC_LVL reads 0 in every look, and the partner keeps talking: it is there, each message says so.
    sim.set_rp(false);
    for id in 0..6 {
        assert_eq!(run_for(&sim, 15, d.receive(&mut buf)).map(|r| r.is_ok()), None);
        sim.partner_sends(&source_caps(1, id, 1));
        assert_eq!(run_for(&sim, 5, d.receive(&mut buf)).map(Result::unwrap), Some(6));
    }
    assert!(d.attached().is_some());
}

#[test]
fn hard_reset_is_no_detach_without_vbus_sense() {
    // VBUS seen by the chip or not: with VbusSense::None it means nothing.
    for wired in [false, true] {
        let sim = Sim::new();
        sim.set_vbus_wired(wired);
        let mut d = attached(&sim, no_vbus(), CcPin::Cc1);
        let a = d.attached();
        let mut buf = [0u8; 30];
        sim.partner_sends(&source_caps(2, 0, 2));
        block_on(d.receive(&mut buf)).unwrap();
        // The source takes VBUS down and keeps its Rp.
        sim.partner_hard_reset();
        sim.set_vbus(false);
        assert_eq!(block_on(d.receive(&mut buf)), Err(RxError::HardReset));
        assert_eq!(run_for(&sim, 200, d.receive(&mut buf)).map(|r| r.is_ok()), None);
        sim.set_vbus(true);
        assert_eq!(d.attached(), a);
        assert_ne!(sim.reg(regs::addr::SWITCHES1) & regs::switches1::AUTO_CRC, 0);
        // wait_for_vbus returns at once and the fresh Source_Capabilities come in.
        let t0 = sim.time_ns();
        assert_eq!(block_on(d.wait_attached()).ok(), a);
        assert_eq!(sim.time_ns(), t0);
        let caps = source_caps(2, 0, 2);
        sim.partner_sends(&caps);
        assert_eq!(block_on(d.receive(&mut buf)).unwrap(), caps.len());
    }
}

#[test]
fn a_falling_vbus_means_nothing_without_vbus_sense() {
    let sim = Sim::new();
    let mut d = attached(&sim, no_vbus(), CcPin::Cc1);
    sim.set_vbus(false);
    // The status block that brings this message also shows I_VBUSOK with VBUSOK low.
    sim.partner_sends(&source_caps(2, 0, 1));
    let mut buf = [0u8; 30];
    assert_eq!(block_on(d.receive(&mut buf)).unwrap(), 10);
    assert!(d.attached().is_some());
}

#[test]
fn watching_cc_leaves_the_message_path_alone() {
    let sim = Sim::new();
    let mut d = attached_by_cc(&sim, no_vbus(), CcPin::Cc1);
    let t0 = sim.counters().transactions;
    let mut buf = [0u8; 30];
    assert_eq!(run_for(&sim, 200, d.receive(&mut buf)).map(|r| r.is_ok()), None);
    // One Status0 read per cc_poll_us while idle, and no FIFO read among them.
    let looks = sim.counters().transactions - t0;
    assert!((9..=11).contains(&looks), "{looks} looks");
    assert_eq!(sim.counters().rx_empty_reads, 0);
    // An interrupt that came in between a look and the next is still there for the status read.
    sim.partner_sends(&source_caps(2, 0, 1));
    assert_eq!(block_on(d.receive(&mut buf)).unwrap(), 10);
    assert_eq!(d.stats().last_rx_transactions, 1);
    assert_eq!(d.stats().max_rx_transactions, 1);
    sim.partner_sends(&source_caps(5, 1, 1));
    block_on(d.receive(&mut buf)).unwrap();
    assert_eq!(d.stats().last_rx_transactions, 2);
    block_on(d.transmit(&request(0))).unwrap();
    assert_eq!(d.stats().last_tx_transactions, 1);
    assert_eq!(d.stats().last_tx_confirm_transactions, 1);
}

#[test]
fn a_late_int_during_a_look_at_cc_is_not_lost() {
    let sim = Sim::new();
    let mut d = attached_by_cc(&sim, no_vbus(), CcPin::Cc1);
    let caps = source_caps(1, 0, 1);
    let mut buf = [0u8; 30];
    // The message lands inside the Status0 read: INT_N is low after it and the next wait returns at once.
    sim.partner_sends_during_next_transaction(&caps);
    let n = block_on(d.receive(&mut buf)).unwrap();
    assert_eq!(&buf[..n], &caps[..]);
}

#[test]
fn a_message_landing_in_the_first_read_is_kept_by_its_crc() {
    // Without an INT line a status read finds nothing, then the FIFO read right behind it finds the message.
    let sim = Sim::new();
    let mut d = Fusb302::new(sim.i2c(), sim.delay(), NoIntPin, Config::default());
    block_on(d.init()).unwrap();
    sim.attach_source(CcPin::Cc1, RpLevel::Default);
    block_on(d.wait_attached()).unwrap();
    let caps = source_caps(2, 0, 1);
    sim.partner_sends_during_next_transaction(&caps);
    let mut buf = [0u8; 30];
    let n = block_on(d.receive(&mut buf)).unwrap();
    assert_eq!(&buf[..n], &caps[..]);
    assert_eq!(d.stats().rx_race_kept, 1);
    assert_eq!(d.stats().last_rx_transactions, 1);
}

#[test]
fn usbpd_wait_for_vbus_returns_on_the_cc_attach() {
    use usbpd_traits::Driver;
    let sim = Sim::new();
    sim.set_vbus_wired(false);
    let mut d = driver_with(&sim, no_vbus());
    block_on(d.init()).unwrap();
    let t0 = sim.time_ns();
    let ((), ()) = block_on(async {
        join!(Driver::wait_for_vbus(&mut d), async {
            until(&sim, t0 + 30 * MS).await;
            sim.attach_source(CcPin::Cc2, RpLevel::Current3A0);
        })
    });
    assert_eq!(d.attached().map(|a| a.cc), Some(CcPin::Cc2));
    assert!(sim.time_ns() - t0 >= 130 * MS);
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

#[test]
fn a_chip_reset_while_waiting_for_an_attach_is_configured_again() {
    // SINK-3: the supply dips and every register is back at its reset value: the measure block is off, BC_LVL 00.
    for (wired, sense) in [(false, VbusSense::None), (true, VbusSense::Chip)] {
        let sim = Sim::new();
        sim.set_vbus_wired(wired);
        let cfg = Config {
            vbus_sense: sense,
            ..Config::default()
        };
        let mut d = driver_with(&sim, cfg);
        block_on(d.init()).unwrap();
        // Without VBUS sense the reset comes in the middle of the wait, which polls CC; with it, before the wait.
        let t = sim.time_ns() + 500 * MS;
        let reset_and_attach = async {
            if sense == VbusSense::None {
                until(&sim, t).await;
            }
            sim.power_on_reset();
            assert_eq!(sim.reg(regs::addr::POWER), 0x01);
            sim.attach_source(CcPin::Cc2, RpLevel::Default);
        };
        let (a, ()) = block_on(async { join!(d.wait_attached(), reset_and_attach) });
        let a = a.unwrap();
        assert_eq!(a.cc, CcPin::Cc2, "{sense:?}");
        assert_eq!(d.stats().chip_resets, 1, "{sense:?}");
        assert_eq!(sim.reg(regs::addr::POWER), regs::power::ALL);
        assert_ne!(sim.reg(regs::addr::SWITCHES1) & regs::switches1::AUTO_CRC, 0);
    }
}
