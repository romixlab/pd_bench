//! A simulated FUSB302B at register level, for host tests (feature `sim`).
//!
//! [`Sim`] holds the chip and a port partner (a source by default). It hands out an
//! [`I2c`](embedded_hal_async::i2c::I2c) ([`Sim::i2c`]), an INT_N pin with
//! [`Wait`](embedded_hal_async::digital::Wait) ([`Sim::int_pin`]) and a [`DelayNs`] ([`Sim::delay`]), all borrowing
//! the same `Sim`, so a test drives the driver in one future and plays the partner in another (`join`).
//!
//! Modelled from the datasheet (FUSB302B/D Rev. 5): the register map and reset values (Table 16), address
//! auto-increment except on FIFOs (Table 16 note 10), clear-on-read interrupt registers (Tables 35, 36, 39), INT_N
//! low while an unmasked interrupt is set and INT_MASK is clear (Table 3, Table 22), the RX FIFO token format with
//! the CRC after the data (Table 42, §BMC Power Delivery), TX tokens and TXON (Table 41), automatic GoodCRC built
//! from Switches1 (Table 19), automatic retries ending in I_TXSENT or I_RETRYFAIL (Table 35, §PD Automatic Sending
//! Retries), SEND_HARD_RESET with I_HARDSENT, the flush and reset bits, BC_LVL of the measured CC pin (Table 37) and
//! VBUSOK (or a board whose VBUS pin isn't wired, [`Sim::set_vbus_wired`]), ACTIVITY while the partner signals
//! ([`Sim::set_cc_activity`]). Not modelled: toggle, the MDAC comparator, VCONN, timing on the wire. The received GoodCRC of our own TX
//! lands in the RX FIFO like any packet, as the Linux tcpm fusb302 driver expects of the real chip.
//!
//! Bus semantics follow embedded-hal: adjacent operations of the same kind in one transaction are merged (one
//! write, one read), a write after a read is a repeated start with a new register address.

use core::cell::RefCell;
use core::future::{Future, poll_fn};
use core::task::{Poll, Waker};

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::digital::Wait;
use embedded_hal_async::i2c::{self, ErrorKind, ErrorType, I2c, NoAcknowledgeSource, Operation, SevenBitAddress};

use crate::crc::crc32;
use crate::driver::{CcPin, RpLevel};
use crate::regs::{self, addr};

const LOG: usize = 16;

/// A message seen on the wire: header + data objects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WireMessage {
    bytes: [u8; 30],
    len: u8,
}

impl WireMessage {
    fn new(bytes: &[u8]) -> Self {
        let mut m = WireMessage {
            bytes: [0; 30],
            len: bytes.len() as u8,
        };
        m.bytes[..bytes.len()].copy_from_slice(bytes);
        m
    }

    /// Header and data objects.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..self.len as usize]
    }

    /// The 16-bit message header.
    pub fn header(&self) -> u16 {
        u16::from_le_bytes([self.bytes[0], self.bytes[1]])
    }
}

/// Fixed-size log, oldest dropped first.
#[derive(Debug, Clone, Copy)]
struct Log {
    items: [WireMessage; LOG],
    start: usize,
    len: usize,
}

impl Log {
    const fn new() -> Self {
        Log {
            items: [WireMessage { bytes: [0; 30], len: 0 }; LOG],
            start: 0,
            len: 0,
        }
    }

    fn push(&mut self, m: WireMessage) {
        if self.len == LOG {
            self.start = (self.start + 1) % LOG;
            self.len -= 1;
        }
        self.items[(self.start + self.len) % LOG] = m;
        self.len += 1;
    }

    fn pop(&mut self) -> Option<WireMessage> {
        if self.len == 0 {
            return None;
        }
        let m = self.items[self.start];
        self.start = (self.start + 1) % LOG;
        self.len -= 1;
        Some(m)
    }
}

/// What the simulated chip did, for assertions.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct SimCounters {
    /// I2C transactions addressed to the chip (a `write`, `read` or `write_read` counts as one).
    pub transactions: u32,
    /// Messages the chip transmitted (TXON or TX_START with a well-formed FIFO).
    pub tx_messages: u32,
    /// TX FIFO contents that were not SOP x3, SOP2, PACKSYM n, n bytes, JAM_CRC, EOP, TXOFF.
    pub tx_malformed: u32,
    /// GoodCRCs the chip sent automatically.
    pub goodcrc_sent: u32,
    /// Hard Reset ordered sets the chip sent.
    pub hard_resets_sent: u32,
    /// Packets the partner sent that the chip ignored (AUTO_CRC off, no BMC driver on the partner's CC pin, or RX FIFO
    /// full).
    pub rx_ignored: u32,
    /// Reads of the RX FIFO while it was empty.
    pub rx_empty_reads: u32,
    /// Writes to registers outside 0x02..=0x10 and 0x43.
    pub bad_writes: u32,
}

/// Port partner behaviour.
#[derive(Debug, Clone, Copy)]
struct Partner {
    cc: Option<CcPin>,
    rp: RpLevel,
    /// Rp on `cc`; off while the source pulls it, or for a moment.
    rp_on: bool,
    vbus: bool,
    /// The chip's VBUS pin sees VBUS. Not wired: VBUSOK stays 0 and I_VBUSOK never comes.
    vbus_wired: bool,
    /// BMC signalling on `cc`: ACTIVITY set, BC_LVL at the low half of the swing.
    activity: bool,
    /// Answer our transmissions with GoodCRC.
    acks: bool,
    /// Specification Revision in the partner's GoodCRC header.
    revision: u8,
}

struct State {
    regs: [u8; 0x11],
    interrupta: u8,
    interruptb: u8,
    interrupt: u8,
    status0a: u8,
    status1a: u8,
    crc_chk: bool,
    rx: [u8; regs::RX_FIFO_SIZE],
    rx_start: usize,
    rx_len: usize,
    tx: [u8; regs::TX_FIFO_SIZE],
    tx_len: usize,
    tx_overflow: bool,
    partner: Partner,
    sent: Log,
    goodcrcs: Log,
    counters: SimCounters,
    /// Delivered to the RX FIFO right after the first read operation of the next transaction.
    inject_mid_txn: Option<WireMessage>,
    /// Successful transactions left before one fails.
    fail_after: Option<u32>,
    device_id: u8,
    /// What a read of the empty RX FIFO returns.
    empty_fifo_byte: u8,
    time_ns: u64,
    waker: Option<Waker>,
}

impl State {
    fn new() -> Self {
        State {
            regs: regs::RESET_VALUES,
            interrupta: 0,
            interruptb: 0,
            interrupt: 0,
            status0a: 0,
            status1a: 0,
            crc_chk: false,
            rx: [0; regs::RX_FIFO_SIZE],
            rx_start: 0,
            rx_len: 0,
            tx: [0; regs::TX_FIFO_SIZE],
            tx_len: 0,
            tx_overflow: false,
            partner: Partner {
                cc: None,
                rp: RpLevel::Default,
                rp_on: false,
                vbus: false,
                vbus_wired: true,
                activity: false,
                acks: true,
                revision: 2,
            },
            sent: Log::new(),
            goodcrcs: Log::new(),
            counters: SimCounters::default(),
            inject_mid_txn: None,
            fail_after: None,
            device_id: 0x91,
            empty_fifo_byte: 0,
            time_ns: 0,
            waker: None,
        }
    }

    fn wake(&mut self) {
        if let Some(w) = self.waker.take() {
            w.wake();
        }
    }

    /// SW_RES (Table 28): registers to their defaults, FIFOs and interrupts cleared. The partner stays.
    fn sw_reset(&mut self) {
        self.regs = regs::RESET_VALUES;
        self.regs[addr::DEVICE_ID as usize] = self.device_id;
        self.interrupta = 0;
        self.interruptb = 0;
        self.interrupt = 0;
        self.status0a = 0;
        self.status1a = 0;
        self.crc_chk = false;
        self.rx_len = 0;
        self.tx_len = 0;
        self.tx_overflow = false;
    }

    fn int_low(&self) -> bool {
        let r = &self.regs;
        r[addr::CONTROL0 as usize] & regs::control0::INT_MASK == 0
            && (self.interrupt & !r[addr::MASK as usize] != 0
                || self.interrupta & !r[addr::MASKA as usize] != 0
                || self.interruptb & !r[addr::MASKB as usize] != 0)
    }

    fn bc_lvl(&self) -> u8 {
        let sw0 = self.regs[addr::SWITCHES0 as usize];
        let measured = if sw0 & regs::switches0::MEAS_CC1 != 0 {
            Some(CcPin::Cc1)
        } else if sw0 & regs::switches0::MEAS_CC2 != 0 {
            Some(CcPin::Cc2)
        } else {
            None
        };
        if self.regs[addr::POWER as usize] & regs::power::PWR2 == 0
            || measured.is_none()
            || measured != self.partner.cc
            || !self.partner.rp_on
            || self.partner.activity
        {
            return 0;
        }
        match self.partner.rp {
            RpLevel::Default => 1,
            RpLevel::Current1A5 => 2,
            RpLevel::Current3A0 => 3,
        }
    }

    /// Change what the measured CC pin shows; I_BC_LVL when BC_LVL moved (Table 39).
    fn change_cc(&mut self, f: impl FnOnce(&mut Self)) {
        let before = self.bc_lvl();
        f(self);
        if self.bc_lvl() != before {
            self.interrupt |= regs::interrupt::I_BC_LVL;
        }
        self.wake();
    }

    fn vbus_ok(&self) -> bool {
        self.partner.vbus && self.partner.vbus_wired
    }

    /// VBUS moves; I_VBUSOK when the chip sees it pass vVBUSthr.
    fn set_vbus(&mut self, on: bool) {
        let before = self.vbus_ok();
        self.partner.vbus = on;
        if self.vbus_ok() != before {
            self.interrupt |= regs::interrupt::I_VBUSOK;
        }
        self.wake();
    }

    fn read_reg(&mut self, a: u8) -> u8 {
        use regs::{status0, status1};
        match a {
            0x01..=0x10 => self.regs[a as usize],
            addr::STATUS0A => self.status0a,
            addr::STATUS1A => self.status1a,
            addr::INTERRUPTA => core::mem::take(&mut self.interrupta),
            addr::INTERRUPTB => core::mem::take(&mut self.interruptb),
            addr::STATUS0 => {
                let mut v = self.bc_lvl();
                if self.vbus_ok() {
                    v |= status0::VBUSOK;
                }
                if self.partner.activity {
                    v |= status0::ACTIVITY;
                }
                if self.crc_chk {
                    v |= status0::CRC_CHK;
                }
                v
            }
            addr::STATUS1 => {
                let mut v = 0;
                if self.rx_len == 0 {
                    v |= status1::RX_EMPTY;
                }
                if self.rx_len == self.rx.len() {
                    v |= status1::RX_FULL;
                }
                if self.tx_len == 0 {
                    v |= status1::TX_EMPTY;
                }
                if self.tx_len == self.tx.len() {
                    v |= status1::TX_FULL;
                }
                v
            }
            addr::INTERRUPT => core::mem::take(&mut self.interrupt),
            addr::FIFOS => {
                if self.rx_len == 0 {
                    self.counters.rx_empty_reads += 1;
                    return self.empty_fifo_byte;
                }
                let b = self.rx[self.rx_start];
                self.rx_start = (self.rx_start + 1) % self.rx.len();
                self.rx_len -= 1;
                b
            }
            _ => 0,
        }
    }

    fn write_reg(&mut self, a: u8, v: u8) {
        use regs::{control0, control1, control3, reset};
        match a {
            addr::CONTROL0 => {
                self.regs[a as usize] = v & !(control0::TX_FLUSH | control0::TX_START);
                if v & control0::TX_FLUSH != 0 {
                    self.tx_len = 0;
                    self.tx_overflow = false;
                }
                if v & control0::TX_START != 0 {
                    self.start_tx();
                }
            }
            addr::CONTROL1 => {
                self.regs[a as usize] = v & !control1::RX_FLUSH;
                if v & control1::RX_FLUSH != 0 {
                    self.rx_len = 0;
                }
            }
            addr::CONTROL3 => {
                self.regs[a as usize] = v & !control3::SEND_HARD_RESET;
                if v & control3::SEND_HARD_RESET != 0 {
                    self.counters.hard_resets_sent += 1;
                    self.status0a &= !(regs::status0a::RETRYFAIL | regs::status0a::SOFTFAIL);
                    self.interrupta |= regs::interrupta::I_HARDSENT;
                }
            }
            addr::RESET => {
                if v & reset::SW_RES != 0 {
                    self.sw_reset();
                }
                // PD_RESET resets the PD state machines only: nothing to model beyond them being idle.
            }
            addr::SWITCHES0 => self.change_cc(|s| s.regs[a as usize] = v),
            0x03..=0x10 => self.regs[a as usize] = v,
            addr::FIFOS => {
                if v == regs::tx_token::TXON {
                    self.start_tx();
                } else if self.tx_len < self.tx.len() {
                    self.tx[self.tx_len] = v;
                    self.tx_len += 1;
                } else {
                    self.tx_overflow = true;
                }
            }
            _ => self.counters.bad_writes += 1,
        }
        self.wake();
    }

    /// Run the TX FIFO through the BMC transmitter.
    fn start_tx(&mut self) {
        use regs::tx_token::*;
        let t = &self.tx[..self.tx_len];
        let ok = t.len() >= 6
            && t[..4] == [SOP1, SOP1, SOP1, SOP2]
            && t[4] & 0xE0 == PACKSYM
            && (2..=30).contains(&((t[4] & 0x1F) as usize))
            && t.len() == 5 + (t[4] & 0x1F) as usize + 3
            && t[t.len() - 3..] == [JAM_CRC, EOP, TXOFF]
            && !self.tx_overflow;
        self.status0a &= !(regs::status0a::RETRYFAIL | regs::status0a::SOFTFAIL);
        if !ok {
            self.counters.tx_malformed += 1;
            self.tx_len = 0;
            self.tx_overflow = false;
            return;
        }
        let n = (t[4] & 0x1F) as usize;
        let msg = WireMessage::new(&t[5..5 + n]);
        self.tx_len = 0;
        self.counters.tx_messages += 1;
        self.sent.push(msg);
        let sw1 = self.regs[addr::SWITCHES1 as usize];
        let on_partner_cc = match self.partner.cc {
            Some(CcPin::Cc1) => sw1 & regs::switches1::TXCC1 != 0,
            Some(CcPin::Cc2) => sw1 & regs::switches1::TXCC2 != 0,
            None => false,
        };
        if self.partner.acks && on_partner_cc {
            // The partner's GoodCRC: same MessageID, its own roles (source, DFP) and revision.
            let id = (msg.header() >> 9) & 0x7;
            let header: u16 = 0x0001 | (u16::from(self.partner.revision) << 6) | (1 << 5) | (1 << 8) | (id << 9);
            self.push_rx(&header.to_le_bytes());
            self.interrupta |= regs::interrupta::I_TXSENT;
        } else {
            // All N_RETRIES retries went unanswered (Table 25, Table 35).
            self.status0a |= regs::status0a::RETRYFAIL;
            self.interrupta |= regs::interrupta::I_RETRYFAIL;
        }
        self.wake();
    }

    /// A good packet into the RX FIFO: SOP token, bytes, CRC (Table 42, §BMC Power Delivery).
    fn push_rx(&mut self, bytes: &[u8]) -> bool {
        let need = 1 + bytes.len() + 4;
        if self.rx.len() - self.rx_len < need {
            self.counters.rx_ignored += 1;
            self.interrupt |= regs::interrupt::I_ALERT;
            return false;
        }
        let crc = crc32(bytes).to_le_bytes();
        let cap = self.rx.len();
        let put = |s: &mut Self, b: u8| {
            let i = (s.rx_start + s.rx_len) % cap;
            s.rx[i] = b;
            s.rx_len += 1;
        };
        put(self, regs::rx_token::SOP | 0x1F);
        for &b in bytes {
            put(self, b);
        }
        for b in crc {
            put(self, b);
        }
        self.status1a = (self.status1a & regs::status1a::TOGSS_MASK) | 1; // RXSOP
        self.crc_chk = true;
        self.interrupt |= regs::interrupt::I_CRC_CHK;
        true
    }

    /// The partner sends an SOP message to the chip.
    fn partner_sends(&mut self, msg: WireMessage) {
        let sw1 = self.regs[addr::SWITCHES1 as usize];
        let listening = match self.partner.cc {
            Some(CcPin::Cc1) => sw1 & regs::switches1::TXCC1 != 0,
            Some(CcPin::Cc2) => sw1 & regs::switches1::TXCC2 != 0,
            None => false,
        };
        // Without AUTO_CRC nobody acknowledges: the source retries and gives up, nothing reaches us usefully.
        if !listening || sw1 & regs::switches1::AUTO_CRC == 0 {
            self.counters.rx_ignored += 1;
            self.wake();
            return;
        }
        if !self.push_rx(msg.bytes()) {
            self.wake();
            return;
        }
        // Automatic GoodCRC from Switches1 (Table 19), MessageID of the received message.
        let id = (msg.header() >> 9) & 0x7;
        let sw1 = u16::from(sw1);
        let header: u16 = 0x0001
            | (((sw1 >> 4) & 1) << 5) // DATAROLE
            | (((sw1 >> 5) & 0b11) << 6) // SPECREV
            | (((sw1 >> 7) & 1) << 8) // POWERROLE
            | (id << 9);
        self.goodcrcs.push(WireMessage::new(&header.to_le_bytes()));
        self.counters.goodcrc_sent += 1;
        self.interruptb |= regs::interruptb::I_GCRCSENT;
        self.wake();
    }
}

/// The simulated FUSB302B and its port partner.
pub struct Sim {
    st: RefCell<State>,
}

impl Default for Sim {
    fn default() -> Self {
        Self::new()
    }
}

impl Sim {
    /// A powered-up chip (registers at reset values, Device ID 0x91: version B, revision B) with nothing attached.
    pub fn new() -> Self {
        let s = Sim {
            st: RefCell::new(State::new()),
        };
        s.st.borrow_mut().sw_reset();
        s
    }

    /// The I2C bus to the chip at [`regs::DEFAULT_ADDRESS`].
    pub fn i2c(&self) -> SimI2c<'_> {
        SimI2c { sim: self }
    }

    /// The INT_N pin.
    pub fn int_pin(&self) -> SimIntPin<'_> {
        SimIntPin { sim: self }
    }

    /// A delay that advances the simulated time and yields once.
    pub fn delay(&self) -> SimDelay<'_> {
        SimDelay { sim: self }
    }

    fn with<R>(&self, f: impl FnOnce(&mut State) -> R) -> R {
        f(&mut self.st.borrow_mut())
    }

    /// Change the Device ID the chip reports (Table 17), e.g. to test a wrong one.
    pub fn set_device_id(&self, id: u8) {
        self.with(|s| {
            s.device_id = id;
            s.regs[addr::DEVICE_ID as usize] = id;
        })
    }

    /// What a read of the empty RX FIFO returns (default 0; the datasheet doesn't say).
    pub fn set_empty_fifo_byte(&self, byte: u8) {
        self.with(|s| s.empty_fifo_byte = byte)
    }

    /// A board that wires the chip's VBUS pin (default) or one that doesn't: VBUSOK then stays 0 whatever VBUS does.
    pub fn set_vbus_wired(&self, wired: bool) {
        self.with(|s| s.partner.vbus_wired = wired)
    }

    /// A source attaches: Rp on `cc` (BC_LVL per `rp`, Table 5) and VBUS up (VBUSOK, I_VBUSOK).
    pub fn attach_source(&self, cc: CcPin, rp: RpLevel) {
        self.with(|s| {
            s.change_cc(|s| {
                s.partner.cc = Some(cc);
                s.partner.rp = rp;
                s.partner.rp_on = true;
            });
            s.set_vbus(true);
        })
    }

    /// The source goes away: VBUS down (I_VBUSOK), no Rp.
    pub fn detach(&self) {
        self.with(|s| {
            s.change_cc(|s| {
                s.partner.cc = None;
                s.partner.rp_on = false;
            });
            s.set_vbus(false);
        })
    }

    /// VBUS alone moves, Rp stays: what a Hard Reset does.
    pub fn set_vbus(&self, on: bool) {
        self.with(|s| s.set_vbus(on))
    }

    /// Rp alone comes or goes, on the CC pin the source was attached on; VBUS stays.
    pub fn set_rp(&self, on: bool) {
        self.with(|s| s.change_cc(|s| s.partner.rp_on = on))
    }

    /// The partner signals on CC or stops: ACTIVITY set, and BC_LVL at the low half of the BMC swing (Table 37).
    pub fn set_cc_activity(&self, on: bool) {
        self.with(|s| s.change_cc(|s| s.partner.activity = on))
    }

    /// Whether the partner answers our messages with GoodCRC (default yes). No: the chip's retries run out and it
    /// raises I_RETRYFAIL.
    pub fn set_partner_acks(&self, acks: bool) {
        self.with(|s| s.partner.acks = acks)
    }

    /// The Specification Revision bits (0, 1, 2) in the partner's GoodCRC.
    pub fn set_partner_revision(&self, rev: u8) {
        self.with(|s| s.partner.revision = rev & 0b11)
    }

    /// The partner sends an SOP message (header + data objects). The chip acknowledges it if AUTO_CRC is on and its
    /// BMC driver is on the partner's CC pin, puts it into the RX FIFO and raises I_CRC_CHK.
    pub fn partner_sends(&self, msg: &[u8]) {
        assert!((2..=30).contains(&msg.len()), "a PD message is 2..=30 bytes");
        self.with(|s| s.partner_sends(WireMessage::new(msg)))
    }

    /// Like [`partner_sends`](Self::partner_sends), but the message arrives in the middle of the next I2C
    /// transaction, right after its first read operation (a race with a speculative FIFO read).
    pub fn partner_sends_during_next_transaction(&self, msg: &[u8]) {
        self.with(|s| s.inject_mid_txn = Some(WireMessage::new(msg)))
    }

    /// The partner sends Hard Reset signalling (I_HARDRST, Status0a HARDRST; Tables 33, 35).
    pub fn partner_hard_reset(&self) {
        self.with(|s| {
            s.status0a |= regs::status0a::HARDRST;
            s.interrupta |= regs::interrupta::I_HARDRST;
            s.wake();
        })
    }

    /// The chip loses its supply for a moment and starts over (§Power Up, Initialization and Reset): every register
    /// back to its reset value, both FIFOs and all interrupts cleared, as SW_RES does (Table 28). What the partner
    /// does on CC and VBUS stays.
    pub fn power_on_reset(&self) {
        self.with(|s| s.change_cc(|s| s.sw_reset()))
    }

    /// Let `skip` transactions through, then fail one with a NACK.
    pub fn fail_transaction_after(&self, skip: u32) {
        self.with(|s| s.fail_after = Some(skip))
    }

    /// Oldest message the chip transmitted that the test has not taken yet.
    pub fn take_sent(&self) -> Option<WireMessage> {
        self.with(|s| s.sent.pop())
    }

    /// Oldest automatic GoodCRC the chip sent that the test has not taken yet.
    pub fn take_goodcrc(&self) -> Option<WireMessage> {
        self.with(|s| s.goodcrcs.pop())
    }

    /// What the chip did.
    pub fn counters(&self) -> SimCounters {
        self.with(|s| s.counters)
    }

    /// INT_N is low.
    pub fn int_low(&self) -> bool {
        self.with(|s| s.int_low())
    }

    /// A register as the chip holds it (0x01..=0x10), without side effects.
    pub fn reg(&self, a: u8) -> u8 {
        self.with(|s| s.regs.get(a as usize).copied().unwrap_or(0))
    }

    /// Bytes in the RX FIFO.
    pub fn rx_fifo_len(&self) -> usize {
        self.with(|s| s.rx_len)
    }

    /// Simulated time in ns, advanced by [`SimDelay`].
    pub fn time_ns(&self) -> u64 {
        self.with(|s| s.time_ns)
    }

    fn transaction(&self, address: u8, ops: &mut [Operation<'_>]) -> Result<(), SimError> {
        let mut s = self.st.borrow_mut();
        s.counters.transactions += 1;
        match s.fail_after {
            Some(0) => {
                s.fail_after = None;
                return Err(SimError::Nack);
            }
            Some(n) => s.fail_after = Some(n - 1),
            None => {}
        }
        if address != regs::DEFAULT_ADDRESS {
            return Err(SimError::Nack);
        }
        let mut ptr: Option<u8> = None;
        let mut prev_write = false;
        let mut reads = 0;
        for op in ops.iter_mut() {
            match op {
                Operation::Write(bytes) => {
                    for (i, &b) in bytes.iter().enumerate() {
                        // A new write segment (first op or after a read) starts with the register address.
                        if i == 0 && !prev_write {
                            ptr = Some(b);
                            continue;
                        }
                        let Some(a) = ptr else { continue };
                        s.write_reg(a, b);
                        if a != addr::FIFOS {
                            ptr = Some(a.wrapping_add(1));
                        }
                    }
                    if !bytes.is_empty() || prev_write {
                        prev_write = true;
                    }
                }
                Operation::Read(buf) => {
                    let Some(mut a) = ptr else { return Err(SimError::Nack) };
                    for b in buf.iter_mut() {
                        *b = s.read_reg(a);
                        if a != addr::FIFOS {
                            a = a.wrapping_add(1);
                        }
                    }
                    ptr = Some(a);
                    prev_write = false;
                    reads += 1;
                    if reads == 1
                        && let Some(m) = s.inject_mid_txn.take()
                    {
                        s.partner_sends(m);
                    }
                }
            }
        }
        s.wake();
        Ok(())
    }
}

/// Bus error of the simulator.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SimError {
    /// Wrong address or an injected failure.
    Nack,
}

impl i2c::Error for SimError {
    fn kind(&self) -> ErrorKind {
        ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address)
    }
}

/// I2C bus to the simulated chip.
pub struct SimI2c<'a> {
    sim: &'a Sim,
}

impl ErrorType for SimI2c<'_> {
    type Error = SimError;
}

impl I2c<SevenBitAddress> for SimI2c<'_> {
    async fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Self::Error> {
        self.sim.transaction(address, operations)
    }
}

/// INT_N of the simulated chip.
pub struct SimIntPin<'a> {
    sim: &'a Sim,
}

impl embedded_hal::digital::ErrorType for SimIntPin<'_> {
    type Error = core::convert::Infallible;
}

impl SimIntPin<'_> {
    fn wait_until(&mut self, low: bool) -> impl Future<Output = Result<(), core::convert::Infallible>> + '_ {
        poll_fn(move |cx| {
            let mut s = self.sim.st.borrow_mut();
            if s.int_low() == low {
                Poll::Ready(Ok(()))
            } else {
                s.waker = Some(cx.waker().clone());
                Poll::Pending
            }
        })
    }
}

impl Wait for SimIntPin<'_> {
    async fn wait_for_high(&mut self) -> Result<(), Self::Error> {
        self.wait_until(false).await
    }

    async fn wait_for_low(&mut self) -> Result<(), Self::Error> {
        self.wait_until(true).await
    }

    async fn wait_for_rising_edge(&mut self) -> Result<(), Self::Error> {
        self.wait_until(true).await?;
        self.wait_until(false).await
    }

    async fn wait_for_falling_edge(&mut self) -> Result<(), Self::Error> {
        self.wait_until(false).await?;
        self.wait_until(true).await
    }

    async fn wait_for_any_edge(&mut self) -> Result<(), Self::Error> {
        let now = self.sim.int_low();
        self.wait_until(!now).await
    }
}

/// Delay that advances the simulated clock and yields once, so the partner's future gets to run.
pub struct SimDelay<'a> {
    sim: &'a Sim,
}

impl DelayNs for SimDelay<'_> {
    async fn delay_ns(&mut self, ns: u32) {
        self.sim.with(|s| s.time_ns += u64::from(ns));
        let mut yielded = false;
        poll_fn(|cx| {
            if yielded {
                Poll::Ready(())
            } else {
                yielded = true;
                cx.waker().wake_by_ref();
                Poll::Pending
            }
        })
        .await
    }
}
