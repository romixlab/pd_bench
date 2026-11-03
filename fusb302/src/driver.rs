//! The driver: init, Type-C attach as a sink, PD receive and transmit in batched I2C transactions.

use embassy_futures::select::{Either, select};
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::{I2c, Operation};

use crate::crc::crc32;
use crate::int::InterruptLine;
use crate::regs::{self, addr};

/// Largest PD message the FIFOs carry: header + 7 data objects (Table 41, PACKSYM: "N cannot be greater than 30").
pub const MAX_MESSAGE_LEN: usize = 30;

/// Status block 0x3C-0x42 (Status0a .. Interrupt), read in one go with address auto-increment (Figure 15).
const STATUS_LEN: usize = 7;
/// Shortest packet in the RX FIFO: SOP token, 2 header bytes, 4 CRC bytes (Table 42; §BMC Power Delivery: the CRC
/// follows the data).
const MIN_PACKET_LEN: usize = 7;
/// Longest packet in the RX FIFO.
const MAX_PACKET_LEN: usize = MIN_PACKET_LEN - 2 + MAX_MESSAGE_LEN;
/// Ride-along register writes cover at most 0x02..=0x10.
const WRITE_BUF: usize = 1 + 0x10 - 0x02 + 1;
/// Upper bound on INT wake-ups while waiting for one TX or hard reset to finish.
const MAX_WAKES: u32 = 64;
/// While waiting for an attach: how often to look for a chip reset ([`Fusb302::wait_attached`]).
const CONFIG_CHECK_US: u32 = 1_000_000;

/// Errors of the driver's own API ([`Fusb302::init`], [`Fusb302::attach`], ...).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E> {
    /// The I2C bus failed.
    I2c(E),
    /// Device ID read back with a version code that is not 1xxx (Table 17): no FUSB302 at this address.
    UnknownDevice(u8),
    /// Neither CC pin sees a source's Rp.
    NoCc,
}

impl<E> From<E> for Error<E> {
    fn from(e: E) -> Self {
        Error::I2c(e)
    }
}

/// Port power role, used in the automatic GoodCRC header (Table 19 POWERROLE).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PowerRole {
    /// Sink.
    Sink,
    /// Source.
    Source,
}

/// Port data role, used in the automatic GoodCRC header (Table 19 DATAROLE).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DataRole {
    /// UFP (device).
    Ufp,
    /// DFP (host).
    Dfp,
}

/// PD Specification Revision as coded in the message header bits 7:6 and in Switches1 SPECREV (Table 19).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SpecRevision {
    /// 00: Revision 1.0.
    Rev1 = 0,
    /// 01: Revision 2.0.
    Rev2 = 1,
    /// 10: Revision 3.x. Table 19 marks 10 "Do Not Use"; it only goes into the GoodCRC header, which USB PD 3.2
    /// §6.2.1.1.5 lets carry 01 or 10 for a 3.x message. [`GoodCrcRevision::Fixed`]`(Rev2)` avoids it.
    Rev3 = 2,
}

impl SpecRevision {
    fn from_bits(bits: u8) -> Option<Self> {
        match bits & 0b11 {
            0 => Some(Self::Rev1),
            1 => Some(Self::Rev2),
            2 => Some(Self::Rev3),
            _ => None,
        }
    }
}

/// What Specification Revision the chip puts into its automatic GoodCRC (Table 19 SPECREV).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum GoodCrcRevision {
    /// The revision of the last message received from the port partner: before a contract the partner's own, after
    /// it the negotiated one. USB PD 3.2 §6.2.1.1.5: a GoodCRC answers a 2.0 message with 01, a 3.x one with 01 or 10.
    FollowPartner,
    /// Always this revision.
    Fixed(SpecRevision),
}

/// What tells the driver a source is attached.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum VbusSense {
    /// The chip's VBUS pin: VBUSOK (Table 37) is the attach and the detach (Table 5, Figure 7). Needs no I2C traffic
    /// while waiting.
    Chip,
    /// The VBUS pin carries nothing useful (a board that ties it to GND): attach and detach come from CC alone. An Rp
    /// seen on one CC pin for [`Config::cc_debounce_us`] is the attach, Rp gone from it for
    /// [`Config::pd_debounce_us`] the detach. The driver polls: BC_LVL only speaks for the measured pin, and I_BC_LVL
    /// also fires on PD signalling, which would start FIFO reads in the middle of a packet.
    None,
}

/// Driver settings. Nothing here is board specific beyond the I2C address.
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// 7-bit I2C address, [`regs::DEFAULT_ADDRESS`] (0x22) for the common parts (Table 15).
    pub address: u8,
    /// Where attach and detach come from.
    pub vbus_sense: VbusSense,
    /// Power role in the GoodCRC header.
    pub power_role: PowerRole,
    /// Data role in the GoodCRC header.
    pub data_role: DataRole,
    /// Revision in the GoodCRC header.
    pub goodcrc_revision: GoodCrcRevision,
    /// Hardware retries per message (N_RETRIES, Table 25), 0..=3. `None`: follow the link revision, nRetryCount =
    /// 3 for PD 2.0 and 2 for PD 3.x (USB PD 3.2 Table 6.70).
    pub retries: Option<u8>,
    /// Read the first RX FIFO bytes in the same transaction as the status block, before knowing a message is
    /// there: a message that fits [`speculative_read_len`](Self::speculative_read_len) then takes 1 transaction, a
    /// longer one 2, instead of 2 and 3. Off: the FIFO is read only after the status block said it is not empty.
    pub speculative_fifo_read: bool,
    /// RX FIFO bytes of the first read, 7..=35 (a value outside is taken as the nearest end). A packet is 7 + 4 per
    /// data object: 15, the default, takes a Source_Capabilities with 2 PDOs in one go. Over 7, every shorter
    /// message reads past its end: into the next packet, kept for the next message, or into an empty FIFO
    /// (FUSB-9 still has to show what that returns on the chip; 7 never does it for a message that is there).
    /// [`first_transaction_read_len`](Self::first_transaction_read_len) says what the I2C bus must carry.
    pub speculative_read_len: u8,
    /// Check each received message's CRC in software too. Bytes read speculatively from a FIFO that the status
    /// block called empty (a message that arrived during the read) are only kept when this check passes.
    pub check_crc: bool,
    /// Hand received GoodCRC messages to the caller. Off (the default): the chip already matched them to our TX
    /// (I_TXSENT, Table 35) and the driver drops them.
    pub deliver_good_crc: bool,
    /// Poll period without an INT_N line, and the timeout tick while a TX or hard reset is in flight, in us.
    pub poll_interval_us: u32,
    /// Settling time after switching the measure block to the other CC pin, before reading BC_LVL (Table 37: "the
    /// software must measure these at an appropriate time"), in us.
    pub cc_settle_us: u32,
    /// [`VbusSense::None`]: how long an Rp must stay on one CC pin to count as attached, in us. tCCDebounce is 100 to
    /// 200 ms (USB Type-C 2.0 Table 4-31); only delays count, so the time on the bus comes on top.
    pub cc_debounce_us: u32,
    /// [`VbusSense::None`]: how long Rp must stay away to count as detached, in us. tPDDebounce is 10 to 20 ms (USB
    /// Type-C 2.0 Table 4-31), and PD traffic can look like no Rp for up to that long (§4.5.2.2.4.2).
    pub pd_debounce_us: u32,
    /// [`VbusSense::None`]: period of the look at CC, in us: at both pins while unattached (2 transactions), at the
    /// attached pin while [`receive`](Fusb302::receive) waits (1 transaction, Status0 alone).
    pub cc_poll_us: u32,
    /// Wait after SW_RES before the first access, in us.
    pub reset_settle_us: u32,
    /// Give up on a TX that has neither I_TXSENT nor I_RETRYFAIL after this long, in us.
    pub tx_timeout_us: u32,
    /// Give up on a hard reset without I_HARDSENT after this long, in us (tHardResetComplete is 5 ms, Table 12).
    pub hard_reset_timeout_us: u32,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            address: regs::DEFAULT_ADDRESS,
            vbus_sense: VbusSense::Chip,
            power_role: PowerRole::Sink,
            data_role: DataRole::Ufp,
            goodcrc_revision: GoodCrcRevision::FollowPartner,
            retries: None,
            speculative_fifo_read: true,
            speculative_read_len: 15,
            check_crc: true,
            deliver_good_crc: false,
            poll_interval_us: 1_000,
            cc_settle_us: 1_000,
            cc_debounce_us: 100_000,
            pd_debounce_us: 20_000,
            cc_poll_us: 20_000,
            reset_settle_us: 1_000,
            tx_timeout_us: 20_000,
            hard_reset_timeout_us: 10_000,
        }
    }
}

impl Config {
    /// Bytes the first transaction of a message reads in all (status block, RX FIFO, Status1), for checking a bus
    /// with a limit per transaction (`max_read_len` of a ww_i2c device).
    pub fn first_transaction_read_len(&self) -> usize {
        STATUS_LEN + self.first_read_len() + 1
    }

    fn first_read_len(&self) -> usize {
        (self.speculative_read_len as usize).clamp(MIN_PACKET_LEN, MAX_PACKET_LEN)
    }
}

/// CC pin carrying PD after attach.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CcPin {
    /// CC1.
    Cc1,
    /// CC2.
    Cc2,
}

/// Source current advertised by its Rp, from BC_LVL as a sink sees it (Table 5, Table 37).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RpLevel {
    /// BC_LVL 01: vRd-USB, default USB power.
    Default,
    /// BC_LVL 10: vRd-1.5, 1.5 A.
    Current1A5,
    /// BC_LVL 11: vRd-3.0, 3 A.
    Current3A0,
}

/// Result of [`Fusb302::attach`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Attach {
    /// The CC pin with the source's Rp, now used for BMC.
    pub cc: CcPin,
    /// What that Rp advertises.
    pub rp: RpLevel,
}

/// Last status block read (Tables 33, 34, 37, 38).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Status {
    /// Status0a (0x3C).
    pub status0a: u8,
    /// Status1a (0x3D).
    pub status1a: u8,
    /// Status0 (0x40).
    pub status0: u8,
    /// Status1 (0x41).
    pub status1: u8,
}

impl Status {
    /// VBUS above vVBUSthr (Table 37 VBUSOK). Means nothing with [`VbusSense::None`].
    pub fn vbus_ok(&self) -> bool {
        self.status0 & regs::status0::VBUSOK != 0
    }

    /// RX FIFO empty (Table 38 RX_EMPTY).
    pub fn rx_empty(&self) -> bool {
        self.status1 & regs::status1::RX_EMPTY != 0
    }
}

/// I2C transaction counters, to hold the driver to its budget: a received message costs at most 2 transactions, a
/// transmitted one exactly 1 to put it on the wire.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Stats {
    /// Every I2C transaction since the counters were reset.
    pub transactions: u32,
    /// Messages handed to the caller.
    pub rx_messages: u32,
    /// Transactions that read the last received message: the status read that found it plus the FIFO reads.
    pub last_rx_transactions: u8,
    /// Highest `last_rx_transactions` seen.
    pub max_rx_transactions: u8,
    /// Messages put on the wire.
    pub tx_messages: u32,
    /// Transactions to put the last message on the wire (one FIFO write).
    pub last_tx_transactions: u8,
    /// Highest `last_tx_transactions` seen.
    pub max_tx_transactions: u8,
    /// Status reads after the last TX until its outcome (I_TXSENT, I_RETRYFAIL, ...) was known. They also drain the
    /// GoodCRC from the RX FIFO and anything the partner sent meanwhile.
    pub last_tx_confirm_transactions: u8,
    /// Received GoodCRC messages dropped (see [`Config::deliver_good_crc`]).
    pub rx_good_crc: u32,
    /// Messages whose software CRC did not match although the status block said the FIFO held them.
    pub rx_crc_mismatch: u32,
    /// RX FIFO contents that did not start with an SOP token: flushed.
    pub rx_desync: u32,
    /// Messages that arrived while a speculative FIFO read ran and passed the CRC check: kept.
    pub rx_race_kept: u32,
    /// The same, failing the CRC check (or with [`Config::check_crc`] off): dropped, RX FIFO flushed.
    pub rx_race_dropped: u32,
    /// Messages dropped because the caller's buffer was too small.
    pub rx_too_long: u32,
    /// FIFO reads a message needed after its first one: it was longer than
    /// [`Config::speculative_read_len`], or that read ended inside it.
    pub rx_second_reads: u32,
    /// Hard resets received.
    pub hard_resets_received: u32,
    /// Times the chip was found at its reset values while unattached (its supply dipped) and configured again.
    pub chip_resets: u32,
}

/// The CC pin with the higher of two Status0 readings (Table 37 BC_LVL) and what its Rp advertises, if any shows one.
fn rp_side(cc1: u8, cc2: u8) -> Option<(CcPin, RpLevel)> {
    let (cc1, cc2) = (cc1 & regs::status0::BC_LVL_MASK, cc2 & regs::status0::BC_LVL_MASK);
    let (cc, lvl) = if cc1 >= cc2 {
        (CcPin::Cc1, cc1)
    } else {
        (CcPin::Cc2, cc2)
    };
    let rp = match lvl {
        1 => RpLevel::Default,
        2 => RpLevel::Current1A5,
        3 => RpLevel::Current3A0,
        _ => return None,
    };
    Some((cc, rp))
}

/// A received message waiting for [`Fusb302::receive`].
#[derive(Debug, Clone, Copy)]
struct RxMessage {
    buf: [u8; MAX_MESSAGE_LEN],
    len: u8,
}

/// Bytes read from the RX FIFO and not used yet: the start of a packet, whose rest may still be in the FIFO.
#[derive(Debug, Clone, Copy)]
struct Partial {
    bytes: [u8; MAX_PACKET_LEN],
    have: u8,
    /// The status block called the FIFO empty when these were read: keep only with a good CRC.
    raced: bool,
    /// Status1 called the FIFO empty after they were read: nothing more is coming, and what lies past a packet's
    /// end may be what an empty FIFO reads as.
    drained: bool,
    txns: u8,
}

/// Length of the packet (token, message, CRC) that starts `bytes`, once its header is there.
fn packet_len(bytes: &[u8]) -> Option<usize> {
    let header = u16::from_le_bytes([*bytes.get(1)?, *bytes.get(2)?]);
    Some(MIN_PACKET_LEN + 4 * ((header >> 12) & 0x7) as usize)
}

/// `bytes` start with a whole packet whose CRC is right.
fn packet_intact(bytes: &[u8]) -> bool {
    match packet_len(bytes) {
        Some(n) if n <= bytes.len() => {
            let c = &bytes[n - 4..n];
            crc32(&bytes[1..n - 4]) == u32::from_le_bytes([c[0], c[1], c[2], c[3]])
        }
        _ => false,
    }
}

/// Interrupt bits collected from clear-on-read registers that nobody has acted on yet.
#[derive(Debug, Default, Clone, Copy)]
struct Events {
    interrupta: u8,
    interrupt: u8,
}

/// Why [`Fusb302::wait_event`] returned.
enum Woke {
    Int,
    Tick,
}

/// FUSB302(B) driver over an async I2C bus `I2C`, a delay `D` and an optional INT_N line `P`.
pub struct Fusb302<I2C, D, P> {
    i2c: I2C,
    delay: D,
    int: P,
    cfg: Config,
    /// Last value written to each register 0x00..=0x10 (Table 16): writes come from here, never read-modify-write.
    shadow: [u8; 0x11],
    /// Self-clearing bits (flushes, resets) to set in the next write of their register only.
    oneshot: [u8; 0x11],
    /// Register range to write at the end of the next transaction that reads something.
    pending: Option<(u8, u8)>,
    events: Events,
    status: Status,
    hard_reset_received: bool,
    /// A detach that [`receive`](Fusb302::receive) has not reported yet.
    detach_unreported: bool,
    attached: Option<Attach>,
    /// [`VbusSense::None`]: Rp was seen gone from the attached pin; time it must still stay gone, in us.
    rp_gone_left_us: Option<u32>,
    /// The status block last said the RX FIFO is not empty, and it was not read yet.
    rx_pending: bool,
    partial: Option<Partial>,
    stash: Option<RxMessage>,
    stats: Stats,
}

impl<I2C: I2c, D: DelayNs, P: InterruptLine> Fusb302<I2C, D, P> {
    /// Wrap the bus, a delay and the INT_N line ([`IntPin`](crate::IntPin) or [`NoIntPin`](crate::NoIntPin)). No
    /// I/O until [`init`](Self::init).
    pub fn new(i2c: I2C, delay: D, int: P, cfg: Config) -> Self {
        Self {
            i2c,
            delay,
            int,
            cfg,
            shadow: regs::RESET_VALUES,
            oneshot: [0; 0x11],
            pending: None,
            events: Events::default(),
            status: Status::default(),
            hard_reset_received: false,
            detach_unreported: false,
            attached: None,
            rp_gone_left_us: None,
            rx_pending: false,
            partial: None,
            stash: None,
            stats: Stats::default(),
        }
    }

    /// Give back the bus, the delay and the INT_N line.
    pub fn release(self) -> (I2C, D, P) {
        (self.i2c, self.delay, self.int)
    }

    /// The settings.
    pub fn config(&self) -> &Config {
        &self.cfg
    }

    /// Transaction counters.
    pub fn stats(&self) -> Stats {
        self.stats
    }

    /// Zero the transaction counters.
    pub fn reset_stats(&mut self) {
        self.stats = Stats::default();
    }

    /// The status block as of the last read.
    pub fn status(&self) -> Status {
        self.status
    }

    /// The attach found by [`attach`](Self::attach), until VBUS goes away.
    pub fn attached(&self) -> Option<Attach> {
        self.attached
    }

    /// The Specification Revision the chip currently puts into its GoodCRC (Table 19 SPECREV).
    pub fn goodcrc_revision(&self) -> SpecRevision {
        SpecRevision::from_bits(self.shadow[addr::SWITCHES1 as usize] >> regs::switches1::SPECREV_SHIFT)
            .unwrap_or(SpecRevision::Rev2)
    }

    /// Reset the chip, check its Device ID and configure it as an unattached sink: Rd on both CC pins (§Manual
    /// Device Detection and Configuration), everything powered including the oscillator (Table 27), hardware
    /// retries on (Table 25), automatic GoodCRC off until [`attach`](Self::attach) picks a CC pin. Returns the
    /// Device ID (Table 17). Four transactions.
    pub async fn init(&mut self) -> Result<u8, Error<I2C::Error>> {
        use regs::*;
        // SW_RES: registers back to their defaults (Table 28, §Power Up, Initialization and Reset).
        self.write_raw(&[addr::RESET, reset::SW_RES]).await?;
        self.delay.delay_us(self.cfg.reset_settle_us).await;
        let mut id = [0u8];
        self.txn(&mut [Operation::Write(&[addr::DEVICE_ID]), Operation::Read(&mut id)])
            .await?;
        if id[0] & device_id::VERSION_MSB == 0 {
            return Err(Error::UnknownDevice(id[0]));
        }
        self.configure().await?;
        Ok(id[0])
    }

    /// Everything of [`init`](Self::init) after the Device ID: the registers from their reset values to an
    /// unattached sink in one write, then a status read to clear what that raised. Two transactions.
    async fn configure(&mut self) -> Result<(), I2C::Error> {
        use regs::*;
        self.shadow = RESET_VALUES;
        self.oneshot = [0; 0x11];
        self.pending = None;
        self.events = Events::default();
        self.hard_reset_received = false;
        self.attached = None;
        self.rp_gone_left_us = None;
        self.rx_pending = false;
        self.partial = None;
        self.stash = None;
        let s = &mut self.shadow;
        s[addr::SWITCHES0 as usize] = switches0::PDWN1 | switches0::PDWN2 | switches0::MEAS_CC1;
        s[addr::SWITCHES1 as usize] = 0;
        // HOST_CUR as reset, INT_MASK cleared: interrupts reach INT_N (Table 22).
        s[addr::CONTROL0 as usize] = control0::HOST_CUR_DEFAULT;
        // SOP only: SOP'/SOP'' and their debug variants are ignored (Table 23).
        s[addr::CONTROL1 as usize] = 0;
        // Auto soft/hard reset off: the policy engine decides (Table 25, §PD Send Soft Reset).
        s[addr::CONTROL3 as usize] = control3::AUTO_RETRY;
        // INTERRUPT: VBUSOK (attach/detach), CRC_CHK (message received), ALERT (FIFO full), COLLISION (TX not done).
        // ACTIVITY, COMP_CHNG, WAKE and BC_LVL would wake the host for nothing during PD traffic (Table 26).
        s[addr::MASK as usize] = mask::M_ACTIVITY | mask::M_COMP_CHNG | mask::M_WAKE | mask::M_BC_LVL;
        if self.cfg.vbus_sense == VbusSense::None {
            s[addr::MASK as usize] |= mask::M_VBUSOK;
        }
        s[addr::POWER as usize] = power::ALL;
        // INTERRUPTA: TX outcome and hard resets; no toggle, no VCONN, soft resets come as messages (Table 30).
        s[addr::MASKA as usize] = maska::M_OCP_TEMP | maska::M_TOGDONE | maska::M_SOFTRST;
        // I_GCRCSENT is redundant with I_CRC_CHK for us (Table 31).
        s[addr::MASKB as usize] = maskb::M_GCRCSENT;
        self.set_link_revision(SpecRevision::Rev2);
        self.oneshot[addr::CONTROL0 as usize] = control0::TX_FLUSH;
        self.oneshot[addr::CONTROL1 as usize] = control1::RX_FLUSH;
        self.oneshot[addr::RESET as usize] = reset::PD_RESET;
        // 0x02..=0x0F in one auto-increment write (Figure 14), RESET = PD_RESET last of the PD-related ones.
        self.write_range(addr::SWITCHES0, addr::MASKB).await?;
        // Clear whatever the reset and the configuration raised.
        self.service(false).await
    }

    /// Unattached: has the chip lost its configuration? A dip of its supply resets every register (§Power Up,
    /// Initialization and Reset), the measure block goes off with Power (Table 27) and BC_LVL stays 00: no attach
    /// would ever come. Mask1 (Table 26) and Power read back at their reset values (0x00, 0x01) where ours are never
    /// that, so one read tells; then the chip is configured again ([`Stats::chip_resets`]) and this is `true`. One
    /// transaction, three after a reset.
    async fn check_config(&mut self) -> Result<bool, I2C::Error> {
        let mut got = [0u8; 2];
        self.txn(&mut [Operation::Write(&[addr::MASK]), Operation::Read(&mut got)])
            .await?;
        let ours = [self.shadow[addr::MASK as usize], self.shadow[addr::POWER as usize]];
        if got == ours {
            return Ok(false);
        }
        self.stats.chip_resets += 1;
        self.configure().await?;
        Ok(true)
    }

    /// Find the CC pin with the source's Rp (Rd stays on both): measure CC1, then CC2 (Table 18 MEAS_CC*, Table 37
    /// BC_LVL), then put BMC, measure and automatic GoodCRC on the higher one and reset the PD logic (Tables 19,
    /// 23, 28). Table 5 asks for VBUSOK first, [`wait_attached`](Self::wait_attached) sees to that or, with
    /// [`VbusSense::None`], to the debounce. Three transactions plus two settling delays.
    pub async fn attach(&mut self) -> Result<Attach, Error<I2C::Error>> {
        use regs::*;
        let pd = switches0::PDWN1 | switches0::PDWN2;
        self.shadow[addr::SWITCHES0 as usize] = pd | switches0::MEAS_CC1;
        self.write_range(addr::SWITCHES0, addr::SWITCHES0).await?;
        self.delay.delay_us(self.cfg.cc_settle_us).await;
        let cc1 = self.read_status0_then(Some(pd | switches0::MEAS_CC2)).await?;
        self.delay.delay_us(self.cfg.cc_settle_us).await;
        let cc2 = self.read_status0_then(None).await?;
        match rp_side(cc1, cc2) {
            Some((cc, rp)) => Ok(self.connect(cc, rp).await?),
            None => {
                self.shadow[addr::SWITCHES0 as usize] = pd | switches0::MEAS_CC1;
                self.write_range(addr::SWITCHES0, addr::SWITCHES0).await?;
                Err(Error::NoCc)
            }
        }
    }

    /// Put BMC, measure and automatic GoodCRC on `cc`, flush both FIFOs and reset the PD logic.
    async fn connect(&mut self, cc: CcPin, rp: RpLevel) -> Result<Attach, I2C::Error> {
        use regs::*;
        let (meas, txcc) = match cc {
            CcPin::Cc1 => (switches0::MEAS_CC1, switches1::TXCC1),
            CcPin::Cc2 => (switches0::MEAS_CC2, switches1::TXCC2),
        };
        self.shadow[addr::SWITCHES0 as usize] = switches0::PDWN1 | switches0::PDWN2 | meas;
        let sw1 = self.shadow[addr::SWITCHES1 as usize] & !(switches1::TXCC1 | switches1::TXCC2);
        self.shadow[addr::SWITCHES1 as usize] = sw1 | switches1::AUTO_CRC | txcc;
        self.oneshot[addr::CONTROL0 as usize] |= control0::TX_FLUSH;
        self.oneshot[addr::CONTROL1 as usize] |= control1::RX_FLUSH;
        self.oneshot[addr::RESET as usize] |= reset::PD_RESET;
        self.write_range(addr::SWITCHES0, addr::RESET).await?;
        self.rx_pending = false;
        self.partial = None;
        self.stash = None;
        self.rp_gone_left_us = None;
        self.detach_unreported = false;
        let a = Attach { cc, rp };
        self.attached = Some(a);
        Ok(a)
    }

    /// Wait until a source is attached, then [`attach`](Self::attach) if that was not done since the last detach.
    /// With [`VbusSense::Chip`] that is VBUSOK (Table 37), with [`VbusSense::None`] an Rp on one CC pin for
    /// [`Config::cc_debounce_us`].
    pub async fn wait_attached(&mut self) -> Result<Attach, Error<I2C::Error>> {
        if self.cfg.vbus_sense == VbusSense::None {
            return self.wait_attached_cc().await;
        }
        if self.attached.is_none() {
            self.check_config().await?;
        }
        loop {
            self.service(false).await?;
            if self.status.vbus_ok() {
                if let Some(a) = self.attached {
                    return Ok(a);
                }
                match self.attach().await {
                    Ok(a) => return Ok(a),
                    // VBUS and no Rp: a source still coming up, or a chip whose measure block went off with a reset.
                    Err(Error::NoCc) => {
                        self.check_config().await?;
                    }
                    Err(e) => return Err(e),
                }
                self.delay.delay_us(self.cfg.poll_interval_us).await;
            } else if matches!(self.wait_event(Some(CONFIG_CHECK_US)).await, Woke::Tick) {
                // A chip reset sets INT_MASK (Control0 0x24, Table 22): INT_N stays high for good after one.
                self.check_config().await?;
            }
        }
    }

    /// AttachWait.SNK without VBUS (USB Type-C 2.0 §4.5.2.2.4.2): poll BC_LVL on both pins until one shows an Rp for
    /// the debounce time. Each sample is 2 transactions, the switch to the other pin riding on each read. A sample
    /// taken while ACTIVITY is set says nothing: BC_LVL is only valid without signalling on CC (Table 37).
    async fn wait_attached_cc(&mut self) -> Result<Attach, Error<I2C::Error>> {
        use regs::switches0::{MEAS_CC1, MEAS_CC2, PDWN1, PDWN2};
        self.service(false).await?;
        if let Some(a) = self.attached {
            return Ok(a);
        }
        self.check_config().await?;
        let (meas1, meas2) = (PDWN1 | PDWN2 | MEAS_CC1, PDWN1 | PDWN2 | MEAS_CC2);
        self.shadow[addr::SWITCHES0 as usize] = meas1;
        self.write_range(addr::SWITCHES0, addr::SWITCHES0).await?;
        let settle = self.cfg.cc_settle_us;
        let wait = self.cfg.cc_poll_us.max(settle);
        let mut seen = None;
        let mut stable_us = 0u32;
        // A reset while waiting here: looked for again every second.
        let mut unchecked_us = 0u32;
        loop {
            if unchecked_us >= CONFIG_CHECK_US {
                unchecked_us = 0;
                if self.check_config().await? {
                    // configure() measures CC1 already: meas1.
                    (seen, stable_us) = (None, 0);
                }
            }
            unchecked_us = unchecked_us.saturating_add(wait + settle);
            self.delay.delay_us(wait).await;
            let cc1 = self.read_status0_then(Some(meas2)).await?;
            self.delay.delay_us(settle).await;
            let cc2 = self.read_status0_then(Some(meas1)).await?;
            if (cc1 | cc2) & regs::status0::ACTIVITY != 0 {
                continue;
            }
            match rp_side(cc1, cc2) {
                Some((cc, rp)) if seen == Some(cc) => {
                    stable_us = stable_us.saturating_add(wait + settle);
                    if stable_us >= self.cfg.cc_debounce_us {
                        return Ok(self.connect(cc, rp).await?);
                    }
                }
                side => {
                    seen = side.map(|(cc, _)| cc);
                    stable_us = 0;
                }
            }
        }
    }

    /// Receive one SOP message into `buf` (header + data objects, no CRC) and return its length. Waits on INT_N
    /// (or polls). A data message costs 2 transactions, a control message 1 (speculative FIFO read on). Cancel
    /// safe between transactions: a message half read stays in the driver for the next call. A detach seen while
    /// waiting (or since the last call) ends it with [`RxError::Detached`].
    pub async fn receive(&mut self, buf: &mut [u8]) -> Result<usize, RxError<I2C::Error>> {
        loop {
            if let Some(m) = self.stash.take() {
                let n = m.len as usize;
                if n > buf.len() {
                    self.stats.rx_too_long += 1;
                    return Err(RxError::TooLong);
                }
                buf[..n].copy_from_slice(&m.buf[..n]);
                return Ok(n);
            }
            if core::mem::take(&mut self.hard_reset_received) {
                return Err(RxError::HardReset);
            }
            if core::mem::take(&mut self.detach_unreported) {
                return Err(RxError::Detached);
            }
            if !self.rx_pending && self.partial.is_none() {
                let cc_tick = self.cc_watch_us();
                let woke = self.wait_event(cc_tick).await;
                if cc_tick.is_some() && matches!(woke, Woke::Tick) {
                    self.look_at_cc().await.map_err(RxError::I2c)?;
                    continue;
                }
            }
            self.service(true).await.map_err(RxError::I2c)?;
        }
    }

    /// Transmit one SOP message (header + data objects, 2..=30 bytes) and wait until the chip saw the GoodCRC
    /// (I_TXSENT) or gave up after its retries (I_RETRYFAIL, Table 35). The message goes out in one FIFO write:
    /// SOP tokens, PACKSYM, the bytes, JAM_CRC, EOP, TXOFF and TXON (Table 41); the oscillator stays on (Table 27).
    pub async fn transmit(&mut self, data: &[u8]) -> Result<(), TxError<I2C::Error>> {
        self.transmit_with(data, || {}).await
    }

    /// [`transmit`](Self::transmit), calling `written` as soon as the FIFO write returned: the message is on its way
    /// then, the GoodCRC still to come. A log takes its time there; the outcome comes after.
    pub async fn transmit_with(&mut self, data: &[u8], written: impl FnOnce()) -> Result<(), TxError<I2C::Error>> {
        use regs::tx_token::*;
        if data.len() < 2 || data.len() > MAX_MESSAGE_LEN {
            return Err(TxError::InvalidLength);
        }
        if core::mem::take(&mut self.hard_reset_received) {
            return Err(TxError::HardReset);
        }
        let mut buf = [0u8; 1 + 5 + MAX_MESSAGE_LEN + 4];
        let n = data.len();
        buf[..6].copy_from_slice(&[addr::FIFOS, SOP1, SOP1, SOP1, SOP2, PACKSYM | n as u8]);
        buf[6..6 + n].copy_from_slice(data);
        buf[6 + n..10 + n].copy_from_slice(&[JAM_CRC, EOP, TXOFF, TXON]);
        self.events.interrupta &=
            !(regs::interrupta::I_TXSENT | regs::interrupta::I_RETRYFAIL | regs::interrupta::I_SOFTFAIL);
        self.events.interrupt &= !regs::interrupt::I_COLLISION;
        let before = self.stats.transactions;
        self.write_raw(&buf[..10 + n]).await.map_err(TxError::I2c)?;
        written();
        let used = (self.stats.transactions - before) as u8;
        self.stats.tx_messages += 1;
        self.stats.last_tx_transactions = used;
        self.stats.max_tx_transactions = self.stats.max_tx_transactions.max(used);

        let confirm_start = self.stats.transactions;
        let result = self.wait_tx_outcome(self.cfg.tx_timeout_us).await;
        self.stats.last_tx_confirm_transactions = (self.stats.transactions - confirm_start) as u8;
        result
    }

    /// Send a Hard Reset ordered set (Control3 SEND_HARD_RESET, Table 25) and wait for I_HARDSENT (Table 35); then
    /// flush both FIFOs and reset the PD logic (Tables 22, 23, 28).
    pub async fn transmit_hard_reset(&mut self) -> Result<(), TxError<I2C::Error>> {
        use regs::*;
        self.events.interrupta &= !interrupta::I_HARDSENT;
        self.oneshot[addr::CONTROL3 as usize] |= control3::SEND_HARD_RESET;
        self.write_range(addr::CONTROL3, addr::CONTROL3)
            .await
            .map_err(TxError::I2c)?;
        let mut left = self.cfg.hard_reset_timeout_us;
        let mut wakes = 0;
        loop {
            match self.wait_event(Some(self.cfg.poll_interval_us)).await {
                Woke::Int => wakes += 1,
                Woke::Tick => left = left.saturating_sub(self.cfg.poll_interval_us),
            }
            self.service(true).await.map_err(TxError::I2c)?;
            if self.events.interrupta & interrupta::I_HARDSENT != 0 {
                self.events.interrupta &= !interrupta::I_HARDSENT;
                self.hard_reset_received = false;
                self.reset_pd_logic().await.map_err(TxError::I2c)?;
                return Ok(());
            }
            if left == 0 || wakes > MAX_WAKES {
                return Err(TxError::Timeout);
            }
        }
    }

    /// Wait for a source as [`wait_attached`](Self::wait_attached) does (VBUS or, with [`VbusSense::None`], CC) and
    /// attach. I2C errors are retried after a poll interval.
    pub async fn wait_for_vbus(&mut self) {
        while self.wait_attached().await.is_err() {
            self.delay.delay_us(self.cfg.poll_interval_us).await;
        }
    }

    // ---- internals ----

    async fn wait_tx_outcome(&mut self, timeout_us: u32) -> Result<(), TxError<I2C::Error>> {
        use regs::{interrupt, interrupta};
        let mut left = timeout_us;
        let mut wakes = 0;
        loop {
            match self.wait_event(Some(self.cfg.poll_interval_us)).await {
                Woke::Int => wakes += 1,
                Woke::Tick => left = left.saturating_sub(self.cfg.poll_interval_us),
            }
            self.service(true).await.map_err(TxError::I2c)?;
            let ia = self.events.interrupta;
            if self.hard_reset_received {
                self.hard_reset_received = false;
                return Err(TxError::HardReset);
            }
            if ia & interrupta::I_TXSENT != 0 {
                self.events.interrupta &= !interrupta::I_TXSENT;
                return Ok(());
            }
            if ia & (interrupta::I_RETRYFAIL | interrupta::I_SOFTFAIL) != 0 {
                self.events.interrupta &= !(interrupta::I_RETRYFAIL | interrupta::I_SOFTFAIL);
                return Err(TxError::NoGoodCrc);
            }
            if self.events.interrupt & interrupt::I_COLLISION != 0 {
                self.events.interrupt &= !interrupt::I_COLLISION;
                return Err(TxError::Collision);
            }
            if left == 0 || wakes > MAX_WAKES {
                return Err(TxError::Timeout);
            }
        }
    }

    /// Wait for INT_N low. Without a line also return after one poll interval, with `tick_us` after that long.
    async fn wait_event(&mut self, tick_us: Option<u32>) -> Woke {
        let us = tick_us.unwrap_or(self.cfg.poll_interval_us);
        let woke = if !P::PRESENT {
            self.delay.delay_us(us).await;
            Woke::Tick
        } else if tick_us.is_some() {
            match select(self.int.wait_low(), self.delay.delay_us(us)).await {
                Either::First(true) => Woke::Int,
                Either::First(false) => {
                    self.delay.delay_us(us).await;
                    Woke::Tick
                }
                Either::Second(()) => Woke::Tick,
            }
        } else if self.int.wait_low().await {
            Woke::Int
        } else {
            self.delay.delay_us(us).await;
            Woke::Tick
        };
        if let (Woke::Tick, Some(left)) = (&woke, &mut self.rp_gone_left_us) {
            *left = left.saturating_sub(us);
        }
        woke
    }

    /// How long [`receive`](Self::receive) waits on INT_N before looking at CC: only with [`VbusSense::None`], only
    /// attached, and not without a line, whose polling reads the status block anyway.
    fn cc_watch_us(&self) -> Option<u32> {
        if !P::PRESENT || self.cfg.vbus_sense != VbusSense::None || self.attached.is_none() {
            return None;
        }
        Some(match self.rp_gone_left_us {
            Some(_) => self.cfg.poll_interval_us,
            None => self.cfg.cc_poll_us,
        })
    }

    /// Read Status0 alone: no FIFO and no clear-on-read register, so nothing that belongs to the message path.
    async fn look_at_cc(&mut self) -> Result<(), I2C::Error> {
        let s0 = self.read_status0_then(None).await?;
        self.status.status0 = s0;
        self.watch_rp(s0);
        // Nothing else will take this out: after a detach INT_N may stay quiet for good.
        if let Some((lo, hi)) = self.pending {
            self.write_range(lo, hi).await?;
        }
        Ok(())
    }

    /// Attached.SNK monitoring CC (USB Type-C 2.0 §4.5.2.2.5.2): detached once CC stays below vRd-USB (BC_LVL 00,
    /// Table 37) for the debounce time. BC_LVL means nothing while ACTIVITY is set (Table 37), and a sample during a
    /// packet's first transitions, before ACTIVITY rises, cannot last the debounce (§4.5.2.2.4.2). A Hard Reset
    /// takes VBUS away but not Rp, and VBUS is not looked at here: it is no detach, as the same section wants.
    fn watch_rp(&mut self, status0: u8) {
        use regs::status0::{ACTIVITY, BC_LVL_MASK};
        if self.cfg.vbus_sense != VbusSense::None || self.attached.is_none() {
            return;
        }
        if status0 & (ACTIVITY | BC_LVL_MASK) != 0 {
            self.rp_gone_left_us = None;
            return;
        }
        match self.rp_gone_left_us {
            None => self.rp_gone_left_us = Some(self.cfg.pd_debounce_us),
            Some(0) => self.detached(),
            Some(_) => {}
        }
    }

    /// Detached (Table 5): stop acknowledging; the next attach picks the CC pin again.
    fn detached(&mut self) {
        use regs::switches1;
        self.attached = None;
        self.detach_unreported = true;
        self.rp_gone_left_us = None;
        let sw1 = self.shadow[addr::SWITCHES1 as usize];
        self.shadow[addr::SWITCHES1 as usize] = sw1 & !(switches1::AUTO_CRC | switches1::TXCC1 | switches1::TXCC2);
        self.queue_write(addr::SWITCHES1, addr::SWITCHES1);
    }

    /// One look at the chip: finish a half-read message, or read the status block (and, with `fifo` and
    /// speculation on, the first FIFO bytes) in one transaction, act on what it says, and read a message to its end.
    async fn service(&mut self, fifo: bool) -> Result<(), I2C::Error> {
        if self.stash.is_none()
            && let Some(p) = self.partial.take()
        {
            return self.take_packet(p).await;
        }
        // Only one message is held; with one waiting the FIFO is left alone.
        let fifo = fifo && self.stash.is_none();
        let spec = fifo && self.cfg.speculative_fifo_read;
        let mut st = [0u8; STATUS_LEN];
        let mut head = [0u8; MAX_PACKET_LEN];
        let n = self.cfg.first_read_len();
        let mut after = [0u8; 1];
        let mut wbuf = [0u8; WRITE_BUF];
        let wn = self.pending_bytes(&mut wbuf);
        let s0a = [addr::STATUS0A];
        let ff = [addr::FIFOS];
        let s1 = [addr::STATUS1];
        let w = &wbuf[..wn];
        let r = match (spec, wn > 0) {
            (true, true) => {
                self.txn(&mut [
                    Operation::Write(&s0a),
                    Operation::Read(&mut st),
                    Operation::Write(&ff),
                    Operation::Read(&mut head[..n]),
                    Operation::Write(&s1),
                    Operation::Read(&mut after),
                    Operation::Write(w),
                ])
                .await
            }
            (true, false) => {
                self.txn(&mut [
                    Operation::Write(&s0a),
                    Operation::Read(&mut st),
                    Operation::Write(&ff),
                    Operation::Read(&mut head[..n]),
                    Operation::Write(&s1),
                    Operation::Read(&mut after),
                ])
                .await
            }
            (false, true) => {
                self.txn(&mut [Operation::Write(&s0a), Operation::Read(&mut st), Operation::Write(w)])
                    .await
            }
            (false, false) => self.txn(&mut [Operation::Write(&s0a), Operation::Read(&mut st)]).await,
        };
        r?;
        if wn > 0 {
            self.pending_sent();
        }
        let before_empty = st[5] & regs::status1::RX_EMPTY != 0;
        if !self.take_status(&st).await? {
            return Ok(());
        }
        if spec {
            let after_empty = after[0] & regs::status1::RX_EMPTY != 0;
            self.rx_pending = !after_empty;
            let sop = head[0] & regs::rx_token::MASK == regs::rx_token::SOP;
            let p = Partial {
                bytes: head,
                have: n as u8,
                raced: before_empty,
                drained: after_empty,
                txns: 1,
            };
            if !before_empty {
                if sop {
                    return self.take_packet(p).await;
                }
                self.stats.rx_desync += 1;
                return self.flush_rx().await;
            }
            if sop {
                // The FIFO filled while it was read: these bytes may be the start of a real message.
                return self.take_packet(p).await;
            }
            Ok(())
        } else if fifo && !before_empty {
            let mut wbuf = [0u8; WRITE_BUF];
            let wn = self.pending_bytes(&mut wbuf);
            let w = &wbuf[..wn];
            let r = if wn > 0 {
                self.txn(&mut [
                    Operation::Write(&ff),
                    Operation::Read(&mut head[..n]),
                    Operation::Write(&s1),
                    Operation::Read(&mut after),
                    Operation::Write(w),
                ])
                .await
            } else {
                self.txn(&mut [
                    Operation::Write(&ff),
                    Operation::Read(&mut head[..n]),
                    Operation::Write(&s1),
                    Operation::Read(&mut after),
                ])
                .await
            };
            r?;
            if wn > 0 {
                self.pending_sent();
            }
            self.rx_pending = after[0] & regs::status1::RX_EMPTY == 0;
            if head[0] & regs::rx_token::MASK == regs::rx_token::SOP {
                let p = Partial {
                    bytes: head,
                    have: n as u8,
                    raced: false,
                    drained: !self.rx_pending,
                    txns: 2,
                };
                return self.take_packet(p).await;
            }
            self.stats.rx_desync += 1;
            self.flush_rx().await
        } else {
            self.rx_pending = !before_empty;
            Ok(())
        }
    }

    /// Act on a status block. `false` when a hard reset came in (everything received so far is void).
    async fn take_status(&mut self, st: &[u8; STATUS_LEN]) -> Result<bool, I2C::Error> {
        use regs::*;
        self.status = Status {
            status0a: st[0],
            status1a: st[1],
            status0: st[4],
            status1: st[5],
        };
        self.events.interrupta |= st[2];
        self.events.interrupt |= st[6];
        self.watch_rp(st[4]);
        if self.events.interrupta & interrupta::I_HARDRST != 0 {
            self.events.interrupta &= !interrupta::I_HARDRST;
            self.stats.hard_resets_received += 1;
            self.hard_reset_received = true;
            self.rp_gone_left_us = None;
            self.reset_pd_logic().await?;
            return Ok(false);
        }
        if self.events.interrupt & interrupt::I_VBUSOK != 0 {
            self.events.interrupt &= !interrupt::I_VBUSOK;
            if self.cfg.vbus_sense == VbusSense::Chip && !self.status.vbus_ok() && self.attached.is_some() {
                self.detached();
            }
        }
        Ok(true)
    }

    /// Make a message of the packet that starts `p`: read what is missing from the FIFO, and keep whatever the read
    /// took past the packet's end for the next one.
    async fn take_packet(&mut self, mut p: Partial) -> Result<(), I2C::Error> {
        let total = loop {
            let known = packet_len(&p.bytes[..p.have as usize]);
            let want = known.unwrap_or(MIN_PACKET_LEN);
            if (p.have as usize) < want {
                if !p.raced && want > MIN_PACKET_LEN {
                    // Known good: let a revision change ride along on the transaction that reads the rest.
                    self.note_revision(u16::from_le_bytes([p.bytes[1], p.bytes[2]]));
                }
                self.read_more(&mut p, want).await?;
            }
            if let Some(total) = known {
                break total;
            }
        };
        let len = total - 5;
        let mut m = RxMessage {
            buf: [0; MAX_MESSAGE_LEN],
            len: len as u8,
        };
        m.buf[..len].copy_from_slice(&p.bytes[1..1 + len]);
        let c = &p.bytes[1 + len..total];
        let crc = u32::from_le_bytes([c[0], c[1], c[2], c[3]]);
        // Before `finish`: a flush there voids this too.
        self.partial = Self::carry(&p, total);
        self.finish(m, crc, p.raced, p.txns).await
    }

    /// What of `p` lies past the packet of `total` bytes, if it is the start of another one. With the FIFO drained
    /// only a whole packet with a good CRC is: anything else is what the empty FIFO read as. Otherwise a wrong token
    /// can still be such bytes, followed by a message that arrived after them: the next read will tell.
    fn carry(p: &Partial, total: usize) -> Option<Partial> {
        let rest = &p.bytes[total..p.have as usize];
        let sop = *rest.first()? & regs::rx_token::MASK == regs::rx_token::SOP;
        if !sop || (p.drained && !packet_intact(rest)) {
            return None;
        }
        let mut bytes = [0u8; MAX_PACKET_LEN];
        bytes[..rest.len()].copy_from_slice(rest);
        Some(Partial {
            bytes,
            have: rest.len() as u8,
            raced: false,
            drained: p.drained,
            txns: 0,
        })
    }

    /// Read `p`'s packet up to `want` bytes, plus Status1 to know whether another message follows.
    async fn read_more(&mut self, p: &mut Partial, want: usize) -> Result<(), I2C::Error> {
        let mut after = [0u8; 1];
        let mut wbuf = [0u8; WRITE_BUF];
        let wn = self.pending_bytes(&mut wbuf);
        let ff = [addr::FIFOS];
        let s1 = [addr::STATUS1];
        let w = &wbuf[..wn];
        // Keep what we have if this transaction is cancelled or fails: the next call starts over from here.
        self.partial = Some(*p);
        let more = &mut p.bytes[p.have as usize..want];
        let r = if wn > 0 {
            self.txn(&mut [
                Operation::Write(&ff),
                Operation::Read(more),
                Operation::Write(&s1),
                Operation::Read(&mut after),
                Operation::Write(w),
            ])
            .await
        } else {
            self.txn(&mut [
                Operation::Write(&ff),
                Operation::Read(more),
                Operation::Write(&s1),
                Operation::Read(&mut after),
            ])
            .await
        };
        r?;
        self.partial = None;
        if wn > 0 {
            self.pending_sent();
        }
        self.rx_pending = after[0] & regs::status1::RX_EMPTY == 0;
        p.have = want as u8;
        p.drained = !self.rx_pending;
        p.txns += 1;
        self.stats.rx_second_reads += 1;
        Ok(())
    }

    async fn finish(&mut self, m: RxMessage, crc: u32, raced: bool, txns: u8) -> Result<(), I2C::Error> {
        let good = crc32(&m.buf[..m.len as usize]) == crc;
        if good {
            // A partner that just talked is there, whatever a sample of BC_LVL said.
            self.rp_gone_left_us = None;
        }
        if raced {
            if !(good && self.cfg.check_crc) {
                self.stats.rx_race_dropped += 1;
                return self.flush_rx().await;
            }
            self.stats.rx_race_kept += 1;
        } else if !good {
            self.stats.rx_crc_mismatch += 1;
            if self.cfg.check_crc {
                return self.flush_rx().await;
            }
        }
        let header = u16::from_le_bytes([m.buf[0], m.buf[1]]);
        let ndo = (header >> 12) & 0x7;
        let extended = header & 0x8000 != 0;
        if !extended && ndo == 0 && header & 0x1F == 0x01 {
            // GoodCRC (USB PD 3.2 Table 6.5): our TX's acknowledgement, already seen by the chip as I_TXSENT.
            if !self.cfg.deliver_good_crc {
                self.stats.rx_good_crc += 1;
                return Ok(());
            }
        } else {
            self.note_revision(header);
        }
        self.stats.rx_messages += 1;
        self.stats.last_rx_transactions = txns;
        self.stats.max_rx_transactions = self.stats.max_rx_transactions.max(txns);
        self.stash = Some(m);
        Ok(())
    }

    /// Follow the partner's Specification Revision (header bits 7:6) in the GoodCRC header and the retry count.
    /// The register write rides along on the next transaction that reads something.
    fn note_revision(&mut self, header: u16) {
        let Some(rev) = SpecRevision::from_bits((header >> 6) as u8) else {
            return;
        };
        let before = (
            self.shadow[addr::SWITCHES1 as usize],
            self.shadow[addr::CONTROL3 as usize],
        );
        self.set_link_revision(rev);
        if before
            != (
                self.shadow[addr::SWITCHES1 as usize],
                self.shadow[addr::CONTROL3 as usize],
            )
        {
            self.queue_write(addr::SWITCHES1, addr::CONTROL3);
        }
    }

    fn set_link_revision(&mut self, rev: SpecRevision) {
        use regs::{control3, switches1};
        let goodcrc = match self.cfg.goodcrc_revision {
            GoodCrcRevision::FollowPartner => rev,
            GoodCrcRevision::Fixed(r) => r,
        };
        let mut sw1 = self.shadow[addr::SWITCHES1 as usize]
            & !(switches1::POWERROLE | switches1::SPECREV_MASK | switches1::DATAROLE);
        if self.cfg.power_role == PowerRole::Source {
            sw1 |= switches1::POWERROLE;
        }
        if self.cfg.data_role == DataRole::Dfp {
            sw1 |= switches1::DATAROLE;
        }
        sw1 |= (goodcrc as u8) << switches1::SPECREV_SHIFT;
        self.shadow[addr::SWITCHES1 as usize] = sw1;
        let retries = self
            .cfg
            .retries
            .unwrap_or(if rev >= SpecRevision::Rev3 { 2 } else { 3 })
            .min(3);
        let c3 = self.shadow[addr::CONTROL3 as usize] & !control3::N_RETRIES_MASK;
        self.shadow[addr::CONTROL3 as usize] = c3 | (retries << control3::N_RETRIES_SHIFT);
    }

    /// Read Status0 (Table 37) and, in the same transaction, write Switches0 = `then`.
    async fn read_status0_then(&mut self, then: Option<u8>) -> Result<u8, I2C::Error> {
        let mut s0 = [0u8];
        match then {
            Some(sw0) => {
                self.shadow[addr::SWITCHES0 as usize] = sw0;
                self.txn(&mut [
                    Operation::Write(&[addr::STATUS0]),
                    Operation::Read(&mut s0),
                    Operation::Write(&[addr::SWITCHES0, sw0]),
                ])
                .await?
            }
            None => {
                self.txn(&mut [Operation::Write(&[addr::STATUS0]), Operation::Read(&mut s0)])
                    .await?
            }
        }
        Ok(s0[0])
    }

    /// Flush the RX FIFO (Table 23 RX_FLUSH); whatever was in it is lost.
    async fn flush_rx(&mut self) -> Result<(), I2C::Error> {
        self.rx_pending = false;
        self.partial = None;
        self.oneshot[addr::CONTROL1 as usize] |= regs::control1::RX_FLUSH;
        self.write_range(addr::CONTROL1, addr::CONTROL1).await
    }

    /// Flush both FIFOs and reset the PD logic (Tables 22, 23, 28) in one write, after a hard reset either way.
    async fn reset_pd_logic(&mut self) -> Result<(), I2C::Error> {
        self.rx_pending = false;
        self.partial = None;
        self.stash = None;
        self.oneshot[addr::CONTROL0 as usize] |= regs::control0::TX_FLUSH;
        self.oneshot[addr::CONTROL1 as usize] |= regs::control1::RX_FLUSH;
        self.oneshot[addr::RESET as usize] |= regs::reset::PD_RESET;
        self.write_range(addr::CONTROL0, addr::RESET).await
    }

    fn queue_write(&mut self, lo: u8, hi: u8) {
        self.pending = Some(match self.pending {
            Some((a, b)) => (a.min(lo), b.max(hi)),
            None => (lo, hi),
        });
    }

    /// The bytes of the queued write (address, then shadow | one-shot of each register), or 0 without one.
    fn pending_bytes(&self, buf: &mut [u8; WRITE_BUF]) -> usize {
        let Some((lo, hi)) = self.pending else { return 0 };
        self.range_bytes(lo, hi, buf)
    }

    fn range_bytes(&self, lo: u8, hi: u8, buf: &mut [u8; WRITE_BUF]) -> usize {
        buf[0] = lo;
        let mut n = 1;
        for a in lo..=hi {
            buf[n] = self.shadow[a as usize] | self.oneshot[a as usize];
            n += 1;
        }
        n
    }

    fn pending_sent(&mut self) {
        if let Some((lo, hi)) = self.pending.take() {
            self.oneshot[lo as usize..=hi as usize].fill(0);
        }
    }

    /// Write registers `lo..=hi` from the shadows now, in one auto-increment write; a queued write inside the range
    /// goes with it.
    async fn write_range(&mut self, lo: u8, hi: u8) -> Result<(), I2C::Error> {
        let (lo, hi) = match self.pending {
            // Overlapping or adjacent: one write covers both.
            Some((a, b)) if a <= hi + 1 && lo <= b + 1 => (a.min(lo), b.max(hi)),
            _ => (lo, hi),
        };
        let mut buf = [0u8; WRITE_BUF];
        let n = self.range_bytes(lo, hi, &mut buf);
        self.write_raw(&buf[..n]).await?;
        if matches!(self.pending, Some((a, b)) if a >= lo && b <= hi) {
            self.pending = None;
        }
        self.oneshot[lo as usize..=hi as usize].fill(0);
        Ok(())
    }

    async fn write_raw(&mut self, bytes: &[u8]) -> Result<(), I2C::Error> {
        self.stats.transactions += 1;
        self.i2c.write(self.cfg.address, bytes).await
    }

    async fn txn(&mut self, ops: &mut [Operation<'_>]) -> Result<(), I2C::Error> {
        self.stats.transactions += 1;
        self.i2c.transaction(self.cfg.address, ops).await
    }
}

/// Errors of [`Fusb302::receive`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RxError<E> {
    /// The I2C bus failed.
    I2c(E),
    /// A Hard Reset came in (I_HARDRST, Table 35); the PD logic is reset.
    HardReset,
    /// The message did not fit the caller's buffer and was dropped.
    TooLong,
    /// The source went away ([`VbusSense`]): reported once per detach, after the messages read before it, and not
    /// at all when an attach came first. Nothing more arrives until the next [`Fusb302::wait_attached`].
    Detached,
}

/// Errors of [`Fusb302::transmit`] and [`Fusb302::transmit_hard_reset`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TxError<E> {
    /// The I2C bus failed.
    I2c(E),
    /// A Hard Reset came in (I_HARDRST, Table 35).
    HardReset,
    /// No GoodCRC after all retries (I_RETRYFAIL / I_SOFTFAIL, Table 35).
    NoGoodCrc,
    /// The CC line was busy (I_COLLISION, Table 39): nothing sent.
    Collision,
    /// Neither outcome within the timeout.
    Timeout,
    /// Not 2..=30 bytes (Table 41 PACKSYM).
    InvalidLength,
}

impl<I2C: I2c, D: DelayNs, P: InterruptLine> usbpd_traits::Driver for Fusb302<I2C, D, P> {
    /// AUTO_CRC (Table 19, §PD Automatic Receive GoodCRC).
    const HAS_AUTO_GOOD_CRC: bool = true;
    /// AUTO_RETRY (Table 25, §PD Automatic Sending Retries); I_TXSENT means the GoodCRC came back.
    const HAS_AUTO_RETRY: bool = true;

    async fn wait_for_vbus(&mut self) {
        Fusb302::wait_for_vbus(self).await
    }

    async fn receive(&mut self, buffer: &mut [u8]) -> Result<usize, usbpd_traits::DriverRxError> {
        match Fusb302::receive(self, buffer).await {
            Ok(n) => Ok(n),
            Err(RxError::HardReset) => Err(usbpd_traits::DriverRxError::HardReset),
            // usbpd's Driver has no word for a detach: callers that need it use the inherent `receive`.
            Err(RxError::TooLong | RxError::Detached) => Err(usbpd_traits::DriverRxError::Discarded),
            // The protocol layer retries a discarded receive at once: back off a poll interval first.
            Err(RxError::I2c(_)) => {
                self.delay.delay_us(self.cfg.poll_interval_us).await;
                Err(usbpd_traits::DriverRxError::Discarded)
            }
        }
    }

    async fn transmit(&mut self, data: &[u8]) -> Result<(), usbpd_traits::DriverTxError> {
        match Fusb302::transmit(self, data).await {
            Ok(()) => Ok(()),
            Err(TxError::HardReset) => Err(usbpd_traits::DriverTxError::HardReset),
            Err(_) => Err(usbpd_traits::DriverTxError::Discarded),
        }
    }

    async fn transmit_hard_reset(&mut self) -> Result<(), usbpd_traits::DriverTxError> {
        match Fusb302::transmit_hard_reset(self).await {
            Ok(()) => Ok(()),
            Err(TxError::HardReset) => Err(usbpd_traits::DriverTxError::HardReset),
            Err(_) => Err(usbpd_traits::DriverTxError::Discarded),
        }
    }
}
