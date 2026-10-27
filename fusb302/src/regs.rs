//! FUSB302B register map: addresses, bits and FIFO tokens.
//!
//! Every item cites the onsemi FUSB302B datasheet (FUSB302B/D, Rev. 5, August 2021): "Table N" is the register or token table
//! there, "§Name" a section heading. The FUSB302 (no B) has the same map for everything used here.

#![allow(missing_docs)] // bit names are the datasheet's, each module cites its table

/// 7-bit I2C address of FUSB302BMPX, FUSB302BVMPX and FUSB302BUCX (Table 15). The other parts: 0x23
/// (FUSB302B01MPX), 0x24 (FUSB302B10MPX), 0x25 (FUSB302B11MPX).
pub const DEFAULT_ADDRESS: u8 = 0x22;

/// Register addresses (Table 16).
pub mod addr {
    /// Device ID, read only (Table 17).
    pub const DEVICE_ID: u8 = 0x01;
    /// Switches0: CC pull-downs, pull-ups, VCONN, measure select (Table 18).
    pub const SWITCHES0: u8 = 0x02;
    /// Switches1: GoodCRC header bits, AUTO_CRC, BMC driver select (Table 19).
    pub const SWITCHES1: u8 = 0x03;
    /// Measure: MDAC and VBUS measure select (Table 20).
    pub const MEASURE: u8 = 0x04;
    /// Slice: BMC slicer DAC (Table 21).
    pub const SLICE: u8 = 0x05;
    /// Control0 (Table 22).
    pub const CONTROL0: u8 = 0x06;
    /// Control1 (Table 23).
    pub const CONTROL1: u8 = 0x07;
    /// Control2 (Table 24).
    pub const CONTROL2: u8 = 0x08;
    /// Control3 (Table 25).
    pub const CONTROL3: u8 = 0x09;
    /// Mask for INTERRUPT (Table 26).
    pub const MASK: u8 = 0x0A;
    /// Power (Table 27).
    pub const POWER: u8 = 0x0B;
    /// Reset, write/clear (Table 28).
    pub const RESET: u8 = 0x0C;
    /// OCPreg (Table 29).
    pub const OCPREG: u8 = 0x0D;
    /// Maska for INTERRUPTA (Table 30).
    pub const MASKA: u8 = 0x0E;
    /// Maskb for INTERRUPTB (Table 31).
    pub const MASKB: u8 = 0x0F;
    /// Control4 (Table 16 gives 0x10; Table 32's "00h" is a typo in the datasheet).
    pub const CONTROL4: u8 = 0x10;
    /// Status0a, first of the read-only status block 0x3C-0x42 (Table 33).
    pub const STATUS0A: u8 = 0x3C;
    /// Status1a (Table 34).
    pub const STATUS1A: u8 = 0x3D;
    /// Interrupta, read/clear (Table 35).
    pub const INTERRUPTA: u8 = 0x3E;
    /// Interruptb, read/clear (Table 36).
    pub const INTERRUPTB: u8 = 0x3F;
    /// Status0 (Table 37).
    pub const STATUS0: u8 = 0x40;
    /// Status1 (Table 38).
    pub const STATUS1: u8 = 0x41;
    /// Interrupt, read/clear (Table 39).
    pub const INTERRUPT: u8 = 0x42;
    /// FIFOs: TX FIFO on write, RX FIFO on read, no address auto-increment (Table 40, Table 16 note 10).
    pub const FIFOS: u8 = 0x43;
}

/// Reset values of 0x01-0x10 (Table 16 "Reg Value" column, Tables 17-32), indexed by address. Device ID is 0x9X.
pub const RESET_VALUES: [u8; 0x11] = [
    0x00, // 0x00: no register
    0x90, // DEVICE_ID: version B, product and revision vary (Table 17)
    0x03, // SWITCHES0: PDWN1 | PDWN2 (Table 18)
    0x20, // SWITCHES1: SPECREV = 01 (Table 19)
    0x31, // MEASURE (Table 20)
    0x60, // SLICE (Table 21)
    0x24, // CONTROL0: INT_MASK | HOST_CUR = 01 (Table 22)
    0x00, // CONTROL1 (Table 23)
    0x02, // CONTROL2: MODE = 01 (Table 24)
    0x06, // CONTROL3: N_RETRIES = 11 (Table 25)
    0x00, // MASK (Table 26)
    0x01, // POWER: PWR0 (Table 27)
    0x00, // RESET (Table 28)
    0x0F, // OCPREG (Table 29)
    0x00, // MASKA (Table 30)
    0x00, // MASKB (Table 31)
    0x00, // CONTROL4 (Table 32)
];

/// Device ID bits (Table 17).
pub mod device_id {
    /// Version ID, bits 7:4: 1000 = A, 1001 = B, 1010 = C.
    pub const VERSION_SHIFT: u8 = 4;
    /// Every known version has bit 7 set ("0x1001_XXXX" reset value, version codes 1xxx).
    pub const VERSION_MSB: u8 = 0x80;
}

/// Switches0 bits (Table 18).
pub mod switches0 {
    pub const PU_EN2: u8 = 1 << 7;
    pub const PU_EN1: u8 = 1 << 6;
    pub const VCONN_CC2: u8 = 1 << 5;
    pub const VCONN_CC1: u8 = 1 << 4;
    pub const MEAS_CC2: u8 = 1 << 3;
    pub const MEAS_CC1: u8 = 1 << 2;
    pub const PDWN2: u8 = 1 << 1;
    pub const PDWN1: u8 = 1 << 0;
}

/// Switches1 bits (Table 19). POWERROLE, SPECREV and DATAROLE are only used to build the automatic GoodCRC.
pub mod switches1 {
    pub const POWERROLE: u8 = 1 << 7;
    pub const SPECREV_SHIFT: u8 = 5;
    pub const SPECREV_MASK: u8 = 0b11 << 5;
    pub const DATAROLE: u8 = 1 << 4;
    pub const AUTO_CRC: u8 = 1 << 2;
    pub const TXCC2: u8 = 1 << 1;
    pub const TXCC1: u8 = 1 << 0;
}

/// Control0 bits (Table 22).
pub mod control0 {
    /// Self-clearing TX FIFO flush.
    pub const TX_FLUSH: u8 = 1 << 6;
    /// 1: all interrupts masked (the reset value).
    pub const INT_MASK: u8 = 1 << 5;
    pub const HOST_CUR_SHIFT: u8 = 2;
    /// HOST_CUR = 01: 80 uA, default USB power.
    pub const HOST_CUR_DEFAULT: u8 = 0b01 << 2;
    pub const AUTO_PRE: u8 = 1 << 1;
    pub const TX_START: u8 = 1 << 0;
}

/// Control1 bits (Table 23).
pub mod control1 {
    pub const ENSOP2DB: u8 = 1 << 6;
    pub const ENSOP1DB: u8 = 1 << 5;
    pub const BIST_MODE2: u8 = 1 << 4;
    /// Self-clearing RX FIFO flush.
    pub const RX_FLUSH: u8 = 1 << 2;
    pub const ENSOP2: u8 = 1 << 1;
    pub const ENSOP1: u8 = 1 << 0;
}

/// Control2 bits (Table 24).
pub mod control2 {
    pub const TOGGLE: u8 = 1 << 0;
}

/// Control3 bits (Table 25).
pub mod control3 {
    /// Self-clearing: send a Hard Reset ordered set.
    pub const SEND_HARD_RESET: u8 = 1 << 6;
    pub const BIST_TMODE: u8 = 1 << 5;
    pub const AUTO_HARDRESET: u8 = 1 << 4;
    pub const AUTO_SOFTRESET: u8 = 1 << 3;
    pub const N_RETRIES_SHIFT: u8 = 1;
    pub const N_RETRIES_MASK: u8 = 0b11 << 1;
    pub const AUTO_RETRY: u8 = 1 << 0;
}

/// Mask bits for INTERRUPT (Table 26); same positions as [`interrupt`].
pub mod mask {
    pub const M_VBUSOK: u8 = 1 << 7;
    pub const M_ACTIVITY: u8 = 1 << 6;
    pub const M_COMP_CHNG: u8 = 1 << 5;
    pub const M_CRC_CHK: u8 = 1 << 4;
    pub const M_ALERT: u8 = 1 << 3;
    pub const M_WAKE: u8 = 1 << 2;
    pub const M_COLLISION: u8 = 1 << 1;
    pub const M_BC_LVL: u8 = 1 << 0;
}

/// Power bits (Table 27).
pub mod power {
    /// Bandgap and wake circuit.
    pub const PWR0: u8 = 1 << 0;
    /// Receiver and measure block current references.
    pub const PWR1: u8 = 1 << 1;
    /// Measure block.
    pub const PWR2: u8 = 1 << 2;
    /// Internal oscillator.
    pub const PWR3: u8 = 1 << 3;
    /// Everything on. The driver leaves the oscillator on: no window in which an answer is missed after a TX.
    pub const ALL: u8 = 0x0F;
}

/// Reset bits (Table 28), both self-clearing.
pub mod reset {
    /// Reset the PD logic (transmitter and receiver) only.
    pub const PD_RESET: u8 = 1 << 1;
    /// Reset the whole chip, registers included.
    pub const SW_RES: u8 = 1 << 0;
}

/// Maska bits for INTERRUPTA (Table 30); same positions as [`interrupta`].
pub mod maska {
    pub const M_OCP_TEMP: u8 = 1 << 7;
    pub const M_TOGDONE: u8 = 1 << 6;
    pub const M_SOFTFAIL: u8 = 1 << 5;
    pub const M_RETRYFAIL: u8 = 1 << 4;
    pub const M_HARDSENT: u8 = 1 << 3;
    pub const M_TXSENT: u8 = 1 << 2;
    pub const M_SOFTRST: u8 = 1 << 1;
    pub const M_HARDRST: u8 = 1 << 0;
}

/// Maskb bits (Table 31).
pub mod maskb {
    pub const M_GCRCSENT: u8 = 1 << 0;
}

/// Status0a bits (Table 33).
pub mod status0a {
    pub const SOFTFAIL: u8 = 1 << 5;
    pub const RETRYFAIL: u8 = 1 << 4;
    pub const SOFTRST: u8 = 1 << 1;
    pub const HARDRST: u8 = 1 << 0;
}

/// Status1a bits (Table 34).
pub mod status1a {
    pub const TOGSS_SHIFT: u8 = 3;
    pub const TOGSS_MASK: u8 = 0b111 << 3;
}

/// Interrupta bits, read/clear (Table 35).
pub mod interrupta {
    pub const I_OCP_TEMP: u8 = 1 << 7;
    pub const I_TOGDONE: u8 = 1 << 6;
    pub const I_SOFTFAIL: u8 = 1 << 5;
    pub const I_RETRYFAIL: u8 = 1 << 4;
    pub const I_HARDSENT: u8 = 1 << 3;
    pub const I_TXSENT: u8 = 1 << 2;
    pub const I_SOFTRST: u8 = 1 << 1;
    pub const I_HARDRST: u8 = 1 << 0;
}

/// Interruptb bits, read/clear (Table 36).
pub mod interruptb {
    pub const I_GCRCSENT: u8 = 1 << 0;
}

/// Status0 bits (Table 37).
pub mod status0 {
    pub const VBUSOK: u8 = 1 << 7;
    pub const ACTIVITY: u8 = 1 << 6;
    pub const COMP: u8 = 1 << 5;
    pub const CRC_CHK: u8 = 1 << 4;
    pub const ALERT: u8 = 1 << 3;
    pub const WAKE: u8 = 1 << 2;
    pub const BC_LVL_MASK: u8 = 0b11;
}

/// Status1 bits (Table 38).
pub mod status1 {
    pub const RXSOP2: u8 = 1 << 7;
    pub const RXSOP1: u8 = 1 << 6;
    pub const RX_EMPTY: u8 = 1 << 5;
    pub const RX_FULL: u8 = 1 << 4;
    pub const TX_EMPTY: u8 = 1 << 3;
    pub const TX_FULL: u8 = 1 << 2;
    pub const OVRTEMP: u8 = 1 << 1;
    pub const OCP: u8 = 1 << 0;
}

/// Interrupt bits, read/clear (Table 39).
pub mod interrupt {
    pub const I_VBUSOK: u8 = 1 << 7;
    pub const I_ACTIVITY: u8 = 1 << 6;
    pub const I_COMP_CHNG: u8 = 1 << 5;
    pub const I_CRC_CHK: u8 = 1 << 4;
    pub const I_ALERT: u8 = 1 << 3;
    pub const I_WAKE: u8 = 1 << 2;
    pub const I_COLLISION: u8 = 1 << 1;
    pub const I_BC_LVL: u8 = 1 << 0;
}

/// TX FIFO tokens (Table 41).
pub mod tx_token {
    /// Not a FIFO entry but a command: start the transmitter, written last in the same burst.
    pub const TXON: u8 = 0xA1;
    /// Sync-1 K-code.
    pub const SOP1: u8 = 0x12;
    /// Sync-2 K-code.
    pub const SOP2: u8 = 0x13;
    /// Sync-3 K-code.
    pub const SOP3: u8 = 0x1B;
    /// RST-1 K-code.
    pub const RESET1: u8 = 0x15;
    /// RST-2 K-code.
    pub const RESET2: u8 = 0x16;
    /// Followed by N packed bytes, N in the 5 LSBs (2..=30).
    pub const PACKSYM: u8 = 0x80;
    /// Insert the hardware CRC.
    pub const JAM_CRC: u8 = 0xFF;
    /// End of packet.
    pub const EOP: u8 = 0x14;
    /// Turn the transmit driver off.
    pub const TXOFF: u8 = 0xFE;
}

/// RX FIFO tokens, the first byte of each received packet (Table 42): the 3 MSBs say which SOP*.
pub mod rx_token {
    pub const MASK: u8 = 0b1110_0000;
    pub const SOP: u8 = 0b1110_0000;
    pub const SOP1: u8 = 0b1100_0000;
    pub const SOP2: u8 = 0b1010_0000;
    pub const SOP1DB: u8 = 0b1000_0000;
    pub const SOP2DB: u8 = 0b0110_0000;
}

/// FIFO sizes (§BMC Power Delivery): 48 bytes for transmit, 80 for receive.
pub const TX_FIFO_SIZE: usize = 48;
/// See [`TX_FIFO_SIZE`].
pub const RX_FIFO_SIZE: usize = 80;
