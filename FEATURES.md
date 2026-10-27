# Features

Source of truth for features, bugs and plans. IDs are stable: never renumber or reuse them.
Status: ✅ done (tested on hardware: say which), 🧪 built, host-tested only, 🚧 partial, 🐛 bug, 💡 planned.

## FUSB302 driver (FUSB)

Crate `fusb302/`. Datasheet: onsemi FUSB302B/D Rev. 5, August 2021. The crates.io name `fusb302` is taken by
another crate (0.2.2): `publish = false` until it gets a free name.

- 🧪 FUSB-1 init: SW_RES, Device ID check (version 1xxx), unattached sink configuration (Rd on both CC, all power
  incl. oscillator, AUTO_RETRY, auto soft/hard reset off, masks for VBUSOK/CRC_CHK/ALERT/COLLISION and the TX
  outcome) in one 14-register write; 4 transactions.
- 🧪 FUSB-2 sink attach: VBUSOK, then BC_LVL on CC1 and CC2 (measure switch batched with the read), BMC driver,
  measure and AUTO_CRC on the Rp side, FIFOs flushed and PD logic reset; Rp level (default, 1.5 A, 3 A). Detach on
  VBUSOK falling. Source and DRP roles: FUSB-10.
- 🧪 FUSB-3 receive: status block 0x3C-0x42 + first 7 RX FIFO bytes + Status1 in one transaction, the rest of a data
  message + CRC + Status1 in a second (control message: 1, data message: 2); queued messages read without waiting;
  software CRC check; GoodCRC dropped (chip already reported I_TXSENT); cancel safe between transactions;
  `speculative_fifo_read = false` reads the FIFO only after the status (1 more transaction). Open on hardware:
  what an RX FIFO read returns while empty, and whether a message can land between the status and FIFO reads
  (handled: kept when its CRC checks, counted in `rx_race_kept` / `rx_race_dropped`): measure in FUSB-9.
- 🧪 FUSB-4 transmit: SOP x3, SOP2, PACKSYM, data, JAM_CRC, EOP, TXOFF, TXON in one FIFO write; oscillator stays on;
  outcome from I_TXSENT / I_RETRYFAIL / I_COLLISION / hard reset, in one status read with INT_N (it also drains the
  GoodCRC); timeout in poll ticks.
- 🧪 FUSB-5 hard reset: send (SEND_HARD_RESET, wait I_HARDSENT) and receive (I_HARDRST): FIFOs flushed and PD logic
  reset in one write; reported to receive and transmit.
- 🧪 FUSB-6 GoodCRC header: POWERROLE / DATAROLE from the config, SPECREV following the partner's revision (USB PD
  3.2 §6.2.1.1.5) or fixed; N_RETRIES 3 for PD 2.0, 2 for PD 3.x (USB PD 3.2 Table 6.70) or fixed. The register
  update rides along at the end of the next read transaction (no extra round trip). SPECREV 10 is "Do Not Use" in
  Table 19: check on hardware (FUSB-9), `GoodCrcRevision::Fixed(Rev2)` if it misbehaves.
- 🧪 FUSB-7 `usbpd_traits::Driver` (usbpd-traits 2.0, used by usbpd 3.0): HAS_AUTO_GOOD_CRC, HAS_AUTO_RETRY,
  wait_for_vbus = attach, I2C errors back off a poll interval and report Discarded.
- 🧪 FUSB-8 `Stats`: transactions in total, per received message (last, max), per transmitted message (last, max),
  confirm reads, GoodCRCs dropped, CRC mismatches, FIFO desyncs, races kept / dropped, hard resets.
- 💡 FUSB-9 hardware run: ZY12PDN's FUSB302B through rePort (B200A, omarchy-m1), Source_Capabilities -> Request
  against tReceiverResponse 15 ms, transactions from `Stats`; empty-FIFO reads, the RX race and SPECREV 10 checked.
- 💡 FUSB-10 source and DRP roles: Rp (HOST_CUR) and Rd detection per Table 6, toggle (Table 4).
- 💡 FUSB-11 SOP' / SOP'' and their debug variants (ENSOP*, RX tokens of Table 42), needs a `Driver` that carries
  the SOP type.

## Simulator (SIM)

- 🧪 SIM-1 `fusb302::sim` (feature `sim`): register-level FUSB302B with a source partner: register map and reset
  values, auto-increment except FIFOs, embedded-hal operation merging, clear-on-read interrupts, INT_N, RX FIFO
  tokens + CRC, TX token parsing, auto GoodCRC from Switches1 (logged), partner GoodCRC or retry failure,
  SEND_HARD_RESET, flushes, BC_LVL of the measured CC pin, VBUSOK; partner messages mid-transaction (race tests),
  injected NACKs; transaction counter.

## Dropped and superseded
