# Features

Source of truth for features, bugs and plans. IDs are stable: never renumber or reuse them.
Status: ✅ done (tested on hardware: say which), 🧪 built, host-tested only, 🚧 partial, 🐛 bug, 💡 planned.

## FUSB302 driver (FUSB)

Crate `fusb302/`. Datasheet: onsemi FUSB302B/D Rev. 5, August 2021. The crates.io name `fusb302` is taken by
another crate (0.2.2): `publish = false` until it gets a free name.

- 🧪 FUSB-1 init: SW_RES, Device ID check (version 1xxx), unattached sink configuration (Rd on both CC, all power
  incl. oscillator, AUTO_RETRY, auto soft/hard reset off, masks for VBUSOK/CRC_CHK/ALERT/COLLISION and the TX
  outcome) in one 14-register write; 4 transactions.
- 🧪 FUSB-2 sink attach: VBUSOK (without it: FUSB-12), then BC_LVL on CC1 and CC2 (measure switch batched with the
  read), BMC driver, measure and AUTO_CRC on the Rp side, FIFOs flushed and PD logic reset; Rp level (default, 1.5 A,
  3 A). Detach on VBUSOK falling, also the VBUS drop of a Hard Reset: the next `wait_attached` attaches again. A detach ends
  a waiting `receive` with `RxError::Detached`, once (usbpd's `Driver` sees `Discarded`: it has no word for it). Source and DRP roles: FUSB-10.
- 🧪 FUSB-3 receive: status block 0x3C-0x42 + first RX FIFO bytes (FUSB-13) + Status1 in one transaction, the rest of a
  message + CRC + Status1 in a second; queued messages read without waiting; software CRC check; GoodCRC dropped (chip already reported I_TXSENT); cancel safe between transactions;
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
  update rides along at the end of the next read transaction (no extra round trip): after a message read in one
  transaction that is the status read confirming our answer, so a GoodCRC sent before it still says the old
  revision, which §6.2.1.1.5 allows. SPECREV 10 is "Do Not Use" in
  Table 19: check on hardware (FUSB-9), `GoodCrcRevision::Fixed(Rev2)` if it misbehaves.
- 🧪 FUSB-7 `usbpd_traits::Driver` (usbpd-traits 2.0, used by usbpd 3.0): HAS_AUTO_GOOD_CRC, HAS_AUTO_RETRY,
  wait_for_vbus = attach, I2C errors back off a poll interval and report Discarded.
- 🧪 FUSB-8 `Stats`: transactions in total, per received message (last, max), per transmitted message (last, max),
  confirm reads, GoodCRCs dropped, CRC mismatches, FIFO desyncs, races kept / dropped, second FIFO reads (FUSB-13),
  hard resets.
- ✅ FUSB-9 hardware run: ZY12PDN's FUSB302B through rePort (B200A 027, firmware 0.10.26, one of our dev machines, 2 Nov 2026,
  usb_io_fw HOST-7 M1) against Portwright B153A's UCPD2 source, `VbusSense::None`, I2C 400 kHz urgent, INT_N on an IO.
  Source_Capabilities -> Request against tReceiverResponse 15 ms: p50 7.5 ms, p90 8.6 ms, max 9.7 ms in 26
  negotiations (GoodCRC of the caps to the end of the Request, Portwright's device time). One transaction per
  received message (1-PDO caps, Accept, PS_RDY) and per Request, one confirm read. Empty RX FIFO: every Accept and
  PS_RDY (7 bytes) read 15 into the FIFO, over 100 of them in the runs, no CRC mismatch or desync and every message
  decoded, so the chip takes the speculative read (`speculative_read_len` stays 15); the bytes it returns were not
  dumped. RX race: `rx_race_kept` and `rx_race_dropped` 0 in 81 messages. SPECREV: the automatic GoodCRC carries
  10 (PD 3.0) and Portwright takes it. ACTIVITY before attach: 10 of 10 cold starts attached while the source was
  already sending Source_Capabilities, and reached a contract. `rx_second_reads` counted one per transmitted
  message (26 of 26 TX), not per received one: it counts the GoodCRC drain of the TX confirm too. Seen, not
  explained: 5 of 155 messages from Portwright needed its retry, the chip's GoodCRC missing (2) or garbled (3).
- 💡 FUSB-10 source and DRP roles: Rp (HOST_CUR) and Rd detection per Table 6, toggle (Table 4).
- 💡 FUSB-11 SOP' / SOP'' and their debug variants (ENSOP*, RX tokens of Table 42), needs a `Driver` that carries
  the SOP type.
- 🧪 FUSB-12 attach without VBUS: `Config::vbus_sense = VbusSense::None` for a board whose VBUS pin carries nothing (the
  ZY12PDN ties it to GND). Attach: BC_LVL on both pins polled every `cc_poll_us` (2 transactions), Rp on one pin for
  `cc_debounce_us` (tCCDebounce, USB Type-C 2.0 Table 4-31), `wait_for_vbus` returns on it. Detach: `receive` reads
  Status0 alone every `cc_poll_us` (1 transaction) on top of waiting on INT_N, BC_LVL 00 for `pd_debounce_us`
  (tPDDebounce, §4.5.2.2.5.2) is a detach. A sample with ACTIVITY set says nothing (Table 37), a received message
  ends the debounce, VBUS is not looked at, so a Hard Reset is no detach. I_BC_LVL stays masked: it fires on PD
  signalling too, and a wake-up then starts a FIFO read in the middle of a packet. The message path is the one of
  FUSB-3/4, polling is the price. Open on hardware (FUSB-9): that ACTIVITY covers the CC pins as read here before
  attach (AUTO_CRC and TXCC off).
- 🧪 FUSB-13 speculative read length: `Config::speculative_read_len`, 7..=35 FIFO bytes in the first transaction,
  default 15: a Source_Capabilities with 1-2 PDOs is 1 transaction instead of 2. `Stats::rx_second_reads` counts the
  rest. Shorter messages read past their end: bytes of the next packet are kept for it, what an empty FIFO returns is
  told from them by Status1 and the CRC. So every short message now reads the empty FIFO, which until now only a wake
  without a message did: FUSB-9 has to show that the chip takes it, `speculative_read_len = 7` is the way back.
  `Config::first_transaction_read_len` is what a bus has to carry per transaction (23 bytes at the default); on
  ww_i2c that is `max_read_len`, `max_write_read_len` only limits the write of a plain register read.
  The chip takes the read past a message's end: M1's missing and garbled GoodCRCs were Portwright's (typec_dongle FW-62).
  Reads of 15 or 35 bytes from the FIFO without pause during a partner's messages left the retry rate where it was
  (rePort 027, ZY12PDN's FUSB302B, 3 Nov 2026, 400 kHz: 3.7-4.1% against 3.5% without them), so the default stays 15.
- 🧪 FUSB-14 chip reset recovery: a dip of the chip's supply puts every register back at its reset value
  (§Power Up, Initialization and Reset). Power at 0x01 turns the measure block off (Table 27), so BC_LVL stays 00
  and no attach comes, and Control0's INT_MASK (0x24, Table 22) keeps INT_N high. Unattached, `wait_attached` reads
  Mask1 and Power back (1 transaction, Tables 26, 27): at their reset values the chip is configured again as `init`
  does, without SW_RES, and `Stats::chip_resets` counts it. Checked at the start of each wait and then once a second
  while it waits, and with VBUS sense also when VBUS is there and no Rp shows. Not on the message paths: an
  attached chip that resets reads BC_LVL 00 (no VBUS sense: a detach after tPDDebounce, then the check), but with
  `VbusSense::Chip` and INT_N an attached `receive` still waits on INT_N alone. Sim-tested (SINK-3).

## Simulator (SIM)

- 🧪 SIM-1 `fusb302::sim` (feature `sim`): register-level FUSB302B with a source partner: register map and reset
  values, auto-increment except FIFOs, embedded-hal operation merging, clear-on-read interrupts, INT_N, RX FIFO
  tokens + CRC, TX token parsing, auto GoodCRC from Switches1 (logged), partner GoodCRC or retry failure,
  SEND_HARD_RESET, flushes, BC_LVL of the measured CC pin and I_BC_LVL, VBUSOK, ACTIVITY with BC_LVL low while the
  partner signals; a VBUS pin that isn't wired, Rp and VBUS moving on their own (Rp removal, Hard Reset), what an
  empty RX FIFO reads as; partner messages mid-transaction (race tests), injected NACKs; transaction counter.

## PD message log (LOG)

Crate `pd_log/`. Shared by the rePort sink (usb_io_fw) and Portwright's source (typec_dongle), so both sides log the
same way and a pair harness can line up one exchange from both ends.

- 🧪 LOG-1 `Record` (direction, SOP, device time in µs, host time, outcome, raw header + payload bytes), `no_std`,
  no alloc, `Copy`; feature `std` adds decode with usbpd 3.x's parser (tracking each source's last
  `Source_Capabilities` so a `Request`'s PDO kind resolves), JSON lines in and out (serde), `merge_logs` (stable
  sort by host time), and a `pd-log` bin (`print`, `merge`; shell completions, colour, `--version` with the
  build's git SHA). Host-tested only: no hardware or firmware integration yet (`dg pd log` / the rePort sink are
  later pieces of the planned rePort PD work).

## PD sink (SINK)

Crate `pd_sink/` (std, tokio): usbpd 3.0's sink policy engine on a PHY, generic (no rePort or board code; the rePort
wiring, power sequence and CLI are usb_io_fw HOST-7).

- 🧪 SINK-1 sink library: `PdSink` runs usbpd's sink policy engine over a `SinkPhy` (implemented for `fusb302`) with
  usbpd's timers on tokio time (`TokioTimer`, and `TokioDelay` for the driver). Every RX and TX message, and each hard
  reset, goes into a `pd_log::Record` with host time and the caller's device time (`Clock`); GoodCRCs are left out
  (the chip handles them). `Event`s: attach, message, capabilities, request, contract, hard and soft reset, detach;
  the contract (PDO, kind, voltage, current, revision, RDO) also in a `watch` channel. A detach (fusb302's
  `RxError::Detached`) drops the engine and starts a new one at the next attach. After a hard reset, a PHY without
  VBUS sense waits up to `hard_reset_wait` (2.5 s) for the source's first message before SinkWaitCapTimer starts
  (§8.3.3.3.9): without it the sink hard-resets a source still in tSrcRecover. Stops on `PartnerUnresponsive` (3
  hard resets) or ErrorRecovery. Host-tested on `fusb302::sim` with paused tokio time, with and without VBUS sense:
  fixed 5 V, hard reset from either side, soft reset, detach and attach, every message in the log, 1 I2C transaction
  per received message (2-PDO caps) and per Request. Hardware: usb_io_fw HOST-7 and M1.
- 🧪 SINK-2 policies and test knobs: `Policy::HighestPower` (fixed PDOs, most watts, then the higher voltage),
  `Policy::Fixed` (a voltage, a current or the PDO's maximum, Capability Mismatch over it), `Policy::Pps` (20 mV / 50
  mA steps; usbpd repeats the request every 5 s as keep-alive); a PDO not offered falls back to vSafe5V and says so
  (`Choice::fallback`). `SinkControl::set_policy` while running requests again. `request_delay` holds the Request back
  after a Source_Capabilities, for testing a source against a late Request.

- 🧪 SINK-3 attach after a chip reset: seen once in M1 (2 Nov 2026). A Request and a Soft_Reset got no GoodCRC
  (Portwright, FW-56), the sink sent Hard Reset and reported `Detached` right away. It did not attach again in the
  next 8 s, while Portwright showed `attached`. Cause, from the sequence: Portwright takes VBUS away after the hard reset,
  the ZY12PDN's rail drops from about 3.2 V to the 2.9 V rePort gives on IO0, and the FUSB302B lost its
  configuration. With Power at its reset value the measure block is off, BC_LVL reads 00 (the detach) and never
  shows the Rp again, and Portwright, which only looks for Rd, stays `attached`. Fixed by FUSB-14. Sim test
  `a_chip_reset_after_the_sinks_hard_reset_is_a_detach_and_an_attach`: no GoodCRC, the sink's hard reset, a chip
  reset, then a detach, an attach and a contract. Not reproduced on hardware yet.
- ✅ SINK-4 a sent message's host time: in M1 a TX record's host time was when the TX confirm read came back, so in
  a merged log rePort's Request showed about 4-5 ms after Portwright received it, after Portwright's Accept and PS_RDY.
  Now `SinkPhy::transmit` gets a `written` hook, called when the TX FIFO write returns (`fusb302::transmit_with`),
  and the record takes its host time there; the outcome and the device time still come after the confirm.
  Tested on rePort 027 with the ZY12PDN's FUSB302B against Portwright B153A (3 Nov 2026): in two merged runs of 26
  Requests the sink's record comes p50 2.0 ms before Portwright's, where M1's came 4.2 ms after.
  Sim test `a_sent_message_has_the_host_time_it_went_out` (a PHY whose confirm comes 4 ms late).

## Dropped and superseded
