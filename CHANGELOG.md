# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), versions follow [Semantic Versioning](https://semver.org/).

## [Unreleased]

### Changed

- Docs name the Portwright repo `portwright` (was `typec_dongle`, renamed).

## [0.3.2] - 2026-11-20

### Changed

- Donguru is now Portwright: its logs carry the source `portwright`; old `donguru` logs still read and merge (LOG-1).

## [0.3.1] - 2026-11-07

### Changed

- docs: internal references removed.

## [0.3.0] - 2026-11-03

### Added

- `fusb302`: `Stats::chip_resets`, and `Sim::power_on_reset` for tests (FUSB-14).
- `fusb302`: `transmit_with(data, written)`, `transmit` that calls `written` once the TX FIFO write returned (SINK-4).

### Changed

- `pd_sink`: **Breaking:** `SinkPhy::transmit` takes a `written` hook, called when the message went to the chip
  (SINK-4).

### Fixed

- `fusb302`: a chip that lost its configuration to a supply dip is configured again while unattached. Until now it
  never attached again: its measure block was off and INT_N masked (FUSB-14, SINK-3).
- `pd_sink`: a sent message's log record has the host time it went to the chip, not the time its TX confirm was
  read back: a merged log showed rePort's Request after the source's Accept (SINK-4).

## [0.2.1] - 2026-11-02

### Tested

- `fusb302` on hardware (FUSB-9): the ZY12PDN's FUSB302B through rePort B200A 027 against Donguru's UCPD2 source,
  without VBUS sense. Source_Capabilities to Request p50 7.5 ms, max 9.7 ms (tReceiverResponse 15 ms), one I2C
  transaction per message; the speculative read into an empty RX FIFO, the RX race, SPECREV in GoodCRC and attach
  under CC activity all checked. Found, not fixed: SINK-3 (no attach after the sink's own hard reset, seen once) and
  SINK-4 (a TX record's host time comes from the confirm read).

## [0.2.0] - 2026-11-02

### Added

- `pd_log`: `Record` (direction, SOP, device/host time, outcome, raw bytes), `no_std`, no alloc; feature `std`
  adds decode via usbpd 3.x's parser, JSON lines in and out, `merge_logs` by host time, and a `pd-log` bin
  (`print`, `merge`) with completions, colour and `--version` with the build's git SHA (LOG-1).
- `pd_sink`: new crate, a USB PD sink on usbpd 3.0's policy engine over a `SinkPhy` (`fusb302` implements it), on
  tokio time: every message as a `pd_log::Record`, `Event`s and a contract `watch`, restart after a detach, a wait
  for the source after a hard reset when the PHY has no VBUS sense (SINK-1).
- `pd_sink`: `Policy` (highest power, fixed voltage, PPS with usbpd's keep-alive, vSafe5V fallback), changeable while
  running, and a request delay for late-Request tests against a source (SINK-2).

### Changed

- `fusb302`: **Breaking:** `receive` ends with the new `RxError::Detached` when the source goes away, in both
  `VbusSense` modes, instead of waiting on; the `usbpd_traits::Driver` impl reports it as `Discarded` (FUSB-2,
  FUSB-12).

## [0.1.1] - 2026-11-02

### Added

- `fusb302`: `Config::vbus_sense` with `VbusSense::None` for boards without VBUS on the chip: attach after an Rp on one
  CC pin for `cc_debounce_us`, detach after Rp is gone for `pd_debounce_us`, polled every `cc_poll_us`; a Hard Reset
  is not a detach (FUSB-12).
- `fusb302`: `Config::speculative_read_len` sets how many RX FIFO bytes the first transaction reads,
  `Config::first_transaction_read_len` what that means for the bus, `Stats::rx_second_reads` how often a message
  needed another read (FUSB-13).
- `fusb302::sim`: a VBUS pin that isn't wired, Rp and VBUS moving on their own, ACTIVITY and I_BC_LVL, the byte an
  empty RX FIFO reads as (SIM-1).

### Changed

- `fusb302`: the first read takes 15 RX FIFO bytes instead of 7, so a Source_Capabilities with 1-2 PDOs costs 1
  transaction. Short messages now read past their end, also into an empty FIFO; `speculative_read_len = 7` keeps the
  old length. After a message read in 1 transaction the GoodCRC revision update goes out with the next status read
  (FUSB-13, FUSB-6).

## [0.1.0] - 2026-10-27

### Added

- `fusb302`: `no_std` FUSB302(B) driver over `embedded_hal_async::i2c::I2c` with an optional INT_N `Wait` pin:
  init and Device ID check (FUSB-1), sink attach with CC pin and Rp level detection (FUSB-2), PD receive in at most
  2 I2C transactions (FUSB-3), transmit as one FIFO write with the oscillator left on (FUSB-4), hard reset send and
  receive (FUSB-5), GoodCRC Specification Revision and retry count following the partner's revision (FUSB-6),
  `usbpd_traits::Driver` for the usbpd policy engines (FUSB-7), per-message transaction counters (FUSB-8).
- `fusb302` feature `sim`: register-level simulated FUSB302B with a port partner, as an I2c bus, INT_N pin and delay
  for host tests (SIM-1).
