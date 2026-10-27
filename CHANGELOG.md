# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), versions follow [Semantic Versioning](https://semver.org/).

## [Unreleased]

## [0.1.0] - 2026-10-27

### Added

- `fusb302`: `no_std` FUSB302(B) driver over `embedded_hal_async::i2c::I2c` with an optional INT_N `Wait` pin:
  init and Device ID check (FUSB-1), sink attach with CC pin and Rp level detection (FUSB-2), PD receive in at most
  2 I2C transactions (FUSB-3), transmit as one FIFO write with the oscillator left on (FUSB-4), hard reset send and
  receive (FUSB-5), GoodCRC Specification Revision and retry count following the partner's revision (FUSB-6),
  `usbpd_traits::Driver` for the usbpd policy engines (FUSB-7), per-message transaction counters (FUSB-8).
- `fusb302` feature `sim`: register-level simulated FUSB302B with a port partner, as an I2c bus, INT_N pin and delay
  for host tests (SIM-1).
