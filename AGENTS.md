# Working on pd_bench

Guidance for AI agents and contributors. Read this before changing code.

## Layout

- `fusb302/`: `no_std` FUSB302(B) driver over embedded-hal-async, batched I2C transactions, implements
  `usbpd_traits::Driver`; feature `sim` adds a register-level simulated FUSB302 for host tests.
- `pd_log/`: PD message records (`no_std` core), decode with usbpd, JSON lines, merge; the `pd-log` bin.
- `pd_sink/`: std/tokio USB PD sink on usbpd's policy engine over a `SinkPhy` (fusb302), policies, events, log.
  Board wiring lives in the caller (usb_io_fw), never here.

## FEATURES.md is the source of truth

[FEATURES.md](FEATURES.md) lists every feature with its status, every known bug and what is planned, with stable IDs
per area (`FUSB-1`, `SIM-1`, ...).

- Read the relevant area before starting. Name IDs with a short slug when talking to the user (`FUSB-3 batched-rx`);
  commit messages, CHANGELOG and code `TODO`s keep the bare ID. New ids are the next free number in that area.
- Update it in the same commit as the code. ✅ for anything touching hardware means tested on a board: say which.
  Built but not tested on hardware is 🧪. Never renumber or reuse IDs; obsolete items go to *Dropped and superseded*.

## CHANGELOG.md records every change

Every change a user of a crate would notice gets an entry under `## [Unreleased]` in the same commit (`### Added`,
`### Changed`, `### Fixed`, `### Removed`), short, with the feature ID in parentheses. API breaks are marked
**Breaking:**. Pure refactors and typo fixes don't need one.

## Commands

```sh
just test        # host tests (driver against the simulated FUSB302) and the no_std build
just lint        # fmt, clippy (host and thumbv6m), no warnings
```

## Conventions

- `fusb302` is `no_std`, no alloc, no panics on caller input, no bundled C; dependencies with
  `default-features = false`.
- Every register claim in `fusb302` cites the FUSB302B datasheet (onsemi FUSB302B/D Rev. 5, August 2021) by table or
  section; PD protocol claims cite the USB PD 3.2 spec section.
- The I2C budget is a tested property: at most 2 transactions per received message, 1 to put a message on the wire
  (`Stats`, and the simulator's own transaction count). A change that costs a transaction on these paths needs a
  reason in the commit.
- No read-modify-write: registers are written from shadow copies; clear-on-read registers are read once.
- No busy waits: waiting is on INT_N or a `DelayNs` poll interval, bounded by a timeout on TX paths.
- Not board specific: no wiring, no rePort or ZY12PDN constants in `fusb302`.
- Commits: Conventional Commits with a scope (`feat(fusb302): ...`), body with what and why.
