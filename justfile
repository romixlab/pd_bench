# pd_bench: no_std FUSB302 driver and a PC-driven USB PD bench.

default:
    @just --list

# The tests. `just test`: all of them (test-all), the run of the merge gate. `just test --changed`: only the
# workspace crates changed against main and the crates that depend on them.
test *flags:
    if [ "{{flags}}" = "--changed" ]; then if command -v changed-tests >/dev/null 2>&1; then f=$(changed-tests) && if [ -n "$f" ]; then cargo nextest run --workspace --all-features -E "$f"; fi; else echo "changed-tests not found; running the full test suite instead" >&2; {{just_executable()}} test-all; fi; else {{just_executable()}} test-all {{flags}}; fi

# Host tests (the driver and pd_sink against the simulated FUSB302, pd_log's decode/JSON/merge) plus a no_std build for an MCU
test-all:
    cargo test --workspace --all-features --quiet
    cargo check -p fusb302 --target thumbv6m-none-eabi
    cargo check -p pd_log --target thumbv6m-none-eabi

# Format check and clippy without warnings, host and MCU
lint:
    cargo fmt --all --check
    cargo clippy --workspace --all-targets --all-features -- -D warnings
    cargo clippy -p fusb302 --target thumbv6m-none-eabi -- -D warnings
    cargo clippy -p pd_log --target thumbv6m-none-eabi -- -D warnings

# Library only so far: nothing to install on this PC
install: test

# Bring this PC up to main
deploy:
    tpm repos pull pd_bench
