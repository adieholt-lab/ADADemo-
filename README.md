# adaflight-rs

An incremental Rust migration of [Jbsco/adaflight](https://github.com/Jbsco/adaflight),
flight-control firmware for multirotors and fixed-wing aircraft. The migration baseline is
upstream commit `e481dd947b1dbd7016ae722a90ab1d9dbabaa860`.

> **Safety warning:** this repository is an incomplete, modified research port. It is not
> certified, is not ready to fly an aircraft, and currently contains no hardware target.

## Current coverage

The initial host-only slice ports the upstream `Adaflight.Maths` and `Adaflight.Filters`
packages. Recorded upstream vectors verify their binary32 behavior. PID control, mixers,
sensors, protocols, scheduling, configuration, embedded targets, and tools are not yet ported.
See [MIGRATION.md](MIGRATION.md) for the authoritative coverage ledger.

## Verify

Install the Rust toolchain declared in `rust-toolchain.toml`, then run:

```sh
cargo fmt --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```

## License and provenance

This derivative is licensed under GPL-3.0-or-later. See [LICENSE](LICENSE) and
[NOTICE.md](NOTICE.md). The original adaflight project is itself derived from Betaflight.
