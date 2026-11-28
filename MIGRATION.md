# Migration ledger

## Rules

- Baseline: `Jbsco/adaflight@e481dd947b1dbd7016ae722a90ab1d9dbabaa860`.
- `ported` means the complete reviewed source package has a Rust implementation and all
  applicable recorded vectors pass at the upstream tolerance.
- `partial` means useful code exists but the source package or parity coverage is incomplete.
- Embedded support additionally requires target builds and hardware-in-loop evidence.

## Coverage

| Source area | Status | Rust location | Verification |
| --- | --- | --- | --- |
| `Adaflight.Maths` | ported | `crates/adaflight-core/src/maths.rs` | `maths.csv` parity + unit tests |
| `Adaflight.Filters` | ported | `crates/adaflight-core/src/filters.rs` | `filters.csv` parity + unit tests |
| vectors, matrices, transforms, codecs | not started | — | — |
| PID, rates, mixer, arming, failsafe | not started | — | — |
| sensors, attitude, position | not started | — | — |
| scheduler and task set | not started | — | — |
| receivers | not started | — | — |
| configuration, CLI, MSP | not started | — | — |
| navigation, telemetry, OSD, logging | not started | — | — |
| host target and simulator | not started | — | — |
| STM32 targets and drivers | not started | — | — |
| DFU/MSP tools | not started | — | — |

## Known limitations

- The crate is host-only and uses the Rust standard library.
- SPARK proofs are not mechanically translated. Rust range checks and parity tests preserve the
  selected packages' runtime behavior, but they are not a replacement for the upstream proofs.
- No flight loop, protocol endpoint, persistent configuration, or hardware interface exists yet.
