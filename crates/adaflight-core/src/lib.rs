//! Incremental Rust migration of the hardware-independent adaflight core.
//!
//! This crate is incomplete and must not be used to fly an aircraft. Public functions mirror
//! source preconditions with assertions so invalid and non-finite values fail visibly.

#![forbid(unsafe_code)]

pub mod filters;
pub mod maths;
