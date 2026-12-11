//! A small MAVLink ground control station.
//!
//! `command`, `telemetry` and `session` do no I/O and are told the current time, so tests control both.
//! `link` frames messages over any byte stream, `station` joins these together, and `console` handles
//! the text typed and shown. `main.rs` supplies TCP, the keyboard and the clock.

pub mod command;
pub mod console;
pub mod link;
pub mod session;
pub mod station;
pub mod telemetry;
