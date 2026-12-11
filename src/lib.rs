//! A small MAVLink ground control station.
//!
//! `command`, `mission`, `telemetry` and `session` do no I/O and are told the current time, so tests control both.
//! `link` frames messages over any byte stream, `station` joins these together, and `console` handles
//! the text typed and shown. `main.rs` supplies TCP, the keyboard and the clock.
//!
//! Each stateful part is a trait with a private implementation and a `make_` function. `main.rs`
//! creates them and passes them in.

pub mod command;
pub mod console;
pub mod link;
pub mod mission;
pub mod movement;
pub mod session;
pub mod station;
pub mod telemetry;
