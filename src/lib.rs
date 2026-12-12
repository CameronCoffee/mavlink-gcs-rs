//! A small MAVLink ground control station.
//!
//! `command`, `mission`, `telemetry` and `session` do no I/O and are told the current time, so tests control both.
//! `link` frames messages over any byte stream, `station` joins these together, and `console` handles
//! the text typed and shown. `connect` supplies TCP and the clock; `main.rs` supplies the keyboard,
//! and the optional `gui` binary supplies a window instead.
//!
//! Each stateful part is a trait with a private implementation and a `make_` function. `main.rs`
//! creates them and passes them in.

pub mod command;
pub mod connect;
pub mod console;
#[cfg(feature = "gui")]
pub mod gui;
pub mod link;
pub mod mission;
pub mod movement;
pub mod session;
pub mod station;
pub mod telemetry;
