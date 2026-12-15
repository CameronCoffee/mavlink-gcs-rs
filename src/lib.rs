//! A small ground control station.
//!
//! `vehicle` says what an operator can ask of a vehicle and what it reports, with no protocol in it.
//! `ardupilot` implements that with MAVLink; everything about MAVLink is private to it.
//! `station` passes requests to a vehicle and prints what comes of them, and `console` turns typed
//! text into requests. `connect` supplies TCP and the clock; `main.rs` supplies the keyboard. For
//! the optional window, `station_thread` runs each vehicle's station on its own thread and `gui` draws it.
//!
//! Each stateful part is a trait with a private implementation and a `make_` function. `main.rs`
//! chooses the vehicle and passes it in.

pub mod ardupilot;
pub mod connect;
pub mod console;
pub mod fleet;
pub mod flight_log;
#[cfg(feature = "gui")]
pub mod gui;
pub mod station;
pub mod station_thread;
pub mod vehicle;
