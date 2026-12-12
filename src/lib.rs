//! A small ground control station.
//!
//! `vehicle` says what an operator can ask of a vehicle and what it reports, with no protocol in it.
//! `ardupilot` implements that with MAVLink; everything about MAVLink is private to it.
//! `station` passes typed lines to a vehicle and shows what it says, and `console` handles the text
//! typed and shown. `connect` supplies TCP and the clock; `main.rs` supplies the keyboard. For the
//! optional window, `worker` runs each vehicle's station on its own thread and `gui` draws it.
//!
//! Each stateful part is a trait with a private implementation and a `make_` function. `main.rs`
//! chooses the vehicle and passes it in.

pub mod ardupilot;
pub mod connect;
pub mod console;
pub mod fleet;
#[cfg(feature = "gui")]
pub mod gui;
pub mod station;
pub mod vehicle;
pub mod worker;
