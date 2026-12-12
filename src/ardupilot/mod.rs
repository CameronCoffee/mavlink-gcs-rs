//! A [`Vehicle`] spoken to with MAVLink, running ArduPilot's copter firmware.
//!
//! Everything about MAVLink is private to this module. `command`, `mission`, `movement`, `telemetry`
//! and `session` do no I/O and are told the current time, so tests control both. `link` frames
//! messages over any byte stream, and `vehicle` joins them together.

mod command;
mod link;
mod mission;
mod movement;
mod session;
mod telemetry;
mod vehicle;

use crate::ardupilot::command::make_command_client;
use crate::ardupilot::mission::make_mission_client;
use crate::ardupilot::movement::make_movement_client;
use crate::ardupilot::session::make_session;
use crate::ardupilot::telemetry::make_telemetry;
use crate::ardupilot::vehicle::VehicleImpl;
use crate::vehicle::Vehicle;

/// A vehicle reached by MAVLink.
pub fn make_vehicle() -> Box<dyn Vehicle> {
    Box::new(VehicleImpl::new(
        make_session(make_telemetry()),
        make_command_client(),
        make_mission_client(),
        make_movement_client(),
    ))
}
