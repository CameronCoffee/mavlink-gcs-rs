//! What an operator wants from a vehicle, with nothing about how it is spoken to.
//!
//! The station, the console and the window use only what is here. An implementation of [`Vehicle`]
//! turns it into a protocol; [`crate::ardupilot`] does so with MAVLink.

use std::fmt;
use std::io::{self, Read, Write};
use std::ops::RangeInclusive;
use std::time::Instant;

/// A connection to a vehicle: any stream of bytes. Reads should have a short timeout, which sets how
/// often timers and typed input are looked at.
pub trait ByteStream: Read + Write {}

impl<T: Read + Write> ByteStream for T {}

/// A vehicle, and the connection to it. What it is told and what it knows outlive any one connection.
///
/// A method that sends returns an error if the connection has failed. A request the vehicle can't
/// take is not an error: it comes back as the reason, to show the operator.
pub trait Vehicle {
    /// Starts using a new connection.
    fn connected(&mut self, stream: Box<dyn ByteStream>);

    /// Call continuously: reads what has arrived, resends and times out. Things worth telling the
    /// operator are added to `events`, including any that happened before an error. The clock is
    /// read after waiting for input, so that the time is current.
    fn poll(
        &mut self,
        clock: &mut dyn FnMut() -> Instant,
        events: &mut Vec<Event>,
    ) -> io::Result<()>;

    fn command(
        &mut self,
        command: Command,
        now: Instant,
        events: &mut Vec<Event>,
    ) -> io::Result<Result<(), String>>;

    /// Starts a movement, replacing any under way.
    fn fly(&mut self, movement: Movement, now: Instant) -> io::Result<Result<(), String>>;

    fn mission(
        &mut self,
        request: MissionRequest,
        now: Instant,
        events: &mut Vec<Event>,
    ) -> io::Result<Result<(), String>>;

    /// Ends any movement under way, because something else is taking over.
    fn halt(&mut self);

    fn state(&self) -> &VehicleState;

    /// True while the vehicle is being heard from.
    fn link_ok(&self, now: Instant) -> bool;

    /// The connection has gone. Cancels anything unfinished: it must not happen late, on a later
    /// connection.
    fn disconnected(&mut self, events: &mut Vec<Event>);
}

/// Something that happened, to tell the operator.
#[derive(Debug, Clone, PartialEq)]
pub enum Event {
    LinkUp,
    LinkLost,
    /// The mission item with this number was reached.
    ItemReached(u16),
    CommandFinished {
        command: Command,
        outcome: Outcome,
    },
    /// Progress or the result of a mission request, as text.
    Mission(String),
    /// A warning or worse from the vehicle itself, such as why it refused to arm.
    Warning(String),
}

impl fmt::Display for Event {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Event::LinkUp => write!(formatter, "LINK OK"),
            Event::LinkLost => write!(formatter, "LINK LOST"),
            Event::ItemReached(item) => write!(formatter, "reached mission item {item}"),
            Event::CommandFinished { command, outcome } => {
                write!(formatter, "{}: {outcome}", command.label())
            }
            Event::Mission(text) => write!(formatter, "{text}"),
            Event::Warning(text) => write!(formatter, "vehicle: {text}"),
        }
    }
}

/// How a command ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    Accepted,
    TemporarilyRejected,
    Denied,
    Unsupported,
    Failed,
    Cancelled,
    TimedOut,
}

impl fmt::Display for Outcome {
    /// "accepted", "temporarily rejected", "denied" and so on. A timeout means "not confirmed",
    /// not "not done", so its text must say the command "may still have been executed".
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        let text = match self {
            Outcome::Accepted => "accepted",
            Outcome::TemporarilyRejected => "temporarily rejected",
            Outcome::Denied => "denied",
            Outcome::Unsupported => "unsupported",
            Outcome::Failed => "failed",
            Outcome::Cancelled => "cancelled",
            Outcome::TimedOut => "not confirmed; it may still have been executed",
        };
        write!(formatter, "{text}")
    }
}

/// The range each numeric command accepts.
pub const TAKEOFF_ALTITUDE_M: RangeInclusive<f32> = 1.0..=100.0;
pub const SPEED_MPS: RangeInclusive<f32> = 0.5..=20.0;
pub const HEADING_DEG: RangeInclusive<f32> = 0.0..=360.0;

/// A command for the vehicle. It can only be made by one of the functions here, so its label always
/// says what will be done and its values are always in range.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Command(CommandKind);

/// What a command asks for. Only implementations of [`Vehicle`] in this crate look inside.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum CommandKind {
    Arm,
    Disarm,
    Takeoff { altitude_m: f32 },
    Land,
    SetMode(FlightMode),
    ChangeSpeed { metres_per_second: f32 },
    Yaw { heading_deg: f32 },
    Pause,
    Resume,
    SetHome,
    MissionStart,
}

impl Command {
    pub(crate) fn kind(&self) -> CommandKind {
        self.0
    }

    /// What to call the command in a log, such as "takeoff to 10 m".
    pub fn label(&self) -> String {
        match self.0 {
            CommandKind::Arm => "arm".to_string(),
            CommandKind::Disarm => "disarm".to_string(),
            CommandKind::Takeoff { altitude_m } => format!("takeoff to {altitude_m} m"),
            CommandKind::Land => "land".to_string(),
            CommandKind::SetMode(mode) => format!("mode {mode}"),
            CommandKind::ChangeSpeed { metres_per_second } => {
                format!("speed {metres_per_second} m/s")
            }
            CommandKind::Yaw { heading_deg } => format!("yaw to {heading_deg} deg"),
            CommandKind::Pause => "pause".to_string(),
            CommandKind::Resume => "resume".to_string(),
            CommandKind::SetHome => "set home".to_string(),
            CommandKind::MissionStart => "mission start".to_string(),
        }
    }

    pub fn arm() -> Self {
        Command(CommandKind::Arm)
    }

    pub fn disarm() -> Self {
        Command(CommandKind::Disarm)
    }

    /// `None` outside [`TAKEOFF_ALTITUDE_M`].
    pub fn takeoff(altitude_m: f32) -> Option<Self> {
        TAKEOFF_ALTITUDE_M
            .contains(&altitude_m)
            .then_some(Command(CommandKind::Takeoff { altitude_m }))
    }

    pub fn land() -> Self {
        Command(CommandKind::Land)
    }

    pub fn set_mode(mode: FlightMode) -> Self {
        Command(CommandKind::SetMode(mode))
    }

    /// Ground speed. `None` outside [`SPEED_MPS`].
    pub fn change_speed(metres_per_second: f32) -> Option<Self> {
        SPEED_MPS
            .contains(&metres_per_second)
            .then_some(Command(CommandKind::ChangeSpeed { metres_per_second }))
    }

    /// Turn to a compass heading. `None` outside [`HEADING_DEG`].
    pub fn yaw(heading_deg: f32) -> Option<Self> {
        HEADING_DEG
            .contains(&heading_deg)
            .then_some(Command(CommandKind::Yaw { heading_deg }))
    }

    pub fn pause() -> Self {
        Command(CommandKind::Pause)
    }

    pub fn resume() -> Self {
        Command(CommandKind::Resume)
    }

    /// Home becomes where the vehicle is now.
    pub fn set_home() -> Self {
        Command(CommandKind::SetHome)
    }

    pub fn mission_start() -> Self {
        Command(CommandKind::MissionStart)
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum FlightMode {
    #[default]
    Stabilize,
    Acro,
    AltHold,
    Auto,
    Guided,
    Loiter,
    Rtl,
    Circle,
    Land,
    Drift,
    Sport,
    Flip,
    Autotune,
    PosHold,
    Brake,
    Throw,
    SmartRtl,
    /// A mode this program has no name for, by the vehicle's own number.
    Unknown(u32),
}

impl FlightMode {
    const NAMED: [FlightMode; 17] = [
        FlightMode::Stabilize,
        FlightMode::Acro,
        FlightMode::AltHold,
        FlightMode::Auto,
        FlightMode::Guided,
        FlightMode::Loiter,
        FlightMode::Rtl,
        FlightMode::Circle,
        FlightMode::Land,
        FlightMode::Drift,
        FlightMode::Sport,
        FlightMode::Flip,
        FlightMode::Autotune,
        FlightMode::PosHold,
        FlightMode::Brake,
        FlightMode::Throw,
        FlightMode::SmartRtl,
    ];

    /// The mode shown by this name, in any case.
    pub fn from_name(name: &str) -> Option<Self> {
        let unnamed = || {
            let upper = name.to_ascii_uppercase();
            let number = upper.strip_prefix("MODE(")?.strip_suffix(')')?;
            number.parse().ok().map(FlightMode::Unknown)
        };
        Self::NAMED
            .into_iter()
            .find(|mode| mode.to_string().eq_ignore_ascii_case(name))
            .or_else(unnamed)
    }
}

impl fmt::Display for FlightMode {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        let name = match self {
            FlightMode::Stabilize => "STABILIZE",
            FlightMode::Acro => "ACRO",
            FlightMode::AltHold => "ALT_HOLD",
            FlightMode::Auto => "AUTO",
            FlightMode::Guided => "GUIDED",
            FlightMode::Loiter => "LOITER",
            FlightMode::Rtl => "RTL",
            FlightMode::Circle => "CIRCLE",
            FlightMode::Land => "LAND",
            FlightMode::Drift => "DRIFT",
            FlightMode::Sport => "SPORT",
            FlightMode::Flip => "FLIP",
            FlightMode::Autotune => "AUTOTUNE",
            FlightMode::PosHold => "POSHOLD",
            FlightMode::Brake => "BRAKE",
            FlightMode::Throw => "THROW",
            FlightMode::SmartRtl => "SMART_RTL",
            FlightMode::Unknown(number) => return write!(formatter, "MODE({number})"),
        };
        write!(formatter, "{name}")
    }
}

/// The speeds and durations a move accepts.
pub const MOVE_SPEED_MPS: RangeInclusive<f32> = 0.5..=10.0;
pub const MOVE_SECONDS: RangeInclusive<f32> = 1.0..=30.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    North,
    South,
    East,
    West,
    Up,
    Down,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Movement {
    /// Fly to a point. Without a height, keep the present one.
    GoTo {
        latitude_deg: f64,
        longitude_deg: f64,
        height_m: Option<f32>,
    },
    Move {
        direction: Direction,
        metres_per_second: f32,
        seconds: f32,
    },
    Stop,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MissionRequest {
    /// Upload a square around the vehicle.
    Square {
        side_m: f32,
        altitude_m: f32,
    },
    Show,
    Fly,
}

/// Something the operator wants done.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Request {
    Command(Command),
    Fly(Movement),
    Mission(MissionRequest),
}

impl MissionRequest {
    /// The square that is flown if no size is given.
    pub const DEFAULT_SQUARE_SIDE_M: f32 = 40.0;
    pub const DEFAULT_SQUARE_ALTITUDE_M: f32 = 15.0;
}

impl fmt::Display for Direction {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        let name = match self {
            Direction::North => "north",
            Direction::South => "south",
            Direction::East => "east",
            Direction::West => "west",
            Direction::Up => "up",
            Direction::Down => "down",
        };
        write!(formatter, "{name}")
    }
}

/// Written the way it would be typed, so the operator can read back what was sent.
impl fmt::Display for Movement {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Movement::GoTo {
                latitude_deg,
                longitude_deg,
                height_m,
            } => {
                write!(formatter, "goto {latitude_deg} {longitude_deg}")?;
                match height_m {
                    Some(height) => write!(formatter, " {height}"),
                    None => Ok(()),
                }
            }
            Movement::Move {
                direction,
                metres_per_second,
                seconds,
            } => write!(formatter, "move {direction} {metres_per_second} {seconds}"),
            Movement::Stop => write!(formatter, "stop"),
        }
    }
}

/// Latest known state, in display units. `None` means "not received, or unknown to the vehicle".
#[derive(Debug, Default, Clone, PartialEq)]
pub struct VehicleState {
    pub armed: bool,
    pub mode: FlightMode,
    pub position: Option<Position>,
    pub attitude: Option<Attitude>,
    pub groundspeed_mps: Option<f32>,
    pub climb_mps: Option<f32>,
    pub heading_deg: Option<i16>,
    pub battery_volts: Option<f32>,
    pub battery_percent: Option<u8>,
    pub has_3d_fix: bool,
    pub satellites: Option<u8>,
    /// The mission item being flown to, and the last one reached.
    pub mission_current: Option<u16>,
    pub mission_reached: Option<u16>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Position {
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub relative_altitude_m: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Attitude {
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn values_out_of_range_make_no_command() {
        for bad in [-500.0, 0.9, 100.1, f32::NAN, f32::INFINITY] {
            assert_eq!(Command::takeoff(bad), None, "takeoff {bad}");
        }
        for bad in [0.4, 20.1, f32::NAN] {
            assert_eq!(Command::change_speed(bad), None, "speed {bad}");
        }
        for bad in [-1.0, 360.1, f32::NAN] {
            assert_eq!(Command::yaw(bad), None, "yaw {bad}");
        }
        assert!(Command::takeoff(*TAKEOFF_ALTITUDE_M.start()).is_some());
        assert!(Command::change_speed(*SPEED_MPS.end()).is_some());
        assert!(Command::yaw(*HEADING_DEG.end()).is_some());
    }

    #[test]
    fn each_mode_is_found_by_the_name_it_shows() {
        for mode in FlightMode::NAMED {
            assert_eq!(FlightMode::from_name(&mode.to_string()), Some(mode));
        }
        assert_eq!(FlightMode::Unknown(8).to_string(), "MODE(8)");
        assert_eq!(
            FlightMode::from_name("mode(8)"),
            Some(FlightMode::Unknown(8))
        );
        assert_eq!(FlightMode::from_name("warp"), None);
    }

    #[test]
    fn events_read_as_text() {
        let finished = Event::CommandFinished {
            command: Command::arm(),
            outcome: Outcome::Accepted,
        };
        assert_eq!(finished.to_string(), "arm: accepted");
        assert_eq!(Event::LinkUp.to_string(), "LINK OK");
        assert_eq!(Event::LinkLost.to_string(), "LINK LOST");
        assert_eq!(Event::ItemReached(2).to_string(), "reached mission item 2");
        assert_eq!(Event::Mission("done".to_string()).to_string(), "done");
    }
}
