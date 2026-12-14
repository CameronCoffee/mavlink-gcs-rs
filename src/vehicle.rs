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
/// Why a request was not carried out. Nothing was sent.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Refusal {
    NoVehicle,
    /// Movement is only possible in GUIDED mode, armed.
    NotGuidedAndArmed,
    NoPosition,
    NotAirborne,
    TooFar {
        away_m: f64,
        limit_m: f64,
    },
    BadHeight {
        to_m: f32,
        min_m: f32,
        max_m: f32,
    },
    TransferInProgress,
    NoGpsFix,
    UnverifiedMission,
}

impl fmt::Display for Refusal {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Refusal::NoVehicle => write!(formatter, "no vehicle yet"),
            Refusal::NotGuidedAndArmed => {
                write!(formatter, "movement needs GUIDED mode, armed and airborne")
            }
            Refusal::NoPosition => write!(formatter, "no position from the vehicle yet"),
            Refusal::NotAirborne => write!(formatter, "take off first"),
            Refusal::TooFar { away_m, limit_m } => write!(
                formatter,
                "that is {away_m:.0} m away; the limit is {limit_m} m"
            ),
            Refusal::BadHeight { to_m, min_m, max_m } => write!(
                formatter,
                "height would be {to_m:.1} m; it must be {min_m}-{max_m} m"
            ),
            Refusal::TransferInProgress => {
                write!(formatter, "a mission transfer is already in progress")
            }
            Refusal::NoGpsFix => write!(
                formatter,
                "no 3D GPS fix: can't place a mission around the vehicle"
            ),
            Refusal::UnverifiedMission => write!(
                formatter,
                "not flying: the last upload wasn't verified. Upload again, or check what is there \
                 with mission show"
            ),
        }
    }
}

/// What stopped a request.
#[derive(Debug)]
pub enum RequestError {
    /// It shouldn't be done; the connection is fine.
    Refused(Refusal),
    /// The connection failed, perhaps after some of it was sent.
    Link(io::Error),
}

impl From<Refusal> for RequestError {
    fn from(refusal: Refusal) -> Self {
        RequestError::Refused(refusal)
    }
}

impl From<io::Error> for RequestError {
    fn from(error: io::Error) -> Self {
        RequestError::Link(error)
    }
}

/// How a mission transfer is going.
#[derive(Debug, Clone, PartialEq)]
pub enum MissionEvent {
    /// The vehicle accepted this many items.
    Uploaded(usize),
    /// What was read back matched what was sent; this many items.
    Verified(usize),
    /// What was read back differed: how.
    Mismatch(String),
    /// The mission on the vehicle, one line for each item.
    Downloaded(Vec<String>),
    /// Why.
    UploadFailed(String),
    /// Why.
    DownloadFailed(String),
}

impl fmt::Display for MissionEvent {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            MissionEvent::Uploaded(count) => {
                write!(formatter, "mission upload: {count} items accepted")
            }
            MissionEvent::Verified(count) => write!(
                formatter,
                "mission verify: read back {count} items, all match"
            ),
            MissionEvent::Mismatch(what) => write!(formatter, "mission verify: MISMATCH - {what}"),
            MissionEvent::Downloaded(items) => {
                write!(formatter, "mission download: {} items", items.len())?;
                for (index, item) in items.iter().enumerate() {
                    write!(formatter, "\n  {index}: {item}")?;
                }
                Ok(())
            }
            MissionEvent::UploadFailed(why) => write!(formatter, "mission upload: {why}"),
            MissionEvent::DownloadFailed(why) => write!(formatter, "mission download: {why}"),
        }
    }
}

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
    ) -> Result<(), RequestError>;

    /// Starts a movement, replacing any under way. A command or mission request that takes control
    /// of the vehicle ends a movement too, and says so with [`Event::MoveCancelled`]. [`Movement::Stop`] is always carried out, by
    /// whatever means the vehicle needs, and drops any commands still waiting.
    fn fly(
        &mut self,
        movement: Movement,
        now: Instant,
        events: &mut Vec<Event>,
    ) -> Result<(), RequestError>;

    fn mission(
        &mut self,
        request: MissionRequest,
        now: Instant,
        events: &mut Vec<Event>,
    ) -> Result<(), RequestError>;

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
    /// A stop that needs the vehicle's brake, not just an end to the movement.
    Braking,
    /// A movement ended before its time.
    MoveCancelled,
    /// Something on the link that this program won't control, and why.
    Ignored(String),
    /// The mission item with this number was reached.
    ItemReached(u16),
    CommandFinished {
        command: Command,
        outcome: Outcome,
    },
    Mission(MissionEvent),
    /// A warning or worse from the vehicle itself, such as why it refused to arm.
    Warning(String),
}

impl fmt::Display for Event {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Event::LinkUp => write!(formatter, "LINK OK"),
            Event::LinkLost => write!(formatter, "LINK LOST"),
            Event::Braking => write!(formatter, "stopping with BRAKE mode"),
            Event::MoveCancelled => write!(formatter, "move cancelled"),
            Event::Ignored(why) => write!(formatter, "{why}"),
            Event::ItemReached(item) => write!(formatter, "reached mission item {item}"),
            Event::CommandFinished { command, outcome } => {
                write!(formatter, "{}: {outcome}", command.label())
            }
            Event::Mission(event) => write!(formatter, "{event}"),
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
    /// Never sent.
    Cancelled,
    /// Sent, but no longer waited for.
    Abandoned,
    TimedOut,
}

impl fmt::Display for Outcome {
    /// "accepted", "temporarily rejected", "denied" and so on. A timeout means "not confirmed",
    /// not "not done", so the text says the command may still have been executed.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        let text = match self {
            Outcome::Accepted => "accepted",
            Outcome::TemporarilyRejected => "temporarily rejected",
            Outcome::Denied => "denied",
            Outcome::Unsupported => "unsupported",
            Outcome::Failed => "failed",
            Outcome::Cancelled => "cancelled",
            Outcome::Abandoned => "abandoned after it was sent; it may still have been executed",
            Outcome::TimedOut => "not confirmed; it may still have been executed",
        };
        write!(formatter, "{text}")
    }
}

/// The range each numeric command accepts.
pub const TAKEOFF_ALTITUDE_M: RangeInclusive<f32> = 1.0..=100.0;
pub const SPEED_MPS: RangeInclusive<f32> = 0.5..=20.0;
pub const HEADING_DEG: RangeInclusive<f32> = 0.0..=360.0;

/// A number outside what is accepted, and what would have been.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OutOfRange {
    what: &'static str,
    min: f64,
    max: f64,
    unit: &'static str,
}

impl fmt::Display for OutOfRange {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        let OutOfRange {
            what,
            min,
            max,
            unit,
        } = self;
        write!(formatter, "{what} must be {min} to {max} {unit}")
    }
}

/// The value, if it is in the range. Something that isn't a number never is.
fn within(
    what: &'static str,
    value: f32,
    range: &RangeInclusive<f32>,
    unit: &'static str,
) -> Result<f32, OutOfRange> {
    range.contains(&value).then_some(value).ok_or(OutOfRange {
        what,
        min: f64::from(*range.start()),
        max: f64::from(*range.end()),
        unit,
    })
}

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

    /// True for a command that makes the vehicle safer. It doesn't wait its turn: whatever else is
    /// waiting is dropped, and it is sent at once.
    pub(crate) fn is_urgent(&self) -> bool {
        matches!(
            self.0,
            CommandKind::Land
                | CommandKind::Disarm
                | CommandKind::SetMode(
                    FlightMode::Land | FlightMode::Rtl | FlightMode::SmartRtl | FlightMode::Brake
                )
        )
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

    /// Refused outside [`TAKEOFF_ALTITUDE_M`].
    pub fn takeoff(altitude_m: f32) -> Result<Self, OutOfRange> {
        let altitude_m = within("takeoff height", altitude_m, &TAKEOFF_ALTITUDE_M, "m")?;
        Ok(Command(CommandKind::Takeoff { altitude_m }))
    }

    pub fn land() -> Self {
        Command(CommandKind::Land)
    }

    pub fn set_mode(mode: FlightMode) -> Self {
        Command(CommandKind::SetMode(mode))
    }

    /// Ground speed. Refused outside [`SPEED_MPS`].
    pub fn change_speed(metres_per_second: f32) -> Result<Self, OutOfRange> {
        let metres_per_second = within("speed", metres_per_second, &SPEED_MPS, "m/s")?;
        Ok(Command(CommandKind::ChangeSpeed { metres_per_second }))
    }

    /// Turn to a compass heading. Refused outside [`HEADING_DEG`].
    pub fn yaw(heading_deg: f32) -> Result<Self, OutOfRange> {
        let heading_deg = within("heading", heading_deg, &HEADING_DEG, "deg")?;
        Ok(Command(CommandKind::Yaw { heading_deg }))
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
    pub(crate) const NAMED: [FlightMode; 17] = [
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

/// Somewhere to fly to, with numbers that make sense. Whether it can be flown to depends on where
/// the vehicle is, which is for the [`Vehicle`] to judge.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Destination {
    pub(crate) latitude_deg: f64,
    pub(crate) longitude_deg: f64,
    pub(crate) height_m: Option<f32>,
}

/// Flying one way for a while, within [`MOVE_SPEED_MPS`] and [`MOVE_SECONDS`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Velocity {
    pub(crate) direction: Direction,
    pub(crate) metres_per_second: f32,
    pub(crate) seconds: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Movement {
    GoTo(Destination),
    Move(Velocity),
    Stop,
}

impl Movement {
    /// Fly to a point. Without a height, keep the present one.
    pub fn go_to(
        latitude_deg: f64,
        longitude_deg: f64,
        height_m: Option<f32>,
    ) -> Result<Self, OutOfRange> {
        let degrees = |what, value: f64, limit: f64| {
            (value.abs() <= limit).then_some(value).ok_or(OutOfRange {
                what,
                min: -limit,
                max: limit,
                unit: "deg",
            })
        };
        // How high it may be depends on how high the vehicle is now, so only check it is a number.
        if let Some(height) = height_m {
            within("height", height, &(f32::MIN..=f32::MAX), "m")?;
        }
        Ok(Movement::GoTo(Destination {
            latitude_deg: degrees("latitude", latitude_deg, 90.0)?,
            longitude_deg: degrees("longitude", longitude_deg, 180.0)?,
            height_m,
        }))
    }

    pub fn velocity(
        direction: Direction,
        metres_per_second: f32,
        seconds: f32,
    ) -> Result<Self, OutOfRange> {
        Ok(Movement::Move(Velocity {
            direction,
            metres_per_second: within("speed", metres_per_second, &MOVE_SPEED_MPS, "m/s")?,
            seconds: within("time", seconds, &MOVE_SECONDS, "s")?,
        }))
    }
}

/// The sizes of square mission that are accepted.
pub const SQUARE_SIDE_M: RangeInclusive<f32> = 5.0..=500.0;
pub const SQUARE_ALTITUDE_M: RangeInclusive<f32> = 5.0..=100.0;

/// A square mission's size, within [`SQUARE_SIDE_M`] and [`SQUARE_ALTITUDE_M`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Square {
    pub(crate) side_m: f32,
    pub(crate) altitude_m: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MissionRequest {
    /// Upload a square around the vehicle.
    Square(Square),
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

/// Written the way it would be typed.
impl fmt::Display for MissionRequest {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            MissionRequest::Square(Square { side_m, altitude_m }) => {
                write!(formatter, "mission square {side_m} {altitude_m}")
            }
            MissionRequest::Show => write!(formatter, "mission show"),
            MissionRequest::Fly => write!(formatter, "mission fly"),
        }
    }
}

impl fmt::Display for Request {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Request::Command(command) => write!(formatter, "{}", command.label()),
            Request::Fly(movement) => movement.fmt(formatter),
            Request::Mission(mission) => mission.fmt(formatter),
        }
    }
}

impl MissionRequest {
    /// The square that is flown if no size is given.
    pub const DEFAULT_SQUARE_SIDE_M: f32 = 40.0;
    pub const DEFAULT_SQUARE_ALTITUDE_M: f32 = 15.0;

    /// Refused outside [`SQUARE_SIDE_M`] and [`SQUARE_ALTITUDE_M`].
    pub fn square(side_m: f32, altitude_m: f32) -> Result<Self, OutOfRange> {
        Ok(MissionRequest::Square(Square {
            side_m: within("square side", side_m, &SQUARE_SIDE_M, "m")?,
            altitude_m: within("square altitude", altitude_m, &SQUARE_ALTITUDE_M, "m")?,
        }))
    }

    pub fn default_square() -> Self {
        MissionRequest::Square(Square {
            side_m: Self::DEFAULT_SQUARE_SIDE_M,
            altitude_m: Self::DEFAULT_SQUARE_ALTITUDE_M,
        })
    }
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
            Movement::GoTo(Destination {
                latitude_deg,
                longitude_deg,
                height_m,
            }) => {
                write!(formatter, "goto {latitude_deg} {longitude_deg}")?;
                match height_m {
                    Some(height) => write!(formatter, " {height}"),
                    None => Ok(()),
                }
            }
            Movement::Move(Velocity {
                direction,
                metres_per_second,
                seconds,
            }) => write!(formatter, "move {direction} {metres_per_second} {seconds}"),
            Movement::Stop => write!(formatter, "stop"),
        }
    }
}

/// At or below this much charge, front ends draw attention to the battery.
pub const LOW_BATTERY_PERCENT: u8 = 25;

/// Latest known state, in display units. `None` means "not received, or unknown to the vehicle".
#[derive(Debug, Default, Clone, PartialEq)]
pub struct VehicleState {
    pub armed: bool,
    /// Off the ground, as the vehicle judges it.
    pub airborne: Option<bool>,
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

impl VehicleState {
    /// False if the vehicle doesn't say how much charge it has.
    pub fn low_battery(&self) -> bool {
        self.battery_percent
            .is_some_and(|percent| percent <= LOW_BATTERY_PERCENT)
    }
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
    fn values_out_of_range_make_nothing() {
        for bad in [-500.0, 0.9, 100.1, f32::NAN, f32::INFINITY] {
            assert!(Command::takeoff(bad).is_err(), "takeoff {bad}");
        }
        for bad in [0.4, 20.1, f32::NAN] {
            assert!(Command::change_speed(bad).is_err(), "speed {bad}");
        }
        for bad in [-1.0, 360.1, f32::NAN] {
            assert!(Command::yaw(bad).is_err(), "yaw {bad}");
        }
        for (speed, seconds) in [
            (0.4, 5.0),
            (10.1, 5.0),
            (-3.0, 5.0),
            (f32::NAN, 5.0),
            (3.0, 0.5),
            (3.0, 31.0),
            (3.0, f32::NAN),
            (3.0, f32::INFINITY),
        ] {
            let movement = Movement::velocity(Direction::North, speed, seconds);
            assert!(movement.is_err(), "{speed} m/s for {seconds} s");
        }
        for (latitude, longitude, height) in [
            (91.0, 0.0, None),
            (0.0, 181.0, None),
            (f64::NAN, 0.0, None),
            (0.0, f64::NAN, None),
            (0.0, 0.0, Some(f32::NAN)),
        ] {
            assert!(Movement::go_to(latitude, longitude, height).is_err());
        }
        for (side, altitude) in [(4.0, 15.0), (501.0, 15.0), (40.0, 4.0), (40.0, 101.0)] {
            assert!(MissionRequest::square(side, altitude).is_err());
        }

        assert!(Command::takeoff(*TAKEOFF_ALTITUDE_M.start()).is_ok());
        assert!(Command::change_speed(*SPEED_MPS.end()).is_ok());
        assert!(Command::yaw(*HEADING_DEG.end()).is_ok());
        let (side, altitude) = (*SQUARE_SIDE_M.end(), *SQUARE_ALTITUDE_M.end());
        assert!(MissionRequest::square(side, altitude).is_ok());
    }

    #[test]
    fn a_refused_number_is_told_what_is_accepted() {
        let refused = Command::takeoff(500.0).expect_err("too high");
        assert_eq!(refused.to_string(), "takeoff height must be 1 to 100 m");
        let refused = Movement::go_to(91.0, 0.0, None).expect_err("no such place");
        assert_eq!(refused.to_string(), "latitude must be -90 to 90 deg");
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
        let done = Event::Mission(MissionEvent::Verified(6));
        assert_eq!(
            done.to_string(),
            "mission verify: read back 6 items, all match"
        );
    }
}
