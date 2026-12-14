//! The text side of the program: arguments, typed commands and the status line.

use std::io::{self, BufRead, Write};
use std::num::ParseIntError;
use std::sync::mpsc::{self, Receiver, Sender};
use std::thread;
use std::time::{Duration, Instant};

use crate::station::Input;
use crate::vehicle::{
    Command, Direction, FlightMode, MissionRequest, Movement, OutOfRange, Request, VehicleState,
};

/// `[host] [port]`, without the program name. Defaults to `sitl 5760`.
pub fn parse_args(args: impl IntoIterator<Item = String>) -> Result<(String, u16), ParseIntError> {
    let mut args = args.into_iter();
    let host = args.next().unwrap_or_else(|| "sitl".to_string());
    let port = match args.next() {
        Some(text) => text.parse()?,
        None => 5760,
    };
    Ok((host, port))
}

pub(crate) const HELP: &str = "commands:
  arm | disarm
  takeoff <1-100 m> | land | rtl
  guided | loiter | brake | stabilize | althold | poshold | circle | auto
  mode <name>            any mode shown in the status line, e.g. mode smart_rtl
  speed <0.5-20 m/s> | yaw <0-360 deg>
  pause | resume         in GUIDED or AUTO
  sethome                home becomes the current position
  mission square [side m] [alt m] | mission show | mission fly
  goto <lat> <lon> [height m]                 within 500 m, in GUIDED
  move <north|south|east|west|up|down> <0.5-10 m/s> [1-30 s]    default 5 s, in GUIDED
  stop
  help | quit";

/// What a typed line asks for, or what to tell the operator about it.
pub fn parse_line(line: &str) -> Input {
    match line.trim() {
        "help" => return Input::Message(HELP.to_string()),
        "quit" | "exit" => return Input::Quit,
        _ => {}
    }
    let parsed = if let Some(movement) = parse_movement(line) {
        movement.map(Request::Fly)
    } else if let Some(mission) = parse_mission(line) {
        mission.map(Request::Mission)
    } else if let Some(command) = parse(line) {
        command.map(Request::Command)
    } else {
        Err(format!("unknown command: {line} (type help)"))
    };
    match parsed {
        Ok(request) => Input::Request(request),
        Err(message) => Input::Message(message),
    }
}

/// `None` if the line isn't a command; an error says what is wrong with one that is.
fn parse(line: &str) -> Option<Result<Command, String>> {
    let mut words = line.split_whitespace();
    let command = match words.next()? {
        "arm" => Command::arm(),
        "disarm" => Command::disarm(),
        "takeoff" => return Some(with_number(words, "takeoff <1-100 m>", Command::takeoff)),
        "land" => Command::land(),
        "mode" => mode(words.next()?)?,
        "althold" => mode("alt_hold")?,
        name @ ("guided" | "loiter" | "brake" | "stabilize" | "poshold" | "circle" | "auto"
        | "rtl") => mode(name)?,
        "speed" => {
            let usage = "speed <0.5-20 m/s>";
            return Some(with_number(words, usage, Command::change_speed));
        }
        "yaw" => return Some(with_number(words, "yaw <0-360 deg>", Command::yaw)),
        "pause" => Command::pause(),
        "resume" => Command::resume(),
        "sethome" => Command::set_home(),
        _ => return None,
    };
    // Extra words mean the line wasn't understood, so don't act on part of it.
    words.next().is_none().then_some(Ok(command))
}

/// A command that takes exactly one number.
fn with_number<'a>(
    mut words: impl Iterator<Item = &'a str>,
    usage: &str,
    make: fn(f32) -> Result<Command, OutOfRange>,
) -> Result<Command, String> {
    let value = words.next().and_then(|word| word.parse().ok());
    match (value, words.next()) {
        (Some(value), None) => make(value).map_err(|refused| refused.to_string()),
        _ => Err(format!("usage: {usage}")),
    }
}

/// `None` if the line isn't about movement; an error says what is wrong with one that is.
fn parse_movement(line: &str) -> Option<Result<Movement, String>> {
    // Commas count as spaces, so a position can be copied from the status line.
    let words: Vec<&str> = line
        .split(|c: char| c.is_whitespace() || c == ',')
        .filter(|word| !word.is_empty())
        .collect();
    let (movement, usage) = match *words.first()? {
        "stop" => ((words.len() == 1).then_some(Ok(Movement::Stop)), "stop"),
        "goto" => (go_to(&words[1..]), "goto <lat> <lon> [height m]"),
        "move" => (
            velocity(&words[1..]),
            "move <north|south|east|west|up|down> <0.5-10 m/s> [1-30 s]",
        ),
        _ => return None,
    };
    Some(match movement {
        Some(made) => made.map_err(|refused| refused.to_string()),
        None => Err(format!("usage: {usage}")),
    })
}

/// A go-to from its parts as text, or `None` if one isn't a number.
pub(crate) fn go_to_point(
    latitude: &str,
    longitude: &str,
    height: Option<&str>,
) -> Option<Result<Movement, OutOfRange>> {
    let degrees = |text: &str| text.trim().parse::<f64>().ok();
    let height = match height {
        Some(text) => Some(text.trim().parse().ok()?),
        None => None,
    };
    Some(Movement::go_to(
        degrees(latitude)?,
        degrees(longitude)?,
        height,
    ))
}

fn go_to(words: &[&str]) -> Option<Result<Movement, OutOfRange>> {
    match words {
        [latitude, longitude] => go_to_point(latitude, longitude, None),
        [latitude, longitude, height] => go_to_point(latitude, longitude, Some(height)),
        _ => None,
    }
}

fn velocity(words: &[&str]) -> Option<Result<Movement, OutOfRange>> {
    let (direction, speed, seconds) = match words {
        [direction, speed] => (direction, speed, None),
        [direction, speed, seconds] => (direction, speed, Some(*seconds)),
        _ => return None,
    };
    let direction = match *direction {
        "north" => Direction::North,
        "south" => Direction::South,
        "east" => Direction::East,
        "west" => Direction::West,
        "up" => Direction::Up,
        "down" => Direction::Down,
        _ => return None,
    };
    let seconds = match seconds {
        Some(text) => text.parse().ok()?,
        None => 5.0,
    };
    Some(Movement::velocity(direction, speed.parse().ok()?, seconds))
}

/// The command to switch to a flight mode, by name in any case.
fn mode(name: &str) -> Option<Command> {
    FlightMode::from_name(name).map(Command::set_mode)
}

/// `None` if the line isn't about missions; an error says what is wrong with one that is.
fn parse_mission(line: &str) -> Option<Result<MissionRequest, String>> {
    let mut words = line.split_whitespace();
    if words.next()? != "mission" {
        return None;
    }
    Some(match words.next() {
        Some("show") => Ok(MissionRequest::Show),
        Some("fly") => Ok(MissionRequest::Fly),
        Some("square") => {
            let side = number(words.next(), MissionRequest::DEFAULT_SQUARE_SIDE_M);
            let altitude = number(words.next(), MissionRequest::DEFAULT_SQUARE_ALTITUDE_M);
            match (side, altitude) {
                (Some(side_m), Some(altitude_m)) => MissionRequest::square(side_m, altitude_m)
                    .map_err(|refused| refused.to_string()),
                _ => Err("usage: mission square [side m] [alt m]".to_string()),
            }
        }
        _ => Err("mission square [side m] [alt m] | mission show | mission fly".to_string()),
    })
}

/// The default if nothing was typed; `None` if what was typed isn't a number.
fn number(word: Option<&str>, default: f32) -> Option<f32> {
    word.map_or(Some(default), |text| text.parse().ok())
}

fn status_line(state: &VehicleState) -> String {
    let mut line = format!(
        "{} {}",
        state.mode,
        if state.armed { "ARMED" } else { "disarmed" }
    );
    if state.mode == FlightMode::Auto
        && let Some(item) = state.mission_current
    {
        line += &format!(" wp {item}");
    }
    if let Some(position) = state.position {
        line += &format!(
            " | {:.6}, {:.6} alt {:.1} m",
            position.latitude_deg, position.longitude_deg, position.relative_altitude_m
        );
    }
    if let (Some(heading), Some(speed), Some(climb)) =
        (state.heading_deg, state.groundspeed_mps, state.climb_mps)
    {
        line += &format!(" | hdg {heading} spd {speed:.1} climb {climb:.1}");
    }
    if let Some(attitude) = state.attitude {
        line += &format!(
            " | roll {:.1} pitch {:.1} yaw {:.1}",
            attitude.roll_deg, attitude.pitch_deg, attitude.yaw_deg
        );
    }
    if let Some(volts) = state.battery_volts {
        line += &format!(" | {volts:.1} V");
    }
    if let Some(percent) = state.battery_percent {
        line += &format!(" {percent}%");
    }
    if state.low_battery() {
        line += " LOW BATTERY";
    }
    let fix = if state.has_3d_fix { "3D" } else { "no 3D fix" };
    line += &format!(" | GPS {fix}");
    if let Some(satellites) = state.satellites {
        line += &format!(" ({satellites} sats)");
    }
    line
}

/// How often the console repeats the status line when nothing important has changed.
const STATUS_REPEAT: Duration = Duration::from_secs(10);

/// What makes a new status line worth printing straight away.
type Notable = (FlightMode, bool, Option<bool>, bool, Option<u16>, bool);

/// Decides when the console prints the status line. Often enough to keep the operator informed,
/// and no more, because every line breaks into what is being typed.
#[derive(Default)]
pub struct StatusPrinter {
    printed: Option<(Instant, Notable)>,
}

impl StatusPrinter {
    /// The line to print, if one is due. Nothing is due while there is no link.
    pub fn line(&mut self, state: &VehicleState, link_ok: bool, now: Instant) -> Option<String> {
        if !link_ok {
            self.printed = None; // so that one is printed as soon as the link returns
            return None;
        }
        let notable = (
            state.mode,
            state.armed,
            state.airborne,
            state.has_3d_fix,
            state.mission_current,
            state.low_battery(),
        );
        let due = self
            .printed
            .is_none_or(|(at, shown)| shown != notable || now.duration_since(at) >= STATUS_REPEAT);
        due.then(|| {
            self.printed = Some((now, notable));
            status_line(state)
        })
    }
}

const INPUT_CLOSED: &str = "keyboard input closed";

/// Reads typed lines on a separate thread, so the main loop never waits for the keyboard.
pub fn spawn_input(reader: impl BufRead + Send + 'static) -> Receiver<Input> {
    let (sender, receiver) = mpsc::channel();
    thread::spawn(move || forward_lines(reader, &sender));
    receiver
}

/// Sends what each line asks until the input ends or fails, or nobody is listening. A line that
/// isn't text is reported and skipped, so that one bad line doesn't stop the keyboard working.
/// When the reading stops, it says so, as nothing typed after that would reach the station.
fn forward_lines(reader: impl BufRead, sender: &Sender<Input>) {
    for line in reader.lines() {
        let input = match line {
            Ok(line) => parse_line(&line),
            Err(error) if error.kind() == io::ErrorKind::InvalidData => {
                Input::Message(format!("unreadable line ignored: {error}"))
            }
            // Anything else would probably just happen again.
            Err(_) => break,
        };
        if sender.send(input).is_err() {
            return;
        }
    }
    // Ignored because it only fails if nobody is left to tell.
    let _ = sender.send(Input::Message(INPUT_CLOSED.to_string()));
}

/// A `Write` that hands each completed line of text to a function, for showing the station's output
/// somewhere other than a terminal.
pub(crate) struct LineWriter<F: FnMut(String)> {
    pending: Vec<u8>,
    deliver: F,
}

impl<F: FnMut(String)> LineWriter<F> {
    pub fn new(deliver: F) -> Self {
        Self {
            pending: Vec::new(),
            deliver,
        }
    }
}

impl<F: FnMut(String)> Write for LineWriter<F> {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.pending.extend_from_slice(bytes);
        while let Some(end) = self.pending.iter().position(|&byte| byte == b'\n') {
            let line: Vec<u8> = self.pending.drain(..=end).collect();
            let text = String::from_utf8_lossy(&line[..end]);
            (self.deliver)(text.trim_end_matches('\r').to_string());
        }
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vehicle::{Attitude, Position};

    fn args(words: &[&str]) -> Result<(String, u16), ParseIntError> {
        parse_args(words.iter().map(|word| word.to_string()))
    }

    #[test]
    fn arguments_default_to_the_simulator() {
        assert_eq!(args(&[]), Ok(("sitl".to_string(), 5760)));
        assert_eq!(args(&["drone"]), Ok(("drone".to_string(), 5760)));
        assert_eq!(args(&["drone", "14550"]), Ok(("drone".to_string(), 14550)));
    }

    #[test]
    fn a_bad_port_is_an_error() {
        assert!(args(&["drone", "abc"]).is_err());
        assert!(args(&["drone", "70000"]).is_err());
    }

    #[test]
    fn each_typed_word_makes_its_command() {
        assert_eq!(parse("arm"), Some(Ok(Command::arm())));
        assert_eq!(parse("disarm"), Some(Ok(Command::disarm())));
        let guided = Command::set_mode(FlightMode::Guided);
        assert_eq!(parse("guided"), Some(Ok(guided)));
        let takeoff = Command::takeoff(12.5).expect("in range");
        assert_eq!(parse("  takeoff   12.5 "), Some(Ok(takeoff)));
        assert_eq!(parse("land"), Some(Ok(Command::land())));
    }

    #[test]
    fn modes_can_be_typed_by_name() {
        for (line, mode) in [
            ("stabilize", FlightMode::Stabilize),
            ("althold", FlightMode::AltHold),
            ("auto", FlightMode::Auto),
            ("loiter", FlightMode::Loiter),
            ("rtl", FlightMode::Rtl),
            ("circle", FlightMode::Circle),
            ("poshold", FlightMode::PosHold),
            ("brake", FlightMode::Brake),
            ("mode Smart_RTL", FlightMode::SmartRtl),
        ] {
            let command = parse(line).expect(line).expect(line);
            assert_eq!(command, Command::set_mode(mode), "{line}");
        }
    }

    #[test]
    fn flight_adjustments_are_parsed() {
        let speed = Command::change_speed(3.0).expect("in range");
        assert_eq!(parse("speed 3"), Some(Ok(speed)));
        let yaw = Command::yaw(90.0).expect("in range");
        assert_eq!(parse("yaw 90"), Some(Ok(yaw)));
        assert_eq!(parse("pause"), Some(Ok(Command::pause())));
        assert_eq!(parse("resume"), Some(Ok(Command::resume())));
        assert_eq!(parse("sethome"), Some(Ok(Command::set_home())));
    }

    #[test]
    fn a_line_with_extra_words_or_an_unknown_mode_is_not_acted_on() {
        for line in ["mode", "mode warp", "arm now", "land 5"] {
            assert_eq!(parse(line), None, "{line:?}");
        }
    }

    #[test]
    fn a_number_out_of_range_is_told_the_range() {
        for (line, told) in [
            ("takeoff 0", "takeoff height must be 1 to 100 m"),
            ("takeoff 500", "takeoff height must be 1 to 100 m"),
            ("speed 50", "speed must be 0.5 to 20 m/s"),
            ("yaw -1", "heading must be 0 to 360 deg"),
            ("move north 50", "speed must be 0.5 to 10 m/s"),
            ("move north 3 60", "time must be 1 to 30 s"),
            ("goto 91 0", "latitude must be -90 to 90 deg"),
            ("mission square 1", "square side must be 5 to 500 m"),
            ("takeoff", "usage: takeoff <1-100 m>"),
            ("takeoff high", "usage: takeoff <1-100 m>"),
            ("speed 3 now", "usage: speed <0.5-20 m/s>"),
            ("yaw", "usage: yaw <0-360 deg>"),
        ] {
            assert_eq!(parse_line(line), Input::Message(told.to_string()), "{line}");
        }
    }

    #[test]
    fn movement_lines_are_parsed() {
        let go = |height_m| {
            let movement = Movement::go_to(-37.5, 144.5, height_m).expect("in range");
            Some(Ok(movement))
        };
        assert_eq!(parse_movement("goto -37.5 144.5"), go(None));
        assert_eq!(parse_movement("goto -37.5 144.5 20"), go(Some(20.0)));
        assert_eq!(parse_movement("goto -37.5, 144.5"), go(None));
        assert_eq!(parse_movement("goto -37.5,144.5,20"), go(Some(20.0)));
        assert_eq!(parse_movement("stop"), Some(Ok(Movement::Stop)));
        let east = |seconds| {
            let movement = Movement::velocity(Direction::East, 3.0, seconds);
            Some(Ok(movement.expect("in range")))
        };
        assert_eq!(parse_movement("move east 3"), east(5.0));
        assert_eq!(parse_movement("move east 3 10"), east(10.0));
        for direction in ["north", "south", "west", "up", "down"] {
            let line = format!("move {direction} 1");
            assert!(matches!(parse_movement(&line), Some(Ok(_))), "{line}");
        }
        assert_eq!(parse_movement("arm"), None);
        assert_eq!(parse_movement(""), None);
    }

    #[test]
    fn bad_movement_lines_say_how_to_type_them() {
        for line in [
            "stop now",
            "goto",
            "goto 91 0",
            "goto 0 181",
            "goto 0 0 high",
            "move",
            "move left 3",
        ] {
            assert!(matches!(parse_movement(line), Some(Err(_))), "{line}");
        }
    }

    #[test]
    fn anything_else_is_not_a_command() {
        for line in ["", "   ", "fly", "ARM"] {
            assert_eq!(parse(line), None, "{line:?}");
        }
    }

    #[test]
    fn an_empty_state_shows_only_what_is_always_known() {
        assert_eq!(
            status_line(&VehicleState::default()),
            "STABILIZE disarmed | GPS no 3D fix"
        );
    }

    #[test]
    fn a_full_state_shows_every_field() {
        let state = VehicleState {
            armed: true,
            airborne: Some(true),
            mode: FlightMode::Guided,
            position: Some(Position {
                latitude_deg: -37.5,
                longitude_deg: 144.25,
                relative_altitude_m: 10.0,
            }),
            attitude: Some(Attitude {
                roll_deg: 1.0,
                pitch_deg: -2.0,
                yaw_deg: 90.0,
            }),
            groundspeed_mps: Some(3.0),
            climb_mps: Some(0.5),
            heading_deg: Some(90),
            battery_volts: Some(12.6),
            battery_percent: Some(80),
            has_3d_fix: true,
            satellites: Some(10),
            mission_current: Some(2),
            mission_reached: Some(1),
        };
        assert_eq!(
            status_line(&state),
            "GUIDED ARMED | -37.500000, 144.250000 alt 10.0 m | hdg 90 spd 3.0 climb 0.5 \
             | roll 1.0 pitch -2.0 yaw 90.0 | 12.6 V 80% | GPS 3D (10 sats)"
        );
    }

    #[test]
    fn mission_lines_are_parsed_with_defaults() {
        let square = |side_m, altitude_m| {
            let request = MissionRequest::square(side_m, altitude_m);
            Some(Ok(request.expect("in range")))
        };
        assert_eq!(parse_mission("mission square"), square(40.0, 15.0));
        assert_eq!(parse_mission("mission square 60"), square(60.0, 15.0));
        assert_eq!(parse_mission("mission square 60 20"), square(60.0, 20.0));
        assert_eq!(
            parse_mission("mission show"),
            Some(Ok(MissionRequest::Show))
        );
        assert_eq!(parse_mission("mission fly"), Some(Ok(MissionRequest::Fly)));
        assert_eq!(parse_mission("arm"), None);
        assert_eq!(parse_mission(""), None);
    }

    #[test]
    fn bad_mission_lines_say_why() {
        for line in [
            "mission",
            "mission dance",
            "mission square 1",
            "mission square 40 500",
            "mission square wide",
        ] {
            assert!(matches!(parse_mission(line), Some(Err(_))), "{line}");
        }
    }

    #[test]
    fn the_mission_item_shows_only_in_auto() {
        let mut state = VehicleState {
            mode: FlightMode::Auto,
            mission_current: Some(2),
            ..Default::default()
        };
        assert!(status_line(&state).starts_with("AUTO disarmed wp 2"));
        state.mode = FlightMode::Guided;
        assert!(!status_line(&state).contains("wp"));
    }

    #[test]
    fn the_status_line_is_printed_on_a_change_and_otherwise_now_and_then() {
        let mut printer = StatusPrinter::default();
        let mut state = VehicleState::default();
        let start = Instant::now();
        assert!(printer.line(&state, true, start).is_some());
        state.climb_mps = Some(1.0); // moves all the time, so not worth a line
        assert_eq!(printer.line(&state, true, start), None);
        assert!(printer.line(&state, true, start + STATUS_REPEAT).is_some());

        state.armed = true;
        assert!(printer.line(&state, true, start + STATUS_REPEAT).is_some());

        assert_eq!(printer.line(&state, false, start + STATUS_REPEAT), None);
        assert!(printer.line(&state, true, start + STATUS_REPEAT).is_some());
    }

    #[test]
    fn a_battery_running_low_is_said_at_once() {
        let mut printer = StatusPrinter::default();
        let mut state = VehicleState {
            battery_percent: Some(26),
            ..Default::default()
        };
        let start = Instant::now();
        let line = printer.line(&state, true, start).expect("first");
        assert!(!line.contains("LOW"), "{line}");

        state.battery_percent = Some(25);

        let line = printer.line(&state, true, start).expect("changed");
        assert!(line.contains("25% LOW BATTERY"), "{line}");
    }

    #[test]
    fn quit_can_be_typed() {
        assert_eq!(parse_line("quit"), Input::Quit);
        assert_eq!(parse_line(" exit "), Input::Quit);
    }

    #[test]
    fn a_line_becomes_a_request_or_a_message() {
        let arm = Input::Request(Request::Command(Command::arm()));
        assert_eq!(parse_line("arm"), arm);
        let stop = Input::Request(Request::Fly(Movement::Stop));
        assert_eq!(parse_line("stop"), stop);
        let fly = Input::Request(Request::Mission(MissionRequest::Fly));
        assert_eq!(parse_line("mission fly"), fly);
        assert_eq!(parse_line(" help "), Input::Message(HELP.to_string()));
        let unknown = Input::Message("unknown command: dance (type help)".to_string());
        assert_eq!(parse_line("dance"), unknown);
        assert!(matches!(parse_line("move"), Input::Message(usage) if usage.starts_with("usage")));
    }

    #[test]
    fn a_movement_is_written_the_way_it_is_typed() {
        for line in [
            "goto -37.5 144.5",
            "goto -37.5 144.5 20",
            "move east 2.5 10",
            "stop",
        ] {
            let movement = parse_movement(line).expect(line).expect(line);
            assert_eq!(movement.to_string(), line);
        }
    }

    #[test]
    fn typed_lines_arrive_in_order_and_then_the_channel_closes() {
        let input = spawn_input("arm\nland\n".as_bytes());
        assert_eq!(input.recv(), Ok(parse_line("arm")));
        assert_eq!(input.recv(), Ok(parse_line("land")));
        assert_eq!(input.recv(), Ok(Input::Message(INPUT_CLOSED.to_string())));
        assert!(input.recv().is_err());
    }

    #[test]
    fn a_line_that_is_not_text_is_reported_and_skipped() {
        let (sender, receiver) = mpsc::channel();
        forward_lines(&b"arm\n\xff\nland\n"[..], &sender);
        let received: Vec<_> = receiver.try_iter().collect();
        assert_eq!(received.len(), 4);
        assert_eq!(received[0], parse_line("arm"));
        assert!(
            matches!(&received[1], Input::Message(text) if text.starts_with("unreadable line"))
        );
        assert_eq!(received[2], parse_line("land"));
        assert_eq!(received[3], Input::Message(INPUT_CLOSED.to_string()));
    }

    #[test]
    fn a_failing_reader_stops_the_reading_and_says_so() {
        /// Fails every read, as a broken keyboard would.
        struct FakeReader;

        impl io::Read for FakeReader {
            fn read(&mut self, _: &mut [u8]) -> io::Result<usize> {
                Err(io::ErrorKind::BrokenPipe.into())
            }
        }

        let (sender, receiver) = mpsc::channel();
        forward_lines(io::BufReader::new(FakeReader), &sender);
        let received: Vec<_> = receiver.try_iter().collect();
        assert_eq!(received, [Input::Message(INPUT_CLOSED.to_string())]);
    }

    #[test]
    fn reading_stops_when_nobody_is_listening() {
        let (sender, receiver) = mpsc::channel();
        drop(receiver);
        let mut remaining = "arm\nland\n".as_bytes();
        forward_lines(&mut remaining, &sender);
        assert_eq!(remaining, b"land\n");
    }

    #[test]
    fn the_line_writer_delivers_whole_lines_only() {
        let mut lines = Vec::new();
        {
            let mut writer = LineWriter::new(|line| lines.push(line));
            write!(writer, "first\r\nsec").expect("write");
            assert!(writer.pending.starts_with(b"sec"));
            writeln!(writer, "ond").expect("write");
            writeln!(writer).expect("write");
        }
        assert_eq!(lines, ["first", "second", ""]);
    }
}
