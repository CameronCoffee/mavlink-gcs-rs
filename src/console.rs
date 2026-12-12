//! The text side of the program: arguments, typed commands and the status line.

use std::io::{self, BufRead, Write};
use std::num::ParseIntError;
use std::ops::RangeInclusive;
use std::sync::mpsc::{self, Receiver, Sender};
use std::thread;

use crate::command::Command;
use crate::movement::{Direction, Movement};
use crate::telemetry::{VehicleState, copter_mode_name};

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

pub const HELP: &str = "commands:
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
  help";

/// The command for a typed line, or `None` if it isn't one.
pub fn parse(line: &str) -> Option<Command> {
    let mut words = line.split_whitespace();
    let command = match words.next()? {
        "arm" => Command::arm(),
        "disarm" => Command::disarm(),
        "takeoff" => Command::takeoff(words.next()?.parse().ok()?)?,
        "land" => Command::land(),
        "mode" => mode(words.next()?)?,
        "althold" => mode("alt_hold")?,
        name @ ("guided" | "loiter" | "brake" | "stabilize" | "poshold" | "circle" | "auto"
        | "rtl") => mode(name)?,
        "speed" => Command::change_speed(words.next()?.parse().ok()?)?,
        "yaw" => Command::yaw(words.next()?.parse().ok()?)?,
        "pause" => Command::pause(),
        "resume" => Command::resume(),
        "sethome" => Command::set_home(),
        _ => return None,
    };
    // Extra words mean the line wasn't understood, so don't act on part of it.
    words.next().is_none().then_some(command)
}

/// `None` if the line isn't about movement; an error says what is wrong with one that is.
pub fn parse_movement(line: &str) -> Option<Result<Movement, String>> {
    // Commas count as spaces, so a position can be copied from the status line.
    let words: Vec<&str> = line
        .split(|c: char| c.is_whitespace() || c == ',')
        .filter(|word| !word.is_empty())
        .collect();
    let (movement, usage) = match *words.first()? {
        "stop" => ((words.len() == 1).then_some(Movement::Stop), "stop"),
        "goto" => (go_to(&words[1..]), "goto <lat> <lon> [height m]"),
        "move" => (
            velocity(&words[1..]),
            "move <north|south|east|west|up|down> <0.5-10 m/s> [1-30 s]",
        ),
        _ => return None,
    };
    Some(movement.ok_or_else(|| format!("usage: {usage}")))
}

fn go_to(words: &[&str]) -> Option<Movement> {
    let (latitude, longitude, height) = match words {
        [latitude, longitude] => (latitude, longitude, None),
        [latitude, longitude, height] => (latitude, longitude, Some(height)),
        _ => return None,
    };
    let degrees = |text: &str, limit: f64| {
        text.parse::<f64>()
            .ok()
            .filter(|value| value.abs() <= limit)
    };
    Some(Movement::GoTo {
        latitude_deg: degrees(latitude, 90.0)?,
        longitude_deg: degrees(longitude, 180.0)?,
        height_m: match height {
            Some(text) => Some(text.parse().ok()?),
            None => None,
        },
    })
}

fn velocity(words: &[&str]) -> Option<Movement> {
    let (direction, speed, seconds) = match words {
        [direction, speed] => (direction, speed, None),
        [direction, speed, seconds] => (direction, speed, Some(*seconds)),
        _ => return None,
    };
    Some(Movement::Move {
        direction: match *direction {
            "north" => Direction::North,
            "south" => Direction::South,
            "east" => Direction::East,
            "west" => Direction::West,
            "up" => Direction::Up,
            "down" => Direction::Down,
            _ => return None,
        },
        // The movement client checks the ranges.
        metres_per_second: speed.parse().ok()?,
        seconds: match seconds {
            Some(text) => text.parse().ok()?,
            None => 5.0,
        },
    })
}

/// The command to switch to a Copter mode, by name in any case.
fn mode(name: &str) -> Option<Command> {
    (0..=30).find_map(|number| {
        copter_mode_name(number)
            .eq_ignore_ascii_case(name)
            .then(|| Command::set_mode(number))
    })
}

fn number_in(text: &str, range: RangeInclusive<f32>) -> Option<f32> {
    text.parse().ok().filter(|value| range.contains(value))
}

const AUTO: u32 = 3;
const GUIDED: u32 = 4;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MissionRequest {
    Square { side_m: f32, altitude_m: f32 },
    Show,
    Fly,
}

/// `None` if the line isn't about missions; an error says what is wrong with one that is.
pub fn parse_mission(line: &str) -> Option<Result<MissionRequest, String>> {
    let mut words = line.split_whitespace();
    if words.next()? != "mission" {
        return None;
    }
    Some(match words.next() {
        Some("show") => Ok(MissionRequest::Show),
        Some("fly") => Ok(MissionRequest::Fly),
        Some("square") => {
            let side = number(words.next(), 40.0, 5.0..=500.0);
            let altitude = number(words.next(), 15.0, 5.0..=100.0);
            match (side, altitude) {
                (Some(side_m), Some(altitude_m)) => {
                    Ok(MissionRequest::Square { side_m, altitude_m })
                }
                _ => Err("side must be 5-500 m and altitude 5-100 m".to_string()),
            }
        }
        _ => Err("mission square [side m] [alt m] | mission show | mission fly".to_string()),
    })
}

/// The default if nothing was typed; `None` if it isn't a number in range.
fn number(word: Option<&str>, default: f32, range: RangeInclusive<f32>) -> Option<f32> {
    match word {
        Some(text) => number_in(text, range),
        None => Some(default),
    }
}

/// The steps to fly the uploaded mission: GUIDED and arm if needed, then AUTO and start.
pub fn fly_mission(state: &VehicleState) -> Vec<Command> {
    let mut steps = Vec::new();
    if !state.armed {
        if state.custom_mode != GUIDED {
            steps.push(Command::set_mode(GUIDED));
        }
        steps.push(Command::arm());
    }
    steps.push(Command::set_mode(AUTO));
    steps.push(Command::mission_start());
    steps
}

pub fn status_line(state: &VehicleState) -> String {
    let mut line = format!(
        "{} {}",
        copter_mode_name(state.custom_mode),
        if state.armed { "ARMED" } else { "disarmed" }
    );
    if state.custom_mode == AUTO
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
    let fix = if state.gps_fix >= 3 {
        "3D"
    } else {
        "no 3D fix"
    };
    line += &format!(" | GPS {fix}");
    if let Some(satellites) = state.satellites {
        line += &format!(" ({satellites} sats)");
    }
    line
}

/// Reads typed lines on a separate thread, so the main loop never waits for the keyboard.
pub fn spawn_input(reader: impl BufRead + Send + 'static) -> Receiver<String> {
    let (sender, receiver) = mpsc::channel();
    thread::spawn(move || forward_lines(reader, &sender));
    receiver
}

/// Sends each line until the input ends or fails, or nobody is listening.
fn forward_lines(reader: impl BufRead, sender: &Sender<String>) {
    for line in reader.lines() {
        let Ok(line) = line else { break };
        if sender.send(line).is_err() {
            break;
        }
    }
}

/// A `Write` that hands each completed line of text to a function, for showing the station's output
/// somewhere other than a terminal.
pub struct LineWriter<F: FnMut(String)> {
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
    use crate::telemetry::{Attitude, Position};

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
        assert_eq!(parse("arm"), Some(Command::arm()));
        assert_eq!(parse("disarm"), Some(Command::disarm()));
        assert_eq!(parse("guided"), Some(Command::set_mode(4)));
        assert_eq!(parse("  takeoff   12.5 "), Command::takeoff(12.5));
        assert_eq!(parse("land"), Some(Command::land()));
    }

    #[test]
    fn modes_can_be_typed_by_name() {
        for (line, number) in [
            ("stabilize", 0),
            ("althold", 2),
            ("auto", 3),
            ("loiter", 5),
            ("rtl", 6),
            ("circle", 7),
            ("poshold", 16),
            ("brake", 17),
            ("mode Smart_RTL", 21),
        ] {
            let command = parse(line).expect(line);
            assert_eq!(command, Command::set_mode(number), "{line}");
        }
    }

    #[test]
    fn flight_adjustments_are_parsed() {
        assert_eq!(parse("speed 3"), Command::change_speed(3.0));
        assert_eq!(parse("yaw 90"), Command::yaw(90.0));
        assert_eq!(parse("pause"), Some(Command::pause()));
        assert_eq!(parse("resume"), Some(Command::resume()));
        assert_eq!(parse("sethome"), Some(Command::set_home()));
    }

    #[test]
    fn out_of_range_or_extra_words_are_refused() {
        for line in [
            "takeoff 0",
            "takeoff 500",
            "speed 0",
            "speed fast",
            "yaw -1",
            "yaw",
            "mode",
            "mode warp",
            "arm now",
            "land 5",
        ] {
            assert_eq!(parse(line), None, "{line:?}");
        }
    }

    #[test]
    fn movement_lines_are_parsed() {
        let go = |height_m| {
            Some(Ok(Movement::GoTo {
                latitude_deg: -37.5,
                longitude_deg: 144.5,
                height_m,
            }))
        };
        assert_eq!(parse_movement("goto -37.5 144.5"), go(None));
        assert_eq!(parse_movement("goto -37.5 144.5 20"), go(Some(20.0)));
        assert_eq!(parse_movement("goto -37.5, 144.5"), go(None));
        assert_eq!(parse_movement("goto -37.5,144.5,20"), go(Some(20.0)));
        assert_eq!(parse_movement("stop"), Some(Ok(Movement::Stop)));
        let east = |seconds| {
            Some(Ok(Movement::Move {
                direction: Direction::East,
                metres_per_second: 3.0,
                seconds,
            }))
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
        for line in ["", "   ", "fly", "ARM", "takeoff", "takeoff high"] {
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
            custom_mode: 4,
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
            gps_fix: 3,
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
        let square = |side_m, altitude_m| Some(Ok(MissionRequest::Square { side_m, altitude_m }));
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
    fn flying_a_mission_takes_only_the_steps_still_needed() {
        let labels = |armed, custom_mode| {
            let state = VehicleState {
                armed,
                custom_mode,
                ..Default::default()
            };
            fly_mission(&state)
                .into_iter()
                .map(|command| command.label().to_string())
                .collect::<Vec<_>>()
        };
        assert_eq!(
            labels(false, 0),
            ["mode GUIDED", "arm", "mode AUTO", "mission start"]
        );
        assert_eq!(labels(false, GUIDED), ["arm", "mode AUTO", "mission start"]);
        assert_eq!(labels(true, GUIDED), ["mode AUTO", "mission start"]);
    }

    #[test]
    fn the_mission_item_shows_only_in_auto() {
        let mut state = VehicleState {
            custom_mode: AUTO,
            mission_current: Some(2),
            ..Default::default()
        };
        assert!(status_line(&state).starts_with("AUTO disarmed wp 2"));
        state.custom_mode = GUIDED;
        assert!(!status_line(&state).contains("wp"));
    }

    #[test]
    fn typed_lines_arrive_in_order_and_then_the_channel_closes() {
        let input = spawn_input("arm\nland\n".as_bytes());
        assert_eq!(input.recv(), Ok("arm".to_string()));
        assert_eq!(input.recv(), Ok("land".to_string()));
        assert!(input.recv().is_err());
    }

    #[test]
    fn unreadable_input_stops_the_reading() {
        let (sender, receiver) = mpsc::channel();
        forward_lines(&b"arm\n\xff\nland\n"[..], &sender);
        assert_eq!(receiver.try_iter().collect::<Vec<_>>(), ["arm"]);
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
