//! The text side of the program: arguments, typed commands and the status line.

use std::io::BufRead;
use std::num::ParseIntError;
use std::sync::mpsc::{self, Receiver, Sender};
use std::thread;

use crate::command::Command;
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

/// The command for a typed line, or `None` if it isn't one.
pub fn parse(line: &str) -> Option<Command> {
    let mut words = line.split_whitespace();
    match words.next()? {
        "arm" => Some(Command::arm()),
        "disarm" => Some(Command::disarm()),
        "guided" => Some(Command::set_mode(4, "GUIDED")), // 4 is GUIDED on Copter
        "takeoff" => {
            let height: f32 = words.next()?.parse().ok()?;
            Some(Command::takeoff(height))
        }
        "land" => Some(Command::land()),
        _ => None,
    }
}

pub fn status_line(state: &VehicleState) -> String {
    let mut line = format!(
        "{} {}",
        copter_mode_name(state.custom_mode),
        if state.armed { "ARMED" } else { "disarmed" }
    );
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
        assert_eq!(parse("guided"), Some(Command::set_mode(4, "GUIDED")));
        assert_eq!(parse("  takeoff   12.5 "), Some(Command::takeoff(12.5)));
        assert_eq!(parse("land"), Some(Command::land()));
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
        };
        assert_eq!(
            status_line(&state),
            "GUIDED ARMED | -37.500000, 144.250000 alt 10.0 m | hdg 90 spd 3.0 climb 0.5 \
             | roll 1.0 pitch -2.0 yaw 90.0 | 12.6 V 80% | GPS 3D (10 sats)"
        );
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
}
