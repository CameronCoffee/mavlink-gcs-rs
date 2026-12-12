//! Serves one connection: passes what the user types to the vehicle, and shows what it says back.
//! It knows nothing about how the vehicle is spoken to. Everything it uses is passed in, so tests can
//! control all of it.

use std::io::{self, Write};
use std::sync::mpsc::Receiver;
use std::time::{Duration, Instant};

use crate::console::{HELP, parse, parse_mission, parse_movement, status_line};
use crate::vehicle::{ByteStream, Event, MissionRequest, Vehicle, VehicleState};

const STATUS_PERIOD: Duration = Duration::from_secs(1);
const PUBLISH_PERIOD: Duration = Duration::from_millis(100);

/// The parts the station drives. They outlive any one connection.
pub struct Parts {
    pub vehicle: Box<dyn Vehicle>,
    /// Told the latest vehicle state and whether the link is up, ten times a second, for a display
    /// that wants more than the text status line.
    pub on_state: Option<StateObserver>,
}

pub type StateObserver = Box<dyn FnMut(&VehicleState, bool)>;

/// Serves one connection until it fails, so it only ever returns an error. Before returning, it
/// cancels anything unfinished and says what was cancelled.
pub fn run(
    stream: Box<dyn ByteStream>,
    parts: &mut Parts,
    input: &Receiver<String>,
    clock: impl FnMut() -> Instant,
    out: &mut impl Write,
) -> io::Result<()> {
    let served = serve(stream, parts, input, clock, out);
    let abandoned = abandon(parts, out);
    served.and(abandoned) // the reason the connection failed comes first
}

fn serve(
    stream: Box<dyn ByteStream>,
    parts: &mut Parts,
    input: &Receiver<String>,
    mut clock: impl FnMut() -> Instant,
    out: &mut impl Write,
) -> io::Result<()> {
    let vehicle = parts.vehicle.as_mut();
    vehicle.connected(stream);
    let mut next_status = clock();
    let mut next_publish = next_status;
    let mut events = Vec::new();

    loop {
        let polled = vehicle.poll(&mut clock, &mut events);
        print(&mut events, out)?; // whatever happened before any failure
        polled?;

        let now = clock();
        while let Ok(line) = input.try_recv() {
            obey(&line, vehicle, now, out)?;
        }

        if now >= next_publish {
            next_publish = now + PUBLISH_PERIOD;
            let link_ok = vehicle.link_ok(now);
            if let Some(observer) = parts.on_state.as_mut() {
                observer(vehicle.state(), link_ok);
            }
        }

        if now >= next_status {
            next_status = now + STATUS_PERIOD;
            if vehicle.link_ok(now) {
                writeln!(out, "{}", status_line(vehicle.state()))?;
            }
        }
    }
}

/// Carries out one typed line.
fn obey(
    line: &str,
    vehicle: &mut dyn Vehicle,
    now: Instant,
    out: &mut impl Write,
) -> io::Result<()> {
    let mut events = Vec::new();
    if line.trim() == "help" {
        writeln!(out, "{HELP}")?;
    } else if let Some(movement) = parse_movement(line) {
        let started = match movement {
            Ok(movement) => vehicle.fly(movement, now)?,
            Err(usage) => Err(usage),
        };
        match started {
            Ok(()) => writeln!(out, "sent {line}")?,
            Err(refusal) => writeln!(out, "{refusal}")?,
        }
    } else if let Some(request) = parse_mission(line) {
        vehicle.halt(); // anything else typed takes over
        let started = match request {
            Ok(request) => vehicle
                .mission(request, now, &mut events)?
                .map(|()| request),
            Err(usage) => Err(usage),
        };
        match started {
            Ok(MissionRequest::Fly) => writeln!(out, "flying the mission")?,
            Ok(_) => {}
            Err(refusal) => writeln!(out, "{refusal}")?,
        }
    } else if let Some(command) = parse(line) {
        vehicle.halt();
        match vehicle.command(command, now, &mut events)? {
            Ok(()) => writeln!(out, "sending {}", command.label())?,
            Err(refusal) => writeln!(out, "{refusal}")?,
        }
    } else {
        writeln!(out, "unknown command: {line} (type help)")?;
    }
    print(&mut events, out)
}

fn print(events: &mut Vec<Event>, out: &mut impl Write) -> io::Result<()> {
    for event in events.drain(..) {
        writeln!(out, "{event}")?;
    }
    Ok(())
}

/// Cancels anything unfinished after a connection has failed, and says what was cancelled.
fn abandon(parts: &mut Parts, out: &mut impl Write) -> io::Result<()> {
    let mut events = Vec::new();
    parts.vehicle.disconnected(&mut events);
    print(&mut events, out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vehicle::{Command, Movement};
    use std::cell::RefCell;
    use std::collections::VecDeque;
    use std::io::Cursor;
    use std::rc::Rc;
    use std::sync::mpsc;

    /// What the station asked of the vehicle.
    #[derive(Debug, PartialEq)]
    enum Call {
        Command(Command),
        Fly(Movement),
        Mission(MissionRequest),
        Halt,
    }

    /// Stands in for any vehicle, with no protocol at all. Each poll gives the next batch of events;
    /// when there are none left the connection fails.
    struct FakeVehicle {
        calls: Rc<RefCell<Vec<Call>>>,
        polls: VecDeque<Vec<Event>>,
        refusal: Option<String>,
        state: VehicleState,
    }

    impl FakeVehicle {
        fn answer(&self, call: Call) -> io::Result<Result<(), String>> {
            self.calls.borrow_mut().push(call);
            Ok(self.refusal.clone().map_or(Ok(()), Err))
        }
    }

    impl Vehicle for FakeVehicle {
        fn connected(&mut self, _: Box<dyn ByteStream>) {}

        fn poll(
            &mut self,
            _: &mut dyn FnMut() -> Instant,
            events: &mut Vec<Event>,
        ) -> io::Result<()> {
            match self.polls.pop_front() {
                Some(next) => {
                    events.extend(next);
                    Ok(())
                }
                None => {
                    events.push(Event::LinkLost);
                    Err(io::ErrorKind::UnexpectedEof.into())
                }
            }
        }

        fn command(
            &mut self,
            command: Command,
            _: Instant,
            _: &mut Vec<Event>,
        ) -> io::Result<Result<(), String>> {
            self.answer(Call::Command(command))
        }

        fn fly(&mut self, movement: Movement, _: Instant) -> io::Result<Result<(), String>> {
            self.answer(Call::Fly(movement))
        }

        fn mission(
            &mut self,
            request: MissionRequest,
            _: Instant,
            _: &mut Vec<Event>,
        ) -> io::Result<Result<(), String>> {
            self.answer(Call::Mission(request))
        }

        fn halt(&mut self) {
            self.calls.borrow_mut().push(Call::Halt);
        }

        fn state(&self) -> &VehicleState {
            &self.state
        }

        fn link_ok(&self, _: Instant) -> bool {
            true
        }

        fn disconnected(&mut self, events: &mut Vec<Event>) {
            events.push(Event::Mission("cancelled".to_string()));
        }
    }

    fn make_fake_vehicle(
        polls: Vec<Vec<Event>>,
        refusal: Option<&str>,
    ) -> (Box<dyn Vehicle>, Rc<RefCell<Vec<Call>>>) {
        let calls = Rc::default();
        let vehicle = FakeVehicle {
            calls: Rc::clone(&calls),
            polls: polls.into(),
            refusal: refusal.map(str::to_string),
            state: VehicleState::default(),
        };
        (Box::new(vehicle), calls)
    }

    /// Types the lines at a vehicle that is polled successfully once, and returns what was printed
    /// and asked of it.
    fn typed(lines: &[&str], refusal: Option<&str>) -> (String, Vec<Call>) {
        let (vehicle, calls) = make_fake_vehicle(vec![Vec::new()], refusal);
        let mut parts = Parts {
            vehicle,
            on_state: None,
        };
        let (sender, input) = mpsc::channel();
        for line in lines {
            sender.send(line.to_string()).expect("receiver is alive");
        }
        let mut printed = Vec::new();
        let stream = Box::new(Cursor::new(Vec::new()));
        let _ = run(stream, &mut parts, &input, Instant::now, &mut printed);
        let calls = calls.take();
        (String::from_utf8(printed).expect("text"), calls)
    }

    #[test]
    fn a_command_takes_over_and_is_passed_to_the_vehicle() {
        let (printed, calls) = typed(&["arm"], None);

        assert_eq!(calls, [Call::Halt, Call::Command(Command::arm())]);
        assert!(printed.contains("sending arm\n"), "{printed}");
    }

    #[test]
    fn movements_and_missions_are_passed_to_the_vehicle() {
        let (printed, calls) = typed(&["stop", "mission fly", "mission show"], None);

        assert_eq!(
            calls,
            [
                Call::Fly(Movement::Stop),
                Call::Halt,
                Call::Mission(MissionRequest::Fly),
                Call::Halt,
                Call::Mission(MissionRequest::Show),
            ]
        );
        assert!(printed.contains("sent stop\n"), "{printed}");
        assert_eq!(printed.matches("flying the mission").count(), 1);
    }

    #[test]
    fn the_vehicles_reason_for_refusing_is_shown() {
        let (printed, _) = typed(&["arm", "stop", "mission show"], Some("not today"));

        assert_eq!(printed.matches("not today\n").count(), 3, "{printed}");
        assert!(!printed.contains("sending"));
    }

    #[test]
    fn lines_that_are_not_understood_never_reach_the_vehicle() {
        let (printed, calls) = typed(&["dance", "move sideways 3", "help"], None);

        assert!(calls.is_empty());
        assert!(printed.contains("unknown command: dance"));
        assert!(printed.contains("usage: move"));
        assert!(printed.contains(HELP));
    }

    #[test]
    fn events_are_shown_including_those_just_before_a_failure() {
        let (vehicle, _) = make_fake_vehicle(vec![vec![Event::ItemReached(4)]], None);
        let mut parts = Parts {
            vehicle,
            on_state: None,
        };
        let (_sender, input) = mpsc::channel();
        let mut printed = Vec::new();
        let stream = Box::new(Cursor::new(Vec::new()));

        let error = run(stream, &mut parts, &input, Instant::now, &mut printed)
            .expect_err("run only ends with an error");

        assert_eq!(error.kind(), io::ErrorKind::UnexpectedEof);
        let printed = String::from_utf8(printed).expect("text");
        assert!(printed.starts_with("reached mission item 4\n"), "{printed}");
        assert!(printed.ends_with("LINK LOST\ncancelled\n"), "{printed}");
    }
}
