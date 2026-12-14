//! Serves one connection: passes what the operator asks to the vehicle, and shows what it says back.
//! It knows nothing about how the vehicle is spoken to. Everything it uses is passed in, so tests can
//! control all of it.

use std::io::{self, Write};
use std::sync::mpsc::Receiver;
use std::time::{Duration, Instant};

use crate::vehicle::{
    ByteStream, Event, MissionRequest, Request, RequestError, Vehicle, VehicleState,
};

const PUBLISH_PERIOD: Duration = Duration::from_millis(100);
/// A connection with no link for this long is given up, so that a new one can be tried. A dead
/// peer doesn't always close the connection.
const SILENCE_LIMIT: Duration = Duration::from_secs(10);

/// A ground station for one vehicle. It outlives any one connection.
pub struct Station {
    pub vehicle: Box<dyn Vehicle>,
    /// Told the latest vehicle state and whether the link is up, ten times a second while
    /// connected, and once with the link down when a connection ends. How to show it is the front
    /// end's business.
    pub on_state: Option<StateObserver>,
}

pub type StateObserver = Box<dyn FnMut(&VehicleState, bool)>;

/// What a front end sends to the station.
#[derive(Debug, Clone, PartialEq)]
pub enum Input {
    Request(Request),
    /// Text to show as it is, such as help or why something typed wasn't understood.
    Message(String),
    /// Stop serving. The vehicle is not told to do anything.
    Quit,
}

impl Station {
    /// Serves one connection until it fails or goes silent, or the operator asks to quit, which is the
    /// only way it returns `Ok`. Before returning, it cancels anything unfinished and says what was
    /// cancelled.
    pub fn run(
        &mut self,
        stream: Box<dyn ByteStream>,
        input: &Receiver<Input>,
        clock: impl FnMut() -> Instant,
        out: &mut impl Write,
    ) -> io::Result<()> {
        let served = self.serve(stream, input, clock, out);
        let abandoned = self.abandon(out);
        served.and(abandoned) // the reason the connection failed comes first
    }

    fn serve(
        &mut self,
        stream: Box<dyn ByteStream>,
        input: &Receiver<Input>,
        mut clock: impl FnMut() -> Instant,
        out: &mut impl Write,
    ) -> io::Result<()> {
        let vehicle = self.vehicle.as_mut();
        vehicle.connected(stream);
        let mut next_publish = clock();
        let mut linked_at = next_publish;
        let mut events = Vec::new();

        loop {
            let polled = vehicle.poll(&mut clock, &mut events);
            print(&mut events, out)?; // whatever happened before any failure
            polled?;

            let now = clock();
            if vehicle.link_ok(now) {
                linked_at = now;
            } else if now.duration_since(linked_at) >= SILENCE_LIMIT {
                let silent = format!("no vehicle heard for {} s", SILENCE_LIMIT.as_secs());
                return Err(io::Error::new(io::ErrorKind::TimedOut, silent));
            }
            while let Ok(next) = input.try_recv() {
                match next {
                    Input::Request(request) => obey(request, vehicle, now, out)?,
                    Input::Message(text) => writeln!(out, "{text}")?,
                    Input::Quit => {
                        if vehicle.state().armed {
                            let warning = "quitting: the vehicle is armed and carries on without this \
                                           station";
                            writeln!(out, "{warning}")?;
                        }
                        return Ok(());
                    }
                }
            }

            if now >= next_publish {
                next_publish = now + PUBLISH_PERIOD;
                let link_ok = vehicle.link_ok(now);
                if let Some(observer) = self.on_state.as_mut() {
                    observer(vehicle.state(), link_ok);
                }
            }
        }
    }

    /// Cancels anything unfinished after a connection has failed, and says what was cancelled.
    fn abandon(&mut self, out: &mut impl Write) -> io::Result<()> {
        let mut events = Vec::new();
        self.vehicle.disconnected(&mut events);
        // Or a display would go on showing the link as it last was.
        if let Some(observer) = self.on_state.as_mut() {
            observer(self.vehicle.state(), false);
        }
        print(&mut events, out)
    }
}

/// Carries out one request.
fn obey(
    request: Request,
    vehicle: &mut dyn Vehicle,
    now: Instant,
    out: &mut impl Write,
) -> io::Result<()> {
    let mut events = Vec::new();
    let (done, said) = match request {
        Request::Fly(movement) => (
            vehicle.fly(movement, now, &mut events),
            Some(format!("sent {movement}")),
        ),
        Request::Mission(mission) => (
            vehicle.mission(mission, now, &mut events),
            (mission == MissionRequest::Fly).then(|| "flying the mission".to_string()),
        ),
        Request::Command(command) => (
            vehicle.command(command, now, &mut events),
            Some(format!("sending {}", command.label())),
        ),
    };
    match done {
        Ok(()) => said.map_or(Ok(()), |said| writeln!(out, "{said}"))?,
        Err(RequestError::Refused(refusal)) => writeln!(out, "{refusal}")?,
        Err(RequestError::Link(error)) => {
            print(&mut events, out)?; // what happened before it failed
            return Err(error);
        }
    }
    print(&mut events, out)
}

fn print(events: &mut Vec<Event>, out: &mut impl Write) -> io::Result<()> {
    for event in events.drain(..) {
        writeln!(out, "{event}")?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::console::{HELP, parse_line};
    use crate::vehicle::{Command, MissionEvent, Movement, Refusal};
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
    }

    /// Stands in for any vehicle, with no protocol at all. Each poll gives the next batch of events;
    /// when there are none left the connection fails.
    struct FakeVehicle {
        calls: Rc<RefCell<Vec<Call>>>,
        polls: VecDeque<Vec<Event>>,
        refusal: Option<Refusal>,
        state: VehicleState,
    }

    impl FakeVehicle {
        fn answer(&self, call: Call) -> Result<(), RequestError> {
            self.calls.borrow_mut().push(call);
            self.refusal.map_or(Ok(()), |refusal| Err(refusal.into()))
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
        ) -> Result<(), RequestError> {
            self.answer(Call::Command(command))
        }

        fn fly(
            &mut self,
            movement: Movement,
            _: Instant,
            _: &mut Vec<Event>,
        ) -> Result<(), RequestError> {
            self.answer(Call::Fly(movement))
        }

        fn mission(
            &mut self,
            request: MissionRequest,
            _: Instant,
            _: &mut Vec<Event>,
        ) -> Result<(), RequestError> {
            self.answer(Call::Mission(request))
        }

        fn state(&self) -> &VehicleState {
            &self.state
        }

        fn link_ok(&self, _: Instant) -> bool {
            true
        }

        fn disconnected(&mut self, events: &mut Vec<Event>) {
            let why = "cancelled".to_string();
            events.push(Event::Mission(MissionEvent::UploadFailed(why)));
        }
    }

    fn make_fake_vehicle(
        polls: Vec<Vec<Event>>,
        refusal: Option<Refusal>,
    ) -> (Box<dyn Vehicle>, Rc<RefCell<Vec<Call>>>) {
        let calls = Rc::default();
        let vehicle = FakeVehicle {
            calls: Rc::clone(&calls),
            polls: polls.into(),
            refusal,
            state: VehicleState::default(),
        };
        (Box::new(vehicle), calls)
    }

    /// Types the lines at a vehicle that is polled successfully once, and returns what was printed
    /// and asked of it.
    fn typed(lines: &[&str], refusal: Option<Refusal>) -> (String, Vec<Call>) {
        let (vehicle, calls) = make_fake_vehicle(vec![Vec::new()], refusal);
        let mut station = Station {
            vehicle,
            on_state: None,
        };
        let (sender, input) = mpsc::channel();
        for line in lines {
            sender.send(parse_line(line)).expect("receiver is alive");
        }
        let mut printed = Vec::new();
        let stream = Box::new(Cursor::new(Vec::new()));
        let _ = station.run(stream, &input, Instant::now, &mut printed);
        let calls = calls.take();
        (String::from_utf8(printed).expect("text"), calls)
    }

    #[test]
    fn a_command_is_passed_to_the_vehicle() {
        let (printed, calls) = typed(&["arm"], None);

        assert_eq!(calls, [Call::Command(Command::arm())]);
        assert!(printed.contains("sending arm\n"), "{printed}");
    }

    #[test]
    fn movements_and_missions_are_passed_to_the_vehicle() {
        let (printed, calls) = typed(&["stop", "mission fly", "mission show"], None);

        assert_eq!(
            calls,
            [
                Call::Fly(Movement::Stop),
                Call::Mission(MissionRequest::Fly),
                Call::Mission(MissionRequest::Show),
            ]
        );
        assert!(printed.contains("sent stop\n"), "{printed}");
        assert_eq!(printed.matches("flying the mission").count(), 1);
    }

    #[test]
    fn the_vehicles_reason_for_refusing_is_shown() {
        let (printed, _) = typed(&["arm", "stop", "mission show"], Some(Refusal::NoVehicle));

        assert_eq!(printed.matches("no vehicle yet\n").count(), 3, "{printed}");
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
    fn quitting_ends_without_an_error_and_cancels_what_was_unfinished() {
        let (vehicle, calls) = make_fake_vehicle(vec![Vec::new()], None);
        let mut station = Station {
            vehicle,
            on_state: None,
        };
        let (sender, input) = mpsc::channel();
        sender.send(Input::Quit).expect("receiver is alive");
        sender.send(parse_line("arm")).expect("receiver is alive");
        let mut printed = Vec::new();
        let stream = Box::new(Cursor::new(Vec::new()));

        let ended = station.run(stream, &input, Instant::now, &mut printed);

        assert!(ended.is_ok());
        assert!(calls.borrow().is_empty(), "nothing typed after is acted on");
        assert_eq!(printed, b"mission upload: cancelled\n");
    }

    #[test]
    fn the_observer_hears_that_the_link_has_gone() {
        let (vehicle, _) = make_fake_vehicle(vec![Vec::new()], None);
        let seen = Rc::new(RefCell::new(Vec::new()));
        let sink = Rc::clone(&seen);
        let mut station = Station {
            vehicle,
            on_state: Some(Box::new(move |_, link_ok| sink.borrow_mut().push(link_ok))),
        };
        let (_sender, input) = mpsc::channel();
        let stream = Box::new(Cursor::new(Vec::new()));

        let _ = station.run(stream, &input, Instant::now, &mut Vec::new());

        // The fake vehicle always says its link is up, so the last word is the station's.
        assert_eq!(*seen.borrow(), [true, false]);
    }

    #[test]
    fn events_are_shown_including_those_just_before_a_failure() {
        let (vehicle, _) = make_fake_vehicle(vec![vec![Event::ItemReached(4)]], None);
        let mut station = Station {
            vehicle,
            on_state: None,
        };
        let (_sender, input) = mpsc::channel();
        let mut printed = Vec::new();
        let stream = Box::new(Cursor::new(Vec::new()));

        let error = station
            .run(stream, &input, Instant::now, &mut printed)
            .expect_err("run only ends with an error");

        assert_eq!(error.kind(), io::ErrorKind::UnexpectedEof);
        let printed = String::from_utf8(printed).expect("text");
        assert!(printed.starts_with("reached mission item 4\n"), "{printed}");
        let last = "LINK LOST\nmission upload: cancelled\n";
        assert!(printed.ends_with(last), "{printed}");
    }
}
