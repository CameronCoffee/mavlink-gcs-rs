//! Flies a real ArduPilot autopilot, in its simulator. The unit tests stand in for the vehicle, so
//! only this shows that it behaves as they assume.
//!
//! Ignored by default because it needs the simulator running and takes a few minutes. Start a fresh
//! one, then run:
//!
//!   docker compose up -d --build --force-recreate sitl
//!   docker compose run --rm -e SITL_ADDR=sitl:5760 dev cargo test --test sitl -- --ignored
//!
//! `SITL_ADDR` is where the simulator is; the default suits Rust on the host.

use std::sync::mpsc::{self, Receiver, Sender};
use std::time::{Duration, Instant};

use mavlink_gcs::ardupilot::make_vehicle;
use mavlink_gcs::console::parse_line;
use mavlink_gcs::fleet::parse_fleet;
use mavlink_gcs::station::Input;
use mavlink_gcs::station_thread::spawn_station;
use mavlink_gcs::vehicle::{FlightMode, VehicleState};

/// Long enough for a fresh simulator to get a GPS fix and pass its arming checks.
const START_UP: Duration = Duration::from_secs(180);
const STEP: Duration = Duration::from_secs(60);

/// A station, and everything it has said and shown.
struct Station {
    input: Sender<Input>,
    states: Receiver<(VehicleState, bool)>,
    lines: Receiver<String>,
    state: VehicleState,
    link_ok: bool,
    said: Vec<String>,
}

impl Station {
    fn start(address: &str) -> Self {
        let fleet = parse_fleet([format!("sitl={address}")]).expect("an address");
        let (state_sender, states) = mpsc::channel();
        let (line_sender, lines) = mpsc::channel();
        let input = spawn_station(
            &fleet[0],
            make_vehicle,
            move |state, link_ok| {
                let _ = state_sender.send((state.clone(), link_ok));
            },
            move |line| {
                println!("{line}");
                let _ = line_sender.send(line);
            },
        );
        Self {
            input,
            states,
            lines,
            state: VehicleState::default(),
            link_ok: false,
            said: Vec::new(),
        }
    }

    fn type_line(&mut self, line: &str) {
        println!("> {line}");
        self.input.send(parse_line(line)).expect("the station runs");
    }

    fn catch_up(&mut self) {
        while let Ok((state, link_ok)) = self.states.try_recv() {
            self.state = state;
            self.link_ok = link_ok;
        }
        self.said.extend(self.lines.try_iter());
    }

    /// Waits until `done` is true of the station, or fails the test.
    fn wait(&mut self, what: &str, limit: Duration, done: impl Fn(&Station) -> bool) {
        let until = Instant::now() + limit;
        loop {
            self.catch_up();
            if done(self) {
                println!("--- {what}");
                return;
            }
            assert!(
                Instant::now() < until,
                "timed out waiting for {what}: {:?}",
                self.state
            );
            std::thread::sleep(Duration::from_millis(100));
        }
    }

    /// Types a line and waits for the station to say something containing `answer`.
    fn ask(&mut self, line: &str, answer: &str) {
        self.catch_up();
        let heard = self.said.len();
        self.type_line(line);
        self.wait(answer, STEP, |station| {
            station.said[heard..]
                .iter()
                .any(|said| said.contains(answer))
        });
    }

    fn height(&self) -> f32 {
        self.state
            .position
            .map_or(0.0, |position| position.relative_altitude_m)
    }

    fn speed(&self) -> f32 {
        self.state.groundspeed_mps.unwrap_or(0.0)
    }
}

#[test]
#[ignore = "needs the simulator; see the top of this file"]
fn a_flight_against_the_simulator() {
    let address = std::env::var("SITL_ADDR").unwrap_or_else(|_| "127.0.0.1:5760".to_string());
    let mut station = Station::start(&address);

    station.wait("link and a 3D fix", START_UP, |s| {
        s.link_ok && s.state.has_3d_fix && s.state.position.is_some()
    });
    assert!(!station.state.armed, "start with a fresh simulator");
    station.wait("to hear it is on the ground", STEP, |s| {
        s.state.airborne == Some(false)
    });
    station.ask("takeoff 500", "takeoff height must be 1 to 100 m");

    station.ask("guided", "mode GUIDED: accepted");
    // Refused until the autopilot's own checks pass, so keep asking.
    let until = Instant::now() + START_UP;
    while !station.state.armed {
        assert!(Instant::now() < until, "never armed");
        station.ask("arm", "arm: ");
        std::thread::sleep(Duration::from_secs(3));
        station.catch_up();
    }
    station.ask("takeoff 10", "takeoff to 10 m: accepted");
    station.wait("to be 10 m up", STEP, |s| {
        s.state.airborne == Some(true) && s.height() > 9.0
    });

    // Movement, and stopping it.
    station.ask("move north 3 30", "sent move north 3 30");
    station.wait("to be moving", STEP, |s| s.speed() > 2.0);
    station.ask("stop", "sent stop");
    station.wait("to have stopped", STEP, |s| s.speed() < 0.3);
    assert_eq!(station.state.mode, FlightMode::Guided);

    // A mission, checked against what the autopilot says it stored, and stopped part way. Stop
    // must work outside GUIDED, where it takes the autopilot's brake.
    station.ask("mission square 40 15", "all match");
    station.ask("mission fly", "flying the mission");
    station.wait("to be flying the mission", STEP, |s| {
        s.state.mode == FlightMode::Auto && s.state.mission_current >= Some(2) && s.speed() > 2.0
    });
    station.ask("stop", "stopping with BRAKE mode");
    station.wait("to have braked", STEP, |s| {
        s.state.mode == FlightMode::Brake && s.speed() < 0.5
    });

    station.ask("land", "land: accepted");
    station.wait("to have landed and disarmed", STEP, |s| {
        !s.state.armed && s.state.airborne == Some(false)
    });
    station.type_line("quit");
}
