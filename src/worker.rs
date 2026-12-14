//! Runs one vehicle's station on a thread of its own, for a front end that mustn't block.

use std::sync::mpsc::{self, Receiver, Sender};
use std::thread;
use std::time::{Duration, Instant, SystemTime};

use crate::connect::serve_forever;
use crate::console::LineWriter;
use crate::fleet::VehicleAddress;
use crate::flight_log::{FlightLog, stamped, write_record};
use crate::station::{Input, Station};
use crate::vehicle::{Vehicle, VehicleState};

/// The station reports ten times a second, so this much silence means it can't be relied on.
const STALE_AFTER: Duration = Duration::from_secs(1);

/// What a station last reported about its vehicle.
#[derive(Debug, Default, Clone)]
pub struct Snapshot {
    pub state: VehicleState,
    pub link_ok: bool,
    /// When the station reported it; `None` before it has reported anything.
    pub at: Option<Instant>,
}

impl Snapshot {
    /// The link was up, and that was said recently enough to still believe.
    pub fn live(&self, now: Instant) -> bool {
        let fresh = |at| now.saturating_duration_since(at) <= STALE_AFTER;
        self.link_ok && self.at.is_some_and(fresh)
    }
}

/// A running station, as the channels to and from its thread.
pub struct StationHandle {
    pub address: VehicleAddress,
    /// What the station is to do.
    pub commands: Sender<Input>,
    /// A copy of the vehicle's state, ten times a second while connected.
    pub snapshots: Receiver<Snapshot>,
    /// The text the station prints, each line stamped with the time.
    pub lines: Receiver<String>,
}

impl StationHandle {
    /// Starts a station for the vehicle at `address`. `wake` is called on the station's thread
    /// after something has been put in `snapshots` or `lines`, so that the reader needn't poll.
    /// Every line is also written to `flight_log`, if there is one.
    pub fn spawn(
        address: VehicleAddress,
        make_vehicle: fn() -> Box<dyn Vehicle>,
        mut flight_log: Option<FlightLog>,
        wake: impl Fn() + Clone + Send + 'static,
    ) -> Self {
        let (snapshot_sender, snapshots) = mpsc::channel();
        let (line_sender, lines) = mpsc::channel();
        let wake_for_line = wake.clone();
        let name = address.name.clone();

        let commands = spawn_station(
            &address,
            make_vehicle,
            move |state, link_ok| {
                let snapshot = Snapshot {
                    state: state.clone(),
                    link_ok,
                    at: Some(Instant::now()),
                };
                if snapshot_sender.send(snapshot).is_ok() {
                    wake();
                }
            },
            move |line| {
                let time = SystemTime::now(); // one reading for both, so that they agree
                // Written here, so that a reader that isn't keeping up delays nothing.
                let failed = flight_log
                    .as_ref()
                    .is_some_and(|log| write_record(log, time, &name, &line).is_err());
                if failed {
                    flight_log = None; // say so once
                    let _ = line_sender.send("flight log can't be written".to_string());
                }
                if line_sender.send(stamped(time, &line)).is_ok() {
                    wake_for_line();
                }
            },
        );

        Self {
            address,
            commands,
            snapshots,
            lines,
        }
    }
}

/// Starts a station which connects to the vehicle at `address` and keeps trying until the program
/// ends. Tell it what to do through the returned sender.
///
/// `on_state` is given the vehicle's state and whether the link is up, and `on_line` each line of
/// text the station prints. Both are called on the station's thread. The vehicle is made there too,
/// so it doesn't have to be able to move between threads.
pub fn spawn_station(
    address: &VehicleAddress,
    make_vehicle: fn() -> Box<dyn Vehicle>,
    on_state: impl FnMut(&VehicleState, bool) + Send + 'static,
    on_line: impl FnMut(String) + Send + 'static,
) -> Sender<Input> {
    let (commands, input) = mpsc::channel();
    let host = address.host.clone();
    let port = address.port;

    thread::spawn(move || {
        let mut station = Station {
            vehicle: make_vehicle(),
            on_state: Some(Box::new(on_state)),
        };
        let mut out = LineWriter::new(on_line);
        // Writing to `out` can't fail, so this never returns.
        let _ = serve_forever(&host, port, &mut station, &input, &mut out);
    });
    commands
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ardupilot::make_vehicle;
    use crate::console::parse_line;
    use mavlink::MavHeader;
    use mavlink::dialects::ardupilotmega::{HEARTBEAT_DATA, MavAutopilot, MavMessage, MavType};
    use std::io::Write;
    use std::net::{TcpListener, TcpStream};
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::sync::{Arc, Mutex};

    const PATIENCE: Duration = Duration::from_secs(5);

    struct Connected {
        commands: Sender<Input>,
        lines: Receiver<String>,
        states: Receiver<bool>,
        /// The vehicle's end of the connection, kept open for the test.
        _connection: TcpStream,
    }

    /// A station connected to a port on this machine where nothing is ever said.
    fn connected_station(name: &str) -> Connected {
        let listener = TcpListener::bind("127.0.0.1:0").expect("a free port");
        let address = VehicleAddress {
            name: name.to_string(),
            host: "127.0.0.1".to_string(),
            port: listener.local_addr().expect("bound").port(),
        };
        let (line_sender, lines) = mpsc::channel();
        let (state_sender, states) = mpsc::channel();
        let commands = spawn_station(
            &address,
            make_vehicle,
            move |_, link_ok| {
                let _ = state_sender.send(link_ok);
            },
            move |line| {
                let _ = line_sender.send(line);
            },
        );
        let (connection, _) = listener.accept().expect("the station connects");
        Connected {
            commands,
            lines,
            states,
            _connection: connection,
        }
    }

    impl Connected {
        /// Every line up to and including this one.
        fn lines_until(&self, last: &str) -> Vec<String> {
            let mut seen = Vec::new();
            while seen.last().is_none_or(|line| line != last) {
                seen.push(self.lines.recv_timeout(PATIENCE).expect("another line"));
            }
            seen
        }
    }

    #[test]
    fn each_station_hears_only_its_own_commands() {
        let alpha = connected_station("alpha");
        let bravo = connected_station("bravo");

        alpha
            .commands
            .send(Input::Message("for alpha".to_string()))
            .expect("open");
        bravo
            .commands
            .send(Input::Message("for bravo".to_string()))
            .expect("open");

        let alpha_saw = alpha.lines_until("for alpha");
        let bravo_saw = bravo.lines_until("for bravo");
        assert!(!alpha_saw.iter().any(|line| line.contains("for bravo")));
        assert!(!bravo_saw.iter().any(|line| line.contains("for alpha")));
    }

    fn heartbeat() -> Vec<u8> {
        let header = MavHeader {
            system_id: 1,
            component_id: 1,
            sequence: 0,
        };
        let message = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            ..Default::default()
        });
        let mut bytes = Vec::new();
        mavlink::write_v2_msg(&mut bytes, header, &message).expect("encode");
        bytes
    }

    /// The whole of a lost connection and its return, over real sockets.
    #[test]
    fn a_lost_connection_is_reported_and_its_return_starts_afresh() {
        let listener = TcpListener::bind("127.0.0.1:0").expect("a free port");
        let address = VehicleAddress {
            name: "alpha".to_string(),
            host: "127.0.0.1".to_string(),
            port: listener.local_addr().expect("bound").port(),
        };
        let (line_sender, lines) = mpsc::channel();
        let (state_sender, states) = mpsc::channel();
        let commands = spawn_station(
            &address,
            make_vehicle,
            move |_, link_ok| {
                let _ = state_sender.send(link_ok);
            },
            move |line| {
                let _ = line_sender.send(line);
            },
        );
        let wait_for_link = |wanted: bool| {
            while states.recv_timeout(PATIENCE).expect("a report") != wanted {}
        };
        let wait_for_line = |wanted: &str| {
            while !lines
                .recv_timeout(PATIENCE)
                .expect("a line")
                .contains(wanted)
            {}
        };

        let (mut connection, _) = listener.accept().expect("the station connects");
        connection.write_all(&heartbeat()).expect("send");
        wait_for_link(true);
        drop(connection);
        wait_for_link(false);
        wait_for_line("retrying");

        // Asked while there is no connection: refused at once, not saved up.
        commands.send(parse_line("takeoff 10")).expect("open");
        wait_for_line("not connected: takeoff to 10 m NOT sent");

        let (_connection, _) = listener.accept().expect("the station tries again");
        wait_for_line("TCP connected");
        commands.send(parse_line("arm")).expect("open");
        wait_for_line("no vehicle yet");
    }

    #[test]
    fn the_state_is_reported_while_connected() {
        let station = connected_station("alpha");

        assert_eq!(station.states.recv_timeout(PATIENCE), Ok(false));
    }

    /// A flight log that can be read back.
    #[derive(Clone, Default)]
    struct Recording(Arc<Mutex<Vec<u8>>>);

    impl Write for Recording {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            self.0.lock().expect("not poisoned").write(bytes)
        }

        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn a_handle_wakes_its_reader_and_records_what_is_said() {
        let listener = TcpListener::bind("127.0.0.1:0").expect("a free port");
        let address = VehicleAddress {
            name: "alpha".to_string(),
            host: "127.0.0.1".to_string(),
            port: listener.local_addr().expect("bound").port(),
        };
        let recording = Recording::default();
        let flight_log: FlightLog = Arc::new(Mutex::new(recording.clone()));
        let woken = Arc::new(AtomicUsize::new(0));
        let count = Arc::clone(&woken);
        let (wake_sender, wakes) = mpsc::channel();
        let handle = StationHandle::spawn(address, make_vehicle, Some(flight_log), move || {
            count.fetch_add(1, Ordering::SeqCst);
            let _ = wake_sender.send(());
        });
        let (_connection, _) = listener.accept().expect("the station connects");
        handle
            .commands
            .send(Input::Message("for the record".to_string()))
            .expect("open");

        while !handle
            .lines
            .recv_timeout(PATIENCE)
            .expect("a line")
            .ends_with("Z for the record")
        {}
        handle.snapshots.recv_timeout(PATIENCE).expect("a report");
        wakes.recv_timeout(PATIENCE).expect("woken");

        assert!(woken.load(Ordering::SeqCst) > 0);
        let written = recording.0.lock().expect("not poisoned").clone();
        let written = String::from_utf8(written).expect("text");
        assert!(written.contains("Z alpha: for the record\n"), "{written}");
    }

    #[test]
    fn only_a_recent_report_of_a_link_counts() {
        let start = Instant::now();
        let heard = |link_ok| Snapshot {
            link_ok,
            at: Some(start),
            ..Default::default()
        };
        assert!(heard(true).live(start + STALE_AFTER));
        assert!(!heard(true).live(start + STALE_AFTER + Duration::from_millis(1)));
        assert!(!heard(false).live(start));
        assert!(!Snapshot::default().live(start));
    }
}
