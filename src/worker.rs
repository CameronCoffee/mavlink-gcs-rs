//! Runs one vehicle's station on a thread of its own, for a front end that mustn't block.

use std::sync::mpsc::{self, Sender};
use std::thread;

use crate::connect::serve_forever;
use crate::console::LineWriter;
use crate::fleet::VehicleAddress;
use crate::station::{Input, Parts};
use crate::vehicle::{Vehicle, VehicleState};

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
        let mut parts = Parts {
            vehicle: make_vehicle(),
            on_state: Some(Box::new(on_state)),
        };
        let mut out = LineWriter::new(on_line);
        // Writing to `out` can't fail, so this never returns.
        let _ = serve_forever(&host, port, &mut parts, &input, &mut out);
    });
    commands
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ardupilot::make_vehicle;
    use std::net::{TcpListener, TcpStream};
    use std::sync::mpsc::Receiver;
    use std::time::Duration;

    const PATIENCE: Duration = Duration::from_secs(5);

    struct Station {
        commands: Sender<Input>,
        lines: Receiver<String>,
        states: Receiver<bool>,
        /// The vehicle's end of the connection, kept open for the test.
        _connection: TcpStream,
    }

    /// A station connected to a port on this machine where nothing is ever said.
    fn connected_station(name: &str) -> Station {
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
        Station {
            commands,
            lines,
            states,
            _connection: connection,
        }
    }

    impl Station {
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

    #[test]
    fn the_state_is_reported_while_connected() {
        let station = connected_station("alpha");

        assert_eq!(station.states.recv_timeout(PATIENCE), Ok(false));
    }
}
