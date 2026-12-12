//! Connects to a vehicle over TCP, shows its telemetry once a second and sends typed commands.
//!
//! Usage: mavlink-gcs [host] [port]   (default: sitl 5760)

use std::io::{self, BufReader};

use mavlink_gcs::command::make_command_client;
use mavlink_gcs::connect::serve_forever;
use mavlink_gcs::console::{parse_args, spawn_input};
use mavlink_gcs::mission::make_mission_client;
use mavlink_gcs::movement::make_movement_client;
use mavlink_gcs::session::make_session;
use mavlink_gcs::station::Parts;
use mavlink_gcs::telemetry::make_telemetry;

fn main() -> io::Result<()> {
    let (host, port) = match parse_args(std::env::args().skip(1)) {
        Ok(address) => address,
        Err(error) => {
            eprintln!("invalid port: {error}");
            std::process::exit(2);
        }
    };

    // The session outlives any one connection. Ctrl-C ends the program.
    let mut parts = Parts {
        session: make_session(make_telemetry()),
        commands: make_command_client(),
        missions: make_mission_client(),
        movement: make_movement_client(),
        on_state: None,
    };
    let input = spawn_input(BufReader::new(io::stdin()));
    serve_forever(&host, port, &mut parts, &input, &mut io::stdout())
}
