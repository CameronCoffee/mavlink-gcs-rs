//! Connects to a vehicle over TCP, shows its telemetry once a second and sends typed commands.
//!
//! Usage: mavlink-gcs [host] [port]   (default: sitl 5760)

use std::io::{self, BufReader};

use mavlink_gcs::ardupilot::make_vehicle;
use mavlink_gcs::connect::serve_forever;
use mavlink_gcs::console::{parse_args, spawn_input};
use mavlink_gcs::station::Parts;

fn main() -> io::Result<()> {
    let (host, port) = match parse_args(std::env::args().skip(1)) {
        Ok(address) => address,
        Err(error) => {
            eprintln!("invalid port: {error}");
            std::process::exit(2);
        }
    };

    // The vehicle outlives any one connection. Ctrl-C ends the program. This is the one place that
    // chooses how the vehicle is spoken to.
    let mut parts = Parts {
        vehicle: make_vehicle(),
        on_state: None,
    };
    let input = spawn_input(BufReader::new(io::stdin()));
    serve_forever(&host, port, &mut parts, &input, &mut io::stdout())
}
