//! Connects to a vehicle over TCP, shows its telemetry and sends typed commands.
//!
//! Usage: mavlink-gcs [host] [port]   (default: sitl 5760)

use std::io::{self, BufReader, Write};
use std::time::Instant;

use mavlink_gcs::ardupilot::make_vehicle;
use mavlink_gcs::connect::serve_forever;
use mavlink_gcs::console::{StatusPrinter, parse_args, spawn_input};
use mavlink_gcs::station::Station;

fn main() -> io::Result<()> {
    let (host, port) = match parse_args(std::env::args().skip(1)) {
        Ok(address) => address,
        Err(error) => {
            eprintln!("invalid port: {error}");
            std::process::exit(2);
        }
    };

    let mut status = StatusPrinter::default();
    let show_status = move |state: &_, link_ok| {
        if let Some(line) = status.line(state, link_ok, Instant::now()) {
            // A closed output shows up as an error on the next event.
            let _ = writeln!(io::stdout(), "{line}");
        }
    };
    // The vehicle outlives any one connection. "quit" or Ctrl-C ends the program. This is the one
    // place that chooses how the vehicle is spoken to.
    let mut station = Station {
        vehicle: make_vehicle(),
        on_state: Some(Box::new(show_status)),
    };
    let input = spawn_input(BufReader::new(io::stdin()));
    serve_forever(&host, port, &mut station, &input, &mut io::stdout())
}
