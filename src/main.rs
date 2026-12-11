//! Connects to a vehicle over TCP, shows its telemetry once a second and sends typed commands.
//!
//! Usage: mavlink-gcs [host] [port]   (default: sitl 5760)

use std::io::{self, BufReader};
use std::net::TcpStream;
use std::thread;
use std::time::{Duration, Instant};

use mavlink_gcs::command::make_command_client;
use mavlink_gcs::console::{parse_args, spawn_input};
use mavlink_gcs::link::make_link;
use mavlink_gcs::mission::make_mission_client;
use mavlink_gcs::movement::make_movement_client;
use mavlink_gcs::session::make_session;
use mavlink_gcs::station::{Parts, abandon, run};
use mavlink_gcs::telemetry::make_telemetry;

const READ_TIMEOUT: Duration = Duration::from_millis(100);
const RETRY_DELAY: Duration = Duration::from_secs(2);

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
    };
    let input = spawn_input(BufReader::new(io::stdin()));
    let mut out = io::stdout();

    loop {
        println!("connecting to {host}:{port} ...");
        let served = connect(&host, port).and_then(|stream| {
            run(
                make_link(stream).as_mut(),
                &mut parts,
                &input,
                Instant::now,
                &mut out,
            )
        });
        if let Err(error) = served {
            println!("{error}; retrying in {} s", RETRY_DELAY.as_secs());
            abandon(&mut parts, &mut out)?;
        }
        thread::sleep(RETRY_DELAY);
        while input.try_recv().is_ok() {} // drop anything typed while disconnected
    }
}

fn connect(host: &str, port: u16) -> io::Result<TcpStream> {
    let stream = TcpStream::connect((host, port))?;
    stream.set_nodelay(true)?;
    stream.set_read_timeout(Some(READ_TIMEOUT))?;
    println!("TCP connected");
    Ok(stream)
}
