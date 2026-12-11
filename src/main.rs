//! Connects to a vehicle over TCP, shows its telemetry once a second and sends typed commands.
//!
//! Usage: mavlink-gcs [host] [port]   (default: sitl 5760)

use std::io::{self, BufReader};
use std::net::TcpStream;
use std::thread;
use std::time::{Duration, Instant};

use mavlink_gcs::command::CommandClient;
use mavlink_gcs::console::{parse_args, spawn_input};
use mavlink_gcs::session::Session;
use mavlink_gcs::station::{abandon, run};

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
    let mut session = Session::default();
    let mut command_client = CommandClient::default();
    let input = spawn_input(BufReader::new(io::stdin()));
    let mut out = io::stdout();

    loop {
        println!("connecting to {host}:{port} ...");
        let served = connect(&host, port).and_then(|stream| {
            run(
                stream,
                &mut session,
                &mut command_client,
                &input,
                Instant::now,
                &mut out,
            )
        });
        if let Err(error) = served {
            println!("{error}; retrying in {} s", RETRY_DELAY.as_secs());
            abandon(&mut command_client, &mut out)?;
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
