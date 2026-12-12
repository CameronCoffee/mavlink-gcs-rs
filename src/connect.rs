//! Keeps a TCP connection to the vehicle going: connects, serves it, and tries again after a failure.

use std::io::{self, Write};
use std::net::TcpStream;
use std::sync::mpsc::Receiver;
use std::thread;
use std::time::{Duration, Instant};

use crate::link::make_link;
use crate::station::{Parts, abandon, run};

const READ_TIMEOUT: Duration = Duration::from_millis(100);
const RETRY_DELAY: Duration = Duration::from_secs(2);

/// Never returns unless writing to `out` fails. The parts outlive any one connection.
pub fn serve_forever(
    host: &str,
    port: u16,
    parts: &mut Parts,
    input: &Receiver<String>,
    out: &mut impl Write,
) -> io::Result<()> {
    loop {
        writeln!(out, "connecting to {host}:{port} ...")?;
        let served = connect(host, port, out)
            .and_then(|stream| run(make_link(stream).as_mut(), parts, input, Instant::now, out));
        if let Err(error) = served {
            writeln!(out, "{error}; retrying in {} s", RETRY_DELAY.as_secs())?;
            abandon(parts, out)?;
        }
        thread::sleep(RETRY_DELAY);
        while input.try_recv().is_ok() {} // drop anything typed while disconnected
    }
}

fn connect(host: &str, port: u16, out: &mut impl Write) -> io::Result<TcpStream> {
    let stream = TcpStream::connect((host, port))?;
    stream.set_nodelay(true)?;
    stream.set_read_timeout(Some(READ_TIMEOUT))?;
    writeln!(out, "TCP connected")?;
    Ok(stream)
}
