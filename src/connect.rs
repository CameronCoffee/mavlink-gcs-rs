//! Keeps a TCP connection to the vehicle going: connects, serves it, and tries again after a failure.
//!
//! Nothing asked for while there is no connection is kept for later: each request is answered at
//! once with a refusal, so nothing happens long after it was asked for.

use std::io::{self, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::mpsc::{Receiver, RecvTimeoutError};
use std::thread;
use std::time::{Duration, Instant};

use crate::fleet::host_and_port;
use crate::station::{Input, Station};

const CONNECT_TIMEOUT: Duration = Duration::from_secs(3);
const READ_TIMEOUT: Duration = Duration::from_millis(100);
/// A vehicle that stops reading must not hold the station in a send.
const WRITE_TIMEOUT: Duration = Duration::from_secs(2);
const RETRY_DELAY: Duration = Duration::from_secs(2);
/// A connection that lasted this long was working, so how it failed is news again.
const WAS_WORKING: Duration = Duration::from_secs(15);

/// The failure last reported. One that keeps happening isn't reported again, or a vehicle that
/// stays away would push everything else out of a log.
#[derive(Default)]
struct Failures {
    /// Whether it got as far as connecting, and what went wrong.
    last: Option<(bool, String)>,
    /// The last failure was the same as the one before.
    repeating: bool,
}

impl Failures {
    /// True until something has failed to connect, or connected and failed.
    fn none(&self) -> bool {
        self.last.is_none()
    }

    /// True if the vehicle keeps taking connections and then failing, so another connection
    /// isn't news.
    fn keeps_connecting(&self) -> bool {
        self.repeating && matches!(self.last, Some((true, _)))
    }

    /// Records a failure, and says whether to report it.
    fn is_news(&mut self, connected: bool, error: &str, lasted: Duration) -> bool {
        let failure = Some((connected, error.to_string()));
        self.repeating = lasted < WAS_WORKING && self.last == failure;
        self.last = failure;
        !self.repeating
    }
}

/// Returns when asked to quit, or if writing to `out` fails. The station outlives any one connection.
pub fn serve_forever(
    host: &str,
    port: u16,
    station: &mut Station,
    input: &Receiver<Input>,
    out: &mut impl Write,
) -> io::Result<()> {
    let mut failures = Failures::default();
    loop {
        if failures.none() {
            writeln!(out, "connecting to {} ...", host_and_port(host, port))?;
        }
        let started = Instant::now();
        let connected = connect(host, port);
        // Typed while we were trying, so too old to act on.
        while let Ok(next) = input.try_recv() {
            if answer_offline(next, out)? {
                return Ok(());
            }
        }
        let reached = connected.is_ok();
        let served = connected.and_then(|stream| {
            if !failures.keeps_connecting() {
                writeln!(out, "TCP connected")?;
            }
            station.run(Box::new(stream), input, Instant::now, out)
        });
        match served {
            Ok(()) => return Ok(()), // asked to quit
            Err(error) => {
                let error = error.to_string();
                if failures.is_news(reached, &error, started.elapsed()) {
                    let delay = RETRY_DELAY.as_secs();
                    writeln!(out, "{error}; retrying every {delay} s")?;
                }
            }
        }
        if answer_offline_for(RETRY_DELAY, input, out)? {
            return Ok(());
        }
    }
}

fn connect(host: &str, port: u16) -> io::Result<TcpStream> {
    let mut failure = io::Error::new(io::ErrorKind::NotFound, "no address for that host");
    for address in (host, port).to_socket_addrs()? {
        match TcpStream::connect_timeout(&address, CONNECT_TIMEOUT) {
            Ok(stream) => {
                stream.set_nodelay(true)?;
                stream.set_read_timeout(Some(READ_TIMEOUT))?;
                stream.set_write_timeout(Some(WRITE_TIMEOUT))?;
                return Ok(stream);
            }
            Err(error) => failure = error,
        }
    }
    Err(failure)
}

/// Waits before the next attempt, answering anything asked for meanwhile. True if asked to quit.
fn answer_offline_for(
    wait: Duration,
    input: &Receiver<Input>,
    out: &mut impl Write,
) -> io::Result<bool> {
    let until = Instant::now() + wait;
    loop {
        let left = until.saturating_duration_since(Instant::now());
        if left.is_zero() {
            return Ok(false);
        }
        match input.recv_timeout(left) {
            Ok(next) => {
                if answer_offline(next, out)? {
                    return Ok(true);
                }
            }
            Err(RecvTimeoutError::Timeout) => return Ok(false),
            Err(RecvTimeoutError::Disconnected) => {
                thread::sleep(left); // nothing more will ever be asked for
                return Ok(false);
            }
        }
    }
}

/// True if asked to quit.
fn answer_offline(input: Input, out: &mut impl Write) -> io::Result<bool> {
    match input {
        Input::Request(request) => writeln!(out, "not connected: {request} NOT sent")?,
        Input::Message(text) => writeln!(out, "{text}")?,
        Input::Quit => return Ok(true),
    }
    Ok(false)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::console::parse_line;
    use std::sync::mpsc;

    fn offline(wait: Duration, typed: &[&str]) -> String {
        let (sender, input) = mpsc::channel();
        for line in typed {
            sender.send(parse_line(line)).expect("receiver is alive");
        }
        let mut printed = Vec::new();
        answer_offline_for(wait, &input, &mut printed).expect("write to memory");
        String::from_utf8(printed).expect("text")
    }

    #[test]
    fn requests_made_without_a_connection_are_refused_by_name() {
        let printed = offline(
            Duration::from_millis(20),
            &["takeoff 10", "move north 2", "mission fly", "dance"],
        );

        assert_eq!(
            printed,
            "not connected: takeoff to 10 m NOT sent\n\
             not connected: move north 2 5 NOT sent\n\
             not connected: mission fly NOT sent\n\
             unknown command: dance (type help)\n"
        );
    }

    #[test]
    fn waiting_lasts_the_whole_delay_even_when_nothing_more_can_be_typed() {
        let (sender, input) = mpsc::channel::<Input>();
        drop(sender);
        let start = Instant::now();

        answer_offline_for(Duration::from_millis(50), &input, &mut Vec::new()).expect("write");

        assert!(start.elapsed() >= Duration::from_millis(50));
    }

    #[test]
    fn a_failure_is_reported_again_only_if_something_changed() {
        let mut failures = Failures::default();
        let brief = Duration::from_secs(1);
        assert!(failures.is_news(false, "refused", brief));
        assert!(!failures.is_news(false, "refused", brief));
        assert!(!failures.keeps_connecting());
        assert!(failures.is_news(true, "silent", brief));
        assert!(!failures.keeps_connecting(), "one drop isn't a pattern");
        assert!(!failures.is_news(true, "silent", brief));
        assert!(failures.keeps_connecting());
        assert!(failures.is_news(true, "silent", WAS_WORKING));
        assert!(failures.is_news(false, "refused", brief));
    }

    #[test]
    fn quit_works_without_a_connection() {
        let (sender, input) = mpsc::channel();
        sender.send(Input::Quit).expect("receiver is alive");

        let quit = answer_offline_for(Duration::from_secs(60), &input, &mut Vec::new());

        assert!(quit.expect("write"));
    }

    #[test]
    fn an_address_that_refuses_is_an_error() {
        let port = {
            let listener = std::net::TcpListener::bind("127.0.0.1:0").expect("a free port");
            listener.local_addr().expect("bound").port()
        }; // closed again

        assert!(connect("127.0.0.1", port).is_err());
    }
}
