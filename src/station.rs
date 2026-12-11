//! Serves one connection: moves messages between the link, the session, the commands and the user.
//! The stream, clock, input and output are passed in, so tests control all of them.

use std::io::{self, Read, Write};
use std::sync::mpsc::Receiver;
use std::time::{Duration, Instant};

use crate::command::{CommandClient, Output, Target};
use crate::console::{parse, status_line};
use crate::link::Link;
use crate::session::{LinkChange, Session};

const STATUS_PERIOD: Duration = Duration::from_secs(1);
const AUTOPILOT_COMPONENT: u8 = 1;

/// Runs until the connection fails, so it only ever returns an error. `stream` should have a short
/// read timeout, which sets how often timers and typed input are looked at.
pub fn run(
    stream: impl Read + Write,
    session: &mut Session,
    command_client: &mut CommandClient,
    input: &Receiver<String>,
    mut clock: impl FnMut() -> Instant,
    out: &mut impl Write,
) -> io::Result<()> {
    let mut link = Link::new(stream);
    session.reconnected();
    let mut next_status = clock();

    loop {
        if let Some((header, message)) = link.receive()? {
            let now = clock();
            session.receive(&header, &message, now);
            let output = command_client.handle(&header, &message, now);
            apply(output, &mut link, out)?;
        }

        let now = clock();
        let tick = session.tick(now);
        match tick.link {
            Some(LinkChange::Up) => writeln!(out, "LINK OK")?,
            Some(LinkChange::Down) => writeln!(out, "LINK LOST")?,
            None => {}
        }
        for message in &tick.send {
            link.send(message)?;
        }

        let output = command_client.tick(now);
        apply(output, &mut link, out)?;

        while let Ok(line) = input.try_recv() {
            let Some(command) = parse(&line) else {
                writeln!(out, "unknown command: {line}")?;
                continue;
            };
            let Some(system) = session.telemetry().target() else {
                writeln!(out, "no vehicle yet")?;
                continue;
            };
            let target = Target {
                system,
                component: AUTOPILOT_COMPONENT,
            };
            writeln!(out, "sending {}", command.label)?;
            let output = command_client.submit(target, command, now);
            apply(output, &mut link, out)?;
        }

        if now >= next_status {
            next_status = now + STATUS_PERIOD;
            if session.telemetry().link_ok(now) {
                writeln!(out, "{}", status_line(session.telemetry().state()))?;
            }
        }
    }
}

/// Cancels unfinished commands: one must not fire late, on a later connection.
pub fn abandon(command_client: &mut CommandClient, out: &mut impl Write) -> io::Result<()> {
    report(&command_client.cancel_all(), out)
}

/// Does what an `Output` asks: sends its messages and reports its finished commands.
fn apply(
    output: Output,
    link: &mut Link<impl Read + Write>,
    out: &mut impl Write,
) -> io::Result<()> {
    for message in &output.send {
        link.send(message)?;
    }
    report(&output, out)
}

fn report(output: &Output, out: &mut impl Write) -> io::Result<()> {
    for report in &output.done {
        writeln!(out, "{}: {}", report.command.label, report.outcome)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::command::{ACK_TIMEOUT, Command};
    use crate::telemetry::LINK_TIMEOUT;
    use mavlink::MavHeader;
    use mavlink::dialects::ardupilotmega::{
        COMMAND_ACK_DATA, HEARTBEAT_DATA, MavAutopilot, MavCmd, MavMessage, MavModeFlag, MavResult,
    };
    use std::cell::Cell;
    use std::collections::VecDeque;
    use std::sync::mpsc;

    /// What the next read does.
    #[allow(clippy::large_enum_variant)] // a few short-lived test values
    enum Step {
        Receive(MavMessage),
        /// A read timeout, after this much time has passed.
        Wait(Duration),
    }

    /// Plays the script, then reports the connection closed.
    struct FakeStream<'a> {
        script: VecDeque<Step>,
        unread: VecDeque<u8>,
        now: &'a Cell<Instant>,
        written: Vec<u8>,
        fail_writes: bool,
    }

    impl Read for FakeStream<'_> {
        fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
            if self.unread.is_empty() {
                match self.script.pop_front() {
                    Some(Step::Receive(message)) => {
                        let header = MavHeader {
                            system_id: 1,
                            component_id: 1,
                            sequence: 0,
                        };
                        let mut bytes = Vec::new();
                        mavlink::write_v2_msg(&mut bytes, header, &message).expect("encode");
                        self.unread.extend(bytes);
                    }
                    Some(Step::Wait(time)) => {
                        self.now.set(self.now.get() + time);
                        return Err(io::ErrorKind::WouldBlock.into());
                    }
                    None => return Ok(0),
                }
            }
            self.unread.read(buffer)
        }
    }

    impl Write for FakeStream<'_> {
        fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
            if self.fail_writes {
                return Err(io::ErrorKind::BrokenPipe.into());
            }
            self.written.extend_from_slice(bytes);
            Ok(bytes.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    struct Ran {
        error: io::Error,
        printed: String,
        sent: Vec<MavMessage>,
        client: CommandClient,
    }

    impl Ran {
        /// The ids of the commands sent, leaving out the requests for telemetry.
        fn commands(&self) -> Vec<MavCmd> {
            self.sent
                .iter()
                .filter_map(|message| match message {
                    MavMessage::COMMAND_LONG(data) => Some(data.command),
                    _ => None,
                })
                .filter(|&id| id != MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL)
                .collect()
        }
    }

    fn run_script(typed: &[&str], script: Vec<Step>, fail_writes: bool) -> Ran {
        let (sender, input) = mpsc::channel();
        for line in typed {
            sender.send(line.to_string()).expect("receiver is alive");
        }
        let now = Cell::new(Instant::now());
        let mut stream = FakeStream {
            script: script.into(),
            unread: VecDeque::new(),
            now: &now,
            written: Vec::new(),
            fail_writes,
        };
        let mut client = CommandClient::default();
        let mut printed = Vec::new();

        let error = run(
            &mut stream,
            &mut Session::default(),
            &mut client,
            &input,
            || now.get(),
            &mut printed,
        )
        .expect_err("run only ends with an error");

        let mut decoder = Link::new(io::Cursor::new(stream.written));
        let mut sent = Vec::new();
        while let Ok(received) = decoder.receive() {
            sent.extend(received.map(|(_, message)| message));
        }
        Ran {
            error,
            printed: String::from_utf8(printed).expect("text"),
            sent,
            client,
        }
    }

    fn heartbeat() -> Step {
        Step::Receive(MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode: MavModeFlag::empty(),
            ..Default::default()
        }))
    }

    fn accepted(command: MavCmd) -> Step {
        Step::Receive(MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            command,
            result: MavResult::MAV_RESULT_ACCEPTED,
        }))
    }

    #[test]
    fn a_vehicle_heartbeat_brings_the_link_up_and_shows_status() {
        let ran = run_script(&[], vec![heartbeat()], false);

        assert!(
            ran.printed.starts_with("LINK OK\nSTABILIZE disarmed"),
            "{:?}",
            ran.printed
        );
        assert!(
            ran.sent
                .iter()
                .any(|message| matches!(message, MavMessage::HEARTBEAT(_)))
        );
        assert_eq!(ran.error.kind(), io::ErrorKind::UnexpectedEof);
    }

    #[test]
    fn silence_loses_the_link_and_stops_the_status() {
        let silence = LINK_TIMEOUT + Duration::from_secs(1);
        let ran = run_script(&[], vec![heartbeat(), Step::Wait(silence)], false);

        assert!(ran.printed.ends_with("LINK LOST\n"), "{}", ran.printed);
    }

    #[test]
    fn a_typed_command_is_sent_and_its_acknowledgement_reported() {
        let arm = MavCmd::MAV_CMD_COMPONENT_ARM_DISARM;
        let ran = run_script(&["arm"], vec![heartbeat(), accepted(arm)], false);

        assert_eq!(ran.commands(), [arm]);
        assert!(ran.printed.contains("sending arm\n"));
        assert!(ran.printed.contains("arm: accepted\n"));
        assert_eq!(ran.client.pending(), 0);
    }

    #[test]
    fn an_unanswered_command_is_sent_again() {
        let ran = run_script(&["arm"], vec![heartbeat(), Step::Wait(ACK_TIMEOUT)], false);

        assert_eq!(ran.commands().len(), 2);
        assert_eq!(ran.client.pending(), 1);
    }

    #[test]
    fn an_unknown_line_is_reported_and_nothing_is_sent() {
        let ran = run_script(&["dance"], vec![heartbeat()], false);

        assert!(ran.printed.contains("unknown command: dance\n"));
        assert!(ran.commands().is_empty());
    }

    #[test]
    fn a_command_before_any_vehicle_is_not_sent() {
        let ran = run_script(&["arm"], vec![Step::Wait(Duration::ZERO)], false);

        assert!(ran.printed.contains("no vehicle yet\n"));
        assert!(ran.commands().is_empty());
        assert_eq!(ran.client.pending(), 0);
    }

    #[test]
    fn a_failed_write_ends_the_connection() {
        let ran = run_script(&[], vec![heartbeat()], true);

        assert_eq!(ran.error.kind(), io::ErrorKind::BrokenPipe);
    }

    #[test]
    fn abandoning_cancels_and_reports_every_command() {
        let target = Target {
            system: 1,
            component: 1,
        };
        let mut client = CommandClient::default();
        client.submit(target, Command::arm(), Instant::now());
        client.submit(target, Command::land(), Instant::now());
        let mut printed = Vec::new();

        abandon(&mut client, &mut printed).expect("write to memory");

        assert_eq!(printed, b"arm: cancelled\nland: cancelled\n");
        assert_eq!(client.pending(), 0);
    }
}
