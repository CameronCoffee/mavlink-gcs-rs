//! Serves one connection: moves messages between the link, the session, the commands and the user.
//! Everything it uses is passed in, so tests can control all of it.

use std::io::{self, Write};
use std::sync::mpsc::Receiver;
use std::time::{Duration, Instant};

use crate::command::{Command, CommandClient, Output, Target};
use crate::console::{
    HELP, MissionRequest, fly_mission, parse, parse_mission, parse_movement, status_line,
};
use crate::link::Link;
use crate::mission::{self, MissionClient};
use crate::movement::MovementClient;
use crate::session::{LinkChange, Session};
use crate::telemetry::VehicleState;

const STATUS_PERIOD: Duration = Duration::from_secs(1);
const PUBLISH_PERIOD: Duration = Duration::from_millis(100);
const AUTOPILOT_COMPONENT: u8 = 1;

/// The parts the station drives. They outlive any one connection.
pub struct Parts {
    pub session: Box<dyn Session>,
    pub commands: Box<dyn CommandClient>,
    pub missions: Box<dyn MissionClient>,
    pub movement: Box<dyn MovementClient>,
    /// Told the latest vehicle state and whether the link is up, ten times a second, for a display
    /// that wants more than the text status line.
    pub on_state: Option<StateObserver>,
}

pub type StateObserver = Box<dyn FnMut(&VehicleState, bool)>;

/// Runs until the connection fails, so it only ever returns an error. The link's stream should have a
/// short read timeout, which sets how often timers and typed input are looked at.
pub fn run(
    link: &mut dyn Link,
    parts: &mut Parts,
    input: &Receiver<String>,
    mut clock: impl FnMut() -> Instant,
    out: &mut impl Write,
) -> io::Result<()> {
    let session = parts.session.as_mut();
    let command_client = parts.commands.as_mut();
    let mission_client = parts.missions.as_mut();
    let movement_client = parts.movement.as_mut();
    session.reconnected();
    let mut next_status = clock();
    let mut next_publish = next_status;

    loop {
        if let Some((header, message)) = link.receive()? {
            let now = clock();
            let reached_before = session.telemetry().state().mission_reached;
            session.receive(&header, &message, now);
            let reached = session.telemetry().state().mission_reached;
            if reached != reached_before
                && let Some(item) = reached
            {
                writeln!(out, "reached mission item {item}")?;
            }
            let output = command_client.handle(&header, &message, now);
            apply(output, link, out)?;
            let output = mission_client.handle(&header, &message, now);
            apply_mission(output, link, out)?;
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
        apply(output, link, out)?;
        let output = mission_client.tick(now);
        apply_mission(output, link, out)?;
        let link_ok = session.telemetry().link_ok(now);
        for message in movement_client.tick(session.telemetry().state(), link_ok, now) {
            link.send(&message)?;
        }

        while let Ok(line) = input.try_recv() {
            if line.trim() == "help" {
                writeln!(out, "{HELP}")?;
                continue;
            }
            if let Some(movement) = parse_movement(&line) {
                let telemetry = session.telemetry();
                let started = movement.and_then(|movement| {
                    let system = telemetry.target().ok_or("no vehicle yet")?;
                    let target = Target {
                        system,
                        component: AUTOPILOT_COMPONENT,
                    };
                    movement_client.start(movement, target, telemetry.state(), now)
                });
                match started {
                    Ok(messages) => {
                        for message in &messages {
                            link.send(message)?;
                        }
                        writeln!(out, "sent {line}")?;
                    }
                    Err(refusal) => writeln!(out, "{refusal}")?,
                }
                continue;
            }
            if let Some(request) = parse_mission(&line) {
                movement_client.cancel(); // anything else typed takes over
                match request
                    .and_then(|request| start_mission(request, session, mission_client, now))
                {
                    Ok(Started::Transfer(output)) => apply_mission(output, link, out)?,
                    Ok(Started::Flight(target, steps)) => {
                        writeln!(out, "flying the mission")?;
                        let output = command_client.submit_sequence(target, steps, now);
                        apply(output, link, out)?;
                    }
                    Err(refusal) => writeln!(out, "{refusal}")?,
                }
                continue;
            }
            let Some(command) = parse(&line) else {
                writeln!(out, "unknown command: {line} (type help)")?;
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
            movement_client.cancel();
            writeln!(out, "sending {}", command.label())?;
            let output = command_client.submit(target, command, now);
            apply(output, link, out)?;
        }

        if now >= next_publish {
            next_publish = now + PUBLISH_PERIOD;
            let link_ok = session.telemetry().link_ok(now);
            if let Some(observer) = parts.on_state.as_mut() {
                observer(session.telemetry().state(), link_ok);
            }
        }

        if now >= next_status {
            next_status = now + STATUS_PERIOD;
            if session.telemetry().link_ok(now) {
                writeln!(out, "{}", status_line(session.telemetry().state()))?;
            }
        }
    }
}

/// What a mission request led to.
enum Started {
    Transfer(mission::Output),
    Flight(Target, Vec<Command>),
}

/// Carries out a mission request, or says why not.
fn start_mission(
    request: MissionRequest,
    session: &dyn Session,
    mission_client: &mut dyn MissionClient,
    now: Instant,
) -> Result<Started, String> {
    let telemetry = session.telemetry();
    let Some(system) = telemetry.target() else {
        return Err("no vehicle yet".to_string());
    };
    let target = Target {
        system,
        component: AUTOPILOT_COMPONENT,
    };
    if mission_client.busy() {
        return Err("a mission transfer is already in progress".to_string());
    }
    let state = telemetry.state();
    Ok(match request {
        MissionRequest::Square { side_m, altitude_m } => {
            let Some(position) = state.position.filter(|_| state.gps_fix >= 3) else {
                return Err("no 3D GPS fix: can't place a mission around the vehicle".to_string());
            };
            let items = mission::square(
                position.latitude_deg,
                position.longitude_deg,
                side_m,
                altitude_m,
            );
            Started::Transfer(mission_client.upload(target, items, now))
        }
        MissionRequest::Show => Started::Transfer(mission_client.download(target, now)),
        MissionRequest::Fly => Started::Flight(target, fly_mission(state)),
    })
}

/// Cancels anything unfinished: it must not happen late, on a later connection.
pub fn abandon(parts: &mut Parts, out: &mut impl Write) -> io::Result<()> {
    parts.movement.cancel();
    report(&parts.commands.cancel_all(), out)?;
    for event in parts.missions.cancel().events {
        writeln!(out, "{event}")?;
    }
    Ok(())
}

fn apply_mission(
    output: mission::Output,
    link: &mut dyn Link,
    out: &mut impl Write,
) -> io::Result<()> {
    for message in &output.send {
        link.send(message)?;
    }
    for event in &output.events {
        writeln!(out, "{event}")?;
    }
    Ok(())
}

/// Does what an `Output` asks: sends its messages and reports its finished commands.
fn apply(output: Output, link: &mut dyn Link, out: &mut impl Write) -> io::Result<()> {
    for message in &output.send {
        link.send(message)?;
    }
    report(&output, out)
}

fn report(output: &Output, out: &mut impl Write) -> io::Result<()> {
    for report in &output.done {
        writeln!(out, "{}: {}", report.command.label(), report.outcome)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::command::ACK_TIMEOUT;
    use crate::command::make_command_client;
    use crate::link::make_link;
    use crate::mission::{Event, MissionItem, make_mission_client};
    use crate::movement::make_movement_client;
    use crate::session::make_session;
    use crate::telemetry::LINK_TIMEOUT;
    use crate::telemetry::make_telemetry;
    use mavlink::MavHeader;
    use mavlink::dialects::ardupilotmega::{
        COMMAND_ACK_DATA, HEARTBEAT_DATA, MavAutopilot, MavCmd, MavMessage, MavModeFlag, MavResult,
    };
    use std::cell::{Cell, RefCell};
    use std::collections::VecDeque;
    use std::io::Read;
    use std::rc::Rc;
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
        parts: Parts,
    }

    /// Stands in for the mission client: answers the first message it is given with `on_message`.
    struct FakeMissionClient {
        on_message: Option<mission::Output>,
    }

    impl MissionClient for FakeMissionClient {
        fn busy(&self) -> bool {
            false
        }

        fn upload(&mut self, _: Target, _: Vec<MissionItem>, _: Instant) -> mission::Output {
            mission::Output::default()
        }

        fn download(&mut self, _: Target, _: Instant) -> mission::Output {
            mission::Output::default()
        }

        fn handle(&mut self, _: &MavHeader, _: &MavMessage, _: Instant) -> mission::Output {
            self.on_message.take().unwrap_or_default()
        }

        fn tick(&mut self, _: Instant) -> mission::Output {
            mission::Output::default()
        }

        fn cancel(&mut self) -> mission::Output {
            mission::Output::default()
        }
    }

    fn make_fake_mission_client(on_message: mission::Output) -> Box<dyn MissionClient> {
        Box::new(FakeMissionClient {
            on_message: Some(on_message),
        })
    }

    fn parts() -> Parts {
        Parts {
            session: make_session(make_telemetry()),
            commands: make_command_client(),
            missions: make_mission_client(),
            movement: make_movement_client(),
            on_state: None,
        }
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
        run_observed(typed, script, fail_writes, None)
    }

    fn run_observed(
        typed: &[&str],
        script: Vec<Step>,
        fail_writes: bool,
        observer: Option<StateObserver>,
    ) -> Ran {
        let mut parts = parts();
        parts.on_state = observer;
        run_parts(typed, script, fail_writes, parts)
    }

    fn run_parts(typed: &[&str], script: Vec<Step>, fail_writes: bool, mut parts: Parts) -> Ran {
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
        let mut printed = Vec::new();

        let error = run(
            make_link(&mut stream).as_mut(),
            &mut parts,
            &input,
            || now.get(),
            &mut printed,
        )
        .expect_err("run only ends with an error");

        let mut decoder = make_link(io::Cursor::new(stream.written));
        let mut sent = Vec::new();
        while let Ok(received) = decoder.receive() {
            sent.extend(received.map(|(_, message)| message));
        }
        Ran {
            error,
            printed: String::from_utf8(printed).expect("text"),
            sent,
            parts,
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
    fn events_from_the_mission_client_are_printed() {
        let mut parts = parts();
        parts.missions = make_fake_mission_client(mission::Output {
            send: Vec::new(),
            events: vec![Event::Verified(3)],
        });

        let ran = run_parts(&[], vec![heartbeat()], false, parts);

        assert!(
            ran.printed
                .contains("mission verify: read back 3 items, all match\n"),
            "{:?}",
            ran.printed
        );
    }

    #[test]
    fn the_observer_is_told_the_state_and_link_health() {
        let seen = Rc::new(RefCell::new(Vec::new()));
        let sink = Rc::clone(&seen);
        let observer: StateObserver =
            Box::new(move |state, link_ok| sink.borrow_mut().push((state.armed, link_ok)));

        run_observed(&[], vec![heartbeat()], false, Some(observer));

        let seen = seen.borrow();
        assert!(!seen.is_empty());
        assert_eq!(seen.last(), Some(&(false, true)));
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
        assert_eq!(ran.parts.commands.pending(), 0);
    }

    #[test]
    fn an_unanswered_command_is_sent_again() {
        let ran = run_script(&["arm"], vec![heartbeat(), Step::Wait(ACK_TIMEOUT)], false);

        assert_eq!(ran.commands().len(), 2);
        assert_eq!(ran.parts.commands.pending(), 1);
    }

    #[test]
    fn an_unknown_line_is_reported_and_nothing_is_sent() {
        let ran = run_script(&["dance"], vec![heartbeat()], false);

        assert!(ran.printed.contains("unknown command: dance (type help)\n"));
        assert!(ran.commands().is_empty());
    }

    #[test]
    fn help_lists_the_commands_without_a_vehicle() {
        let ran = run_script(&["help"], vec![Step::Wait(Duration::ZERO)], false);

        assert!(ran.printed.contains(HELP));
        assert!(ran.commands().is_empty());
    }

    #[test]
    fn a_command_before_any_vehicle_is_not_sent() {
        let ran = run_script(&["arm"], vec![Step::Wait(Duration::ZERO)], false);

        assert!(ran.printed.contains("no vehicle yet\n"));
        assert!(ran.commands().is_empty());
        assert_eq!(ran.parts.commands.pending(), 0);
    }

    fn positioned() -> Vec<Step> {
        use mavlink::dialects::ardupilotmega::{
            GLOBAL_POSITION_INT_DATA, GPS_RAW_INT_DATA, GpsFixType,
        };
        vec![
            heartbeat(),
            Step::Receive(MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
                lat: -378_500_000,
                lon: 1_449_700_000,
                ..Default::default()
            })),
            Step::Receive(MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
                fix_type: GpsFixType::GPS_FIX_TYPE_3D_FIX,
                ..Default::default()
            })),
        ]
    }

    fn counts(ran: &Ran) -> usize {
        ran.sent
            .iter()
            .filter(|message| matches!(message, MavMessage::MISSION_COUNT(_)))
            .count()
    }

    #[test]
    fn a_square_mission_needs_a_gps_fix() {
        let ran = run_script(&["mission square"], vec![heartbeat()], false);

        assert!(ran.printed.contains("no 3D GPS fix"));
        assert_eq!(counts(&ran), 0);
    }

    #[test]
    fn mission_requests_are_refused_without_a_vehicle_or_with_bad_numbers() {
        let ran = run_script(
            &["mission show", "mission square 1"],
            vec![Step::Wait(Duration::ZERO)],
            false,
        );

        assert!(ran.printed.contains("no vehicle yet"));
        assert!(ran.printed.contains("side must be"));
    }

    #[test]
    fn show_downloads_and_a_second_request_waits() {
        let ran = run_script(&["mission show", "mission show"], vec![heartbeat()], false);

        assert!(ran.printed.contains("already in progress"));
        assert!(
            ran.sent
                .iter()
                .any(|message| matches!(message, MavMessage::MISSION_REQUEST_LIST(_)))
        );
    }

    #[test]
    fn mission_fly_starts_the_sequence() {
        let ran = run_script(&["mission fly"], vec![heartbeat()], false);

        assert!(ran.printed.contains("flying the mission"));
        assert_eq!(ran.commands(), [MavCmd::MAV_CMD_DO_SET_MODE]);
        assert_eq!(ran.parts.commands.pending(), 4);
    }

    #[test]
    fn a_square_is_placed_around_the_vehicle() {
        let mut missions = make_mission_client();
        let mut session = make_session(make_telemetry());
        let header = MavHeader {
            system_id: 1,
            component_id: 1,
            sequence: 0,
        };
        for step in positioned() {
            if let Step::Receive(message) = step {
                session.receive(&header, &message, Instant::now());
            }
        }
        let square = MissionRequest::Square {
            side_m: 40.0,
            altitude_m: 15.0,
        };

        let Ok(Started::Transfer(output)) =
            start_mission(square, session.as_ref(), missions.as_mut(), Instant::now())
        else {
            panic!("expected an upload");
        };

        assert!(matches!(&output.send[..], [MavMessage::MISSION_COUNT(count)] if count.count == 7));
    }

    #[test]
    fn a_reached_item_is_announced_once() {
        use mavlink::dialects::ardupilotmega::MISSION_ITEM_REACHED_DATA;
        let reached = || {
            Step::Receive(MavMessage::MISSION_ITEM_REACHED(
                MISSION_ITEM_REACHED_DATA { seq: 2 },
            ))
        };
        let ran = run_script(&[], vec![heartbeat(), reached(), reached()], false);

        assert_eq!(ran.printed.matches("reached mission item 2").count(), 1);
    }

    #[test]
    fn a_movement_is_refused_unless_flying_in_guided() {
        let ran = run_script(&["move north 3"], vec![heartbeat()], false);

        assert!(ran.printed.contains("needs GUIDED mode"), "{}", ran.printed);
    }

    /// Learns a flying state in GUIDED on one connection, then types `line` on the next and plays
    /// `script` there. `sent` and `printed` are from the second connection.
    fn fly_then_type(line: &str, script: Vec<Step>) -> Ran {
        use mavlink::dialects::ardupilotmega::GLOBAL_POSITION_INT_DATA;
        let flying = Step::Receive(MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED,
            custom_mode: 4,
            ..Default::default()
        }));
        let airborne = Step::Receive(MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
            relative_alt: 10_000,
            ..Default::default()
        }));
        let (sender, input) = mpsc::channel();
        let now = Cell::new(Instant::now());
        let mut parts = parts();
        let mut connect = |script: Vec<Step>| {
            let mut stream = FakeStream {
                script: script.into(),
                unread: VecDeque::new(),
                now: &now,
                written: Vec::new(),
                fail_writes: false,
            };
            let mut printed = Vec::new();
            let error = run(
                make_link(&mut stream).as_mut(),
                &mut parts,
                &input,
                || now.get(),
                &mut printed,
            )
            .expect_err("run only ends with an error");
            let mut decoder = make_link(io::Cursor::new(stream.written));
            let mut sent = Vec::new();
            while let Ok(received) = decoder.receive() {
                sent.extend(received.map(|(_, message)| message));
            }
            (error, printed, sent)
        };
        connect(vec![flying, airborne]);
        sender.send(line.to_string()).expect("open");
        let (error, printed, sent) = connect(script);
        Ran {
            error,
            printed: String::from_utf8(printed).expect("text"),
            sent,
            parts,
        }
    }

    #[test]
    fn a_movement_while_flying_is_sent() {
        let ran = fly_then_type("move north 3", vec![Step::Wait(Duration::ZERO)]);

        assert!(ran.printed.contains("sent move north 3"), "{}", ran.printed);
        assert!(ran.parts.movement.moving());
    }

    #[test]
    fn a_velocity_is_resent_to_the_vehicle_until_its_time_is_up() {
        let velocities = |ran: &Ran| {
            ran.sent
                .iter()
                .filter_map(|message| match message {
                    MavMessage::SET_POSITION_TARGET_LOCAL_NED(data) => Some(data.vx),
                    _ => None,
                })
                .collect::<Vec<_>>()
        };

        // Sent when typed, and again once the resend period has passed.
        let ran = fly_then_type(
            "move north 3 10",
            vec![
                Step::Wait(Duration::ZERO),
                Step::Wait(Duration::from_millis(600)),
            ],
        );
        assert_eq!(velocities(&ran), [3.0, 3.0]);

        // Past its 1 s, the movement ends with a velocity of zero.
        let ran = fly_then_type(
            "move north 3 1",
            vec![
                Step::Wait(Duration::ZERO),
                Step::Wait(Duration::from_millis(1100)),
            ],
        );
        assert_eq!(velocities(&ran), [3.0, 0.0]);
        assert!(!ran.parts.movement.moving());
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
        let mut parts = parts();
        parts
            .commands
            .submit(target, Command::arm(), Instant::now());
        parts
            .commands
            .submit(target, Command::land(), Instant::now());
        parts.missions.download(target, Instant::now());
        let mut printed = Vec::new();

        abandon(&mut parts, &mut printed).expect("write to memory");

        assert_eq!(
            printed,
            b"arm: cancelled\nland: cancelled\nmission download: cancelled\n"
        );
        assert!(!parts.missions.busy());
    }
}
