//! The MAVLink [`Vehicle`]: joins the link, session, command, mission and movement parts.

use std::io;
use std::time::Instant;

use mavlink::MavHeader;
use mavlink::dialects::ardupilotmega::{MavMessage, MavSeverity};

use crate::ardupilot::command::{CommandClient, Target};
use crate::ardupilot::link::{Link, make_link};
use crate::ardupilot::mission::MissionClient;
use crate::ardupilot::movement::MovementClient;
use crate::ardupilot::session::{LinkChange, Session};
use crate::ardupilot::{command, mission};
use crate::vehicle::{
    ByteStream, Command, CommandKind, Event, FlightMode, MissionEvent, MissionRequest, Movement,
    Refusal, RequestError, Square, Vehicle, VehicleState,
};

const AUTOPILOT_COMPONENT: u8 = 1;

pub(super) struct VehicleImpl {
    /// `None` between connections.
    link: Option<Box<dyn Link>>,
    session: Box<dyn Session>,
    commands: Box<dyn CommandClient>,
    missions: Box<dyn MissionClient>,
    movement: Box<dyn MovementClient>,
}

impl VehicleImpl {
    pub(super) fn new(
        session: Box<dyn Session>,
        commands: Box<dyn CommandClient>,
        missions: Box<dyn MissionClient>,
        movement: Box<dyn MovementClient>,
    ) -> Self {
        Self {
            link: None,
            session,
            commands,
            missions,
            movement,
        }
    }

    fn link(&mut self) -> io::Result<&mut dyn Link> {
        match &mut self.link {
            Some(link) => Ok(link.as_mut()),
            None => Err(io::ErrorKind::NotConnected.into()),
        }
    }

    fn send(&mut self, messages: &[MavMessage]) -> io::Result<()> {
        for message in messages {
            self.link()?.send(message)?;
        }
        Ok(())
    }

    /// Reports the commands the command client has finished, then sends its messages. That order,
    /// so that a failed send doesn't lose what has already happened.
    fn apply(&mut self, output: command::Output, events: &mut Vec<Event>) -> io::Result<()> {
        report(output.done, events);
        self.send(&output.send)
    }

    fn apply_mission(
        &mut self,
        output: mission::Output,
        events: &mut Vec<Event>,
    ) -> io::Result<()> {
        report_mission(output.events, events);
        self.send(&output.send)
    }

    /// Ends whatever the vehicle is doing. A velocity of zero does it in GUIDED; anywhere else, or
    /// with commands still on their way that could start it moving, it takes the BRAKE mode.
    fn stop(&mut self, target: Target, now: Instant, events: &mut Vec<Event>) -> io::Result<()> {
        let state = self.session.telemetry().state();
        let zero_velocity_is_enough = self.session.telemetry().link_ok(now)
            && !self.commands.busy()
            && (state.mode == FlightMode::Guided || !state.armed);
        if zero_velocity_is_enough {
            let messages = self
                .movement
                .start(Movement::Stop, target, state, now)
                .unwrap_or_default();
            return self.send(&messages);
        }
        self.movement.cancel();
        events.push(Event::Braking);
        let brake = Command::set_mode(FlightMode::Brake);
        let output = self.commands.submit(target, brake, now);
        self.apply(output, events)
    }

    fn cancel_movement(&mut self, events: &mut Vec<Event>) {
        if self.movement.cancel() {
            events.push(Event::MoveCancelled);
        }
    }

    /// Who to address. Nothing is sent to a vehicle not heard on this connection, except what
    /// makes it safer: that goes to the one last followed, as the vehicle may hear this station
    /// when this station can't hear it. Any other system ignores a command that isn't for it.
    fn target(&self, urgent: bool) -> Option<Target> {
        let telemetry = self.session.telemetry();
        let system = if urgent {
            telemetry.last_target()?
        } else {
            telemetry.target()?
        };
        Some(Target {
            system,
            component: AUTOPILOT_COMPONENT,
        })
    }
}

impl Vehicle for VehicleImpl {
    fn connected(&mut self, stream: Box<dyn ByteStream>) {
        self.link = Some(make_link(stream));
        self.session.reconnected();
    }

    fn poll(
        &mut self,
        clock: &mut dyn FnMut() -> Instant,
        events: &mut Vec<Event>,
    ) -> io::Result<()> {
        if let Some((header, message)) = self.link()?.receive()? {
            let now = clock();
            let reached_before = self.session.telemetry().state().mission_reached;
            let ignored = self.session.receive(&header, &message, now);
            events.extend(ignored.map(Event::Ignored));
            let reached = self.session.telemetry().state().mission_reached;
            if reached != reached_before
                && let Some(item) = reached
            {
                events.push(Event::ItemReached(item));
            }
            let target = self.session.telemetry().target();
            events.extend(warning(&header, &message, target).map(Event::Warning));
            let output = self.commands.handle(&header, &message, now);
            self.apply(output, events)?;
            let output = self.missions.handle(&header, &message, now);
            self.apply_mission(output, events)?;
        }

        let now = clock();
        let tick = self.session.tick(now);
        match tick.link {
            Some(LinkChange::Up) => events.push(Event::LinkUp),
            Some(LinkChange::Down) => events.push(Event::LinkLost),
            None => {}
        }
        self.send(&tick.send)?;

        let output = self.commands.tick(now);
        self.apply(output, events)?;
        let output = self.missions.tick(now);
        self.apply_mission(output, events)?;
        let link_ok = self.session.telemetry().link_ok(now);
        let was_moving = self.movement.moving();
        let resend = self
            .movement
            .tick(self.session.telemetry().state(), link_ok, now);
        // A movement that finishes sends a stop; one given up sends nothing.
        if was_moving && !self.movement.moving() && resend.is_empty() {
            events.push(Event::MoveCancelled);
        }
        self.send(&resend)
    }

    fn command(
        &mut self,
        command: Command,
        now: Instant,
        events: &mut Vec<Event>,
    ) -> Result<(), RequestError> {
        let Some(target) = self.target(command.is_urgent()) else {
            return Err(Refusal::NoVehicle.into());
        };
        if takes_over(command) {
            self.cancel_movement(events);
        }
        let output = self.commands.submit(target, command, now);
        Ok(self.apply(output, events)?)
    }

    fn fly(
        &mut self,
        movement: Movement,
        now: Instant,
        events: &mut Vec<Event>,
    ) -> Result<(), RequestError> {
        let Some(target) = self.target(movement == Movement::Stop) else {
            return Err(Refusal::NoVehicle.into());
        };
        if movement == Movement::Stop {
            return Ok(self.stop(target, now, events)?);
        }
        let state = self.session.telemetry().state();
        let messages = self.movement.start(movement, target, state, now)?;
        Ok(self.send(&messages)?)
    }

    fn mission(
        &mut self,
        request: MissionRequest,
        now: Instant,
        events: &mut Vec<Event>,
    ) -> Result<(), RequestError> {
        let Some(target) = self.target(false) else {
            return Err(Refusal::NoVehicle.into());
        };
        if self.missions.busy() {
            return Err(Refusal::TransferInProgress.into());
        }
        let state = self.session.telemetry().state();
        match request {
            MissionRequest::Square(Square { side_m, altitude_m }) => {
                let Some(position) = state.position.filter(|_| state.has_3d_fix) else {
                    return Err(Refusal::NoGpsFix.into());
                };
                let items = mission::square(
                    position.latitude_deg,
                    position.longitude_deg,
                    side_m,
                    altitude_m,
                );
                let output = self.missions.upload(target, items, now);
                self.apply_mission(output, events)?;
            }
            MissionRequest::Show => {
                let output = self.missions.download(target, now);
                self.apply_mission(output, events)?;
            }
            MissionRequest::Fly => {
                if self.missions.unverified() {
                    return Err(Refusal::UnverifiedMission.into());
                }
                let steps = fly_mission(state);
                self.cancel_movement(events);
                let output = self.commands.submit_sequence(target, steps, now);
                self.apply(output, events)?;
            }
        }
        Ok(())
    }

    fn state(&self) -> &VehicleState {
        self.session.telemetry().state()
    }

    fn link_ok(&self, now: Instant) -> bool {
        self.session.telemetry().link_ok(now)
    }

    fn disconnected(&mut self, events: &mut Vec<Event>) {
        self.link = None;
        if self.session.disconnected().is_some() {
            events.push(Event::LinkLost);
        }
        self.cancel_movement(events);
        report(self.commands.cancel_all().done, events);
        report_mission(self.missions.cancel().events, events);
    }
}

/// True for a command after which the vehicle mustn't go on being told to move. A change of speed
/// or heading, say, leaves a movement as it is.
fn takes_over(command: Command) -> bool {
    matches!(
        command.kind(),
        CommandKind::SetMode(_)
            | CommandKind::Land
            | CommandKind::Takeoff { .. }
            | CommandKind::Disarm
            | CommandKind::Pause
            | CommandKind::MissionStart
    )
}

/// The text of a status message from the followed autopilot, if it is a warning or worse. A long
/// message arrives in pieces, which are shown one after another.
fn warning(header: &MavHeader, message: &MavMessage, target: Option<u8>) -> Option<String> {
    let MavMessage::STATUSTEXT(data) = message else {
        return None;
    };
    // Lower numbers are more severe.
    let serious = data.severity as u32 <= MavSeverity::MAV_SEVERITY_WARNING as u32;
    let from_autopilot = target.map(u32::from) == Some(header.system_id)
        && header.component_id == AUTOPILOT_COMPONENT;
    if !(serious && from_autopilot) {
        return None;
    }
    data.text.to_str().ok().map(str::to_string)
}

fn report(done: Vec<command::Report>, events: &mut Vec<Event>) {
    events.extend(done.into_iter().map(|report| Event::CommandFinished {
        command: report.command,
        outcome: report.outcome,
    }));
}

fn report_mission(finished: Vec<mission::Event>, events: &mut Vec<Event>) {
    let results = finished.into_iter().map(MissionEvent::from);
    events.extend(results.map(Event::Mission));
}

/// The steps to fly the uploaded mission: GUIDED and arm if needed, then AUTO and start.
fn fly_mission(state: &VehicleState) -> Vec<Command> {
    let mut steps = Vec::new();
    if !state.armed {
        if state.mode != FlightMode::Guided {
            steps.push(Command::set_mode(FlightMode::Guided));
        }
        steps.push(Command::arm());
    }
    steps.push(Command::set_mode(FlightMode::Auto));
    steps.push(Command::mission_start());
    steps
}

#[cfg(test)]
mod tests {
    //! The station driving this vehicle, with only the byte stream and the clock faked.

    use super::*;
    use crate::ardupilot::command::{ACK_TIMEOUT, make_command_client};
    use crate::ardupilot::make_vehicle;
    use crate::ardupilot::mission;
    use crate::ardupilot::mission::{Event as MissionEvent, MissionItem};
    use crate::ardupilot::movement::make_movement_client;
    use crate::ardupilot::session::make_session;
    use crate::ardupilot::telemetry::{LINK_TIMEOUT, make_telemetry};
    use crate::console::{HELP, parse_line};
    use crate::station::{Input, StateObserver, Station};
    use crate::vehicle::Outcome;
    use mavlink::dialects::ardupilotmega::{
        COMMAND_ACK_DATA, HEARTBEAT_DATA, MavAutopilot, MavCmd, MavModeFlag, MavResult, MavType,
        STATUSTEXT_DATA,
    };
    use std::cell::{Cell, RefCell};
    use std::collections::VecDeque;
    use std::io::{Read, Write};
    use std::rc::Rc;
    use std::sync::mpsc::{self, Receiver, Sender};
    use std::time::Duration;

    /// What the next read does.
    #[allow(clippy::large_enum_variant)] // a few short-lived test values
    enum Step {
        Receive(MavMessage),
        /// A read timeout, after this much time has passed.
        Wait(Duration),
        /// A read timeout, during which the operator types this line.
        Type(&'static str),
    }

    /// Plays the script, then reports the connection closed.
    struct FakeStream {
        script: VecDeque<Step>,
        unread: VecDeque<u8>,
        now: Rc<Cell<Instant>>,
        written: Rc<RefCell<Vec<u8>>>,
        fail_writes: bool,
        keyboard: Sender<Input>,
    }

    impl Read for FakeStream {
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
                    Some(Step::Type(line)) => {
                        self.keyboard
                            .send(parse_line(line))
                            .expect("receiver is alive");
                        return Err(io::ErrorKind::WouldBlock.into());
                    }
                    None => return Ok(0),
                }
            }
            self.unread.read(buffer)
        }
    }

    impl Write for FakeStream {
        fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
            if self.fail_writes {
                return Err(io::ErrorKind::BrokenPipe.into());
            }
            self.written.borrow_mut().extend_from_slice(bytes);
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
        station: Station,
    }

    /// Stands in for the mission client: answers the first message it is given with `on_message`.
    struct FakeMissionClient {
        on_message: Option<mission::Output>,
    }

    impl MissionClient for FakeMissionClient {
        fn busy(&self) -> bool {
            false
        }

        fn unverified(&self) -> bool {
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

    fn station_of(vehicle: Box<dyn Vehicle>) -> Station {
        Station {
            vehicle,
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

    /// One connection that plays `script`: how it ended, what was printed and what was sent.
    fn connect(
        station: &mut Station,
        (keyboard, input): (&Sender<Input>, &Receiver<Input>),
        now: &Rc<Cell<Instant>>,
        script: Vec<Step>,
        fail_writes: bool,
    ) -> (io::Error, String, Vec<MavMessage>) {
        let written = Rc::new(RefCell::new(Vec::new()));
        let stream = FakeStream {
            script: script.into(),
            unread: VecDeque::new(),
            now: Rc::clone(now),
            written: Rc::clone(&written),
            fail_writes,
            keyboard: keyboard.clone(),
        };
        let mut printed = Vec::new();
        let error = station
            .run(Box::new(stream), input, || now.get(), &mut printed)
            .expect_err("run only ends with an error");

        let mut decoder = make_link(io::Cursor::new(written.take()));
        let mut sent = Vec::new();
        while let Ok(received) = decoder.receive() {
            sent.extend(received.map(|(_, message)| message));
        }
        (error, String::from_utf8(printed).expect("text"), sent)
    }

    fn run_script(typed: &[&str], script: Vec<Step>, fail_writes: bool) -> Ran {
        run_station(typed, script, fail_writes, station_of(make_vehicle()))
    }

    fn run_station(
        typed: &[&str],
        script: Vec<Step>,
        fail_writes: bool,
        mut station: Station,
    ) -> Ran {
        let (sender, input) = mpsc::channel();
        for line in typed {
            sender.send(parse_line(line)).expect("receiver is alive");
        }
        let now = Rc::new(Cell::new(Instant::now()));
        let (error, printed, sent) =
            connect(&mut station, (&sender, &input), &now, script, fail_writes);
        Ran {
            error,
            printed,
            sent,
            station,
        }
    }

    /// Plays `learn`, then types `line` and plays `script`, all on one connection.
    fn learn_then_type(mut learn: Vec<Step>, line: &'static str, script: Vec<Step>) -> Ran {
        learn.push(Step::Type(line));
        learn.extend(script);
        run_script(&[], learn, false)
    }

    fn heartbeat() -> Step {
        Step::Receive(MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            mavtype: MavType::MAV_TYPE_QUADROTOR,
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

    fn status_text(severity: MavSeverity, text: &str) -> MavMessage {
        MavMessage::STATUSTEXT(STATUSTEXT_DATA {
            severity,
            text: text.into(),
        })
    }

    #[test]
    fn the_reason_the_autopilot_gives_for_refusing_is_shown() {
        let reason = status_text(MavSeverity::MAV_SEVERITY_CRITICAL, "PreArm: not ready");
        let chatter = status_text(MavSeverity::MAV_SEVERITY_INFO, "just saying");

        let ran = run_script(
            &[],
            vec![heartbeat(), Step::Receive(reason), Step::Receive(chatter)],
            false,
        );

        assert!(
            ran.printed.contains("vehicle: PreArm: not ready\n"),
            "{}",
            ran.printed
        );
        assert!(!ran.printed.contains("just saying"), "{}", ran.printed);
    }

    #[test]
    fn warnings_are_only_taken_from_the_followed_autopilot() {
        let message = status_text(MavSeverity::MAV_SEVERITY_WARNING, "low battery");
        let from = |system_id, component_id| MavHeader {
            system_id,
            component_id,
            sequence: 0,
        };

        assert_eq!(
            warning(&from(1, 1), &message, Some(1)).as_deref(),
            Some("low battery")
        );
        assert_eq!(warning(&from(2, 1), &message, Some(1)), None);
        assert_eq!(warning(&from(1, 2), &message, Some(1)), None);
        assert_eq!(warning(&from(1, 1), &message, None), None);
    }

    #[test]
    fn events_from_the_mission_client_are_printed() {
        let vehicle = VehicleImpl::new(
            make_session(make_telemetry()),
            make_command_client(),
            make_fake_mission_client(mission::Output {
                send: Vec::new(),
                events: vec![MissionEvent::Verified(3)],
            }),
            make_movement_client(),
        );

        let ran = run_station(&[], vec![heartbeat()], false, station_of(Box::new(vehicle)));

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
        let mut station = station_of(make_vehicle());
        station.on_state = Some(observer);

        run_station(&[], vec![heartbeat()], false, station);

        let seen = seen.borrow();
        assert!(seen.contains(&(false, true)), "{seen:?}");
        // The last word, once the connection has gone, is that there is no link.
        assert_eq!(seen.last(), Some(&(false, false)));
    }

    #[test]
    fn a_vehicle_heartbeat_brings_the_link_up() {
        let ran = run_script(&[], vec![heartbeat()], false);

        assert!(ran.printed.starts_with("LINK OK\n"), "{:?}", ran.printed);
        assert!(
            ran.sent
                .iter()
                .any(|message| matches!(message, MavMessage::HEARTBEAT(_)))
        );
        assert_eq!(ran.error.kind(), io::ErrorKind::UnexpectedEof);
    }

    #[test]
    fn silence_loses_the_link() {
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
        assert!(!ran.printed.contains("cancelled"), "{}", ran.printed);
    }

    #[test]
    fn an_unanswered_command_is_sent_again() {
        let ran = run_script(&["arm"], vec![heartbeat(), Step::Wait(ACK_TIMEOUT)], false);

        assert_eq!(ran.commands().len(), 2);
        assert!(ran.printed.contains("arm: abandoned"), "{}", ran.printed);
    }

    #[test]
    fn land_typed_after_mission_fly_goes_before_the_rest_of_it() {
        let set_mode = MavCmd::MAV_CMD_DO_SET_MODE;
        let ran = run_script(
            &["mission fly", "land"],
            vec![
                heartbeat(),
                accepted(set_mode),
                accepted(MavCmd::MAV_CMD_NAV_LAND),
            ],
            false,
        );

        assert_eq!(ran.commands(), [set_mode, MavCmd::MAV_CMD_NAV_LAND]);
        assert!(ran.printed.contains("land: accepted"), "{}", ran.printed);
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
        assert!(!ran.printed.contains("cancelled"), "{}", ran.printed);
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
        assert_eq!(ran.printed.matches(": abandoned").count(), 1);
        assert_eq!(ran.printed.matches(": cancelled").count(), 3);
    }

    #[test]
    fn a_square_is_placed_around_the_vehicle() {
        let ran = learn_then_type(
            positioned(),
            "mission square",
            vec![Step::Wait(Duration::ZERO)],
        );

        let counted: Vec<u16> = ran
            .sent
            .iter()
            .filter_map(|message| match message {
                MavMessage::MISSION_COUNT(data) => Some(data.count),
                _ => None,
            })
            .collect();
        assert_eq!(counted, [7]);
    }

    #[test]
    fn a_mission_that_was_not_verified_is_not_flown() {
        let mut script = positioned();
        script.extend([Step::Type("mission square")]);
        // The vehicle turns the upload down.
        script.push(Step::Receive(MavMessage::MISSION_ACK(
            mavlink::dialects::ardupilotmega::MISSION_ACK_DATA {
                mavtype: mavlink::dialects::ardupilotmega::MavMissionResult::MAV_MISSION_NO_SPACE,
                ..Default::default()
            },
        )));
        script.push(Step::Type("mission fly"));
        let ran = run_script(&[], script, false);

        assert!(ran.printed.contains("not flying"), "{}", ran.printed);
        assert!(ran.commands().is_empty(), "{:?}", ran.commands());
    }

    #[test]
    fn a_mission_is_flown_with_only_the_steps_still_needed() {
        let labels = |armed, mode| {
            let state = VehicleState {
                armed,
                mode,
                ..Default::default()
            };
            fly_mission(&state)
                .iter()
                .map(Command::label)
                .collect::<Vec<_>>()
        };
        assert_eq!(
            labels(false, FlightMode::Stabilize),
            ["mode GUIDED", "arm", "mode AUTO", "mission start"]
        );
        assert_eq!(
            labels(false, FlightMode::Guided),
            ["arm", "mode AUTO", "mission start"]
        );
        assert_eq!(
            labels(true, FlightMode::Loiter),
            ["mode AUTO", "mission start"]
        );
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

    /// Types `line` at a vehicle already flying in GUIDED.
    fn fly_then_type(line: &'static str, script: Vec<Step>) -> Ran {
        use mavlink::dialects::ardupilotmega::GLOBAL_POSITION_INT_DATA;
        let flying = Step::Receive(MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED,
            custom_mode: 4,
            ..Default::default()
        }));
        let airborne = Step::Receive(MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
            relative_alt: 10_000,
            ..Default::default()
        }));
        learn_then_type(vec![flying, airborne], line, script)
    }

    #[test]
    fn a_movement_while_flying_is_sent() {
        let ran = fly_then_type("move north 3", vec![Step::Wait(Duration::ZERO)]);

        assert!(ran.printed.contains("sent move north 3"), "{}", ran.printed);
        assert!(
            ran.sent
                .iter()
                .any(|message| matches!(message, MavMessage::SET_POSITION_TARGET_LOCAL_NED(_)))
        );
    }

    #[test]
    fn stop_in_guided_is_a_velocity_of_zero() {
        let ran = fly_then_type("stop", vec![Step::Wait(Duration::ZERO)]);

        assert!(ran.commands().is_empty(), "{:?}", ran.commands());
        assert!(ran.sent.iter().any(|message| matches!(
            message,
            MavMessage::SET_POSITION_TARGET_LOCAL_NED(data) if data.vx == 0.0
        )));
    }

    #[test]
    fn stop_outside_guided_brakes_and_drops_a_waiting_mission() {
        let set_mode = MavCmd::MAV_CMD_DO_SET_MODE;
        let ran = run_script(&["mission fly", "stop"], vec![heartbeat()], false);

        // GUIDED for the mission, then BRAKE: nothing else of the mission follows.
        assert_eq!(ran.commands(), [set_mode, set_mode]);
        assert!(ran.printed.contains("stopping with BRAKE mode"));
        assert!(
            ran.printed.contains("mission start: cancelled"),
            "{}",
            ran.printed
        );
    }

    /// How many velocities are sent after typing `line` during a move.
    fn velocities_while_moving_and_typing(line: &'static str) -> (usize, String) {
        let ran = fly_then_type(
            "move north 3 10",
            vec![
                Step::Type(line),
                Step::Wait(Duration::from_millis(600)),
                Step::Wait(Duration::from_millis(600)),
            ],
        );
        let velocities = ran
            .sent
            .iter()
            .filter(|m| matches!(m, MavMessage::SET_POSITION_TARGET_LOCAL_NED(_)))
            .count();
        // What was printed while the connection was up; losing it cancels a move as well.
        let connected = ran.printed.split("LINK LOST").next().unwrap_or_default();
        (velocities, connected.to_string())
    }

    #[test]
    fn requests_that_leave_the_vehicle_alone_leave_a_move_running() {
        for line in ["mission show", "yaw 90", "speed 3", "sethome", "arm"] {
            let (velocities, printed) = velocities_while_moving_and_typing(line);
            assert_eq!(velocities, 3, "{line}: {printed}");
            assert!(!printed.contains("move cancelled"), "{line}");
        }
    }

    #[test]
    fn a_command_that_takes_over_cancels_a_move_and_says_so() {
        for line in ["land", "pause", "loiter", "mission fly"] {
            let (velocities, printed) = velocities_while_moving_and_typing(line);
            assert_eq!(velocities, 1, "{line}: {printed}");
            assert!(printed.contains("move cancelled"), "{line}: {printed}");
        }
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
    }

    #[test]
    fn nothing_known_from_an_old_connection_is_acted_on() {
        let (sender, input) = mpsc::channel();
        let now = Rc::new(Cell::new(Instant::now()));
        let mut station = station_of(make_vehicle());
        let channel = (&sender, &input);
        let (_, first, _) = connect(&mut station, channel, &now, vec![heartbeat()], false);
        assert!(first.ends_with("LINK LOST\n"), "{first}");

        // Back ten minutes later, to a connection that has said nothing yet.
        now.set(now.get() + Duration::from_secs(600));
        let silent = vec![Step::Type("arm"), Step::Type("mission square")];
        let (_, printed, sent) = connect(&mut station, channel, &now, silent, false);

        assert_eq!(printed.matches("no vehicle yet").count(), 2, "{printed}");
        assert!(!printed.contains("LINK"), "{printed}");
        assert!(
            sent.iter()
                .all(|message| matches!(message, MavMessage::HEARTBEAT(_)))
        );
    }

    #[test]
    fn only_safety_commands_go_to_a_vehicle_not_yet_heard_again() {
        let (sender, input) = mpsc::channel();
        let now = Rc::new(Cell::new(Instant::now()));
        let mut station = station_of(make_vehicle());
        let channel = (&sender, &input);
        connect(&mut station, channel, &now, vec![heartbeat()], false);

        let silent = vec![
            Step::Type("takeoff 10"),
            Step::Type("land"),
            Step::Type("stop"),
        ];
        let (_, printed, sent) = connect(&mut station, channel, &now, silent, false);

        assert_eq!(printed.matches("no vehicle yet").count(), 1, "{printed}");
        let commands: Vec<_> = sent
            .iter()
            .filter_map(|message| match message {
                MavMessage::COMMAND_LONG(data) => Some((data.command, data.target_system)),
                _ => None,
            })
            .collect();
        assert_eq!(
            commands,
            [
                (MavCmd::MAV_CMD_NAV_LAND, 1),
                (MavCmd::MAV_CMD_DO_SET_MODE, 1)
            ]
        );
    }

    #[test]
    fn a_result_is_reported_even_if_the_next_send_fails() {
        let mut vehicle = VehicleImpl::new(
            make_session(make_telemetry()),
            make_command_client(),
            mission::make_mission_client(),
            make_movement_client(),
        );
        // No connection, so the send fails, as it would on a broken one.
        let output = command::Output {
            send: vec![MavMessage::HEARTBEAT(Default::default())],
            done: vec![command::Report {
                command: Command::arm(),
                outcome: Outcome::Accepted,
                attempts: 1,
            }],
        };
        let mut events = Vec::new();

        assert!(vehicle.apply(output, &mut events).is_err());
        assert_eq!(events.len(), 1, "{events:?}");
    }

    #[test]
    fn a_connection_silent_for_too_long_is_given_up() {
        let quiet = Duration::from_secs(14);
        let ran = run_script(
            &[],
            vec![heartbeat(), Step::Wait(quiet), Step::Wait(quiet)],
            false,
        );
        assert_eq!(ran.error.kind(), io::ErrorKind::TimedOut);

        // One that never says anything is given up too.
        let ran = run_script(&[], vec![Step::Wait(quiet), Step::Wait(quiet)], false);
        assert_eq!(ran.error.kind(), io::ErrorKind::TimedOut);
    }

    #[test]
    fn a_failed_write_ends_the_connection() {
        let ran = run_script(&[], vec![heartbeat()], true);

        assert_eq!(ran.error.kind(), io::ErrorKind::BrokenPipe);
    }

    #[test]
    fn abandoning_cancels_and_reports_every_command() {
        let typed = ["arm", "takeoff 10", "mission show"];
        let mut ran = run_script(&typed, vec![heartbeat()], false);

        let ended = "takeoff to 10 m: cancelled\nmission download: cancelled\n";
        assert!(ran.printed.contains("arm: abandoned"), "{}", ran.printed);
        assert!(ran.printed.ends_with(ended), "{}", ran.printed);

        let (sender, input) = mpsc::channel();
        let now = Rc::new(Cell::new(Instant::now()));
        let channel = (&sender, &input);
        let (_, printed, _) = connect(&mut ran.station, channel, &now, Vec::new(), false);
        assert!(!printed.contains("cancelled"), "nothing is left: {printed}");
    }
}
