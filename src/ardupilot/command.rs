//! The MAVLink command protocol (<https://mavlink.io/en/services/command.html>): send one
//! COMMAND_LONG at a time and track it until its COMMAND_ACK. No I/O, time passed in.
//!
//! Rules:
//! - one command is in flight; later ones queue in order
//! - except an urgent one (land, disarm, RTL, brake): it drops everything else and is sent at once
//! - no ACK within `ACK_TIMEOUT`: resend with `confirmation` incremented, up to `MAX_ATTEMPTS`
//!   transmissions, then `TimedOut`
//! - `MAV_RESULT_IN_PROGRESS`: wait `IN_PROGRESS_TIMEOUT` for the final result before resending
//! - an ACK counts only if both the command id and the sender's system id match
//! - an ACK has no serial number, so for `LATE_ACK_WINDOW` after a command ends with sends still
//!   unanswered, that many ACKs with its id are taken to be its late ones and ignored. If they never
//!   come, the next such command is merely sent once more; it is never credited with another's answer
//! - fail-safe: if a step of a sequence ends any way but `Accepted`, the rest of that sequence is
//!   `Cancelled` and never sent. Commands submitted separately still run.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use crate::ardupilot::telemetry::mode_number;
use crate::vehicle::{Command, CommandKind, Outcome};
use mavlink::MavHeader;
use mavlink::dialects::ardupilotmega::{
    COMMAND_LONG_DATA, MavCmd, MavMessage, MavModeFlag, MavResult,
};

pub const ACK_TIMEOUT: Duration = Duration::from_millis(1500);
pub const MAX_ATTEMPTS: u8 = 3;
pub const IN_PROGRESS_TIMEOUT: Duration = Duration::from_secs(10);
pub const LATE_ACK_WINDOW: Duration = Duration::from_secs(3);

/// Who a command is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Target {
    pub system: u8,
    pub component: u8,
}

/// How one command ended.
#[derive(Debug, Clone, PartialEq)]
pub struct Report {
    pub command: Command,
    pub outcome: Outcome,
    /// Times it was transmitted: 0 if it was cancelled while still queued.
    pub attempts: u8,
}

/// What the caller should do after a call: messages to send, and commands that have finished.
#[derive(Debug, Default)]
pub struct Output {
    pub send: Vec<MavMessage>,
    pub done: Vec<Report>,
}

/// The MAV_CMD for a command and its 7 parameters; `params[0]` is MAVLink's param1.
fn encode(command: &Command) -> (MavCmd, [f32; 7]) {
    let with = |first: f32| [first, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    let none = [0.0; 7];
    match command.kind() {
        CommandKind::Arm => (MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, with(1.0)),
        CommandKind::Disarm => (MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, none),
        CommandKind::Takeoff { altitude_m } => (
            MavCmd::MAV_CMD_NAV_TAKEOFF,
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, altitude_m],
        ),
        CommandKind::Land => (MavCmd::MAV_CMD_NAV_LAND, none),
        CommandKind::SetMode(mode) => (
            MavCmd::MAV_CMD_DO_SET_MODE,
            [
                MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED.bits() as f32,
                mode_number(mode) as f32,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            ],
        ),
        // Ground speed (param1 = 1), throttle unchanged (param3 = -1).
        CommandKind::ChangeSpeed { metres_per_second } => (
            MavCmd::MAV_CMD_DO_CHANGE_SPEED,
            [1.0, metres_per_second, -1.0, 0.0, 0.0, 0.0, 0.0],
        ),
        // param4 = 0: an absolute heading.
        CommandKind::Yaw { heading_deg } => (MavCmd::MAV_CMD_CONDITION_YAW, with(heading_deg)),
        CommandKind::Pause => (MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, none),
        CommandKind::Resume => (MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, with(1.0)),
        // param1 = 1: the present position.
        CommandKind::SetHome => (MavCmd::MAV_CMD_DO_SET_HOME, with(1.0)),
        CommandKind::MissionStart => (MavCmd::MAV_CMD_MISSION_START, none),
    }
}

#[derive(Debug, Default)]
struct CommandClientImpl {
    /// The command in flight is at the front; the rest wait their turn.
    queue: VecDeque<PendingCommand>,
    next_sequence: u64,
    /// The ACKs that may still arrive for commands that have ended, and until when.
    late: Vec<(MavCmd, Instant)>,
}

#[derive(Debug)]
struct PendingCommand {
    target: Target,
    command: Command,
    sequence: u64,     // which submit_sequence call it came from
    attempts: u8,      // times sent so far
    deadline: Instant, // when to resend or give up
}

/// Sends commands one at a time and tracks each until it ends.
pub trait CommandClient {
    /// Queues one command, and sends it now if nothing is in flight. An urgent command drops the
    /// others and is always sent now.
    fn submit(&mut self, target: Target, command: Command, now: Instant) -> Output;

    /// Queues steps that depend on each other. An empty list does nothing.
    fn submit_sequence(&mut self, target: Target, steps: Vec<Command>, now: Instant) -> Output;

    /// Feed every received message. A matching COMMAND_ACK finishes the command in flight, and
    /// the next queued one is sent.
    fn handle(&mut self, header: &MavHeader, message: &MavMessage, now: Instant) -> Output;

    /// Call regularly: resends or times out the command in flight.
    fn tick(&mut self, now: Instant) -> Output;

    /// Ends everything: the command in flight as `Abandoned`, those queued as `Cancelled`.
    fn cancel_all(&mut self) -> Output;

    /// True while a command is in flight or waiting.
    fn busy(&self) -> bool;

    /// Commands in flight or queued.
    #[cfg(test)]
    fn pending(&self) -> usize;
}

pub fn make_command_client() -> Box<dyn CommandClient> {
    Box::new(CommandClientImpl::default())
}

impl CommandClient for CommandClientImpl {
    fn submit(&mut self, target: Target, command: Command, now: Instant) -> Output {
        if !command.is_urgent() {
            return self.submit_sequence(target, vec![command], now);
        }
        if let Some(front) = self.queue.front() {
            let unanswered = front.attempts;
            self.expect_late(front.command, unanswered, now);
        }
        let mut output = self.drop_all();
        output.send = self.submit_sequence(target, vec![command], now).send;
        output
    }

    fn submit_sequence(&mut self, target: Target, steps: Vec<Command>, now: Instant) -> Output {
        if steps.is_empty() {
            return Output::default();
        }
        let was_idle = self.queue.is_empty();
        let sequence = self.next_sequence;
        self.next_sequence += 1;
        for step in steps {
            self.queue.push_back(PendingCommand {
                target,
                command: step,
                sequence,
                attempts: 0,
                deadline: now,
            });
        }
        if was_idle {
            return self.transmit(now);
        }
        Output::default()
    }

    fn handle(&mut self, header: &MavHeader, message: &MavMessage, now: Instant) -> Output {
        let MavMessage::COMMAND_ACK(ack) = message else {
            return Output::default();
        };

        self.late.retain(|(_, until)| now <= *until);
        if let Some(late) = self.late.iter().position(|(id, _)| *id == ack.command) {
            if ack.result != MavResult::MAV_RESULT_IN_PROGRESS {
                self.late.remove(late);
            }
            return Output::default();
        }

        let Some(front) = self.queue.front() else {
            return Output::default();
        };

        if ack.command != encode(&front.command).0
            || header.system_id != u32::from(front.target.system)
        {
            return Output::default(); // not the ACK we're waiting for
        }

        if ack.result == MavResult::MAV_RESULT_IN_PROGRESS {
            self.queue[0].deadline = now + IN_PROGRESS_TIMEOUT;
            return Output::default();
        }

        let outcome = match ack.result {
            MavResult::MAV_RESULT_ACCEPTED => Outcome::Accepted,
            MavResult::MAV_RESULT_DENIED => Outcome::Denied,
            MavResult::MAV_RESULT_TEMPORARILY_REJECTED => Outcome::TemporarilyRejected,
            MavResult::MAV_RESULT_UNSUPPORTED => Outcome::Unsupported,
            MavResult::MAV_RESULT_FAILED => Outcome::Failed,
            MavResult::MAV_RESULT_CANCELLED => Outcome::Cancelled,
            _ => Outcome::Failed,
        };
        // This answers one of the sends; the others may be answered yet.
        self.expect_late(front.command, front.attempts - 1, now);
        self.finish(outcome, now)
    }

    fn tick(&mut self, now: Instant) -> Output {
        let Some(front) = self.queue.front() else {
            return Output::default();
        };

        if now < front.deadline {
            return Output::default();
        }
        if front.attempts < MAX_ATTEMPTS {
            return self.transmit(now);
        }
        self.expect_late(front.command, front.attempts, now);
        self.finish(Outcome::TimedOut, now)
    }

    fn cancel_all(&mut self) -> Output {
        self.late.clear(); // nothing from this connection can arrive on another
        self.drop_all()
    }

    fn busy(&self) -> bool {
        !self.queue.is_empty()
    }

    #[cfg(test)]
    fn pending(&self) -> usize {
        self.queue.len()
    }
}

impl CommandClientImpl {
    fn expect_late(&mut self, command: Command, unanswered: u8, now: Instant) {
        let late = (encode(&command).0, now + LATE_ACK_WINDOW);
        self.late
            .extend(std::iter::repeat_n(late, usize::from(unanswered)));
    }

    /// Ends everything, in flight and queued.
    fn drop_all(&mut self) -> Output {
        let mut output = Output::default();
        while let Some(step) = self.queue.pop_front() {
            let outcome = if step.attempts == 0 {
                Outcome::Cancelled
            } else {
                Outcome::Abandoned
            };
            output.done.push(Report {
                command: step.command,
                outcome,
                attempts: step.attempts,
            });
        }
        output
    }

    /// Sends the command at the front of the queue, if there is one.
    fn transmit(&mut self, now: Instant) -> Output {
        let Some(pending) = self.queue.front_mut() else {
            return Output::default();
        };
        let (command, [param1, param2, param3, param4, param5, param6, param7]) =
            encode(&pending.command);
        let message = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            target_system: pending.target.system,
            target_component: pending.target.component,
            command,
            confirmation: pending.attempts, // 0 the first time
            param1,
            param2,
            param3,
            param4,
            param5,
            param6,
            param7,
        });
        pending.attempts += 1;
        pending.deadline = now + ACK_TIMEOUT;
        Output {
            send: vec![message],
            done: Vec::new(),
        }
    }

    /// Ends the command at the front of the queue and sends the next one.
    fn finish(&mut self, outcome: Outcome, now: Instant) -> Output {
        let Some(finished) = self.queue.pop_front() else {
            return Output::default();
        };

        let mut done = vec![Report {
            command: finished.command,
            outcome,
            attempts: finished.attempts,
        }];

        if outcome != Outcome::Accepted {
            while self
                .queue
                .front()
                .is_some_and(|next| next.sequence == finished.sequence)
            {
                if let Some(step) = self.queue.pop_front() {
                    done.push(Report {
                        command: step.command,
                        outcome: Outcome::Cancelled,
                        attempts: step.attempts,
                    });
                }
            }
        }

        let mut output = self.transmit(now);
        output.done = done;
        output
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vehicle::FlightMode;
    use mavlink::dialects::ardupilotmega::{
        COMMAND_ACK_DATA, COMMAND_LONG_DATA, MavModeFlag, MavResult,
    };

    const VEHICLE: Target = Target {
        system: 1,
        component: 1,
    };
    const ARM: MavCmd = MavCmd::MAV_CMD_COMPONENT_ARM_DISARM;
    const SET_MODE: MavCmd = MavCmd::MAV_CMD_DO_SET_MODE;
    const TAKEOFF: MavCmd = MavCmd::MAV_CMD_NAV_TAKEOFF;
    const ACCEPTED: MavResult = MavResult::MAV_RESULT_ACCEPTED;

    /// Drives a client with a fake clock, and records what it sends and reports.
    struct Harness {
        client: CommandClientImpl,
        start: Instant,
        now: Instant,
        sent: Vec<COMMAND_LONG_DATA>,
        done: Vec<Report>,
    }

    impl Harness {
        fn new() -> Self {
            let start = Instant::now();
            Self {
                client: CommandClientImpl::default(),
                start,
                now: start,
                sent: Vec::new(),
                done: Vec::new(),
            }
        }

        fn record(&mut self, output: Output) {
            for message in output.send {
                match message {
                    MavMessage::COMMAND_LONG(command) => self.sent.push(command),
                    other => panic!("unexpected message: {other:?}"),
                }
            }
            self.done.extend(output.done);
        }

        fn submit(&mut self, command: Command) {
            let output = self.client.submit(VEHICLE, command, self.now);
            self.record(output);
        }

        fn submit_sequence(&mut self, steps: Vec<Command>) {
            let output = self.client.submit_sequence(VEHICLE, steps, self.now);
            self.record(output);
        }

        fn ack_from(&mut self, system_id: u32, command: MavCmd, result: MavResult) {
            let header = MavHeader {
                system_id,
                component_id: 1,
                sequence: 0,
            };
            let message = MavMessage::COMMAND_ACK(COMMAND_ACK_DATA { command, result });
            let output = self.client.handle(&header, &message, self.now);
            self.record(output);
        }

        fn ack(&mut self, command: MavCmd, result: MavResult) {
            self.ack_from(u32::from(VEHICLE.system), command, result);
        }

        fn advance(&mut self, milliseconds: u64) {
            self.now += Duration::from_millis(milliseconds);
            let output = self.client.tick(self.now);
            self.record(output);
        }

        fn sent_ids(&self) -> Vec<MavCmd> {
            self.sent.iter().map(|command| command.command).collect()
        }

        fn outcomes(&self) -> Vec<Outcome> {
            self.done.iter().map(|report| report.outcome).collect()
        }
    }

    fn guided() -> Command {
        Command::set_mode(FlightMode::Guided)
    }

    #[test]
    fn builders_set_the_documented_parameters() {
        assert_eq!(encode(&Command::arm()).0, ARM);
        assert_eq!(encode(&Command::arm()).1[0], 1.0);
        assert_eq!(encode(&Command::disarm()).1[0], 0.0);

        let takeoff = Command::takeoff(15.0).expect("in range");
        assert_eq!(encode(&takeoff).0, TAKEOFF);
        assert_eq!(encode(&takeoff).1[6], 15.0);
        assert_eq!(takeoff.label(), "takeoff to 15 m");

        let mode = Command::set_mode(FlightMode::Rtl);
        assert_eq!(encode(&mode).0, SET_MODE);
        let custom = MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED.bits();
        assert_eq!(encode(&mode).1[0], f32::from(custom));
        assert_eq!(encode(&mode).1[1], 6.0);
        assert_eq!(mode.label(), "mode RTL");

        assert_eq!(
            encode(&Command::mission_start()).0,
            MavCmd::MAV_CMD_MISSION_START
        );
    }

    #[test]
    fn outcomes_read_as_text() {
        assert_eq!(Outcome::Accepted.to_string(), "accepted");
        assert_eq!(
            Outcome::TemporarilyRejected.to_string(),
            "temporarily rejected"
        );
        assert!(
            Outcome::TimedOut
                .to_string()
                .contains("may still have been executed")
        );
    }

    #[test]
    fn an_accepted_command_completes_after_one_transmission() {
        let mut test = Harness::new();
        test.submit(Command::arm());
        assert_eq!(test.sent_ids(), [ARM]);
        assert_eq!(test.sent[0].target_system, VEHICLE.system);
        assert_eq!(test.sent[0].target_component, VEHICLE.component);
        assert_eq!(test.sent[0].param1, 1.0);
        assert_eq!(test.sent[0].confirmation, 0);
        assert_eq!(test.client.pending(), 1);

        test.ack(ARM, ACCEPTED);
        assert_eq!(test.outcomes(), [Outcome::Accepted]);
        assert_eq!(test.done[0].attempts, 1);
        assert_eq!(test.client.pending(), 0);
    }

    #[test]
    fn each_vehicle_result_maps_to_an_outcome() {
        let cases = [
            (MavResult::MAV_RESULT_DENIED, Outcome::Denied),
            (MavResult::MAV_RESULT_FAILED, Outcome::Failed),
            (MavResult::MAV_RESULT_UNSUPPORTED, Outcome::Unsupported),
            (
                MavResult::MAV_RESULT_TEMPORARILY_REJECTED,
                Outcome::TemporarilyRejected,
            ),
            (MavResult::MAV_RESULT_CANCELLED, Outcome::Cancelled),
        ];
        for (result, outcome) in cases {
            let mut test = Harness::new();
            test.submit(Command::arm());
            test.ack(ARM, result);
            assert_eq!(test.outcomes(), [outcome], "{result:?}");
        }
    }

    #[test]
    fn acks_for_other_commands_or_from_other_systems_are_ignored() {
        let mut test = Harness::new();
        test.submit(Command::arm());
        test.ack(TAKEOFF, ACCEPTED);
        test.ack_from(2, ARM, ACCEPTED);
        assert!(test.done.is_empty());
        assert_eq!(test.client.pending(), 1);
    }

    #[test]
    fn a_lost_command_is_resent_then_times_out() {
        let mut test = Harness::new();
        test.submit(Command::arm());

        test.advance(1499);
        assert_eq!(test.sent.len(), 1, "not yet");
        test.advance(1);
        assert_eq!(test.sent.len(), 2);
        assert_eq!(test.sent[1].confirmation, 1);
        test.advance(1500);
        assert_eq!(test.sent.len(), 3);
        assert_eq!(test.sent[2].confirmation, 2);
        assert!(test.done.is_empty());

        test.advance(1500); // the third attempt is unanswered
        assert_eq!(test.sent.len(), 3);
        assert_eq!(test.outcomes(), [Outcome::TimedOut]);
        assert_eq!(test.done[0].attempts, MAX_ATTEMPTS);
        assert_eq!(test.now - test.start, ACK_TIMEOUT * 3);
    }

    #[test]
    fn a_late_ack_after_a_resend_still_completes_the_command() {
        let mut test = Harness::new();
        test.submit(Command::takeoff(10.0).expect("in range"));
        test.advance(1500);
        test.ack(TAKEOFF, ACCEPTED);
        assert_eq!(test.outcomes(), [Outcome::Accepted]);
        assert_eq!(test.done[0].attempts, 2);
    }

    #[test]
    fn in_progress_stops_resends_until_the_final_result() {
        let mut test = Harness::new();
        test.submit(Command::arm());
        test.ack(ARM, MavResult::MAV_RESULT_IN_PROGRESS);
        test.advance(5000); // well past the ACK timeout
        assert_eq!(test.sent.len(), 1);
        assert!(test.done.is_empty());

        test.ack(ARM, ACCEPTED);
        assert_eq!(test.outcomes(), [Outcome::Accepted]);
    }

    #[test]
    fn in_progress_with_no_final_result_resends_after_the_longer_timeout() {
        let mut test = Harness::new();
        test.submit(Command::arm());
        test.ack(ARM, MavResult::MAV_RESULT_IN_PROGRESS);
        test.advance(9999);
        assert_eq!(test.sent.len(), 1);
        test.advance(1);
        assert_eq!(test.sent.len(), 2);
        assert_eq!(test.now - test.start, IN_PROGRESS_TIMEOUT);
    }

    #[test]
    fn queued_commands_are_sent_one_at_a_time_in_order() {
        let mut test = Harness::new();
        test.submit(guided());
        test.submit(Command::arm());
        test.submit(Command::takeoff(10.0).expect("in range"));
        assert_eq!(test.sent_ids(), [SET_MODE]);

        test.ack(SET_MODE, ACCEPTED);
        assert_eq!(test.sent_ids(), [SET_MODE, ARM]);
        test.ack(ARM, ACCEPTED);
        assert_eq!(test.sent_ids(), [SET_MODE, ARM, TAKEOFF]);
        assert_eq!(test.sent[2].param7, 10.0);
    }

    #[test]
    fn a_sequence_runs_each_step_after_the_previous_is_accepted() {
        let mut test = Harness::new();
        test.submit_sequence(vec![
            guided(),
            Command::arm(),
            Command::takeoff(10.0).expect("in range"),
        ]);
        assert_eq!(test.sent_ids(), [SET_MODE]);

        test.ack(SET_MODE, ACCEPTED);
        test.ack(ARM, ACCEPTED);
        test.ack(TAKEOFF, ACCEPTED);
        assert_eq!(test.sent_ids(), [SET_MODE, ARM, TAKEOFF]);
        assert_eq!(test.outcomes(), [Outcome::Accepted; 3]);
        assert_eq!(test.client.pending(), 0);
    }

    #[test]
    fn a_failed_step_cancels_the_rest_of_its_sequence_unsent() {
        let mut test = Harness::new();
        test.submit_sequence(vec![
            guided(),
            Command::arm(),
            Command::takeoff(10.0).expect("in range"),
        ]);
        test.ack(SET_MODE, MavResult::MAV_RESULT_DENIED);

        assert_eq!(test.sent_ids(), [SET_MODE], "arm must never be sent");
        assert_eq!(
            test.outcomes(),
            [Outcome::Denied, Outcome::Cancelled, Outcome::Cancelled]
        );
        assert_eq!(test.done[1].command, Command::arm());
        assert_eq!(test.done[1].attempts, 0);
        assert_eq!(test.client.pending(), 0);
    }

    #[test]
    fn a_timed_out_step_also_cancels_the_rest_of_its_sequence() {
        let mut test = Harness::new();
        test.submit_sequence(vec![guided(), Command::arm()]);
        for _ in 0..3 {
            test.advance(1500);
        }
        assert_eq!(test.sent_ids(), [SET_MODE; 3]);
        assert_eq!(test.outcomes(), [Outcome::TimedOut, Outcome::Cancelled]);
    }

    #[test]
    fn a_failure_does_not_cancel_commands_submitted_separately() {
        let mut test = Harness::new();
        test.submit_sequence(vec![guided(), Command::arm()]);
        test.submit(Command::set_mode(FlightMode::Loiter));
        test.ack(SET_MODE, MavResult::MAV_RESULT_FAILED);

        assert_eq!(test.outcomes(), [Outcome::Failed, Outcome::Cancelled]);
        assert_eq!(test.sent_ids(), [SET_MODE, SET_MODE]);
        assert_eq!(test.sent[1].param2, 5.0, "LOITER is sent next");
        assert_eq!(test.client.pending(), 1);
    }

    #[test]
    fn cancel_all_stops_every_sequence() {
        let mut test = Harness::new();
        test.submit_sequence(vec![guided(), Command::arm()]);
        test.submit(Command::set_mode(FlightMode::Loiter));
        let output = test.client.cancel_all();
        test.record(output);

        assert_eq!(test.sent.len(), 1);
        assert_eq!(
            test.outcomes(),
            [Outcome::Abandoned, Outcome::Cancelled, Outcome::Cancelled]
        );
        assert_eq!(test.client.pending(), 0);
    }

    #[test]
    fn an_urgent_command_drops_the_others_and_is_sent_at_once() {
        for urgent in [
            Command::land(),
            Command::disarm(),
            Command::set_mode(FlightMode::Rtl),
            Command::set_mode(FlightMode::Brake),
        ] {
            let mut test = Harness::new();
            test.submit_sequence(vec![guided(), Command::arm(), Command::mission_start()]);
            test.submit(urgent);

            assert_eq!(test.sent.len(), 2, "{}", urgent.label());
            assert_eq!(test.sent[1].command, encode(&urgent).0);
            assert_eq!(
                test.outcomes(),
                [Outcome::Abandoned, Outcome::Cancelled, Outcome::Cancelled]
            );
            assert_eq!(test.client.pending(), 1);
        }
    }

    #[test]
    fn a_second_answer_to_one_command_is_not_given_to_the_next() {
        let mut test = Harness::new();
        test.submit(guided());
        test.advance(1500); // GUIDED is sent again
        test.submit(Command::set_mode(FlightMode::Auto));
        test.ack(SET_MODE, ACCEPTED); // to the first send
        test.ack(SET_MODE, ACCEPTED); // to the second
        assert_eq!(test.outcomes(), [Outcome::Accepted]);

        test.ack(SET_MODE, MavResult::MAV_RESULT_DENIED); // AUTO's own
        assert_eq!(test.outcomes(), [Outcome::Accepted, Outcome::Denied]);
    }

    #[test]
    fn if_the_late_answer_never_comes_the_next_command_is_sent_again() {
        let mut test = Harness::new();
        test.submit(guided());
        test.advance(1500);
        test.submit(Command::set_mode(FlightMode::Auto));
        test.ack(SET_MODE, ACCEPTED); // the only one: the first send was lost
        test.ack(SET_MODE, ACCEPTED); // AUTO's own, taken for a late one
        assert_eq!(test.client.pending(), 1);

        test.advance(1500);
        test.ack(SET_MODE, ACCEPTED);
        assert_eq!(test.outcomes(), [Outcome::Accepted; 2]);
    }

    #[test]
    fn the_answer_to_a_dropped_command_is_not_given_to_the_one_that_replaced_it() {
        let mut test = Harness::new();
        test.submit(Command::set_mode(FlightMode::Auto));
        test.submit(Command::set_mode(FlightMode::Brake));
        test.ack(SET_MODE, ACCEPTED); // AUTO's
        assert_eq!(test.outcomes(), [Outcome::Abandoned]);
        assert_eq!(test.client.pending(), 1);
    }

    #[test]
    fn a_late_answer_is_not_waited_for_for_ever() {
        let mut test = Harness::new();
        test.submit(Command::set_mode(FlightMode::Auto));
        test.submit(Command::set_mode(FlightMode::Brake));
        test.advance(1500); // BRAKE is sent again
        test.advance(1501); // and AUTO's answer is no longer expected
        test.ack(SET_MODE, ACCEPTED);
        assert_eq!(test.outcomes(), [Outcome::Abandoned, Outcome::Accepted]);
    }

    #[test]
    fn an_empty_sequence_does_nothing() {
        let mut test = Harness::new();
        test.submit_sequence(Vec::new());
        assert!(test.sent.is_empty());
        assert!(test.done.is_empty());
        assert_eq!(test.client.pending(), 0);
    }

    #[test]
    fn flight_adjustments_set_their_parameters() {
        let speed = Command::change_speed(3.0).expect("in range");
        assert_eq!(encode(&speed).0, MavCmd::MAV_CMD_DO_CHANGE_SPEED);
        assert_eq!(encode(&speed).1[..3], [1.0, 3.0, -1.0]);
        let yaw = Command::yaw(90.0).expect("in range");
        assert_eq!(encode(&yaw).0, MavCmd::MAV_CMD_CONDITION_YAW);
        assert_eq!(encode(&yaw).1[0], 90.0);
        assert_eq!(
            encode(&Command::pause()).0,
            MavCmd::MAV_CMD_DO_PAUSE_CONTINUE
        );
        assert_eq!(encode(&Command::pause()).1[0], 0.0);
        assert_eq!(encode(&Command::resume()).1[0], 1.0);
        assert_eq!(encode(&Command::set_home()).0, MavCmd::MAV_CMD_DO_SET_HOME);
        assert_eq!(encode(&Command::set_home()).1[0], 1.0);
    }

    #[test]
    fn every_outcome_has_its_own_text() {
        assert_eq!(Outcome::Denied.to_string(), "denied");
        assert_eq!(Outcome::Unsupported.to_string(), "unsupported");
        assert_eq!(Outcome::Failed.to_string(), "failed");
        assert_eq!(Outcome::Cancelled.to_string(), "cancelled");
    }

    #[test]
    fn an_idle_client_does_nothing_on_a_tick() {
        let output = CommandClientImpl::default().tick(Instant::now());
        assert!(output.send.is_empty() && output.done.is_empty());
    }

    #[test]
    fn an_unexpected_result_counts_as_failed() {
        let mut client = CommandClientImpl::default();
        let now = Instant::now();
        client.submit(VEHICLE, Command::arm(), now);
        let header = MavHeader {
            system_id: 1,
            component_id: 1,
            sequence: 0,
        };
        let ack = MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            command: ARM,
            result: MavResult::MAV_RESULT_COMMAND_INT_ONLY,
        });

        let output = client.handle(&header, &ack, now);

        assert_eq!(output.done[0].outcome, Outcome::Failed);
    }
}
