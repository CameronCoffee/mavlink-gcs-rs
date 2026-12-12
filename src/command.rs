//! The MAVLink command protocol (<https://mavlink.io/en/services/command.html>): send one
//! COMMAND_LONG at a time and track it until its COMMAND_ACK. No I/O, time passed in.
//!
//! Rules:
//! - one command is in flight; later ones queue in order
//! - no ACK within `ACK_TIMEOUT`: resend with `confirmation` incremented, up to `MAX_ATTEMPTS`
//!   transmissions, then `TimedOut`
//! - `MAV_RESULT_IN_PROGRESS`: don't resend; wait `IN_PROGRESS_TIMEOUT` for the final result
//! - an ACK counts only if both the command id and the sender's system id match
//! - fail-safe: if a step of a sequence ends any way but `Accepted`, the rest of that sequence is
//!   `Cancelled` and never sent. Commands submitted separately still run.
//!
//! Suggested order: the builders and `Display`, then `submit` and `handle`, then `tick`, then
//! sequences and `cancel_all`.

use std::collections::VecDeque;
use std::fmt;
use std::ops::RangeInclusive;
use std::time::{Duration, Instant};

use crate::telemetry::copter_mode_name;
use mavlink::MavHeader;
use mavlink::dialects::ardupilotmega::{
    COMMAND_LONG_DATA, MavCmd, MavMessage, MavModeFlag, MavResult,
};

pub const ACK_TIMEOUT: Duration = Duration::from_millis(1500);
pub const MAX_ATTEMPTS: u8 = 3;
pub const IN_PROGRESS_TIMEOUT: Duration = Duration::from_secs(10);

/// Who a command is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Target {
    pub system: u8,
    pub component: u8,
}

/// The range each numeric command accepts.
pub const TAKEOFF_ALTITUDE_M: RangeInclusive<f32> = 1.0..=100.0;
pub const SPEED_MPS: RangeInclusive<f32> = 0.5..=20.0;
pub const HEADING_DEG: RangeInclusive<f32> = 0.0..=360.0;

/// A command for the vehicle. It can only be made by one of the functions here, so its label always
/// says what is sent and its values are always in range.
#[derive(Debug, Clone, PartialEq)]
pub struct Command {
    /// Sent as a COMMAND_LONG.
    id: MavCmd,
    /// `params[0]` is MAVLink's param1.
    params: [f32; 7],
    label: String,
}

impl Command {
    /// What to call the command in a log, such as "takeoff to 10 m".
    pub fn label(&self) -> &str {
        &self.label
    }

    /// MAV_CMD_COMPONENT_ARM_DISARM with param1 = 1. Label "arm".
    pub fn arm() -> Self {
        Command {
            id: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            params: [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            label: "arm".to_string(),
        }
    }

    /// MAV_CMD_COMPONENT_ARM_DISARM with param1 = 0. Label "disarm".
    pub fn disarm() -> Self {
        Command {
            id: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            params: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            label: "disarm".to_string(),
        }
    }

    /// MAV_CMD_NAV_TAKEOFF with param7 = altitude. Label like "takeoff to 10 m".
    /// `None` outside [`TAKEOFF_ALTITUDE_M`].
    pub fn takeoff(altitude_m: f32) -> Option<Self> {
        TAKEOFF_ALTITUDE_M.contains(&altitude_m).then(|| Command {
            id: MavCmd::MAV_CMD_NAV_TAKEOFF,
            params: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, altitude_m],
            label: format!("takeoff to {altitude_m} m"),
        })
    }

    pub fn land() -> Self {
        Command {
            id: MavCmd::MAV_CMD_NAV_LAND,
            params: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            label: "land".to_string(),
        }
    }

    /// MAV_CMD_DO_SET_MODE: param1 = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, param2 = the mode.
    /// Label like "mode GUIDED".
    pub fn set_mode(custom_mode: u32) -> Self {
        Command {
            id: MavCmd::MAV_CMD_DO_SET_MODE,
            params: [
                MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED.bits() as f32,
                custom_mode as f32,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            ],
            label: format!("mode {}", copter_mode_name(custom_mode)),
        }
    }

    /// MAV_CMD_DO_CHANGE_SPEED: ground speed (param1 = 1), throttle unchanged (param3 = -1).
    /// `None` outside [`SPEED_MPS`].
    pub fn change_speed(metres_per_second: f32) -> Option<Self> {
        SPEED_MPS.contains(&metres_per_second).then(|| Command {
            id: MavCmd::MAV_CMD_DO_CHANGE_SPEED,
            params: [1.0, metres_per_second, -1.0, 0.0, 0.0, 0.0, 0.0],
            label: format!("speed {metres_per_second} m/s"),
        })
    }

    /// MAV_CMD_CONDITION_YAW to a compass heading (param4 = 0: absolute).
    /// `None` outside [`HEADING_DEG`].
    pub fn yaw(heading_deg: f32) -> Option<Self> {
        HEADING_DEG.contains(&heading_deg).then(|| Command {
            id: MavCmd::MAV_CMD_CONDITION_YAW,
            params: [heading_deg, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            label: format!("yaw to {heading_deg} deg"),
        })
    }

    /// MAV_CMD_DO_PAUSE_CONTINUE with param1 = 0.
    pub fn pause() -> Self {
        Command {
            id: MavCmd::MAV_CMD_DO_PAUSE_CONTINUE,
            params: [0.0; 7],
            label: "pause".to_string(),
        }
    }

    /// MAV_CMD_DO_PAUSE_CONTINUE with param1 = 1.
    pub fn resume() -> Self {
        Command {
            id: MavCmd::MAV_CMD_DO_PAUSE_CONTINUE,
            params: [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            label: "resume".to_string(),
        }
    }

    /// MAV_CMD_DO_SET_HOME with param1 = 1: home becomes where the vehicle is now.
    pub fn set_home() -> Self {
        Command {
            id: MavCmd::MAV_CMD_DO_SET_HOME,
            params: [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            label: "set home".to_string(),
        }
    }

    /// MAV_CMD_MISSION_START with all parameters 0. Label "mission start".
    pub fn mission_start() -> Self {
        Command {
            id: MavCmd::MAV_CMD_MISSION_START,
            params: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            label: "mission start".to_string(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    Accepted,
    TemporarilyRejected,
    Denied,
    Unsupported,
    Failed,
    Cancelled,
    TimedOut,
}

impl fmt::Display for Outcome {
    /// "accepted", "temporarily rejected", "denied" and so on. A timeout means "not confirmed",
    /// not "not done", so its text must say the command "may still have been executed".
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        let text = match self {
            Outcome::Accepted => "accepted",
            Outcome::TemporarilyRejected => "temporarily rejected",
            Outcome::Denied => "denied",
            Outcome::Unsupported => "unsupported",
            Outcome::Failed => "failed",
            Outcome::Cancelled => "cancelled",
            Outcome::TimedOut => "not confirmed; it may still have been executed",
        };
        write!(formatter, "{text}")
    }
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

#[derive(Debug, Default)]
struct CommandClientImpl {
    // flight at the front, is one way. Each needs to know which sequence it belongs to.
    queue_: VecDeque<PendingCommand>,
    next_sequence_: u64,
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
    /// Queues one command, and sends it now if nothing is in flight.
    fn submit(&mut self, target: Target, command: Command, now: Instant) -> Output;

    /// Queues steps that depend on each other. An empty list does nothing.
    fn submit_sequence(&mut self, target: Target, steps: Vec<Command>, now: Instant) -> Output;

    /// Feed every received message. A matching COMMAND_ACK finishes the command in flight, and
    /// the next queued one is sent.
    fn handle(&mut self, header: &MavHeader, message: &MavMessage, now: Instant) -> Output;

    /// Call regularly: resends or times out the command in flight.
    fn tick(&mut self, now: Instant) -> Output;

    /// Ends everything, in flight and queued, as `Cancelled`.
    fn cancel_all(&mut self) -> Output;

    /// Commands in flight or queued.
    fn pending(&self) -> usize;
}

pub fn make_command_client() -> Box<dyn CommandClient> {
    Box::new(CommandClientImpl::default())
}

impl CommandClient for CommandClientImpl {
    fn submit(&mut self, target: Target, command: Command, now: Instant) -> Output {
        self.submit_sequence(target, vec![command], now)
    }

    fn submit_sequence(&mut self, target: Target, steps: Vec<Command>, now: Instant) -> Output {
        if steps.is_empty() {
            return Output::default();
        }
        let was_idle = self.queue_.is_empty();
        let sequence = self.next_sequence_;
        self.next_sequence_ += 1;
        for step in steps {
            self.queue_.push_back(PendingCommand {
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

        let Some(front) = self.queue_.front() else {
            return Output::default();
        };

        if ack.command != front.command.id || header.system_id != u32::from(front.target.system) {
            return Output::default(); // not the ACK we're waiting for
        }

        if ack.result == MavResult::MAV_RESULT_IN_PROGRESS {
            self.queue_[0].deadline = now + IN_PROGRESS_TIMEOUT;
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
        self.finish(outcome, now)
    }

    fn tick(&mut self, now: Instant) -> Output {
        let Some(front) = self.queue_.front() else {
            return Output::default();
        };

        if now < front.deadline {
            return Output::default();
        }
        if front.attempts < MAX_ATTEMPTS {
            return self.transmit(now);
        }
        self.finish(Outcome::TimedOut, now)
    }

    fn cancel_all(&mut self) -> Output {
        let mut output = Output::default();
        while let Some(step) = self.queue_.pop_front() {
            output.done.push(Report {
                command: step.command,
                outcome: Outcome::Cancelled,
                attempts: step.attempts,
            });
        }
        output
    }

    fn pending(&self) -> usize {
        self.queue_.len()
    }
}

impl CommandClientImpl {
    /// Sends the command at the front of the queue, if there is one.
    fn transmit(&mut self, now: Instant) -> Output {
        let Some(pending) = self.queue_.front_mut() else {
            return Output::default();
        };
        let [param1, param2, param3, param4, param5, param6, param7] = pending.command.params;
        let message = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            target_system: pending.target.system,
            target_component: pending.target.component,
            command: pending.command.id,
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
        let Some(finished) = self.queue_.pop_front() else {
            return Output::default();
        };

        let mut done = vec![Report {
            command: finished.command,
            outcome,
            attempts: finished.attempts,
        }];

        if outcome != Outcome::Accepted {
            while self
                .queue_
                .front()
                .is_some_and(|next| next.sequence == finished.sequence)
            {
                if let Some(step) = self.queue_.pop_front() {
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
        Command::set_mode(4)
    }

    #[test]
    fn values_out_of_range_make_no_command() {
        for bad in [-500.0, 0.9, 100.1, f32::NAN, f32::INFINITY] {
            assert_eq!(Command::takeoff(bad), None, "takeoff {bad}");
        }
        for bad in [0.4, 20.1, f32::NAN] {
            assert_eq!(Command::change_speed(bad), None, "speed {bad}");
        }
        for bad in [-1.0, 360.1, f32::NAN] {
            assert_eq!(Command::yaw(bad), None, "yaw {bad}");
        }
        assert!(Command::takeoff(*TAKEOFF_ALTITUDE_M.start()).is_some());
        assert!(Command::change_speed(*SPEED_MPS.end()).is_some());
        assert!(Command::yaw(*HEADING_DEG.end()).is_some());
    }

    #[test]
    fn builders_set_the_documented_parameters() {
        assert_eq!(Command::arm().id, ARM);
        assert_eq!(Command::arm().params[0], 1.0);
        assert_eq!(Command::disarm().params[0], 0.0);

        let takeoff = Command::takeoff(15.0).expect("in range");
        assert_eq!(takeoff.id, TAKEOFF);
        assert_eq!(takeoff.params[6], 15.0);
        assert_eq!(takeoff.label, "takeoff to 15 m");

        let mode = Command::set_mode(6);
        assert_eq!(mode.id, SET_MODE);
        let custom = MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED.bits();
        assert_eq!(mode.params[0], f32::from(custom));
        assert_eq!(mode.params[1], 6.0);
        assert_eq!(mode.label, "mode RTL");

        assert_eq!(Command::mission_start().id, MavCmd::MAV_CMD_MISSION_START);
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
        test.submit(Command::set_mode(5));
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
        test.submit(Command::set_mode(5));
        let output = test.client.cancel_all();
        test.record(output);

        assert_eq!(test.sent.len(), 1);
        assert_eq!(test.outcomes(), [Outcome::Cancelled; 3]);
        assert_eq!(test.client.pending(), 0);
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
        assert_eq!(speed.id, MavCmd::MAV_CMD_DO_CHANGE_SPEED);
        assert_eq!(speed.params[..3], [1.0, 3.0, -1.0]);
        let yaw = Command::yaw(90.0).expect("in range");
        assert_eq!(yaw.id, MavCmd::MAV_CMD_CONDITION_YAW);
        assert_eq!(yaw.params[0], 90.0);
        assert_eq!(Command::pause().id, MavCmd::MAV_CMD_DO_PAUSE_CONTINUE);
        assert_eq!(Command::pause().params[0], 0.0);
        assert_eq!(Command::resume().params[0], 1.0);
        assert_eq!(Command::set_home().id, MavCmd::MAV_CMD_DO_SET_HOME);
        assert_eq!(Command::set_home().params[0], 1.0);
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
