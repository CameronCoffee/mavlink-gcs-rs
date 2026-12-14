//! The MAVLink mission protocol (<https://mavlink.io/en/services/mission.html>), and the square
//! mission this program flies. No I/O, time passed in.
//!
//! Upload:   MISSION_COUNT -> vehicle asks for each item -> MISSION_ITEM_INT ... -> MISSION_ACK
//! Download: MISSION_REQUEST_LIST -> MISSION_COUNT -> ask for each item -> MISSION_ACK
//!
//! An upload is always read back and compared with what was sent. The vehicle drives an upload, so
//! repeated or out-of-order requests are answered as asked. If it goes quiet for `TIMEOUT`, the last
//! message is resent, up to `MAX_RETRIES` times.

use std::fmt;
use std::time::{Duration, Instant};

use mavlink::MavHeader;
use mavlink::dialects::ardupilotmega::{
    MISSION_ACK_DATA, MISSION_COUNT_DATA, MISSION_ITEM_INT_DATA, MISSION_REQUEST_INT_DATA,
    MISSION_REQUEST_LIST_DATA, MavCmd, MavFrame, MavMessage, MavMissionResult,
};

use crate::ardupilot::command::Target;
use crate::vehicle::MissionEvent;

pub const TIMEOUT: Duration = Duration::from_millis(1500);
pub const MAX_RETRIES: u8 = 4;

/// One mission item, as carried by MISSION_ITEM_INT.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MissionItem {
    pub command: MavCmd,
    pub frame: MavFrame,
    pub params: [f32; 4],
    /// Degrees * 1e7.
    pub latitude_e7: i32,
    pub longitude_e7: i32,
    pub altitude_m: f32,
    pub autocontinue: u8,
}

impl MissionItem {
    fn new(command: MavCmd, latitude_deg: f64, longitude_deg: f64, altitude_m: f32) -> Self {
        Self {
            command,
            frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
            params: [0.0; 4],
            latitude_e7: (latitude_deg * 1e7).round() as i32,
            longitude_e7: (longitude_deg * 1e7).round() as i32,
            altitude_m,
            autocontinue: 1,
        }
    }
}

impl fmt::Display for MissionItem {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        let latitude = f64::from(self.latitude_e7) / 1e7;
        let longitude = f64::from(self.longitude_e7) / 1e7;
        let altitude = self.altitude_m;
        match self.command {
            MavCmd::MAV_CMD_NAV_WAYPOINT => write!(
                formatter,
                "WAYPOINT {latitude:.6},{longitude:.6} alt {altitude:.1} m"
            ),
            MavCmd::MAV_CMD_NAV_TAKEOFF => write!(formatter, "TAKEOFF alt {altitude:.1} m"),
            MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH => write!(formatter, "RETURN_TO_LAUNCH"),
            other => write!(
                formatter,
                "{other:?} {latitude:.6},{longitude:.6} alt {altitude:.1} m"
            ),
        }
    }
}

/// A square of `side_m` metres around a point: home placeholder (item 0, which ArduPilot replaces),
/// takeoff, the four corners, then return to launch.
pub fn square(
    latitude_deg: f64,
    longitude_deg: f64,
    side_m: f32,
    altitude_m: f32,
) -> Vec<MissionItem> {
    const METRES_PER_DEGREE: f64 = 111_320.0;
    let north = f64::from(side_m) / 2.0 / METRES_PER_DEGREE;
    let east = north / latitude_deg.to_radians().cos();
    let corner = |up: f64, right: f64| {
        MissionItem::new(
            MavCmd::MAV_CMD_NAV_WAYPOINT,
            latitude_deg + up * north,
            longitude_deg + right * east,
            altitude_m,
        )
    };
    vec![
        MissionItem::new(
            MavCmd::MAV_CMD_NAV_WAYPOINT,
            latitude_deg,
            longitude_deg,
            0.0,
        ),
        MissionItem::new(MavCmd::MAV_CMD_NAV_TAKEOFF, 0.0, 0.0, altitude_m),
        corner(1.0, -1.0),  // NW
        corner(1.0, 1.0),   // NE
        corner(-1.0, 1.0),  // SE
        corner(-1.0, -1.0), // SW
        MissionItem::new(MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, 0.0, 0.0, 0.0),
    ]
}

/// The first difference between a mission sent and one read back, if any. Item 0 is skipped
/// (ArduPilot stores the actual home there), and INT and float frames count as the same.
pub fn compare(sent: &[MissionItem], read_back: &[MissionItem]) -> Option<String> {
    if sent.len() != read_back.len() {
        return Some(format!(
            "item count {} read back, {} sent",
            read_back.len(),
            sent.len()
        ));
    }
    // Not-a-number is a value some parameters take, so it has to match itself and nothing else.
    let close = |a: f32, b: f32| (a - b).abs() < 0.01 || (a.is_nan() && b.is_nan());
    sent.iter()
        .zip(read_back)
        .enumerate()
        .skip(1)
        .find_map(|(index, (a, b))| {
            // Return-to-launch has no position, so the vehicle may store anything there.
            let elsewhere = a.command != MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH
                && (normalise(a.frame) != normalise(b.frame)
                    || a.latitude_e7 != b.latitude_e7
                    || a.longitude_e7 != b.longitude_e7
                    || !close(a.altitude_m, b.altitude_m));
            if a.command != b.command || elsewhere {
                return Some(format!("item {index}: sent {a}, read back {b}"));
            }
            let params_match = a.params.iter().zip(b.params).all(|(&a, b)| close(a, b));
            (!params_match || a.autocontinue != b.autocontinue).then(|| {
                format!(
                    "item {index}: sent parameters {:?} autocontinue {}, read back {:?} {}",
                    a.params, a.autocontinue, b.params, b.autocontinue
                )
            })
        })
}

#[allow(deprecated)] // vehicles may still answer with the INT frames
fn normalise(frame: MavFrame) -> MavFrame {
    match frame {
        MavFrame::MAV_FRAME_GLOBAL_INT => MavFrame::MAV_FRAME_GLOBAL,
        MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT => MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
        other => other,
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Failure {
    Rejected(MavMissionResult),
    TimedOut,
    /// The vehicle asked for an item that doesn't exist.
    BadRequest(u16),
    Cancelled,
}

impl fmt::Display for Failure {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Failure::Rejected(result) => write!(formatter, "rejected by vehicle ({result:?})"),
            Failure::TimedOut => write!(formatter, "timed out"),
            Failure::BadRequest(item) => {
                write!(
                    formatter,
                    "vehicle asked for item {item}, which doesn't exist"
                )
            }
            Failure::Cancelled => write!(formatter, "cancelled"),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum Event {
    Uploaded(usize),
    /// The read-back matched; this many items.
    Verified(usize),
    Mismatch(String),
    Downloaded(Vec<MissionItem>),
    UploadFailed(Failure),
    DownloadFailed(Failure),
}

/// The same result, without anything that only means something to MAVLink.
impl From<Event> for MissionEvent {
    fn from(event: Event) -> Self {
        match event {
            Event::Uploaded(count) => MissionEvent::Uploaded(count),
            Event::Verified(count) => MissionEvent::Verified(count),
            Event::Mismatch(what) => MissionEvent::Mismatch(what),
            Event::Downloaded(items) => {
                MissionEvent::Downloaded(items.iter().map(ToString::to_string).collect())
            }
            Event::UploadFailed(why) => MissionEvent::UploadFailed(why.to_string()),
            Event::DownloadFailed(why) => MissionEvent::DownloadFailed(why.to_string()),
        }
    }
}

/// What the caller should do after a call: messages to send, and things that happened.
#[derive(Debug, Default)]
pub struct Output {
    pub send: Vec<MavMessage>,
    pub events: Vec<Event>,
}

#[derive(Debug)]
enum State {
    Uploading(Vec<MissionItem>),
    Downloading {
        /// Known once the vehicle has answered.
        count: Option<u16>,
        received: Vec<MissionItem>,
        /// What was uploaded, if this is the read-back.
        expected: Option<Vec<MissionItem>>,
    },
}

#[derive(Debug)]
struct Transfer {
    target: Target,
    state: State,
    last_sent: MavMessage,
    retries: u8,
    deadline: Instant,
}

/// One transfer at a time.
#[derive(Debug, Default)]
struct MissionClientImpl {
    transfer: Option<Transfer>,
    /// Set by an upload, and cleared once what the vehicle holds has been read and seen.
    unverified: bool,
}

/// Uploads and downloads missions, one transfer at a time.
pub trait MissionClient {
    fn busy(&self) -> bool;

    /// True if the last upload failed, didn't match or was never checked, so what the vehicle
    /// holds may not be what was meant. A later upload that matches, or a download, clears it.
    fn unverified(&self) -> bool;

    /// Uploads, then reads back and compares. Does nothing if a transfer is in progress.
    fn upload(&mut self, target: Target, items: Vec<MissionItem>, now: Instant) -> Output;

    /// Does nothing if a transfer is in progress.
    fn download(&mut self, target: Target, now: Instant) -> Output;

    fn handle(&mut self, header: &MavHeader, message: &MavMessage, now: Instant) -> Output;

    /// Call regularly: resends, or gives up.
    fn tick(&mut self, now: Instant) -> Output;

    /// Abandons any transfer, for when the connection has gone. There is no one left to tell, and
    /// the vehicle gives up on an upload by itself.
    fn cancel(&mut self) -> Output;
}

pub fn make_mission_client() -> Box<dyn MissionClient> {
    Box::new(MissionClientImpl::default())
}

impl MissionClient for MissionClientImpl {
    fn busy(&self) -> bool {
        self.transfer.is_some()
    }

    fn unverified(&self) -> bool {
        self.unverified
    }

    fn upload(&mut self, target: Target, items: Vec<MissionItem>, now: Instant) -> Output {
        if self.busy() {
            return Output::default();
        }
        self.unverified = true;
        let message = MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
            count: items.len() as u16,
            target_system: target.system,
            target_component: target.component,
        });
        self.begin(target, State::Uploading(items), message, now)
    }

    fn download(&mut self, target: Target, now: Instant) -> Output {
        if self.busy() {
            return Output::default();
        }
        self.request_list(target, None, now)
    }

    fn handle(&mut self, header: &MavHeader, message: &MavMessage, now: Instant) -> Output {
        let output = self.advance(header, message, now);
        let seen = |event: &Event| matches!(event, Event::Verified(_) | Event::Downloaded(_));
        if output.events.iter().any(seen) {
            self.unverified = false;
        }
        output
    }

    fn tick(&mut self, now: Instant) -> Output {
        let Some(transfer) = &mut self.transfer else {
            return Output::default();
        };
        if now < transfer.deadline {
            return Output::default();
        }
        if transfer.retries < MAX_RETRIES {
            transfer.retries += 1;
            transfer.deadline = now + TIMEOUT;
            return Output {
                send: vec![transfer.last_sent.clone()],
                events: Vec::new(),
            };
        }
        self.end(Failure::TimedOut)
    }

    fn cancel(&mut self) -> Output {
        self.end(Failure::Cancelled)
    }
}

impl MissionClientImpl {
    /// Takes a transfer as far as one message allows.
    fn advance(&mut self, header: &MavHeader, message: &MavMessage, now: Instant) -> Output {
        let Some(mut transfer) = self.transfer.take() else {
            return Output::default();
        };
        if header.system_id != u32::from(transfer.target.system) {
            self.transfer = Some(transfer);
            return Output::default();
        }
        let target = transfer.target;
        let reply = match (&mut transfer.state, message) {
            (State::Uploading(items), MavMessage::MISSION_REQUEST_INT(request)) => {
                match items.get(usize::from(request.seq)) {
                    Some(item) => item_message(target, request.seq, item),
                    None => return bad_request(target, request.seq),
                }
            }
            // The older form of the request, answered the same way.
            #[allow(deprecated)]
            (State::Uploading(items), MavMessage::MISSION_REQUEST(request)) => {
                match items.get(usize::from(request.seq)) {
                    Some(item) => item_message(target, request.seq, item),
                    None => return bad_request(target, request.seq),
                }
            }
            (State::Uploading(items), MavMessage::MISSION_ACK(ack)) => {
                if ack.mavtype != MavMissionResult::MAV_MISSION_ACCEPTED {
                    return finished(Event::UploadFailed(Failure::Rejected(ack.mavtype)));
                }
                let items = std::mem::take(items);
                let uploaded = Event::Uploaded(items.len());
                let mut output = self.request_list(target, Some(items), now);
                output.events.push(uploaded);
                return output;
            }
            // A repeated count (our request was resent) is ignored.
            (
                State::Downloading {
                    count: count @ None,
                    received,
                    expected,
                },
                MavMessage::MISSION_COUNT(data),
            ) => {
                *count = Some(data.count);
                if data.count == 0 {
                    return complete(target, std::mem::take(received), expected.take());
                }
                request_item(target, 0)
            }
            (
                State::Downloading {
                    count: Some(count),
                    received,
                    expected,
                },
                MavMessage::MISSION_ITEM_INT(data),
            ) if usize::from(data.seq) == received.len() => {
                received.push(MissionItem {
                    command: data.command,
                    frame: data.frame,
                    params: [data.param1, data.param2, data.param3, data.param4],
                    latitude_e7: data.x,
                    longitude_e7: data.y,
                    altitude_m: data.z,
                    autocontinue: data.autocontinue,
                });
                if received.len() == usize::from(*count) {
                    return complete(target, std::mem::take(received), expected.take());
                }
                request_item(target, data.seq + 1)
            }
            // Anything else: carry on waiting; the timer resends what is needed.
            _ => {
                self.transfer = Some(transfer);
                return Output::default();
            }
        };
        transfer.last_sent = reply.clone();
        transfer.retries = 0;
        transfer.deadline = now + TIMEOUT;
        self.transfer = Some(transfer);
        Output {
            send: vec![reply],
            events: Vec::new(),
        }
    }

    fn end(&mut self, failure: Failure) -> Output {
        match self.transfer.take() {
            Some(Transfer {
                state: State::Uploading(_),
                ..
            }) => finished(Event::UploadFailed(failure)),
            Some(_) => finished(Event::DownloadFailed(failure)),
            None => Output::default(),
        }
    }

    fn request_list(
        &mut self,
        target: Target,
        expected: Option<Vec<MissionItem>>,
        now: Instant,
    ) -> Output {
        let message = MavMessage::MISSION_REQUEST_LIST(MISSION_REQUEST_LIST_DATA {
            target_system: target.system,
            target_component: target.component,
        });
        let state = State::Downloading {
            count: None,
            received: Vec::new(),
            expected,
        };
        self.begin(target, state, message, now)
    }

    fn begin(&mut self, target: Target, state: State, message: MavMessage, now: Instant) -> Output {
        self.transfer = Some(Transfer {
            target,
            state,
            last_sent: message.clone(),
            retries: 0,
            deadline: now + TIMEOUT,
        });
        Output {
            send: vec![message],
            events: Vec::new(),
        }
    }
}

fn finished(event: Event) -> Output {
    Output {
        send: Vec::new(),
        events: vec![event],
    }
}

/// The end of a download: acknowledge it, and compare if it was a read-back.
fn complete(
    target: Target,
    received: Vec<MissionItem>,
    expected: Option<Vec<MissionItem>>,
) -> Output {
    let event = match expected {
        Some(sent) => match compare(&sent, &received) {
            Some(difference) => Event::Mismatch(difference),
            None => Event::Verified(received.len()),
        },
        None => Event::Downloaded(received),
    };
    Output {
        send: vec![ack(target, MavMissionResult::MAV_MISSION_ACCEPTED)],
        events: vec![event],
    }
}

fn bad_request(target: Target, item: u16) -> Output {
    Output {
        send: vec![ack(target, MavMissionResult::MAV_MISSION_INVALID_SEQUENCE)],
        events: vec![Event::UploadFailed(Failure::BadRequest(item))],
    }
}

fn ack(target: Target, result: MavMissionResult) -> MavMessage {
    MavMessage::MISSION_ACK(MISSION_ACK_DATA {
        target_system: target.system,
        target_component: target.component,
        mavtype: result,
    })
}

fn request_item(target: Target, seq: u16) -> MavMessage {
    MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
        seq,
        target_system: target.system,
        target_component: target.component,
    })
}

fn item_message(target: Target, seq: u16, item: &MissionItem) -> MavMessage {
    let [param1, param2, param3, param4] = item.params;
    MavMessage::MISSION_ITEM_INT(MISSION_ITEM_INT_DATA {
        param1,
        param2,
        param3,
        param4,
        x: item.latitude_e7,
        y: item.longitude_e7,
        z: item.altitude_m,
        seq,
        command: item.command,
        target_system: target.system,
        target_component: target.component,
        frame: item.frame,
        current: u8::from(seq == 0),
        autocontinue: item.autocontinue,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[allow(deprecated)] // the old request is still tested
    use mavlink::dialects::ardupilotmega::{MISSION_ITEM_REACHED_DATA, MISSION_REQUEST_DATA};

    const VEHICLE: Target = Target {
        system: 1,
        component: 1,
    };

    fn from(system_id: u32) -> MavHeader {
        MavHeader {
            system_id,
            component_id: 1,
            sequence: 0,
        }
    }

    fn mission() -> Vec<MissionItem> {
        square(-37.85, 144.97, 40.0, 15.0)
    }

    fn hear(client: &mut MissionClientImpl, message: MavMessage) -> Output {
        client.handle(&from(1), &message, Instant::now())
    }

    fn accepted() -> MavMessage {
        ack(VEHICLE, MavMissionResult::MAV_MISSION_ACCEPTED)
    }

    fn count(count: u16) -> MavMessage {
        MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
            count,
            ..Default::default()
        })
    }

    /// Uploads, then plays the vehicle's side of the read-back with `stored`.
    fn upload_and_read_back(stored: &[MissionItem]) -> (MissionClientImpl, Vec<Event>) {
        let mut client = MissionClientImpl::default();
        client.upload(VEHICLE, mission(), Instant::now());
        for seq in 0..mission().len() as u16 {
            let output = hear(&mut client, request_item(VEHICLE, seq));
            assert!(
                matches!(&output.send[..], [MavMessage::MISSION_ITEM_INT(item)] if item.seq == seq)
            );
        }
        let mut events = hear(&mut client, accepted()).events;
        events.extend(hear(&mut client, count(stored.len() as u16)).events);
        for (seq, item) in stored.iter().enumerate() {
            events.extend(hear(&mut client, item_message(VEHICLE, seq as u16, item)).events);
        }
        (client, events)
    }

    #[test]
    fn the_square_takes_off_visits_four_corners_and_returns() {
        let items = mission();
        assert_eq!(items.len(), 7);
        assert_eq!(items[1].command, MavCmd::MAV_CMD_NAV_TAKEOFF);
        assert_eq!(items[6].command, MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH);
        // North-west and south-east corners are 40 m apart in latitude.
        let latitude_span = items[2].latitude_e7 - items[4].latitude_e7;
        assert!((latitude_span - 3593).abs() <= 1, "{latitude_span}");
        assert!(items[3].longitude_e7 > items[2].longitude_e7);
    }

    #[test]
    fn an_upload_is_read_back_and_verified() {
        let (client, events) = upload_and_read_back(&mission());
        assert_eq!(events, [Event::Uploaded(7), Event::Verified(7)]);
        assert!(!client.busy());
    }

    #[test]
    fn a_different_read_back_is_a_mismatch() {
        let mut stored = mission();
        stored[3].altitude_m = 99.0;
        let (_, events) = upload_and_read_back(&stored);
        assert!(matches!(&events[1], Event::Mismatch(text) if text.starts_with("item 3:")));

        let (_, events) = upload_and_read_back(&[]);
        assert!(matches!(&events[1], Event::Mismatch(text) if text.starts_with("item count 0")));
    }

    #[test]
    #[allow(deprecated)]
    fn comparison_ignores_home_the_frame_variant_and_the_return_position() {
        let sent = mission();
        let mut stored = mission();
        stored[0].latitude_e7 += 100;
        stored[2].frame = MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
        stored[6].latitude_e7 = 5;
        assert_eq!(compare(&sent, &stored), None);

        stored[2].command = MavCmd::MAV_CMD_NAV_LAND;
        assert!(compare(&sent, &stored).is_some());
    }

    #[test]
    #[allow(deprecated)]
    fn comparison_treats_the_global_int_frame_as_global() {
        let mut sent = mission();
        sent[2].frame = MavFrame::MAV_FRAME_GLOBAL;
        let mut stored = sent.clone();
        stored[2].frame = MavFrame::MAV_FRAME_GLOBAL_INT;
        assert_eq!(compare(&sent, &stored), None);

        stored[2].frame = MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT;
        assert!(compare(&sent, &stored).is_some());
    }

    #[test]
    fn a_changed_parameter_or_autocontinue_is_a_mismatch() {
        let sent = mission();
        let mut stored = mission();
        stored[2].params[1] = 5.0;
        let difference = compare(&sent, &stored).expect("differs");
        assert!(
            difference.starts_with("item 2: sent parameters"),
            "{difference}"
        );

        let mut stored = mission();
        stored[3].autocontinue = 0;
        assert!(compare(&sent, &stored).is_some());

        let mut stored = mission();
        stored[2].params[3] = f32::NAN;
        assert!(compare(&sent, &stored).is_some());
    }

    #[test]
    fn an_upload_is_unverified_until_the_vehicles_mission_has_been_seen() {
        let (client, _) = upload_and_read_back(&mission());
        assert!(!client.unverified());

        let mut stored = mission();
        stored[3].altitude_m = 99.0;
        let (mut client, _) = upload_and_read_back(&stored);
        assert!(client.unverified());

        client.download(VEHICLE, Instant::now());
        hear(&mut client, count(0)); // the operator has now seen what is there
        assert!(!client.unverified());

        client.upload(VEHICLE, mission(), Instant::now());
        client.cancel();
        assert!(client.unverified());
    }

    #[test]
    fn a_download_lists_the_vehicles_mission() {
        let mut client = MissionClientImpl::default();
        client.download(VEHICLE, Instant::now());
        hear(&mut client, count(2));
        assert!(
            hear(&mut client, count(2)).send.is_empty(),
            "repeated count"
        );
        let items = mission();
        assert!(
            hear(&mut client, item_message(VEHICLE, 1, &items[1]))
                .send
                .is_empty()
        );
        hear(&mut client, item_message(VEHICLE, 0, &items[0]));
        let output = hear(&mut client, item_message(VEHICLE, 1, &items[1]));
        assert_eq!(output.events, [Event::Downloaded(items[..2].to_vec())]);
        assert!(matches!(&output.send[..], [MavMessage::MISSION_ACK(_)]));
    }

    #[test]
    fn an_empty_mission_downloads_at_once() {
        let mut client = MissionClientImpl::default();
        client.download(VEHICLE, Instant::now());
        let output = hear(&mut client, count(0));
        assert_eq!(output.events, [Event::Downloaded(Vec::new())]);
        assert!(!client.busy());
    }

    #[test]
    #[allow(deprecated)]
    fn the_older_request_is_answered_too() {
        let mut client = MissionClientImpl::default();
        client.upload(VEHICLE, mission(), Instant::now());
        let request = |seq| {
            MavMessage::MISSION_REQUEST(MISSION_REQUEST_DATA {
                seq,
                ..Default::default()
            })
        };
        assert_eq!(hear(&mut client, request(2)).send.len(), 1);
        let output = hear(&mut client, request(9));
        assert_eq!(output.events, [Event::UploadFailed(Failure::BadRequest(9))]);
    }

    #[test]
    fn a_rejected_or_impossible_upload_ends() {
        let mut client = MissionClientImpl::default();
        client.upload(VEHICLE, mission(), Instant::now());
        let output = hear(&mut client, request_item(VEHICLE, 7));
        assert_eq!(output.events, [Event::UploadFailed(Failure::BadRequest(7))]);

        client.upload(VEHICLE, mission(), Instant::now());
        let no_space = MavMissionResult::MAV_MISSION_NO_SPACE;
        let output = hear(&mut client, ack(VEHICLE, no_space));
        assert_eq!(
            output.events,
            [Event::UploadFailed(Failure::Rejected(no_space))]
        );
        assert!(!client.busy());
    }

    #[test]
    fn silence_is_resent_and_then_times_out() {
        let mut client = MissionClientImpl::default();
        let mut now = Instant::now();
        client.upload(VEHICLE, mission(), now);
        assert!(client.tick(now).send.is_empty());
        for _ in 0..MAX_RETRIES {
            now += TIMEOUT;
            assert_eq!(client.tick(now).send.len(), 1);
        }
        now += TIMEOUT;
        assert_eq!(
            client.tick(now).events,
            [Event::UploadFailed(Failure::TimedOut)]
        );
        assert!(!client.busy());
    }

    #[test]
    fn cancelling_ends_the_transfer_and_sends_nothing() {
        let mut client = MissionClientImpl::default();
        client.upload(VEHICLE, mission(), Instant::now());
        let output = client.cancel();
        assert!(output.send.is_empty());
        assert_eq!(output.events, [Event::UploadFailed(Failure::Cancelled)]);

        client.download(VEHICLE, Instant::now());
        let output = client.cancel();
        assert!(output.send.is_empty());
        assert_eq!(output.events, [Event::DownloadFailed(Failure::Cancelled)]);
        assert!(client.cancel().events.is_empty());
    }

    #[test]
    fn only_one_transfer_runs_and_unrelated_messages_are_ignored() {
        let mut client = MissionClientImpl::default();
        let now = Instant::now();
        assert!(hear(&mut client, count(1)).send.is_empty());
        assert!(client.tick(now).send.is_empty());
        client.upload(VEHICLE, mission(), now);

        assert!(client.upload(VEHICLE, mission(), now).send.is_empty());
        assert!(client.download(VEHICLE, now).send.is_empty());
        let other = client.handle(&from(2), &request_item(VEHICLE, 0), now);
        assert!(other.send.is_empty());
        let reached = MavMessage::MISSION_ITEM_REACHED(MISSION_ITEM_REACHED_DATA { seq: 1 });
        assert!(hear(&mut client, reached).send.is_empty());
        assert!(client.busy());
    }

    #[test]
    fn items_and_events_read_as_text() {
        let items = mission();
        let listing = MissionEvent::from(Event::Downloaded(items.clone())).to_string();
        assert!(listing.starts_with("mission download: 7 items\n  0: WAYPOINT -37.850000"));
        assert!(listing.contains("1: TAKEOFF alt 15.0 m"));
        assert!(listing.ends_with("6: RETURN_TO_LAUNCH"));
        let land = MissionItem::new(MavCmd::MAV_CMD_NAV_LAND, 0.0, 0.0, 0.0);
        assert!(land.to_string().starts_with("MAV_CMD_NAV_LAND"));

        for (event, text) in [
            (Event::Uploaded(7), "7 items accepted"),
            (Event::Verified(7), "all match"),
            (Event::Mismatch("x".into()), "MISMATCH - x"),
            (Event::UploadFailed(Failure::TimedOut), "upload: timed out"),
            (
                Event::DownloadFailed(Failure::Cancelled),
                "download: cancelled",
            ),
            (Event::UploadFailed(Failure::BadRequest(3)), "item 3"),
            (
                Event::UploadFailed(Failure::Rejected(MavMissionResult::MAV_MISSION_DENIED)),
                "MAV_MISSION_DENIED",
            ),
        ] {
            let shown = MissionEvent::from(event).to_string();
            assert!(shown.contains(text), "{shown}");
        }
    }
}
