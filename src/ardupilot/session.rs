//! What the ground station sends, and when: its own heartbeat, and requests for telemetry.

use std::time::{Duration, Instant};

use mavlink::MavHeader;
use mavlink::dialects::ardupilotmega::{
    COMMAND_LONG_DATA, HEARTBEAT_DATA, MavAutopilot, MavCmd, MavMessage, MavModeFlag, MavState,
    MavType,
};

use crate::ardupilot::telemetry::Telemetry;

const HEARTBEAT_PERIOD: Duration = Duration::from_secs(1);
const AUTOPILOT_COMPONENT: u8 = 1;

/// Message id and rate in Hz of each telemetry stream we ask the vehicle for.
const STREAMS: [(u32, f32); 7] = [
    (33, 4.0),  // GLOBAL_POSITION_INT
    (30, 4.0),  // ATTITUDE
    (74, 4.0),  // VFR_HUD
    (1, 1.0),   // SYS_STATUS
    (24, 1.0),  // GPS_RAW_INT
    (42, 1.0),  // MISSION_CURRENT
    (245, 2.0), // EXTENDED_SYS_STATE
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkChange {
    Up,
    Down,
}

/// What the caller should do after a `tick`.
#[derive(Debug, Default)]
pub struct Tick {
    pub send: Vec<MavMessage>,
    pub link: Option<LinkChange>,
}

struct SessionImpl {
    telemetry: Box<dyn Telemetry>,
    next_heartbeat: Option<Instant>,
    link_was_ok: bool,
    streams_requested: bool,
}

/// What the ground station sends, and when.
pub trait Session {
    fn telemetry(&self) -> &dyn Telemetry;

    /// A new connection: nothing is known to be true of whatever is on it, so follow no vehicle
    /// until one is heard, then ask it for the streams again.
    fn reconnected(&mut self);

    /// The connection has gone. Says so if the link was up.
    fn disconnected(&mut self) -> Option<LinkChange>;

    /// Returns something to tell the operator, if there is anything.
    fn receive(&mut self, header: &MavHeader, message: &MavMessage, now: Instant)
    -> Option<String>;

    fn tick(&mut self, now: Instant) -> Tick;
}

pub fn make_session(telemetry: Box<dyn Telemetry>) -> Box<dyn Session> {
    Box::new(SessionImpl {
        telemetry,
        next_heartbeat: None,
        link_was_ok: false,
        streams_requested: false,
    })
}

impl Session for SessionImpl {
    fn telemetry(&self) -> &dyn Telemetry {
        self.telemetry.as_ref()
    }

    fn reconnected(&mut self) {
        self.disconnected();
        self.next_heartbeat = None;
    }

    fn disconnected(&mut self) -> Option<LinkChange> {
        self.telemetry.unlock();
        self.streams_requested = false;
        std::mem::take(&mut self.link_was_ok).then_some(LinkChange::Down)
    }

    fn receive(
        &mut self,
        header: &MavHeader,
        message: &MavMessage,
        now: Instant,
    ) -> Option<String> {
        self.telemetry.handle(header, message, now)
    }

    fn tick(&mut self, now: Instant) -> Tick {
        let mut tick = Tick::default();

        if self.next_heartbeat.is_none_or(|due| now >= due) {
            tick.send.push(heartbeat());
            self.next_heartbeat = Some(now + HEARTBEAT_PERIOD);
        }

        let ok = self.telemetry.link_ok(now);
        if ok != self.link_was_ok {
            self.link_was_ok = ok;
            tick.link = Some(if ok { LinkChange::Up } else { LinkChange::Down });
            if !ok {
                self.streams_requested = false;
            }
        }

        if let Some(target) = self.telemetry.target()
            && ok
            && !self.streams_requested
        {
            tick.send
                .extend(STREAMS.map(|(id, hz)| stream_request(target, id, hz)));
            self.streams_requested = true;
        }
        tick
    }
}

fn heartbeat() -> MavMessage {
    MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        mavtype: MavType::MAV_TYPE_GCS,
        autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
        system_status: MavState::MAV_STATE_ACTIVE,
        // The default is "armed", which a ground station is not.
        base_mode: MavModeFlag::empty(),
        mavlink_version: 3,
        ..Default::default()
    })
}

fn stream_request(target_system: u8, message_id: u32, rate_hz: f32) -> MavMessage {
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
        target_system,
        target_component: AUTOPILOT_COMPONENT,
        param1: message_id as f32,
        param2: 1e6 / rate_hz, // interval in microseconds
        ..Default::default()
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ardupilot::telemetry::LINK_TIMEOUT;
    use crate::ardupilot::telemetry::make_telemetry;
    use crate::ardupilot::telemetry::tests::{from, heartbeat as vehicle_heartbeat};
    use mavlink::dialects::ardupilotmega::MavModeFlag;

    fn stream_requests(tick: &Tick) -> usize {
        tick.send
            .iter()
            .filter(|message| matches!(message, MavMessage::COMMAND_LONG(_)))
            .count()
    }

    fn hear_vehicle(session: &mut dyn Session, now: Instant) {
        session.receive(&from(1), &vehicle_heartbeat(MavModeFlag::empty()), now);
    }

    #[test]
    fn the_ground_station_never_claims_to_be_armed() {
        let MavMessage::HEARTBEAT(sent) = heartbeat() else {
            panic!("not a heartbeat");
        };
        assert_eq!(sent.base_mode, MavModeFlag::empty());
    }

    #[test]
    fn heartbeat_is_sent_once_a_second() {
        let mut session = make_session(make_telemetry());
        let start = Instant::now();

        assert_eq!(session.tick(start).send.len(), 1);
        assert!(
            session
                .tick(start + Duration::from_millis(999))
                .send
                .is_empty()
        );
        assert_eq!(session.tick(start + HEARTBEAT_PERIOD).send.len(), 1);
    }

    #[test]
    fn streams_are_requested_once_when_the_vehicle_appears() {
        let mut session = make_session(make_telemetry());
        let start = Instant::now();
        hear_vehicle(session.as_mut(), start);

        let first = session.tick(start);
        assert_eq!(first.link, Some(LinkChange::Up));
        assert_eq!(stream_requests(&first), STREAMS.len());
        assert_eq!(stream_requests(&session.tick(start)), 0);
    }

    #[test]
    fn streams_are_requested_again_after_the_link_returns() {
        let mut session = make_session(make_telemetry());
        let start = Instant::now();
        hear_vehicle(session.as_mut(), start);
        session.tick(start);

        let silent = start + LINK_TIMEOUT + Duration::from_millis(1);
        assert_eq!(session.tick(silent).link, Some(LinkChange::Down));

        let back = silent + Duration::from_secs(1);
        hear_vehicle(session.as_mut(), back);
        assert_eq!(stream_requests(&session.tick(back)), STREAMS.len());
    }

    #[test]
    fn streams_are_requested_again_after_reconnecting() {
        let mut session = make_session(make_telemetry());
        let start = Instant::now();
        hear_vehicle(session.as_mut(), start);
        session.tick(start);

        session.reconnected();
        assert_eq!(
            stream_requests(&session.tick(start)),
            0,
            "nothing heard yet"
        );
        hear_vehicle(session.as_mut(), start);
        assert_eq!(stream_requests(&session.tick(start)), STREAMS.len());
    }

    #[test]
    fn a_lost_connection_is_a_lost_link_only_if_it_was_up() {
        let mut session = make_session(make_telemetry());
        let start = Instant::now();
        assert_eq!(session.disconnected(), None);
        hear_vehicle(session.as_mut(), start);
        session.tick(start);
        assert_eq!(session.disconnected(), Some(LinkChange::Down));
        assert_eq!(session.tick(start).link, None, "not reported twice");
    }
}
