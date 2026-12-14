//! Applies MAVLink messages to the latest known state of one vehicle, and tracks link health.

use std::time::{Duration, Instant};

use crate::vehicle::{Attitude, FlightMode, Position, VehicleState};
use mavlink::MavHeader;
use mavlink::dialects::ardupilotmega::{
    MavAutopilot, MavLandedState, MavMessage, MavModeFlag, MavType,
};

pub const LINK_TIMEOUT: Duration = Duration::from_secs(3);
/// The autopilot itself, as opposed to a camera, gimbal or companion computer on the same vehicle.
const AUTOPILOT_COMPONENT: u8 = 1;

#[derive(Debug, Default)]
struct TelemetryImpl {
    /// System id of the vehicle we locked onto: the first autopilot heartbeat seen on this
    /// connection.
    target: Option<u8>,
    /// The one followed on an earlier connection.
    previous: Option<u8>,
    /// Whether an unsupported autopilot has been mentioned on this connection.
    mentioned_unsupported: bool,
    last_heartbeat: Option<Instant>,
    state: VehicleState,
}

/// The latest known state of one vehicle, and the health of the link to it.
pub trait Telemetry {
    fn state(&self) -> &VehicleState;

    fn target(&self) -> Option<u8>;

    /// The vehicle being followed, or the one followed before the connection was lost. Only for
    /// commands that are safe to send without hearing from it.
    fn last_target(&self) -> Option<u8>;

    /// True while vehicle heartbeats keep arriving within the timeout.
    fn link_ok(&self, now: Instant) -> bool;

    /// Applies a message. Returns something to tell the operator, if there is anything.
    fn handle(&mut self, header: &MavHeader, message: &MavMessage, now: Instant) -> Option<String>;

    /// The connection has gone or is new: forgets which vehicle was being followed. Its last known
    /// state stays, for display, until a vehicle is heard again.
    fn unlock(&mut self);
}

pub fn make_telemetry() -> Box<dyn Telemetry> {
    Box::new(TelemetryImpl::default())
}

impl Telemetry for TelemetryImpl {
    fn state(&self) -> &VehicleState {
        &self.state
    }

    fn target(&self) -> Option<u8> {
        self.target
    }

    fn last_target(&self) -> Option<u8> {
        self.target.or(self.previous)
    }

    fn link_ok(&self, now: Instant) -> bool {
        self.last_heartbeat
            .is_some_and(|last| now.duration_since(last) <= LINK_TIMEOUT)
    }

    fn handle(&mut self, header: &MavHeader, message: &MavMessage, now: Instant) -> Option<String> {
        let sender = u8::try_from(header.system_id).ok()?;
        if header.component_id != AUTOPILOT_COMPONENT {
            return None;
        }

        if let MavMessage::HEARTBEAT(heartbeat) = message {
            // Ground stations send heartbeats too; only an autopilot is a vehicle.
            if heartbeat.autopilot == MavAutopilot::MAV_AUTOPILOT_INVALID {
                return None;
            }
            // The mode numbers, and so the commands, are only right for ArduPilot's copters.
            if heartbeat.autopilot != MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA
                || !is_copter(heartbeat.mavtype)
            {
                return (!std::mem::replace(&mut self.mentioned_unsupported, true)).then(|| {
                    format!(
                        "ignoring system {sender}: not an ArduPilot copter ({:?}, {:?})",
                        heartbeat.mavtype, heartbeat.autopilot
                    )
                });
            }
            if self.target.is_none() {
                // Nothing known from before may be taken as true of this vehicle now.
                self.state = VehicleState::default();
                self.target = Some(sender);
            }
            if self.target != Some(sender) {
                return None;
            }
            self.last_heartbeat = Some(now);
            self.state.mode = flight_mode(heartbeat.custom_mode);
            self.state.armed = heartbeat
                .base_mode
                .contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED);
            return None;
        }

        // Ignore data until locked on, and from any other system on the link.
        if self.target != Some(sender) {
            return None;
        }

        match message {
            MavMessage::GLOBAL_POSITION_INT(data) => {
                self.state.position = Some(Position {
                    latitude_deg: f64::from(data.lat) / 1e7,
                    longitude_deg: f64::from(data.lon) / 1e7,
                    relative_altitude_m: data.relative_alt as f32 / 1000.0,
                });
            }
            MavMessage::ATTITUDE(data) => {
                self.state.attitude = Some(Attitude {
                    roll_deg: data.roll.to_degrees(),
                    pitch_deg: data.pitch.to_degrees(),
                    yaw_deg: data.yaw.to_degrees(),
                });
            }
            MavMessage::VFR_HUD(data) => {
                self.state.groundspeed_mps = Some(data.groundspeed);
                self.state.climb_mps = Some(data.climb);
                self.state.heading_deg = Some(data.heading);
            }
            MavMessage::SYS_STATUS(data) => {
                // UINT16_MAX and -1 mean unknown.
                self.state.battery_volts = (data.voltage_battery != u16::MAX)
                    .then(|| f32::from(data.voltage_battery) / 1000.0);
                self.state.battery_percent = u8::try_from(data.battery_remaining).ok();
            }
            MavMessage::GPS_RAW_INT(data) => {
                // GPS_FIX_TYPE: 3 or higher is a 3D fix.
                self.state.has_3d_fix = data.fix_type as u8 >= 3;
                self.state.satellites =
                    (data.satellites_visible != u8::MAX).then_some(data.satellites_visible);
            }
            MavMessage::EXTENDED_SYS_STATE(data) => {
                self.state.airborne = match data.landed_state {
                    MavLandedState::MAV_LANDED_STATE_ON_GROUND => Some(false),
                    MavLandedState::MAV_LANDED_STATE_IN_AIR
                    | MavLandedState::MAV_LANDED_STATE_TAKEOFF
                    | MavLandedState::MAV_LANDED_STATE_LANDING => Some(true),
                    MavLandedState::MAV_LANDED_STATE_UNDEFINED => None,
                };
            }
            MavMessage::MISSION_CURRENT(data) => self.state.mission_current = Some(data.seq),
            MavMessage::MISSION_ITEM_REACHED(data) => self.state.mission_reached = Some(data.seq),
            _ => {}
        }
        None
    }

    fn unlock(&mut self) {
        self.previous = self.target.take().or(self.previous);
        self.last_heartbeat = None;
        self.mentioned_unsupported = false;
    }
}

/// The kinds of aircraft ArduPilot's copter firmware says it is.
fn is_copter(kind: MavType) -> bool {
    matches!(
        kind,
        MavType::MAV_TYPE_QUADROTOR
            | MavType::MAV_TYPE_HEXAROTOR
            | MavType::MAV_TYPE_OCTOROTOR
            | MavType::MAV_TYPE_TRICOPTER
            | MavType::MAV_TYPE_COAXIAL
            | MavType::MAV_TYPE_HELICOPTER
            | MavType::MAV_TYPE_DECAROTOR
            | MavType::MAV_TYPE_DODECAROTOR
    )
}

/// ArduCopter's numbers for the flight modes.
pub fn mode_number(mode: FlightMode) -> u32 {
    match mode {
        FlightMode::Stabilize => 0,
        FlightMode::Acro => 1,
        FlightMode::AltHold => 2,
        FlightMode::Auto => 3,
        FlightMode::Guided => 4,
        FlightMode::Loiter => 5,
        FlightMode::Rtl => 6,
        FlightMode::Circle => 7,
        FlightMode::Land => 9,
        FlightMode::Drift => 11,
        FlightMode::Sport => 13,
        FlightMode::Flip => 14,
        FlightMode::Autotune => 15,
        FlightMode::PosHold => 16,
        FlightMode::Brake => 17,
        FlightMode::Throw => 18,
        FlightMode::SmartRtl => 21,
        FlightMode::Unknown(number) => number,
    }
}

fn flight_mode(number: u32) -> FlightMode {
    FlightMode::NAMED
        .into_iter()
        .find(|&mode| mode_number(mode) == number)
        .unwrap_or(FlightMode::Unknown(number))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use mavlink::dialects::ardupilotmega::{
        GLOBAL_POSITION_INT_DATA, HEARTBEAT_DATA, SYS_STATUS_DATA,
    };

    pub(crate) fn from(system_id: u32) -> MavHeader {
        MavHeader {
            system_id,
            component_id: 1,
            sequence: 0,
        }
    }

    pub(crate) fn heartbeat(base_mode: MavModeFlag) -> MavMessage {
        MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode,
            custom_mode: 4,
            ..Default::default()
        })
    }

    fn position(relative_alt: i32) -> MavMessage {
        MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
            lat: -378_497_000,
            lon: 1_449_680_000,
            relative_alt,
            ..Default::default()
        })
    }

    #[test]
    fn heartbeat_gives_identity_mode_and_armed_state() {
        let mut telemetry = TelemetryImpl::default();
        telemetry.handle(
            &from(1),
            &heartbeat(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED),
            Instant::now(),
        );

        assert_eq!(telemetry.target(), Some(1));
        assert!(telemetry.state().armed);
        assert_eq!(telemetry.state().mode, FlightMode::Guided);
    }

    #[test]
    fn a_ground_station_heartbeat_is_not_a_vehicle() {
        let mut telemetry = TelemetryImpl::default();
        let station = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
            ..Default::default()
        });
        let now = Instant::now();
        telemetry.handle(&from(255), &station, now);

        assert_eq!(telemetry.target(), None);
        assert!(!telemetry.link_ok(now));
    }

    #[test]
    fn only_an_ardupilot_copter_is_followed_and_others_are_mentioned_once() {
        let beat = |mavtype, autopilot| {
            MavMessage::HEARTBEAT(HEARTBEAT_DATA {
                mavtype,
                autopilot,
                ..Default::default()
            })
        };
        let ardupilot = MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA;
        for other in [
            beat(MavType::MAV_TYPE_FIXED_WING, ardupilot),
            beat(MavType::MAV_TYPE_QUADROTOR, MavAutopilot::MAV_AUTOPILOT_PX4),
        ] {
            let mut telemetry = TelemetryImpl::default();
            let now = Instant::now();
            let told = telemetry.handle(&from(1), &other, now).expect("said why");
            assert!(told.starts_with("ignoring system 1: not an ArduPilot copter"));
            assert_eq!(telemetry.handle(&from(1), &other, now), None);
            assert_eq!(telemetry.target(), None);
        }
    }

    #[test]
    fn only_the_autopilot_component_speaks_for_the_vehicle() {
        let mut telemetry = TelemetryImpl::default();
        let now = Instant::now();
        let camera = MavHeader {
            component_id: 100,
            ..from(1)
        };
        telemetry.handle(&camera, &heartbeat(MavModeFlag::empty()), now);
        assert_eq!(telemetry.target(), None);

        telemetry.handle(&from(1), &heartbeat(MavModeFlag::empty()), now);
        let armed = heartbeat(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED);
        telemetry.handle(&camera, &armed, now);
        assert!(!telemetry.state().armed);
    }

    #[test]
    fn data_is_ignored_before_lock_on_and_from_other_systems() {
        let mut telemetry = TelemetryImpl::default();
        let now = Instant::now();
        telemetry.handle(&from(1), &position(10_000), now);
        assert_eq!(telemetry.state().position, None);

        telemetry.handle(&from(1), &heartbeat(MavModeFlag::empty()), now);
        telemetry.handle(&from(2), &position(10_000), now);
        assert_eq!(telemetry.state().position, None);
    }

    #[test]
    fn position_is_converted_to_degrees_and_metres() {
        let mut telemetry = TelemetryImpl::default();
        let now = Instant::now();
        telemetry.handle(&from(1), &heartbeat(MavModeFlag::empty()), now);
        telemetry.handle(&from(1), &position(10_500), now);

        let position = telemetry.state().position.expect("position received");
        assert!((position.latitude_deg - -37.8497).abs() < 1e-9);
        assert_eq!(position.relative_altitude_m, 10.5);
    }

    #[test]
    fn unknown_battery_values_are_none() {
        let mut telemetry = TelemetryImpl::default();
        let now = Instant::now();
        telemetry.handle(&from(1), &heartbeat(MavModeFlag::empty()), now);
        let unknown = MavMessage::SYS_STATUS(SYS_STATUS_DATA {
            voltage_battery: u16::MAX,
            battery_remaining: -1,
            ..Default::default()
        });
        telemetry.handle(&from(1), &unknown, now);

        assert_eq!(telemetry.state().battery_volts, None);
        assert_eq!(telemetry.state().battery_percent, None);
    }

    #[test]
    fn link_is_lost_just_after_the_timeout() {
        let mut telemetry = TelemetryImpl::default();
        let start = Instant::now();
        telemetry.handle(&from(1), &heartbeat(MavModeFlag::empty()), start);

        assert!(telemetry.link_ok(start + LINK_TIMEOUT));
        assert!(!telemetry.link_ok(start + LINK_TIMEOUT + Duration::from_millis(1)));
    }

    #[test]
    fn attitude_speed_battery_and_gps_are_converted() {
        use mavlink::dialects::ardupilotmega::{
            ATTITUDE_DATA, GPS_RAW_INT_DATA, GpsFixType, VFR_HUD_DATA,
        };
        let mut telemetry = TelemetryImpl::default();
        let now = Instant::now();
        telemetry.handle(&from(1), &heartbeat(MavModeFlag::empty()), now);
        for message in [
            MavMessage::ATTITUDE(ATTITUDE_DATA {
                yaw: std::f32::consts::FRAC_PI_2,
                ..Default::default()
            }),
            MavMessage::VFR_HUD(VFR_HUD_DATA {
                groundspeed: 3.0,
                climb: 0.5,
                heading: 90,
                ..Default::default()
            }),
            MavMessage::SYS_STATUS(SYS_STATUS_DATA {
                voltage_battery: 12_600,
                battery_remaining: 80,
                ..Default::default()
            }),
            MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
                fix_type: GpsFixType::GPS_FIX_TYPE_3D_FIX,
                satellites_visible: 10,
                ..Default::default()
            }),
        ] {
            telemetry.handle(&from(1), &message, now);
        }

        let state = telemetry.state();
        let attitude = state.attitude.expect("attitude received");
        assert!((attitude.yaw_deg - 90.0).abs() < 1e-4);
        assert_eq!(state.groundspeed_mps, Some(3.0));
        assert_eq!(state.climb_mps, Some(0.5));
        assert_eq!(state.heading_deg, Some(90));
        assert_eq!(state.battery_volts, Some(12.6));
        assert_eq!(state.battery_percent, Some(80));
        assert!(state.has_3d_fix);
        assert_eq!(state.satellites, Some(10));
    }

    #[test]
    fn a_second_vehicle_and_impossible_system_ids_are_ignored() {
        let mut telemetry = TelemetryImpl::default();
        let now = Instant::now();
        telemetry.handle(&from(300), &heartbeat(MavModeFlag::empty()), now);
        assert_eq!(telemetry.target(), None);

        telemetry.handle(&from(1), &heartbeat(MavModeFlag::empty()), now);
        telemetry.handle(
            &from(2),
            &heartbeat(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED),
            now,
        );
        assert_eq!(telemetry.target(), Some(1));
        assert!(!telemetry.state().armed);
    }

    #[test]
    fn unlocking_keeps_the_old_state_only_until_a_vehicle_is_heard_again() {
        let mut telemetry = TelemetryImpl::default();
        let now = Instant::now();
        telemetry.handle(&from(1), &heartbeat(MavModeFlag::empty()), now);
        telemetry.handle(&from(1), &position(10_000), now);

        telemetry.unlock();
        assert_eq!(telemetry.target(), None);
        assert_eq!(telemetry.last_target(), Some(1));
        telemetry.unlock(); // a second failed connection forgets nothing more
        assert_eq!(telemetry.last_target(), Some(1));
        assert!(!telemetry.link_ok(now));
        assert!(telemetry.state().position.is_some(), "still shown");
        telemetry.handle(&from(1), &position(20_000), now);
        let height = telemetry.state().position.map(|p| p.relative_altitude_m);
        assert_eq!(height, Some(10.0), "data is ignored until a heartbeat");

        // Another system may be followed now, and starts from nothing.
        telemetry.handle(&from(2), &heartbeat(MavModeFlag::empty()), now);
        assert_eq!(telemetry.target(), Some(2));
        assert_eq!(telemetry.state().position, None);
    }

    #[test]
    fn the_landed_state_says_whether_it_is_airborne() {
        use mavlink::dialects::ardupilotmega::EXTENDED_SYS_STATE_DATA;
        let mut telemetry = TelemetryImpl::default();
        let now = Instant::now();
        telemetry.handle(&from(1), &heartbeat(MavModeFlag::empty()), now);
        for (landed_state, airborne) in [
            (MavLandedState::MAV_LANDED_STATE_ON_GROUND, Some(false)),
            (MavLandedState::MAV_LANDED_STATE_IN_AIR, Some(true)),
            (MavLandedState::MAV_LANDED_STATE_UNDEFINED, None),
        ] {
            let message = MavMessage::EXTENDED_SYS_STATE(EXTENDED_SYS_STATE_DATA {
                landed_state,
                ..Default::default()
            });
            telemetry.handle(&from(1), &message, now);
            assert_eq!(telemetry.state().airborne, airborne);
        }
    }

    #[test]
    fn mission_progress_is_recorded() {
        use mavlink::dialects::ardupilotmega::{MISSION_CURRENT_DATA, MISSION_ITEM_REACHED_DATA};
        let mut telemetry = TelemetryImpl::default();
        let now = Instant::now();
        telemetry.handle(&from(1), &heartbeat(MavModeFlag::empty()), now);
        let current = MavMessage::MISSION_CURRENT(MISSION_CURRENT_DATA { seq: 3 });
        let reached = MavMessage::MISSION_ITEM_REACHED(MISSION_ITEM_REACHED_DATA { seq: 2 });
        telemetry.handle(&from(1), &current, now);
        telemetry.handle(&from(1), &reached, now);

        assert_eq!(telemetry.state().mission_current, Some(3));
        assert_eq!(telemetry.state().mission_reached, Some(2));
    }

    #[test]
    fn copter_mode_numbers_map_both_ways() {
        let names = [
            (0, "STABILIZE"),
            (1, "ACRO"),
            (2, "ALT_HOLD"),
            (3, "AUTO"),
            (4, "GUIDED"),
            (5, "LOITER"),
            (6, "RTL"),
            (7, "CIRCLE"),
            (9, "LAND"),
            (16, "POSHOLD"),
            (17, "BRAKE"),
            (21, "SMART_RTL"),
            (99, "MODE(99)"),
        ];
        for (number, name) in names {
            assert_eq!(flight_mode(number).to_string(), name);
            assert_eq!(mode_number(flight_mode(number)), number);
        }
        // No two modes may share a number, or one would be read back as the other.
        for mode in FlightMode::NAMED {
            assert_eq!(flight_mode(mode_number(mode)), mode);
        }
    }
}
