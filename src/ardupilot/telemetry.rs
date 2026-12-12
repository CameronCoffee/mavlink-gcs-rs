//! Applies MAVLink messages to the latest known state of one vehicle, and tracks link health.

use std::time::{Duration, Instant};

use crate::vehicle::{Attitude, FlightMode, Position, VehicleState};
use mavlink::MavHeader;
use mavlink::dialects::ardupilotmega::{MavAutopilot, MavMessage, MavModeFlag};

pub const LINK_TIMEOUT: Duration = Duration::from_secs(3);

#[derive(Debug, Default)]
struct TelemetryImpl {
    /// System id of the vehicle we locked onto: the first autopilot heartbeat seen.
    target: Option<u8>,
    last_heartbeat: Option<Instant>,
    state: VehicleState,
}

/// The latest known state of one vehicle, and the health of the link to it.
pub trait Telemetry {
    fn state(&self) -> &VehicleState;

    fn target(&self) -> Option<u8>;

    /// True while vehicle heartbeats keep arriving within the timeout.
    fn link_ok(&self, now: Instant) -> bool;

    fn handle(&mut self, header: &MavHeader, message: &MavMessage, now: Instant);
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

    fn link_ok(&self, now: Instant) -> bool {
        self.last_heartbeat
            .is_some_and(|last| now.duration_since(last) <= LINK_TIMEOUT)
    }

    fn handle(&mut self, header: &MavHeader, message: &MavMessage, now: Instant) {
        let Ok(sender) = u8::try_from(header.system_id) else {
            return;
        };

        if let MavMessage::HEARTBEAT(heartbeat) = message {
            // Ground stations and cameras send heartbeats too; only an autopilot is a vehicle.
            if heartbeat.autopilot == MavAutopilot::MAV_AUTOPILOT_INVALID {
                return;
            }
            if *self.target.get_or_insert(sender) != sender {
                return;
            }
            self.last_heartbeat = Some(now);
            self.state.mode = flight_mode(heartbeat.custom_mode);
            self.state.armed = heartbeat
                .base_mode
                .contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED);
            return;
        }

        // Ignore data until locked on, and from any other system on the link.
        if self.target != Some(sender) {
            return;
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
            MavMessage::MISSION_CURRENT(data) => self.state.mission_current = Some(data.seq),
            MavMessage::MISSION_ITEM_REACHED(data) => self.state.mission_reached = Some(data.seq),
            _ => {}
        }
    }
}

/// ArduCopter's numbers for the flight modes.
const COPTER_MODES: [(u32, FlightMode); 17] = [
    (0, FlightMode::Stabilize),
    (1, FlightMode::Acro),
    (2, FlightMode::AltHold),
    (3, FlightMode::Auto),
    (4, FlightMode::Guided),
    (5, FlightMode::Loiter),
    (6, FlightMode::Rtl),
    (7, FlightMode::Circle),
    (9, FlightMode::Land),
    (11, FlightMode::Drift),
    (13, FlightMode::Sport),
    (14, FlightMode::Flip),
    (15, FlightMode::Autotune),
    (16, FlightMode::PosHold),
    (17, FlightMode::Brake),
    (18, FlightMode::Throw),
    (21, FlightMode::SmartRtl),
];

fn flight_mode(number: u32) -> FlightMode {
    COPTER_MODES
        .iter()
        .find(|(known, _)| *known == number)
        .map_or(FlightMode::Unknown(number), |&(_, mode)| mode)
}

pub fn mode_number(mode: FlightMode) -> u32 {
    if let FlightMode::Unknown(number) = mode {
        return number;
    }
    COPTER_MODES
        .iter()
        .find(|(_, known)| *known == mode)
        .map(|&(number, _)| number)
        .expect("every named mode has a number")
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
        for &(number, mode) in &COPTER_MODES {
            assert_eq!(mode_number(mode), number);
        }
    }
}
