//! Flying to a point, or in a direction, in GUIDED mode. No I/O, time passed in.
//!
//! Neither message is acknowledged. A go-to is sent once. A velocity must be resent, because
//! ArduPilot stops the vehicle if it stops hearing it, and it ends with a velocity of zero.

use std::ops::RangeInclusive;
use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{
    MavFrame, MavMessage, PositionTargetTypemask, SET_POSITION_TARGET_GLOBAL_INT_DATA,
    SET_POSITION_TARGET_LOCAL_NED_DATA,
};

use crate::command::Target;
use crate::telemetry::VehicleState;

const RESEND_PERIOD: Duration = Duration::from_millis(500);
pub const MAX_GOTO_M: f64 = 500.0;
pub const MIN_HEIGHT_M: f32 = 2.0;
pub const MAX_HEIGHT_M: f32 = 100.0;
/// The speeds and durations a move accepts.
pub const MOVE_SPEED_MPS: RangeInclusive<f32> = 0.5..=10.0;
pub const MOVE_SECONDS: RangeInclusive<f32> = 1.0..=30.0;
const GUIDED: u32 = 4;

/// Ignore everything but velocity, and everything but position.
const VELOCITY_ONLY: u16 = 0x0DC7;
const POSITION_ONLY: u16 = 0x0DF8;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    North,
    South,
    East,
    West,
    Up,
    Down,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Movement {
    /// Fly to a point. Without a height, keep the present one.
    GoTo {
        latitude_deg: f64,
        longitude_deg: f64,
        height_m: Option<f32>,
    },
    Move {
        direction: Direction,
        metres_per_second: f32,
        seconds: f32,
    },
    Stop,
}

pub trait MovementClient {
    /// The messages that start a movement, replacing any under way, or why it is refused.
    fn start(
        &mut self,
        movement: Movement,
        target: Target,
        state: &VehicleState,
        now: Instant,
    ) -> Result<Vec<MavMessage>, String>;

    /// Call regularly: resends a velocity, and ends it when its time is up. Gives it up if the
    /// vehicle has left GUIDED or the link is lost.
    fn tick(&mut self, state: &VehicleState, link_ok: bool, now: Instant) -> Vec<MavMessage>;

    /// Stops resending, so the vehicle halts by itself.
    fn cancel(&mut self);

    fn moving(&self) -> bool;
}

pub fn make_movement_client() -> Box<dyn MovementClient> {
    Box::new(MovementClientImpl::default())
}

struct Velocity {
    target: Target,
    north_east_down: [f32; 3],
    until: Instant,
    next_send: Instant,
}

#[derive(Default)]
struct MovementClientImpl {
    velocity: Option<Velocity>,
}

impl MovementClient for MovementClientImpl {
    fn start(
        &mut self,
        movement: Movement,
        target: Target,
        state: &VehicleState,
        now: Instant,
    ) -> Result<Vec<MavMessage>, String> {
        if state.custom_mode != GUIDED || !state.armed {
            return Err("movement needs GUIDED mode, armed and airborne".to_string());
        }
        let Some(position) = state.position else {
            return Err("no position from the vehicle yet".to_string());
        };
        let height = position.relative_altitude_m;
        // Stopping is always allowed; going somewhere needs to be off the ground.
        if movement != Movement::Stop && height < 1.0 {
            return Err("take off first".to_string());
        }
        let message = match movement {
            Movement::Stop => {
                self.velocity = None;
                velocity_message(target, [0.0; 3])
            }
            Movement::GoTo {
                latitude_deg,
                longitude_deg,
                height_m,
            } => {
                let height_m = height_m.unwrap_or(height);
                let away = distance_m(
                    (position.latitude_deg, position.longitude_deg),
                    (latitude_deg, longitude_deg),
                );
                // A position that isn't a number gives a distance that isn't one either.
                if away.is_nan() || away > MAX_GOTO_M {
                    return Err(format!(
                        "that is {away:.0} m away; the limit is {MAX_GOTO_M} m"
                    ));
                }
                check_height(height_m)?;
                self.velocity = None;
                position_message(target, latitude_deg, longitude_deg, height_m)
            }
            Movement::Move {
                direction,
                metres_per_second: speed,
                seconds,
            } => {
                if !MOVE_SPEED_MPS.contains(&speed) {
                    return Err(format!(
                        "speed must be {}-{} m/s",
                        MOVE_SPEED_MPS.start(),
                        MOVE_SPEED_MPS.end()
                    ));
                }
                if !MOVE_SECONDS.contains(&seconds) {
                    return Err(format!(
                        "time must be {}-{} s",
                        MOVE_SECONDS.start(),
                        MOVE_SECONDS.end()
                    ));
                }
                let north_east_down = match direction {
                    Direction::North => [speed, 0.0, 0.0],
                    Direction::South => [-speed, 0.0, 0.0],
                    Direction::East => [0.0, speed, 0.0],
                    Direction::West => [0.0, -speed, 0.0],
                    Direction::Up => [0.0, 0.0, -speed],
                    Direction::Down => [0.0, 0.0, speed],
                };
                if matches!(direction, Direction::Up | Direction::Down) {
                    check_height(height - north_east_down[2] * seconds)?;
                }
                self.velocity = Some(Velocity {
                    target,
                    north_east_down,
                    until: now + Duration::from_secs_f32(seconds),
                    next_send: now + RESEND_PERIOD,
                });
                velocity_message(target, north_east_down)
            }
        };
        Ok(vec![message])
    }

    fn tick(&mut self, state: &VehicleState, link_ok: bool, now: Instant) -> Vec<MavMessage> {
        if !link_ok || state.custom_mode != GUIDED {
            self.velocity = None;
        }
        let Some(velocity) = &mut self.velocity else {
            return Vec::new();
        };
        if now >= velocity.until {
            let stop = velocity_message(velocity.target, [0.0; 3]);
            self.velocity = None;
            return vec![stop];
        }
        if now < velocity.next_send {
            return Vec::new();
        }
        velocity.next_send = now + RESEND_PERIOD;
        vec![velocity_message(velocity.target, velocity.north_east_down)]
    }

    fn cancel(&mut self) {
        self.velocity = None;
    }

    fn moving(&self) -> bool {
        self.velocity.is_some()
    }
}

fn check_height(height_m: f32) -> Result<(), String> {
    if (MIN_HEIGHT_M..=MAX_HEIGHT_M).contains(&height_m) {
        Ok(())
    } else {
        Err(format!(
            "height would be {height_m:.0} m; it must be {MIN_HEIGHT_M}-{MAX_HEIGHT_M} m"
        ))
    }
}

/// Near enough over a few kilometres.
fn distance_m(from: (f64, f64), to: (f64, f64)) -> f64 {
    const METRES_PER_DEGREE: f64 = 111_320.0;
    let north = (to.0 - from.0) * METRES_PER_DEGREE;
    let east = (to.1 - from.1) * METRES_PER_DEGREE * from.0.to_radians().cos();
    north.hypot(east)
}

fn velocity_message(target: Target, [vx, vy, vz]: [f32; 3]) -> MavMessage {
    MavMessage::SET_POSITION_TARGET_LOCAL_NED(SET_POSITION_TARGET_LOCAL_NED_DATA {
        vx,
        vy,
        vz,
        type_mask: PositionTargetTypemask::from_bits_truncate(VELOCITY_ONLY),
        target_system: target.system,
        target_component: target.component,
        coordinate_frame: MavFrame::MAV_FRAME_LOCAL_NED,
        ..Default::default()
    })
}

fn position_message(
    target: Target,
    latitude_deg: f64,
    longitude_deg: f64,
    height_m: f32,
) -> MavMessage {
    MavMessage::SET_POSITION_TARGET_GLOBAL_INT(SET_POSITION_TARGET_GLOBAL_INT_DATA {
        lat_int: (latitude_deg * 1e7).round() as i32,
        lon_int: (longitude_deg * 1e7).round() as i32,
        alt: height_m,
        type_mask: PositionTargetTypemask::from_bits_truncate(POSITION_ONLY),
        target_system: target.system,
        target_component: target.component,
        coordinate_frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
        ..Default::default()
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::telemetry::Position;

    const VEHICLE: Target = Target {
        system: 1,
        component: 1,
    };

    fn flying(height: f32) -> VehicleState {
        VehicleState {
            armed: true,
            custom_mode: GUIDED,
            position: Some(Position {
                latitude_deg: -37.85,
                longitude_deg: 144.97,
                relative_altitude_m: height,
            }),
            ..Default::default()
        }
    }

    fn north(seconds: f32) -> Movement {
        Movement::Move {
            direction: Direction::North,
            metres_per_second: 3.0,
            seconds,
        }
    }

    fn velocity_of(messages: &[MavMessage]) -> [f32; 3] {
        match messages {
            [MavMessage::SET_POSITION_TARGET_LOCAL_NED(data)] => {
                assert_eq!(data.type_mask.bits(), VELOCITY_ONLY);
                [data.vx, data.vy, data.vz]
            }
            other => panic!("expected one velocity, got {other:?}"),
        }
    }

    #[test]
    fn a_go_to_is_sent_once_keeping_the_height() {
        let mut client = make_movement_client();
        let go = Movement::GoTo {
            latitude_deg: -37.849,
            longitude_deg: 144.971,
            height_m: None,
        };
        let messages = client
            .start(go, VEHICLE, &flying(12.0), Instant::now())
            .expect("allowed");

        let [MavMessage::SET_POSITION_TARGET_GLOBAL_INT(data)] = &messages[..] else {
            panic!("expected one position");
        };
        assert_eq!((data.lat_int, data.lon_int), (-378_490_000, 1_449_710_000));
        assert_eq!(data.alt, 12.0);
        assert_eq!(data.type_mask.bits(), POSITION_ONLY);
        assert!(!client.moving());
    }

    #[test]
    fn a_far_or_badly_high_go_to_is_refused() {
        let mut client = make_movement_client();
        for (latitude_deg, height_m, reason) in [
            (-37.80, None, "away"),
            (-37.85, Some(500.0), "height"),
            (-37.85, Some(0.0), "height"),
        ] {
            let go = Movement::GoTo {
                latitude_deg,
                longitude_deg: 144.97,
                height_m,
            };
            let refusal = client
                .start(go, VEHICLE, &flying(10.0), Instant::now())
                .expect_err("refused");
            assert!(refusal.contains(reason), "{refusal}");
        }
    }

    #[test]
    fn movement_needs_guided_armed_positioned_and_airborne() {
        let mut client = make_movement_client();
        let on_ground = flying(0.0);
        let mut disarmed = flying(10.0);
        disarmed.armed = false;
        let mut loiter = flying(10.0);
        loiter.custom_mode = 5;
        let mut lost = flying(10.0);
        lost.position = None;
        for state in [on_ground.clone(), disarmed, loiter, lost] {
            let result = client.start(north(5.0), VEHICLE, &state, Instant::now());
            assert!(result.is_err(), "{state:?}");
        }
        let stop = client.start(Movement::Stop, VEHICLE, &on_ground, Instant::now());
        assert_eq!(velocity_of(&stop.expect("stop is allowed")), [0.0; 3]);
    }

    #[test]
    fn a_velocity_is_resent_and_then_ends_with_zero() {
        let mut client = make_movement_client();
        let start = Instant::now();
        let state = flying(10.0);
        let first = client.start(north(2.0), VEHICLE, &state, start);
        assert_eq!(velocity_of(&first.expect("allowed")), [3.0, 0.0, 0.0]);

        assert!(client.tick(&state, true, start).is_empty());
        let again = client.tick(&state, true, start + RESEND_PERIOD);
        assert_eq!(velocity_of(&again), [3.0, 0.0, 0.0]);

        let end = client.tick(&state, true, start + Duration::from_secs(2));
        assert_eq!(velocity_of(&end), [0.0; 3]);
        assert!(!client.moving());
    }

    #[test]
    fn each_direction_has_its_velocity() {
        let mut client = make_movement_client();
        for (direction, expected) in [
            (Direction::South, [-1.0, 0.0, 0.0]),
            (Direction::East, [0.0, 1.0, 0.0]),
            (Direction::West, [0.0, -1.0, 0.0]),
            (Direction::Up, [0.0, 0.0, -1.0]),
            (Direction::Down, [0.0, 0.0, 1.0]),
        ] {
            let movement = Movement::Move {
                direction,
                metres_per_second: 1.0,
                seconds: 2.0,
            };
            let sent = client.start(movement, VEHICLE, &flying(10.0), Instant::now());
            assert_eq!(velocity_of(&sent.expect("allowed")), expected);
        }
    }

    #[test]
    fn a_move_out_of_range_is_refused_and_starts_nothing() {
        for (metres_per_second, seconds) in [
            (0.4, 5.0),
            (10.1, 5.0),
            (-3.0, 5.0),
            (f32::NAN, 5.0),
            (3.0, 0.5),
            (3.0, 31.0),
            (3.0, -1.0),
            (3.0, f32::NAN),
            (3.0, f32::INFINITY),
        ] {
            let movement = Movement::Move {
                direction: Direction::North,
                metres_per_second,
                seconds,
            };
            let mut client = make_movement_client();
            let result = client.start(movement, VEHICLE, &flying(10.0), Instant::now());
            assert!(result.is_err(), "{metres_per_second} m/s for {seconds} s");
            assert!(!client.moving());
        }
    }

    #[test]
    fn a_go_to_a_position_that_is_not_a_number_is_refused() {
        for (latitude_deg, longitude_deg) in [(f64::NAN, 144.97), (-37.85, f64::NAN)] {
            let movement = Movement::GoTo {
                latitude_deg,
                longitude_deg,
                height_m: None,
            };
            let result =
                make_movement_client().start(movement, VEHICLE, &flying(10.0), Instant::now());
            assert!(result.is_err(), "{latitude_deg}, {longitude_deg}");
        }
    }

    #[test]
    fn going_down_into_the_ground_is_refused() {
        let down = Movement::Move {
            direction: Direction::Down,
            metres_per_second: 3.0,
            seconds: 5.0,
        };
        let result = make_movement_client().start(down, VEHICLE, &flying(10.0), Instant::now());
        assert!(result.is_err());
    }

    #[test]
    fn a_mode_change_a_lost_link_or_cancelling_ends_the_movement() {
        let mut client = make_movement_client();
        let now = Instant::now();
        let state = flying(10.0);
        let mut landing = flying(10.0);
        landing.custom_mode = 9;

        for (state_seen, link_ok) in [(&landing, true), (&state, false)] {
            client
                .start(north(5.0), VEHICLE, &state, now)
                .expect("allowed");
            assert!(client.tick(state_seen, link_ok, now).is_empty());
            assert!(!client.moving());
        }
        client
            .start(north(5.0), VEHICLE, &state, now)
            .expect("allowed");
        client.cancel();
        assert!(!client.moving());
    }
}
