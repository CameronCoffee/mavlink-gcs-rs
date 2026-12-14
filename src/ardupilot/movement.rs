//! Flying to a point, or in a direction, in GUIDED mode. No I/O, time passed in.
//!
//! Neither message is acknowledged. A go-to is sent once. A velocity must be resent, because
//! ArduPilot stops the vehicle if it stops hearing it, and it ends with a velocity of zero.

use std::time::{Duration, Instant};

use mavlink::dialects::ardupilotmega::{
    MavFrame, MavMessage, PositionTargetTypemask, SET_POSITION_TARGET_GLOBAL_INT_DATA,
    SET_POSITION_TARGET_LOCAL_NED_DATA,
};

use crate::ardupilot::command::Target;
use crate::vehicle::{
    Destination, Direction, FlightMode, Movement, Position, Refusal, VehicleState, Velocity,
};

const RESEND_PERIOD: Duration = Duration::from_millis(500);
pub const MAX_GOTO_M: f64 = 500.0;
pub const MIN_HEIGHT_M: f32 = 2.0;
pub const MAX_HEIGHT_M: f32 = 100.0;

/// Ignore everything but velocity, and everything but position.
const VELOCITY_ONLY: u16 = 0x0DC7;
const POSITION_ONLY: u16 = 0x0DF8;

pub trait MovementClient {
    /// The messages that start a movement, replacing any under way, or why it is refused. A stop is
    /// never refused: it is a velocity of zero, which only a vehicle in GUIDED acts on.
    fn start(
        &mut self,
        movement: Movement,
        target: Target,
        state: &VehicleState,
        now: Instant,
    ) -> Result<Vec<MavMessage>, Refusal>;

    /// Call regularly: resends a velocity, and ends it when its time is up. Gives it up if the
    /// vehicle has left GUIDED or the link is lost.
    fn tick(&mut self, state: &VehicleState, link_ok: bool, now: Instant) -> Vec<MavMessage>;

    /// Stops resending, so the vehicle halts by itself. True if there was a movement to stop.
    fn cancel(&mut self) -> bool;

    /// True while a velocity is being resent.
    fn moving(&self) -> bool;
}

pub fn make_movement_client() -> Box<dyn MovementClient> {
    Box::new(MovementClientImpl::default())
}

/// A velocity under way.
struct Resend {
    target: Target,
    north_east_down: [f32; 3],
    until: Instant,
    next_send: Instant,
}

#[derive(Default)]
struct MovementClientImpl {
    velocity: Option<Resend>,
}

impl MovementClient for MovementClientImpl {
    fn start(
        &mut self,
        movement: Movement,
        target: Target,
        state: &VehicleState,
        now: Instant,
    ) -> Result<Vec<MavMessage>, Refusal> {
        let message = match movement {
            Movement::Stop => {
                self.velocity = None;
                velocity_message(target, [0.0; 3])
            }
            Movement::GoTo(Destination {
                latitude_deg,
                longitude_deg,
                height_m,
            }) => {
                let position = flying_position(state)?;
                let height = position.relative_altitude_m;
                let height_m = height_m.unwrap_or(height);
                let away = distance_m(
                    (position.latitude_deg, position.longitude_deg),
                    (latitude_deg, longitude_deg),
                );
                if away > MAX_GOTO_M {
                    return Err(Refusal::TooFar {
                        away_m: away,
                        limit_m: MAX_GOTO_M,
                    });
                }
                check_height(height, height_m)?;
                self.velocity = None;
                position_message(target, latitude_deg, longitude_deg, height_m)
            }
            Movement::Move(Velocity {
                direction,
                metres_per_second: speed,
                seconds,
            }) => {
                let height = flying_position(state)?.relative_altitude_m;
                let north_east_down = match direction {
                    Direction::North => [speed, 0.0, 0.0],
                    Direction::South => [-speed, 0.0, 0.0],
                    Direction::East => [0.0, speed, 0.0],
                    Direction::West => [0.0, -speed, 0.0],
                    Direction::Up => [0.0, 0.0, -speed],
                    Direction::Down => [0.0, 0.0, speed],
                };
                if matches!(direction, Direction::Up | Direction::Down) {
                    check_height(height, height - north_east_down[2] * seconds)?;
                }
                self.velocity = Some(Resend {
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
        if !link_ok || state.mode != FlightMode::Guided {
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

    fn cancel(&mut self) -> bool {
        self.velocity.take().is_some()
    }

    fn moving(&self) -> bool {
        self.velocity.is_some()
    }
}

/// Where the vehicle is, if it can be told to go somewhere from there.
fn flying_position(state: &VehicleState) -> Result<Position, Refusal> {
    if state.mode != FlightMode::Guided || !state.armed {
        return Err(Refusal::NotGuidedAndArmed);
    }
    let Some(position) = state.position else {
        return Err(Refusal::NoPosition);
    };
    // Height is measured from home, so it only stands in when the vehicle doesn't say.
    let height = position.relative_altitude_m;
    if !state.airborne.unwrap_or(height >= 1.0) {
        return Err(Refusal::NotAirborne);
    }
    Ok(position)
}

/// Refuses a height outside the limits, unless it is no further outside than the present one: from
/// above the ceiling the vehicle must still be able to come down.
fn check_height(from_m: f32, to_m: f32) -> Result<(), Refusal> {
    if to_m >= MIN_HEIGHT_M.min(from_m) && to_m <= MAX_HEIGHT_M.max(from_m) {
        Ok(())
    } else {
        Err(Refusal::BadHeight {
            to_m,
            min_m: MIN_HEIGHT_M,
            max_m: MAX_HEIGHT_M,
        })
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

    const VEHICLE: Target = Target {
        system: 1,
        component: 1,
    };

    fn flying(height: f32) -> VehicleState {
        VehicleState {
            armed: true,
            mode: FlightMode::Guided,
            position: Some(Position {
                latitude_deg: -37.85,
                longitude_deg: 144.97,
                relative_altitude_m: height,
            }),
            ..Default::default()
        }
    }

    fn north(seconds: f32) -> Movement {
        Movement::velocity(Direction::North, 3.0, seconds).expect("in range")
    }

    fn go_to(latitude_deg: f64, height_m: Option<f32>) -> Movement {
        Movement::go_to(latitude_deg, 144.97, height_m).expect("in range")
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
        let go = Movement::go_to(-37.849, 144.971, None).expect("in range");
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
            let go = go_to(latitude_deg, height_m);
            let refusal = client
                .start(go, VEHICLE, &flying(10.0), Instant::now())
                .expect_err("refused");
            assert!(refusal.to_string().contains(reason), "{refusal}");
        }
    }

    #[test]
    fn movement_needs_guided_armed_positioned_and_airborne() {
        let mut client = make_movement_client();
        let on_ground = flying(0.0);
        let mut disarmed = flying(10.0);
        disarmed.armed = false;
        let mut loiter = flying(10.0);
        loiter.mode = FlightMode::Loiter;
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
            let movement = Movement::velocity(direction, 1.0, 2.0).expect("in range");
            let sent = client.start(movement, VEHICLE, &flying(10.0), Instant::now());
            assert_eq!(velocity_of(&sent.expect("allowed")), expected);
        }
    }

    #[test]
    fn going_down_into_the_ground_is_refused() {
        let down = Movement::velocity(Direction::Down, 3.0, 5.0).expect("in range");
        let result = make_movement_client().start(down, VEHICLE, &flying(10.0), Instant::now());
        assert!(result.is_err());
    }

    #[test]
    fn a_height_already_outside_the_limits_may_be_corrected_but_not_worsened() {
        let vertical = |direction| Movement::velocity(direction, 1.0, 5.0).expect("in range");
        let allowed = |movement, height| {
            let mut state = flying(height);
            state.airborne = Some(true);
            make_movement_client()
                .start(movement, VEHICLE, &state, Instant::now())
                .is_ok()
        };
        assert!(allowed(vertical(Direction::Down), 150.0));
        assert!(!allowed(vertical(Direction::Up), 150.0));
        assert!(
            allowed(vertical(Direction::Up), -6.0),
            "still below, but higher"
        );
        assert!(!allowed(vertical(Direction::Down), 1.5));

        let level = go_to(-37.85, None);
        assert!(allowed(level, 150.0));
        assert!(allowed(level, 1.6));
    }

    #[test]
    fn the_vehicle_says_whether_it_is_airborne() {
        let north = north(5.0);
        let start = |state: &VehicleState| {
            make_movement_client().start(north, VEHICLE, state, Instant::now())
        };
        let mut below_home = flying(-3.0);
        below_home.airborne = Some(true);
        assert!(start(&below_home).is_ok());

        let mut on_a_roof = flying(20.0);
        on_a_roof.airborne = Some(false);
        assert_eq!(start(&on_a_roof).err(), Some(Refusal::NotAirborne));
    }

    #[test]
    fn a_mode_change_a_lost_link_or_cancelling_ends_the_movement() {
        let mut client = make_movement_client();
        let now = Instant::now();
        let state = flying(10.0);
        let mut landing = flying(10.0);
        landing.mode = FlightMode::Land;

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
        assert!(client.cancel());
        assert!(!client.moving());
        assert!(!client.cancel(), "nothing left to stop");
    }
}
