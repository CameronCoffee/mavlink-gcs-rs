//! The egui windows for the ground station, built only with the `gui` feature: one per vehicle.
//!
//! Each vehicle has its own station, on its own thread (see `worker`), which runs exactly as it
//! does for the console: its window sends it requests, and gets back the text it prints and a copy
//! of the vehicle state ten times a second. The buttons build requests directly; only the text box
//! goes through the console's parser. Nothing is shared between vehicles.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use eframe::egui::{self, Color32, Pos2, Stroke, Vec2, ViewportId};

use crate::console::{go_to_point, parse_line};
use crate::fleet::VehicleAddress;
use crate::station::Input;
use crate::vehicle::{
    Command, Direction, FlightMode, MOVE_SECONDS, MOVE_SPEED_MPS, MissionRequest, Movement,
    Request, TAKEOFF_ALTITUDE_M, Vehicle, VehicleState,
};
use crate::worker::spawn_station;

const LOG_LINES: usize = 500;
const INDICATOR_RADIUS: f32 = 90.0;
/// How many degrees of pitch move the horizon by the indicator's whole radius.
const PITCH_SPAN_DEG: f32 = 45.0;
const ARC_STEPS: usize = 48;

const DIRECTIONS: [Direction; 6] = [
    Direction::North,
    Direction::South,
    Direction::East,
    Direction::West,
    Direction::Up,
    Direction::Down,
];
const MODES: [FlightMode; 6] = [
    FlightMode::Guided,
    FlightMode::Loiter,
    FlightMode::Auto,
    FlightMode::Brake,
    FlightMode::Stabilize,
    FlightMode::Rtl,
];

/// What the station thread last reported about the vehicle.
#[derive(Debug, Default, Clone)]
pub struct Snapshot {
    pub state: VehicleState,
    pub link_ok: bool,
}

/// The values typed or dragged into the command forms.
struct Form {
    takeoff_m: f32,
    latitude: String,
    longitude: String,
    height: String,
    speed_mps: f32,
    seconds: f32,
    typed: String,
}

impl Default for Form {
    fn default() -> Self {
        Self {
            takeoff_m: 10.0,
            latitude: String::new(),
            longitude: String::new(),
            height: String::new(),
            speed_mps: 2.0,
            seconds: 5.0,
            typed: String::new(),
        }
    }
}

/// What one vehicle's window shows, and the channels to its station thread.
struct VehiclePanel {
    name: String,
    snapshots: Receiver<Snapshot>,
    lines: Receiver<String>,
    commands: Sender<Input>,
    latest: Snapshot,
    log: VecDeque<String>,
    form: Form,
}

impl VehiclePanel {
    /// Starts the station thread, which connects to the vehicle and keeps trying. `viewport` is
    /// the window to repaint when there is something new.
    fn start(
        ctx: egui::Context,
        viewport: ViewportId,
        address: VehicleAddress,
        make_vehicle: fn() -> Box<dyn Vehicle>,
    ) -> Self {
        let (snapshot_sender, snapshots) = mpsc::channel();
        let (line_sender, lines) = mpsc::channel();

        let repaint = ctx.clone();
        let commands = spawn_station(
            &address,
            make_vehicle,
            move |state, link_ok| {
                let snapshot = Snapshot {
                    state: state.clone(),
                    link_ok,
                };
                if snapshot_sender.send(snapshot).is_ok() {
                    repaint.request_repaint_of(viewport);
                }
            },
            move |line| {
                if line_sender.send(line).is_ok() {
                    ctx.request_repaint_of(viewport);
                }
            },
        );
        let name = address.name;

        Self {
            name,
            snapshots,
            lines,
            commands,
            latest: Snapshot::default(),
            log: VecDeque::new(),
            form: Form::default(),
        }
    }

    fn receive(&mut self) {
        while let Ok(snapshot) = self.snapshots.try_recv() {
            self.latest = snapshot;
        }
        while let Ok(line) = self.lines.try_recv() {
            // The status line repeats the readout, so keep it out of the log.
            if !is_status_line(&line) {
                self.log.push_back(line);
            }
        }
        while self.log.len() > LOG_LINES {
            self.log.pop_front();
        }
    }

    fn send(&self, input: Input) {
        // Fails only when the station thread has gone, and there is nothing useful to do then.
        let _ = self.commands.send(input);
    }

    fn ask(&self, request: Request) {
        self.send(Input::Request(request));
    }

    fn command_panel(&mut self, ui: &mut egui::Ui) {
        ui.heading("Commands");
        ui.add_enabled_ui(self.latest.link_ok, |ui| {
            ui.horizontal(|ui| {
                self.command_button(ui, "Arm", Command::arm());
                self.command_button(ui, "Disarm", Command::disarm());
            });
            ui.horizontal(|ui| {
                if ui.button("Take off").clicked()
                    && let Some(command) = Command::takeoff(to_tenths(self.form.takeoff_m))
                {
                    self.ask(Request::Command(command));
                }
                ui.add(
                    egui::DragValue::new(&mut self.form.takeoff_m)
                        .range(TAKEOFF_ALTITUDE_M)
                        .fixed_decimals(1)
                        .suffix(" m"),
                );
            });
            ui.horizontal(|ui| {
                self.command_button(ui, "Land", Command::land());
                self.command_button(ui, "Pause", Command::pause());
                self.command_button(ui, "Resume", Command::resume());
            });

            ui.separator();
            ui.label("Mode");
            ui.horizontal_wrapped(|ui| {
                for mode in MODES {
                    let label = mode.to_string().to_lowercase();
                    self.command_button(ui, &label, Command::set_mode(mode));
                }
            });

            ui.separator();
            ui.label("Go to (GUIDED)");
            ui.horizontal(|ui| {
                ui.label("lat");
                ui.add(egui::TextEdit::singleline(&mut self.form.latitude).desired_width(80.0));
                ui.label("lon");
                ui.add(egui::TextEdit::singleline(&mut self.form.longitude).desired_width(80.0));
            });
            ui.horizontal(|ui| {
                ui.label("height");
                ui.add(egui::TextEdit::singleline(&mut self.form.height).desired_width(40.0));
                ui.label("m");
                if ui.button("Go").clicked() {
                    self.send(go_to_input(
                        &self.form.latitude,
                        &self.form.longitude,
                        &self.form.height,
                    ));
                }
            });
            if ui.button("Use current position").clicked()
                && let Some(position) = self.latest.state.position
            {
                self.form.latitude = format!("{:.6}", position.latitude_deg);
                self.form.longitude = format!("{:.6}", position.longitude_deg);
            }

            ui.separator();
            ui.label("Move (GUIDED)");
            ui.horizontal(|ui| {
                ui.add(
                    egui::DragValue::new(&mut self.form.speed_mps)
                        .range(MOVE_SPEED_MPS)
                        .speed(0.1)
                        .suffix(" m/s"),
                );
                ui.add(
                    egui::DragValue::new(&mut self.form.seconds)
                        .range(MOVE_SECONDS)
                        .suffix(" s"),
                );
            });
            ui.horizontal_wrapped(|ui| {
                for direction in DIRECTIONS {
                    let movement = move_movement(direction, self.form.speed_mps, self.form.seconds);
                    self.request_button(ui, &direction.to_string(), Request::Fly(movement));
                }
            });
            self.request_button(ui, "Stop", Request::Fly(Movement::Stop));

            ui.separator();
            ui.label("Mission");
            ui.horizontal(|ui| {
                let square = MissionRequest::Square {
                    side_m: MissionRequest::DEFAULT_SQUARE_SIDE_M,
                    altitude_m: MissionRequest::DEFAULT_SQUARE_ALTITUDE_M,
                };
                self.request_button(ui, "Upload square", Request::Mission(square));
                self.request_button(ui, "Show", Request::Mission(MissionRequest::Show));
                self.request_button(ui, "Fly", Request::Mission(MissionRequest::Fly));
            });
        });
    }

    fn command_button(&self, ui: &mut egui::Ui, label: &str, command: Command) {
        self.request_button(ui, label, Request::Command(command));
    }

    fn request_button(&self, ui: &mut egui::Ui, label: &str, request: Request) {
        if ui.button(label).clicked() {
            self.ask(request);
        }
    }

    fn log_panel(&mut self, ui: &mut egui::Ui) {
        egui::ScrollArea::vertical()
            .max_height(140.0)
            .stick_to_bottom(true)
            .auto_shrink([false, true])
            .show(ui, |ui| {
                for line in &self.log {
                    ui.monospace(line);
                }
            });
        let response = ui.add(
            egui::TextEdit::singleline(&mut self.form.typed)
                .hint_text("type a command, e.g. arm, then press Enter")
                .desired_width(f32::INFINITY),
        );
        if response.lost_focus() && ui.input(|input| input.key_pressed(egui::Key::Enter)) {
            let line = std::mem::take(&mut self.form.typed);
            if !line.trim().is_empty() {
                self.send(parse_line(&line));
            }
            response.request_focus();
        }
    }

    fn show(&mut self, ui: &mut egui::Ui) {
        self.receive();
        // The name is part of each panel's id, so no two windows share what egui remembers.
        let name = self.name.clone();
        egui::Panel::bottom(("log", name.as_str()))
            .resizable(false)
            .show(ui, |ui| self.log_panel(ui));
        egui::Panel::left(("commands", name.as_str()))
            .resizable(false)
            .show(ui, |ui| self.command_panel(ui));
        egui::CentralPanel::default().show(ui, |ui| self.telemetry_panel(ui));
    }

    fn telemetry_panel(&self, ui: &mut egui::Ui) {
        let state = &self.latest.state;
        ui.horizontal(|ui| {
            ui.heading(&self.name);
            let (text, colour) = if self.latest.link_ok {
                ("LINK OK", Color32::LIGHT_GREEN)
            } else {
                ("NO LINK", Color32::LIGHT_RED)
            };
            ui.colored_label(colour, text);
            if self.latest.link_ok {
                ui.strong(state.mode.to_string());
                if state.armed {
                    ui.colored_label(Color32::LIGHT_RED, "ARMED");
                } else {
                    ui.label("disarmed");
                }
            }
        });
        ui.separator();
        ui.horizontal(|ui| {
            egui::Grid::new("readout")
                .num_columns(2)
                .spacing([16.0, 4.0])
                .show(ui, |ui| {
                    for (name, value) in readout(state) {
                        ui.label(name);
                        ui.monospace(value);
                        ui.end_row();
                    }
                });
            ui.add_space(16.0);
            attitude_indicator(ui, state);
        });
    }
}

/// The size each window opens at.
pub const WINDOW_SIZE: [f32; 2] = [820.0, 620.0];

/// The first vehicle is shown in the program's main window, and each of the others in a window of
/// its own.
pub struct GcsApp {
    windows: Vec<VehicleWindow>,
}

struct VehicleWindow {
    title: String,
    name: String,
    viewport: ViewportId,
    panel: Arc<Mutex<VehiclePanel>>,
    hidden: Arc<AtomicBool>,
}

impl GcsApp {
    /// Starts a station for each vehicle.
    pub fn start(
        ctx: egui::Context,
        fleet: Vec<VehicleAddress>,
        make_vehicle: fn() -> Box<dyn Vehicle>,
    ) -> Self {
        let windows = fleet
            .into_iter()
            .enumerate()
            .map(|(index, address)| {
                let viewport = if index == 0 {
                    ViewportId::ROOT
                } else {
                    ViewportId::from_hash_of(&address.name)
                };
                VehicleWindow {
                    title: window_title(&address),
                    name: address.name.clone(),
                    viewport,
                    panel: Arc::new(Mutex::new(VehiclePanel::start(
                        ctx.clone(),
                        viewport,
                        address,
                        make_vehicle,
                    ))),
                    hidden: Arc::default(),
                }
            })
            .collect();
        Self { windows }
    }
}

impl eframe::App for GcsApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let Some((main, others)) = self.windows.split_first() else {
            return;
        };

        // Closing a vehicle's window only hides it: its station carries on, and this brings it back.
        if others.iter().any(|w| w.hidden.load(Ordering::Relaxed)) {
            egui::Panel::top("hidden windows").show(ui, |ui| {
                ui.horizontal(|ui| {
                    for window in others {
                        if window.hidden.load(Ordering::Relaxed)
                            && ui.button(format!("Show {}", window.name)).clicked()
                        {
                            window.hidden.store(false, Ordering::Relaxed);
                        }
                    }
                });
            });
        }
        lock(&main.panel).show(ui);

        for window in others {
            if window.hidden.load(Ordering::Relaxed) {
                lock(&window.panel).receive(); // so that nothing piles up unread
                continue;
            }
            let panel = Arc::clone(&window.panel);
            let hidden = Arc::clone(&window.hidden);
            ui.ctx().show_viewport_deferred(
                window.viewport,
                egui::ViewportBuilder::default()
                    .with_title(&window.title)
                    .with_inner_size(WINDOW_SIZE),
                move |ui, _| {
                    if ui.input(|input| input.viewport().close_requested()) {
                        hidden.store(true, Ordering::Relaxed);
                        ui.ctx().request_repaint_of(ViewportId::ROOT);
                    } else {
                        lock(&panel).show(ui);
                    }
                },
            );
        }
    }
}

/// A panic while drawing ends the program, so a poisoned lock is of no further interest.
fn lock(panel: &Mutex<VehiclePanel>) -> MutexGuard<'_, VehiclePanel> {
    panel.lock().unwrap_or_else(PoisonError::into_inner)
}

pub fn window_title(address: &VehicleAddress) -> String {
    let VehicleAddress { name, host, port } = address;
    format!("{name} - MAVLink ground station ({host}:{port})")
}

fn is_status_line(line: &str) -> bool {
    line.contains(" | GPS ")
}

/// What the go-to form asks for. A blank height means "stay at this height".
pub fn go_to_input(latitude: &str, longitude: &str, height: &str) -> Input {
    let height = Some(height).filter(|text| !text.trim().is_empty());
    match go_to_point(latitude, longitude, height) {
        Some(movement) => Input::Request(Request::Fly(movement)),
        None => Input::Message(
            "go to needs a latitude and a longitude in degrees; height is optional".to_string(),
        ),
    }
}

/// A number as a box with one decimal place shows it. egui displays a typed value rounded but keeps
/// all of its digits, so round before sending it.
fn to_tenths(value: f32) -> f32 {
    (value * 10.0).round() / 10.0
}

/// What a move button asks for, to the precision the form shows.
pub fn move_movement(direction: Direction, speed_mps: f32, seconds: f32) -> Movement {
    Movement::Move {
        direction,
        metres_per_second: to_tenths(speed_mps),
        seconds: seconds.round(),
    }
}

/// Label and value for each row of the telemetry readout.
pub fn readout(state: &VehicleState) -> Vec<(&'static str, String)> {
    let or_dash = |value: Option<String>| value.unwrap_or_else(|| "-".to_string());
    let position = state.position;
    let gps = if state.has_3d_fix {
        "3D fix"
    } else {
        "no 3D fix"
    };
    vec![
        (
            "Latitude",
            or_dash(position.map(|p| format!("{:.6}", p.latitude_deg))),
        ),
        (
            "Longitude",
            or_dash(position.map(|p| format!("{:.6}", p.longitude_deg))),
        ),
        (
            "Altitude",
            or_dash(position.map(|p| format!("{:.1} m", p.relative_altitude_m))),
        ),
        (
            "Heading",
            or_dash(state.heading_deg.map(|degrees| format!("{degrees}°"))),
        ),
        (
            "Ground speed",
            or_dash(state.groundspeed_mps.map(|speed| format!("{speed:.1} m/s"))),
        ),
        (
            "Climb rate",
            or_dash(state.climb_mps.map(|climb| format!("{climb:.1} m/s"))),
        ),
        (
            "Battery",
            or_dash(
                state
                    .battery_volts
                    .map(|volts| match state.battery_percent {
                        Some(percent) => format!("{volts:.1} V  {percent}%"),
                        None => format!("{volts:.1} V"),
                    }),
            ),
        ),
        (
            "GPS",
            match state.satellites {
                Some(satellites) => format!("{gps} ({satellites} sats)"),
                None => gps.to_string(),
            },
        ),
        (
            "Mission item",
            or_dash(state.mission_current.map(|item| item.to_string())),
        ),
    ]
}

/// The sky part of an artificial horizon, as points relative to the centre of a circle of this
/// radius (y increases downwards). Positive roll is right wing down; positive pitch is nose up.
pub fn sky_outline(roll_deg: f32, pitch_deg: f32, radius: f32) -> Vec<Vec2> {
    let roll = roll_deg.to_radians();
    // Where the sky is, seen from the vehicle: straight up the screen when level, and rotating
    // away from the lowered wing as the vehicle rolls.
    let sky = Vec2::new(-roll.sin(), -roll.cos());
    // Pitching up moves the horizon down the screen, away from the sky.
    let offset = (-pitch_deg / PITCH_SPAN_DEG * radius).clamp(-radius, radius);
    // The horizon line is `offset` along the sky direction from the centre, so the arc of the
    // circle on the sky's side of it is centred on the sky direction.
    let half_angle = (offset / radius).clamp(-1.0, 1.0).acos();
    let middle = sky.y.atan2(sky.x);
    (0..=ARC_STEPS)
        .map(|step| {
            let fraction = step as f32 / ARC_STEPS as f32;
            let angle = middle - half_angle + 2.0 * half_angle * fraction;
            Vec2::new(angle.cos(), angle.sin()) * radius
        })
        .collect()
}

fn attitude_indicator(ui: &mut egui::Ui, state: &VehicleState) {
    let size = Vec2::splat(INDICATOR_RADIUS * 2.0 + 8.0);
    let (response, painter) = ui.allocate_painter(size, egui::Sense::hover());
    let centre = response.rect.center();
    let ground = Color32::from_rgb(120, 80, 40);
    let sky = Color32::from_rgb(70, 130, 200);

    painter.circle_filled(centre, INDICATOR_RADIUS, ground);
    if let Some(attitude) = state.attitude {
        let points: Vec<Pos2> =
            sky_outline(attitude.roll_deg, attitude.pitch_deg, INDICATOR_RADIUS)
                .into_iter()
                .map(|offset| centre + offset)
                .collect();
        painter.add(egui::Shape::convex_polygon(points, sky, Stroke::NONE));
    }
    painter.circle_stroke(centre, INDICATOR_RADIUS, Stroke::new(2.0, Color32::GRAY));

    // The vehicle itself, fixed at the centre.
    let mark = Stroke::new(3.0, Color32::YELLOW);
    painter.line_segment(
        [centre - Vec2::new(30.0, 0.0), centre - Vec2::new(10.0, 0.0)],
        mark,
    );
    painter.line_segment(
        [centre + Vec2::new(10.0, 0.0), centre + Vec2::new(30.0, 0.0)],
        mark,
    );
    painter.circle_filled(centre, 3.0, Color32::YELLOW);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vehicle::Position;

    #[test]
    fn the_go_to_form_takes_a_point_with_or_without_a_height() {
        let go = |height_m| {
            Input::Request(Request::Fly(Movement::GoTo {
                latitude_deg: -37.8,
                longitude_deg: 144.9,
                height_m,
            }))
        };
        assert_eq!(go_to_input(" -37.8 ", "144.9", ""), go(None));
        assert_eq!(go_to_input("-37.8", "144.9", " 20 "), go(Some(20.0)));
    }

    #[test]
    fn a_blank_field_is_never_filled_by_the_next_one() {
        for (latitude, longitude, height) in [
            ("-37.8", "", "20"),
            ("", "30", "20"),
            ("-37,8", "144.9", ""),
        ] {
            let input = go_to_input(latitude, longitude, height);
            assert!(matches!(input, Input::Message(_)), "{input:?}");
        }
    }

    #[test]
    fn a_take_off_height_keeps_one_decimal_place() {
        assert_eq!(to_tenths(1.5), 1.5);
        assert_eq!(to_tenths(1.54), 1.5);
        assert_eq!(to_tenths(10.0), 10.0);
    }

    #[test]
    fn a_move_is_rounded_to_what_the_form_shows() {
        let movement = move_movement(Direction::East, 2.04, 4.6);
        assert_eq!(movement.to_string(), "move east 2 5");
    }

    #[test]
    fn the_readout_shows_dashes_until_telemetry_arrives() {
        let rows = readout(&VehicleState::default());
        assert_eq!(rows[0], ("Latitude", "-".to_string()));
        assert_eq!(rows.last().map(|row| row.0), Some("Mission item"));
    }

    #[test]
    fn the_readout_formats_position_and_battery() {
        let state = VehicleState {
            position: Some(Position {
                latitude_deg: -37.8487,
                longitude_deg: 144.969,
                relative_altitude_m: 12.34,
            }),
            battery_volts: Some(12.6),
            battery_percent: Some(87),
            ..Default::default()
        };
        let rows = readout(&state);
        assert_eq!(rows[0].1, "-37.848700");
        assert_eq!(rows[2].1, "12.3 m");
        assert_eq!(rows[6].1, "12.6 V  87%");
    }

    #[test]
    fn a_level_horizon_puts_the_sky_in_the_top_half() {
        let points = sky_outline(0.0, 0.0, 100.0);
        assert!(points.iter().all(|point| point.y <= 0.01), "{points:?}");
        assert!(points.iter().any(|point| point.y < -99.0));
    }

    #[test]
    fn pitching_up_lowers_the_horizon() {
        let level = sky_outline(0.0, 0.0, 100.0);
        let up = sky_outline(0.0, 20.0, 100.0);
        let lowest = |points: &[Vec2]| points.iter().map(|point| point.y).fold(f32::MIN, f32::max);
        assert!(lowest(&up) > lowest(&level) + 30.0);
    }

    #[test]
    fn rolling_right_puts_the_sky_on_the_left() {
        let points = sky_outline(90.0, 0.0, 100.0);
        assert!(points.iter().all(|point| point.x <= 0.01), "{points:?}");
    }

    #[test]
    fn a_steep_pitch_stays_inside_the_circle() {
        for pitch in [-90.0, -60.0, 60.0, 90.0] {
            for point in sky_outline(30.0, pitch, 100.0) {
                assert!(point.length() <= 100.01, "{pitch}: {point:?}");
            }
        }
    }

    #[test]
    fn the_status_line_is_kept_out_of_the_log() {
        assert!(is_status_line(
            "GUIDED ARMED | 1, 2 alt 3 | GPS 3D (10 sats)"
        ));
        assert!(!is_status_line("sending arm"));
    }
}
