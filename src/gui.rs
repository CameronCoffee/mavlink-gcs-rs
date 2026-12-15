//! The egui windows for the ground station, built only with the `gui` feature: one per vehicle.
//!
//! Each vehicle has its own station, on its own thread (see `station_thread`), which runs exactly as it
//! does for the console. The stations are started by the caller: each window sends its station
//! requests, and gets back the text it prints and a copy of the vehicle state ten times a second. The buttons build requests directly; only the text box
//! goes through the console's parser. Nothing is shared between vehicles.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant, SystemTime};

use eframe::egui::{self, Color32, Pos2, Stroke, Vec2, ViewportId};

use crate::console::{go_to_point, parse_line};
use crate::fleet::{VehicleAddress, host_and_port};
use crate::flight_log::stamped;
use crate::station::Input;
use crate::station_thread::{Snapshot, StationHandle};
use crate::vehicle::{
    Command, Direction, FlightMode, MOVE_SECONDS, MOVE_SPEED_MPS, MissionRequest, Movement,
    OutOfRange, Request, TAKEOFF_ALTITUDE_M, VehicleState,
};

const LOG_LINES: usize = 500;
/// How often a window looks at the age of what it shows, when nothing else repaints it.
const STALE_CHECK: Duration = Duration::from_millis(250);
/// How long the question stays up after Fly is pressed.
const CONFIRM_FOR: Duration = Duration::from_secs(5);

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
const MODES: [FlightMode; 4] = [
    FlightMode::Guided,
    FlightMode::Loiter,
    FlightMode::Auto,
    FlightMode::Stabilize,
];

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

/// What one vehicle's window shows, and its station.
struct VehiclePanel {
    station: StationHandle,
    latest: Snapshot,
    log: VecDeque<String>,
    form: Form,
    /// When Fly was pressed, until it is confirmed or given up.
    asked_to_fly: Option<Instant>,
}

impl VehiclePanel {
    fn new(station: StationHandle) -> Self {
        Self {
            station,
            latest: Snapshot::default(),
            log: VecDeque::new(),
            form: Form::default(),
            asked_to_fly: None,
        }
    }

    fn receive(&mut self) {
        while let Ok(snapshot) = self.station.snapshots.try_recv() {
            self.latest = snapshot;
        }
        while let Ok(line) = self.station.lines.try_recv() {
            self.log.push_back(line);
        }
        while self.log.len() > LOG_LINES {
            self.log.pop_front();
        }
    }

    fn send(&mut self, input: Input) {
        // Fails only when the station thread has gone.
        if self.station.commands.send(input).is_err() {
            let gone = "the station has stopped: NOT SENT";
            self.log.push_back(stamped(SystemTime::now(), gone));
        }
    }

    fn ask(&mut self, request: Request) {
        self.send(Input::Request(request));
    }

    fn command_panel(&mut self, ui: &mut egui::Ui) {
        ui.heading("Commands");
        // Never disabled: the vehicle may hear this station when the station can't hear it.
        ui.horizontal(|ui| {
            self.request_button(ui, "Stop", Request::Fly(Movement::Stop));
            self.command_button(ui, "Brake", Command::set_mode(FlightMode::Brake));
            self.command_button(ui, "Land", Command::land());
            self.command_button(ui, "RTL", Command::set_mode(FlightMode::Rtl));
        });
        ui.separator();
        ui.add_enabled_ui(self.latest.live(Instant::now()), |ui| {
            ui.horizontal(|ui| {
                self.command_button(ui, "Arm", Command::arm());
                self.command_button(ui, "Disarm", Command::disarm());
            });
            ui.horizontal(|ui| {
                if ui.button("Take off").clicked()
                    && let Ok(command) = Command::takeoff(to_tenths(self.form.takeoff_m))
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
                labelled_box(ui, "lat", &mut self.form.latitude, 80.0);
                labelled_box(ui, "lon", &mut self.form.longitude, 80.0);
            });
            ui.horizontal(|ui| {
                labelled_box(ui, "height", &mut self.form.height, 40.0);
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
                    let (speed, seconds) = (self.form.speed_mps, self.form.seconds);
                    // The boxes keep to the ranges, so the numbers are always accepted.
                    if let Ok(movement) = move_movement(direction, speed, seconds) {
                        self.request_button(ui, &direction.to_string(), Request::Fly(movement));
                    }
                }
            });

            ui.separator();
            ui.label("Mission");
            ui.horizontal(|ui| {
                let square = MissionRequest::default_square();
                self.request_button(ui, "Upload square", Request::Mission(square));
                self.request_button(ui, "Show", Request::Mission(MissionRequest::Show));
                if ui.button("Fly").clicked() {
                    self.asked_to_fly = Some(Instant::now());
                }
            });
            self.confirm_fly(ui);
        });
    }

    /// Flying a mission arms the vehicle and takes off, so it takes two presses. The second button
    /// is on a row of its own, so that a double click on the first doesn't reach it.
    fn confirm_fly(&mut self, ui: &mut egui::Ui) {
        let asked = self
            .asked_to_fly
            .is_some_and(|at| at.elapsed() < CONFIRM_FOR);
        if !asked {
            return;
        }
        // An armed vehicle isn't armed again: the mission takes over from what it is doing.
        let go = if self.latest.state.armed {
            "Start mission"
        } else {
            "Arm and fly"
        };
        ui.horizontal(|ui| {
            if ui.button(go).clicked() {
                self.asked_to_fly = None;
                self.ask(Request::Mission(MissionRequest::Fly));
            }
            if ui.button("Cancel").clicked() {
                self.asked_to_fly = None;
            }
        });
    }

    fn command_button(&mut self, ui: &mut egui::Ui, label: &str, command: Command) {
        self.request_button(ui, label, Request::Command(command));
    }

    fn request_button(&mut self, ui: &mut egui::Ui, label: &str, request: Request) {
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
                self.send(match parse_line(&line) {
                    Input::Quit => Input::Message("close the window to quit".to_string()),
                    input => input,
                });
            }
            response.request_focus();
        }
    }

    fn show(&mut self, ui: &mut egui::Ui) {
        self.receive();
        // Data goes stale without anything arriving to cause a repaint.
        ui.ctx().request_repaint_after(STALE_CHECK);
        // The name is part of each panel's id, so no two windows share what egui remembers.
        let name = self.station.address.name.clone();
        egui::Panel::bottom(("log", name.as_str()))
            .resizable(false)
            .show(ui, |ui| self.log_panel(ui));
        egui::Panel::left(("commands", name.as_str()))
            .resizable(false)
            .show(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| self.command_panel(ui));
            });
        egui::CentralPanel::default().show(ui, |ui| self.telemetry_panel(ui));
    }

    fn telemetry_panel(&self, ui: &mut egui::Ui) {
        let state = &self.latest.state;
        let live = self.latest.live(Instant::now());
        ui.horizontal(|ui| {
            ui.heading(&self.station.address.name);
            let (text, colour) = if live {
                ("LINK OK", Color32::LIGHT_GREEN)
            } else {
                ("NO LINK", Color32::LIGHT_RED)
            };
            ui.colored_label(colour, text);
            if live {
                ui.strong(state.mode.to_string());
                if state.armed {
                    ui.colored_label(Color32::LIGHT_RED, "ARMED");
                } else {
                    ui.label("disarmed");
                }
                if state.low_battery() {
                    ui.colored_label(Color32::LIGHT_RED, "LOW BATTERY");
                }
            }
        });
        ui.separator();
        if !live && self.latest.at.is_some() {
            ui.colored_label(Color32::LIGHT_RED, "Last known values, not current");
        }
        ui.horizontal(|ui| {
            egui::Grid::new("readout")
                .num_columns(2)
                .spacing([16.0, 4.0])
                .show(ui, |ui| {
                    for (name, value) in readout(state) {
                        ui.label(name);
                        if name == "Battery" && state.low_battery() {
                            let value = egui::RichText::new(value).monospace();
                            ui.label(value.color(Color32::LIGHT_RED));
                        } else {
                            ui.monospace(value);
                        }
                        ui.end_row();
                    }
                });
            ui.add_space(16.0);
            attitude_indicator(ui, state);
        });
    }
}

/// The size each window opens at.
pub const WINDOW_SIZE: [f32; 2] = [820.0, 700.0];

/// The first vehicle is shown in the program's main window, and each of the others in a window of
/// its own.
pub struct GcsApp {
    windows: Vec<VehicleWindow>,
    quit: QuitGuard,
}

/// Asks before the program is closed while a vehicle is armed.
#[derive(Default)]
struct QuitGuard {
    asking: bool,
    confirmed: bool,
}

impl QuitGuard {
    /// `armed` names the vehicles that were armed when last heard.
    fn show(&mut self, ui: &mut egui::Ui, close_requested: bool, armed: &[&str]) {
        if close_requested && !armed.is_empty() && !self.confirmed {
            ui.ctx()
                .send_viewport_cmd(egui::ViewportCommand::CancelClose);
            self.asking = true;
        }
        self.asking &= !armed.is_empty();
        if !self.asking {
            return;
        }
        egui::Panel::top("quit").show(ui, |ui| {
            let warning = format!(
                "Armed: {}. Closing leaves it flying without this station.",
                armed.join(", ")
            );
            ui.colored_label(Color32::LIGHT_RED, warning);
            ui.horizontal(|ui| {
                if ui.button("Stay").clicked() {
                    self.asking = false;
                }
                if ui.button("Quit anyway").clicked() {
                    self.confirmed = true;
                    self.asking = false;
                    ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
                }
            });
        });
    }
}

struct VehicleWindow {
    title: String,
    name: String,
    viewport: ViewportId,
    panel: Arc<Mutex<VehiclePanel>>,
    hidden: Arc<AtomicBool>,
}

impl GcsApp {
    /// Shows each station in the window it is paired with. The first must be paired with the main
    /// window: see `viewport_for`.
    pub fn new(stations: Vec<(ViewportId, StationHandle)>) -> Self {
        let windows = stations
            .into_iter()
            .map(|(viewport, station)| VehicleWindow {
                title: window_title(&station.address),
                name: station.address.name.clone(),
                viewport,
                panel: Arc::new(Mutex::new(VehiclePanel::new(station))),
                hidden: Arc::default(),
            })
            .collect();
        Self {
            windows,
            quit: QuitGuard::default(),
        }
    }
}

/// The window for the vehicle at this place in the fleet. Whoever starts its station needs to know,
/// to repaint that window when the station has something new.
pub fn viewport_for(index: usize, name: &str) -> ViewportId {
    if index == 0 {
        ViewportId::ROOT
    } else {
        ViewportId::from_hash_of(name)
    }
}

impl eframe::App for GcsApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let Some((main, others)) = self.windows.split_first() else {
            return;
        };

        let armed: Vec<&str> = self
            .windows
            .iter()
            .filter(|window| lock(&window.panel).latest.state.armed)
            .map(|window| window.name.as_str())
            .collect();
        let close_requested = ui.input(|input| input.viewport().close_requested());
        self.quit.show(ui, close_requested, &armed);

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

/// A text box named by the label beside it, so that screen readers and tests can find it.
fn labelled_box(ui: &mut egui::Ui, name: &str, text: &mut String, width: f32) {
    let label = ui.label(name);
    ui.add(egui::TextEdit::singleline(text).desired_width(width))
        .labelled_by(label.id);
}

/// A panic while drawing ends the program, so a poisoned lock is of no further interest.
fn lock(panel: &Mutex<VehiclePanel>) -> MutexGuard<'_, VehiclePanel> {
    panel.lock().unwrap_or_else(PoisonError::into_inner)
}

pub fn window_title(address: &VehicleAddress) -> String {
    let VehicleAddress { name, host, port } = address;
    let address = host_and_port(host, *port);
    format!("{name} - MAVLink ground station ({address})")
}

/// What the go-to form asks for. A blank height means "stay at this height".
fn go_to_input(latitude: &str, longitude: &str, height: &str) -> Input {
    let height = Some(height).filter(|text| !text.trim().is_empty());
    match go_to_point(latitude, longitude, height) {
        Some(Ok(movement)) => Input::Request(Request::Fly(movement)),
        Some(Err(refused)) => Input::Message(refused.to_string()),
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
fn move_movement(
    direction: Direction,
    speed_mps: f32,
    seconds: f32,
) -> Result<Movement, OutOfRange> {
    Movement::velocity(direction, to_tenths(speed_mps), seconds.round())
}

/// Label and value for each row of the telemetry readout.
fn readout(state: &VehicleState) -> Vec<(&'static str, String)> {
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
fn sky_outline(roll_deg: f32, pitch_deg: f32, radius: f32) -> Vec<Vec2> {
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
    use egui_kittest::Harness;
    use egui_kittest::kittest::Queryable;
    use std::sync::mpsc::{self, Receiver, Sender};

    /// A vehicle's window with the test in place of its station.
    struct Window {
        harness: Harness<'static, VehiclePanel>,
        asked: Receiver<Input>,
        /// Kept so that the window's channels stay open.
        _station: (Sender<Snapshot>, Sender<String>),
    }

    fn window(reported: Snapshot) -> Window {
        let (snapshot_sender, snapshots) = mpsc::channel();
        let (line_sender, lines) = mpsc::channel();
        let (to_station, asked) = mpsc::channel();
        let mut panel = VehiclePanel::new(StationHandle {
            address: VehicleAddress {
                name: "alpha".to_string(),
                host: "127.0.0.1".to_string(),
                port: 5760,
            },
            commands: to_station,
            snapshots,
            lines,
        });
        panel.latest = reported;
        let harness = Harness::builder()
            .with_size(Vec2::from(WINDOW_SIZE))
            .build_ui_state(|ui, panel: &mut VehiclePanel| panel.show(ui), panel);
        Window {
            harness,
            asked,
            _station: (snapshot_sender, line_sender),
        }
    }

    impl Window {
        /// Clicks each button in turn and returns what the station was asked.
        fn click(&mut self, labels: &[&str]) -> Vec<Input> {
            for label in labels {
                self.harness.get_by_label(label).click();
                self.harness.run_steps(2);
            }
            self.asked.try_iter().collect()
        }
    }

    fn reported(link_ok: bool) -> Snapshot {
        Snapshot {
            link_ok,
            at: Some(Instant::now()),
            ..Default::default()
        }
    }

    fn command(command: Command) -> Input {
        Input::Request(Request::Command(command))
    }

    #[test]
    fn with_a_link_the_buttons_ask_for_what_they_say() {
        let asked = window(reported(true)).click(&["Arm", "Take off", "Land", "Stop", "Show"]);

        assert_eq!(
            asked,
            [
                command(Command::arm()),
                command(Command::takeoff(10.0).expect("in range")),
                command(Command::land()),
                Input::Request(Request::Fly(Movement::Stop)),
                Input::Request(Request::Mission(MissionRequest::Show)),
            ]
        );
    }

    #[test]
    fn without_a_link_only_the_safety_buttons_work() {
        for report in [reported(false), Snapshot::default()] {
            let mut window = window(report);
            let asked = window.click(&["Arm", "Take off", "Show", "Land", "RTL", "Brake", "Stop"]);

            assert_eq!(
                asked,
                [
                    command(Command::land()),
                    command(Command::set_mode(FlightMode::Rtl)),
                    command(Command::set_mode(FlightMode::Brake)),
                    Input::Request(Request::Fly(Movement::Stop)),
                ]
            );
        }
    }

    #[test]
    fn go_sends_what_is_typed_in_its_boxes() {
        let mut window = window(reported(true));
        for (name, text) in [("lat", "-37.8"), ("lon", "144.9")] {
            window.harness.get_by_label(name).focus();
            window.harness.run_steps(2);
            window.harness.get_by_label(name).type_text(text);
            window.harness.run_steps(2);
        }

        let asked = window.click(&["Go"]);

        assert_eq!(asked, [go_to_input("-37.8", "144.9", "")]);
    }

    #[test]
    fn a_station_that_has_stopped_is_reported() {
        let mut window = window(reported(true));
        let (_, closed) = mpsc::channel();
        drop(std::mem::replace(&mut window.asked, closed));

        window.click(&["Land"]);

        let last = window.harness.state().log.back().expect("said so");
        assert!(
            last.ends_with("Z the station has stopped: NOT SENT"),
            "{last}"
        );
    }

    #[test]
    fn flying_a_mission_takes_a_second_press() {
        let mut window = window(reported(true));
        assert!(window.click(&["Fly"]).is_empty());
        assert!(window.click(&["Cancel"]).is_empty());
        let asked = window.click(&["Fly", "Arm and fly"]);
        assert_eq!(
            asked,
            [Input::Request(Request::Mission(MissionRequest::Fly))]
        );
    }

    #[test]
    fn an_armed_vehicle_is_asked_to_start_the_mission_not_to_arm() {
        let mut report = reported(true);
        report.state.armed = true;
        let mut window = window(report);
        window.click(&["Fly"]);
        assert!(window.harness.query_by_label("Arm and fly").is_none());

        let asked = window.click(&["Start mission"]);

        assert_eq!(
            asked,
            [Input::Request(Request::Mission(MissionRequest::Fly))]
        );
    }

    #[test]
    fn every_command_fits_in_the_window_as_it_opens() {
        let mut window = window(reported(true));
        let log = &mut window.harness.state_mut().log;
        log.extend((0..LOG_LINES).map(|line| line.to_string())); // at its tallest
        window.harness.run_steps(2);
        window.click(&["Fly"]);
        for label in ["Stop", "Fly", "Arm and fly", "Cancel"] {
            let bottom = window.harness.get_by_label(label).rect().bottom();
            assert!(bottom < WINDOW_SIZE[1] - 180.0, "{label} ends at {bottom}");
        }
    }

    #[test]
    fn closing_with_a_vehicle_armed_asks_first() {
        let harness = || {
            let asking = QuitGuard {
                asking: true,
                confirmed: false,
            };
            Harness::builder().build_ui_state(
                |ui, quit: &mut QuitGuard| quit.show(ui, false, &["alpha"]),
                asking,
            )
        };
        let mut staying = harness();
        staying.get_by_label("Stay").click();
        staying.run_steps(2);
        assert!(!staying.state().asking && !staying.state().confirmed);

        let mut quitting = harness();
        quitting.get_by_label("Quit anyway").click();
        quitting.run_steps(2);
        assert!(quitting.state().confirmed);
    }

    #[test]
    fn the_go_to_form_takes_a_point_with_or_without_a_height() {
        let go = |height_m| {
            let movement = Movement::go_to(-37.8, 144.9, height_m).expect("in range");
            Input::Request(Request::Fly(movement))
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
        assert_eq!(movement.expect("in range").to_string(), "move east 2 5");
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
}
