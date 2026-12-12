//! The ground station in egui windows, one per vehicle.
//!
//! Usage: mavlink-gcs-gui [name=host:port]...   up to four vehicles
//! With none, it connects to one at 127.0.0.1:5760, which is the simulator's published port.

use eframe::egui;
use mavlink_gcs::ardupilot::make_vehicle;
use mavlink_gcs::fleet::parse_fleet;
use mavlink_gcs::gui::{GcsApp, WINDOW_SIZE, window_title};

fn main() -> eframe::Result {
    let fleet = match parse_fleet(std::env::args().skip(1)) {
        Ok(fleet) => fleet,
        Err(error) => {
            eprintln!("{error}");
            std::process::exit(2);
        }
    };

    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title(window_title(&fleet[0]))
            .with_inner_size(WINDOW_SIZE),
        ..Default::default()
    };
    eframe::run_native(
        "MAVLink ground station",
        options,
        Box::new(move |cc| {
            let app = GcsApp::start(cc.egui_ctx.clone(), fleet, make_vehicle);
            Ok(Box::new(app))
        }),
    )
}
