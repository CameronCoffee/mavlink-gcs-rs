//! The ground station in an egui window.
//!
//! Usage: mavlink-gcs-gui [host] [port]   (default: 127.0.0.1 5760, which is the simulator's published port)

use eframe::egui;
use mavlink_gcs::ardupilot::make_vehicle;
use mavlink_gcs::console::parse_args;
use mavlink_gcs::gui::GcsApp;

fn main() -> eframe::Result {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (host, port) = if args.is_empty() {
        ("127.0.0.1".to_string(), 5760)
    } else {
        match parse_args(args) {
            Ok(address) => address,
            Err(error) => {
                eprintln!("invalid port: {error}");
                std::process::exit(2);
            }
        }
    };

    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([820.0, 620.0]),
        ..Default::default()
    };
    eframe::run_native(
        &format!("MAVLink ground station: {host}:{port}"),
        options,
        Box::new(move |cc| {
            let app = GcsApp::start(cc.egui_ctx.clone(), host, port, make_vehicle);
            Ok(Box::new(app))
        }),
    )
}
