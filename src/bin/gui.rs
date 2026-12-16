//! The ground station in egui windows, one per vehicle.
//!
//! Usage: mavlink-gcs-gui [--log file] [name=host:port]...   up to four vehicles
//! With none, it connects to one at 127.0.0.1:5760, which is the simulator's published port.
//! `--log` appends every message, with its time and vehicle, to the file.

use std::fs::OpenOptions;
use std::sync::{Arc, Mutex};

use eframe::egui;
use mavlink_gcs::ardupilot::make_vehicle;
use mavlink_gcs::fleet::parse_fleet;
use mavlink_gcs::flight_log::FlightLog;
use mavlink_gcs::gui::{GcsApp, WINDOW_SIZE, viewport_for, window_title};
use mavlink_gcs::station_thread::StationHandle;

fn main() -> eframe::Result {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let flight_log = open_flight_log(&mut args);
    let parsed = flight_log.and_then(|flight_log| Ok((flight_log, parse_fleet(args)?)));
    let (flight_log, fleet) = match parsed {
        Ok(parsed) => parsed,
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
            // Started here, where there is a context to wake each station's window with.
            let stations = fleet
                .into_iter()
                .enumerate()
                .map(|(index, address)| {
                    let viewport = viewport_for(index, &address.name);
                    let ctx = cc.egui_ctx.clone();
                    let wake = move || ctx.request_repaint_of(viewport);
                    let station =
                        StationHandle::spawn(address, make_vehicle, flight_log.clone(), wake);
                    (viewport, station)
                })
                .collect();
            Ok(Box::new(GcsApp::new(stations)))
        }),
    )
}

/// Takes `--log file` out of the arguments, if it is there, and opens the file.
fn open_flight_log(args: &mut Vec<String>) -> Result<Option<FlightLog>, String> {
    let Some(at) = args.iter().position(|arg| arg == "--log") else {
        return Ok(None);
    };
    if at + 1 == args.len() {
        return Err("--log needs a file name".to_string());
    }
    let path = args.remove(at + 1);
    args.remove(at);
    let file = OpenOptions::new()
        .create(true)
        .append(true)
        .open(&path)
        .map_err(|error| format!("can't open {path}: {error}"))?;
    Ok(Some(Arc::new(Mutex::new(file))))
}
