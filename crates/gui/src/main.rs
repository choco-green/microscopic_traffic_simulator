mod app;
mod render_config;
mod rendering;
mod runtime;
mod ui;

fn main() {
    let native_options = eframe::NativeOptions::default();
    eframe::run_native(
        "Motorway with Ramps",
        native_options,
        Box::new(|cc| Ok(Box::new(app::TrafficApp::new(cc)))),
    )
    .expect("Failed to initialise graphics");
}
