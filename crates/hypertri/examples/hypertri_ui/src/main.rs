//! Native and browser entry points for the editable triangulation examples.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

/// Scene selection, editable inputs and triangulation plots.
mod app;
/// Transport versioned editor state in the browser and exercise the codec in host tests.
#[cfg(any(target_arch = "wasm32", test))]
#[path = "../../../../demo-support/share.rs"]
mod share;

/// Initialize logging and return the native window runner’s result.
#[cfg(not(target_arch = "wasm32"))]
fn main() -> eframe::Result {
    env_logger::init();

    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1120.0, 760.0])
            .with_min_inner_size([880.0, 560.0]),
        multisampling: 4,
        ..Default::default()
    };

    eframe::run_native(
        "hypertri UI",
        native_options,
        Box::new(|cc| Ok(Box::new(app::MainApp::new(cc)))),
    )
}

/// Start the demo on the canvas supplied by the Trunk host page.
#[cfg(target_arch = "wasm32")]
fn main() {
    web::start(Box::new(|cc| Ok(Box::new(app::MainApp::new(cc)))));
}

/// Browser startup and optional loading message handling.
#[cfg(target_arch = "wasm32")]
#[path = "../../../../demo-support/web.rs"]
mod web;
