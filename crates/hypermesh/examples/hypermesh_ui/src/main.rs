//! Native and browser entry points for the two-cube Hypermesh Boolean demo.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

/// Interactive model, predicate receipt display and Glow paint callback.
mod app;

/// Request a multisampled native surface with depth storage for nearest-face shading.
#[cfg(not(target_arch = "wasm32"))]
fn native_options() -> eframe::NativeOptions {
    eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1180.0, 780.0])
            .with_min_inner_size([900.0, 580.0]),
        multisampling: 4,
        depth_buffer: 24,
        ..Default::default()
    }
}

/// Initialize native logging and return the window runner’s startup or event-loop error.
#[cfg(not(target_arch = "wasm32"))]
fn main() -> eframe::Result {
    env_logger::init();
    eframe::run_native(
        "hypermesh exact CSG demo",
        native_options(),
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

/// Native window configuration must request depth storage for the result prepass.
#[cfg(not(target_arch = "wasm32"))]
#[test]
fn native_draw_surface_requests_depth_storage() {
    assert!(crate::native_options().depth_buffer >= 16);
}
