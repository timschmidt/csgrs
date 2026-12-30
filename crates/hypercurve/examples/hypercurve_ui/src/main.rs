//! Native and browser entry points for the interactive planar curve examples.
// Rustdoc derives auto-trait bounds through retained scene geometry and its selected fields.
#![cfg_attr(doc, recursion_limit = "256")]
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

/// Scene state and the eframe update callback.
mod app;
/// Interactive circular fillet and straight chamfer examples.
mod corner_scenes;
/// Editable polyline controls and JSON input.
mod editor;
/// Conversion between scene data, retained curves and display geometry.
mod geometry;
/// Draw scene geometry in plot coordinates.
mod plotting;
/// Scene selection, controls and persisted scene state.
mod scenes;
/// Encode and recover shareable scene state.
#[cfg(any(target_arch = "wasm32", test))]
#[path = "../../../../demo-support/share.rs"]
mod share;
/// Colors for operands, results and diagnostics.
mod theme;
/// Mixed-geometry workloads and their interactive results.
mod torture_scene;

/// Initialize logging and run the native event loop with a resizable multisampled viewport.
#[cfg(not(target_arch = "wasm32"))]
fn main() -> eframe::Result {
    env_logger::init();

    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1100.0, 760.0])
            .with_min_inner_size([840.0, 560.0]),
        multisampling: 4,
        ..Default::default()
    };

    eframe::run_native(
        "hypercurve UI",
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
