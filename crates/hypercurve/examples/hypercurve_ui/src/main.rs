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

/// Schedule startup on the canvas supplied by the Trunk page. Missing browser
/// objects or a missing or mistyped canvas panic. The page's loading message is
/// removed on success and displays a failure notice before a startup panic.
#[cfg(target_arch = "wasm32")]
fn main() {
    use eframe::wasm_bindgen::JsCast as _;

    eframe::WebLogger::init(log::LevelFilter::Debug).ok();

    wasm_bindgen_futures::spawn_local(async {
        let document = web_sys::window()
            .expect("window should exist")
            .document()
            .expect("document should exist");
        let canvas = document
            .get_element_by_id("the_canvas_id")
            .expect("the_canvas_id should exist")
            .dyn_into::<web_sys::HtmlCanvasElement>()
            .expect("the_canvas_id should be a canvas");

        let result = eframe::WebRunner::new()
            .start(
                canvas,
                eframe::WebOptions::default(),
                Box::new(|cc| Ok(Box::new(app::MainApp::new(cc)))),
            )
            .await;

        if let Some(loading) = document.get_element_by_id("loading_text") {
            match result {
                Ok(()) => loading.remove(),
                Err(error) => {
                    loading.set_inner_html("The app failed to start. See the console.");
                    panic!("failed to start eframe: {error:?}");
                }
            }
        }
    });
}
