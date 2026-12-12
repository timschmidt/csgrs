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

/// Start the runner asynchronously on the host page’s canvas. Update the optional loading
/// message and report startup failure even when that element is absent.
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
            if result.is_ok() {
                loading.remove();
            } else {
                loading.set_text_content(Some("The app failed to start. See the console."));
            }
        }
        result.expect("failed to start eframe");
    });
}

/// Native window configuration must request depth storage for the result prepass.
#[cfg(not(target_arch = "wasm32"))]
#[test]
fn native_draw_surface_requests_depth_storage() {
    assert!(crate::native_options().depth_buffer >= 16);
}
