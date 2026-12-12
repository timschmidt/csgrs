//! Browser bootstrap for the interactive geometry demos.

/// Schedule the Glow runner on the host canvas and report startup failure even without a
/// loading overlay. Missing window, document or canvas and a mistyped canvas cause a panic.
pub fn start(create_app: eframe::AppCreator<'static>) {
    use eframe::wasm_bindgen::JsCast as _;

    eframe::WebLogger::init(log::LevelFilter::Debug).ok();

    wasm_bindgen_futures::spawn_local(async move {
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
            .start(canvas, eframe::WebOptions::default(), create_app)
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
