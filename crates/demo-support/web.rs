//! Browser bootstrap and terminal graphics diagnostics for the three Glow demos.

use eframe::{
    WebRunner,
    wasm_bindgen::{JsCast as _, JsValue},
};
use wasm_bindgen_futures::spawn_local;
use web_sys::{Document, HtmlCanvasElement, console};

/// Schedule startup on the browser thread. Report a missing DOM, invalid canvas or
/// runner failure in the console and, when possible, on the page. A lost context
/// ends this session. Reloading starts a new one and can discard unsaved edits.
pub fn start(create_app: eframe::AppCreator<'static>) {
    eframe::WebLogger::init(log::LevelFilter::Debug).ok();
    spawn_local(async move {
        let Some(document) = web_sys::window().and_then(|window| window.document()) else {
            console::error_1(&"Demo startup requires a browser document".into());
            return;
        };
        let runner = WebRunner::new();
        if let Err(error) = run(&runner, &document, create_app).await {
            console::error_2(&"failed to start eframe".into(), &error);
            show_error(&document, "The app failed to start. See the console.");
            runner.destroy();
        } else if let Some(loading) = document.get_element_by_id("loading_text") {
            loading.remove();
        }
    });
}

/// Start Glow and register the loss handler before dismissing the loading message.
/// Return the browser error to the caller so it can tear down partial startup.
async fn run(
    runner: &WebRunner,
    document: &Document,
    create_app: eframe::AppCreator<'static>,
) -> Result<(), JsValue> {
    let canvas = document
        .get_element_by_id("the_canvas_id")
        .and_then(|element| element.dyn_into::<HtmlCanvasElement>().ok())
        .ok_or_else(|| JsValue::from_str("Expected a canvas with id the_canvas_id"))?;
    runner
        .start(canvas.clone(), eframe::WebOptions::default(), create_app)
        .await?;

    let document = document.clone();
    let session = runner.clone();
    runner.add_event_listener(&canvas, "webglcontextlost", move |_: web_sys::Event, _| {
        let message = "WebGL context lost. Reload the page to restart the demo.";
        console::error_1(&message.into());
        show_error(&document, message);
        // The event callback holds eframe's mutable app borrow. Destroying the
        // runner here would borrow it again and unsubscribe the current callback.
        let session = session.clone();
        spawn_local(async move { session.destroy() });
    })
}

/// Reuse the host's loading style even after the overlay has been removed.
/// Console reporting is independent of whether the document accepts new nodes.
fn show_error(document: &Document, message: &str) {
    let overlay = document.get_element_by_id("loading_text").or_else(|| {
        let element = document.create_element("div").ok()?;
        element.set_id("loading_text");
        document.body()?.append_child(&element).ok()?;
        Some(element)
    });
    if let Some(overlay) = overlay {
        overlay.set_text_content(Some(message));
        let _ = overlay.set_attribute("role", "alert");
    }
}
