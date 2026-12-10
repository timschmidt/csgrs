//! Application state shared by the native event loop and the browser canvas.

use crate::scenes::DemoScenes;

/// Own the interactive scene collection across frames.
pub struct MainApp {
    /// Scene selection and editable operands retained between redraws.
    scenes: DemoScenes,
}

impl MainApp {
    /// Increase each configured text style by one point and initialize the scenes.
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        cc.egui_ctx.style_mut(|style| {
            for font_id in style.text_styles.values_mut() {
                font_id.size += 1.0;
            }
        });
        Self {
            scenes: DemoScenes::new(),
        }
    }
}

impl eframe::App for MainApp {
    /// Let the scene collection handle input, run requested operations and draw the frame.
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.scenes.ui(ctx);
    }
}
