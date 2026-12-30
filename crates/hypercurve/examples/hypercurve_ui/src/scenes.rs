//! Scene selection, editable demo state, shared-input validation and plot interactions.

use egui::{CentralPanel, ScrollArea, SidePanel, Slider, TopBottomPanel};
use egui_plot::Plot;
use hypercurve::OffsetCap;
use serde::{Deserialize, Serialize};

use crate::corner_scenes::{CornerOperation, CornerScene};
#[cfg(any(target_arch = "wasm32", test))]
use crate::editor::EditorLayout;
use crate::editor::PolylineEditor;
use crate::geometry::{
    BooleanMode, Polyline, Shape, boolean_polylines, contour_intersections, contour_slices,
    curve_boolean_clip_contour, curve_boolean_lower_clip_contour, curve_showcase_contour,
    curve_showcase_polylines,
};
use crate::plotting::{draw_points, draw_polyline, draw_shape, find_near_vertex};
use crate::theme::Theme;
use crate::torture_scene::TortureScene;
#[cfg(any(target_arch = "wasm32", test))]
use crate::torture_scene::TortureSceneState;

/// Live controllers for the seven demo tabs, retained while the user switches scenes.
pub struct DemoScenes {
    /// Selected tab index in the displayed seven-tab order.
    active: usize,
    /// Two-polyline Boolean operands and display controls.
    pline_boolean: PlineBooleanScene,
    /// Single-wire offset source and construction controls.
    pline_offset: PlineOffsetScene,
    /// Two compound Boolean shapes and their selected operation.
    multi_boolean: MultiPlineBooleanScene,
    /// Multi-loop buffer inputs and repetition controls.
    multi_offset: MultiPlineOffsetScene,
    /// Fillet controller with its adjustable circular radius.
    fillet: CornerScene,
    /// Chamfer controller with its adjustable chord setback.
    chamfer: CornerScene,
    /// Workload selection and parameters for the stress scene.
    torture: TortureScene,
    /// Last clipboard action status or share encoding error.
    #[cfg(target_arch = "wasm32")]
    share_status: Option<String>,
}

impl Default for DemoScenes {
    /// Open the built-in scenes with the polyline Boolean tab selected.
    fn default() -> Self {
        Self {
            active: 0,
            pline_boolean: PlineBooleanScene::default(),
            pline_offset: PlineOffsetScene::default(),
            multi_boolean: MultiPlineBooleanScene::default(),
            multi_offset: MultiPlineOffsetScene::default(),
            fillet: CornerScene::new(CornerOperation::Fillet, default_fillet_radius()),
            chamfer: CornerScene::new(CornerOperation::Chamfer, default_chamfer_setback()),
            torture: TortureScene::default(),
            #[cfg(target_arch = "wasm32")]
            share_status: None,
        }
    }
}

impl DemoScenes {
    /// On the browser, try the shared state in the current URL. Invalid or absent state opens the
    /// built-in scenes.
    pub fn new() -> Self {
        #[cfg(target_arch = "wasm32")]
        {
            match crate::share::load_from_location::<DemoScenesState>() {
                Ok(Some(state)) => match Self::from_state(state) {
                    Ok(scenes) => return scenes,
                    Err(error) => {
                        log::warn!("ignoring invalid shared hypercurve UI state: {error}")
                    }
                },
                Ok(None) => {}
                Err(error) => log::warn!("ignoring invalid shared hypercurve UI state: {error}"),
            }
        }

        Self::default()
    }

    /// Render the tab strip, browser share action and selected controller.
    pub fn ui(&mut self, ctx: &egui::Context) {
        TopBottomPanel::top("scene_tabs").show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                for (index, label) in [
                    "Polyline Boolean",
                    "Polyline Offset",
                    "Multi Polyline Boolean",
                    "Multi Polyline Offset",
                    "Fillets",
                    "Chamfers",
                    "Torture",
                ]
                .into_iter()
                .enumerate()
                {
                    ui.selectable_value(&mut self.active, index, label);
                }
                ui.separator();
                ui.hyperlink_to(
                    "GitHub",
                    "https://github.com/timschmidt/csgrs/tree/main/crates/hypercurve",
                );
                #[cfg(target_arch = "wasm32")]
                {
                    if ui
                        .button("Share")
                        .on_hover_text("Copy a URL for this demo state")
                        .clicked()
                    {
                        match self
                            .state()
                            .and_then(|state| crate::share::share_url(&state))
                        {
                            Ok(url) => {
                                ctx.copy_text(url);
                                self.share_status = Some("Copied share URL".to_owned());
                            }
                            Err(error) => self.share_status = Some(error),
                        }
                    }
                    if let Some(status) = &self.share_status {
                        ui.label(status);
                    }
                }
            });
        });

        let theme = Theme::for_context(ctx);
        match self.active {
            0 => self.pline_boolean.ui(ctx, &theme),
            1 => self.pline_offset.ui(ctx, &theme),
            2 => self.multi_boolean.ui(ctx, &theme),
            3 => self.multi_offset.ui(ctx, &theme),
            4 => self.fillet.ui(ctx, &theme),
            5 => self.chamfer.ui(ctx, &theme),
            _ => self.torture.ui(ctx, &theme),
        }
    }

    /// Validate a version-one payload into fresh controllers and clamp the tab index to six.
    /// Propagate a rejected scene before publishing the collection.
    #[cfg(any(target_arch = "wasm32", test))]
    fn from_state(state: DemoScenesState) -> Result<Self, String> {
        state.validate()?;
        let mut scenes = Self {
            active: state.active.min(6),
            ..Self::default()
        };
        scenes.pline_boolean.restore(state.pline_boolean);
        scenes.pline_offset.restore(state.pline_offset);
        scenes.multi_boolean.restore(state.multi_boolean);
        scenes.multi_offset.restore(state.multi_offset);
        scenes.fillet.apply_amount(state.fillet_radius)?;
        scenes.chamfer.apply_amount(state.chamfer_setback)?;
        scenes.torture = TortureScene::from_state(state.torture);
        Ok(scenes)
    }

    /// Capture and validate the records before copying a URL. Dragging
    /// can leave an invalid live wire even after a successful table edit.
    #[cfg(any(target_arch = "wasm32", test))]
    fn state(&self) -> Result<DemoScenesState, String> {
        let state = DemoScenesState {
            version: 1,
            active: self.active,
            pline_boolean: self.pline_boolean.state(),
            pline_offset: self.pline_offset.state(),
            multi_boolean: self.multi_boolean.state(),
            multi_offset: self.multi_offset.state(),
            fillet_radius: self.fillet.amount(),
            chamfer_setback: self.chamfer.amount(),
            torture: self.torture.state(),
        };
        state.validate()?;
        Ok(state)
    }
}

/// Versioned share payload containing editor records and scene controls.
#[cfg(any(target_arch = "wasm32", test))]
#[derive(Clone, Debug, Serialize, Deserialize)]
struct DemoScenesState {
    /// Share format version. The decoder currently accepts one.
    version: u8,
    /// Selected tab index in the displayed seven-tab order.
    active: usize,
    /// Two-polyline Boolean operands and display controls.
    pline_boolean: PlineBooleanSceneState,
    /// Single-wire offset source and construction controls.
    pline_offset: PlineOffsetSceneState,
    /// Two compound Boolean shapes and their selected operation.
    multi_boolean: MultiPlineBooleanSceneState,
    /// Multi-loop buffer inputs and repetition controls.
    multi_offset: MultiPlineOffsetSceneState,
    /// Circular radius restored by the fillet tab.
    fillet_radius: f64,
    /// Chord setback restored by the chamfer tab.
    chamfer_setback: f64,
    /// Workload selection and parameters for the stress scene.
    torture: TortureSceneState,
}

#[cfg(any(target_arch = "wasm32", test))]
impl DemoScenesState {
    /// Use the same wire and size checks before sharing and after
    /// decoding. Empty compound operands have no individual rings to
    /// validate. Slider ranges and the active tab are clamped on restore.
    fn validate(&self) -> Result<(), String> {
        if self.version != 1 {
            return Err(format!("unsupported state version {}", self.version));
        }
        for (label, layout, wires) in [
            (
                "polyline boolean",
                EditorLayout::Dual,
                &self.pline_boolean.polylines,
            ),
            (
                "polyline offset",
                EditorLayout::Single,
                &self.pline_offset.polylines,
            ),
            (
                "multi-polyline offset",
                EditorLayout::Multi,
                &self.multi_offset.polylines,
            ),
        ] {
            validate_shared_size(wires.iter(), label)?;
            layout
                .validate(wires)
                .map_err(|error| format!("{label}: {error}"))?;
        }
        for (label, shape) in [
            (
                "first multi-polyline boolean shape",
                &self.multi_boolean.first,
            ),
            (
                "second multi-polyline boolean shape",
                &self.multi_boolean.second,
            ),
        ] {
            let loops = shape.materials.iter().chain(&shape.holes);
            validate_shared_size(loops.clone(), label)?;
            for (index, wire) in loops.enumerate() {
                wire.validate_editor_record(true)
                    .map_err(|error| format!("{label} polyline {index}: {error}"))?;
            }
        }
        validate_finite_state(self.pline_offset.offset, "polyline offset distance")?;
        validate_finite_state(self.multi_offset.offset, "multi-polyline offset distance")?;
        validate_finite_state(self.fillet_radius, "fillet radius")?;
        validate_finite_state(self.chamfer_setback, "chamfer setback")
    }
}

/// Initial fillet radius.
const fn default_fillet_radius() -> f64 {
    5.0
}

/// Initial chord setback.
const fn default_chamfer_setback() -> f64 {
    4.0
}

/// Serializable operands and display choices for the two-polyline Boolean scene.
#[cfg(any(target_arch = "wasm32", test))]
#[derive(Clone, Debug, Serialize, Deserialize)]
struct PlineBooleanSceneState {
    /// Stored wires in operand order. The Boolean display uses the first two.
    polylines: Vec<Polyline>,
    /// Selected set operation or contour view.
    mode: BooleanSceneMode,
    /// Enable translucent interior paint for the operands or Boolean output.
    fill: bool,
    /// Display the editable control handles on the plotted shapes.
    show_vertices: bool,
    /// Sample the Boolean result into display chords when enabled.
    segmented: bool,
}

/// Choice of a regularized Boolean operation, native contour overlay or input display.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Serialize, Deserialize)]
enum BooleanSceneMode {
    /// Show the two source loops for editing.
    #[default]
    None,
    /// Display material belonging to either operand.
    Union,
    /// Display material shared by both operands.
    Intersection,
    /// Remove the second operand from the first.
    Difference,
    /// Display material belonging to exactly one operand.
    Xor,
    /// Show native contour intersection points and overlaps.
    Intersects,
    /// Show the visible fragments split at contour events.
    Slices,
}

impl BooleanSceneMode {
    /// Return the control label displayed for this selection.
    fn label(self) -> &'static str {
        match self {
            Self::None => "None",
            Self::Union => "Or",
            Self::Intersection => "And",
            Self::Difference => "Not",
            Self::Xor => "Xor",
            Self::Intersects => "Intersects",
            Self::Slices => "Slices",
        }
    }

    /// Map set-operation modes to the kernel-facing Boolean choice. Input and contour displays
    /// have no set operation.
    fn boolean_mode(self) -> Option<BooleanMode> {
        match self {
            Self::Union => Some(BooleanMode::Union),
            Self::Intersection => Some(BooleanMode::Intersection),
            Self::Difference => Some(BooleanMode::Difference),
            Self::Xor => Some(BooleanMode::Xor),
            _ => None,
        }
    }
}

/// Interactive Boolean and contour overlays for the first two editor polylines.
pub struct PlineBooleanScene {
    /// Stored wires in operand order. The Boolean display uses the first two.
    polylines: Vec<Polyline>,
    /// Selected set operation or contour view.
    mode: BooleanSceneMode,
    /// Enable translucent interior paint for the operands or Boolean output.
    fill: bool,
    /// Display the editable control handles on the plotted shapes.
    show_vertices: bool,
    /// Sample the Boolean result into display chords when enabled.
    segmented: bool,
    /// Pointer capture and pan state for the current frame sequence.
    drag: DragState,
    /// Table and JSON drafts for this scene’s source polylines.
    editor: PolylineEditor,
    /// Most recent operation diagnostic shown in the side panel.
    last_error: Option<String>,
}

impl Default for PlineBooleanScene {
    /// Stage the mixed contour and lower clip with fill and handles enabled.
    fn default() -> Self {
        let first = curve_showcase_contour(0.0, 0.0, 6.2);
        let second = curve_boolean_lower_clip_contour(0.0, 0.0, 6.2);
        let polylines = vec![first, second];
        let editor = PolylineEditor::dual("Polyline Editor");
        Self {
            polylines,
            mode: BooleanSceneMode::default(),
            fill: true,
            show_vertices: true,
            segmented: false,
            drag: DragState::default(),
            editor,
            last_error: None,
        }
    }
}

impl PlineBooleanScene {
    /// Capture the shareable scene inputs and controls, leaving pointer and window state local.
    #[cfg(any(target_arch = "wasm32", test))]
    fn state(&self) -> PlineBooleanSceneState {
        PlineBooleanSceneState {
            polylines: self.polylines.clone(),
            mode: self.mode,
            fill: self.fill,
            show_vertices: self.show_vertices,
            segmented: self.segmented,
        }
    }

    /// Install the validated Boolean operands and drawing controls in a new scene.
    #[cfg(any(target_arch = "wasm32", test))]
    fn restore(&mut self, state: PlineBooleanSceneState) {
        self.polylines = state.polylines;
        self.mode = state.mode;
        self.fill = state.fill;
        self.show_vertices = state.show_vertices;
        self.segmented = state.segmented;
    }

    /// Draw the editor and operands or selected Boolean result, intersection markers or slices.
    /// Display operation failures in the controls.
    fn ui(&mut self, ctx: &egui::Context, theme: &Theme) {
        SidePanel::right("pline_boolean_controls")
            .default_width(240.0)
            .show(ctx, |ui| {
                ScrollArea::vertical().show(ui, |ui| {
                    ui.heading("Polyline Boolean");
                    mode_combo(ui, "pline_boolean_mode", &mut self.mode);
                    ui.checkbox(&mut self.fill, "Fill");
                    ui.checkbox(&mut self.show_vertices, "Show vertices");
                    ui.checkbox(&mut self.segmented, "Segmented projection")
                        .on_hover_text(
                            "Sample the Boolean boundary into line segments for comparison.",
                        );
                    if self.mode.boolean_mode().is_some() {
                        ui.small(if self.segmented {
                            "Displaying a sampled line projection."
                        } else {
                            "Displaying native line, arc, and Bézier curves."
                        });
                    }
                    if ui.button("Edit Polylines").clicked() {
                        self.editor.show_window();
                    }
                    if let Some(error) = &self.last_error {
                        ui.separator();
                        ui.colored_label(theme.error, error);
                    }
                });
            });

        self.editor.ui(ctx, &mut self.polylines, theme);

        CentralPanel::default().show(ctx, |ui| {
            Plot::new("pline_boolean_plot")
                .data_aspect(1.0)
                .allow_drag(false)
                .show(ui, |plot_ui| {
                    let show_sources = self.mode.boolean_mode().is_none();
                    if show_sources {
                        handle_polyline_drag(plot_ui, &mut self.polylines, &mut self.drag);
                    }
                    self.last_error = None;
                    let vertex = self.show_vertices.then_some(theme.vertex);
                    if show_sources {
                        draw_polyline(
                            plot_ui,
                            "polyline 1",
                            &self.polylines[0],
                            theme.primary,
                            self.fill.then_some(theme.primary.gamma_multiply(0.18)),
                            vertex,
                        );
                        draw_polyline(
                            plot_ui,
                            "polyline 2",
                            &self.polylines[1],
                            theme.secondary,
                            self.fill.then_some(theme.secondary.gamma_multiply(0.18)),
                            vertex,
                        );
                    }

                    match self.mode {
                        BooleanSceneMode::None => {}
                        BooleanSceneMode::Intersects => {
                            match contour_intersections(&self.polylines[0], &self.polylines[1]) {
                                Ok((points, overlaps)) => {
                                    draw_points(plot_ui, "intersections", &points, theme.error);
                                    for (index, overlap) in overlaps.iter().enumerate() {
                                        draw_polyline(
                                            plot_ui,
                                            format!("overlap {index}"),
                                            overlap,
                                            theme.warning,
                                            None,
                                            None,
                                        );
                                    }
                                }
                                Err(error) => self.last_error = Some(error),
                            }
                        }
                        BooleanSceneMode::Slices => {
                            match contour_slices(&self.polylines[0], &self.polylines[1]) {
                                Ok((first, second)) => {
                                    for (index, slice) in
                                        first.iter().chain(second.iter()).enumerate()
                                    {
                                        draw_polyline(
                                            plot_ui,
                                            format!("slice {index}"),
                                            slice,
                                            multi_color(index),
                                            None,
                                            None,
                                        );
                                    }
                                }
                                Err(error) => self.last_error = Some(error),
                            }
                        }
                        mode => {
                            if let Some(op) = mode.boolean_mode() {
                                match boolean_polylines(&self.polylines[0], &self.polylines[1], op)
                                {
                                    Ok(Some(shape)) => {
                                        let display = if self.segmented {
                                            shape.segmented_for_display()
                                        } else {
                                            Ok(shape)
                                        };
                                        match display {
                                            Ok(display) => draw_shape(
                                                plot_ui,
                                                "boolean result",
                                                &display,
                                                theme.result,
                                                self.fill
                                                    .then_some(theme.result.gamma_multiply(0.35)),
                                                vertex,
                                            ),
                                            Err(error) => self.last_error = Some(error),
                                        }
                                    }
                                    Ok(None) => {
                                        self.last_error =
                                            Some("hypercurve reported unresolved topology".into());
                                    }
                                    Err(error) => self.last_error = Some(error),
                                }
                            }
                        }
                    }
                });
        });
    }
}

/// Construction used to produce a single-wire offset or stroke preview.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
enum OffsetMode {
    /// Iterate the display offset, buffering sampled closed wires when available.
    Offset,
    /// Project the kernel’s round filled-region offset to the traversal left.
    HypercurveOffset,
    /// Offset native edges independently to their traversal left.
    RawOffsetSegments,
    /// Stroke the path with round caps and half-width max(|offset|, 0.001).
    Outline,
}

impl OffsetMode {
    /// Return the control label displayed for this selection.
    fn label(self) -> &'static str {
        match self {
            Self::Offset => "Offset",
            Self::HypercurveOffset => "Hypercurve Offset",
            Self::RawOffsetSegments => "Raw Offset Segments",
            Self::Outline => "Open Outline",
        }
    }
}

/// Serializable source records, offset construction and repetition controls.
#[cfg(any(target_arch = "wasm32", test))]
#[derive(Clone, Debug, Serialize, Deserialize)]
struct PlineOffsetSceneState {
    /// Editor wires in source order. The offset and outline views use the first.
    polylines: Vec<Polyline>,
    /// Selected single-wire construction.
    mode: OffsetMode,
    /// Signed distance in editor units, clamped to [−50, 50] on restore.
    offset: f64,
    /// Maximum number of displayed successive buffer steps.
    max_offset_count: usize,
}

/// Plot filled offset generations as compound paths and independent raw edges as wires.
enum OffsetPreview {
    /// Complete material and hole loops for each displayed generation, in operation order.
    Regions(
        /// The region drawn at each step, including a final empty result if reached.
        Vec<Shape>,
    ),
    /// Unjoined native offset edges with no interior fill.
    Edges(
        /// Display wires in source edge order.
        Vec<Polyline>,
    ),
}

/// Single-wire editor with sampled offsets and native offset, raw edge and outline modes.
pub struct PlineOffsetScene {
    /// Editor wires in source order. The offset and outline views use the first.
    polylines: Vec<Polyline>,
    /// Selected single-wire construction.
    mode: OffsetMode,
    /// Signed distance in editor units, clamped to [−50, 50] on restore.
    offset: f64,
    /// Maximum number of displayed successive buffer steps.
    max_offset_count: usize,
    /// Pointer capture and pan state for the current frame sequence.
    drag: DragState,
    /// Table and JSON drafts for this scene’s source polylines.
    editor: PolylineEditor,
    /// Most recent operation diagnostic shown in the side panel.
    last_error: Option<String>,
}

impl Default for PlineOffsetScene {
    /// Stage the mixed wire for ten display offsets at distance one.
    fn default() -> Self {
        let polyline = curve_showcase_contour(0.0, 0.0, 6.4);
        let polylines = vec![polyline];
        let editor = PolylineEditor::single("Vertex Editor");
        Self {
            polylines,
            mode: OffsetMode::Offset,
            offset: 1.0,
            max_offset_count: 10,
            drag: DragState::default(),
            editor,
            last_error: None,
        }
    }
}

impl PlineOffsetScene {
    /// Capture the shareable scene inputs and controls, leaving pointer and window state local.
    #[cfg(any(target_arch = "wasm32", test))]
    fn state(&self) -> PlineOffsetSceneState {
        PlineOffsetSceneState {
            polylines: self.polylines.clone(),
            mode: self.mode,
            offset: self.offset,
            max_offset_count: self.max_offset_count,
        }
    }

    /// Install the validated wire in a new scene and clamp distance and repetitions.
    #[cfg(any(target_arch = "wasm32", test))]
    fn restore(&mut self, state: PlineOffsetSceneState) {
        self.polylines = state.polylines;
        self.mode = state.mode;
        self.offset = state.offset.clamp(-50.0, 50.0);
        self.max_offset_count = state.max_offset_count.min(50);
    }

    /// Draw the source and selected offset results, retaining any generation error for the
    /// controls.
    fn ui(&mut self, ctx: &egui::Context, theme: &Theme) {
        SidePanel::right("pline_offset_controls")
            .default_width(240.0)
            .show(ctx, |ui| {
                ScrollArea::vertical().show(ui, |ui| {
                    ui.heading("Polyline Offset");
                    egui::ComboBox::from_id_salt("pline_offset_mode")
                        .selected_text(self.mode.label())
                        .show_ui(ui, |ui| {
                            for mode in [
                                OffsetMode::Offset,
                                OffsetMode::HypercurveOffset,
                                OffsetMode::RawOffsetSegments,
                                OffsetMode::Outline,
                            ] {
                                ui.selectable_value(&mut self.mode, mode, mode.label());
                            }
                        });
                    ui.add(Slider::new(&mut self.offset, -50.0..=50.0).text("Offset"));
                    if self.mode == OffsetMode::Offset {
                        ui.add(
                            Slider::new(&mut self.max_offset_count, 0..=50)
                                .integer()
                                .text("Max count"),
                        );
                    }
                    if ui.button("Edit Vertices").clicked() {
                        self.editor.show_window();
                    }
                    if let Some(error) = &self.last_error {
                        ui.separator();
                        ui.colored_label(theme.error, error);
                    }
                });
            });
        self.editor.ui(ctx, &mut self.polylines, theme);

        CentralPanel::default().show(ctx, |ui| {
            Plot::new("pline_offset_plot")
                .data_aspect(1.0)
                .allow_drag(false)
                .show(ui, |plot_ui| {
                    handle_polyline_drag(plot_ui, &mut self.polylines, &mut self.drag);
                    let source = &self.polylines[0];
                    draw_polyline(
                        plot_ui,
                        "source",
                        source,
                        theme.accent,
                        None,
                        Some(theme.vertex),
                    );
                    self.last_error = None;
                    match self.build_offset_state() {
                        Ok(OffsetPreview::Regions(shapes)) => {
                            for (index, shape) in shapes.iter().enumerate() {
                                let color = multi_color(index);
                                draw_shape(
                                    plot_ui,
                                    &format!("offset {index}"),
                                    shape,
                                    color,
                                    Some(color.gamma_multiply(0.16)),
                                    None,
                                );
                            }
                        }
                        Ok(OffsetPreview::Edges(wires)) => {
                            for (index, wire) in wires.iter().enumerate() {
                                draw_polyline(
                                    plot_ui,
                                    format!("offset {index}"),
                                    wire,
                                    multi_color(index),
                                    None,
                                    None,
                                );
                            }
                        }
                        Err(error) => self.last_error = Some(error),
                    }
                });
        });
    }

    /// Build output for the first wire under the selected mode. Repeated display offsets stop on
    /// an empty generation and propagate a failed step.
    fn build_offset_state(&self) -> Result<OffsetPreview, String> {
        let source = &self.polylines[0];
        let regions = match self.mode {
            OffsetMode::HypercurveOffset => vec![source.hypercurve_offset(self.offset)?],
            OffsetMode::RawOffsetSegments => {
                return source
                    .raw_offset_segments(self.offset)
                    .map(OffsetPreview::Edges);
            }
            OffsetMode::Outline => {
                vec![source.outline(self.offset.abs().max(0.001), OffsetCap::Round)?]
            }
            OffsetMode::Offset => source.display_offsets(self.offset, self.max_offset_count)?,
        };
        Ok(OffsetPreview::Regions(regions))
    }
}

/// Shareable pair of shapes including material and hole assignments.
#[cfg(any(target_arch = "wasm32", test))]
#[derive(Clone, Debug, Serialize, Deserialize)]
struct MultiPlineBooleanSceneState {
    /// First operand, including the minuend for difference.
    first: Shape,
    /// Second operand, including the subtrahend for difference.
    second: Shape,
    /// Selected regularized operation. An absent selection displays the operands.
    op: Option<BooleanMode>,
    /// Sample the Boolean result into display chords when enabled.
    segmented: bool,
}

/// Editable material and hole loops for two regularized Boolean operands.
pub struct MultiPlineBooleanScene {
    /// First operand, including the minuend for difference.
    first: Shape,
    /// Second operand, including the subtrahend for difference.
    second: Shape,
    /// Selected regularized operation. An absent selection displays the operands.
    op: Option<BooleanMode>,
    /// Sample the Boolean result into display chords when enabled.
    segmented: bool,
    /// Pointer capture and pan state for the current frame sequence.
    drag: ShapeDragState,
    /// Most recent operation diagnostic shown in the side panel.
    last_error: Option<String>,
}

impl Default for MultiPlineBooleanScene {
    /// Assign the authored material and hole markers and start with the clipping operand visible.
    fn default() -> Self {
        let plines = default_multi_boolean_plines();
        Self {
            first: Shape::from_marked_loops(plines),
            second: Shape::from_materials(vec![curve_boolean_clip_contour(0.0, 0.0, 6.2)]),
            op: None,
            segmented: false,
            drag: ShapeDragState::default(),
            last_error: None,
        }
    }
}

impl MultiPlineBooleanScene {
    /// Capture the shareable scene inputs and controls, leaving pointer and window state local.
    #[cfg(any(target_arch = "wasm32", test))]
    fn state(&self) -> MultiPlineBooleanSceneState {
        MultiPlineBooleanSceneState {
            first: self.first.clone(),
            second: self.second.clone(),
            op: self.op,
            segmented: self.segmented,
        }
    }

    /// Install both validated compound operands and the selected operation.
    #[cfg(any(target_arch = "wasm32", test))]
    fn restore(&mut self, state: MultiPlineBooleanSceneState) {
        self.first = state.first;
        self.second = state.second;
        self.op = state.op;
        self.segmented = state.segmented;
    }

    /// Handle dragging across both role lists and display operands or the chosen Boolean boundary.
    fn ui(&mut self, ctx: &egui::Context, theme: &Theme) {
        SidePanel::right("multi_boolean_controls")
            .default_width(240.0)
            .show(ctx, |ui| {
                ScrollArea::vertical().show(ui, |ui| {
                    ui.heading("Multi Polyline Boolean");
                    ui.radio_value(&mut self.op, None, "None");
                    ui.radio_value(&mut self.op, Some(BooleanMode::Union), "Or");
                    ui.radio_value(&mut self.op, Some(BooleanMode::Intersection), "And");
                    ui.radio_value(&mut self.op, Some(BooleanMode::Difference), "Not");
                    ui.radio_value(&mut self.op, Some(BooleanMode::Xor), "Xor");
                    ui.checkbox(&mut self.segmented, "Segmented projection")
                        .on_hover_text(
                            "Sample the Boolean boundary into line segments for comparison.",
                        );
                    if self.op.is_some() {
                        ui.small(if self.segmented {
                            "Displaying a sampled line projection."
                        } else {
                            "Displaying native line, arc, and Bézier curves."
                        });
                    }
                    if let Some(error) = &self.last_error {
                        ui.separator();
                        ui.colored_label(theme.error, error);
                    }
                });
            });
        CentralPanel::default().show(ctx, |ui| {
            Plot::new("multi_boolean_plot")
                .data_aspect(1.0)
                .allow_drag(false)
                .show(ui, |plot_ui| {
                    handle_shape_drag(plot_ui, &mut self.first, &mut self.second, &mut self.drag);
                    self.last_error = None;
                    if let Some(op) = self.op {
                        match self.first.boolean(&self.second, op) {
                            Ok(Some(result)) => {
                                let display = if self.segmented {
                                    result.segmented_for_display()
                                } else {
                                    Ok(result)
                                };
                                match display {
                                    Ok(display) => draw_shape(
                                        plot_ui,
                                        "multi boolean result",
                                        &display,
                                        theme.result,
                                        Some(theme.result.gamma_multiply(0.35)),
                                        Some(theme.vertex),
                                    ),
                                    Err(error) => self.last_error = Some(error),
                                }
                            }
                            Ok(None) => {
                                self.last_error =
                                    Some("hypercurve reported unresolved topology".into());
                            }
                            Err(error) => self.last_error = Some(error),
                        }
                    } else {
                        draw_shape(
                            plot_ui,
                            "shape 1",
                            &self.first,
                            theme.primary,
                            Some(theme.primary.gamma_multiply(0.16)),
                            Some(theme.primary),
                        );
                        draw_shape(
                            plot_ui,
                            "shape 2",
                            &self.second,
                            theme.secondary,
                            Some(theme.secondary.gamma_multiply(0.16)),
                            Some(theme.secondary),
                        );
                    }
                });
        });
    }
}

/// Output layer shown for offsets of a sampled multi-loop region.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Serialize, Deserialize)]
enum MultiOffsetMode {
    /// Show successive compound buffer boundaries up to the count control.
    #[default]
    Offset,
    /// Overlay point intersections between distinct material contours of the first buffer.
    OffsetIntersects,
    /// Show the first compound buffer boundary.
    OffsetLoops,
}

/// Stored editor loops and controls for the compound Geo buffer preview.
#[cfg(any(target_arch = "wasm32", test))]
#[derive(Clone, Debug, Serialize, Deserialize)]
struct MultiPlineOffsetSceneState {
    /// Ordered source loops grouped for the sampled compound buffer.
    polylines: Vec<Polyline>,
    /// Selected compound preview layer.
    mode: MultiOffsetMode,
    /// Signed distance in editor units, clamped to [−50, 50] on restore.
    offset: f64,
    /// Maximum number of displayed successive buffer steps.
    max_offset_count: usize,
}

/// Compound buffer preview with editable source loops and optional material intersection markers.
pub struct MultiPlineOffsetScene {
    /// Ordered source loops grouped for the sampled compound buffer.
    polylines: Vec<Polyline>,
    /// Selected compound preview layer.
    mode: MultiOffsetMode,
    /// Signed distance in editor units, clamped to [−50, 50] on restore.
    offset: f64,
    /// Maximum number of displayed successive buffer steps.
    max_offset_count: usize,
    /// Pointer capture and pan state for the current frame sequence.
    drag: DragState,
    /// Table and JSON drafts for this scene’s source polylines.
    editor: PolylineEditor,
    /// Most recent operation diagnostic shown in the side panel.
    last_error: Option<String>,
}

impl Default for MultiPlineOffsetScene {
    /// Stage the enlarged mixed-family loops for twelve buffer previews at distance two.
    fn default() -> Self {
        let polylines = default_multi_offset_plines();
        let editor = PolylineEditor::multi("Multi-Polyline Editor");
        Self {
            polylines,
            mode: MultiOffsetMode::Offset,
            offset: 2.0,
            max_offset_count: 12,
            drag: DragState::default(),
            editor,
            last_error: None,
        }
    }
}

impl MultiPlineOffsetScene {
    /// Capture the shareable scene inputs and controls, leaving pointer and window state local.
    #[cfg(any(target_arch = "wasm32", test))]
    fn state(&self) -> MultiPlineOffsetSceneState {
        MultiPlineOffsetSceneState {
            polylines: self.polylines.clone(),
            mode: self.mode,
            offset: self.offset,
            max_offset_count: self.max_offset_count,
        }
    }

    /// Install the validated rings in a new scene and clamp distance and repetitions.
    #[cfg(any(target_arch = "wasm32", test))]
    fn restore(&mut self, state: MultiPlineOffsetSceneState) {
        self.polylines = state.polylines;
        self.mode = state.mode;
        self.offset = state.offset.clamp(-50.0, 50.0);
        self.max_offset_count = state.max_offset_count.min(50);
    }

    /// Group edited loops by display winding and draw the selected buffer layers. Sampling and
    /// operation failures are retained for the controls.
    fn ui(&mut self, ctx: &egui::Context, theme: &Theme) {
        SidePanel::right("multi_offset_controls")
            .default_width(240.0)
            .show(ctx, |ui| {
                ScrollArea::vertical().show(ui, |ui| {
                    ui.heading("Multi Polyline Offset");
                    egui::ComboBox::from_id_salt("multi_offset_mode")
                        .selected_text(match self.mode {
                            MultiOffsetMode::Offset => "Offset",
                            MultiOffsetMode::OffsetIntersects => "Offset Intersects",
                            MultiOffsetMode::OffsetLoops => "Offset Loops",
                        })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut self.mode, MultiOffsetMode::Offset, "Offset");
                            ui.selectable_value(
                                &mut self.mode,
                                MultiOffsetMode::OffsetIntersects,
                                "Offset Intersects",
                            );
                            ui.selectable_value(
                                &mut self.mode,
                                MultiOffsetMode::OffsetLoops,
                                "Offset Loops",
                            );
                        });
                    ui.add(Slider::new(&mut self.offset, -50.0..=50.0).text("Offset"));
                    if self.mode == MultiOffsetMode::Offset {
                        ui.add(
                            Slider::new(&mut self.max_offset_count, 0..=50)
                                .integer()
                                .text("Max count"),
                        );
                    }
                    if ui.button("Edit Polylines").clicked() {
                        self.editor.show_window();
                    }
                    if let Some(error) = &self.last_error {
                        ui.separator();
                        ui.colored_label(theme.error, error);
                    }
                });
            });
        self.editor.ui(ctx, &mut self.polylines, theme);

        CentralPanel::default().show(ctx, |ui| {
            self.last_error = Plot::new("multi_offset_plot")
                .data_aspect(1.0)
                .allow_drag(false)
                .show(ui, |plot_ui| {
                    handle_polyline_drag(plot_ui, &mut self.polylines, &mut self.drag);
                    let source = Shape::from_display_winding(self.polylines.clone())?;
                    draw_shape(
                        plot_ui,
                        "multi source",
                        &source,
                        theme.accent,
                        None,
                        Some(theme.vertex),
                    );

                    let count = if self.mode == MultiOffsetMode::Offset {
                        self.max_offset_count
                    } else {
                        1
                    };
                    for (index, shape) in source
                        .display_offsets(self.offset, count)?
                        .iter()
                        .enumerate()
                    {
                        let color = if self.mode == MultiOffsetMode::Offset {
                            multi_color(index)
                        } else {
                            theme.primary
                        };
                        draw_shape(
                            plot_ui,
                            &format!("offset loops {index}"),
                            shape,
                            color,
                            None,
                            None,
                        );
                        if self.mode == MultiOffsetMode::OffsetIntersects {
                            let points = shape.display_material_intersections()?;
                            draw_points(
                                plot_ui,
                                "sampled offset intersections",
                                &points,
                                theme.error,
                            );
                        }
                    }
                    Ok(())
                })
                .inner
                .err();
        });
    }
}

/// Pointer capture for editing one polyline handle or panning the current plot.
#[derive(Default)]
struct DragState {
    /// Indices of the captured polyline and flattened handle.
    grabbed: Option<(usize, usize)>,
    /// Whether a press away from a handle started panning.
    dragging_plot: bool,
}

/// Pointer capture across both operands and their separate material and hole lists.
#[derive(Default)]
struct ShapeDragState {
    /// Operand index, loop role, loop index and handle index captured by the press.
    grabbed: Option<(usize, ShapeContourRole, usize, usize)>,
    /// Whether a press away from a handle started panning.
    dragging_plot: bool,
}

/// Loop list containing a grabbed handle within a Boolean operand.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum ShapeContourRole {
    /// The grabbed loop belongs to the material list.
    Material,
    /// The grabbed loop belongs to the hole list.
    Hole,
}

/// Maximum loops in one validated shared list or compound operand.
#[cfg(any(target_arch = "wasm32", test))]
const MAX_SHARED_POLYLINES: usize = 256;
/// Maximum flattened handles across one validated shared list or compound operand.
#[cfg(any(target_arch = "wasm32", test))]
const MAX_SHARED_VERTICES: usize = 16_384;

/// Enforce the per-list and combined compound-operand share limits
/// before constructing any exact spans for this list. Counting shared
/// joints twice matches the table. Neither limit bounds total kernel work.
#[cfg(any(target_arch = "wasm32", test))]
fn validate_shared_size<'a>(
    wires: impl Iterator<Item = &'a Polyline>,
    label: &str,
) -> Result<(), String> {
    let mut handles = 0usize;
    for (index, wire) in wires.enumerate() {
        if index >= MAX_SHARED_POLYLINES {
            return Err(format!(
                "{label} exceeds the shared-state limit of {MAX_SHARED_POLYLINES} polylines"
            ));
        }
        handles = handles.saturating_add(wire.handle_count());
        if handles > MAX_SHARED_VERTICES {
            return Err(format!(
                "{label} exceeds the shared-state limit of {MAX_SHARED_VERTICES} handles"
            ));
        }
    }
    Ok(())
}

/// Reject a nonfinite stored scalar before clamping it to the slider range.
#[cfg(any(target_arch = "wasm32", test))]
fn validate_finite_state(value: f64, label: &str) -> Result<(), String> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(format!("{label} must be finite"))
    }
}

/// Capture the first handle hit and apply plot-coordinate deltas until release. A press away from
/// handles pans the plot.
fn handle_polyline_drag(
    plot_ui: &mut egui_plot::PlotUi<'_>,
    polylines: &mut [Polyline],
    state: &mut DragState,
) {
    if plot_ui.ctx().input(|i| i.pointer.any_released()) {
        state.grabbed = None;
        state.dragging_plot = false;
        return;
    }
    if let Some((pline_index, vertex_index)) = state.grabbed {
        let delta = plot_ui.pointer_coordinate_drag_delta();
        if let Some(vertex) = polylines
            .get(pline_index)
            .and_then(|polyline| polyline.handle(vertex_index))
        {
            polylines[pline_index].set_handle(
                vertex_index,
                vertex.x + f64::from(delta.x),
                vertex.y + f64::from(delta.y),
            );
        }
        return;
    }
    if state.dragging_plot {
        plot_ui.translate_bounds(-plot_ui.pointer_coordinate_drag_delta());
        return;
    }
    if plot_ui.ctx().input(|i| i.pointer.any_pressed())
        && let Some(coord) = plot_ui.ctx().pointer_interact_pos()
    {
        state.grabbed = find_near_vertex(plot_ui, coord, polylines);
        state.dragging_plot = state.grabbed.is_none();
    }
}

/// Drag a handle in its original operand and loop role, or pan when the press misses both shapes.
fn handle_shape_drag(
    plot_ui: &mut egui_plot::PlotUi<'_>,
    first: &mut Shape,
    second: &mut Shape,
    state: &mut ShapeDragState,
) {
    if plot_ui.ctx().input(|i| i.pointer.any_released()) {
        state.grabbed = None;
        state.dragging_plot = false;
        return;
    }
    if let Some((shape_index, role, pline_index, vertex_index)) = state.grabbed {
        let delta = plot_ui.pointer_coordinate_drag_delta();
        let shape = if shape_index == 0 { first } else { second };
        let polylines = match role {
            ShapeContourRole::Material => &mut shape.materials,
            ShapeContourRole::Hole => &mut shape.holes,
        };
        if let Some(vertex) = polylines
            .get(pline_index)
            .and_then(|polyline| polyline.handle(vertex_index))
        {
            polylines[pline_index].set_handle(
                vertex_index,
                vertex.x + f64::from(delta.x),
                vertex.y + f64::from(delta.y),
            );
        }
        return;
    }
    if state.dragging_plot {
        plot_ui.translate_bounds(-plot_ui.pointer_coordinate_drag_delta());
        return;
    }
    if plot_ui.ctx().input(|i| i.pointer.any_pressed())
        && let Some(coord) = plot_ui.ctx().pointer_interact_pos()
    {
        state.grabbed = find_near_shape_vertex(plot_ui, coord, 0, first)
            .or_else(|| find_near_shape_vertex(plot_ui, coord, 1, second));
        state.dragging_plot = state.grabbed.is_none();
    }
}

/// Search material handles before hole handles and attach the operand index and role to the hit.
fn find_near_shape_vertex(
    plot_ui: &egui_plot::PlotUi<'_>,
    coord: egui::Pos2,
    shape_index: usize,
    shape: &Shape,
) -> Option<(usize, ShapeContourRole, usize, usize)> {
    find_near_vertex(plot_ui, coord, &shape.materials)
        .map(|(pline, vertex)| (shape_index, ShapeContourRole::Material, pline, vertex))
        .or_else(|| {
            find_near_vertex(plot_ui, coord, &shape.holes)
                .map(|(pline, vertex)| (shape_index, ShapeContourRole::Hole, pline, vertex))
        })
}

/// Display all set operations and contour views in selection order.
fn mode_combo(ui: &mut egui::Ui, id: &str, mode: &mut BooleanSceneMode) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(mode.label())
        .show_ui(ui, |ui| {
            for value in [
                BooleanSceneMode::None,
                BooleanSceneMode::Union,
                BooleanSceneMode::Intersection,
                BooleanSceneMode::Difference,
                BooleanSceneMode::Xor,
                BooleanSceneMode::Intersects,
                BooleanSceneMode::Slices,
            ] {
                ui.selectable_value(mode, value, value.label());
            }
        });
}

/// Build the marked mixed-family Boolean fixture at scale 6.2.
fn default_multi_boolean_plines() -> Vec<Polyline> {
    curve_showcase_polylines(0.0, 0.0, 6.2)
}

/// Build the mixed-family buffer fixture at scale 55.
fn default_multi_offset_plines() -> Vec<Polyline> {
    curve_showcase_polylines(0.0, 0.0, 55.0)
}

/// Cycle through eight overlay colors by step or fragment index.
fn multi_color(index: usize) -> egui::Color32 {
    /// Repeating palette for overlaid generations and split fragments.
    const COLORS: [egui::Color32; 8] = [
        egui::Color32::from_rgb(80, 170, 255),
        egui::Color32::from_rgb(255, 130, 130),
        egui::Color32::from_rgb(110, 210, 125),
        egui::Color32::from_rgb(240, 190, 80),
        egui::Color32::from_rgb(185, 135, 255),
        egui::Color32::from_rgb(80, 210, 210),
        egui::Color32::from_rgb(230, 125, 200),
        egui::Color32::from_rgb(170, 190, 90),
    ];
    COLORS[index % COLORS.len()]
}

#[cfg(test)]
mod tests {
    //! Scene restore, default geometry and shared-input regressions.
    use super::*;
    use crate::geometry::CurvePrimitive;

    /// Decode the original shared mixed-family operands that exposed a Boolean blocker.
    fn shared_blocker_polylines() -> Vec<Polyline> {
        serde_json::from_str(
            r#"[
                {"curve_data":[
                    {"kind":"line","start":{"x":-18.6,"y":-6.2,"bulge":0.0},"end":{"x":-14.20650382593274,"y":-19.07368476688862,"bulge":0.0}},
                    {"kind":"circular_arc","start":{"x":-14.20650382593274,"y":-19.07368476688862,"bulge":0.0},"end":{"x":-6.4565038147568705,"y":-21.17386977761984,"bulge":0.0},"bulge":0.46},
                    {"kind":"quadratic_bezier","start":{"x":-6.4565038147568705,"y":-21.17386977761984,"bulge":0.0},"control":{"x":-0.31000000000000005,"y":7.13,"bulge":0.0},"end":{"x":4.03,"y":-4.03,"bulge":0.0}},
                    {"kind":"cubic_bezier","start":{"x":4.03,"y":-4.03,"bulge":0.0},"control1":{"x":7.184295191466809,"y":-46.13835323035717,"bulge":0.0},"control2":{"x":10.85,"y":5.89,"bulge":0.0},"end":{"x":14.600491094738247,"y":-20.78282692939043,"bulge":0.0}},
                    {"kind":"rational_quadratic","start":{"x":14.600491094738247,"y":-20.78282692939043,"bulge":0.0},"control":{"x":18.91,"y":6.2,"bulge":0.0},"end":{"x":20.150000000000002,"y":6.820000000000001,"bulge":0.0},"start_weight":1.0,"control_weight":0.36,"end_weight":1.0},
                    {"kind":"line","start":{"x":20.150000000000002,"y":6.820000000000001,"bulge":0.0},"end":{"x":7.4399999999999995,"y":10.85,"bulge":0.0}},
                    {"kind":"line","start":{"x":7.4399999999999995,"y":10.85,"bulge":0.0},"end":{"x":-16.43,"y":7.13,"bulge":0.0}},
                    {"kind":"line","start":{"x":-16.43,"y":7.13,"bulge":0.0},"end":{"x":-18.6,"y":-6.2,"bulge":0.0}}
                ],"vertex_data":[],"is_closed":true,"is_hole":false},
                {"curve_data":[
                    {"kind":"cubic_bezier","start":{"x":-24.8,"y":-18.6,"bulge":0.0},"control1":{"x":-12.4,"y":-20.77,"bulge":0.0},"control2":{"x":12.4,"y":-20.77,"bulge":0.0},"end":{"x":24.8,"y":-18.6,"bulge":0.0}},
                    {"kind":"line","start":{"x":24.8,"y":-18.6,"bulge":0.0},"end":{"x":24.8,"y":8.06,"bulge":0.0}},
                    {"kind":"line","start":{"x":24.8,"y":8.06,"bulge":0.0},"end":{"x":-24.8,"y":8.06,"bulge":0.0}},
                    {"kind":"line","start":{"x":-24.8,"y":8.06,"bulge":0.0},"end":{"x":-24.8,"y":-18.6,"bulge":0.0}}
                ],"vertex_data":[],"is_closed":true,"is_hole":false}
            ]"#,
        )
        .expect("shared Polyline Boolean state should deserialize")
    }

    /// Require a nonempty boundary using only explicit primitive records on every loop.
    fn assert_native_boolean_curves(shape: &Shape, op: BooleanMode) {
        let polylines = shape
            .materials
            .iter()
            .chain(shape.holes.iter())
            .collect::<Vec<_>>();
        assert!(!polylines.is_empty(), "{op:?} should retain boundary loops");
        assert!(
            polylines.iter().all(|polyline| {
                polyline.vertex_data.is_empty() && !polyline.curve_data.is_empty()
            }),
            "{op:?} lowered a boolean boundary to bulge/polyline vertices"
        );
    }

    /// Detect any explicit non-line primitive, including a circular arc.
    fn has_higher_order_curve(shape: &Shape) -> bool {
        shape
            .materials
            .iter()
            .chain(shape.holes.iter())
            .any(|polyline| {
                polyline
                    .curve_data
                    .iter()
                    .any(|curve| !matches!(curve, CurvePrimitive::Line { .. }))
            })
    }

    /// Check projected endpoints of every explicit line in both role lists.
    fn assert_no_zero_length_lines(shape: &Shape, op: BooleanMode) {
        for (loop_index, polyline) in shape.materials.iter().chain(shape.holes.iter()).enumerate() {
            for (curve_index, curve) in polyline.curve_data.iter().enumerate() {
                if let CurvePrimitive::Line { start, end } = curve {
                    assert!(
                        start.x != end.x || start.y != end.y,
                        "{op:?} returned a zero-length line in loop {loop_index}, curve {curve_index}"
                    );
                }
            }
        }
    }

    /// Require the combined display samples to span more than one unit on each axis.
    fn assert_visible_extent(shape: &Shape, op: BooleanMode) {
        let points = shape
            .materials
            .iter()
            .chain(shape.holes.iter())
            .flat_map(|polyline| polyline.sample_points(0.04).unwrap())
            .collect::<Vec<_>>();
        let min_x = points
            .iter()
            .map(|point| point[0])
            .fold(f64::INFINITY, f64::min);
        let max_x = points
            .iter()
            .map(|point| point[0])
            .fold(f64::NEG_INFINITY, f64::max);
        let min_y = points
            .iter()
            .map(|point| point[1])
            .fold(f64::INFINITY, f64::min);
        let max_y = points
            .iter()
            .map(|point| point[1])
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(
            max_x - min_x > 1.0 && max_y - min_y > 1.0,
            "{op:?} collapsed to a non-visible extent: x={min_x}..{max_x}, y={min_y}..{max_y}"
        );
    }

    /// Check the Boolean scene’s two authored material contours and three marked cutouts.
    #[test]
    fn multi_defaults_are_sorted_into_material_and_hole_bins() {
        let shape = MultiPlineBooleanScene::default().first;
        assert_eq!(shape.materials.len(), 2);
        assert_eq!(shape.holes.len(), 3);
        assert!(shape.materials.iter().all(|polyline| !polyline.is_hole));
        assert!(shape.holes.iter().all(|polyline| polyline.is_hole));
    }

    /// Run all four set operations on the default compound fixture and inspect the native boundary
    /// records.
    #[test]
    fn multi_boolean_defaults_resolve_all_boolean_modes() {
        let scene = MultiPlineBooleanScene::default();

        for op in [
            BooleanMode::Union,
            BooleanMode::Intersection,
            BooleanMode::Difference,
            BooleanMode::Xor,
        ] {
            let result = scene
                .first
                .boolean(&scene.second, op)
                .unwrap()
                .unwrap_or_else(|| {
                    panic!("default multi-polyline boolean was unresolved for {op:?}")
                });
            assert_native_boolean_curves(&result, op);
        }
    }

    /// Check all four results for visible extent and usable lines, then compare native and
    /// segmented display records.
    #[test]
    fn polyline_boolean_defaults_resolve_all_boolean_modes() {
        let scene = PlineBooleanScene::default();

        for op in [
            BooleanMode::Union,
            BooleanMode::Intersection,
            BooleanMode::Difference,
            BooleanMode::Xor,
        ] {
            let result = boolean_polylines(&scene.polylines[0], &scene.polylines[1], op)
                .unwrap()
                .unwrap_or_else(|| panic!("default polyline boolean was unresolved for {op:?}"));
            assert_native_boolean_curves(&result, op);
            assert_no_zero_length_lines(&result, op);
            assert_visible_extent(&result, op);
            if op == BooleanMode::Intersection {
                assert!(
                    has_higher_order_curve(&result),
                    "intersection should visibly retain native higher-order curves"
                );
            }
        }

        let union = boolean_polylines(&scene.polylines[0], &scene.polylines[1], BooleanMode::Union)
            .unwrap()
            .expect("default union should resolve");
        assert!(
            has_higher_order_curve(&union),
            "boolean union should preserve native higher-order curves"
        );
        let segmented = union.segmented_for_display().unwrap();
        assert!(
            segmented
                .materials
                .iter()
                .chain(segmented.holes.iter())
                .all(|polyline| {
                    polyline.curve_data.is_empty() && !polyline.vertex_data.is_empty()
                }),
            "segmented display mode should project native curves to finite vertices"
        );
    }

    /// Replay the saved mixed-family case for every set operation and collect all diagnostics
    /// before asserting.
    #[test]
    fn shared_polyline_boolean_state_resolves_all_boolean_modes() {
        let polylines = shared_blocker_polylines();
        let mut failures = Vec::new();

        for op in [
            BooleanMode::Union,
            BooleanMode::Intersection,
            BooleanMode::Difference,
            BooleanMode::Xor,
        ] {
            match boolean_polylines(&polylines[0], &polylines[1], op) {
                Ok(Some(result)) => {
                    assert_native_boolean_curves(&result, op);
                    assert_no_zero_length_lines(&result, op);
                }
                Ok(None) => failures.push(format!("{op:?}: unresolved topology")),
                Err(error) => failures.push(format!("{op:?}: {error}")),
            }
        }

        assert!(failures.is_empty(), "{}", failures.join("\n"));
    }

    /// Require the built-in wire and default offset controls to yield visible output.
    #[test]
    fn polyline_offset_default_scene_produces_visible_offsets() {
        let scene = PlineOffsetScene::default();

        assert!(
            matches!(scene.build_offset_state().unwrap(), OffsetPreview::Regions(shapes) if shapes.iter().any(|shape| !shape.materials.is_empty())),
            "default polyline offset scene should produce at least one visible offset"
        );
    }

    /// Check two dilation and erosion steps for both traversals of the same square.
    /// Each x extent follows the sign of the original traversal on both steps.
    #[test]
    fn repeated_offsets_keep_the_source_traversal_sign() {
        let mut corners = [(0., 0., 0.), (12., 0., 0.), (12., 12., 0.), (0., 12., 0.)];
        for ccw in [true, false] {
            if !ccw {
                corners.reverse();
            }
            for distance in [1., -1.] {
                let scene = PlineOffsetScene {
                    polylines: vec![Polyline::closed(&corners)],
                    max_offset_count: 2,
                    offset: distance,
                    ..Default::default()
                };
                let OffsetPreview::Regions(shapes) = scene.build_offset_state().unwrap() else {
                    panic!("expected regions");
                };
                assert_eq!(shapes.len(), 2);
                for (index, shape) in shapes.iter().enumerate() {
                    assert_eq!((shape.materials.len(), shape.holes.len()), (1, 0));
                    let wire = &shape.materials[0];
                    let xmin = wire
                        .vertex_data
                        .iter()
                        .map(|v| v.x)
                        .fold(f64::INFINITY, f64::min);
                    let expected = (index + 1) as f64 * if ccw { distance } else { -distance };
                    assert!(
                        (xmin - expected).abs() < 1e-5,
                        "ccw={ccw} distance={distance} step={index} xmin={xmin}, expected {expected}"
                    );
                }
            }
        }
    }

    /// A retraced bridge encodes an even-odd hole. Erosion shrinks the outer square
    /// and expands its hole, which must remain in the hole bin at every step.
    #[test]
    fn repeated_offsets_keep_a_hole_in_its_material_component() {
        let source = Polyline::closed(&[
            (0., 0., 0.),
            (12., 0., 0.),
            (12., 12., 0.),
            (0., 12., 0.),
            (0., 0., 0.),
            (3., 3., 0.),
            (3., 9., 0.),
            (9., 9., 0.),
            (9., 3., 0.),
            (3., 3., 0.),
        ]);
        let scene = PlineOffsetScene {
            polylines: vec![source],
            max_offset_count: 2,
            offset: 0.5,
            ..Default::default()
        };
        let OffsetPreview::Regions(shapes) = scene.build_offset_state().unwrap() else {
            panic!("expected regions");
        };
        assert_eq!(shapes.len(), 2);
        for (index, shape) in shapes.iter().enumerate() {
            assert_eq!((shape.materials.len(), shape.holes.len()), (1, 1));
            let xmin = shape.holes[0]
                .vertex_data
                .iter()
                .map(|v| v.x)
                .fold(f64::INFINITY, f64::min);
            assert!((xmin - (3.0 - 0.5 * (index + 1) as f64)).abs() < 1e-5);
        }
    }

    /// Removing a unit from a narrow bridge disconnects the two square lobes.
    /// Both survive a second step with independently predictable outer boundaries.
    #[test]
    fn repeated_offsets_keep_both_components_after_a_split() {
        let wire = Polyline::closed(&[
            (0., 0., 0.),
            (6., 0., 0.),
            (6., 2.5, 0.),
            (10., 2.5, 0.),
            (10., 0., 0.),
            (16., 0., 0.),
            (16., 6., 0.),
            (10., 6., 0.),
            (10., 3.5, 0.),
            (6., 3.5, 0.),
            (6., 6., 0.),
            (0., 6., 0.),
        ]);
        let shapes = wire.display_offsets(1., 2).unwrap();
        assert_eq!(shapes.len(), 2);
        for (step, shape) in shapes.iter().enumerate() {
            assert_eq!((shape.materials.len(), shape.holes.len()), (2, 0));
            let mut lobes = shape
                .materials
                .iter()
                .map(|part| {
                    part.vertex_data
                        .iter()
                        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
                            (lo.min(v.x), hi.max(v.x))
                        })
                })
                .collect::<Vec<_>>();
            lobes.sort_by(|a, b| a.0.total_cmp(&b.0));
            let inset = (step + 1) as f64;
            assert!((lobes[0].0 - inset).abs() < 1e-5);
            assert!((lobes[1].1 - (16. - inset)).abs() < 1e-5);
            assert!(lobes[0].1 < 8. && lobes[1].0 > 8.);
        }
    }

    /// A compound buffer merges squares once their expanding boundaries meet.
    /// Eroding past their inradii yields one terminal empty generation.
    #[test]
    fn compound_offset_merges_and_stops_at_empty() {
        let square =
            |x| Polyline::closed(&[(x, 0., 0.), (x + 4., 0., 0.), (x + 4., 4., 0.), (x, 4., 0.)]);
        let source = Shape::from_marked_loops(vec![square(0.), square(7.)]);
        assert!(source.display_offsets(-1., 0).unwrap().is_empty());
        let expanded = source.display_offsets(-1., 2).unwrap();
        assert_eq!(expanded.len(), 2);
        assert_eq!(expanded[0].materials.len(), 2);
        assert_eq!(expanded[1].materials.len(), 1);
        assert!(expanded.iter().all(|shape| shape.holes.is_empty()));
        let eroded = source.display_offsets(3., 3).unwrap();
        assert_eq!(eroded.len(), 1);
        assert!(eroded[0].materials.is_empty() && eroded[0].holes.is_empty());
    }

    /// The default sampled offset preview retains at least one visible loop at distance two.
    #[test]
    fn multi_offset_default_scene_produces_first_visible_offset() {
        let source = Shape::from_display_winding(default_multi_offset_plines()).unwrap();
        let offset = source.display_offsets(2.0, 1).unwrap().pop().unwrap();

        assert!(
            !offset.materials.is_empty() || !offset.holes.is_empty(),
            "default multi-polyline offset scene should produce at least one visible offset"
        );
    }

    /// Encode, decode and restore the default state, checking the tab and selected operand counts.
    #[test]
    fn demo_state_round_trips_through_share_encoding() {
        let scenes = DemoScenes::default();
        let encoded = crate::share::encode_state(&scenes.state().unwrap()).unwrap();
        let decoded = crate::share::decode_state::<DemoScenesState>(&encoded).unwrap();
        let restored = DemoScenes::from_state(decoded).unwrap();

        assert_eq!(restored.active, scenes.active);
        assert_eq!(
            restored.pline_boolean.polylines.len(),
            scenes.pline_boolean.polylines.len()
        );
        assert_eq!(
            restored.multi_offset.polylines.len(),
            scenes.multi_offset.polylines.len()
        );
    }

    /// Original shared geometry with both endpoint weights and all scene
    /// controls explicit. Keep this compressed fixture out of the shipped demo.
    const COMPLETE_SHARE_STATE: &str = "_Td6WFoAAATm1rRGAgAhARwAAAAQz1jM4Dx6B6FdAD2IisaUU5CGpmN9JTsoyCLgCC9eAQQ27Q7WqXNVd1y0-wb6C1ZgWGQnHCWS18V4qXLh9BwxxVau-JTy2x52gCslzqlWcvTnvroRR15N7jOzVVKyl9y2jv_M52lTtD-auC6XkxvB1uahKO3gEPYUyEv6Gz_MtxPx9VmO4SWWxTvjiLar2l_sqU_RXR2jG_u8ckoi6XsMR4Ypa1_H3UgTxdY1Mw1vVzb03gcFA6p644S5WfbZk6vYaSrOPWgCqmTmvytc3SFWzLb4J14ulU_EaDmga_jUJm7IFOQYHd4BlE7dqpJdM6LeRDGuffyga2fw9t6Ia75wfsjHtwv-nX2EkT4ynH5ftPgW5rXpy5_QFZJ6bXF1csuEPDJOXku8sXibG5Sb6KGhlLKx_51DOgm_eYHrjw2Jia9Z74OA9UQulepkwuPi1qvyMe5ASA8xSID3Pbe0RQU_yim8w_pRaI5_Cw-dF6t1NGQZBFoDPXS6RzejKS58RxcWcXMZq7P_9G9UaipRbZZyzf51M3ypK1HpaGTmXsQcK66fKYDNvdtsvUHHe6p6rN0YG8eOh67u62WFn-CB9jfMUoncK0GUKqyJMszKPNxBgPK94CJNRgINPO9JUv6Y_gRXEUwRxy0gxlM7hy-RiA3Fec0SsgR5iVfw9dj-eW1zyMJUGUMUbzf4seGGozHMDBYVHPvPAZEgSGMXRZK07JzZANzoMrABCwhTWgtceTjNriYbDiqlEJa9-Ng2Fvy3M7h30bMfavWt59XehRek3Q1AwlaAXHhHvSsNfQxHNwxztzV0SQ0bObRaENnMPr_YPXn_2wt_gTPv2Gu0G2WVoYQvIPRRKC4rTE_K-jHRBb26yrX5W-byvDtNFPJsJdENs3u47INAMA3YHyxm0lscxHuinpZKKCADt_yL36FwXG3VW9RbYDMlo6RPo_ab8sNap0JvpLpeNeG0qgnYd7lxvm1oAJ2iJCvpmGNxTJPXOeSppq3Esd5diI4SNmbrSDbV_LDT3VoIG_-5SywyDUZNiNZTWBssDzVz2E4jhYbPRGUGXFgL3VIeQjCfiX72gGlSkwwR-oUZefNx6VEGXp0etWatjRyavEIPLPBixGTr3-6hmtn173G_eGml8Pg9G2uwlFmUlUK0gtSSOERSKgpCy598rdFKPVILxnY-HEDdw03f5Ok806H1T6e5jq75mZoj6LeLp9ytiK2XGjzADlyebiGhiYXFidEQ_sWUDIc8PODxPnZp69u2Ak4WcQCkAN0ZMN-sk-was6wpV7Hw_r74AYZmiGbKZeZptph1XoNCUrOOkfkbcaaHyj9JGqH1Q_4r1WUoMDCu97-VGV9QI-JkAmvpyTTre3APTUk7F-M-M19JBvuFqt6S9DMTJNaOcG5cxnNiQurUgIded9eA_pvIxf9nFyVyf7xmOFSVGyCCRlJw0a8KlGo1o-_GPZ1Plg80CI_lWVwK5WbibjUfZZfNDq98d14WTxtCNkOM4sRiYl_leS4f_ozMdZsRUqA0sDGbAoiGKNmkRgWsGf1hPLKg5TrAXxCB3FOtu15_gLWOVOl1PED6J4p_8FC0QgWX9h7bS41BErrDr_NBamoD3wmWypX-k2t1YcMMQVFdwqCUAPWmEYdBZumCSLLYNe2xMfl-Fji3Q0XKEC9WN-kKHASq08hTO54aV9IsTM99nS4BK4h8JtQMeqNcGz1aWZIZ6DAWKJDlmhsYfhPrbgnbOvrD_iqc83itf6ZEGnugcUFo76vZdfO_4nP3dMPS3bJ1GgaeDwxaGXaty4nBHxXPGIO63i17KJ-FqQplMcp2VcBPpQ1viX4ypoaNf_4aL2vz3ZLGGtUz4d0-2qJ6mgvVEq-4yi1UiKGH8HXecne84Uu68jlc2PaVQkC5ffBvWDd5nl19xuPdrcfWCe0Ceqbaedk3hAPFmQvVN_uEDUWWinDJLL20Qz00h2pigKfejW9lz8iZ2UYpqi0qUpYIbdRqUU_1XTQT15D8StYjeR9VBhtEHxvS060xy9K3ORBQiKVXF4JCAzPCZlx2oxkSckSOHKkODOck1j1OAZWcVyOgRAv-laf4S5YdnhmpjwGadonto8SE4bSo1pSXYwLYsv-lis2_PmJ4Vdv_PW1iR2FXs7CBu3buTkfpp_fuxPxgLQ4mUfOtw9kg8zt3efGrJuLGWZyvoycN-jtSp9a1HhefmEBpLi175ZhJFhTtllZQWM40cagjxGkSX5FfwmZoqmWmFYi_GXi1gx4Xo7Ko_L_zhpTdAkn2ngQSeTf9d9k_z1LaaiXg3U6KzjX-2VNgyXdF9S5rzOQFTOqRsgbnq6WyQQvq0DNwx55KOLG15JBRHVkSsV1pPz3BWwSw1fbk7NjXB7e2oEIxcx0MUZRFf3jBkBfYztVpG6mPm0dwmbsYI-XU5hborxpmubQwUswpki0mHAF4hR7LVL_PghXvUep1JQ5ks7qk8ta4P5UFk10bQklMEw3ut0J8GQ-wMO78vnSsff068kFG2AFgYh-CwNynwMpG6Q7EwE6SXl2lnGHrLTmLHCTaZh7M7lViH296p64By374EPy6RRncaskhbm7OuDjojQ5GDSITS0LxZeIkxGfBIAAAAABY33aVHUFh_gABvQ_7eAAA6evU7LHEZ_sCAAAAAARZWg";

    /// Each required field must survive transmission. Check omissions on
    /// actual records, including the three independent segmentation switches.
    #[test]
    fn share_requires_complete_editor_records() {
        let state: serde_json::Value = crate::share::decode_state(COMPLETE_SHARE_STATE).unwrap();
        for (pointer, keys) in [
            ("", &["fillet_radius", "chamfer_setback", "torture"][..]),
            ("/pline_boolean", &["segmented"]),
            ("/multi_boolean", &["segmented"]),
            ("/torture", &["segmented"]),
            (
                "/pline_boolean/polylines/0",
                &["curve_data", "vertex_data", "is_closed", "is_hole"],
            ),
            (
                "/pline_boolean/polylines/0/curve_data/4",
                &["start_weight", "control_weight", "end_weight"],
            ),
        ] {
            for key in keys {
                let mut incomplete = state.clone();
                incomplete
                    .pointer_mut(pointer)
                    .unwrap()
                    .as_object_mut()
                    .unwrap()
                    .remove(*key)
                    .unwrap();
                let error = serde_json::from_value::<DemoScenesState>(incomplete).unwrap_err();
                assert!(error.to_string().contains(key), "{pointer}/{key}: {error}");
            }
        }
    }

    /// Reopen the complete compressed fixture with its original operands,
    /// corner amounts and independent segmentation settings.
    #[test]
    fn complete_share_payload_restores_scene_controls() {
        let state: DemoScenesState = crate::share::decode_state(COMPLETE_SHARE_STATE).unwrap();
        assert_eq!(state.torture, TortureSceneState::default());
        assert!(matches!(
            state.pline_boolean.polylines[0].curve_data[4],
            CurvePrimitive::RationalQuadratic {
                start_weight: 1.0,
                end_weight: 1.0,
                ..
            }
        ));
        let scenes = DemoScenes::from_state(state).unwrap();
        assert_eq!(scenes.active, 0);
        assert_eq!(scenes.fillet.amount(), 5.0);
        assert_eq!(scenes.chamfer.amount(), 4.0);
        assert!(!scenes.pline_boolean.segmented);
        assert!(!scenes.multi_boolean.segmented);
    }

    /// Check built-in tab, corner amounts, loop roles and primitive counts against the requested
    /// layout.
    #[test]
    fn default_state_matches_requested_share_url_layout() {
        let state = DemoScenes::default().state().unwrap();

        assert_eq!(state.active, 0);
        assert_eq!(state.pline_boolean.polylines.len(), 2);
        assert_eq!(state.pline_boolean.polylines[0].curve_data.len(), 8);
        assert_eq!(state.pline_boolean.polylines[1].curve_data.len(), 4);
        assert_eq!(state.pline_offset.polylines.len(), 1);
        assert_eq!(state.pline_offset.polylines[0].curve_data.len(), 8);
        assert_eq!(state.fillet_radius, default_fillet_radius());
        assert_eq!(state.chamfer_setback, default_chamfer_setback());
        assert_eq!(state.multi_boolean.first.materials.len(), 2);
        assert_eq!(state.multi_boolean.first.holes.len(), 3);
        assert_eq!(state.multi_boolean.second.materials.len(), 1);
        assert_eq!(state.multi_boolean.second.holes.len(), 0);
        assert_eq!(
            state
                .multi_offset
                .polylines
                .iter()
                .map(|polyline| polyline.curve_data.len())
                .collect::<Vec<_>>(),
            vec![8, 4, 2, 4, 2]
        );
    }

    /// Restore a canonical empty Boolean operand, then evaluate the union identity.
    #[test]
    fn shared_multi_boolean_accepts_an_empty_operand() {
        let mut state = DemoScenes::default().state().unwrap();
        state.multi_boolean.first = Shape::default();
        let scene = DemoScenes::from_state(state).unwrap().multi_boolean;
        let result = scene
            .first
            .boolean(&scene.second, BooleanMode::Union)
            .unwrap()
            .unwrap();
        assert_eq!(
            result.to_curve_region().unwrap(),
            scene.second.to_curve_region().unwrap()
        );
    }

    /// Reject a NaN distance during restore before slider clamping.
    #[test]
    fn demo_state_rejects_non_finite_offsets() {
        let mut state = DemoScenes::default().state().unwrap();
        state.pline_offset.offset = f64::NAN;

        assert!(DemoScenes::from_state(state).is_err());
    }

    /// Reject a stored two-wire Boolean scene with just one operand.
    #[test]
    fn demo_state_rejects_incomplete_boolean_inputs() {
        let mut state = DemoScenes::default().state().unwrap();
        state.pline_boolean.polylines.pop();

        assert!(DemoScenes::from_state(state).is_err());
    }

    /// The closed bit must not invent a missing edge in a shared path.
    #[test]
    fn authoring_checks_the_last_seam_before_restoring_a_scene() {
        let mut state = DemoScenes::default().state().unwrap();
        let wire = &mut state.pline_boolean.polylines[1];
        wire.curve_data.pop().unwrap();
        assert!(wire.is_closed());
        let path = wire.to_curve_path().unwrap();
        assert!(!path.start().coincides_with(&path.end()).unwrap());
        assert!(DemoScenes::from_state(state).is_err());
    }

    /// A compound operand cannot hide invalid hole geometry behind
    /// valid materials or an empty opposite operand.
    #[test]
    fn authoring_checks_each_hole_before_restoring_a_scene() {
        let mut state = DemoScenes::default().state().unwrap();
        state.multi_boolean.second = Shape::default();
        let hole = &mut state.multi_boolean.first.holes[0];
        hole.curve_data.pop().unwrap();
        assert!(hole.is_closed());
        assert!(DemoScenes::from_state(state).is_err());
    }

    /// Reject invalid live controls on share as well as on import. The
    /// first role can be empty and a failure in the second still counts.
    #[test]
    fn authoring_checks_live_records_before_export() {
        let mut scenes = DemoScenes::default();
        let valid = scenes.state().unwrap();
        scenes.multi_boolean.first = Shape::default();
        scenes.multi_boolean.second.materials[0].is_closed = false;
        let error = scenes.state().unwrap_err();
        assert!(
            error.contains("second multi-polyline boolean shape"),
            "{error}"
        );
        scenes.multi_boolean.second = valid.multi_boolean.second;
        scenes.multi_offset.polylines[0].set_handle(0, f64::NAN, 0.0);
        let error = scenes.state().unwrap_err();
        assert!(
            error.contains("multi-polyline offset") && error.contains("finite"),
            "{error}"
        );
        scenes.multi_offset.polylines = valid.multi_offset.polylines;
        let encoded = crate::share::encode_state(&scenes.state().unwrap()).unwrap();
        let restored =
            DemoScenes::from_state(crate::share::decode_state(&encoded).unwrap()).unwrap();
        assert!(restored.multi_boolean.first.materials.is_empty());
    }

    /// Both budgets cover the two bins together. Check inclusive limits
    /// without requiring a large arrangement or constructing a handle vector.
    #[test]
    fn authoring_share_limits_span_materials_and_holes() {
        let mut state = DemoScenes::default().state().unwrap();
        let shape = &mut state.multi_boolean.first;
        let triangle = Polyline::closed(&[(0., 0., 0.), (0., 1., 0.), (1., 0., 0.)]);
        shape.materials = vec![triangle.clone(); MAX_SHARED_POLYLINES - 1];
        shape.holes = vec![triangle.clone()];
        assert!(validate_shared_size(shape.materials.iter().chain(&shape.holes), "count").is_ok());
        shape.holes.push(triangle.clone());
        let error = state.validate().unwrap_err();
        assert!(error.contains("256 polylines"), "{error}");

        let shape = &mut state.multi_boolean.first;
        let mut large = triangle.clone();
        large.vertex_data.resize(
            MAX_SHARED_VERTICES - 3,
            crate::geometry::Vertex::new(0., 0., 0.),
        );
        shape.materials = vec![large];
        shape.holes = vec![triangle.clone()];
        assert!(validate_shared_size(shape.materials.iter().chain(&shape.holes), "count").is_ok());
        shape.holes.push(triangle);
        let error = state.validate().unwrap_err();
        assert!(error.contains("16384 handles"), "{error}");
        let mixed = &state.pline_boolean.polylines[0];
        assert_eq!(mixed.handle_count(), mixed.handles().len());
    }
}
