//! Edit finite binary64 inputs and inspect Hypertri's indexed triangulations and certainty.

/// Version-one share records and structural checks for edited scenes.
#[cfg(any(target_arch = "wasm32", test))]
#[path = "state.rs"]
mod state;

use egui::{CentralPanel, Color32, RichText, ScrollArea, SidePanel, Stroke, TopBottomPanel};
use egui_plot::{Line, Plot, PlotPoint, PlotPoints, PlotUi, Points, Text};
use hypertri::{
    Constraint, PredicatePolicy, QualityPolicy, Triangle, TriangulationCertainty,
    TriangulationContext,
};
use serde::{Deserialize, Serialize};

/// Permit the kernel's 512-bit fallback. Each completed operation reports whether it used it.
const APPROX: TriangulationContext = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);

/// Keep edits in each tab while switching between triangulation families.
pub struct MainApp {
    /// Tab whose controls and plot are evaluated this frame.
    active: Scene,
    /// Editable rings used by the ear-cutting view.
    polygon: PolygonScene,
    /// Unconstrained Delaunay sites, retained when another tab is active.
    points: PointScene,
    /// Editable sites and protected edges for constrained triangulation.
    constraints: ConstraintScene,
    /// Quality selector for runtime triangulation of the built-in holed polygon.
    compare: CompareScene,
    /// Plot layer visibility shared by all tabs.
    view: ViewOptions,
    /// Most recent link creation or replay message shown beside the browser Share button.
    #[cfg(target_arch = "wasm32")]
    share_status: Option<String>,
}

impl MainApp {
    /// Enlarge the default text styles and initialize editors from the browser link or presets.
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        cc.egui_ctx.style_mut(|style| {
            for font_id in style.text_styles.values_mut() {
                font_id.size += 1.0;
            }
        });
        Self::load_or_default()
    }

    /// Open a validated browser scene, displaying the reason for fallback if replay fails.
    fn load_or_default() -> Self {
        #[cfg(target_arch = "wasm32")]
        {
            match Self::load_shared() {
                Ok(Some(app)) => return app,
                Ok(None) => {}
                Err(error) => {
                    let message = format!("Could not load shared scene: {error}");
                    log::warn!("{message}");
                    return Self {
                        share_status: Some(message),
                        ..Self::default()
                    };
                }
            }
        }

        Self::default()
    }
}

impl Default for MainApp {
    /// Start on the polygon tab with fresh editors and default plot layers.
    fn default() -> Self {
        Self {
            active: Scene::Polygon,
            polygon: PolygonScene::default(),
            points: PointScene::default(),
            constraints: ConstraintScene::default(),
            compare: CompareScene::default(),
            view: ViewOptions::default(),
            #[cfg(target_arch = "wasm32")]
            share_status: None,
        }
    }
}

impl eframe::App for MainApp {
    /// Process tab and display controls, then recompute and plot the selected triangulation.
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        TopBottomPanel::top("scene_tabs").show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.selectable_value(&mut self.active, Scene::Polygon, "Earcut Polygon");
                ui.selectable_value(&mut self.active, Scene::Points, "Delaunay Points");
                ui.selectable_value(&mut self.active, Scene::Constraints, "Constrained CDT");
                ui.selectable_value(&mut self.active, Scene::Compare, "Runtime Compare");
                ui.separator();
                ui.hyperlink_to(
                    "GitHub",
                    "https://github.com/timschmidt/csgrs/tree/main/crates/hypertri",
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

        SidePanel::right("controls")
            .default_width(260.0)
            .show(ctx, |ui| {
                ScrollArea::vertical().show(ui, |ui| {
                    self.view.ui(ui);
                    ui.separator();
                    match self.active {
                        Scene::Polygon => self.polygon.controls(ui),
                        Scene::Points => self.points.controls(ui),
                        Scene::Constraints => self.constraints.controls(ui),
                        Scene::Compare => self.compare.controls(ui),
                    }
                });
            });

        CentralPanel::default().show(ctx, |ui| {
            // Keep status in screen space. A plot annotation can change the
            // bounds or leave the viewport after a user zooms.
            let height = ui.available_height() - 3.0 * ui.spacing().interact_size.y;
            let status = Plot::new("hypertri_plot")
                .height(height.max(1.0))
                .data_aspect(1.0)
                .allow_drag(false)
                .allow_zoom(true)
                .show(ui, |plot_ui| match self.active {
                    Scene::Polygon => self.polygon.draw(plot_ui, &self.view),
                    Scene::Points => self.points.draw(plot_ui, &self.view),
                    Scene::Constraints => self.constraints.draw(plot_ui, &self.view),
                    Scene::Compare => self.compare.draw(plot_ui, &self.view),
                })
                .inner;
            match status {
                Ok(summary) => ui.label(summary),
                Err(error) => ui.colored_label(ERROR, error),
            };
        });
    }
}

/// Text below the plot, with failures distinguished from successful receipts.
type SceneStatus = Result<String, String>;

/// Select which input and algorithm the plot uses. Variant names are part of the link format.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
enum Scene {
    /// Clip ears from an editable polygon with optional holes.
    Polygon,
    /// Compute the unconstrained Delaunay triangulation of editable sites.
    Points,
    /// Triangulate sites with indexed segments, including crossings.
    Constraints,
    /// Compare ear cutting with runtime algorithm selection on one fixed input.
    Compare,
}

/// Persist independent visibility switches across scene changes and link replay.
#[derive(Clone, Debug, Serialize, Deserialize)]
struct ViewOptions {
    /// Show polygon rings in the polygon and comparison views.
    show_input: bool,
    /// Show computed triangle outlines, including both comparison overlays.
    show_triangles: bool,
    /// Mark input sites or the complete projected result when available.
    show_vertices: bool,
    /// Draw both requested segments and returned protected subsegments in the CDT view.
    show_constraints: bool,
    /// Place the array index beside each displayed site.
    show_indices: bool,
}

impl Default for ViewOptions {
    /// Enable geometry layers and leave index labels off.
    fn default() -> Self {
        Self {
            show_input: true,
            show_triangles: true,
            show_vertices: true,
            show_constraints: true,
            show_indices: false,
        }
    }
}

impl ViewOptions {
    /// Bind each display switch to its own checkbox.
    fn ui(&mut self, ui: &mut egui::Ui) {
        ui.heading("Display");
        ui.checkbox(&mut self.show_input, "Input rings");
        ui.checkbox(&mut self.show_triangles, "Triangles");
        ui.checkbox(&mut self.show_vertices, "Vertices");
        ui.checkbox(&mut self.show_constraints, "Constraints");
        ui.checkbox(&mut self.show_indices, "Indices");
    }
}

/// Edit a polygon in concatenated-ring order and triangulate the current rings.
struct PolygonScene {
    /// Preset used when resetting the polygon.
    case: PolygonCase,
    /// Current vertices and hole offsets, including edits since reset.
    input: PolygonInput,
    /// Index of the ring vertex held by the primary pointer.
    drag: Option<usize>,
}

impl Default for PolygonScene {
    /// Open the rectangle with a triangular hole and no selected vertex.
    fn default() -> Self {
        let case = PolygonCase::Holed;
        Self {
            case,
            input: case.input(),
            drag: None,
        }
    }
}

impl PolygonScene {
    /// Switch or reset presets, clear the drag and show current ring counts.
    fn controls(&mut self, ui: &mut egui::Ui) {
        ui.heading("Earcut Polygon");
        let mut changed = false;
        changed |= case_radio(ui, &mut self.case, PolygonCase::Concave, "Concave");
        changed |= case_radio(ui, &mut self.case, PolygonCase::Holed, "Holed");
        changed |= case_radio(
            ui,
            &mut self.case,
            PolygonCase::Adversarial,
            "Near collinear",
        );
        if changed {
            self.input = self.case.input();
            self.drag = None;
        }
        if ui.button("Reset").clicked() {
            self.input = self.case.input();
            self.drag = None;
        }
        let facts = polygon_facts(self.input.vertices.len(), self.input.holes.len());
        ui.separator();
        ui.label(facts);
    }

    /// Apply pointer edits before running ear cutting and plotting its receipt or error.
    fn draw(&mut self, plot_ui: &mut PlotUi<'_>, view: &ViewOptions) -> SceneStatus {
        if let Some(point) =
            handle_vertex_interaction(plot_ui, &mut self.input.vertices, &mut self.drag)
        {
            self.insert_vertex(point);
        }
        let input = &self.input;
        if view.show_input {
            draw_rings(plot_ui, &input.vertices, &input.holes);
        }
        draw_sites(plot_ui, view, &input.vertices);
        let outcome = hypertri::f64::earcut(&APPROX, &input.vertices, &input.holes)
            .map_err(|error| error.to_string())?;
        if view.show_triangles {
            draw_index_triangles(plot_ui, "earcut", &input.vertices, &outcome.value, RESULT);
        }
        Ok(status_text(
            "earcut",
            outcome.certainty,
            outcome.value.len() / 3,
            input.vertices.len(),
        ))
    }

    /// Append to the exterior ring and advance every hole start to retain its vertices.
    fn insert_vertex(&mut self, point: [f64; 2]) {
        if let Some(first_hole) = self.input.holes.first().copied() {
            self.input.vertices.insert(first_hole, point);
            for hole in &mut self.input.holes {
                *hole += 1;
            }
        } else {
            self.input.vertices.push(point);
        }
    }
}

/// Edit unconstrained sites and display the Delaunay result over their original indices.
struct PointScene {
    /// Site generator selected for reset.
    case: PointCase,
    /// Current finite binary64 sites in insertion order.
    points: Vec<[f64; 2]>,
    /// Index of the site held by the primary pointer.
    drag: Option<usize>,
}

impl Default for PointScene {
    /// Populate the irregular point-cloud preset.
    fn default() -> Self {
        let case = PointCase::Cloud;
        Self {
            case,
            points: case.points(),
            drag: None,
        }
    }
}

impl PointScene {
    /// Replace edited sites on a preset change or reset and release the current drag.
    fn controls(&mut self, ui: &mut egui::Ui) {
        ui.heading("Delaunay Points");
        let mut changed = false;
        changed |= case_radio(ui, &mut self.case, PointCase::Cloud, "Point cloud");
        changed |= case_radio(ui, &mut self.case, PointCase::Grid, "Perturbed grid");
        changed |= case_radio(
            ui,
            &mut self.case,
            PointCase::Degenerate,
            "Nearly cocircular",
        );
        if changed {
            self.points = self.case.points();
            self.drag = None;
        }
        if ui.button("Reset").clicked() {
            self.points = self.case.points();
            self.drag = None;
        }
    }

    /// Move or insert a site, then show Delaunay triangles and certainty or a kernel error.
    fn draw(&mut self, plot_ui: &mut PlotUi<'_>, view: &ViewOptions) -> SceneStatus {
        if let Some(point) = handle_vertex_interaction(plot_ui, &mut self.points, &mut self.drag) {
            self.points.push(point);
        }
        draw_sites(plot_ui, view, &self.points);
        let outcome =
            hypertri::f64::delaunay(&APPROX, &self.points).map_err(|error| error.to_string())?;
        let triangles = outcome.value.triangles();
        if view.show_triangles {
            draw_triangles(plot_ui, "delaunay", &self.points, triangles, RESULT);
        }
        Ok(status_text(
            "delaunay",
            outcome.certainty,
            triangles.len(),
            self.points.len(),
        ))
    }
}

/// Edit sites while retaining the segment endpoints as indices into the input.
struct ConstraintScene {
    /// Preset from which reset rebuilds sites and constraints.
    case: ConstraintCase,
    /// Current sites and requested protected segments.
    input: ConstraintInput,
    /// Input site held by the pointer. Constructed intersections are display-only.
    drag: Option<usize>,
}

impl Default for ConstraintScene {
    /// Start with nested outer and inner segment loops.
    fn default() -> Self {
        let case = ConstraintCase::BoxWithHole;
        Self {
            case,
            input: case.input(),
            drag: None,
        }
    }
}

impl ConstraintScene {
    /// Load a segment configuration and clear any drag when replacing the input.
    fn controls(&mut self, ui: &mut egui::Ui) {
        ui.heading("Constrained CDT");
        let mut changed = false;
        changed |= case_radio(
            ui,
            &mut self.case,
            ConstraintCase::BoxWithHole,
            "Box with hole",
        );
        changed |= case_radio(
            ui,
            &mut self.case,
            ConstraintCase::Crossing,
            "Crossing constraints",
        );
        changed |= case_radio(ui, &mut self.case, ConstraintCase::OpenPslg, "Open PSLG");
        if changed {
            self.input = self.case.input();
            self.drag = None;
        }
        if ui.button("Reset").clicked() {
            self.input = self.case.input();
            self.drag = None;
        }
    }

    /// Triangulate edited sites and project the result, including new intersections, for display.
    fn draw(&mut self, plot_ui: &mut PlotUi<'_>, view: &ViewOptions) -> SceneStatus {
        if let Some(point) =
            handle_vertex_interaction(plot_ui, &mut self.input.points, &mut self.drag)
        {
            self.input.points.push(point);
        }
        let input = &self.input;
        if view.show_constraints {
            draw_constraints(
                plot_ui,
                "constraints",
                &input.points,
                &input.constraints,
                PRIMARY,
            );
        }
        let outcome =
            match hypertri::f64::constrained_delaunay(&APPROX, &input.points, &input.constraints) {
                Ok(outcome) => outcome,
                Err(error) => {
                    draw_sites(plot_ui, view, &input.points);
                    return Err(error.to_string());
                }
            };
        let triangulation = outcome.value;
        let summary = status_text(
            "cdt",
            outcome.certainty,
            triangulation.triangles().len(),
            triangulation.points().len(),
        );
        let Some(points) = approx_points(triangulation.points()) else {
            draw_sites(plot_ui, view, &input.points);
            return Err(format!(
                "{summary}\nCannot display a CDT vertex as finite coordinates"
            ));
        };
        if view.show_triangles {
            draw_triangles(
                plot_ui,
                "constrained",
                &points,
                triangulation.triangles(),
                RESULT,
            );
        }
        if view.show_constraints {
            draw_constraints(
                plot_ui,
                "protected subsegments",
                &points,
                triangulation.constraint_edges(),
                WARNING,
            );
        }
        draw_sites(plot_ui, view, &points);
        Ok(summary)
    }
}

/// Run two polygon triangulations on the same fixed holed input.
struct CompareScene {
    /// Quality request passed to automatic backend selection.
    quality: QualityPolicy,
}

impl Default for CompareScene {
    /// Ask the runtime selector to preserve the boundary.
    fn default() -> Self {
        Self {
            quality: QualityPolicy::PreserveBoundary,
        }
    }
}

impl CompareScene {
    /// Select the quality request for the runtime overlay.
    fn controls(&mut self, ui: &mut egui::Ui) {
        ui.heading("Runtime Compare");
        ui.radio_value(
            &mut self.quality,
            QualityPolicy::PreserveBoundary,
            "Preserve boundary",
        );
        ui.radio_value(
            &mut self.quality,
            QualityPolicy::PreferDelaunay,
            "Prefer Delaunay",
        );
        ui.separator();
        ui.label("Shows earcut and runtime selected triangulations over the same holed polygon.");
    }

    /// Plot ear cutting and automatic selection with separate counts and certainty receipts.
    fn draw(&self, plot_ui: &mut PlotUi<'_>, view: &ViewOptions) -> SceneStatus {
        let input = PolygonCase::Holed.input();
        if view.show_input {
            draw_rings(plot_ui, &input.vertices, &input.holes);
        }
        draw_sites(plot_ui, view, &input.vertices);
        let baseline = match hypertri::f64::earcut(&APPROX, &input.vertices, &input.holes) {
            Ok(outcome) => {
                if view.show_triangles {
                    draw_index_triangles(
                        plot_ui,
                        "earcut baseline",
                        &input.vertices,
                        &outcome.value,
                        SECONDARY,
                    );
                }
                Ok(status_text(
                    "earcut",
                    outcome.certainty,
                    outcome.value.len() / 3,
                    input.vertices.len(),
                ))
            }
            Err(error) => Err(format!("earcut failed: {error}")),
        };

        let exact = lift_points(&input.vertices);
        let polygon = hypertri::PolygonInput::new(exact, input.holes.clone());
        let options = hypertri::TriangulationOptions {
            algorithm: hypertri::PolygonTriangulationAlgorithm::Auto,
            quality: self.quality,
        };
        let runtime = hypertri::triangulate_polygon_with_report(&APPROX, &polygon, options)
            .map(|outcome| {
                let (indices, report) = outcome.value;
                if view.show_triangles {
                    draw_index_triangles(plot_ui, "runtime", &input.vertices, &indices, RESULT);
                }
                let summary = status_text(
                    "runtime",
                    outcome.certainty,
                    indices.len() / 3,
                    input.vertices.len(),
                );
                format!("{summary} via {:?}", report.algorithm)
            })
            .map_err(|error| format!("runtime failed: {error}"));
        match (baseline, runtime) {
            (Ok(first), Ok(second)) => Ok(format!("{first}\n{second}")),
            (Ok(first) | Err(first), Ok(second) | Err(second)) => Err(format!("{first}\n{second}")),
        }
    }
}

/// Choose the original ring data for a new or reset polygon editor.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
enum PolygonCase {
    /// Single indented exterior boundary.
    Concave,
    /// Rectangle containing a triangular hole.
    Holed,
    /// Single boundary with nearly collinear lower vertices.
    Adversarial,
}

impl PolygonCase {
    /// Allocate independent editable copies of the preset's ordered ring vertices and hole offsets.
    fn input(self) -> PolygonInput {
        match self {
            Self::Concave => PolygonInput {
                vertices: vec![
                    [-5.0, -3.0],
                    [2.0, -3.5],
                    [5.0, -1.0],
                    [1.5, 0.2],
                    [4.5, 3.5],
                    [-1.0, 2.4],
                    [-4.0, 4.0],
                    [-2.5, 0.4],
                ],
                holes: vec![],
            },
            Self::Holed => PolygonInput {
                vertices: vec![
                    [-6.0, -4.0],
                    [6.0, -4.0],
                    [6.0, 4.0],
                    [-6.0, 4.0],
                    [-2.0, -1.5],
                    [-0.2, 1.8],
                    [2.2, -1.1],
                ],
                holes: vec![4],
            },
            Self::Adversarial => PolygonInput {
                vertices: vec![
                    [-6.0, -2.0],
                    [-2.0, -2.0000000001],
                    [1.0, -2.0],
                    [6.0, -2.0],
                    [5.0, 2.5],
                    [0.5, 3.0],
                    [-3.0, 2.7],
                    [-5.0, 0.1],
                ],
                holes: vec![],
            },
        }
    }
}

/// Choose the site distribution used to initialize the point editor.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
enum PointCase {
    /// Ten fixed irregularly spaced sites.
    Cloud,
    /// Five-by-five lattice with deterministic coordinate perturbations.
    Grid,
    /// Twelve trigonometric samples near a circle and two interior sites.
    Degenerate,
}

impl PointCase {
    /// Generate finite binary64 sites in a stable index order for the selected preset.
    fn points(self) -> Vec<[f64; 2]> {
        match self {
            Self::Cloud => vec![
                [-5.4, -2.1],
                [-3.1, 1.2],
                [-2.2, -3.4],
                [-0.4, 3.3],
                [1.5, -2.7],
                [3.1, 2.8],
                [4.5, -0.4],
                [0.2, 0.0],
                [-4.8, 3.4],
                [5.2, 3.8],
            ],
            Self::Grid => (-2_i32..=2)
                .flat_map(|x| {
                    (-2_i32..=2).map(move |y| {
                        let nudge = f64::from((x * 7 + y * 11).rem_euclid(5)) * 0.07;
                        [f64::from(x) * 2.0 + nudge, f64::from(y) * 1.6 - nudge]
                    })
                })
                .collect(),
            Self::Degenerate => (0..12)
                .map(|i| {
                    let angle = f64::from(i) * std::f64::consts::TAU / 12.0;
                    [angle.cos() * 4.0, angle.sin() * 4.0]
                })
                .chain([[0.0, 0.0], [1.0, 0.0]])
                .collect(),
        }
    }
}

/// Choose the segment graph to load in the constrained editor.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
enum ConstraintCase {
    /// Closed rectangular and triangular constraint loops.
    BoxWithHole,
    /// Three indexed segments meeting in their interiors.
    Crossing,
    /// Open branched planar straight-line graph.
    OpenPslg,
}

impl ConstraintCase {
    /// Build the selected graph with endpoint indices into its own site array.
    fn input(self) -> ConstraintInput {
        match self {
            Self::BoxWithHole => ConstraintInput {
                points: vec![
                    [-6.0, -4.0],
                    [6.0, -4.0],
                    [6.0, 4.0],
                    [-6.0, 4.0],
                    [-1.7, -1.4],
                    [1.8, -1.1],
                    [0.2, 1.9],
                ],
                constraints: ring_constraints(0, 4)
                    .into_iter()
                    .chain(ring_constraints(4, 3))
                    .collect(),
            },
            Self::Crossing => ConstraintInput {
                points: vec![
                    [-5.0, -3.0],
                    [5.0, 3.0],
                    [-5.0, 3.0],
                    [5.0, -3.0],
                    [0.0, 4.0],
                    [0.0, -4.0],
                ],
                constraints: vec![
                    Constraint::new(0, 1),
                    Constraint::new(2, 3),
                    Constraint::new(4, 5),
                ],
            },
            Self::OpenPslg => ConstraintInput {
                points: vec![
                    [-5.0, -3.0],
                    [-2.0, 1.0],
                    [0.5, -2.0],
                    [2.0, 2.2],
                    [5.0, -1.0],
                    [-1.0, 4.0],
                    [3.8, 4.0],
                ],
                constraints: vec![
                    Constraint::new(0, 1),
                    Constraint::new(1, 2),
                    Constraint::new(2, 3),
                    Constraint::new(3, 4),
                    Constraint::new(1, 5),
                    Constraint::new(3, 6),
                ],
            },
        }
    }
}

/// Concatenated binary64 rings in the layout consumed by Hypertri ear cutting.
#[derive(Clone, Debug, Serialize, Deserialize)]
struct PolygonInput {
    /// Exterior vertices first, followed by the vertices of each hole.
    vertices: Vec<[f64; 2]>,
    /// Increasing indices of each hole's first vertex.
    holes: Vec<usize>,
}

/// Sites and indexed segments submitted to constrained Delaunay triangulation.
struct ConstraintInput {
    /// Input positions before any intersection sites are constructed.
    points: Vec<[f64; 2]>,
    /// Requested segments referencing the input site array.
    constraints: Vec<Constraint>,
}

/// Connect consecutive indices from start and close the last edge to the first. Zero length yields no edges.
fn ring_constraints(start: usize, len: usize) -> Vec<Constraint> {
    (0..len)
        .map(|i| Constraint::new(start + i, start + ((i + 1) % len)))
        .collect()
}

/// Return whether this preset button changed the selection so the caller can rebuild the editor.
fn case_radio<T: Copy + PartialEq>(ui: &mut egui::Ui, value: &mut T, case: T, label: &str) -> bool {
    ui.radio_value(value, case, label).changed()
}

/// Lift the fixed comparison preset to exact binary rationals. A nonfinite fixture coordinate panics.
fn lift_points(points: &[[f64; 2]]) -> Vec<hypertri::ExactPoint> {
    points
        .iter()
        .map(|point| {
            hypertri::Point2::new(
                hypertri::Real::try_from(point[0]).unwrap(),
                hypertri::Real::try_from(point[1]).unwrap(),
            )
        })
        .collect()
}

/// Project the complete CDT vertex array for plotting. One unrepresentable coordinate rejects the projection.
fn approx_points(points: &[hypertri::ExactPoint]) -> Option<Vec<[f64; 2]>> {
    points
        .iter()
        .map(hypertri::ExactPoint::to_f64_array_lossy)
        .collect()
}

/// Close each validated ring for display and distinguish the exterior from holes by color.
fn draw_rings(plot_ui: &mut PlotUi<'_>, points: &[[f64; 2]], holes: &[usize]) {
    let mut starts = vec![0];
    starts.extend_from_slice(holes);
    for (ring_index, start) in starts.iter().copied().enumerate() {
        let end = starts.get(ring_index + 1).copied().unwrap_or(points.len());
        let mut ring = points[start..end].to_vec();
        if let Some(first) = ring.first().copied() {
            ring.push(first);
        }
        let color = if ring_index == 0 { PRIMARY } else { SECONDARY };
        plot_ui.line(Line::new(format!("ring {ring_index}"), PlotPoints::from(ring)).color(color));
    }
}

/// Render each complete triple from the kernel's flat polygon index buffer.
fn draw_index_triangles(
    plot_ui: &mut PlotUi<'_>,
    name: &str,
    points: &[[f64; 2]],
    indices: &[usize],
    color: Color32,
) {
    for (index, tri) in indices.as_chunks::<3>().0.iter().enumerate() {
        let triangle = [tri[0], tri[1], tri[2]];
        draw_triangle(plot_ui, format!("{name} {index}"), points, triangle, color);
    }
}

/// Render indexed triangle records against their associated site array.
fn draw_triangles(
    plot_ui: &mut PlotUi<'_>,
    name: &str,
    points: &[[f64; 2]],
    triangles: &[Triangle],
    color: Color32,
) {
    for (index, &triangle) in triangles.iter().enumerate() {
        draw_triangle(plot_ui, format!("{name} {index}"), points, triangle, color);
    }
}

/// Trace a closed outline in index order, skipping a triangle with an unavailable vertex.
fn draw_triangle(
    plot_ui: &mut PlotUi<'_>,
    name: String,
    points: &[[f64; 2]],
    triangle: Triangle,
    color: Color32,
) {
    if triangle.iter().any(|&index| index >= points.len()) {
        return;
    }
    let mut series = triangle
        .iter()
        .map(|&index| points[index])
        .collect::<Vec<_>>();
    series.push(points[triangle[0]]);
    plot_ui.line(
        Line::new(name, PlotPoints::from(series))
            .color(color)
            .stroke(Stroke::new(1.5_f32, color)),
    );
}

/// Trace each segment whose two endpoint indices exist in the projected array.
fn draw_constraints(
    plot_ui: &mut PlotUi<'_>,
    name: &str,
    points: &[[f64; 2]],
    constraints: &[Constraint],
    color: Color32,
) {
    for (index, constraint) in constraints.iter().enumerate() {
        if constraint.from >= points.len() || constraint.to >= points.len() {
            continue;
        }
        plot_ui.line(
            Line::new(
                format!("{name} {index}"),
                PlotPoints::from(vec![points[constraint.from], points[constraint.to]]),
            )
            .color(color)
            .stroke(Stroke::new(3.0_f32, color)),
        );
    }
}

/// Draw site markers at binary64 plot coordinates.
fn draw_points(plot_ui: &mut PlotUi<'_>, name: &str, points: &[[f64; 2]], color: Color32) {
    plot_ui.points(
        Points::new(name, PlotPoints::from(points.to_vec()))
            .radius(4.5_f32)
            .color(color),
    );
}

/// Label sites with their zero-based array indices, offset in plot coordinates.
fn draw_labels(plot_ui: &mut PlotUi<'_>, points: &[[f64; 2]]) {
    for (index, point) in points.iter().enumerate() {
        plot_ui.text(
            Text::new(
                format!("label {index}"),
                PlotPoint::new(point[0] + 0.12, point[1] + 0.12),
                RichText::new(index.to_string()).color(LABEL),
            )
            .anchor(egui::Align2::LEFT_BOTTOM),
        );
    }
}

/// Describe the operation's actual certainty and output counts for the plot.
fn status_text(
    label: &str,
    certainty: TriangulationCertainty,
    triangles: usize,
    vertices: usize,
) -> String {
    let receipt = match certainty {
        TriangulationCertainty::Certified => "certified",
        TriangulationCertainty::Approximate512Consumed => "APPROXIMATE_512 consumed",
    };
    format!("{label} ({receipt}): {triangles} triangles, {vertices} vertices")
}

/// Show editable sites even when a failed operation has no output mesh.
fn draw_sites(plot_ui: &mut PlotUi<'_>, view: &ViewOptions, points: &[[f64; 2]]) {
    if view.show_vertices {
        draw_points(plot_ui, "vertices", points, VERTEX);
    }
    if view.show_indices {
        draw_labels(plot_ui, points);
    }
}

/// Update a held vertex or return a finite insertion position on a primary press away from sites.
fn handle_vertex_interaction(
    plot_ui: &mut PlotUi<'_>,
    points: &mut [[f64; 2]],
    drag: &mut Option<usize>,
) -> Option<[f64; 2]> {
    if !plot_ui.ctx().input(|input| input.pointer.primary_down()) {
        *drag = None;
    }
    let response = plot_ui.response();
    let pointer_plot = plot_ui.pointer_coordinate()?;
    let pointer = [pointer_plot.x, pointer_plot.y];
    if !pointer.iter().all(|value| value.is_finite()) {
        return None;
    }
    let pointer_screen = response.hover_pos()?;
    let primary_pressed = plot_ui.ctx().input(|input| input.pointer.primary_pressed());
    let primary_down = plot_ui.ctx().input(|input| input.pointer.primary_down());
    if primary_pressed && response.hovered() {
        *drag = nearest_vertex(plot_ui, points, pointer_screen, 12.0);
        if drag.is_none() {
            return Some(pointer);
        }
    }

    if primary_down
        && let Some(index) = *drag
        && let Some(point) = points.get_mut(index)
    {
        *point = pointer;
    }

    None
}

/// Choose the closest projected site within the inclusive screen-space picking radius.
fn nearest_vertex(
    plot_ui: &PlotUi<'_>,
    points: &[[f64; 2]],
    pointer_screen: egui::Pos2,
    max_distance: f32,
) -> Option<usize> {
    points
        .iter()
        .enumerate()
        .filter_map(|(index, point)| {
            let screen = plot_ui.screen_from_plot(PlotPoint::new(point[0], point[1]));
            let distance = screen.distance(pointer_screen);
            (distance <= max_distance).then_some((index, distance))
        })
        .min_by(|(_, left), (_, right)| left.total_cmp(right))
        .map(|(index, _)| index)
}

/// Count the exterior along with the supplied holes for the polygon control panel.
fn polygon_facts(vertices: usize, holes: usize) -> String {
    let rings = holes + 1;
    format!("{vertices} vertices, {rings} rings, {holes} holes")
}

/// Exterior ring and requested segment color.
const PRIMARY: Color32 = Color32::from_rgb(74, 163, 255);
/// Hole ring and ear-cutting comparison outline color.
const SECONDARY: Color32 = Color32::from_rgb(232, 98, 132);
/// Computed triangle outline color.
const RESULT: Color32 = Color32::from_rgb(93, 202, 128);
/// Color distinguishing recovered protected subsegments from requested edges.
const WARNING: Color32 = Color32::from_rgb(238, 191, 73);
/// Highlight a rejected operation or a failed coordinate projection below the plot.
const ERROR: Color32 = Color32::from_rgb(255, 93, 93);
/// Site marker color.
const VERTEX: Color32 = Color32::from_rgb(247, 230, 121);
/// Color of site indices drawn on the plot.
const LABEL: Color32 = Color32::from_rgb(214, 221, 232);

/// Regression tests for plot projection, interaction and operation reporting.
#[cfg(test)]
mod tests {
    use super::*;

    /// Collect visible annotations and outline colors, including shapes grouped by the plot.
    fn inspect_shape(shape: &egui::Shape, text: &mut Vec<String>, colors: &mut Vec<Color32>) {
        match shape {
            egui::Shape::Vec(children) => {
                for child in children {
                    inspect_shape(child, text, colors);
                }
            }
            egui::Shape::Text(label) => text.push(label.galley.text().to_owned()),
            egui::Shape::Path(path) => {
                if let egui::epaint::ColorMode::Solid(color) = path.stroke.color {
                    colors.push(color);
                }
            }
            _ => {}
        }
    }

    /// Render two frames so the plot has computed its bounds before inspecting text and layers.
    fn visible_plot(app: &mut MainApp) -> (Vec<String>, Vec<Color32>) {
        let ctx = egui::Context::default();
        let mut frame = || {
            ctx.run(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(1120.0, 760.0),
                    )),
                    ..Default::default()
                },
                |ctx| eframe::App::update(app, ctx, &mut eframe::Frame::_new_kittest()),
            )
        };
        let _ = frame();
        let mut text = Vec::new();
        let mut colors = Vec::new();
        for clipped in frame().shapes {
            inspect_shape(&clipped.shape, &mut text, &mut colors);
        }
        (text, colors)
    }

    /// A comparison always reports both receipts and applies the triangle switch to both paths.
    #[test]
    fn compare_reports_both_receipts_and_honors_triangle_visibility() {
        let mut app = MainApp {
            active: Scene::Compare,
            ..MainApp::default()
        };
        app.view.show_input = false;
        for enabled in [true, false] {
            app.view.show_triangles = enabled;
            let (text, colors) = visible_plot(&mut app);
            for algorithm in ["earcut", "runtime"] {
                assert!(
                    text.iter()
                        .any(|line| line.contains(&format!("{algorithm} (certified)"))),
                    "{text:?}"
                );
            }
            for color in [SECONDARY, RESULT] {
                assert_eq!(colors.contains(&color), enabled);
            }
        }
        let qualified = status_text(
            "runtime",
            TriangulationCertainty::Approximate512Consumed,
            1,
            3,
        );
        assert!(qualified.contains("APPROXIMATE_512 consumed"));
    }

    /// Each editable preset must expose the receipt returned by its own triangulation.
    #[test]
    fn editable_views_show_their_operation_receipts() {
        for (active, label) in [
            (Scene::Polygon, "earcut"),
            (Scene::Points, "delaunay"),
            (Scene::Constraints, "cdt"),
        ] {
            let mut app = MainApp {
                active,
                ..MainApp::default()
            };
            let (text, _) = visible_plot(&mut app);
            assert!(
                text.iter()
                    .any(|line| line.contains(&format!("{label} (certified)"))),
                "{text:?}"
            );
        }
    }

    /// A frame without a pressed pointer releases a drag even when there is no plot coordinate.
    #[test]
    fn absent_pointer_releases_drag_without_moving_a_vertex() {
        let mut app = MainApp::default();
        app.polygon.drag = Some(0);
        let original = app.polygon.input.vertices.clone();
        visible_plot(&mut app);
        assert!(app.polygon.drag.is_none());
        assert_eq!(app.polygon.input.vertices, original);
    }

    /// An unavailable display coordinate must never be shown at the origin.
    #[test]
    fn projected_overflow_never_substitutes_zero() {
        let huge = hypertri::Real::try_from(f64::MAX).unwrap() * hypertri::Real::from(2);
        let points = [hypertri::ExactPoint::new(huge, hypertri::Real::zero())];
        assert!(approx_points(&points).is_none());
    }
    /// A failed edit must leave its input handles and diagnostic visible for repair.
    #[test]
    fn invalid_sites_remain_editable() {
        for active in [Scene::Points, Scene::Constraints] {
            let mut app = MainApp {
                active,
                ..MainApp::default()
            };
            app.view.show_indices = true;
            let duplicate = vec![[0., 0.], [1., 0.], [0., 1.], [0., 0.]];
            app.points.points = duplicate.clone();
            app.constraints.input = ConstraintInput {
                points: duplicate,
                constraints: vec![Constraint::new(0, 1)],
            };
            let (text, colors) = visible_plot(&mut app);
            assert!(
                text.iter().any(|line| line.contains("duplicate points")),
                "{text:?}"
            );
            assert!(!colors.contains(&RESULT));
            assert!(text.iter().any(|line| line == "3"), "{text:?}");
            if active == Scene::Constraints {
                assert!(colors.contains(&PRIMARY));
                assert!(!colors.contains(&WARNING));
            }
        }
    }

    /// Show the backend actually selected on the holed preset with both quality settings.
    #[test]
    fn runtime_names_the_selected_algorithm() {
        let mut app = MainApp {
            active: Scene::Compare,
            ..MainApp::default()
        };
        for (quality, backend) in [
            (QualityPolicy::PreserveBoundary, "Earcut"),
            (QualityPolicy::PreferDelaunay, "ConstrainedDelaunay"),
        ] {
            app.compare.quality = quality;
            let (text, _) = visible_plot(&mut app);
            assert!(
                text.iter()
                    .any(|line| line.contains("runtime (certified)") && line.contains(backend)),
                "{text:?}"
            );
        }
    }
}
