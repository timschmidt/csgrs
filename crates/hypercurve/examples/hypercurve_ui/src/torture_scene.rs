//! Generate sparse polygon layers and evaluate corresponding region pairs in frame-sized batches.

use std::f64::consts::TAU;

use egui::{CentralPanel, ScrollArea, SidePanel, Slider};
use egui_plot::{Plot, PlotBounds};
use hypercurve::{BooleanOp, Curve2, CurvePath2, CurveRegion2, LineSeg2, Point2, Real};
use serde::{Deserialize, Serialize};

use crate::geometry::{BooleanMode, CurvePrimitive, Polyline, Shape, Vertex};
use crate::plotting::draw_shape;
use crate::theme::Theme;

/// Generate two thousand input pairs on first opening with the default workload.
const DEFAULT_REGIONS_PER_LAYER: usize = 2_000;
/// Number of straight boundary edges in each default generated polygon.
const DEFAULT_CURVES_PER_REGION: usize = 6;
/// Smallest region count accepted by shared state and the input slider.
const MIN_REGIONS_PER_LAYER: usize = 16;
/// Upper limit on regions in either layer before applying the edge budget.
const MAX_REGIONS_PER_LAYER: usize = 20_000;
/// Minimum number of radial vertices in a generated polygon.
const MIN_CURVES_PER_REGION: usize = 3;
/// Maximum number of authored straight edges per polygon.
const MAX_CURVES_PER_REGION: usize = 16;
/// Joint cap on input edges per layer used to bound the region-count slider.
const MAX_CURVES_PER_LAYER: usize = 160_000;
/// Maximum operand pairs attempted per UI update. One pair may perform many predicate calls.
const BOOLEAN_BATCH_SIZE: usize = 8;
/// Distance in plot units between neighboring placement grid centers.
const GRID_SPACING: f64 = 3.0;

/// Shareable workload request. The generator rebuilds geometry from these controls and the seed.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub struct TortureSceneState {
    /// Requested region count for each of the two layers, clamped on restoration.
    pub regions_per_layer: usize,
    /// Requested number of edges in each generated polygon, clamped before bounding the pair
    /// count.
    pub curves_per_region: usize,
    /// Optional pairwise set operation. An absent selection displays the two input layers.
    pub operation: Option<BooleanMode>,
    /// Seed used to initialize the pseudo-random placement and outline generator.
    pub seed: u64,
    /// Select the sampled output loops when displaying Boolean results.
    #[serde(default)]
    pub segmented: bool,
}

impl Default for TortureSceneState {
    /// Select the initial seed, two thousand six-edge polygons per layer and the input display.
    fn default() -> Self {
        Self {
            regions_per_layer: DEFAULT_REGIONS_PER_LAYER,
            curves_per_region: DEFAULT_CURVES_PER_REGION,
            operation: None,
            seed: 0x6a09_e667_f3bc_c909,
            segmented: false,
        }
    }
}

/// Two exact regularized polygons from corresponding sparse layers at a single grid position.
struct TorturePair {
    /// Layer A region, the first operand of the pair.
    first: CurveRegion2,
    /// Layer B region, subtracted from A in difference mode.
    second: CurveRegion2,
}

/// Interactive pairwise Boolean workload with exact operands and accumulated display projections.
pub struct TortureScene {
    /// Pending generation count, which can differ from the currently displayed pair count.
    requested_regions_per_layer: usize,
    /// Edge count selected for the next generation.
    requested_curves_per_region: usize,
    /// Optional pairwise set operation. An absent selection displays the two input layers.
    operation: Option<BooleanMode>,
    /// Seed used to initialize the pseudo-random placement and outline generator.
    seed: u64,
    /// Corresponding input regions in row-major generation order.
    pairs: Vec<TorturePair>,
    /// Layer A source outlines for plotting.
    first_display: Shape,
    /// Layer B source outlines for plotting.
    second_display: Shape,
    /// Completed exact pair results with both accompanying displays available, including empty
    /// regions.
    result_regions: Vec<CurveRegion2>,
    /// Native boundary loops from successfully projected pairs accumulated so far.
    result_display: Shape,
    /// Chord projections of the same successful pairs, grouped by boundary role.
    segmented_result_display: Shape,
    /// Select the sampled output loops when displaying Boolean results.
    segmented: bool,
    /// Edge count of the last successfully generated corpus, used for the displayed input total.
    generated_curves_per_region: usize,
    /// Operation associated with the result buffers and batch cursor.
    evaluated_operation: Option<BooleanMode>,
    /// Number of pairs attempted for the current operation, including blocked pairs.
    evaluated_pairs: usize,
    /// Count of attempts that failed evaluation or could not supply both displays.
    blocked_pairs: usize,
    /// Source layer bounds padded by one unit for the fit-to-view action.
    fit_bounds: PlotBounds,
    /// Apply the stored bounds to the next plot frame when they are valid.
    fit_pending: bool,
    /// Generation error or first reported pair failure, cleared when a Boolean run restarts.
    last_error: Option<String>,
}

impl Default for TortureScene {
    /// Initialize the default controls with empty buffers for lazy generation.
    fn default() -> Self {
        Self::from_state(TortureSceneState::default())
    }
}

impl TortureScene {
    /// Clamp requested counts to the per-region and per-layer limits. Defer polygon generation
    /// until the scene is opened.
    pub fn from_state(mut state: TortureSceneState) -> Self {
        state.curves_per_region = state
            .curves_per_region
            .clamp(MIN_CURVES_PER_REGION, MAX_CURVES_PER_REGION);
        state.regions_per_layer = state.regions_per_layer.clamp(
            MIN_REGIONS_PER_LAYER,
            max_regions_for_curves(state.curves_per_region),
        );
        Self {
            requested_regions_per_layer: state.regions_per_layer,
            requested_curves_per_region: state.curves_per_region,
            operation: state.operation,
            seed: state.seed,
            pairs: Vec::new(),
            first_display: Shape::default(),
            second_display: Shape::default(),
            result_regions: Vec::new(),
            result_display: Shape::default(),
            segmented_result_display: Shape::default(),
            segmented: state.segmented,
            generated_curves_per_region: 0,
            evaluated_operation: None,
            evaluated_pairs: 0,
            blocked_pairs: 0,
            fit_bounds: PlotBounds::NOTHING,
            fit_pending: true,
            last_error: None,
        }
    }

    /// Export the current controls and seed. Pending slider values can differ from the last
    /// regenerated corpus.
    #[cfg(any(target_arch = "wasm32", test))]
    pub const fn state(&self) -> TortureSceneState {
        TortureSceneState {
            regions_per_layer: self.requested_regions_per_layer,
            curves_per_region: self.requested_curves_per_region,
            operation: self.operation,
            seed: self.seed,
            segmented: self.segmented,
        }
    }

    /// Display the generation controls and inputs or progressive Boolean results. Advance one
    /// batch before painting the plot.
    pub fn ui(&mut self, ctx: &egui::Context, theme: &Theme) {
        self.ensure_generated();
        SidePanel::right("torture_controls")
            .default_width(275.0)
            .show(ctx, |ui| {
                ScrollArea::vertical().show(ui, |ui| {
                    ui.heading("CurveRegion2 Torture");
                    let curve_response = ui.add(
                        Slider::new(
                            &mut self.requested_curves_per_region,
                            MIN_CURVES_PER_REGION..=MAX_CURVES_PER_REGION,
                        )
                        .integer()
                        .text("Curves / region"),
                    );
                    if curve_response.changed() {
                        self.requested_regions_per_layer = self
                            .requested_regions_per_layer
                            .min(max_regions_for_curves(self.requested_curves_per_region));
                    }
                    ui.add(
                        Slider::new(
                            &mut self.requested_regions_per_layer,
                            MIN_REGIONS_PER_LAYER
                                ..=max_regions_for_curves(self.requested_curves_per_region),
                        )
                        .integer()
                        .logarithmic(true)
                        .text("Regions / layer"),
                    );
                    if ui.button("Re-generate").clicked() {
                        self.seed = self.seed.wrapping_add(0x9e37_79b9_7f4a_7c15);
                        self.regenerate();
                    }
                    if ui.button("Zoom to fit").clicked() {
                        self.fit_pending = true;
                    }
                    ui.separator();
                    operation_combo(ui, &mut self.operation);
                    ui.checkbox(&mut self.segmented, "Segmented projection")
                        .on_hover_text(
                            "Sample buffered Boolean boundaries into line segments for comparison.",
                        );
                    if self.operation.is_some() {
                        ui.small(if self.segmented {
                            "Displaying sampled line projections."
                        } else {
                            "Displaying buffered native curve results."
                        });
                    }
                    ui.small("Pairwise operation: layer A[i] op layer B[i].");
                    ui.small(
                        "Centroid-grid placement keeps neighbors sparse while paired regions overlap moderately.",
                    );
                    ui.separator();
                    ui.label(format!(
                        "{} CurveRegion2s · {} authored curves",
                        self.pairs.len() * 2,
                        self.pairs.len() * 2 * self.generated_curves_per_region
                    ));
                    if self.operation.is_some() {
                        ui.label(format!(
                            "Evaluated {} / {} pairs · {} blocked",
                            self.evaluated_pairs,
                            self.pairs.len(),
                            self.blocked_pairs
                        ));
                        ui.label(format!(
                            "Buffered {} exact results · {} displayed loops",
                            self.result_regions.len(),
                            self.result_display.materials.len() + self.result_display.holes.len()
                        ));
                    }
                    if let Some(error) = &self.last_error {
                        ui.separator();
                        ui.colored_label(theme.error, error);
                    }
                });
            });

        self.advance_boolean(ctx);
        CentralPanel::default().show(ctx, |ui| {
            Plot::new("curve_region_torture_plot")
                .data_aspect(1.0)
                .show(ui, |plot_ui| {
                    if self.fit_pending && self.fit_bounds.is_valid() {
                        plot_ui.set_plot_bounds(self.fit_bounds);
                        self.fit_pending = false;
                    }
                    if self.operation.is_some() {
                        let result = if self.segmented {
                            &self.segmented_result_display
                        } else {
                            &self.result_display
                        };
                        draw_shape(
                            plot_ui,
                            "torture boolean results",
                            result,
                            theme.result,
                            Some(theme.result.gamma_multiply(0.28)),
                            None,
                        );
                    } else {
                        draw_shape(
                            plot_ui,
                            "torture layer A",
                            &self.first_display,
                            theme.primary,
                            Some(theme.primary.gamma_multiply(0.10)),
                            None,
                        );
                        draw_shape(
                            plot_ui,
                            "torture layer B",
                            &self.second_display,
                            theme.secondary,
                            Some(theme.secondary.gamma_multiply(0.10)),
                            None,
                        );
                    }
                });
        });
    }

    /// Generate the requested corpus when there are no input pairs yet.
    fn ensure_generated(&mut self) {
        if self.pairs.is_empty() {
            self.regenerate();
        }
    }

    /// Construct a fresh corpus before replacing the displayed layers, fit bounds and Boolean run.
    /// Preserve the previous corpus on error.
    fn regenerate(&mut self) {
        match generate_pairs(
            self.requested_regions_per_layer,
            self.requested_curves_per_region,
            self.seed,
        ) {
            Ok(generated) => {
                self.pairs = generated.pairs;
                self.first_display = Shape::from_materials(generated.first_display);
                self.second_display = Shape::from_materials(generated.second_display);
                self.generated_curves_per_region = self.requested_curves_per_region;
                self.fit_bounds = generated.fit_bounds;
                self.fit_pending = true;
                self.last_error = None;
                self.restart_boolean();
            }
            Err(error) => self.last_error = Some(error),
        }
    }

    /// Discard accumulated results and diagnostics and reset the pair cursor for the selected
    /// operation.
    fn restart_boolean(&mut self) {
        self.result_regions.clear();
        self.result_display = Shape::default();
        self.segmented_result_display = Shape::default();
        self.evaluated_operation = self.operation;
        self.evaluated_pairs = 0;
        self.blocked_pairs = 0;
        self.last_error = None;
    }

    /// Attempt up to eight more pairs. Publish an exact result with both displays, count failed
    /// pairs and request another frame while work remains.
    fn advance_boolean(&mut self, ctx: &egui::Context) {
        if self.evaluated_operation != self.operation {
            self.restart_boolean();
        }
        let Some(operation) = self.operation else {
            return;
        };
        let end = (self.evaluated_pairs + BOOLEAN_BATCH_SIZE).min(self.pairs.len());
        for (offset, pair) in self.pairs[self.evaluated_pairs..end].iter().enumerate() {
            match boolean_pair(pair, operation) {
                Ok(Some((region, shape, segmented))) => {
                    self.result_regions.push(region);
                    self.result_display.materials.extend(shape.materials);
                    self.result_display.holes.extend(shape.holes);
                    self.segmented_result_display
                        .materials
                        .extend(segmented.materials);
                    self.segmented_result_display.holes.extend(segmented.holes);
                }
                Ok(None) => self.blocked_pairs += 1,
                Err(error) => {
                    self.blocked_pairs += 1;
                    if self.last_error.is_none() {
                        self.last_error = Some(format!(
                            "first blocked pair {}: {error}",
                            self.evaluated_pairs + offset
                        ));
                    }
                }
            }
        }
        self.evaluated_pairs = end;
        if self.evaluated_pairs < self.pairs.len() {
            ctx.request_repaint();
        }
    }
}

/// Complete pair corpus, both source displays and their padded plot bounds from one generation.
struct GeneratedPairs {
    /// Corresponding input regions in row-major generation order.
    pairs: Vec<TorturePair>,
    /// Layer A source outlines for plotting.
    first_display: Vec<Polyline>,
    /// Layer B source outlines for plotting.
    second_display: Vec<Polyline>,
    /// Source layer bounds padded by one unit for the fit-to-view action.
    fit_bounds: PlotBounds,
}

/// Build two jittered polygon layers on a shared grid. Offset each second center by 0.55 to 0.75
/// units and pad their joint bounds by one unit.
fn generate_pairs(
    count: usize,
    curves_per_region: usize,
    seed: u64,
) -> Result<GeneratedPairs, String> {
    let mut rng = FuzzRng::new(seed);
    let columns = ((count as f64 * 1.6).sqrt().ceil() as usize).max(1);
    let mut pairs = Vec::with_capacity(count);
    let mut first_display = Vec::with_capacity(count);
    let mut second_display = Vec::with_capacity(count);
    let mut min = [f64::INFINITY, f64::INFINITY];
    let mut max = [f64::NEG_INFINITY, f64::NEG_INFINITY];

    for index in 0..count {
        let column = index % columns;
        let row = index / columns;
        let base_x = column as f64 * GRID_SPACING;
        let base_y = row as f64 * GRID_SPACING;
        let first_center = [base_x + rng.signed(0.12), base_y + rng.signed(0.12)];
        let offset_angle = rng.unit() * TAU;
        let offset_distance = 0.55 + rng.unit() * 0.20;
        let second_center = [
            first_center[0] + offset_angle.cos() * offset_distance,
            first_center[1] + offset_angle.sin() * offset_distance,
        ];
        let first_radius = 0.92 + rng.unit() * 0.14;
        let second_radius = 0.92 + rng.unit() * 0.14;
        let first = fuzzed_region(
            first_center,
            first_radius,
            curves_per_region,
            rng.unit() * TAU,
            &mut rng,
        )?;
        let second = fuzzed_region(
            second_center,
            second_radius,
            curves_per_region,
            rng.unit() * TAU,
            &mut rng,
        )?;
        extend_bounds(&mut min, &mut max, &first.display);
        extend_bounds(&mut min, &mut max, &second.display);
        first_display.push(first.display);
        second_display.push(second.display);
        pairs.push(TorturePair {
            first: first.region,
            second: second.region,
        });
    }

    let padding = 1.0;
    let fit_bounds = PlotBounds::from_min_max(
        [min[0] - padding, min[1] - padding],
        [max[0] + padding, max[1] + padding],
    );
    Ok(GeneratedPairs {
        pairs,
        first_display,
        second_display,
        fit_bounds,
    })
}

/// An even-odd region and the corresponding polygonal editor outline built from the same vertices.
struct GeneratedRegion {
    /// Exact even-odd filled polygon authored from the binary64 vertex values.
    region: CurveRegion2,
    /// Closed line-primitive editor loop in the same traversal order.
    display: Polyline,
}

/// Construct an evenly spaced angular fan of jittered radial vertices. Lift the binary64 positions
/// into exact line segments and admit the closed region with even-odd fill.
fn fuzzed_region(
    center: [f64; 2],
    radius: f64,
    curve_count: usize,
    rotation: f64,
    rng: &mut FuzzRng,
) -> Result<GeneratedRegion, String> {
    let vertices = (0..curve_count)
        .map(|index| {
            let angle = rotation + index as f64 * TAU / curve_count as f64;
            let local_radius = radius * (0.88 + rng.unit() * 0.18);
            Vertex::new(
                center[0] + angle.cos() * local_radius,
                center[1] + angle.sin() * local_radius,
                0.0,
            )
        })
        .collect::<Vec<_>>();
    let mut display_curves = Vec::with_capacity(curve_count);
    let mut exact_curves = Vec::with_capacity(curve_count);
    for index in 0..curve_count {
        let start = vertices[index];
        let end = vertices[(index + 1) % curve_count];
        display_curves.push(CurvePrimitive::Line { start, end });
        exact_curves.push(
            LineSeg2::try_new(exact_point(start)?, exact_point(end)?)
                .and_then(Curve2::try_from)
                .map_err(|error| error.to_string())?,
        );
    }
    let path = CurvePath2::try_new(exact_curves).map_err(|error| error.to_string())?;
    let region = CurveRegion2::try_from_boundary_paths(&[path], hypercurve::FillRule::EvenOdd)
        .map_err(|error| error.to_string())?;
    Ok(GeneratedRegion {
        region,
        display: Polyline::from_curve_data(display_curves, true),
    })
}

/// Lift both finite binary64 coordinates at their exact binary rational values. Label the axis if
/// conversion fails.
fn exact_point(vertex: Vertex) -> Result<Point2, String> {
    Ok(Point2::new(
        Real::try_from(vertex.x).map_err(|_| "failed to lift torture x coordinate")?,
        Real::try_from(vertex.y).map_err(|_| "failed to lift torture y coordinate")?,
    ))
}

/// Expand the current plot extrema over every handle of a generated line loop.
fn extend_bounds(min: &mut [f64; 2], max: &mut [f64; 2], polyline: &Polyline) {
    for vertex in polyline.handles() {
        min[0] = min[0].min(vertex.x);
        min[1] = min[1].min(vertex.y);
        max[0] = max[0].max(vertex.x);
        max[1] = max[1].max(vertex.y);
    }
}

/// Evaluate one region pair and assemble both displays before the batch publishes its exact result.
fn boolean_pair(
    pair: &TorturePair,
    operation: BooleanMode,
) -> Result<Option<(CurveRegion2, Shape, Shape)>, String> {
    let region = pair
        .first
        .boolean_region(
            &pair.second,
            match operation {
                BooleanMode::Union => BooleanOp::Union,
                BooleanMode::Intersection => BooleanOp::Intersection,
                BooleanMode::Difference => BooleanOp::Difference,
                BooleanMode::Xor => BooleanOp::Xor,
            },
        )
        .map_err(|error| error.to_string())?;
    let Some(display) = Shape::from_curve_region(&region)? else {
        return Ok(None);
    };
    let segmented = display.segmented_for_display()?;
    Ok(Some((region, display, segmented)))
}

/// Select source display or one of the four operations on corresponding layer pairs.
fn operation_combo(ui: &mut egui::Ui, operation: &mut Option<BooleanMode>) {
    let selected = match operation {
        None => "Inputs",
        Some(BooleanMode::Union) => "Union",
        Some(BooleanMode::Intersection) => "Intersection",
        Some(BooleanMode::Difference) => "Difference A − B",
        Some(BooleanMode::Xor) => "Xor",
    };
    egui::ComboBox::from_id_salt("torture_boolean_operation")
        .selected_text(selected)
        .show_ui(ui, |ui| {
            ui.selectable_value(operation, None, "Inputs");
            ui.selectable_value(operation, Some(BooleanMode::Union), "Union");
            ui.selectable_value(operation, Some(BooleanMode::Intersection), "Intersection");
            ui.selectable_value(operation, Some(BooleanMode::Difference), "Difference A − B");
            ui.selectable_value(operation, Some(BooleanMode::Xor), "Xor");
        });
}

/// For a positive edge count, limit the number of regions by both the region cap and integer edge
/// budget.
const fn max_regions_for_curves(curves_per_region: usize) -> usize {
    let by_curve_budget = MAX_CURVES_PER_LAYER / curves_per_region;
    if by_curve_budget < MAX_REGIONS_PER_LAYER {
        by_curve_budget
    } else {
        MAX_REGIONS_PER_LAYER
    }
}

/// Deterministic xorshift64* generator for the binary64 polygon fixtures.
struct FuzzRng(
    /// Current nonzero xorshift state before the output multiplier.
    u64,
);

impl FuzzRng {
    /// Set the seed’s low bit to one so the xorshift state cannot start at zero.
    fn new(seed: u64) -> Self {
        Self(seed | 1)
    }

    /// Advance the xorshift state and scale the upper 53 multiplied output bits to a binary64
    /// value in [0, 1).
    fn unit(&mut self) -> f64 {
        let mut value = self.0;
        value ^= value >> 12;
        value ^= value << 25;
        value ^= value >> 27;
        self.0 = value;
        let sample = value.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 11;
        sample as f64 * (1.0 / ((1_u64 << 53) as f64))
    }

    /// For nonnegative magnitude, scale the next unit draw into the half-open interval from minus
    /// to plus that magnitude.
    fn signed(&mut self, magnitude: f64) -> f64 {
        (self.unit() * 2.0 - 1.0) * magnitude
    }
}

#[cfg(test)]
mod tests {
    //! Seeded input generation, result projection and batch progression.
    use super::*;

    /// Check both layer sizes and edge counts, fit bounds and partial bounding-box overlap for
    /// twelve seeded pairs.
    #[test]
    fn generator_builds_two_requested_sparse_layers() {
        let generated = generate_pairs(12, 7, 42).unwrap();
        assert_eq!(generated.pairs.len(), 12);
        assert_eq!(generated.first_display.len(), 12);
        assert_eq!(generated.second_display.len(), 12);
        assert!(generated.fit_bounds.is_valid());
        assert!(
            generated
                .first_display
                .iter()
                .chain(generated.second_display.iter())
                .all(|polyline| polyline.curve_data.len() == 7)
        );
        for (first, second) in generated
            .first_display
            .iter()
            .zip(&generated.second_display)
        {
            let first = test_bounds(first);
            let second = test_bounds(second);
            let overlap_width = first[2].min(second[2]) - first[0].max(second[0]);
            let overlap_height = first[3].min(second[3]) - first[1].max(second[1]);
            let first_area = (first[2] - first[0]) * (first[3] - first[1]);
            let second_area = (second[2] - second[0]) * (second[3] - second[1]);
            let overlap_ratio = overlap_width * overlap_height / first_area.min(second_area);
            assert!(overlap_width > 0.0 && overlap_height > 0.0);
            assert!(
                overlap_ratio < 0.85,
                "paired bounding boxes should overlap without nearly coinciding"
            );
        }
    }

    /// Force lazy generation and count the default pairs and source outlines.
    #[test]
    fn default_torture_scene_materializes_thousands_of_regions() {
        let mut scene = TortureScene::default();
        scene.ensure_generated();
        assert_eq!(scene.pairs.len(), DEFAULT_REGIONS_PER_LAYER);
        assert_eq!(
            scene.first_display.materials.len() + scene.second_display.materials.len(),
            DEFAULT_REGIONS_PER_LAYER * 2
        );
    }

    /// Require an exact result and both displays for each operation on the same seeded pair.
    #[test]
    fn one_fuzzed_pair_resolves_every_boolean() {
        let generated = generate_pairs(1, 6, 7).unwrap();
        for operation in [
            BooleanMode::Union,
            BooleanMode::Intersection,
            BooleanMode::Difference,
            BooleanMode::Xor,
        ] {
            assert!(
                boolean_pair(&generated.pairs[0], operation)
                    .unwrap()
                    .is_some(),
                "{operation:?} should resolve"
            );
        }
    }

    /// Advance two full batches and one idle update. Check the exact result count and the
    /// segmented material displays.
    #[test]
    fn boolean_batches_append_to_the_exact_result_buffer() {
        let mut scene = TortureScene::from_state(TortureSceneState {
            regions_per_layer: MIN_REGIONS_PER_LAYER,
            curves_per_region: 5,
            operation: Some(BooleanMode::Union),
            seed: 99,
            segmented: false,
        });
        scene.ensure_generated();
        let context = egui::Context::default();
        scene.advance_boolean(&context);
        assert_eq!(scene.evaluated_pairs, BOOLEAN_BATCH_SIZE);
        assert_eq!(scene.result_regions.len(), BOOLEAN_BATCH_SIZE);
        scene.advance_boolean(&context);
        assert_eq!(scene.evaluated_pairs, MIN_REGIONS_PER_LAYER);
        assert_eq!(scene.result_regions.len(), MIN_REGIONS_PER_LAYER);
        assert_eq!(
            scene.segmented_result_display.materials.len(),
            scene.result_display.materials.len()
        );
        assert!(
            scene
                .segmented_result_display
                .materials
                .iter()
                .all(|polyline| polyline.curve_data.is_empty())
        );
        scene.advance_boolean(&context);
        assert_eq!(scene.result_regions.len(), MIN_REGIONS_PER_LAYER);
    }

    /// Compute the min-x, min-y, max-x and max-y of all displayed handles for the overlap check.
    fn test_bounds(polyline: &Polyline) -> [f64; 4] {
        polyline.handles().into_iter().fold(
            [
                f64::INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::NEG_INFINITY,
            ],
            |bounds, vertex| {
                [
                    bounds[0].min(vertex.x),
                    bounds[1].min(vertex.y),
                    bounds[2].max(vertex.x),
                    bounds[3].max(vertex.y),
                ]
            },
        )
    }
}
