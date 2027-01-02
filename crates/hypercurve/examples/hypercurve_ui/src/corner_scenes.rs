//! Exact fillet and chamfer demonstrations for affine-parameter corners with tangent circular joins.

use egui::{CentralPanel, ScrollArea, SidePanel, Slider};
use egui_plot::{Plot, PlotPoint, Text};
use hypercurve::{
    CircularArc2, CubicBezier2, Curve2, CurveFamily2, CurveGeometry2, CurveParameterSide2,
    CurvePath2, CurveRegion2, FiniteProjectionOptions, LineSeg2, Point2, QuadraticBezier2,
    RationalBezier2, RationalQuadraticBezier2, Real, RealSign,
};

use crate::geometry::{Polyline, Shape};
use crate::plotting::Layers;
use crate::theme::Theme;

/// Requested finite projection chord error in model units for the source and edited outlines.
const DISPLAY_CHORD_ERROR: f64 = 0.02;
/// Number of authored storage families exercised by each template.
const FAMILY_COUNT: usize = 8;
/// Number of secondary paths combined with the main path by even-odd fill.
const TEMPLATE_COUNT: usize = 4;
/// Local enlargement applied to template coordinates before translating into the region frame.
const TEMPLATE_SCALE: i32 = 3;
/// Common scale applied to source coordinates, including template origins.
const REGION_SCALE: i32 = 3;
/// Expected number of spans when each fixture family occurs twice.
#[cfg(test)]
const OUTER_CURVE_COUNT: usize = FAMILY_COUNT * 2;
/// One circular arc and seven affine-parameter spans in each template.
const TEMPLATE_CURVE_COUNT: usize = FAMILY_COUNT;
/// Twelve turns on the main path and six on each secondary path.
const EDITED_CORNER_COUNT: usize = 36;
/// Storage families whose occurrences the fixture tests count.
#[cfg(test)]
const FIXTURE_FAMILIES: [CurveFamily2; 8] = [
    CurveFamily2::Line,
    CurveFamily2::CircularArc,
    CurveFamily2::QuadraticBezier,
    CurveFamily2::CubicBezier,
    CurveFamily2::RationalQuadraticBezier,
    CurveFamily2::RationalBezier,
    CurveFamily2::PolynomialBSpline,
    CurveFamily2::Nurbs,
];

/// Corner construction used at nonsmooth joins of this fixed affine-and-arc fixture.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CornerOperation {
    /// Insert a constant-radius tangent arc.
    Fillet,
    /// Join equal chord setbacks with a straight segment.
    Chamfer,
}

impl CornerOperation {
    /// Return the selected tab’s control heading.
    const fn heading(self) -> &'static str {
        match self {
            Self::Fillet => "Fillets",
            Self::Chamfer => "Chamfers",
        }
    }

    /// Name the slider dimension as radius or setback.
    const fn amount_label(self) -> &'static str {
        match self {
            Self::Fillet => "Radius",
            Self::Chamfer => "Setback",
        }
    }

    /// Return the slider interval. The fixture tests exercise its two endpoints.
    const fn amount_bounds(self) -> (f64, f64) {
        match self {
            Self::Fillet => (0.25, 18.0),
            Self::Chamfer => (0.25, 12.0),
        }
    }
}

/// Integer vertices, arc center and family order for one reusable secondary outline.
#[derive(Clone, Copy, Debug)]
struct LoopTemplate {
    /// Translation of the outline in the unscaled region frame.
    origin: (i32, i32),
    /// Cyclic local vertices. The first two delimit the circular arc.
    points: [(i32, i32); TEMPLATE_CURVE_COUNT],
    /// Circle center in the same local coordinates as the vertices.
    arc_center: (i32, i32),
    /// Ordered affine-image storage families from the arc end back to the start.
    families_after_arc: [CurveFamily2; FAMILY_COUNT - 1],
}

/// Return four distinct outlines with tangent joins at the circular arcs and integer chord
/// directions.
fn loop_templates() -> [LoopTemplate; TEMPLATE_COUNT] {
    // Affine chords use integer Pythagorean directions, while each arc meets
    // its neighbors tangentially. That keeps every corner decision exact.
    [
        LoopTemplate {
            origin: (-45, -20),
            points: [
                (-13, -2),
                (-8, -7),
                (4, -7),
                (8, -4),
                (8, 8),
                (4, 11),
                (-9, 11),
                (-13, 8),
            ],
            arc_center: (-8, -2),
            families_after_arc: [
                CurveFamily2::Line,
                CurveFamily2::QuadraticBezier,
                CurveFamily2::CubicBezier,
                CurveFamily2::RationalQuadraticBezier,
                CurveFamily2::RationalBezier,
                CurveFamily2::PolynomialBSpline,
                CurveFamily2::Nurbs,
            ],
        },
        LoopTemplate {
            origin: (45, -20),
            points: [
                (-13, -4),
                (-7, -10),
                (5, -10),
                (9, -7),
                (9, 5),
                (5, 8),
                (-9, 8),
                (-13, 5),
            ],
            arc_center: (-7, -4),
            families_after_arc: [
                CurveFamily2::CubicBezier,
                CurveFamily2::Nurbs,
                CurveFamily2::Line,
                CurveFamily2::RationalBezier,
                CurveFamily2::QuadraticBezier,
                CurveFamily2::PolynomialBSpline,
                CurveFamily2::RationalQuadraticBezier,
            ],
        },
        LoopTemplate {
            origin: (-15, 40),
            points: [
                (-14, -1),
                (-10, -5),
                (8, -5),
                (12, -2),
                (12, 6),
                (8, 9),
                (-10, 9),
                (-14, 6),
            ],
            arc_center: (-10, -1),
            families_after_arc: [
                CurveFamily2::PolynomialBSpline,
                CurveFamily2::RationalQuadraticBezier,
                CurveFamily2::Nurbs,
                CurveFamily2::QuadraticBezier,
                CurveFamily2::Line,
                CurveFamily2::CubicBezier,
                CurveFamily2::RationalBezier,
            ],
        },
        LoopTemplate {
            origin: (55, 40),
            points: [
                (-10, -6),
                (-5, -11),
                (5, -11),
                (9, -8),
                (9, 4),
                (5, 7),
                (-2, 7),
                (-10, 1),
            ],
            arc_center: (-5, -6),
            families_after_arc: [
                CurveFamily2::RationalBezier,
                CurveFamily2::CubicBezier,
                CurveFamily2::PolynomialBSpline,
                CurveFamily2::Line,
                CurveFamily2::Nurbs,
                CurveFamily2::RationalQuadraticBezier,
                CurveFamily2::QuadraticBezier,
            ],
        },
    ]
}

/// Completed even-odd region and its source-preserving chord display.
struct CornerRegionResult {
    /// Exact filled result after all edited paths have been admitted.
    region: CurveRegion2,
    /// Projected contours with the region and original edited paths retained.
    display: Shape,
}

/// Slider-controlled construction on a concave path and four other paths under even-odd fill.
pub struct CornerScene {
    /// Fixed construction selected by this tab.
    operation: CornerOperation,
    /// Slider radius or Euclidean chord setback, stored in binary64 model units.
    amount: f64,
    /// Original even-odd filled set shared across amount changes.
    source_region: CurveRegion2,
    /// Projected input boundaries used for the source overlay.
    source_display: Shape,
    /// Binary64 bits of the last attempted amount. Applying a shared amount invalidates this key.
    cached_amount_bits: Option<u64>,
    /// Exact result of the most recent successful refresh, cleared on failure.
    result_region: Option<CurveRegion2>,
    /// Matching projected result for the current attempted amount.
    result_display: Option<Shape>,
    /// Diagnostic from the last failed refresh, cleared on success.
    last_error: Option<String>,
}

impl CornerScene {
    /// Construct the built-in paths and region and clamp the initial finite amount to the slider
    /// range. Panics on a nonfinite initial value or an invalid built-in fixture.
    pub fn new(operation: CornerOperation, amount: f64) -> Self {
        assert!(amount.is_finite(), "demo corner amount must be finite");
        let (minimum, maximum) = operation.amount_bounds();
        let amount = amount.clamp(minimum, maximum);
        let source_paths = curve_region_paths().expect("demo region paths must be valid");
        let source_region =
            CurveRegion2::try_from_boundary_paths(&source_paths, hypercurve::FillRule::EvenOdd)
                .expect("demo CurveRegion2 must be valid");
        let source_display =
            display_region(&source_region, &source_paths).expect("demo region must be drawable");
        Self {
            operation,
            amount,
            source_region,
            source_display,
            cached_amount_bits: None,
            result_region: None,
            result_display: None,
            last_error: None,
        }
    }

    /// Return the current clamped control value for scene sharing.
    #[cfg(any(target_arch = "wasm32", test))]
    pub const fn amount(&self) -> f64 {
        self.amount
    }

    /// Reject a nonfinite restored amount, otherwise clamp it and invalidate the cached attempt.
    #[cfg(any(target_arch = "wasm32", test))]
    pub fn apply_amount(&mut self, amount: f64) -> Result<(), String> {
        if !amount.is_finite() {
            return Err(format!("{} must be finite", self.operation.amount_label()));
        }
        let (minimum, maximum) = self.operation.amount_bounds();
        self.amount = amount.clamp(minimum, maximum);
        self.cached_amount_bits = None;
        Ok(())
    }

    /// Refresh the selected edit after the slider update. Paint the source and any current result
    /// and report construction failures.
    pub fn ui(&mut self, ctx: &egui::Context, theme: &Theme) {
        SidePanel::right(match self.operation {
            CornerOperation::Fillet => "fillet_controls",
            CornerOperation::Chamfer => "chamfer_controls",
        })
        .default_width(230.0)
        .show(ctx, |ui| {
            ScrollArea::vertical().show(ui, |ui| {
                ui.heading(self.operation.heading());
                let (minimum, maximum) = self.operation.amount_bounds();
                ui.add(
                    Slider::new(&mut self.amount, minimum..=maximum)
                        .text(self.operation.amount_label()),
                );
                ui.separator();
                ui.label(format!(
                    "Even-odd fill · {} source boundaries",
                    self.source_region.len(),
                ));
                ui.small(
                    "Three paths cross the main outline and one forms a hole. Each of the eight example families appears twice on the main path and once on each smaller path.",
                );
                self.refresh_result();
                if let Some(result) = &self.result_region {
                    ui.small(format!("Result retains {} exact boundary loops", result.len()));
                }
                if let Some(error) = &self.last_error {
                    ui.separator();
                    ui.colored_label(theme.error, error);
                }
            });
        });

        CentralPanel::default().show(ctx, |ui| {
            Plot::new(match self.operation {
                CornerOperation::Fillet => "fillet_plot",
                CornerOperation::Chamfer => "chamfer_plot",
            })
            .data_aspect(1.0)
            .allow_drag(true)
            .show(ui, |plot_ui| {
                let mut layers = Layers::default();
                layers.shape(
                    "source CurveRegion2",
                    &self.source_display,
                    theme.warning,
                    None,
                    None,
                );
                if let Some(result) = &self.result_display {
                    layers.shape(
                        "result CurveRegion2",
                        result,
                        theme.result,
                        Some(translucent(theme.result, 42)),
                        None,
                    );
                }
                layers.draw(plot_ui);
                plot_ui.text(
                    Text::new(
                        "corner operation label",
                        PlotPoint::new(0.0, 125.0),
                        format!(
                            "{} · {} source corners",
                            self.operation.heading(),
                            EDITED_CORNER_COUNT
                        ),
                    )
                    .color(theme.accent),
                );
            });
        });
    }

    /// Evaluate the exact binary value of a changed slider amount against the original paths.
    /// Publish the region and projection together or clear both on failure.
    fn refresh_result(&mut self) {
        let amount_bits = self.amount.to_bits();
        if self.cached_amount_bits == Some(amount_bits) {
            return;
        }
        self.cached_amount_bits = Some(amount_bits);
        let result = Real::try_from(self.amount)
            .map_err(string_error)
            .and_then(|amount| build_corner_result(self.operation, amount, &curve_region_paths()?));
        match result {
            Ok(result) => {
                self.result_region = Some(result.region);
                self.result_display = Some(result.display);
                self.last_error = None;
            }
            Err(error) => {
                self.result_region = None;
                self.result_display = None;
                self.last_error = Some(error);
            }
        }
    }

    /// Borrow the unedited filled set for fixture assertions.
    #[cfg(test)]
    fn source_region(&self) -> &CurveRegion2 {
        &self.source_region
    }
}

/// Edit each source path, preserving the failing boundary index. Admit the edited paths under
/// even-odd fill and project them for the scene.
fn build_corner_result(
    operation: CornerOperation,
    amount: Real,
    source_paths: &[CurvePath2],
) -> Result<CornerRegionResult, String> {
    let result_paths = source_paths
        .iter()
        .enumerate()
        .map(|(boundary_index, path)| {
            edit_all_corners(path, operation, amount.clone())
                .map_err(|error| format!("boundary {boundary_index}: {error}"))
        })
        .collect::<Result<Vec<_>, _>>()?;
    let region =
        CurveRegion2::try_from_boundary_paths(&result_paths, hypercurve::FillRule::EvenOdd)
            .map_err(string_error)?;
    let display = display_region(&region, &result_paths)?;
    Ok(CornerRegionResult { region, display })
}

/// Trim parameters on the two original incident charts and optional-use circle construction data.
#[derive(Clone)]
struct CornerWitness {
    /// Trim end on the incoming original span.
    previous_parameter: Real,
    /// Trim start on the outgoing original span.
    next_parameter: Real,
    /// Center of a fillet circle. The chamfer connector uses only its trimmed endpoints.
    center: Point2,
    /// Whether the incoming tangent makes a clockwise turn onto the outgoing tangent.
    clockwise: bool,
}

/// On the closed fixture path, compute every witness before trimming. Splice one arc or chord at
/// each nonsmooth join. The nonsmooth incident spans must have affine chord parameterizations and
/// the retained trim intervals must be valid.
fn edit_all_corners(
    source: &CurvePath2,
    operation: CornerOperation,
    amount: Real,
) -> Result<CurvePath2, String> {
    let curve_count = source.curves().len();
    if curve_count < 2 {
        return Ok(source.clone());
    }
    let mut corner_witnesses = vec![None; curve_count];
    for (vertex_index, witness) in corner_witnesses.iter_mut().enumerate() {
        if corner_orientation(source, vertex_index)?.is_some() {
            *witness = Some(corner_witness_for(
                source,
                vertex_index,
                operation,
                &amount,
            )?);
        }
    }

    // Trim every source curve once, using witnesses from the untouched path.
    // This avoids both cascading geometry and the parameter renormalization
    // that occurs when a retained curve is edited repeatedly.
    let trimmed = source
        .curves()
        .iter()
        .enumerate()
        .map(|(curve_index, curve)| {
            let (domain_start, domain_end) = curve
                .parameter_domain()
                .scalar_endpoints()
                .ok_or_else(|| format!("curve {curve_index} needs scalar fixture parameters"))?;
            let start = corner_witnesses[curve_index].as_ref().map_or_else(
                || domain_start.clone(),
                |witness| witness.next_parameter.clone(),
            );
            let next_vertex = (curve_index + 1) % curve_count;
            let end = corner_witnesses[next_vertex].as_ref().map_or_else(
                || domain_end.clone(),
                |witness| witness.previous_parameter.clone(),
            );
            curve
                .subcurve(start.into(), end.into())
                .map_err(|error| format!("curve {curve_index}: {error}"))
        })
        .collect::<Result<Vec<_>, _>>()?;

    let mut connectors = Vec::with_capacity(curve_count);
    for vertex_index in 0..curve_count {
        let Some(witness) = &corner_witnesses[vertex_index] else {
            connectors.push(None);
            continue;
        };
        let previous_index = if vertex_index == 0 {
            curve_count - 1
        } else {
            vertex_index - 1
        };
        let start = trimmed[previous_index]
            .end()
            .coordinates()
            .cloned()
            .ok_or_else(|| format!("vertex {vertex_index} needs scalar fixture coordinates"))?;
        let end = trimmed[vertex_index]
            .start()
            .coordinates()
            .cloned()
            .ok_or_else(|| format!("vertex {vertex_index} needs scalar fixture coordinates"))?;
        let connector = match operation {
            CornerOperation::Fillet => {
                CircularArc2::try_from_center(start, end, witness.center.clone(), witness.clockwise)
                    .and_then(Curve2::try_from)
                    .map_err(|error| format!("vertex {vertex_index}: {error}"))?
            }
            CornerOperation::Chamfer => {
                line_curve(start, end).map_err(|error| format!("vertex {vertex_index}: {error}"))?
            }
        };
        connectors.push(Some(connector));
    }

    let mut result = Vec::with_capacity(curve_count + corner_witnesses.iter().flatten().count());
    for (connector, curve) in connectors.into_iter().zip(trimmed) {
        result.extend(connector);
        result.push(curve);
    }
    CurvePath2::try_new(result).map_err(string_error)
}

/// Classify a fixture join by structural cross and dot signs. Return true for a clockwise turn and
/// no turn for parallel forward tangents. Opposite tangents take the counterclockwise convention.
/// Missing signs and degenerate tangents can fail.
fn corner_orientation(source: &CurvePath2, vertex_index: usize) -> Result<Option<bool>, String> {
    let previous_index = if vertex_index == 0 {
        source.curves().len() - 1
    } else {
        vertex_index - 1
    };
    let previous = &source.curves()[previous_index];
    let next = &source.curves()[vertex_index];
    let (previous_dx, previous_dy) = endpoint_tangent(previous, false)?;
    let (next_dx, next_dy) = endpoint_tangent(next, true)?;
    let cross = &previous_dx * &next_dy - &previous_dy * &next_dx;
    Ok(match cross.structural_facts().sign {
        Some(RealSign::Positive) => Some(false),
        Some(RealSign::Negative) => Some(true),
        Some(RealSign::Zero) => {
            let dot = &previous_dx * &next_dx + &previous_dy * &next_dy;
            match dot.structural_facts().sign {
                Some(RealSign::Positive) => None,
                Some(RealSign::Negative) => Some(false),
                Some(RealSign::Zero) | None => {
                    return Err(format!(
                        "vertex {vertex_index} has an indeterminate endpoint tangent"
                    ));
                }
            }
        }
        None => {
            return Err(format!(
                "vertex {vertex_index} has an indeterminate turn orientation"
            ));
        }
    })
}

/// Rotate a native circular radius in its traversal direction. For other spans evaluate the
/// interior one-sided derivative at a scalar endpoint and require represented coordinates.
fn endpoint_tangent(curve: &Curve2, at_start: bool) -> Result<(Real, Real), String> {
    if let Some(CurveGeometry2::CircularArc(arc)) = curve.geometry() {
        let endpoint = if at_start { arc.start() } else { arc.end() };
        let (radius_x, radius_y) = endpoint.delta_from(arc.center());
        return Ok(if arc.is_clockwise() {
            (radius_y, -radius_x)
        } else {
            (-radius_y, radius_x)
        });
    }

    let (start, end) = curve
        .parameter_domain()
        .scalar_endpoints()
        .ok_or("fixture tangents need scalar parameters")?;
    let (parameter, side) = if at_start {
        (start, CurveParameterSide2::Right)
    } else {
        (end, CurveParameterSide2::Left)
    };
    let tangent = curve
        .derivative_at_side(&hypercurve::CurveParameter2::from(parameter.clone()), side)
        .map_err(string_error)?;
    let (dx, dy) = tangent
        .represented_coordinates()
        .ok_or("fixture tangents need represented coordinates")?;
    Ok((dx.clone(), dy.clone()))
}

/// Select the affine chord construction for a nonsmooth fixture join.
fn corner_witness_for(
    source: &CurvePath2,
    vertex_index: usize,
    operation: CornerOperation,
    amount: &Real,
) -> Result<CornerWitness, String> {
    linear_image_corner_witness(source, vertex_index, operation, amount)
}

/// For incident spans affine in their original parameters, convert Euclidean setback to a domain
/// fraction. For a fillet use radius times the half-angle tangent and offset the incoming contact
/// along its inward turn normal. Zero chord lengths and singular half-angle division fail.
fn linear_image_corner_witness(
    source: &CurvePath2,
    vertex_index: usize,
    operation: CornerOperation,
    amount: &Real,
) -> Result<CornerWitness, String> {
    let previous_index = if vertex_index == 0 {
        source.curves().len() - 1
    } else {
        vertex_index - 1
    };
    let previous = &source.curves()[previous_index];
    let next = &source.curves()[vertex_index];
    let (previous_dx, previous_dy) = chord_vector(previous)?;
    let (next_dx, next_dy) = chord_vector(next)?;
    let previous_length = (&previous_dx * &previous_dx + &previous_dy * &previous_dy)
        .sqrt()
        .map_err(string_error)?;
    let next_length = (&next_dx * &next_dx + &next_dy * &next_dy)
        .sqrt()
        .map_err(string_error)?;
    let previous_unit_x = (&previous_dx / &previous_length).map_err(string_error)?;
    let previous_unit_y = (&previous_dy / &previous_length).map_err(string_error)?;
    let next_unit_x = (&next_dx / &next_length).map_err(string_error)?;
    let next_unit_y = (&next_dy / &next_length).map_err(string_error)?;
    let clockwise = corner_orientation(source, vertex_index)?
        .ok_or_else(|| format!("vertex {vertex_index} is smooth"))?;
    let setback = match operation {
        CornerOperation::Chamfer => amount.clone(),
        CornerOperation::Fillet => {
            // For unit tangents enclosing turn angle θ, the tangent setback is
            // r·tan(θ/2) = r·|cross|/(1 + dot).
            let dot = &previous_unit_x * &next_unit_x + &previous_unit_y * &next_unit_y;
            let cross = &previous_unit_x * &next_unit_y - &previous_unit_y * &next_unit_x;
            let positive_cross = if clockwise { -cross } else { cross };
            (amount * positive_cross / (Real::one() + dot)).map_err(string_error)?
        }
    };
    let previous_fraction = (&setback / &previous_length).map_err(string_error)?;
    let next_fraction = (&setback / &next_length).map_err(string_error)?;

    let (previous_start, previous_end) = previous
        .parameter_domain()
        .scalar_endpoints()
        .ok_or("affine fixtures need scalar parameters")?;
    let previous_span = previous_end - previous_start;
    let previous_parameter = previous_end - &(&previous_span * &previous_fraction);
    let (next_start, next_end) = next
        .parameter_domain()
        .scalar_endpoints()
        .ok_or("affine fixtures need scalar parameters")?;
    let next_span = next_end - next_start;
    let next_parameter = next_start + &(&next_span * &next_fraction);

    let previous_offset_x = &previous_dx * &previous_fraction;
    let previous_offset_y = &previous_dy * &previous_fraction;
    let vertex = next.start();
    let vertex = vertex
        .coordinates()
        .ok_or("affine fixtures need scalar coordinates")?;
    let previous_tangent = Point2::new(
        vertex.x() - previous_offset_x,
        vertex.y() - previous_offset_y,
    );
    let (normal_x, normal_y) = if clockwise {
        (previous_unit_y, -previous_unit_x)
    } else {
        (-previous_unit_y, previous_unit_x)
    };
    let center = Point2::new(
        previous_tangent.x() + &(normal_x * amount),
        previous_tangent.y() + &(normal_y * amount),
    );

    Ok(CornerWitness {
        previous_parameter,
        next_parameter,
        center,
        clockwise,
    })
}

/// Subtract represented scalar start coordinates from the end coordinates.
fn chord_vector(curve: &Curve2) -> Result<(Real, Real), String> {
    let start = curve.start();
    let end = curve.end();
    let start = start
        .coordinates()
        .ok_or("affine fixtures need scalar coordinates")?;
    let end = end
        .coordinates()
        .ok_or("affine fixtures need scalar coordinates")?;
    Ok(end.delta_from(start))
}

/// Build the concave outline followed by the four secondary paths in template order.
fn curve_region_paths() -> Result<Vec<CurvePath2>, String> {
    let mut paths = Vec::with_capacity(TEMPLATE_COUNT + 1);
    paths.push(outer_boundary()?);
    for template in loop_templates() {
        paths.push(eight_family_loop(template)?);
    }
    Ok(paths)
}

/// Construct the sixteen-piece concave loop with two quarter arcs and affine spans in seven other
/// storage families.
fn outer_boundary() -> Result<CurvePath2, String> {
    // The two quarter arcs have tangent affine neighbors. Every other chord
    // has an integer Pythagorean direction so all 12 corners are certifiable.
    let points = [
        point(-90, -20),
        point(-70, -40),
        point(-40, -40),
        point(0, -70),
        point(30, -30),
        point(70, 0),
        point(70, 10),
        point(100, 50),
        point(100, 80),
        point(80, 100),
        point(50, 100),
        point(10, 70),
        point(-20, 110),
        point(-60, 80),
        point(-60, 60),
        point(-90, 20),
    ];
    let families = [
        CurveFamily2::CircularArc,
        CurveFamily2::Line,
        CurveFamily2::QuadraticBezier,
        CurveFamily2::CubicBezier,
        CurveFamily2::RationalQuadraticBezier,
        CurveFamily2::RationalBezier,
        CurveFamily2::PolynomialBSpline,
        CurveFamily2::Nurbs,
        CurveFamily2::CircularArc,
        CurveFamily2::Line,
        CurveFamily2::QuadraticBezier,
        CurveFamily2::CubicBezier,
        CurveFamily2::RationalQuadraticBezier,
        CurveFamily2::RationalBezier,
        CurveFamily2::PolynomialBSpline,
        CurveFamily2::Nurbs,
    ];
    let mut curves = Vec::with_capacity(points.len());
    for index in 0..points.len() {
        let start = points[index].clone();
        let end = points[(index + 1) % points.len()].clone();
        curves.push(match index {
            0 => circular_arc_curve(start, end, point(-70, -20))?,
            8 => circular_arc_curve(start, end, point(80, 80))?,
            _ => affine_family_curve(families[index], start, end)?,
        });
    }
    CurvePath2::try_new(curves).map_err(string_error)
}

/// Scale and translate the template and join its opening arc to seven affine spans in cyclic
/// order.
fn eight_family_loop(template: LoopTemplate) -> Result<CurvePath2, String> {
    let points = template
        .points
        .map(|(x, y)| local_point(template.origin, x, y));
    let mut curves = Vec::with_capacity(TEMPLATE_CURVE_COUNT);
    curves.push(circular_arc_curve(
        points[0].clone(),
        points[1].clone(),
        local_point(
            template.origin,
            template.arc_center.0,
            template.arc_center.1,
        ),
    )?);
    for (index, family) in template.families_after_arc.into_iter().enumerate() {
        curves.push(affine_family_curve(
            family,
            points[index + 1].clone(),
            points[(index + 2) % points.len()].clone(),
        )?);
    }
    CurvePath2::try_new(curves).map_err(string_error)
}

/// Construct the counterclockwise circular arc at the supplied center and propagate invalid
/// endpoint or radius data.
fn circular_arc_curve(start: Point2, end: Point2, center: Point2) -> Result<Curve2, String> {
    CircularArc2::try_from_center(start, end, center, false)
        .and_then(Curve2::try_from)
        .map_err(string_error)
}

/// Represent the affine segment in a requested line, polynomial, rational or spline family. Evenly
/// spaced controls and unit weights preserve affine parameters. Unsupported fixture families
/// return a diagnostic.
fn affine_family_curve(family: CurveFamily2, start: Point2, end: Point2) -> Result<Curve2, String> {
    let midpoint = interpolate_point(&start, &end, rational(1, 2));
    let first_third = interpolate_point(&start, &end, rational(1, 3));
    let second_third = interpolate_point(&start, &end, rational(2, 3));
    Ok(match family {
        CurveFamily2::Line => line_curve(start, end)?,
        CurveFamily2::QuadraticBezier => {
            Curve2::try_from(QuadraticBezier2::new(start, midpoint, end)).map_err(string_error)?
        }
        CurveFamily2::CubicBezier => {
            Curve2::try_from(CubicBezier2::new(start, first_third, second_third, end))
                .map_err(string_error)?
        }
        CurveFamily2::RationalQuadraticBezier => Curve2::try_from(
            RationalQuadraticBezier2::try_new(
                start,
                midpoint,
                end,
                Real::one(),
                Real::one(),
                Real::one(),
            )
            .map_err(string_error)?,
        )
        .map_err(string_error)?,
        CurveFamily2::RationalBezier => Curve2::try_from(
            RationalBezier2::try_new(
                vec![start, first_third, second_third, end],
                vec![Real::one(); 4],
            )
            .map_err(string_error)?,
        )
        .map_err(string_error)?,
        CurveFamily2::PolynomialBSpline => {
            Curve2::try_polynomial_bspline(1, vec![start, end], linear_spline_knots())
                .map_err(string_error)?
        }
        CurveFamily2::Nurbs => Curve2::try_nurbs(
            1,
            vec![start, end],
            vec![Real::one(), Real::one()],
            linear_spline_knots(),
        )
        .map_err(string_error)?,
        CurveFamily2::CircularArc => {
            return Err("a circular arc cannot carry an affine line image".into());
        }
        CurveFamily2::AnalyticParallel => {
            return Err("analytic parallels are generated by offsetting a source curve".into());
        }
        CurveFamily2::ImplicitPolynomial => {
            return Err("implicit polynomial branches are selected from an algebraic curve".into());
        }
    })
}

/// Evaluate the affine chord at the supplied scalar parameter.
fn interpolate_point(start: &Point2, end: &Point2, parameter: Real) -> Point2 {
    let x = start.x() + &((end.x() - start.x()) * &parameter);
    let y = start.y() + &((end.y() - start.y()) * parameter);
    Point2::new(x, y)
}

/// Clamped unit-interval knot vector for two controls and degree one.
fn linear_spline_knots() -> Vec<Real> {
    vec![Real::zero(), Real::zero(), Real::one(), Real::one()]
}

/// Project the main path followed by the four templates. The plotter uses
/// both display bins as one even-odd path. The hole bin groups secondary
/// outlines for display only. The retained region owns the actual loop roles.
fn display_region(region: &CurveRegion2, paths: &[CurvePath2]) -> Result<Shape, String> {
    let material = sample_path(&paths[0])?;
    let holes = paths[1..]
        .iter()
        .map(|path| sample_path(path).map(Polyline::marked_hole))
        .collect::<Result<Vec<_>, _>>()?;
    let mut display = Shape::from_materials(vec![material]);
    display.holes = holes;
    display.retain_region(Some(region.clone()));
    Ok(display)
}

/// Project the path with the fixture chord error and retain its exact definition behind the
/// displayed straight edges.
fn sample_path(path: &CurvePath2) -> Result<Polyline, String> {
    let options = FiniteProjectionOptions::try_new(DISPLAY_CHORD_ERROR).map_err(string_error)?;
    let projection = path
        .project_to_finite_polyline(&options)
        .map_err(string_error)?;
    let closed = projection.is_closed();
    Ok(Polyline::from_projected_points(
        projection.into_points(),
        closed,
        Some(path.clone()),
    ))
}

/// Construct a nondegenerate exact line segment and return its validation diagnostic on failure.
fn line_curve(start: Point2, end: Point2) -> Result<Curve2, String> {
    LineSeg2::try_new(start, end)
        .and_then(Curve2::try_from)
        .map_err(string_error)
}

/// Apply the fixture’s global integer scale before lifting the two model coordinates.
fn point(x: i32, y: i32) -> Point2 {
    Point2::new(Real::from(REGION_SCALE * x), Real::from(REGION_SCALE * y))
}

/// Scale the template vertex about its local origin, translate it and apply the global fixture scale.
fn local_point(origin: (i32, i32), x: i32, y: i32) -> Point2 {
    point(origin.0 + TEMPLATE_SCALE * x, origin.1 + TEMPLATE_SCALE * y)
}

/// Build an exact fixture ratio. All callers supply nonzero denominators.
fn rational(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).expect("nonzero exact denominator")
}

/// Rebuild the supplied color with the requested alpha channel for result fill.
fn translucent(color: egui::Color32, alpha: u8) -> egui::Color32 {
    egui::Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), alpha)
}

/// Carry a kernel or projection diagnostic into the scene’s text error channel.
fn string_error(error: impl std::fmt::Display) -> String {
    error.to_string()
}

#[cfg(test)]
mod tests {
    //! Geometric witnesses for the mixed-family corner fixtures and their display caches.
    use super::*;

    /// The first, second and fourth templates extend outside the main path.
    /// Even-odd fill keeps those protrusions and removes the doubly covered
    /// parts. Only the third template lies entirely inside the main outline.
    #[test]
    fn corner_fixture_fill_distinguishes_crossing_paths_from_holes() {
        use hypercurve::{
            CurveRegionLoopRole,
            RegionPointLocation::{Inside, Outside},
        };

        let scene = CornerScene::new(CornerOperation::Fillet, 1.0);
        let region = scene.source_region();
        let roles = region.loop_roles().unwrap();
        assert_eq!(
            roles
                .iter()
                .filter(|&&role| role == CurveRegionLoopRole::Material)
                .count(),
            4
        );
        assert_eq!(
            roles
                .iter()
                .filter(|&&role| role == CurveRegionLoopRole::Hole)
                .count(),
            1
        );
        // The first template reaches y = −41 below the horizontal edge
        // at y = −40. The other two protrusions cross sloping edges.
        let strip = Point2::new(
            Real::from(-60 * REGION_SCALE),
            rational(-81 * REGION_SCALE, 2),
        );
        for (probe, expected) in [
            (strip, Inside),
            (point(-60, -39), Outside),
            (point(60, -20), Inside),
            (point(30, -20), Outside),
            (point(-15, 40), Outside),
            (point(80, 20), Inside),
            (point(55, 40), Outside),
            (point(0, 0), Inside),
        ] {
            assert_eq!(
                region.classify_point(&probe.clone().into()).unwrap(),
                expected,
                "{probe:?}"
            );
        }
    }

    /// Check boundary counts, distinct loop templates and family orders, and both turn directions
    /// on the outer loop.
    #[test]
    fn corner_region_has_a_concave_main_loop_and_four_distinct_templates() {
        let scene = CornerScene::new(CornerOperation::Fillet, 1.0);

        assert_eq!(scene.source_region().len(), TEMPLATE_COUNT + 1);
        assert_eq!(scene.source_display.materials.len(), 1);
        assert_eq!(scene.source_display.holes.len(), TEMPLATE_COUNT);

        let paths = curve_region_paths().unwrap();
        let outer = &paths[0];
        assert_eq!(outer.curves().len(), OUTER_CURVE_COUNT);
        for family in FIXTURE_FAMILIES {
            assert_eq!(
                outer
                    .curves()
                    .iter()
                    .filter(|curve| curve.family() == family)
                    .count(),
                2,
                "outer loop should demonstrate {family:?} twice"
            );
        }

        let template_family_orders = paths[1..]
            .iter()
            .map(|path| {
                assert_eq!(path.curves().len(), TEMPLATE_CURVE_COUNT);
                for family in FIXTURE_FAMILIES {
                    assert_eq!(
                        path.curves()
                            .iter()
                            .filter(|curve| curve.family() == family)
                            .count(),
                        1,
                        "each secondary loop should demonstrate {family:?} exactly once"
                    );
                }
                path.curves().iter().map(Curve2::family).collect::<Vec<_>>()
            })
            .collect::<Vec<_>>();
        for first in 0..template_family_orders.len() {
            for second in first + 1..template_family_orders.len() {
                assert_ne!(
                    template_family_orders[first],
                    template_family_orders[second]
                );
            }
        }

        let templates = loop_templates();
        for first in 0..templates.len() {
            for second in first + 1..templates.len() {
                assert_ne!(templates[first].points, templates[second].points);
                assert_ne!(
                    templates[first].families_after_arc,
                    templates[second].families_after_arc
                );
            }
        }

        let outer_turns = (0..outer.curves().len())
            .filter_map(|vertex_index| corner_orientation(outer, vertex_index).unwrap())
            .collect::<Vec<_>>();
        assert!(outer_turns.contains(&false));
        assert!(outer_turns.contains(&true), "outer loop should be concave");
    }

    /// Require a filled result with all five boundaries and a matching set of projected paths at each slider
    /// endpoint.
    #[test]
    fn both_corner_tabs_materialize_every_boundary_at_both_slider_extremes() {
        for operation in [CornerOperation::Fillet, CornerOperation::Chamfer] {
            let mut scene = CornerScene::new(operation, 1.0);
            let (minimum, maximum) = operation.amount_bounds();
            for amount in [minimum, maximum] {
                scene.apply_amount(amount).unwrap();
                scene.refresh_result();
                assert!(
                    scene.result_region.is_some(),
                    "{operation:?} at {amount} failed: {:?}",
                    scene.last_error
                );
                assert_eq!(
                    scene.result_region.as_ref().unwrap().len(),
                    TEMPLATE_COUNT + 1
                );
                assert_eq!(
                    scene.result_display.as_ref().unwrap().holes.len(),
                    TEMPLATE_COUNT
                );
            }
        }
    }

    /// Check connector counts, exact fillet radii and tangency, both chamfer endpoint setbacks and
    /// removal of each original sharp vertex.
    #[test]
    fn every_non_smooth_corner_is_edited_at_both_slider_extremes() {
        let source_paths = curve_region_paths().unwrap();
        let corner_counts = source_paths
            .iter()
            .enumerate()
            .map(|(boundary_index, path)| {
                (0..path.curves().len())
                    .filter(|index| {
                        corner_orientation(path, *index)
                            .unwrap_or_else(|error| {
                                panic!("boundary {boundary_index} vertex {index}: {error}")
                            })
                            .is_some()
                    })
                    .count()
            })
            .collect::<Vec<_>>();
        assert_eq!(corner_counts.iter().sum::<usize>(), EDITED_CORNER_COUNT);

        for operation in [CornerOperation::Fillet, CornerOperation::Chamfer] {
            let (minimum, maximum) = operation.amount_bounds();
            for slider_amount in [minimum, maximum] {
                let amount = Real::try_from(slider_amount).unwrap();
                for (boundary_index, source) in source_paths.iter().enumerate() {
                    let edited = edit_all_corners(source, operation, amount.clone())
                        .unwrap_or_else(|error| {
                            panic!(
                                "{operation:?} boundary {boundary_index} at {slider_amount} failed: {error}"
                            )
                        });
                    assert_eq!(
                        edited.curves().len(),
                        source.curves().len() + corner_counts[boundary_index],
                        "{operation:?} should add one curve at every non-smooth corner"
                    );
                    if operation == CornerOperation::Fillet {
                        let radius_squared = &amount * &amount;
                        assert_eq!(
                            edited
                                .curves()
                                .iter()
                                .filter(|curve| {
                                    matches!(
                                        curve.geometry(),
                                        Some(CurveGeometry2::CircularArc(arc))
                                            if arc.radius_squared_ref() == &radius_squared
                                    )
                                })
                                .count(),
                            corner_counts[boundary_index],
                            "every inserted fillet should retain the requested radius"
                        );
                        for vertex_index in 0..edited.curves().len() {
                            assert!(
                                corner_orientation(&edited, vertex_index).unwrap().is_none(),
                                "fillet boundary {boundary_index} retained a corner at vertex {vertex_index}"
                            );
                        }
                    }
                    for vertex_index in 0..source.curves().len() {
                        if corner_orientation(source, vertex_index).unwrap().is_none() {
                            continue;
                        }
                        let original_vertex = source.curves()[vertex_index].start();
                        if operation == CornerOperation::Chamfer {
                            let corner = original_vertex.coordinates().unwrap();
                            let squared_setback = &amount * &amount;
                            assert!(edited.curves().iter().any(|curve| matches!(
                                curve.geometry(), Some(CurveGeometry2::Line(line))
                                    if corner.distance_squared(line.start()) == squared_setback
                                        && corner.distance_squared(line.end()) == squared_setback
                            )), "missing chord at boundary {boundary_index} vertex {vertex_index}");
                        }
                        assert!(
                            edited.curves().iter().all(|curve| {
                                curve.start() != original_vertex && curve.end() != original_vertex
                            }),
                            "{operation:?} left boundary {boundary_index} vertex {vertex_index} untrimmed"
                        );
                    }
                }
            }
        }
    }

    /// The finite corner display must give back the original mixed-family edges
    /// and the exact even-odd filled set when reused by another operation.
    #[test]
    fn corner_display_preserves_paths_and_region() {
        let mut scene = CornerScene::new(CornerOperation::Fillet, 1.0);
        let source_paths = curve_region_paths().unwrap();
        for (wire, path) in scene
            .source_display
            .materials
            .iter()
            .chain(&scene.source_display.holes)
            .zip(&source_paths)
        {
            assert_eq!(
                wire.to_curve_path().unwrap().curves().len(),
                path.curves().len()
            );
            assert_eq!(wire.to_curve_path().unwrap(), *path);
        }
        assert_eq!(
            scene.source_display.to_curve_region().unwrap(),
            scene.source_region
        );
        scene.refresh_result();
        assert_eq!(
            scene
                .result_display
                .as_ref()
                .unwrap()
                .to_curve_region()
                .unwrap(),
            *scene.result_region.as_ref().unwrap()
        );
    }

    /// Closed projection repeats its first point. A cyclic editor wire
    /// should supply that closing edge exactly once after reauthoring.
    #[test]
    fn sampled_corner_loops_reopen_as_cyclic_wires() {
        for path in curve_region_paths().unwrap() {
            let wire = sample_path(&path).unwrap();
            assert_eq!(wire.to_curve_path().unwrap(), path);
            wire.validate_editor_record(true).unwrap();
            assert_ne!(wire.vertex_data.first(), wire.vertex_data.last());
        }
    }

    /// A failed recomputation must remove both outputs from the previous amount.
    #[test]
    fn failed_corner_refresh_clears_previous_geometry() {
        let mut scene = CornerScene::new(CornerOperation::Chamfer, 1.0);
        scene.refresh_result();
        assert!(scene.result_display.is_some());
        scene.amount = f64::NAN;
        scene.refresh_result();
        assert!(scene.last_error.is_some());
        assert!(scene.result_region.is_none() && scene.result_display.is_none());
    }

    /// Check the exact indices of the two smooth neighbors of each circular arc.
    #[test]
    fn only_the_intended_arc_joins_are_smooth() {
        let paths = curve_region_paths().unwrap();
        for (boundary_index, path) in paths.iter().enumerate() {
            let expected_smooth = if boundary_index == 0 {
                vec![0, 1, 8, 9]
            } else {
                vec![0, 1]
            };
            for vertex_index in 0..path.curves().len() {
                let is_smooth = corner_orientation(path, vertex_index)
                    .unwrap_or_else(|error| {
                        panic!("boundary {boundary_index} vertex {vertex_index}: {error}")
                    })
                    .is_none();
                assert_eq!(
                    is_smooth,
                    expected_smooth.contains(&vertex_index),
                    "unexpected smooth/corner classification at boundary {boundary_index} vertex {vertex_index}"
                );
            }
        }
    }
}
