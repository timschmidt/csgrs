//! Shape summaries only; no coordinate, coefficient or geometry construction.

use super::*;

/// Measure selection dependency paths independently of the nesting of the JSON text.
mod dependency_depth;
use dependency_depth::Parameter;

/// Length of an array whose element payloads can be skipped during structural admission.
pub(super) struct Count(
    /// Number of entries, including malformed scalar or index payloads.
    pub(super) usize,
);
impl<'de> Deserialize<'de> for Count {
    /// Count entries without decoding their scalar or reference values.
    fn deserialize<D: Deserializer<'de>>(decoder: D) -> Result<Self, D::Error> {
        /// Count entries in an arbitrary JSON sequence.
        struct Counter;
        impl<'de> Visitor<'de> for Counter {
            /// Array length passed to the enclosing record.
            type Value = Count;
            /// Describe the required array shape.
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("an array")
            }
            /// Count entries without decoding their scalar or reference values.
            fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Count, A::Error> {
                let mut count = 0;
                while seq.next_element::<IgnoredAny>()?.is_some() {
                    count += 1;
                }
                Ok(Count(count))
            }
        }
        decoder.deserialize_seq(Counter)
    }
}
impl Record for Count {
    /// Charge a shell’s face list against the shared topology allowance.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E> {
        budget.topology(self.0)
    }
}

/// Shape of a potentially ragged control grid or bivariate coefficient array.
pub(super) struct Rows {
    /// Number of row headers, including empty rows.
    rows: usize,
    /// Largest stored row width before any polynomial normalization.
    columns: usize,
    /// Total entries across all rows, excluding their headers.
    elements: usize,
}
impl<'de> Deserialize<'de> for Rows {
    /// Summarize the row count, widest row and total entries in one pass.
    fn deserialize<D: Deserializer<'de>>(decoder: D) -> Result<Self, D::Error> {
        /// Combine the summaries of successive rows.
        struct Counter;
        impl<'de> Visitor<'de> for Counter {
            /// Dimensions and storage of the lattice.
            type Value = Rows;
            /// Describe the expected nested control array.
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("a control lattice")
            }
            /// Summarize the row count, widest row and total entries in one pass.
            fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Rows, A::Error> {
                let mut result = Rows {
                    rows: 0,
                    columns: 0,
                    elements: 0,
                };
                while let Some(Count(count)) = seq.next_element()? {
                    result.rows += 1;
                    result.columns = result.columns.max(count);
                    result.elements += count;
                }
                Ok(result)
            }
        }
        decoder.deserialize_seq(Counter)
    }
}
impl Rows {
    /// Charge one entry per row header in addition to its contents, even when every row is
    /// empty.
    fn entries(&self) -> usize {
        self.rows + self.elements
    }
}

/// Origin of a rotation or translation. An image here embeds its generating geometry inline.
#[derive(Deserialize)]
pub(super) enum SpatialPoint {
    /// The origin record already covers the fixed coordinate triple.
    Coordinates(
        /// Skipped x, y and z payload.
        IgnoredAny,
    ),
    /// Charge the embedded spatial carrier separately from the origin.
    CurveImage {
        /// Inline source whose own nested records and control arrays also count.
        source: Box<Curve>,
    },
    /// Charge the surface and the parameter point used to evaluate it.
    SurfaceImage(
        /// Nested surface evaluation summary.
        SurfacePoint,
    ),
}

impl Record for SpatialPoint {
    /// Charge an image’s embedded geometry, including an inline spatial curve.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E> {
        match self {
            Self::Coordinates(_) => Ok(()),
            Self::CurveImage { source } => {
                budget.record()?;
                source.admit(budget)
            }
            Self::SurfaceImage(point) => point.admit(budget),
        }
    }
}

/// Structural cost of evaluating a surface at a joint planar point.
#[derive(Deserialize)]
pub(super) struct SurfacePoint {
    /// Embedded surface, including the profile or grid where applicable.
    source: Box<Surface>,
    /// UV construction or shared point reference evaluated on that surface.
    parameter: Box<PlanarPoint>,
}

impl Record for SurfacePoint {
    /// Count the source surface and the UV point as separate records, then charge their
    /// contents.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E> {
        budget.record()?;
        self.source.admit(budget)?;
        budget.record()?;
        self.parameter.admit(budget)
    }
}

/// Top-level vertex summary. Only a surface image embeds additional geometry here.
#[derive(Deserialize)]
pub(super) enum Vertex {
    /// Fixed-size represented point.
    Coordinates(
        /// Skipped coordinate triple.
        IgnoredAny,
    ),
    /// The generating curve is counted in the model or detached source table.
    CurveImage(
        /// Reference and parameter checked during decoding and replay.
        IgnoredAny,
    ),
    /// A vertex evaluated on an inline surface.
    SurfaceImage(
        /// Surface and planar selector to charge.
        SurfacePoint,
    ),
}

impl Record for Vertex {
    /// Descend into surface images. Curve-image vertices use carriers already charged in
    /// other tables.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E> {
        match self {
            Self::Coordinates(_) | Self::CurveImage(_) => Ok(()),
            Self::SurfaceImage(point) => point.admit(budget),
        }
    }
}

/// Spatial curve metadata needed to charge stored degree, arrays and nested geometry before
/// decoding any coordinates.
#[derive(Deserialize)]
pub(super) enum Curve {
    /// A transformed curve includes its original carrier.
    AffineImage {
        /// Embedded curve charged recursively before applying the transform.
        source: Box<Curve>,
    },
    /// An orbit retains its zero-angle point.
    Rotation {
        /// Represented or generated point rotated about the axis.
        origin: SpatialPoint,
    },
    /// A straight sweep retains its initial point.
    Translation {
        /// Represented or generated point displaced by the sweep.
        origin: SpatialPoint,
    },
    /// A spatial lift of a planar curve.
    PlanarImage {
        /// UV support and its own restrictions or selected dependencies.
        source: Box<Pcurve>,
    },
    /// A spatial lift through a rational Bézier surface.
    TensorImage {
        /// UV support evaluated on the embedded tensor.
        source: Box<Pcurve>,
        /// Grid extents determine both Bézier degrees.
        control_points: Rows,
        /// Weight grid charged independently of control-grid validity.
        weights: Rows,
    },
    /// A segment has fixed-size endpoints.
    Line(
        /// Skipped spatial endpoints.
        IgnoredAny,
    ),
    /// Circular and elliptic arcs use fixed-size frames and parameter fields.
    EllipseArc(
        /// Skipped analytic arc data.
        IgnoredAny,
    ),
    /// Univariate rational controls determine the stored degree.
    RationalBezier {
        /// Number of Cartesian controls, including both endpoints.
        control_points: Count,
        /// Number of stored weights, even if it differs from the control count.
        weights: Count,
    },
    /// A spatial spline declares its own degree.
    Nurbs {
        /// Stored degree checked independently of array lengths.
        degree: usize,
        /// Number of spatial control points.
        control_points: Count,
        /// Number of weights stored alongside the controls.
        weights: Count,
        /// Number of knot entries including multiplicities.
        knots: Count,
    },
}
impl Record for Curve {
    /// Charge nested carriers, origin points, stored degrees and variable arrays according to
    /// the spatial family.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E> {
        match self {
            Self::AffineImage { source } => {
                budget.record()?;
                source.admit(budget)
            }
            Self::Rotation { origin } | Self::Translation { origin } => {
                budget.record()?;
                origin.admit(budget)
            }
            Self::PlanarImage { source } => {
                budget.record()?;
                source.admit(budget)
            }
            Self::TensorImage {
                source,
                control_points,
                weights,
            } => {
                budget.record()?;
                budget.degree(control_points.rows.saturating_sub(1))?;
                budget.degree(control_points.columns.saturating_sub(1))?;
                budget.geometry(control_points.entries() + weights.entries())?;
                source.admit(budget)
            }
            Self::Line(_) | Self::EllipseArc(_) => Ok(()),
            Self::RationalBezier {
                control_points,
                weights,
            } => {
                budget.degree(control_points.0.saturating_sub(1))?;
                budget.geometry(control_points.0 + weights.0)
            }
            Self::Nurbs {
                degree,
                control_points,
                weights,
                knots,
            } => {
                budget.degree(degree)?;
                budget.geometry(control_points.0 + weights.0 + knots.0)
            }
        }
    }
}

/// Planar curve summary for the pcurve arena, retained sources and nested point recipes.
/// Optional range metadata exposes selected dependencies without decoding scalar values.
#[derive(Deserialize)]
pub(super) enum Pcurve {
    /// A native fidelity graph carries its own structural costs.
    ParallelFidelity {
        /// Inspected graph sizes, degree and dependency depth.
        definition: NativeFidelityShape,
        /// Requested subdivision depth for replay of the fidelity proof.
        verification_depth: usize,
    },
    /// A previously charged chord definition.
    ChordReference(
        /// Selection table index used in dependency paths.
        usize,
    ),
    /// A selected polynomial arc with a sequence of rational images.
    PolynomialBranch {
        /// Image count, maximum axis degree and total coefficient storage.
        maps: RationalMaps,
        #[serde(default)]
        /// Trim parameters whose selected references can extend a construction path.
        range: Option<[Parameter; 2]>,
    },
    /// A segment whose endpoints have independent point recipes.
    Chord {
        /// First endpoint, charged as a point record.
        start: Box<PlanarPoint>,
        /// Final endpoint, charged even if it shares a definition with the first.
        end: Box<PlanarPoint>,
    },
    /// A degree-two polynomial curve.
    QuadraticBezier(
        /// Number of stored controls to charge.
        Count,
    ),
    /// A degree-three polynomial curve.
    CubicBezier(
        /// Number of stored controls to charge.
        Count,
    ),
    /// A signed normal offset retaining a Bézier source.
    AnalyticParallel {
        /// Embedded polynomial or rational support.
        source: ParallelSource,
        #[serde(default)]
        /// Source parameter dependencies of the retained parallel.
        range: Option<[Parameter; 2]>,
    },
    /// A restriction whose support has a separate source record.
    SourceRange {
        #[serde(default)]
        /// Selected dependencies of both trim endpoints when present.
        range: Option<[Parameter; 2]>,
    },
    /// A fixed-size planar segment.
    Line(
        /// Skipped endpoint pair.
        IgnoredAny,
    ),
    /// A fixed-size center, endpoint pair and traversal flag.
    CircularArc(
        /// Skipped analytic arc data.
        IgnoredAny,
    ),
    /// A rational span with degree inferred from the control count.
    RationalBezier {
        /// Number of weighted control triples including controls at infinity.
        homogeneous_controls: Count,
    },
    /// A degree-two span with separate Cartesian controls and weights.
    RationalQuadraticBezier {
        /// Number of planar controls.
        control_points: Count,
        /// Number of stored control weights.
        weights: Count,
    },
    /// A planar spline with a declared degree and optional periodicity.
    Nurbs {
        /// Stored degree checked before rebuilding the spline.
        degree: usize,
        /// Number of homogeneous triples in the control sequence.
        homogeneous_controls: Count,
        /// Number of knot entries including multiplicities.
        knots: Count,
    },
}

/// Inspect a native parallel fidelity definition with its text length as
/// the byte ceiling. Keep the result until the enclosing record has access
/// to the archive budget, including when it first needs a dependency depth.
pub(super) struct NativeFidelityShape(
    /// Structural charges or the original failure, before geometric proof replay.
    Result<hypercurve::NativeParallelFidelityShape2, hypercurve::SvgError>,
);
impl<'de> Deserialize<'de> for NativeFidelityShape {
    /// Inspect the string directly. Only JSON decoding errors belong to Serde.
    fn deserialize<D: Deserializer<'de>>(decoder: D) -> Result<Self, D::Error> {
        /// Borrow unescaped text from the archive or unquoted text from Serde.
        struct Inspect;
        impl Visitor<'_> for Inspect {
            /// Retain the inspector result without keeping a copy of the string.
            type Value = NativeFidelityShape;
            /// Identify the expected JSON field type.
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("a native fidelity definition string")
            }
            /// Measure the native graph once, even when a point depends on it.
            fn visit_str<E: Error>(self, definition: &str) -> Result<Self::Value, E> {
                Ok(NativeFidelityShape(
                    hypercurve::Curve2::inspect_native_parallel_fidelity_definition(
                        definition,
                        definition.len(),
                    ),
                ))
            }
        }
        decoder.deserialize_str(Inspect)
    }
}
impl Record for Pcurve {
    /// Apply the family-specific record, degree, storage, verification and graph-depth
    /// checks.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E> {
        match self {
            Self::ParallelFidelity {
                definition,
                verification_depth,
            } => {
                let shape = definition
                    .0
                    .map_err(|cause| budget.native_error::<E>(cause))?;
                for _ in 0..shape.records {
                    budget.record()?;
                }
                budget.degree(shape.degree)?;
                budget.geometry(shape.geometry_elements)?;
                budget.solver_steps(verification_depth)?;
                budget.check(
                    ArchiveResource::DependencyDepth,
                    shape.dependency_depth,
                    budget.limits.dependency_depth,
                )
            }
            Self::ChordReference(_) => Ok(()),
            Self::PolynomialBranch { maps, .. } => maps.admit(budget),
            Self::Chord { start, end } => {
                budget.record()?;
                start.admit(budget)?;
                budget.record()?;
                end.admit(budget)
            }
            Self::QuadraticBezier(count) => {
                budget.degree(2)?;
                budget.geometry(count.0)
            }
            Self::CubicBezier(count) => {
                budget.degree(3)?;
                budget.geometry(count.0)
            }
            Self::AnalyticParallel { source, .. } => {
                budget.record()?;
                source.admit(budget)
            }
            Self::SourceRange { .. } | Self::Line(_) | Self::CircularArc(_) => Ok(()),
            Self::RationalBezier {
                homogeneous_controls,
            } => {
                budget.degree(homogeneous_controls.0.saturating_sub(1))?;
                budget.geometry(homogeneous_controls.0)
            }
            Self::RationalQuadraticBezier {
                control_points,
                weights,
            } => {
                budget.degree(2)?;
                budget.geometry(control_points.0 + weights.0)
            }
            Self::Nurbs {
                degree,
                homogeneous_controls,
                knots,
            } => {
                budget.degree(degree)?;
                budget.geometry(homogeneous_controls.0 + knots.0)
            }
        }
    }
}

/// Costs of a shared algebraic zero set before rebuilding its topology.
#[derive(Deserialize)]
pub(super) struct PolynomialSource {
    /// Bivariate power table with both axis extents and all row headers.
    equation: Rows,
    /// Requested limits for projection, separation and construction of fibers.
    construction: PolynomialConstruction,
    /// Fiber solver controls used by later branch evaluations.
    evaluation: FiberControls,
}

/// Declared ceilings for polynomial decomposition, each compared separately with the caller’s
/// limits.
#[derive(Deserialize)]
struct PolynomialConstruction {
    /// Maximum permitted degree along either input axis.
    max_axis_degree: usize,
    /// Upper bound on projection and combined event-polynomial degree.
    max_projection_degree: usize,
    /// Limit on each separation or strip search.
    max_refinement_rounds: usize,
    /// Root isolation settings used during decomposition.
    fiber: FiberControls,
}

/// Declared dyadic isolation and refinement limits on a polynomial fiber.
#[derive(Deserialize)]
struct FiberControls {
    /// Deepest allowed subdivision during root separation.
    max_subdivision_depth: usize,
    /// Additional requested refinements of an isolated root.
    refinement_steps: usize,
}

impl FiberControls {
    /// Check the two solver controls independently against the per-control ceiling.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E> {
        budget.solver_steps(self.max_subdivision_depth)?;
        budget.solver_steps(self.refinement_steps)
    }
}

impl Record for PolynomialSource {
    /// Check equation size and both stored and requested degrees, then the construction and
    /// evaluation controls.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E> {
        budget.degree(self.equation.rows.saturating_sub(1))?;
        budget.degree(self.equation.columns.saturating_sub(1))?;
        budget.geometry(self.equation.entries())?;
        budget.degree(self.construction.max_axis_degree)?;
        budget.degree(self.construction.max_projection_degree)?;
        budget.solver_steps(self.construction.max_refinement_rounds)?;
        self.construction.fiber.admit(budget)?;
        self.evaluation.admit(budget)
    }
}

/// Source controls of a normal parallel, charged by their stored family.
#[derive(Deserialize)]
pub(super) enum ParallelSource {
    /// Degree-two source.
    Quadratic(
        /// Number of planar controls.
        Count,
    ),
    /// Degree-three source.
    Cubic(
        /// Number of planar controls.
        Count,
    ),
    /// Rational span with degree inferred from its homogeneous controls.
    Rational {
        /// Number of weighted triples, including controls with zero weight.
        homogeneous_controls: Count,
    },
}
impl Record for ParallelSource {
    /// Check the source degree and accumulate its control count.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E> {
        let (degree, count) = match self {
            Self::Quadratic(count) => (2, count.0),
            Self::Cubic(count) => (3, count.0),
            Self::Rational {
                homogeneous_controls,
            } => (
                homogeneous_controls.0.saturating_sub(1),
                homogeneous_controls.0,
            ),
        };
        budget.degree(degree)?;
        budget.geometry(count)
    }
}

/// Surface metadata distinguishing fixed analytic records, inline sweep profiles and variable
/// control lattices.
#[derive(Deserialize)]
pub(super) enum Surface {
    /// Fixed-size planar frame.
    Plane(
        /// Skipped origin and basis.
        IgnoredAny,
    ),
    /// Fixed-size circular cylinder.
    Cylinder(
        /// Skipped frame and radius.
        IgnoredAny,
    ),
    /// Fixed-size spherical support.
    Sphere(
        /// Skipped center, axes and radius.
        IgnoredAny,
    ),
    /// Fixed-size conical support.
    Cone(
        /// Skipped apex, axes and semi-angle.
        IgnoredAny,
    ),
    /// Fixed-size toroidal support.
    Torus(
        /// Skipped frame and both radii.
        IgnoredAny,
    ),
    /// A linear sweep with a nested curve record.
    Extrusion {
        /// Generating spatial curve, charged in full.
        profile: Curve,
    },
    /// A rotational sweep with a nested curve record.
    Revolution {
        /// Generating spatial curve before rotation.
        profile: Curve,
    },
    /// A tensor whose stored extents determine the two degrees.
    RationalBezier {
        /// Spatial control lattice including empty rows.
        control_points: Rows,
        /// Weight lattice charged independently of its shape agreement.
        weights: Rows,
    },
    /// A spline surface with separately declared degrees.
    Nurbs {
        /// Degree along the first chart axis.
        u_degree: usize,
        /// Degree along the second chart axis.
        v_degree: usize,
        /// Spatial control lattice charged by rows and entries.
        control_points: Rows,
        /// Independently charged weight lattice.
        weights: Rows,
        /// Knot entries along the first axis.
        u_knots: Count,
        /// Knot entries along the second axis.
        v_knots: Count,
    },
}
impl Record for Surface {
    /// Charge inline profiles or check both tensor degrees and all variable arrays.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E> {
        match self {
            Self::Plane(_)
            | Self::Cylinder(_)
            | Self::Sphere(_)
            | Self::Cone(_)
            | Self::Torus(_) => Ok(()),
            Self::Extrusion { profile } | Self::Revolution { profile } => {
                budget.record()?;
                profile.admit(budget)
            }
            Self::RationalBezier {
                control_points,
                weights,
            } => {
                budget.degree(control_points.rows.saturating_sub(1))?;
                budget.degree(control_points.columns.saturating_sub(1))?;
                budget.geometry(control_points.entries() + weights.entries())
            }
            Self::Nurbs {
                u_degree,
                v_degree,
                control_points,
                weights,
                u_knots,
                v_knots,
            } => {
                budget.degree(u_degree)?;
                budget.degree(v_degree)?;
                budget
                    .geometry(control_points.entries() + weights.entries() + u_knots.0 + v_knots.0)
            }
        }
    }
}

/// One ordered graph entry. Its longest dependency path is checked before charging nested
/// definitions and variable arrays.
#[derive(Deserialize)]
pub(super) enum Selection {
    /// A shared point occupying the current graph slot.
    PlanarPoint(
        /// Point construction or earlier point reference.
        Box<PlanarPoint>,
    ),
    /// A shared segment supported by two point recipes.
    Chord(
        /// Start and end, each charged as a separate record.
        Box<[PlanarPoint; 2]>,
    ),
    /// A parameter recovered by locating a point on an earlier chord.
    PointOnChord {
        /// Index used for dependency depth when available.
        chord: dependency_depth::Index,
        /// Planar query whose own dependencies also contribute.
        point: Box<PlanarPoint>,
    },
    /// A quotient of bivariate expressions over a joint point.
    RationalForm {
        /// Point supplying the variables of both expressions.
        point: Box<PlanarPoint>,
        /// Coefficient extents and row storage of the dividend.
        numerator: Rows,
        /// Original divisor table, counted before cancellation.
        denominator: Rows,
    },
    /// An affine scalar query with a fixed number of coefficients.
    AffineForm {
        /// Joint point supplying the coordinates.
        point: Box<PlanarPoint>,
    },
    /// A root of a univariate polynomial with represented coefficients.
    Root {
        /// Stored coefficient count, including trailing zeros.
        polynomial: Count,
    },
    /// A projective image of an earlier root.
    Image {
        #[serde(default)]
        /// Optional index for measuring depth. Full decoding requires the root field.
        root: Option<dependency_depth::Index>,
    },
}
impl Record for Selection {
    /// Record the dependency depth for later entries and charge this definition’s nested
    /// records and coefficients.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E> {
        let depth = self
            .dependency_depth(&budget.dependency_depths)
            .map_err(|cause| budget.native_error::<E>(cause.clone()))?;
        budget.check(
            ArchiveResource::DependencyDepth,
            depth,
            budget.limits.dependency_depth,
        )?;
        budget.dependency_depths.push(depth);
        match self {
            Self::PlanarPoint(point) => point.admit(budget)?,
            Self::Chord(points) => {
                for point in *points {
                    budget.record()?;
                    point.admit(budget)?;
                }
            }
            Self::Root { polynomial } => {
                budget.degree(polynomial.0.saturating_sub(1))?;
                budget.geometry(polynomial.0)?;
            }
            Self::RationalForm {
                point,
                numerator,
                denominator,
            } => {
                budget.record()?;
                point.admit(budget)?;
                for polynomial in [numerator, denominator] {
                    budget.degree(polynomial.rows.saturating_sub(1))?;
                    budget.degree(polynomial.columns.saturating_sub(1))?;
                    budget.geometry(polynomial.entries())?;
                }
            }
            Self::AffineForm { point } | Self::PointOnChord { point, .. } => {
                budget.record()?;
                point.admit(budget)?;
            }
            Self::Image { .. } => {}
        }
        Ok(())
    }
}

/// Accumulate a polynomial branch’s rational image chain while retaining only totals.
pub(super) struct RationalMaps {
    /// Number of maps to charge as separate records.
    count: usize,
    /// Maximum stored axis degree of any numerator or denominator.
    degree: usize,
    /// Sum of all coefficient counts and row headers.
    elements: usize,
}
impl<'de> Deserialize<'de> for RationalMaps {
    /// Visit each map and accumulate the greatest degree and total storage across all three
    /// tables.
    fn deserialize<D: Deserializer<'de>>(decoder: D) -> Result<Self, D::Error> {
        /// Accumulate charges without retaining the full image chain.
        struct Counter;
        impl<'de> Visitor<'de> for Counter {
            /// Aggregate charges for the image chain.
            type Value = RationalMaps;
            /// Describe the required map sequence.
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("an array of rational maps")
            }
            /// Visit each map and accumulate the greatest degree and total storage across all
            /// three tables.
            fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Self::Value, A::Error> {
                let mut summary = RationalMaps {
                    count: 0,
                    degree: 0,
                    elements: 0,
                };
                while let Some(map) = seq.next_element::<RationalMap>()? {
                    summary.count += 1;
                    for polynomial in map.numerators.into_iter().chain([map.denominator]) {
                        summary.degree = summary
                            .degree
                            .max(polynomial.rows.saturating_sub(1))
                            .max(polynomial.columns.saturating_sub(1));
                        summary.elements += polynomial.entries();
                    }
                }
                Ok(summary)
            }
        }
        decoder.deserialize_seq(Counter)
    }
}
impl Record for RationalMaps {
    /// Charge each map record, the largest axis degree and the aggregate table storage.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E> {
        for _ in 0..self.count {
            budget.record()?;
        }
        budget.degree(self.degree)?;
        budget.geometry(self.elements)
    }
}

/// Structural cost of one bivariate map with two outputs and a shared divisor.
#[derive(Deserialize)]
pub(super) struct RationalMap {
    /// Coefficient tables for the horizontal and vertical outputs.
    numerators: [Rows; 2],
    /// Common denominator charged once for both outputs.
    denominator: Rows,
}
impl Record for RationalMap {
    /// Check both axis degrees and charge every row and coefficient for all three
    /// polynomials.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E> {
        for polynomial in self.numerators.into_iter().chain([self.denominator]) {
            budget.degree(polynomial.rows.saturating_sub(1))?;
            budget.degree(polynomial.columns.saturating_sub(1))?;
            budget.geometry(polynomial.entries())?;
        }
        Ok(())
    }
}

/// Dependencies and storage of a planar point recipe. The caller accounts for the point
/// record itself, including a reference occurrence.
#[derive(Deserialize)]
pub(super) enum PlanarPoint {
    /// Reuse the depth of a shared definition.
    Reference(
        /// Earlier selection slot.
        usize,
    ),
    /// Assemble two coordinates from separate rational queries.
    RationalQueryPair {
        /// Source point for each output coordinate.
        sources: Box<[PlanarPoint; 2]>,
        /// Bivariate numerator table for each query.
        numerators: [Rows; 2],
        /// Independently guarded divisor tables.
        denominators: [Rows; 2],
    },
    /// Evaluate a rational map at one source.
    RationalImage {
        /// Point shared by the coordinate expressions.
        source: Box<PlanarPoint>,
        /// Tables for both numerators and their common denominator.
        map: RationalMap,
    },
    /// Fixed-size planar coordinates.
    Coordinates(
        /// Skipped x and y values.
        IgnoredAny,
    ),
    /// Select a zero of a polynomial whose coefficients can themselves depend on prior
    /// selections.
    SelectedPolynomialRoot {
        /// Parameter metadata in ascending power order, retained to find the deepest
        /// dependency.
        coefficients: Vec<Parameter>,
    },
    /// Select an ordinate on a polynomial fiber.
    PolynomialFiber {
        /// Bivariate coefficient shape before specialization.
        equation: Rows,
        #[serde(default)]
        /// Dependency of the abscissa when present.
        parameter: Option<Parameter>,
    },
    /// Evaluate a rational Bézier source.
    Rational {
        /// Number of weighted triples determining the stored degree.
        homogeneous_controls: Count,
        #[serde(default)]
        /// Selected dependency of the evaluation input.
        parameter: Option<Parameter>,
    },
    /// Evaluate two rational functions with the same parameter and denominator.
    RationalExpression {
        /// Number of coefficients in the horizontal numerator.
        x_numerator: Count,
        /// Number of coefficients in the vertical numerator.
        y_numerator: Count,
        /// Number of coefficients in the original shared divisor.
        denominator: Count,
        #[serde(default)]
        /// Dependency of the common input.
        parameter: Option<Parameter>,
    },
    /// Evaluate a normal parallel on a retained Bézier support.
    Parallel {
        /// Embedded source charged separately from the point.
        source: ParallelSource,
        #[serde(default)]
        /// Selected dependency of the source evaluation.
        parameter: Option<Parameter>,
    },
    /// Apply a fixed-size similarity to a planar point.
    Similarity {
        /// Input point before the transformation.
        source: Box<PlanarPoint>,
    },
    /// Intersect two supports determined by four points.
    SupportingLineIntersection {
        /// Pair defining the first line.
        first: Box<[PlanarPoint; 2]>,
        /// Pair defining the second line.
        second: Box<[PlanarPoint; 2]>,
    },
    /// Move in the frame of a retained straight support.
    ChordDisplacement {
        /// Planar curve defining the displacement frame.
        source: Box<Pcurve>,
        /// Additional origin when neither implicit endpoint is used.
        origin: Option<Box<PlanarPoint>>,
    },
}
impl Record for PlanarPoint {
    /// Charge nested inputs and variable control or polynomial arrays. Previously admitted
    /// references add no repeated source payload.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E> {
        match self {
            Self::Reference(_) => Ok(()),
            Self::RationalQueryPair {
                sources,
                numerators,
                denominators,
            } => {
                for source in *sources {
                    budget.record()?;
                    source.admit(budget)?;
                }
                for polynomial in numerators.into_iter().chain(denominators) {
                    budget.degree(polynomial.rows.saturating_sub(1))?;
                    budget.degree(polynomial.columns.saturating_sub(1))?;
                    budget.geometry(polynomial.entries())?;
                }
                Ok(())
            }
            Self::RationalImage { source, map } => {
                budget.record()?;
                source.admit(budget)?;
                map.admit(budget)
            }
            Self::Coordinates(_) => Ok(()),
            Self::SelectedPolynomialRoot { coefficients } => {
                // Source queries are admitted once in the selected-parameter DAG.
                budget.degree(coefficients.len().saturating_sub(1))?;
                budget.geometry(coefficients.len())
            }
            Self::PolynomialFiber { equation, .. } => {
                budget.degree(equation.rows.saturating_sub(1))?;
                budget.degree(equation.columns.saturating_sub(1))?;
                budget.geometry(equation.entries())
            }
            Self::Rational {
                homogeneous_controls,
                ..
            } => {
                budget.degree(homogeneous_controls.0.saturating_sub(1))?;
                budget.geometry(homogeneous_controls.0)
            }
            Self::RationalExpression {
                x_numerator,
                y_numerator,
                denominator,
                ..
            } => {
                for count in [x_numerator.0, y_numerator.0, denominator.0] {
                    budget.degree(count.saturating_sub(1))?;
                    budget.geometry(count)?;
                }
                Ok(())
            }
            Self::Parallel { source, .. } => {
                budget.record()?;
                source.admit(budget)
            }
            Self::Similarity { source } => {
                budget.record()?;
                source.admit(budget)
            }
            Self::SupportingLineIntersection { first, second } => {
                for point in (*first).into_iter().chain(*second) {
                    budget.record()?;
                    point.admit(budget)?;
                }
                Ok(())
            }
            Self::ChordDisplacement { source, origin } => {
                budget.record()?;
                source.admit(budget)?;
                if let Some(origin) = origin {
                    budget.record()?;
                    origin.admit(budget)?;
                }
                Ok(())
            }
        }
    }
}

/// Variable topology cost of a wire record.
#[derive(Deserialize)]
pub(super) struct Wire {
    /// Ordered edge-use indices in the wire.
    edge_uses: Count,
}
/// Variable topology cost of a face record.
#[derive(Deserialize)]
pub(super) struct Face {
    /// Inner wire references excluding the fixed outer slot.
    inner: Count,
}
/// Variable topology cost of a solid record.
#[derive(Deserialize)]
pub(super) struct Solid {
    /// Void shell references excluding the fixed outer shell.
    voids: Count,
}
impl Record for Wire {
    /// Charge every directed edge occurrence in the wire.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E> {
        budget.topology(self.edge_uses.0)
    }
}
impl Record for Face {
    /// Charge the variable list of inner boundaries.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E> {
        budget.topology(self.inner.0)
    }
}
impl Record for Solid {
    /// Charge each void shell reference.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E> {
        budget.topology(self.voids.0)
    }
}
