//! Canonical exact 3D curves and parameterized surfaces.

use std::cmp::Ordering;
use std::sync::{Arc, OnceLock};

use hypercurve::{
    CircularArc2, Classification, Contour2, Curve2, CurveFamily2, CurveGeometry2, CurveRegion2,
    LineSeg2, Point2 as CurvePoint2, RationalBezier2, Segment2,
};
use hyperlattice::{Aabb, Matrix4, Point2, Point3, Real, Vector2, Vector3};
use hyperlimit::{PredicateOutcome, compare_reals, point3_equal};

use crate::error::{GeometryError, GeometryResult};
use crate::{Parameter, ParameterRange};

mod affine_image;
mod analytic;
mod angle;
/// Branch choice for analytic directions and periodic surface parameters.
pub(crate) use angle::AngleChart;
mod axial_lines;
mod cone_atlas;
mod conical_revolution;
mod curve_curve;
mod curve_extrusion;
mod curve_implicit;
mod curve_plane;
mod curve_revolution;
mod curve_tensor_image;
mod cylinder_atlas;
mod implicit_tensor;
#[cfg(feature = "interval-ranges")]
pub mod interval_ranges;
mod line_tensor;
mod location;
mod parameter_components;
mod pcurve;
mod periodic_charts;
mod planar_image;
mod sweep_progress;
/// Distinguish affine section progress from strictly positive nonlinear progress.
pub(crate) use sweep_progress::SweepProgress;
/// Recover normalized scalar controls when the entire sweep follows a segment monotonically.
pub(crate) use sweep_progress::certified_straight_sweep_image;
/// Certify a strictly positive section derivative over the closed path interval.
pub(crate) use sweep_progress::certified_sweep_progress;
/// Prove positive orientation and integrate a uniform-weight sweep's relative area.
pub(crate) use sweep_progress::polynomial_sweep_area_integral;
/// Check the sign of one interpolated corner turn on a complete loft span.
pub(crate) use sweep_progress::positive_loft_turn;
mod plane_tensor;
mod planes;
mod point;
mod rotation;
#[cfg(test)]
mod selected_pcurves;
mod spline;
mod surface_point;
mod tensor_graph;
/// Carry the oriented UV boundary piece used by tensor graph integration.
pub(crate) use tensor_graph::GraphTrim;
/// Recognize a circular image under a similarity for measurement in its current chart.
pub(crate) use tensor_graph::circular_arc_of;
/// Recover polynomial coordinates and directed bounds for integration of a graph branch.
pub(crate) use tensor_graph::polynomial_graph_piece;
/// Retain the source circle and its affine map when the image need not be circular.
pub(crate) use tensor_graph::source_circular_arc;
mod tensor_image;
mod tensor_image_location;
/// Recover scalar coordinates only after certifying the candidates against the selected point.
pub(crate) use tensor_image::certified_scalar_point;
mod torus_atlas;
mod transform;
mod translation;
mod vector;
/// Keep the original spatial curve and its composed affine transform for replay.
pub(crate) use affine_image::AffineCurve3;
/// Nested affine images compose their matrices while preserving the original parameter chart.
pub use affine_image::AffineCurveGeometry;
/// Reversal changes the angular traversal while leaving the radius unchanged.
pub use analytic::CircularArcGeometry;
/// The second coordinate measures slant distance from the apex.
pub use analytic::ConeGeometry;
/// The axial coordinate is a signed length along the frame axis.
pub use analytic::CylinderGeometry;
/// The two periodic parameters describe the major and minor circles.
pub use analytic::TorusGeometry;
/// Identify a generator half by its position relative to the apex parameter.
pub use conical_revolution::ConeBranch;
/// Recover the cone relation of a line revolution before selecting either branch.
pub use conical_revolution::ConicalRevolution;
/// The chart converts both longitude and generator position to native cone coordinates.
pub use conical_revolution::ConicalRevolutionChart;
/// Distinguish disjoint curves, isolated parameter pairs, overlaps and mixed results.
pub use curve_curve::CurveCurveIntersection;
/// The map can be nonlinear even when the two parameter ranges have identical bounds.
pub use curve_curve::CurveCurveOverlap;
/// Distinct parameter pairs can identify the same spatial point on a self-intersecting curve.
pub use curve_curve::CurveCurvePoint;
use curve_plane::{
    intersect_nurbs_plane, intersect_planar_image_plane, intersect_rational_bezier_plane,
};
use location::{
    locate_ellipse_arc_parameters, locate_line_parameter, locate_nurbs_parameters,
    locate_rational_bezier_parameters,
};
/// Store the UV curve, its plane frame and the map from spatial to planar parameter.
pub(crate) use planar_image::PlanarCurve3;
/// A negative source slope reverses parameter order in the spatial chart.
pub use planar_image::PlanarCurveGeometry;
/// Replay the defining branch maps and verify the resulting scalar coordinates.
pub(crate) use planar_image::certified_branch_point;
/// Require planar coordinates at a scalar parameter for consumers of represented points.
pub(crate) use planar_image::represented_curve_point;
use planes::intersect_planes;
/// Select a Cartesian component for a spatial point or vector query.
pub use point::Axis;
/// A missing scalar view still permits comparisons through the source evidence.
pub use point::GeometricPoint3;
/// Retain the zero-angle source and directed orbit for validation and replay.
pub(crate) use rotation::RotationCurve3;
/// The zero-angle point can lie outside the swept interval.
pub use rotation::RotationCurveGeometry;
use rotation::rotation_transform;
/// Use the authored knot interval when interpreting a spatial parameter.
pub use spline::NurbsCurveGeometry;
/// The control hull encloses the image because the weights are positive.
pub use spline::RationalBezierCurveGeometry;
/// Retain a UV path, parameter correspondence and tensor for exact spatial evaluation.
pub(crate) use tensor_image::TensorCurve3;
/// The source parameter selects both UV coordinates for a single tensor evaluation.
pub use tensor_image::TensorCurveGeometry;
/// Share the similarity scale check across one batch of affine geometry transforms.
pub(crate) use transform::TransformMetric;
/// Retain the sweep origin and displacement without materializing selected coordinates.
pub(crate) use translation::TranslationCurve3;
/// The displacement is the change from parameter zero to parameter one.
pub use translation::TranslationCurveGeometry;
/// Compare a linear form directly when a derivative has no stored coordinate vector.
pub use vector::GeometricVector3;

/// Return the decided value or keep the planar uncertainty reason in the geometry error.
pub(crate) fn resolve_planar_classification<T>(
    classification: Classification<T>,
) -> GeometryResult<T> {
    match classification {
        Classification::Decided(value) => Ok(value),
        Classification::Uncertain(reason) => {
            Err(GeometryError::PlanarClassificationUnresolved(reason))
        }
    }
}

/// Closed, positive-width parameter interval with two stored scalar endpoints.
#[derive(Clone, Debug)]
pub struct ParameterDomain {
    /// Inclusive lower bound in the authored chart.
    start: Real,
    /// Inclusive upper bound certified strictly above the lower bound.
    end: Real,
}

impl ParameterDomain {
    /// Certify strictly increasing bounds. Equal or reversed bounds are invalid,
    /// and an undecided comparison preserves its predicate stage and refinement need.
    pub fn new(start: Real, end: Real) -> GeometryResult<Self> {
        crate::context::strict(
            || match compare_reals(&start, &end, crate::STRICT_PREDICATES) {
                PredicateOutcome::Decided {
                    value: Ordering::Less,
                    ..
                } => Ok(Self { start, end }),
                PredicateOutcome::Decided { .. } => Err(GeometryError::InvalidParameterDomain),
                PredicateOutcome::Unknown { needed, stage } => {
                    Err(GeometryError::PredicateUnresolved { needed, stage })
                }
            },
        )
    }

    /// Returns the conventional unit interval.
    pub fn unit() -> Self {
        Self {
            start: Real::zero(),
            end: Real::one(),
        }
    }

    /// Returns the inclusive interval start.
    pub const fn start(&self) -> &Real {
        &self.start
    }

    /// Returns the inclusive interval end.
    pub const fn end(&self) -> &Real {
        &self.end
    }

    /// Certifies whether `parameter` belongs to this interval.
    pub fn contains(&self, parameter: &Real) -> GeometryResult<bool> {
        crate::context::strict(|| {
            if parameter == &self.start || parameter == &self.end {
                return Ok(true);
            }
            let after_start = decided_order(compare_reals(
                parameter,
                &self.start,
                crate::STRICT_PREDICATES,
            ))?;
            let before_end = decided_order(compare_reals(
                parameter,
                &self.end,
                crate::STRICT_PREDICATES,
            ))?;
            Ok(matches!(after_start, Ordering::Equal | Ordering::Greater)
                && matches!(before_end, Ordering::Equal | Ordering::Less))
        })
    }
}

/// Supported exact spatial curve family.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub enum Curve3Kind {
    /// Invertible affine image of a retained spatial curve.
    AffineImage,
    /// Circular orbit of a retained point around an authored unit axis.
    Rotation,
    /// Straight sweep of a retained point through an authored displacement.
    Translation,
    /// Exact affine lift of a retained planar curve.
    PlanarImage,
    /// Exact image of a retained UV curve on a rational Bézier tensor.
    TensorImage,
    /// Finite line segment.
    Line,
    /// Arbitrary-degree rational Bézier curve.
    RationalBezier,
    /// Non-periodic finite-domain NURBS curve.
    Nurbs,
    /// Exact circular arc.
    CircleArc,
    /// Exact elliptic arc.
    EllipseArc,
}

/// Complete exact parameter-location result for one spatial curve.
#[derive(Clone, Debug)]
pub enum CurveParameterLocation {
    /// The point is not on the finite curve.
    None,
    /// All certified exact parameters whose images equal the point.
    /// Selected algebraic roots need not have a stored `Real` view.
    Parameters(
        /// Isolated visits in the curve’s public parameter chart.
        Vec<Parameter>,
    ),
    /// Complete preimages preserving continuous components or distinct source
    /// germs, with exact chart maps and endpoint inclusion.
    /// Component charts map local parameters into this spatial curve's domain.
    /// Adjacent source charts need not be merged; isolated visits remain explicit.
    Components(
        /// Parameter sets with their owning spans, affine charts and endpoint flags.
        Vec<hypercurve::CurveLocationComponent2>,
    ),
    /// Every parameter in the curve domain maps to the point.
    EntireDomain,
}

/// Lift a directed range from one native Bézier span into its curve's scalar chart.
/// Each local value `t` maps to `start + (end − start)t`. Keep the direction so
/// boundary edits can reverse both members of an overlap together. An absent
/// span is unsupported and a selected bound without a stored scalar cannot
/// supply a [`hypercurve::ParamRange`]. Native promotion errors propagate.
pub(crate) fn native_span_parameter_range(
    curve: &Curve2,
    index: usize,
    range: &hypercurve::CurveParameterRange2,
) -> Result<hypercurve::ParamRange, GeometryError> {
    let spans = curve.native_bezier_fragments()?;
    let (start, end) = spans
        .get(index)
        .ok_or(GeometryError::UnsupportedIntersection)?
        .parameter_range();
    let lift = |parameter: &hypercurve::CurveParameter2| -> Result<Real, GeometryError> {
        let parameter = parameter
            .scalar()
            .ok_or(GeometryError::UnrepresentableParameter)?;
        Ok(start + (end - start) * parameter)
    };
    Ok(hypercurve::ParamRange::new(
        lift(range.start())?,
        lift(range.end())?,
    ))
}

/// Immutable exact face-local parameter-space curve.
///
/// Hypercurve owns the planar curve implementation; HyperBREP binds it to an
/// edge use and surface.
#[derive(Clone, Debug)]
pub struct Pcurve {
    /// Retained UV geometry with its directed parameter chart and source evidence.
    curve: Curve2,
}

impl Pcurve {
    /// Retain the planar curve unchanged. Edge and surface agreement is
    /// checked when the topology is validated.
    pub fn new(curve: Curve2) -> Self {
        Self { curve }
    }

    /// Returns the underlying exact planar curve.
    pub const fn curve(&self) -> &Curve2 {
        &self.curve
    }

    /// Return the underlying family, including the source family of a restriction.
    pub fn kind(&self) -> CurveFamily2 {
        self.curve.family()
    }

    /// Clone the first parameter in traversal order, preserving a selected endpoint.
    /// A reversed restriction can start above its [last parameter](Self::domain_end).
    pub fn domain_start(&self) -> GeometryResult<Parameter> {
        Parameter::from_curve(self.curve.parameter_endpoints().0)
    }

    /// Clone the last parameter in traversal order, preserving a selected endpoint.
    /// This can be the lower bound of the retained source interval.
    pub fn domain_end(&self) -> GeometryResult<Parameter> {
        Parameter::from_curve(self.curve.parameter_endpoints().1)
    }

    /// Borrow the first scalar in traversal order or reject a selected-only endpoint for contour use.
    pub(crate) fn represented_start(&self) -> GeometryResult<&Real> {
        crate::context::strict(|| {
            self.curve
                .parameter_endpoints()
                .0
                .scalar()
                .ok_or(GeometryError::UnsupportedPcurveContour)
        })
    }

    /// Borrow the last scalar in traversal order or reject a selected-only endpoint for contour use.
    pub(crate) fn represented_end(&self) -> GeometryResult<&Real> {
        crate::context::strict(|| {
            self.curve
                .parameter_endpoints()
                .1
                .scalar()
                .ok_or(GeometryError::UnsupportedPcurveContour)
        })
    }

    /// Evaluate a public chart parameter under strict predicates. The returned
    /// UV point may retain a selected source without scalar coordinates.
    /// Planar domain and evaluation failures retain their Hypercurve cause.
    pub fn point_at(&self, parameter: &Parameter) -> GeometryResult<hypercurve::CurvePoint2> {
        crate::context::strict(|| Ok(self.curve.point_at(&parameter.curve_parameter())?))
    }

    /// Evaluate a scalar parameter for a consumer that needs two represented UV coordinates.
    /// An analytic parallel can supply them from its source. Other selected-only
    /// images return [`GeometryError::UnsupportedPcurveContour`].
    pub(crate) fn evaluate_real(&self, parameter: &Real) -> GeometryResult<Point2> {
        crate::context::strict(|| {
            let point = represented_curve_point(&self.curve, parameter)?;
            Ok(Point2::new(point.x().clone(), point.y().clone()))
        })
    }

    /// Split at a strict interior public parameter and return the pieces in
    /// traversal order. Selected cuts retain source charts. Native scalar
    /// subdivision can rebase a piece, so inspect each result's directed ends.
    /// A failed split returns the underlying planar error.
    pub fn split_at(&self, parameter: &Parameter) -> GeometryResult<(Self, Self)> {
        crate::context::strict(|| {
            let (first, second) = self.curve.split_at(parameter.curve_parameter())?;
            Ok((Self::new(first), Self::new(second)))
        })
    }

    /// Reverse traversal of the UV image. A native curve reflects its parameter
    /// interval, while a retained source restriction keeps its source parameters.
    /// See [`Curve2::reversal_parameter_affine_map`] for the chord convention.
    pub fn reversed(&self) -> GeometryResult<Self> {
        crate::context::strict(|| Ok(Self::new(self.curve.reversed()?)))
    }

    /// Evaluate the directed ends for a contour requiring both scalar parameters and scalar points.
    pub(crate) fn endpoints(&self) -> GeometryResult<(Point2, Point2)> {
        Ok((
            self.evaluate_real(self.represented_start()?)?,
            self.evaluate_real(self.represented_end()?)?,
        ))
    }

    /// Clone a directly stored line or circular arc. Other representations cannot supply this segment view.
    pub(crate) fn segment(&self) -> GeometryResult<Segment2> {
        match self.curve.geometry() {
            Some(CurveGeometry2::Line(line)) => Ok(Segment2::Line(line.clone())),
            Some(CurveGeometry2::CircularArc(arc)) => Ok(Segment2::Arc(arc.clone())),
            _ => Err(GeometryError::UnsupportedPcurveContour),
        }
    }

    /// Borrow a native arc without attempting to recognize a circle in another representation.
    pub(crate) fn circular_arc(&self) -> Option<&hypercurve::CircularArc2> {
        match self.curve.geometry() {
            Some(CurveGeometry2::CircularArc(arc)) => Some(arc),
            _ => None,
        }
    }

    /// Borrow a native segment without inferring straightness from two endpoints.
    pub(crate) fn line_segment(&self) -> Option<&hypercurve::LineSeg2> {
        match self.curve.geometry() {
            Some(CurveGeometry2::Line(line)) => Some(line),
            _ => None,
        }
    }

    /// Recovers every incident public parameter without replacing the native
    /// chart or discarding selected-root authority. A certified side test
    /// excludes points off a native supporting line. The finite inverse
    /// decides on-line visits and geometrically uncertain sides. Resource
    /// refusals propagate. An entire preimage or a result requiring
    /// component charts cannot be expressed by this list.
    pub(crate) fn parameters_at_point(
        &self,
        point: &hypercurve::CurvePoint2,
    ) -> GeometryResult<Vec<Parameter>> {
        crate::context::strict(|| {
            if let Some(line) = self.line_segment()
                && let Some(point) = point.coordinates()
            {
                // A native strict side proof can exclude unrelated source
                // uses before constructing their rational incidence equations.
                // On-line and geometrically uncertain classifications still use the complete
                // native inverse, including finite domains and root identity.
                let side = line.classify_point(point);
                #[cfg(test)]
                let side = crate::error::refusals::Query::Side.inject(side);
                if let Classification::Decided(
                    hypercurve::LineSide::Left | hypercurve::LineSide::Right,
                ) = crate::error::classified(side)?
                {
                    return Ok(Vec::new());
                }
            }
            match self.curve.point_locations(point)? {
                hypercurve::CurvePointLocations2::Locations(locations) => locations
                    .iter()
                    .map(|location| Parameter::from_curve(&location.parameter()?))
                    .collect(),
                hypercurve::CurvePointLocations2::EntireCurve
                | hypercurve::CurvePointLocations2::Components(_) => {
                    Err(GeometryError::UnsupportedPcurveContour)
                }
            }
        })
    }

    /// Reflect `u` to `reflection_sum − u` and reverse traversal for a reflected face.
    /// The two orientation changes preserve a native arc's clockwise flag. Other
    /// than native lines and arcs, delegate both operations to Hypercurve and
    /// propagate failures constructing or transporting the exact image.
    pub(crate) fn reflected_and_reversed_x(&self, reflection_sum: Real) -> GeometryResult<Self> {
        let reflect = |point: &hypercurve::Point2| {
            hypercurve::Point2::new(&reflection_sum - point.x(), point.y().clone())
        };
        match self.curve.geometry() {
            Some(CurveGeometry2::Line(line)) => Ok(Self::new(Curve2::from(
                hypercurve::LineSeg2::try_new(reflect(line.end()), reflect(line.start()))?,
            ))),
            Some(CurveGeometry2::CircularArc(arc)) => Ok(Self::new(Curve2::from(
                hypercurve::CircularArc2::try_from_center(
                    reflect(arc.end()),
                    reflect(arc.start()),
                    reflect(arc.center()),
                    arc.is_clockwise(),
                )?,
            ))),
            _ => {
                let reflection = hypercurve::Similarity2::try_from_real_affine(
                    -Real::one(),
                    Real::zero(),
                    Real::zero(),
                    Real::one(),
                    reflection_sum,
                    Real::zero(),
                )?;
                Ok(Self::new(
                    self.curve.transform_similarity(&reflection)?.reversed()?,
                ))
            }
        }
    }
}

/// Immutable spatial curve on a closed parameter interval.
///
/// Cloning shares the definition and cached bounds and projections. The
/// [family](Self::kind) determines which exact operations apply. A planar
/// or tensor image can retain selected endpoints without scalar coordinates.
/// Use [point evaluation](Self::point_at) to keep that source evidence.
#[derive(Clone, Debug)]
pub struct Curve3 {
    /// Shared definition, domain and lazily initialized caches.
    data: Arc<Curve3Data>,
    /// Witness shared by restrictions that preserve the original parameter map.
    parameterization_identity: Arc<()>,
}

/// Definition shared by curve handles. Reconstructed geometry starts with fresh caches.
#[derive(Debug)]
struct Curve3Data {
    /// Validated native support or retained construction.
    geometry: CurveGeometry3,
    /// Closed spatial chart, which may differ from the source chart.
    domain: ParameterRange,
    /// Conservative spatial enclosure initialized on the first successful bound.
    bounds: OnceLock<Aabb>,
    /// Lazy xy and xz projections for selected coordinate comparisons.
    projections: OnceLock<Box<point::CurveProjections3>>,
}

/// Spatial evaluator and the source data needed to lift exact queries into its chart.
#[derive(Debug)]
enum CurveGeometry3 {
    /// Invertible affine image on the unchanged source interval.
    AffineImage(
        /// Spatial source and the composed affine matrix.
        Box<AffineCurve3>,
    ),
    /// Orbit of a retained point through a signed angle.
    Rotation(
        /// Point, oriented axis, domain and angular map.
        Box<RotationCurve3>,
    ),
    /// Straight sweep retaining a point construction.
    Translation(
        /// Origin with its source evidence and the unit-interval displacement.
        Box<TranslationCurve3>,
    ),
    /// Affine lift of a planar source, including its retained trims.
    PlanarImage(
        /// Planar curve, injective frame and parameter map.
        Box<PlanarCurve3>,
    ),
    /// Surface image of a curve in a bounded UV chart.
    TensorImage(
        /// Patch, UV source and signed parameter map.
        Box<TensorCurve3>,
    ),
    /// Segment with represented endpoints and unit domain.
    Line(
        /// Endpoints in traversal order.
        Line3,
    ),
    /// Positive-weight Bernstein span in the unit chart.
    RationalBezier(
        /// Affine controls and their homogeneous weights.
        RationalBezier3,
    ),
    /// Clamped rational spline evaluated in the original knot chart.
    Nurbs(
        /// Degree, control net and clamped knot vector.
        NurbsCurve3,
    ),
    /// Circular specialization with equal radii.
    CircleArc(
        /// Common conic frame, phase and traversal.
        EllipseArc3,
    ),
    /// Elliptic support with two independently supplied radii.
    EllipseArc(
        /// Center, scaled axes, phase and sign of angular progression.
        EllipseArc3,
    ),
}

/// Owned spatial definition for reconstruction and native interchange.
/// Derived bounds, coordinate projections and allocation identities stay local.
#[derive(Clone, Debug)]
pub(crate) enum Curve3ExactData {
    /// Invertible affine image on the unchanged source interval.
    AffineImage(
        /// Spatial source and the composed affine matrix.
        Box<AffineCurve3>,
    ),
    /// Orbit of a retained point through a signed angle.
    Rotation(
        /// Point, oriented axis, domain and angular map.
        Box<RotationCurve3>,
    ),
    /// Straight sweep retaining a point construction.
    Translation(
        /// Origin with its source evidence and the unit-interval displacement.
        Box<TranslationCurve3>,
    ),
    /// Affine lift of a planar source, including its retained trims.
    PlanarImage(
        /// Planar curve, injective frame and parameter map.
        Box<PlanarCurve3>,
    ),
    /// Surface image of a curve in a bounded UV chart.
    TensorImage(
        /// Patch, UV source and signed parameter map.
        Box<TensorCurve3>,
    ),
    /// Segment with represented endpoints and unit domain.
    Line(
        /// Endpoints in traversal order.
        Box<Line3ExactData>,
    ),
    /// Positive-weight Bernstein span in the unit chart.
    RationalBezier {
        /// Affine controls in basis order.
        control_points: Vec<Point3>,
        /// One strictly positive weight per affine control.
        weights: Vec<Real>,
    },
    /// Clamped rational spline evaluated in the original knot chart.
    Nurbs {
        /// Positive basis degree, strictly below the control count.
        degree: usize,
        /// Affine controls in basis order.
        control_points: Vec<Point3>,
        /// One strictly positive weight per affine control.
        weights: Vec<Real>,
        /// Nondecreasing knots including both clamped endpoint runs.
        knots: Vec<Real>,
    },
    /// Angular chart for either native conic family.
    EllipseArc(
        /// The circle tag requires certified equal radii on reconstruction.
        Box<EllipseArcExactData>,
    ),
}

/// Segment definition checked for coincident endpoints on reconstruction.
#[derive(Clone, Debug)]
pub(crate) struct Line3ExactData {
    /// Position at parameter zero.
    pub(crate) start: Point3,
    /// Position at parameter one.
    pub(crate) end: Point3,
}

/// Finite conic chart with independent parameter bounds and phase.
/// The angle is `angle_at_start + direction * (t - domain_start)`.
#[derive(Clone, Debug)]
pub(crate) struct EllipseArcExactData {
    /// Whether to reconstitute the circular specialization.
    pub(crate) circle: bool,
    /// Center of the supporting conic.
    pub(crate) center: Point3,
    /// Unit direction of the cosine term.
    pub(crate) x: Vector3,
    /// Perpendicular unit direction of the sine term.
    pub(crate) y: Vector3,
    /// Positive semiaxis length in the cosine direction.
    pub(crate) x_radius: Real,
    /// Positive semiaxis length in the sine direction.
    pub(crate) y_radius: Real,
    /// Lower parameter bound, independent of the initial phase.
    pub(crate) domain_start: Real,
    /// Upper bound, strictly later by at most one turn.
    pub(crate) domain_end: Real,
    /// Phase in radians at the lower parameter bound.
    pub(crate) angle_at_start: Real,
    /// Angular change per parameter unit, either +1 or −1.
    pub(crate) direction: i8,
}

/// Two distinct represented points with affine interpolation on the unit interval.
#[derive(Debug)]
struct Line3 {
    /// Position at parameter zero.
    start: Point3,
    /// Position at parameter one.
    end: Point3,
}

/// Finite rational span with positive denominator on its complete unit interval.
#[derive(Debug)]
struct RationalBezier3 {
    /// Affine Bernstein controls in increasing index order.
    control_points: Vec<Point3>,
    /// Positive weights sharing the control indices.
    weights: Vec<Real>,
    /// Common control value on each axis where strict equality was proved.
    constant_coordinates: [Option<Real>; 3],
    /// Weighted spatial controls and denominators shared across evaluations and splits.
    homogeneous_controls: OnceLock<Vec<HomogeneousPoint3>>,
}

/// Clamped spline whose interior knot multiplicities do not exceed its degree.
#[derive(Debug)]
struct NurbsCurve3 {
    /// Degree of the local polynomial basis before projection.
    degree: usize,
    /// Affine control polygon in spline basis order.
    control_points: Vec<Point3>,
    /// Positive weight of each control.
    weights: Vec<Real>,
    /// Nondecreasing knot sequence including endpoint multiplicities.
    knots: Vec<Real>,
    /// Weighted spatial controls and denominators shared across evaluations and splits.
    homogeneous_controls: OnceLock<Vec<HomogeneousPoint3>>,
}

/// Orthonormal conic frame evaluated with signed unit angular speed.
/// The enclosing curve supplies the finite parameter domain.
#[derive(Clone, Debug)]
struct EllipseArc3 {
    /// Center of the supporting conic.
    center: Point3,
    /// Unit direction of the cosine term.
    x: Vector3,
    /// Perpendicular unit direction of the sine term.
    y: Vector3,
    /// Positive semiaxis length in the cosine direction.
    x_radius: Real,
    /// Positive semiaxis length in the sine direction.
    y_radius: Real,
    /// Phase in radians at the lower parameter bound.
    angle_at_start: Real,
    /// Angular change per parameter unit, either +1 or −1.
    direction: i8,
}

/// Weighted spatial coordinates or their derivatives before quotient projection.
#[derive(Clone, Debug)]
struct HomogeneousPoint3 {
    /// First spatial numerator or its derivative.
    x: Real,
    /// Second spatial numerator or its derivative.
    y: Real,
    /// Third spatial numerator or its derivative.
    z: Real,
    /// Shared denominator or its derivative, which can vanish even at regular points.
    w: Real,
}

/// Spatial rows paired with their same-shaped weight grid after projection.
type AffineControlGrid = (Vec<Vec<Point3>>, Vec<Vec<Real>>);
/// Left controls and knots followed by right controls and knots, with a shared split point.
type HomogeneousNurbsSplit = (
    Vec<HomogeneousPoint3>,
    Vec<Real>,
    Vec<HomogeneousPoint3>,
    Vec<Real>,
);

impl Curve3 {
    /// Recognize handles to one definition. Independent but equal curves can return false.
    pub(crate) fn shares_identity(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.data, &other.data)
    }

    /// Key the live definition in a local source table. The address can be reused
    /// after the last handle drops and has no meaning in a saved model.
    pub(crate) fn identity_address(&self) -> usize {
        Arc::as_ptr(&self.data) as usize
    }

    /// Construct a segment from parameter zero to one. Equal endpoints
    /// fail with [`GeometryError::DegenerateLine`]. An unresolved strict
    /// comparison preserves the predicate stage.
    pub fn line(start: Point3, end: Point3) -> GeometryResult<Self> {
        crate::context::strict(|| {
            // Line restrictions repeatedly consume these exact coordinates.
            // Compact derived algebraic endpoints before another affine image
            // expands them, without changing their values or parameterization.
            let compact = |point: Point3| {
                Point3::new(
                    point.x.compact_pi_laurent().unwrap_or(point.x),
                    point.y.compact_pi_laurent().unwrap_or(point.y),
                    point.z.compact_pi_laurent().unwrap_or(point.z),
                )
            };
            let start = compact(start);
            let end = compact(end);
            match point3_equal(&start, &end, crate::STRICT_PREDICATES) {
                PredicateOutcome::Decided { value: true, .. } => {
                    return Err(GeometryError::DegenerateLine);
                }
                PredicateOutcome::Decided { value: false, .. } => {}
                PredicateOutcome::Unknown { needed, stage } => {
                    return Err(GeometryError::PredicateUnresolved { needed, stage });
                }
            }
            Ok(Self::from_parts(
                CurveGeometry3::Line(Line3 { start, end }),
                ParameterDomain::unit(),
            ))
        })
    }

    /// Construct a positive-radius circle arc on an increasing radian interval
    /// of at most one turn. The unit axes must be perpendicular. Angle zero
    /// lies along `x` and positive angles turn toward `y`. A full turn keeps
    /// both endpoint parameters even though their images coincide.
    pub fn circle_arc(
        center: Point3,
        x: Vector3,
        y: Vector3,
        radius: Real,
        start_angle: Real,
        end_angle: Real,
    ) -> GeometryResult<Self> {
        crate::context::strict(|| {
            require_positive(&radius, GeometryError::InvalidRadius)?;
            validate_arc_axes(&x, &y)?;
            let domain = validate_arc_domain(start_angle, end_angle)?;
            Ok(Self::from_parts(
                CurveGeometry3::CircleArc(EllipseArc3 {
                    center,
                    x,
                    y,
                    x_radius: radius.clone(),
                    y_radius: radius,
                    angle_at_start: domain.start().clone(),
                    direction: 1,
                }),
                domain,
            ))
        })
    }

    /// Construct an elliptic arc with two positive radii and perpendicular
    /// unit axes. The increasing angle interval spans at most one turn and
    /// uses radians. Equal radii retain the ellipse tag. Use [`Self::circle_arc`]
    /// to request the circular specialization.
    pub fn ellipse_arc(
        center: Point3,
        x: Vector3,
        y: Vector3,
        x_radius: Real,
        y_radius: Real,
        start_angle: Real,
        end_angle: Real,
    ) -> GeometryResult<Self> {
        crate::context::strict(|| {
            require_positive(&x_radius, GeometryError::InvalidEllipseRadii)?;
            require_positive(&y_radius, GeometryError::InvalidEllipseRadii)?;
            validate_arc_axes(&x, &y)?;
            let domain = validate_arc_domain(start_angle, end_angle)?;
            Ok(Self::from_parts(
                CurveGeometry3::EllipseArc(EllipseArc3 {
                    center,
                    x,
                    y,
                    x_radius,
                    y_radius,
                    angle_at_start: domain.start().clone(),
                    direction: 1,
                }),
                domain,
            ))
        })
    }

    /// Construct a rational Bézier curve on `[0, 1]` from at least two
    /// affine controls and one strictly positive weight per control.
    /// The weight test certifies a nonzero denominator throughout the chart.
    /// This constructor permits repeated controls and stationary parameters.
    pub fn rational_bezier(
        control_points: Vec<Point3>,
        weights: Vec<Real>,
    ) -> GeometryResult<Self> {
        crate::context::strict(|| {
            validate_control_net(&control_points, &weights)?;
            validate_positive_weights(&weights)?;
            let constant_coordinates = certified_constant_coordinates(&control_points);
            Ok(Self::from_parts(
                CurveGeometry3::RationalBezier(RationalBezier3 {
                    control_points,
                    weights,
                    constant_coordinates,
                    homogeneous_controls: OnceLock::new(),
                }),
                ParameterDomain::unit(),
            ))
        })
    }

    /// Construct a clamped nonperiodic NURBS with a positive degree smaller
    /// than the control count and one strictly positive weight per control.
    /// Supply `control_count + degree + 1` nondecreasing knots, with distinct
    /// ends repeated exactly `degree + 1` times and interior multiplicities
    /// at most `degree`. The active knot interval is the public domain.
    /// Undecided ordering and weight comparisons propagate.
    pub fn nurbs(
        degree: usize,
        control_points: Vec<Point3>,
        weights: Vec<Real>,
        knots: Vec<Real>,
    ) -> GeometryResult<Self> {
        crate::context::strict(|| {
            validate_control_net(&control_points, &weights)?;
            validate_positive_weights(&weights)?;
            if degree == 0 || degree >= control_points.len() {
                return Err(GeometryError::InvalidDegree);
            }
            if knots.len() != control_points.len() + degree + 1 {
                return Err(GeometryError::InvalidKnotCount);
            }
            for adjacent in knots.windows(2) {
                if !matches!(
                    decided_order(compare_reals(
                        &adjacent[0],
                        &adjacent[1],
                        crate::STRICT_PREDICATES
                    ))?,
                    Ordering::Less | Ordering::Equal
                ) {
                    return Err(GeometryError::InvalidKnotOrder);
                }
            }
            validate_clamped_knot_multiplicities(degree, &knots)?;
            let domain =
                ParameterDomain::new(knots[degree].clone(), knots[control_points.len()].clone())?;
            Ok(Self::from_parts(
                CurveGeometry3::Nurbs(NurbsCurve3 {
                    degree,
                    control_points,
                    weights,
                    knots,
                    homogeneous_controls: OnceLock::new(),
                }),
                domain,
            ))
        })
    }

    /// Install a validated evaluator and matching chart with fresh cache and identity storage.
    fn from_parts(geometry: CurveGeometry3, domain: impl Into<ParameterRange>) -> Self {
        Self {
            data: Arc::new(Curve3Data {
                geometry,
                domain: domain.into(),
                bounds: OnceLock::new(),
                projections: OnceLock::new(),
            }),
            parameterization_identity: Arc::new(()),
        }
    }

    /// Carry the source chart witness after a restriction proved to preserve parameter values.
    fn retaining_parameterization_of(mut self, source: &Self) -> Self {
        self.parameterization_identity = source.parameterization_identity.clone();
        self
    }

    /// A shared token proves an unchanged parameter law across copies and
    /// chart-preserving restrictions. Independent tokens say nothing about
    /// equality of the maps. The active intervals may differ.
    pub(crate) fn shares_parameterization(&self, other: &Self) -> bool {
        Arc::ptr_eq(
            &self.parameterization_identity,
            &other.parameterization_identity,
        )
    }

    /// Recognize a common parameter map by shared evidence or strict
    /// equality of native conic family, center, axes, radii, traversal
    /// sign and phase at parameter zero. Compare the unwrapped phase
    /// directly. A different frame, a whole-turn shift of the phase
    /// or an undecided comparison can miss an equivalent map.
    ///
    /// Only a positive result permits transferring a visit. Check the
    /// target domain separately, including both ends at a periodic seam.
    /// A negative result never proves distinct images or excludes a point.
    pub(crate) fn has_certified_same_parameterization(&self, other: &Self) -> bool {
        if self.shares_parameterization(other) {
            return true;
        }
        let (
            CurveGeometry3::CircleArc(first) | CurveGeometry3::EllipseArc(first),
            CurveGeometry3::CircleArc(second) | CurveGeometry3::EllipseArc(second),
        ) = (&self.data.geometry, &other.data.geometry)
        else {
            return false;
        };
        if self.kind() != other.kind()
            || first.direction != second.direction
            || point3_equal(&first.center, &second.center, crate::STRICT_PREDICATES).value()
                != Some(true)
        {
            return false;
        }
        let equal = |left: &Real, right: &Real| {
            compare_reals(left, right, crate::STRICT_PREDICATES).value() == Some(Ordering::Equal)
        };
        if !first
            .x
            .0
            .iter()
            .zip(&second.x.0)
            .chain(first.y.0.iter().zip(&second.y.0))
            .all(|(left, right)| equal(left, right))
            || !equal(&first.x_radius, &second.x_radius)
            || !equal(&first.y_radius, &second.y_radius)
        {
            return false;
        }
        let direction = Real::from(first.direction);
        let (Some(first_start), Some(second_start)) = (
            self.domain().start().try_real(),
            other.domain().start().try_real(),
        ) else {
            return false;
        };
        let first_offset = &first.angle_at_start - &(direction.clone() * first_start);
        let second_offset = &second.angle_at_start - &(direction * second_start);
        equal(&first_offset, &second_offset)
    }

    /// Returns the curve family.
    pub fn kind(&self) -> Curve3Kind {
        match &self.data.geometry {
            CurveGeometry3::AffineImage(_) => Curve3Kind::AffineImage,
            CurveGeometry3::Rotation(_) => Curve3Kind::Rotation,
            CurveGeometry3::Translation(_) => Curve3Kind::Translation,
            CurveGeometry3::PlanarImage(_) => Curve3Kind::PlanarImage,
            CurveGeometry3::TensorImage(_) => Curve3Kind::TensorImage,
            CurveGeometry3::Line(_) => Curve3Kind::Line,
            CurveGeometry3::RationalBezier(_) => Curve3Kind::RationalBezier,
            CurveGeometry3::Nurbs(_) => Curve3Kind::Nurbs,
            CurveGeometry3::CircleArc(_) => Curve3Kind::CircleArc,
            CurveGeometry3::EllipseArc(_) => Curve3Kind::EllipseArc,
        }
    }

    /// Recover the line in a unit chart when a native line or a
    /// constant-weight spline advances affinely between its endpoints.
    /// Compare every Bézier control at its degree fraction or every
    /// NURBS control at its normalized Greville abscissa. This test can
    /// decline other representations of the same straight image. A
    /// collapsed affine net fails line construction and unresolved
    /// scalar comparisons propagate.
    pub(crate) fn canonical_line(&self) -> GeometryResult<Option<Self>> {
        match &self.data.geometry {
            CurveGeometry3::Line(_) => Ok(Some(self.clone())),
            CurveGeometry3::RationalBezier(curve) => {
                let Some(first_weight) = curve.weights.first() else {
                    return Ok(None);
                };
                for weight in &curve.weights {
                    if decided_order(compare_reals(
                        weight,
                        first_weight,
                        crate::STRICT_PREDICATES,
                    ))? != Ordering::Equal
                    {
                        return Ok(None);
                    }
                }
                let start = curve
                    .control_points
                    .first()
                    .expect("validated rational Bézier has controls");
                let end = curve
                    .control_points
                    .last()
                    .expect("validated rational Bézier has controls");
                let degree = curve.control_points.len() - 1;
                if degree == 0 {
                    return Ok(None);
                }
                for (index, point) in curve.control_points.iter().enumerate() {
                    let parameter = (Real::from(index as u64) / Real::from(degree as u64))
                        .map_err(GeometryError::Numeric)?;
                    if !points_equal(point, &start.lerp(end, &parameter))? {
                        return Ok(None);
                    }
                }
                Ok(Some(Self::line(start.clone(), end.clone())?))
            }
            CurveGeometry3::Nurbs(curve) => {
                let Some(first_weight) = curve.weights.first() else {
                    return Ok(None);
                };
                for weight in &curve.weights {
                    if decided_order(compare_reals(
                        weight,
                        first_weight,
                        crate::STRICT_PREDICATES,
                    ))? != Ordering::Equal
                    {
                        return Ok(None);
                    }
                }
                let start = curve
                    .control_points
                    .first()
                    .expect("validated NURBS has controls");
                let end = curve
                    .control_points
                    .last()
                    .expect("validated NURBS has controls");
                let domain_start = self.domain().represented_start()?;
                let domain_span = self.domain().represented_end()? - domain_start;
                for (index, point) in curve.control_points.iter().enumerate() {
                    let greville = curve.knots[(index + 1)..=(index + curve.degree)]
                        .iter()
                        .cloned()
                        .fold(Real::zero(), |sum, knot| sum + knot);
                    let greville = (greville / Real::from(curve.degree as u64))
                        .map_err(GeometryError::Numeric)?;
                    let parameter = ((greville - domain_start) / &domain_span)
                        .map_err(GeometryError::Numeric)?;
                    if !points_equal(point, &start.lerp(end, &parameter))? {
                        return Ok(None);
                    }
                }
                Ok(Some(Self::line(start.clone(), end.clone())?))
            }
            CurveGeometry3::CircleArc(_)
            | CurveGeometry3::EllipseArc(_)
            | CurveGeometry3::AffineImage(_)
            | CurveGeometry3::Rotation(_)
            | CurveGeometry3::Translation(_)
            | CurveGeometry3::TensorImage(_)
            | CurveGeometry3::PlanarImage(_) => Ok(None),
        }
    }

    /// Returns the exact public parameter domain.
    pub fn domain(&self) -> &ParameterRange {
        &self.data.domain
    }

    /// Return the constant in `t ↦ pivot − t`. Represented intervals reflect
    /// about their midpoint. Selected charts reverse by negating the parameter.
    pub(crate) fn reversal_pivot(&self) -> Real {
        self.domain()
            .try_real_endpoints()
            .map_or_else(Real::zero, |(start, end)| start + end)
    }

    /// Returns conservative exact model-space bounds.
    ///
    /// Positive-weight rational Bézier and NURBS curves lie in the convex hull
    /// of their affine control points, so this bound never samples or converts
    /// to floating point. Only successful bounds are cached; unresolved
    /// comparisons can be retried after scalar evidence strengthens.
    pub fn bounds(&self) -> GeometryResult<Aabb> {
        crate::context::strict(|| {
            crate::cache::get_or_try_init(&self.data.bounds, || match &self.data.geometry {
                CurveGeometry3::AffineImage(image) => image.bounds(),
                CurveGeometry3::Rotation(rotation) => rotation.bounds(),
                CurveGeometry3::Translation(line) => line.bounds(),
                CurveGeometry3::PlanarImage(image) => image.bounds(),
                CurveGeometry3::TensorImage(image) => image.bounds(),
                CurveGeometry3::Line(line) => {
                    exact_point_bounds(&[line.start.clone(), line.end.clone()])
                }
                CurveGeometry3::RationalBezier(curve) => exact_point_bounds(&curve.control_points),
                CurveGeometry3::Nurbs(curve) => exact_point_bounds(&curve.control_points),
                CurveGeometry3::CircleArc(arc) | CurveGeometry3::EllipseArc(arc) => {
                    ellipse_arc_conservative_bounds(arc)
                }
            })
            .cloned()
        })
    }

    /// Decide clearance of the entire retained interval from a line with
    /// unit direction. A disjoint circular bounding ball or a separating
    /// control hull suffices. Otherwise check the retained contacts with
    /// two planes containing the axis.
    /// Propagate unsupported intersections and unresolved predicates.
    pub(crate) fn is_strictly_off_axis(
        &self,
        axis_origin: &Point3,
        axis: &Vector3,
    ) -> GeometryResult<bool> {
        // A circle lies in the closed ball of its center and radius.
        // Separation proves clearance for every trim, including reversed
        // arcs whose initial radial frame would require a new angle lift.
        if let CurveGeometry3::CircleArc(arc) = &self.data.geometry {
            let offset = &arc.center - axis_origin;
            let separation = compare_reals(
                &axis.cross(&offset).norm_squared(),
                &(&arc.x_radius * &arc.x_radius),
                crate::STRICT_PREDICATES,
            );
            if separation.value() == Some(Ordering::Greater) {
                return Ok(true);
            }
        }
        if self.domain().try_real_endpoints().is_none() {
            // An authored plane through the axis avoids materializing either
            // selected endpoint. Complete contacts, not endpoint samples,
            // establish clearance over the entire retained interval.
            for basis in [Vector3::x(), Vector3::y(), Vector3::z()] {
                let witness = axis.cross(&basis);
                if decided_order(compare_reals(
                    &witness.norm_squared(),
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))? == Ordering::Greater
                {
                    return self.axis_clearance_from_witness(axis_origin, axis, &witness);
                }
            }
            return Err(GeometryError::InvalidRevolutionAxis);
        }
        let radial = |point: &Point3| {
            let relative = point - axis_origin;
            let axial = axis.clone() * axis.dot(&relative);
            relative - axial
        };
        let start_radial = radial(&self.evaluate_real(self.domain().represented_start()?)?);
        if decided_order(compare_reals(
            &start_radial.norm_squared(),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Greater
        {
            return Ok(false);
        }
        let end_radial = radial(&self.evaluate_real(self.domain().represented_end()?)?);
        if decided_order(compare_reals(
            &end_radial.norm_squared(),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Greater
        {
            return Ok(false);
        }
        let witness_length = start_radial
            .norm_squared()
            .sqrt()
            .map_err(GeometryError::Numeric)?;
        let witness = (start_radial / witness_length).map_err(GeometryError::Numeric)?;

        // Positive-weight rational bases stay in their affine control hull.
        // A strict axis-containing separating plane is therefore a complete,
        // affine-invariant clearance certificate for the common case.
        let controls = match &self.data.geometry {
            CurveGeometry3::Line(line) => Some(vec![&line.start, &line.end]),
            CurveGeometry3::RationalBezier(curve) => {
                Some(curve.control_points.iter().collect::<Vec<_>>())
            }
            CurveGeometry3::Nurbs(curve) => Some(curve.control_points.iter().collect::<Vec<_>>()),
            CurveGeometry3::CircleArc(_)
            | CurveGeometry3::EllipseArc(_)
            | CurveGeometry3::AffineImage(_)
            | CurveGeometry3::Rotation(_)
            | CurveGeometry3::Translation(_)
            | CurveGeometry3::TensorImage(_)
            | CurveGeometry3::PlanarImage(_) => None,
        };
        if let Some(controls) = controls {
            let mut separated = true;
            for point in controls {
                let offset = point - axis_origin;
                if decided_order(compare_reals(
                    &witness.dot(&offset),
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))? != Ordering::Greater
                {
                    separated = false;
                    break;
                }
            }
            if separated {
                return Ok(true);
            }
        }

        self.axis_clearance_from_witness(axis_origin, axis, &witness)
    }

    /// Test clearance using a nonzero witness perpendicular to the unit axis.
    /// Intersect with the plane spanned by the axis and witness. Test isolated
    /// contacts against the second plane through the axis, or intersect that
    /// plane directly if the whole curve lies in the first. A partial overlap
    /// with the first plane needs further clipping and returns unsupported.
    fn axis_clearance_from_witness(
        &self,
        axis_origin: &Point3,
        axis: &Vector3,
        witness: &Vector3,
    ) -> GeometryResult<bool> {
        // When the convex-hull certificate is inconclusive, reduce exact axis
        // contact to membership in two orthogonal planes through the axis.
        // Supported curve/plane intersections enumerate the complete finite
        // parameter interval, retaining selected points when no scalar view exists.
        let transverse = axis.cross(witness);
        let second_normal = axis.cross(&transverse);
        let first_plane = Surface::plane(axis_origin.clone(), axis.clone(), witness.clone())?;
        let point_is_on_axis = |point: &GeometricPoint3| -> GeometryResult<bool> {
            Ok(point.compare_linear_form(
                &second_normal,
                &second_normal.dot(&Vector3::from(axis_origin.clone())),
            )? == Ordering::Equal)
        };
        match first_plane.intersect_curve(self)? {
            CurveSurfaceIntersection::None => Ok(true),
            CurveSurfaceIntersection::Points(points) => {
                for point in points {
                    if point_is_on_axis(&point.point)? {
                        return Ok(false);
                    }
                }
                Ok(true)
            }
            CurveSurfaceIntersection::Contained => {
                let second_plane =
                    Surface::plane(axis_origin.clone(), axis.clone(), transverse.clone())?;
                match second_plane.intersect_curve(self)? {
                    CurveSurfaceIntersection::None => Ok(true),
                    CurveSurfaceIntersection::Points(_) => Ok(false),
                    CurveSurfaceIntersection::Overlap(_)
                    | CurveSurfaceIntersection::Components(_)
                    | CurveSurfaceIntersection::Contained => Ok(false),
                }
            }
            CurveSurfaceIntersection::Overlap(_) | CurveSurfaceIntersection::Components(_) => {
                Err(GeometryError::UnsupportedIntersection)
            }
        }
    }

    /// Native represented-parameter evaluator used by coefficient algorithms.
    pub(crate) fn evaluate_real(&self, parameter: &Real) -> GeometryResult<Point3> {
        crate::context::strict(|| {
            if !self.domain().contains_real(parameter)? {
                return Err(GeometryError::ParameterOutsideDomain);
            }
            match &self.data.geometry {
                CurveGeometry3::AffineImage(image) => image
                    .point_at(&Parameter::from_real(parameter.clone()))?
                    .try_coordinates()
                    .cloned()
                    .ok_or(GeometryError::UnrepresentablePoint),
                CurveGeometry3::Rotation(rotation) => rotation
                    .point_at(parameter)?
                    .try_coordinates()
                    .cloned()
                    .ok_or(GeometryError::UnrepresentablePoint),
                CurveGeometry3::Translation(line) => line
                    .point_at(parameter)?
                    .try_coordinates()
                    .cloned()
                    .ok_or(GeometryError::UnrepresentablePoint),
                CurveGeometry3::PlanarImage(image) => image.point_at(parameter),
                CurveGeometry3::TensorImage(image) => image.point_at(parameter),
                CurveGeometry3::Line(line) => {
                    if parameter == self.domain().represented_start()? {
                        return Ok(line.start.clone());
                    }
                    if parameter == self.domain().represented_end()? {
                        return Ok(line.end.clone());
                    }
                    Ok(line.start.lerp(&line.end, parameter))
                }
                CurveGeometry3::RationalBezier(curve) => {
                    if parameter == self.domain().represented_start()? {
                        return Ok(curve.control_points[0].clone());
                    }
                    if parameter == self.domain().represented_end()? {
                        return Ok(curve
                            .control_points
                            .last()
                            .expect("validated rational Bezier has controls")
                            .clone());
                    }
                    let mut point =
                        evaluate_homogeneous_bezier(curve.homogeneous_controls(), parameter)?;
                    restore_constant_coordinates(&mut point, &curve.constant_coordinates);
                    Ok(point)
                }
                CurveGeometry3::Nurbs(curve) => {
                    let span = find_span(
                        parameter,
                        &self.domain().represented_domain()?,
                        curve.degree,
                        curve.control_points.len(),
                        &curve.knots,
                    )?;
                    evaluate_homogeneous_de_boor(
                        curve.homogeneous_controls(),
                        &curve.knots,
                        curve.degree,
                        span,
                        parameter,
                    )
                }
                CurveGeometry3::CircleArc(arc) | CurveGeometry3::EllipseArc(arc) => Ok(
                    evaluate_ellipse_arc(arc, &self.domain().represented_domain()?, parameter),
                ),
            }
        })
    }

    /// Evaluates one positive-order derivative in the original parameter chart.
    ///
    /// Retained parameters and implicit section images preserve their joint
    /// source. The optional represented-vector view never rounds coordinates.
    /// Regular implicit graphs support arbitrary finite orders; singular-chart
    /// limits and general selected angular evaluations remain typed blockers.
    /// Native spline address-space overflow is `Numeric(OutOfRange)` and a
    /// refused jet allocation is `Numeric(Exhausted)`. Owner controls for
    /// retained jets remain distinct from total work or coefficient-size bounds.
    pub fn derivative_at(
        &self,
        parameter: &Parameter,
        order: usize,
    ) -> GeometryResult<GeometricVector3> {
        crate::context::strict(|| {
            if order == 0 {
                return Err(GeometryError::InvalidDerivativeOrder);
            }
            if !self.domain().contains(parameter)? {
                return Err(GeometryError::ParameterOutsideDomain);
            }
            match &self.data.geometry {
                CurveGeometry3::AffineImage(image) => {
                    return image
                        .source
                        .derivative_at(parameter, order)?
                        .affine_image(&image.transform);
                }
                CurveGeometry3::PlanarImage(image) => return image.derivative_at(parameter, order),
                CurveGeometry3::TensorImage(image) => return image.derivative_at(parameter, order),
                CurveGeometry3::Translation(line) => {
                    return Ok(GeometricVector3::from_coordinates(if order == 1 {
                        line.displacement.clone()
                    } else {
                        Vector3::zeros()
                    }));
                }
                CurveGeometry3::Line(line) => {
                    return Ok(GeometricVector3::from_coordinates(if order == 1 {
                        &line.end - &line.start
                    } else {
                        Vector3::zeros()
                    }));
                }
                _ => {}
            }
            let Some(parameter_value) = parameter.try_real() else {
                return match &self.data.geometry {
                    CurveGeometry3::RationalBezier(_) | CurveGeometry3::Nurbs(_) => {
                        GeometricVector3::native_derivative(self, parameter, order)
                    }
                    _ => Err(GeometryError::UnsupportedSelectedEvaluation),
                };
            };
            let vector = match &self.data.geometry {
                CurveGeometry3::Rotation(rotation) => {
                    rotation.derivative_at(parameter_value, order)?
                }
                CurveGeometry3::RationalBezier(curve) => {
                    evaluate_rational_bezier_derivative(curve, parameter_value, order)?
                }
                CurveGeometry3::Nurbs(curve) => {
                    let span = find_span(
                        parameter_value,
                        &self.domain().represented_domain()?,
                        curve.degree,
                        curve.control_points.len(),
                        &curve.knots,
                    )?;
                    evaluate_homogeneous_de_boor_derivative(
                        curve.homogeneous_controls(),
                        &curve.knots,
                        curve.degree,
                        span,
                        parameter_value,
                        order,
                    )?
                }
                CurveGeometry3::CircleArc(arc) | CurveGeometry3::EllipseArc(arc) => {
                    evaluate_ellipse_arc_derivative(
                        arc,
                        &self.domain().represented_domain()?,
                        parameter_value,
                        order,
                    )
                }
                _ => unreachable!("affine, planar and constant derivatives dispatched above"),
            };
            Ok(GeometricVector3::from_coordinates(vector))
        })
    }

    /// A nonzero tangent direction oriented toward increasing public parameter.
    ///
    /// Smooth implicit vertical endpoints use their incident branch's exact
    /// one-sided direction. Spatial reversal reflects the public parameter
    /// chart; its negative scale reverses the direction by the chain rule.
    /// No unit length or derivative magnitude is promised.
    /// Gradient-zero events, stationary image limits and unsupported selected
    /// families return a typed blocker; a zero derivative is never a tangent.
    pub fn tangent_direction_at(&self, parameter: &Parameter) -> GeometryResult<GeometricVector3> {
        crate::context::strict(|| {
            if !self.domain().contains(parameter)? {
                return Err(GeometryError::ParameterOutsideDomain);
            }
            if let CurveGeometry3::AffineImage(image) = &self.data.geometry {
                return image
                    .source
                    .tangent_direction_at(parameter)?
                    .affine_image(&image.transform);
            }
            let result = if let CurveGeometry3::PlanarImage(image) = &self.data.geometry
                && let Some(branch) = image.source.polynomial_branch()
            {
                let mapped = parameter.affine_image(&image.source_scale, &image.source_offset)?;
                GeometricVector3::from_planar(
                    branch.tangent_direction_at(&mapped.curve_parameter())?,
                    image.u.clone() * &image.source_scale,
                    image.v.clone() * &image.source_scale,
                )
            } else {
                self.derivative_at(parameter, 1)?
            };
            if result.is_zero()? {
                return Err(GeometryError::UnsupportedSelectedEvaluation);
            }
            Ok(result)
        })
    }

    /// Evaluates the curve at its exact domain start.
    pub fn start(&self) -> GeometryResult<Point3> {
        crate::context::strict(|| {
            if let CurveGeometry3::TensorImage(image) = &self.data.geometry {
                // A selected end whose UV preimage is certified scalar.
                return image.certified_point(self.domain().start());
            }
            if let CurveGeometry3::PlanarImage(image) = &self.data.geometry {
                return image.certified_point(self.domain().start());
            }
            self.evaluate_real(self.domain().represented_start()?)
        })
    }

    /// Evaluates the curve at its exact domain end.
    pub fn end(&self) -> GeometryResult<Point3> {
        crate::context::strict(|| {
            if let CurveGeometry3::TensorImage(image) = &self.data.geometry {
                return image.certified_point(self.domain().end());
            }
            if let CurveGeometry3::PlanarImage(image) = &self.data.geometry {
                return image.certified_point(self.domain().end());
            }
            self.evaluate_real(self.domain().represented_end()?)
        })
    }

    /// Borrow endpoints only for native lines. Other straight images can have different charts.
    pub(crate) fn line_endpoints(&self) -> Option<(&Point3, &Point3)> {
        match &self.data.geometry {
            CurveGeometry3::Line(line) => Some((&line.start, &line.end)),
            CurveGeometry3::RationalBezier(_)
            | CurveGeometry3::Nurbs(_)
            | CurveGeometry3::CircleArc(_)
            | CurveGeometry3::EllipseArc(_)
            | CurveGeometry3::AffineImage(_)
            | CurveGeometry3::Rotation(_)
            | CurveGeometry3::Translation(_)
            | CurveGeometry3::TensorImage(_)
            | CurveGeometry3::PlanarImage(_) => None,
        }
    }

    /// A native center suitable as the common origin of a closed area integral.
    pub(crate) fn analytic_area_origin(&self) -> Option<&Point3> {
        match &self.data.geometry {
            CurveGeometry3::CircleArc(arc) | CurveGeometry3::EllipseArc(arc) => Some(&arc.center),
            _ => None,
        }
    }

    /// Integrates `(position - origin) × d(position)` over a native analytic
    /// span. Half its component along a plane's unit normal is the signed area
    /// contribution. Keeping the spatial angular interval avoids reconstructing
    /// inverse trigonometric expressions from a projected or split pcurve.
    pub(crate) fn analytic_area_vector(
        &self,
        start: &Real,
        end: &Real,
        origin: &Point3,
    ) -> GeometryResult<Option<Vector3>> {
        match &self.data.geometry {
            CurveGeometry3::Line(_) => {
                let start = self.evaluate_real(start)? - origin;
                let end = self.evaluate_real(end)? - origin;
                Ok(Some(start.cross(&end)))
            }
            CurveGeometry3::CircleArc(arc) | CurveGeometry3::EllipseArc(arc) => {
                let displacement = self.evaluate_real(end)? - self.evaluate_real(start)?;
                let angle = Real::from(arc.direction) * (end - start);
                // For r = c + a cos(t) + b sin(t), integration gives
                // (c - origin) × (r(end) - r(start)) + (a × b) Δt.
                Ok(Some(
                    (&arc.center - origin).cross(&displacement)
                        + arc.x.cross(&arc.y) * (&arc.x_radius * &arc.y_radius * angle),
                ))
            }
            CurveGeometry3::RationalBezier(_)
            | CurveGeometry3::Nurbs(_)
            | CurveGeometry3::AffineImage(_)
            | CurveGeometry3::Rotation(_)
            | CurveGeometry3::Translation(_)
            | CurveGeometry3::TensorImage(_)
            | CurveGeometry3::PlanarImage(_) => Ok(None),
        }
    }

    /// Copy the curve definition, retaining source handles and omitting derived caches.
    /// Conics record the domain separately from phase so reversed trims replay exactly.
    pub(crate) fn exact_data(&self) -> Curve3ExactData {
        match &self.data.geometry {
            CurveGeometry3::AffineImage(image) => Curve3ExactData::AffineImage(image.clone()),
            CurveGeometry3::Rotation(rotation) => Curve3ExactData::Rotation(rotation.clone()),
            CurveGeometry3::Translation(line) => Curve3ExactData::Translation(line.clone()),
            CurveGeometry3::PlanarImage(image) => Curve3ExactData::PlanarImage(image.clone()),
            CurveGeometry3::TensorImage(image) => Curve3ExactData::TensorImage(image.clone()),
            CurveGeometry3::Line(line) => Curve3ExactData::Line(Box::new(Line3ExactData {
                start: line.start.clone(),
                end: line.end.clone(),
            })),
            CurveGeometry3::RationalBezier(curve) => Curve3ExactData::RationalBezier {
                control_points: curve.control_points.clone(),
                weights: curve.weights.clone(),
            },
            CurveGeometry3::Nurbs(curve) => Curve3ExactData::Nurbs {
                degree: curve.degree,
                control_points: curve.control_points.clone(),
                weights: curve.weights.clone(),
                knots: curve.knots.clone(),
            },
            CurveGeometry3::CircleArc(arc) | CurveGeometry3::EllipseArc(arc) => {
                Curve3ExactData::EllipseArc(Box::new(EllipseArcExactData {
                    circle: matches!(self.data.geometry, CurveGeometry3::CircleArc(_)),
                    center: arc.center.clone(),
                    x: arc.x.clone(),
                    y: arc.y.clone(),
                    x_radius: arc.x_radius.clone(),
                    y_radius: arc.y_radius.clone(),
                    domain_start: self
                        .domain()
                        .start()
                        .try_real()
                        .expect("authored conic domain")
                        .clone(),
                    domain_end: self
                        .domain()
                        .end()
                        .try_real()
                        .expect("authored conic domain")
                        .clone(),
                    angle_at_start: arc.angle_at_start.clone(),
                    direction: arc.direction,
                }))
            }
        }
    }

    /// Rebuild through the family constructors. Conic replay also requires signed
    /// unit angular speed and equal radii when the circular tag is set.
    pub(crate) fn from_exact_data(data: Curve3ExactData) -> GeometryResult<Self> {
        match data {
            Curve3ExactData::AffineImage(image) => {
                Self::affine_image(image.source, image.transform)
            }
            Curve3ExactData::Rotation(rotation) => Self::from_rotation(*rotation),
            Curve3ExactData::Translation(line) => Self::translation(line.origin, line.displacement),
            Curve3ExactData::PlanarImage(image) => Self::from_planar_image(*image),
            Curve3ExactData::TensorImage(image) => Self::from_tensor_image(*image),
            Curve3ExactData::Line(data) => Self::line(data.start, data.end),
            Curve3ExactData::RationalBezier {
                control_points,
                weights,
            } => Self::rational_bezier(control_points, weights),
            Curve3ExactData::Nurbs {
                degree,
                control_points,
                weights,
                knots,
            } => Self::nurbs(degree, control_points, weights, knots),
            Curve3ExactData::EllipseArc(data) => {
                let EllipseArcExactData {
                    circle,
                    center,
                    x,
                    y,
                    x_radius,
                    y_radius,
                    domain_start,
                    domain_end,
                    angle_at_start,
                    direction,
                } = *data;
                require_positive(&x_radius, GeometryError::InvalidEllipseRadii)?;
                require_positive(&y_radius, GeometryError::InvalidEllipseRadii)?;
                validate_arc_axes(&x, &y)?;
                let domain = validate_arc_domain(domain_start, domain_end)?;
                if !matches!(direction, -1 | 1) {
                    return Err(GeometryError::InvalidParameterDomain);
                }
                if circle
                    && decided_order(compare_reals(
                        &x_radius,
                        &y_radius,
                        crate::STRICT_PREDICATES,
                    ))? != Ordering::Equal
                {
                    return Err(GeometryError::InvalidEllipseRadii);
                }
                let arc = EllipseArc3 {
                    center,
                    x,
                    y,
                    x_radius,
                    y_radius,
                    angle_at_start,
                    direction,
                };
                Ok(Self::from_parts(
                    if circle {
                        CurveGeometry3::CircleArc(arc)
                    } else {
                        CurveGeometry3::EllipseArc(arc)
                    },
                    domain,
                ))
            }
        }
    }

    /// Returns the same geometric image with reversed parameter direction.
    pub fn reversed(&self) -> GeometryResult<Self> {
        crate::context::strict(|| match &self.data.geometry {
            CurveGeometry3::AffineImage(image) => {
                Self::affine_image(image.source.reversed()?, image.transform.clone())
            }
            CurveGeometry3::Rotation(rotation) => rotation.reversed(),
            CurveGeometry3::Translation(line) => {
                Self::translation(line.point_at(&Real::one())?, -line.displacement.clone())
            }
            CurveGeometry3::PlanarImage(image) => Self::from_planar_image(PlanarCurve3 {
                source_scale: -&image.source_scale,
                source_offset: &image.source_offset + &image.source_scale * self.reversal_pivot(),
                ..(**image).clone()
            }),
            CurveGeometry3::TensorImage(image) => Self::from_tensor_image(TensorCurve3 {
                source_scale: -&image.source_scale,
                source_offset: &image.source_offset + &image.source_scale * self.reversal_pivot(),
                ..(**image).clone()
            }),
            CurveGeometry3::Line(line) => Self::line(line.end.clone(), line.start.clone()),
            CurveGeometry3::RationalBezier(curve) => {
                let mut points = curve.control_points.clone();
                let mut weights = curve.weights.clone();
                points.reverse();
                weights.reverse();
                Self::rational_bezier(points, weights)
            }
            CurveGeometry3::Nurbs(curve) => {
                let mut points = curve.control_points.clone();
                let mut weights = curve.weights.clone();
                points.reverse();
                weights.reverse();
                let domain_sum =
                    self.domain().represented_start()? + self.domain().represented_end()?;
                let knots = curve
                    .knots
                    .iter()
                    .rev()
                    .map(|knot| &domain_sum - knot)
                    .collect();
                Self::nurbs(curve.degree, points, weights, knots)
            }
            CurveGeometry3::CircleArc(arc) => Ok(Self::from_parts(
                CurveGeometry3::CircleArc(reversed_ellipse_arc(
                    arc,
                    &self.domain().represented_domain()?,
                )),
                self.domain().clone(),
            )),
            CurveGeometry3::EllipseArc(arc) => Ok(Self::from_parts(
                CurveGeometry3::EllipseArc(reversed_ellipse_arc(
                    arc,
                    &self.domain().represented_domain()?,
                )),
                self.domain().clone(),
            )),
        })
    }

    /// Splits any supported finite curve at a certified interior parameter.
    ///
    /// Lines and rational Béziers use a local unit interval on each half.
    /// Planar and tensor images do likewise when both original endpoints
    /// have stored scalars. Otherwise both halves retain the source chart
    /// and the selected outer bounds. NURBS and conics keep native intervals.
    /// An exterior or boundary cut fails, as does an undecided comparison.
    pub fn split_at(&self, parameter: &Real) -> GeometryResult<(Self, Self)> {
        crate::context::strict(|| {
            if let CurveGeometry3::AffineImage(image) = &self.data.geometry {
                let (left, right) = image.source.split_at(parameter)?;
                let wrap = |source: Self| -> GeometryResult<Self> {
                    let same = source.has_certified_same_parameterization(&image.source);
                    let curve = Self::affine_image(source, image.transform.clone())?;
                    Ok(if same {
                        curve.retaining_parameterization_of(self)
                    } else {
                        curve
                    })
                };
                return Ok((wrap(left)?, wrap(right)?));
            }
            if self.domain().try_real_endpoints().is_none()
                && matches!(
                    self.data.geometry,
                    CurveGeometry3::PlanarImage(_) | CurveGeometry3::TensorImage(_)
                )
            {
                let parameter = Parameter::from_real(parameter.clone());
                if !self.domain().contains(&parameter)? {
                    return Err(GeometryError::ParameterOutsideDomain);
                }
                if parameter.compare(self.domain().start())? == Ordering::Equal
                    || parameter.compare(self.domain().end())? == Ordering::Equal
                {
                    return Err(GeometryError::SplitAtBoundary);
                }
                let left = ParameterRange::new(self.domain().start().clone(), parameter.clone())?;
                let right = ParameterRange::new(parameter, self.domain().end().clone())?;
                return Ok((
                    self.restrict_in_domain(left)?,
                    self.restrict_in_domain(right)?,
                ));
            }
            require_interior_parameter(&self.domain().represented_domain()?, parameter)?;
            match &self.data.geometry {
                CurveGeometry3::AffineImage(_) => unreachable!("affine split delegates above"),
                CurveGeometry3::Rotation(rotation) => Ok((
                    rotation
                        .restricted(rotation.domain.start(), parameter)?
                        .retaining_parameterization_of(self),
                    rotation
                        .restricted(parameter, rotation.domain.end())?
                        .retaining_parameterization_of(self),
                )),
                CurveGeometry3::Translation(line) => Ok((
                    line.restricted(&Real::zero(), parameter)?,
                    line.restricted(parameter, &Real::one())?,
                )),
                CurveGeometry3::PlanarImage(image) => Ok((
                    image.restricted(self.domain().represented_start()?, parameter)?,
                    image.restricted(parameter, self.domain().represented_end()?)?,
                )),
                CurveGeometry3::TensorImage(image) => Ok((
                    image.restricted(self.domain().represented_start()?, parameter)?,
                    image.restricted(parameter, self.domain().represented_end()?)?,
                )),
                CurveGeometry3::Line(line) => {
                    let split = line.start.lerp(&line.end, parameter);
                    Ok((
                        Self::line(line.start.clone(), split.clone())?,
                        Self::line(split, line.end.clone())?,
                    ))
                }
                CurveGeometry3::RationalBezier(curve) => {
                    let (left, right) =
                        split_homogeneous_bezier(curve.homogeneous_controls(), parameter);
                    Ok((
                        rational_bezier_from_homogeneous(left, Some(&curve.constant_coordinates))?,
                        rational_bezier_from_homogeneous(right, Some(&curve.constant_coordinates))?,
                    ))
                }
                CurveGeometry3::Nurbs(curve) => {
                    let (left, right) = split_nurbs_curve(curve, parameter)?;
                    Ok((
                        left.retaining_parameterization_of(self),
                        right.retaining_parameterization_of(self),
                    ))
                }
                CurveGeometry3::CircleArc(arc) => {
                    let (left, right) = split_ellipse_arc(
                        arc,
                        &self.domain().represented_domain()?,
                        parameter,
                        Curve3Kind::CircleArc,
                    )?;
                    Ok((
                        left.retaining_parameterization_of(self),
                        right.retaining_parameterization_of(self),
                    ))
                }
                CurveGeometry3::EllipseArc(arc) => {
                    let (left, right) = split_ellipse_arc(
                        arc,
                        &self.domain().represented_domain()?,
                        parameter,
                        Curve3Kind::EllipseArc,
                    )?;
                    Ok((
                        left.retaining_parameterization_of(self),
                        right.retaining_parameterization_of(self),
                    ))
                }
            }
        })
    }

    /// Returns the exact image over a strictly ordered source-parameter range.
    ///
    /// For a proper trim, lines, rational Béziers, planar images and tensor
    /// images use a local unit interval. NURBS and conics retain the source
    /// interval. A full represented domain keeps its original chart.
    /// The requested bounds must be represented, but comparisons against
    /// selected source endpoints need no scalar conversion. Use
    /// [restrict_source](Self::restrict_source) to retain an image chart.
    pub fn subcurve(&self, start: &Real, end: &Real) -> GeometryResult<Self> {
        crate::context::strict(|| {
            let domain = self.domain();
            let first = Parameter::from_real(start.clone());
            let last = Parameter::from_real(end.clone());
            if decided_order(compare_reals(start, end, crate::STRICT_PREDICATES))? != Ordering::Less
                || first.compare(domain.start())? == Ordering::Less
                || last.compare(domain.end())? == Ordering::Greater
            {
                return Err(GeometryError::InvalidParameterDomain);
            }
            if domain.try_real_endpoints().is_some()
                && first.compare(domain.start())? == Ordering::Equal
                && last.compare(domain.end())? == Ordering::Equal
            {
                return Ok(self.clone());
            }
            match &self.data.geometry {
                CurveGeometry3::AffineImage(image) => {
                    let source = image.source.subcurve(start, end)?;
                    let same = source.has_certified_same_parameterization(&image.source);
                    let curve = Self::affine_image(source, image.transform.clone())?;
                    Ok(if same {
                        curve.retaining_parameterization_of(self)
                    } else {
                        curve
                    })
                }
                CurveGeometry3::Rotation(rotation) => rotation.restricted(start, end),
                CurveGeometry3::Translation(line) => line.restricted(start, end),
                CurveGeometry3::PlanarImage(image) => image.restricted(start, end),
                CurveGeometry3::TensorImage(image) => image.restricted(start, end),
                CurveGeometry3::Line(_) => {
                    Self::line(self.evaluate_real(start)?, self.evaluate_real(end)?)
                }
                CurveGeometry3::RationalBezier(curve) => {
                    let controls = if decided_order(compare_reals(
                        start,
                        &Real::zero(),
                        crate::STRICT_PREDICATES,
                    ))? == Ordering::Equal
                    {
                        split_homogeneous_bezier(curve.homogeneous_controls(), end).0
                    } else {
                        let (_, right) =
                            split_homogeneous_bezier(curve.homogeneous_controls(), start);
                        let relative_end = ((end - start) / (Real::one() - start))
                            .map_err(GeometryError::Numeric)?;
                        split_homogeneous_bezier(&right, &relative_end).0
                    };
                    rational_bezier_from_homogeneous(controls, Some(&curve.constant_coordinates))
                }
                CurveGeometry3::Nurbs(_) => {
                    let mut selected = self.clone();
                    if decided_order(compare_reals(
                        end,
                        selected.domain().represented_end()?,
                        crate::STRICT_PREDICATES,
                    ))? == Ordering::Less
                    {
                        selected = selected.split_at(end)?.0;
                    }
                    if decided_order(compare_reals(
                        start,
                        selected.domain().represented_start()?,
                        crate::STRICT_PREDICATES,
                    ))? == Ordering::Greater
                    {
                        selected = selected.split_at(start)?.1;
                    }
                    Ok(selected)
                }
                CurveGeometry3::CircleArc(arc) | CurveGeometry3::EllipseArc(arc) => {
                    let geometry = EllipseArc3 {
                        angle_at_start: ellipse_arc_angle(
                            arc,
                            &self.domain().represented_domain()?,
                            start,
                        ),
                        ..arc.clone()
                    };
                    Ok(Self::from_parts(
                        if matches!(self.data.geometry, CurveGeometry3::CircleArc(_)) {
                            CurveGeometry3::CircleArc(geometry)
                        } else {
                            CurveGeometry3::EllipseArc(geometry)
                        },
                        ParameterDomain::new(start.clone(), end.clone())?,
                    )
                    .retaining_parameterization_of(self))
                }
            }
        })
    }

    /// Locates every certified exact parameter whose image is `point`.
    ///
    /// Accepts authored points and retained selected points. Selected inputs use
    /// complete native-line, rational Bézier, NURBS, admitted tensor-source,
    /// planar-source and affine-image inverses where available. Retained rotations
    /// can also recognize a selected endpoint. Other selected input families
    /// report unsupported parameter location.
    /// Rational Bézier and NURBS queries retain selected algebraic roots even
    /// without a stored `Real` view. All three coordinates must be certified;
    /// a planar projection alone is not spatial incidence. Self-intersections
    /// may return more than one parameter. A partly constant native NURBS
    /// returns [`CurveParameterLocation::Components`] when its preimage
    /// contains a whole knot span. A native NURBS with all controls equal
    /// returns [`CurveParameterLocation::EntireDomain`] for their common point.
    ///
    /// For a represented point on a line, one certified nonzero direction
    /// coordinate supplies a candidate. The remaining coordinates decide
    /// incidence. A selected line query can likewise be excluded by any certified
    /// nonzero normal residual. A rational Bézier inverse can try another coordinate
    /// plane when variation or planar incidence is undecided. It checks each
    /// returned parameter on the spatial curve. On a circle or ellipse a certified
    /// open half-plane can determine the phase modulo a full turn even if the
    /// principal quadrant is unresolved. The finite angular domain selects the
    /// admissible lifts. On a native full-turn arc, a proved match at either
    /// endpoint yields both parameters in increasing order, even when the other
    /// endpoint's trigonometric coordinates cannot be compared directly.
    ///
    /// For a retained rotation, a certified endpoint match determines every
    /// visit, including the two limits of a full turn. Otherwise the origin
    /// and query must both have stored coordinates. The inverse checks axial
    /// position and radius before lifting the angle into the signed chart.
    /// If coordinates are missing, an unresolved endpoint proof retains its
    /// error. Otherwise the missing view returns [`GeometryError::UnsupportedParameterLocation`].
    ///
    /// A retained translation has at most one visit. A translated source frame
    /// or control can suggest a parameter, but only exact point equality
    /// certifies that visit. Independently described points can also use a
    /// varying coordinate with two scalar views. If neither this nor an
    /// endpoint or constant-coordinate proof decides the query, an unresolved
    /// predicate or unsupported parameter location remains an error.
    ///
    /// Native line, conic, Bézier and NURBS queries and retained
    /// translations and rotations report refused visit buffers as
    /// [`GeometryError::Numeric`] with `Problem::Exhausted`. Discard the
    /// failed attempt and retry on the original curve. This does not
    /// bound storage inside exact scalar or spline operations.
    pub fn parameters_of(
        &self,
        point: impl Into<GeometricPoint3>,
    ) -> GeometryResult<CurveParameterLocation> {
        let point = point.into();
        crate::context::strict(|| {
            if let CurveGeometry3::AffineImage(image) = &self.data.geometry {
                return image.parameters_of(&point);
            }
            if let CurveGeometry3::Rotation(rotation) = &self.data.geometry {
                return location::locate_rotation_parameters(self, rotation, &point);
            }
            if let CurveGeometry3::Translation(line) = &self.data.geometry {
                return line.parameters_of(self.domain(), &point);
            }
            if let CurveGeometry3::PlanarImage(image) = &self.data.geometry {
                return image.parameters_of(&point);
            }
            if let CurveGeometry3::RationalBezier(curve) = &self.data.geometry {
                return locate_rational_bezier_parameters(self, curve, &point);
            }
            if let CurveGeometry3::Nurbs(curve) = &self.data.geometry {
                return locate_nurbs_parameters(curve, &point);
            }
            if let CurveGeometry3::TensorImage(image) = &self.data.geometry {
                if let Some(coordinates) = point.try_coordinates() {
                    match image.parameters_of(coordinates) {
                        Err(GeometryError::UnsupportedParameterLocation) => {}
                        Err(GeometryError::PlanarCurve(hypercurve::ExactCurveError::Blocked(
                            cause,
                        ))) if cause.reason() == hypercurve::UncertaintyReason::Unsupported => {}
                        result => return result,
                    }
                }
                return image.mapped_parameters_of(self, &point);
            }
            if point.try_coordinates().is_none() {
                return match &self.data.geometry {
                    CurveGeometry3::Line(line) => self.selected_line_parameters(line, &point),
                    _ => Err(GeometryError::UnsupportedParameterLocation),
                };
            }
            let point = point
                .try_coordinates()
                .expect("authored point handled above");
            match &self.data.geometry {
                CurveGeometry3::AffineImage(_) => {
                    unreachable!("retained affine query handled above")
                }
                CurveGeometry3::Rotation(_) => unreachable!("rotation query handled above"),
                CurveGeometry3::Translation(_) => unreachable!("translation query handled above"),
                CurveGeometry3::PlanarImage(_) => {
                    unreachable!("retained point query handled above")
                }
                CurveGeometry3::TensorImage(_) => unreachable!("retained query handled above"),
                CurveGeometry3::Line(line) => locate_line_parameter(self, line, point),
                CurveGeometry3::RationalBezier(_) => unreachable!("retained query handled above"),
                CurveGeometry3::CircleArc(arc) | CurveGeometry3::EllipseArc(arc) => {
                    locate_ellipse_arc_parameters(self, arc, point)
                }
                CurveGeometry3::Nurbs(_) => unreachable!("retained query handled above"),
            }
        })
    }

    /// Transport one curve under the supplied affine map with a fresh metric cache.
    /// Model transforms share the same scale proof across several carriers.
    pub(crate) fn transformed(&self, transform: &Matrix4) -> GeometryResult<Self> {
        self.transformed_with_metric(&TransformMetric::new(transform))
    }

    /// Transform the defining data in the original chart. Rational controls
    /// and planar or tensor frames accept affine transport. A rotation can
    /// retain its entire orbit as an affine image if similarity fails.
    /// Native conic arcs require a similarity or an isometry on their own
    /// plane. Propagate frame, arithmetic and reconstruction errors.
    pub(crate) fn transformed_with_metric(
        &self,
        metric: &TransformMetric<'_>,
    ) -> GeometryResult<Self> {
        let transform = metric.matrix();
        match &self.data.geometry {
            CurveGeometry3::AffineImage(_) => Self::affine_image(self.clone(), transform.clone()),
            CurveGeometry3::Rotation(rotation) => match rotation.transformed(metric) {
                Err(GeometryError::UnsupportedTransform) => {
                    Self::affine_image(self.clone(), transform.clone())
                }
                result => result,
            },
            CurveGeometry3::Translation(line) => Self::translation(
                line.origin.transformed(transform)?,
                transform.transform_direction3(&line.displacement),
            ),
            CurveGeometry3::PlanarImage(image) => image.transformed(transform),
            CurveGeometry3::TensorImage(image) => image.transformed(transform),
            CurveGeometry3::Line(line) => Self::line(
                transform_point(transform, &line.start)?,
                transform_point(transform, &line.end)?,
            ),
            CurveGeometry3::RationalBezier(curve) => Self::rational_bezier(
                transform_points(transform, &curve.control_points)?,
                curve.weights.clone(),
            ),
            CurveGeometry3::Nurbs(curve) => Self::nurbs(
                curve.degree,
                transform_points(transform, &curve.control_points)?,
                curve.weights.clone(),
                curve.knots.clone(),
            ),
            CurveGeometry3::CircleArc(arc) | CurveGeometry3::EllipseArc(arc) => {
                let (x, y, scale) = metric.arc_frame(&arc.x, &arc.y)?;
                let transformed = EllipseArcExactData {
                    circle: matches!(self.data.geometry, CurveGeometry3::CircleArc(_)),
                    center: transform_point(transform, &arc.center)?,
                    x,
                    y,
                    x_radius: &arc.x_radius * &scale,
                    y_radius: &arc.y_radius * &scale,
                    domain_start: self.domain().represented_start()?.clone(),
                    domain_end: self.domain().represented_end()?.clone(),
                    angle_at_start: arc.angle_at_start.clone(),
                    direction: arc.direction,
                };
                Self::from_exact_data(Curve3ExactData::EllipseArc(Box::new(transformed)))
            }
        }
    }
}

impl RationalBezier3 {
    /// Weight the authored curve controls once, preserving their order for evaluation and subdivision.
    fn homogeneous_controls(&self) -> &[HomogeneousPoint3] {
        self.homogeneous_controls
            .get_or_init(|| weighted_controls(&self.control_points, &self.weights))
    }
}

impl NurbsCurve3 {
    /// Weight the authored curve controls once, preserving their order for evaluation and subdivision.
    fn homogeneous_controls(&self) -> &[HomogeneousPoint3] {
        self.homogeneous_controls
            .get_or_init(|| weighted_controls(&self.control_points, &self.weights))
    }
}

impl RationalBezierSurface {
    /// Form (wx, wy, wz, w) for each control on first use and borrow the cached rows thereafter.
    fn homogeneous_controls(&self) -> &[Vec<HomogeneousPoint3>] {
        self.homogeneous_controls.get_or_init(|| {
            self.control_points
                .iter()
                .zip(&self.weights)
                .map(|(points, weights)| weighted_controls(points, weights))
                .collect()
        })
    }
}

impl NurbsSurface {
    /// Borrow the native knots and candidate span indices along one parameter axis.
    /// Repeated interior knots can give zero-width spans in this range.
    fn knot_spans(&self, axis: TensorAxis) -> (&[Real], std::ops::Range<usize>) {
        match axis {
            TensorAxis::U => (&self.u_knots, self.u_degree..self.control_points[0].len()),
            TensorAxis::V => (&self.v_knots, self.v_degree..self.control_points.len()),
        }
    }

    /// A clamped chart with exactly degree-plus-one controls on each axis
    /// uses one polynomial cell throughout its closed parameter domain.
    fn is_single_span(&self) -> bool {
        self.control_points.len() == self.v_degree + 1
            && self.control_points[0].len() == self.u_degree + 1
    }

    /// Form (wx, wy, wz, w) for each control on first use and borrow the cached rows thereafter.
    fn homogeneous_controls(&self) -> &[Vec<HomogeneousPoint3>] {
        self.homogeneous_controls.get_or_init(|| {
            self.control_points
                .iter()
                .zip(&self.weights)
                .map(|(points, weights)| weighted_controls(points, weights))
                .collect()
        })
    }
}

impl HomogeneousPoint3 {
    /// Multiply each spatial component by the supplied weight and retain that weight.
    fn from_affine(point: &Point3, weight: &Real) -> Self {
        Self {
            x: &point.x * weight,
            y: &point.y * weight,
            z: &point.z * weight,
            w: weight.clone(),
        }
    }

    /// Interpolate all four components before division, as required by rational subdivision.
    fn lerp(&self, other: &Self, parameter: &Real) -> Self {
        let one_minus = Real::one() - parameter;
        Self {
            x: &one_minus * &self.x + parameter * &other.x,
            y: &one_minus * &self.y + parameter * &other.y,
            z: &one_minus * &self.z + parameter * &other.z,
            w: &one_minus * &self.w + parameter * &other.w,
        }
    }

    /// Divide the spatial numerators by the common weight. Failed scalar division propagates.
    fn project(&self) -> GeometryResult<Point3> {
        Ok(Point3::new(
            (&self.x / &self.w).map_err(GeometryError::Numeric)?,
            (&self.y / &self.w).map_err(GeometryError::Numeric)?,
            (&self.z / &self.w).map_err(GeometryError::Numeric)?,
        ))
    }
}

/// Supported exact surface family.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub enum SurfaceKind {
    /// Unbounded parameterized plane.
    Plane,
    /// Circular cylinder.
    Cylinder,
    /// Sphere.
    Sphere,
    /// Right circular cone.
    Cone,
    /// Non-self-intersecting ring torus.
    Torus,
    /// Linear extrusion of a finite exact profile curve.
    Extrusion,
    /// Full revolution of a finite exact profile curve.
    Revolution,
    /// Tensor-product rational Bézier surface.
    RationalBezier,
    /// Finite non-periodic tensor-product NURBS surface.
    Nurbs,
}

/// Parameter direction retained by a tensor-product iso-curve.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub enum SurfaceIsoAxis {
    /// Vary `u` while holding `v` constant.
    U,
    /// Vary `v` while holding `u` constant.
    V,
}

/// Owned defining data for reconstruction, geometric comparisons and native exchange.
/// The variants omit cached bounds and homogeneous grids. Replay validates the
/// coefficients and rebuilds each domain through the corresponding constructor.
#[derive(Clone, Debug)]
pub(crate) enum SurfaceExactData {
    /// An unbounded affine chart whose two tangent vectors need only be independent.
    Plane {
        /// Image of the chart origin.
        origin: Point3,
        /// Spatial displacement for a unit increase of the first coordinate.
        u: Vector3,
        /// Spatial displacement for a unit increase of the second coordinate.
        v: Vector3,
    },
    /// A positive-radius circle swept along the frame axis.
    Cylinder {
        /// Axis point at zero axial coordinate.
        origin: Point3,
        /// Unit radial direction at zero longitude.
        x: Vector3,
        /// Unit radial direction at a positive quarter turn.
        y: Vector3,
        /// Unit axial direction completing the right-handed frame.
        axis: Vector3,
        /// Positive perpendicular distance to the cylinder axis.
        radius: Real,
    },
    /// Longitude and latitude on a sphere with a fixed prime meridian.
    Sphere {
        /// Center shared by all great circles.
        center: Point3,
        /// Unit radial direction at zero longitude.
        x: Vector3,
        /// Unit radial direction at a positive quarter turn.
        y: Vector3,
        /// Unit axial direction completing the right-handed frame.
        axis: Vector3,
        /// Positive distance from the center to every point.
        radius: Real,
    },
    /// One nappe with the apex included at slant distance zero.
    Cone {
        /// Common image of all angles at zero slant distance.
        apex: Point3,
        /// Unit radial direction at zero longitude.
        x: Vector3,
        /// Unit radial direction at a positive quarter turn.
        y: Vector3,
        /// Unit axial direction completing the right-handed frame.
        axis: Vector3,
        /// Angle in radians from the positive axis to a ruling, strictly between 0 and π/2.
        semi_angle: Real,
    },
    /// A ring torus with independent major and tube angles.
    Torus {
        /// Center of the circle traced by the tube centers.
        center: Point3,
        /// Unit radial direction at zero longitude.
        x: Vector3,
        /// Unit radial direction at a positive quarter turn.
        y: Vector3,
        /// Unit axial direction completing the right-handed frame.
        axis: Vector3,
        /// Distance from the axis to the tube center, strictly greater than the tube radius.
        major_radius: Real,
        /// Positive radius of each circular tube section.
        minor_radius: Real,
    },
    /// A finite curve translated by every real multiple of one nonzero vector.
    Extrusion {
        /// Spatial directrix at v = 0, with its u domain.
        profile: Box<Curve3ExactData>,
        /// Translation per unit v, retaining the authored length.
        direction: Vector3,
    },
    /// A complete turn of a finite profile about an oriented unit axis.
    Revolution {
        /// Spatial meridian at u = 0, with its v domain.
        profile: Box<Curve3ExactData>,
        /// Fixed point on the axis used as the rotation center.
        axis_origin: Point3,
        /// Unit vector defining positive rotation by the right-hand rule.
        axis: Vector3,
    },
    /// A positive-weight tensor in Bernstein form on the unit square.
    RationalBezier {
        /// Affine control grid in v rows of increasing u index.
        control_points: Vec<Vec<Point3>>,
        /// Positive homogeneous factors indexed exactly like the control grid.
        weights: Vec<Vec<Real>>,
    },
    /// A clamped rational tensor with independent native knot domains.
    Nurbs {
        /// Degree of the spline along each row.
        u_degree: usize,
        /// Degree of the spline along each column.
        v_degree: usize,
        /// Affine control grid in v rows of increasing u index.
        control_points: Vec<Vec<Point3>>,
        /// Positive homogeneous factors indexed exactly like the control grid.
        weights: Vec<Vec<Real>>,
        /// Full clamped knot vector for the row basis, with multiplicities.
        u_knots: Vec<Real>,
        /// Full clamped knot vector for the column basis, with multiplicities.
        v_knots: Vec<Real>,
    },
}

/// Conservative exact model-space extent of a surface.
#[derive(Clone, Debug)]
pub enum SurfaceBounds {
    /// The surface is unbounded in model space.
    Unbounded,
    /// The entire surface lies inside this exact axis-aligned box.
    Bounded(
        /// Conservative enclosure in world axes. Individual extrema may be unattained.
        Box<Aabb>,
    ),
}

/// Canonical domain of one surface parameter axis.
#[derive(Clone, Debug)]
pub enum SurfaceParameterDomain {
    /// Every real parameter is accepted.
    Unbounded,
    /// A finite closed exact interval.
    Closed(
        /// Inclusive bounds in this axis’s native parameter, including selected endpoints.
        ParameterRange,
    ),
    /// A periodic parameter with canonical start and positive period.
    Periodic {
        /// Canonical period start.
        start: Real,
        /// Positive exact period.
        period: Real,
    },
    /// A closed lower bound with no upper bound.
    LowerBounded {
        /// Inclusive exact lower bound.
        start: Real,
    },
}

/// Canonical two-dimensional parameter domain of a surface.
#[derive(Clone, Debug)]
pub struct SurfaceDomain {
    /// Admissible first coordinates of the authored chart.
    u: SurfaceParameterDomain,
    /// Admissible second coordinates of the authored chart.
    v: SurfaceParameterDomain,
}

impl SurfaceDomain {
    /// Returns the u-axis domain.
    pub const fn u(&self) -> &SurfaceParameterDomain {
        &self.u
    }

    /// Returns the v-axis domain.
    pub const fn v(&self) -> &SurfaceParameterDomain {
        &self.v
    }
}

/// First partial derivatives of a parametric surface.
#[derive(Clone, Debug)]
pub struct SurfacePartials {
    /// Spatial derivative with v held fixed, including any selected source relation.
    u: GeometricVector3,
    /// Spatial derivative with u held fixed. Its order after u fixes the normal orientation.
    v: GeometricVector3,
}

/// Exact intersection between a finite spatial curve and a surface.
#[derive(Clone, Debug)]
pub enum CurveSurfaceIntersection {
    /// The finite curve does not meet the surface.
    None,
    /// The finite curve meets the surface at isolated exact points.
    Points(
        /// Each contact pairs the spatial image with its curve parameter and root classification.
        Vec<CurveSurfacePoint>,
    ),
    /// A finite exact subinterval of the curve belongs to the surface.
    Overlap(
        /// Closed range in the original curve chart on which every point belongs to the surface.
        crate::ParameterRange,
    ),
    /// Multiple coincident ranges, or isolated points together with ranges.
    /// Points contained in an overlap closure are omitted from the point list.
    Components(
        /// Disjoint overlap ranges and the isolated contacts that remain outside them.
        CurveSurfaceComponents,
    ),
    /// The entire finite curve belongs to the surface.
    Contained,
}

/// One isolated exact curve/surface intersection.
#[derive(Clone, Debug)]
pub struct CurveSurfacePoint {
    /// Parameter on the spatial curve.
    pub parameter: Parameter,
    /// Exact model-space point, retaining selected source evidence when needed.
    pub point: GeometricPoint3,
    /// Certified first-order root or finite-boundary classification.
    pub kind: CurveSurfaceContactKind,
}

/// Complete isolated and coincident components in the spatial curve's chart.
#[derive(Clone, Debug)]
pub struct CurveSurfaceComponents {
    /// Isolated contacts after removing points covered by closed overlaps.
    points: Vec<CurveSurfacePoint>,
    /// Maximal disjoint intervals of coincidence in the curve parameter.
    overlaps: Vec<crate::ParameterRange>,
}

impl CurveSurfaceComponents {
    /// Borrows isolated contacts outside every coincident range.
    pub fn points(&self) -> &[CurveSurfacePoint] {
        &self.points
    }

    /// Borrows the disjoint maximal closed coincident ranges.
    pub fn overlaps(&self) -> &[crate::ParameterRange] {
        &self.overlaps
    }
}

/// Certified first-order classification of an isolated intersection.
///
/// For isolated equation roots this distinguishes a simple zero from a repeated
/// zero of the supporting equation; it does not report an exact integer
/// multiplicity. At a smooth vertical event of an implicit graph the
/// derivative can use a regular local coordinate even when the graph
/// parameter itself has no finite velocity. At a spline joint, `Simple` requires simple zeros on every incident span, while `Repeated`
/// records a repeated zero on at least one incident span. Neither establishes
/// smoothness or the global crossing direction at a nonsmooth joint.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub enum CurveSurfaceContactKind {
    /// Each incident span has a nonzero first derivative of its contact equation.
    Simple,
    /// At least one incident span has zero first derivative of its contact equation.
    Repeated,
    /// A coincident support meets the finite surface only at a clipping boundary.
    /// This does not claim a simple or repeated root of the supporting equation.
    Boundary,
}

/// Exact retained intersection between two supported parameterized surfaces.
#[derive(Clone, Debug)]
pub enum SurfaceSurfaceIntersection {
    /// The surfaces do not meet.
    None,
    /// The surfaces denote the same complete carrier.
    Coincident,
    /// The intersection is the complete bounded domain of one surface,
    /// exactly contained in the other surface's carrier.
    ContainedSurface(
        /// Operand whose full domain supplies the common patch.
        SurfaceIntersectionOperand,
    ),
    /// The surfaces share a single isolated point.
    Point(
        /// Spatial solution, retaining the generating parameter if selected.
        Box<GeometricPoint3>,
    ),
    /// The surfaces meet at multiple isolated exact points.
    Points(
        /// Distinct isolated images with their exact point representations.
        Vec<GeometricPoint3>,
    ),
    /// The surfaces share a single unbounded straight line.
    Line(
        /// An anchor and direction spanning the common line for all real parameters.
        Box<SurfaceIntersectionLine>,
    ),
    /// Multiple unbounded line descriptions. For a plane parallel to
    /// extrusion rulings there is one entry per isolated profile visit.
    /// Distinct visits can generate the same spatial line, even with the
    /// same anchor.
    Lines(
        /// Each line has a spatial anchor and direction.
        Vec<SurfaceIntersectionLine>,
    ),
    /// The surfaces meet in one exact lower-bounded ray.
    Ray(
        /// The spatial half-line and its two affine chart images share one lower bound.
        Box<SurfaceIntersectionRay>,
    ),
    /// The surfaces meet in multiple exact lower-bounded rays.
    Rays(
        /// Each generator retains its direction and both operand charts, even at a shared apex.
        Vec<SurfaceIntersectionRay>,
    ),
    /// The surfaces meet in one exact full circle.
    Circle(
        /// Circular spatial carrier traversing a complete turn.
        Curve3,
    ),
    /// The surfaces meet in multiple exact full circles.
    Circles(
        /// Full spatial circles, each retaining its own frame and radius.
        Vec<Curve3>,
    ),
    /// The surfaces meet in one exact full noncircular ellipse.
    Ellipse(
        /// Closed spatial carrier with both semi-axis vectors and a full angular sweep.
        Curve3,
    ),
    /// One finite spatial branch with a chart record for each operand.
    /// Either chart may be unavailable, for example after internal atlas conversion.
    Curve(
        /// The spatial curve owns the common parameter used to evaluate available charts.
        Box<SurfaceIntersectionCurve>,
    ),
    /// Multiple finite branches with per-operand chart availability.
    /// Branches may share singular or event endpoints.
    Curves(
        /// Each trace retains its own domain, operand evidence and any endpoint contacts.
        Vec<SurfaceIntersectionCurve>,
    ),
    /// The result mixes isolated points or different forms of curve evidence.
    Components(
        /// Isolated points, bare spatial curves and traces grouped by the evidence they carry.
        Box<SurfaceIntersectionComponents>,
    ),
}

/// Exact components of a surface intersection with multiple kinds of evidence.
///
/// Spatial branches in `curves` have no attached chart records. Branches in
/// `surface_curves` track each chart separately. An unavailable mapping fails
/// explicitly on evaluation. At least two of the three collections are nonempty in
/// relations produced by [`Surface::intersect_surface`].
#[derive(Clone, Debug)]
pub struct SurfaceIntersectionComponents {
    /// Isolated spatial solutions, including points without scalar coordinates.
    points: Vec<GeometricPoint3>,
    /// Spatial branches stored without surface parameter maps.
    curves: Vec<Curve3>,
    /// Branches with per-operand chart records and image evidence.
    surface_curves: Vec<SurfaceIntersectionCurve>,
}

impl SurfaceSurfaceIntersection {
    /// Choose the public result for isolated spatial images and finite
    /// traces. Callers establish isolation and remove duplicate points.
    fn from_points_and_traces(
        mut points: Vec<GeometricPoint3>,
        mut curves: Vec<SurfaceIntersectionCurve>,
    ) -> Self {
        match (points.len(), curves.len()) {
            (0, 0) => Self::None,
            (1, 0) => Self::Point(Box::new(points.pop().expect("one point"))),
            (_, 0) => Self::Points(points),
            (0, 1) => Self::Curve(Box::new(curves.pop().expect("one curve"))),
            (0, _) => Self::Curves(curves),
            _ => Self::Components(Box::new(SurfaceIntersectionComponents::new(
                points,
                Vec::new(),
                curves,
            ))),
        }
    }

    /// Detect a retained trace with neither operand image certified, as
    /// produced by internal atlas sectioning. Face trimming rejects these
    /// traces. Spatial curves without chart records bypass this check.
    pub(crate) fn has_curve_without_operand_pcurves(&self) -> bool {
        let unavailable =
            |curve: &SurfaceIntersectionCurve| curve.image_certificates == [false, false];
        match self {
            Self::Curve(curve) => unavailable(curve),
            Self::Curves(curves) => curves.iter().any(unavailable),
            Self::Components(components) => components.surface_curves.iter().any(unavailable),
            _ => false,
        }
    }
}

impl SurfaceIntersectionComponents {
    /// Group already classified components. Debug builds require at least two nonempty collections.
    pub(crate) fn new(
        points: Vec<GeometricPoint3>,
        curves: Vec<Curve3>,
        surface_curves: Vec<SurfaceIntersectionCurve>,
    ) -> Self {
        debug_assert!(
            usize::from(!points.is_empty())
                + usize::from(!curves.is_empty())
                + usize::from(!surface_curves.is_empty())
                >= 2
        );
        Self {
            points,
            curves,
            surface_curves,
        }
    }

    /// Returns the isolated exact point components.
    pub fn points(&self) -> &[GeometricPoint3] {
        &self.points
    }

    /// Returns exact spatial curve components without retained pcurves.
    pub fn curves(&self) -> &[Curve3] {
        &self.curves
    }

    /// Returns branches with per-operand chart records, including unavailable mappings.
    pub fn surface_curves(&self) -> &[SurfaceIntersectionCurve] {
        &self.surface_curves
    }

    /// Exchange operand evidence on each trace without reordering the components.
    fn swapped(mut self) -> Self {
        self.surface_curves = self
            .surface_curves
            .into_iter()
            .map(SurfaceIntersectionCurve::swapped)
            .collect();
        self
    }
}

/// One exact finite surface/surface intersection curve and its two pcurves.
///
/// Each available pcurve maps the spatial parameter into its operand's chart.
/// [`Self::polynomial_contact_exponent`] exposes factor multiplicity when the
/// section retains that evidence.
#[derive(Clone, Debug)]
pub struct SurfaceIntersectionCurve {
    /// Spatial image and common parameter domain used by both pcurves.
    curve: Curve3,
    /// Parameter mapping on the first operand, which can be unavailable.
    first_pcurve: SurfaceIntersectionPcurve,
    /// Parameter mapping on the second operand, which can be unavailable.
    second_pcurve: SurfaceIntersectionPcurve,
    /// Whole-image correspondence established for each operand, in argument order.
    image_certificates: [bool; 2],
    /// Factor order established from the selected branch or the native patch equation.
    polynomial_contact_exponent: Option<usize>,
    /// Contacts of the section endpoints with trimming edges on the first operand.
    first_boundary_contacts: SurfaceIntersectionBoundaryContacts,
    /// Contacts of the section endpoints with trimming edges on the second operand.
    second_boundary_contacts: SurfaceIntersectionBoundaryContacts,
}

/// Exact model-space support evidence for one trimmed face-boundary contact.
///
/// The support curve and its canonical parameter survive subsequent edge
/// splits. This lets topology recover the current edge or vertex by identity
/// instead of re-solving incidence from independently formed coordinates.
#[derive(Clone, Debug)]
pub(crate) struct SurfaceIntersectionBoundaryContact {
    /// Spatial carrier of the contacted boundary edge before any subsequent split.
    curve: Curve3,
    /// Canonical preimage on the boundary carrier, used to test current edge trims.
    parameter: Parameter,
    /// Original edge parameter available for reuse across affine edge uses.
    affine_parameter: Option<Parameter>,
    /// Exact contact in the face chart for splitting the matching pcurve.
    pcurve_point: hypercurve::CurvePoint2,
    /// Shared spatial image from which a split vertex can be staged.
    spatial_point: GeometricPoint3,
}

impl SurfaceIntersectionBoundaryContact {
    /// Bundle the caller’s incidence evidence without projecting or comparing the points again.
    pub(crate) fn new(
        curve: Curve3,
        parameter: Parameter,
        affine_parameter: Option<Parameter>,
        pcurve_point: hypercurve::CurvePoint2,
        spatial_point: GeometricPoint3,
    ) -> Self {
        Self {
            curve,
            parameter,
            affine_parameter,
            pcurve_point,
            spatial_point,
        }
    }

    /// Borrow the carrier used to identify candidate edges after a split.
    pub(crate) const fn curve(&self) -> &Curve3 {
        &self.curve
    }

    /// Borrow the edge parameter against which current trims are checked.
    pub(crate) const fn parameter(&self) -> &Parameter {
        &self.parameter
    }

    /// The same spatial preimage before canonicalization, retained from a
    /// certified affine pcurve contact. All incident affine uses can consume
    /// this representative without reconstructing the contact's coordinates.
    pub(crate) const fn affine_parameter(&self) -> Option<&Parameter> {
        self.affine_parameter.as_ref()
    }

    /// Borrow the face coordinates for the incident edge use.
    pub(crate) const fn pcurve_point(&self) -> &hypercurve::CurvePoint2 {
        &self.pcurve_point
    }

    /// Borrow the vertex image, preserving any selected parameter evidence.
    pub(crate) const fn spatial_point(&self) -> &GeometricPoint3 {
        &self.spatial_point
    }
}

/// Boundary incidences for one operand, grouped by trace traversal.
/// Several edges may meet at an endpoint. Empty lists carry no incidence proof.
#[derive(Clone, Debug, Default)]
struct SurfaceIntersectionBoundaryContacts {
    /// Candidate owners at the first point of the current traversal.
    start: Vec<SurfaceIntersectionBoundaryContact>,
    /// Candidate owners at the last point of the current traversal.
    end: Vec<SurfaceIntersectionBoundaryContact>,
}

/// Identifies an operand of a surface intersection.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub enum SurfaceIntersectionOperand {
    /// The first surface passed to the intersection query.
    First,
    /// The second surface passed to the intersection query.
    Second,
}

impl SurfaceIntersectionOperand {
    /// Track the same surface after reversing the order of the query operands.
    const fn swapped(self) -> Self {
        match self {
            Self::First => Self::Second,
            Self::Second => Self::First,
        }
    }
}

/// Exact surface-parameter image of a retained intersection curve.
#[derive(Clone, Debug)]
pub struct SurfaceIntersectionPcurve {
    /// Spatial parameters accepted before mapping to the source chart.
    domain: ParameterRange,
    /// Multiplier in `source = source_scale * spatial + source_offset`.
    source_scale: Real,
    /// Translation in the source chart, composed with trims and reversals.
    source_offset: Real,
    /// Recipe for turning the mapped source parameter into surface coordinates.
    mapping: SurfaceIntersectionPcurveMapping,
}

/// Materialized exact Hypercurve pcurve and its spatial-parameter map.
#[derive(Clone, Debug)]
pub struct MaterializedSurfacePcurve {
    /// Oriented planar carrier in its own parameter chart.
    curve: Curve2,
    /// Map from that carrier’s parameter back to the spatial intersection parameter.
    correspondence: SurfacePcurveCorrespondence,
}

/// Exact correspondence from a materialized pcurve to its retained spatial
/// intersection curve.
#[derive(Clone, Debug)]
pub enum SurfacePcurveCorrespondence {
    /// `spatial_parameter = scale * pcurve_parameter + offset`.
    Affine {
        /// Nonzero exact scale.
        scale: Real,
        /// Exact offset.
        offset: Real,
    },
    /// The pcurve's directed angular sweep fraction spans the spatial curve
    /// domain.
    AngularSweep {
        /// Spatial parameter at the pcurve sweep start.
        spatial_start: Real,
        /// Spatial parameter at the pcurve sweep end.
        spatial_end: Real,
    },
}

impl SurfacePcurveCorrespondence {
    /// Returns affine coefficients, or `None` for angular sweep
    /// correspondence.
    pub const fn affine_coefficients(&self) -> Option<(&Real, &Real)> {
        match self {
            Self::Affine { scale, offset } => Some((scale, offset)),
            Self::AngularSweep { .. } => None,
        }
    }
}

/// Evaluate a surface chart at the source parameter after applying the retained affine map.
#[derive(Clone, Debug)]
enum SurfaceIntersectionPcurveMapping {
    /// No operand chart is available. Evaluation reports an unsupported intersection.
    Unsupported,
    /// Evaluate a native planar curve directly in the authored surface chart.
    RetainedCurve {
        /// Exact UV carrier with its own parameter selection.
        curve: Curve2,
    },
    /// Express an on-plane spatial image in the plane’s potentially oblique basis.
    PlaneProjection {
        /// Spatial source evaluated or projected before taking chart coordinates.
        spatial: Curve3,
        /// Spatial point assigned chart coordinates (0, 0).
        origin: Point3,
        /// Displacement for one unit of u at fixed v.
        u: Vector3,
        /// Independent displacement for one unit of v at fixed u.
        v: Vector3,
    },
    /// Intersect each translated profile ruling with a plane. The profile parameter
    /// occupies one axis and the solved ruling coordinate occupies the other.
    LinearPlaneSection {
        /// Spatial curve giving the zero-displacement point of each ruling.
        profile: Curve3,
        /// Reference point for the plane equation.
        plane_origin: Point3,
        /// Normal used to measure both the residual and the ruling displacement.
        plane_normal: Vector3,
        /// Known nonzero dot product of the normal and the ruling displacement.
        denominator: Real,
        /// Chart axis whose coordinate equals the profile parameter.
        profile_axis: TensorAxis,
        /// Multiplier converting the solved ruling fraction to a native chart increment.
        coefficient_scale: Real,
        /// Native ruling coordinate at zero displacement.
        coefficient_offset: Real,
    },
    /// Vary u with the mapped source parameter along a constant-v trace.
    TensorIsoV {
        /// Fixed v coordinate in the operand chart.
        constant: Real,
    },
    /// Vary v with the mapped source parameter along a constant-u trace.
    TensorIsoU {
        /// Fixed u coordinate in the operand chart.
        constant: Real,
    },
}

/// Parameter axis carrying the profile of a translated patch or the independent coordinate of a graph.
#[derive(Clone, Copy, Debug)]
enum TensorAxis {
    /// The profile or graph parameter runs along u.
    U,
    /// The profile or graph parameter runs along v.
    V,
}

impl TensorAxis {
    /// Exchange two chart entries for a v-profile. The permutation is its own
    /// inverse, so it also takes (u,v) entries back to (profile,ruling) order.
    fn exchange_if_v<T>(self, first: T, second: T) -> (T, T) {
        match self {
            Self::U => (first, second),
            Self::V => (second, first),
        }
    }
}

impl SurfaceIntersectionCurve {
    /// Moves one iso pcurve into an equivalent periodic surface chart. The
    /// caller proves that each nonzero displacement is a whole surface period.
    pub(crate) fn translated_iso_pcurve(
        &self,
        operand: SurfaceIntersectionOperand,
        u: &Real,
        v: &Real,
    ) -> GeometryResult<Self> {
        let mut result = self.clone();
        let pcurve = match operand {
            SurfaceIntersectionOperand::First => &mut result.first_pcurve,
            SurfaceIntersectionOperand::Second => &mut result.second_pcurve,
        };
        match &mut pcurve.mapping {
            SurfaceIntersectionPcurveMapping::TensorIsoU { constant } => {
                *constant += u;
                pcurve.source_offset += v;
            }
            SurfaceIntersectionPcurveMapping::TensorIsoV { constant } => {
                *constant += v;
                pcurve.source_offset += u;
            }
            _ => return Err(GeometryError::UnsupportedIntersection),
        }
        Ok(result)
    }

    /// Start a trace with both image certificates set and no contact evidence.
    /// Callers must establish both images or clear the corresponding flags before publication.
    pub(crate) fn new(
        curve: Curve3,
        first_pcurve: SurfaceIntersectionPcurve,
        second_pcurve: SurfaceIntersectionPcurve,
    ) -> Self {
        Self {
            curve,
            first_pcurve,
            second_pcurve,
            image_certificates: [true, true],
            polynomial_contact_exponent: None,
            first_boundary_contacts: SurfaceIntersectionBoundaryContacts::default(),
            second_boundary_contacts: SurfaceIntersectionBoundaryContacts::default(),
        }
    }

    /// Use one plane chart twice for a curve already proved to lie on it.
    /// Reject a nonplanar carrier without attempting a geometric fit.
    pub(crate) fn on_plane(curve: Curve3, surface: &Surface) -> GeometryResult<Self> {
        Self::on_coincident_planes(curve, surface, surface)
    }

    /// Retains both charts after the caller proves coincident planes and that
    /// the curve lies on their common support.
    pub(crate) fn on_coincident_planes(
        curve: Curve3,
        first: &Surface,
        second: &Surface,
    ) -> GeometryResult<Self> {
        let (SurfaceGeometry::Plane(first), SurfaceGeometry::Plane(second)) =
            (&first.data.geometry, &second.data.geometry)
        else {
            return Err(GeometryError::UnsupportedIntersection);
        };
        Ok(Self::new(
            curve.clone(),
            SurfaceIntersectionPcurve::plane_projection(curve.clone(), first),
            SurfaceIntersectionPcurve::plane_projection(curve, second),
        ))
    }

    /// Project a known on-plane curve onto just the specified operand.
    /// Reject a nonplane and leave the opposite image explicitly unavailable.
    pub(crate) fn on_single_plane(
        curve: Curve3,
        surface: &Surface,
        operand: SurfaceIntersectionOperand,
    ) -> GeometryResult<Self> {
        let SurfaceGeometry::Plane(plane) = &surface.data.geometry else {
            return Err(GeometryError::UnsupportedIntersection);
        };
        let plane_pcurve = SurfaceIntersectionPcurve::plane_projection(curve.clone(), plane);
        Ok(Self::on_one_operand(curve, plane_pcurve, operand))
    }

    /// Build a split trace with a certified chart on just the edited face.
    /// Fragments can come from distinct opposite faces. Their original
    /// charts and endpoint contacts remain on the graph.
    fn on_one_operand(
        curve: Curve3,
        pcurve: SurfaceIntersectionPcurve,
        operand: SurfaceIntersectionOperand,
    ) -> Self {
        let unavailable = SurfaceIntersectionPcurve::unsupported(curve.domain().clone());
        let mut trace = Self::new(curve, pcurve, unavailable);
        trace.image_certificates = [true, false];
        match operand {
            SurfaceIntersectionOperand::First => trace,
            SurfaceIntersectionOperand::Second => trace.swapped(),
        }
    }

    /// Transfer an affine longitude map onto a complete latitude assembled
    /// in one spatial angle chart. The caller proves interval coverage.
    /// Require the same certified (scale, offset, latitude) on every piece.
    /// Return no join for incompatible definitions and propagate undecided
    /// coefficient comparisons.
    pub(crate) fn joined_latitude(
        curve: Curve3,
        fragments: &[Self],
        operand: SurfaceIntersectionOperand,
    ) -> GeometryResult<Option<Self>> {
        let Some((first, rest)) = fragments.split_first() else {
            return Ok(None);
        };
        let reference = first.pcurve(operand);
        let SurfaceIntersectionPcurveMapping::TensorIsoV { constant } = &reference.mapping else {
            return Ok(None);
        };
        if !first.has_image_certificate(operand) {
            return Ok(None);
        }
        for fragment in rest {
            let chart = fragment.pcurve(operand);
            let SurfaceIntersectionPcurveMapping::TensorIsoV { constant: latitude } =
                &chart.mapping
            else {
                return Ok(None);
            };
            if !fragment.has_image_certificate(operand) {
                return Ok(None);
            }
            for (a, b) in [
                (constant, latitude),
                (&reference.source_scale, &chart.source_scale),
                (&reference.source_offset, &chart.source_offset),
            ] {
                if decided_order(compare_reals(a, b, crate::STRICT_PREDICATES))? != Ordering::Equal
                {
                    return Ok(None);
                }
            }
        }
        let chart = SurfaceIntersectionPcurve {
            domain: curve.domain().clone(),
            ..reference.clone()
        };
        Ok(Some(Self::on_one_operand(curve, chart, operand)))
    }

    /// Build test charts from native domains without granting either image certificate.
    #[cfg(test)]
    pub(crate) fn from_exact_pcurves(
        curve: Curve3,
        first_pcurve: Curve2,
        second_pcurve: Curve2,
    ) -> GeometryResult<Self> {
        let mut intersection = Self::new(
            curve,
            SurfaceIntersectionPcurve::retained_curve(first_pcurve)?,
            SurfaceIntersectionPcurve::retained_curve(second_pcurve)?,
        );
        intersection.image_certificates = [false, false];
        Ok(intersection)
    }

    /// Adopt two proved UV images sharing the spatial parameter. Conversion
    /// of either native domain can fail. The caller establishes correspondence.
    pub(crate) fn from_certified_exact_pcurves(
        curve: Curve3,
        first_pcurve: Curve2,
        second_pcurve: Curve2,
    ) -> GeometryResult<Self> {
        Ok(Self::new(
            curve,
            SurfaceIntersectionPcurve::retained_curve(first_pcurve)?,
            SurfaceIntersectionPcurve::retained_curve(second_pcurve)?,
        ))
    }

    /// Record two certified constant-v traces with u equal to the spatial parameter.
    #[cfg(test)]
    pub(crate) fn from_iso_v_pcurves(
        curve: Curve3,
        first_constant: Real,
        second_constant: Real,
    ) -> Self {
        let domain = curve.domain().clone();
        Self::new(
            curve,
            SurfaceIntersectionPcurve::tensor_iso_v(domain.clone(), first_constant),
            SurfaceIntersectionPcurve::tensor_iso_v(domain, second_constant),
        )
    }

    /// Retains a validated edge's affine iso-parameter pcurve on two surfaces
    /// already proved to have the same complete parameterization.
    pub(crate) fn from_certified_iso_boundary(
        curve: Curve3,
        pcurve: &Pcurve,
        edge_scale: &Real,
        edge_offset: &Real,
    ) -> GeometryResult<Option<Self>> {
        let Some(line) = pcurve.line_segment() else {
            return Ok(None);
        };
        let dx = line.end().x() - line.start().x();
        let dy = line.end().y() - line.start().y();
        let (constant, axis, delta, start) =
            if decided_order(compare_reals(&dx, &Real::zero(), crate::STRICT_PREDICATES))?
                == Ordering::Equal
            {
                (
                    line.start().x().clone(),
                    TensorAxis::U,
                    dy,
                    line.start().y(),
                )
            } else if decided_order(compare_reals(&dy, &Real::zero(), crate::STRICT_PREDICATES))?
                == Ordering::Equal
            {
                (
                    line.start().y().clone(),
                    TensorAxis::V,
                    dx,
                    line.start().x(),
                )
            } else {
                return Ok(None);
            };
        let scale = (delta / edge_scale).map_err(GeometryError::Numeric)?;
        let offset = start - &scale * edge_offset;
        let pcurve = SurfaceIntersectionPcurve::tensor_iso(
            curve.domain().clone(),
            constant,
            axis,
            scale,
            offset,
        );
        Ok(Some(Self::new(curve, pcurve.clone(), pcurve)))
    }

    /// Exchange both charts, their proofs and contacts while keeping spatial traversal.
    fn swapped(mut self) -> Self {
        std::mem::swap(&mut self.first_pcurve, &mut self.second_pcurve);
        self.image_certificates.swap(0, 1);
        std::mem::swap(
            &mut self.first_boundary_contacts,
            &mut self.second_boundary_contacts,
        );
        self
    }

    /// Replace both endpoint lists on one operand using the current traversal order.
    pub(crate) fn with_boundary_contacts(
        mut self,
        operand: SurfaceIntersectionOperand,
        start: Vec<SurfaceIntersectionBoundaryContact>,
        end: Vec<SurfaceIntersectionBoundaryContact>,
    ) -> Self {
        let contacts = match operand {
            SurfaceIntersectionOperand::First => &mut self.first_boundary_contacts,
            SurfaceIntersectionOperand::Second => &mut self.second_boundary_contacts,
        };
        contacts.start = start;
        contacts.end = end;
        self
    }

    /// Returns the exact model-space intersection curve.
    pub const fn curve(&self) -> &Curve3 {
        &self.curve
    }

    /// Returns the first chart record. An unavailable map fails on evaluation.
    pub const fn first_pcurve(&self) -> &SurfaceIntersectionPcurve {
        &self.first_pcurve
    }

    /// Returns the second chart record. An unavailable map fails on evaluation.
    pub const fn second_pcurve(&self) -> &SurfaceIntersectionPcurve {
        &self.second_pcurve
    }

    /// Returns the retained pcurve for one surface operand.
    pub const fn pcurve(&self, operand: SurfaceIntersectionOperand) -> &SurfaceIntersectionPcurve {
        match operand {
            SurfaceIntersectionOperand::First => &self.first_pcurve,
            SurfaceIntersectionOperand::Second => &self.second_pcurve,
        }
    }

    /// Whether the entire trace image has been established on this operand.
    pub(crate) const fn has_image_certificate(&self, operand: SurfaceIntersectionOperand) -> bool {
        match operand {
            SurfaceIntersectionOperand::First => self.image_certificates[0],
            SurfaceIntersectionOperand::Second => self.image_certificates[1],
        }
    }

    /// Borrow all recorded boundary hits at the current traversal start on this operand.
    pub(crate) fn start_boundary_contacts(
        &self,
        operand: SurfaceIntersectionOperand,
    ) -> &[SurfaceIntersectionBoundaryContact] {
        match operand {
            SurfaceIntersectionOperand::First => &self.first_boundary_contacts.start,
            SurfaceIntersectionOperand::Second => &self.second_boundary_contacts.start,
        }
    }

    /// Borrow all recorded boundary hits at the current traversal end on this operand.
    pub(crate) fn end_boundary_contacts(
        &self,
        operand: SurfaceIntersectionOperand,
    ) -> &[SurfaceIntersectionBoundaryContact] {
        match operand {
            SurfaceIntersectionOperand::First => &self.first_boundary_contacts.end,
            SurfaceIntersectionOperand::Second => &self.second_boundary_contacts.end,
        }
    }

    /// Restricts a planar or tensor image, including supported affine images,
    /// in its original chart. Selected endpoints keep their defining relations.
    /// When at least one endpoint lacks a stored scalar, a native line
    /// with a certified plane projection can retain the cut as a planar
    /// image of its current unit chart. For two represented bounds on
    /// a native line use [subcurve](Self::subcurve).
    /// Only unchanged ends retain boundary hits. Out-of-domain bounds,
    /// undecided comparisons and unsupported spatial families return errors.
    pub fn restrict_source(&self, range: ParameterRange) -> GeometryResult<Self> {
        crate::context::strict(|| {
            if self.curve.kind() == Curve3Kind::Line && range.try_real_endpoints().is_none() {
                return self.line_in_certified_plane()?.restrict_source(range);
            }
            let curve = self.curve.restrict_source(range.clone())?;
            let start = range.start().compare(self.curve.domain().start())? == Ordering::Equal;
            let end = range.end().compare(self.curve.domain().end())? == Ordering::Equal;
            let contacts = |source: &SurfaceIntersectionBoundaryContacts| {
                SurfaceIntersectionBoundaryContacts {
                    start: if start {
                        source.start.clone()
                    } else {
                        Vec::new()
                    },
                    end: if end { source.end.clone() } else { Vec::new() },
                }
            };
            Ok(Self {
                curve,
                first_pcurve: self.first_pcurve.subcurve(range.start(), range.end())?,
                second_pcurve: self.second_pcurve.subcurve(range.start(), range.end())?,
                image_certificates: self.image_certificates,
                polynomial_contact_exponent: self.polynomial_contact_exponent,
                first_boundary_contacts: contacts(&self.first_boundary_contacts),
                second_boundary_contacts: contacts(&self.second_boundary_contacts),
            })
        })
    }

    /// Use a native subcurve for two represented bounds. If either is selected,
    /// require a spatial carrier that supports restriction in the source chart.
    pub(crate) fn trimmed_interval(
        &self,
        start: &Parameter,
        end: &Parameter,
    ) -> GeometryResult<Self> {
        if let (Some(start), Some(end)) = (start.try_real(), end.try_real()) {
            return self.subcurve(start, end);
        }
        self.restrict_source(ParameterRange::new(start.clone(), end.clone())?)
    }

    /// Restricts the spatial curve to increasing represented bounds, even
    /// when its original endpoints are selected. Each available operand map
    /// follows the [new spatial chart](Curve3::subcurve). Missing maps stay
    /// unavailable. Only unchanged ends retain boundary hits. Invalid bounds,
    /// undecided comparisons and unsupported restrictions return errors.
    pub fn subcurve(&self, start: &Real, end: &Real) -> GeometryResult<Self> {
        crate::context::strict(|| {
            let curve = self.curve.subcurve(start, end)?;
            let first_pcurve = self.first_pcurve.reparameterized_subcurve(
                start,
                end,
                &curve.domain().represented_domain()?,
            )?;
            let second_pcurve = self.second_pcurve.reparameterized_subcurve(
                start,
                end,
                &curve.domain().represented_domain()?,
            )?;
            let retain_start = Parameter::from_real(start.clone())
                .compare(self.curve.domain().start())?
                == Ordering::Equal;
            let retain_end = Parameter::from_real(end.clone())
                .compare(self.curve.domain().end())?
                == Ordering::Equal;
            Ok(Self {
                curve,
                first_pcurve,
                second_pcurve,
                image_certificates: self.image_certificates,
                polynomial_contact_exponent: self.polynomial_contact_exponent,
                first_boundary_contacts: SurfaceIntersectionBoundaryContacts {
                    start: if retain_start {
                        self.first_boundary_contacts.start.clone()
                    } else {
                        Vec::new()
                    },
                    end: if retain_end {
                        self.first_boundary_contacts.end.clone()
                    } else {
                        Vec::new()
                    },
                },
                second_boundary_contacts: SurfaceIntersectionBoundaryContacts {
                    start: if retain_start {
                        self.second_boundary_contacts.start.clone()
                    } else {
                        Vec::new()
                    },
                    end: if retain_end {
                        self.second_boundary_contacts.end.clone()
                    } else {
                        Vec::new()
                    },
                },
            })
        })
    }

    /// Returns the same exact spatial and two-operand parameter-space images
    /// with one common reversed traversal. Boundary hits exchange ends on
    /// each operand. Image certificates and factor order stay with the trace.
    pub fn reversed(&self) -> GeometryResult<Self> {
        crate::context::strict(|| {
            Ok(Self {
                curve: self.curve.reversed()?,
                first_pcurve: self.first_pcurve.reversed()?,
                second_pcurve: self.second_pcurve.reversed()?,
                image_certificates: self.image_certificates,
                polynomial_contact_exponent: self.polynomial_contact_exponent,
                first_boundary_contacts: SurfaceIntersectionBoundaryContacts {
                    start: self.first_boundary_contacts.end.clone(),
                    end: self.first_boundary_contacts.start.clone(),
                },
                second_boundary_contacts: SurfaceIntersectionBoundaryContacts {
                    start: self.second_boundary_contacts.end.clone(),
                    end: self.second_boundary_contacts.start.clone(),
                },
            })
        })
    }
}

/// Check the directed endpoint images against the target range. If exchanged,
/// compose the inverse traversal chart into the affine map and reverse the curve.
/// Reject incompatible bounds and propagate undecided comparisons or reversal failures.
fn orient_affine_surface_pcurve(
    mut curve: Curve2,
    mut scale: Real,
    mut offset: Real,
    target: &ParameterRange,
) -> GeometryResult<MaterializedSurfacePcurve> {
    let (first, last) = curve.parameter_endpoints();
    let mapped_first = Parameter::from_curve(first)?.affine_image(&scale, &offset)?;
    let mapped_last = Parameter::from_curve(last)?.affine_image(&scale, &offset)?;
    if mapped_first.compare(target.end())? == Ordering::Equal
        && mapped_last.compare(target.start())? == Ordering::Equal
    {
        // Transport the source chart as well as traversal. Point-ordered
        // chords use the order-dual chart without materializing coordinates.
        let (reverse_scale, reverse_offset) = curve.reversal_parameter_affine_map()?;
        offset += &scale * reverse_offset;
        scale *= reverse_scale;
        curve = curve.reversed()?;
    } else if mapped_first.compare(target.start())? != Ordering::Equal
        || mapped_last.compare(target.end())? != Ordering::Equal
    {
        return Err(GeometryError::InvalidParameterDomain);
    }
    Ok(MaterializedSurfacePcurve {
        curve,
        correspondence: SurfacePcurveCorrespondence::Affine { scale, offset },
    })
}

/// Fit the directed scalar endpoints to the spatial interval by an affine map.
/// Selected endpoints without scalars are unsupported here. Division by an
/// unproved or zero span propagates the numeric error.
fn materialized_surface_pcurve_from_matching_domains(
    curve: Curve2,
    target_domain: &ParameterDomain,
) -> GeometryResult<MaterializedSurfacePcurve> {
    // Retained curves reverse traversal in their original parameter chart.
    // Match directed endpoints so the affine map preserves that orientation.
    let (first, last) = curve.parameter_endpoints();
    let curve_domain_start = first
        .scalar()
        .ok_or(GeometryError::UnsupportedPcurveContour)?;
    let curve_domain_end = last
        .scalar()
        .ok_or(GeometryError::UnsupportedPcurveContour)?;
    let curve_start = curve_domain_start.clone();
    let curve_span = curve_domain_end - &curve_start;
    let target_span = target_domain.end() - target_domain.start();
    let spatial_scale = (target_span / curve_span).map_err(GeometryError::Numeric)?;
    let spatial_offset = target_domain.start() - &spatial_scale * curve_start;
    Ok(MaterializedSurfacePcurve {
        curve,
        correspondence: SurfacePcurveCorrespondence::Affine {
            scale: spatial_scale,
            offset: spatial_offset,
        },
    })
}

/// Exact unbounded line produced by a surface/surface intersection.
#[derive(Clone, Debug)]
pub struct SurfaceIntersectionLine {
    /// One exact point on the line.
    pub point: Point3,
    /// Exact nonzero line direction.
    pub direction: Vector3,
}

/// Exact lower-bounded ray produced by a surface/surface intersection.
#[derive(Clone, Debug)]
pub struct SurfaceIntersectionRay {
    /// Exact point at ray parameter zero.
    pub point: Point3,
    /// Exact nonzero direction for increasing parameters.
    pub direction: Vector3,
    /// Authoritative lower bound of the ray parameter.
    pub minimum: Real,
    /// First operand chart evaluated at the spatial ray parameter.
    first_pcurve: SurfaceIntersectionParameterRay,
    /// Second operand chart evaluated at the same parameter.
    second_pcurve: SurfaceIntersectionParameterRay,
}

/// Exact affine surface-parameter image of an intersection ray.
#[derive(Clone, Debug)]
pub struct SurfaceIntersectionParameterRay {
    /// Chart image of parameter zero, even if the lower bound excludes zero.
    origin: Point2,
    /// Change in chart coordinates per unit of spatial ray parameter.
    direction: Vector2,
}

impl SurfaceIntersectionRay {
    /// Store the spatial ray and both affine images with one inclusive lower bound.
    fn new(
        point: Point3,
        direction: Vector3,
        minimum: Real,
        first_pcurve: SurfaceIntersectionParameterRay,
        second_pcurve: SurfaceIntersectionParameterRay,
    ) -> Self {
        Self {
            point,
            direction,
            minimum,
            first_pcurve,
            second_pcurve,
        }
    }

    /// Exchange the charts without changing the spatial origin, direction or bound.
    fn swapped(mut self) -> Self {
        std::mem::swap(&mut self.first_pcurve, &mut self.second_pcurve);
        self
    }

    /// Returns the exact affine parameter ray on one surface operand.
    pub const fn pcurve(
        &self,
        operand: SurfaceIntersectionOperand,
    ) -> &SurfaceIntersectionParameterRay {
        match operand {
            SurfaceIntersectionOperand::First => &self.first_pcurve,
            SurfaceIntersectionOperand::Second => &self.second_pcurve,
        }
    }
}

impl SurfaceIntersectionParameterRay {
    /// Pair the chart origin with its derivative in the spatial ray parameter.
    fn new(origin: Point2, direction: Vector2) -> Self {
        Self { origin, direction }
    }

    /// Evaluates the affine chart. The caller checks the spatial ray’s minimum.
    pub fn point_at(&self, parameter: &Real) -> Point2 {
        self.origin.clone() + self.direction.clone() * parameter
    }

    /// Returns the exact surface-parameter origin.
    pub const fn origin(&self) -> &Point2 {
        &self.origin
    }

    /// Returns the exact surface-parameter direction.
    pub const fn direction(&self) -> &Vector2 {
        &self.direction
    }
}

impl SurfacePartials {
    /// Returns the partial derivative in the surface `u` direction.
    pub const fn u(&self) -> &GeometricVector3 {
        &self.u
    }

    /// Returns the partial derivative in the surface `v` direction.
    pub const fn v(&self) -> &GeometricVector3 {
        &self.v
    }

    /// Wrap two represented derivatives in authored axis order for the chain rule.
    fn from_coordinates(u: Vector3, v: Vector3) -> Self {
        Self {
            u: GeometricVector3::from_coordinates(u),
            v: GeometricVector3::from_coordinates(v),
        }
    }

    /// Applies the Jacobian to an exact velocity in this surface's UV chart.
    /// Shared source fields remain correlated; unavailable field joins or
    /// radical derivative magnitudes return a typed blocker.
    pub fn apply_direction(
        &self,
        direction: &hypercurve::CurveVector2,
    ) -> GeometryResult<GeometricVector3> {
        crate::context::strict(|| GeometricVector3::chain_rule(&self.u, &self.v, direction))
    }

    /// The unit normal induced by the authored u/v order. Positive speed
    /// factors may cancel during normalization, but orientation never does.
    pub fn normal(&self) -> GeometryResult<GeometricVector3> {
        crate::context::strict(|| {
            let normal = self
                .u
                .normal_direction()?
                .cross(&self.v.normal_direction()?)?;
            if normal.is_zero()? {
                return Err(GeometryError::SingularSurfaceParameter);
            }
            normal.normalized()
        })
    }
}

/// Immutable exact parametric surface.
#[derive(Clone, Debug)]
pub struct Surface {
    /// Clones share immutable coefficients, the native chart and successful bounds.
    data: Arc<SurfaceData>,
}

/// One validated carrier and the derived data whose lifetime matches its coefficients.
#[derive(Debug)]
struct SurfaceData {
    /// Spatial definition used to evaluate the chart and compute derivatives.
    geometry: SurfaceGeometry,
    /// Admissible parameters before any face-local trimming.
    domain: SurfaceDomain,
    /// First successful full-carrier enclosure or unbounded classification.
    bounds: OnceLock<SurfaceBounds>,
}

/// Native surface definitions used for family-specific evaluation and intersection.
#[derive(Debug)]
enum SurfaceGeometry {
    /// An unbounded affine chart whose two tangent vectors need only be independent.
    Plane(
        /// Authored origin and oblique coordinate basis.
        PlaneSurface,
    ),
    /// A positive-radius circle swept along the frame axis.
    Cylinder(
        /// Axial reference, angular frame and section radius.
        CylinderSurface,
    ),
    /// Longitude and latitude on a sphere with a fixed prime meridian.
    Sphere(
        /// Center, pole orientation, equatorial frame and radius.
        SphereSurface,
    ),
    /// One nappe with the apex included at slant distance zero.
    Cone(
        /// Vertex, generator angle and frame for the positive nappe.
        ConeSurface,
    ),
    /// A ring torus with independent major and tube angles.
    Torus(
        /// Tube and center-circle radii in their shared axial frame.
        TorusSurface,
    ),
    /// A finite curve translated by every real multiple of one nonzero vector.
    Extrusion(
        /// Directrix and translation per unit parameter.
        ExtrusionSurface,
    ),
    /// A complete turn of a finite profile about an oriented unit axis.
    Revolution(
        /// Profile and oriented rotation line.
        RevolutionSurface,
    ),
    /// A positive-weight tensor in Bernstein form on the unit square.
    RationalBezier(
        /// Bernstein net and lazily weighted rows.
        RationalBezierSurface,
    ),
    /// A clamped rational tensor with independent native knot domains.
    Nurbs(
        /// Spline net, both knot bases and lazily weighted rows.
        NurbsSurface,
    ),
}

/// Affine chart `origin + u*s + v*t` with independent, possibly skew or scaled directions.
#[derive(Debug)]
struct PlaneSurface {
    /// Image of the chart origin.
    origin: Point3,
    /// Spatial displacement for a unit increase of the first coordinate.
    u: Vector3,
    /// Spatial displacement for a unit increase of the second coordinate.
    v: Vector3,
}

/// Right-handed unit basis certified by lengths, pairwise orthogonality and a positive triple product.
#[derive(Debug)]
struct OrthonormalFrame3 {
    /// Unit radial direction at zero longitude.
    x: Vector3,
    /// Unit radial direction at a positive quarter turn.
    y: Vector3,
    /// Unit symmetry axis equal to x crossed with y.
    z: Vector3,
}

/// Angular sections translated along the axis by the signed v coordinate.
#[derive(Debug)]
struct CylinderSurface {
    /// Axis point at zero axial coordinate.
    origin: Point3,
    /// The x and y axes span a circular section. The z axis gives increasing height.
    frame: OrthonormalFrame3,
    /// Positive perpendicular distance to the cylinder axis.
    radius: Real,
}

/// Longitude about the frame axis and latitude measured from its equatorial plane.
#[derive(Debug)]
struct SphereSurface {
    /// Center shared by all great circles.
    center: Point3,
    /// The z axis points north. The x axis fixes zero longitude on the equator.
    frame: OrthonormalFrame3,
    /// Positive distance from the center to every point.
    radius: Real,
}

/// Apex and unit generators of a right circular cone, parameterized by slant distance.
#[derive(Debug)]
struct ConeSurface {
    /// Common image of all angles at zero slant distance.
    apex: Point3,
    /// The z axis selects the nappe. The x axis fixes the first ruling plane.
    frame: OrthonormalFrame3,
    /// Angle in radians from the positive axis to a ruling, strictly between 0 and π/2.
    semi_angle: Real,
}

/// Ring swept by a circle centered at the major radius in each meridian plane.
#[derive(Debug)]
struct TorusSurface {
    /// Center of the circle traced by the tube centers.
    center: Point3,
    /// The z axis orients the ring. Positive tube angle moves the outer equator toward z.
    frame: OrthonormalFrame3,
    /// Distance from the axis to the tube center, strictly greater than the tube radius.
    major_radius: Real,
    /// Positive radius of each circular tube section.
    minor_radius: Real,
}

/// Ruled surface whose v displacement is independent of the profile parameter.
#[derive(Debug)]
struct ExtrusionSurface {
    /// Spatial directrix at v = 0, with its u domain.
    profile: Curve3,
    /// Translation per unit v, retaining the authored length.
    direction: Vector3,
}

/// Rotational sweep retaining the original profile chart, including any axis contacts.
#[derive(Debug)]
struct RevolutionSurface {
    /// Spatial meridian at u = 0, with its v domain.
    profile: Curve3,
    /// Fixed point on the axis used as the rotation center.
    axis_origin: Point3,
    /// Unit vector defining positive rotation by the right-hand rule.
    axis: Vector3,
}

/// Positive-weight tensor patch in Bernstein form on the closed unit square.
#[derive(Debug)]
struct RationalBezierSurface {
    /// Affine controls indexed by v row and then u column.
    control_points: Vec<Vec<Point3>>,
    /// Strictly positive weights with one entry per affine control.
    weights: Vec<Vec<Real>>,
    /// Lazily shared rows of weighted coordinates and their original weights.
    homogeneous_controls: OnceLock<Vec<Vec<HomogeneousPoint3>>>,
}

/// Positive-weight tensor spline on two finite, clamped knot axes.
#[derive(Debug)]
struct NurbsSurface {
    /// B-spline degree along each row, strictly below the column count.
    u_degree: usize,
    /// B-spline degree down each column, strictly below the row count.
    v_degree: usize,
    /// Affine controls indexed by v row and then u column.
    control_points: Vec<Vec<Point3>>,
    /// Strictly positive weights with one entry per affine control.
    weights: Vec<Vec<Real>>,
    /// Nondecreasing u knots defining the basis and the closed horizontal chart.
    u_knots: Vec<Real>,
    /// Nondecreasing v knots defining the basis and the closed vertical chart.
    v_knots: Vec<Real>,
    /// Lazily shared rows of weighted coordinates and their original weights.
    homogeneous_controls: OnceLock<Vec<Vec<HomogeneousPoint3>>>,
}

impl Surface {
    /// Constructs an unbounded exact plane with an authored parameter frame.
    /// The image is `origin + s*u + t*v`. Scaling or skewing the independent
    /// directions changes the chart. A dependent basis gives `DegeneratePlaneBasis`.
    /// A comparison that cannot prove independence or dependence remains unresolved.
    pub fn plane(origin: Point3, u: Vector3, v: Vector3) -> GeometryResult<Self> {
        crate::context::strict(|| {
            let normal_norm = u.cross(&v).norm_squared();
            match compare_reals(&normal_norm, &Real::zero(), crate::STRICT_PREDICATES) {
                PredicateOutcome::Decided {
                    value: Ordering::Greater,
                    ..
                } => Ok(Self::from_parts(
                    SurfaceGeometry::Plane(PlaneSurface { origin, u, v }),
                    SurfaceDomain {
                        u: SurfaceParameterDomain::Unbounded,
                        v: SurfaceParameterDomain::Unbounded,
                    },
                )),
                PredicateOutcome::Decided { .. } => Err(GeometryError::DegeneratePlaneBasis),
                PredicateOutcome::Unknown { needed, stage } => {
                    Err(GeometryError::PredicateUnresolved { needed, stage })
                }
            }
        })
    }

    /// Constructs a circular cylinder with periodic angle `u` and axial `v`.
    /// Supply a right-handed orthonormal triple `(x, y, axis)` and positive
    /// radius. Height is signed distance from the cross section through `origin`.
    /// At zero angle the radial direction is x. Positive angles turn toward y.
    /// Frame, radius and undecided predicate errors propagate.
    pub fn cylinder(
        origin: Point3,
        x: Vector3,
        y: Vector3,
        axis: Vector3,
        radius: Real,
    ) -> GeometryResult<Self> {
        crate::context::strict(|| {
            let frame = validate_orthonormal_frame(x, y, axis)?;
            require_positive(&radius, GeometryError::InvalidRadius)?;
            Ok(Self::from_parts(
                SurfaceGeometry::Cylinder(CylinderSurface {
                    origin,
                    frame,
                    radius,
                }),
                angle_unbounded_domain(),
            ))
        })
    }

    /// Constructs a sphere with longitude `u` and latitude `v`.
    /// The frame must be right-handed and orthonormal and the radius positive.
    /// Latitude spans `[-π/2, π/2]`. Both poles belong to the surface and are
    /// singular for chart normals. Every real longitude lift is admissible.
    /// Undecided frame and radius checks remain explicit errors.
    pub fn sphere(
        center: Point3,
        x: Vector3,
        y: Vector3,
        axis: Vector3,
        radius: Real,
    ) -> GeometryResult<Self> {
        crate::context::strict(|| {
            let frame = validate_orthonormal_frame(x, y, axis)?;
            require_positive(&radius, GeometryError::InvalidRadius)?;
            let half_pi = (Real::pi() / Real::from(2)).map_err(GeometryError::Numeric)?;
            Ok(Self::from_parts(
                SurfaceGeometry::Sphere(SphereSurface {
                    center,
                    frame,
                    radius,
                }),
                SurfaceDomain {
                    u: angle_domain(),
                    v: SurfaceParameterDomain::Closed(
                        ParameterDomain::new(-half_pi.clone(), half_pi)?.into(),
                    ),
                },
            ))
        })
    }

    /// Constructs a right circular cone with nonnegative slant distance `v`.
    ///
    /// The exact parameterization is
    /// `apex + v*(sin(semi_angle)*(x*cos(u) + y*sin(u)) + cos(semi_angle)*axis)`.
    /// The apex at `v=0` is a parameter singularity.
    /// The frame must be right-handed and orthonormal. The half-angle in
    /// radians must lie strictly between zero and π/2. Unresolved predicates
    /// propagate independently of frame and angle violations.
    pub fn cone(
        apex: Point3,
        x: Vector3,
        y: Vector3,
        axis: Vector3,
        semi_angle: Real,
    ) -> GeometryResult<Self> {
        crate::context::strict(|| {
            let frame = validate_orthonormal_frame(x, y, axis)?;
            let half_pi = (Real::pi() / Real::from(2)).map_err(GeometryError::Numeric)?;
            if decided_order(compare_reals(
                &semi_angle,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? != Ordering::Greater
                || decided_order(compare_reals(
                    &semi_angle,
                    &half_pi,
                    crate::STRICT_PREDICATES,
                ))? != Ordering::Less
            {
                return Err(GeometryError::InvalidConeAngle);
            }
            Ok(Self::from_parts(
                SurfaceGeometry::Cone(ConeSurface {
                    apex,
                    frame,
                    semi_angle,
                }),
                SurfaceDomain {
                    u: angle_domain(),
                    v: SurfaceParameterDomain::LowerBounded {
                        start: Real::zero(),
                    },
                },
            ))
        })
    }

    /// Constructs a non-self-intersecting ring torus.
    /// The right-handed orthonormal frame fixes both periodic angles. Angle u
    /// turns from x toward y about the axis. Angle v starts at the outer
    /// equator and turns toward the positive axis. Require
    /// `major_radius > minor_radius > 0`. Undecided comparisons propagate.
    pub fn torus(
        center: Point3,
        x: Vector3,
        y: Vector3,
        axis: Vector3,
        major_radius: Real,
        minor_radius: Real,
    ) -> GeometryResult<Self> {
        crate::context::strict(|| {
            let frame = validate_orthonormal_frame(x, y, axis)?;
            require_positive(&minor_radius, GeometryError::InvalidTorusRadii)?;
            if decided_order(compare_reals(
                &major_radius,
                &minor_radius,
                crate::STRICT_PREDICATES,
            ))? != Ordering::Greater
            {
                return Err(GeometryError::InvalidTorusRadii);
            }
            Ok(Self::from_parts(
                SurfaceGeometry::Torus(TorusSurface {
                    center,
                    frame,
                    major_radius,
                    minor_radius,
                }),
                SurfaceDomain {
                    u: angle_domain(),
                    v: angle_domain(),
                },
            ))
        })
    }

    /// Constructs the unbounded linear extrusion of a finite profile curve.
    ///
    /// In `S(u, v) = profile(u) + v * direction`, `u` retains the profile's
    /// closed parameter domain and `v` ranges over all reals. The direction
    /// retains its length, so one unit of `v` moves by the authored vector.
    /// A zero direction gives [`GeometryError::DegenerateExtrusionDirection`].
    ///
    /// ```
    /// use hyperbrep::{Curve3, GeometryResult, Point3, Surface, Vector3};
    ///
    /// # fn main() -> GeometryResult<()> {
    /// let profile = Curve3::line(Point3::origin(), Point3::new(1.into(), 0.into(), 0.into()))?;
    /// let wall = Surface::extrusion(profile, Vector3::new([0.into(), 0.into(), 3.into()]))?;
    /// let uv = hypercurve::Point2::new(1.into(), (-2).into());
    /// let point = wall.point_at(&uv.into())?;
    /// assert!(point.coincides_with(&Point3::new(1.into(), 0.into(), (-6).into()).into())?);
    /// # Ok(())
    /// # }
    /// ```
    pub fn extrusion(profile: Curve3, direction: Vector3) -> GeometryResult<Self> {
        crate::context::strict(|| {
            if decided_order(compare_reals(
                &direction.norm_squared(),
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? != Ordering::Greater
            {
                return Err(GeometryError::DegenerateExtrusionDirection);
            }
            let u_domain = profile.domain().clone();
            Ok(Self::from_parts(
                SurfaceGeometry::Extrusion(ExtrusionSurface { profile, direction }),
                SurfaceDomain {
                    u: SurfaceParameterDomain::Closed(u_domain),
                    v: SurfaceParameterDomain::Unbounded,
                },
            ))
        })
    }

    /// Constructs the full revolution of a finite profile around a unit axis.
    ///
    /// `u` is the periodic revolution angle and `v` is the profile parameter.
    /// Profile points on the axis remain explicit parameter singularities.
    /// The axis is checked for unit length and kept as supplied. Failure to
    /// decide its length remains distinct from `InvalidRevolutionAxis`.
    /// Construction alone gives no global injectivity or regularity guarantee.
    pub fn revolution(profile: Curve3, axis_origin: Point3, axis: Vector3) -> GeometryResult<Self> {
        crate::context::strict(|| {
            if decided_order(compare_reals(
                &axis.norm_squared(),
                &Real::one(),
                crate::STRICT_PREDICATES,
            ))? != Ordering::Equal
            {
                return Err(GeometryError::InvalidRevolutionAxis);
            }
            let v_domain = profile.domain().clone();
            Ok(Self::from_parts(
                SurfaceGeometry::Revolution(RevolutionSurface {
                    profile,
                    axis_origin,
                    axis,
                }),
                SurfaceDomain {
                    u: angle_domain(),
                    v: SurfaceParameterDomain::Closed(v_domain),
                },
            ))
        })
    }

    /// Constructs a tensor-product rational Bézier surface over `[0, 1]²`.
    ///
    /// The outer vectors are rows in increasing `v`; each row contains control
    /// points in increasing `u`. Both axes must contain at least two controls.
    /// Supply a rectangular net and a weight of proved positive sign per
    /// control. Invalid shapes, nonpositive weights and undecided comparisons
    /// fail separately. A valid patch may fold or have singular points.
    pub fn rational_bezier(
        control_points: Vec<Vec<Point3>>,
        weights: Vec<Vec<Real>>,
    ) -> GeometryResult<Self> {
        crate::context::strict(|| {
            let (u_count, _) = validate_surface_control_net(&control_points, &weights)?;
            validate_positive_surface_weights(&weights)?;
            debug_assert!(u_count >= 2);
            Ok(Self::from_parts(
                SurfaceGeometry::RationalBezier(RationalBezierSurface {
                    control_points,
                    weights,
                    homogeneous_controls: OnceLock::new(),
                }),
                SurfaceDomain {
                    u: SurfaceParameterDomain::Closed(ParameterRange::unit()),
                    v: SurfaceParameterDomain::Closed(ParameterRange::unit()),
                },
            ))
        })
    }

    /// Constructs a finite non-periodic tensor-product NURBS surface.
    ///
    /// The outer vectors are rows in increasing `v`; each row contains control
    /// points in increasing `u`. Knot vectors are clamped and nondecreasing.
    /// The rectangular weight grid must match and be strictly positive. For
    /// each axis with n controls, require `0 < degree < n` and `n + degree + 1`
    /// knots. Endpoint multiplicities equal degree plus one and interior
    /// multiplicities are at most the degree. The closed native interval runs
    /// from `knots[degree]` through `knots[n]` and must have positive length.
    /// Undecided comparisons propagate during validation.
    pub fn nurbs(
        u_degree: usize,
        v_degree: usize,
        control_points: Vec<Vec<Point3>>,
        weights: Vec<Vec<Real>>,
        u_knots: Vec<Real>,
        v_knots: Vec<Real>,
    ) -> GeometryResult<Self> {
        crate::context::strict(|| {
            let (u_count, v_count) = validate_surface_control_net(&control_points, &weights)?;
            validate_positive_surface_weights(&weights)?;
            validate_nurbs_axis(u_degree, u_count, &u_knots)?;
            validate_nurbs_axis(v_degree, v_count, &v_knots)?;
            let u_domain =
                ParameterDomain::new(u_knots[u_degree].clone(), u_knots[u_count].clone())?;
            let v_domain =
                ParameterDomain::new(v_knots[v_degree].clone(), v_knots[v_count].clone())?;
            Ok(Self::from_parts(
                SurfaceGeometry::Nurbs(NurbsSurface {
                    u_degree,
                    v_degree,
                    control_points,
                    weights,
                    u_knots,
                    v_knots,
                    homogeneous_controls: OnceLock::new(),
                }),
                SurfaceDomain {
                    u: SurfaceParameterDomain::Closed(u_domain.into()),
                    v: SurfaceParameterDomain::Closed(v_domain.into()),
                },
            ))
        })
    }

    /// Pair validated geometry with its matching domain and start with no cached enclosure.
    fn from_parts(geometry: SurfaceGeometry, domain: SurfaceDomain) -> Self {
        Self {
            data: Arc::new(SurfaceData {
                geometry,
                domain,
                bounds: OnceLock::new(),
            }),
        }
    }

    /// Returns the surface family.
    pub fn kind(&self) -> SurfaceKind {
        match &self.data.geometry {
            SurfaceGeometry::Plane(_) => SurfaceKind::Plane,
            SurfaceGeometry::Cylinder(_) => SurfaceKind::Cylinder,
            SurfaceGeometry::Sphere(_) => SurfaceKind::Sphere,
            SurfaceGeometry::Cone(_) => SurfaceKind::Cone,
            SurfaceGeometry::Torus(_) => SurfaceKind::Torus,
            SurfaceGeometry::Extrusion(_) => SurfaceKind::Extrusion,
            SurfaceGeometry::Revolution(_) => SurfaceKind::Revolution,
            SurfaceGeometry::RationalBezier(_) => SurfaceKind::RationalBezier,
            SurfaceGeometry::Nurbs(_) => SurfaceKind::Nurbs,
        }
    }

    /// Proves equality of authored periodic analytic parameterizations, including
    /// frame orientation. Coincidence of their unparameterized images alone
    /// is insufficient for reusing face-local boundary curves.
    /// Only cylinders, cones and ring tori participate. Other families yield
    /// `false`. An inconclusive parameter or frame comparison returns an error.
    pub(crate) fn same_periodic_analytic_parameterization(
        &self,
        other: &Self,
    ) -> GeometryResult<bool> {
        let (first_origin, first_frame, second_origin, second_frame, equal_parameters) =
            match (&self.data.geometry, &other.data.geometry) {
                (SurfaceGeometry::Cylinder(first), SurfaceGeometry::Cylinder(second)) => (
                    &first.origin,
                    &first.frame,
                    &second.origin,
                    &second.frame,
                    decided_order(compare_reals(
                        &first.radius,
                        &second.radius,
                        crate::STRICT_PREDICATES,
                    ))? == Ordering::Equal,
                ),
                (SurfaceGeometry::Cone(first), SurfaceGeometry::Cone(second)) => (
                    &first.apex,
                    &first.frame,
                    &second.apex,
                    &second.frame,
                    decided_order(compare_reals(
                        &first.semi_angle,
                        &second.semi_angle,
                        crate::STRICT_PREDICATES,
                    ))? == Ordering::Equal,
                ),
                (SurfaceGeometry::Torus(first), SurfaceGeometry::Torus(second)) => (
                    &first.center,
                    &first.frame,
                    &second.center,
                    &second.frame,
                    decided_order(compare_reals(
                        &first.major_radius,
                        &second.major_radius,
                        crate::STRICT_PREDICATES,
                    ))? == Ordering::Equal
                        && decided_order(compare_reals(
                            &first.minor_radius,
                            &second.minor_radius,
                            crate::STRICT_PREDICATES,
                        ))? == Ordering::Equal,
                ),
                _ => return Ok(false),
            };
        if !equal_parameters || !orthonormal_frames_equal(first_frame, second_frame)? {
            return Ok(false);
        }
        match point3_equal(first_origin, second_origin, crate::STRICT_PREDICATES) {
            PredicateOutcome::Decided { value, .. } => Ok(value),
            PredicateOutcome::Unknown { needed, stage } => {
                Err(GeometryError::PredicateUnresolved { needed, stage })
            }
        }
    }

    /// Recover a plane containing the entire tensor from a noncollinear
    /// triple and exact incidence of every control. Return a plane carrier
    /// directly. Other families, collinear nets and nonplanar nets yield
    /// `None`. The derived frame need not be the tensor's parameter chart.
    pub(crate) fn canonical_plane(&self) -> GeometryResult<Option<Self>> {
        let controls = match &self.data.geometry {
            SurfaceGeometry::Plane(_) => return Ok(Some(self.clone())),
            SurfaceGeometry::RationalBezier(surface) => {
                surface.control_points.iter().flatten().collect::<Vec<_>>()
            }
            SurfaceGeometry::Nurbs(surface) => {
                surface.control_points.iter().flatten().collect::<Vec<_>>()
            }
            SurfaceGeometry::Sphere(_)
            | SurfaceGeometry::Cylinder(_)
            | SurfaceGeometry::Cone(_)
            | SurfaceGeometry::Torus(_)
            | SurfaceGeometry::Extrusion(_)
            | SurfaceGeometry::Revolution(_) => return Ok(None),
        };
        let Some(&origin) = controls.first() else {
            return Ok(None);
        };
        let mut u = None;
        for &point in controls.iter().skip(1) {
            let candidate = point - origin;
            if decided_order(compare_reals(
                &candidate.norm_squared(),
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Greater
            {
                u = Some(candidate);
                break;
            }
        }
        let Some(u) = u else {
            return Ok(None);
        };
        let mut v = None;
        for &point in controls.iter().skip(1) {
            let candidate = point - origin;
            if decided_order(compare_reals(
                &u.cross(&candidate).norm_squared(),
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Greater
            {
                v = Some(candidate);
                break;
            }
        }
        let Some(v) = v else {
            return Ok(None);
        };
        if !controls_in_plane(controls, origin, &u.cross(&v))? {
            return Ok(None);
        }
        Ok(Some(Self::plane(origin.clone(), u, v)?))
    }

    /// Returns the exact plane whose authored coordinates are this tensor's
    /// native parameters when the tensor is a constant-weight affine image.
    ///
    /// The certificate checks every rational Bézier control against its
    /// Bernstein lattice, or every NURBS control against its normalized
    /// Greville lattice. Nonconstant projective weights and non-affine control
    /// nets remain explicit unsupported cases.
    pub(crate) fn affine_parameter_plane(&self) -> GeometryResult<Option<Self>> {
        let (
            control_points,
            weights,
            u_coordinates,
            v_coordinates,
            u_start,
            u_span,
            v_start,
            v_span,
        ) = match &self.data.geometry {
            SurfaceGeometry::RationalBezier(surface) => {
                let u_count = surface.control_points[0].len();
                let v_count = surface.control_points.len();
                let u_denominator = Real::from(
                    u128::try_from(u_count - 1).expect("usize is representable as u128"),
                );
                let v_denominator = Real::from(
                    u128::try_from(v_count - 1).expect("usize is representable as u128"),
                );
                let coordinates = |count: usize, denominator: &Real| -> GeometryResult<Vec<Real>> {
                    (0..count)
                        .map(|index| {
                            (Real::from(
                                u128::try_from(index).expect("usize is representable as u128"),
                            ) / denominator)
                                .map_err(GeometryError::Numeric)
                        })
                        .collect()
                };
                (
                    &surface.control_points,
                    &surface.weights,
                    coordinates(u_count, &u_denominator)?,
                    coordinates(v_count, &v_denominator)?,
                    Real::zero(),
                    Real::one(),
                    Real::zero(),
                    Real::one(),
                )
            }
            SurfaceGeometry::Nurbs(surface) => {
                let u_count = surface.control_points[0].len();
                let v_count = surface.control_points.len();
                let u_start = surface.u_knots[surface.u_degree].clone();
                let u_end = surface.u_knots[u_count].clone();
                let v_start = surface.v_knots[surface.v_degree].clone();
                let v_end = surface.v_knots[v_count].clone();
                let u_span = &u_end - &u_start;
                let v_span = &v_end - &v_start;
                (
                    &surface.control_points,
                    &surface.weights,
                    normalized_greville_coordinates(
                        u_count,
                        surface.u_degree,
                        &surface.u_knots,
                        &u_start,
                        &u_span,
                    )?,
                    normalized_greville_coordinates(
                        v_count,
                        surface.v_degree,
                        &surface.v_knots,
                        &v_start,
                        &v_span,
                    )?,
                    u_start,
                    u_span,
                    v_start,
                    v_span,
                )
            }
            SurfaceGeometry::Plane(_)
            | SurfaceGeometry::Cylinder(_)
            | SurfaceGeometry::Sphere(_)
            | SurfaceGeometry::Cone(_)
            | SurfaceGeometry::Torus(_)
            | SurfaceGeometry::Extrusion(_)
            | SurfaceGeometry::Revolution(_) => return Ok(None),
        };
        let first_weight = &weights[0][0];
        for weight in weights.iter().flatten().skip(1) {
            if decided_order(compare_reals(
                weight,
                first_weight,
                crate::STRICT_PREDICATES,
            ))? != Ordering::Equal
            {
                return Ok(None);
            }
        }
        let image_origin = &control_points[0][0];
        let image_u = &control_points[0][control_points[0].len() - 1] - image_origin;
        let image_v = &control_points[control_points.len() - 1][0] - image_origin;
        if decided_order(compare_reals(
            &image_u.cross(&image_v).norm_squared(),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Greater
        {
            return Ok(None);
        }
        for (row, v_coordinate) in control_points.iter().zip(&v_coordinates) {
            for (point, u_coordinate) in row.iter().zip(&u_coordinates) {
                let expected = image_origin.clone()
                    + image_u.clone() * u_coordinate
                    + image_v.clone() * v_coordinate;
                if !points_equal(point, &expected)? {
                    return Ok(None);
                }
            }
        }
        let parameter_u = divide_vector_by_real(image_u, &u_span)?;
        let parameter_v = divide_vector_by_real(image_v, &v_span)?;
        let parameter_origin =
            image_origin.clone() - parameter_u.clone() * &u_start - parameter_v.clone() * &v_start;
        Ok(Some(Self::plane(
            parameter_origin,
            parameter_u,
            parameter_v,
        )?))
    }

    /// Pull back a spatial rational Bézier through a planar bilinear
    /// tensor with independent fractional-linear coordinates.
    ///
    /// First prove the spatial Bézier controls lie in the plane of a
    /// nondegenerate `2×2` parallelogram with positive, nonconstant rank-one
    /// weights. An off-plane control rules out the inverse even when the
    /// projected curve agrees at every parameter. Inconclusive tests propagate.
    /// The caller must check the resulting UV image against the active patch.
    ///
    /// Map the inverse coordinates back to native knot units before
    /// multiplying their denominators in Bernstein form. Return `None`
    /// outside this specialization, including when the combined weights
    /// include a nonpositive value or a spatial control misses the plane.
    pub(crate) fn affine_bilinear_inverse_pcurve(
        &self,
        curve: &Curve3,
    ) -> GeometryResult<Option<Curve2>> {
        let (control_points, surface_weights, u_start, u_span, v_start, v_span) =
            match &self.data.geometry {
                SurfaceGeometry::RationalBezier(surface)
                    if surface.control_points.len() == 2
                        && surface.weights.len() == 2
                        && surface
                            .control_points
                            .iter()
                            .zip(&surface.weights)
                            .all(|(points, weights)| points.len() == 2 && weights.len() == 2) =>
                {
                    (
                        &surface.control_points,
                        &surface.weights,
                        Real::zero(),
                        Real::one(),
                        Real::zero(),
                        Real::one(),
                    )
                }
                SurfaceGeometry::Nurbs(surface)
                    if surface.u_degree == 1
                        && surface.v_degree == 1
                        && surface.control_points.len() == 2
                        && surface.weights.len() == 2
                        && surface
                            .control_points
                            .iter()
                            .zip(&surface.weights)
                            .all(|(points, weights)| points.len() == 2 && weights.len() == 2) =>
                {
                    let u_start = surface.u_knots[1].clone();
                    let u_end = surface.u_knots[2].clone();
                    let v_start = surface.v_knots[1].clone();
                    let v_end = surface.v_knots[2].clone();
                    (
                        &surface.control_points,
                        &surface.weights,
                        u_start.clone(),
                        u_end - u_start,
                        v_start.clone(),
                        v_end - v_start,
                    )
                }
                _ => return Ok(None),
            };
        let first_weight = &surface_weights[0][0];
        let mut nonconstant_weights = false;
        for weight in surface_weights.iter().flatten().skip(1) {
            if decided_order(compare_reals(
                weight,
                first_weight,
                crate::STRICT_PREDICATES,
            ))? != Ordering::Equal
            {
                nonconstant_weights = true;
                break;
            }
        }
        if !nonconstant_weights {
            return Ok(None);
        }
        let origin = &control_points[0][0];
        let u = &control_points[0][1] - origin;
        let v = &control_points[1][0] - origin;
        let normal = u.cross(&v);
        if decided_order(compare_reals(
            &normal.norm_squared(),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Greater
            || !points_equal(
                &control_points[1][1],
                &(origin.clone() + u.clone() + v.clone()),
            )?
            || decided_order(compare_reals(
                &(&surface_weights[0][0] * &surface_weights[1][1]),
                &(&surface_weights[0][1] * &surface_weights[1][0]),
                crate::STRICT_PREDICATES,
            ))? != Ordering::Equal
        {
            return Ok(None);
        }
        // Projection discards the normal component. For a positive-weight
        // Bézier the plane residual vanishes identically exactly when each
        // weighted Bernstein coefficient vanishes.
        let Some(spatial) = curve.rational_bezier_geometry() else {
            return Ok(None);
        };
        if !controls_in_plane(spatial.control_points, origin, &normal)? {
            return Ok(None);
        }
        let Some(projected) = project_curve_to_plane_frame(curve, origin, &u, &v)? else {
            return Ok(None);
        };
        let Some(CurveGeometry2::RationalBezier(projected)) = projected.geometry() else {
            return Ok(None);
        };
        let x = projected
            .homogeneous_controls()
            .iter()
            .map(|control| control.x().clone())
            .collect::<Vec<_>>();
        let y = projected
            .homogeneous_controls()
            .iter()
            .map(|control| control.y().clone())
            .collect::<Vec<_>>();
        let weights = projected.weights();
        let u_numerator = x
            .iter()
            .map(|value| &surface_weights[0][0] * value)
            .collect::<Vec<_>>();
        let u_denominator = weights
            .iter()
            .zip(&x)
            .map(|(weight, value)| {
                &surface_weights[0][1] * (weight - value) + &surface_weights[0][0] * value
            })
            .collect::<Vec<_>>();
        let v_numerator = y
            .iter()
            .map(|value| &surface_weights[0][0] * value)
            .collect::<Vec<_>>();
        let v_denominator = weights
            .iter()
            .zip(&y)
            .map(|(weight, value)| {
                &surface_weights[1][0] * (weight - value) + &surface_weights[0][0] * value
            })
            .collect::<Vec<_>>();
        let u_native_numerator = u_denominator
            .iter()
            .zip(&u_numerator)
            .map(|(denominator, numerator)| &u_start * denominator + &u_span * numerator)
            .collect::<Vec<_>>();
        let v_native_numerator = v_denominator
            .iter()
            .zip(&v_numerator)
            .map(|(denominator, numerator)| &v_start * denominator + &v_span * numerator)
            .collect::<Vec<_>>();
        let common_weights = bernstein_product(&u_denominator, &v_denominator)?;
        for weight in &common_weights {
            if decided_order(compare_reals(
                weight,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? != Ordering::Greater
            {
                return Ok(None);
            }
        }
        let u_homogeneous = bernstein_product(&u_native_numerator, &v_denominator)?;
        let v_homogeneous = bernstein_product(&v_native_numerator, &u_denominator)?;
        let controls = u_homogeneous
            .iter()
            .zip(&v_homogeneous)
            .zip(&common_weights)
            .map(|((u, v), weight)| {
                Ok(CurvePoint2::new(
                    (u / weight).map_err(GeometryError::Numeric)?,
                    (v / weight).map_err(GeometryError::Numeric)?,
                ))
            })
            .collect::<GeometryResult<Vec<_>>>()?;
        Ok(Some(Curve2::from(RationalBezier2::try_new(
            controls,
            common_weights,
        )?)))
    }

    /// Extracts one exact tensor-product iso-curve.
    ///
    /// Rational Bézier surfaces collapse the orthogonal homogeneous control
    /// direction with de Casteljau. NURBS surfaces use homogeneous de Boor and
    /// retain the varying direction's authored degree and knot vector.
    /// `U` holds v fixed and `V` holds u fixed. The constant must be in its
    /// closed chart. Other families report `UnsupportedSubdivision`. Span
    /// selection, projection and curve validation errors propagate.
    pub fn iso_curve(&self, axis: SurfaceIsoAxis, constant: &Real) -> GeometryResult<Curve3> {
        crate::context::strict(|| {
            let homogeneous_to_curve_data = |controls: Vec<HomogeneousPoint3>| {
                let mut points = Vec::with_capacity(controls.len());
                let mut weights = Vec::with_capacity(controls.len());
                for control in controls {
                    weights.push(control.w.clone());
                    points.push(control.project()?);
                }
                Ok::<_, GeometryError>((points, weights))
            };
            match &self.data.geometry {
                SurfaceGeometry::RationalBezier(surface) => {
                    if !ParameterDomain::unit().contains(constant)? {
                        return Err(GeometryError::ParameterOutsideDomain);
                    }
                    let controls = surface.homogeneous_controls();
                    let iso_controls = match axis {
                        SurfaceIsoAxis::U => (0..controls[0].len())
                            .map(|column| {
                                evaluate_homogeneous_bezier_value(
                                    &controls
                                        .iter()
                                        .map(|row| row[column].clone())
                                        .collect::<Vec<_>>(),
                                    constant,
                                )
                                .ok_or(GeometryError::InvalidControlNetShape)
                            })
                            .collect::<GeometryResult<Vec<_>>>()?,
                        SurfaceIsoAxis::V => controls
                            .iter()
                            .map(|row| {
                                evaluate_homogeneous_bezier_value(row, constant)
                                    .ok_or(GeometryError::InvalidControlNetShape)
                            })
                            .collect::<GeometryResult<Vec<_>>>()?,
                    };
                    let (points, weights) = homogeneous_to_curve_data(iso_controls)?;
                    Curve3::rational_bezier(points, weights)
                }
                SurfaceGeometry::Nurbs(surface) => {
                    let (domain, degree, knots, control_count) = match axis {
                        SurfaceIsoAxis::U => (
                            match &self.data.domain.v {
                                SurfaceParameterDomain::Closed(domain) => domain,
                                _ => return Err(GeometryError::InvalidParameterDomain),
                            },
                            surface.v_degree,
                            &surface.v_knots,
                            surface.control_points.len(),
                        ),
                        SurfaceIsoAxis::V => (
                            match &self.data.domain.u {
                                SurfaceParameterDomain::Closed(domain) => domain,
                                _ => return Err(GeometryError::InvalidParameterDomain),
                            },
                            surface.u_degree,
                            &surface.u_knots,
                            surface.control_points[0].len(),
                        ),
                    };
                    if !domain.contains_real(constant)? {
                        return Err(GeometryError::ParameterOutsideDomain);
                    }
                    let span = find_span(
                        constant,
                        &domain.represented_domain()?,
                        degree,
                        control_count,
                        knots,
                    )?;
                    let controls = surface.homogeneous_controls();
                    let iso_controls = match axis {
                        SurfaceIsoAxis::U => (0..controls[0].len())
                            .map(|column| {
                                evaluate_homogeneous_de_boor_jet(
                                    &controls
                                        .iter()
                                        .map(|row| row[column].clone())
                                        .collect::<Vec<_>>(),
                                    &surface.v_knots,
                                    surface.v_degree,
                                    span,
                                    constant,
                                )
                                .map(|(value, _)| value)
                            })
                            .collect::<GeometryResult<Vec<_>>>()?,
                        SurfaceIsoAxis::V => controls
                            .iter()
                            .map(|row| {
                                evaluate_homogeneous_de_boor_jet(
                                    row,
                                    &surface.u_knots,
                                    surface.u_degree,
                                    span,
                                    constant,
                                )
                                .map(|(value, _)| value)
                            })
                            .collect::<GeometryResult<Vec<_>>>()?,
                    };
                    let (points, weights) = homogeneous_to_curve_data(iso_controls)?;
                    match axis {
                        SurfaceIsoAxis::U => Curve3::nurbs(
                            surface.u_degree,
                            points,
                            weights,
                            surface.u_knots.clone(),
                        ),
                        SurfaceIsoAxis::V => Curve3::nurbs(
                            surface.v_degree,
                            points,
                            weights,
                            surface.v_knots.clone(),
                        ),
                    }
                }
                _ => Err(GeometryError::UnsupportedSubdivision),
            }
        })
    }

    /// Returns the canonical exact parameter domain.
    pub fn domain(&self) -> &SurfaceDomain {
        &self.data.domain
    }

    /// Returns conservative exact model-space bounds.
    ///
    /// Positive-weight tensor-product spline surfaces lie in the convex hull
    /// of their affine control net. Infinite analytic families are reported as
    /// unbounded; bounded analytic families use an exact enclosing cube. Only
    /// successful bounds are cached; unresolved comparisons remain retryable.
    /// Sphere and torus cubes use the sphere radius and the sum of torus radii
    /// respectively. A revolution sweeps the profile box, retaining the axis
    /// direction and origin. The enclosure includes the full carrier before
    /// face trims. Clones reuse the same successful computation.
    pub fn bounds(&self) -> GeometryResult<SurfaceBounds> {
        crate::context::strict(|| {
            crate::cache::get_or_try_init(&self.data.bounds, || match &self.data.geometry {
                SurfaceGeometry::Plane(_)
                | SurfaceGeometry::Cylinder(_)
                | SurfaceGeometry::Cone(_)
                | SurfaceGeometry::Extrusion(_) => Ok(SurfaceBounds::Unbounded),
                SurfaceGeometry::Sphere(surface) => Ok(SurfaceBounds::Bounded(Box::new(
                    centered_cube_bounds(&surface.center, &surface.radius),
                ))),
                SurfaceGeometry::Torus(surface) => {
                    Ok(SurfaceBounds::Bounded(Box::new(centered_cube_bounds(
                        &surface.center,
                        &(&surface.major_radius + &surface.minor_radius),
                    ))))
                }
                SurfaceGeometry::Revolution(surface) => Ok(SurfaceBounds::Bounded(Box::new(
                    revolution_bounds(surface)?,
                ))),
                SurfaceGeometry::RationalBezier(surface) => Ok(SurfaceBounds::Bounded(Box::new(
                    exact_surface_control_bounds(&surface.control_points)?,
                ))),
                SurfaceGeometry::Nurbs(surface) => Ok(SurfaceBounds::Bounded(Box::new(
                    exact_surface_control_bounds(&surface.control_points)?,
                ))),
            })
            .cloned()
        })
    }

    /// Evaluates represented coefficients for internal surface algorithms.
    pub(crate) fn evaluate_real(&self, parameter: &Point2) -> GeometryResult<Point3> {
        crate::context::strict(|| {
            validate_surface_parameter(&self.data.domain, parameter)?;
            match &self.data.geometry {
                SurfaceGeometry::Plane(plane) => {
                    let displacement =
                        plane.u.clone() * &parameter.x + plane.v.clone() * &parameter.y;
                    Ok(plane.origin.clone() + displacement)
                }
                SurfaceGeometry::Cylinder(surface) => {
                    let (sin_u, cos_u) = (parameter.x.clone().sin(), parameter.x.clone().cos());
                    Ok(surface.origin.clone()
                        + surface.frame.x.clone() * (&surface.radius * cos_u)
                        + surface.frame.y.clone() * (&surface.radius * sin_u)
                        + surface.frame.z.clone() * &parameter.y)
                }
                SurfaceGeometry::Sphere(surface) => {
                    let (sin_u, cos_u) = (parameter.x.clone().sin(), parameter.x.clone().cos());
                    let (sin_v, cos_v) = (parameter.y.clone().sin(), parameter.y.clone().cos());
                    Ok(surface.center.clone()
                        + surface.frame.x.clone() * (&surface.radius * &cos_v * cos_u)
                        + surface.frame.y.clone() * (&surface.radius * cos_v * sin_u)
                        + surface.frame.z.clone() * (&surface.radius * sin_v))
                }
                SurfaceGeometry::Cone(surface) => {
                    let (sin_u, cos_u) = (parameter.x.clone().sin(), parameter.x.clone().cos());
                    let sin_angle = surface.semi_angle.clone().sin();
                    let cos_angle = surface.semi_angle.clone().cos();
                    Ok(surface.apex.clone()
                        + surface.frame.z.clone() * (&parameter.y * cos_angle)
                        + surface.frame.x.clone() * (&parameter.y * &sin_angle * cos_u)
                        + surface.frame.y.clone() * (&parameter.y * sin_angle * sin_u))
                }
                SurfaceGeometry::Torus(surface) => {
                    let (sin_u, cos_u) = (parameter.x.clone().sin(), parameter.x.clone().cos());
                    let (sin_v, cos_v) = (parameter.y.clone().sin(), parameter.y.clone().cos());
                    let radial_distance = &surface.major_radius + &surface.minor_radius * &cos_v;
                    Ok(surface.center.clone()
                        + surface.frame.x.clone() * (&radial_distance * cos_u)
                        + surface.frame.y.clone() * (&radial_distance * sin_u)
                        + surface.frame.z.clone() * (&surface.minor_radius * sin_v))
                }
                SurfaceGeometry::Extrusion(surface) => {
                    Ok(surface.profile.evaluate_real(&parameter.x)?
                        + surface.direction.clone() * &parameter.y)
                }
                SurfaceGeometry::Revolution(surface) => {
                    let profile_point = surface.profile.evaluate_real(&parameter.y)?;
                    Ok(rotate_point_about_axis(
                        &profile_point,
                        &surface.axis_origin,
                        &surface.axis,
                        &parameter.x,
                    ))
                }
                SurfaceGeometry::RationalBezier(surface) => {
                    evaluate_tensor_bezier(surface.homogeneous_controls(), parameter)
                }
                SurfaceGeometry::Nurbs(surface) => {
                    evaluate_tensor_nurbs(surface, &self.data.domain, parameter)
                }
            }
        })
    }

    /// Check the chart first and differentiate in authored axis order. At knots,
    /// use the right span except at the upper bound. A singular pair of tangents
    /// can still be returned. Only normal construction requires full rank.
    fn represented_partials(&self, parameter: &Point2) -> GeometryResult<SurfacePartials> {
        crate::context::strict(|| {
            validate_surface_parameter(&self.data.domain, parameter)?;
            match &self.data.geometry {
                SurfaceGeometry::Plane(plane) => Ok(SurfacePartials::from_coordinates(
                    plane.u.clone(),
                    plane.v.clone(),
                )),
                SurfaceGeometry::Cylinder(surface) => {
                    let (sin_u, cos_u) = (parameter.x.clone().sin(), parameter.x.clone().cos());
                    Ok(SurfacePartials::from_coordinates(
                        surface.frame.x.clone() * (-&surface.radius * sin_u)
                            + surface.frame.y.clone() * (&surface.radius * cos_u),
                        surface.frame.z.clone(),
                    ))
                }
                SurfaceGeometry::Sphere(surface) => {
                    let (sin_u, cos_u) = (parameter.x.clone().sin(), parameter.x.clone().cos());
                    let (sin_v, cos_v) = (parameter.y.clone().sin(), parameter.y.clone().cos());
                    Ok(SurfacePartials::from_coordinates(
                        surface.frame.x.clone() * (-&surface.radius * &cos_v * &sin_u)
                            + surface.frame.y.clone() * (&surface.radius * &cos_v * &cos_u),
                        surface.frame.x.clone() * (-&surface.radius * &sin_v * &cos_u)
                            + surface.frame.y.clone() * (-&surface.radius * &sin_v * &sin_u)
                            + surface.frame.z.clone() * (&surface.radius * cos_v),
                    ))
                }
                SurfaceGeometry::Cone(surface) => {
                    let (sin_u, cos_u) = (parameter.x.clone().sin(), parameter.x.clone().cos());
                    let sin_angle = surface.semi_angle.clone().sin();
                    let cos_angle = surface.semi_angle.clone().cos();
                    Ok(SurfacePartials::from_coordinates(
                        surface.frame.x.clone() * (-&parameter.y * &sin_angle * &sin_u)
                            + surface.frame.y.clone() * (&parameter.y * &sin_angle * &cos_u),
                        surface.frame.x.clone() * (&sin_angle * cos_u)
                            + surface.frame.y.clone() * (&sin_angle * sin_u)
                            + surface.frame.z.clone() * cos_angle,
                    ))
                }
                SurfaceGeometry::Torus(surface) => {
                    let (sin_u, cos_u) = (parameter.x.clone().sin(), parameter.x.clone().cos());
                    let (sin_v, cos_v) = (parameter.y.clone().sin(), parameter.y.clone().cos());
                    let radial_distance = &surface.major_radius + &surface.minor_radius * &cos_v;
                    Ok(SurfacePartials::from_coordinates(
                        surface.frame.x.clone() * (-&radial_distance * &sin_u)
                            + surface.frame.y.clone() * (&radial_distance * &cos_u),
                        surface.frame.x.clone() * (-&surface.minor_radius * &sin_v * &cos_u)
                            + surface.frame.y.clone() * (-&surface.minor_radius * &sin_v * &sin_u)
                            + surface.frame.z.clone() * (&surface.minor_radius * cos_v),
                    ))
                }
                SurfaceGeometry::Extrusion(surface) => Ok(SurfacePartials {
                    u: surface
                        .profile
                        .derivative_at(&parameter.x.clone().into(), 1)?,
                    v: GeometricVector3::from_coordinates(surface.direction.clone()),
                }),
                SurfaceGeometry::Revolution(surface) => {
                    let profile_point = surface.profile.evaluate_real(&parameter.y)?;
                    let profile_derivative = surface
                        .profile
                        .derivative_at(&parameter.y.clone().into(), 1)?
                        .require_coordinates()?
                        .clone();
                    let relative = &profile_point - &surface.axis_origin;
                    let axial = surface.axis.clone() * surface.axis.dot(&relative);
                    let radial = relative - axial;
                    let sin = parameter.x.clone().sin();
                    let cos = parameter.x.clone().cos();
                    let u = radial.clone() * -sin + surface.axis.cross(&radial) * cos;
                    let v =
                        rotate_vector_about_axis(&profile_derivative, &surface.axis, &parameter.x);
                    Ok(SurfacePartials::from_coordinates(u, v))
                }
                SurfaceGeometry::RationalBezier(surface) => {
                    evaluate_tensor_bezier_partials(surface.homogeneous_controls(), parameter)
                }
                SurfaceGeometry::Nurbs(surface) => {
                    evaluate_tensor_nurbs_partials(surface, &self.data.domain, parameter)
                }
            }
        })
    }

    /// Returns the exact unit normal induced by the authored parameter order.
    ///
    /// Poles, cone apices, revolution-axis contacts, and other rank-deficient
    /// parameters return [`GeometryError::SingularSurfaceParameter`].
    pub fn normal_at(
        &self,
        parameter: &hypercurve::CurvePoint2,
    ) -> GeometryResult<GeometricVector3> {
        crate::context::strict(|| self.partials_at(parameter)?.normal())
    }

    /// Splits a supported finite tensor-product surface along interior `u`.
    /// Bézier children each use a unit chart. NURBS children retain their
    /// native subintervals. The lower-u piece comes first. Boundary and
    /// exterior parameters on a represented closed axis give `SplitAtBoundary`.
    /// Unsupported axes, uncertain comparisons and failed projections propagate.
    pub fn split_u_at(&self, parameter: &Real) -> GeometryResult<(Self, Self)> {
        crate::context::strict(|| {
            let SurfaceParameterDomain::Closed(domain) = self.domain().u() else {
                return Err(GeometryError::UnsupportedSubdivision);
            };
            require_interior_parameter(&domain.represented_domain()?, parameter)?;
            match &self.data.geometry {
                SurfaceGeometry::RationalBezier(surface) => {
                    split_rational_bezier_surface_u(surface, parameter)
                }
                SurfaceGeometry::Nurbs(surface) => split_nurbs_surface_u(surface, parameter),
                _ => Err(GeometryError::UnsupportedSubdivision),
            }
        })
    }

    /// Splits a supported finite tensor-product surface along interior `v`.
    /// The lower-v piece comes first. Chart ownership and failure rules match
    /// [`Self::split_u_at`] with the two axes exchanged.
    pub fn split_v_at(&self, parameter: &Real) -> GeometryResult<(Self, Self)> {
        crate::context::strict(|| {
            let SurfaceParameterDomain::Closed(domain) = self.domain().v() else {
                return Err(GeometryError::UnsupportedSubdivision);
            };
            require_interior_parameter(&domain.represented_domain()?, parameter)?;
            match &self.data.geometry {
                SurfaceGeometry::RationalBezier(surface) => {
                    split_rational_bezier_surface_v(surface, parameter)
                }
                SurfaceGeometry::Nurbs(surface) => split_nurbs_surface_v(surface, parameter),
                _ => Err(GeometryError::UnsupportedSubdivision),
            }
        })
    }

    /// Returns the authored plane origin when this is a plane.
    pub fn plane_origin(&self) -> Option<&Point3> {
        match &self.data.geometry {
            SurfaceGeometry::Plane(plane) => Some(&plane.origin),
            SurfaceGeometry::Cylinder(_)
            | SurfaceGeometry::Sphere(_)
            | SurfaceGeometry::Cone(_)
            | SurfaceGeometry::Torus(_)
            | SurfaceGeometry::Extrusion(_)
            | SurfaceGeometry::Revolution(_)
            | SurfaceGeometry::RationalBezier(_)
            | SurfaceGeometry::Nurbs(_) => None,
        }
    }

    /// Returns the authored plane parameter directions when this is a plane.
    pub fn plane_directions(&self) -> Option<(&Vector3, &Vector3)> {
        match &self.data.geometry {
            SurfaceGeometry::Plane(plane) => Some((&plane.u, &plane.v)),
            SurfaceGeometry::Cylinder(_)
            | SurfaceGeometry::Sphere(_)
            | SurfaceGeometry::Cone(_)
            | SurfaceGeometry::Torus(_)
            | SurfaceGeometry::Extrusion(_)
            | SurfaceGeometry::Revolution(_)
            | SurfaceGeometry::RationalBezier(_)
            | SurfaceGeometry::Nurbs(_) => None,
        }
    }

    /// Copy defining coefficients and nested profiles for inspection or replay.
    /// The domain and caches are derived again when a surface is reconstructed.
    pub(crate) fn exact_data(&self) -> SurfaceExactData {
        match &self.data.geometry {
            SurfaceGeometry::Plane(surface) => SurfaceExactData::Plane {
                origin: surface.origin.clone(),
                u: surface.u.clone(),
                v: surface.v.clone(),
            },
            SurfaceGeometry::Cylinder(surface) => SurfaceExactData::Cylinder {
                origin: surface.origin.clone(),
                x: surface.frame.x.clone(),
                y: surface.frame.y.clone(),
                axis: surface.frame.z.clone(),
                radius: surface.radius.clone(),
            },
            SurfaceGeometry::Sphere(surface) => SurfaceExactData::Sphere {
                center: surface.center.clone(),
                x: surface.frame.x.clone(),
                y: surface.frame.y.clone(),
                axis: surface.frame.z.clone(),
                radius: surface.radius.clone(),
            },
            SurfaceGeometry::Cone(surface) => SurfaceExactData::Cone {
                apex: surface.apex.clone(),
                x: surface.frame.x.clone(),
                y: surface.frame.y.clone(),
                axis: surface.frame.z.clone(),
                semi_angle: surface.semi_angle.clone(),
            },
            SurfaceGeometry::Torus(surface) => SurfaceExactData::Torus {
                center: surface.center.clone(),
                x: surface.frame.x.clone(),
                y: surface.frame.y.clone(),
                axis: surface.frame.z.clone(),
                major_radius: surface.major_radius.clone(),
                minor_radius: surface.minor_radius.clone(),
            },
            SurfaceGeometry::Extrusion(surface) => SurfaceExactData::Extrusion {
                profile: Box::new(surface.profile.exact_data()),
                direction: surface.direction.clone(),
            },
            SurfaceGeometry::Revolution(surface) => SurfaceExactData::Revolution {
                profile: Box::new(surface.profile.exact_data()),
                axis_origin: surface.axis_origin.clone(),
                axis: surface.axis.clone(),
            },
            SurfaceGeometry::RationalBezier(surface) => SurfaceExactData::RationalBezier {
                control_points: surface.control_points.clone(),
                weights: surface.weights.clone(),
            },
            SurfaceGeometry::Nurbs(surface) => SurfaceExactData::Nurbs {
                u_degree: surface.u_degree,
                v_degree: surface.v_degree,
                control_points: surface.control_points.clone(),
                weights: surface.weights.clone(),
                u_knots: surface.u_knots.clone(),
                v_knots: surface.v_knots.clone(),
            },
        }
    }

    /// Borrows a native extrusion's exact profile and authored direction.
    ///
    /// Its chart is `S(u, v) = profile(u) + v * direction`; the direction need
    /// not have unit length. Other surface families return `None`. This does
    /// not fit or recognize another carrier as an extrusion.
    pub fn extrusion_profile_and_direction(&self) -> Option<(&Curve3, &Vector3)> {
        match &self.data.geometry {
            SurfaceGeometry::Extrusion(surface) => Some((&surface.profile, &surface.direction)),
            _ => None,
        }
    }

    /// Rotate the entire profile to a fixed angle about the revolution axis.
    /// Preserve the native family where possible. Transform and reconstruction
    /// failures propagate. Other surfaces report unsupported subdivision.
    pub(crate) fn revolution_meridian_curve(&self, angle: &Real) -> GeometryResult<Curve3> {
        let SurfaceGeometry::Revolution(surface) = &self.data.geometry else {
            return Err(GeometryError::UnsupportedSubdivision);
        };
        let rotate_point = |point: &Point3| {
            rotate_point_about_axis(point, &surface.axis_origin, &surface.axis, angle)
        };
        let rotate_vector =
            |vector: &Vector3| rotate_vector_about_axis(vector, &surface.axis, angle);
        match surface.profile.exact_data() {
            Curve3ExactData::AffineImage(_)
            | Curve3ExactData::Rotation(_)
            | Curve3ExactData::Translation(_) => surface.profile.transformed(&rotation_transform(
                &surface.axis_origin,
                &surface.axis,
                angle,
            )),
            Curve3ExactData::PlanarImage(mut image) => {
                image.origin = rotate_point(&image.origin);
                image.u = rotate_vector(&image.u);
                image.v = rotate_vector(&image.v);
                Curve3::from_planar_image(*image)
            }
            Curve3ExactData::TensorImage(image) => image.transformed(&rotation_transform(
                &surface.axis_origin,
                &surface.axis,
                angle,
            )),
            Curve3ExactData::Line(line) => {
                Curve3::line(rotate_point(&line.start), rotate_point(&line.end))
            }
            Curve3ExactData::RationalBezier {
                control_points,
                weights,
            } => Curve3::rational_bezier(
                control_points.iter().map(rotate_point).collect::<Vec<_>>(),
                weights,
            ),
            Curve3ExactData::Nurbs {
                degree,
                control_points,
                weights,
                knots,
            } => Curve3::nurbs(
                degree,
                control_points.iter().map(rotate_point).collect::<Vec<_>>(),
                weights,
                knots,
            ),
            Curve3ExactData::EllipseArc(data) => Curve3::from_exact_data(
                Curve3ExactData::EllipseArc(Box::new(EllipseArcExactData {
                    circle: data.circle,
                    center: rotate_point(&data.center),
                    x: rotate_vector(&data.x),
                    y: rotate_vector(&data.y),
                    x_radius: data.x_radius,
                    y_radius: data.y_radius,
                    domain_start: data.domain_start,
                    domain_end: data.domain_end,
                    angle_at_start: data.angle_at_start,
                    direction: data.direction,
                })),
            ),
        }
    }

    /// Ask the profile for strict separation from the axis before using a regular
    /// rotational chart. Propagate inconclusive clearance and unsupported families.
    pub(crate) fn revolution_profile_is_strictly_off_axis(&self) -> GeometryResult<bool> {
        let SurfaceGeometry::Revolution(surface) = &self.data.geometry else {
            return Err(GeometryError::UnsupportedSubdivision);
        };
        surface
            .profile
            .is_strictly_off_axis(&surface.axis_origin, &surface.axis)
    }

    /// Retain the orbit of a possibly selected profile point with the requested
    /// angular domain, sign and phase. Rotation construction checks axis clearance.
    pub(crate) fn revolution_rotation_curve(
        &self,
        profile_parameter: &Parameter,
        domain: ParameterDomain,
        angle_direction: i8,
        angle_offset: Real,
    ) -> GeometryResult<Curve3> {
        let SurfaceGeometry::Revolution(surface) = &self.data.geometry else {
            return Err(GeometryError::UnsupportedSubdivision);
        };
        Curve3::from_rotation(RotationCurve3 {
            origin: surface.profile.point_at(profile_parameter)?,
            axis_origin: surface.axis_origin.clone(),
            axis: surface.axis.clone(),
            domain,
            angle_direction,
            angle_offset,
        })
    }

    /// Construct a circle on a represented profile latitude. Its zero-angle
    /// direction is the radial displacement from the axis. An axis point is singular.
    pub(crate) fn revolution_latitude_curve(
        &self,
        profile_parameter: &Real,
        angle_start: Real,
        angle_end: Real,
    ) -> GeometryResult<Curve3> {
        let SurfaceGeometry::Revolution(surface) = &self.data.geometry else {
            return Err(GeometryError::UnsupportedSubdivision);
        };
        let profile_point = surface.profile.evaluate_real(profile_parameter)?;
        let relative = &profile_point - &surface.axis_origin;
        let axial = surface.axis.clone() * surface.axis.dot(&relative);
        let radial = relative - &axial;
        if decided_order(compare_reals(
            &radial.norm_squared(),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Greater
        {
            return Err(GeometryError::SingularSurfaceParameter);
        }
        let radius = radial
            .norm_squared()
            .sqrt()
            .map_err(GeometryError::Numeric)?;
        let x = (radial / &radius).map_err(GeometryError::Numeric)?;
        let y = surface.axis.cross(&x);
        Curve3::circle_arc(
            surface.axis_origin.clone() + axial,
            x,
            y,
            radius,
            angle_start,
            angle_end,
        )
    }

    /// Rebuild via validated constructors, including the nested sweep profile.
    /// Reject malformed coefficients and propagate undecided frame or domain tests.
    pub(crate) fn from_exact_data(data: SurfaceExactData) -> GeometryResult<Self> {
        match data {
            SurfaceExactData::Plane { origin, u, v } => Self::plane(origin, u, v),
            SurfaceExactData::Cylinder {
                origin,
                x,
                y,
                axis,
                radius,
            } => Self::cylinder(origin, x, y, axis, radius),
            SurfaceExactData::Sphere {
                center,
                x,
                y,
                axis,
                radius,
            } => Self::sphere(center, x, y, axis, radius),
            SurfaceExactData::Cone {
                apex,
                x,
                y,
                axis,
                semi_angle,
            } => Self::cone(apex, x, y, axis, semi_angle),
            SurfaceExactData::Torus {
                center,
                x,
                y,
                axis,
                major_radius,
                minor_radius,
            } => Self::torus(center, x, y, axis, major_radius, minor_radius),
            SurfaceExactData::Extrusion { profile, direction } => {
                Self::extrusion(Curve3::from_exact_data(*profile)?, direction)
            }
            SurfaceExactData::Revolution {
                profile,
                axis_origin,
                axis,
            } => Self::revolution(Curve3::from_exact_data(*profile)?, axis_origin, axis),
            SurfaceExactData::RationalBezier {
                control_points,
                weights,
            } => Self::rational_bezier(control_points, weights),
            SurfaceExactData::Nurbs {
                u_degree,
                v_degree,
                control_points,
                weights,
                u_knots,
                v_knots,
            } => Self::nurbs(
                u_degree,
                v_degree,
                control_points,
                weights,
                u_knots,
                v_knots,
            ),
        }
    }

    /// Intersects this surface with a finite spatial curve.
    ///
    /// Planes admit lines, elliptic and circular arcs, rational Bézier and
    /// NURBS curves, and supported planar images. A sphere accepts circular
    /// arcs in any plane. On cylinders and cones the circle plane must be
    /// perpendicular to the axis. Ring tori also admit meridian planes with
    /// the circle center off the axis. At either extreme torus height every
    /// isolated contact of a horizontal circle is a repeated root, including
    /// both parameter visits when the contact lies on a full-turn seam.
    ///
    /// Lines, positive-weight rational Bézier curves and NURBS against
    /// spheres, cylinders, cones and ring tori return the complete contact set
    /// of the exact homogenized carrier equation; roots without a scalar view
    /// remain selected parameters. Cone roots on the opposite nappe are
    /// rejected, and a coincident span crossing the cone apex fails typed.
    /// The same curve families against an extrusion of a line, rational
    /// Bézier or NURBS profile return complete contacts and coincident ranges
    /// from the exact projection along the extrusion direction.
    /// Full revolutions of such profiles use the exact quotient map to
    /// squared axis distance and height, again returning complete contacts.
    /// Tensor-image curves against planes, spheres, cylinders, cones and
    /// ring tori use the pulled-back surface equation on the UV square.
    /// A closed spline overlap needs an unambiguous value at each included
    /// knot. For a cone, a continuous generator can be split at the exact
    /// apex preimage to retain only nonnegative axial heights. A constant
    /// apex span contributes its full interval. Unsupported UV intersections,
    /// unresolved knot values or unavailable apex preimages can prevent
    /// completion.
    /// Finite lines against rational Bézier tensors intersect the pullbacks of
    /// two planes through the line and keep selected rational-form parameters.
    /// A refused phase or contact buffer in a scalar conic section
    /// returns numeric exhaustion before publishing any contacts.
    /// Unsupported curve/surface pairs fail with
    /// [`GeometryError::UnsupportedIntersection`].
    pub fn intersect_curve(&self, curve: &Curve3) -> GeometryResult<CurveSurfaceIntersection> {
        crate::context::strict(|| {
            if let (
                SurfaceGeometry::Plane(plane),
                CurveGeometry3::CircleArc(arc) | CurveGeometry3::EllipseArc(arc),
            ) = (&self.data.geometry, &curve.data.geometry)
            {
                return intersect_ellipse_arc_plane(curve, arc, plane);
            }
            if let (SurfaceGeometry::Plane(plane), CurveGeometry3::RationalBezier(bezier)) =
                (&self.data.geometry, &curve.data.geometry)
            {
                return intersect_rational_bezier_plane(curve, bezier, plane);
            }
            if let (SurfaceGeometry::Plane(plane), CurveGeometry3::Nurbs(nurbs)) =
                (&self.data.geometry, &curve.data.geometry)
            {
                return intersect_nurbs_plane(curve, nurbs, plane);
            }
            if let (SurfaceGeometry::Plane(plane), CurveGeometry3::PlanarImage(image)) =
                (&self.data.geometry, &curve.data.geometry)
            {
                return intersect_planar_image_plane(curve, image, plane);
            }
            if let (SurfaceGeometry::Sphere(sphere), CurveGeometry3::CircleArc(arc)) =
                (&self.data.geometry, &curve.data.geometry)
            {
                return intersect_circle_arc_sphere(curve, arc, sphere);
            }
            if let (SurfaceGeometry::Cylinder(cylinder), CurveGeometry3::CircleArc(arc)) =
                (&self.data.geometry, &curve.data.geometry)
            {
                return intersect_transverse_circle_arc_cylinder(curve, arc, cylinder);
            }
            if let (SurfaceGeometry::Cone(cone), CurveGeometry3::CircleArc(arc)) =
                (&self.data.geometry, &curve.data.geometry)
            {
                return intersect_transverse_circle_arc_cone(curve, arc, cone);
            }
            if let (SurfaceGeometry::Torus(torus), CurveGeometry3::CircleArc(arc)) =
                (&self.data.geometry, &curve.data.geometry)
            {
                return intersect_transverse_circle_arc_torus(curve, arc, torus);
            }
            if let CurveGeometry3::TensorImage(image) = &curve.data.geometry
                && let Some(result) = curve_tensor_image::intersect_tensor_image(curve, image, self)
            {
                return result;
            }
            // Lines keep their quadratic sphere/cylinder/cone fast paths below.
            if !matches!(&curve.data.geometry, CurveGeometry3::Line(_))
                && let Some(carrier) =
                    curve_implicit::ImplicitCarrier::from_surface(&self.data.geometry)
                && let Some(result) =
                    curve_implicit::intersect_rational_curve_implicit(curve, carrier)
            {
                return result;
            }
            if let SurfaceGeometry::Extrusion(surface) = &self.data.geometry
                && let Some(result) =
                    curve_extrusion::intersect_rational_curve_extrusion(curve, surface)
            {
                return result;
            }
            if let SurfaceGeometry::Revolution(surface) = &self.data.geometry
                && let Some(result) =
                    curve_revolution::intersect_rational_curve_revolution(curve, surface)
            {
                return result;
            }
            let Some((start, end)) = curve.line_endpoints() else {
                return Err(GeometryError::UnsupportedIntersection);
            };
            match &self.data.geometry {
                SurfaceGeometry::Plane(plane) => {
                    let normal = plane.u.cross(&plane.v);
                    let direction = end - start;
                    let denominator = normal.dot(&direction);
                    let start_value = normal.dot(&(start - &plane.origin));
                    match decided_order(compare_reals(
                        &denominator,
                        &Real::zero(),
                        crate::STRICT_PREDICATES,
                    ))? {
                        Ordering::Equal => {
                            if decided_order(compare_reals(
                                &start_value,
                                &Real::zero(),
                                crate::STRICT_PREDICATES,
                            ))? == Ordering::Equal
                            {
                                Ok(CurveSurfaceIntersection::Contained)
                            } else {
                                Ok(CurveSurfaceIntersection::None)
                            }
                        }
                        Ordering::Less | Ordering::Greater => {
                            let parameter =
                                ((-start_value) / denominator).map_err(GeometryError::Numeric)?;
                            isolated_line_parameters(
                                curve,
                                [(parameter, CurveSurfaceContactKind::Simple)],
                            )
                        }
                    }
                }
                SurfaceGeometry::Sphere(surface) => {
                    let offset = start - &surface.center;
                    quadratic_line_intersection(curve, &offset, &(end - start), &surface.radius)
                }
                SurfaceGeometry::Cylinder(surface) => {
                    let offset = start - &surface.origin;
                    let direction = end - start;
                    let radial_offset =
                        &offset - &(surface.frame.z.clone() * offset.dot(&surface.frame.z));
                    let radial_direction =
                        &direction - &(surface.frame.z.clone() * direction.dot(&surface.frame.z));
                    quadratic_line_intersection(
                        curve,
                        &radial_offset,
                        &radial_direction,
                        &surface.radius,
                    )
                }
                SurfaceGeometry::Cone(surface) => intersect_line_cone(curve, start, end, surface),
                SurfaceGeometry::Torus(torus) => curve_implicit::intersect_rational_curve_implicit(
                    curve,
                    curve_implicit::ImplicitCarrier::Torus(torus),
                )
                .expect("a line is a rational span"),
                SurfaceGeometry::RationalBezier(patch) => {
                    line_tensor::intersect_line_tensor(curve, start, end, patch)
                }
                SurfaceGeometry::Extrusion(_)
                | SurfaceGeometry::Revolution(_)
                | SurfaceGeometry::Nurbs(_) => Err(GeometryError::UnsupportedIntersection),
            }
        })
    }

    /// Intersects this surface with another supported surface.
    ///
    /// A plane parallel to an extrusion direction lifts each isolated
    /// profile contact to an unbounded line with the supplied direction.
    /// The anchor must have represented coordinates. Repeated visits
    /// remain separate even when they describe one line. An interval
    /// of profile contacts is outside this line solver.
    ///
    /// A plane perpendicular to a revolution axis can meet the axis
    /// and one or more latitude circles in the same cut. The axis point
    /// can keep a selected profile root. Each circle needs a represented
    /// profile point and parameter. Full profile containment names the
    /// revolution operand. Partial overlaps and multiple profile visits
    /// to the same positive radius remain unsupported.
    ///
    /// A sphere centered on a ring torus axis can meet it in full circles
    /// even with tilted sphere poles. Only matching or mirrored angular
    /// frames supply both parameter maps for these circles.
    ///
    /// On a positive-weight bilinear patch, a plane can meet one isolated
    /// corner and a separate rational branch. [Mixed components](SurfaceSurfaceIntersection::Components)
    /// retain both unless the branch itself visits that spatial point.
    /// For a pole-free rational graph the two affine boundary equations
    /// determine its exact interval in the patch. The resulting quadratic
    /// parameter curve and quartic spatial curve share a unit parameter
    /// increasing along the free coordinate. Whole boundary rulings are
    /// separate cases and can meet a second transverse ruling.
    /// A clamped 2×2 degree-one NURBS keeps its native knot coordinates.
    /// If the whole patch lies in the plane, containment names the patch operand.
    ///
    /// Higher-degree rational Bézier/plane sections include complete interior loops,
    /// isolated points and singular branches when the homogeneous pullback is
    /// admitted by Hypersolve's default finite-fiber topology controls and a
    /// whole-rectangle injectivity proof certifies its planar spatial image.
    /// A single clamped NURBS span can also retain a plane section in its
    /// authored knot rectangle when a native profile hit lacks scalar coordinates
    /// and the plane projection certifies injectivity on the whole span.
    /// On a translated profile, a transverse cut can also have isolated
    /// contacts on either limit of the ruling. These survive alongside
    /// the clipped graphs unless their spatial images are already covered.
    /// On translated multi-span splines a plane parallel to the rulings can
    /// recover isolated contacts using the profile root’s enclosing knot cell.
    /// Both native knot axes and the original factor order survive this recovery.
    /// A shared interior knot has no single polynomial contact exponent.
    /// Both pcurves keep the original source parameters. In the general
    /// polynomial pullback, uncertified projections and
    /// unsupported vertical, repeated or boundary components fail typed;
    /// no incomplete trace is returned as a complete section. Spheres,
    /// cylinders, cones and ring tori against such a tensor use the same
    /// complete decomposition of the pulled-back carrier equation; branches
    /// become retained tensor-image curves when an injective coordinate-plane
    /// projection certifies the tensor. Cylinders against nonparallel
    /// cylinders and off-axis spheres or tori are sectioned through an exact
    /// rational atlas of the cylinder's bounded relevant height range; ring tori
    /// against off-axis spheres and cones use an exact rational torus atlas,
    /// and cones against off-axis spheres an exact atlas of the cone.
    /// The configured
    /// solver work context participates where instrumented, but these limits
    /// do not bound all coefficient growth, heap use, elapsed time or cancellation.
    pub fn intersect_surface(&self, other: &Self) -> GeometryResult<SurfaceSurfaceIntersection> {
        self.intersect_surface_recording(other, None)
    }

    /// Solve the carrier pair under strict predicates. For finite face
    /// clipping, record the exact profile visit of each plane–extrusion
    /// generator in line order. The public line carrier exposes only
    /// spatial data. Its anchor need not identify a unique visit.
    /// Supply an empty vector. Only a successful generator section
    /// populates it. Other pairs follow the public dispatch unchanged.
    pub(crate) fn intersect_surface_recording(
        &self,
        other: &Self,
        extrusion_visits: Option<&mut Vec<Parameter>>,
    ) -> GeometryResult<SurfaceSurfaceIntersection> {
        crate::context::strict(|| match (&self.data.geometry, &other.data.geometry) {
            (SurfaceGeometry::Plane(first), SurfaceGeometry::Plane(second)) => {
                intersect_planes(first, second)
            }
            (SurfaceGeometry::Plane(plane), SurfaceGeometry::Sphere(sphere)) => {
                intersect_plane_sphere(plane, sphere)
            }
            (SurfaceGeometry::Sphere(sphere), SurfaceGeometry::Plane(plane)) => {
                intersect_plane_sphere(plane, sphere).map(swapped_curve_intersection)
            }
            (SurfaceGeometry::Plane(plane), SurfaceGeometry::Cylinder(cylinder)) => {
                intersect_plane_cylinder(plane, cylinder)
            }
            (SurfaceGeometry::Cylinder(cylinder), SurfaceGeometry::Plane(plane)) => {
                intersect_plane_cylinder(plane, cylinder).map(swapped_curve_intersection)
            }
            (SurfaceGeometry::Plane(plane), SurfaceGeometry::Cone(cone)) => {
                intersect_plane_cone(plane, cone)
            }
            (SurfaceGeometry::Cone(cone), SurfaceGeometry::Plane(plane)) => {
                intersect_plane_cone(plane, cone).map(swapped_curve_intersection)
            }
            (SurfaceGeometry::Plane(plane), SurfaceGeometry::Torus(torus)) => {
                intersect_plane_torus(plane, torus)
            }
            (SurfaceGeometry::Torus(torus), SurfaceGeometry::Plane(plane)) => {
                intersect_plane_torus(plane, torus).map(swapped_curve_intersection)
            }
            (SurfaceGeometry::Plane(plane), SurfaceGeometry::Extrusion(surface)) => {
                intersect_plane_extrusion(plane, surface, extrusion_visits)
            }
            (SurfaceGeometry::Extrusion(surface), SurfaceGeometry::Plane(plane)) => {
                intersect_plane_extrusion(plane, surface, extrusion_visits)
                    .map(swapped_curve_intersection)
            }
            (SurfaceGeometry::Plane(plane), SurfaceGeometry::Revolution(surface)) => {
                intersect_plane_revolution(plane, surface)
            }
            (SurfaceGeometry::Revolution(surface), SurfaceGeometry::Plane(plane)) => {
                intersect_plane_revolution(plane, surface).map(swapped_curve_intersection)
            }
            (SurfaceGeometry::Revolution(first), SurfaceGeometry::Revolution(second)) => {
                intersect_coaxial_revolutions(first, second)
            }
            (SurfaceGeometry::Plane(plane), SurfaceGeometry::RationalBezier(surface)) => {
                intersect_plane_rational_bezier_surface(plane, surface)
            }
            (SurfaceGeometry::RationalBezier(surface), SurfaceGeometry::Plane(plane)) => {
                intersect_plane_rational_bezier_surface(plane, surface)
                    .map(swapped_curve_intersection)
            }
            (SurfaceGeometry::Plane(plane), SurfaceGeometry::Nurbs(surface)) => {
                intersect_plane_nurbs_surface(plane, surface)
            }
            (SurfaceGeometry::Nurbs(surface), SurfaceGeometry::Plane(plane)) => {
                intersect_plane_nurbs_surface(plane, surface).map(swapped_curve_intersection)
            }
            (SurfaceGeometry::Cylinder(first), SurfaceGeometry::Cylinder(second)) => {
                let other = curve_implicit::ImplicitCarrier::Cylinder(second);
                if cylinder_atlas::special_route_applies(first, other)? {
                    intersect_parallel_cylinders(first, second)
                } else {
                    cylinder_atlas::intersect(first, other, SurfaceIntersectionOperand::First)
                }
            }
            (SurfaceGeometry::Cone(first), SurfaceGeometry::Cone(second)) => {
                intersect_coaxial_cones(first, second)
            }
            (SurfaceGeometry::Torus(first), SurfaceGeometry::Torus(second)) => {
                if tori_certifiably_disjoint(first, second)? {
                    return Ok(SurfaceSurfaceIntersection::None);
                }
                let other = curve_implicit::ImplicitCarrier::Torus(second);
                if torus_atlas::special_route_applies(first, other)? {
                    intersect_coaxial_tori(first, second)
                } else {
                    torus_atlas::intersect(first, other, SurfaceIntersectionOperand::First)
                }
            }
            (SurfaceGeometry::Sphere(sphere), SurfaceGeometry::Torus(torus)) => {
                let other = curve_implicit::ImplicitCarrier::Sphere(sphere);
                if torus_atlas::special_route_applies(torus, other)? {
                    intersect_coaxial_sphere_torus(sphere, torus)
                } else {
                    torus_atlas::intersect(torus, other, SurfaceIntersectionOperand::Second)
                }
            }
            (SurfaceGeometry::Torus(torus), SurfaceGeometry::Sphere(sphere)) => {
                let other = curve_implicit::ImplicitCarrier::Sphere(sphere);
                if torus_atlas::special_route_applies(torus, other)? {
                    intersect_coaxial_sphere_torus(sphere, torus).map(swapped_curve_intersection)
                } else {
                    torus_atlas::intersect(torus, other, SurfaceIntersectionOperand::First)
                }
            }
            (SurfaceGeometry::Cylinder(cylinder), SurfaceGeometry::Torus(torus)) => {
                let other = curve_implicit::ImplicitCarrier::Torus(torus);
                if cylinder_atlas::special_route_applies(cylinder, other)? {
                    intersect_coaxial_cylinder_torus(cylinder, torus)
                } else {
                    cylinder_atlas::intersect(cylinder, other, SurfaceIntersectionOperand::First)
                }
            }
            (SurfaceGeometry::Torus(torus), SurfaceGeometry::Cylinder(cylinder)) => {
                let other = curve_implicit::ImplicitCarrier::Torus(torus);
                if cylinder_atlas::special_route_applies(cylinder, other)? {
                    intersect_coaxial_cylinder_torus(cylinder, torus)
                        .map(swapped_curve_intersection)
                } else {
                    cylinder_atlas::intersect(cylinder, other, SurfaceIntersectionOperand::Second)
                }
            }
            (SurfaceGeometry::Cone(cone), SurfaceGeometry::Torus(torus)) => {
                let other = curve_implicit::ImplicitCarrier::Cone(cone);
                if torus_atlas::special_route_applies(torus, other)? {
                    intersect_coaxial_cone_torus(cone, torus)
                } else {
                    torus_atlas::intersect(torus, other, SurfaceIntersectionOperand::Second)
                }
            }
            (SurfaceGeometry::Torus(torus), SurfaceGeometry::Cone(cone)) => {
                let other = curve_implicit::ImplicitCarrier::Cone(cone);
                if torus_atlas::special_route_applies(torus, other)? {
                    intersect_coaxial_cone_torus(cone, torus).map(swapped_curve_intersection)
                } else {
                    torus_atlas::intersect(torus, other, SurfaceIntersectionOperand::First)
                }
            }
            (SurfaceGeometry::Cylinder(cylinder), SurfaceGeometry::Cone(cone)) => {
                intersect_coaxial_cylinder_cone(cylinder, cone)
            }
            (SurfaceGeometry::Cone(cone), SurfaceGeometry::Cylinder(cylinder)) => {
                intersect_coaxial_cylinder_cone(cylinder, cone).map(swapped_curve_intersection)
            }
            (SurfaceGeometry::Sphere(sphere), SurfaceGeometry::Cylinder(cylinder)) => {
                let other = curve_implicit::ImplicitCarrier::Sphere(sphere);
                if cylinder_atlas::special_route_applies(cylinder, other)? {
                    intersect_coaxial_sphere_cylinder(sphere, cylinder)
                } else {
                    cylinder_atlas::intersect(cylinder, other, SurfaceIntersectionOperand::Second)
                }
            }
            (SurfaceGeometry::Cylinder(cylinder), SurfaceGeometry::Sphere(sphere)) => {
                let other = curve_implicit::ImplicitCarrier::Sphere(sphere);
                if cylinder_atlas::special_route_applies(cylinder, other)? {
                    intersect_coaxial_sphere_cylinder(sphere, cylinder)
                        .map(swapped_curve_intersection)
                } else {
                    cylinder_atlas::intersect(cylinder, other, SurfaceIntersectionOperand::First)
                }
            }
            (SurfaceGeometry::Sphere(sphere), SurfaceGeometry::Cone(cone)) => {
                if cone_atlas::special_route_applies(cone, sphere)? {
                    intersect_coaxial_sphere_cone(sphere, cone)
                } else {
                    cone_atlas::intersect(cone, sphere, SurfaceIntersectionOperand::Second)
                }
            }
            (SurfaceGeometry::Cone(cone), SurfaceGeometry::Sphere(sphere)) => {
                if cone_atlas::special_route_applies(cone, sphere)? {
                    intersect_coaxial_sphere_cone(sphere, cone).map(swapped_curve_intersection)
                } else {
                    cone_atlas::intersect(cone, sphere, SurfaceIntersectionOperand::First)
                }
            }
            (SurfaceGeometry::Sphere(first), SurfaceGeometry::Sphere(second)) => {
                intersect_spheres(first, second)
            }
            (
                SurfaceGeometry::RationalBezier(_),
                SurfaceGeometry::Sphere(_)
                | SurfaceGeometry::Cylinder(_)
                | SurfaceGeometry::Cone(_)
                | SurfaceGeometry::Torus(_),
            ) => implicit_tensor::intersect(
                curve_implicit::ImplicitCarrier::from_surface(&other.data.geometry)
                    .expect("implicit analytic carrier"),
                self,
                SurfaceIntersectionOperand::First,
            ),
            (
                SurfaceGeometry::Sphere(_)
                | SurfaceGeometry::Cylinder(_)
                | SurfaceGeometry::Cone(_)
                | SurfaceGeometry::Torus(_),
                SurfaceGeometry::RationalBezier(_),
            ) => implicit_tensor::intersect(
                curve_implicit::ImplicitCarrier::from_surface(&self.data.geometry)
                    .expect("implicit analytic carrier"),
                other,
                SurfaceIntersectionOperand::Second,
            ),
            _ => Err(GeometryError::UnsupportedIntersection),
        })
    }

    /// Transport geometry under the caller’s affine map and reflection convention.
    /// Analytic radii and unit axes require a certified similarity. A reflected
    /// chart reverses the first coordinate, by reversing profile traversal or
    /// control columns where appropriate. The caller transports the edge uses.
    pub(crate) fn transformed(
        &self,
        metric: &TransformMetric<'_>,
        reflect_parameters: bool,
    ) -> GeometryResult<Self> {
        let transform = metric.matrix();
        match &self.data.geometry {
            SurfaceGeometry::Plane(plane) => {
                let mut u = transform.transform_direction3(&plane.u);
                if reflect_parameters {
                    u = -u;
                }
                Self::plane(
                    transform_point(transform, &plane.origin)?,
                    u,
                    transform.transform_direction3(&plane.v),
                )
            }
            SurfaceGeometry::Cylinder(surface) => {
                let x = metric.unit_direction(&surface.frame.x)?;
                let mut y = metric.unit_direction(&surface.frame.y)?;
                if reflect_parameters {
                    y = -y;
                }
                Self::cylinder(
                    transform_point(transform, &surface.origin)?,
                    x,
                    y,
                    metric.unit_direction(&surface.frame.z)?,
                    metric.length(&surface.radius)?,
                )
            }
            SurfaceGeometry::Torus(surface) => {
                let x = metric.unit_direction(&surface.frame.x)?;
                let mut y = metric.unit_direction(&surface.frame.y)?;
                if reflect_parameters {
                    y = -y;
                }
                Self::torus(
                    transform_point(transform, &surface.center)?,
                    x,
                    y,
                    metric.unit_direction(&surface.frame.z)?,
                    metric.length(&surface.major_radius)?,
                    metric.length(&surface.minor_radius)?,
                )
            }
            SurfaceGeometry::Cone(surface) => {
                let x = metric.unit_direction(&surface.frame.x)?;
                let mut y = metric.unit_direction(&surface.frame.y)?;
                if reflect_parameters {
                    y = -y;
                }
                Self::cone(
                    transform_point(transform, &surface.apex)?,
                    x,
                    y,
                    metric.unit_direction(&surface.frame.z)?,
                    surface.semi_angle.clone(),
                )
            }
            SurfaceGeometry::Sphere(surface) => {
                let x = metric.unit_direction(&surface.frame.x)?;
                let mut y = metric.unit_direction(&surface.frame.y)?;
                if reflect_parameters {
                    y = -y;
                }
                Self::sphere(
                    transform_point(transform, &surface.center)?,
                    x,
                    y,
                    metric.unit_direction(&surface.frame.z)?,
                    metric.length(&surface.radius)?,
                )
            }
            SurfaceGeometry::Revolution(surface) => Self::revolution(
                surface.profile.transformed_with_metric(metric)?,
                transform_point(transform, &surface.axis_origin)?,
                metric.unit_direction(&surface.axis)?,
            ),
            SurfaceGeometry::Extrusion(surface) => {
                let profile = surface.profile.transformed_with_metric(metric)?;
                // Topology reflects u and reverses wire orientation. Here u is
                // the profile parameter, so reverse its exact parameterization;
                // v remains the coefficient of the transformed direction.
                let profile = if reflect_parameters {
                    profile.reversed()?
                } else {
                    profile
                };
                Self::extrusion(profile, transform.transform_direction3(&surface.direction))
            }
            SurfaceGeometry::RationalBezier(surface) => {
                let mut control_points =
                    transform_surface_control_points(transform, &surface.control_points)?;
                let mut weights = surface.weights.clone();
                if reflect_parameters {
                    reverse_surface_u(&mut control_points);
                    reverse_surface_u(&mut weights);
                }
                Self::rational_bezier(control_points, weights)
            }
            SurfaceGeometry::Nurbs(surface) => {
                let mut control_points =
                    transform_surface_control_points(transform, &surface.control_points)?;
                let mut weights = surface.weights.clone();
                let mut u_knots = surface.u_knots.clone();
                if reflect_parameters {
                    reverse_surface_u(&mut control_points);
                    reverse_surface_u(&mut weights);
                    reverse_knot_axis(&mut u_knots);
                }
                Self::nurbs(
                    surface.u_degree,
                    surface.v_degree,
                    control_points,
                    weights,
                    u_knots,
                    surface.v_knots.clone(),
                )
            }
        }
    }
}

/// Substitute the two scaled ellipse axes and center into the plane equation.
/// The normal need not have unit length.
fn intersect_ellipse_arc_plane(
    curve: &Curve3,
    arc: &EllipseArc3,
    plane: &PlaneSurface,
) -> GeometryResult<CurveSurfaceIntersection> {
    let normal = plane.u.cross(&plane.v);
    let center_value = normal.dot(&(&arc.center - &plane.origin));
    let cosine_coefficient = normal.dot(&(arc.x.clone() * &arc.x_radius));
    let sine_coefficient = normal.dot(&(arc.y.clone() * &arc.y_radius));
    intersect_ellipse_arc_scalar_equation(
        curve,
        arc,
        cosine_coefficient,
        sine_coefficient,
        center_value,
    )
}

/// Intersect a spatial circle with the sphere's squared-distance equation.
fn intersect_circle_arc_sphere(
    curve: &Curve3,
    arc: &EllipseArc3,
    sphere: &SphereSurface,
) -> GeometryResult<CurveSurfaceIntersection> {
    intersect_circle_arc_center_radius(curve, arc, &sphere.center, &sphere.radius)
}

/// Expand squared distance from the target center. The unit orthogonal
/// circle axes make the quadratic trigonometric terms sum to the radius squared.
fn intersect_circle_arc_center_radius(
    curve: &Curve3,
    arc: &EllipseArc3,
    center: &Point3,
    radius: &Real,
) -> GeometryResult<CurveSurfaceIntersection> {
    let offset = &arc.center - center;
    let twice_radius = Real::from(2) * &arc.x_radius;
    let cosine_coefficient = &twice_radius * arc.x.dot(&offset);
    let sine_coefficient = &twice_radius * arc.y.dot(&offset);
    let center_value = offset.norm_squared() + &arc.x_radius * &arc.x_radius - radius * radius;
    intersect_ellipse_arc_scalar_equation(
        curve,
        arc,
        cosine_coefficient,
        sine_coefficient,
        center_value,
    )
}

/// Reduce a circle normal to the cylinder axis to a constant radial distance.
/// Other circle planes have no reduction here.
fn intersect_transverse_circle_arc_cylinder(
    curve: &Curve3,
    arc: &EllipseArc3,
    cylinder: &CylinderSurface,
) -> GeometryResult<CurveSurfaceIntersection> {
    let circle_axis = arc.x.cross(&arc.y);
    if decided_order(compare_reals(
        &circle_axis.cross(&cylinder.frame.z).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }
    intersect_transverse_circle_arc_radius(
        curve,
        arc,
        &cylinder.origin,
        &cylinder.frame.z,
        &cylinder.radius,
    )
}

/// Require a constant-height arc and exclude the lower nappe before solving
/// for the radius of the cone section. At the apex that radius is zero.
fn intersect_transverse_circle_arc_cone(
    curve: &Curve3,
    arc: &EllipseArc3,
    cone: &ConeSurface,
) -> GeometryResult<CurveSurfaceIntersection> {
    let circle_axis = arc.x.cross(&arc.y);
    if decided_order(compare_reals(
        &circle_axis.cross(&cone.frame.z).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let center_offset = &arc.center - &cone.apex;
    let height = center_offset.dot(&cone.frame.z);
    if decided_order(compare_reals(
        &height,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Less
    {
        return Ok(CurveSurfaceIntersection::None);
    }
    let (_, cone_radius) = cone_section_parameters(cone, &height)?;
    intersect_transverse_circle_arc_radius(curve, arc, &cone.apex, &cone.frame.z, &cone_radius)
}

/// Intersect a constant-height circle with the radial sections of a ring torus.
/// Merge equal parameters while preserving the multiplicity class of the
/// torus equation and the two distinct visits at a closed chart seam.
/// A tilted circle must instead qualify for the meridian reduction.
fn intersect_transverse_circle_arc_torus(
    curve: &Curve3,
    arc: &EllipseArc3,
    torus: &TorusSurface,
) -> GeometryResult<CurveSurfaceIntersection> {
    let circle_axis = arc.x.cross(&arc.y);
    if decided_order(compare_reals(
        &circle_axis.cross(&torus.frame.z).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return intersect_axial_circle_arc_torus(curve, arc, torus, &circle_axis);
    }
    let center_offset = &arc.center - &torus.center;
    let height = center_offset.dot(&torus.frame.z);
    let height_squared = &height * &height;
    let minor_squared = &torus.minor_radius * &torus.minor_radius;
    if decided_order(compare_reals(
        &height_squared,
        &minor_squared,
        crate::STRICT_PREDICATES,
    ))? == Ordering::Greater
    {
        return Ok(CurveSurfaceIntersection::None);
    }
    let radial_delta = (minor_squared - height_squared)
        .sqrt()
        .map_err(GeometryError::Numeric)?;
    let mut radii = vec![&torus.major_radius + &radial_delta];
    let repeated_section = decided_order(compare_reals(
        &radial_delta,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal;
    if !repeated_section {
        radii.push(&torus.major_radius - radial_delta);
    }
    let mut combined = Vec::<CurveSurfacePoint>::new();
    for radius in radii {
        match intersect_transverse_circle_arc_radius(
            curve,
            arc,
            &torus.center,
            &torus.frame.z,
            &radius,
        )? {
            CurveSurfaceIntersection::None => {}
            CurveSurfaceIntersection::Points(points) => {
                for mut point in points {
                    // At h² = r² the torus equation is (ρ² − R²)².
                    // Solving the single radial factor loses the outer square.
                    if repeated_section {
                        point.kind = CurveSurfaceContactKind::Repeated;
                    }
                    let mut duplicate = false;
                    for existing in &combined {
                        if existing.parameter.compare(&point.parameter)? == Ordering::Equal {
                            duplicate = true;
                            break;
                        }
                    }
                    if !duplicate {
                        combined.push(point);
                    }
                }
            }
            CurveSurfaceIntersection::Contained => {
                return Ok(CurveSurfaceIntersection::Contained);
            }
            CurveSurfaceIntersection::Overlap(_) | CurveSurfaceIntersection::Components(_) => {
                unreachable!("exact circle relation has no proper overlap")
            }
        }
    }
    for index in 1..combined.len() {
        let mut position = index;
        while position > 0
            && combined[position]
                .parameter
                .compare(&combined[position - 1].parameter)?
                == Ordering::Less
        {
            combined.swap(position, position - 1);
            position -= 1;
        }
    }
    if combined.is_empty() {
        Ok(CurveSurfaceIntersection::None)
    } else {
        Ok(CurveSurfaceIntersection::Points(combined))
    }
}

/// In a plane through the axis the torus cuts two disjoint minor circles.
/// Locate their centers along the radial direction of the arc center.
/// An on-axis center or a plane missing the axis declines this route.
fn intersect_axial_circle_arc_torus(
    curve: &Curve3,
    arc: &EllipseArc3,
    torus: &TorusSurface,
    circle_axis: &Vector3,
) -> GeometryResult<CurveSurfaceIntersection> {
    let center_offset = &arc.center - &torus.center;
    if decided_order(compare_reals(
        &circle_axis.dot(&torus.frame.z),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
        || decided_order(compare_reals(
            &circle_axis.dot(&center_offset),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let height = center_offset.dot(&torus.frame.z);
    let radial = &center_offset - &(torus.frame.z.clone() * height);
    let radial_squared = radial.norm_squared();
    if decided_order(compare_reals(
        &radial_squared,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let major_squared = &torus.major_radius * &torus.major_radius;
    let (first_center, second_center) = if radial_squared == major_squared
        || decided_order(compare_reals(
            &radial_squared,
            &major_squared,
            crate::STRICT_PREDICATES,
        ))? == Ordering::Equal
    {
        (
            torus.center.clone() + radial.clone(),
            torus.center.clone() - radial,
        )
    } else {
        let radial = radial.normalize().map_err(GeometryError::Numeric)?;
        (
            torus.center.clone() + radial.clone() * &torus.major_radius,
            torus.center.clone() - radial * &torus.major_radius,
        )
    };
    let mut combined = Vec::<CurveSurfacePoint>::new();
    for center in [&first_center, &second_center] {
        match intersect_circle_arc_center_radius(curve, arc, center, &torus.minor_radius)? {
            CurveSurfaceIntersection::None => {}
            CurveSurfaceIntersection::Points(points) => {
                for point in points {
                    let mut duplicate = false;
                    for existing in &combined {
                        if existing.parameter.compare(&point.parameter)? == Ordering::Equal {
                            duplicate = true;
                            break;
                        }
                    }
                    if !duplicate {
                        combined.push(point);
                    }
                }
            }
            CurveSurfaceIntersection::Contained => {
                return Ok(CurveSurfaceIntersection::Contained);
            }
            CurveSurfaceIntersection::Overlap(_) | CurveSurfaceIntersection::Components(_) => {
                unreachable!("exact circle relation has no proper overlap")
            }
        }
    }
    for index in 1..combined.len() {
        let mut position = index;
        while position > 0
            && combined[position]
                .parameter
                .compare(&combined[position - 1].parameter)?
                == Ordering::Less
        {
            combined.swap(position, position - 1);
            position -= 1;
        }
    }
    if combined.is_empty() {
        Ok(CurveSurfaceIntersection::None)
    } else {
        Ok(CurveSurfaceIntersection::Points(combined))
    }
}

/// Subtract the axial component of the center offset. For a transverse
/// circle, both arc axes are already radial, so squared radial distance
/// minus the target radius squared is linear in cosine and sine.
fn intersect_transverse_circle_arc_radius(
    curve: &Curve3,
    arc: &EllipseArc3,
    axis_origin: &Point3,
    axis: &Vector3,
    target_radius: &Real,
) -> GeometryResult<CurveSurfaceIntersection> {
    let center_offset = &arc.center - axis_origin;
    let radial_offset = &center_offset - &(axis.clone() * center_offset.dot(axis));
    let twice_radius = Real::from(2) * &arc.x_radius;
    let cosine_coefficient = &twice_radius * arc.x.dot(&radial_offset);
    let sine_coefficient = &twice_radius * arc.y.dot(&radial_offset);
    let center_value = radial_offset.norm_squared() + &arc.x_radius * &arc.x_radius
        - target_radius * target_radius;
    intersect_ellipse_arc_scalar_equation(
        curve,
        arc,
        cosine_coefficient,
        sine_coefficient,
        center_value,
    )
}

/// Solve `a cos θ + b sin θ + c = 0` on the finite arc chart.
/// A constant equation gives containment or no contact. Otherwise compare
/// `c²` with `a² + b²` to distinguish no root, a repeated root or two
/// simple roots per period. Return every admitted lift in parameter order.
/// Failure to reserve phases or grow the list of distinct parameters
/// aborts the entire section with numeric exhaustion.
fn intersect_ellipse_arc_scalar_equation(
    curve: &Curve3,
    arc: &EllipseArc3,
    cosine_coefficient: Real,
    sine_coefficient: Real,
    center_value: Real,
) -> GeometryResult<CurveSurfaceIntersection> {
    let amplitude_squared =
        &cosine_coefficient * &cosine_coefficient + &sine_coefficient * &sine_coefficient;
    if decided_order(compare_reals(
        &amplitude_squared,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal
    {
        return if decided_order(compare_reals(
            &center_value,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? == Ordering::Equal
        {
            Ok(CurveSurfaceIntersection::Contained)
        } else {
            Ok(CurveSurfaceIntersection::None)
        };
    }
    let center_squared = &center_value * &center_value;
    let relation = decided_order(compare_reals(
        &center_squared,
        &amplitude_squared,
        crate::STRICT_PREDICATES,
    ))?;
    if relation == Ordering::Greater {
        return Ok(CurveSurfaceIntersection::None);
    }
    let amplitude = amplitude_squared.sqrt().map_err(GeometryError::Numeric)?;
    let phase = AngleChart::Periodic.atan2(sine_coefficient, cosine_coefficient)?;
    let ratio = ((-center_value) / amplitude).map_err(GeometryError::Numeric)?;
    let offset = ratio.acos().map_err(GeometryError::Numeric)?;
    let angles = if relation == Ordering::Equal {
        crate::reservation::geometry_vec([phase + offset])?
    } else {
        crate::reservation::geometry_vec([&phase + &offset, phase - offset])?
    };
    let kind = if relation == Ordering::Equal {
        CurveSurfaceContactKind::Repeated
    } else {
        CurveSurfaceContactKind::Simple
    };
    let mut points = Vec::<CurveSurfacePoint>::new();
    for angle in angles {
        let point = arc.center.clone()
            + arc.x.clone() * (&arc.x_radius * angle.clone().cos())
            + arc.y.clone() * (&arc.y_radius * angle.clone().sin());
        let parameters = ellipse_arc_parameters_at_angle(curve, arc, angle)?;
        for parameter in parameters.values() {
            let mut duplicate = false;
            for existing in &points {
                if existing.parameter.compare(&parameter.clone().into())? == Ordering::Equal {
                    duplicate = true;
                    break;
                }
            }
            if duplicate {
                continue;
            }
            crate::reservation::push_geometry(
                &mut points,
                CurveSurfacePoint {
                    parameter: parameter.into(),
                    point: point.clone().into(),
                    kind,
                },
            )?;
        }
    }
    for index in 1..points.len() {
        let mut position = index;
        while position > 0
            && points[position]
                .parameter
                .compare(&points[position - 1].parameter)?
                == Ordering::Less
        {
            points.swap(position, position - 1);
            position -= 1;
        }
    }
    if points.is_empty() {
        Ok(CurveSurfaceIntersection::None)
    } else {
        Ok(CurveSurfaceIntersection::Points(points))
    }
}

/// Map a phase through the signed unit-speed chart and retain every lift.
/// If direct lifting cannot settle a boundary, exact equality of both
/// trigonometric coordinates can recover the endpoint and its seam mate.
/// The scalar ceiling can exhaust its integer decision schedule. This
/// fallback runs before collecting output, so it never retries a refused
/// visit buffer. Cancellation and invalid arithmetic propagate.
fn ellipse_arc_parameters_at_angle(
    curve: &Curve3,
    arc: &EllipseArc3,
    angle: Real,
) -> GeometryResult<AngularLifts> {
    let delta = if arc.direction < 0 {
        &arc.angle_at_start - &angle
    } else {
        &angle - &arc.angle_at_start
    };
    let result = angular_parameter_lifts(
        &(curve.domain().represented_start()? + delta),
        &curve.domain().represented_domain()?,
    );
    if !matches!(
        result,
        Err(GeometryError::PredicateUnresolved { .. }
            | GeometryError::Numeric(hyperreal::Problem::Exhausted))
    ) {
        return result;
    }
    // A scalar equation can produce an acos phase for a contact already at an
    // atan-authored endpoint. Equality of both unit-circle coordinates proves
    // congruence modulo tau without an unproved inverse-trig identity. In an
    // at-most-one-turn chart this retains precisely the endpoint lift(s).
    // Only a positive exact certificate replaces the original typed failure.
    let sine = angle.clone().sin();
    let cosine = angle.cos();
    for endpoint in [
        curve.domain().represented_start()?,
        curve.domain().represented_end()?,
    ] {
        let offset = endpoint - curve.domain().represented_start()?;
        let phase = if arc.direction < 0 {
            &arc.angle_at_start - offset
        } else {
            &arc.angle_at_start + offset
        };
        if compare_reals(&sine, &phase.clone().sin(), crate::STRICT_PREDICATES).value()
            == Some(Ordering::Equal)
            && compare_reals(&cosine, &phase.cos(), crate::STRICT_PREDICATES).value()
                == Some(Ordering::Equal)
        {
            return angular_parameter_lifts(endpoint, &curve.domain().represented_domain()?);
        }
    }
    result
}

/// Decide whether the two chart limits are exactly one period apart.
/// Propagate an undecided width rather than losing a possible second visit.
fn spans_one_period(start: &Real, end: &Real, period: &Real) -> GeometryResult<bool> {
    Ok(decided_order(compare_reals(
        &(end - start),
        period,
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal)
}

/// Visits to one phase in a closed angular interval of width at most
/// one turn. Keep the two possible limits inline until the caller
/// knows whether it needs a list of public parameters.
pub(crate) enum AngularLifts {
    /// No representative belongs to the interval.
    Empty,
    /// The only representative, possibly a single endpoint.
    Single(
        /// Parameter in the target chart.
        Real,
    ),
    /// Both endpoints of a complete turn, in ascending parameter order.
    Seam(
        /// Lower and upper limits with distinct parameter identities.
        [Real; 2],
    ),
}

impl AngularLifts {
    /// Consume the zero, one or two parameters in chart order.
    pub(crate) fn values(self) -> impl Iterator<Item = Real> {
        match self {
            Self::Empty => [None, None],
            Self::Single(value) => [Some(value), None],
            Self::Seam(pair) => pair.map(Some),
        }
        .into_iter()
        .flatten()
    }
}

/// All equivalent unit-speed angular parameters in a validated at-most-one-turn
/// domain. The integer quotient selects the first possible lift directly, so
/// enumeration does not grow with the chart's turn number. Scalar quotient and
/// coefficient costs retain their existing resource contract.
/// The two ends of a complete period retain distinct parameter identities.
pub(crate) fn angular_parameter_lifts(
    parameter: &Real,
    domain: &ParameterDomain,
) -> GeometryResult<AngularLifts> {
    let tau = Real::tau();
    // Reuse these certified orders for both membership and endpoint identity.
    let endpoint_orderings = |value: &Real| {
        crate::context::strict(|| {
            let from_start = decided_order(compare_reals(
                value,
                domain.start(),
                crate::STRICT_PREDICATES,
            ))?;
            let to_end =
                decided_order(compare_reals(value, domain.end(), crate::STRICT_PREDICATES))?;
            Ok::<_, GeometryError>((from_start, to_end))
        })
    };
    let (from_start, to_end) = endpoint_orderings(parameter)?;
    let (first, from_start, to_end) = if from_start != Ordering::Less && to_end != Ordering::Greater
    {
        (parameter.clone(), from_start, to_end)
    } else {
        let turns = ((domain.start() - parameter) / &tau)
            .map_err(GeometryError::Numeric)?
            .ceil_certified()
            .map_err(GeometryError::Numeric)?;
        let first = parameter + Real::new(hyperreal::Rational::from_bigint(turns)) * &tau;
        let (from_start, to_end) = endpoint_orderings(&first)?;
        (first, from_start, to_end)
    };
    if from_start == Ordering::Less || to_end == Ordering::Greater {
        return Ok(AngularLifts::Empty);
    }
    let at_start = from_start == Ordering::Equal;
    let at_end = to_end == Ordering::Equal;
    if (at_start || at_end) && spans_one_period(domain.start(), domain.end(), &tau)? {
        return Ok(AngularLifts::Seam([
            domain.start().clone(),
            domain.end().clone(),
        ]));
    }
    Ok(AngularLifts::Single(if at_start {
        domain.start().clone()
    } else if at_end {
        domain.end().clone()
    } else {
        first
    }))
}

/// Describe a radian chart with canonical start zero. Evaluation accepts every real lift.
fn angle_domain() -> SurfaceParameterDomain {
    SurfaceParameterDomain::Periodic {
        start: Real::zero(),
        period: Real::from(2) * Real::pi(),
    }
}

/// Pair the periodic azimuth with unrestricted signed height for a cylinder.
fn angle_unbounded_domain() -> SurfaceDomain {
    SurfaceDomain {
        u: angle_domain(),
        v: SurfaceParameterDomain::Unbounded,
    }
}

/// Require represented u and v in chart order. A proved exclusion and an
/// undecided endpoint comparison have distinct geometry errors.
fn validate_surface_parameter(domain: &SurfaceDomain, parameter: &Point2) -> GeometryResult<()> {
    if surface_axis_contains(&domain.u, &parameter.x)?
        && surface_axis_contains(&domain.v, &parameter.y)?
    {
        Ok(())
    } else {
        Err(GeometryError::SurfaceParameterOutsideDomain)
    }
}

/// Test closed interval or lower-bound membership with exact endpoint comparisons.
/// Periodic and unbounded axes accept every real parameter. Undecided comparisons propagate.
fn surface_axis_contains(
    domain: &SurfaceParameterDomain,
    parameter: &Real,
) -> GeometryResult<bool> {
    match domain {
        SurfaceParameterDomain::Unbounded | SurfaceParameterDomain::Periodic { .. } => Ok(true),
        SurfaceParameterDomain::Closed(domain) => domain.contains_real(parameter),
        SurfaceParameterDomain::LowerBounded { start } => Ok(matches!(
            decided_order(compare_reals(parameter, start, crate::STRICT_PREDICATES))?,
            Ordering::Equal | Ordering::Greater
        )),
    }
}

/// Return the supplied domain error only for a proved nonpositive value.
fn require_positive(value: &Real, error: GeometryError) -> GeometryResult<()> {
    if decided_order(compare_reals(
        value,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Greater
    {
        Ok(())
    } else {
        Err(error)
    }
}

/// Check three squared lengths, pairwise dot products and handedness in order.
/// Reject reflected bases and leave undecided comparisons explicit.
fn validate_orthonormal_frame(
    x: Vector3,
    y: Vector3,
    z: Vector3,
) -> GeometryResult<OrthonormalFrame3> {
    let zero = Real::zero();
    let one = Real::one();
    let scalar_checks = [
        (x.norm_squared(), &one),
        (y.norm_squared(), &one),
        (z.norm_squared(), &one),
        (x.dot(&y), &zero),
        (y.dot(&z), &zero),
        (z.dot(&x), &zero),
    ];
    for (actual, expected) in scalar_checks {
        if decided_order(compare_reals(&actual, expected, crate::STRICT_PREDICATES))?
            != Ordering::Equal
        {
            return Err(GeometryError::InvalidSurfaceFrame);
        }
    }
    let handedness = x.cross(&y).dot(&z);
    if decided_order(compare_reals(&handedness, &one, crate::STRICT_PREDICATES))? != Ordering::Equal
    {
        return Err(GeometryError::InvalidSurfaceFrame);
    }
    Ok(OrthonormalFrame3 { x, y, z })
}

/// Require an affine last row and classify the linear determinant under strict
/// predicates. A zero determinant is singular. A negative sign requires orientation transport.
pub(crate) fn affine_transform_orientation(transform: &Matrix4) -> GeometryResult<Ordering> {
    for (entry, expected) in
        transform.0[3]
            .iter()
            .zip([Real::zero(), Real::zero(), Real::zero(), Real::one()])
    {
        if decided_order(compare_reals(entry, &expected, crate::STRICT_PREDICATES))?
            != Ordering::Equal
        {
            return Err(GeometryError::NonAffineTransform);
        }
    }
    let m = &transform.0;
    let determinant = &m[0][0] * (&m[1][1] * &m[2][2] - &m[1][2] * &m[2][1])
        - &m[0][1] * (&m[1][0] * &m[2][2] - &m[1][2] * &m[2][0])
        + &m[0][2] * (&m[1][0] * &m[2][1] - &m[1][1] * &m[2][0]);
    match decided_order(compare_reals(
        &determinant,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? {
        Ordering::Greater => Ok(Ordering::Greater),
        Ordering::Equal => Err(GeometryError::SingularTransform),
        Ordering::Less => Ok(Ordering::Less),
    }
}

/// Map one spatial position including translation and retain scalar division errors.
fn transform_point(transform: &Matrix4, point: &Point3) -> GeometryResult<Point3> {
    transform
        .transform_point3(point)
        .map_err(GeometryError::Numeric)
}

/// Transform a control row in order and propagate a failed homogeneous projection.
fn transform_points(transform: &Matrix4, points: &[Point3]) -> GeometryResult<Vec<Point3>> {
    transform
        .transform_point3_batch(points)
        .map_err(GeometryError::Numeric)
}

/// Apply the spatial transform to every affine row, leaving weights and row order to the caller.
fn transform_surface_control_points(
    transform: &Matrix4,
    control_points: &[Vec<Point3>],
) -> GeometryResult<Vec<Vec<Point3>>> {
    control_points
        .iter()
        .map(|row| transform_points(transform, row))
        .collect()
}

/// Reverse columns within every row. Apply to controls and weights together.
fn reverse_surface_u<T>(rows: &mut [Vec<T>]) {
    for row in rows {
        row.reverse();
    }
}

/// Reverse a nonempty knot sequence and reflect it about the domain midpoint,
/// preserving multiplicities and nondecreasing order.
fn reverse_knot_axis(knots: &mut [Real]) {
    let sum = &knots[0] + &knots[knots.len() - 1];
    knots.reverse();
    for knot in knots {
        *knot = &sum - &*knot;
    }
}

/// Restore the query operand order in charted curves, rays, containment and
/// mixed components. Bare spatial results are independent of argument order.
fn swapped_curve_intersection(
    intersection: SurfaceSurfaceIntersection,
) -> SurfaceSurfaceIntersection {
    match intersection {
        SurfaceSurfaceIntersection::Curve(curve) => {
            SurfaceSurfaceIntersection::Curve(Box::new((*curve).swapped()))
        }
        SurfaceSurfaceIntersection::Curves(curves) => SurfaceSurfaceIntersection::Curves(
            curves
                .into_iter()
                .map(SurfaceIntersectionCurve::swapped)
                .collect(),
        ),
        SurfaceSurfaceIntersection::Ray(ray) => {
            SurfaceSurfaceIntersection::Ray(Box::new((*ray).swapped()))
        }
        SurfaceSurfaceIntersection::Rays(rays) => SurfaceSurfaceIntersection::Rays(
            rays.into_iter()
                .map(SurfaceIntersectionRay::swapped)
                .collect(),
        ),
        SurfaceSurfaceIntersection::Components(components) => {
            SurfaceSurfaceIntersection::Components(Box::new((*components).swapped()))
        }
        SurfaceSurfaceIntersection::ContainedSurface(operand) => {
            SurfaceSurfaceIntersection::ContainedSurface(operand.swapped())
        }
        other => other,
    }
}

/// Check incidence of each affine control with a plane of known nonzero
/// normal. A nonzero residual excludes the net. Undecided signs propagate.
pub(crate) fn controls_in_plane<'a>(
    controls: impl IntoIterator<Item = &'a Point3>,
    origin: &Point3,
    normal: &Vector3,
) -> GeometryResult<bool> {
    for point in controls {
        if decided_order(compare_reals(
            &normal.dot(&(point - origin)),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Equal
        {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Solve the two-vector Gram system for orthogonal projection, then attempt
/// exact scalar compaction. A singular or unproved divisor propagates.
/// The normal component is discarded, so callers must prove incidence separately.
pub(crate) fn project_point_to_plane_frame(
    origin: &Point3,
    u: &Vector3,
    v: &Vector3,
    point: &Point3,
) -> GeometryResult<Point2> {
    let displacement = point - origin;
    let uu = u.dot(u);
    let uv = u.dot(v);
    let vv = v.dot(v);
    let du = displacement.dot(u);
    let dv = displacement.dot(v);
    let determinant = &uu * &vv - &uv * &uv;
    let x = ((&du * &vv - &dv * &uv) / &determinant).map_err(GeometryError::Numeric)?;
    let y = ((&dv * &uu - &du * &uv) / determinant).map_err(GeometryError::Numeric)?;
    // Replayed endpoints feed native circle-radius and area proofs. Keep each
    // coordinate compact before those consumers multiply repeated projection
    // expressions, using only the scalar-owned bounded exact normal form.
    Ok(Point2::new(
        x.compact_pi_laurent().unwrap_or(x),
        y.compact_pi_laurent().unwrap_or(y),
    ))
}

/// Project lines and rational control nets into a plane frame. A circle needs
/// orthogonal projected radii of equal length. Other images return `None`.
/// Projection alone cannot prove that the spatial curve lies on the plane.
pub(crate) fn project_curve_to_plane_frame(
    curve: &Curve3,
    origin: &Point3,
    u: &Vector3,
    v: &Vector3,
) -> GeometryResult<Option<Curve2>> {
    let project = |point: &Point3| {
        project_point_to_plane_frame(origin, u, v, point)
            .map(|point| CurvePoint2::new(point.x, point.y))
    };
    match curve.exact_data() {
        Curve3ExactData::Line(line) => Ok(Some(Curve2::from(LineSeg2::try_new(
            project(&line.start)?,
            project(&line.end)?,
        )?))),
        Curve3ExactData::RationalBezier {
            control_points,
            weights,
        } => Ok(Some(Curve2::from(RationalBezier2::try_new(
            control_points
                .iter()
                .map(project)
                .collect::<GeometryResult<Vec<_>>>()?,
            weights,
        )?))),
        Curve3ExactData::Nurbs {
            degree,
            control_points,
            weights,
            knots,
        } => Ok(Some(Curve2::try_nurbs(
            degree,
            control_points
                .iter()
                .map(project)
                .collect::<GeometryResult<Vec<_>>>()?,
            weights,
            knots,
        )?)),
        Curve3ExactData::EllipseArc(data) if data.circle => {
            let center = project(&data.center)?;
            let projected_x =
                project(&(data.center.clone() + data.x.clone() * data.x_radius.clone()))?;
            let projected_y =
                project(&(data.center.clone() + data.y.clone() * data.y_radius.clone()))?;
            let x = (projected_x.x() - center.x(), projected_x.y() - center.y());
            let y = (projected_y.x() - center.x(), projected_y.y() - center.y());
            let xy = &x.0 * &y.0 + &x.1 * &y.1;
            let x_squared = &x.0 * &x.0 + &x.1 * &x.1;
            let y_squared = &y.0 * &y.0 + &y.1 * &y.1;
            if decided_order(compare_reals(&xy, &Real::zero(), crate::STRICT_PREDICATES))?
                != Ordering::Equal
                || decided_order(compare_reals(
                    &x_squared,
                    &y_squared,
                    crate::STRICT_PREDICATES,
                ))? != Ordering::Equal
            {
                return Ok(None);
            }
            let start = project(&curve.start()?)?;
            let end = project(&curve.end()?)?;
            let tangent_point = data.center.clone()
                + curve
                    .derivative_at(&curve.domain().represented_start()?.clone().into(), 1)?
                    .require_coordinates()?;
            let projected_tangent_point = project(&tangent_point)?;
            let projected_tangent = (
                projected_tangent_point.x() - center.x(),
                projected_tangent_point.y() - center.y(),
            );
            let radial = (start.x() - center.x(), start.y() - center.y());
            let orientation = &radial.0 * &projected_tangent.1 - &radial.1 * &projected_tangent.0;
            let clockwise = decided_order(compare_reals(
                &orientation,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Less;
            Ok(Some(Curve2::from(CircularArc2::try_from_center(
                start, end, center, clockwise,
            )?)))
        }
        Curve3ExactData::AffineImage(_)
        | Curve3ExactData::Rotation(_)
        | Curve3ExactData::Translation(_)
        | Curve3ExactData::EllipseArc(_)
        | Curve3ExactData::TensorImage(_)
        | Curve3ExactData::PlanarImage(_) => Ok(None),
    }
}

/// Lift native line endpoints or affine rational controls through the chart,
/// retaining weights and knots. Missing affine controls fail explicitly.
/// Unsupported curve families and selections without a native view yield `None`.
pub(crate) fn lift_curve_from_plane_frame(
    curve: &Curve2,
    origin: &Point3,
    u: &Vector3,
    v: &Vector3,
) -> GeometryResult<Option<Curve3>> {
    let lift = |point: &CurvePoint2| origin.clone() + u.clone() * point.x() + v.clone() * point.y();
    match curve.geometry() {
        None => Ok(None),
        Some(CurveGeometry2::Line(line)) => {
            Ok(Some(Curve3::line(lift(line.start()), lift(line.end()))?))
        }
        Some(CurveGeometry2::RationalBezier(curve)) => Ok(Some(Curve3::rational_bezier(
            curve
                .affine_control_points()
                .ok_or(GeometryError::UnsupportedIntersection)?
                .iter()
                .map(lift)
                .collect(),
            curve.weights().to_vec(),
        )?)),
        Some(CurveGeometry2::Nurbs(curve)) => Ok(Some(Curve3::nurbs(
            curve.degree(),
            curve
                .affine_control_points()
                .ok_or(GeometryError::UnsupportedIntersection)?
                .iter()
                .map(lift)
                .collect(),
            curve.weights().to_vec(),
            curve.knots().to_vec(),
        )?)),
        Some(CurveGeometry2::CircularArc(_))
        | Some(CurveGeometry2::QuadraticBezier(_))
        | Some(CurveGeometry2::CubicBezier(_))
        | Some(CurveGeometry2::RationalQuadraticBezier(_))
        | Some(CurveGeometry2::PolynomialBSpline(_)) => Ok(None),
    }
}

/// Lift an affine UV image in edge order for whole-edge comparison.
/// A negative scale reverses traversal. NURBS knots map by `scale * t + offset`.
/// Lines and rational Béziers use a unit chart after subdivision, so only the
/// sign applies to them. Callers must check the corresponding edge interval.
/// Reject zero scale or unavailable affine controls. Families without a supported
/// native view return `None` and undecided comparisons propagate.
pub(crate) fn lift_curve_from_plane_frame_with_affine_parameter(
    curve: &Curve2,
    origin: &Point3,
    u: &Vector3,
    v: &Vector3,
    scale: &Real,
    offset: &Real,
) -> GeometryResult<Option<Curve3>> {
    let order = decided_order(compare_reals(
        scale,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))?;
    if order == Ordering::Equal {
        return Err(GeometryError::InvalidParameterDomain);
    }
    let reversed = order == Ordering::Less;
    let lift = |point: &CurvePoint2| origin.clone() + u.clone() * point.x() + v.clone() * point.y();
    match curve.geometry() {
        None => Ok(None),
        Some(CurveGeometry2::Line(line)) => {
            let (start, end) = if reversed {
                (line.end(), line.start())
            } else {
                (line.start(), line.end())
            };
            Ok(Some(Curve3::line(lift(start), lift(end))?))
        }
        Some(CurveGeometry2::RationalBezier(curve)) => {
            let mut control_points = curve
                .affine_control_points()
                .ok_or(GeometryError::UnsupportedIntersection)?
                .to_vec();
            let mut weights = curve.weights().to_vec();
            if reversed {
                control_points.reverse();
                weights.reverse();
            }
            Ok(Some(Curve3::rational_bezier(
                control_points.iter().map(lift).collect(),
                weights,
            )?))
        }
        Some(CurveGeometry2::RationalQuadraticBezier(curve)) => {
            let mut controls = curve.control_points();
            let mut weights = curve.weights().map(Clone::clone);
            if reversed {
                controls.reverse();
                weights.reverse();
            }
            Ok(Some(Curve3::rational_bezier(
                controls.into_iter().map(lift).collect(),
                weights.to_vec(),
            )?))
        }
        Some(CurveGeometry2::Nurbs(curve)) => {
            let mut control_points = curve
                .affine_control_points()
                .ok_or(GeometryError::UnsupportedIntersection)?
                .to_vec();
            let mut weights = curve.weights().to_vec();
            let mut knots = curve.knots().to_vec();
            if reversed {
                control_points.reverse();
                weights.reverse();
                knots.reverse();
            }
            for knot in &mut knots {
                *knot = scale * &*knot + offset;
            }
            Ok(Some(Curve3::nurbs(
                curve.degree(),
                control_points.iter().map(lift).collect(),
                weights,
                knots,
            )?))
        }
        Some(CurveGeometry2::CircularArc(_))
        | Some(CurveGeometry2::QuadraticBezier(_))
        | Some(CurveGeometry2::CubicBezier(_))
        | Some(CurveGeometry2::PolynomialBSpline(_)) => Ok(None),
    }
}

/// Construct the parameter graph of a plane cut across translated rulings.
/// Divide the signed height by the plane normal's pairing with the ruling,
/// then map that fraction into the native ruling interval. A line gives one
/// segment and a rational profile gives one graph per Bézier span. Preserve
/// the map to each profile interval. Unsupported families return `None`.
/// Scalar, subdivision and graph construction failures propagate.
fn linear_section_pcurve_carriers(
    profile: &Curve3,
    plane_origin: &Point3,
    plane_normal: &Vector3,
    denominator: &Real,
    profile_axis: TensorAxis,
    coefficient_scale: &Real,
    coefficient_offset: &Real,
) -> GeometryResult<Option<Vec<MaterializedSurfacePcurve>>> {
    let coefficient = |point: &Point3| {
        let normalized = (plane_normal.dot(&(plane_origin - point)) / denominator)
            .map_err(GeometryError::Numeric)?;
        Ok(coefficient_offset + coefficient_scale * normalized)
    };
    let span = profile.domain().represented_end()? - profile.domain().represented_start()?;
    match &profile.data.geometry {
        CurveGeometry3::Line(line) => Ok(Some(vec![MaterializedSurfacePcurve {
            curve: Curve2::from(LineSeg2::try_new(
                section_parameter_point(
                    profile.domain().represented_start()?.clone(),
                    coefficient(&line.start)?,
                    profile_axis,
                ),
                section_parameter_point(
                    profile.domain().represented_end()?.clone(),
                    coefficient(&line.end)?,
                    profile_axis,
                ),
            )?),
            correspondence: SurfacePcurveCorrespondence::Affine {
                scale: span,
                offset: profile.domain().represented_start()?.clone(),
            },
        }])),
        CurveGeometry3::RationalBezier(curve) => Ok(Some(vec![rational_linear_section_carrier(
            curve,
            profile.domain().represented_start()?,
            &span,
            &coefficient,
            profile_axis,
        )?])),
        CurveGeometry3::Nurbs(nurbs) => {
            let mut carriers = Vec::new();
            for (segment, domain) in decompose_nurbs_into_bezier_segments(nurbs)? {
                let CurveGeometry3::RationalBezier(curve) = &segment.data.geometry else {
                    unreachable!("NURBS decomposition produces rational Bézier segments");
                };
                carriers.push(rational_linear_section_carrier(
                    curve,
                    domain.start(),
                    &(domain.end() - domain.start()),
                    &coefficient,
                    profile_axis,
                )?);
            }
            Ok(Some(carriers))
        }
        CurveGeometry3::CircleArc(_)
        | CurveGeometry3::EllipseArc(_)
        | CurveGeometry3::AffineImage(_)
        | CurveGeometry3::Rotation(_)
        | CurveGeometry3::Translation(_)
        | CurveGeometry3::TensorImage(_)
        | CurveGeometry3::PlanarImage(_) => Ok(None),
    }
}

/// Join at least two equal-degree rational Béziers at matching affine endpoints.
/// Rescale each following span's weights to share the joint weight, retaining
/// its rational image. The caller supplies one more boundary than spans, in
/// increasing order. Repeat each interior boundary `degree` times for C⁰ joins.
/// Reject missing affine controls or incompatible spans. Knot validation,
/// scalar division and undecided endpoint comparisons propagate.
pub(crate) fn concatenate_rational_bezier_spans_as_nurbs(
    curves: &[Curve2],
    boundaries: &[Real],
) -> GeometryResult<Curve2> {
    if curves.len() < 2 || boundaries.len() != curves.len() + 1 {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let Some(CurveGeometry2::RationalBezier(first)) = curves[0].geometry() else {
        return Err(GeometryError::UnsupportedIntersection);
    };
    let degree = first.degree();
    if degree == 0 {
        return Err(GeometryError::InvalidDegree);
    }
    let mut control_points = first
        .affine_control_points()
        .ok_or(GeometryError::UnsupportedIntersection)?
        .to_vec();
    let mut weights = first.weights().to_vec();
    for curve in &curves[1..] {
        let Some(CurveGeometry2::RationalBezier(curve)) = curve.geometry() else {
            return Err(GeometryError::UnsupportedIntersection);
        };
        if curve.degree() != degree
            || decided_order(compare_reals(
                control_points
                    .last()
                    .expect("first rational span has controls")
                    .x(),
                curve.start().x(),
                crate::STRICT_PREDICATES,
            ))? != Ordering::Equal
            || decided_order(compare_reals(
                control_points
                    .last()
                    .expect("first rational span has controls")
                    .y(),
                curve.start().y(),
                crate::STRICT_PREDICATES,
            ))? != Ordering::Equal
        {
            return Err(GeometryError::UnsupportedIntersection);
        }
        let scale = (weights
            .last()
            .expect("first rational span has weights")
            .clone()
            / &curve.weights()[0])
            .map_err(GeometryError::Numeric)?;
        control_points.extend(
            curve
                .affine_control_points()
                .ok_or(GeometryError::UnsupportedIntersection)?
                .iter()
                .skip(1)
                .cloned(),
        );
        weights.extend(curve.weights().iter().skip(1).map(|weight| weight * &scale));
    }
    let mut knots = Vec::with_capacity(control_points.len() + degree + 1);
    knots.extend(std::iter::repeat_n(boundaries[0].clone(), degree + 1));
    for boundary in &boundaries[1..boundaries.len() - 1] {
        knots.extend(std::iter::repeat_n(boundary.clone(), degree));
    }
    knots.extend(std::iter::repeat_n(
        boundaries.last().expect("at least two boundaries").clone(),
        degree + 1,
    ));
    Curve2::try_nurbs(degree, control_points, weights, knots).map_err(GeometryError::from)
}

/// Build the expected UV graph for tensor edge validation. Treat the
/// coefficients as one spatial coordinate in the supplied weighted knot chart,
/// then pair each value with its profile parameter. A single span uses a unit
/// Bézier chart. Multiple spans retain their original boundary knots.
/// Reject mismatched weights and propagate spline and elevation failures.
pub(crate) fn materialize_nurbs_parameter_graph(
    degree: usize,
    coefficients: &[Real],
    weights: &[Real],
    knots: &[Real],
    profile_axis: SurfaceIsoAxis,
) -> GeometryResult<Curve2> {
    if coefficients.len() != weights.len() {
        return Err(GeometryError::WeightCountMismatch);
    }
    let synthetic = Curve3::nurbs(
        degree,
        coefficients
            .iter()
            .map(|coefficient| Point3::new(coefficient.clone(), Real::zero(), Real::zero()))
            .collect(),
        weights.to_vec(),
        knots.to_vec(),
    )?;
    let CurveGeometry3::Nurbs(nurbs) = &synthetic.data.geometry else {
        unreachable!("synthetic NURBS graph source retains NURBS geometry");
    };
    let profile_axis = match profile_axis {
        SurfaceIsoAxis::U => TensorAxis::U,
        SurfaceIsoAxis::V => TensorAxis::V,
    };
    let mut curves = Vec::new();
    let mut boundaries = Vec::new();
    for (segment, domain) in decompose_nurbs_into_bezier_segments(nurbs)? {
        let CurveGeometry3::RationalBezier(curve) = &segment.data.geometry else {
            unreachable!("NURBS decomposition produces rational Bézier segments");
        };
        if boundaries.is_empty() {
            boundaries.push(domain.start().clone());
        }
        boundaries.push(domain.end().clone());
        curves.push(
            rational_linear_section_carrier(
                curve,
                domain.start(),
                &(domain.end() - domain.start()),
                &|point| Ok(point.x.clone()),
                profile_axis,
            )?
            .curve,
        );
    }
    match curves.as_slice() {
        [curve] => Ok(curve.clone()),
        _ => concatenate_rational_bezier_spans_as_nurbs(&curves, &boundaries),
    }
}

/// Put the profile parameter on its native axis and the ruling coordinate on the other.
fn section_parameter_point(
    profile_parameter: Real,
    coefficient: Real,
    profile_axis: TensorAxis,
) -> CurvePoint2 {
    match profile_axis {
        TensorAxis::U => CurvePoint2::new(profile_parameter, coefficient),
        TensorAxis::V => CurvePoint2::new(coefficient, profile_parameter),
    }
}

/// Encode the pair (profile parameter, ruling coordinate) as a rational graph.
/// For a degree n profile with denominator W, the affine parameter times W
/// has degree at most n+1. Elevate W and the weighted ruling numerator to
/// that same degree. The coefficient callback must be affine on the controls.
/// Return the unit-to-profile map and propagate degree or division failures.
fn rational_linear_section_carrier(
    curve: &RationalBezier3,
    parameter_start: &Real,
    parameter_span: &Real,
    coefficient: &impl Fn(&Point3) -> GeometryResult<Real>,
    profile_axis: TensorAxis,
) -> GeometryResult<MaterializedSurfacePcurve> {
    let degree_plus_one = curve.weights.len();
    let denominator_degree =
        Real::from(i64::try_from(degree_plus_one).map_err(|_| GeometryError::InvalidDegree)?);
    let section_homogeneous = curve
        .control_points
        .iter()
        .zip(&curve.weights)
        .map(|(point, weight)| Ok::<_, GeometryError>(weight * coefficient(point)?))
        .collect::<Result<Vec<_>, _>>()?;
    let mut elevated_weights = Vec::with_capacity(degree_plus_one + 1);
    let mut elevated_points = Vec::with_capacity(degree_plus_one + 1);
    for index in 0..=degree_plus_one {
        let alpha = (Real::from(i64::try_from(index).map_err(|_| GeometryError::InvalidDegree)?)
            / &denominator_degree)
            .map_err(GeometryError::Numeric)?;
        let one_minus_alpha = Real::one() - &alpha;
        let previous_weight = (index > 0).then(|| curve.weights[index - 1].clone());
        let next_weight = (index < degree_plus_one).then(|| curve.weights[index].clone());
        let elevated_weight = previous_weight
            .as_ref()
            .map_or_else(Real::zero, |weight| &alpha * weight)
            + next_weight
                .as_ref()
                .map_or_else(Real::zero, |weight| &one_minus_alpha * weight);
        let local_parameter_homogeneous = previous_weight
            .as_ref()
            .map_or_else(Real::zero, |weight| &alpha * weight);
        let x_homogeneous =
            parameter_start * &elevated_weight + parameter_span * local_parameter_homogeneous;
        let previous_y = if index > 0 {
            &alpha * &section_homogeneous[index - 1]
        } else {
            Real::zero()
        };
        let next_y = if index < degree_plus_one {
            &one_minus_alpha * &section_homogeneous[index]
        } else {
            Real::zero()
        };
        let y_homogeneous = previous_y + next_y;
        elevated_points.push(section_parameter_point(
            (x_homogeneous / &elevated_weight).map_err(GeometryError::Numeric)?,
            (y_homogeneous / &elevated_weight).map_err(GeometryError::Numeric)?,
            profile_axis,
        ));
        elevated_weights.push(elevated_weight);
    }
    Ok(MaterializedSurfacePcurve {
        curve: Curve2::from(RationalBezier2::try_new(elevated_points, elevated_weights)?),
        correspondence: SurfacePcurveCorrespondence::Affine {
            scale: parameter_span.clone(),
            offset: parameter_start.clone(),
        },
    })
}

/// Try translated profiles in axis order, then a bilinear graph and finally
/// the polynomial pullback. Only an unsupported intersection advances to the
/// next method. Preserve the plane as the first operand throughout.
fn intersect_plane_rational_bezier_surface(
    plane: &PlaneSurface,
    surface: &RationalBezierSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    if let Some(direction) = linear_tensor_u_direction(&surface.control_points, &surface.weights)? {
        let profile_controls = surface
            .control_points
            .iter()
            .map(|row| row[0].clone())
            .collect::<Vec<_>>();
        let profile_weights = surface
            .weights
            .iter()
            .map(|row| row[0].clone())
            .collect::<Vec<_>>();
        let profile = Curve3::rational_bezier(profile_controls.clone(), profile_weights)?;
        match intersect_plane_linear_tensor_graph(
            plane,
            profile,
            &profile_controls,
            direction,
            TensorAxis::V,
            None,
        ) {
            Ok(intersection) => return Ok(intersection),
            Err(GeometryError::UnsupportedIntersection) => {}
            Err(error) => return Err(error),
        }
    }
    if let Some(direction) = linear_tensor_v_direction(&surface.control_points, &surface.weights)? {
        let profile = Curve3::rational_bezier(
            surface.control_points[0].clone(),
            surface.weights[0].clone(),
        )?;
        match intersect_plane_v_linear_tensor_iso(
            plane,
            profile,
            &surface.control_points[0],
            direction,
            None,
        ) {
            Ok(intersection) => return Ok(intersection),
            Err(GeometryError::UnsupportedIntersection) => {}
            Err(error) => return Err(error),
        }
    }
    match intersect_plane_rational_bilinear(plane, surface) {
        Err(GeometryError::UnsupportedIntersection) => plane_tensor::intersect(plane, surface),
        result => result,
    }
}

/// Classify the weighted plane residual on a positive-weight 2×2 patch.
/// A zero hull gives containment. Boundary zeros can survive as isolated
/// points or entire edges. Mixed signs require a bounded graph, possibly
/// split at a denominator zero, with any isolated corner retained separately.
/// Other net sizes decline this specialization.
fn intersect_plane_rational_bilinear(
    plane: &PlaneSurface,
    surface: &RationalBezierSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    if surface.control_points.len() != 2
        || surface.weights.len() != 2
        || surface
            .control_points
            .iter()
            .zip(&surface.weights)
            .any(|(points, weights)| points.len() != 2 || weights.len() != 2)
    {
        return Err(GeometryError::UnsupportedIntersection);
    }

    let normal = plane.u.cross(&plane.v);
    let signed_value = |point: &Point3| normal.dot(&(point - &plane.origin));
    let values = [
        [
            signed_value(&surface.control_points[0][0]) * &surface.weights[0][0],
            signed_value(&surface.control_points[0][1]) * &surface.weights[0][1],
        ],
        [
            signed_value(&surface.control_points[1][0]) * &surface.weights[1][0],
            signed_value(&surface.control_points[1][1]) * &surface.weights[1][1],
        ],
    ];
    let orders = values
        .iter()
        .flatten()
        .map(|value| {
            decided_order(compare_reals(
                value,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))
        })
        .collect::<GeometryResult<Vec<_>>>()?;
    if orders.iter().all(|order| *order == Ordering::Greater)
        || orders.iter().all(|order| *order == Ordering::Less)
    {
        return Ok(SurfaceSurfaceIntersection::None);
    }
    if orders.iter().all(|order| *order == Ordering::Equal) {
        return Ok(SurfaceSurfaceIntersection::ContainedSurface(
            SurfaceIntersectionOperand::Second,
        ));
    }
    if let Some(intersection) =
        sign_definite_bilinear_boundary_intersection(plane, surface, &orders)?
    {
        return Ok(intersection);
    }

    for parameter_axis in [TensorAxis::V, TensorAxis::U] {
        let Some((graph, sign)) = bilinear_plane_parameter_graph(&values, parameter_axis)? else {
            continue;
        };
        let pcurve = if rational_curve_bounds_inside_unit_square(&graph)? {
            graph
        } else {
            clip_rational_bilinear_parameter_graph(&values, &orders, parameter_axis, sign)?
        };
        return Ok(SurfaceSurfaceIntersection::Curve(Box::new(
            rational_bilinear_section(plane, surface, pcurve)?,
        )));
    }
    let result = intersect_plane_bilinear_pole_branches(plane, surface, &values)?;
    // With mixed signs, a zero corner is isolated in UV exactly when its
    // two edge neighbors have the same strict sign. The opposite corner
    // then has the other sign and the remaining branch crosses both far
    // edges. Both graph denominators change sign in this case.
    let SurfaceSurfaceIntersection::Curve(branch) = result else {
        return Ok(result);
    };
    if let Some(index) = (0..4).find(|&i| {
        orders[i] == Ordering::Equal
            && orders[i ^ 1] != Ordering::Equal
            && orders[i ^ 1] == orders[i ^ 2]
    }) {
        let corner = bilinear_corner(surface, index);
        if !bilinear_branch_revisits_corner(&branch, &corner)? {
            return Ok(SurfaceSurfaceIntersection::Components(Box::new(
                SurfaceIntersectionComponents::new(vec![corner.into()], Vec::new(), vec![*branch]),
            )));
        }
    }
    Ok(SurfaceSurfaceIntersection::Curve(branch))
}

/// Test whether the second branch also visits the isolated UV corner's
/// spatial image C. Reflect the chart so C is at (0,0). On the other branch
/// divide the homogeneous plane equation by uv. The ratios (1−u)/u and
/// (1−v)/v then run along a closed segment between the two axis intercepts.
/// In the spatial numerator relative to C the corner term vanishes, leaving
/// an affine function of these same ratios. Its zero lies on the segment
/// exactly when the endpoint displacements straddle zero. Positive weights
/// preserve this test under dehomogenization. The branch itself may be curved.
fn bilinear_branch_revisits_corner(
    branch: &SurfaceIntersectionCurve,
    corner: &Point3,
) -> GeometryResult<bool> {
    match hyperlimit::point_on_segment3(
        &branch.curve().start()?,
        &branch.curve().end()?,
        corner,
        crate::STRICT_PREDICATES,
    ) {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(GeometryError::PredicateUnresolved { needed, stage })
        }
    }
}

/// Read the zero set from the four corner signs in row order. The caller
/// has excluded strict separation and complete containment. With one weak
/// sign, only basis functions supported on zero controls can contribute.
/// Mixed signs return `None` here so the caller can solve the interior.
fn sign_definite_bilinear_boundary_intersection(
    plane: &PlaneSurface,
    surface: &RationalBezierSurface,
    orders: &[Ordering],
) -> GeometryResult<Option<SurfaceSurfaceIntersection>> {
    let has_positive = orders.contains(&Ordering::Greater);
    let has_negative = orders.contains(&Ordering::Less);
    if has_positive && has_negative {
        return Ok(None);
    }

    let zeros = [
        orders[0] == Ordering::Equal,
        orders[1] == Ordering::Equal,
        orders[2] == Ordering::Equal,
        orders[3] == Ordering::Equal,
    ];
    let zero_count = zeros.iter().filter(|zero| **zero).count();
    debug_assert!((1..=3).contains(&zero_count));
    match zero_count {
        1 => {
            let index = zeros
                .iter()
                .position(|zero| *zero)
                .expect("one sign-definite bilinear zero");
            Ok(Some(SurfaceSurfaceIntersection::Point(Box::new(
                (bilinear_corner(surface, index)).into(),
            ))))
        }
        2 if zeros[0] && zeros[1] => Ok(Some(SurfaceSurfaceIntersection::Curve(Box::new(
            rational_bilinear_iso_section(plane, surface, SurfaceIsoAxis::U, &Real::zero())?,
        )))),
        2 if zeros[2] && zeros[3] => Ok(Some(SurfaceSurfaceIntersection::Curve(Box::new(
            rational_bilinear_iso_section(plane, surface, SurfaceIsoAxis::U, &Real::one())?,
        )))),
        2 if zeros[0] && zeros[2] => Ok(Some(SurfaceSurfaceIntersection::Curve(Box::new(
            rational_bilinear_iso_section(plane, surface, SurfaceIsoAxis::V, &Real::zero())?,
        )))),
        2 if zeros[1] && zeros[3] => Ok(Some(SurfaceSurfaceIntersection::Curve(Box::new(
            rational_bilinear_iso_section(plane, surface, SurfaceIsoAxis::V, &Real::one())?,
        )))),
        2 => {
            // Only opposite corners remain. They can coincide on a folded patch.
            let (i, j) = if zeros[0] { (0, 3) } else { (1, 2) };
            let first = bilinear_corner(surface, i);
            let second = bilinear_corner(surface, j);
            Ok(Some(if points_equal(&first, &second)? {
                SurfaceSurfaceIntersection::Point(Box::new(first.into()))
            } else {
                SurfaceSurfaceIntersection::Points(vec![first.into(), second.into()])
            }))
        }
        3 => {
            let nonzero = zeros
                .iter()
                .position(|zero| !*zero)
                .expect("one nonzero sign-definite bilinear corner");
            let constant = if nonzero < 2 {
                Real::one()
            } else {
                Real::zero()
            };
            let horizontal =
                rational_bilinear_iso_section(plane, surface, SurfaceIsoAxis::U, &constant)?;
            let constant = if nonzero % 2 == 0 {
                Real::one()
            } else {
                Real::zero()
            };
            let vertical =
                rational_bilinear_iso_section(plane, surface, SurfaceIsoAxis::V, &constant)?;
            Ok(Some(SurfaceSurfaceIntersection::Curves(vec![
                horizontal, vertical,
            ])))
        }
        _ => unreachable!("all-zero bilinear relations are handled as overlap"),
    }
}

/// Clone corner 2v + u of a two-row patch, with u and v each zero or one.
fn bilinear_corner(surface: &RationalBezierSurface, index: usize) -> Point3 {
    surface.control_points[index / 2][index % 2].clone()
}

/// Compose the bounded quadratic UV graph with its patch. Attach the plane
/// projection and the original tensor graph to the same spatial parameter.
/// An unavailable exact composition fails explicitly.
fn rational_bilinear_section(
    plane: &PlaneSurface,
    surface: &RationalBezierSurface,
    pcurve: Curve2,
) -> GeometryResult<SurfaceIntersectionCurve> {
    let spatial =
        rational_bilinear_parameter_curve(&surface.control_points, &surface.weights, &pcurve)?
            .ok_or(GeometryError::UnsupportedIntersection)?;
    Ok(SurfaceIntersectionCurve::new(
        spatial.clone(),
        SurfaceIntersectionPcurve::plane_projection(spatial, plane),
        SurfaceIntersectionPcurve::retained_curve(pcurve)?,
    ))
}

/// Restrict a pole-free graph with mixed corner signs to the closed square.
/// Write F(t,s) = A(t) + D(t)s, with t free and D of fixed strict sign.
/// The two affine inequalities requiring F(t,0) and F(t,1) to bracket zero
/// cut out one interval. Mixed signs give an interior zero, hence positive
/// length. A whole edge would force a one-sided hull or a zero of D.
///
/// At each excluded end the two residuals have the same strict sign.
/// Moving inwards, the first edge to reach zero is s = 0 if that sign
/// matches D, otherwise s = 1. Use that exact zero in the new controls
/// to avoid expanding a subdivision of the unrestricted rational curve.
/// An undecided cut or failure to certify the restricted graph propagates.
fn clip_rational_bilinear_parameter_graph(
    values: &[[Real; 2]; 2],
    orders: &[Ordering],
    axis: TensorAxis,
    denominator_sign: Ordering,
) -> GeometryResult<Curve2> {
    let corner = |t: usize, s: usize| {
        let (u, v) = axis.exchange_if_v(t, s);
        (&values[v][u], orders[2 * v + u])
    };
    let endpoint = |t| -> GeometryResult<(Real, Real, Real)> {
        let (offset, sign) = corner(t, 0);
        let (opposite, opposite_sign) = corner(t, 1);
        if sign == Ordering::Equal || sign != opposite_sign {
            let parameter = if t == 0 { Real::zero() } else { Real::one() };
            return Ok((parameter, offset.clone(), opposite - offset));
        }
        let edge = usize::from(sign != denominator_sign);
        let cut = linear_root_in_unit_interval(corner(0, edge).0, corner(1, edge).0)?
            .ok_or(GeometryError::UnsupportedIntersection)?;
        let other = linear_value(corner(0, 1 - edge).0, corner(1, 1 - edge).0, &cut);
        if edge == 0 {
            Ok((cut, Real::zero(), other))
        } else {
            Ok((cut, other.clone(), -other))
        }
    };
    let (start, start_offset, start_denominator) = endpoint(0)?;
    let (end, end_offset, end_denominator) = endpoint(1)?;
    let (graph, _) = bilinear_parameter_graph_from_endpoints(
        start_offset,
        end_offset,
        start_denominator,
        end_denominator,
        &start,
        &end,
        axis,
    )?
    .ok_or(GeometryError::UnsupportedIntersection)?;
    Ok(graph)
}

/// Try one full unit-interval graph and return its original denominator sign.
/// A denominator without a common strict endpoint sign needs another chart.
fn bilinear_plane_parameter_graph(
    values: &[[Real; 2]; 2],
    parameter_axis: TensorAxis,
) -> GeometryResult<Option<(Curve2, Ordering)>> {
    let coefficients = bilinear_graph_coefficients(values, parameter_axis);
    bilinear_parameter_graph_from_endpoints(
        coefficients.first_offset,
        coefficients.second_offset,
        coefficients.first_denominator,
        coefficients.second_denominator,
        &Real::zero(),
        &Real::one(),
        parameter_axis,
    )
}

/// Endpoint values of `offset(t) + denominator(t) * s = 0`.
/// Both functions are affine in the free parameter t. The other coordinate
/// s can be recovered by division only off denominator zeros.
struct BilinearGraphCoefficients {
    /// Residual at (t, s) = (0, 0).
    first_offset: Real,
    /// Residual at (t, s) = (1, 0).
    second_offset: Real,
    /// Change from s = 0 to s = 1 at t = 0.
    first_denominator: Real,
    /// Change from s = 0 to s = 1 at t = 1.
    second_denominator: Real,
}

/// Read offsets and differences across rows for free v or columns for free u.
fn bilinear_graph_coefficients(
    values: &[[Real; 2]; 2],
    parameter_axis: TensorAxis,
) -> BilinearGraphCoefficients {
    match parameter_axis {
        TensorAxis::V => BilinearGraphCoefficients {
            first_offset: values[0][0].clone(),
            second_offset: values[1][0].clone(),
            first_denominator: &values[0][1] - &values[0][0],
            second_denominator: &values[1][1] - &values[1][0],
        },
        TensorAxis::U => BilinearGraphCoefficients {
            first_offset: values[0][0].clone(),
            second_offset: values[0][1].clone(),
            first_denominator: &values[1][0] - &values[0][0],
            second_denominator: &values[1][1] - &values[0][1],
        },
    }
}

/// Build the quadratic homogeneous graph over a pole-free parameter interval.
/// Form (tD, −A, D) directly for the equation A(t) + sD(t) = 0.
/// The middle numerator of tD averages the two cross products of endpoint
/// values. This avoids dividing the middle control by its weight only to
/// multiply it back during substitution into the patch. Normalize the
/// common sign so every weight is positive. A zero
/// or sign change declines this chart. Return the original denominator
/// sign alongside the normalized curve. Arithmetic failures propagate.
fn bilinear_parameter_graph_from_endpoints(
    first_offset: Real,
    second_offset: Real,
    first_denominator: Real,
    second_denominator: Real,
    first_parameter: &Real,
    second_parameter: &Real,
    parameter_axis: TensorAxis,
) -> GeometryResult<Option<(Curve2, Ordering)>> {
    let first_order = decided_order(compare_reals(
        &first_denominator,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))?;
    let second_order = decided_order(compare_reals(
        &second_denominator,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))?;
    let sign = match (first_order, second_order) {
        (Ordering::Greater, Ordering::Greater) => Real::one(),
        (Ordering::Less, Ordering::Less) => -Real::one(),
        _ => return Ok(None),
    };
    let control = |free: Real, solved: Real, weight: Real| {
        let (u, v) = parameter_axis.exchange_if_v(free, solved);
        hypercurve::HomogeneousControl2::new(&sign * u, &sign * v, &sign * weight)
    };
    let middle = control(
        ((first_parameter * &second_denominator + second_parameter * &first_denominator)
            / Real::from(2))
        .map_err(GeometryError::Numeric)?,
        ((-&first_offset - &second_offset) / Real::from(2)).map_err(GeometryError::Numeric)?,
        ((&first_denominator + &second_denominator) / Real::from(2))
            .map_err(GeometryError::Numeric)?,
    );
    let graph = RationalBezier2::from_homogeneous_controls(vec![
        control(
            first_parameter * &first_denominator,
            -first_offset,
            first_denominator,
        ),
        middle,
        control(
            second_parameter * &second_denominator,
            -second_offset,
            second_denominator,
        ),
    ])?;
    Ok(Some((Curve2::from(graph), first_order)))
}

/// Split at the exact roots for a pole and for the solved coordinate reaching
/// zero or one. Each open cell has constant membership, decided at its midpoint.
/// A shared factor needs an entire ruling. Return positive-length branches
/// here and leave isolated corner classification to the caller.
fn intersect_plane_bilinear_pole_branches(
    plane: &PlaneSurface,
    surface: &RationalBezierSurface,
    values: &[[Real; 2]; 2],
) -> GeometryResult<SurfaceSurfaceIntersection> {
    for parameter_axis in [TensorAxis::V, TensorAxis::U] {
        let coefficients = bilinear_graph_coefficients(values, parameter_axis);
        let first_offset = &coefficients.first_offset;
        let second_offset = &coefficients.second_offset;
        let first_denominator = &coefficients.first_denominator;
        let second_denominator = &coefficients.second_denominator;
        let first_denominator_order = decided_order(compare_reals(
            first_denominator,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))?;
        let second_denominator_order = decided_order(compare_reals(
            second_denominator,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))?;
        if first_denominator_order == Ordering::Equal && second_denominator_order == Ordering::Equal
        {
            continue;
        }
        if let Some(pole) = linear_root_in_unit_interval(first_denominator, second_denominator)?
            && decided_order(compare_reals(
                &linear_value(first_offset, second_offset, &pole),
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Equal
        {
            return factorized_bilinear_sections(
                plane,
                surface,
                parameter_axis,
                &pole,
                &coefficients,
            );
        }

        let mut boundaries = vec![Real::zero(), Real::one()];
        for (first, second) in [
            (first_offset, second_offset),
            (
                &(first_offset + first_denominator),
                &(second_offset + second_denominator),
            ),
            (first_denominator, second_denominator),
        ] {
            if let Some(root) = linear_root_in_unit_interval(first, second)? {
                insert_sorted_real_unique(&mut boundaries, root)?;
            }
        }

        let mut sections = Vec::new();
        for interval in boundaries.windows(2) {
            let start = &interval[0];
            let end = &interval[1];
            if decided_order(compare_reals(start, end, crate::STRICT_PREDICATES))? != Ordering::Less
            {
                continue;
            }
            let midpoint = ((start + end) / Real::from(2)).map_err(GeometryError::Numeric)?;
            let midpoint_denominator =
                linear_value(first_denominator, second_denominator, &midpoint);
            if decided_order(compare_reals(
                &midpoint_denominator,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Equal
            {
                continue;
            }
            let midpoint_solved = (-linear_value(first_offset, second_offset, &midpoint)
                / midpoint_denominator)
                .map_err(GeometryError::Numeric)?;
            if decided_order(compare_reals(
                &midpoint_solved,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Less
                || decided_order(compare_reals(
                    &midpoint_solved,
                    &Real::one(),
                    crate::STRICT_PREDICATES,
                ))? == Ordering::Greater
            {
                continue;
            }

            let start_denominator = linear_value(first_denominator, second_denominator, start);
            let end_denominator = linear_value(first_denominator, second_denominator, end);
            let Some((pcurve, _)) = bilinear_parameter_graph_from_endpoints(
                linear_value(first_offset, second_offset, start),
                linear_value(first_offset, second_offset, end),
                start_denominator,
                end_denominator,
                start,
                end,
                parameter_axis,
            )?
            else {
                return Err(GeometryError::UnsupportedIntersection);
            };
            sections.push(rational_bilinear_section(plane, surface, pcurve)?);
        }
        if !sections.is_empty() {
            return match sections.len() {
                1 => Ok(SurfaceSurfaceIntersection::Curve(Box::new(
                    sections.pop().expect("one retained bilinear pole branch"),
                ))),
                _ => Ok(SurfaceSurfaceIntersection::Curves(sections)),
            };
        }
    }
    Err(GeometryError::UnsupportedIntersection)
}

/// Retain the whole ruling at a common zero of both affine coefficients.
/// Evaluate their ratio at a different endpoint to locate the second
/// constant-coordinate line, retaining it only inside the closed square.
fn factorized_bilinear_sections(
    plane: &PlaneSurface,
    surface: &RationalBezierSurface,
    parameter_axis: TensorAxis,
    pole: &Real,
    coefficients: &BilinearGraphCoefficients,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let pole_iso_axis = match parameter_axis {
        TensorAxis::V => SurfaceIsoAxis::U,
        TensorAxis::U => SurfaceIsoAxis::V,
    };
    let mut sections = vec![rational_bilinear_iso_section(
        plane,
        surface,
        pole_iso_axis,
        pole,
    )?];

    let sample = if decided_order(compare_reals(pole, &Real::zero(), crate::STRICT_PREDICATES))?
        == Ordering::Equal
    {
        Real::one()
    } else {
        Real::zero()
    };
    let sample_denominator = linear_value(
        &coefficients.first_denominator,
        &coefficients.second_denominator,
        &sample,
    );
    if decided_order(compare_reals(
        &sample_denominator,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        let solved = (-linear_value(
            &coefficients.first_offset,
            &coefficients.second_offset,
            &sample,
        ) / sample_denominator)
            .map_err(GeometryError::Numeric)?;
        if decided_order(compare_reals(
            &solved,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Less
            && decided_order(compare_reals(
                &solved,
                &Real::one(),
                crate::STRICT_PREDICATES,
            ))? != Ordering::Greater
        {
            let solved_iso_axis = match parameter_axis {
                TensorAxis::V => SurfaceIsoAxis::V,
                TensorAxis::U => SurfaceIsoAxis::U,
            };
            sections.push(rational_bilinear_iso_section(
                plane,
                surface,
                solved_iso_axis,
                &solved,
            )?);
        }
    }
    match sections.len() {
        1 => Ok(SurfaceSurfaceIntersection::Curve(Box::new(
            sections.pop().expect("one retained factorized iso-line"),
        ))),
        _ => Ok(SurfaceSurfaceIntersection::Curves(sections)),
    }
}

/// Extract the exact spatial iso-curve and record its plane projection
/// and straight unit-square pcurve. The named axis varies along the ruling.
fn rational_bilinear_iso_section(
    plane: &PlaneSurface,
    surface: &RationalBezierSurface,
    axis: SurfaceIsoAxis,
    constant: &Real,
) -> GeometryResult<SurfaceIntersectionCurve> {
    let carrier =
        Surface::rational_bezier(surface.control_points.clone(), surface.weights.clone())?;
    let spatial = carrier.iso_curve(axis, constant)?;
    let pcurve = match axis {
        SurfaceIsoAxis::U => Curve2::from(LineSeg2::try_new(
            CurvePoint2::new(Real::zero(), constant.clone()),
            CurvePoint2::new(Real::one(), constant.clone()),
        )?),
        SurfaceIsoAxis::V => Curve2::from(LineSeg2::try_new(
            CurvePoint2::new(constant.clone(), Real::zero()),
            CurvePoint2::new(constant.clone(), Real::one()),
        )?),
    };
    Ok(SurfaceIntersectionCurve::new(
        spatial.clone(),
        SurfaceIntersectionPcurve::plane_projection(spatial, plane),
        SurfaceIntersectionPcurve::retained_curve(pcurve)?,
    ))
}

/// Solve an affine interpolation for its unique zero in the closed unit interval.
/// Constant functions, including zero, have no unique root. Division and
/// undecided range tests propagate.
fn linear_root_in_unit_interval(first: &Real, second: &Real) -> GeometryResult<Option<Real>> {
    let delta = second - first;
    if decided_order(compare_reals(
        &delta,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal
    {
        return Ok(None);
    }
    let root = (-first / delta).map_err(GeometryError::Numeric)?;
    if decided_order(compare_reals(
        &root,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Less
        || decided_order(compare_reals(&root, &Real::one(), crate::STRICT_PREDICATES))?
            == Ordering::Greater
    {
        Ok(None)
    } else {
        Ok(Some(root))
    }
}

/// Evaluate the affine interpolant of the values at zero and one without clamping.
fn linear_value(first: &Real, second: &Real, parameter: &Real) -> Real {
    first + (second - first) * parameter
}

/// Insert one graph event into ascending order, coalescing only proved
/// equal parameters. Leave the list unchanged on an undecided comparison.
fn insert_sorted_real_unique(values: &mut Vec<Real>, value: Real) -> GeometryResult<()> {
    let mut insertion = 0;
    while insertion < values.len() {
        match decided_order(compare_reals(
            &value,
            &values[insertion],
            crate::STRICT_PREDICATES,
        ))? {
            Ordering::Less => break,
            Ordering::Equal => return Ok(()),
            Ordering::Greater => insertion += 1,
        }
    }
    values.insert(insertion, value);
    Ok(())
}

/// Try to certify containment of a rational Bézier from its entire bounding box.
/// A different representation, an inconclusive box proof or a protruding
/// bound sends the graph to clipping. Propagate invalid input, resource
/// failures and undecided comparisons on an available box.
fn rational_curve_bounds_inside_unit_square(curve: &Curve2) -> GeometryResult<bool> {
    let Some(CurveGeometry2::RationalBezier(curve)) = curve.geometry() else {
        return Ok(false);
    };
    let bounds = match curve.certified_bounds().map_err(GeometryError::from) {
        Ok(bounds) => bounds,
        Err(error) if error.allows_alternative_proof() => return Ok(false),
        Err(error) => return Err(error),
    };
    for point in [bounds.min(), bounds.max()] {
        for coordinate in [point.x(), point.y()] {
            if decided_order(compare_reals(
                coordinate,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Less
                || decided_order(compare_reals(
                    coordinate,
                    &Real::one(),
                    crate::STRICT_PREDICATES,
                ))? == Ordering::Greater
            {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// Substitute a rational quadratic UV graph into a weighted bilinear surface.
/// The products of U, V, W−U and W−V give four homogeneous corner factors.
/// Their weighted sum and spatial numerator yield a rational quartic.
/// Incompatible shapes or chart families return `None`. The caller owns
/// parameter containment. Division and weight validation failures propagate.
pub(crate) fn rational_bilinear_parameter_curve(
    surface_points: &[Vec<Point3>],
    surface_weights: &[Vec<Real>],
    pcurve: &Curve2,
) -> GeometryResult<Option<Curve3>> {
    if surface_points.len() != 2
        || surface_weights.len() != 2
        || surface_points
            .iter()
            .zip(surface_weights)
            .any(|(points, weights)| points.len() != 2 || weights.len() != 2)
    {
        return Ok(None);
    }
    let Some(CurveGeometry2::RationalBezier(graph)) = pcurve.geometry() else {
        return Ok(None);
    };
    if graph.degree() != 2 {
        return Ok(None);
    }
    let u: [Real; 3] = std::array::from_fn(|index| graph.homogeneous_controls()[index].x().clone());
    let v: [Real; 3] = std::array::from_fn(|index| graph.homogeneous_controls()[index].y().clone());
    let w: [Real; 3] = std::array::from_fn(|index| graph.weights()[index].clone());
    let w_minus_u = std::array::from_fn(|index| &w[index] - &u[index]);
    let w_minus_v = std::array::from_fn(|index| &w[index] - &v[index]);
    let coefficients = [
        quadratic_bernstein_product(&w_minus_u, &w_minus_v)?,
        quadratic_bernstein_product(&u, &w_minus_v)?,
        quadratic_bernstein_product(&w_minus_u, &v)?,
        quadratic_bernstein_product(&u, &v)?,
    ];
    let corners = [
        &surface_points[0][0],
        &surface_points[0][1],
        &surface_points[1][0],
        &surface_points[1][1],
    ];
    let corner_weights = [
        &surface_weights[0][0],
        &surface_weights[0][1],
        &surface_weights[1][0],
        &surface_weights[1][1],
    ];
    let curve_weights: [Real; 5] = std::array::from_fn(|index| {
        corner_weights
            .iter()
            .zip(&coefficients)
            .fold(Real::zero(), |sum, (weight, coefficients)| {
                sum + *weight * &coefficients[index]
            })
    });
    let mut controls = Vec::with_capacity(5);
    for index in 0..5 {
        let numerator = corners.iter().zip(corner_weights).zip(&coefficients).fold(
            Vector3::zero(),
            |sum, ((point, weight), coefficients)| {
                sum + Vector3::from((*point).clone()) * (weight * &coefficients[index])
            },
        );
        controls.push(Point3::new(
            (&numerator.0[0] / &curve_weights[index]).map_err(GeometryError::Numeric)?,
            (&numerator.0[1] / &curve_weights[index]).map_err(GeometryError::Numeric)?,
            (&numerator.0[2] / &curve_weights[index]).map_err(GeometryError::Numeric)?,
        ));
    }
    Ok(Some(Curve3::rational_bezier(
        controls,
        curve_weights.to_vec(),
    )?))
}

/// Multiply two degree-two Bernstein polynomials using the quartic binomial
/// weights. Keep all five coefficients even if the product drops degree.
fn quadratic_bernstein_product(first: &[Real; 3], second: &[Real; 3]) -> GeometryResult<[Real; 5]> {
    Ok([
        &first[0] * &second[0],
        ((&first[0] * &second[1] + &first[1] * &second[0]) / Real::from(2))
            .map_err(GeometryError::Numeric)?,
        ((&first[0] * &second[2]
            + Real::from(4) * &first[1] * &second[1]
            + &first[2] * &second[0])
            / Real::from(6))
        .map_err(GeometryError::Numeric)?,
        ((&first[1] * &second[2] + &first[2] * &second[1]) / Real::from(2))
            .map_err(GeometryError::Numeric)?,
        &first[2] * &second[2],
    ])
}

/// Convolve Bernstein coefficients using the ratio of input and output
/// binomial factors. Reject empty inputs or an overflowing degree sum and
/// propagate coefficient arithmetic errors. No degree reduction is attempted.
fn bernstein_product(first: &[Real], second: &[Real]) -> GeometryResult<Vec<Real>> {
    let Some(first_degree) = first.len().checked_sub(1) else {
        return Err(GeometryError::InvalidDegree);
    };
    let Some(second_degree) = second.len().checked_sub(1) else {
        return Err(GeometryError::InvalidDegree);
    };
    let product_degree = first_degree
        .checked_add(second_degree)
        .ok_or(GeometryError::InvalidDegree)?;
    let mut product = Vec::with_capacity(product_degree + 1);
    for product_index in 0..=product_degree {
        let first_min = product_index.saturating_sub(second_degree);
        let first_max = first_degree.min(product_index);
        let denominator = binomial_real(product_degree, product_index)?;
        let mut coefficient = Real::zero();
        for (first_index, first_value) in
            first.iter().enumerate().take(first_max + 1).skip(first_min)
        {
            let second_index = product_index - first_index;
            let numerator = binomial_real(first_degree, first_index)?
                * binomial_real(second_degree, second_index)?;
            coefficient += (numerator * first_value * &second[second_index] / &denominator)
                .map_err(GeometryError::Numeric)?;
        }
        product.push(coefficient);
    }
    Ok(product)
}

/// Cut the complete extrusion, including negative displacement. A plane
/// parallel to the rulings lifts isolated profile visits to unbounded
/// lines with represented anchors. A contained interval needs a surface
/// overlap and is unsupported. Otherwise project a line, rational Bézier
/// or NURBS profile along the ruling and retain the plane coordinates and
/// the displacement graph in the original profile parameter.
fn intersect_plane_extrusion(
    plane: &PlaneSurface,
    surface: &ExtrusionSurface,
    visits: Option<&mut Vec<Parameter>>,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let normal = plane.u.cross(&plane.v);
    let denominator = normal.dot(&surface.direction);
    if decided_order(compare_reals(
        &denominator,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal
    {
        let plane_surface = Surface::plane(plane.origin.clone(), plane.u.clone(), plane.v.clone())?;
        return match plane_surface.intersect_curve(&surface.profile)? {
            CurveSurfaceIntersection::None => Ok(SurfaceSurfaceIntersection::None),
            CurveSurfaceIntersection::Contained
            | CurveSurfaceIntersection::Overlap(_)
            | CurveSurfaceIntersection::Components(_) => {
                Err(GeometryError::UnsupportedIntersection)
            }
            CurveSurfaceIntersection::Points(points) => {
                let mut lines = Vec::with_capacity(points.len());
                for hit in &points {
                    lines.push(SurfaceIntersectionLine {
                        point: hit
                            .point
                            .try_coordinates()
                            .cloned()
                            .ok_or(GeometryError::UnrepresentablePoint)?,
                        direction: surface.direction.clone(),
                    });
                }
                if let Some(parameters) = visits {
                    parameters.extend(points.into_iter().map(|hit| hit.parameter));
                }
                if lines.len() == 1 {
                    Ok(SurfaceSurfaceIntersection::Line(Box::new(
                        lines.pop().expect("one retained extrusion line"),
                    )))
                } else {
                    Ok(SurfaceSurfaceIntersection::Lines(lines))
                }
            }
        };
    }
    if !matches!(
        surface.profile.kind(),
        Curve3Kind::Line | Curve3Kind::RationalBezier | Curve3Kind::Nurbs
    ) {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let curve = project_curve_onto_plane_along_direction(
        &surface.profile,
        plane,
        &surface.direction,
        &denominator,
    )?;
    Ok(SurfaceSurfaceIntersection::Curve(Box::new(
        SurfaceIntersectionCurve::new(
            curve.clone(),
            SurfaceIntersectionPcurve::plane_projection(curve, plane),
            SurfaceIntersectionPcurve::linear_plane_section(
                surface.profile.clone(),
                plane,
                denominator,
                TensorAxis::U,
                Real::one(),
                Real::zero(),
            ),
        ),
    )))
}

impl RevolutionSurface {
    /// Project onto the unit axis. On an axis-normal cutting plane the
    /// result is independent of the chosen plane point.
    fn axis_projection(&self, point: &Point3) -> Point3 {
        let height = (point - &self.axis_origin).dot(&self.axis);
        self.axis_origin.clone() + self.axis.clone() * height
    }
}

impl Surface {
    /// Recover the represented axis point of a known normal section.
    /// Check the original point, including a selected profile evaluation,
    /// before using the projected coordinates. Other pairs give no witness.
    pub(crate) fn revolution_section_point(
        &self,
        plane: &Surface,
        point: &GeometricPoint3,
    ) -> GeometryResult<Option<(Point3, &Curve3)>> {
        let SurfaceGeometry::Revolution(surface) = &self.data.geometry else {
            return Ok(None);
        };
        let Some(origin) = plane.plane_origin() else {
            return Ok(None);
        };
        let center = surface.axis_projection(origin);
        Ok(point
            .coincides_with(&(&center).into())?
            .then_some((center, &surface.profile)))
    }
}

/// A plane normal to the axis preserves every revolution orbit that
/// meets it. Solve once on the finite profile. A complete overlap gives
/// containment. Partial overlaps and repeated positive radii need additional
/// chart evidence and fail explicitly. Each distinct positive radius needs
/// a represented profile point and parameter. All zero radii give the same
/// spatial point, which may retain a selected root alongside the circles.
fn intersect_plane_revolution(
    plane: &PlaneSurface,
    surface: &RevolutionSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let normal = plane.u.cross(&plane.v);
    if decided_order(compare_reals(
        &normal.cross(&surface.axis).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let plane_surface = Surface::plane(plane.origin.clone(), plane.u.clone(), plane.v.clone())?;
    let points = match plane_surface.intersect_curve(&surface.profile)? {
        CurveSurfaceIntersection::None => return Ok(SurfaceSurfaceIntersection::None),
        CurveSurfaceIntersection::Contained => {
            return Ok(SurfaceSurfaceIntersection::ContainedSurface(
                SurfaceIntersectionOperand::Second,
            ));
        }
        CurveSurfaceIntersection::Overlap(_) | CurveSurfaceIntersection::Components(_) => {
            return Err(GeometryError::UnsupportedIntersection);
        }
        CurveSurfaceIntersection::Points(points) => points,
    };
    let mut sections = Vec::with_capacity(points.len());
    let mut singular = None;
    let mut radii = Vec::<Real>::with_capacity(points.len());
    for point in points {
        let Some(coordinates) = point.point.try_coordinates() else {
            // The cut is normal to the unit axis. Its unique axis point is
            // the orthogonal projection of any plane point onto that axis.
            let center = surface.axis_projection(&plane.origin);
            if !point.point.coincides_with(&center.into())? {
                return Err(GeometryError::UnrepresentablePoint);
            }
            singular = Some(point.point);
            continue;
        };
        let relative = coordinates - &surface.axis_origin;
        let axial_parameter = relative.dot(&surface.axis);
        let center = surface.axis_origin.clone() + surface.axis.clone() * axial_parameter.clone();
        let radial = relative - surface.axis.clone() * axial_parameter;
        let radius_squared = radial.norm_squared();
        if decided_order(compare_reals(
            &radius_squared,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? == Ordering::Equal
        {
            // Every such orbit is the same singleton. Keep a selected
            // witness if a previous visit supplied one.
            singular.get_or_insert_with(|| center.into());
            continue;
        }
        let radius = radius_squared.sqrt().map_err(GeometryError::Numeric)?;
        for existing in &radii {
            if decided_order(compare_reals(existing, &radius, crate::STRICT_PREDICATES))?
                == Ordering::Equal
            {
                return Err(GeometryError::UnsupportedIntersection);
            }
        }
        radii.push(radius.clone());
        let radial_direction = (radial / &radius).map_err(GeometryError::Numeric)?;
        let curve = Curve3::circle_arc(
            center,
            radial_direction.clone(),
            surface.axis.cross(&radial_direction),
            radius,
            Real::zero(),
            Real::tau(),
        )?;
        let domain = curve.domain().clone();
        sections.push(SurfaceIntersectionCurve::new(
            curve.clone(),
            SurfaceIntersectionPcurve::plane_projection(curve, plane),
            SurfaceIntersectionPcurve::tensor_iso_v(
                domain,
                point
                    .parameter
                    .try_real()
                    .cloned()
                    .ok_or(GeometryError::UnrepresentableParameter)?,
            ),
        ));
    }
    if sections.is_empty()
        && let Some(point) = singular
    {
        return Ok(SurfaceSurfaceIntersection::Point(Box::new(point)));
    }
    Ok(SurfaceSurfaceIntersection::from_points_and_traces(
        singular.into_iter().collect(),
        sections,
    ))
}

/// One positive-radius profile in a common axial chart.
struct ProjectedRevolutionMeridian {
    /// Exact radius and signed height over the authored profile parameter.
    curve: Curve2,
    /// Unit radial direction at revolution angle zero in the spatial frame.
    radial_direction: Vector3,
}

/// Choose the first nonzero radial control as the angular reference
/// and require every control on its open half-plane through the common
/// axis. Positive weights then keep the entire profile at positive radius.
/// Project supported line and spline controls in the original parameter.
/// Reject an axial or misaligned control even if the curve itself might
/// avoid the axis. Undecided incidence and numeric errors propagate.
fn project_revolution_meridian(
    surface: &RevolutionSurface,
    common_axis_origin: &Point3,
    common_axis: &Vector3,
) -> GeometryResult<ProjectedRevolutionMeridian> {
    let controls = match surface.profile.exact_data() {
        Curve3ExactData::Line(line) => vec![line.start, line.end],
        Curve3ExactData::RationalBezier { control_points, .. }
        | Curve3ExactData::Nurbs { control_points, .. } => control_points,
        Curve3ExactData::AffineImage(_)
        | Curve3ExactData::Rotation(_)
        | Curve3ExactData::Translation(_)
        | Curve3ExactData::EllipseArc(_)
        | Curve3ExactData::TensorImage(_)
        | Curve3ExactData::PlanarImage(_) => {
            return Err(GeometryError::UnsupportedIntersection);
        }
    };
    let radials = controls
        .iter()
        .map(|control| {
            let relative = control - common_axis_origin;
            &relative - &(common_axis.clone() * relative.dot(common_axis))
        })
        .collect::<Vec<_>>();
    let mut first_nonzero_radial = None;
    for radial in &radials {
        if decided_order(compare_reals(
            &radial.norm_squared(),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Equal
        {
            first_nonzero_radial = Some(radial);
            break;
        }
    }
    let radial = first_nonzero_radial.ok_or(GeometryError::UnsupportedIntersection)?;
    let radial_length = radial
        .norm_squared()
        .sqrt()
        .map_err(GeometryError::Numeric)?;
    let radial_direction = (radial.clone() / &radial_length).map_err(GeometryError::Numeric)?;
    for radial in &radials {
        if decided_order(compare_reals(
            &radial.cross(&radial_direction).norm_squared(),
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Equal
            || decided_order(compare_reals(
                &radial.dot(&radial_direction),
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? != Ordering::Greater
        {
            return Err(GeometryError::UnsupportedIntersection);
        }
    }
    let curve = project_curve_to_plane_frame(
        &surface.profile,
        common_axis_origin,
        &radial_direction,
        common_axis,
    )?
    .ok_or(GeometryError::UnsupportedIntersection)?;
    Ok(ProjectedRevolutionMeridian {
        curve,
        radial_direction,
    })
}

/// Require a shared axis line, allowing opposite orientations. Compare
/// the projected complete meridians in either traversal before intersecting
/// them. Lift distinct contacts at scalar parameters to full circles. Equal
/// radial references support both charts, with reversed angle on an opposed
/// axis. Other references retain spatial circles only. Reject partial
/// overlap, incomplete relations and repeated meridian locations.
fn intersect_coaxial_revolutions(
    first: &RevolutionSurface,
    second: &RevolutionSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    if decided_order(compare_reals(
        &first.axis.cross(&second.axis).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let axis_offset = &second.axis_origin - &first.axis_origin;
    let radial_axis_offset = &axis_offset - &(first.axis.clone() * axis_offset.dot(&first.axis));
    if decided_order(compare_reals(
        &radial_axis_offset.norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let axis_dot = first.axis.dot(&second.axis);
    let frames_mirrored = if decided_order(compare_reals(
        &axis_dot,
        &Real::one(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal
    {
        false
    } else if decided_order(compare_reals(
        &axis_dot,
        &-Real::one(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal
    {
        true
    } else {
        return Err(GeometryError::UnsupportedIntersection);
    };

    let first_meridian = project_revolution_meridian(first, &first.axis_origin, &first.axis)?;
    let second_meridian = project_revolution_meridian(second, &first.axis_origin, &first.axis)?;
    if first_meridian.curve == second_meridian.curve
        || first_meridian.curve == second_meridian.curve.reversed()?
    {
        return Ok(SurfaceSurfaceIntersection::Coincident);
    }

    let intersections = first_meridian
        .curve
        .intersect_curve(&second_meridian.curve)?;
    if !intersections.is_complete() || !intersections.overlaps().is_empty() {
        return Err(GeometryError::UnsupportedIntersection);
    }
    if intersections.is_disjoint() {
        return Ok(SurfaceSurfaceIntersection::None);
    }

    let radial_frames_equal = decided_order(compare_reals(
        &(&first_meridian.radial_direction - &second_meridian.radial_direction).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal;
    let retain_pcurves = radial_frames_equal;
    let mut circles = Vec::with_capacity(intersections.contacts().len());
    let mut retained = Vec::with_capacity(intersections.contacts().len());
    let mut locations = Vec::<(Real, Real)>::with_capacity(intersections.contacts().len());
    for contact in intersections.contacts() {
        let first_parameter =
            resolve_planar_classification(crate::error::classified(contact.first().parameter())?)?;
        let second_parameter =
            resolve_planar_classification(crate::error::classified(contact.second().parameter())?)?;
        // Spatial isoparametric pcurves currently require scalar parameters.
        let first_parameter = first_parameter
            .scalar()
            .cloned()
            .ok_or(GeometryError::UnrepresentableParameter)?;
        let second_parameter = second_parameter
            .scalar()
            .cloned()
            .ok_or(GeometryError::UnrepresentableParameter)?;
        let first_point = first_meridian
            .curve
            .point_at(&first_parameter.clone().into())?;
        let second_point = second_meridian
            .curve
            .point_at(&second_parameter.clone().into())?;
        let first_point = first_point
            .coordinates()
            .ok_or(GeometryError::UnrepresentableParameter)?;
        let second_point = second_point
            .coordinates()
            .ok_or(GeometryError::UnrepresentableParameter)?;
        if decided_order(compare_reals(
            first_point.x(),
            second_point.x(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Equal
            || decided_order(compare_reals(
                first_point.y(),
                second_point.y(),
                crate::STRICT_PREDICATES,
            ))? != Ordering::Equal
        {
            return Err(GeometryError::UnsupportedIntersection);
        }
        for (radius, height) in &locations {
            if decided_order(compare_reals(
                radius,
                first_point.x(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Equal
                && decided_order(compare_reals(
                    height,
                    first_point.y(),
                    crate::STRICT_PREDICATES,
                ))? == Ordering::Equal
            {
                return Err(GeometryError::UnsupportedIntersection);
            }
        }
        locations.push((first_point.x().clone(), first_point.y().clone()));
        let center = first.axis_origin.clone() + first.axis.clone() * first_point.y().clone();
        let curve = Curve3::circle_arc(
            center,
            first_meridian.radial_direction.clone(),
            first.axis.cross(&first_meridian.radial_direction),
            first_point.x().clone(),
            Real::zero(),
            Real::tau(),
        )?;
        if retain_pcurves {
            let domain = curve.domain().clone();
            retained.push(SurfaceIntersectionCurve::new(
                curve,
                SurfaceIntersectionPcurve::tensor_iso_v(domain.clone(), first_parameter),
                angular_iso_v_pcurve(domain, second_parameter, frames_mirrored),
            ));
        } else {
            circles.push(curve);
        }
    }
    if retain_pcurves {
        Ok(match retained.len() {
            1 => SurfaceSurfaceIntersection::Curve(Box::new(
                retained.pop().expect("one revolution/revolution circle"),
            )),
            _ => SurfaceSurfaceIntersection::Curves(retained),
        })
    } else {
        Ok(match circles.len() {
            1 => SurfaceSurfaceIntersection::Circle(
                circles.pop().expect("one revolution/revolution circle"),
            ),
            _ => SurfaceSurfaceIntersection::Circles(circles),
        })
    }
}

/// Try native NURBS sections first. If a selected point or parameter lacks a
/// scalar view on a single span, retain its polynomial branch in the knot chart.
fn intersect_plane_nurbs_surface(
    plane: &PlaneSurface,
    surface: &NurbsSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    match intersect_plane_native_nurbs(plane, surface) {
        Err(
            original @ (GeometryError::UnrepresentablePoint
            | GeometryError::UnrepresentableParameter),
        ) if surface.is_single_span() => match plane_tensor::intersect_nurbs_span(plane, surface) {
            Err(GeometryError::UnsupportedIntersection) => Err(original),
            result => result,
        },
        result => result,
    }
}

/// Section translated and projective bilinear spline patches using their native profiles.
fn intersect_plane_native_nurbs(
    plane: &PlaneSurface,
    surface: &NurbsSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    if surface.u_degree == 1
        && let Some(direction) =
            linear_tensor_u_direction(&surface.control_points, &surface.weights)?
    {
        let profile_controls = surface
            .control_points
            .iter()
            .map(|row| row[0].clone())
            .collect::<Vec<_>>();
        let profile_weights = surface
            .weights
            .iter()
            .map(|row| row[0].clone())
            .collect::<Vec<_>>();
        let profile = Curve3::nurbs(
            surface.v_degree,
            profile_controls.clone(),
            profile_weights,
            surface.v_knots.clone(),
        )?;
        match intersect_plane_linear_tensor_graph(
            plane,
            profile,
            &profile_controls,
            direction,
            TensorAxis::V,
            Some(surface),
        ) {
            Ok(intersection) => return Ok(intersection),
            Err(GeometryError::UnsupportedIntersection) => {}
            Err(error) => return Err(error),
        }
    }
    if surface.v_degree == 1
        && let Some(direction) =
            linear_tensor_v_direction(&surface.control_points, &surface.weights)?
    {
        let profile = Curve3::nurbs(
            surface.u_degree,
            surface.control_points[0].clone(),
            surface.weights[0].clone(),
            surface.u_knots.clone(),
        )?;
        return intersect_plane_v_linear_tensor_iso(
            plane,
            profile,
            &surface.control_points[0],
            direction,
            Some(surface),
        );
    }
    intersect_plane_projective_bilinear_nurbs(plane, surface)
}

/// Section a single degree-one span in each axis as a unit bilinear patch.
/// Map all tensor traces, including those alongside points, back to the native
/// knot rectangle. Spatial points and the plane chart are already in place.
fn intersect_plane_projective_bilinear_nurbs(
    plane: &PlaneSurface,
    surface: &NurbsSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    if surface.u_degree != 1
        || surface.v_degree != 1
        || surface.control_points.len() != 2
        || surface.weights.len() != 2
        || surface
            .control_points
            .iter()
            .zip(&surface.weights)
            .any(|(points, weights)| points.len() != 2 || weights.len() != 2)
    {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let bezier = RationalBezierSurface {
        control_points: surface.control_points.clone(),
        weights: surface.weights.clone(),
        homogeneous_controls: OnceLock::new(),
    };
    let intersection = intersect_plane_rational_bilinear(plane, &bezier)?;
    let u_start = surface.u_knots[surface.u_degree].clone();
    let u_span = &surface.u_knots[surface.control_points[0].len()] - &u_start;
    let v_start = surface.v_knots[surface.v_degree].clone();
    let v_span = &surface.v_knots[surface.control_points.len()] - &v_start;
    let remap = |mut section: SurfaceIntersectionCurve| -> GeometryResult<_> {
        section.second_pcurve =
            remap_unit_tensor_pcurve(section.second_pcurve, &u_start, &u_span, &v_start, &v_span)?;
        Ok(section)
    };
    Ok(match intersection {
        SurfaceSurfaceIntersection::Curve(section) => {
            SurfaceSurfaceIntersection::Curve(Box::new(remap(*section)?))
        }
        SurfaceSurfaceIntersection::Curves(sections) => SurfaceSurfaceIntersection::Curves(
            sections
                .into_iter()
                .map(remap)
                .collect::<GeometryResult<Vec<_>>>()?,
        ),
        SurfaceSurfaceIntersection::Components(mut parts) => {
            parts.surface_curves = parts
                .surface_curves
                .into_iter()
                .map(remap)
                .collect::<GeometryResult<Vec<_>>>()?;
            SurfaceSurfaceIntersection::Components(parts)
        }
        other => other,
    })
}

/// Send each retained line or rational graph to the authored knot intervals.
/// Apply translation times the homogeneous weight to each numerator. Preserve
/// the spatial correspondence and reject other mapping or curve families.
fn remap_unit_tensor_pcurve(
    pcurve: SurfaceIntersectionPcurve,
    u_start: &Real,
    u_span: &Real,
    v_start: &Real,
    v_span: &Real,
) -> GeometryResult<SurfaceIntersectionPcurve> {
    let SurfaceIntersectionPcurve {
        domain,
        source_scale,
        source_offset,
        mapping,
    } = pcurve;
    let SurfaceIntersectionPcurveMapping::RetainedCurve { curve } = mapping else {
        return Err(GeometryError::UnsupportedIntersection);
    };
    let map = |point: &CurvePoint2| {
        CurvePoint2::new(u_start + u_span * point.x(), v_start + v_span * point.y())
    };
    let curve = match curve.geometry() {
        Some(CurveGeometry2::Line(line)) => {
            Curve2::from(LineSeg2::try_new(map(line.start()), map(line.end()))?)
        }
        Some(CurveGeometry2::RationalBezier(curve)) => {
            let controls = curve
                .homogeneous_controls()
                .iter()
                .map(|control| {
                    hypercurve::HomogeneousControl2::new(
                        u_start * control.weight() + u_span * control.x(),
                        v_start * control.weight() + v_span * control.y(),
                        control.weight().clone(),
                    )
                })
                .collect();
            let Classification::Decided(curve) =
                crate::error::classified(RationalBezier2::from_homogeneous_controls(controls))?
            else {
                return Err(GeometryError::UnsupportedIntersection);
            };
            Curve2::from(curve)
        }
        _ => return Err(GeometryError::UnsupportedIntersection),
    };
    Ok(SurfaceIntersectionPcurve {
        domain,
        source_scale,
        source_offset,
        mapping: SurfaceIntersectionPcurveMapping::RetainedCurve { curve },
    })
}

/// Return a common nonzero translation between two equally weighted columns.
/// A decided shape or ruling mismatch declines the specialization.
pub(crate) fn linear_tensor_u_direction(
    control_points: &[Vec<Point3>],
    weights: &[Vec<Real>],
) -> GeometryResult<Option<Vector3>> {
    if control_points.is_empty()
        || control_points.len() != weights.len()
        || control_points
            .iter()
            .zip(weights)
            .any(|(points, row_weights)| points.len() != 2 || row_weights.len() != 2)
    {
        return Ok(None);
    }
    for row in weights {
        if decided_order(compare_reals(&row[0], &row[1], crate::STRICT_PREDICATES))?
            != Ordering::Equal
        {
            return Ok(None);
        }
    }
    let direction = &control_points[0][1] - &control_points[0][0];
    if decided_order(compare_reals(
        &direction.norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Greater
    {
        return Ok(None);
    }
    for row in control_points {
        if !points_equal(&(row[0].clone() + direction.clone()), &row[1])? {
            return Ok(None);
        }
    }
    Ok(Some(direction))
}

/// Check for two equally weighted rows differing by one nonzero translation.
/// The caller supplies a validated rectangular net. Mismatches return `None`
/// and undecided comparisons propagate.
fn linear_tensor_v_direction(
    control_points: &[Vec<Point3>],
    weights: &[Vec<Real>],
) -> GeometryResult<Option<Vector3>> {
    if control_points.len() != 2
        || weights.len() != 2
        || control_points[0].len() != control_points[1].len()
        || weights[0].len() != weights[1].len()
    {
        return Ok(None);
    }
    for (first, second) in weights[0].iter().zip(&weights[1]) {
        if decided_order(compare_reals(first, second, crate::STRICT_PREDICATES))? != Ordering::Equal
        {
            return Ok(None);
        }
    }
    let direction = &control_points[1][0] - &control_points[0][0];
    if decided_order(compare_reals(
        &direction.norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Greater
    {
        return Ok(None);
    }
    for (first, second) in control_points[0].iter().zip(&control_points[1]) {
        if !points_equal(&(first.clone() + direction.clone()), second)? {
            return Ok(None);
        }
    }
    Ok(Some(direction))
}

/// Map the unit ruling fraction to the other parameter axis of the source patch.
/// Bézier rulings use the unit interval and NURBS rulings span the native knots.
fn ruling_chart(spline: Option<&NurbsSurface>, profile_axis: TensorAxis) -> (Real, Real) {
    let Some(surface) = spline else {
        return (Real::one(), Real::zero());
    };
    let (_, ruling_axis) = profile_axis.exchange_if_v(TensorAxis::U, TensorAxis::V);
    let (knots, spans) = surface.knot_spans(ruling_axis);
    (
        &knots[spans.end] - &knots[spans.start],
        knots[spans.start].clone(),
    )
}

/// Section a patch whose rulings are translates of one direction. A plane
/// parallel to that direction selects whole rulings through profile contacts.
/// Otherwise project the profile along the direction and clip the resulting
/// graph to the patch's coefficient interval.
fn intersect_plane_linear_tensor_graph(
    plane: &PlaneSurface,
    profile: Curve3,
    profile_controls: &[Point3],
    direction: Vector3,
    profile_axis: TensorAxis,
    spline: Option<&NurbsSurface>,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let (coefficient_scale, coefficient_offset) = ruling_chart(spline, profile_axis);
    let normal = plane.u.cross(&plane.v);
    let signed_plane_value = |point: &Point3| normal.dot(&(point - &plane.origin));
    let values = profile_controls
        .iter()
        .map(signed_plane_value)
        .collect::<Vec<_>>();
    let denominator = normal.dot(&direction);
    if decided_order(compare_reals(
        &denominator,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal
    {
        if curve_is_strictly_on_one_plane_side(&profile, &signed_plane_value)? {
            return Ok(SurfaceSurfaceIntersection::None);
        }
        let plane_surface = Surface::plane(plane.origin.clone(), plane.u.clone(), plane.v.clone())?;
        return match plane_surface.intersect_curve(&profile)? {
            CurveSurfaceIntersection::None => Ok(SurfaceSurfaceIntersection::None),
            CurveSurfaceIntersection::Contained => Ok(
                SurfaceSurfaceIntersection::ContainedSurface(SurfaceIntersectionOperand::Second),
            ),
            CurveSurfaceIntersection::Overlap(_) | CurveSurfaceIntersection::Components(_) => {
                Err(GeometryError::UnsupportedIntersection)
            }
            CurveSurfaceIntersection::Points(points) => {
                let mut curves = points
                    .into_iter()
                    .map(|point| {
                        let coordinates = point.point.try_coordinates();
                        let parameter = point.parameter.try_real();
                        // The general Bézier pullback can retain this ruling as a
                        // selected branch when the direct line or iso chart cannot.
                        if profile.kind() == Curve3Kind::RationalBezier
                            && (coordinates.is_none() || parameter.is_none())
                        {
                            return Err(GeometryError::UnsupportedIntersection);
                        }
                        if (coordinates.is_none() || parameter.is_none())
                            && let Some(surface) = spline
                            && !surface.is_single_span()
                            && let Some(section) = plane_tensor::selected_nurbs_ruling(
                                plane,
                                surface,
                                profile_axis,
                                &point.parameter,
                            )?
                        {
                            return Ok(section);
                        }
                        let coordinates = coordinates.ok_or(GeometryError::UnrepresentablePoint)?;
                        let parameter = parameter.ok_or(GeometryError::UnrepresentableParameter)?;
                        let curve = Curve3::line(
                            coordinates.clone(),
                            coordinates.clone() + direction.clone(),
                        )?;
                        let mut section = SurfaceIntersectionCurve::new(
                            curve.clone(),
                            SurfaceIntersectionPcurve::plane_projection(curve.clone(), plane),
                            SurfaceIntersectionPcurve::tensor_iso(
                                curve.domain().clone(),
                                parameter.clone(),
                                profile_axis,
                                coefficient_scale.clone(),
                                coefficient_offset.clone(),
                            ),
                        );
                        section.polynomial_contact_exponent =
                            curve_plane::ruling_contact_exponent(&profile, &normal, &point)?;
                        Ok(section)
                    })
                    .collect::<GeometryResult<Vec<_>>>()?;
                Ok(match curves.as_mut_slice() {
                    [curve] => SurfaceSurfaceIntersection::Curve(Box::new(curve.clone())),
                    _ => SurfaceSurfaceIntersection::Curves(curves),
                })
            }
        };
    }

    let coefficients = values
        .into_iter()
        .map(|value| ((-value) / &denominator).map_err(GeometryError::Numeric))
        .collect::<GeometryResult<Vec<_>>>()?;
    let coefficient_orders = coefficients
        .iter()
        .map(|coefficient| {
            Ok((
                decided_order(compare_reals(
                    coefficient,
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))?,
                decided_order(compare_reals(
                    coefficient,
                    &Real::one(),
                    crate::STRICT_PREDICATES,
                ))?,
            ))
        })
        .collect::<GeometryResult<Vec<_>>>()?;
    if coefficient_orders
        .iter()
        .all(|(zero, _)| *zero == Ordering::Less)
        || coefficient_orders
            .iter()
            .all(|(_, one)| *one == Ordering::Greater)
    {
        return Ok(SurfaceSurfaceIntersection::None);
    }
    let complete = coefficient_orders.iter().all(|(zero, one)| {
        matches!(zero, Ordering::Equal | Ordering::Greater)
            && matches!(one, Ordering::Equal | Ordering::Less)
    });

    let curve =
        project_curve_onto_plane_along_direction(&profile, plane, &direction, &denominator)?;
    let mut section = SurfaceIntersectionCurve::new(
        curve.clone(),
        SurfaceIntersectionPcurve::plane_projection(curve, plane),
        SurfaceIntersectionPcurve::linear_plane_section(
            profile,
            plane,
            denominator,
            profile_axis,
            coefficient_scale,
            coefficient_offset,
        ),
    );
    // The derivative in the ruling coordinate is the nonzero plane-direction pairing.
    section.polynomial_contact_exponent = Some(1);
    if complete {
        return Ok(SurfaceSurfaceIntersection::Curve(Box::new(section)));
    }
    clip_linear_tensor_section(&section, plane, &direction, &coefficient_orders)
}

/// Exclude roots span by span using strict endpoint signs and compatible
/// weak interior signs for positive-weight controls. Different spans may
/// use different sign tests. Unsupported families decline the shortcut.
fn curve_is_strictly_on_one_plane_side(
    curve: &Curve3,
    signed_plane_value: &impl Fn(&Point3) -> Real,
) -> GeometryResult<bool> {
    let controls_are_strictly_one_sided = |controls: &[Point3]| -> GeometryResult<bool> {
        let orders = controls
            .iter()
            .map(|point| {
                decided_order(compare_reals(
                    &signed_plane_value(point),
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))
            })
            .collect::<GeometryResult<Vec<_>>>()?;
        let endpoints_are = |side| orders.first() == Some(&side) && orders.last() == Some(&side);
        Ok((endpoints_are(Ordering::Greater)
            && orders
                .iter()
                .all(|order| matches!(order, Ordering::Greater | Ordering::Equal)))
            || (endpoints_are(Ordering::Less)
                && orders
                    .iter()
                    .all(|order| matches!(order, Ordering::Less | Ordering::Equal))))
    };

    match &curve.data.geometry {
        CurveGeometry3::Line(line) => {
            controls_are_strictly_one_sided(&[line.start.clone(), line.end.clone()])
        }
        CurveGeometry3::RationalBezier(curve) => {
            controls_are_strictly_one_sided(&curve.control_points)
        }
        CurveGeometry3::Nurbs(curve) => {
            for (span, _) in decompose_nurbs_into_bezier_segments(curve)? {
                let CurveGeometry3::RationalBezier(span) = &span.data.geometry else {
                    unreachable!("NURBS decomposition produces rational Bézier spans");
                };
                if !controls_are_strictly_one_sided(&span.control_points)? {
                    return Ok(false);
                }
            }
            Ok(true)
        }
        CurveGeometry3::CircleArc(_)
        | CurveGeometry3::EllipseArc(_)
        | CurveGeometry3::AffineImage(_)
        | CurveGeometry3::Rotation(_)
        | CurveGeometry3::Translation(_)
        | CurveGeometry3::TensorImage(_)
        | CurveGeometry3::PlanarImage(_) => Ok(false),
    }
}

/// Clip the materialized graph in the native parameter rectangle. The
/// planar trim keeps only positive-length intervals, so check for isolated
/// boundary visits separately before publishing the spatial section.
/// Missing scalar cuts still block interval restriction.
fn clip_linear_tensor_section(
    section: &SurfaceIntersectionCurve,
    plane: &PlaneSurface,
    direction: &Vector3,
    coefficient_orders: &[(Ordering, Ordering)],
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let SurfaceIntersectionPcurveMapping::LinearPlaneSection {
        profile,
        profile_axis,
        coefficient_offset,
        coefficient_scale,
        ..
    } = &section.second_pcurve.mapping
    else {
        unreachable!("clipping a translated profile requires its original graph")
    };
    let profile_start = section.curve.domain().represented_start()?;
    let profile_end = section.curve.domain().represented_end()?;
    let region = tensor_parameter_region(
        *profile_axis,
        profile_start,
        profile_end,
        coefficient_offset,
        &(coefficient_offset + coefficient_scale),
    )?;
    let materialized = section.second_pcurve.materialize()?;
    let trimmed = materialized
        .curve()
        .trim_inside_region_with_parameters(&region)?;
    let mut intervals: Vec<(Real, Real)> = Vec::with_capacity(trimmed.len());
    for fragment in trimmed {
        let Some((pcurve_start, pcurve_end)) = fragment.represented_parameter_range() else {
            return Err(GeometryError::UnrepresentableParameter);
        };
        let spatial_start = materialized
            .spatial_parameter_at(&pcurve_start.into())?
            .try_real()
            .cloned()
            .ok_or(GeometryError::UnrepresentableParameter)?;
        let spatial_end = materialized
            .spatial_parameter_at(&pcurve_end.into())?
            .try_real()
            .cloned()
            .ok_or(GeometryError::UnrepresentableParameter)?;
        if let Some((_, previous_end)) = intervals.last_mut()
            && decided_order(compare_reals(
                previous_end,
                &spatial_start,
                crate::STRICT_PREDICATES,
            ))? == Ordering::Equal
        {
            *previous_end = spatial_end;
        } else {
            intervals.push((spatial_start, spatial_end));
        }
    }
    let fragments = intervals
        .iter()
        .map(|(start, end)| section.subcurve(start, end))
        .collect::<GeometryResult<Vec<_>>>()?;

    let mut points = Vec::new();
    for upper in [false, true] {
        if !may_have_isolated_ruling_contact(coefficient_orders, upper) {
            continue;
        }
        // P(t) + r D lies in the plane at r = 0 or 1 precisely when
        // P(t) lies in the plane translated by −r D. Keep the original
        // profile chart even if restricting a fragment rebased its domain.
        let origin = if upper {
            plane.origin.clone() - direction.clone()
        } else {
            plane.origin.clone()
        };
        let boundary = Surface::plane(origin, plane.u.clone(), plane.v.clone())?;
        let contacts = match boundary.intersect_curve(profile)? {
            CurveSurfaceIntersection::Points(contacts) => contacts,
            CurveSurfaceIntersection::Components(parts) => parts.points,
            CurveSurfaceIntersection::None
            | CurveSurfaceIntersection::Overlap(_)
            | CurveSurfaceIntersection::Contained => continue,
        };
        'contact: for contact in contacts {
            let t = contact.parameter;
            for (start, end) in &intervals {
                if t.compare(&start.clone().into())? != Ordering::Less
                    && t.compare(&end.clone().into())? != Ordering::Greater
                {
                    continue 'contact;
                }
            }
            // A folded profile can return to the same spatial point at
            // another parameter, on a retained trace or at another contact.
            let point = section.curve.point_at(&t)?;
            for fragment in &fragments {
                if !matches!(
                    fragment.curve.parameters_of(point.clone())?,
                    CurveParameterLocation::None
                ) {
                    continue 'contact;
                }
            }
            for previous in &points {
                if point.coincides_with(previous)? {
                    continue 'contact;
                }
            }
            points.push(point);
        }
    }
    if fragments.is_empty() && points.is_empty() {
        // Preserve the general pullback fallback for an empty trim.
        return Err(GeometryError::UnsupportedIntersection);
    }
    Ok(SurfaceSurfaceIntersection::from_points_and_traces(
        points, fragments,
    ))
}

/// A clamped endpoint on the boundary can be isolated if the control
/// hull reaches outside. For an interior touch, moving the boundary
/// slightly outward would produce at least two crossings, even at a
/// spline knot. Controls on the old boundary then lie inside. With
/// positive weights the variation-diminishing property requires at least
/// two transitions between outside and inside controls in this order.
fn may_have_isolated_ruling_contact(orders: &[(Ordering, Ordering)], upper: bool) -> bool {
    let outside = if upper {
        Ordering::Greater
    } else {
        Ordering::Less
    };
    let sign = |&(low, high): &(Ordering, Ordering)| if upper { high } else { low };
    let exterior = |pair| sign(pair) == outside;
    if orders.first().map(sign) == Some(Ordering::Equal)
        || orders.last().map(sign) == Some(Ordering::Equal)
    {
        return orders.iter().any(exterior);
    }
    orders
        .windows(2)
        .filter(|pair| exterior(&pair[0]) != exterior(&pair[1]))
        .nth(1)
        .is_some()
}

/// Construct the closed material rectangle in UV order for the input
/// profile and ruling intervals. Degenerate or invalid contours fail.
fn tensor_parameter_region(
    profile_axis: TensorAxis,
    profile_start: &Real,
    profile_end: &Real,
    coefficient_start: &Real,
    coefficient_end: &Real,
) -> GeometryResult<CurveRegion2> {
    let points = match profile_axis {
        TensorAxis::U => [
            CurvePoint2::new(profile_start.clone(), coefficient_start.clone()),
            CurvePoint2::new(profile_end.clone(), coefficient_start.clone()),
            CurvePoint2::new(profile_end.clone(), coefficient_end.clone()),
            CurvePoint2::new(profile_start.clone(), coefficient_end.clone()),
        ],
        TensorAxis::V => [
            CurvePoint2::new(coefficient_start.clone(), profile_start.clone()),
            CurvePoint2::new(coefficient_end.clone(), profile_start.clone()),
            CurvePoint2::new(coefficient_end.clone(), profile_end.clone()),
            CurvePoint2::new(coefficient_start.clone(), profile_end.clone()),
        ],
    };
    let contour = Contour2::try_new(
        (0..points.len())
            .map(|index| {
                LineSeg2::try_new(
                    points[index].clone(),
                    points[(index + 1) % points.len()].clone(),
                )
                .map(Segment2::Line)
            })
            .collect::<Result<Vec<_>, _>>()?,
    )?;
    Ok(CurveRegion2::try_from_native_material_contours(vec![
        contour,
    ])?)
}

/// Apply the affine projection along the supplied ruling using its
/// nonzero dot product with the plane normal as denominator. Propagate
/// division and curve transport failures.
fn project_curve_onto_plane_along_direction(
    curve: &Curve3,
    plane: &PlaneSurface,
    direction: &Vector3,
    denominator: &Real,
) -> GeometryResult<Curve3> {
    let normal = plane.u.cross(&plane.v);
    let constant = normal.dot(&Vector3::from(plane.origin.clone()));
    let ratio = |row: usize, column: usize| {
        ((&direction.0[row] * &normal.0[column]) / denominator).map_err(GeometryError::Numeric)
    };
    let translation = |row: usize| {
        ((&direction.0[row] * &constant) / denominator).map_err(GeometryError::Numeric)
    };
    let projection = Matrix4::from_row_major([
        Real::one() - ratio(0, 0)?,
        -ratio(0, 1)?,
        -ratio(0, 2)?,
        translation(0)?,
        -ratio(1, 0)?,
        Real::one() - ratio(1, 1)?,
        -ratio(1, 2)?,
        translation(1)?,
        -ratio(2, 0)?,
        -ratio(2, 1)?,
        Real::one() - ratio(2, 2)?,
        translation(2)?,
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::one(),
    ]);
    curve.transformed(&projection)
}

/// For a constant-height profile, solve for a single translated copy
/// within the closed ruling range. Parallel rulings give containment at
/// zero height and separation otherwise. A varying height needs the full
/// parameter graph. The returned iso-curve uses the native v coordinate.
fn intersect_plane_v_linear_tensor_iso(
    plane: &PlaneSurface,
    profile: Curve3,
    profile_controls: &[Point3],
    direction: Vector3,
    spline: Option<&NurbsSurface>,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let normal = plane.u.cross(&plane.v);
    let plane_value = |point: &Point3| normal.dot(&(point - &plane.origin));
    let offset = plane_value(&profile_controls[0]);
    for control in profile_controls.iter().skip(1) {
        if decided_order(compare_reals(
            &plane_value(control),
            &offset,
            crate::STRICT_PREDICATES,
        ))? != Ordering::Equal
        {
            return intersect_plane_linear_tensor_graph(
                plane,
                profile,
                profile_controls,
                direction,
                TensorAxis::U,
                spline,
            );
        }
    }
    let denominator = normal.dot(&direction);
    if decided_order(compare_reals(
        &denominator,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal
    {
        return if decided_order(compare_reals(
            &offset,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? == Ordering::Equal
        {
            Ok(SurfaceSurfaceIntersection::ContainedSurface(
                SurfaceIntersectionOperand::Second,
            ))
        } else {
            Ok(SurfaceSurfaceIntersection::None)
        };
    }
    let normalized_fraction = ((-offset) / denominator).map_err(GeometryError::Numeric)?;
    if decided_order(compare_reals(
        &normalized_fraction,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Less
        || decided_order(compare_reals(
            &normalized_fraction,
            &Real::one(),
            crate::STRICT_PREDICATES,
        ))? == Ordering::Greater
    {
        return Ok(SurfaceSurfaceIntersection::None);
    }
    let translated = profile.transformed(&Matrix4::affine_translation([
        direction.0[0].clone() * &normalized_fraction,
        direction.0[1].clone() * &normalized_fraction,
        direction.0[2].clone() * &normalized_fraction,
    ]))?;
    let (coefficient_scale, coefficient_offset) = ruling_chart(spline, TensorAxis::U);
    let surface_parameter = coefficient_offset + coefficient_scale * normalized_fraction;
    let mut section = SurfaceIntersectionCurve::new(
        translated.clone(),
        SurfaceIntersectionPcurve::plane_projection(translated, plane),
        SurfaceIntersectionPcurve::tensor_iso_v(profile.domain().clone(), surface_parameter),
    );
    section.polynomial_contact_exponent = Some(1);
    Ok(SurfaceSurfaceIntersection::Curve(Box::new(section)))
}

/// Compare squared plane distance to squared radius before projecting
/// the center. Tangency gives a point. A secant normal to the polar axis
/// keeps the sphere latitude and the plane projection. Other secants give
/// a spatial circle with its first radial direction along the plane u axis.
fn intersect_plane_sphere(
    plane: &PlaneSurface,
    sphere: &SphereSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let normal = plane.u.cross(&plane.v);
    let normal_squared = normal.norm_squared();
    let axial = decided_order(compare_reals(
        &normal.cross(&sphere.frame.z).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal;
    let separation = normal.dot(&(&sphere.center - &plane.origin));
    let distance_squared =
        ((&separation * &separation) / &normal_squared).map_err(GeometryError::Numeric)?;
    let radius_squared = &sphere.radius * &sphere.radius;
    match decided_order(compare_reals(
        &distance_squared,
        &radius_squared,
        crate::STRICT_PREDICATES,
    ))? {
        Ordering::Greater => Ok(SurfaceSurfaceIntersection::None),
        Ordering::Equal | Ordering::Less => {
            let projection_scale =
                (&separation / &normal_squared).map_err(GeometryError::Numeric)?;
            let center = sphere.center.clone() - normal.clone() * projection_scale;
            if decided_order(compare_reals(
                &distance_squared,
                &radius_squared,
                crate::STRICT_PREDICATES,
            ))? == Ordering::Equal
            {
                return Ok(SurfaceSurfaceIntersection::Point(Box::new((center).into())));
            }
            let radius = (radius_squared - distance_squared)
                .sqrt()
                .map_err(GeometryError::Numeric)?;
            if axial {
                let height = ((-&separation) / normal.dot(&sphere.frame.z))
                    .map_err(GeometryError::Numeric)?;
                let center = sphere.center.clone() + sphere.frame.z.clone() * &height;
                let curve = Curve3::circle_arc(
                    center,
                    sphere.frame.x.clone(),
                    sphere.frame.y.clone(),
                    radius,
                    Real::zero(),
                    Real::tau(),
                )?;
                let latitude = (height / &sphere.radius)
                    .map_err(GeometryError::Numeric)?
                    .asin()
                    .map_err(GeometryError::Numeric)?;
                let domain = curve.domain().clone();
                return Ok(SurfaceSurfaceIntersection::Curve(Box::new(
                    SurfaceIntersectionCurve::new(
                        curve.clone(),
                        SurfaceIntersectionPcurve::plane_projection(curve, plane),
                        SurfaceIntersectionPcurve::tensor_iso_v(domain, latitude),
                    ),
                )));
            }
            let unit_normal = normal.normalize().map_err(GeometryError::Numeric)?;
            let x = plane.u.normalize().map_err(GeometryError::Numeric)?;
            let y = unit_normal.cross(&x);
            Ok(SurfaceSurfaceIntersection::Circle(Curve3::circle_arc(
                center,
                x,
                y,
                radius,
                Real::zero(),
                Real::from(2) * Real::pi(),
            )?))
        }
    }
}

/// Classify by the axis component of the plane normal. A normal parallel
/// to the axis yields a constant-height circle with both charts. An oblique
/// cut stretches one diameter into the major axis of a spatial ellipse.
/// For a plane parallel to the rulings, compare the squared distance to
/// the axis with the squared radius to select zero, one or two generators.
fn intersect_plane_cylinder(
    plane: &PlaneSurface,
    cylinder: &CylinderSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let normal = plane.u.cross(&plane.v);
    let normal_squared = normal.norm_squared();
    let axis_cross_normal = cylinder.frame.z.cross(&normal);
    if decided_order(compare_reals(
        &axis_cross_normal.norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal
    {
        let denominator = normal.dot(&cylinder.frame.z);
        let numerator = normal.dot(&(&plane.origin - &cylinder.origin));
        let axial_parameter = (numerator / denominator).map_err(GeometryError::Numeric)?;
        let center = cylinder.origin.clone() + cylinder.frame.z.clone() * axial_parameter.clone();
        let curve = Curve3::circle_arc(
            center,
            cylinder.frame.x.clone(),
            cylinder.frame.y.clone(),
            cylinder.radius.clone(),
            Real::zero(),
            Real::from(2) * Real::pi(),
        )?;
        let domain = curve.domain().clone();
        return Ok(SurfaceSurfaceIntersection::Curve(Box::new(
            SurfaceIntersectionCurve::new(
                curve.clone(),
                SurfaceIntersectionPcurve::plane_projection(curve, plane),
                SurfaceIntersectionPcurve::tensor_iso_v(domain, axial_parameter),
            ),
        )));
    }

    let axis_dot_normal = cylinder.frame.z.dot(&normal);
    if decided_order(compare_reals(
        &axis_dot_normal,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        let separation = normal.dot(&(&plane.origin - &cylinder.origin));
        let axial_center = (separation / &axis_dot_normal).map_err(GeometryError::Numeric)?;
        let center = cylinder.origin.clone() + cylinder.frame.z.clone() * axial_center;
        let radial_normal = normal.clone() - cylinder.frame.z.clone() * axis_dot_normal.clone();
        let radial_normal_length = radial_normal
            .norm_squared()
            .sqrt()
            .map_err(GeometryError::Numeric)?;
        let radial_parallel =
            (radial_normal / &radial_normal_length).map_err(GeometryError::Numeric)?;
        let radial_perpendicular = cylinder.frame.z.cross(&radial_parallel);
        let slope = (&radial_normal_length / &axis_dot_normal).map_err(GeometryError::Numeric)?;
        let sloped_axis = radial_parallel - cylinder.frame.z.clone() * slope;
        let sloped_length = sloped_axis
            .norm_squared()
            .sqrt()
            .map_err(GeometryError::Numeric)?;
        let sloped_direction = (sloped_axis / &sloped_length).map_err(GeometryError::Numeric)?;
        return Ok(SurfaceSurfaceIntersection::Ellipse(Curve3::ellipse_arc(
            center,
            radial_perpendicular,
            sloped_direction,
            cylinder.radius.clone(),
            cylinder.radius.clone() * sloped_length,
            Real::zero(),
            Real::from(2) * Real::pi(),
        )?));
    }
    let separation = normal.dot(&(&plane.origin - &cylinder.origin));
    let distance_squared =
        ((&separation * &separation) / &normal_squared).map_err(GeometryError::Numeric)?;
    let radius_squared = &cylinder.radius * &cylinder.radius;
    match decided_order(compare_reals(
        &distance_squared,
        &radius_squared,
        crate::STRICT_PREDICATES,
    ))? {
        Ordering::Greater => Ok(SurfaceSurfaceIntersection::None),
        Ordering::Equal | Ordering::Less => {
            let projection_scale =
                (separation / &normal_squared).map_err(GeometryError::Numeric)?;
            let radial_projection = normal.clone() * projection_scale;
            let line_offset_squared = &radius_squared - &distance_squared;
            let tangent = cylinder
                .frame
                .z
                .cross(&normal)
                .normalize()
                .map_err(GeometryError::Numeric)?;
            if decided_order(compare_reals(
                &line_offset_squared,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Equal
            {
                return Ok(SurfaceSurfaceIntersection::Line(Box::new(
                    SurfaceIntersectionLine {
                        point: cylinder.origin.clone() + radial_projection,
                        direction: cylinder.frame.z.clone(),
                    },
                )));
            }
            let line_offset = line_offset_squared.sqrt().map_err(GeometryError::Numeric)?;
            Ok(SurfaceSurfaceIntersection::Lines(vec![
                SurfaceIntersectionLine {
                    point: cylinder.origin.clone()
                        + radial_projection.clone()
                        + tangent.clone() * &line_offset,
                    direction: cylinder.frame.z.clone(),
                },
                SurfaceIntersectionLine {
                    point: cylinder.origin.clone() + radial_projection - tangent * line_offset,
                    direction: cylinder.frame.z.clone(),
                },
            ]))
        }
    }
}

/// Cut the nonnegative nappe. Perpendicular cuts below, at and above
/// the apex give no contact, the apex and a charted circle respectively.
/// A plane containing the axis yields two generators with affine plane
/// and cone charts starting at zero slant. Other cuts are unsupported.
fn intersect_plane_cone(
    plane: &PlaneSurface,
    cone: &ConeSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let normal = plane.u.cross(&plane.v);
    let axis_cross_normal = decided_order(compare_reals(
        &cone.frame.z.cross(&normal).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))?;
    if axis_cross_normal != Ordering::Equal {
        let axis_dot_normal = cone.frame.z.dot(&normal);
        let apex_separation = normal.dot(&(&cone.apex - &plane.origin));
        if decided_order(compare_reals(
            &axis_dot_normal,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Equal
            || decided_order(compare_reals(
                &apex_separation,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? != Ordering::Equal
        {
            return Err(GeometryError::UnsupportedIntersection);
        }
        let radial = normal
            .cross(&cone.frame.z)
            .normalize()
            .map_err(GeometryError::Numeric)?;
        let sine = cone.semi_angle.clone().sin();
        let cosine = cone.semi_angle.clone().cos();
        let ray = |radial: Vector3| -> GeometryResult<SurfaceIntersectionRay> {
            let direction = radial.clone() * &sine + cone.frame.z.clone() * &cosine;
            let plane_origin =
                project_point_to_plane_frame(&plane.origin, &plane.u, &plane.v, &cone.apex)?;
            let plane_end = project_point_to_plane_frame(
                &plane.origin,
                &plane.u,
                &plane.v,
                &(cone.apex.clone() + direction.clone()),
            )?;
            let mut u =
                AngleChart::Periodic.atan2(radial.dot(&cone.frame.y), radial.dot(&cone.frame.x))?;
            if decided_order(compare_reals(&u, &Real::zero(), crate::STRICT_PREDICATES))?
                == Ordering::Less
            {
                u += Real::tau();
            }
            Ok(SurfaceIntersectionRay::new(
                cone.apex.clone(),
                direction,
                Real::zero(),
                SurfaceIntersectionParameterRay::new(
                    plane_origin.clone(),
                    Vector2::from_xy(
                        &plane_end.x - &plane_origin.x,
                        &plane_end.y - &plane_origin.y,
                    ),
                ),
                SurfaceIntersectionParameterRay::new(Point2::new(u, Real::zero()), Vector2::y()),
            ))
        };
        return Ok(SurfaceSurfaceIntersection::Rays(vec![
            ray(radial.clone())?,
            ray(-radial)?,
        ]));
    }
    let axial_height = (normal.dot(&(&plane.origin - &cone.apex)) / normal.dot(&cone.frame.z))
        .map_err(GeometryError::Numeric)?;
    match decided_order(compare_reals(
        &axial_height,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? {
        Ordering::Less => Ok(SurfaceSurfaceIntersection::None),
        Ordering::Equal => Ok(SurfaceSurfaceIntersection::Point(Box::new(
            (cone.apex.clone()).into(),
        ))),
        Ordering::Greater => {
            let (v, radius) = cone_section_parameters(cone, &axial_height)?;
            let center = cone.apex.clone() + cone.frame.z.clone() * axial_height.clone();
            let curve = Curve3::circle_arc(
                center,
                cone.frame.x.clone(),
                cone.frame.y.clone(),
                radius,
                Real::zero(),
                Real::from(2) * Real::pi(),
            )?;
            let domain = curve.domain().clone();
            Ok(SurfaceSurfaceIntersection::Curve(Box::new(
                SurfaceIntersectionCurve::new(
                    curve.clone(),
                    SurfaceIntersectionPcurve::plane_projection(curve, plane),
                    SurfaceIntersectionPcurve::tensor_iso_v(domain, v),
                ),
            )))
        }
    }
}

/// A transverse section uses the cone's own meridian parameter and radial
/// image. Share this representation between curve and surface intersections,
/// so their witnesses compose with the authored cone pcurves.
/// Convert signed axial height to slant distance and section radius.
/// The caller selects the allowed nappe and the semi-angle has positive cosine.
fn cone_section_parameters(
    cone: &ConeSurface,
    axial_height: &Real,
) -> GeometryResult<(Real, Real)> {
    let parameter =
        (axial_height / cone.semi_angle.clone().cos()).map_err(GeometryError::Numeric)?;
    let radius = &parameter * cone.semi_angle.clone().sin();
    Ok((parameter, radius))
}

/// Section a ring torus by a plane perpendicular to its axis or through
/// that axis. The former yields zero, one or two latitude circles and the
/// latter two meridians. All retain both charts. An offset parallel to the
/// axis admits only certified outer separation or the outer tangent point.
/// Other configurations return an unsupported intersection.
fn intersect_plane_torus(
    plane: &PlaneSurface,
    torus: &TorusSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let normal = plane.u.cross(&plane.v);
    let axis_cross_normal_order = decided_order(compare_reals(
        &torus.frame.z.cross(&normal).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))?;
    if axis_cross_normal_order != Ordering::Equal {
        let axis_dot_normal = torus.frame.z.dot(&normal);
        let center_separation = normal.dot(&(&torus.center - &plane.origin));
        if decided_order(compare_reals(
            &axis_dot_normal,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Equal
        {
            return Err(GeometryError::UnsupportedIntersection);
        }
        if decided_order(compare_reals(
            &center_separation,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Equal
        {
            let distance_squared = ((&center_separation * &center_separation)
                / normal.norm_squared())
            .map_err(GeometryError::Numeric)?;
            let outer_radius = &torus.major_radius + &torus.minor_radius;
            match decided_order(compare_reals(
                &distance_squared,
                &(&outer_radius * &outer_radius),
                crate::STRICT_PREDICATES,
            ))? {
                Ordering::Greater => return Ok(SurfaceSurfaceIntersection::None),
                Ordering::Equal => {
                    let projection_scale = (center_separation / normal.norm_squared())
                        .map_err(GeometryError::Numeric)?;
                    return Ok(SurfaceSurfaceIntersection::Point(Box::new(
                        (torus.center.clone() - normal.clone() * projection_scale).into(),
                    )));
                }
                Ordering::Less => {}
            }
            return Err(GeometryError::UnsupportedIntersection);
        }

        let radial = normal
            .cross(&torus.frame.z)
            .normalize()
            .map_err(GeometryError::Numeric)?;
        let normalize_angle = |angle: Real| -> GeometryResult<Real> {
            Ok(
                if decided_order(compare_reals(
                    &angle,
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))? == Ordering::Less
                {
                    angle + Real::tau()
                } else {
                    angle
                },
            )
        };
        let section = |radial: Vector3| -> GeometryResult<SurfaceIntersectionCurve> {
            let u = normalize_angle(
                AngleChart::Periodic
                    .atan2(radial.dot(&torus.frame.y), radial.dot(&torus.frame.x))?,
            )?;
            let curve = Curve3::circle_arc(
                torus.center.clone() + radial.clone() * &torus.major_radius,
                radial,
                torus.frame.z.clone(),
                torus.minor_radius.clone(),
                Real::zero(),
                Real::tau(),
            )?;
            let domain = curve.domain().clone();
            Ok(SurfaceIntersectionCurve::new(
                curve.clone(),
                SurfaceIntersectionPcurve::plane_projection(curve, plane),
                SurfaceIntersectionPcurve::tensor_iso(
                    domain,
                    u,
                    TensorAxis::U,
                    Real::one(),
                    Real::zero(),
                ),
            ))
        };
        return Ok(SurfaceSurfaceIntersection::Curves(vec![
            section(radial.clone())?,
            section(-radial)?,
        ]));
    }
    let axial_height = (normal.dot(&(&plane.origin - &torus.center)) / normal.dot(&torus.frame.z))
        .map_err(GeometryError::Numeric)?;
    let axial_squared = &axial_height * &axial_height;
    let minor_squared = &torus.minor_radius * &torus.minor_radius;
    match decided_order(compare_reals(
        &axial_squared,
        &minor_squared,
        crate::STRICT_PREDICATES,
    ))? {
        Ordering::Greater => Ok(SurfaceSurfaceIntersection::None),
        Ordering::Equal | Ordering::Less => {
            let radial_offset = (minor_squared - axial_squared)
                .sqrt()
                .map_err(GeometryError::Numeric)?;
            let center = torus.center.clone() + torus.frame.z.clone() * axial_height.clone();
            let normalize_angle = |angle: Real| -> GeometryResult<Real> {
                Ok(
                    if decided_order(compare_reals(
                        &angle,
                        &Real::zero(),
                        crate::STRICT_PREDICATES,
                    ))? == Ordering::Less
                    {
                        angle + Real::tau()
                    } else {
                        angle
                    },
                )
            };
            let section = |radius: Real, v: Real| -> GeometryResult<SurfaceIntersectionCurve> {
                let curve = Curve3::circle_arc(
                    center.clone(),
                    torus.frame.x.clone(),
                    torus.frame.y.clone(),
                    radius,
                    Real::zero(),
                    Real::tau(),
                )?;
                let domain = curve.domain().clone();
                Ok(SurfaceIntersectionCurve::new(
                    curve.clone(),
                    SurfaceIntersectionPcurve::plane_projection(curve, plane),
                    SurfaceIntersectionPcurve::tensor_iso_v(domain, v),
                ))
            };
            if decided_order(compare_reals(
                &radial_offset,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Equal
            {
                let v = normalize_angle(AngleChart::Periodic.atan2(axial_height, radial_offset)?)?;
                return Ok(SurfaceSurfaceIntersection::Curve(Box::new(section(
                    torus.major_radius.clone(),
                    v,
                )?)));
            }
            let outer_v = normalize_angle(
                AngleChart::Periodic.atan2(axial_height.clone(), radial_offset.clone())?,
            )?;
            let inner_v =
                normalize_angle(AngleChart::Periodic.atan2(axial_height, -radial_offset.clone())?)?;
            Ok(SurfaceSurfaceIntersection::Curves(vec![
                section(&torus.major_radius + &radial_offset, outer_v)?,
                section(&torus.major_radius - radial_offset, inner_v)?,
            ]))
        }
    }
}

/// Project parallel axes into one transverse plane. Concentric equal
/// circles mean coincident cylinders. The other circle pairs lift to no
/// contact or one or two unbounded lines along the first axis. Nonparallel
/// axes belong to the atlas route. Unresolved comparisons propagate.
fn intersect_parallel_cylinders(
    first: &CylinderSurface,
    second: &CylinderSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    if decided_order(compare_reals(
        &first.frame.z.cross(&second.frame.z).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let displacement = &second.origin - &first.origin;
    let radial_displacement =
        &displacement - &(first.frame.z.clone() * displacement.dot(&first.frame.z));
    let distance_squared = radial_displacement.norm_squared();
    if decided_order(compare_reals(
        &distance_squared,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal
    {
        return if decided_order(compare_reals(
            &first.radius,
            &second.radius,
            crate::STRICT_PREDICATES,
        ))? == Ordering::Equal
        {
            Ok(SurfaceSurfaceIntersection::Coincident)
        } else {
            Ok(SurfaceSurfaceIntersection::None)
        };
    }
    let distance = distance_squared
        .clone()
        .sqrt()
        .map_err(GeometryError::Numeric)?;
    let radius_sum = &first.radius + &second.radius;
    let radius_difference = match decided_order(compare_reals(
        &first.radius,
        &second.radius,
        crate::STRICT_PREDICATES,
    ))? {
        Ordering::Less => &second.radius - &first.radius,
        Ordering::Equal | Ordering::Greater => &first.radius - &second.radius,
    };
    if decided_order(compare_reals(
        &distance,
        &radius_sum,
        crate::STRICT_PREDICATES,
    ))? == Ordering::Greater
        || decided_order(compare_reals(
            &distance,
            &radius_difference,
            crate::STRICT_PREDICATES,
        ))? == Ordering::Less
    {
        return Ok(SurfaceSurfaceIntersection::None);
    }
    let along = ((&first.radius * &first.radius - &second.radius * &second.radius
        + &distance_squared)
        / (Real::from(2) * &distance))
        .map_err(GeometryError::Numeric)?;
    let unit_displacement = (radial_displacement / &distance).map_err(GeometryError::Numeric)?;
    let base = first.origin.clone() + unit_displacement.clone() * &along;
    let height_squared = &first.radius * &first.radius - &along * &along;
    if decided_order(compare_reals(
        &height_squared,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal
    {
        return Ok(SurfaceSurfaceIntersection::Line(Box::new(
            SurfaceIntersectionLine {
                point: base,
                direction: first.frame.z.clone(),
            },
        )));
    }
    let height = height_squared.sqrt().map_err(GeometryError::Numeric)?;
    let transverse = first.frame.z.cross(&unit_displacement);
    Ok(SurfaceSurfaceIntersection::Lines(vec![
        SurfaceIntersectionLine {
            point: base.clone() + transverse.clone() * &height,
            direction: first.frame.z.clone(),
        },
        SurfaceIntersectionLine {
            point: base - transverse * height,
            direction: first.frame.z.clone(),
        },
    ]))
}

/// Require the sphere center on the cylinder axis. Compare squared radii
/// to obtain zero, one or two constant-height circles. Matching or mirrored
/// frames also retain both charts, accounting for the cylinder origin's
/// axial displacement and the sphere's own latitude sign.
fn intersect_coaxial_sphere_cylinder(
    sphere: &SphereSurface,
    cylinder: &CylinderSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let center_offset = &sphere.center - &cylinder.origin;
    let axial_offset = center_offset.dot(&cylinder.frame.z);
    let radial_offset = center_offset - cylinder.frame.z.clone() * &axial_offset;
    if decided_order(compare_reals(
        &radial_offset.norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let sphere_radius_squared = &sphere.radius * &sphere.radius;
    let cylinder_radius_squared = &cylinder.radius * &cylinder.radius;
    let frames_match = orthonormal_frames_equal(&sphere.frame, &cylinder.frame)?;
    let frames_mirrored = orthonormal_frames_mirrored(&sphere.frame, &cylinder.frame)?;
    let retain_pcurves = frames_match || frames_mirrored;
    let retained_circle = |height: Real| -> GeometryResult<SurfaceIntersectionCurve> {
        let center = sphere.center.clone() + cylinder.frame.z.clone() * &height;
        let curve = Curve3::circle_arc(
            center.clone(),
            sphere.frame.x.clone(),
            sphere.frame.y.clone(),
            cylinder.radius.clone(),
            Real::zero(),
            Real::tau(),
        )?;
        let sphere_height = (&center - &sphere.center).dot(&sphere.frame.z);
        let latitude = (sphere_height / &sphere.radius)
            .map_err(GeometryError::Numeric)?
            .asin()
            .map_err(GeometryError::Numeric)?;
        let cylinder_height = &axial_offset + height;
        let domain = curve.domain().clone();
        Ok(SurfaceIntersectionCurve::new(
            curve,
            SurfaceIntersectionPcurve::tensor_iso_v(domain.clone(), latitude),
            angular_iso_v_pcurve(domain, cylinder_height, frames_mirrored),
        ))
    };
    match decided_order(compare_reals(
        &sphere_radius_squared,
        &cylinder_radius_squared,
        crate::STRICT_PREDICATES,
    ))? {
        Ordering::Less => Ok(SurfaceSurfaceIntersection::None),
        Ordering::Equal => {
            if retain_pcurves {
                Ok(SurfaceSurfaceIntersection::Curve(Box::new(
                    retained_circle(Real::zero())?,
                )))
            } else {
                Ok(SurfaceSurfaceIntersection::Circle(Curve3::circle_arc(
                    sphere.center.clone(),
                    cylinder.frame.x.clone(),
                    cylinder.frame.y.clone(),
                    cylinder.radius.clone(),
                    Real::zero(),
                    Real::tau(),
                )?))
            }
        }
        Ordering::Greater => {
            let axial_distance = (sphere_radius_squared - cylinder_radius_squared)
                .sqrt()
                .map_err(GeometryError::Numeric)?;
            if retain_pcurves {
                return Ok(SurfaceSurfaceIntersection::Curves(vec![
                    retained_circle(axial_distance.clone())?,
                    retained_circle(-axial_distance)?,
                ]));
            }
            Ok(SurfaceSurfaceIntersection::Circles(vec![
                Curve3::circle_arc(
                    sphere.center.clone() + cylinder.frame.z.clone() * &axial_distance,
                    cylinder.frame.x.clone(),
                    cylinder.frame.y.clone(),
                    cylinder.radius.clone(),
                    Real::zero(),
                    Real::from(2) * Real::pi(),
                )?,
                Curve3::circle_arc(
                    sphere.center.clone() - cylinder.frame.z.clone() * axial_distance,
                    cylinder.frame.x.clone(),
                    cylinder.frame.y.clone(),
                    cylinder.radius.clone(),
                    Real::zero(),
                    Real::from(2) * Real::pi(),
                )?,
            ]))
        }
    }
}

/// Solve the sphere equation in cone slant distance with the sphere
/// center on the axis. Discard negative roots. Retain the apex at zero
/// even beside a positive-radius orbit. Matching or mirrored frames support
/// both sphere latitude and cone slant maps. Otherwise keep spatial circles.
fn intersect_coaxial_sphere_cone(
    sphere: &SphereSurface,
    cone: &ConeSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let center_offset = &sphere.center - &cone.apex;
    let axial_offset = center_offset.dot(&cone.frame.z);
    let radial_offset = center_offset - cone.frame.z.clone() * &axial_offset;
    if decided_order(compare_reals(
        &radial_offset.norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }

    let sine = cone.semi_angle.clone().sin();
    let cosine = cone.semi_angle.clone().cos();
    let discriminant =
        &sphere.radius * &sphere.radius - &axial_offset * &axial_offset * &sine * &sine;
    let discriminant_order = decided_order(compare_reals(
        &discriminant,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))?;
    if discriminant_order == Ordering::Less {
        return Ok(SurfaceSurfaceIntersection::None);
    }
    let root_center = &axial_offset * &cosine;
    let root_parameters = if discriminant_order == Ordering::Equal {
        vec![root_center]
    } else {
        let root_offset = discriminant.sqrt().map_err(GeometryError::Numeric)?;
        vec![&root_center - &root_offset, root_center + root_offset]
    };
    let mut has_apex = false;
    let mut slant_parameters = Vec::with_capacity(root_parameters.len());
    for parameter in root_parameters {
        match decided_order(compare_reals(
            &parameter,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? {
            Ordering::Less => {}
            Ordering::Equal => {
                has_apex = true;
            }
            Ordering::Greater => slant_parameters.push(parameter),
        }
    }
    if has_apex && slant_parameters.is_empty() {
        return Ok(SurfaceSurfaceIntersection::Point(Box::new(
            (cone.apex.clone()).into(),
        )));
    }
    if slant_parameters.is_empty() {
        return Ok(SurfaceSurfaceIntersection::None);
    }

    let frames_match = orthonormal_frames_equal(&sphere.frame, &cone.frame)?;
    let frames_mirrored = orthonormal_frames_mirrored(&sphere.frame, &cone.frame)?;
    let retain_pcurves = frames_match || frames_mirrored;
    let mut circles = Vec::with_capacity(slant_parameters.len());
    let mut retained = Vec::with_capacity(slant_parameters.len());
    for parameter in slant_parameters {
        let axial_height = &parameter * &cosine;
        let radius = &parameter * &sine;
        let center = cone.apex.clone() + cone.frame.z.clone() * &axial_height;
        let curve = Curve3::circle_arc(
            center.clone(),
            cone.frame.x.clone(),
            cone.frame.y.clone(),
            radius,
            Real::zero(),
            Real::tau(),
        )?;
        if retain_pcurves {
            let sphere_height = (&center - &sphere.center).dot(&sphere.frame.z);
            let latitude = (sphere_height / &sphere.radius)
                .map_err(GeometryError::Numeric)?
                .asin()
                .map_err(GeometryError::Numeric)?;
            let domain = curve.domain().clone();
            retained.push(SurfaceIntersectionCurve::new(
                curve,
                angular_iso_v_pcurve(domain.clone(), latitude, frames_mirrored),
                SurfaceIntersectionPcurve::tensor_iso_v(domain, parameter),
            ));
        } else {
            circles.push(curve);
        }
    }
    if has_apex {
        return Ok(SurfaceSurfaceIntersection::Components(Box::new(
            SurfaceIntersectionComponents::new(vec![cone.apex.clone().into()], circles, retained),
        )));
    }
    if retain_pcurves {
        Ok(match retained.len() {
            1 => SurfaceSurfaceIntersection::Curve(Box::new(
                retained.pop().expect("one retained sphere/cone circle"),
            )),
            _ => SurfaceSurfaceIntersection::Curves(retained),
        })
    } else {
        Ok(match circles.len() {
            1 => SurfaceSurfaceIntersection::Circle(circles.pop().expect("one sphere/cone circle")),
            _ => SurfaceSurfaceIntersection::Circles(circles),
        })
    }
}

/// The unique positive slant on a common axis is cylinder radius
/// divided by the cone's sine. Construct the orbit in the cone frame.
/// Matching or mirrored frames also give the cylinder's signed height
/// and angular correspondence. Reject displaced axes.
fn intersect_coaxial_cylinder_cone(
    cylinder: &CylinderSurface,
    cone: &ConeSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    if decided_order(compare_reals(
        &cylinder.frame.z.cross(&cone.frame.z).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let origin_offset = &cylinder.origin - &cone.apex;
    let radial_offset = &origin_offset - &(cone.frame.z.clone() * origin_offset.dot(&cone.frame.z));
    if decided_order(compare_reals(
        &radial_offset.norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }

    let sine = cone.semi_angle.clone().sin();
    let cosine = cone.semi_angle.clone().cos();
    let slant_parameter = (&cylinder.radius / &sine).map_err(GeometryError::Numeric)?;
    let axial_height = &slant_parameter * cosine;
    let center = cone.apex.clone() + cone.frame.z.clone() * axial_height;
    let curve = Curve3::circle_arc(
        center.clone(),
        cone.frame.x.clone(),
        cone.frame.y.clone(),
        cylinder.radius.clone(),
        Real::zero(),
        Real::tau(),
    )?;
    let frames_match = orthonormal_frames_equal(&cylinder.frame, &cone.frame)?;
    let frames_mirrored = orthonormal_frames_mirrored(&cylinder.frame, &cone.frame)?;
    if !frames_match && !frames_mirrored {
        return Ok(SurfaceSurfaceIntersection::Circle(curve));
    }
    let cylinder_height = (&center - &cylinder.origin).dot(&cylinder.frame.z);
    let domain = curve.domain().clone();
    Ok(SurfaceSurfaceIntersection::Curve(Box::new(
        SurfaceIntersectionCurve::new(
            curve,
            angular_iso_v_pcurve(domain.clone(), cylinder_height, frames_mirrored),
            SurfaceIntersectionPcurve::tensor_iso_v(domain, slant_parameter),
        ),
    )))
}

/// Require a common axis line. For equally directed cones, equal angles
/// give coincidence or separation according to the apex displacement.
/// Otherwise intersect the meridian rays, rejecting negative slants and
/// retaining an apex at zero. Equal frames support both slant charts.
/// Opposed axes use the inward-facing ray calculation separately.
fn intersect_coaxial_cones(
    first: &ConeSurface,
    second: &ConeSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let cooriented = decided_order(compare_reals(
        &(&first.frame.z - &second.frame.z).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal;
    let counteroriented = decided_order(compare_reals(
        &(&first.frame.z + &second.frame.z).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal;
    if !cooriented && !counteroriented {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let apex_offset = &second.apex - &first.apex;
    let axial_offset = apex_offset.dot(&first.frame.z);
    let radial_offset = apex_offset - first.frame.z.clone() * &axial_offset;
    if decided_order(compare_reals(
        &radial_offset.norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }

    if counteroriented {
        return intersect_counteroriented_coaxial_cones(first, second, axial_offset);
    }

    if decided_order(compare_reals(
        &first.semi_angle,
        &second.semi_angle,
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal
    {
        return if decided_order(compare_reals(
            &axial_offset,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? == Ordering::Equal
        {
            Ok(SurfaceSurfaceIntersection::Coincident)
        } else {
            Ok(SurfaceSurfaceIntersection::None)
        };
    }

    let first_sine = first.semi_angle.clone().sin();
    let first_cosine = first.semi_angle.clone().cos();
    let second_sine = second.semi_angle.clone().sin();
    let second_cosine = second.semi_angle.clone().cos();
    let determinant = &first_cosine * &second_sine - &first_sine * &second_cosine;
    let first_slant =
        (&axial_offset * &second_sine / &determinant).map_err(GeometryError::Numeric)?;
    let second_slant =
        (&axial_offset * &first_sine / determinant).map_err(GeometryError::Numeric)?;
    let first_order = decided_order(compare_reals(
        &first_slant,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))?;
    let second_order = decided_order(compare_reals(
        &second_slant,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))?;
    if first_order == Ordering::Less || second_order == Ordering::Less {
        return Ok(SurfaceSurfaceIntersection::None);
    }
    if first_order == Ordering::Equal || second_order == Ordering::Equal {
        return Ok(SurfaceSurfaceIntersection::Point(Box::new(
            (first.apex.clone()).into(),
        )));
    }

    let axial_height = &first_slant * &first_cosine;
    let radius = &first_slant * &first_sine;
    let center = first.apex.clone() + first.frame.z.clone() * axial_height;
    let curve = Curve3::circle_arc(
        center,
        first.frame.x.clone(),
        first.frame.y.clone(),
        radius,
        Real::zero(),
        Real::tau(),
    )?;
    if !orthonormal_frames_equal(&first.frame, &second.frame)? {
        return Ok(SurfaceSurfaceIntersection::Circle(curve));
    }
    let domain = curve.domain().clone();
    Ok(SurfaceSurfaceIntersection::Curve(Box::new(
        SurfaceIntersectionCurve::new(
            curve,
            SurfaceIntersectionPcurve::tensor_iso_v(domain.clone(), first_slant),
            SurfaceIntersectionPcurve::tensor_iso_v(domain, second_slant),
        ),
    )))
}

/// With opposite axes the second apex must lie strictly ahead of the
/// first for the cones to share a circle. A common apex gives a point.
/// Solve the two inward meridian rays with the sum-of-angles sine and
/// retain both slant charts only for mirrored frames.
fn intersect_counteroriented_coaxial_cones(
    first: &ConeSurface,
    second: &ConeSurface,
    axial_offset: Real,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let axial_order = decided_order(compare_reals(
        &axial_offset,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))?;
    if axial_order == Ordering::Less {
        return Ok(SurfaceSurfaceIntersection::None);
    }
    if axial_order == Ordering::Equal {
        return Ok(SurfaceSurfaceIntersection::Point(Box::new(
            (first.apex.clone()).into(),
        )));
    }

    let first_sine = first.semi_angle.clone().sin();
    let first_cosine = first.semi_angle.clone().cos();
    let second_sine = second.semi_angle.clone().sin();
    let second_cosine = second.semi_angle.clone().cos();
    let denominator = &first_cosine * &second_sine + &first_sine * &second_cosine;
    let first_slant =
        (&axial_offset * &second_sine / &denominator).map_err(GeometryError::Numeric)?;
    let second_slant =
        (&axial_offset * &first_sine / denominator).map_err(GeometryError::Numeric)?;
    let axial_height = &first_slant * &first_cosine;
    let radius = &first_slant * &first_sine;
    let center = first.apex.clone() + first.frame.z.clone() * axial_height;
    let curve = Curve3::circle_arc(
        center,
        first.frame.x.clone(),
        first.frame.y.clone(),
        radius,
        Real::zero(),
        Real::tau(),
    )?;
    if !orthonormal_frames_mirrored(&first.frame, &second.frame)? {
        return Ok(SurfaceSurfaceIntersection::Circle(curve));
    }
    let domain = curve.domain().clone();
    Ok(SurfaceSurfaceIntersection::Curve(Box::new(
        SurfaceIntersectionCurve::new(
            curve,
            SurfaceIntersectionPcurve::tensor_iso_v(domain.clone(), first_slant),
            SurfaceIntersectionPcurve::tensor_iso(
                domain,
                second_slant,
                TensorAxis::V,
                -Real::one(),
                Real::tau(),
            ),
        ),
    )))
}

/// Prove equality of all three corresponding unit directions in order.
/// Stop at the first mismatch and propagate an unresolved comparison.
fn orthonormal_frames_equal(
    first: &OrthonormalFrame3,
    second: &OrthonormalFrame3,
) -> GeometryResult<bool> {
    [&first.x, &first.y, &first.z]
        .into_iter()
        .zip([&second.x, &second.y, &second.z])
        .try_fold(true, |matches, (first_axis, second_axis)| {
            Ok(matches
                && decided_order(compare_reals(
                    &(first_axis - second_axis).norm_squared(),
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))? == Ordering::Equal)
        })
}

/// Keep v fixed while longitude follows the spatial angle or `τ − angle`.
/// The reverse map exchanges the two representatives of the periodic seam.
fn angular_iso_v_pcurve(
    domain: ParameterRange,
    constant: Real,
    reversed: bool,
) -> SurfaceIntersectionPcurve {
    if reversed {
        SurfaceIntersectionPcurve::tensor_iso(
            domain,
            constant,
            TensorAxis::V,
            -Real::one(),
            Real::tau(),
        )
    } else {
        SurfaceIntersectionPcurve::tensor_iso_v(domain, constant)
    }
}

/// Test the frame relation that preserves the zero-angle ray but negates
/// the second direction and axis. It permits exact longitude reversal
/// without a phase shift. An undecided equality propagates.
fn orthonormal_frames_mirrored(
    first: &OrthonormalFrame3,
    second: &OrthonormalFrame3,
) -> GeometryResult<bool> {
    [
        (&first.x, &second.x),
        (&first.y, &-second.y.clone()),
        (&first.z, &-second.z.clone()),
    ]
    .into_iter()
    .try_fold(true, |matches, (first_axis, second_axis)| {
        Ok(matches
            && decided_order(compare_reals(
                &(first_axis - second_axis).norm_squared(),
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Equal)
    })
}

/// Complete relation of two circles in the common radial and axial plane.
enum MeridianCircleIntersection {
    /// The entire meridian circle is shared.
    Coincident,
    /// Zero, one or two isolated contacts.
    Points(
        /// Each pair gives signed radial position followed by axial height.
        Vec<(Real, Real)>,
    ),
}

/// Intersect positive-radius circles in a shared meridian plane.
/// Handle concentricity, strict separation and strict nesting first.
/// The common chord midpoint is on the line of centers. Its squared
/// half-length distinguishes tangency from two distinct crossings.
/// Return exact coordinates or propagate arithmetic and predicate failures.
fn intersect_meridian_circles(
    first_center_x: &Real,
    first_center_y: &Real,
    first_radius: &Real,
    second_center_x: &Real,
    second_center_y: &Real,
    second_radius: &Real,
) -> GeometryResult<MeridianCircleIntersection> {
    let displacement_x = second_center_x - first_center_x;
    let displacement_y = second_center_y - first_center_y;
    let distance_squared = &displacement_x * &displacement_x + &displacement_y * &displacement_y;
    if decided_order(compare_reals(
        &distance_squared,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal
    {
        return if decided_order(compare_reals(
            first_radius,
            second_radius,
            crate::STRICT_PREDICATES,
        ))? == Ordering::Equal
        {
            Ok(MeridianCircleIntersection::Coincident)
        } else {
            Ok(MeridianCircleIntersection::Points(Vec::new()))
        };
    }

    let distance = distance_squared
        .clone()
        .sqrt()
        .map_err(GeometryError::Numeric)?;
    let radius_sum = first_radius + second_radius;
    let radius_difference = match decided_order(compare_reals(
        first_radius,
        second_radius,
        crate::STRICT_PREDICATES,
    ))? {
        Ordering::Less => second_radius - first_radius,
        Ordering::Equal | Ordering::Greater => first_radius - second_radius,
    };
    if decided_order(compare_reals(
        &distance,
        &radius_sum,
        crate::STRICT_PREDICATES,
    ))? == Ordering::Greater
        || decided_order(compare_reals(
            &distance,
            &radius_difference,
            crate::STRICT_PREDICATES,
        ))? == Ordering::Less
    {
        return Ok(MeridianCircleIntersection::Points(Vec::new()));
    }

    let along = ((first_radius * first_radius - second_radius * second_radius + &distance_squared)
        / (Real::from(2) * &distance))
        .map_err(GeometryError::Numeric)?;
    let inverse_distance = (Real::one() / distance).map_err(GeometryError::Numeric)?;
    let unit_x = displacement_x * &inverse_distance;
    let unit_y = displacement_y * inverse_distance;
    let base_x = first_center_x + &unit_x * &along;
    let base_y = first_center_y + &unit_y * &along;
    let transverse_squared = first_radius * first_radius - &along * &along;
    let points = match decided_order(compare_reals(
        &transverse_squared,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? {
        Ordering::Less => Vec::new(),
        Ordering::Equal => vec![(base_x, base_y)],
        Ordering::Greater => {
            let transverse = transverse_squared.sqrt().map_err(GeometryError::Numeric)?;
            vec![
                (
                    &base_x + &unit_y * &transverse,
                    &base_y - &unit_x * &transverse,
                ),
                (base_x - unit_y * &transverse, base_y + unit_x * transverse),
            ]
        }
    };
    Ok(MeridianCircleIntersection::Points(points))
}

/// Intersect meridian circles when the sphere center lies on the torus
/// axis. The torus hole excludes the axis, so each contact sweeps a full
/// circle. Parallel poles preserve the sphere frame. Tilted poles require
/// only the torus frame for the spatial answer. Retain latitude pcurves
/// only for matching or mirrored frames.
fn intersect_coaxial_sphere_torus(
    sphere: &SphereSurface,
    torus: &TorusSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    let aligned = decided_order(compare_reals(
        &sphere.frame.z.cross(&torus.frame.z).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal;
    // A sphere has no distinguished geometric axis. Preserve its native
    // longitude frame when possible, otherwise use the torus meridian.
    let frame = if aligned { &sphere.frame } else { &torus.frame };
    let center_offset = &torus.center - &sphere.center;
    let axial_offset = center_offset.dot(&frame.z);
    let radial_offset = center_offset - frame.z.clone() * &axial_offset;
    if decided_order(compare_reals(
        &radial_offset.norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }

    let profile_points = match intersect_meridian_circles(
        &Real::zero(),
        &Real::zero(),
        &sphere.radius,
        &torus.major_radius,
        &axial_offset,
        &torus.minor_radius,
    )? {
        MeridianCircleIntersection::Coincident => {
            return Err(GeometryError::UnsupportedIntersection);
        }
        MeridianCircleIntersection::Points(points) if points.is_empty() => {
            return Ok(SurfaceSurfaceIntersection::None);
        }
        MeridianCircleIntersection::Points(points) => points,
    };

    let frames_equal = aligned && orthonormal_frames_equal(&sphere.frame, &torus.frame)?;
    let frames_mirrored = aligned && orthonormal_frames_mirrored(&sphere.frame, &torus.frame)?;
    let retain_pcurves = frames_equal || frames_mirrored;
    let canonical_angle = |angle: Real| -> GeometryResult<Real> {
        Ok(
            if decided_order(compare_reals(
                &angle,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Less
            {
                angle + Real::tau()
            } else {
                angle
            },
        )
    };
    let mut curves = Vec::with_capacity(profile_points.len());
    let mut retained = Vec::with_capacity(profile_points.len());
    for (radial_distance, sphere_height) in profile_points {
        let center = sphere.center.clone() + frame.z.clone() * &sphere_height;
        let curve = Curve3::circle_arc(
            center.clone(),
            frame.x.clone(),
            frame.y.clone(),
            radial_distance.clone(),
            Real::zero(),
            Real::tau(),
        )?;
        if retain_pcurves {
            let sphere_v = AngleChart::Principal.atan2(sphere_height, radial_distance.clone())?;
            let torus_v = canonical_angle(AngleChart::Periodic.atan2(
                (&center - &torus.center).dot(&torus.frame.z),
                radial_distance - &torus.major_radius,
            )?)?;
            let domain = curve.domain().clone();
            retained.push(SurfaceIntersectionCurve::new(
                curve,
                SurfaceIntersectionPcurve::tensor_iso_v(domain.clone(), sphere_v),
                angular_iso_v_pcurve(domain, torus_v, frames_mirrored),
            ));
        } else {
            curves.push(curve);
        }
    }
    if retain_pcurves {
        Ok(match retained.len() {
            1 => SurfaceSurfaceIntersection::Curve(Box::new(
                retained.pop().expect("one retained sphere/torus circle"),
            )),
            _ => SurfaceSurfaceIntersection::Curves(retained),
        })
    } else {
        Ok(match curves.len() {
            1 => SurfaceSurfaceIntersection::Circle(curves.pop().expect("one sphere/torus circle")),
            _ => SurfaceSurfaceIntersection::Circles(curves),
        })
    }
}

/// Substitute the cylinder radius into the torus meridian circle.
/// The remaining squared height selects zero, one or two orbits in the
/// cylinder frame. Matching or mirrored frames also retain cylinder height
/// and the torus angle measured about its own tube center.
fn intersect_coaxial_cylinder_torus(
    cylinder: &CylinderSurface,
    torus: &TorusSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    if decided_order(compare_reals(
        &cylinder.frame.z.cross(&torus.frame.z).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let center_offset = &torus.center - &cylinder.origin;
    let torus_height = center_offset.dot(&cylinder.frame.z);
    let radial_offset = center_offset - cylinder.frame.z.clone() * &torus_height;
    if decided_order(compare_reals(
        &radial_offset.norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }

    let radial_delta = &cylinder.radius - &torus.major_radius;
    let height_squared = &torus.minor_radius * &torus.minor_radius - &radial_delta * &radial_delta;
    let heights = match decided_order(compare_reals(
        &height_squared,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? {
        Ordering::Less => return Ok(SurfaceSurfaceIntersection::None),
        Ordering::Equal => vec![torus_height],
        Ordering::Greater => {
            let height_offset = height_squared.sqrt().map_err(GeometryError::Numeric)?;
            vec![&torus_height - &height_offset, torus_height + height_offset]
        }
    };

    let frames_equal = orthonormal_frames_equal(&cylinder.frame, &torus.frame)?;
    let frames_mirrored = orthonormal_frames_mirrored(&cylinder.frame, &torus.frame)?;
    let retain_pcurves = frames_equal || frames_mirrored;
    let canonical_angle = |angle: Real| -> GeometryResult<Real> {
        Ok(
            if decided_order(compare_reals(
                &angle,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Less
            {
                angle + Real::tau()
            } else {
                angle
            },
        )
    };
    let mut curves = Vec::with_capacity(heights.len());
    let mut retained = Vec::with_capacity(heights.len());
    for cylinder_height in heights {
        let center = cylinder.origin.clone() + cylinder.frame.z.clone() * &cylinder_height;
        let curve = Curve3::circle_arc(
            center.clone(),
            cylinder.frame.x.clone(),
            cylinder.frame.y.clone(),
            cylinder.radius.clone(),
            Real::zero(),
            Real::tau(),
        )?;
        if retain_pcurves {
            let torus_v = canonical_angle(AngleChart::Periodic.atan2(
                (&center - &torus.center).dot(&torus.frame.z),
                radial_delta.clone(),
            )?)?;
            let domain = curve.domain().clone();
            retained.push(SurfaceIntersectionCurve::new(
                curve,
                SurfaceIntersectionPcurve::tensor_iso_v(domain.clone(), cylinder_height),
                angular_iso_v_pcurve(domain, torus_v, frames_mirrored),
            ));
        } else {
            curves.push(curve);
        }
    }
    if retain_pcurves {
        Ok(match retained.len() {
            1 => SurfaceSurfaceIntersection::Curve(Box::new(
                retained.pop().expect("one retained cylinder/torus circle"),
            )),
            _ => SurfaceSurfaceIntersection::Curves(retained),
        })
    } else {
        Ok(match curves.len() {
            1 => {
                SurfaceSurfaceIntersection::Circle(curves.pop().expect("one cylinder/torus circle"))
            }
            _ => SurfaceSurfaceIntersection::Circles(curves),
        })
    }
}

/// Project the torus meridian center onto the cone generator. Subtract
/// the squared transverse distance from the squared tube radius to obtain
/// the squared slant offset. Keep positive slants only, since a ring torus
/// misses the apex. Matching or mirrored frames admit both angular maps.
fn intersect_coaxial_cone_torus(
    cone: &ConeSurface,
    torus: &TorusSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    if decided_order(compare_reals(
        &cone.frame.z.cross(&torus.frame.z).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let center_offset = &torus.center - &cone.apex;
    let torus_height = center_offset.dot(&cone.frame.z);
    let radial_offset = center_offset - cone.frame.z.clone() * &torus_height;
    if decided_order(compare_reals(
        &radial_offset.norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }

    let sine = cone.semi_angle.clone().sin();
    let cosine = cone.semi_angle.clone().cos();
    let projected_center = &torus.major_radius * &sine + &torus_height * &cosine;
    let center_norm_squared =
        &torus.major_radius * &torus.major_radius + &torus_height * &torus_height;
    let transverse_distance_squared = center_norm_squared - &projected_center * &projected_center;
    let discriminant = &torus.minor_radius * &torus.minor_radius - transverse_distance_squared;
    let candidates = match decided_order(compare_reals(
        &discriminant,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? {
        Ordering::Less => return Ok(SurfaceSurfaceIntersection::None),
        Ordering::Equal => vec![projected_center],
        Ordering::Greater => {
            let offset = discriminant.sqrt().map_err(GeometryError::Numeric)?;
            vec![&projected_center - &offset, projected_center + offset]
        }
    };
    let slants = candidates
        .into_iter()
        .map(|slant| {
            Ok((
                decided_order(compare_reals(
                    &slant,
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))? == Ordering::Greater,
                slant,
            ))
        })
        .collect::<GeometryResult<Vec<_>>>()?
        .into_iter()
        .filter_map(|(positive, slant)| positive.then_some(slant))
        .collect::<Vec<_>>();
    if slants.is_empty() {
        return Ok(SurfaceSurfaceIntersection::None);
    }

    let frames_equal = orthonormal_frames_equal(&cone.frame, &torus.frame)?;
    let frames_mirrored = orthonormal_frames_mirrored(&cone.frame, &torus.frame)?;
    let retain_pcurves = frames_equal || frames_mirrored;
    let canonical_angle = |angle: Real| -> GeometryResult<Real> {
        Ok(
            if decided_order(compare_reals(
                &angle,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Less
            {
                angle + Real::tau()
            } else {
                angle
            },
        )
    };
    let mut curves = Vec::with_capacity(slants.len());
    let mut retained = Vec::with_capacity(slants.len());
    for slant in slants {
        let axial_height = &slant * &cosine;
        let radial_distance = &slant * &sine;
        let center = cone.apex.clone() + cone.frame.z.clone() * axial_height;
        let curve = Curve3::circle_arc(
            center.clone(),
            cone.frame.x.clone(),
            cone.frame.y.clone(),
            radial_distance.clone(),
            Real::zero(),
            Real::tau(),
        )?;
        if retain_pcurves {
            let torus_v = canonical_angle(AngleChart::Periodic.atan2(
                (&center - &torus.center).dot(&torus.frame.z),
                radial_distance - &torus.major_radius,
            )?)?;
            let domain = curve.domain().clone();
            retained.push(SurfaceIntersectionCurve::new(
                curve,
                SurfaceIntersectionPcurve::tensor_iso_v(domain.clone(), slant),
                angular_iso_v_pcurve(domain, torus_v, frames_mirrored),
            ));
        } else {
            curves.push(curve);
        }
    }
    if retain_pcurves {
        Ok(match retained.len() {
            1 => SurfaceSurfaceIntersection::Curve(Box::new(
                retained.pop().expect("one retained cone/torus circle"),
            )),
            _ => SurfaceSurfaceIntersection::Curves(retained),
        })
    } else {
        Ok(match curves.len() {
            1 => SurfaceSurfaceIntersection::Circle(curves.pop().expect("one cone/torus circle")),
            _ => SurfaceSurfaceIntersection::Circles(curves),
        })
    }
}

/// Exact disjointness certificates for two ring tori in any relative
/// position. Torus `i` lies in the ball `|p - c_i| <= rho_i = R_i + r_i`, in
/// the slab `|n_i . (p - c_i)| <= r_i`, and outside the open cylinder of
/// radius `R_i - r_i` about its axis. The pair is disjoint when the balls are
/// separated, when one ball lies outside the other's slab, or when one ball
/// lies inside the other's central hole. Every comparison is exact on squares
/// of nonnegative quantities; `false` proves nothing.
fn tori_certifiably_disjoint(first: &TorusSurface, second: &TorusSurface) -> GeometryResult<bool> {
    let greater = |a: &Real, b: &Real| -> GeometryResult<bool> {
        Ok(decided_order(compare_reals(a, b, crate::STRICT_PREDICATES))? == Ordering::Greater)
    };
    let offset = &second.center - &first.center;
    let outer = |torus: &TorusSurface| &torus.major_radius + &torus.minor_radius;
    let reach = outer(first) + outer(second);
    if greater(&offset.norm_squared(), &(&reach * &reach))? {
        return Ok(true);
    }
    for (this, other, displacement) in [
        (first, second, offset.clone()),
        (second, first, -offset.clone()),
    ] {
        let axial = this.frame.z.dot(&displacement);
        let slab = &this.minor_radius + outer(other);
        if greater(&(&axial * &axial), &(&slab * &slab))? {
            return Ok(true);
        }
        let hole = &this.major_radius - &this.minor_radius - outer(other);
        if greater(&hole, &Real::zero())? {
            let radial_squared = displacement.norm_squared() - &axial * &axial;
            if greater(&(&hole * &hole), &radial_squared)? {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// Express both ring meridians in the first torus's radial and axial
/// coordinates. Equal circles give coincident carriers. Each isolated
/// intersection sweeps one latitude, with both tube angles retained for
/// matching or mirrored frames. Reject noncoaxial arguments here.
fn intersect_coaxial_tori(
    first: &TorusSurface,
    second: &TorusSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    if decided_order(compare_reals(
        &first.frame.z.cross(&second.frame.z).norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let center_offset = &second.center - &first.center;
    let axial_offset = center_offset.dot(&first.frame.z);
    let radial_offset = center_offset - first.frame.z.clone() * &axial_offset;
    if decided_order(compare_reals(
        &radial_offset.norm_squared(),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }

    let profile_points = match intersect_meridian_circles(
        &first.major_radius,
        &Real::zero(),
        &first.minor_radius,
        &second.major_radius,
        &axial_offset,
        &second.minor_radius,
    )? {
        MeridianCircleIntersection::Coincident => {
            return Ok(SurfaceSurfaceIntersection::Coincident);
        }
        MeridianCircleIntersection::Points(points) if points.is_empty() => {
            return Ok(SurfaceSurfaceIntersection::None);
        }
        MeridianCircleIntersection::Points(points) => points,
    };

    let frames_equal = orthonormal_frames_equal(&first.frame, &second.frame)?;
    let frames_mirrored = orthonormal_frames_mirrored(&first.frame, &second.frame)?;
    let retain_pcurves = frames_equal || frames_mirrored;
    let canonical_angle = |angle: Real| -> GeometryResult<Real> {
        Ok(
            if decided_order(compare_reals(
                &angle,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Less
            {
                angle + Real::tau()
            } else {
                angle
            },
        )
    };
    let mut curves = Vec::with_capacity(profile_points.len());
    let mut retained = Vec::with_capacity(profile_points.len());
    for (radial_distance, axial_height) in profile_points {
        let center = first.center.clone() + first.frame.z.clone() * &axial_height;
        let curve = Curve3::circle_arc(
            center.clone(),
            first.frame.x.clone(),
            first.frame.y.clone(),
            radial_distance.clone(),
            Real::zero(),
            Real::tau(),
        )?;
        if retain_pcurves {
            let first_v = canonical_angle(
                AngleChart::Periodic.atan2(axial_height, &radial_distance - &first.major_radius)?,
            )?;
            let second_v = canonical_angle(AngleChart::Periodic.atan2(
                (&center - &second.center).dot(&second.frame.z),
                radial_distance - &second.major_radius,
            )?)?;
            let domain = curve.domain().clone();
            retained.push(SurfaceIntersectionCurve::new(
                curve,
                SurfaceIntersectionPcurve::tensor_iso_v(domain.clone(), first_v),
                angular_iso_v_pcurve(domain, second_v, frames_mirrored),
            ));
        } else {
            curves.push(curve);
        }
    }
    if retain_pcurves {
        Ok(match retained.len() {
            1 => SurfaceSurfaceIntersection::Curve(Box::new(
                retained.pop().expect("one retained torus/torus circle"),
            )),
            _ => SurfaceSurfaceIntersection::Curves(retained),
        })
    } else {
        Ok(match curves.len() {
            1 => SurfaceSurfaceIntersection::Circle(curves.pop().expect("one torus/torus circle")),
            _ => SurfaceSurfaceIntersection::Circles(curves),
        })
    }
}

/// Compare centers, then center distance against the sum and absolute
/// difference of radii. Internal and external tangency both give one point.
/// For a proper circle use the plane perpendicular to the line of centers.
/// Both latitude maps require axial centers and matching or mirrored frames.
/// Otherwise return a spatial circle. Unresolved comparisons propagate.
fn intersect_spheres(
    first: &SphereSurface,
    second: &SphereSurface,
) -> GeometryResult<SurfaceSurfaceIntersection> {
    match point3_equal(&first.center, &second.center, crate::STRICT_PREDICATES) {
        PredicateOutcome::Decided { value: true, .. } => {
            return if decided_order(compare_reals(
                &first.radius,
                &second.radius,
                crate::STRICT_PREDICATES,
            ))? == Ordering::Equal
            {
                Ok(SurfaceSurfaceIntersection::Coincident)
            } else {
                Ok(SurfaceSurfaceIntersection::None)
            };
        }
        PredicateOutcome::Decided { value: false, .. } => {}
        PredicateOutcome::Unknown { needed, stage } => {
            return Err(GeometryError::PredicateUnresolved { needed, stage });
        }
    }
    let displacement = &second.center - &first.center;
    let distance_squared = displacement.norm_squared();
    let distance = distance_squared
        .clone()
        .sqrt()
        .map_err(GeometryError::Numeric)?;
    let radius_sum = &first.radius + &second.radius;
    let radius_difference = match decided_order(compare_reals(
        &first.radius,
        &second.radius,
        crate::STRICT_PREDICATES,
    ))? {
        Ordering::Less => &second.radius - &first.radius,
        Ordering::Equal | Ordering::Greater => &first.radius - &second.radius,
    };
    if decided_order(compare_reals(
        &distance,
        &radius_sum,
        crate::STRICT_PREDICATES,
    ))? == Ordering::Greater
        || decided_order(compare_reals(
            &distance,
            &radius_difference,
            crate::STRICT_PREDICATES,
        ))? == Ordering::Less
    {
        return Ok(SurfaceSurfaceIntersection::None);
    }

    let denominator = Real::from(2) * &distance;
    let center_distance = ((&first.radius * &first.radius - &second.radius * &second.radius
        + &distance_squared)
        / denominator)
        .map_err(GeometryError::Numeric)?;
    let inverse_distance = (Real::one() / distance).map_err(GeometryError::Numeric)?;
    let normal = displacement * inverse_distance;
    let center = first.center.clone() + normal.clone() * &center_distance;
    let circle_radius_squared = &first.radius * &first.radius - &center_distance * &center_distance;
    match decided_order(compare_reals(
        &circle_radius_squared,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? {
        Ordering::Less => Ok(SurfaceSurfaceIntersection::None),
        Ordering::Equal => Ok(SurfaceSurfaceIntersection::Point(Box::new((center).into()))),
        Ordering::Greater => {
            let radius = circle_radius_squared
                .sqrt()
                .map_err(GeometryError::Numeric)?;
            let first_axial = decided_order(compare_reals(
                &normal.cross(&first.frame.z).norm_squared(),
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Equal;
            let second_axial = decided_order(compare_reals(
                &normal.cross(&second.frame.z).norm_squared(),
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))? == Ordering::Equal;
            if first_axial && second_axial {
                let curve = Curve3::circle_arc(
                    center.clone(),
                    first.frame.x.clone(),
                    first.frame.y.clone(),
                    radius,
                    Real::zero(),
                    Real::tau(),
                )?;
                let frames_equal = orthonormal_frames_equal(&first.frame, &second.frame)?;
                let frames_mirrored = orthonormal_frames_mirrored(&first.frame, &second.frame)?;
                if frames_equal || frames_mirrored {
                    let first_height = (&center - &first.center).dot(&first.frame.z);
                    let second_height = (&center - &second.center).dot(&second.frame.z);
                    let first_latitude = (first_height / &first.radius)
                        .map_err(GeometryError::Numeric)?
                        .asin()
                        .map_err(GeometryError::Numeric)?;
                    let second_latitude = (second_height / &second.radius)
                        .map_err(GeometryError::Numeric)?
                        .asin()
                        .map_err(GeometryError::Numeric)?;
                    let domain = curve.domain().clone();
                    let second_pcurve = if frames_equal {
                        SurfaceIntersectionPcurve::tensor_iso_v(domain.clone(), second_latitude)
                    } else {
                        SurfaceIntersectionPcurve::tensor_iso(
                            domain.clone(),
                            second_latitude,
                            TensorAxis::V,
                            -Real::one(),
                            Real::tau(),
                        )
                    };
                    return Ok(SurfaceSurfaceIntersection::Curve(Box::new(
                        SurfaceIntersectionCurve::new(
                            curve,
                            SurfaceIntersectionPcurve::tensor_iso_v(domain, first_latitude),
                            second_pcurve,
                        ),
                    )));
                }
                return Ok(SurfaceSurfaceIntersection::Circle(curve));
            }
            let (x, y) = normal
                .orthonormal_basis_checked()
                .map_err(GeometryError::Numeric)?;
            Ok(SurfaceSurfaceIntersection::Circle(Curve3::circle_arc(
                center,
                x,
                y,
                radius,
                Real::zero(),
                Real::from(2) * Real::pi(),
            )?))
        }
    }
}

/// Real solution set of a scalar equation of degree at most two before domain clipping.
enum QuadraticRoots {
    /// The constant is nonzero or the discriminant is negative.
    None,
    /// All three coefficients vanish.
    All,
    /// One or two distinct real roots before clipping to the curve chart.
    Isolated(
        /// Parameters in formula order with the derivative class of each zero.
        Vec<(Real, CurveSurfaceContactKind)>,
    ),
}

/// Solve `a t² + b t + c = 0`, including linear and constant cases.
/// For a positive discriminant the minus radical comes first, so a negative
/// leading coefficient reverses numerical order. Undecided signs propagate.
fn quadratic_roots(a: Real, b: Real, c: Real) -> GeometryResult<QuadraticRoots> {
    if decided_order(compare_reals(&a, &Real::zero(), crate::STRICT_PREDICATES))? == Ordering::Equal
    {
        if decided_order(compare_reals(&b, &Real::zero(), crate::STRICT_PREDICATES))?
            == Ordering::Equal
        {
            return if decided_order(compare_reals(&c, &Real::zero(), crate::STRICT_PREDICATES))?
                == Ordering::Equal
            {
                Ok(QuadraticRoots::All)
            } else {
                Ok(QuadraticRoots::None)
            };
        }
        let parameter = ((-c) / b).map_err(GeometryError::Numeric)?;
        return Ok(QuadraticRoots::Isolated(vec![(
            parameter,
            CurveSurfaceContactKind::Simple,
        )]));
    }
    let discriminant = &b * &b - Real::from(4) * &a * &c;
    match decided_order(compare_reals(
        &discriminant,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? {
        Ordering::Less => Ok(QuadraticRoots::None),
        Ordering::Equal => {
            let parameter = ((-b) / (Real::from(2) * a)).map_err(GeometryError::Numeric)?;
            Ok(QuadraticRoots::Isolated(vec![(
                parameter,
                CurveSurfaceContactKind::Repeated,
            )]))
        }
        Ordering::Greater => {
            let root = discriminant.sqrt().map_err(GeometryError::Numeric)?;
            let denominator = Real::from(2) * a;
            let first = ((-&b - &root) / &denominator).map_err(GeometryError::Numeric)?;
            let second = ((-&b + root) / denominator).map_err(GeometryError::Numeric)?;
            Ok(QuadraticRoots::Isolated(vec![
                (first, CurveSurfaceContactKind::Simple),
                (second, CurveSurfaceContactKind::Simple),
            ]))
        }
    }
}

/// Substitute the unit-chart line into the two-nappe quadratic, then require
/// nonnegative axial height. Clip a coincident generator at the apex and
/// report an isolated apex left by clipping as a boundary contact.
fn intersect_line_cone(
    curve: &Curve3,
    start: &Point3,
    end: &Point3,
    cone: &ConeSurface,
) -> GeometryResult<CurveSurfaceIntersection> {
    let offset = start - &cone.apex;
    let direction = end - start;
    let axial_offset = cone.frame.z.dot(&offset);
    let axial_direction = cone.frame.z.dot(&direction);
    let radial_offset = &offset - &(cone.frame.z.clone() * &axial_offset);
    let radial_direction = &direction - &(cone.frame.z.clone() * &axial_direction);
    let sin = cone.semi_angle.clone().sin();
    let cos = cone.semi_angle.clone().cos();
    let sin_squared = &sin * &sin;
    let cos_squared = &cos * &cos;
    let a = &cos_squared * radial_direction.norm_squared()
        - &sin_squared * &axial_direction * &axial_direction;
    let b = Real::from(2)
        * (&cos_squared * radial_offset.dot(&radial_direction)
            - &sin_squared * &axial_offset * &axial_direction);
    let c =
        &cos_squared * radial_offset.norm_squared() - &sin_squared * &axial_offset * &axial_offset;
    match quadratic_roots(a, b, c)? {
        QuadraticRoots::None => Ok(CurveSurfaceIntersection::None),
        QuadraticRoots::Isolated(roots) => {
            let mut upper_roots = Vec::new();
            for (parameter, kind) in roots {
                let axial = &axial_offset + &parameter * &axial_direction;
                if decided_order(compare_reals(
                    &axial,
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))? != Ordering::Less
                {
                    upper_roots.push((parameter, kind));
                }
            }
            isolated_line_parameters(curve, upper_roots)
        }
        QuadraticRoots::All => {
            let axial_start = axial_offset;
            let axial_end = &axial_start + &axial_direction;
            let start_order = decided_order(compare_reals(
                &axial_start,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))?;
            let end_order = decided_order(compare_reals(
                &axial_end,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))?;
            if start_order != Ordering::Less && end_order != Ordering::Less {
                return Ok(CurveSurfaceIntersection::Contained);
            }
            if start_order == Ordering::Less && end_order == Ordering::Less {
                return Ok(CurveSurfaceIntersection::None);
            }
            let boundary = ((-&axial_start) / &axial_direction).map_err(GeometryError::Numeric)?;
            if start_order == Ordering::Equal || end_order == Ordering::Equal {
                return isolated_line_parameters(
                    curve,
                    [(boundary, CurveSurfaceContactKind::Boundary)],
                );
            }
            let domain = if start_order == Ordering::Greater {
                ParameterDomain::new(curve.domain().represented_start()?.clone(), boundary)?
            } else {
                ParameterDomain::new(boundary, curve.domain().represented_end()?.clone())?
            };
            Ok(CurveSurfaceIntersection::Overlap(domain.into()))
        }
    }
}

/// Solve `|offset + t direction|² = radius²` for the finite line.
/// For a cylinder the supplied vectors are radial projections and a zero
/// projected direction can give containment along an entire generator.
fn quadratic_line_intersection(
    curve: &Curve3,
    offset: &Vector3,
    direction: &Vector3,
    radius: &Real,
) -> GeometryResult<CurveSurfaceIntersection> {
    let a = direction.dot(direction);
    let b = Real::from(2) * offset.dot(direction);
    let c = offset.dot(offset) - radius * radius;
    match quadratic_roots(a, b, c)? {
        QuadraticRoots::None => Ok(CurveSurfaceIntersection::None),
        QuadraticRoots::All => Ok(CurveSurfaceIntersection::Contained),
        QuadraticRoots::Isolated(roots) => isolated_line_parameters(curve, roots),
    }
}

/// Keep candidates in the closed curve domain in supplied order and evaluate
/// their spatial images. A low-degree plane pullback also uses this for
/// rational Bézier curves. Membership and evaluation failures propagate.
fn isolated_line_parameters(
    curve: &Curve3,
    parameters: impl IntoIterator<Item = (Real, CurveSurfaceContactKind)>,
) -> GeometryResult<CurveSurfaceIntersection> {
    let mut points = Vec::new();
    for (parameter, kind) in parameters {
        if curve.domain().contains_real(&parameter)? {
            points.push(CurveSurfacePoint {
                point: curve.evaluate_real(&parameter)?.into(),
                parameter: parameter.into(),
                kind,
            });
        }
    }
    if points.is_empty() {
        Ok(CurveSurfaceIntersection::None)
    } else {
        Ok(CurveSurfaceIntersection::Points(points))
    }
}

/// Require at least two affine controls and exactly one weight per control.
/// The constructor checks weight signs separately.
fn validate_control_net(control_points: &[Point3], weights: &[Real]) -> GeometryResult<()> {
    if control_points.len() < 2 {
        return Err(GeometryError::TooFewControlPoints);
    }
    if control_points.len() != weights.len() {
        return Err(GeometryError::WeightCountMismatch);
    }
    Ok(())
}

/// Raise every interior knot to degree multiplicity by homogeneous insertion.
/// Return one positive-weight unit Bézier per nonempty span together with its
/// original knot interval. The clamped input shares one control at each join.
fn decompose_nurbs_into_bezier_segments(
    nurbs: &NurbsCurve3,
) -> GeometryResult<Vec<(Curve3, ParameterDomain)>> {
    let mut breaks = vec![nurbs.knots[nurbs.degree].clone()];
    for knot in &nurbs.knots[(nurbs.degree + 1)..nurbs.control_points.len()] {
        if decided_order(compare_reals(
            knot,
            breaks.last().expect("start break"),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Equal
        {
            breaks.push(knot.clone());
        }
    }
    breaks.push(nurbs.knots[nurbs.control_points.len()].clone());

    let mut controls = nurbs.homogeneous_controls().to_vec();
    let mut knots = nurbs.knots.clone();
    for knot in &breaks[1..breaks.len() - 1] {
        let mut multiplicity = knot_multiplicity(&knots, knot)?;
        while multiplicity < nurbs.degree {
            let span = find_raw_span(knot, nurbs.degree, controls.len(), &knots)?;
            (controls, knots) =
                insert_nurbs_knot_once(&controls, &knots, nurbs.degree, span, multiplicity, knot)?;
            multiplicity += 1;
        }
    }
    let mut segments = Vec::with_capacity(breaks.len() - 1);
    for index in 0..breaks.len() - 1 {
        let control_start = index * nurbs.degree;
        let control_end = control_start + nurbs.degree;
        segments.push((
            rational_bezier_from_homogeneous(controls[control_start..=control_end].to_vec(), None)?,
            ParameterDomain::new(breaks[index].clone(), breaks[index + 1].clone())?,
        ));
    }
    Ok(segments)
}

/// A certified witness settles an existential query. Retain the first undecided
/// comparison if no witness succeeds. Invalid input and resource stops propagate immediately.
fn any_proved(candidates: impl IntoIterator<Item = GeometryResult<bool>>) -> GeometryResult<bool> {
    let mut unresolved = None;
    for candidate in candidates {
        match candidate {
            Ok(true) => return Ok(true),
            Ok(false) => {}
            Err(error) if error.allows_alternative_proof() => {
                unresolved.get_or_insert(error);
            }
            Err(error) => return Err(error),
        }
    }
    unresolved.map_or(Ok(false), Err)
}

/// Borrow one Cartesian coordinate for a spatial chart with axis indices 0 through 2.
fn control_coordinate(point: &Point3, axis: usize) -> &Real {
    match axis {
        0 => &point.x,
        1 => &point.y,
        2 => &point.z,
        _ => unreachable!("3D coordinate axis"),
    }
}

/// Record a coordinate only when every control agrees strictly with the first.
/// Positive weights preserve this value. An undecided comparison leaves the
/// axis for normal rational evaluation.
fn certified_constant_coordinates(control_points: &[Point3]) -> [Option<Real>; 3] {
    std::array::from_fn(|axis| {
        let first = control_coordinate(
            control_points
                .first()
                .expect("validated rational Bezier has control points"),
            axis,
        );
        control_points[1..]
            .iter()
            .all(|point| {
                matches!(
                    compare_reals(
                        control_coordinate(point, axis),
                        first,
                        crate::STRICT_PREDICATES,
                    ),
                    PredicateOutcome::Decided {
                        value: Ordering::Equal,
                        ..
                    }
                )
            })
            .then(|| first.clone())
    })
}

/// Reinstate proved axis constants after projection of an evaluated point or split control.
fn restore_constant_coordinates(point: &mut Point3, coordinates: &[Option<Real>; 3]) {
    for (axis, coordinate) in coordinates.iter().enumerate() {
        let Some(coordinate) = coordinate else {
            continue;
        };
        match axis {
            0 => point.x = coordinate.clone(),
            1 => point.y = coordinate.clone(),
            2 => point.z = coordinate.clone(),
            _ => unreachable!("three constant coordinate slots"),
        }
    }
}

/// Decide spatial coincidence strictly and preserve the stage of an unresolved predicate.
fn points_equal(left: &Point3, right: &Point3) -> GeometryResult<bool> {
    match point3_equal(left, right, crate::STRICT_PREDICATES) {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(GeometryError::PredicateUnresolved { needed, stage })
        }
    }
}

/// Require at least two rows and columns, rectangular controls and identically shaped weights.
/// Return the control counts in (u, v) order before checking individual weights.
fn validate_surface_control_net(
    control_points: &[Vec<Point3>],
    weights: &[Vec<Real>],
) -> GeometryResult<(usize, usize)> {
    if control_points.len() < 2 {
        return Err(GeometryError::InvalidControlNetShape);
    }
    if control_points.len() != weights.len() {
        return Err(GeometryError::SurfaceWeightShapeMismatch);
    }
    let u_count = control_points[0].len();
    if u_count < 2 || control_points.iter().any(|row| row.len() != u_count) {
        return Err(GeometryError::InvalidControlNetShape);
    }
    if weights.iter().any(|row| row.len() != u_count) {
        return Err(GeometryError::SurfaceWeightShapeMismatch);
    }
    Ok((u_count, control_points.len()))
}

/// Check strict positivity in row order, propagating the first invalid weight or undecided sign.
fn validate_positive_surface_weights(weights: &[Vec<Real>]) -> GeometryResult<()> {
    for row in weights {
        validate_positive_weights(row)?;
    }
    Ok(())
}

/// Check degree, knot count, nondecreasing order and clamped multiplicities for one spline axis.
fn validate_nurbs_axis(degree: usize, control_count: usize, knots: &[Real]) -> GeometryResult<()> {
    if degree == 0 || degree >= control_count {
        return Err(GeometryError::InvalidDegree);
    }
    if knots.len() != control_count + degree + 1 {
        return Err(GeometryError::InvalidKnotCount);
    }
    for adjacent in knots.windows(2) {
        if !matches!(
            decided_order(compare_reals(
                &adjacent[0],
                &adjacent[1],
                crate::STRICT_PREDICATES
            ))?,
            Ordering::Less | Ordering::Equal
        ) {
            return Err(GeometryError::InvalidKnotOrder);
        }
    }
    validate_clamped_knot_multiplicities(degree, knots)
}

/// Require a positive denominator coefficient at every control, stopping at the first failure.
fn validate_positive_weights(weights: &[Real]) -> GeometryResult<()> {
    for weight in weights {
        match compare_reals(weight, &Real::zero(), crate::STRICT_PREDICATES) {
            PredicateOutcome::Decided {
                value: Ordering::Greater,
                ..
            } => {}
            PredicateOutcome::Decided { .. } => return Err(GeometryError::InvalidWeight),
            PredicateOutcome::Unknown { needed, stage } => {
                return Err(GeometryError::PredicateUnresolved { needed, stage });
            }
        }
    }
    Ok(())
}

/// On a sorted vector of validated length, require degree plus one copies of
/// each endpoint and at most degree copies of each interior knot. The domain
/// constructor separately rejects equal active bounds.
fn validate_clamped_knot_multiplicities(degree: usize, knots: &[Real]) -> GeometryResult<()> {
    let endpoint_count = degree + 1;
    for knot in &knots[1..endpoint_count] {
        if decided_order(compare_reals(knot, &knots[0], crate::STRICT_PREDICATES))?
            != Ordering::Equal
        {
            return Err(GeometryError::UnclampedNurbs);
        }
    }
    let last = knots.len() - 1;
    for knot in &knots[(last + 1 - endpoint_count)..last] {
        if decided_order(compare_reals(knot, &knots[last], crate::STRICT_PREDICATES))?
            != Ordering::Equal
        {
            return Err(GeometryError::UnclampedNurbs);
        }
    }
    // An endpoint run must stop after degree + 1 entries. Checking only the
    // interior runs misses extra knots attached to either clamped endpoint.
    if endpoint_count < knots.len() - endpoint_count {
        for (interior, endpoint) in [
            (&knots[endpoint_count], &knots[0]),
            (&knots[last - endpoint_count], &knots[last]),
        ] {
            if decided_order(compare_reals(interior, endpoint, crate::STRICT_PREDICATES))?
                == Ordering::Equal
            {
                return Err(GeometryError::InvalidKnotMultiplicity);
            }
        }
    }
    let mut run = 1_usize;
    for index in endpoint_count..(knots.len() - endpoint_count) {
        if decided_order(compare_reals(
            &knots[index],
            &knots[index - 1],
            crate::STRICT_PREDICATES,
        ))? == Ordering::Equal
        {
            run += 1;
            if run > degree {
                return Err(GeometryError::InvalidKnotMultiplicity);
            }
        } else {
            run = 1;
        }
    }
    Ok(())
}

/// Extract the strict comparison result or retain its missing evidence and predicate stage.
fn decided_order(outcome: PredicateOutcome<Ordering>) -> GeometryResult<Ordering> {
    match outcome {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(GeometryError::PredicateUnresolved { needed, stage })
        }
    }
}

/// Require two perpendicular unit directions without imposing a world-axis orientation.
fn validate_arc_axes(x: &Vector3, y: &Vector3) -> GeometryResult<()> {
    let one = Real::one();
    let zero = Real::zero();
    for (actual, expected) in [
        (x.norm_squared(), &one),
        (y.norm_squared(), &one),
        (x.dot(y), &zero),
    ] {
        if decided_order(compare_reals(&actual, expected, crate::STRICT_PREDICATES))?
            != Ordering::Equal
        {
            return Err(GeometryError::InvalidSurfaceFrame);
        }
    }
    Ok(())
}

/// Require a strictly increasing angular interval of at most one complete turn.
fn validate_arc_domain(start: Real, end: Real) -> GeometryResult<ParameterDomain> {
    let domain = ParameterDomain::new(start, end)?;
    let sweep = domain.end() - domain.start();
    if decided_order(compare_reals(
        &sweep,
        &(Real::from(2) * Real::pi()),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Greater
    {
        Err(GeometryError::InvalidArcSweep)
    } else {
        Ok(domain)
    }
}

/// Translate the parameter from the domain start and apply the retained traversal sign.
fn ellipse_arc_angle(arc: &EllipseArc3, domain: &ParameterDomain, parameter: &Real) -> Real {
    let delta = parameter - domain.start();
    if arc.direction > 0 {
        &arc.angle_at_start + delta
    } else {
        &arc.angle_at_start - delta
    }
}

/// Evaluate the two scaled frame directions at the signed angle and translate by the center.
fn evaluate_ellipse_arc(arc: &EllipseArc3, domain: &ParameterDomain, parameter: &Real) -> Point3 {
    let angle = ellipse_arc_angle(arc, domain, parameter);
    let sin = angle.clone().sin();
    let cos = angle.cos();
    arc.center.clone()
        + arc.x.clone() * (&arc.x_radius * cos)
        + arc.y.clone() * (&arc.y_radius * sin)
}

/// Cycle through the four trigonometric derivatives for a positive order.
/// Reversed traversal negates odd orders only.
fn evaluate_ellipse_arc_derivative(
    arc: &EllipseArc3,
    domain: &ParameterDomain,
    parameter: &Real,
    order: usize,
) -> Vector3 {
    let angle = ellipse_arc_angle(arc, domain, parameter);
    let sin = angle.clone().sin();
    let cos = angle.cos();
    let (cos_derivative, sin_derivative) = match order % 4 {
        0 => (cos, sin),
        1 => (-sin, cos),
        2 => (-cos, -sin),
        3 => (sin, -cos),
        _ => unreachable!("modulo four"),
    };
    let derivative = arc.x.clone() * (&arc.x_radius * cos_derivative)
        + arc.y.clone() * (&arc.y_radius * sin_derivative);
    if arc.direction > 0 || order.is_multiple_of(2) {
        derivative
    } else {
        -derivative
    }
}

/// Use the former terminal angle as the initial angle and negate traversal on the same domain.
fn reversed_ellipse_arc(arc: &EllipseArc3, domain: &ParameterDomain) -> EllipseArc3 {
    EllipseArc3 {
        angle_at_start: ellipse_arc_angle(arc, domain, domain.end()),
        direction: -arc.direction,
        ..arc.clone()
    }
}

/// Split a circle or ellipse at an interior parameter, keeping its original
/// chart and family and setting the second piece’s phase at the join.
fn split_ellipse_arc(
    arc: &EllipseArc3,
    domain: &ParameterDomain,
    parameter: &Real,
    kind: Curve3Kind,
) -> GeometryResult<(Curve3, Curve3)> {
    let right_angle = ellipse_arc_angle(arc, domain, parameter);
    let left_geometry = arc.clone();
    let right_geometry = EllipseArc3 {
        angle_at_start: right_angle,
        ..arc.clone()
    };
    let left_domain = ParameterDomain::new(domain.start().clone(), parameter.clone())?;
    let right_domain = ParameterDomain::new(parameter.clone(), domain.end().clone())?;
    let wrap = |geometry| match kind {
        Curve3Kind::CircleArc => CurveGeometry3::CircleArc(geometry),
        Curve3Kind::EllipseArc => CurveGeometry3::EllipseArc(geometry),
        Curve3Kind::Line
        | Curve3Kind::RationalBezier
        | Curve3Kind::Nurbs
        | Curve3Kind::AffineImage
        | Curve3Kind::Rotation
        | Curve3Kind::Translation
        | Curve3Kind::TensorImage
        | Curve3Kind::PlanarImage => {
            unreachable!("ellipse split kind")
        }
    };
    Ok((
        Curve3::from_parts(wrap(left_geometry), left_domain),
        Curve3::from_parts(wrap(right_geometry), right_domain),
    ))
}

/// Enclose the supporting ellipse in a cube using the larger radius.
/// The bound ignores trimming and requires a decided radius comparison.
fn ellipse_arc_conservative_bounds(arc: &EllipseArc3) -> GeometryResult<Aabb> {
    let radius = if decided_order(compare_reals(
        &arc.x_radius,
        &arc.y_radius,
        crate::STRICT_PREDICATES,
    ))? == Ordering::Greater
    {
        &arc.x_radius
    } else {
        &arc.y_radius
    };
    Ok(Aabb::new(
        Point3::new(
            &arc.center.x - radius,
            &arc.center.y - radius,
            &arc.center.z - radius,
        ),
        Point3::new(
            &arc.center.x + radius,
            &arc.center.y + radius,
            &arc.center.z + radius,
        ),
    ))
}

/// Enclose a ball by extending the center along each world axis by its nonnegative radius.
fn centered_cube_bounds(center: &Point3, radius: &Real) -> Aabb {
    Aabb::new(
        Point3::new(&center.x - radius, &center.y - radius, &center.z - radius),
        Point3::new(&center.x + radius, &center.y + radius, &center.z + radius),
    )
}

/// Sweep the profile’s entire enclosure about the axis. A failed profile bound propagates.
fn revolution_bounds(surface: &RevolutionSurface) -> GeometryResult<Aabb> {
    rotation_bounds(
        &surface.profile.bounds()?,
        &surface.axis_origin,
        &surface.axis,
    )
}

/// Bound axial distance and squared radial distance at all eight box corners.
/// The former is linear and the latter convex, so their maxima bound the box.
/// Project the full radial disk onto each world axis using the unit axis direction.
/// Order and square-root failures propagate without publishing partial bounds.
fn rotation_bounds(bounds: &Aabb, axis_origin: &Point3, axis: &Vector3) -> GeometryResult<Aabb> {
    let xs = [&bounds.mins.x, &bounds.maxs.x];
    let ys = [&bounds.mins.y, &bounds.maxs.y];
    let zs = [&bounds.mins.z, &bounds.maxs.z];
    let first_offset = Vector3::from_xyz(
        xs[0] - &axis_origin.x,
        ys[0] - &axis_origin.y,
        zs[0] - &axis_origin.z,
    );
    let first_axial = axis.dot(&first_offset);
    let first_radial = first_offset - axis.clone() * first_axial.clone();
    let mut axial_min = first_axial.clone();
    let mut axial_max = first_axial;
    let mut radius_squared = first_radial.norm_squared();
    for x in xs {
        for y in ys {
            for z in zs {
                let offset =
                    Vector3::from_xyz(x - &axis_origin.x, y - &axis_origin.y, z - &axis_origin.z);
                let axial = axis.dot(&offset);
                update_bound_min(&mut axial_min, &axial)?;
                update_bound_max(&mut axial_max, &axial)?;
                let radial = offset - axis.clone() * axial;
                update_bound_max(&mut radius_squared, &radial.norm_squared())?;
            }
        }
    }
    let radius = radius_squared.sqrt().map_err(GeometryError::Numeric)?;
    let coordinate_bounds =
        |origin: &Real, axis_component: &Real| -> GeometryResult<(Real, Real)> {
            let first_axial = axis_component * &axial_min;
            let second_axial = axis_component * &axial_max;
            let (axial_low, axial_high) = if decided_order(compare_reals(
                &first_axial,
                &second_axial,
                crate::STRICT_PREDICATES,
            ))? == Ordering::Greater
            {
                (second_axial, first_axial)
            } else {
                (first_axial, second_axial)
            };
            let radial_factor = (Real::one() - axis_component * axis_component)
                .sqrt()
                .map_err(GeometryError::Numeric)?;
            let radial_extent = &radius * radial_factor;
            Ok((
                origin + axial_low - &radial_extent,
                origin + axial_high + radial_extent,
            ))
        };
    let (min_x, max_x) = coordinate_bounds(&axis_origin.x, &axis.0[0])?;
    let (min_y, max_y) = coordinate_bounds(&axis_origin.y, &axis.0[1])?;
    let (min_z, max_z) = coordinate_bounds(&axis_origin.z, &axis.0[2])?;
    Ok(Aabb::new(
        Point3::new(min_x, min_y, min_z),
        Point3::new(max_x, max_y, max_z),
    ))
}

/// Translate a point to the unit axis frame, rotate its displacement and translate back.
fn rotate_point_about_axis(
    point: &Point3,
    axis_origin: &Point3,
    axis: &Vector3,
    angle: &Real,
) -> Point3 {
    let relative = point - axis_origin;
    axis_origin.clone() + rotate_vector_about_axis(&relative, axis, angle)
}

/// Keep the axial component and rotate the perpendicular component by the signed angle.
fn rotate_vector_about_axis(vector: &Vector3, axis: &Vector3, angle: &Real) -> Vector3 {
    let axial = axis.clone() * axis.dot(vector);
    let radial = vector - &axial;
    let sin = angle.clone().sin();
    let cos = angle.clone().cos();
    axial + radial.clone() * cos + axis.cross(&radial) * sin
}

/// Flatten a validated rectangular net in row order. Positive weights put every
/// surface point in the convex hull of these affine controls.
fn exact_surface_control_bounds(control_points: &[Vec<Point3>]) -> GeometryResult<Aabb> {
    let points = control_points
        .iter()
        .flat_map(|row| row.iter())
        .cloned()
        .collect::<Vec<_>>();
    exact_point_bounds(&points)
}

/// Accumulate coordinate extrema for a nonempty slice. An undecided comparison aborts the box.
fn exact_point_bounds(points: &[Point3]) -> GeometryResult<Aabb> {
    let first = &points[0];
    let mut mins = first.clone();
    let mut maxs = first.clone();
    for point in &points[1..] {
        update_bound_min(&mut mins.x, &point.x)?;
        update_bound_min(&mut mins.y, &point.y)?;
        update_bound_min(&mut mins.z, &point.z)?;
        update_bound_max(&mut maxs.x, &point.x)?;
        update_bound_max(&mut maxs.y, &point.y)?;
        update_bound_max(&mut maxs.z, &point.z)?;
    }
    Ok(Aabb::new(mins, maxs))
}

/// Replace a running minimum only after proving a strict decrease.
fn update_bound_min(current: &mut Real, candidate: &Real) -> GeometryResult<()> {
    if decided_order(compare_reals(candidate, current, crate::STRICT_PREDICATES))? == Ordering::Less
    {
        *current = candidate.clone();
    }
    Ok(())
}

/// Replace a running maximum only after proving a strict increase.
fn update_bound_max(current: &mut Real, candidate: &Real) -> GeometryResult<()> {
    if decided_order(compare_reals(candidate, current, crate::STRICT_PREDICATES))?
        == Ordering::Greater
    {
        *current = candidate.clone();
    }
    Ok(())
}

/// Pair equally sized control and weight slices in source order to form homogeneous coefficients.
fn weighted_controls(points: &[Point3], weights: &[Real]) -> Vec<HomogeneousPoint3> {
    points
        .iter()
        .zip(weights)
        .map(|(point, weight)| HomogeneousPoint3::from_affine(point, weight))
        .collect()
}

/// Evaluate every row at u and the resulting column at v before projecting.
/// Empty nets and failed weight division are explicit errors.
fn evaluate_tensor_bezier(
    controls: &[Vec<HomogeneousPoint3>],
    parameter: &Point2,
) -> GeometryResult<Point3> {
    let u_values = controls
        .iter()
        .map(|row| {
            evaluate_homogeneous_bezier_value(row, &parameter.x)
                .ok_or(GeometryError::InvalidControlNetShape)
        })
        .collect::<GeometryResult<Vec<_>>>()?;
    evaluate_homogeneous_bezier_value(&u_values, &parameter.y)
        .ok_or(GeometryError::InvalidControlNetShape)?
        .project()
}

/// Evaluate the homogeneous position and both derivatives in row order,
/// then apply the quotient rule with the same weight for each partial.
fn evaluate_tensor_bezier_partials(
    controls: &[Vec<HomogeneousPoint3>],
    parameter: &Point2,
) -> GeometryResult<SurfacePartials> {
    let u_values = controls
        .iter()
        .map(|row| {
            evaluate_homogeneous_bezier_value(row, &parameter.x)
                .ok_or(GeometryError::InvalidControlNetShape)
        })
        .collect::<GeometryResult<Vec<_>>>()?;
    let u_derivatives = controls
        .iter()
        .map(|row| {
            evaluate_homogeneous_bezier_derivative_value(row, &parameter.x)
                .ok_or(GeometryError::InvalidControlNetShape)
        })
        .collect::<GeometryResult<Vec<_>>>()?;
    let value = evaluate_homogeneous_bezier_value(&u_values, &parameter.y)
        .ok_or(GeometryError::InvalidControlNetShape)?;
    let u_derivative = evaluate_homogeneous_bezier_value(&u_derivatives, &parameter.y)
        .ok_or(GeometryError::InvalidControlNetShape)?;
    let v_derivative = evaluate_homogeneous_bezier_derivative_value(&u_values, &parameter.y)
        .ok_or(GeometryError::InvalidControlNetShape)?;
    Ok(SurfacePartials::from_coordinates(
        project_homogeneous_derivative(&value, &u_derivative)?,
        project_homogeneous_derivative(&value, &v_derivative)?,
    ))
}

/// Project the value of the native two-axis de Boor evaluation, propagating
/// span, derivative-buffer and division failures from the shared evaluator.
fn evaluate_tensor_nurbs(
    surface: &NurbsSurface,
    domain: &SurfaceDomain,
    parameter: &Point2,
) -> GeometryResult<Point3> {
    let (value, _, _) = evaluate_tensor_nurbs_homogeneous(surface, domain, parameter)?;
    value.project()
}

/// Apply the quotient rule to both homogeneous spline derivatives on the chosen spans.
fn evaluate_tensor_nurbs_partials(
    surface: &NurbsSurface,
    domain: &SurfaceDomain,
    parameter: &Point2,
) -> GeometryResult<SurfacePartials> {
    let (value, u_derivative, v_derivative) =
        evaluate_tensor_nurbs_homogeneous(surface, domain, parameter)?;
    Ok(SurfacePartials::from_coordinates(
        project_homogeneous_derivative(&value, &u_derivative)?,
        project_homogeneous_derivative(&value, &v_derivative)?,
    ))
}

/// Require represented closed domains. Evaluate each row and its u derivative,
/// then interpolate values and derivatives along v. Return position and both
/// first derivatives before division, retaining the native knot scales.
fn evaluate_tensor_nurbs_homogeneous(
    surface: &NurbsSurface,
    domain: &SurfaceDomain,
    parameter: &Point2,
) -> GeometryResult<(HomogeneousPoint3, HomogeneousPoint3, HomogeneousPoint3)> {
    let SurfaceParameterDomain::Closed(u_domain) = &domain.u else {
        return Err(GeometryError::InvalidParameterDomain);
    };
    let SurfaceParameterDomain::Closed(v_domain) = &domain.v else {
        return Err(GeometryError::InvalidParameterDomain);
    };
    let controls = surface.homogeneous_controls();
    let u_count = controls[0].len();
    let v_count = controls.len();
    let u_span = find_span(
        &parameter.x,
        &u_domain.represented_domain()?,
        surface.u_degree,
        u_count,
        &surface.u_knots,
    )?;
    let v_span = find_span(
        &parameter.y,
        &v_domain.represented_domain()?,
        surface.v_degree,
        v_count,
        &surface.v_knots,
    )?;
    let u_jets = controls
        .iter()
        .map(|row| {
            evaluate_homogeneous_de_boor_jet(
                row,
                &surface.u_knots,
                surface.u_degree,
                u_span,
                &parameter.x,
            )
        })
        .collect::<GeometryResult<Vec<_>>>()?;
    let u_values = u_jets
        .iter()
        .map(|(value, _)| value.clone())
        .collect::<Vec<_>>();
    let u_derivatives = u_jets
        .into_iter()
        .map(|(_, derivative)| derivative)
        .collect::<Vec<_>>();
    let (value, v_derivative) = evaluate_homogeneous_de_boor_jet(
        &u_values,
        &surface.v_knots,
        surface.v_degree,
        v_span,
        &parameter.y,
    )?;
    let (u_derivative, _) = evaluate_homogeneous_de_boor_jet(
        &u_derivatives,
        &surface.v_knots,
        surface.v_degree,
        v_span,
        &parameter.y,
    )?;
    Ok((value, u_derivative, v_derivative))
}

/// Evaluate a nonempty Bernstein net before dividing by its weight. Empty
/// input and numeric projection failures have distinct errors.
fn evaluate_homogeneous_bezier(
    controls: &[HomogeneousPoint3],
    parameter: &Real,
) -> GeometryResult<Point3> {
    evaluate_homogeneous_bezier_value(controls, parameter)
        .ok_or(GeometryError::TooFewControlPoints)?
        .project()
}

/// Reduce successive adjacent pairs by de Casteljau in four dimensions.
/// Each level owns its coefficients. An empty input has no value.
fn evaluate_homogeneous_bezier_value(
    controls: &[HomogeneousPoint3],
    parameter: &Real,
) -> Option<HomogeneousPoint3> {
    let mut level = controls.to_vec();
    while level.len() > 1 {
        level = level
            .windows(2)
            .map(|pair| pair[0].lerp(&pair[1], parameter))
            .collect();
    }
    level.pop()
}

/// Evaluate the degree-scaled first differences. Fewer than two controls
/// supply no derivative net.
fn evaluate_homogeneous_bezier_derivative_value(
    controls: &[HomogeneousPoint3],
    parameter: &Real,
) -> Option<HomogeneousPoint3> {
    if controls.len() < 2 {
        return None;
    }
    let degree = Real::from((controls.len() - 1) as u64);
    let derivative_controls = controls
        .windows(2)
        .map(|pair| HomogeneousPoint3 {
            x: (&pair[1].x - &pair[0].x) * &degree,
            y: (&pair[1].y - &pair[0].y) * &degree,
            z: (&pair[1].z - &pair[0].z) * &degree,
            w: (&pair[1].w - &pair[0].w) * &degree,
        })
        .collect::<Vec<_>>();
    evaluate_homogeneous_bezier_value(&derivative_controls, parameter)
}

/// Build homogeneous derivatives through the requested order and solve the
/// quotient recurrence. Above the polynomial degree only the homogeneous
/// derivatives vanish in general. Buffer and division failures propagate.
fn evaluate_rational_bezier_derivative(
    curve: &RationalBezier3,
    parameter: &Real,
    order: usize,
) -> GeometryResult<Vector3> {
    let mut jets = derivative_jet_buffer(order)?;
    let mut derivative_controls = curve.homogeneous_controls().to_vec();
    let degree = derivative_controls.len() - 1;
    jets.push(
        evaluate_homogeneous_bezier_value(&derivative_controls, parameter)
            .ok_or(GeometryError::TooFewControlPoints)?,
    );
    for derivative_order in 1..=order {
        if derivative_order > degree {
            jets.push(homogeneous_zero());
            continue;
        }
        let factor = Real::from((degree - derivative_order + 1) as u64);
        derivative_controls = derivative_controls
            .windows(2)
            .map(|pair| homogeneous_difference_scaled(&pair[1], &pair[0], &factor))
            .collect();
        jets.push(
            evaluate_homogeneous_bezier_value(&derivative_controls, parameter)
                .ok_or(GeometryError::TooFewControlPoints)?,
        );
    }
    project_homogeneous_derivative_order(&jets, order)
}

/// Select the right-hand nonempty span at interior knots and the final span
/// at the closed upper endpoint. Missing spans and unresolved comparisons fail.
fn find_span(
    parameter: &Real,
    domain: &ParameterDomain,
    degree: usize,
    control_count: usize,
    knots: &[Real],
) -> GeometryResult<usize> {
    if decided_order(compare_reals(
        parameter,
        domain.end(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal
    {
        return Ok(control_count - 1);
    }
    for span in degree..control_count {
        let after_start = decided_order(compare_reals(
            &knots[span],
            parameter,
            crate::STRICT_PREDICATES,
        ))?;
        let before_end = decided_order(compare_reals(
            parameter,
            &knots[span + 1],
            crate::STRICT_PREDICATES,
        ))?;
        if matches!(after_start, Ordering::Less | Ordering::Equal) && before_end == Ordering::Less {
            return Ok(span);
        }
    }
    Err(GeometryError::InvalidParameterDomain)
}

/// Evaluate a preselected spline span and project the position from its first-order jet.
fn evaluate_homogeneous_de_boor(
    controls: &[HomogeneousPoint3],
    knots: &[Real],
    degree: usize,
    span: usize,
    parameter: &Real,
) -> GeometryResult<Point3> {
    evaluate_homogeneous_de_boor_jet(controls, knots, degree, span, parameter)?
        .0
        .project()
}

/// Compute the requested spatial derivative from all homogeneous derivatives
/// through that order on the caller-selected knot span.
fn evaluate_homogeneous_de_boor_derivative(
    controls: &[HomogeneousPoint3],
    knots: &[Real],
    degree: usize,
    span: usize,
    parameter: &Real,
    order: usize,
) -> GeometryResult<Vector3> {
    let jets = evaluate_homogeneous_de_boor_jets(controls, knots, degree, span, parameter, order)?;
    project_homogeneous_derivative_order(&jets, order)
}

/// Return position and first derivative in homogeneous coordinates on one active knot span.
fn evaluate_homogeneous_de_boor_jet(
    controls: &[HomogeneousPoint3],
    knots: &[Real],
    degree: usize,
    span: usize,
    parameter: &Real,
) -> GeometryResult<(HomogeneousPoint3, HomogeneousPoint3)> {
    let jets = evaluate_homogeneous_de_boor_jets(controls, knots, degree, span, parameter, 1)?;
    Ok((jets[0].clone(), jets[1].clone()))
}

/// Differentiate de Boor interpolation on the supplied nonempty span. Each
/// order k adds k times the preceding difference divided by the knot gap.
/// Store orders zero through the requested order for each active control.
/// Invalid divisions and refused jet reservations propagate.
fn evaluate_homogeneous_de_boor_jets(
    controls: &[HomogeneousPoint3],
    knots: &[Real],
    degree: usize,
    span: usize,
    parameter: &Real,
    order: usize,
) -> GeometryResult<Vec<HomogeneousPoint3>> {
    let zero = homogeneous_zero();
    let mut level = controls[(span - degree)..=span]
        .iter()
        .cloned()
        .map(|value| {
            let mut jets = derivative_jet_buffer(order)?;
            jets.push(value);
            jets.extend(std::iter::repeat_n(zero.clone(), order));
            Ok(jets)
        })
        .collect::<GeometryResult<Vec<_>>>()?;
    for stage in 1..=degree {
        for local in (stage..=degree).rev() {
            let knot_index = span - degree + local;
            let denominator = &knots[knot_index + degree - stage + 1] - &knots[knot_index];
            let alpha = ((parameter - &knots[knot_index]) / &denominator)
                .map_err(GeometryError::Numeric)?;
            let alpha_derivative = (Real::one() / &denominator).map_err(GeometryError::Numeric)?;
            let left = &level[local - 1];
            let right = &level[local];
            let mut jets = derivative_jet_buffer(order)?;
            jets.push(left[0].lerp(&right[0], &alpha));
            for derivative_order in 1..=order {
                let base = left[derivative_order].lerp(&right[derivative_order], &alpha);
                let factor = Real::from(derivative_order as u64) * &alpha_derivative;
                jets.push(homogeneous_add(
                    &base,
                    &homogeneous_difference_scaled(
                        &right[derivative_order - 1],
                        &left[derivative_order - 1],
                        &factor,
                    ),
                ));
            }
            level[local] = jets;
        }
    }
    Ok(level.pop().expect("a degree-d span has d+1 jet buffers"))
}

/// Reserves one complete derivative buffer before evaluating its entries.
/// Address-space overflow and allocator refusal are distinct typed failures.
/// This does not bound scalar allocations or total work across all buffers.
fn derivative_jet_buffer<T>(order: usize) -> GeometryResult<Vec<T>> {
    let count = order
        .checked_add(1)
        .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
    crate::reservation::reserved_geometry_buffer(count)
}

/// Zero derivative in all four components, including the weight derivative.
fn homogeneous_zero() -> HomogeneousPoint3 {
    HomogeneousPoint3 {
        x: Real::zero(),
        y: Real::zero(),
        z: Real::zero(),
        w: Real::zero(),
    }
}

/// Scale the componentwise difference for a derivative control or interpolation correction.
fn homogeneous_difference_scaled(
    left: &HomogeneousPoint3,
    right: &HomogeneousPoint3,
    factor: &Real,
) -> HomogeneousPoint3 {
    HomogeneousPoint3 {
        x: (&left.x - &right.x) * factor,
        y: (&left.y - &right.y) * factor,
        z: (&left.z - &right.z) * factor,
        w: (&left.w - &right.w) * factor,
    }
}

/// Combine the interpolated jet term with its four-component product-rule correction.
fn homogeneous_add(left: &HomogeneousPoint3, right: &HomogeneousPoint3) -> HomogeneousPoint3 {
    HomogeneousPoint3 {
        x: &left.x + &right.x,
        y: &left.y + &right.y,
        z: &left.z + &right.z,
        w: &left.w + &right.w,
    }
}

/// Given consecutive derivatives through the requested order, solve `N = w P`
/// for derivatives of the affine position P in increasing order. Each step
/// uses the original weight. Reservation or scalar division may fail.
fn project_homogeneous_derivative_order(
    jets: &[HomogeneousPoint3],
    order: usize,
) -> GeometryResult<Vector3> {
    let mut derivatives = derivative_jet_buffer(order)?;
    derivatives.push(divide_vector_by_real(
        Vector3::from_xyz(jets[0].x.clone(), jets[0].y.clone(), jets[0].z.clone()),
        &jets[0].w,
    )?);
    for derivative_order in 1..=order {
        let mut numerator = Vector3::from_xyz(
            jets[derivative_order].x.clone(),
            jets[derivative_order].y.clone(),
            jets[derivative_order].z.clone(),
        );
        for weight_order in 1..=derivative_order {
            let coefficient =
                binomial_real(derivative_order, weight_order)? * &jets[weight_order].w;
            numerator =
                numerator - derivatives[derivative_order - weight_order].clone() * coefficient;
        }
        derivatives.push(divide_vector_by_real(numerator, &jets[0].w)?);
    }
    Ok(derivatives.pop().expect("positive derivative order"))
}

/// Divide spatial components in order and preserve the first scalar failure.
fn divide_vector_by_real(vector: Vector3, denominator: &Real) -> GeometryResult<Vector3> {
    Ok(Vector3::from_xyz(
        (vector.0[0].clone() / denominator).map_err(GeometryError::Numeric)?,
        (vector.0[1].clone() / denominator).map_err(GeometryError::Numeric)?,
        (vector.0[2].clone() / denominator).map_err(GeometryError::Numeric)?,
    ))
}

/// Average the next degree knots per control on a positive-degree clamped axis,
/// then rescale each average to the unit domain for the affine lattice test.
fn normalized_greville_coordinates(
    count: usize,
    degree: usize,
    knots: &[Real],
    domain_start: &Real,
    domain_span: &Real,
) -> GeometryResult<Vec<Real>> {
    let degree_scalar = Real::from(u128::try_from(degree).expect("usize is representable as u128"));
    (0..count)
        .map(|index| {
            let sum = knots[index + 1..=index + degree]
                .iter()
                .fold(Real::zero(), |sum, knot| sum + knot);
            let greville = (sum / &degree_scalar).map_err(GeometryError::Numeric)?;
            ((greville - domain_start) / domain_span).map_err(GeometryError::Numeric)
        })
        .collect()
}

/// Evaluate the exact binomial coefficient for k ≤ n using the shorter product.
fn binomial_real(n: usize, k: usize) -> GeometryResult<Real> {
    let k = k.min(n - k);
    let mut result = Real::one();
    for index in 1..=k {
        result = (result * Real::from((n + 1 - index) as u64) / Real::from(index as u64))
            .map_err(GeometryError::Numeric)?;
    }
    Ok(result)
}

/// Evaluate `(N′w − Nw′)/w²` on each coordinate with a shared denominator.
/// A failed division remains a numeric error.
fn project_homogeneous_derivative(
    value: &HomogeneousPoint3,
    derivative: &HomogeneousPoint3,
) -> GeometryResult<Vector3> {
    let denominator = &value.w * &value.w;
    Ok(Vector3::from_xyz(
        ((&derivative.x * &value.w - &value.x * &derivative.w) / &denominator)
            .map_err(GeometryError::Numeric)?,
        ((&derivative.y * &value.w - &value.y * &derivative.w) / &denominator)
            .map_err(GeometryError::Numeric)?,
        ((&derivative.z * &value.w - &value.z * &derivative.w) / denominator)
            .map_err(GeometryError::Numeric)?,
    ))
}

/// Require a strict interior split. Endpoints and exterior values both give
/// `SplitAtBoundary`. Inconclusive comparisons retain their predicate errors.
fn require_interior_parameter(domain: &ParameterDomain, parameter: &Real) -> GeometryResult<()> {
    let after_start = decided_order(compare_reals(
        parameter,
        domain.start(),
        crate::STRICT_PREDICATES,
    ))?;
    let before_end = decided_order(compare_reals(
        parameter,
        domain.end(),
        crate::STRICT_PREDICATES,
    ))?;
    if after_start == Ordering::Greater && before_end == Ordering::Less {
        Ok(())
    } else {
        Err(GeometryError::SplitAtBoundary)
    }
}

/// Take both boundary chains of the de Casteljau triangle of a nonempty net.
/// The two nets share the split point and both follow the original traversal.
fn split_homogeneous_bezier(
    controls: &[HomogeneousPoint3],
    parameter: &Real,
) -> (Vec<HomogeneousPoint3>, Vec<HomogeneousPoint3>) {
    let mut level = controls.to_vec();
    let mut left = Vec::with_capacity(controls.len());
    let mut right = Vec::with_capacity(controls.len());
    left.push(level[0].clone());
    right.push(level[level.len() - 1].clone());
    while level.len() > 1 {
        level = level
            .windows(2)
            .map(|pair| pair[0].lerp(&pair[1], parameter))
            .collect();
        left.push(level[0].clone());
        right.push(level[level.len() - 1].clone());
    }
    right.reverse();
    (left, right)
}

/// Project the split net and reinstate any independently known constant axes
/// before validating the new positive-weight curve.
fn rational_bezier_from_homogeneous(
    controls: Vec<HomogeneousPoint3>,
    constant_coordinates: Option<&[Option<Real>; 3]>,
) -> GeometryResult<Curve3> {
    let mut points = Vec::with_capacity(controls.len());
    let mut weights = Vec::with_capacity(controls.len());
    for control in controls {
        let mut point = control.project()?;
        if let Some(constant_coordinates) = constant_coordinates {
            restore_constant_coordinates(&mut point, constant_coordinates);
        }
        points.push(point);
        weights.push(control.w);
    }
    Curve3::rational_bezier(points, weights)
}

/// Split every row at the same u and validate the two resulting unit charts.
fn split_rational_bezier_surface_u(
    surface: &RationalBezierSurface,
    parameter: &Real,
) -> GeometryResult<(Surface, Surface)> {
    let mut left = Vec::with_capacity(surface.control_points.len());
    let mut right = Vec::with_capacity(surface.control_points.len());
    for row in surface.homogeneous_controls() {
        let (left_row, right_row) = split_homogeneous_bezier(row, parameter);
        left.push(left_row);
        right.push(right_row);
    }
    Ok((
        rational_bezier_surface_from_homogeneous(left)?,
        rational_bezier_surface_from_homogeneous(right)?,
    ))
}

/// Split columns by transposition and restore v rows before validating the two unit charts.
fn split_rational_bezier_surface_v(
    surface: &RationalBezierSurface,
    parameter: &Real,
) -> GeometryResult<(Surface, Surface)> {
    let transposed = transpose_homogeneous_grid(surface.homogeneous_controls());
    let mut left = Vec::with_capacity(transposed.len());
    let mut right = Vec::with_capacity(transposed.len());
    for column in &transposed {
        let (left_column, right_column) = split_homogeneous_bezier(column, parameter);
        left.push(left_column);
        right.push(right_column);
    }
    Ok((
        rational_bezier_surface_from_homogeneous(transpose_homogeneous_grid(&left))?,
        rational_bezier_surface_from_homogeneous(transpose_homogeneous_grid(&right))?,
    ))
}

/// Project the entire net and check its shape and weights through the surface constructor.
fn rational_bezier_surface_from_homogeneous(
    controls: Vec<Vec<HomogeneousPoint3>>,
) -> GeometryResult<Surface> {
    let (points, weights) = project_homogeneous_grid(controls)?;
    Surface::rational_bezier(points, weights)
}

/// Insert the split knot in every row. All rows share the resulting pair of u
/// knot vectors and both children retain the original v chart.
fn split_nurbs_surface_u(
    surface: &NurbsSurface,
    parameter: &Real,
) -> GeometryResult<(Surface, Surface)> {
    let mut left = Vec::with_capacity(surface.control_points.len());
    let mut right = Vec::with_capacity(surface.control_points.len());
    let mut left_knots = None;
    let mut right_knots = None;
    for row in surface.homogeneous_controls() {
        let (left_row, row_left_knots, right_row, row_right_knots) = split_nurbs_homogeneous(
            surface.u_degree,
            row.clone(),
            surface.u_knots.clone(),
            parameter,
        )?;
        left.push(left_row);
        right.push(right_row);
        left_knots.get_or_insert(row_left_knots);
        right_knots.get_or_insert(row_right_knots);
    }
    Ok((
        nurbs_surface_from_homogeneous(
            surface.u_degree,
            surface.v_degree,
            left,
            left_knots.expect("nonempty control net"),
            surface.v_knots.clone(),
        )?,
        nurbs_surface_from_homogeneous(
            surface.u_degree,
            surface.v_degree,
            right,
            right_knots.expect("nonempty control net"),
            surface.v_knots.clone(),
        )?,
    ))
}

/// Insert the split knot in every column. Restore row order and keep the original
/// u knots while clamping each new v interval at the common boundary.
fn split_nurbs_surface_v(
    surface: &NurbsSurface,
    parameter: &Real,
) -> GeometryResult<(Surface, Surface)> {
    let transposed = transpose_homogeneous_grid(surface.homogeneous_controls());
    let mut left = Vec::with_capacity(transposed.len());
    let mut right = Vec::with_capacity(transposed.len());
    let mut left_knots = None;
    let mut right_knots = None;
    for column in transposed {
        let (left_column, column_left_knots, right_column, column_right_knots) =
            split_nurbs_homogeneous(surface.v_degree, column, surface.v_knots.clone(), parameter)?;
        left.push(left_column);
        right.push(right_column);
        left_knots.get_or_insert(column_left_knots);
        right_knots.get_or_insert(column_right_knots);
    }
    Ok((
        nurbs_surface_from_homogeneous(
            surface.u_degree,
            surface.v_degree,
            transpose_homogeneous_grid(&left),
            surface.u_knots.clone(),
            left_knots.expect("nonempty control net"),
        )?,
        nurbs_surface_from_homogeneous(
            surface.u_degree,
            surface.v_degree,
            transpose_homogeneous_grid(&right),
            surface.u_knots.clone(),
            right_knots.expect("nonempty control net"),
        )?,
    ))
}

/// Project a refined tensor net and revalidate both supplied knot bases and all weights.
fn nurbs_surface_from_homogeneous(
    u_degree: usize,
    v_degree: usize,
    controls: Vec<Vec<HomogeneousPoint3>>,
    u_knots: Vec<Real>,
    v_knots: Vec<Real>,
) -> GeometryResult<Surface> {
    let (points, weights) = project_homogeneous_grid(controls)?;
    Surface::nurbs(u_degree, v_degree, points, weights, u_knots, v_knots)
}

/// Separate affine positions from their weights row by row. A projection
/// failure aborts both outputs before either grid is returned.
fn project_homogeneous_grid(
    controls: Vec<Vec<HomogeneousPoint3>>,
) -> GeometryResult<AffineControlGrid> {
    let mut points = Vec::with_capacity(controls.len());
    let mut weights = Vec::with_capacity(controls.len());
    for row in controls {
        let mut point_row = Vec::with_capacity(row.len());
        let mut weight_row = Vec::with_capacity(row.len());
        for control in row {
            point_row.push(control.project()?);
            weight_row.push(control.w);
        }
        points.push(point_row);
        weights.push(weight_row);
    }
    Ok((points, weights))
}

/// Copy columns of a nonempty rectangular net into rows for subdivision along the other axis.
fn transpose_homogeneous_grid(controls: &[Vec<HomogeneousPoint3>]) -> Vec<Vec<HomogeneousPoint3>> {
    (0..controls[0].len())
        .map(|u| controls.iter().map(|row| row[u].clone()).collect())
        .collect()
}

/// Refine an interior curve knot and rebuild both pieces with the original degree and native parameters.
fn split_nurbs_curve(curve: &NurbsCurve3, parameter: &Real) -> GeometryResult<(Curve3, Curve3)> {
    let (left_controls, left_knots, right_controls, right_knots) = split_nurbs_homogeneous(
        curve.degree,
        curve.homogeneous_controls().to_vec(),
        curve.knots.clone(),
        parameter,
    )?;
    Ok((
        nurbs_from_homogeneous(curve.degree, left_controls, left_knots)?,
        nurbs_from_homogeneous(curve.degree, right_controls, right_knots)?,
    ))
}

/// Raise an interior knot’s multiplicity to the degree, then share its control
/// and clamp both knot vectors there. Reject excessive multiplicity and
/// propagate knot comparisons or coefficient divisions that fail.
fn split_nurbs_homogeneous(
    degree: usize,
    mut controls: Vec<HomogeneousPoint3>,
    mut knots: Vec<Real>,
    parameter: &Real,
) -> GeometryResult<HomogeneousNurbsSplit> {
    let mut multiplicity = knot_multiplicity(&knots, parameter)?;
    if multiplicity > degree {
        return Err(GeometryError::InvalidKnotMultiplicity);
    }
    while multiplicity < degree {
        let span = find_raw_span(parameter, degree, controls.len(), &knots)?;
        let (next_controls, next_knots) =
            insert_nurbs_knot_once(&controls, &knots, degree, span, multiplicity, parameter)?;
        controls = next_controls;
        knots = next_knots;
        multiplicity += 1;
    }
    let span = find_raw_span(parameter, degree, controls.len(), &knots)?;
    let shared = span - degree;
    let left_controls = controls[..=shared].to_vec();
    let right_controls = controls[shared..].to_vec();
    let mut left_knots = knots[..=span].to_vec();
    left_knots.push(parameter.clone());
    let mut right_knots = Vec::with_capacity(knots.len() - (span - degree));
    right_knots.push(parameter.clone());
    right_knots.extend_from_slice(&knots[(span - degree + 1)..]);
    Ok((left_controls, left_knots, right_controls, right_knots))
}

/// Count exact matches across the complete vector. An undecided equality aborts the count.
fn knot_multiplicity(knots: &[Real], parameter: &Real) -> GeometryResult<usize> {
    let mut count = 0;
    for knot in knots {
        if decided_order(compare_reals(knot, parameter, crate::STRICT_PREDICATES))?
            == Ordering::Equal
        {
            count += 1;
        }
    }
    Ok(count)
}

/// Find the half-open span containing an interior insertion parameter.
/// The upper chart endpoint is excluded and a missing span fails explicitly.
fn find_raw_span(
    parameter: &Real,
    degree: usize,
    control_count: usize,
    knots: &[Real],
) -> GeometryResult<usize> {
    for span in degree..control_count {
        let after_start = decided_order(compare_reals(
            &knots[span],
            parameter,
            crate::STRICT_PREDICATES,
        ))?;
        let before_end = decided_order(compare_reals(
            parameter,
            &knots[span + 1],
            crate::STRICT_PREDICATES,
        ))?;
        if matches!(after_start, Ordering::Less | Ordering::Equal) && before_end == Ordering::Less {
            return Ok(span);
        }
    }
    Err(GeometryError::InvalidParameterDomain)
}

/// Insert a knot of multiplicity below the degree at the supplied active span.
/// Blend only affected homogeneous controls and propagate knot-gap division errors.
fn insert_nurbs_knot_once(
    controls: &[HomogeneousPoint3],
    knots: &[Real],
    degree: usize,
    span: usize,
    multiplicity: usize,
    parameter: &Real,
) -> GeometryResult<(Vec<HomogeneousPoint3>, Vec<Real>)> {
    let old_last = controls.len() - 1;
    let mut next = Vec::with_capacity(controls.len() + 1);
    for index in 0..=old_last + 1 {
        let value = if index <= span - degree {
            controls[index].clone()
        } else if index > span - multiplicity {
            controls[index - 1].clone()
        } else {
            let denominator = &knots[index + degree] - &knots[index];
            let alpha =
                ((parameter - &knots[index]) / denominator).map_err(GeometryError::Numeric)?;
            controls[index - 1].lerp(&controls[index], &alpha)
        };
        next.push(value);
    }
    let mut next_knots = Vec::with_capacity(knots.len() + 1);
    next_knots.extend_from_slice(&knots[..=span]);
    next_knots.push(parameter.clone());
    next_knots.extend_from_slice(&knots[(span + 1)..]);
    Ok((next, next_knots))
}

/// Separate projected positions and weights and revalidate the clamped native curve.
fn nurbs_from_homogeneous(
    degree: usize,
    controls: Vec<HomogeneousPoint3>,
    knots: Vec<Real>,
) -> GeometryResult<Curve3> {
    let mut points = Vec::with_capacity(controls.len());
    let mut weights = Vec::with_capacity(controls.len());
    for control in controls {
        points.push(control.project()?);
        weights.push(control.w);
    }
    Curve3::nurbs(degree, points, weights, knots)
}

#[cfg(test)]
#[path = "geometry/periodic_tests.rs"]
mod periodic_tests;

/// Share the integration fixtures' archive transport and receiver checks with unit tests.
#[cfg(test)]
#[path = "../tests/support/model_replay.rs"]
mod model_replay;

/// Existing coordinate fixtures must keep their represented view after migration.
#[cfg(test)]
pub(crate) fn represented_test_surface_parameter(point: hypercurve::CurvePoint2) -> Point2 {
    let coordinates = point.coordinates().expect("represented pcurve fixture");
    Point2::new(coordinates.x().clone(), coordinates.y().clone())
}

/// Exact geometry, validation, section and replay witnesses for the spatial kernel.
#[cfg(test)]
mod tests {
    /// Keep the two represented coordinates when entering a selected-point API.
    fn retained_uv(point: &super::Point2) -> hypercurve::CurvePoint2 {
        hypercurve::Point2::new(point.x.clone(), point.y.clone()).into()
    }

    use super::*;
    use hyperlimit::point3_equal;
    use hyperreal::Rational;

    /// Lift a signed fixture integer into the exact scalar domain.
    fn r(value: i32) -> Real {
        Real::from(value)
    }

    /// Construct an expected ratio without passing through a floating-point value.
    fn q(numerator: i64, denominator: u64) -> Real {
        Real::new(Rational::fraction(numerator, denominator).unwrap())
    }

    /// Locate a fixture point at three exact integer coordinates.
    fn p(x: i32, y: i32, z: i32) -> Point3 {
        Point3::new(r(x), r(y), r(z))
    }

    /// Require decided spatial equality under the test oracle policy.
    fn assert_points_equal(left: &Point3, right: &Point3) {
        assert_eq!(
            point3_equal(left, right, crate::TEST_ORACLE_PREDICATES).value(),
            Some(true)
        );
    }

    /// Check the oriented integral about the conic center on full and partial arcs, invalid bounds and a clipped line.
    #[test]
    fn analytic_area_vectors_preserve_native_domains_and_orientation() {
        for (a, b) in [(r(2), r(2)), (r(2), r(3))] {
            let curve = if a == b {
                Curve3::circle_arc(
                    p(7, -4, 2),
                    Vector3::x(),
                    Vector3::y(),
                    a.clone(),
                    r(0),
                    Real::tau(),
                )
            } else {
                Curve3::ellipse_arc(
                    p(7, -4, 2),
                    Vector3::x(),
                    Vector3::y(),
                    a.clone(),
                    b.clone(),
                    r(0),
                    Real::tau(),
                )
            }
            .unwrap();
            for (start, end) in [
                (r(0), Real::tau()),
                (Real::pi() * q(1, 6), Real::pi() * q(1, 3)),
            ] {
                let expected = Vector3::z() * (&a * &b * (&end - &start));
                let area = curve
                    .analytic_area_vector(&start, &end, &p(7, -4, 2))
                    .unwrap()
                    .unwrap();
                assert_eq!(
                    point3_equal(
                        &Point3::from(area),
                        &Point3::from(expected.clone()),
                        crate::STRICT_PREDICATES
                    )
                    .value(),
                    Some(true)
                );
                let reversed = curve
                    .analytic_area_vector(&end, &start, &p(7, -4, 2))
                    .unwrap()
                    .unwrap();
                assert_eq!(
                    point3_equal(
                        &Point3::from(reversed),
                        &Point3::from(-expected),
                        crate::STRICT_PREDICATES
                    )
                    .value(),
                    Some(true)
                );
            }
            assert_eq!(
                curve
                    .analytic_area_vector(&r(-1), &r(0), &p(0, 0, 0))
                    .unwrap_err(),
                GeometryError::ParameterOutsideDomain
            );
        }
        let line = Curve3::line(p(1, 0, 0), p(0, 2, 0)).unwrap();
        assert_eq!(
            point3_equal(
                &Point3::from(
                    line.analytic_area_vector(&q(1, 4), &q(3, 4), &p(0, 0, 0))
                        .unwrap()
                        .unwrap()
                ),
                &p(0, 0, 1),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(true)
        );
    }

    /// Map one contact on a scaled plane to π/6 on a quarter circle and π/3 after reversal.
    #[test]
    fn circular_clipping_preserves_angular_parameter_correspondence() {
        let plane =
            Surface::plane(p(0, -20, -20), Vector3::y() * r(40), Vector3::z() * r(40)).unwrap();
        let spatial = Curve3::circle_arc(
            p(0, 5, 0),
            Vector3::y(),
            Vector3::z(),
            r(2),
            Real::zero(),
            Real::pi() * q(1, 2),
        )
        .unwrap();
        let trace = SurfaceIntersectionCurve::on_plane(spatial, &plane).unwrap();
        let uv = Point2::new((r(25) + r(3).sqrt().unwrap()) * q(1, 40), q(21, 40));
        for (trace, expected) in [
            (trace.clone(), Real::pi() * q(1, 6)),
            (trace.reversed().unwrap(), Real::pi() * q(1, 3)),
        ] {
            let carrier = trace
                .first_pcurve()
                .clipping_carriers()
                .unwrap()
                .unwrap()
                .pop()
                .unwrap();
            assert_eq!(carrier.curve.family(), CurveFamily2::CircularArc);
            let local = Pcurve::new(carrier.curve.clone())
                .parameters_at_point(&retained_uv(&uv))
                .unwrap();
            assert_eq!(local.len(), 1);
            let spatial_parameter = carrier
                .spatial_parameter_at(&local[0].curve_parameter())
                .unwrap()
                .try_real()
                .unwrap()
                .clone();
            assert_eq!(
                hyperlimit::compare_reals(&spatial_parameter, &expected, crate::STRICT_PREDICATES)
                    .value(),
                Some(Ordering::Equal),
            );
            assert_eq!(
                hyperlimit::point2_equal(
                    &trace
                        .first_pcurve()
                        .point_at(&Real::clone(&spatial_parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                    &uv,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(true),
            );
        }
    }

    /// Keep the start and end of a complete turn distinct in either traversal.
    #[test]
    fn circular_clipping_preserves_distinct_periodic_endpoint_parameters() {
        let plane = Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap();
        let trace = SurfaceIntersectionCurve::on_plane(
            Curve3::circle_arc(
                p(0, 0, 0),
                Vector3::x(),
                Vector3::y(),
                r(2),
                Real::zero(),
                Real::tau(),
            )
            .unwrap(),
            &plane,
        )
        .unwrap();
        for trace in [trace.clone(), trace.reversed().unwrap()] {
            let carrier = trace
                .first_pcurve()
                .clipping_carriers()
                .unwrap()
                .unwrap()
                .pop()
                .unwrap();
            for (local, expected) in [(Real::zero(), Real::zero()), (Real::one(), Real::tau())] {
                assert_eq!(
                    hyperlimit::compare_reals(
                        &carrier
                            .spatial_parameter_at(&local.clone().into())
                            .unwrap()
                            .try_real()
                            .unwrap()
                            .clone(),
                        &expected,
                        crate::STRICT_PREDICATES
                    )
                    .value(),
                    Some(Ordering::Equal)
                );
            }
        }
    }

    /// Clip the reversed middle half of a retained segment with increasing source parameters and decreasing x.
    #[test]
    fn retained_clipping_preserves_restricted_reversed_domain() {
        let source = SurfaceIntersectionPcurve::retained_curve(Curve2::from(
            LineSeg2::try_new(CurvePoint2::new(r(0), r(0)), CurvePoint2::new(r(4), r(0))).unwrap(),
        ))
        .unwrap();
        let restricted = source
            .subcurve(&q(1, 4).into(), &q(3, 4).into())
            .unwrap()
            .reversed()
            .unwrap();
        let carrier = restricted
            .clipping_carriers()
            .unwrap()
            .unwrap()
            .pop()
            .unwrap();
        for (local, expected_parameter, expected_x) in
            [(r(0), q(1, 4), r(3)), (r(1), q(3, 4), r(1))]
        {
            let spatial_parameter = carrier
                .spatial_parameter_at(&local.clone().into())
                .unwrap()
                .try_real()
                .unwrap()
                .clone();
            assert_eq!(
                hyperlimit::compare_reals(
                    &spatial_parameter,
                    &expected_parameter,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            let point = carrier.curve.point_at(&local.into()).unwrap();
            assert_eq!(
                hyperlimit::compare_reals(
                    point.coordinates().unwrap().x(),
                    &expected_x,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }
    }

    /// Reverse the middle half of a ruling graph and check both the spatial interval and the profile coordinate.
    #[test]
    fn linear_section_clipping_preserves_restricted_reversed_domain() {
        let profile = Curve3::line(p(0, 0, 0), p(4, 0, 0)).unwrap();
        let plane = Surface::plane(p(0, 0, 1), Vector3::x(), Vector3::y()).unwrap();
        let SurfaceGeometry::Plane(plane) = &plane.data.geometry else {
            unreachable!()
        };
        let source = SurfaceIntersectionPcurve::linear_plane_section(
            profile,
            plane,
            r(1),
            TensorAxis::U,
            r(1),
            r(0),
        );
        let restricted = source
            .subcurve(&q(1, 4).into(), &q(3, 4).into())
            .unwrap()
            .reversed()
            .unwrap();
        let carrier = restricted
            .clipping_carriers()
            .unwrap()
            .unwrap()
            .pop()
            .unwrap();
        for (local, expected_parameter, expected_x) in
            [(r(0), q(1, 4), q(3, 4)), (r(1), q(3, 4), q(1, 4))]
        {
            let spatial_parameter = carrier
                .spatial_parameter_at(&local.clone().into())
                .unwrap()
                .try_real()
                .unwrap()
                .clone();
            assert_eq!(
                hyperlimit::compare_reals(
                    &spatial_parameter,
                    &expected_parameter,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            let point = carrier.curve.point_at(&local.into()).unwrap();
            assert_eq!(
                hyperlimit::compare_reals(
                    point.coordinates().unwrap().x(),
                    &expected_x,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }
    }

    /// Locate (3,4) on a radius-five arc in both directions, reject a nearby point and retain both seam visits.
    #[test]
    fn circular_pcurve_contact_parameter_replays_exact_point() {
        let point = Point2::new(r(3), r(4));
        let curve = Pcurve::new(Curve2::from(
            CircularArc2::try_from_center(
                CurvePoint2::new(r(5), r(0)),
                CurvePoint2::new(r(0), r(5)),
                CurvePoint2::new(r(0), r(0)),
                false,
            )
            .unwrap(),
        ));
        for curve in [curve.clone(), curve.reversed().unwrap()] {
            let parameters = curve.parameters_at_point(&retained_uv(&point)).unwrap();
            assert_eq!(parameters.len(), 1);
            let replay = curve
                .evaluate_real(parameters[0].try_real().unwrap())
                .unwrap();
            assert_eq!(
                hyperlimit::point2_equal(&point, &replay, crate::STRICT_PREDICATES).value(),
                Some(true)
            );
            let near = Point2::new(r(3), r(4) + q(1, 1_000_000_000_000));
            assert!(
                curve
                    .parameters_at_point(&retained_uv(&near))
                    .unwrap()
                    .is_empty()
            );
        }
        let full = Pcurve::new(Curve2::from(
            CircularArc2::try_from_center(
                CurvePoint2::new(r(5), r(0)),
                CurvePoint2::new(r(5), r(0)),
                CurvePoint2::new(r(0), r(0)),
                false,
            )
            .unwrap(),
        ));
        let parameters = full
            .parameters_at_point(&retained_uv(&Point2::new(r(5), r(0))))
            .unwrap();
        assert_eq!(parameters.len(), 2);
        assert_eq!(parameters[0].try_real(), Some(&Real::zero()));
        assert_eq!(parameters[1].try_real(), Some(&Real::one()));
    }

    /// Recover exact fractions on oblique and axis-aligned segments, excluding normal offsets and extensions.
    #[test]
    fn line_pcurve_preimages_preserve_finite_domains_and_reversal() {
        for (dx, dy) in [(6, 8), (0, 8), (6, 0)] {
            let start = Point2::new(r(1), r(2));
            let point = |t: Real| Point2::new(&start.x + r(dx) * &t, &start.y + r(dy) * t);
            let end = point(Real::one());
            let pcurve = Pcurve::new(Curve2::from(
                LineSeg2::try_new(
                    CurvePoint2::new(start.x.clone(), start.y.clone()),
                    CurvePoint2::new(end.x, end.y),
                )
                .unwrap(),
            ));
            for (curve, reversed) in [(pcurve.clone(), false), (pcurve.reversed().unwrap(), true)] {
                for t in [Real::zero(), q(1, 4), q(1, 2), Real::one()] {
                    let expected = point(t.clone());
                    let parameters = curve.parameters_at_point(&retained_uv(&expected)).unwrap();
                    assert_eq!(parameters.len(), 1);
                    let actual = parameters[0].try_real().unwrap();
                    assert_eq!(
                        compare_reals(
                            actual,
                            &if reversed { Real::one() - &t } else { t },
                            crate::STRICT_PREDICATES,
                        )
                        .value(),
                        Some(Ordering::Equal)
                    );
                    assert_eq!(
                        hyperlimit::point2_equal(
                            &expected,
                            &curve.evaluate_real(actual).unwrap(),
                            crate::STRICT_PREDICATES,
                        )
                        .value(),
                        Some(true)
                    );
                    let tiny = q(1, 1_000_000_000_000);
                    let near = Point2::new(expected.x - r(dy) * &tiny, expected.y + r(dx) * tiny);
                    assert!(
                        curve
                            .parameters_at_point(&retained_uv(&near))
                            .unwrap()
                            .is_empty()
                    );
                }
                for t in [q(-1, 2), q(3, 2)] {
                    assert!(
                        curve
                            .parameters_at_point(&retained_uv(&point(t)))
                            .unwrap()
                            .is_empty()
                    );
                }
            }
        }
    }

    /// Reject a forged certified circle with matching endpoints and require byte stability on refusal and on a true boundary.
    #[test]
    fn circular_boundary_replays_spatial_image_despite_cached_certificate() {
        use crate::topology::{BuildError, TopologyEditError};
        let (model, _) = crate::construction::cylinder(r(5), r(6)).unwrap();
        let (face, record) = model.faces().next().unwrap();
        let original = model.to_json().unwrap();
        let valid = SurfaceIntersectionCurve::on_plane(
            Curve3::circle_arc(
                p(0, 0, 0),
                Vector3::x(),
                Vector3::y(),
                r(5),
                Real::zero(),
                Real::tau(),
            )
            .unwrap(),
            model.surface(record.surface()).unwrap(),
        )
        .unwrap();
        let wrong = Curve3::circle_arc(
            p(1, 0, 0),
            Vector3::x(),
            Vector3::y(),
            r(4),
            Real::zero(),
            Real::tau(),
        )
        .unwrap();
        for (a, b) in [
            (valid.curve().start().unwrap(), wrong.start().unwrap()),
            (valid.curve().end().unwrap(), wrong.end().unwrap()),
        ] {
            assert_eq!(
                point3_equal(&a, &b, crate::STRICT_PREDICATES).value(),
                Some(true)
            );
        }
        // The private constructor marks both images certified. The boundary
        // no-op must still replay complete image agreement on the actual face.
        let forged = SurfaceIntersectionCurve::new(
            wrong,
            valid.first_pcurve.clone(),
            valid.second_pcurve.clone(),
        );
        assert!(matches!(
            model.split_face_by_surface_curves(face, &[forged], SurfaceIntersectionOperand::First),
            Err(TopologyEditError::Build(BuildError::EdgeUseSupportMismatch))
        ));
        assert_eq!(model.to_json().unwrap(), original);
        let (unchanged, _) = model
            .split_face_by_surface_curves(face, &[valid], SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(unchanged.to_json().unwrap(), original);
    }

    /// Distinguish coincident torus images from rotated or displaced charts and check cone frame identity.
    #[test]
    fn common_analytic_chart_proof_distinguishes_image_and_parameterization() {
        let torus = |x, y, center| Surface::torus(center, x, y, Vector3::z(), r(5), r(2)).unwrap();
        let first = torus(Vector3::x(), Vector3::y(), p(0, 0, 0));
        let same = torus(Vector3::x(), Vector3::y(), p(0, 0, 0));
        assert!(
            first
                .same_periodic_analytic_parameterization(&same)
                .unwrap()
        );
        let rotated = torus(Vector3::y(), -Vector3::x(), p(0, 0, 0));
        assert!(matches!(
            first.intersect_surface(&rotated).unwrap(),
            SurfaceSurfaceIntersection::Coincident
        ));
        assert!(
            !first
                .same_periodic_analytic_parameterization(&rotated)
                .unwrap()
        );
        let near = torus(
            Vector3::x(),
            Vector3::y(),
            Point3::new(q(1, 1_000_000_000_000), r(0), r(0)),
        );
        assert!(
            !first
                .same_periodic_analytic_parameterization(&near)
                .unwrap()
        );
        let angle = q(1, 2).atan().unwrap();
        let cone = |x, y| Surface::cone(p(0, 0, 0), x, y, Vector3::z(), angle.clone()).unwrap();
        let first = cone(Vector3::x(), Vector3::y());
        assert!(
            first
                .same_periodic_analytic_parameterization(&cone(Vector3::x(), Vector3::y()))
                .unwrap()
        );
        assert!(
            !first
                .same_periodic_analytic_parameterization(&cone(Vector3::y(), -Vector3::x()))
                .unwrap()
        );
    }

    /// Distinguish zero from an unresolved exponential difference in point and vector division, including the error source.
    #[test]
    fn homogeneous_projection_retains_numeric_failure_causes() {
        use hyperreal::Problem;
        use std::error::Error;

        // This positive difference is below the scalar zero-test budget. Its
        // opaque exponentials prevent structural affine cancellation. It must
        // stay distinct from a denominator proven to be exactly zero.
        let tiny: Real = "1e-2000".parse().unwrap();
        let first = (Real::pi() + &tiny + &tiny).exp().unwrap();
        let second = (Real::pi() + tiny).exp().unwrap();
        let unresolved = first - second;

        for (denominator, expected) in [
            (Real::zero(), Problem::DivideByZero),
            (unresolved, Problem::UnknownZero),
        ] {
            let point = HomogeneousPoint3 {
                x: r(1),
                y: r(2),
                z: r(3),
                w: denominator.clone(),
            };
            let error = point.project().unwrap_err();
            assert_eq!(error, GeometryError::Numeric(expected));
            assert_eq!(
                error.source().unwrap().downcast_ref::<Problem>(),
                Some(&expected)
            );
            assert_eq!(
                divide_vector_by_real(Vector3::from_xyz(r(1), r(2), r(3)), &denominator),
                Err(GeometryError::Numeric(expected))
            );
        }
    }

    /// Require strict endpoint rejection despite a provisional caller, warm cache and preview policy, then verify scope restoration.
    #[test]
    fn pcurve_evaluation_is_strict_inside_an_approximate_scope() {
        let curve = Pcurve::new(Curve2::from(
            hypercurve::LineSeg2::try_new(
                CurvePoint2::new(r(0), r(0)),
                CurvePoint2::new(r(1), r(0)),
            )
            .unwrap(),
        ));
        let tiny: Real = "1e-2000".parse().unwrap();
        let first = (Real::pi() + &tiny + &tiny).exp().unwrap();
        let second = (Real::pi() + tiny).exp().unwrap();
        // Strict comparison cannot certify this positive distance outside
        // the endpoint. A surrounding approximation policy must not admit it.
        let parameter = Real::one() + (first - second);
        let strict_error = curve
            .point_at(&crate::Parameter::from_real(parameter.clone()))
            .unwrap_err();
        assert!(matches!(
            strict_error,
            GeometryError::PlanarCurve(hypercurve::ExactCurveError::Blocked(_))
        ));
        let attempted = hypercurve::provisional(|| {
            curve.point_at(&crate::Parameter::from_real(parameter.clone()))
        });
        assert_eq!(attempted.certainty(), hypercurve::CurveCertainty::Certified);
        assert_eq!(attempted.into_unverified().unwrap_err(), strict_error);

        // A later direct Hypercurve call still sees its caller's approximate
        // policy. BREP must restore that scope instead of disabling it globally.
        let restored = hypercurve::provisional(|| {
            assert_eq!(
                curve
                    .point_at(&crate::Parameter::from_real(parameter.clone()))
                    .unwrap_err(),
                strict_error
            );
            curve.curve().point_at(&parameter.clone().into())
        });
        assert_eq!(
            restored.certainty(),
            hypercurve::CurveCertainty::Approximate512Consumed
        );
        assert!(restored.into_unverified().is_ok());

        // A warmed approximate result and explicit display tolerances cannot
        // become authority for the next BREP query either.
        let preview = hypercurve::CurvePreviewOptions::try_approximate_512(1e-6, 0.0).unwrap();
        let previewed = hypercurve::provisional(|| {
            preview.evaluate(|| curve.point_at(&crate::Parameter::from_real(parameter.clone())))
        });
        assert_eq!(previewed.certainty(), hypercurve::CurveCertainty::Certified);
        assert_eq!(previewed.into_unverified().unwrap_err(), strict_error);
    }

    /// Check a segment midpoint and reject evaluation beyond the closed unit interval.
    #[test]
    fn line_uses_real_domain_and_exact_evaluation() {
        let curve = Curve3::line(p(0, 0, 0), p(2, 4, 6)).unwrap();
        assert_eq!(curve.kind(), Curve3Kind::Line);
        assert_points_equal(&curve.evaluate_real(&q(1, 2)).unwrap(), &p(1, 2, 3));
        assert_eq!(
            curve.evaluate_real(&r(2)),
            Err(GeometryError::ParameterOutsideDomain)
        );
    }

    /// Check the midpoint, constant derivative and control bounds of a unit-weight linear span.
    #[test]
    fn rational_bezier_evaluates_homogeneously() {
        let curve =
            Curve3::rational_bezier(vec![p(0, 0, 0), p(2, 4, 6)], vec![r(1), r(1)]).unwrap();
        assert_points_equal(&curve.evaluate_real(&q(1, 2)).unwrap(), &p(1, 2, 3));
        let derivative = curve.derivative_at(&q(1, 3).into(), 1).unwrap();
        assert_eq!(derivative.try_coordinates().unwrap().0, [r(2), r(4), r(6)]);
        let bounds = curve.bounds().unwrap();
        assert_points_equal(&bounds.mins, &p(0, 0, 0));
        assert_points_equal(&bounds.maxs, &p(2, 4, 6));
    }

    /// Reject unallocatable Bézier and spline derivative orders while allowing a closed-form zero on a line.
    #[test]
    fn derivative_order_capacity_overflow_is_typed() {
        let controls = vec![p(0, 0, 0), p(2, 4, 6)];
        let weights = vec![r(1), r(2)];
        let bezier = Curve3::rational_bezier(controls.clone(), weights.clone()).unwrap();
        let nurbs = Curve3::nurbs(1, controls, weights, vec![r(0), r(0), r(1), r(1)]).unwrap();
        for curve in [bezier, nurbs] {
            for order in [usize::MAX, usize::MAX - 1] {
                assert_eq!(
                    curve.derivative_at(&q(1, 2).into(), order).unwrap_err(),
                    GeometryError::Numeric(hyperreal::Problem::OutOfRange)
                );
            }
        }
        // Closed-form families need no jet buffer. A large order remains
        // valid when its answer can be obtained directly.
        let line = Curve3::line(p(0, 0, 0), p(2, 4, 6)).unwrap();
        assert_eq!(
            line.derivative_at(&q(1, 2).into(), usize::MAX)
                .unwrap()
                .try_coordinates()
                .unwrap()
                .0,
            [r(0), r(0), r(0)]
        );
    }

    /// Exercise zero-order refusal, polynomial termination, rational quotient derivatives and the circle's four-step cycle.
    #[test]
    fn every_curve_family_exposes_exact_positive_order_derivatives() {
        let line = Curve3::line(p(0, 0, 0), p(2, 4, 6)).unwrap();
        assert_eq!(
            line.derivative_at(&q(1, 2).into(), 2)
                .unwrap()
                .try_coordinates()
                .unwrap()
                .0,
            Vector3::zero().0
        );
        assert_eq!(
            line.derivative_at(&q(1, 2).into(), 0).unwrap_err(),
            GeometryError::InvalidDerivativeOrder
        );

        let polynomial = Curve3::rational_bezier(
            vec![p(0, 0, 0), p(1, 0, 0), p(4, 0, 0)],
            vec![r(1), r(1), r(1)],
        )
        .unwrap();
        assert_points_equal(
            &Point3::from(
                polynomial
                    .derivative_at(&q(1, 2).into(), 1)
                    .unwrap()
                    .try_coordinates()
                    .unwrap()
                    .clone(),
            ),
            &p(4, 0, 0),
        );
        assert_points_equal(
            &Point3::from(
                polynomial
                    .derivative_at(&q(1, 2).into(), 2)
                    .unwrap()
                    .try_coordinates()
                    .unwrap()
                    .clone(),
            ),
            &p(4, 0, 0),
        );
        assert_eq!(
            polynomial
                .derivative_at(&q(1, 2).into(), 3)
                .unwrap()
                .try_coordinates()
                .unwrap()
                .0,
            Vector3::zero().0
        );
        let rational = Curve3::rational_bezier(
            vec![p(0, 0, 0), p(1, 0, 0), p(2, 0, 0)],
            vec![r(1), r(2), r(1)],
        )
        .unwrap();
        assert_points_equal(
            &Point3::from(
                rational
                    .derivative_at(&r(0).into(), 2)
                    .unwrap()
                    .try_coordinates()
                    .unwrap()
                    .clone(),
            ),
            &p(-20, 0, 0),
        );

        let nurbs = Curve3::nurbs(
            2,
            vec![p(0, 0, 0), p(1, 0, 0), p(4, 0, 0)],
            vec![r(1), r(1), r(1)],
            vec![r(0), r(0), r(0), r(1), r(1), r(1)],
        )
        .unwrap();
        assert_points_equal(
            &Point3::from(
                nurbs
                    .derivative_at(&q(1, 2).into(), 2)
                    .unwrap()
                    .try_coordinates()
                    .unwrap()
                    .clone(),
            ),
            &p(4, 0, 0),
        );
        assert_eq!(
            nurbs
                .derivative_at(&q(1, 2).into(), 3)
                .unwrap()
                .try_coordinates()
                .unwrap()
                .0,
            Vector3::zero().0
        );

        let half_pi = (Real::pi() / r(2)).unwrap();
        let circle = Curve3::circle_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            r(2),
            Real::zero(),
            half_pi,
        )
        .unwrap();
        for (order, expected) in [
            (1, p(0, 2, 0)),
            (2, p(-2, 0, 0)),
            (3, p(0, -2, 0)),
            (4, p(2, 0, 0)),
        ] {
            assert_points_equal(
                &Point3::from(
                    circle
                        .derivative_at(&Real::zero().into(), order)
                        .unwrap()
                        .try_coordinates()
                        .unwrap()
                        .clone(),
                ),
                &expected,
            );
        }
    }

    /// Evaluate the second linear spline span and its tangent using the global knot parameter.
    #[test]
    fn nurbs_uses_its_exact_active_domain() {
        let curve = Curve3::nurbs(
            1,
            vec![p(0, 0, 0), p(2, 0, 0), p(4, 0, 0)],
            vec![r(1), r(1), r(1)],
            vec![r(0), r(0), r(1), r(2), r(2)],
        )
        .unwrap();
        assert_eq!(curve.domain().represented_start().unwrap(), &r(0));
        assert_eq!(curve.domain().represented_end().unwrap(), &r(2));
        assert_points_equal(&curve.evaluate_real(&q(3, 2)).unwrap(), &p(3, 0, 0));
        assert_eq!(
            curve
                .derivative_at(&q(3, 2).into(), 1)
                .unwrap()
                .try_coordinates()
                .unwrap()
                .0,
            [r(2), r(0), r(0)]
        );
    }

    /// Recover and reverse line parameters, rebase Bézier fragments and keep spline restrictions in their native chart.
    #[test]
    fn reversal_split_and_line_parameter_location_are_exact() {
        let line = Curve3::line(p(1, 2, 3), p(5, 10, 15)).unwrap();
        let parameter = q(1, 4);
        let point = line.evaluate_real(&parameter).unwrap();
        let CurveParameterLocation::Parameters(parameters) = line.parameters_of(&point).unwrap()
        else {
            panic!("line point must have one parameter");
        };
        assert_eq!(parameters.len(), 1);
        assert_eq!(
            parameters[0]
                .compare(&Parameter::from_real(parameter.clone()))
                .unwrap(),
            Ordering::Equal
        );
        assert!(matches!(
            line.parameters_of(p(2, 5, 6)).unwrap(),
            CurveParameterLocation::None
        ));
        let reversed = line.reversed().unwrap();
        assert_points_equal(
            &line.evaluate_real(&parameter).unwrap(),
            &reversed.evaluate_real(&q(3, 4)).unwrap(),
        );

        let curve = Curve3::rational_bezier(
            vec![p(0, 0, 0), p(2, 4, 0), p(4, 0, 0)],
            vec![r(1), r(2), r(1)],
        )
        .unwrap();
        let (left, right) = curve.split_at(&q(1, 2)).unwrap();
        assert_points_equal(&left.end().unwrap(), &right.start().unwrap());
        assert_points_equal(
            &left.evaluate_real(&q(1, 2)).unwrap(),
            &curve.evaluate_real(&q(1, 4)).unwrap(),
        );
        assert_points_equal(
            &right.evaluate_real(&q(1, 2)).unwrap(),
            &curve.evaluate_real(&q(3, 4)).unwrap(),
        );
        let middle = curve.subcurve(&q(1, 4), &q(3, 4)).unwrap();
        assert_points_equal(
            &middle.start().unwrap(),
            &curve.evaluate_real(&q(1, 4)).unwrap(),
        );
        assert_points_equal(
            &middle.end().unwrap(),
            &curve.evaluate_real(&q(3, 4)).unwrap(),
        );
        assert_points_equal(
            &middle.evaluate_real(&q(1, 2)).unwrap(),
            &curve.evaluate_real(&q(1, 2)).unwrap(),
        );

        let nurbs = Curve3::nurbs(
            2,
            vec![p(0, 0, 0), p(1, 2, 0), p(3, 2, 0), p(4, 0, 0)],
            vec![r(1), r(1), r(1), r(1)],
            vec![r(0), r(0), r(0), r(1), r(2), r(2), r(2)],
        )
        .unwrap();
        let (left, right) = nurbs.split_at(&r(1)).unwrap();
        assert!(left.shares_parameterization(&nurbs));
        assert!(right.shares_parameterization(&nurbs));
        assert_points_equal(&left.end().unwrap(), &right.start().unwrap());
        assert_points_equal(
            &left.evaluate_real(&q(1, 2)).unwrap(),
            &nurbs.evaluate_real(&q(1, 2)).unwrap(),
        );
        assert_points_equal(
            &right.evaluate_real(&q(3, 2)).unwrap(),
            &nurbs.evaluate_real(&q(3, 2)).unwrap(),
        );
        let middle = nurbs.subcurve(&q(1, 2), &q(3, 2)).unwrap();
        assert_eq!(middle.domain().represented_start().unwrap(), &q(1, 2));
        assert_eq!(middle.domain().represented_end().unwrap(), &q(3, 2));
        assert_points_equal(
            &middle.evaluate_real(&r(1)).unwrap(),
            &nurbs.evaluate_real(&r(1)).unwrap(),
        );
    }

    /// Distinguish missing, isolated, selected and constant preimages and recover circle seam and spline parameters.
    #[test]
    fn rational_bezier_and_arc_parameter_location_is_certified() {
        let rational = Curve3::rational_bezier(
            vec![p(0, 0, 0), p(1, 2, 0), p(2, 0, 0)],
            vec![r(1), r(1), r(1)],
        )
        .unwrap();
        let query = rational.evaluate_real(&q(1, 2)).unwrap();
        let CurveParameterLocation::Parameters(parameters) =
            rational.parameters_of(&query).unwrap()
        else {
            panic!("represented Bézier point must retain its parameter");
        };
        assert_eq!(parameters.len(), 1);
        assert_eq!(
            parameters[0]
                .compare(&Parameter::from_real(q(1, 2)))
                .unwrap(),
            Ordering::Equal
        );
        assert!(matches!(
            rational.parameters_of(p(8, 8, 8)).unwrap(),
            CurveParameterLocation::None
        ));

        let constant =
            Curve3::rational_bezier(vec![p(3, 4, 5), p(3, 4, 5)], vec![r(1), r(2)]).unwrap();
        assert!(matches!(
            constant.parameters_of(p(3, 4, 5)).unwrap(),
            CurveParameterLocation::EntireDomain
        ));
        let algebraic = Curve3::rational_bezier(
            vec![p(0, 0, 0), p(0, 0, 0), p(1, 0, 0)],
            vec![r(1), r(1), r(1)],
        )
        .unwrap();
        let CurveParameterLocation::Parameters(parameters) = algebraic
            .parameters_of(Point3::new(q(1, 2), r(0), r(0)))
            .unwrap()
        else {
            panic!("the selected positive square root must survive the query");
        };
        assert_eq!(parameters.len(), 1);
        assert!(parameters[0].try_real().is_none());
        assert_eq!(
            parameters[0]
                .compare(&Parameter::from_real(q(1, 2)))
                .unwrap(),
            Ordering::Greater
        );
        assert_eq!(
            parameters[0].compare(&Parameter::from_real(r(1))).unwrap(),
            Ordering::Less
        );

        let full_circle = Curve3::circle_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            r(2),
            Real::zero(),
            Real::from(2) * Real::pi(),
        )
        .unwrap();
        let CurveParameterLocation::Parameters(seam) =
            full_circle.parameters_of(p(2, 0, 0)).unwrap()
        else {
            panic!("full-circle seam must retain both exact parameters");
        };
        assert_eq!(seam.len(), 2);
        let parameter = (Real::pi() / r(3)).unwrap();
        let point = full_circle.evaluate_real(&parameter).unwrap();
        let CurveParameterLocation::Parameters(parameters) =
            full_circle.parameters_of(&point).unwrap()
        else {
            panic!("arc point must retain its exact angular parameter");
        };
        assert_eq!(
            parameters[0]
                .compare(&Parameter::from_real(parameter.clone()))
                .unwrap(),
            Ordering::Equal
        );

        let nurbs = Curve3::nurbs(
            1,
            vec![p(0, 0, 0), p(2, 0, 0), p(4, 0, 0)],
            vec![r(1), r(1), r(1)],
            vec![r(0), r(0), r(1), r(2), r(2)],
        )
        .unwrap();
        let parameter = q(3, 2);
        let point = nurbs.evaluate_real(&parameter).unwrap();
        let CurveParameterLocation::Parameters(parameters) = nurbs.parameters_of(&point).unwrap()
        else {
            panic!("NURBS point must retain its global parameter");
        };
        assert_eq!(parameters.len(), 1);
        assert_eq!(
            parameters[0]
                .compare(&Parameter::from_real(parameter.clone()))
                .unwrap(),
            Ordering::Equal
        );
    }

    /// Check the translated plane point and both authored basis vectors as partial derivatives.
    #[test]
    fn parameterized_plane_retains_authored_frame() {
        let surface = Surface::plane(p(1, 2, 3), Vector3::x(), Vector3::z()).unwrap();
        let parameter = Point2::new(r(4), r(5));
        assert_points_equal(&surface.evaluate_real(&parameter).unwrap(), &p(5, 2, 8));
        let partials = surface
            .partials_at(&hypercurve::Point2::new(parameter.x.clone(), parameter.y.clone()).into())
            .unwrap();
        assert_eq!(partials.u().try_coordinates().unwrap().0, Vector3::x().0);
        assert_eq!(partials.v().try_coordinates().unwrap().0, Vector3::z().0);
    }

    /// Verify the bilinear midpoint, its two tangents and the control box enclosing the patch.
    #[test]
    fn tensor_rational_bezier_surface_is_exact_and_bounded_by_its_control_net() {
        let surface = Surface::rational_bezier(
            vec![vec![p(0, 0, 0), p(2, 0, 0)], vec![p(0, 4, 0), p(2, 4, 2)]],
            vec![vec![r(1), r(1)], vec![r(1), r(1)]],
        )
        .unwrap();
        assert_eq!(surface.kind(), SurfaceKind::RationalBezier);
        let middle = Point2::new(q(1, 2), q(1, 2));
        assert_points_equal(
            &surface.evaluate_real(&middle).unwrap(),
            &Point3::new(r(1), r(2), q(1, 2)),
        );
        let partials = surface
            .partials_at(&hypercurve::Point2::new(middle.x.clone(), middle.y.clone()).into())
            .unwrap();
        assert_points_equal(
            &Point3::from(partials.u().try_coordinates().unwrap().clone()),
            &p(2, 0, 1),
        );
        assert_points_equal(
            &Point3::from(partials.v().try_coordinates().unwrap().clone()),
            &p(0, 4, 1),
        );
        let SurfaceBounds::Bounded(bounds) = surface.bounds().unwrap() else {
            panic!("finite spline surface must be bounded");
        };
        assert_points_equal(&bounds.mins, &p(0, 0, 0));
        assert_points_equal(&bounds.maxs, &p(2, 4, 2));
    }

    /// Check authored displacement and angular derivatives plus bounds about translated axes.
    #[test]
    fn extrusion_and_revolution_surfaces_retain_exact_authored_parameters() {
        let extrusion = Surface::extrusion(
            Curve3::line(p(0, 0, 0), p(2, 0, 0)).unwrap(),
            Vector3::from_xyz(r(0), r(3), r(0)),
        )
        .unwrap();
        assert_eq!(extrusion.kind(), SurfaceKind::Extrusion);
        let parameter = Point2::new(q(1, 2), r(2));
        assert_points_equal(&extrusion.evaluate_real(&parameter).unwrap(), &p(1, 6, 0));
        let partials = extrusion
            .partials_at(&hypercurve::Point2::new(parameter.x.clone(), parameter.y.clone()).into())
            .unwrap();
        assert_points_equal(
            &Point3::from(partials.u().try_coordinates().unwrap().clone()),
            &p(2, 0, 0),
        );
        assert_points_equal(
            &Point3::from(partials.v().try_coordinates().unwrap().clone()),
            &p(0, 3, 0),
        );
        assert!(matches!(
            extrusion.bounds().unwrap(),
            SurfaceBounds::Unbounded
        ));

        let revolution = Surface::revolution(
            Curve3::line(p(2, 0, -1), p(2, 0, 1)).unwrap(),
            Point3::origin(),
            Vector3::z(),
        )
        .unwrap();
        assert_eq!(revolution.kind(), SurfaceKind::Revolution);
        let half_pi = (Real::pi() / r(2)).unwrap();
        let parameter = Point2::new(half_pi, q(1, 2));
        assert_points_equal(&revolution.evaluate_real(&parameter).unwrap(), &p(0, 2, 0));
        let partials = revolution
            .partials_at(&hypercurve::Point2::new(parameter.x.clone(), parameter.y.clone()).into())
            .unwrap();
        assert_points_equal(
            &Point3::from(partials.u().try_coordinates().unwrap().clone()),
            &p(-2, 0, 0),
        );
        assert_points_equal(
            &Point3::from(partials.v().try_coordinates().unwrap().clone()),
            &p(0, 0, 2),
        );
        let SurfaceBounds::Bounded(bounds) = revolution.bounds().unwrap() else {
            panic!("finite revolution must have conservative bounds");
        };
        assert_points_equal(&bounds.mins, &p(-2, -2, -1));
        assert_points_equal(&bounds.maxs, &p(2, 2, 1));

        let translated_axis = Surface::revolution(
            Curve3::line(p(0, 4, 3), p(3, 4, 3)).unwrap(),
            p(1, 2, 3),
            Vector3::x(),
        )
        .unwrap();
        let SurfaceBounds::Bounded(bounds) = translated_axis.bounds().unwrap() else {
            panic!("an arbitrarily oriented finite revolution must remain bounded");
        };
        assert_points_equal(&bounds.mins, &p(0, 0, 1));
        assert_points_equal(&bounds.maxs, &p(3, 4, 5));
    }

    /// Check both charts, a two-circle arc profile, singleton and contained orbits and the unsupported axial cut.
    #[test]
    fn transverse_planes_retain_exact_revolution_profile_sections() {
        let profile = Curve3::line(p(2, 0, -1), p(4, 0, 1)).unwrap();
        let revolution = Surface::revolution(profile, Point3::origin(), Vector3::z()).unwrap();
        let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        let SurfaceSurfaceIntersection::Curve(section) =
            plane.intersect_surface(&revolution).unwrap()
        else {
            panic!("one transverse profile point must retain one revolution circle");
        };
        assert_points_equal(&section.curve().start().unwrap(), &p(3, 0, 0));
        assert_eq!(
            section
                .first_pcurve()
                .materialize()
                .unwrap()
                .curve()
                .family(),
            CurveFamily2::CircularArc
        );
        assert_eq!(
            section
                .second_pcurve()
                .materialize()
                .unwrap()
                .curve()
                .family(),
            CurveFamily2::Line
        );
        for parameter in [Real::zero(), (Real::pi() / r(2)).unwrap()] {
            let spatial = section.curve().evaluate_real(&parameter).unwrap();
            let plane_parameter = section
                .first_pcurve()
                .point_at(&Real::clone(&parameter).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap();
            let revolution_parameter = section
                .second_pcurve()
                .point_at(&Real::clone(&parameter).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap();
            assert_eq!(
                compare_reals(&revolution_parameter.y, &q(1, 2), crate::STRICT_PREDICATES).value(),
                Some(Ordering::Equal)
            );
            assert_points_equal(&plane.evaluate_real(&plane_parameter).unwrap(), &spatial);
            assert_points_equal(
                &revolution.evaluate_real(&revolution_parameter).unwrap(),
                &spatial,
            );
        }
        let SurfaceSurfaceIntersection::Curve(swapped) =
            revolution.intersect_surface(&plane).unwrap()
        else {
            panic!("operand reversal must retain the revolution section");
        };
        let parameter = (Real::pi() / r(2)).unwrap();
        let spatial = swapped.curve().evaluate_real(&parameter).unwrap();
        assert_points_equal(
            &revolution
                .evaluate_real(
                    &swapped
                        .first_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );
        assert_points_equal(
            &plane
                .evaluate_real(
                    &swapped
                        .second_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );

        let semicircle = Curve3::circle_arc(
            p(3, 0, 0),
            Vector3::x(),
            Vector3::z(),
            Real::one(),
            Real::zero(),
            Real::pi(),
        )
        .unwrap();
        let double = Surface::revolution(semicircle, Point3::origin(), Vector3::z()).unwrap();
        let SurfaceSurfaceIntersection::Curves(sections) =
            double.intersect_surface(&plane).unwrap()
        else {
            panic!("two profile contacts must retain two revolution circles");
        };
        assert_eq!(sections.len(), 2);
        assert_points_equal(&sections[0].curve().start().unwrap(), &p(4, 0, 0));
        assert_points_equal(&sections[1].curve().start().unwrap(), &p(2, 0, 0));

        let disjoint = Surface::plane(p(0, 0, 2), Vector3::x(), Vector3::y()).unwrap();
        assert!(matches!(
            revolution.intersect_surface(&disjoint).unwrap(),
            SurfaceSurfaceIntersection::None
        ));
        let singular = Surface::revolution(
            Curve3::line(p(0, 0, -1), p(0, 0, 1)).unwrap(),
            Point3::origin(),
            Vector3::z(),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Point(point) = singular.intersect_surface(&plane).unwrap()
        else {
            panic!("a transverse revolution-axis contact must retain its singular point");
        };
        assert_points_equal(
            point
                .try_coordinates()
                .expect("represented analytic contact"),
            &Point3::origin(),
        );

        let coincident_profile = Surface::revolution(
            Curve3::line(p(2, 0, 0), p(4, 0, 0)).unwrap(),
            Point3::origin(),
            Vector3::z(),
        )
        .unwrap();
        assert!(matches!(
            coincident_profile.intersect_surface(&plane).unwrap(),
            SurfaceSurfaceIntersection::ContainedSurface(SurfaceIntersectionOperand::First)
        ));
        let axial = Surface::plane(Point3::origin(), Vector3::x(), Vector3::z()).unwrap();
        assert_eq!(
            revolution.intersect_surface(&axial).unwrap_err(),
            GeometryError::UnsupportedIntersection
        );
    }

    /// Verify a spline knot orbit, swapped and mirrored maps, rotated frames and full coincidence.
    #[test]
    fn coaxial_spline_revolutions_retain_exact_meridian_contacts() {
        let profile = Curve3::nurbs(
            1,
            vec![p(2, 0, 0), p(3, 0, 1), p(4, 0, 0)],
            vec![r(1), r(1), r(1)],
            vec![r(0), r(0), r(1), r(2), r(2)],
        )
        .unwrap();
        let first = Surface::revolution(profile.clone(), Point3::origin(), Vector3::z()).unwrap();
        let second = Surface::revolution(
            Curve3::line(p(2, 0, 1), p(4, 0, 1)).unwrap(),
            Point3::origin(),
            Vector3::z(),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(section) = first.intersect_surface(&second).unwrap()
        else {
            panic!("one represented knot contact must lift to one retained latitude");
        };
        assert_points_equal(&section.curve().start().unwrap(), &p(3, 0, 1));
        for parameter in [Real::zero(), (Real::pi() / r(2)).unwrap()] {
            let spatial = section.curve().evaluate_real(&parameter).unwrap();
            let first_parameter = section
                .first_pcurve()
                .point_at(&Real::clone(&parameter).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap();
            let second_parameter = section
                .second_pcurve()
                .point_at(&Real::clone(&parameter).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap();
            assert_eq!(
                compare_reals(&first_parameter.y, &r(1), crate::STRICT_PREDICATES).value(),
                Some(Ordering::Equal)
            );
            assert_eq!(
                compare_reals(&second_parameter.y, &q(1, 2), crate::STRICT_PREDICATES).value(),
                Some(Ordering::Equal)
            );
            assert_points_equal(&first.evaluate_real(&first_parameter).unwrap(), &spatial);
            assert_points_equal(&second.evaluate_real(&second_parameter).unwrap(), &spatial);
        }

        let SurfaceSurfaceIntersection::Curve(swapped) = second.intersect_surface(&first).unwrap()
        else {
            panic!("operand reversal must preserve the retained spline latitude");
        };
        let parameter = (Real::pi() / r(2)).unwrap();
        let spatial = swapped.curve().evaluate_real(&parameter).unwrap();
        assert_points_equal(
            &second
                .evaluate_real(
                    &swapped
                        .first_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );
        assert_points_equal(
            &first
                .evaluate_real(
                    &swapped
                        .second_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );

        let coincident = Surface::revolution(profile, p(0, 0, 5), Vector3::z()).unwrap();
        assert!(matches!(
            first.intersect_surface(&coincident).unwrap(),
            SurfaceSurfaceIntersection::Coincident
        ));

        let mirrored = Surface::revolution(
            Curve3::line(p(2, 0, 1), p(4, 0, 1)).unwrap(),
            p(0, 0, 3),
            -Vector3::z(),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(mirrored_section) =
            first.intersect_surface(&mirrored).unwrap()
        else {
            panic!("counteroriented coaxial frames must retain a mirrored pcurve");
        };
        let parameter = (Real::pi() / r(2)).unwrap();
        let mirrored_parameter = mirrored_section
            .second_pcurve()
            .point_at(&Real::clone(&parameter).into())
            .map(crate::geometry::represented_test_surface_parameter)
            .unwrap();
        assert_eq!(
            compare_reals(
                &mirrored_parameter.x,
                &(Real::tau() - parameter.clone()),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_points_equal(
            &mirrored.evaluate_real(&mirrored_parameter).unwrap(),
            &mirrored_section.curve().evaluate_real(&parameter).unwrap(),
        );

        let rotated = Surface::revolution(
            Curve3::line(p(0, 2, 1), p(0, 4, 1)).unwrap(),
            Point3::origin(),
            Vector3::z(),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Circle(circle) = first.intersect_surface(&rotated).unwrap()
        else {
            panic!("rotated meridian frames must retain the exact spatial circle only");
        };
        assert_points_equal(&circle.start().unwrap(), &p(3, 0, 1));

        let disjoint = Surface::revolution(
            Curve3::line(p(2, 0, 2), p(4, 0, 2)).unwrap(),
            Point3::origin(),
            Vector3::z(),
        )
        .unwrap();
        assert!(matches!(
            first.intersect_surface(&disjoint).unwrap(),
            SurfaceSurfaceIntersection::None
        ));
    }

    /// Reject partial overlap, offset axes and a profile crossing the axis.
    #[test]
    fn coaxial_revolution_overlap_and_meridian_contracts_are_explicit() {
        let first = Surface::revolution(
            Curve3::line(p(2, 0, 0), p(4, 0, 2)).unwrap(),
            Point3::origin(),
            Vector3::z(),
        )
        .unwrap();
        let partial_overlap = Surface::revolution(
            Curve3::line(p(3, 0, 1), p(5, 0, 3)).unwrap(),
            Point3::origin(),
            Vector3::z(),
        )
        .unwrap();
        assert_eq!(
            first.intersect_surface(&partial_overlap).unwrap_err(),
            GeometryError::UnsupportedIntersection
        );

        let noncoaxial = Surface::revolution(
            Curve3::line(p(3, 0, 0), p(3, 0, 2)).unwrap(),
            p(1, 0, 0),
            Vector3::z(),
        )
        .unwrap();
        assert_eq!(
            first.intersect_surface(&noncoaxial).unwrap_err(),
            GeometryError::UnsupportedIntersection
        );

        let crossing_profile = Surface::revolution(
            Curve3::line(p(-2, 0, 0), p(2, 0, 1)).unwrap(),
            Point3::origin(),
            Vector3::z(),
        )
        .unwrap();
        assert_eq!(
            crossing_profile.intersect_surface(&first).unwrap_err(),
            GeometryError::UnsupportedIntersection
        );
    }

    /// Require a typed scalar-chart failure when a selected quadratic meridian root has no scalar parameter.
    #[test]
    fn algebraic_revolution_meridian_contacts_are_not_approximated() {
        let quadratic = Surface::revolution(
            Curve3::rational_bezier(
                vec![p(2, 0, 0), Point3::new(r(2), r(0), q(1, 2)), p(3, 0, 1)],
                vec![r(1), r(1), r(1)],
            )
            .unwrap(),
            Point3::origin(),
            Vector3::z(),
        )
        .unwrap();
        let radial_line = Surface::revolution(
            Curve3::line(
                Point3::new(q(5, 2), r(0), r(0)),
                Point3::new(q(5, 2), r(0), r(1)),
            )
            .unwrap(),
            Point3::origin(),
            Vector3::z(),
        )
        .unwrap();
        assert_eq!(
            quadratic.intersect_surface(&radial_line).unwrap_err(),
            GeometryError::UnrepresentableParameter
        );
    }

    /// Check independent knot domains and partial scaling at the native midpoint.
    #[test]
    fn tensor_nurbs_surface_uses_both_exact_active_domains_and_partials() {
        let surface = Surface::nurbs(
            1,
            1,
            vec![vec![p(0, 0, 0), p(2, 0, 0)], vec![p(0, 4, 0), p(2, 4, 2)]],
            vec![vec![r(1), r(1)], vec![r(1), r(1)]],
            vec![r(0), r(0), r(2), r(2)],
            vec![r(1), r(1), r(3), r(3)],
        )
        .unwrap();
        assert_eq!(surface.kind(), SurfaceKind::Nurbs);
        let SurfaceParameterDomain::Closed(u_domain) = surface.domain().u() else {
            panic!("NURBS u domain must be closed");
        };
        let SurfaceParameterDomain::Closed(v_domain) = surface.domain().v() else {
            panic!("NURBS v domain must be closed");
        };
        assert_eq!(
            compare_reals(
                u_domain.represented_end().unwrap(),
                &r(2),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                v_domain.represented_start().unwrap(),
                &r(1),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let middle = Point2::new(r(1), r(2));
        assert_points_equal(
            &surface.evaluate_real(&middle).unwrap(),
            &Point3::new(r(1), r(2), q(1, 2)),
        );
        let partials = surface
            .partials_at(&hypercurve::Point2::new(middle.x.clone(), middle.y.clone()).into())
            .unwrap();
        assert_points_equal(
            &Point3::from(partials.u().try_coordinates().unwrap().clone()),
            &Point3::new(r(1), r(0), q(1, 2)),
        );
        assert_points_equal(
            &Point3::from(partials.v().try_coordinates().unwrap().clone()),
            &Point3::new(r(0), r(2), q(1, 2)),
        );
    }

    /// Verify iso-curves and both axis splits with rebased Bézier and original spline parameters.
    #[test]
    fn tensor_surface_subdivision_preserves_exact_images_on_both_axes() {
        let bezier = Surface::rational_bezier(
            vec![vec![p(0, 0, 0), p(2, 0, 0)], vec![p(0, 4, 0), p(2, 4, 2)]],
            vec![vec![r(1), r(1)], vec![r(1), r(1)]],
        )
        .unwrap();
        let (u_left, u_right) = bezier.split_u_at(&q(1, 2)).unwrap();
        assert_points_equal(
            &u_left
                .evaluate_real(&Point2::new(q(1, 2), q(3, 4)))
                .unwrap(),
            &bezier
                .evaluate_real(&Point2::new(q(1, 4), q(3, 4)))
                .unwrap(),
        );
        assert_points_equal(
            &u_right
                .evaluate_real(&Point2::new(q(1, 2), q(3, 4)))
                .unwrap(),
            &bezier
                .evaluate_real(&Point2::new(q(3, 4), q(3, 4)))
                .unwrap(),
        );
        let (v_left, v_right) = bezier.split_v_at(&q(1, 2)).unwrap();
        assert_points_equal(
            &v_left
                .evaluate_real(&Point2::new(q(3, 4), q(1, 2)))
                .unwrap(),
            &bezier
                .evaluate_real(&Point2::new(q(3, 4), q(1, 4)))
                .unwrap(),
        );
        assert_points_equal(
            &v_right
                .evaluate_real(&Point2::new(q(3, 4), q(1, 2)))
                .unwrap(),
            &bezier
                .evaluate_real(&Point2::new(q(3, 4), q(3, 4)))
                .unwrap(),
        );
        let iso_u = bezier.iso_curve(SurfaceIsoAxis::U, &q(3, 4)).unwrap();
        assert_points_equal(
            &iso_u.evaluate_real(&q(1, 3)).unwrap(),
            &bezier
                .evaluate_real(&Point2::new(q(1, 3), q(3, 4)))
                .unwrap(),
        );
        let iso_v = bezier.iso_curve(SurfaceIsoAxis::V, &q(1, 3)).unwrap();
        assert_points_equal(
            &iso_v.evaluate_real(&q(3, 4)).unwrap(),
            &bezier
                .evaluate_real(&Point2::new(q(1, 3), q(3, 4)))
                .unwrap(),
        );

        let nurbs = Surface::nurbs(
            2,
            2,
            vec![
                vec![p(0, 0, 0), p(1, 0, 0), p(2, 0, 0)],
                vec![p(0, 1, 0), p(1, 1, 1), p(2, 1, 0)],
                vec![p(0, 2, 0), p(1, 2, 0), p(2, 2, 0)],
            ],
            vec![
                vec![r(1), r(1), r(1)],
                vec![r(1), r(1), r(1)],
                vec![r(1), r(1), r(1)],
            ],
            vec![r(0), r(0), r(0), r(1), r(1), r(1)],
            vec![r(0), r(0), r(0), r(1), r(1), r(1)],
        )
        .unwrap();
        let (u_left, u_right) = nurbs.split_u_at(&q(1, 2)).unwrap();
        for (surface, parameter) in [(&u_left, q(1, 4)), (&u_right, q(3, 4))] {
            assert_points_equal(
                &surface
                    .evaluate_real(&Point2::new(parameter.clone(), q(2, 3)))
                    .unwrap(),
                &nurbs
                    .evaluate_real(&Point2::new(parameter, q(2, 3)))
                    .unwrap(),
            );
        }
        let (v_left, v_right) = nurbs.split_v_at(&q(1, 2)).unwrap();
        for (surface, parameter) in [(&v_left, q(1, 4)), (&v_right, q(3, 4))] {
            assert_points_equal(
                &surface
                    .evaluate_real(&Point2::new(q(1, 3), parameter.clone()))
                    .unwrap(),
                &nurbs
                    .evaluate_real(&Point2::new(q(1, 3), parameter))
                    .unwrap(),
            );
        }
        let iso_u = nurbs.iso_curve(SurfaceIsoAxis::U, &q(2, 3)).unwrap();
        assert_points_equal(
            &iso_u.evaluate_real(&q(1, 3)).unwrap(),
            &nurbs.evaluate_real(&Point2::new(q(1, 3), q(2, 3))).unwrap(),
        );
        let iso_v = nurbs.iso_curve(SurfaceIsoAxis::V, &q(1, 3)).unwrap();
        assert_points_equal(
            &iso_v.evaluate_real(&q(2, 3)).unwrap(),
            &nurbs.evaluate_real(&Point2::new(q(1, 3), q(2, 3))).unwrap(),
        );
    }

    /// Reject malformed grids and sweep inputs, then check translated and reflected control order.
    #[test]
    fn tensor_surface_validation_and_affine_retention_are_explicit() {
        assert_eq!(
            Surface::rational_bezier(
                vec![vec![p(0, 0, 0), p(1, 0, 0)], vec![p(0, 1, 0)]],
                vec![vec![r(1), r(1)], vec![r(1)]],
            )
            .unwrap_err(),
            GeometryError::InvalidControlNetShape
        );
        assert_eq!(
            Surface::rational_bezier(
                vec![vec![p(0, 0, 0), p(1, 0, 0)], vec![p(0, 1, 0), p(1, 1, 0)]],
                vec![vec![r(1), r(1)], vec![r(1)]],
            )
            .unwrap_err(),
            GeometryError::SurfaceWeightShapeMismatch
        );
        assert_eq!(
            Surface::extrusion(
                Curve3::line(p(0, 0, 0), p(1, 0, 0)).unwrap(),
                Vector3::zero(),
            )
            .unwrap_err(),
            GeometryError::DegenerateExtrusionDirection
        );
        assert_eq!(
            Surface::revolution(
                Curve3::line(p(1, 0, 0), p(1, 0, 1)).unwrap(),
                Point3::origin(),
                Vector3::from_xyz(r(0), r(0), r(2)),
            )
            .unwrap_err(),
            GeometryError::InvalidRevolutionAxis
        );

        let surface = Surface::rational_bezier(
            vec![vec![p(0, 0, 0), p(2, 0, 0)], vec![p(0, 4, 0), p(2, 4, 2)]],
            vec![vec![r(1), r(1)], vec![r(1), r(1)]],
        )
        .unwrap();
        let translated = surface
            .transformed(
                &TransformMetric::new(&Matrix4::affine_translation([r(3), r(-2), r(5)])),
                false,
            )
            .unwrap();
        let parameter = Point2::new(q(1, 4), q(3, 4));
        let expected =
            surface.evaluate_real(&parameter).unwrap() + Vector3::from_xyz(r(3), r(-2), r(5));
        assert_points_equal(&translated.evaluate_real(&parameter).unwrap(), &expected);

        let reflected = surface
            .transformed(
                &TransformMetric::new(&Matrix4::from_row_major([
                    r(-1),
                    r(0),
                    r(0),
                    r(0),
                    r(0),
                    r(1),
                    r(0),
                    r(0),
                    r(0),
                    r(0),
                    r(1),
                    r(0),
                    r(0),
                    r(0),
                    r(0),
                    r(1),
                ])),
                true,
            )
            .unwrap();
        let mirrored_original = surface
            .evaluate_real(&Point2::new(q(3, 4), q(3, 4)))
            .unwrap();
        let expected = Point3::new(
            -mirrored_original.x,
            mirrored_original.y,
            mirrored_original.z,
        );
        assert_points_equal(&reflected.evaluate_real(&parameter).unwrap(), &expected);
    }

    /// Recover skew affine charts in native coordinates and exclude nonconstant weights.
    #[test]
    fn affine_tensor_parameter_planes_retain_native_bezier_and_nurbs_coordinates() {
        let bezier = Surface::rational_bezier(
            vec![vec![p(2, 3, 5), p(6, 3, 7)], vec![p(2, 9, 8), p(6, 9, 10)]],
            vec![vec![r(2), r(2)], vec![r(2), r(2)]],
        )
        .unwrap();
        let bezier_parameters = bezier.affine_parameter_plane().unwrap().unwrap();
        let parameter = Point2::new(q(1, 3), q(2, 5));
        assert_points_equal(
            &bezier.evaluate_real(&parameter).unwrap(),
            &bezier_parameters.evaluate_real(&parameter).unwrap(),
        );

        let nurbs = Surface::nurbs(
            1,
            1,
            vec![vec![p(2, 3, 5), p(6, 3, 7)], vec![p(2, 9, 8), p(6, 9, 10)]],
            vec![vec![r(3), r(3)], vec![r(3), r(3)]],
            vec![r(2), r(2), r(4), r(4)],
            vec![r(5), r(5), r(9), r(9)],
        )
        .unwrap();
        let nurbs_parameters = nurbs.affine_parameter_plane().unwrap().unwrap();
        let native_parameter = Point2::new(r(3), r(7));
        assert_points_equal(
            &nurbs.evaluate_real(&native_parameter).unwrap(),
            &nurbs_parameters.evaluate_real(&native_parameter).unwrap(),
        );

        let projective = Surface::rational_bezier(
            vec![vec![p(0, 0, 0), p(1, 0, 0)], vec![p(0, 1, 0), p(1, 1, 0)]],
            vec![vec![r(1), r(2)], vec![r(1), r(2)]],
        )
        .unwrap();
        assert!(projective.affine_parameter_plane().unwrap().is_none());
    }

    /// Verify inverse degree and chart endpoints for both tensor families and reject coupled weights.
    #[test]
    fn affine_bilinear_projective_weights_have_exact_mobius_inverse_pcurves() {
        let surface = Surface::rational_bezier(
            vec![vec![p(0, 0, 1), p(1, 0, 1)], vec![p(0, 1, 1), p(1, 1, 1)]],
            vec![vec![r(1), r(2)], vec![r(3), r(6)]],
        )
        .unwrap();
        let curve = Curve3::rational_bezier(
            vec![
                Point3::new(r(0), q(1, 4), r(1)),
                Point3::new(q(1, 2), r(0), r(1)),
                Point3::new(r(1), q(3, 4), r(1)),
            ],
            vec![r(1), r(1), r(1)],
        )
        .unwrap();
        let pcurve = surface
            .affine_bilinear_inverse_pcurve(&curve)
            .unwrap()
            .expect("rank-one bilinear weights have a rational Möbius inverse");
        let Some(CurveGeometry2::RationalBezier(inverse)) = pcurve.geometry() else {
            panic!("Möbius inverse retains a rational Bézier carrier");
        };
        assert_eq!(inverse.degree(), 4);
        for parameter in [Real::zero(), q(1, 2), Real::one()] {
            let uv = pcurve
                .point_at(&parameter.clone().into())
                .unwrap()
                .coordinates()
                .expect("native pcurve coordinates")
                .clone();
            assert_points_equal(
                &surface
                    .evaluate_real(&Point2::new(uv.x().clone(), uv.y().clone()))
                    .unwrap(),
                &curve.evaluate_real(&parameter).unwrap(),
            );
        }

        let nurbs = Surface::nurbs(
            1,
            1,
            vec![vec![p(0, 0, 1), p(1, 0, 1)], vec![p(0, 1, 1), p(1, 1, 1)]],
            vec![vec![r(1), r(2)], vec![r(3), r(6)]],
            vec![r(2), r(2), r(5), r(5)],
            vec![r(-3), r(-3), r(7), r(7)],
        )
        .unwrap();
        let native = nurbs
            .affine_bilinear_inverse_pcurve(&curve)
            .unwrap()
            .expect("degree-one NURBS uses the same exact Möbius inverse");
        let Some(CurveGeometry2::RationalBezier(native_inverse)) = native.geometry() else {
            panic!("native-domain Möbius inverse remains rational Bézier");
        };
        assert_eq!(native_inverse.degree(), 4);
        let assert_curve_point = |actual: &CurvePoint2, expected: CurvePoint2| {
            assert_eq!(
                compare_reals(actual.x(), expected.x(), crate::STRICT_PREDICATES).value(),
                Some(Ordering::Equal)
            );
            assert_eq!(
                compare_reals(actual.y(), expected.y(), crate::STRICT_PREDICATES).value(),
                Some(Ordering::Equal)
            );
        };
        assert_curve_point(
            (native.start())
                .coordinates()
                .expect("native fixture value"),
            CurvePoint2::new(r(2), r(-2)),
        );
        assert_curve_point(
            (native.end()).coordinates().expect("native fixture value"),
            CurvePoint2::new(r(5), r(2)),
        );
        for parameter in [Real::zero(), q(1, 2), Real::one()] {
            let uv = native
                .point_at(&parameter.clone().into())
                .unwrap()
                .coordinates()
                .expect("native pcurve coordinates")
                .clone();
            assert_points_equal(
                &nurbs
                    .evaluate_real(&Point2::new(uv.x().clone(), uv.y().clone()))
                    .unwrap(),
                &curve.evaluate_real(&parameter).unwrap(),
            );
        }

        let nonseparable = Surface::rational_bezier(
            vec![vec![p(0, 0, 1), p(1, 0, 1)], vec![p(0, 1, 1), p(1, 1, 1)]],
            vec![vec![r(1), r(2)], vec![r(3), r(5)]],
        )
        .unwrap();
        assert!(
            nonseparable
                .affine_bilinear_inverse_pcurve(&curve)
                .unwrap()
                .is_none()
        );
    }

    /// Retain exponent one, native constant coordinates, transverse profile rulings and disjointness.
    #[test]
    fn linear_tensor_surfaces_intersect_parallel_planes_in_exact_iso_curves() {
        let rational = Surface::rational_bezier(
            vec![
                vec![p(0, 0, 0), p(1, 2, 0), p(2, 0, 0)],
                vec![p(0, 0, 2), p(1, 2, 2), p(2, 0, 2)],
            ],
            vec![vec![r(1), r(2), r(1)], vec![r(1), r(2), r(1)]],
        )
        .unwrap();
        let middle_plane = Surface::plane(p(0, 0, 1), Vector3::x(), Vector3::y()).unwrap();
        let SurfaceSurfaceIntersection::Curve(curve) =
            middle_plane.intersect_surface(&rational).unwrap()
        else {
            panic!("linear rational tensor patch must retain its exact middle iso-curve");
        };
        assert_eq!(curve.polynomial_contact_exponent(), Some(1));
        assert_eq!(curve.curve().kind(), Curve3Kind::RationalBezier);
        assert_points_equal(
            &curve.curve().evaluate_real(&q(1, 2)).unwrap(),
            &rational
                .evaluate_real(&Point2::new(q(1, 2), q(1, 2)))
                .unwrap(),
        );
        assert_eq!(
            curve
                .second_pcurve()
                .point_at(&Real::clone(&q(1, 2)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(1, 2), q(1, 2))
        );
        assert!(matches!(
            rational
                .intersect_surface(&Surface::plane(p(0, 0, 3), Vector3::x(), Vector3::y()).unwrap())
                .unwrap(),
            SurfaceSurfaceIntersection::None
        ));

        let nurbs = Surface::nurbs(
            2,
            1,
            vec![
                vec![p(0, 0, 0), p(1, 2, 0), p(2, 0, 0)],
                vec![p(0, 0, 3), p(1, 2, 3), p(2, 0, 3)],
            ],
            vec![vec![r(1), r(2), r(1)], vec![r(1), r(2), r(1)]],
            vec![r(0), r(0), r(0), r(1), r(1), r(1)],
            vec![r(0), r(0), r(1), r(1)],
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(curve) = nurbs
            .intersect_surface(&middle_plane)
            .expect("linear NURBS tensor iso-curve")
        else {
            panic!("linear NURBS tensor patch must retain one exact iso-curve");
        };
        assert_eq!(curve.polynomial_contact_exponent(), Some(1));
        assert_eq!(curve.curve().kind(), Curve3Kind::Nurbs);
        assert_points_equal(
            &curve.curve().evaluate_real(&q(1, 2)).unwrap(),
            &nurbs.evaluate_real(&Point2::new(q(1, 2), q(1, 3))).unwrap(),
        );
        assert_eq!(
            curve
                .first_pcurve()
                .point_at(&Real::clone(&q(1, 2)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(1, 2), q(1, 3))
        );

        let bilinear = Surface::rational_bezier(
            vec![vec![p(0, 0, 0), p(2, 0, 0)], vec![p(0, 0, 2), p(2, 0, 2)]],
            vec![vec![r(1), r(1)], vec![r(1), r(1)]],
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(curve) =
            bilinear.intersect_surface(&middle_plane).unwrap()
        else {
            panic!("bilinear tensor must fall through to its exact v-iso section");
        };
        assert_eq!(
            curve
                .first_pcurve()
                .point_at(&Real::clone(&q(1, 2)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(1, 2), q(1, 2))
        );

        let transverse = Surface::plane(p(1, 0, 0), Vector3::y(), Vector3::z()).unwrap();
        let SurfaceSurfaceIntersection::Curve(section) =
            rational.intersect_surface(&transverse).unwrap()
        else {
            panic!("a represented rational-profile plane root must lift to a tensor iso-curve");
        };
        let parameter = q(1, 2);
        let tensor_parameter = section
            .first_pcurve()
            .point_at(&Real::clone(&parameter).into())
            .map(crate::geometry::represented_test_surface_parameter)
            .unwrap();
        let plane_parameter = section
            .second_pcurve()
            .point_at(&Real::clone(&parameter).into())
            .map(crate::geometry::represented_test_surface_parameter)
            .unwrap();
        let point = section.curve().evaluate_real(&parameter).unwrap();
        assert_points_equal(&point, &rational.evaluate_real(&tensor_parameter).unwrap());
        assert_points_equal(&point, &transverse.evaluate_real(&plane_parameter).unwrap());
        assert_eq!(tensor_parameter, Point2::new(q(1, 2), q(1, 2)));
    }

    /// Recover (3/8,1/2) on oblique graphs and reject a clip requiring an unrepresented scalar root.
    #[test]
    fn u_linear_tensor_surfaces_retain_exact_non_isoparametric_plane_sections() {
        let controls = vec![
            vec![p(0, 0, 0), p(2, 0, 0)],
            vec![p(0, 2, 1), p(2, 2, 1)],
            vec![p(0, 2, 2), p(2, 2, 2)],
        ];
        let weights = vec![vec![r(1), r(1)], vec![r(2), r(2)], vec![r(3), r(3)]];
        let plane = Surface::plane(
            p(2, 0, 0),
            Vector3::y(),
            Vector3::from_xyz(r(1), r(0), r(-1)),
        )
        .unwrap();
        let rational = Surface::rational_bezier(controls.clone(), weights.clone()).unwrap();
        let SurfaceSurfaceIntersection::Curve(section) =
            plane.intersect_surface(&rational).unwrap()
        else {
            panic!("u-linear rational tensor must retain its exact oblique section");
        };
        assert_eq!(section.polynomial_contact_exponent(), Some(1));
        assert_eq!(section.curve().kind(), Curve3Kind::RationalBezier);
        let parameter = q(1, 2);
        let tensor_parameter = Point2::new(q(3, 8), parameter.clone());
        assert_eq!(
            section
                .second_pcurve()
                .point_at(&Real::clone(&parameter).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            tensor_parameter
        );
        assert_points_equal(
            &section.curve().evaluate_real(&parameter).unwrap(),
            &rational.evaluate_real(&tensor_parameter).unwrap(),
        );
        let materialized = section.second_pcurve().materialize().unwrap();
        assert_eq!(materialized.curve().family(), CurveFamily2::RationalBezier);
        assert_eq!(
            materialized
                .curve()
                .point_at(&parameter.clone().into())
                .unwrap()
                .coordinates()
                .expect("native pcurve coordinates")
                .clone(),
            CurvePoint2::new(q(3, 8), q(1, 2))
        );

        let nurbs = Surface::nurbs(
            1,
            2,
            controls,
            weights,
            vec![r(0), r(0), r(1), r(1)],
            vec![r(0), r(0), r(0), r(1), r(1), r(1)],
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(section) = nurbs.intersect_surface(&plane).unwrap()
        else {
            panic!("u-linear NURBS tensor must retain its exact oblique section");
        };
        assert_eq!(section.polynomial_contact_exponent(), Some(1));
        assert_eq!(section.curve().kind(), Curve3Kind::Nurbs);
        assert_eq!(
            section
                .first_pcurve()
                .point_at(&Real::clone(&parameter).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(3, 8), q(1, 2))
        );
        assert_points_equal(
            &section.curve().evaluate_real(&parameter).unwrap(),
            &nurbs.evaluate_real(&Point2::new(q(3, 8), q(1, 2))).unwrap(),
        );

        let disjoint = Surface::plane(
            p(5, 0, 0),
            Vector3::y(),
            Vector3::from_xyz(r(1), r(0), r(-1)),
        )
        .unwrap();
        assert!(matches!(
            rational.intersect_surface(&disjoint).unwrap(),
            SurfaceSurfaceIntersection::None
        ));
        let partially_trimmed = Surface::plane(
            p(1, 0, 0),
            Vector3::y(),
            Vector3::from_xyz(r(1), r(0), r(-1)),
        )
        .unwrap();
        assert_eq!(
            rational.intersect_surface(&partially_trimmed).unwrap_err(),
            GeometryError::UnrepresentableParameter,
            "certified algebraic trim roots must not be approximated into Real"
        );
    }

    /// Partition along two disjoint spline fragments, check stable replay and reject a forged interior control.
    #[test]
    fn partial_nurbs_tensor_sections_retain_multiple_disjoint_exact_fragments() {
        let controls = vec![
            vec![p(0, 0, 3), p(2, 0, 3)],
            vec![p(0, 1, 1), p(2, 1, 1)],
            vec![p(0, 2, 3), p(2, 2, 3)],
            vec![p(0, 3, 1), p(2, 3, 1)],
            vec![p(0, 4, 3), p(2, 4, 3)],
        ];
        let weights = vec![vec![r(1), r(1)]; controls.len()];
        let (patch, face) = crate::construction::nurbs_patch(
            1,
            1,
            controls,
            weights,
            vec![r(7), r(7), r(11), r(11)],
            vec![r(2), r(2), r(3), r(4), r(5), r(6), r(6)],
        )
        .unwrap();
        let tensor = patch.surface(patch.face(face).unwrap().surface()).unwrap();
        let plane = Surface::plane(
            p(2, 0, 0),
            Vector3::y(),
            Vector3::from_xyz(r(1), r(0), r(-1)),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curves(fragments) =
            tensor.intersect_surface(&plane).unwrap()
        else {
            panic!("piecewise-linear graph must retain two disjoint bounded fragments");
        };
        assert_eq!(fragments.len(), 2);
        for fragment in &fragments {
            for parameter in [
                fragment.curve().domain().represented_start().unwrap(),
                fragment.curve().domain().represented_end().unwrap(),
            ] {
                let tensor_parameter = fragment
                    .first_pcurve()
                    .point_at(&Real::clone(parameter).into())
                    .map(crate::geometry::represented_test_surface_parameter)
                    .unwrap();
                assert_eq!(tensor_parameter.x, r(7));
                assert_points_equal(
                    &fragment.curve().evaluate_real(parameter).unwrap(),
                    &tensor.evaluate_real(&tensor_parameter).unwrap(),
                );
            }
        }
        let (partitioned, partition) = patch
            .split_face_by_surface_curves(face, &fragments, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(partition.faces.len(), 3);
        assert_eq!(partition.traces.len(), 2);
        assert_eq!(partitioned.counts().faces, 3);
        for trace in &partition.traces {
            assert_eq!(trace.splits.len(), 1);
            assert_eq!(
                partitioned
                    .uses_of_edge(trace.splits[0].open().unwrap().face.edge)
                    .unwrap()
                    .len(),
                2
            );
        }
        let mut reversed_fragments = fragments.clone();
        reversed_fragments.reverse();
        let (reverse_partitioned, _) = patch
            .split_face_by_surface_curves(
                face,
                &reversed_fragments,
                SurfaceIntersectionOperand::First,
            )
            .unwrap();
        assert_eq!(
            reverse_partitioned.to_json().unwrap(),
            partitioned.to_json().unwrap()
        );
        let partitioned_json = partitioned.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&partitioned_json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            partitioned_json
        );

        let (split, record) = patch
            .split_face_by_surface_curve(face, &fragments[0], SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(split.counts().faces, 2);
        let graph_use = split
            .edge_use(record.open().unwrap().face.edge_uses[0])
            .unwrap();
        let graph_pcurve = split.pcurve(graph_use.pcurve()).unwrap();
        let Some(CurveGeometry2::Nurbs(graph)) = graph_pcurve.curve().geometry() else {
            panic!("cross-span partial graph must retain one NURBS pcurve");
        };
        let mut forged_controls = graph.affine_control_points().unwrap().to_vec();
        forged_controls[1] = CurvePoint2::new(
            forged_controls[1].x().clone() + Real::one(),
            forged_controls[1].y().clone(),
        );
        let forged = Pcurve::new(
            Curve2::try_nurbs(
                graph.degree(),
                forged_controls,
                graph.weights().to_vec(),
                graph.knots().to_vec(),
            )
            .unwrap(),
        );
        let mut edit = split.edit();
        edit.replace_pcurve(graph_use.pcurve(), forged).unwrap();
        assert!(
            edit.commit().is_err(),
            "partial graph validation must reject an endpoint-preserving control forgery"
        );
        let json = split.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Verify four distinct owners after a pair of traces meet a prior diagonal cut and replay the partition.
    #[test]
    fn surface_trace_chains_keep_prior_cut_junctions() {
        let (model, _) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let (face, surface) = model
            .faces()
            .find_map(|(id, face)| {
                let surface = model.surface(face.surface()).unwrap();
                (surface.plane_origin() == Some(&p(0, 0, 2))).then_some((id, surface))
            })
            .unwrap();
        let traces = [
            (p(0, 0, 2), p(2, 2, 2)),
            (p(0, 2, 2), p(1, 1, 2)),
            (p(1, 1, 2), p(2, 0, 2)),
        ]
        .into_iter()
        .map(|(a, b)| {
            SurfaceIntersectionCurve::on_plane(Curve3::line(a, b).unwrap(), surface).unwrap()
        })
        .collect::<Vec<_>>();
        let (partitioned, partition) = model
            .split_face_by_surface_curves(face, &traces, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(partition.faces.len(), 4);
        let mut owners = Vec::new();
        for (x, y) in [
            (Real::one(), q(1, 4)),
            (q(1, 4), Real::one()),
            (Real::one(), q(7, 4)),
            (q(7, 4), Real::one()),
        ] {
            let found = partition
                .faces
                .iter()
                .copied()
                .filter(|id| {
                    partitioned
                        .classify_surface_parameter_on_face(
                            *id,
                            &CurvePoint2::new(x.clone(), y.clone()).into(),
                        )
                        .unwrap()
                        == Classification::Decided(hypercurve::ContourPointLocation::Inside)
                })
                .collect::<Vec<_>>();
            assert_eq!(found.len(), 1);
            assert!(!owners.contains(&found[0]));
            owners.push(found[0]);
        }
        let json = partitioned.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Verify three distinct owners when two traces meet on a cuboid boundary and replay the partition.
    #[test]
    fn surface_trace_chains_keep_existing_boundary_junctions() {
        let (model, _) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let (face, surface) = model
            .faces()
            .find_map(|(id, face)| {
                let surface = model.surface(face.surface()).unwrap();
                (surface.plane_origin() == Some(&p(0, 0, 2))).then_some((id, surface))
            })
            .unwrap();
        let points = [p(0, 1, 2), p(1, 2, 2), p(2, 1, 2)];
        let traces = points
            .windows(2)
            .map(|points| {
                SurfaceIntersectionCurve::on_plane(
                    Curve3::line(points[0].clone(), points[1].clone()).unwrap(),
                    surface,
                )
                .unwrap()
            })
            .collect::<Vec<_>>();
        let (partitioned, partition) = model
            .split_face_by_surface_curves(face, &traces, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(partition.faces.len(), 3);
        let mut owners = Vec::new();
        for (x, y) in [
            (q(1, 4), q(7, 4)),
            (q(7, 4), q(7, 4)),
            (Real::one(), Real::one()),
        ] {
            let found = partition
                .faces
                .iter()
                .copied()
                .filter(|id| {
                    partitioned
                        .classify_surface_parameter_on_face(
                            *id,
                            &CurvePoint2::new(x.clone(), y.clone()).into(),
                        )
                        .unwrap()
                        == Classification::Decided(hypercurve::ContourPointLocation::Inside)
                })
                .collect::<Vec<_>>();
            assert_eq!(found.len(), 1);
            assert!(!owners.contains(&found[0]));
            owners.push(found[0]);
        }
        let json = partitioned.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Attach a selected vertical cut, reject forged chord references and refine after confirmed fresh-process replay.
    #[test]
    fn selected_pcurve_endpoints_attach_without_boundary_contact_records() {
        let (model, _) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
        let (face, surface) = model
            .faces()
            .find_map(|(id, face)| {
                let surface = model.surface(face.surface()).unwrap();
                (surface.plane_origin() == Some(&p(0, 0, 2))).then_some((id, surface))
            })
            .unwrap();
        let roots = hypercurve::BezierParameterPolynomial::try_new_power_basis(
            [-1, 1, 0, 0, 0, 1].into_iter().map(Real::from).collect(),
        )
        .unwrap()
        .isolate_unit_interval_roots()
        .unwrap();
        assert_eq!(roots.len(), 1);
        let selected: hypercurve::CurveParameter2 = roots[0].clone().into();
        assert!(selected.scalar().is_none());
        let point = |y: i32| {
            Curve2::from(
                hypercurve::LineSeg2::try_new(
                    CurvePoint2::from_values(0, y),
                    CurvePoint2::from_values(2, y),
                )
                .unwrap(),
            )
            .point_at(&selected)
            .unwrap()
        };
        let planar = Curve2::try_line(point(0), point(2)).unwrap();
        assert!(planar.start().coordinates().is_none());
        let (u, v) = surface.plane_directions().unwrap();
        let curve = Curve3::planar_image(
            planar.clone(),
            surface.plane_origin().unwrap().clone(),
            u.clone(),
            v.clone(),
        )
        .unwrap();
        // Identical world images in reflected UV frames do not supply an
        // identity parameter map for their point-ordered domains.
        let reflection = hypercurve::Similarity2::try_from_real_affine(
            (-1).into(),
            0.into(),
            0.into(),
            1.into(),
            0.into(),
            0.into(),
        )
        .unwrap();
        let reflected = Curve3::planar_image(
            planar.transform_similarity(&reflection).unwrap(),
            surface.plane_origin().unwrap().clone(),
            -u.clone(),
            v.clone(),
        )
        .unwrap();
        let (Curve3ExactData::PlanarImage(a), Curve3ExactData::PlanarImage(b)) =
            (curve.exact_data(), reflected.exact_data())
        else {
            unreachable!()
        };
        assert!(!a.parameterization_equals(&b).unwrap());
        let trace =
            SurfaceIntersectionCurve::from_exact_pcurves(curve, planar.clone(), planar).unwrap();
        assert!(
            trace
                .start_boundary_contacts(SurfaceIntersectionOperand::First)
                .is_empty()
        );
        let continue_after_replay = |cold: &crate::topology::ArenaModel| {
            let (edge_id, _) = cold
                .edges()
                .find(|(_, edge)| {
                    cold.curve(edge.curve()).unwrap().kind() == Curve3Kind::PlanarImage
                })
                .unwrap();
            let usage = cold.uses_of_edge(edge_id).unwrap()[0];
            let uv = point(1);
            let local = cold
                .pcurve(cold.edge_use(usage).unwrap().pcurve())
                .unwrap()
                .parameters_at_point(&uv)
                .unwrap();
            assert_eq!(local.len(), 1);
            let parameter = cold.edge_parameter_at(usage, &local[0]).unwrap();
            let (refined, detail) = cold.split_edge(edge_id, parameter).unwrap();
            let expected = surface.point_at(&uv).unwrap();
            assert!(
                refined
                    .vertex(detail.vertex)
                    .unwrap()
                    .point()
                    .coincides_with(&expected)
                    .unwrap()
            );
            let text = refined.to_json().unwrap();
            let again = crate::ImportedModel::from_json(&text, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(again.to_json().unwrap(), text);
        };
        /// An empty value selects stdin and a path selects an external attachment archive.
        const INPUT: &str = "HYPERBREP_SELECTED_ATTACHMENT_REPLAY";
        let build = || {
            let materialized = trace.first_pcurve().materialize().unwrap();
            let hypercurve::CurvePointLocations2::Locations(locations) =
                materialized.curve().point_locations(&point(1)).unwrap()
            else {
                unreachable!()
            };
            let middle = materialized
                .spatial_parameter_at(&locations[0].parameter().unwrap())
                .unwrap();
            let parts = [
                trace
                    .restrict_source(
                        ParameterRange::new(trace.curve().domain().start().clone(), middle.clone())
                            .unwrap(),
                    )
                    .unwrap(),
                trace
                    .restrict_source(
                        ParameterRange::new(middle, trace.curve().domain().end().clone()).unwrap(),
                    )
                    .unwrap(),
            ];
            assert_eq!(
                selected.compare(&q(1, 4).into()).unwrap(),
                Ordering::Greater
            );
            assert_eq!(selected.compare(&q(7, 8).into()).unwrap(), Ordering::Less);
            for parts in [
                parts.clone(),
                [parts[1].clone(), parts[0].clone()],
                [parts[1].reversed().unwrap(), parts[0].reversed().unwrap()],
            ] {
                let (chained, partition) = model
                    .split_face_by_surface_curves(face, &parts, SurfaceIntersectionOperand::First)
                    .unwrap();
                assert_eq!(partition.faces.len(), 2);
                assert_eq!(partition.traces.len(), 2);
                let receipts = partition
                    .traces
                    .iter()
                    .map(|trace| {
                        let crate::ArenaSurfaceCurveFaceSplit::ChainMember(receipt) =
                            &trace.splits[0]
                        else {
                            panic!("one atomic chain edit");
                        };
                        receipt
                    })
                    .collect::<Vec<_>>();
                assert!(Arc::ptr_eq(&receipts[0].chain, &receipts[1].chain));
                assert_ne!(receipts[0].chain_index, receipts[1].chain_index);
                assert_eq!(receipts[0].chain.edges.len(), 2);
                for edge in &receipts[0].chain.edges {
                    assert_eq!(chained.uses_of_edge(*edge).unwrap().len(), 2);
                }
                // The root bounds above put the vertical chain strictly between
                // x=1/2 and x=7/4. Both levels must select opposite material faces.
                for y in [q(1, 2), q(3, 2)] {
                    let mut material = [Vec::new(), Vec::new()];
                    for descendant in &partition.faces {
                        for (side, x) in [q(1, 2), q(7, 4)].into_iter().enumerate() {
                            match chained
                                .classify_surface_parameter_on_face(
                                    *descendant,
                                    &CurvePoint2::new(x, y.clone()).into(),
                                )
                                .unwrap()
                            {
                                Classification::Decided(
                                    hypercurve::ContourPointLocation::Inside,
                                ) => material[side].push(*descendant),
                                Classification::Decided(
                                    hypercurve::ContourPointLocation::Outside,
                                ) => {}
                                other => panic!("strict interior witness: {other:?}"),
                            }
                        }
                    }
                    assert_eq!(material[0].len(), 1);
                    assert_eq!(material[1].len(), 1);
                    assert_ne!(material[0], material[1]);
                }
                let chained_json = chained.to_json().unwrap();
                assert_eq!(
                    crate::ImportedModel::from_json(
                        &chained_json,
                        &crate::ArchiveLimits::default()
                    )
                    .unwrap()
                    .validate()
                    .unwrap()
                    .to_json()
                    .unwrap(),
                    chained_json
                );
            }
            let before = model.to_json().unwrap();
            let wrong_face = model
                .faces()
                .find(|(_, face)| {
                    model.surface(face.surface()).unwrap().plane_origin() == Some(&p(0, 0, 0))
                })
                .unwrap()
                .0;
            assert!(matches!(
                model.split_face_by_surface_curve(
                    wrong_face,
                    &trace,
                    SurfaceIntersectionOperand::First
                ),
                Err(crate::TopologyEditError::SurfaceCurveEndpointImageMismatch { .. })
            ));
            assert_eq!(model.to_json().unwrap(), before);
            let (split, detail) = model
                .split_face_by_surface_curve(face, &trace, SurfaceIntersectionOperand::First)
                .unwrap();
            let edge = split.edge(detail.open().unwrap().face.edge).unwrap();
            assert_eq!(
                split
                    .uses_of_edge(detail.open().unwrap().face.edge)
                    .unwrap()
                    .len(),
                2
            );
            for vertex in [edge.start(), edge.end()] {
                assert!(
                    split
                        .vertex(vertex)
                        .unwrap()
                        .point()
                        .try_coordinates()
                        .is_none()
                );
            }
            let text = split.to_json().unwrap();
            let raw: serde_json::Value = serde_json::from_str(&text).unwrap();
            let definitions = raw["selection"]["parameters"].as_array().unwrap();
            let selector = definitions
                .iter()
                .position(|v| v.get("PointOnChord").is_some())
                .unwrap();
            for reference in [selector, definitions.len(), 0] {
                let mut forged = raw.clone();
                forged["selection"]["parameters"][selector]["PointOnChord"]["chord"] =
                    serde_json::json!(reference);
                let forged = serde_json::to_string(&forged).unwrap();
                assert!(
                    crate::ImportedModel::from_json(&forged, &crate::ArchiveLimits::default())
                        .and_then(|raw| raw.validate())
                        .is_err()
                );
            }
            let mut forged = raw.clone();
            forged["selection"]["parameters"][selector]["PointOnChord"]["point"] =
                serde_json::json!({"Coordinates": [Real::zero(), Real::zero()]});
            assert!(
                crate::ImportedModel::from_json(
                    &serde_json::to_string(&forged).unwrap(),
                    &crate::ArchiveLimits::default()
                )
                .and_then(|raw| raw.validate())
                .is_err()
            );
            let limited = crate::ArchiveLimits {
                dependency_depth: 2,
                ..Default::default()
            };
            assert!(matches!(
                crate::ImportedModel::from_json(&text, &limited),
                Err(crate::PersistenceError::ResourceLimit(_))
            ));

            text
        };
        model_replay::in_both(
            "geometry::tests::selected_pcurve_endpoints_attach_without_boundary_contact_records",
            INPUT,
            build,
            |text| {
                let cold = crate::ImportedModel::from_json(text, &crate::ArchiveLimits::default())
                    .unwrap()
                    .validate()
                    .unwrap();
                assert_eq!(cold.to_json().unwrap(), text);
                continue_after_replay(&cold);
                assert_eq!(cold.to_json().unwrap(), text);
            },
        );
    }

    /// An unmatched exact filter exits successfully without consuming the archive.
    #[test]
    #[should_panic(expected = "missing verified selected model HYPERBREP_ABSENT_RECEIVER")]
    fn replay_requires_the_intended_receiver() {
        model_replay::send(
            "geometry::tests::absent_receiver",
            "HYPERBREP_ABSENT_RECEIVER",
            "",
            "",
        );
    }

    /// Require a single crossing vertex for four tensor faces and stable replay under trace permutation.
    #[test]
    fn crossing_tensor_surface_curves_are_atomized_by_exact_pcurve_contacts() {
        let controls = vec![vec![p(0, 0, 0), p(2, 0, 0)], vec![p(0, 2, 0), p(2, 2, 0)]];
        let weights = vec![vec![Real::one(), Real::one()]; 2];
        let (patch, face) = crate::construction::rational_bezier_patch(controls, weights).unwrap();
        let surface = patch.surface(patch.face(face).unwrap().surface()).unwrap();
        let x_plane = Surface::plane(p(1, 0, 0), Vector3::y(), Vector3::z()).unwrap();
        let y_plane = Surface::plane(p(0, 1, 0), Vector3::x(), Vector3::z()).unwrap();
        let SurfaceSurfaceIntersection::Curve(x_trace) =
            surface.intersect_surface(&x_plane).unwrap()
        else {
            panic!("x selection must retain one exact tensor iso-curve");
        };
        let SurfaceSurfaceIntersection::Curve(y_trace) =
            surface.intersect_surface(&y_plane).unwrap()
        else {
            panic!("y selection must retain one exact tensor iso-curve");
        };

        let traces = [*x_trace, *y_trace];
        let (partitioned, partition) = patch
            .split_face_by_surface_curves(face, &traces, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(partition.faces.len(), 4);
        assert_eq!(partition.traces.len(), 2);
        assert_eq!(
            partition
                .traces
                .iter()
                .map(|trace| trace.segments.len())
                .sum::<usize>(),
            3
        );
        assert_eq!(
            partition
                .traces
                .iter()
                .map(|trace| trace.splits.len())
                .sum::<usize>(),
            3
        );
        let shared_crossing_vertices = partition
            .traces
            .iter()
            .flat_map(|trace| &trace.splits)
            .flat_map(|split| {
                let edge = partitioned.edge(split.open().unwrap().face.edge).unwrap();
                [edge.start(), edge.end()]
            })
            .filter(|vertex| {
                let point = partitioned.vertex(*vertex).unwrap().point();
                point3_equal(
                    (point).try_coordinates().unwrap(),
                    &p(1, 1, 0),
                    crate::STRICT_PREDICATES,
                )
                .value()
                    == Some(true)
            })
            .collect::<std::collections::HashSet<_>>();
        assert_eq!(shared_crossing_vertices.len(), 1);

        let (reversed, _) = patch
            .split_face_by_surface_curves(
                face,
                &[traces[1].clone(), traces[0].clone()],
                SurfaceIntersectionOperand::First,
            )
            .unwrap();
        let json = partitioned.to_json().unwrap();
        assert_eq!(reversed.to_json().unwrap(), json);
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Check shared loop edges, conserved area and volume, reversal and replay after one interior cut.
    #[test]
    fn closed_planar_surface_curve_authors_identity_shared_outer_and_inner_wires() {
        let (model, solid) = crate::construction::cuboid(p(0, 0, 0), p(10, 10, 10)).unwrap();
        let (face, surface) = model
            .faces()
            .find_map(|(face, record)| {
                let surface = model.surface(record.surface()).unwrap();
                surface.plane_origin().and_then(|origin| {
                    (point3_equal(origin, &p(0, 0, 10), crate::STRICT_PREDICATES).value()
                        == Some(true))
                    .then_some((face, surface))
                })
            })
            .expect("cuboid has a top planar face");
        let SurfaceGeometry::Plane(plane) = &surface.data.geometry else {
            unreachable!("selected surface is planar");
        };
        let loop_curve = Curve3::rational_bezier(
            vec![
                p(5, 3, 10),
                p(8, 3, 10),
                p(8, 7, 10),
                p(5, 7, 10),
                p(2, 7, 10),
                p(2, 3, 10),
                p(5, 3, 10),
            ],
            vec![Real::one(); 7],
        )
        .unwrap();
        let trace = SurfaceIntersectionCurve::new(
            loop_curve.clone(),
            SurfaceIntersectionPcurve::plane_projection(loop_curve.clone(), plane),
            SurfaceIntersectionPcurve::plane_projection(loop_curve.clone(), plane),
        );
        let materialized = trace.first_pcurve().materialize().unwrap();
        let loop_path =
            hypercurve::CurvePath2::try_new(vec![materialized.curve().clone()]).unwrap();
        assert!(matches!(
            crate::error::classified(loop_path.boundary_loop().unwrap().signed_area()).unwrap(),
            Classification::Decided(Some(_))
        ));
        let original_area = model.face_area(face).unwrap();
        let original_volume = model.solid_volume(solid).unwrap();
        let (partitioned, split) = model
            .split_face_by_surface_curve(face, &trace, SurfaceIntersectionOperand::First)
            .unwrap();
        let closed = split.closed().expect("closed trace returns a loop split");
        assert_eq!(closed.first_face, face);
        assert_eq!(partitioned.face(face).unwrap().inner().len(), 1);
        assert_eq!(
            partitioned.face(closed.second_face).unwrap().outer(),
            Some(closed.second_wire)
        );
        for edge in closed.edges {
            assert_eq!(partitioned.uses_of_edge(edge).unwrap().len(), 2);
        }
        assert_eq!(
            compare_reals(
                &(partitioned.face_area(closed.first_face).unwrap()
                    + partitioned.face_area(closed.second_face).unwrap()),
                &original_area,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                &partitioned.solid_volume(solid).unwrap(),
                &original_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let json = partitioned.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );

        let reversed_circle = loop_curve.reversed().unwrap();
        let reversed_trace = SurfaceIntersectionCurve::new(
            reversed_circle.clone(),
            SurfaceIntersectionPcurve::plane_projection(reversed_circle.clone(), plane),
            SurfaceIntersectionPcurve::plane_projection(reversed_circle.clone(), plane),
        );
        let (reversed, _) = model
            .split_face_by_surface_curve(face, &reversed_trace, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(reversed.to_json().unwrap(), json);
    }

    /// Require three faces with conserved area and volume after nested cuts in either order and direction.
    #[test]
    fn nested_closed_surface_curves_partition_descendants_independent_of_order_and_direction() {
        let (model, solid) = crate::construction::cuboid(p(0, 0, 0), p(10, 10, 10)).unwrap();
        let (face, surface) = model
            .faces()
            .find_map(|(face, record)| {
                let surface = model.surface(record.surface()).unwrap();
                surface.plane_origin().and_then(|origin| {
                    (point3_equal(origin, &p(0, 0, 10), crate::STRICT_PREDICATES).value()
                        == Some(true))
                    .then_some((face, surface))
                })
            })
            .expect("cuboid has a top planar face");
        let SurfaceGeometry::Plane(plane) = &surface.data.geometry else {
            unreachable!("selected surface is planar");
        };
        let trace = |controls: Vec<Point3>| {
            let curve = Curve3::rational_bezier(controls, vec![Real::one(); 7]).unwrap();
            SurfaceIntersectionCurve::new(
                curve.clone(),
                SurfaceIntersectionPcurve::plane_projection(curve.clone(), plane),
                SurfaceIntersectionPcurve::plane_projection(curve, plane),
            )
        };
        let outer = trace(vec![
            p(5, 2, 10),
            p(8, 2, 10),
            p(8, 8, 10),
            p(5, 8, 10),
            p(2, 8, 10),
            p(2, 2, 10),
            p(5, 2, 10),
        ]);
        let inner = trace(vec![
            p(5, 4, 10),
            p(6, 4, 10),
            p(6, 6, 10),
            p(5, 6, 10),
            p(4, 6, 10),
            p(4, 4, 10),
            p(5, 4, 10),
        ]);
        let original_area = model.face_area(face).unwrap();
        let original_volume = model.solid_volume(solid).unwrap();
        let (partitioned, partition) = model
            .split_face_by_surface_curves(
                face,
                &[inner.clone(), outer.clone()],
                SurfaceIntersectionOperand::First,
            )
            .unwrap();
        assert_eq!(partition.faces.len(), 3);
        assert_eq!(partition.traces.len(), 2);
        assert!(
            partition
                .traces
                .iter()
                .all(|trace| trace.splits.len() == 1 && trace.splits[0].closed().is_some())
        );
        for split in partition.traces.iter().flat_map(|trace| &trace.splits) {
            for edge in split.closed().unwrap().edges {
                assert_eq!(partitioned.uses_of_edge(edge).unwrap().len(), 2);
            }
        }
        let partitioned_area = partition
            .faces
            .iter()
            .map(|face| partitioned.face_area(*face).unwrap())
            .fold(Real::zero(), |sum, area| sum + area);
        assert_eq!(
            compare_reals(&partitioned_area, &original_area, crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                &partitioned.solid_volume(solid).unwrap(),
                &original_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let reverse_trace = |source: &SurfaceIntersectionCurve| {
            let curve = source.curve().reversed().unwrap();
            SurfaceIntersectionCurve::new(
                curve.clone(),
                SurfaceIntersectionPcurve::plane_projection(curve.clone(), plane),
                SurfaceIntersectionPcurve::plane_projection(curve, plane),
            )
        };
        let (reversed, _) = model
            .split_face_by_surface_curves(
                face,
                &[reverse_trace(&outer), reverse_trace(&inner)],
                SurfaceIntersectionOperand::First,
            )
            .unwrap();
        let json = partitioned.to_json().unwrap();
        assert_eq!(reversed.to_json().unwrap(), json);
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Resolve a line and closed loop into three open cuts and check the four faces under reversal and replay.
    #[test]
    fn boundary_trace_atomizes_a_closed_curve_into_unambiguous_descendant_segments() {
        let (model, solid) = crate::construction::cuboid(p(0, 0, 0), p(10, 10, 10)).unwrap();
        let (face, surface) = model
            .faces()
            .find_map(|(face, record)| {
                let surface = model.surface(record.surface()).unwrap();
                surface.plane_origin().and_then(|origin| {
                    (point3_equal(origin, &p(0, 0, 10), crate::STRICT_PREDICATES).value()
                        == Some(true))
                    .then_some((face, surface))
                })
            })
            .expect("cuboid has a top planar face");
        let SurfaceGeometry::Plane(plane) = &surface.data.geometry else {
            unreachable!("selected surface is planar");
        };
        let retain = |curve: Curve3| {
            SurfaceIntersectionCurve::new(
                curve.clone(),
                SurfaceIntersectionPcurve::plane_projection(curve.clone(), plane),
                SurfaceIntersectionPcurve::plane_projection(curve, plane),
            )
        };
        let line = retain(Curve3::line(p(5, 0, 10), p(5, 10, 10)).unwrap());
        let closed = retain(
            Curve3::rational_bezier(
                vec![
                    p(5, 3, 10),
                    p(8, 3, 10),
                    p(8, 7, 10),
                    p(5, 7, 10),
                    p(2, 7, 10),
                    p(2, 3, 10),
                    p(5, 3, 10),
                ],
                vec![Real::one(); 7],
            )
            .unwrap(),
        );
        let original_area = model.face_area(face).unwrap();
        let original_volume = model.solid_volume(solid).unwrap();
        let (partitioned, partition) = model
            .split_face_by_surface_curves(
                face,
                &[closed.clone(), line.clone()],
                SurfaceIntersectionOperand::First,
            )
            .unwrap();
        assert_eq!(partition.faces.len(), 4);
        assert_eq!(partition.traces.len(), 2);
        assert_eq!(
            partition
                .traces
                .iter()
                .map(|trace| trace.segments.len())
                .sum::<usize>(),
            3
        );
        assert!(
            partition
                .traces
                .iter()
                .flat_map(|trace| &trace.splits)
                .all(|split| split.open().is_some())
        );
        let partitioned_area = partition
            .faces
            .iter()
            .map(|face| partitioned.face_area(*face).unwrap())
            .fold(Real::zero(), |sum, area| sum + area);
        assert_eq!(
            compare_reals(&partitioned_area, &original_area, crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                &partitioned.solid_volume(solid).unwrap(),
                &original_volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let (reversed, _) = model
            .split_face_by_surface_curves(
                face,
                &[line.reversed().unwrap(), closed.reversed().unwrap()],
                SurfaceIntersectionOperand::First,
            )
            .unwrap();
        let json = partitioned.to_json().unwrap();
        assert_eq!(reversed.to_json().unwrap(), json);
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Check the transposed graph midpoint in Bézier and native spline coordinates, then split and reload both patches.
    #[test]
    fn v_linear_tensor_surfaces_retain_noniso_sections_and_native_domains() {
        let controls = vec![
            vec![p(0, 0, 0), p(1, 2, 0), p(2, 2, 0)],
            vec![p(0, 0, 2), p(1, 2, 2), p(2, 2, 2)],
        ];
        let weights = vec![vec![r(1), r(2), r(3)], vec![r(1), r(2), r(3)]];
        let plane = Surface::plane(
            p(2, 0, 0),
            Vector3::y(),
            Vector3::from_xyz(r(1), r(0), r(-1)),
        )
        .unwrap();
        let rational = Surface::rational_bezier(controls.clone(), weights.clone()).unwrap();
        let SurfaceSurfaceIntersection::Curve(section) =
            rational.intersect_surface(&plane).unwrap()
        else {
            panic!("v-linear rational tensor must retain its exact graph section");
        };
        assert_eq!(section.polynomial_contact_exponent(), Some(1));
        assert_eq!(section.curve().kind(), Curve3Kind::RationalBezier);
        assert_eq!(
            section
                .first_pcurve()
                .point_at(&Real::clone(&q(1, 2)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(1, 2), q(3, 8))
        );
        assert_points_equal(
            &section.curve().evaluate_real(&q(1, 2)).unwrap(),
            &rational
                .evaluate_real(&Point2::new(q(1, 2), q(3, 8)))
                .unwrap(),
        );

        let nurbs = Surface::nurbs(
            2,
            1,
            controls.clone(),
            weights.clone(),
            vec![r(2), r(2), r(2), r(5), r(5), r(5)],
            vec![r(7), r(7), r(11), r(11)],
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(section) = plane.intersect_surface(&nurbs).unwrap()
        else {
            panic!("v-linear NURBS tensor must retain its native graph section");
        };
        assert_eq!(section.curve().domain().represented_start().unwrap(), &r(2));
        assert_eq!(section.curve().domain().represented_end().unwrap(), &r(5));
        assert_eq!(
            section
                .second_pcurve()
                .point_at(&Real::clone(&q(7, 2)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(7, 2), q(17, 2))
        );
        let materialized = section.second_pcurve().materialize().unwrap();
        assert_eq!(
            materialized.correspondence().affine_coefficients(),
            Some((&r(3), &r(2)))
        );
        assert_eq!(
            materialized
                .curve()
                .point_at(&q(1, 2).clone().into())
                .unwrap()
                .coordinates()
                .expect("native pcurve coordinates")
                .clone(),
            CurvePoint2::new(q(7, 2), q(17, 2))
        );

        let (rational_patch, rational_face) =
            crate::construction::rational_bezier_patch(controls.clone(), weights.clone()).unwrap();
        let rational_surface = rational_patch
            .surface(rational_patch.face(rational_face).unwrap().surface())
            .unwrap();
        let SurfaceSurfaceIntersection::Curve(rational_section) =
            rational_surface.intersect_surface(&plane).unwrap()
        else {
            panic!("v-linear rational patch must retain its graph section");
        };
        let (rational_split, _) = rational_patch
            .split_face_by_surface_curve(
                rational_face,
                &rational_section,
                SurfaceIntersectionOperand::First,
            )
            .unwrap();
        assert_eq!(rational_split.counts().faces, 2);
        let rational_json = rational_split.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&rational_json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            rational_json
        );

        let (nurbs_patch, nurbs_face) = crate::construction::nurbs_patch(
            2,
            1,
            controls,
            weights,
            vec![r(2), r(2), r(2), r(5), r(5), r(5)],
            vec![r(7), r(7), r(11), r(11)],
        )
        .unwrap();
        let nurbs_surface = nurbs_patch
            .surface(nurbs_patch.face(nurbs_face).unwrap().surface())
            .unwrap();
        let SurfaceSurfaceIntersection::Curve(nurbs_section) =
            nurbs_surface.intersect_surface(&plane).unwrap()
        else {
            panic!("v-linear NURBS patch must retain its native graph section");
        };
        let (nurbs_split, _) = nurbs_patch
            .split_face_by_surface_curve(
                nurbs_face,
                &nurbs_section,
                SurfaceIntersectionOperand::First,
            )
            .unwrap();
        assert_eq!(nurbs_split.counts().faces, 2);
        let nurbs_json = nurbs_split.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&nurbs_json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            nurbs_json
        );
    }

    /// Reject an interior control edit that preserves both endpoints of a rational graph cut.
    #[test]
    fn rational_tensor_graph_sections_split_and_revalidate_trimmed_topology() {
        let controls = vec![
            vec![p(0, 0, 0), p(2, 0, 0)],
            vec![p(0, 2, 1), p(2, 2, 1)],
            vec![p(0, 2, 2), p(2, 2, 2)],
        ];
        let weights = vec![vec![r(1), r(1)], vec![r(2), r(2)], vec![r(3), r(3)]];
        let (patch, face) = crate::construction::rational_bezier_patch(controls, weights).unwrap();
        let surface = patch.surface(patch.face(face).unwrap().surface()).unwrap();
        let plane = Surface::plane(
            p(2, 0, 0),
            Vector3::y(),
            Vector3::from_xyz(r(1), r(0), r(-1)),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(section) = surface.intersect_surface(&plane).unwrap()
        else {
            panic!("translation tensor must retain one exact graph section");
        };
        let (split, record) = patch
            .split_face_by_surface_curve(face, &section, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(split.counts().faces, 2);
        assert_eq!(record.first_face(), face);
        let graph_use = split
            .edge_use(record.open().unwrap().face.edge_uses[0])
            .unwrap();
        let graph_pcurve = split.pcurve(graph_use.pcurve()).unwrap();
        let Some(CurveGeometry2::RationalBezier(graph)) = graph_pcurve.curve().geometry() else {
            panic!("split tensor section must retain one rational graph pcurve");
        };
        let mut forged_controls = graph.affine_control_points().unwrap().to_vec();
        forged_controls[1] = CurvePoint2::new(
            forged_controls[1].x().clone() + Real::one(),
            forged_controls[1].y().clone(),
        );
        let forged = Pcurve::new(Curve2::from(
            RationalBezier2::try_new(forged_controls, graph.weights().to_vec()).unwrap(),
        ));
        let mut edit = split.edit();
        edit.replace_pcurve(graph_use.pcurve(), forged).unwrap();
        assert!(
            edit.commit().is_err(),
            "endpoint-preserving graph forgery must fail full control-net validation"
        );
        let json = split.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// The complete bilinear graph u = 1/2 lies inside the unit square.
    /// A denied bound must stop the query before any clipping fallback.
    #[test]
    fn bilinear_box_preserves_denied_work() {
        use hypersolve::work_budget::{
            CancellationToken, WorkKind, consume, with_cancellable_budget,
        };
        let (graph, _) = bilinear_plane_parameter_graph(
            &[[(-1).into(), 1.into()], [(-1).into(), 1.into()]],
            TensorAxis::V,
        )
        .unwrap()
        .unwrap();
        assert!(rational_curve_bounds_inside_unit_square(&graph).unwrap());
        let mut observed = None;
        let denied = crate::OperationContext::strict(crate::WorkBudget::ZERO).evaluate(|| {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            observed = Some(rational_curve_bounds_inside_unit_square(&graph));
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let error = observed.unwrap().unwrap_err();
        assert!(error.is_resource_failure());
        assert!(
            matches!(error, GeometryError::PlanarCurve(hypercurve::ExactCurveError::Blocked(cause)) if cause.reason()==hypercurve::UncertaintyReason::BudgetExhausted)
        );

        let token = CancellationToken::new();
        let mut stopped = None;
        let cancelled = with_cancellable_budget(crate::WorkBudget::UNLIMITED, &token, || {
            token.cancel();
            stopped = Some(rational_curve_bounds_inside_unit_square(&graph));
        });
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert!(stopped.unwrap().unwrap_err().is_resource_failure());

        assert!(rational_curve_bounds_inside_unit_square(&graph).unwrap());
    }

    /// Certify a quartic image by nine exact evaluations and test clipping, translation and forged graph rejection.
    #[test]
    fn polynomial_bilinear_plane_sections_are_exact_clipped_and_replayable() {
        let controls = vec![vec![p(0, 0, 0), p(2, 0, 0)], vec![p(0, 2, 0), p(2, 2, 1)]];
        let weights = vec![vec![r(1), r(1)], vec![r(1), r(1)]];
        let surface = Surface::rational_bezier(controls.clone(), weights.clone()).unwrap();
        let section_plane = Surface::plane(
            p(1, 0, 0),
            Vector3::y(),
            Vector3::from_xyz(r(2), r(0), r(-1)),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(section) =
            surface.intersect_surface(&section_plane).unwrap()
        else {
            panic!("polynomial bilinear patch must retain one exact rational section");
        };
        assert_eq!(section.curve().kind(), Curve3Kind::RationalBezier);
        assert_eq!(
            section
                .first_pcurve()
                .point_at(&Real::clone(&q(1, 2)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(1, 3), q(1, 2))
        );
        assert_points_equal(
            &section.curve().evaluate_real(&q(1, 2)).unwrap(),
            &Point3::new(q(2, 3), r(1), q(1, 6)),
        );
        // Both sides are rational quartics. Nine distinct exact parameters
        // certify the complete cross-multiplied degree-eight identity
        // independently of the construction's control-net arithmetic.
        for numerator in 0_i64..=8 {
            let parameter = q(numerator, 8);
            let surface_parameter = section
                .first_pcurve()
                .point_at(&Real::clone(&parameter).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap();
            assert_points_equal(
                &section.curve().evaluate_real(&parameter).unwrap(),
                &surface
                    .evaluate_real(&Point2::new(
                        surface_parameter.x.clone(),
                        surface_parameter.y.clone(),
                    ))
                    .unwrap(),
            );
        }

        let SurfaceSurfaceIntersection::Curve(swapped) =
            section_plane.intersect_surface(&surface).unwrap()
        else {
            panic!("operand reversal must retain the same exact rational section");
        };
        assert_eq!(
            swapped
                .second_pcurve()
                .point_at(&Real::clone(&q(1, 2)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(1, 3), q(1, 2))
        );
        assert_points_equal(
            &swapped.curve().evaluate_real(&q(1, 2)).unwrap(),
            &section.curve().evaluate_real(&q(1, 2)).unwrap(),
        );

        let u_graph_plane = Surface::plane(
            p(0, 1, 0),
            Vector3::x(),
            Vector3::from_xyz(r(0), r(2), r(-1)),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(u_graph_section) =
            surface.intersect_surface(&u_graph_plane).unwrap()
        else {
            panic!("bilinear plane section must solve through either parameter axis");
        };
        assert_eq!(
            u_graph_section
                .first_pcurve()
                .point_at(&Real::clone(&q(1, 2)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(1, 2), q(1, 3))
        );
        assert_points_equal(
            &u_graph_section.curve().evaluate_real(&q(1, 2)).unwrap(),
            &Point3::new(r(1), q(2, 3), q(1, 6)),
        );

        let clipping_plane = Surface::plane(
            p(3, 0, 0),
            Vector3::y(),
            Vector3::from_xyz(r(2), r(0), r(-1)),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(clipped) =
            surface.intersect_surface(&clipping_plane).unwrap()
        else {
            panic!("rectangle clipping must retain the represented section fragment");
        };
        assert_eq!(clipped.curve().domain().represented_start().unwrap(), &r(0));
        assert_eq!(clipped.curve().domain().represented_end().unwrap(), &r(1));
        assert_eq!(
            clipped
                .first_pcurve()
                .point_at(&Real::clone(&r(0)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(r(1), q(1, 2))
        );
        assert_eq!(
            clipped
                .first_pcurve()
                .point_at(&Real::clone(&r(1)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(3, 4), r(1))
        );
        assert_points_equal(
            &clipped.curve().evaluate_real(&r(0)).unwrap(),
            &Point3::new(r(2), r(1), q(1, 2)),
        );
        assert_points_equal(
            &clipped.curve().evaluate_real(&r(1)).unwrap(),
            &Point3::new(q(3, 2), r(2), q(3, 4)),
        );

        let disjoint_plane = Surface::plane(
            p(5, 0, 0),
            Vector3::y(),
            Vector3::from_xyz(r(2), r(0), r(-1)),
        )
        .unwrap();
        assert!(matches!(
            surface.intersect_surface(&disjoint_plane).unwrap(),
            SurfaceSurfaceIntersection::None
        ));
        let pole_plane =
            Surface::plane(Point3::new(r(0), r(0), q(1, 4)), Vector3::x(), Vector3::y()).unwrap();
        let SurfaceSurfaceIntersection::Curve(pole_branch) =
            surface.intersect_surface(&pole_plane).unwrap()
        else {
            panic!("retained polynomial bilinear pole branch must be exact");
        };
        assert_eq!(
            pole_branch
                .first_pcurve()
                .point_at(&Real::clone(&r(0)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(r(1), q(1, 4))
        );
        assert_eq!(
            pole_branch
                .first_pcurve()
                .point_at(&Real::clone(&r(1)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(1, 4), r(1))
        );
        assert_points_equal(
            &pole_branch.curve().evaluate_real(&r(0)).unwrap(),
            &Point3::new(r(2), q(1, 2), q(1, 4)),
        );
        assert_points_equal(
            &pole_branch.curve().evaluate_real(&r(1)).unwrap(),
            &Point3::new(q(1, 2), r(2), q(1, 4)),
        );

        let off_domain_pole_surface = Surface::rational_bezier(
            vec![
                vec![
                    Point3::new(r(0), r(0), q(-3, 2)),
                    Point3::new(r(2), r(0), r(-2)),
                ],
                vec![p(0, 2, -1), p(2, 2, 1)],
            ],
            vec![vec![r(2), r(1)], vec![r(1), r(1)]],
        )
        .unwrap();
        let coordinate_plane =
            Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        let SurfaceSurfaceIntersection::Curve(pole_clipped) = off_domain_pole_surface
            .intersect_surface(&coordinate_plane)
            .unwrap()
        else {
            panic!("UV clipping must precede weighted spatial composition");
        };
        assert_eq!(
            pole_clipped
                .first_pcurve()
                .point_at(&Real::clone(&r(0)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(r(1), q(2, 3))
        );
        assert_eq!(
            pole_clipped
                .first_pcurve()
                .point_at(&Real::clone(&r(1)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(1, 2), r(1))
        );
        assert_points_equal(
            &pole_clipped.curve().evaluate_real(&r(0)).unwrap(),
            &Point3::new(r(2), q(4, 3), r(0)),
        );
        assert_points_equal(
            &pole_clipped.curve().evaluate_real(&r(1)).unwrap(),
            &p(1, 2, 0),
        );

        let translation = Matrix4::affine_translation([r(3), r(-2), r(5)]);
        let translated_surface = surface
            .transformed(&TransformMetric::new(&translation), false)
            .unwrap();
        let translated_plane = section_plane
            .transformed(&TransformMetric::new(&translation), false)
            .unwrap();
        let SurfaceSurfaceIntersection::Curve(translated) = translated_surface
            .intersect_surface(&translated_plane)
            .unwrap()
        else {
            panic!("translated bilinear section must retain its exact construction");
        };
        let expected =
            section.curve().evaluate_real(&q(1, 2)).unwrap() + Vector3::from_xyz(r(3), r(-2), r(5));
        assert_points_equal(
            &translated.curve().evaluate_real(&q(1, 2)).unwrap(),
            &expected,
        );

        let (patch, face) =
            crate::construction::rational_bezier_patch(controls.clone(), weights.clone()).unwrap();
        let patch_surface = patch.surface(patch.face(face).unwrap().surface()).unwrap();
        let SurfaceSurfaceIntersection::Curve(patch_section) =
            patch_surface.intersect_surface(&section_plane).unwrap()
        else {
            panic!("bilinear patch must retain its exact graph section");
        };
        let (split, record) = patch
            .split_face_by_surface_curve(face, &patch_section, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(split.counts().faces, 2);
        let graph_use = split
            .edge_use(record.open().unwrap().face.edge_uses[0])
            .unwrap();
        let graph_pcurve = split.pcurve(graph_use.pcurve()).unwrap();
        let Some(CurveGeometry2::RationalBezier(graph)) = graph_pcurve.curve().geometry() else {
            panic!("bilinear split must retain its exact rational graph pcurve");
        };
        let mut forged_controls = graph.affine_control_points().unwrap().to_vec();
        forged_controls[1] = CurvePoint2::new(
            forged_controls[1].x().clone() + Real::one(),
            forged_controls[1].y().clone(),
        );
        let forged = Pcurve::new(Curve2::from(
            RationalBezier2::try_new(forged_controls, graph.weights().to_vec()).unwrap(),
        ));
        let mut edit = split.edit();
        edit.replace_pcurve(graph_use.pcurve(), forged).unwrap();
        assert!(
            edit.commit().is_err(),
            "endpoint-preserving bilinear graph forgery must fail full control-net validation"
        );
        let json = split.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );

        let SurfaceSurfaceIntersection::Curve(partial_section) =
            patch_surface.intersect_surface(&clipping_plane).unwrap()
        else {
            panic!("bilinear patch must retain its exact clipped graph section");
        };
        let (partial_split, _) = patch
            .split_face_by_surface_curve(face, &partial_section, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(partial_split.counts().faces, 2);
        let partial_json = partial_split.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&partial_json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            partial_json
        );
    }

    /// Check the weighted quartic identity in both chart systems and revalidate full and clipped cuts.
    #[test]
    fn rational_bilinear_plane_sections_preserve_weighted_homogeneous_images() {
        let controls = vec![vec![p(0, 0, 0), p(2, 0, 0)], vec![p(0, 2, 0), p(2, 2, 1)]];
        let weights = vec![vec![r(1), r(2)], vec![r(3), r(4)]];
        let surface = Surface::rational_bezier(controls.clone(), weights.clone()).unwrap();
        let section_plane = Surface::plane(
            p(1, 0, 0),
            Vector3::y(),
            Vector3::from_xyz(r(2), r(0), r(-1)),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(section) =
            surface.intersect_surface(&section_plane).unwrap()
        else {
            panic!("weighted bilinear patch must retain one exact rational section");
        };
        assert_eq!(section.curve().kind(), Curve3Kind::RationalBezier);
        assert_eq!(
            section
                .first_pcurve()
                .point_at(&Real::clone(&q(1, 2)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(2, 9), q(1, 2))
        );
        assert_points_equal(
            &section.curve().evaluate_real(&q(1, 2)).unwrap(),
            &Point3::new(q(3, 5), q(29, 20), q(1, 5)),
        );
        // This independently certifies the weighted rational-quartic identity
        // rather than trusting the shared homogeneous construction helper.
        for numerator in 0_i64..=8 {
            let parameter = q(numerator, 8);
            let surface_parameter = section
                .first_pcurve()
                .point_at(&Real::clone(&parameter).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap();
            assert_points_equal(
                &section.curve().evaluate_real(&parameter).unwrap(),
                &surface
                    .evaluate_real(&Point2::new(
                        surface_parameter.x.clone(),
                        surface_parameter.y.clone(),
                    ))
                    .unwrap(),
            );
        }

        let SurfaceSurfaceIntersection::Curve(swapped) =
            section_plane.intersect_surface(&surface).unwrap()
        else {
            panic!("weighted bilinear section must survive operand reversal");
        };
        assert_eq!(
            swapped
                .second_pcurve()
                .point_at(&Real::clone(&q(1, 2)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(2, 9), q(1, 2))
        );
        assert_points_equal(
            &swapped.curve().evaluate_real(&q(1, 2)).unwrap(),
            &section.curve().evaluate_real(&q(1, 2)).unwrap(),
        );

        let nurbs = Surface::nurbs(
            1,
            1,
            controls.clone(),
            weights.clone(),
            vec![r(2), r(2), r(5), r(5)],
            vec![r(-3), r(-3), r(7), r(7)],
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(native_section) =
            nurbs.intersect_surface(&section_plane).unwrap()
        else {
            panic!("single-span NURBS must retain the equivalent weighted bilinear section");
        };
        assert_eq!(
            native_section
                .first_pcurve()
                .point_at(&Real::clone(&q(1, 2)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(8, 3), r(2))
        );
        assert_points_equal(
            &native_section.curve().evaluate_real(&q(1, 2)).unwrap(),
            &section.curve().evaluate_real(&q(1, 2)).unwrap(),
        );
        let SurfaceSurfaceIntersection::Curve(native_swapped) =
            section_plane.intersect_surface(&nurbs).unwrap()
        else {
            panic!("native-domain weighted bilinear section must survive operand reversal");
        };
        assert_eq!(
            native_swapped
                .second_pcurve()
                .point_at(&Real::clone(&q(1, 2)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(8, 3), r(2))
        );
        for numerator in 0_i64..=8 {
            let parameter = q(numerator, 8);
            let surface_parameter = native_section
                .first_pcurve()
                .point_at(&Real::clone(&parameter).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap();
            assert_points_equal(
                &native_section.curve().evaluate_real(&parameter).unwrap(),
                &nurbs
                    .evaluate_real(&Point2::new(
                        surface_parameter.x.clone(),
                        surface_parameter.y.clone(),
                    ))
                    .unwrap(),
            );
        }

        let u_graph_plane = Surface::plane(
            p(0, 1, 0),
            Vector3::x(),
            Vector3::from_xyz(r(0), r(2), r(-1)),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(u_graph_section) =
            surface.intersect_surface(&u_graph_plane).unwrap()
        else {
            panic!("weighted bilinear section must solve through either parameter axis");
        };
        assert_eq!(
            u_graph_section
                .first_pcurve()
                .point_at(&Real::clone(&q(1, 2)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(1, 2), q(1, 6))
        );
        assert_points_equal(
            &u_graph_section.curve().evaluate_real(&q(1, 2)).unwrap(),
            &Point3::new(q(14, 11), q(7, 11), q(2, 11)),
        );

        let clipping_plane = Surface::plane(
            Point3::new(q(5, 2), r(0), r(0)),
            Vector3::y(),
            Vector3::from_xyz(r(2), r(0), r(-1)),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(clipped) =
            surface.intersect_surface(&clipping_plane).unwrap()
        else {
            panic!("weighted bilinear section must retain its represented rectangle clip");
        };
        assert_eq!(clipped.curve().domain().represented_start().unwrap(), &r(0));
        assert_eq!(clipped.curve().domain().represented_end().unwrap(), &r(1));
        assert_eq!(
            clipped
                .first_pcurve()
                .point_at(&Real::clone(&r(0)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(r(1), q(1, 7))
        );
        assert_eq!(
            clipped
                .first_pcurve()
                .point_at(&Real::clone(&r(1)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(5, 9), r(1))
        );
        assert_points_equal(
            &clipped.curve().evaluate_real(&r(0)).unwrap(),
            &Point3::new(r(2), q(1, 2), q(1, 4)),
        );
        assert_points_equal(
            &clipped.curve().evaluate_real(&r(1)).unwrap(),
            &Point3::new(q(5, 4), r(2), q(5, 8)),
        );
        let SurfaceSurfaceIntersection::Curve(native_clipped) =
            nurbs.intersect_surface(&clipping_plane).unwrap()
        else {
            panic!("single-span NURBS must retain its clipped weighted section");
        };
        assert_eq!(
            native_clipped
                .first_pcurve()
                .point_at(&Real::clone(&r(0)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(r(5), q(-11, 7))
        );
        assert_eq!(
            native_clipped
                .first_pcurve()
                .point_at(&Real::clone(&r(1)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(11, 3), r(7))
        );
        for parameter in [Real::zero(), q(1, 2), Real::one()] {
            let uv = native_clipped
                .first_pcurve()
                .point_at(&Real::clone(&parameter).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap();
            assert_points_equal(
                &native_clipped.curve().evaluate_real(&parameter).unwrap(),
                &nurbs.evaluate_real(&Point2::new(uv.x, uv.y)).unwrap(),
            );
        }

        let boundary_plane = Surface::plane(Point3::origin(), Vector3::y(), Vector3::z()).unwrap();
        let SurfaceSurfaceIntersection::Curve(native_boundary) =
            nurbs.intersect_surface(&boundary_plane).unwrap()
        else {
            panic!("single-span NURBS must retain its native-domain boundary iso-line");
        };
        assert_eq!(
            native_boundary
                .first_pcurve()
                .point_at(&Real::clone(&r(0)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(r(2), r(-3))
        );
        assert_eq!(
            native_boundary
                .first_pcurve()
                .point_at(&Real::clone(&r(1)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(r(2), r(7))
        );

        let disjoint_plane = Surface::plane(
            p(5, 0, 0),
            Vector3::y(),
            Vector3::from_xyz(r(2), r(0), r(-1)),
        )
        .unwrap();
        assert!(matches!(
            surface.intersect_surface(&disjoint_plane).unwrap(),
            SurfaceSurfaceIntersection::None
        ));
        let pole_plane =
            Surface::plane(Point3::new(r(0), r(0), q(1, 4)), Vector3::x(), Vector3::y()).unwrap();
        let SurfaceSurfaceIntersection::Curve(pole_branch) =
            surface.intersect_surface(&pole_plane).unwrap()
        else {
            panic!("retained weighted bilinear pole branch must be exact");
        };
        assert_eq!(
            pole_branch
                .first_pcurve()
                .point_at(&Real::clone(&r(0)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(r(1), q(1, 7))
        );
        assert_eq!(
            pole_branch
                .first_pcurve()
                .point_at(&Real::clone(&r(1)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(1, 5), r(1))
        );
        assert_points_equal(
            &pole_branch.curve().evaluate_real(&r(0)).unwrap(),
            &Point3::new(r(2), q(1, 2), q(1, 4)),
        );
        assert_points_equal(
            &pole_branch.curve().evaluate_real(&r(1)).unwrap(),
            &Point3::new(q(1, 2), r(2), q(1, 4)),
        );

        let translation = Matrix4::affine_translation([r(3), r(-2), r(5)]);
        let translated_surface = surface
            .transformed(&TransformMetric::new(&translation), false)
            .unwrap();
        let translated_plane = section_plane
            .transformed(&TransformMetric::new(&translation), false)
            .unwrap();
        let SurfaceSurfaceIntersection::Curve(translated) = translated_surface
            .intersect_surface(&translated_plane)
            .unwrap()
        else {
            panic!("translated weighted bilinear section must remain exact");
        };
        let expected =
            section.curve().evaluate_real(&q(1, 2)).unwrap() + Vector3::from_xyz(r(3), r(-2), r(5));
        assert_points_equal(
            &translated.curve().evaluate_real(&q(1, 2)).unwrap(),
            &expected,
        );

        let (patch, face) =
            crate::construction::rational_bezier_patch(controls.clone(), weights.clone()).unwrap();
        let patch_surface = patch.surface(patch.face(face).unwrap().surface()).unwrap();
        let SurfaceSurfaceIntersection::Curve(patch_section) =
            patch_surface.intersect_surface(&section_plane).unwrap()
        else {
            panic!("weighted bilinear patch must retain its exact graph section");
        };
        let (split, record) = patch
            .split_face_by_surface_curve(face, &patch_section, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(split.counts().faces, 2);
        let graph_use = split
            .edge_use(record.open().unwrap().face.edge_uses[0])
            .unwrap();
        let graph_pcurve = split.pcurve(graph_use.pcurve()).unwrap();
        let Some(CurveGeometry2::RationalBezier(graph)) = graph_pcurve.curve().geometry() else {
            panic!("weighted bilinear split must retain its rational graph pcurve");
        };
        let mut forged_controls = graph.affine_control_points().unwrap().to_vec();
        forged_controls[1] = CurvePoint2::new(
            forged_controls[1].x().clone() + Real::one(),
            forged_controls[1].y().clone(),
        );
        let forged = Pcurve::new(Curve2::from(
            RationalBezier2::try_new(forged_controls, graph.weights().to_vec()).unwrap(),
        ));
        let mut edit = split.edit();
        edit.replace_pcurve(graph_use.pcurve(), forged).unwrap();
        assert!(
            edit.commit().is_err(),
            "weighted graph forgery must fail complete homogeneous image validation"
        );
        let json = split.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );

        let SurfaceSurfaceIntersection::Curve(partial_section) =
            patch_surface.intersect_surface(&clipping_plane).unwrap()
        else {
            panic!("weighted bilinear patch must retain its exact clipped graph section");
        };
        let (partial_split, _) = patch
            .split_face_by_surface_curve(face, &partial_section, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(partial_split.counts().faces, 2);
        let partial_json = partial_split.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&partial_json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            partial_json
        );

        let (native_patch, native_face) = crate::construction::nurbs_patch(
            1,
            1,
            controls,
            weights,
            vec![r(2), r(2), r(5), r(5)],
            vec![r(-3), r(-3), r(7), r(7)],
        )
        .unwrap();
        let native_patch_surface = native_patch
            .surface(native_patch.face(native_face).unwrap().surface())
            .unwrap();
        let SurfaceSurfaceIntersection::Curve(native_patch_section) = native_patch_surface
            .intersect_surface(&section_plane)
            .unwrap()
        else {
            panic!("native NURBS patch must retain its exact weighted graph section");
        };
        let (native_split, native_record) = native_patch
            .split_face_by_surface_curve(
                native_face,
                &native_patch_section,
                SurfaceIntersectionOperand::First,
            )
            .unwrap();
        assert_eq!(native_split.counts().faces, 2);
        let native_graph_use = native_split
            .edge_use(native_record.open().unwrap().face.edge_uses[0])
            .unwrap();
        let native_graph = native_split
            .pcurve(native_graph_use.pcurve())
            .unwrap()
            .clone();
        let Some(CurveGeometry2::RationalBezier(native_graph_curve)) =
            native_graph.curve().geometry()
        else {
            panic!("native NURBS split must retain its rational graph pcurve");
        };
        let mut forged_controls = native_graph_curve.affine_control_points().unwrap().to_vec();
        forged_controls[1] = CurvePoint2::new(
            forged_controls[1].x().clone() + Real::one(),
            forged_controls[1].y().clone(),
        );
        let forged = Pcurve::new(Curve2::from(
            RationalBezier2::try_new(forged_controls, native_graph_curve.weights().to_vec())
                .unwrap(),
        ));
        let mut edit = native_split.edit();
        edit.replace_pcurve(native_graph_use.pcurve(), forged)
            .unwrap();
        assert!(
            edit.commit().is_err(),
            "native-domain graph forgery must fail complete homogeneous image validation"
        );
        let json = native_split.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Separate pole branches, factored rulings, corner points and contained patches, including trims with a hole.
    #[test]
    fn bilinear_poles_partition_into_exact_bounded_branches() {
        let controls = vec![
            vec![
                Point3::new(r(0), r(0), q(3, 16)),
                Point3::new(r(2), r(0), q(-5, 16)),
            ],
            vec![
                Point3::new(r(0), r(2), q(-5, 16)),
                Point3::new(r(2), r(2), q(3, 16)),
            ],
        ];
        let weights = vec![vec![r(1), r(1)], vec![r(1), r(1)]];
        let surface = Surface::rational_bezier(controls.clone(), weights.clone()).unwrap();
        let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        let SurfaceSurfaceIntersection::Curves(branches) =
            surface.intersect_surface(&plane).unwrap()
        else {
            panic!("checkerboard bilinear section must retain two bounded pole branches");
        };
        assert_eq!(branches.len(), 2);
        for (branch, expected_start, expected_end, spatial_start, spatial_end) in [
            (
                &branches[0],
                Point2::new(q(3, 8), r(0)),
                Point2::new(r(0), q(3, 8)),
                Point3::new(q(3, 4), r(0), r(0)),
                Point3::new(r(0), q(3, 4), r(0)),
            ),
            (
                &branches[1],
                Point2::new(r(1), q(5, 8)),
                Point2::new(q(5, 8), r(1)),
                Point3::new(r(2), q(5, 4), r(0)),
                Point3::new(q(5, 4), r(2), r(0)),
            ),
        ] {
            assert_eq!(
                branch
                    .first_pcurve()
                    .point_at(&Real::clone(&r(0)).into())
                    .map(crate::geometry::represented_test_surface_parameter)
                    .unwrap(),
                expected_start
            );
            assert_eq!(
                branch
                    .first_pcurve()
                    .point_at(&Real::clone(&r(1)).into())
                    .map(crate::geometry::represented_test_surface_parameter)
                    .unwrap(),
                expected_end
            );
            assert_points_equal(
                &branch.curve().evaluate_real(&r(0)).unwrap(),
                &spatial_start,
            );
            assert_points_equal(&branch.curve().evaluate_real(&r(1)).unwrap(), &spatial_end);
            for numerator in 0_i64..=8 {
                let parameter = q(numerator, 8);
                let surface_parameter = branch
                    .first_pcurve()
                    .point_at(&Real::clone(&parameter).into())
                    .map(crate::geometry::represented_test_surface_parameter)
                    .unwrap();
                assert_points_equal(
                    &branch.curve().evaluate_real(&parameter).unwrap(),
                    &surface.evaluate_real(&surface_parameter).unwrap(),
                );
            }
        }

        let SurfaceSurfaceIntersection::Curves(swapped) =
            plane.intersect_surface(&surface).unwrap()
        else {
            panic!("pole branches must survive operand reversal");
        };
        assert_eq!(swapped.len(), 2);
        for (original, reversed_operands) in branches.iter().zip(&swapped) {
            assert_eq!(
                original
                    .first_pcurve()
                    .point_at(&Real::clone(&q(1, 2)).into())
                    .map(crate::geometry::represented_test_surface_parameter)
                    .unwrap(),
                reversed_operands
                    .second_pcurve()
                    .point_at(&Real::clone(&q(1, 2)).into())
                    .map(crate::geometry::represented_test_surface_parameter)
                    .unwrap()
            );
            assert_points_equal(
                &original.curve().evaluate_real(&q(1, 2)).unwrap(),
                &reversed_operands.curve().evaluate_real(&q(1, 2)).unwrap(),
            );
        }

        let endpoint_pole_surface = Surface::rational_bezier(
            vec![vec![p(0, 0, 1), p(2, 0, -1)], vec![p(0, 2, 1), p(2, 2, 1)]],
            weights.clone(),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(endpoint_branch) =
            endpoint_pole_surface.intersect_surface(&plane).unwrap()
        else {
            panic!("a branch leaving the patch before an endpoint pole must be retained");
        };
        assert_eq!(
            endpoint_branch
                .first_pcurve()
                .point_at(&Real::clone(&r(0)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(1, 2), r(0))
        );
        assert_eq!(
            endpoint_branch
                .first_pcurve()
                .point_at(&Real::clone(&r(1)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(r(1), q(1, 2))
        );

        let factorized_controls = vec![
            vec![
                Point3::new(r(0), r(0), q(1, 4)),
                Point3::new(r(2), r(0), q(-1, 4)),
            ],
            vec![
                Point3::new(r(0), r(2), q(-1, 4)),
                Point3::new(r(2), r(2), q(1, 4)),
            ],
        ];
        let factorized =
            Surface::rational_bezier(factorized_controls.clone(), weights.clone()).unwrap();
        let SurfaceSurfaceIntersection::Curves(factorized_lines) =
            factorized.intersect_surface(&plane).unwrap()
        else {
            panic!("factorized bilinear relation must retain both exact iso-lines");
        };
        assert_eq!(factorized_lines.len(), 2);
        assert_eq!(
            factorized_lines[0]
                .first_pcurve()
                .point_at(&Real::clone(&r(0)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(r(0), q(1, 2))
        );
        assert_eq!(
            factorized_lines[0]
                .first_pcurve()
                .point_at(&Real::clone(&r(1)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(r(1), q(1, 2))
        );
        assert_eq!(
            factorized_lines[1]
                .first_pcurve()
                .point_at(&Real::clone(&r(0)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(1, 2), r(0))
        );
        assert_eq!(
            factorized_lines[1]
                .first_pcurve()
                .point_at(&Real::clone(&r(1)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(q(1, 2), r(1))
        );
        let (factorized_patch, factorized_face) =
            crate::construction::rational_bezier_patch(factorized_controls, weights.clone())
                .unwrap();
        let (factorized_partition, factorized_record) = factorized_patch
            .split_face_by_surface_curves(
                factorized_face,
                &factorized_lines,
                SurfaceIntersectionOperand::First,
            )
            .unwrap();
        assert_eq!(factorized_record.faces.len(), 4);
        assert_eq!(factorized_partition.counts().faces, 4);
        let factorized_json = factorized_partition.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&factorized_json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            factorized_json
        );

        let boundary_surface = |heights: [[i32; 2]; 2]| {
            Surface::rational_bezier(
                vec![
                    vec![p(0, 0, heights[0][0]), p(2, 0, heights[0][1])],
                    vec![p(0, 2, heights[1][0]), p(2, 2, heights[1][1])],
                ],
                vec![vec![r(1), r(1)], vec![r(1), r(1)]],
            )
            .unwrap()
        };
        let SurfaceSurfaceIntersection::Point(single_corner) = boundary_surface([[0, 1], [1, 1]])
            .intersect_surface(&plane)
            .unwrap()
        else {
            panic!("one zero Bernstein corner must be one exact point");
        };
        assert_eq!(single_corner.try_coordinates().unwrap(), &p(0, 0, 0));

        let opposite_corners = boundary_surface([[0, 1], [1, 0]]);
        let SurfaceSurfaceIntersection::Points(points) =
            opposite_corners.intersect_surface(&plane).unwrap()
        else {
            panic!("opposite zero Bernstein corners must be two exact points");
        };
        assert_eq!(
            points
                .iter()
                .map(|p| p.try_coordinates().unwrap())
                .collect::<Vec<_>>(),
            vec![&p(0, 0, 0), &p(2, 2, 0)]
        );
        let SurfaceSurfaceIntersection::Points(swapped_points) =
            plane.intersect_surface(&opposite_corners).unwrap()
        else {
            panic!("multiple exact points must survive operand reversal");
        };
        assert_eq!(
            swapped_points
                .iter()
                .map(|p| p.try_coordinates().unwrap())
                .collect::<Vec<_>>(),
            points
                .iter()
                .map(|p| p.try_coordinates().unwrap())
                .collect::<Vec<_>>()
        );

        let SurfaceSurfaceIntersection::Curve(boundary_edge) = boundary_surface([[0, 0], [1, 1]])
            .intersect_surface(&plane)
            .unwrap()
        else {
            panic!("two adjacent zero Bernstein corners must retain their boundary iso-line");
        };
        assert_eq!(
            boundary_edge
                .first_pcurve()
                .point_at(&Real::clone(&r(0)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(r(0), r(0))
        );
        assert_eq!(
            boundary_edge
                .first_pcurve()
                .point_at(&Real::clone(&r(1)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(r(1), r(0))
        );

        let SurfaceSurfaceIntersection::Curves(boundary_pair) = boundary_surface([[1, 0], [0, 0]])
            .intersect_surface(&plane)
            .unwrap()
        else {
            panic!("three zero Bernstein corners must retain both opposite boundary iso-lines");
        };
        assert_eq!(boundary_pair.len(), 2);
        assert_eq!(
            boundary_pair[0]
                .first_pcurve()
                .point_at(&Real::clone(&r(0)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(r(0), r(1))
        );
        assert_eq!(
            boundary_pair[0]
                .first_pcurve()
                .point_at(&Real::clone(&r(1)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(r(1), r(1))
        );
        assert_eq!(
            boundary_pair[1]
                .first_pcurve()
                .point_at(&Real::clone(&r(0)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(r(1), r(0))
        );
        assert_eq!(
            boundary_pair[1]
                .first_pcurve()
                .point_at(&Real::clone(&r(1)).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(r(1), r(1))
        );

        let planar_controls = vec![vec![p(0, 0, 0), p(2, 0, 0)], vec![p(0, 2, 0), p(2, 2, 0)]];
        let planar_weights = vec![vec![r(1), r(2)], vec![r(3), r(4)]];
        let planar = Surface::rational_bezier(planar_controls.clone(), planar_weights).unwrap();
        assert!(matches!(
            plane.intersect_surface(&planar).unwrap(),
            SurfaceSurfaceIntersection::ContainedSurface(SurfaceIntersectionOperand::Second)
        ));
        assert!(matches!(
            planar.intersect_surface(&plane).unwrap(),
            SurfaceSurfaceIntersection::ContainedSurface(SurfaceIntersectionOperand::First)
        ));
        let containment_translation = Matrix4::affine_translation([r(3), r(-2), r(5)]);
        assert!(matches!(
            plane
                .transformed(&TransformMetric::new(&containment_translation), false)
                .unwrap()
                .intersect_surface(
                    &planar
                        .transformed(&TransformMetric::new(&containment_translation), false)
                        .unwrap()
                )
                .unwrap(),
            SurfaceSurfaceIntersection::ContainedSurface(SurfaceIntersectionOperand::Second)
        ));

        let (planar_patch, planar_face) = crate::construction::rational_bezier_patch(
            planar_controls,
            vec![vec![r(1), r(1)], vec![r(1), r(1)]],
        )
        .unwrap();
        let patch_surface = planar_patch
            .surface(planar_patch.face(planar_face).unwrap().surface())
            .unwrap();
        let (cube, cube_solid) = crate::construction::cuboid(p(-1, -1, 0), p(3, 3, 1)).unwrap();
        let cube_faces = cube
            .shell(cube.solid(cube_solid).unwrap().outer())
            .unwrap()
            .faces();
        let containing_face = cube_faces
            .iter()
            .copied()
            .find(|cube_face| {
                let cube_surface = cube
                    .surface(cube.face(*cube_face).unwrap().surface())
                    .unwrap();
                matches!(
                    patch_surface.intersect_surface(cube_surface),
                    Ok(SurfaceSurfaceIntersection::ContainedSurface(
                        SurfaceIntersectionOperand::First
                    ))
                )
            })
            .expect("one cuboid cap plane must contain the complete tensor carrier");
        let face_pair = crate::boolean_kernel::intersect_faces(
            &planar_patch,
            planar_face,
            &cube,
            containing_face,
        )
        .unwrap()
        .expect("contained tensor/plane carriers must retain an exact face relation");
        assert!(matches!(
            face_pair.relation(),
            crate::FacePairRelation::Exact(SurfaceSurfaceIntersection::ContainedSurface(
                SurfaceIntersectionOperand::First
            ))
        ));
        let crate::FacePairTrim::SurfaceRegion {
            parameterized_on: SurfaceIntersectionOperand::Second,
            region,
            covers_contained_face,
        } = face_pair.trim()
        else {
            panic!("contained tensor/plane faces must retain an exact two-dimensional trim");
        };
        assert!(!region.is_empty());
        assert!(*covers_contained_face);
        assert!(matches!(
            crate::error::classified(region.loop_role_counts()).unwrap(),
            hypercurve::Classification::Decided((1, 0))
        ));
        let complete_plane_traces = crate::boolean_kernel::contained_face_boundary_traces_on_plane(
            &planar_patch,
            planar_face,
            &cube,
            containing_face,
        )
        .unwrap()
        .expect("represented contained-face boundary must transfer to plane traces");
        assert_eq!(complete_plane_traces.len(), 4);
        let (partitioned_cube, complete_partition) = cube
            .split_face_by_curves(containing_face, &complete_plane_traces)
            .unwrap();
        assert_eq!(complete_partition.faces.len(), 9);
        assert_eq!(partitioned_cube.counts().faces, cube.counts().faces + 8);

        let partial_points = [
            CurvePoint2::new(r(1), r(-1)),
            CurvePoint2::new(r(3), r(-1)),
            CurvePoint2::new(r(3), r(3)),
            CurvePoint2::new(r(1), r(3)),
        ];
        let partial_outline = hypercurve::CurvePath2::try_new(
            (0..4)
                .map(|index| {
                    Curve2::from(
                        LineSeg2::try_new(
                            partial_points[index].clone(),
                            partial_points[(index + 1) % 4].clone(),
                        )
                        .unwrap(),
                    )
                })
                .collect(),
        )
        .unwrap();
        let (partial_plane, partial_face) = crate::construction::planar_face(
            &partial_outline,
            &[],
            p(0, 0, 0),
            Vector3::from_xyz(r(1), r(0), r(0)),
            Vector3::from_xyz(r(0), r(1), r(0)),
        )
        .unwrap();
        let partial_plane_traces = crate::boolean_kernel::contained_face_boundary_traces_on_plane(
            &planar_patch,
            planar_face,
            &partial_plane,
            partial_face,
        )
        .unwrap()
        .expect("represented partial contained-face boundary must transfer to plane traces");
        assert_eq!(partial_plane_traces.len(), 3);
        let (partitioned_partial_plane, partial_partition) = partial_plane
            .split_face_by_curves(partial_face, &partial_plane_traces)
            .unwrap();
        assert_eq!(partial_partition.faces.len(), 6);
        assert_eq!(
            partitioned_partial_plane.counts().faces,
            partial_plane.counts().faces + 5
        );
        for (pair, expected_parameter_operand) in [
            (
                crate::boolean_kernel::intersect_faces(
                    &planar_patch,
                    planar_face,
                    &partial_plane,
                    partial_face,
                )
                .unwrap()
                .unwrap(),
                SurfaceIntersectionOperand::Second,
            ),
            (
                crate::boolean_kernel::intersect_faces(
                    &partial_plane,
                    partial_face,
                    &planar_patch,
                    planar_face,
                )
                .unwrap()
                .unwrap(),
                SurfaceIntersectionOperand::First,
            ),
        ] {
            let crate::FacePairTrim::SurfaceRegion {
                parameterized_on,
                region,
                covers_contained_face,
            } = pair.trim()
            else {
                panic!("partial tensor/plane overlap must retain its exact region");
            };
            assert_eq!(*parameterized_on, expected_parameter_operand);
            assert!(!covers_contained_face);
            assert!(matches!(
                region
                    .filled_area()
                    .unwrap()
                    ,
                Some(area)
                    if compare_reals(&area, &r(2), crate::STRICT_PREDICATES).value()
                        == Some(Ordering::Equal)
            ));
        }

        let rectangle_path = |min_x: i32, min_y: i32, max_x: i32, max_y: i32| {
            let points = [
                CurvePoint2::new(r(min_x), r(min_y)),
                CurvePoint2::new(r(max_x), r(min_y)),
                CurvePoint2::new(r(max_x), r(max_y)),
                CurvePoint2::new(r(min_x), r(max_y)),
            ];
            hypercurve::CurvePath2::try_new(
                (0..4)
                    .map(|index| {
                        Curve2::from(
                            LineSeg2::try_new(
                                points[index].clone(),
                                points[(index + 1) % 4].clone(),
                            )
                            .unwrap(),
                        )
                    })
                    .collect(),
            )
            .unwrap()
        };
        let excluded_outer = rectangle_path(-2, -2, 4, 4);
        let excluded_hole = rectangle_path(-1, -1, 3, 3);
        let (excluded_plane, excluded_face) = crate::construction::planar_face(
            &excluded_outer,
            &[excluded_hole],
            p(0, 0, 0),
            Vector3::from_xyz(r(1), r(0), r(0)),
            Vector3::from_xyz(r(0), r(1), r(0)),
        )
        .unwrap();
        let excluded = crate::boolean_kernel::intersect_faces(
            &planar_patch,
            planar_face,
            &excluded_plane,
            excluded_face,
        )
        .unwrap()
        .expect("overlapping face bounds must reach exact contained-surface trimming");
        assert!(matches!(excluded.trim(), crate::FacePairTrim::NoContact));

        let translation = Matrix4::affine_translation([r(3), r(-2), r(5)]);
        let translated_surface = surface
            .transformed(&TransformMetric::new(&translation), false)
            .unwrap();
        let translated_plane = plane
            .transformed(&TransformMetric::new(&translation), false)
            .unwrap();
        let SurfaceSurfaceIntersection::Curves(translated) = translated_surface
            .intersect_surface(&translated_plane)
            .unwrap()
        else {
            panic!("translated pole branches must retain their exact construction");
        };
        assert_eq!(translated.len(), 2);
        for (original, translated) in branches.iter().zip(&translated) {
            let expected = original.curve().evaluate_real(&q(1, 2)).unwrap()
                + Vector3::from_xyz(r(3), r(-2), r(5));
            assert_points_equal(
                &translated.curve().evaluate_real(&q(1, 2)).unwrap(),
                &expected,
            );
        }

        let (patch, face) = crate::construction::rational_bezier_patch(controls, weights).unwrap();
        let patch_surface = patch.surface(patch.face(face).unwrap().surface()).unwrap();
        let SurfaceSurfaceIntersection::Curves(patch_branches) =
            patch_surface.intersect_surface(&plane).unwrap()
        else {
            panic!("pole-branch patch must retain two topology-ready curves");
        };
        let (partitioned, partition) = patch
            .split_face_by_surface_curves(face, &patch_branches, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(partition.faces.len(), 3);
        assert_eq!(partition.traces.len(), 2);
        assert_eq!(partitioned.counts().faces, 3);
        let mut caller_reversed = patch_branches.clone();
        caller_reversed.reverse();
        let (reverse_partitioned, _) = patch
            .split_face_by_surface_curves(face, &caller_reversed, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(
            reverse_partitioned.to_json().unwrap(),
            partitioned.to_json().unwrap()
        );
        let json = partitioned.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Check the affine map into the native knot span before partitioning and reloading the patch.
    #[test]
    fn single_span_nurbs_tensor_graph_sections_retain_native_domain_through_topology() {
        let controls = vec![
            vec![p(0, 0, 0), p(2, 0, 0)],
            vec![p(0, 2, 1), p(2, 2, 1)],
            vec![p(0, 2, 2), p(2, 2, 2)],
        ];
        let weights = vec![vec![r(1), r(1)], vec![r(2), r(2)], vec![r(3), r(3)]];
        let (patch, face) = crate::construction::nurbs_patch(
            1,
            2,
            controls,
            weights,
            vec![r(7), r(7), r(11), r(11)],
            vec![r(2), r(2), r(2), r(5), r(5), r(5)],
        )
        .unwrap();
        let surface = patch.surface(patch.face(face).unwrap().surface()).unwrap();
        let plane = Surface::plane(
            p(2, 0, 0),
            Vector3::y(),
            Vector3::from_xyz(r(1), r(0), r(-1)),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(section) = surface.intersect_surface(&plane).unwrap()
        else {
            panic!("single-span NURBS tensor must retain one graph section");
        };
        assert_eq!(section.curve().domain().represented_start().unwrap(), &r(2));
        assert_eq!(section.curve().domain().represented_end().unwrap(), &r(5));
        let materialized = section.first_pcurve().materialize().unwrap();
        assert_eq!(
            materialized.correspondence().affine_coefficients(),
            Some((&r(3), &r(2)))
        );
        assert_eq!(
            materialized
                .curve()
                .point_at(&q(1, 2).clone().into())
                .unwrap()
                .coordinates()
                .expect("native pcurve coordinates")
                .clone(),
            CurvePoint2::new(q(17, 2), q(7, 2))
        );
        let (split, _) = patch
            .split_face_by_surface_curve(face, &section, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(split.counts().faces, 2);
        let json = split.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );
    }

    /// Check identity correspondence across the interior knot and reject a forged spline graph after splitting.
    #[test]
    fn multi_span_nurbs_tensor_graph_sections_materialize_split_and_replay_exactly() {
        let controls = vec![
            vec![p(0, 0, 0), p(2, 0, 0)],
            vec![p(0, 2, 1), p(2, 2, 1)],
            vec![p(0, 3, 1), p(2, 3, 1)],
            vec![p(0, 1, 2), p(2, 1, 2)],
        ];
        let weights = vec![
            vec![r(1), r(1)],
            vec![r(2), r(2)],
            vec![r(3), r(3)],
            vec![r(1), r(1)],
        ];
        let (patch, face) = crate::construction::nurbs_patch(
            1,
            2,
            controls,
            weights,
            vec![r(7), r(7), r(11), r(11)],
            vec![r(2), r(2), r(2), r(3), r(5), r(5), r(5)],
        )
        .unwrap();
        let surface = patch.surface(patch.face(face).unwrap().surface()).unwrap();
        let plane = Surface::plane(
            p(2, 0, 0),
            Vector3::y(),
            Vector3::from_xyz(r(1), r(0), r(-1)),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(section) = surface.intersect_surface(&plane).unwrap()
        else {
            panic!("multi-span NURBS tensor must retain one graph section");
        };
        assert_eq!(section.curve().domain().represented_start().unwrap(), &r(2));
        assert_eq!(section.curve().domain().represented_end().unwrap(), &r(5));
        let materialized = section.first_pcurve().materialize().unwrap();
        assert_eq!(materialized.curve().family(), CurveFamily2::Nurbs);
        assert_eq!(
            materialized.correspondence().affine_coefficients(),
            Some((&r(1), &r(0)))
        );
        for parameter in [r(2), r(3), r(4), r(5)] {
            let surface_parameter = materialized
                .curve()
                .point_at(&parameter.clone().into())
                .unwrap()
                .coordinates()
                .expect("native pcurve coordinates")
                .clone();
            assert_points_equal(
                &section.curve().evaluate_real(&parameter).unwrap(),
                &surface
                    .evaluate_real(&Point2::new(
                        surface_parameter.x().clone(),
                        surface_parameter.y().clone(),
                    ))
                    .unwrap(),
            );
        }
        let (split, record) = patch
            .split_face_by_surface_curve(face, &section, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(split.counts().faces, 2);
        let graph_use = split
            .edge_use(record.open().unwrap().face.edge_uses[0])
            .unwrap();
        let graph_pcurve = split.pcurve(graph_use.pcurve()).unwrap();
        let Some(CurveGeometry2::Nurbs(graph)) = graph_pcurve.curve().geometry() else {
            panic!("multi-span tensor split must retain one NURBS graph pcurve");
        };
        let mut forged_controls = graph.affine_control_points().unwrap().to_vec();
        forged_controls[1] = CurvePoint2::new(
            forged_controls[1].x().clone() + Real::one(),
            forged_controls[1].y().clone(),
        );
        let forged = Pcurve::new(
            Curve2::try_nurbs(
                graph.degree(),
                forged_controls,
                graph.weights().to_vec(),
                graph.knots().to_vec(),
            )
            .unwrap(),
        );
        let mut edit = split.edit();
        edit.replace_pcurve(graph_use.pcurve(), forged).unwrap();
        assert!(
            edit.commit().is_err(),
            "endpoint-preserving NURBS graph forgery must fail full control-net validation"
        );
        let json = split.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            json
        );

        let (v_patch, v_face) = crate::construction::nurbs_patch(
            2,
            1,
            vec![
                vec![p(0, 0, 0), p(1, 2, 0), p(1, 3, 0), p(2, 1, 0)],
                vec![p(0, 0, 2), p(1, 2, 2), p(1, 3, 2), p(2, 1, 2)],
            ],
            vec![vec![r(1), r(2), r(3), r(1)], vec![r(1), r(2), r(3), r(1)]],
            vec![r(2), r(2), r(2), r(3), r(5), r(5), r(5)],
            vec![r(7), r(7), r(11), r(11)],
        )
        .unwrap();
        let v_surface = v_patch
            .surface(v_patch.face(v_face).unwrap().surface())
            .unwrap();
        let SurfaceSurfaceIntersection::Curve(v_section) =
            v_surface.intersect_surface(&plane).unwrap()
        else {
            panic!("multi-span v-linear NURBS tensor must retain one graph section");
        };
        let v_materialized = v_section.first_pcurve().materialize().unwrap();
        assert_eq!(v_materialized.curve().family(), CurveFamily2::Nurbs);
        assert_eq!(
            v_materialized.correspondence().affine_coefficients(),
            Some((&r(1), &r(0)))
        );
        let (v_split, _) = v_patch
            .split_face_by_surface_curve(v_face, &v_section, SurfaceIntersectionOperand::First)
            .unwrap();
        assert_eq!(v_split.counts().faces, 2);
        let v_json = v_split.to_json().unwrap();
        assert_eq!(
            crate::ImportedModel::from_json(&v_json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap()
                .to_json()
                .unwrap(),
            v_json
        );
    }

    /// Check rational projections, knot-span clipping, generator contacts and unsupported strip overlap.
    #[test]
    fn extrusion_surfaces_intersect_planes_in_exact_native_curves_and_lines() {
        let profile = Curve3::rational_bezier(
            vec![p(0, 0, 0), p(1, 2, 0), p(2, 0, 0)],
            vec![r(1), r(2), r(1)],
        )
        .unwrap();
        let extrusion = Surface::extrusion(profile.clone(), Vector3::z()).unwrap();
        let oblique = Surface::plane(
            Point3::origin(),
            Vector3::from_xyz(r(1), r(0), r(1)),
            Vector3::y(),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(section) =
            extrusion.intersect_surface(&oblique).unwrap()
        else {
            panic!("transverse plane must retain the projected native profile");
        };
        assert_eq!(section.curve().kind(), Curve3Kind::RationalBezier);
        let parameter = q(1, 2);
        let profile_point = profile.evaluate_real(&parameter).unwrap();
        let expected = Point3::new(profile_point.x.clone(), profile_point.y, profile_point.x);
        assert_points_equal(
            &section.curve().evaluate_real(&parameter).unwrap(),
            &expected,
        );
        assert_eq!(
            section
                .first_pcurve()
                .point_at(&Real::clone(&parameter).into())
                .map(crate::geometry::represented_test_surface_parameter)
                .unwrap(),
            Point2::new(parameter.clone(), expected.z.clone())
        );
        let extrusion_clip = section
            .first_pcurve()
            .clipping_carriers()
            .unwrap()
            .expect("rational extrusion section has an exact planar carrier")
            .pop()
            .expect("one rational extrusion span");
        let extrusion_parameter = extrusion_clip
            .curve
            .point_at(&parameter.clone().into())
            .unwrap()
            .coordinates()
            .expect("native pcurve coordinates")
            .clone();
        assert_eq!(
            compare_reals(
                extrusion_parameter.x(),
                &parameter,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                extrusion_parameter.y(),
                &expected.z,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let plane_clip = section
            .second_pcurve()
            .clipping_carriers()
            .unwrap()
            .expect("projected rational section has an exact planar carrier")
            .pop()
            .expect("one projected rational span");
        let plane_parameter = plane_clip
            .curve
            .point_at(&parameter.clone().into())
            .unwrap()
            .coordinates()
            .expect("native pcurve coordinates")
            .clone();
        let retained_plane_parameter = section
            .second_pcurve()
            .point_at(&Real::clone(&parameter).into())
            .map(crate::geometry::represented_test_surface_parameter)
            .unwrap();
        assert_eq!(
            compare_reals(
                plane_parameter.x(),
                &retained_plane_parameter.x,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                plane_parameter.y(),
                &retained_plane_parameter.y,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );

        let nurbs_profile = Curve3::nurbs(
            1,
            vec![p(0, 0, 0), p(1, 2, 0), p(2, 0, 0)],
            vec![r(1), r(2), r(1)],
            vec![r(2), r(2), r(3), r(4), r(4)],
        )
        .unwrap();
        let nurbs_extrusion = Surface::extrusion(nurbs_profile.clone(), Vector3::z()).unwrap();
        let SurfaceSurfaceIntersection::Curve(nurbs_section) =
            nurbs_extrusion.intersect_surface(&oblique).unwrap()
        else {
            panic!("transverse NURBS extrusion must retain one exact section");
        };
        let carriers = nurbs_section
            .first_pcurve()
            .clipping_carriers()
            .unwrap()
            .expect("NURBS extrusion section decomposes into rational trim carriers");
        assert_eq!(carriers.len(), 2);
        for carrier in &carriers {
            for local in [Real::zero(), Real::one()] {
                let spatial_parameter = carrier
                    .spatial_parameter_at(&local.clone().into())
                    .unwrap()
                    .try_real()
                    .unwrap()
                    .clone();
                let materialized = carrier
                    .curve
                    .point_at(&local.clone().into())
                    .unwrap()
                    .coordinates()
                    .expect("native pcurve coordinates")
                    .clone();
                let retained = nurbs_section
                    .first_pcurve()
                    .point_at(&Real::clone(&spatial_parameter).into())
                    .map(crate::geometry::represented_test_surface_parameter)
                    .unwrap();
                assert_eq!(
                    compare_reals(materialized.x(), &retained.x, crate::STRICT_PREDICATES).value(),
                    Some(Ordering::Equal)
                );
                assert_eq!(
                    compare_reals(materialized.y(), &retained.y, crate::STRICT_PREDICATES).value(),
                    Some(Ordering::Equal)
                );
            }
        }
        let trim_points = [
            CurvePoint2::new(q(5, 2), r(-100)),
            CurvePoint2::new(q(7, 2), r(-100)),
            CurvePoint2::new(q(7, 2), r(100)),
            CurvePoint2::new(q(5, 2), r(100)),
        ];
        let trim_contour = hypercurve::Contour2::try_new(
            (0..trim_points.len())
                .map(|index| {
                    LineSeg2::try_new(
                        trim_points[index].clone(),
                        trim_points[(index + 1) % trim_points.len()].clone(),
                    )
                    .map(Segment2::Line)
                })
                .collect::<Result<Vec<_>, _>>()
                .unwrap(),
        )
        .unwrap();
        let trim_region =
            CurveRegion2::try_from_native_material_contours(vec![trim_contour]).unwrap();
        let mut retained_ranges = Vec::new();
        for carrier in &carriers {
            for fragment in carrier
                .curve
                .trim_inside_region_with_parameters(&trim_region)
                .unwrap()
            {
                let (local_start, local_end) = fragment
                    .represented_parameter_range()
                    .expect("linear region contacts have represented parameters");
                retained_ranges.push((
                    carrier
                        .spatial_parameter_at(&local_start.into())
                        .unwrap()
                        .try_real()
                        .unwrap()
                        .clone(),
                    carrier
                        .spatial_parameter_at(&local_end.into())
                        .unwrap()
                        .try_real()
                        .unwrap()
                        .clone(),
                ));
            }
        }
        assert_eq!(retained_ranges.len(), 2);
        for ((actual_start, actual_end), (expected_start, expected_end)) in retained_ranges
            .into_iter()
            .zip([(q(5, 2), r(3)), (r(3), q(7, 2))])
        {
            assert_eq!(
                compare_reals(&actual_start, &expected_start, crate::STRICT_PREDICATES).value(),
                Some(Ordering::Equal)
            );
            assert_eq!(
                compare_reals(&actual_end, &expected_end, crate::STRICT_PREDICATES).value(),
                Some(Ordering::Equal)
            );
        }

        let ruled = Surface::extrusion(Curve3::line(p(0, 0, 0), p(2, 0, 0)).unwrap(), Vector3::z())
            .unwrap();
        let x_one = Surface::plane(p(1, 0, 0), Vector3::y(), Vector3::z()).unwrap();
        let SurfaceSurfaceIntersection::Line(line) = x_one.intersect_surface(&ruled).unwrap()
        else {
            panic!("parallel plane/profile point must lift to one extrusion line");
        };
        assert_points_equal(&line.point, &p(1, 0, 0));
        assert_points_equal(&Point3::from(line.direction), &Point3::from(Vector3::z()));
        assert!(matches!(
            ruled
                .intersect_surface(&Surface::plane(p(0, 1, 0), Vector3::x(), Vector3::z()).unwrap())
                .unwrap(),
            SurfaceSurfaceIntersection::None
        ));
        assert_eq!(
            ruled
                .intersect_surface(
                    &Surface::plane(Point3::origin(), Vector3::x(), Vector3::z()).unwrap()
                )
                .unwrap_err(),
            GeometryError::UnsupportedIntersection
        );
    }

    /// Check rejection of coincident line endpoints and parallel plane directions.
    #[test]
    fn degenerate_geometry_is_rejected_by_certified_predicates() {
        assert_eq!(
            Curve3::line(p(1, 2, 3), p(1, 2, 3)).unwrap_err(),
            GeometryError::DegenerateLine
        );
        assert_eq!(
            Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::x()).unwrap_err(),
            GeometryError::DegeneratePlaneBasis
        );
    }

    #[test]
    /// Verify the midpoint crossing, a disjoint parallel segment and a segment in the plane.
    fn line_plane_intersection_distinguishes_point_none_and_contained() {
        let plane = Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap();
        let crossing = Curve3::line(p(2, 3, -5), p(2, 3, 5)).unwrap();
        match plane.intersect_curve(&crossing).unwrap() {
            CurveSurfaceIntersection::Points(points) => {
                assert_eq!(points.len(), 1);
                let intersection = &points[0];
                assert_eq!(
                    compare_reals(
                        intersection.parameter.try_real().unwrap(),
                        &q(1, 2),
                        crate::STRICT_PREDICATES
                    )
                    .value(),
                    Some(Ordering::Equal)
                );
                assert_points_equal(intersection.point.try_coordinates().unwrap(), &p(2, 3, 0));
                assert_eq!(intersection.kind, CurveSurfaceContactKind::Simple);
            }
            other => panic!("expected point intersection, got {other:?}"),
        }
        assert!(matches!(
            plane
                .intersect_curve(&Curve3::line(p(0, 0, 2), p(1, 0, 2)).unwrap())
                .unwrap(),
            CurveSurfaceIntersection::None
        ));
        assert!(matches!(
            plane
                .intersect_curve(&Curve3::line(p(0, 0, 0), p(1, 0, 0)).unwrap())
                .unwrap(),
            CurveSurfaceIntersection::Contained
        ));
    }

    #[test]
    /// Check diametral roots, both tangent seam visits, whole-circle containment, separation and a half-ellipse trim.
    fn ellipse_plane_intersection_retains_exact_parameters_tangency_and_seams() {
        let circle = Curve3::circle_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            r(2),
            Real::zero(),
            Real::tau(),
        )
        .unwrap();
        let y_axis_plane = Surface::plane(Point3::origin(), Vector3::y(), Vector3::z()).unwrap();
        let CurveSurfaceIntersection::Points(points) =
            y_axis_plane.intersect_curve(&circle).unwrap()
        else {
            panic!("diametral plane must retain two circle parameters");
        };
        assert_eq!(points.len(), 2);
        assert_eq!(
            compare_reals(
                points[0].parameter.try_real().unwrap(),
                &(Real::pi() / r(2)).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                points[1].parameter.try_real().unwrap(),
                &(r(3) * Real::pi() / r(2)).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert!(
            points
                .iter()
                .all(|point| point.kind == CurveSurfaceContactKind::Simple)
        );

        let tangent = Surface::plane(p(2, 0, 0), Vector3::y(), Vector3::z()).unwrap();
        let CurveSurfaceIntersection::Points(points) = tangent.intersect_curve(&circle).unwrap()
        else {
            panic!("tangent plane must retain represented seam parameters");
        };
        assert_eq!(points.len(), 2);
        assert_eq!(
            compare_reals(
                points[0].parameter.try_real().unwrap(),
                &Real::zero(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                points[1].parameter.try_real().unwrap(),
                &Real::tau(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert!(
            points
                .iter()
                .all(|point| point.kind == CurveSurfaceContactKind::Repeated)
        );

        let carrier_plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        assert!(matches!(
            carrier_plane.intersect_curve(&circle).unwrap(),
            CurveSurfaceIntersection::Contained
        ));
        let parallel = Surface::plane(p(0, 0, 1), Vector3::x(), Vector3::y()).unwrap();
        assert!(matches!(
            parallel.intersect_curve(&circle).unwrap(),
            CurveSurfaceIntersection::None
        ));

        let ellipse = Curve3::ellipse_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            r(3),
            r(2),
            Real::zero(),
            Real::pi(),
        )
        .unwrap();
        let CurveSurfaceIntersection::Points(points) =
            y_axis_plane.intersect_curve(&ellipse).unwrap()
        else {
            panic!("finite half ellipse must retain its one represented crossing");
        };
        assert_eq!(points.len(), 1);
        assert_eq!(
            compare_reals(
                points[0].parameter.try_real().unwrap(),
                &(Real::pi() / r(2)).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    #[test]
    /// Distinguish two transverse visits, one repeated endpoint, containment and a circle inside the sphere.
    fn circle_sphere_intersection_retains_exact_arc_parameters_and_contact_kind() {
        let sphere = Surface::sphere(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(5),
        )
        .unwrap();
        let secant = Curve3::circle_arc(
            p(3, 0, 0),
            Vector3::x(),
            Vector3::y(),
            r(4),
            Real::zero(),
            Real::tau(),
        )
        .unwrap();
        let CurveSurfaceIntersection::Points(points) = sphere.intersect_curve(&secant).unwrap()
        else {
            panic!("offset circle must cross the sphere twice");
        };
        assert_eq!(points.len(), 2);
        assert_points_equal(points[0].point.try_coordinates().unwrap(), &p(3, 4, 0));
        assert_points_equal(points[1].point.try_coordinates().unwrap(), &p(3, -4, 0));
        assert!(
            points
                .iter()
                .all(|point| point.kind == CurveSurfaceContactKind::Simple)
        );

        let tangent = Curve3::circle_arc(
            p(4, 0, 0),
            Vector3::x(),
            Vector3::y(),
            r(1),
            Real::zero(),
            Real::pi(),
        )
        .unwrap();
        let CurveSurfaceIntersection::Points(points) = sphere.intersect_curve(&tangent).unwrap()
        else {
            panic!("internally tangent circle must retain one point");
        };
        assert_eq!(points.len(), 1);
        assert_points_equal(points[0].point.try_coordinates().unwrap(), &p(5, 0, 0));
        assert_eq!(points[0].kind, CurveSurfaceContactKind::Repeated);

        let contained = Curve3::circle_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            r(5),
            Real::zero(),
            Real::tau(),
        )
        .unwrap();
        assert!(matches!(
            sphere.intersect_curve(&contained).unwrap(),
            CurveSurfaceIntersection::Contained
        ));
        let inside = Curve3::circle_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            r(1),
            Real::zero(),
            Real::tau(),
        )
        .unwrap();
        assert!(matches!(
            sphere.intersect_curve(&inside).unwrap(),
            CurveSurfaceIntersection::None
        ));
    }

    #[test]
    /// Check crossings and tangency at different heights, a latitude and a rejected tilted plane.
    fn transverse_circle_cylinder_intersection_reuses_exact_circle_relation() {
        let cylinder = Surface::cylinder(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(5),
        )
        .unwrap();
        let secant = Curve3::circle_arc(
            p(3, 0, 2),
            Vector3::x(),
            Vector3::y(),
            r(4),
            Real::zero(),
            Real::tau(),
        )
        .unwrap();
        let CurveSurfaceIntersection::Points(points) = cylinder.intersect_curve(&secant).unwrap()
        else {
            panic!("transverse offset circle must cross the cylinder twice");
        };
        assert_eq!(points.len(), 2);
        assert_points_equal(points[0].point.try_coordinates().unwrap(), &p(3, 4, 2));
        assert_points_equal(points[1].point.try_coordinates().unwrap(), &p(3, -4, 2));

        let tangent = Curve3::circle_arc(
            p(4, 0, -3),
            Vector3::x(),
            Vector3::y(),
            r(1),
            Real::zero(),
            Real::pi(),
        )
        .unwrap();
        let CurveSurfaceIntersection::Points(points) = cylinder.intersect_curve(&tangent).unwrap()
        else {
            panic!("transverse tangent circle must retain one point");
        };
        assert_eq!(points.len(), 1);
        assert_eq!(points[0].kind, CurveSurfaceContactKind::Repeated);
        assert_points_equal(points[0].point.try_coordinates().unwrap(), &p(5, 0, -3));

        let contained = Curve3::circle_arc(
            p(0, 0, 7),
            Vector3::x(),
            Vector3::y(),
            r(5),
            Real::zero(),
            Real::tau(),
        )
        .unwrap();
        assert!(matches!(
            cylinder.intersect_curve(&contained).unwrap(),
            CurveSurfaceIntersection::Contained
        ));

        let oblique = Curve3::circle_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::z(),
            r(5),
            Real::zero(),
            Real::tau(),
        )
        .unwrap();
        assert_eq!(
            cylinder.intersect_curve(&oblique).unwrap_err(),
            GeometryError::UnsupportedIntersection
        );
    }

    #[test]
    /// Verify two upper contacts, a whole latitude and exclusion of the reflected lower circle.
    fn transverse_circle_cone_intersection_respects_the_upper_nappe() {
        let cone = Surface::cone(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            (Real::pi() / r(4)).unwrap(),
        )
        .unwrap();
        let secant = Curve3::circle_arc(
            p(3, 0, 5),
            Vector3::x(),
            Vector3::y(),
            r(4),
            Real::zero(),
            Real::tau(),
        )
        .unwrap();
        let CurveSurfaceIntersection::Points(points) = cone.intersect_curve(&secant).unwrap()
        else {
            panic!("upper transverse circle must meet the cone twice");
        };
        assert_eq!(points.len(), 2);
        assert_points_equal(points[0].point.try_coordinates().unwrap(), &p(3, 4, 5));
        assert_points_equal(points[1].point.try_coordinates().unwrap(), &p(3, -4, 5));

        let contained = Curve3::circle_arc(
            p(0, 0, 5),
            Vector3::x(),
            Vector3::y(),
            r(5),
            Real::zero(),
            Real::tau(),
        )
        .unwrap();
        assert!(matches!(
            cone.intersect_curve(&contained).unwrap(),
            CurveSurfaceIntersection::Contained
        ));
        let below = Curve3::circle_arc(
            p(0, 0, -5),
            Vector3::x(),
            Vector3::y(),
            r(5),
            Real::zero(),
            Real::tau(),
        )
        .unwrap();
        assert!(matches!(
            cone.intersect_curve(&below).unwrap(),
            CurveSurfaceIntersection::None
        ));
    }

    #[test]
    /// Require both equatorial tangencies, a contained outer circle and separation above the tube.
    fn transverse_circle_torus_intersection_checks_both_radial_sections() {
        let torus = Surface::torus(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        let twice_tangent = Curve3::circle_arc(
            p(3, 0, 0),
            Vector3::x(),
            Vector3::y(),
            r(1),
            Real::zero(),
            Real::pi(),
        )
        .unwrap();
        let CurveSurfaceIntersection::Points(points) =
            torus.intersect_curve(&twice_tangent).unwrap()
        else {
            panic!("center-plane circle must touch both torus radial sections");
        };
        assert_eq!(points.len(), 2);
        assert_points_equal(points[0].point.try_coordinates().unwrap(), &p(4, 0, 0));
        assert_points_equal(points[1].point.try_coordinates().unwrap(), &p(2, 0, 0));
        assert!(
            points
                .iter()
                .all(|point| point.kind == CurveSurfaceContactKind::Repeated)
        );

        let outer = Curve3::circle_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            r(4),
            Real::zero(),
            Real::tau(),
        )
        .unwrap();
        assert!(matches!(
            torus.intersect_curve(&outer).unwrap(),
            CurveSurfaceIntersection::Contained
        ));
        let above = Curve3::circle_arc(
            p(0, 0, 2),
            Vector3::x(),
            Vector3::y(),
            r(3),
            Real::zero(),
            Real::tau(),
        )
        .unwrap();
        assert!(matches!(
            torus.intersect_curve(&above).unwrap(),
            CurveSurfaceIntersection::None
        ));
    }

    #[test]
    /// Compare simple and repeated sphere roots with the continuous solution on a cylinder generator.
    fn line_sphere_and_cylinder_intersections_retain_contact_kind() {
        let sphere = Surface::sphere(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(2),
        )
        .unwrap();
        let crossing = Curve3::line(p(-3, 0, 0), p(3, 0, 0)).unwrap();
        let CurveSurfaceIntersection::Points(points) = sphere.intersect_curve(&crossing).unwrap()
        else {
            panic!("expected two sphere intersections");
        };
        assert_eq!(points.len(), 2);
        assert_points_equal(points[0].point.try_coordinates().unwrap(), &p(-2, 0, 0));
        assert_points_equal(points[1].point.try_coordinates().unwrap(), &p(2, 0, 0));
        assert!(
            points
                .iter()
                .all(|point| point.kind == CurveSurfaceContactKind::Simple)
        );
        let tangent = Curve3::line(p(-3, 2, 0), p(3, 2, 0)).unwrap();
        let CurveSurfaceIntersection::Points(points) = sphere.intersect_curve(&tangent).unwrap()
        else {
            panic!("expected tangent sphere intersection");
        };
        assert_eq!(points.len(), 1);
        assert_eq!(points[0].kind, CurveSurfaceContactKind::Repeated);
        assert_points_equal(points[0].point.try_coordinates().unwrap(), &p(0, 2, 0));

        let cylinder = Surface::cylinder(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(2),
        )
        .unwrap();
        let axial = Curve3::line(p(2, 0, -3), p(2, 0, 3)).unwrap();
        assert!(matches!(
            cylinder.intersect_curve(&axial).unwrap(),
            CurveSurfaceIntersection::Contained
        ));
    }

    #[test]
    /// Clip a generator to its upper half and check secants on both sides of the apex.
    fn line_cone_intersection_filters_the_lower_nappe_and_retains_overlap() {
        let quarter_turn = (Real::pi() / r(4)).unwrap();
        let cone = Surface::cone(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            quarter_turn,
        )
        .unwrap();
        let crossing = Curve3::line(p(-2, 0, 1), p(2, 0, 1)).unwrap();
        let CurveSurfaceIntersection::Points(points) = cone.intersect_curve(&crossing).unwrap()
        else {
            panic!("line through the upper cone must have two intersections");
        };
        assert_eq!(points.len(), 2);
        assert_points_equal(points[0].point.try_coordinates().unwrap(), &p(-1, 0, 1));
        assert_points_equal(points[1].point.try_coordinates().unwrap(), &p(1, 0, 1));

        let lower = Curve3::line(p(-2, 0, -1), p(2, 0, -1)).unwrap();
        assert!(matches!(
            cone.intersect_curve(&lower).unwrap(),
            CurveSurfaceIntersection::None
        ));
        let generator = Curve3::line(p(-2, 0, -2), p(2, 0, 2)).unwrap();
        let CurveSurfaceIntersection::Overlap(domain) = cone.intersect_curve(&generator).unwrap()
        else {
            panic!("generator crossing the apex must retain its upper interval");
        };
        assert_eq!(
            compare_reals(
                domain.start().try_real().unwrap(),
                &q(1, 2),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                domain.end().try_real().unwrap(),
                &r(1),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
        let contained = Curve3::line(p(1, 0, 1), p(2, 0, 2)).unwrap();
        assert!(matches!(
            cone.intersect_curve(&contained).unwrap(),
            CurveSurfaceIntersection::Contained
        ));
    }

    /// Intersect x = 2 with y = 3 and distinguish parallel displacement from a change of frame.
    #[test]
    fn plane_plane_intersection_is_exact() {
        let x_two = Surface::plane(p(2, 0, 0), Vector3::y(), Vector3::z()).unwrap();
        let y_three = Surface::plane(p(0, 3, 0), Vector3::z(), Vector3::x()).unwrap();
        match x_two.intersect_surface(&y_three).unwrap() {
            SurfaceSurfaceIntersection::Line(line) => {
                assert_points_equal(&line.point, &p(2, 3, 0));
                for (actual, expected) in line.direction.0.iter().zip(Vector3::z().0.iter()) {
                    assert_eq!(
                        compare_reals(actual, expected, crate::STRICT_PREDICATES).value(),
                        Some(Ordering::Equal)
                    );
                }
            }
            other => panic!("expected line intersection, got {other:?}"),
        }
        let x_four = Surface::plane(p(4, 0, 0), Vector3::y(), Vector3::z()).unwrap();
        assert!(matches!(
            x_two.intersect_surface(&x_four).unwrap(),
            SurfaceSurfaceIntersection::None
        ));
        let x_two_other_frame = Surface::plane(p(2, 5, 7), Vector3::z(), Vector3::y()).unwrap();
        assert!(matches!(
            x_two.intersect_surface(&x_two_other_frame).unwrap(),
            SurfaceSurfaceIntersection::Coincident
        ));
    }

    /// Distinguish a charted latitude, one or two generators, a miss and an oblique ellipse.
    #[test]
    fn plane_cylinder_intersection_retains_circles_ellipses_and_axial_lines() {
        let cylinder = Surface::cylinder(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(2),
        )
        .unwrap();
        let transverse = Surface::plane(p(0, 0, 3), Vector3::x(), Vector3::y()).unwrap();
        let SurfaceSurfaceIntersection::Curve(section) =
            cylinder.intersect_surface(&transverse).unwrap()
        else {
            panic!("transverse plane must retain a full circle with both exact pcurves");
        };
        assert_points_equal(&section.curve().start().unwrap(), &p(2, 0, 3));
        let cylinder_pcurve = section.first_pcurve().materialize().unwrap();
        assert_eq!(cylinder_pcurve.curve().family(), CurveFamily2::Line);
        assert!(matches!(
            cylinder_pcurve.correspondence(),
            SurfacePcurveCorrespondence::Affine { .. }
        ));
        let plane_pcurve = section.second_pcurve().materialize().unwrap();
        assert_eq!(plane_pcurve.curve().family(), CurveFamily2::CircularArc);
        assert!(matches!(
            plane_pcurve.correspondence(),
            SurfacePcurveCorrespondence::AngularSweep { .. }
        ));

        let secant = Surface::plane(Point3::origin(), Vector3::y(), Vector3::z()).unwrap();
        let SurfaceSurfaceIntersection::Lines(lines) = secant.intersect_surface(&cylinder).unwrap()
        else {
            panic!("axial secant plane must retain two lines");
        };
        assert_eq!(lines.len(), 2);
        assert_points_equal(&lines[0].point, &p(0, 2, 0));
        assert_points_equal(&lines[1].point, &p(0, -2, 0));
        for line in lines {
            assert_eq!(
                point3_equal(
                    &Point3::from(line.direction),
                    &Point3::from(Vector3::z()),
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(true)
            );
        }

        let tangent = Surface::plane(p(2, 0, 0), Vector3::y(), Vector3::z()).unwrap();
        let SurfaceSurfaceIntersection::Line(line) = cylinder.intersect_surface(&tangent).unwrap()
        else {
            panic!("axial tangent plane must retain one line");
        };
        assert_points_equal(&line.point, &p(2, 0, 0));
        let disjoint = Surface::plane(p(3, 0, 0), Vector3::y(), Vector3::z()).unwrap();
        assert!(matches!(
            cylinder.intersect_surface(&disjoint).unwrap(),
            SurfaceSurfaceIntersection::None
        ));

        let oblique = Surface::plane(
            Point3::origin(),
            Vector3::x(),
            Vector3::from_xyz(Real::zero(), Real::one(), Real::one()),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Ellipse(ellipse) =
            cylinder.intersect_surface(&oblique).unwrap()
        else {
            panic!("oblique plane must retain one exact full ellipse");
        };
        assert_eq!(ellipse.kind(), Curve3Kind::EllipseArc);
        assert_points_equal(&ellipse.evaluate_real(&Real::zero()).unwrap(), &p(2, 0, 0));
        assert_points_equal(
            &ellipse
                .evaluate_real(&(Real::pi() / r(2)).unwrap())
                .unwrap(),
            &p(0, -2, -2),
        );
        for parameter in [
            Real::zero(),
            (Real::pi() / r(2)).unwrap(),
            Real::pi(),
            (r(3) * Real::pi() / r(2)).unwrap(),
        ] {
            let point = ellipse.evaluate_real(&parameter).unwrap();
            assert_eq!(
                compare_reals(
                    &(&point.x * &point.x + &point.y * &point.y),
                    &r(4),
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            assert_eq!(
                compare_reals(&point.y, &point.z, crate::STRICT_PREDICATES).value(),
                Some(Ordering::Equal)
            );
        }
    }

    /// Check the upper cone's apex, latitude and generators and count transverse torus circles through tangency.
    #[test]
    fn transverse_planes_retain_exact_cone_and_torus_sections() {
        let cone = Surface::cone(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            (Real::pi() / r(4)).unwrap(),
        )
        .unwrap();
        let z_two = Surface::plane(p(0, 0, 2), Vector3::x(), Vector3::y()).unwrap();
        let SurfaceSurfaceIntersection::Curve(section) = cone.intersect_surface(&z_two).unwrap()
        else {
            panic!("transverse upper-cone cut must retain a circle and both exact pcurves");
        };
        assert_points_equal(&section.curve().start().unwrap(), &p(2, 0, 2));
        assert_eq!(
            section
                .first_pcurve()
                .materialize()
                .unwrap()
                .curve()
                .family(),
            CurveFamily2::Line
        );
        assert_eq!(
            section
                .second_pcurve()
                .materialize()
                .unwrap()
                .curve()
                .family(),
            CurveFamily2::CircularArc
        );
        let apex_plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        let SurfaceSurfaceIntersection::Point(point) = cone.intersect_surface(&apex_plane).unwrap()
        else {
            panic!("apex plane must retain the singular point");
        };
        assert_points_equal(
            point
                .try_coordinates()
                .expect("represented analytic contact"),
            &Point3::origin(),
        );
        let below = Surface::plane(p(0, 0, -1), Vector3::x(), Vector3::y()).unwrap();
        assert!(matches!(
            cone.intersect_surface(&below).unwrap(),
            SurfaceSurfaceIntersection::None
        ));

        let torus = Surface::torus(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curves(circles) =
            torus.intersect_surface(&apex_plane).unwrap()
        else {
            panic!("torus center plane must retain two circles");
        };
        assert_eq!(circles.len(), 2);
        assert_points_equal(&circles[0].curve().start().unwrap(), &p(4, 0, 0));
        assert_points_equal(&circles[1].curve().start().unwrap(), &p(2, 0, 0));
        for section in &circles {
            assert_eq!(
                section
                    .first_pcurve()
                    .materialize()
                    .unwrap()
                    .curve()
                    .family(),
                CurveFamily2::Line
            );
            assert_eq!(
                section
                    .second_pcurve()
                    .materialize()
                    .unwrap()
                    .curve()
                    .family(),
                CurveFamily2::CircularArc
            );
        }
        let tangent = Surface::plane(p(0, 0, 1), Vector3::x(), Vector3::y()).unwrap();
        let SurfaceSurfaceIntersection::Curve(circle) = torus.intersect_surface(&tangent).unwrap()
        else {
            panic!("top torus plane must retain one tangent circle");
        };
        assert_points_equal(&circle.curve().start().unwrap(), &p(3, 0, 1));
        let disjoint = Surface::plane(p(0, 0, 2), Vector3::x(), Vector3::y()).unwrap();
        assert!(matches!(
            torus.intersect_surface(&disjoint).unwrap(),
            SurfaceSurfaceIntersection::None
        ));

        let axial_plane = Surface::plane(Point3::origin(), Vector3::y(), Vector3::z()).unwrap();
        let SurfaceSurfaceIntersection::Rays(rays) = cone.intersect_surface(&axial_plane).unwrap()
        else {
            panic!("an axis-containing plane must retain both upper-cone generator rays");
        };
        assert_eq!(rays.len(), 2);
        let sqrt_two = r(2).sqrt().unwrap();
        for ray in &rays {
            assert_points_equal(&ray.point, &Point3::origin());
            assert_eq!(
                compare_reals(
                    &ray.direction.norm_squared(),
                    &Real::one(),
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
            assert_eq!(
                compare_reals(&ray.minimum, &Real::zero(), crate::STRICT_PREDICATES).value(),
                Some(Ordering::Equal)
            );
            for parameter in [Real::zero(), sqrt_two.clone()] {
                let spatial = ray.point.clone() + ray.direction.clone() * &parameter;
                assert_points_equal(
                    &cone
                        .evaluate_real(
                            &ray.pcurve(SurfaceIntersectionOperand::First)
                                .point_at(&parameter),
                        )
                        .unwrap(),
                    &spatial,
                );
                assert_points_equal(
                    &axial_plane
                        .evaluate_real(
                            &ray.pcurve(SurfaceIntersectionOperand::Second)
                                .point_at(&parameter),
                        )
                        .unwrap(),
                    &spatial,
                );
            }
        }
        assert_points_equal(
            &(rays[0].point.clone() + rays[0].direction.clone() * &sqrt_two),
            &p(0, -1, 1),
        );
        assert_points_equal(
            &(rays[1].point.clone() + rays[1].direction.clone() * &sqrt_two),
            &p(0, 1, 1),
        );
        let SurfaceSurfaceIntersection::Rays(swapped) =
            axial_plane.intersect_surface(&cone).unwrap()
        else {
            panic!("operand reversal must retain both cone rays");
        };
        assert_eq!(swapped.len(), 2);
        for ray in &swapped {
            let spatial = ray.point.clone() + ray.direction.clone() * &sqrt_two;
            assert_points_equal(
                &axial_plane
                    .evaluate_real(
                        &ray.pcurve(SurfaceIntersectionOperand::First)
                            .point_at(&sqrt_two),
                    )
                    .unwrap(),
                &spatial,
            );
            assert_points_equal(
                &cone
                    .evaluate_real(
                        &ray.pcurve(SurfaceIntersectionOperand::Second)
                            .point_at(&sqrt_two),
                    )
                    .unwrap(),
                &spatial,
            );
        }
        let offset_axial = Surface::plane(p(1, 0, 0), Vector3::y(), Vector3::z()).unwrap();
        assert_eq!(
            cone.intersect_surface(&offset_axial).unwrap_err(),
            GeometryError::UnsupportedIntersection
        );
    }

    /// Verify the principal axis and diagonal angles, the origin convention and an algebraically zero abscissa.
    #[test]
    fn certified_atan2_retains_exact_axes_quadrants_and_symbolic_cancellation() {
        let quarter = (Real::pi() / r(4)).unwrap();
        let half = (Real::pi() / r(2)).unwrap();
        for (y, x, expected) in [
            (Real::zero(), Real::zero(), Real::zero()),
            (Real::zero(), Real::one(), Real::zero()),
            (Real::zero(), -Real::one(), Real::pi()),
            (Real::one(), Real::zero(), half.clone()),
            (-Real::one(), Real::zero(), -half),
            (Real::one(), Real::one(), quarter.clone()),
            (Real::one(), -Real::one(), Real::pi() - &quarter),
            (-Real::one(), -Real::one(), -Real::pi() + &quarter),
            (-Real::one(), Real::one(), -quarter),
        ] {
            assert_eq!(
                compare_reals(
                    &AngleChart::Principal.atan2(y, x).unwrap(),
                    &expected,
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(Ordering::Equal)
            );
        }

        let diagonal = (Real::one() / r(2).sqrt().unwrap()).unwrap();
        let symbolic_zero = r(2) * &diagonal * diagonal - Real::one();
        assert_eq!(
            compare_reals(
                &AngleChart::Principal
                    .atan2(Real::one(), symbolic_zero)
                    .unwrap(),
                &(Real::pi() / r(2)).unwrap(),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Retain two meridians through the axis and check displaced cuts, including the outer tangent point.
    #[test]
    fn axial_plane_through_ring_torus_retains_two_exact_meridian_circles() {
        let torus = Surface::torus(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        let plane = Surface::plane(Point3::origin(), Vector3::y(), Vector3::z()).unwrap();
        let SurfaceSurfaceIntersection::Curves(sections) = torus.intersect_surface(&plane).unwrap()
        else {
            panic!("an axial plane through a ring torus must retain two meridian circles");
        };
        assert_eq!(sections.len(), 2);
        assert_points_equal(&sections[0].curve().start().unwrap(), &p(0, -4, 0));
        assert_points_equal(&sections[1].curve().start().unwrap(), &p(0, 4, 0));

        for section in &sections {
            assert_eq!(section.curve().kind(), Curve3Kind::CircleArc);
            assert_eq!(
                section
                    .first_pcurve()
                    .materialize()
                    .unwrap()
                    .curve()
                    .family(),
                CurveFamily2::Line
            );
            assert_eq!(
                section
                    .second_pcurve()
                    .materialize()
                    .unwrap()
                    .curve()
                    .family(),
                CurveFamily2::CircularArc
            );
            for parameter in [Real::zero(), (Real::pi() / r(2)).unwrap(), Real::pi()] {
                let point = section.curve().evaluate_real(&parameter).unwrap();
                assert_points_equal(
                    &torus
                        .evaluate_real(
                            &section
                                .first_pcurve()
                                .point_at(&Real::clone(&parameter).into())
                                .map(crate::geometry::represented_test_surface_parameter)
                                .unwrap(),
                        )
                        .unwrap(),
                    &point,
                );
                assert_points_equal(
                    &plane
                        .evaluate_real(
                            &section
                                .second_pcurve()
                                .point_at(&Real::clone(&parameter).into())
                                .map(crate::geometry::represented_test_surface_parameter)
                                .unwrap(),
                        )
                        .unwrap(),
                    &point,
                );
            }
        }

        let SurfaceSurfaceIntersection::Curves(swapped) = plane.intersect_surface(&torus).unwrap()
        else {
            panic!("operand reversal must retain both meridian circles");
        };
        assert_eq!(swapped.len(), 2);
        assert_eq!(
            swapped[0]
                .first_pcurve()
                .materialize()
                .unwrap()
                .curve()
                .family(),
            CurveFamily2::CircularArc
        );
        assert_eq!(
            swapped[0]
                .second_pcurve()
                .materialize()
                .unwrap()
                .curve()
                .family(),
            CurveFamily2::Line
        );

        let offset = Surface::plane(p(1, 0, 0), Vector3::y(), Vector3::z()).unwrap();
        assert_eq!(
            torus.intersect_surface(&offset).unwrap_err(),
            GeometryError::UnsupportedIntersection
        );
        let separated = Surface::plane(p(5, 0, 0), Vector3::y(), Vector3::z()).unwrap();
        assert!(matches!(
            torus.intersect_surface(&separated).unwrap(),
            SurfaceSurfaceIntersection::None
        ));
        let tangent = Surface::plane(p(4, 0, 0), Vector3::y(), Vector3::z()).unwrap();
        let SurfaceSurfaceIntersection::Point(point) = torus.intersect_surface(&tangent).unwrap()
        else {
            panic!("an outer-radius axial plane must retain the exact tangent point");
        };
        assert_points_equal(
            point
                .try_coordinates()
                .expect("represented analytic contact"),
            &p(4, 0, 0),
        );
        let oblique = Surface::plane(
            Point3::origin(),
            Vector3::x(),
            Vector3::from_xyz(Real::zero(), Real::one(), Real::one()),
        )
        .unwrap();
        assert_eq!(
            torus.intersect_surface(&oblique).unwrap_err(),
            GeometryError::UnsupportedIntersection
        );
    }

    /// Exact piece end points of an atlas section result.
    fn atlas_piece_ends(result: SurfaceSurfaceIntersection) -> Vec<GeometricPoint3> {
        let pieces = match result {
            SurfaceSurfaceIntersection::Curves(curves) => curves,
            SurfaceSurfaceIntersection::Curve(curve) => vec![*curve],
            SurfaceSurfaceIntersection::Components(components) => {
                components.surface_curves().to_vec()
            }
            other => panic!("atlas pieces required, found {other:?}"),
        };
        assert!(!pieces.is_empty());
        pieces
            .iter()
            .flat_map(|piece| {
                let curve = piece.curve();
                [
                    curve.point_at(curve.domain().start()).unwrap(),
                    curve.point_at(curve.domain().end()).unwrap(),
                ]
            })
            .collect()
    }

    /// Whether some end has the represented x and y and the given exact z.
    fn atlas_has_end(ends: &[GeometricPoint3], x: &Real, y: &Real, z: &Real) -> bool {
        ends.iter().any(|point| {
            [(Vector3::x(), x), (Vector3::y(), y), (Vector3::z(), z)]
                .into_iter()
                .all(|(axis, value)| {
                    point.compare_linear_form(&axis, value).unwrap() == Ordering::Equal
                })
        })
    }

    /// Count parallel generators and verify the perpendicular case against the two planes z = ±x.
    #[test]
    fn parallel_cylinder_intersections_retain_exact_axial_lines() {
        let cylinder = Surface::cylinder(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(2),
        )
        .unwrap();
        let same_axis =
            Surface::cylinder(p(0, 0, 5), Vector3::x(), -Vector3::y(), -Vector3::z(), r(2))
                .unwrap();
        assert!(matches!(
            cylinder.intersect_surface(&same_axis).unwrap(),
            SurfaceSurfaceIntersection::Coincident
        ));
        let concentric_other_radius = Surface::cylinder(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(1),
        )
        .unwrap();
        assert!(matches!(
            cylinder
                .intersect_surface(&concentric_other_radius)
                .unwrap(),
            SurfaceSurfaceIntersection::None
        ));

        let secant =
            Surface::cylinder(p(3, 0, 0), Vector3::x(), Vector3::y(), Vector3::z(), r(2)).unwrap();
        let SurfaceSurfaceIntersection::Lines(lines) = cylinder.intersect_surface(&secant).unwrap()
        else {
            panic!("parallel secant cylinders must retain two axial lines");
        };
        let half_sqrt_seven = (r(7).sqrt().unwrap() / r(2)).unwrap();
        assert_points_equal(
            &lines[0].point,
            &Point3::new(q(3, 2), half_sqrt_seven.clone(), Real::zero()),
        );
        assert_points_equal(
            &lines[1].point,
            &Point3::new(q(3, 2), -half_sqrt_seven, Real::zero()),
        );

        let tangent =
            Surface::cylinder(p(4, 0, 0), Vector3::x(), Vector3::y(), Vector3::z(), r(2)).unwrap();
        let SurfaceSurfaceIntersection::Line(line) = cylinder.intersect_surface(&tangent).unwrap()
        else {
            panic!("externally tangent cylinders must retain one axial line");
        };
        assert_points_equal(&line.point, &p(2, 0, 0));
        let disjoint =
            Surface::cylinder(p(5, 0, 0), Vector3::x(), Vector3::y(), Vector3::z(), r(2)).unwrap();
        assert!(matches!(
            cylinder.intersect_surface(&disjoint).unwrap(),
            SurfaceSurfaceIntersection::None
        ));

        let skew = Surface::cylinder(
            Point3::origin(),
            Vector3::y(),
            Vector3::z(),
            Vector3::x(),
            r(2),
        )
        .unwrap();
        // Formerly an unsupported blocker: equal radii and perpendicular axes
        // give z^2 = x^2, so every atlas piece end lies in z = x or z = -x.
        for point in atlas_piece_ends(cylinder.intersect_surface(&skew).unwrap()) {
            let plus = point
                .compare_linear_form(&Vector3::new([r(1), r(0), r(-1)]), &Real::zero())
                .unwrap();
            let minus = point
                .compare_linear_form(&Vector3::new([r(1), r(0), r(1)]), &Real::zero())
                .unwrap();
            assert!(plus == Ordering::Equal || minus == Ordering::Equal);
        }
    }

    /// Check chart retention, tangency and separation, then locate the shifted sphere's two cylinder seam heights.
    #[test]
    fn coaxial_sphere_cylinder_intersections_retain_exact_circles() {
        let cylinder = Surface::cylinder(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(2),
        )
        .unwrap();
        let sphere = Surface::sphere(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curves(circles) =
            sphere.intersect_surface(&cylinder).unwrap()
        else {
            panic!("aligned coaxial carriers must retain two circles with exact pcurves");
        };
        let sqrt_five = r(5).sqrt().unwrap();
        assert_points_equal(
            &circles[0].curve().start().unwrap(),
            &Point3::new(r(2), Real::zero(), sqrt_five.clone()),
        );
        assert_points_equal(
            &circles[1].curve().start().unwrap(),
            &Point3::new(r(2), Real::zero(), -sqrt_five),
        );
        for circle in &circles {
            let parameter = Real::pi();
            let spatial = circle.curve().evaluate_real(&parameter).unwrap();
            let sphere_point = sphere
                .evaluate_real(
                    &circle
                        .first_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap();
            let cylinder_point = cylinder
                .evaluate_real(
                    &circle
                        .second_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap();
            assert_points_equal(&sphere_point, &spatial);
            assert_points_equal(&cylinder_point, &spatial);
            assert!(circle.first_pcurve().materialize().is_ok());
            assert!(circle.second_pcurve().materialize().is_ok());
        }
        let SurfaceSurfaceIntersection::Curves(swapped) =
            cylinder.intersect_surface(&sphere).unwrap()
        else {
            panic!("operand reversal must retain the same two exact circles");
        };
        let parameter = Real::pi();
        assert_points_equal(
            &cylinder
                .evaluate_real(
                    &swapped[0]
                        .first_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &swapped[0].curve().evaluate_real(&parameter).unwrap(),
        );
        assert_points_equal(
            &sphere
                .evaluate_real(
                    &swapped[0]
                        .second_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &swapped[0].curve().evaluate_real(&parameter).unwrap(),
        );
        let rotated_parameters = Surface::sphere(
            Point3::origin(),
            Vector3::y(),
            -Vector3::x(),
            Vector3::z(),
            r(3),
        )
        .unwrap();
        assert!(matches!(
            cylinder.intersect_surface(&rotated_parameters).unwrap(),
            SurfaceSurfaceIntersection::Circles(_)
        ));
        let mirrored_cylinder = Surface::cylinder(
            Point3::origin(),
            Vector3::x(),
            -Vector3::y(),
            -Vector3::z(),
            r(2),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curves(mirrored_circles) =
            sphere.intersect_surface(&mirrored_cylinder).unwrap()
        else {
            panic!("mirrored coaxial cylinder parameters must retain both circles");
        };
        assert_eq!(mirrored_circles.len(), 2);
        let mirrored_parameter = q(1, 3);
        for mirrored_circle in &mirrored_circles {
            let spatial = mirrored_circle
                .curve()
                .evaluate_real(&mirrored_parameter)
                .unwrap();
            assert_points_equal(
                &mirrored_cylinder
                    .evaluate_real(
                        &mirrored_circle
                            .second_pcurve()
                            .point_at(&Real::clone(&mirrored_parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &spatial,
            );
            let cylinder_pcurve = mirrored_circle.second_pcurve().materialize().unwrap();
            assert_eq!(
                cylinder_pcurve
                    .curve()
                    .start()
                    .coordinates()
                    .expect("native fixture endpoint")
                    .x(),
                &Real::tau()
            );
            assert_eq!(
                cylinder_pcurve
                    .curve()
                    .end()
                    .coordinates()
                    .expect("native fixture endpoint")
                    .x(),
                &Real::zero()
            );
        }

        let tangent = Surface::sphere(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(2),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(circle) =
            cylinder.intersect_surface(&tangent).unwrap()
        else {
            panic!("equal-radius aligned carriers must retain one tangent circle");
        };
        assert_points_equal(&circle.curve().start().unwrap(), &p(2, 0, 0));
        assert!(circle.first_pcurve().materialize().is_ok());
        assert!(circle.second_pcurve().materialize().is_ok());
        let contained = Surface::sphere(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(1),
        )
        .unwrap();
        assert!(matches!(
            cylinder.intersect_surface(&contained).unwrap(),
            SurfaceSurfaceIntersection::None
        ));
        let off_axis =
            Surface::sphere(p(1, 0, 0), Vector3::x(), Vector3::y(), Vector3::z(), r(3)).unwrap();
        // Formerly an unsupported blocker: on x^2 + y^2 = 4 the sphere gives
        // z^2 = 4 + 2x, so the atlas seam over (2, 0) is crossed at z = ±2√2.
        let ends = atlas_piece_ends(cylinder.intersect_surface(&off_axis).unwrap());
        let z = (Real::from(2) * Real::from(2).sqrt().unwrap()).clone();
        assert!(atlas_has_end(&ends, &r(2), &r(0), &z));
        assert!(atlas_has_end(&ends, &r(2), &r(0), &-z));
    }

    /// Distinguish upper latitudes, a lone apex and mixed contacts under operand reversal and changes of chart.
    #[test]
    fn coaxial_sphere_cone_intersections_retain_native_slant_circles() {
        let semi_angle = q(3, 4).atan().unwrap();
        let cone = Surface::cone(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            semi_angle.clone(),
        )
        .unwrap();
        let centered = Surface::sphere(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(2),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(circle) = centered.intersect_surface(&cone).unwrap()
        else {
            panic!("an apex-centered sphere must cut one exact cone latitude");
        };
        assert_points_equal(
            &circle.curve().start().unwrap(),
            &Point3::new(q(6, 5), Real::zero(), q(8, 5)),
        );
        for parameter in [Real::zero(), Real::pi()] {
            let spatial = circle.curve().evaluate_real(&parameter).unwrap();
            assert_points_equal(
                &centered
                    .evaluate_real(
                        &circle
                            .first_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &spatial,
            );
            assert_points_equal(
                &cone
                    .evaluate_real(
                        &circle
                            .second_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &spatial,
            );
        }

        let two_circle_sphere =
            Surface::sphere(p(0, 0, 5), Vector3::x(), Vector3::y(), Vector3::z(), r(4)).unwrap();
        let SurfaceSurfaceIntersection::Curves(circles) =
            two_circle_sphere.intersect_surface(&cone).unwrap()
        else {
            panic!("a coaxial sphere spanning both cone sheets must retain two upper circles");
        };
        assert_eq!(circles.len(), 2);
        let parameter = q(1, 3);
        for circle in &circles {
            let spatial = circle.curve().evaluate_real(&parameter).unwrap();
            assert_points_equal(
                &two_circle_sphere
                    .evaluate_real(
                        &circle
                            .first_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &spatial,
            );
            assert_points_equal(
                &cone
                    .evaluate_real(
                        &circle
                            .second_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &spatial,
            );
        }

        let tangent =
            Surface::sphere(p(0, 0, 5), Vector3::x(), Vector3::y(), Vector3::z(), r(3)).unwrap();
        let SurfaceSurfaceIntersection::Curve(tangent_circle) =
            tangent.intersect_surface(&cone).unwrap()
        else {
            panic!("zero discriminant must retain one tangent latitude circle");
        };
        assert_points_equal(
            &tangent_circle.curve().start().unwrap(),
            &Point3::new(q(12, 5), Real::zero(), q(16, 5)),
        );

        let separated =
            Surface::sphere(p(0, 0, 5), Vector3::x(), Vector3::y(), Vector3::z(), r(2)).unwrap();
        assert!(matches!(
            separated.intersect_surface(&cone).unwrap(),
            SurfaceSurfaceIntersection::None
        ));
        let apex_only =
            Surface::sphere(p(0, 0, -5), Vector3::x(), Vector3::y(), Vector3::z(), r(5)).unwrap();
        let SurfaceSurfaceIntersection::Point(point) = apex_only.intersect_surface(&cone).unwrap()
        else {
            panic!("the lower coaxial sphere must retain its isolated apex contact");
        };
        assert_points_equal(
            point
                .try_coordinates()
                .expect("represented analytic contact"),
            &Point3::origin(),
        );

        let mixed_dimension =
            Surface::sphere(p(0, 0, 5), Vector3::x(), Vector3::y(), Vector3::z(), r(5)).unwrap();
        let SurfaceSurfaceIntersection::Components(components) =
            mixed_dimension.intersect_surface(&cone).unwrap()
        else {
            panic!("apex-plus-circle contact must retain both exact dimensions");
        };
        assert_eq!(components.points().len(), 1);
        assert_points_equal(
            components.points()[0]
                .try_coordinates()
                .expect("represented analytic contact"),
            &Point3::origin(),
        );
        assert!(components.curves().is_empty());
        assert_eq!(components.surface_curves().len(), 1);
        let mixed_circle = &components.surface_curves()[0];
        assert_points_equal(
            &mixed_circle.curve().start().unwrap(),
            &Point3::new(q(24, 5), Real::zero(), q(32, 5)),
        );
        for parameter in [Real::zero(), Real::pi()] {
            let spatial = mixed_circle.curve().evaluate_real(&parameter).unwrap();
            assert_points_equal(
                &mixed_dimension
                    .evaluate_real(
                        &mixed_circle
                            .first_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &spatial,
            );
            assert_points_equal(
                &cone
                    .evaluate_real(
                        &mixed_circle
                            .second_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &spatial,
            );
        }
        let SurfaceSurfaceIntersection::Components(swapped) =
            cone.intersect_surface(&mixed_dimension).unwrap()
        else {
            panic!("operand reversal must retain both exact dimensions");
        };
        assert_eq!(swapped.points().len(), 1);
        assert!(swapped.curves().is_empty());
        assert_eq!(swapped.surface_curves().len(), 1);
        let swapped_circle = &swapped.surface_curves()[0];
        let parameter = q(1, 3);
        let spatial = swapped_circle.curve().evaluate_real(&parameter).unwrap();
        assert_points_equal(
            &cone
                .evaluate_real(
                    &swapped_circle
                        .first_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );
        assert_points_equal(
            &mixed_dimension
                .evaluate_real(
                    &swapped_circle
                        .second_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );
        let off_axis =
            Surface::sphere(p(1, 0, 0), Vector3::x(), Vector3::y(), Vector3::z(), r(2)).unwrap();
        // Formerly an unsupported blocker: on the cone seams (±3h/4, 0, h) the
        // sphere gives 25h^2 ∓ 24h - 48 = 0, so h = (8√21 ± 12)/25.
        let ends = atlas_piece_ends(off_axis.intersect_surface(&cone).unwrap());
        let root = Real::from(21).sqrt().unwrap();
        for sign in [1, -1] {
            let h = ((Real::from(8) * &root + Real::from(12 * sign)) / Real::from(25)).unwrap();
            let x = (Real::from(3 * sign) * &h / Real::from(4)).unwrap();
            assert!(atlas_has_end(&ends, &x, &r(0), &h));
        }

        let rotated_parameters =
            Surface::sphere(p(0, 0, 5), Vector3::y(), -Vector3::x(), Vector3::z(), r(5)).unwrap();
        let SurfaceSurfaceIntersection::Components(rotated) =
            cone.intersect_surface(&rotated_parameters).unwrap()
        else {
            panic!("rotated parameters must retain the exact spatial components");
        };
        assert_eq!(rotated.points().len(), 1);
        assert_eq!(rotated.curves().len(), 1);
        assert!(rotated.surface_curves().is_empty());
        assert_points_equal(
            rotated.points()[0]
                .try_coordinates()
                .expect("represented analytic contact"),
            &Point3::origin(),
        );
        assert_points_equal(
            &rotated.curves()[0].start().unwrap(),
            &Point3::new(q(24, 5), Real::zero(), q(32, 5)),
        );

        let mirrored_centered = Surface::sphere(
            Point3::origin(),
            Vector3::x(),
            -Vector3::y(),
            -Vector3::z(),
            r(2),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(mirrored_circle) =
            mirrored_centered.intersect_surface(&cone).unwrap()
        else {
            panic!("mirrored sphere/cone frames must retain both exact pcurves");
        };
        let sphere_pcurve = mirrored_circle.first_pcurve().materialize().unwrap();
        assert_eq!(
            sphere_pcurve
                .curve()
                .start()
                .coordinates()
                .expect("native fixture endpoint")
                .x(),
            &Real::tau()
        );
        assert_eq!(
            sphere_pcurve
                .curve()
                .end()
                .coordinates()
                .expect("native fixture endpoint")
                .x(),
            &Real::zero()
        );
        let parameter = q(2, 3);
        let spatial = mirrored_circle.curve().evaluate_real(&parameter).unwrap();
        assert_points_equal(
            &mirrored_centered
                .evaluate_real(
                    &mirrored_circle
                        .first_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );
    }

    /// Check the cone slant coordinate in both operand orders and distinguish mirrored and rotated frames.
    #[test]
    fn coaxial_cylinder_cone_intersection_retains_native_slant_circle() {
        let semi_angle = q(3, 4).atan().unwrap();
        let cone = Surface::cone(
            p(0, 0, 5),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            semi_angle,
        )
        .unwrap();
        let cylinder =
            Surface::cylinder(p(0, 0, 1), Vector3::x(), Vector3::y(), Vector3::z(), r(3)).unwrap();
        let SurfaceSurfaceIntersection::Curve(circle) = cylinder.intersect_surface(&cone).unwrap()
        else {
            panic!("aligned coaxial cylinder/cone carriers must retain both pcurves");
        };
        assert_points_equal(
            &circle.curve().start().unwrap(),
            &Point3::new(r(3), Real::zero(), r(9)),
        );
        for parameter in [Real::zero(), Real::pi()] {
            let spatial = circle.curve().evaluate_real(&parameter).unwrap();
            assert_points_equal(
                &cylinder
                    .evaluate_real(
                        &circle
                            .first_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &spatial,
            );
            assert_points_equal(
                &cone
                    .evaluate_real(
                        &circle
                            .second_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &spatial,
            );
        }
        let SurfaceSurfaceIntersection::Curve(swapped) = cone.intersect_surface(&cylinder).unwrap()
        else {
            panic!("operand reversal must retain the same native circle");
        };
        let parameter = q(2, 3);
        assert_points_equal(
            &cone
                .evaluate_real(
                    &swapped
                        .first_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &swapped.curve().evaluate_real(&parameter).unwrap(),
        );

        let rotated_parameters =
            Surface::cylinder(p(0, 0, 1), Vector3::y(), -Vector3::x(), Vector3::z(), r(3)).unwrap();
        assert!(matches!(
            cone.intersect_surface(&rotated_parameters).unwrap(),
            SurfaceSurfaceIntersection::Circle(_)
        ));
        let mirrored_cylinder =
            Surface::cylinder(p(0, 0, 1), Vector3::x(), -Vector3::y(), -Vector3::z(), r(3))
                .unwrap();
        let SurfaceSurfaceIntersection::Curve(mirrored_circle) =
            mirrored_cylinder.intersect_surface(&cone).unwrap()
        else {
            panic!("mirrored cylinder/cone frames must retain both exact pcurves");
        };
        let cylinder_pcurve = mirrored_circle.first_pcurve().materialize().unwrap();
        assert_eq!(
            cylinder_pcurve
                .curve()
                .start()
                .coordinates()
                .expect("native fixture endpoint")
                .x(),
            &Real::tau()
        );
        assert_eq!(
            cylinder_pcurve
                .curve()
                .end()
                .coordinates()
                .expect("native fixture endpoint")
                .x(),
            &Real::zero()
        );
        let parameter = q(1, 4);
        let spatial = mirrored_circle.curve().evaluate_real(&parameter).unwrap();
        assert_points_equal(
            &mirrored_cylinder
                .evaluate_real(
                    &mirrored_circle
                        .first_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );
        let off_axis =
            Surface::cylinder(p(1, 0, 1), Vector3::x(), Vector3::y(), Vector3::z(), r(3)).unwrap();
        assert_eq!(
            cone.intersect_surface(&off_axis).unwrap_err(),
            GeometryError::UnsupportedIntersection
        );
        let skew =
            Surface::cylinder(p(0, 0, 1), Vector3::y(), Vector3::z(), Vector3::x(), r(3)).unwrap();
        assert_eq!(
            cone.intersect_surface(&skew).unwrap_err(),
            GeometryError::UnsupportedIntersection
        );
    }

    /// Check co-oriented and opposing cones for a shared apex, latitude, coincidence or separation.
    #[test]
    fn coaxial_cone_intersections_retain_native_slant_circle() {
        let wide_angle = Real::one().atan().unwrap();
        let narrow_angle = q(1, 2).atan().unwrap();
        let wide = Surface::cone(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            wide_angle.clone(),
        )
        .unwrap();
        let narrow = Surface::cone(
            Point3::new(Real::zero(), Real::zero(), q(-5, 2)),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            narrow_angle.clone(),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(circle) = wide.intersect_surface(&narrow).unwrap()
        else {
            panic!("co-oriented coaxial cones must retain their exact common circle");
        };
        assert_points_equal(
            &circle.curve().start().unwrap(),
            &Point3::new(q(5, 2), Real::zero(), q(5, 2)),
        );
        for parameter in [Real::zero(), Real::pi()] {
            let spatial = circle.curve().evaluate_real(&parameter).unwrap();
            assert_points_equal(
                &wide
                    .evaluate_real(
                        &circle
                            .first_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &spatial,
            );
            assert_points_equal(
                &narrow
                    .evaluate_real(
                        &circle
                            .second_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &spatial,
            );
        }
        let SurfaceSurfaceIntersection::Curve(swapped) = narrow.intersect_surface(&wide).unwrap()
        else {
            panic!("operand reversal must retain the same exact cone circle");
        };
        let parameter = q(1, 3);
        let spatial = swapped.curve().evaluate_real(&parameter).unwrap();
        assert_points_equal(
            &narrow
                .evaluate_real(
                    &swapped
                        .first_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );
        assert_points_equal(
            &wide
                .evaluate_real(
                    &swapped
                        .second_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );

        let shared_apex = Surface::cone(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            narrow_angle.clone(),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Point(point) =
            wide.intersect_surface(&shared_apex).unwrap()
        else {
            panic!("different coaxial angles with one apex must meet at that apex");
        };
        assert_points_equal(
            point
                .try_coordinates()
                .expect("represented analytic contact"),
            &Point3::origin(),
        );

        let same_geometry_rotated = Surface::cone(
            Point3::origin(),
            Vector3::y(),
            -Vector3::x(),
            Vector3::z(),
            wide_angle.clone(),
        )
        .unwrap();
        assert!(matches!(
            wide.intersect_surface(&same_geometry_rotated).unwrap(),
            SurfaceSurfaceIntersection::Coincident
        ));
        let translated_parallel = Surface::cone(
            p(0, 0, 1),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            wide_angle,
        )
        .unwrap();
        assert!(matches!(
            wide.intersect_surface(&translated_parallel).unwrap(),
            SurfaceSurfaceIntersection::None
        ));

        let rotated_parameters = Surface::cone(
            Point3::new(Real::zero(), Real::zero(), q(-5, 2)),
            Vector3::y(),
            -Vector3::x(),
            Vector3::z(),
            narrow_angle.clone(),
        )
        .unwrap();
        assert!(matches!(
            wide.intersect_surface(&rotated_parameters).unwrap(),
            SurfaceSurfaceIntersection::Circle(_)
        ));
        let off_axis = Surface::cone(
            Point3::new(Real::one(), Real::zero(), q(-5, 2)),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            narrow_angle.clone(),
        )
        .unwrap();
        assert_eq!(
            wide.intersect_surface(&off_axis).unwrap_err(),
            GeometryError::UnsupportedIntersection
        );
        let antiparallel = Surface::cone(
            Point3::new(Real::zero(), Real::zero(), q(5, 2)),
            Vector3::x(),
            -Vector3::y(),
            -Vector3::z(),
            narrow_angle.clone(),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(counteroriented) =
            wide.intersect_surface(&antiparallel).unwrap()
        else {
            panic!("facing coaxial cones must retain their exact common circle");
        };
        assert_points_equal(
            &counteroriented.curve().start().unwrap(),
            &Point3::new(q(5, 6), Real::zero(), q(5, 6)),
        );
        for parameter in [Real::zero(), Real::pi(), Real::tau()] {
            let spatial = counteroriented.curve().evaluate_real(&parameter).unwrap();
            assert_points_equal(
                &wide
                    .evaluate_real(
                        &counteroriented
                            .first_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &spatial,
            );
            assert_points_equal(
                &antiparallel
                    .evaluate_real(
                        &counteroriented
                            .second_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &spatial,
            );
        }
        let second_materialized = counteroriented.second_pcurve().materialize().unwrap();
        assert_eq!(
            second_materialized
                .curve()
                .start()
                .coordinates()
                .expect("native fixture endpoint")
                .x(),
            &Real::tau()
        );
        assert_eq!(
            second_materialized
                .curve()
                .end()
                .coordinates()
                .expect("native fixture endpoint")
                .x(),
            &Real::zero()
        );

        let opposite_shared_apex = Surface::cone(
            Point3::origin(),
            Vector3::x(),
            -Vector3::y(),
            -Vector3::z(),
            narrow_angle.clone(),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Point(point) =
            wide.intersect_surface(&opposite_shared_apex).unwrap()
        else {
            panic!("opposite cones with one apex must meet at that apex");
        };
        assert_points_equal(
            point
                .try_coordinates()
                .expect("represented analytic contact"),
            &Point3::origin(),
        );
        let opening_away = Surface::cone(
            Point3::new(Real::zero(), Real::zero(), q(-5, 2)),
            Vector3::x(),
            -Vector3::y(),
            -Vector3::z(),
            narrow_angle,
        )
        .unwrap();
        assert!(matches!(
            wide.intersect_surface(&opening_away).unwrap(),
            SurfaceSurfaceIntersection::None
        ));
    }

    /// Count torus latitudes for axial and radial shifts and check tangent, nested and rotated profiles.
    #[test]
    fn coaxial_torus_intersections_retain_native_latitude_circles() {
        let first = Surface::torus(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        let second = Surface::torus(
            p(0, 0, 1),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curves(circles) = first.intersect_surface(&second).unwrap()
        else {
            panic!("axially offset equal tori must retain two latitude circles");
        };
        assert_eq!(circles.len(), 2);
        let half_sqrt_three = (r(3).sqrt().unwrap() / r(2)).unwrap();
        assert_points_equal(
            &circles[0].curve().start().unwrap(),
            &Point3::new(r(3) + &half_sqrt_three, Real::zero(), q(1, 2)),
        );
        assert_points_equal(
            &circles[1].curve().start().unwrap(),
            &Point3::new(r(3) - &half_sqrt_three, Real::zero(), q(1, 2)),
        );
        for circle in &circles {
            for parameter in [Real::zero(), Real::pi()] {
                let spatial = circle.curve().evaluate_real(&parameter).unwrap();
                assert_points_equal(
                    &first
                        .evaluate_real(
                            &circle
                                .first_pcurve()
                                .point_at(&Real::clone(&parameter).into())
                                .map(crate::geometry::represented_test_surface_parameter)
                                .unwrap(),
                        )
                        .unwrap(),
                    &spatial,
                );
                assert_points_equal(
                    &second
                        .evaluate_real(
                            &circle
                                .second_pcurve()
                                .point_at(&Real::clone(&parameter).into())
                                .map(crate::geometry::represented_test_surface_parameter)
                                .unwrap(),
                        )
                        .unwrap(),
                    &spatial,
                );
            }
        }
        let SurfaceSurfaceIntersection::Curves(swapped) = second.intersect_surface(&first).unwrap()
        else {
            panic!("operand reversal must retain both torus latitude circles");
        };
        let parameter = q(1, 3);
        let spatial = swapped[0].curve().evaluate_real(&parameter).unwrap();
        assert_points_equal(
            &second
                .evaluate_real(
                    &swapped[0]
                        .first_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );
        assert_points_equal(
            &first
                .evaluate_real(
                    &swapped[0]
                        .second_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );

        let tangent = Surface::torus(
            p(0, 0, 2),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(tangent_circle) =
            first.intersect_surface(&tangent).unwrap()
        else {
            panic!("externally tangent torus profiles must retain one spatial circle");
        };
        assert_points_equal(&tangent_circle.curve().start().unwrap(), &p(3, 0, 1));
        let disjoint = Surface::torus(
            p(0, 0, 3),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        assert!(matches!(
            first.intersect_surface(&disjoint).unwrap(),
            SurfaceSurfaceIntersection::None
        ));

        let radial_offset = Surface::torus(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(4),
            r(1),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curves(radial_circles) =
            first.intersect_surface(&radial_offset).unwrap()
        else {
            panic!("different coaxial major radii must intersect through profile circles");
        };
        assert_eq!(radial_circles.len(), 2);
        assert_points_equal(
            &radial_circles[0].curve().start().unwrap(),
            &Point3::new(q(7, 2), Real::zero(), -half_sqrt_three.clone()),
        );
        assert_points_equal(
            &radial_circles[1].curve().start().unwrap(),
            &Point3::new(q(7, 2), Real::zero(), half_sqrt_three),
        );

        let same_rotated = Surface::torus(
            Point3::origin(),
            Vector3::y(),
            -Vector3::x(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        assert!(matches!(
            first.intersect_surface(&same_rotated).unwrap(),
            SurfaceSurfaceIntersection::Coincident
        ));
        let nested_profile = Surface::torus(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
            q(1, 2),
        )
        .unwrap();
        assert!(matches!(
            first.intersect_surface(&nested_profile).unwrap(),
            SurfaceSurfaceIntersection::None
        ));

        let mirrored = Surface::torus(
            p(0, 0, 1),
            Vector3::x(),
            -Vector3::y(),
            -Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curves(mirrored_circles) =
            first.intersect_surface(&mirrored).unwrap()
        else {
            panic!("mirrored coaxial torus frames must retain both pcurves");
        };
        for circle in &mirrored_circles {
            let second_pcurve = circle.second_pcurve().materialize().unwrap();
            assert_eq!(
                second_pcurve
                    .curve()
                    .start()
                    .coordinates()
                    .expect("native fixture endpoint")
                    .x(),
                &Real::tau()
            );
            assert_eq!(
                second_pcurve
                    .curve()
                    .end()
                    .coordinates()
                    .expect("native fixture endpoint")
                    .x(),
                &Real::zero()
            );
            let parameter = q(2, 3);
            assert_points_equal(
                &mirrored
                    .evaluate_real(
                        &circle
                            .second_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &circle.curve().evaluate_real(&parameter).unwrap(),
            );
        }

        let rotated_parameters = Surface::torus(
            p(0, 0, 1),
            Vector3::y(),
            -Vector3::x(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        assert!(matches!(
            first.intersect_surface(&rotated_parameters).unwrap(),
            SurfaceSurfaceIntersection::Circles(_)
        ));
        // The off-axis equal torus is non-coaxial: it is covered by
        // `non_coaxial_equal_tori_cross_known_points` in
        // tests/torus_atlas_sections.rs.
    }

    /// Check the two meridian heights, frame-dependent charts, atlas seam visits and tilted sphere poles.
    #[test]
    fn coaxial_sphere_torus_intersections_retain_native_latitude_circles() {
        let sphere = Surface::sphere(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
        )
        .unwrap();
        let torus = Surface::torus(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curves(circles) = sphere.intersect_surface(&torus).unwrap()
        else {
            panic!("a sphere cutting both sides of a torus profile must retain two latitudes");
        };
        assert_eq!(circles.len(), 2);
        let height = (r(35).sqrt().unwrap() / r(6)).unwrap();
        assert_points_equal(
            &circles[0].curve().start().unwrap(),
            &Point3::new(q(17, 6), Real::zero(), -height.clone()),
        );
        assert_points_equal(
            &circles[1].curve().start().unwrap(),
            &Point3::new(q(17, 6), Real::zero(), height),
        );
        for circle in &circles {
            for parameter in [Real::zero(), q(2, 3), Real::pi()] {
                let spatial = circle.curve().evaluate_real(&parameter).unwrap();
                assert_points_equal(
                    &sphere
                        .evaluate_real(
                            &circle
                                .first_pcurve()
                                .point_at(&Real::clone(&parameter).into())
                                .map(crate::geometry::represented_test_surface_parameter)
                                .unwrap(),
                        )
                        .unwrap(),
                    &spatial,
                );
                assert_points_equal(
                    &torus
                        .evaluate_real(
                            &circle
                                .second_pcurve()
                                .point_at(&Real::clone(&parameter).into())
                                .map(crate::geometry::represented_test_surface_parameter)
                                .unwrap(),
                        )
                        .unwrap(),
                    &spatial,
                );
            }
        }
        let SurfaceSurfaceIntersection::Curves(swapped) = torus.intersect_surface(&sphere).unwrap()
        else {
            panic!("operand reversal must retain both sphere/torus latitude circles");
        };
        let parameter = q(1, 4);
        let spatial = swapped[0].curve().evaluate_real(&parameter).unwrap();
        assert_points_equal(
            &torus
                .evaluate_real(
                    &swapped[0]
                        .first_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );
        assert_points_equal(
            &sphere
                .evaluate_real(
                    &swapped[0]
                        .second_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );

        let tangent_sphere = Surface::sphere(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(2),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(tangent) =
            tangent_sphere.intersect_surface(&torus).unwrap()
        else {
            panic!("tangent meridian profiles must retain one spatial latitude");
        };
        assert_points_equal(&tangent.curve().start().unwrap(), &p(2, 0, 0));
        for radius in [r(1), r(5)] {
            let disjoint = Surface::sphere(
                Point3::origin(),
                Vector3::x(),
                Vector3::y(),
                Vector3::z(),
                radius,
            )
            .unwrap();
            assert!(matches!(
                disjoint.intersect_surface(&torus).unwrap(),
                SurfaceSurfaceIntersection::None
            ));
        }

        let mirrored = Surface::torus(
            Point3::origin(),
            Vector3::x(),
            -Vector3::y(),
            -Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curves(mirrored_circles) =
            sphere.intersect_surface(&mirrored).unwrap()
        else {
            panic!("mirrored sphere/torus frames must retain both pcurves");
        };
        for circle in mirrored_circles {
            let torus_pcurve = circle.second_pcurve().materialize().unwrap();
            assert_eq!(
                torus_pcurve
                    .curve()
                    .start()
                    .coordinates()
                    .expect("native fixture endpoint")
                    .x(),
                &Real::tau()
            );
            assert_eq!(
                torus_pcurve
                    .curve()
                    .end()
                    .coordinates()
                    .expect("native fixture endpoint")
                    .x(),
                &Real::zero()
            );
            let parameter = q(5, 7);
            assert_points_equal(
                &mirrored
                    .evaluate_real(
                        &circle
                            .second_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &circle.curve().evaluate_real(&parameter).unwrap(),
            );
        }

        let rotated_parameters = Surface::torus(
            Point3::origin(),
            Vector3::y(),
            -Vector3::x(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        assert!(matches!(
            sphere.intersect_surface(&rotated_parameters).unwrap(),
            SurfaceSurfaceIntersection::Circles(_)
        ));
        let off_axis = Surface::torus(
            p(1, 0, 0),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        // Formerly an unsupported blocker: the torus atlas seam over
        // (-7/25, 24/25) about (1, 0, 0) meets |p| = 3 where the tube cosine is
        // -1/17, at (3/17, 48/17, ±12√2/17).
        let ends = atlas_piece_ends(sphere.intersect_surface(&off_axis).unwrap());
        let z = (Real::from(12) * Real::from(2).sqrt().unwrap() / Real::from(17)).unwrap();
        assert!(atlas_has_end(&ends, &q(3, 17), &q(48, 17), &z));
        assert!(atlas_has_end(&ends, &q(3, 17), &q(48, 17), &-z));
        let transverse = Surface::torus(
            Point3::origin(),
            Vector3::x(),
            Vector3::z(),
            -Vector3::y(),
            r(3),
            r(1),
        )
        .unwrap();
        // The transverse sphere chart cannot parameterize both latitudes,
        // but the sphere center still lies on the torus axis.
        let SurfaceSurfaceIntersection::Circles(circles) =
            sphere.intersect_surface(&transverse).unwrap()
        else {
            panic!("two spatial circles in the transverse torus frame");
        };
        assert_eq!(circles.len(), 2);
        let height = (r(35).sqrt().unwrap() / r(6)).unwrap();
        for (circle, y) in circles.iter().zip([height.clone(), -height]) {
            assert_points_equal(
                &circle.start().unwrap(),
                &Point3::new(q(17, 6), y, Real::zero()),
            );
        }
    }

    /// Check coaxial latitude counts and the exact cylinder seam heights for displaced and transverse tori.
    #[test]
    fn coaxial_cylinder_torus_intersections_retain_native_latitude_circles() {
        let cylinder = Surface::cylinder(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            q(7, 2),
        )
        .unwrap();
        let torus = Surface::torus(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curves(circles) =
            cylinder.intersect_surface(&torus).unwrap()
        else {
            panic!("a cylinder cutting both sides of a torus profile must retain two latitudes");
        };
        assert_eq!(circles.len(), 2);
        let height = (r(3).sqrt().unwrap() / r(2)).unwrap();
        assert_points_equal(
            &circles[0].curve().start().unwrap(),
            &Point3::new(q(7, 2), Real::zero(), -height.clone()),
        );
        assert_points_equal(
            &circles[1].curve().start().unwrap(),
            &Point3::new(q(7, 2), Real::zero(), height),
        );
        for circle in &circles {
            for parameter in [Real::zero(), q(3, 5), Real::pi()] {
                let spatial = circle.curve().evaluate_real(&parameter).unwrap();
                assert_points_equal(
                    &cylinder
                        .evaluate_real(
                            &circle
                                .first_pcurve()
                                .point_at(&Real::clone(&parameter).into())
                                .map(crate::geometry::represented_test_surface_parameter)
                                .unwrap(),
                        )
                        .unwrap(),
                    &spatial,
                );
                assert_points_equal(
                    &torus
                        .evaluate_real(
                            &circle
                                .second_pcurve()
                                .point_at(&Real::clone(&parameter).into())
                                .map(crate::geometry::represented_test_surface_parameter)
                                .unwrap(),
                        )
                        .unwrap(),
                    &spatial,
                );
            }
        }
        let SurfaceSurfaceIntersection::Curves(swapped) =
            torus.intersect_surface(&cylinder).unwrap()
        else {
            panic!("operand reversal must retain both cylinder/torus latitude circles");
        };
        let parameter = q(4, 7);
        let spatial = swapped[0].curve().evaluate_real(&parameter).unwrap();
        assert_points_equal(
            &torus
                .evaluate_real(
                    &swapped[0]
                        .first_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );
        assert_points_equal(
            &cylinder
                .evaluate_real(
                    &swapped[0]
                        .second_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );

        let tangent = Surface::cylinder(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(4),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(tangent_circle) =
            tangent.intersect_surface(&torus).unwrap()
        else {
            panic!("tangent cylinder/torus meridians must retain one latitude");
        };
        assert_points_equal(&tangent_circle.curve().start().unwrap(), &p(4, 0, 0));
        for radius in [r(1), r(5)] {
            let disjoint = Surface::cylinder(
                Point3::origin(),
                Vector3::x(),
                Vector3::y(),
                Vector3::z(),
                radius,
            )
            .unwrap();
            assert!(matches!(
                disjoint.intersect_surface(&torus).unwrap(),
                SurfaceSurfaceIntersection::None
            ));
        }

        let mirrored = Surface::torus(
            Point3::origin(),
            Vector3::x(),
            -Vector3::y(),
            -Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curves(mirrored_circles) =
            cylinder.intersect_surface(&mirrored).unwrap()
        else {
            panic!("mirrored cylinder/torus frames must retain both pcurves");
        };
        for circle in mirrored_circles {
            let torus_pcurve = circle.second_pcurve().materialize().unwrap();
            assert_eq!(
                torus_pcurve
                    .curve()
                    .start()
                    .coordinates()
                    .expect("native fixture endpoint")
                    .x(),
                &Real::tau()
            );
            assert_eq!(
                torus_pcurve
                    .curve()
                    .end()
                    .coordinates()
                    .expect("native fixture endpoint")
                    .x(),
                &Real::zero()
            );
            let parameter = q(6, 7);
            assert_points_equal(
                &mirrored
                    .evaluate_real(
                        &circle
                            .second_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &circle.curve().evaluate_real(&parameter).unwrap(),
            );
        }

        let rotated_parameters = Surface::torus(
            Point3::origin(),
            Vector3::y(),
            -Vector3::x(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        assert!(matches!(
            cylinder.intersect_surface(&rotated_parameters).unwrap(),
            SurfaceSurfaceIntersection::Circles(_)
        ));
        let off_axis = Surface::torus(
            p(1, 0, 0),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        // Formerly an unsupported blocker: on x^2 + y^2 = 49/4 the distance
        // from the torus axis satisfies rho^2 = 53/4 - 2x; at the seam over
        // (7/2, 0) rho = 5/2, so (rho - 3)^2 + z^2 = 1 gives z = ±√3/2.
        let ends = atlas_piece_ends(cylinder.intersect_surface(&off_axis).unwrap());
        let z = (Real::from(3).sqrt().unwrap() / Real::from(2)).unwrap();
        assert!(atlas_has_end(&ends, &q(7, 2), &r(0), &z));
        assert!(atlas_has_end(&ends, &q(7, 2), &r(0), &-z));
        let transverse = Surface::torus(
            Point3::origin(),
            Vector3::x(),
            Vector3::z(),
            -Vector3::y(),
            r(3),
            r(1),
        )
        .unwrap();
        // Formerly an unsupported blocker: with w = |p|^2 the torus about -y is
        // (w + 8)^2 = 36(x^2 + z^2). At the seam over (7/2, 0), x^2 + z^2 = w,
        // so w = 16 and z = ±√15/2 (the root w = 4 has no real z).
        let ends = atlas_piece_ends(cylinder.intersect_surface(&transverse).unwrap());
        let z = (Real::from(15).sqrt().unwrap() / Real::from(2)).unwrap();
        assert!(atlas_has_end(&ends, &q(7, 2), &r(0), &z));
        assert!(atlas_has_end(&ends, &q(7, 2), &r(0), &-z));
    }

    /// Verify cone slants and torus latitudes through tangency and recover the displaced seam points.
    #[test]
    fn coaxial_cone_torus_intersections_retain_native_latitude_circles() {
        let quarter_pi = (Real::pi() / r(4)).unwrap();
        let cone = Surface::cone(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            quarter_pi.clone(),
        )
        .unwrap();
        let torus = Surface::torus(
            p(0, 0, 3),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curves(circles) = cone.intersect_surface(&torus).unwrap()
        else {
            panic!("a cone cutting both sides of a torus profile must retain two latitudes");
        };
        assert_eq!(circles.len(), 2);
        let half_sqrt_two = (r(2).sqrt().unwrap() / r(2)).unwrap();
        assert_points_equal(
            &circles[0].curve().start().unwrap(),
            &Point3::new(r(3) - &half_sqrt_two, Real::zero(), r(3) - &half_sqrt_two),
        );
        assert_points_equal(
            &circles[1].curve().start().unwrap(),
            &Point3::new(r(3) + &half_sqrt_two, Real::zero(), r(3) + &half_sqrt_two),
        );
        for circle in &circles {
            for parameter in [Real::zero(), q(4, 5), Real::pi()] {
                let spatial = circle.curve().evaluate_real(&parameter).unwrap();
                assert_points_equal(
                    &cone
                        .evaluate_real(
                            &circle
                                .first_pcurve()
                                .point_at(&Real::clone(&parameter).into())
                                .map(crate::geometry::represented_test_surface_parameter)
                                .unwrap(),
                        )
                        .unwrap(),
                    &spatial,
                );
                assert_points_equal(
                    &torus
                        .evaluate_real(
                            &circle
                                .second_pcurve()
                                .point_at(&Real::clone(&parameter).into())
                                .map(crate::geometry::represented_test_surface_parameter)
                                .unwrap(),
                        )
                        .unwrap(),
                    &spatial,
                );
            }
        }
        let SurfaceSurfaceIntersection::Curves(swapped) = torus.intersect_surface(&cone).unwrap()
        else {
            panic!("operand reversal must retain both cone/torus latitude circles");
        };
        let parameter = q(3, 7);
        let spatial = swapped[0].curve().evaluate_real(&parameter).unwrap();
        assert_points_equal(
            &torus
                .evaluate_real(
                    &swapped[0]
                        .first_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );
        assert_points_equal(
            &cone
                .evaluate_real(
                    &swapped[0]
                        .second_pcurve()
                        .point_at(&Real::clone(&parameter).into())
                        .map(crate::geometry::represented_test_surface_parameter)
                        .unwrap(),
                )
                .unwrap(),
            &spatial,
        );

        let tangent_center_height = r(3) - r(2).sqrt().unwrap();
        let tangent = Surface::torus(
            Point3::new(Real::zero(), Real::zero(), tangent_center_height),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curve(tangent_circle) =
            cone.intersect_surface(&tangent).unwrap()
        else {
            panic!("tangent cone/torus meridians must retain one latitude");
        };
        let tangent_coordinate = r(3) - &half_sqrt_two;
        assert_points_equal(
            &tangent_circle.curve().start().unwrap(),
            &Point3::new(tangent_coordinate.clone(), Real::zero(), tangent_coordinate),
        );
        let disjoint = Surface::torus(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        assert!(matches!(
            cone.intersect_surface(&disjoint).unwrap(),
            SurfaceSurfaceIntersection::None
        ));

        let mirrored = Surface::torus(
            p(0, 0, 3),
            Vector3::x(),
            -Vector3::y(),
            -Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        let SurfaceSurfaceIntersection::Curves(mirrored_circles) =
            cone.intersect_surface(&mirrored).unwrap()
        else {
            panic!("mirrored cone/torus frames must retain both pcurves");
        };
        for circle in mirrored_circles {
            let torus_pcurve = circle.second_pcurve().materialize().unwrap();
            assert_eq!(
                torus_pcurve
                    .curve()
                    .start()
                    .coordinates()
                    .expect("native fixture endpoint")
                    .x(),
                &Real::tau()
            );
            assert_eq!(
                torus_pcurve
                    .curve()
                    .end()
                    .coordinates()
                    .expect("native fixture endpoint")
                    .x(),
                &Real::zero()
            );
            let parameter = q(6, 7);
            assert_points_equal(
                &mirrored
                    .evaluate_real(
                        &circle
                            .second_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &circle.curve().evaluate_real(&parameter).unwrap(),
            );
        }

        let rotated_parameters = Surface::torus(
            p(0, 0, 3),
            Vector3::y(),
            -Vector3::x(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        assert!(matches!(
            cone.intersect_surface(&rotated_parameters).unwrap(),
            SurfaceSurfaceIntersection::Circles(_)
        ));
        let off_axis = Surface::torus(
            p(1, 0, 3),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(3),
            r(1),
        )
        .unwrap();
        // Formerly an unsupported blocker: on the torus seam theta = 0 about
        // (1, 0, 3), x^2 = z^2 gives 4 + c = 3 + s, so (4, 0, 4) and (3, 0, 3).
        let ends = atlas_piece_ends(cone.intersect_surface(&off_axis).unwrap());
        assert!(atlas_has_end(&ends, &r(4), &r(0), &r(4)));
        assert!(atlas_has_end(&ends, &r(3), &r(0), &r(3)));
        let transverse = Surface::torus(
            p(0, 0, 3),
            Vector3::x(),
            Vector3::z(),
            -Vector3::y(),
            r(3),
            r(1),
        )
        .unwrap();
        assert_eq!(
            cone.intersect_surface(&transverse).unwrap_err(),
            GeometryError::UnsupportedIntersection
        );
    }

    /// Check equatorial and tangent planes and distinguish spatial, charted and mirrored sphere intersections.
    #[test]
    fn plane_sphere_and_sphere_sphere_intersections_retain_exact_circles() {
        let sphere = Surface::sphere(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(2),
        )
        .unwrap();
        let equator = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        let SurfaceSurfaceIntersection::Curve(circle) = equator.intersect_surface(&sphere).unwrap()
        else {
            panic!("equatorial plane must retain a circle with both exact pcurves");
        };
        assert_eq!(circle.curve().kind(), Curve3Kind::CircleArc);
        assert_points_equal(&circle.curve().start().unwrap(), &p(2, 0, 0));
        assert_eq!(
            circle
                .first_pcurve()
                .materialize()
                .unwrap()
                .curve()
                .family(),
            CurveFamily2::CircularArc
        );
        assert_eq!(
            circle
                .second_pcurve()
                .materialize()
                .unwrap()
                .curve()
                .family(),
            CurveFamily2::Line
        );
        let SurfaceSurfaceIntersection::Curve(swapped) =
            sphere.intersect_surface(&equator).unwrap()
        else {
            panic!("operand reversal must retain the same exact sphere latitude");
        };
        assert_eq!(
            swapped
                .first_pcurve()
                .materialize()
                .unwrap()
                .curve()
                .family(),
            CurveFamily2::Line
        );
        assert_eq!(
            swapped
                .second_pcurve()
                .materialize()
                .unwrap()
                .curve()
                .family(),
            CurveFamily2::CircularArc
        );

        let tangent_plane = Surface::plane(p(0, 0, 2), Vector3::x(), Vector3::y()).unwrap();
        let SurfaceSurfaceIntersection::Point(point) =
            sphere.intersect_surface(&tangent_plane).unwrap()
        else {
            panic!("tangent plane must produce one point");
        };
        assert_points_equal(
            point
                .try_coordinates()
                .expect("represented analytic contact"),
            &p(0, 0, 2),
        );
        let disjoint_plane = Surface::plane(p(0, 0, 3), Vector3::x(), Vector3::y()).unwrap();
        assert!(matches!(
            sphere.intersect_surface(&disjoint_plane).unwrap(),
            SurfaceSurfaceIntersection::None
        ));

        let second =
            Surface::sphere(p(2, 0, 0), Vector3::x(), Vector3::y(), Vector3::z(), r(2)).unwrap();
        let SurfaceSurfaceIntersection::Circle(circle) = sphere.intersect_surface(&second).unwrap()
        else {
            panic!("overlapping spheres must produce a circle");
        };
        let point = circle.start().unwrap();
        assert_eq!(
            compare_reals(&point.x, &r(1), crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
        let first_radius_squared = Vector3::from(point.clone()).norm_squared();
        let second_radius_squared = (&point - &p(2, 0, 0)).norm_squared();
        assert_eq!(
            compare_reals(&first_radius_squared, &r(4), crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(&second_radius_squared, &r(4), crate::STRICT_PREDICATES).value(),
            Some(Ordering::Equal)
        );

        let axial_second =
            Surface::sphere(p(0, 0, 2), Vector3::x(), Vector3::y(), Vector3::z(), r(2)).unwrap();
        let SurfaceSurfaceIntersection::Curve(axial_circle) =
            sphere.intersect_surface(&axial_second).unwrap()
        else {
            panic!("authored-axis sphere centers must retain both latitude pcurves");
        };
        assert_points_equal(
            &axial_circle.curve().start().unwrap(),
            &Point3::new(r(3).sqrt().unwrap(), Real::zero(), Real::one()),
        );
        for parameter in [Real::zero(), Real::pi()] {
            let spatial = axial_circle.curve().evaluate_real(&parameter).unwrap();
            assert_points_equal(
                &sphere
                    .evaluate_real(
                        &axial_circle
                            .first_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &spatial,
            );
            assert_points_equal(
                &axial_second
                    .evaluate_real(
                        &axial_circle
                            .second_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &spatial,
            );
        }

        let mirrored_second =
            Surface::sphere(p(0, 0, 2), Vector3::x(), -Vector3::y(), -Vector3::z(), r(2)).unwrap();
        let SurfaceSurfaceIntersection::Curve(mirrored_circle) =
            sphere.intersect_surface(&mirrored_second).unwrap()
        else {
            panic!("mirrored sphere frames must retain reversed longitude");
        };
        let second_pcurve = mirrored_circle.second_pcurve().materialize().unwrap();
        assert_eq!(
            second_pcurve
                .curve()
                .start()
                .coordinates()
                .expect("native fixture endpoint")
                .x(),
            &Real::tau()
        );
        assert_eq!(
            second_pcurve
                .curve()
                .end()
                .coordinates()
                .expect("native fixture endpoint")
                .x(),
            &Real::zero()
        );
        for parameter in [Real::zero(), Real::pi()] {
            let spatial = mirrored_circle.curve().evaluate_real(&parameter).unwrap();
            assert_points_equal(
                &mirrored_second
                    .evaluate_real(
                        &mirrored_circle
                            .second_pcurve()
                            .point_at(&Real::clone(&parameter).into())
                            .map(crate::geometry::represented_test_surface_parameter)
                            .unwrap(),
                    )
                    .unwrap(),
                &spatial,
            );
        }

        let rotated_second =
            Surface::sphere(p(0, 0, 2), Vector3::y(), -Vector3::x(), Vector3::z(), r(2)).unwrap();
        assert!(matches!(
            sphere.intersect_surface(&rotated_second).unwrap(),
            SurfaceSurfaceIntersection::Circle(_)
        ));

        let tangent =
            Surface::sphere(p(4, 0, 0), Vector3::x(), Vector3::y(), Vector3::z(), r(2)).unwrap();
        let SurfaceSurfaceIntersection::Point(point) = sphere.intersect_surface(&tangent).unwrap()
        else {
            panic!("tangent spheres must produce one point");
        };
        assert_points_equal(
            point
                .try_coordinates()
                .expect("represented analytic contact"),
            &p(2, 0, 0),
        );
        assert!(matches!(
            sphere.intersect_surface(&sphere).unwrap(),
            SurfaceSurfaceIntersection::Coincident
        ));
    }

    /// Verify analytic positions and partials, singular normals at poles and apex, and out-of-domain rejection.
    #[test]
    fn analytic_surfaces_use_exact_domains_evaluation_and_partials() {
        let cylinder =
            Surface::cylinder(p(1, 2, 3), Vector3::x(), Vector3::y(), Vector3::z(), r(2)).unwrap();
        assert_eq!(cylinder.kind(), SurfaceKind::Cylinder);
        assert_points_equal(
            &cylinder.evaluate_real(&Point2::new(r(0), r(5))).unwrap(),
            &p(3, 2, 8),
        );
        let partials = cylinder
            .partials_at(&hypercurve::Point2::new(r(0), r(5)).into())
            .unwrap();
        assert_points_equal(
            &Point3::from(partials.u().try_coordinates().unwrap().clone()),
            &p(0, 2, 0),
        );
        assert_points_equal(
            &Point3::from(partials.v().try_coordinates().unwrap().clone()),
            &p(0, 0, 1),
        );

        let sphere = Surface::sphere(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(2),
        )
        .unwrap();
        assert_points_equal(
            &sphere.evaluate_real(&Point2::new(r(0), r(0))).unwrap(),
            &p(2, 0, 0),
        );
        let partials = sphere
            .partials_at(&hypercurve::Point2::new(r(0), r(0)).into())
            .unwrap();
        assert_points_equal(
            &Point3::from(partials.u().try_coordinates().unwrap().clone()),
            &p(0, 2, 0),
        );
        assert_points_equal(
            &Point3::from(partials.v().try_coordinates().unwrap().clone()),
            &p(0, 0, 2),
        );
        assert_points_equal(
            &Point3::from(
                sphere
                    .normal_at(&hypercurve::Point2::new(r(0), r(0)).into())
                    .unwrap()
                    .try_coordinates()
                    .unwrap()
                    .clone(),
            ),
            &p(1, 0, 0),
        );
        assert_eq!(
            sphere
                .normal_at(&hypercurve::Point2::new(r(0), (Real::pi() / r(2)).unwrap()).into())
                .unwrap_err(),
            GeometryError::SingularSurfaceParameter
        );
        assert_eq!(
            sphere
                .evaluate_real(&Point2::new(r(0), Real::pi()))
                .unwrap_err(),
            GeometryError::SurfaceParameterOutsideDomain
        );

        let cone = Surface::cone(
            p(1, 2, 3),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            (Real::pi() / r(4)).unwrap(),
        )
        .unwrap();
        assert_points_equal(
            &cone.evaluate_real(&Point2::new(r(7), r(0))).unwrap(),
            &p(1, 2, 3),
        );
        assert_eq!(
            cone.normal_at(&hypercurve::Point2::new(r(7), r(0)).into())
                .unwrap_err(),
            GeometryError::SingularSurfaceParameter
        );
        assert_eq!(
            cone.evaluate_real(&Point2::new(r(0), r(-1))).unwrap_err(),
            GeometryError::SurfaceParameterOutsideDomain
        );

        let torus = Surface::torus(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            r(4),
            r(1),
        )
        .unwrap();
        assert_points_equal(
            &torus.evaluate_real(&Point2::new(r(0), r(0))).unwrap(),
            &p(5, 0, 0),
        );
    }

    /// Reject a repeated cylinder basis vector, a zero sphere radius and equal torus radii.
    #[test]
    fn analytic_surface_constructors_reject_invalid_exact_geometry() {
        assert_eq!(
            Surface::cylinder(
                Point3::origin(),
                Vector3::x(),
                Vector3::x(),
                Vector3::z(),
                r(1),
            )
            .unwrap_err(),
            GeometryError::InvalidSurfaceFrame
        );
        assert_eq!(
            Surface::sphere(
                Point3::origin(),
                Vector3::x(),
                Vector3::y(),
                Vector3::z(),
                r(0),
            )
            .unwrap_err(),
            GeometryError::InvalidRadius
        );
        assert_eq!(
            Surface::torus(
                Point3::origin(),
                Vector3::x(),
                Vector3::y(),
                Vector3::z(),
                r(2),
                r(2),
            )
            .unwrap_err(),
            GeometryError::InvalidTorusRadii
        );
    }

    /// A failed plane-isometry test cannot decide an unresolved similarity comparison.
    #[test]
    fn conic_frame_retains_unresolved_scale_unless_the_plane_is_isometric() {
        let tiny: Real = "1e-2000".parse().unwrap();
        let first = (Real::pi() + &tiny + &tiny).exp().unwrap();
        let second = (Real::pi() + tiny).exp().unwrap();
        let gap = first - second;
        let half_pi = (Real::pi() / r(2)).unwrap();
        let circle = Curve3::circle_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            r(2),
            r(0),
            half_pi.clone(),
        )
        .unwrap();
        let ellipse = Curve3::ellipse_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            r(3),
            r(2),
            r(0),
            half_pi,
        )
        .unwrap();
        // The tiny displacement is confined to the unused normal. The
        // determinant sign is clear even though equality of scales is not.
        for factor in [1, 2] {
            let transform =
                Matrix4::affine_nonuniform_scale([r(factor), r(factor), r(factor) + &gap]);
            assert_eq!(
                affine_transform_orientation(&transform),
                Ok(Ordering::Greater)
            );
            let metric = TransformMetric::new(&transform);
            let failure = metric.scale().unwrap_err();
            assert!(matches!(failure, GeometryError::PredicateUnresolved { .. }));
            for (arc, scaled_x) in [(&circle, 4), (&ellipse, 6)] {
                let mut builder = crate::ModelBuilder::new();
                builder.curve(arc.clone()).unwrap();
                let model = builder.finish().unwrap();
                let archive = model.to_json().unwrap();
                let outcome = model.transformed(&transform);
                let provisional = hypercurve::provisional(|| model.transformed(&transform));
                assert_eq!(
                    provisional.certainty(),
                    hypercurve::CurveCertainty::Certified
                );
                let repeated = provisional.into_unverified();
                let cached = arc.transformed_with_metric(&metric);
                if factor == 1 {
                    let moved = outcome.unwrap();
                    assert_eq!(moved.to_json().unwrap(), archive);
                    assert_eq!(repeated.unwrap().to_json().unwrap(), archive);
                    let image = cached.unwrap();
                    assert_eq!(image.kind(), arc.kind());
                    assert_points_equal(&image.start().unwrap(), &arc.start().unwrap());
                    assert_points_equal(&image.end().unwrap(), &arc.end().unwrap());
                } else {
                    assert_eq!(outcome.unwrap_err(), failure);
                    assert_eq!(repeated.unwrap_err(), failure);
                    assert_eq!(cached.unwrap_err(), failure);
                }
                assert_eq!(metric.scale().unwrap_err(), failure);
                assert_eq!(model.to_json().unwrap(), archive);
                let restored =
                    crate::RawModel::from_json(&archive, &crate::ArchiveLimits::default())
                        .unwrap()
                        .validate()
                        .unwrap();
                let scaled = restored
                    .transformed(&Matrix4::affine_nonuniform_scale([r(2), r(2), r(2)]))
                    .unwrap();
                let start = scaled.curves().next().unwrap().geometry().start().unwrap();
                assert_points_equal(&start, &p(scaled_x, 0, 0));
            }
        }
    }

    /// Check quarter-turn endpoints, parameter identity across circle trims and rejection of a three-π sweep.
    #[test]
    fn named_circle_and_ellipse_arcs_retain_exact_angle_semantics() {
        let half_pi = (Real::pi() / r(2)).unwrap();
        let circle = Curve3::circle_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            r(2),
            Real::zero(),
            half_pi.clone(),
        )
        .unwrap();
        assert_eq!(circle.kind(), Curve3Kind::CircleArc);
        assert_points_equal(&circle.start().unwrap(), &p(2, 0, 0));
        assert_points_equal(&circle.end().unwrap(), &p(0, 2, 0));
        assert_points_equal(
            &Point3::from(
                circle
                    .derivative_at(&Real::zero().into(), 1)
                    .unwrap()
                    .try_coordinates()
                    .unwrap()
                    .clone(),
            ),
            &p(0, 2, 0),
        );
        let reversed = circle.reversed().unwrap();
        assert_points_equal(&reversed.start().unwrap(), &circle.end().unwrap());
        assert_points_equal(&reversed.end().unwrap(), &circle.start().unwrap());
        let split = (half_pi.clone() / r(2)).unwrap();
        let (left, right) = circle.split_at(&split).unwrap();
        assert!(left.shares_parameterization(&circle));
        assert!(right.shares_parameterization(&circle));
        assert!(left.has_certified_same_parameterization(&right));
        assert_points_equal(&left.end().unwrap(), &right.start().unwrap());
        let retained = circle.subcurve(&split, &half_pi).unwrap();
        assert!(retained.shares_parameterization(&circle));
        let independently_constructed = Curve3::circle_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            r(2),
            Real::zero(),
            (Real::pi() / r(2)).unwrap(),
        )
        .unwrap();
        assert!(circle.has_certified_same_parameterization(&independently_constructed));

        let ellipse = Curve3::ellipse_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            r(3),
            r(2),
            Real::zero(),
            half_pi,
        )
        .unwrap();
        assert_eq!(ellipse.kind(), Curve3Kind::EllipseArc);
        assert_points_equal(&ellipse.start().unwrap(), &p(3, 0, 0));
        assert_points_equal(&ellipse.end().unwrap(), &p(0, 2, 0));

        assert_eq!(
            Curve3::circle_arc(
                Point3::origin(),
                Vector3::x(),
                Vector3::y(),
                r(1),
                Real::zero(),
                r(3) * Real::pi(),
            )
            .unwrap_err(),
            GeometryError::InvalidArcSweep
        );
    }
}
