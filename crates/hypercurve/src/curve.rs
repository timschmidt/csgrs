//! Top-level exact curve carriers.

#[path = "polynomial_curve.rs"]
mod polynomial_curve;
/// The slab and root ordinal select one branch of a possibly reducible equation.
pub use polynomial_curve::PolynomialCurveBranch2;
/// A valid empty collection is possible when the equation has no zeros in the box.
pub use polynomial_curve::PolynomialCurveSet2;
#[cfg(feature = "svg")]
pub(crate) use polynomial_curve::PolynomialCurveSource2;
pub(crate) use polynomial_curve::{
    PolynomialLineSection2, PolynomialLineSections2, polynomial_is_zero,
};

#[path = "curve_evaluation.rs"]
pub(crate) mod curve_evaluation;

#[path = "curve_fidelity.rs"]
mod curve_fidelity;
#[path = "curve_injectivity.rs"]
mod curve_injectivity;
#[path = "curve_subdivision.rs"]
mod curve_subdivision;
/// Restricting a generated span preserves its original error bound.
pub use curve_fidelity::CurveParallelFidelity2;
/// The metric describes source fidelity separately from predicate certainty.
pub use curve_fidelity::CurveParallelFidelityMetric2;
/// Nonuniform scaling can change the distance to the source.
pub use curve_fidelity::CurveParallelFidelityTransform2;
pub(crate) use curve_fidelity::{
    ParallelFidelityConstruction2, ParallelFidelityEdit2, ParallelFidelityReceipt2,
    ParallelFidelitySource2, ParallelFidelityStep2,
};
#[path = "curve_vector.rs"]
mod curve_vector;
use crate::bezier_split::{CurveParameterDomain2, CurveParameterRange2};
use curve_subdivision::CurveSourceRange2;
pub(crate) use curve_subdivision::CurveSourceSpan2;

/// Publish selected cuts on their original charts or rebuild the incident chain.
#[path = "curve_corner_reconstruction.rs"]
mod curve_corner_reconstruction;
use curve_corner_reconstruction::corner_has_native_reconstruction;

/// Enumerate admissible contacts across the full authored trim domain.
#[path = "curve_corner_domain.rs"]
mod curve_corner_domain;

#[path = "curve_corner_cuts.rs"]
mod curve_corner_cuts;
#[path = "curve_fillet.rs"]
mod curve_fillet;
#[path = "curve_fillet_centers.rs"]
mod curve_fillet_centers;
pub(crate) use curve_corner_cuts::*;
/// A single radius may admit several centers or a continuous family.
pub use curve_fillet::CurveFillet2;
/// Point selection can retain several visits to the same position.
pub use curve_fillet::CurveFilletContact2;
pub(crate) use curve_fillet::{FilletConstraintBinding2, FilletContactChart2};
use curve_fillet::{FilletCornerSelection2, fillet_corner_from_center};
pub(crate) use curve_fillet_centers::*;

use crate::CurvePointData2;
use std::sync::Arc;
use std::sync::OnceLock;
use triomphe::Arc as Shared;

use hyperreal::RealSign;

use crate::arc_bezier::{
    circular_conic_provenance, rational_bezier_circular_arc, rational_quadratic_circular_arc,
};
use crate::policy::{
    PolicyEvaluationCache, resolve_cached_evaluation, resolve_certified_operation,
};
use crate::{
    Aabb2, BezierParallel2, BezierParameter2, BezierSubcurve2, CircularArc2, Classification,
    ContourPointLocation, CubicBezier2, CurveContext, CurveError, CurveOperation2, CurveOutcome,
    CurveParameter2, CurvePoint2, CurveRegionBoundaryLoop2, ExactCurveError, ExactCurveResult,
    LineSeg2, LineSide, NurbsCurve2, ParamRange, Point2, PolynomialSplineCurve2, QuadraticBezier2,
    RationalBezier2, RationalQuadraticBezier2, Real, Similarity2,
};
use crate::{BezierEndpoint, BezierParameterRange2};

/// Exact planar curve family.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub enum CurveFamily2 {
    /// Finite straight line segment.
    Line,
    /// Finite circular arc.
    CircularArc,
    /// Polynomial quadratic Bezier curve.
    QuadraticBezier,
    /// Polynomial cubic Bezier curve.
    CubicBezier,
    /// Rational quadratic Bezier/conic curve.
    RationalQuadraticBezier,
    /// General rational Bezier curve.
    RationalBezier,
    /// Polynomial B-spline curve.
    PolynomialBSpline,
    /// Rational B-spline/NURBS curve.
    Nurbs,
    /// Exact analytic parallel of a supported source curve.
    AnalyticParallel,
    /// Selected branch of an implicit bivariate polynomial.
    ImplicitPolynomial,
}

/// Exact derivative vector of a planar curve with respect to its public parameter.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveDerivative2 {
    /// Horizontal rate in the public parameter.
    dx: Real,
    /// Vertical rate in the public parameter.
    dy: Real,
    /// Structural evidence at construction time, before any subsequent refinement.
    zero_status: hyperreal::ZeroKnowledge,
}

/// Exact derivative vector of a curve at a general public parameter.
///
/// Coordinates are either represented reals or selected algebraic values kept
/// in the joint parameter/fiber source that produced them. Selected coordinates are
/// never rounded; [`Self::represented_coordinates`] is the narrower query for
/// callers that need two represented reals.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveVector2 {
    /// Shared selection or represented components used by both sign and coordinate
    /// queries.
    data: CurveVectorData2,
}

/// Keep the derivative in the field of its source until a consumer needs individual
/// coordinates.
#[derive(Clone, Debug, PartialEq)]
enum CurveVectorData2 {
    /// Both components already have scalar representations.
    Represented(
        /// Ordered Cartesian components of the derivative in the requested chart.
        CurveDerivative2,
    ),
    /// Both coordinates are rational images of one joint selected source.
    Joint(
        /// Point carrier used for its correlated coordinate images, interpreted here as
        /// a displacement.
        Box<CurvePoint2>,
    ),
    /// A selected-field vector times an exact positive chart factor.
    Selected {
        /// Two tangent components evaluated at the same selected parameter.
        vector: crate::BezierAlgebraicTangentVector2,
        /// Positive inverse chart width raised to the derivative order.
        chart_factor: Real,
    },
    /// A selected source velocity `v` times its parallel's speed ratio
    /// `1 - d cross(v, a) / |v|^3` at distance `d`, whose nonzero sign is
    /// certified at construction.
    SelectedParallel(
        /// Source derivatives and orientation proof retained for the nonzero parallel
        /// velocity.
        Box<SelectedParallelVector2>,
    ),
}

/// Evidence for a regular normal offset velocity without adjoining the speed radical to
/// the selected field.
#[derive(Clone, Debug, PartialEq)]
struct SelectedParallelVector2 {
    /// First derivative in the source chart, fixing the direction before offsetting.
    velocity: crate::BezierAlgebraicTangentVector2,
    /// Second derivative used with the velocity to compute signed curvature.
    acceleration: crate::BezierAlgebraicTangentVector2,
    /// Signed displacement along the unit left normal.
    distance: Real,
    /// Certified sign of the parallel speed ratio, distinguishing preserved and reversed
    /// orientation.
    ratio_sign: RealSign,
}

impl CurveVector2 {
    /// Returns the represented coordinates, when both are plain reals.
    pub fn represented_coordinates(&self) -> Option<(&Real, &Real)> {
        match &self.data {
            CurveVectorData2::Represented(derivative) => Some((derivative.dx(), derivative.dy())),
            CurveVectorData2::Joint(point) => point.coordinates().map(|p| (p.x(), p.y())),
            CurveVectorData2::Selected { .. } | CurveVectorData2::SelectedParallel(_) => None,
        }
    }

    /// Decides the exact sign of one coordinate.
    pub fn coordinate_sign(&self, axis: crate::Axis2) -> crate::ExactCurveResult<RealSign> {
        self.coordinate_sign_with_policy(axis, &crate::policy::principal_context())
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Classification, value)
            })
    }

    /// [`Self::coordinate_sign`] under an explicit predicate policy.
    pub(crate) fn coordinate_sign_with_policy(
        &self,
        axis: crate::Axis2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<RealSign>> {
        crate::policy::classify_result_with_work(|| {
            let use_x = axis == crate::Axis2::X;
            match &self.data {
                CurveVectorData2::Joint(point) => {
                    crate::bezier_offset::point_affine_form_order_to_real(
                        point,
                        &Real::from(i32::from(use_x)),
                        &Real::from(i32::from(!use_x)),
                        &Real::zero(),
                        policy,
                    )
                    .map(|order| order.map(curve_vector::order_sign))
                    .map_err(|cause| {
                        ExactCurveError::invalid_unattributed(
                            CurveOperation2::Classification,
                            cause,
                        )
                    })
                }
                CurveVectorData2::Represented(derivative) => {
                    let value = if use_x {
                        derivative.dx()
                    } else {
                        derivative.dy()
                    };
                    Ok(match crate::classify::real_sign(value, policy) {
                        Some(sign) => Classification::Decided(sign),
                        None => Classification::Uncertain(crate::UncertaintyReason::RealSign),
                    })
                }
                // The chart factor is a positive power of 1/width.
                CurveVectorData2::Selected { vector, .. } => {
                    vector.coordinate_sign(use_x, policy).map_err(|cause| {
                        ExactCurveError::invalid(
                            CurveOperation2::Evaluation,
                            CurveFamily2::RationalBezier,
                            cause,
                        )
                    })
                }
                CurveVectorData2::SelectedParallel(parallel) => Ok(parallel
                    .velocity
                    .coordinate_sign(use_x, policy)
                    .map_err(|cause| {
                        ExactCurveError::invalid(
                            CurveOperation2::Classification,
                            CurveFamily2::AnalyticParallel,
                            cause,
                        )
                    })?
                    .map(|sign| match (sign, parallel.ratio_sign) {
                        (RealSign::Zero, _) | (_, RealSign::Positive) => sign,
                        (RealSign::Positive, _) => RealSign::Negative,
                        (RealSign::Negative, _) => RealSign::Positive,
                    })),
            }
        })
    }

    /// Scales a selected source velocity into its parallel's derivative.
    /// A zero speed ratio is the exact zero derivative of a parallel cusp.
    /// Otherwise both source derivatives must fit in the retained proof box.
    fn selected_parallel(
        velocity: crate::BezierAlgebraicTangentVector2,
        acceleration: crate::BezierAlgebraicTangentVector2,
        distance: Real,
        ratio_sign: RealSign,
    ) -> Classification<Self> {
        crate::policy::classify_with_work(|| {
            if ratio_sign == RealSign::Zero {
                return Classification::Decided(Self::represented(CurveDerivative2::new(
                    Real::zero(),
                    Real::zero(),
                )));
            }
            crate::storage::boxed(SelectedParallelVector2 {
                velocity,
                acceleration,
                distance,
                ratio_sign,
            })
            .map(|data| Self {
                data: CurveVectorData2::SelectedParallel(data),
            })
        })
    }

    /// Retain the selected derivative in its original chart with unit scale.
    fn selected(vector: crate::BezierAlgebraicTangentVector2) -> Self {
        Self {
            data: CurveVectorData2::Selected {
                vector,
                chart_factor: Real::one(),
            },
        }
    }

    /// Store a pair of represented components without projecting a selected point.
    fn represented(derivative: CurveDerivative2) -> Self {
        Self {
            data: CurveVectorData2::Represented(derivative),
        }
    }
}

impl From<CurveDerivative2> for CurveVector2 {
    /// Wrap a Cartesian derivative without changing its scale or coordinate order.
    fn from(derivative: CurveDerivative2) -> Self {
        Self::represented(derivative)
    }
}

/// Select the incident span for point or derivative evaluation at a boundary.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum CurveParameterSide2 {
    /// At a spline joint require a common position and agreement through the requested derivative order.
    #[default]
    Automatic,
    /// Use the span immediately before an internal boundary.
    Left,
    /// Use the span immediately after an internal boundary.
    Right,
}

/// Whether a solved corner edit may extend incident carriers past the corner.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum CurveCornerMode2 {
    /// Keep both solved contacts strictly inside their incident curve domains.
    #[default]
    TrimOnly,
    /// Also retain exact solutions reached by extending either carrier past the corner.
    TrimOrExtend,
}

/// Exact reason that a supported corner solver produced no candidate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CurveCornerNoSolution2 {
    /// The radius or both chamfer setbacks are exactly zero.
    ZeroDesignValue,
    /// The incident tangents are parallel or coincident, so no finite fillet center exists.
    ParallelTangents,
    /// The exact radius-offset supports do not meet, so no tangent circle exists.
    NoTangentCircle,
    /// Every exact candidate lies outside the permitted trim domains.
    OutsideTrimDomain,
    /// No admissible candidate satisfies all supplied exact constraints.
    UnsatisfiedConstraints,
    /// Every candidate collapses the inserted corner carrier.
    DegenerateCandidate,
}

/// Complete exact solutions for one corner-edit request.
///
/// Candidate order is deterministic. Chamfers group trim/trim, trim/extension,
/// extension/trim, then extension/extension, with the incoming side first.
/// A zero setback keeps its junction and counts as a trim for ordering.
/// Each group preserves discovery order, including distinct source visits.
#[derive(Clone, Debug, PartialEq)]
pub enum CurveCornerSolutions2<T> {
    /// The supported exact system has no admissible solution.
    NoSolution(
        /// Geometric exclusion established by the solver for these constraints.
        CurveCornerNoSolution2,
    ),
    /// Exactly one admissible solution exists.
    Unique(
        /// The sole candidate left after applying the contact domains.
        T,
    ),
    /// More than one exact solution exists and the caller must select one.
    Multiple(
        /// All surviving candidates in solver order, before caller selection.
        Vec<T>,
    ),
}

impl<T> CurveCornerSolutions2<T> {
    /// Borrows the finite exact candidates in deterministic order.
    pub fn solutions(&self) -> &[T] {
        match self {
            Self::NoSolution(_) => &[],
            Self::Unique(candidate) => std::slice::from_ref(candidate),
            Self::Multiple(candidates) => candidates,
        }
    }

    /// Takes the finite exact candidates in deterministic order.
    /// A unique candidate needs a new vector. Use [`Self::solutions`]
    /// to inspect the candidates without allocating.
    pub fn into_solutions(self) -> Vec<T> {
        match self {
            Self::NoSolution(_) => Vec::new(),
            Self::Unique(candidate) => vec![candidate],
            Self::Multiple(candidates) => candidates,
        }
    }

    /// Consume a solve without allocating a temporary list for the unique
    /// case. Callers that distinguish exclusions must read the reason first.
    fn into_candidate_iter(self) -> impl Iterator<Item = T> {
        let (one, many) = match self {
            Self::NoSolution(_) => (None, Vec::new()),
            Self::Unique(value) => (Some(value), Vec::new()),
            Self::Multiple(values) => (None, values),
        };
        one.into_iter().chain(many)
    }

    /// Returns the number of exact candidates.
    pub fn candidate_count(&self) -> usize {
        match self {
            Self::NoSolution(_) => 0,
            Self::Unique(_) => 1,
            Self::Multiple(candidates) => candidates.len(),
        }
    }

    /// Returns the no-solution reason, when no candidate exists.
    pub const fn no_solution_reason(&self) -> Option<CurveCornerNoSolution2> {
        match self {
            Self::NoSolution(reason) => Some(*reason),
            Self::Unique(_) | Self::Multiple(_) => None,
        }
    }
}

impl CurveDerivative2 {
    /// Retain both components and classify the vector at construction.
    /// Two stored rationals need only their signs, with no allocation.
    /// Symbolic inputs can allocate while forming the squared norm and
    /// may leave the zero status unknown. No scalar refinement is requested.
    pub fn new(dx: Real, dy: Real) -> Self {
        let zero_status = crate::facts::vector_zero_status(&dx, &dy);
        Self {
            dx,
            dy,
            zero_status,
        }
    }

    /// Returns the derivative x component.
    pub const fn dx(&self) -> &Real {
        &self.dx
    }

    /// Returns the derivative y component.
    pub const fn dy(&self) -> &Real {
        &self.dy
    }

    /// Return the stored zero evidence. A proved nonzero
    /// component also certifies a nonzero vector when the norm is unresolved.
    pub const fn zero_status(&self) -> hyperreal::ZeroKnowledge {
        self.zero_status
    }

    /// Scales this derivative by an exact parameter-chain factor.
    pub fn scaled(&self, factor: &Real) -> Self {
        Self::new(&self.dx * factor, &self.dy * factor)
    }
}

/// Geometry carried by a top-level exact planar curve.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq)]
pub enum CurveGeometry2 {
    /// Finite straight line segment.
    Line(
        /// Ordered endpoints, with affine interpolation on the unit interval.
        LineSeg2,
    ),
    /// Finite circular arc.
    CircularArc(
        /// Circle support, sweep endpoints and traversal sense.
        CircularArc2,
    ),
    /// Polynomial quadratic Bezier curve.
    QuadraticBezier(
        /// Three polynomial controls in traversal order.
        QuadraticBezier2,
    ),
    /// Polynomial cubic Bezier curve.
    CubicBezier(
        /// Four polynomial controls in traversal order.
        CubicBezier2,
    ),
    /// Rational quadratic Bezier/conic curve.
    RationalQuadraticBezier(
        /// Weighted conic controls with any retained support evidence.
        RationalQuadraticBezier2,
    ),
    /// General rational Bezier curve.
    RationalBezier(
        /// Finite rational control sequence with its denominator data.
        RationalBezier2,
    ),
    /// Polynomial B-spline curve.
    PolynomialBSpline(
        /// Polynomial controls and the authored knot chart.
        PolynomialSplineCurve2,
    ),
    /// Rational B-spline/NURBS curve.
    Nurbs(
        /// Weighted spline with its native knot domain and periodicity.
        NurbsCurve2,
    ),
}

/// Immutable curve definition and reusable evidence shared by clones of the curve.
#[derive(Debug)]
struct CurveData2 {
    /// Authoritative support, including its branch or restriction when needed.
    carrier: CurveCarrier2,
    /// Parameter and image correspondence carried by native curves.
    lineage: Option<CurveParameterLineage2>,
    /// Lazily constructed domain for carriers without a stored parameter range.
    parameter_domain: OnceLock<crate::CurveParameterRange2>,
    /// Policy-qualified promotion to spans with their original parameter intervals.
    native_bezier_fragments: PolicyEvaluationCache<Vec<NativeBezierFragment2>>,
    /// Rational evaluators in native span order for callers that need rational form.
    rational_evaluators: PolicyEvaluationCache<Vec<RationalBezier2>>,
    /// Shared conservative enclosure for strict bounds queries.
    bounds: PolicyEvaluationCache<Aabb2>,
}

impl CurveData2 {
    /// Start with empty caches for this particular carrier and lineage.
    /// A changed traversal or image cannot inherit a previous curve's
    /// domain, evaluators or bounds.
    fn new(carrier: CurveCarrier2, lineage: Option<CurveParameterLineage2>) -> Self {
        Self {
            carrier,
            lineage,
            parameter_domain: OnceLock::new(),
            native_bezier_fragments: PolicyEvaluationCache::new(),
            rational_evaluators: PolicyEvaluationCache::new(),
            bounds: PolicyEvaluationCache::new(),
        }
    }
}

/// Definition used to evaluate and restrict a curve without losing its selected image.
#[derive(Debug, PartialEq)]
enum CurveCarrier2 {
    /// Direct native line, arc, Bézier or spline geometry.
    Native(
        /// Native controls and their parameterization.
        CurveGeometry2,
    ),
    /// A boundary fragment with its construction and trim evidence.
    Restricted(
        /// Shared fragment and its endpoint witnesses.
        Shared<CurveRestrictedCarrier2>,
    ),
    /// A finite interval in the original authored chart.
    SourceRange(
        /// Native source, parameter range, endpoints and traversal.
        Box<CurveSourceRange2>,
    ),
    /// A selected polynomial branch with its chart and domain.
    Polynomial(
        /// Defining branch and its retained image data.
        Box<PolynomialCurveBranch2>,
    ),
}

/// A retained piece and its two independent strict projection slots.
/// Points hold this same owner and select one slot by traversal direction.
/// The fragment has no reference back to its enclosing curve.
#[derive(Debug)]
pub(crate) struct CurveRestrictedCarrier2 {
    /// Shared definition used for equality and subsequent operations.
    pub(crate) fragment: crate::BezierSplitFragment2,
    /// Strict start and end projections. Chords and selected fibers already
    /// store their own point pair and bypass these slots.
    pub(crate) resolved: [OnceLock<CurvePoint2>; 2],
}

impl CurveRestrictedCarrier2 {
    /// Reserve the fragment and both slots together before exposing a curve
    /// or a detached endpoint. No coordinate projection runs here.
    pub(crate) fn share(fragment: crate::BezierSplitFragment2) -> crate::CurveResult<Shared<Self>> {
        crate::storage::share(Self {
            fragment,
            resolved: [OnceLock::new(), OnceLock::new()],
        })
    }
}

impl PartialEq for CurveRestrictedCarrier2 {
    /// Compare the defining fragment independently of any cached projections.
    fn eq(&self, other: &Self) -> bool {
        std::ptr::eq(self, other) || self.fragment == other.fragment
    }
}

/// Affine correspondence from a native curve's parameter domain into its original
/// chart, with the geometric transform and any required source-fidelity replay.
#[derive(Clone, Debug)]
struct CurveParameterLineage2 {
    /// Shared original domain and reusable proofs about its image.
    root: Shared<CurveParameterLineageRoot2>,
    /// Images of the current native domain's endpoints in the root chart, in traversal order.
    range: ParamRange,
    /// One composed image map; sharing a parameter source alone does not
    /// certify coincidence after transporting its geometry.
    image_transform: Option<Shared<Similarity2>>,
    /// Latest retained edit for replay of an inherited normal-parallel fidelity receipt.
    fidelity_replay: Option<Shared<ParallelFidelityStep2>>,
}

/// Root of a shared native chart through span publication and further curve operations.
#[derive(Debug)]
struct CurveParameterLineageRoot2 {
    /// Parameter interval of the original native geometry.
    domain: ParamRange,
    /// Positive injectivity certificate for the full root interval, when proved.
    image_is_injective: OnceLock<bool>,
    /// Optional source-fidelity receipt retained by a native image of a parallel.
    parallel_fidelity: Option<Shared<ParallelFidelityReceipt2>>,
}

impl CurveParameterLineageRoot2 {
    /// Start a native chart at the support's own parameter interval.
    fn for_geometry(geometry: &CurveGeometry2) -> Self {
        Self {
            domain: geometry_parameter_range(geometry),
            image_is_injective: OnceLock::new(),
            parallel_fidelity: None,
        }
    }
}

impl CurveParameterLineage2 {
    /// Start with the identity chart and empty proof and replay state.
    fn new(root: Shared<CurveParameterLineageRoot2>) -> Self {
        Self {
            range: root.domain.clone(),
            root,
            image_transform: None,
            fidelity_replay: None,
        }
    }

    /// Swap root endpoints and append a reversal when the source carries a fidelity receipt.
    fn reversed(&self) -> crate::CurveResult<Self> {
        Ok(Self {
            root: Shared::clone(&self.root),
            range: ParamRange::new(self.range.end().clone(), self.range.start().clone()),
            image_transform: self.image_transform.clone(),
            fidelity_replay: self.record_fidelity_edit(|| ParallelFidelityEdit2::Reversal)?,
        })
    }

    /// Compose the image similarity while retaining the same root parameter interval.
    /// Reserve one shared map for the composed image. Refusal leaves the
    /// original chart and any previously certified image unchanged.
    fn transformed(&self, transform: &Similarity2) -> crate::CurveResult<Self> {
        Ok(Self {
            root: Shared::clone(&self.root),
            range: self.range.clone(),
            fidelity_replay: self
                .record_fidelity_edit(|| ParallelFidelityEdit2::Similarity(transform.clone()))?,
            image_transform: Some(crate::storage::share(
                self.image_transform
                    .as_ref()
                    .map_or_else(|| transform.clone(), |previous| previous.then(transform)),
            )?),
        })
    }
}

/// Immutable top-level exact planar curve.
///
/// Clones share the exact carrier and its retained calculations. Operations
/// borrow this value directly, preserving the same caches and certificates.
/// Use `Curve2::try_from(span)?` for a native line, arc, Bézier or spline.
/// The original parameter chart and the curve each need a shared owner.
/// Refusal of either returns [`CurveError::StorageUnavailable`]. Cloning
/// an existing curve shares those owners. Rewrapping its bare geometry
/// starts a fresh chart and drops any curve-level fidelity receipt.
/// To preserve a decomposed span’s source chart, use
/// [`NativeBezierFragment2::into_curve`].
///
/// For scalar point and derivative queries on native splines, including
/// wrapped queries, the parameter cancellation rules of [`PolynomialSplineCurve2`]
/// and [`NurbsCurve2`] apply. On an authored [restriction](Self::restrict_source)
/// of any family, a held stop on a query scalar without rational storage
/// also covers range checks and stored endpoint hits. Keep the signal set
/// through return and clear it before retrying. Inspect the scalar cause of
/// [`ExactCurveError::Invalid`] for `hyperreal::Problem::Cancelled`.
#[derive(Clone, Debug)]
pub struct Curve2 {
    /// Shared carrier, parameter lineage and reusable calculations. Clones
    /// retain one strong owner each. There are no weak curve handles.
    data: Shared<CurveData2>,
}

carrier_traits!(Curve2 { data });

/// Ordered connected sequence of exact curves.
#[derive(Clone, Debug)]
pub struct CurvePath2 {
    /// Share the ordered curves, junction proofs and policy-sensitive path calculations
    /// across clones. No weak references are needed.
    data: Shared<CurvePathData2>,
}

/// Orientation of a certified simple closed planar path.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CurveLoopOrientation2 {
    /// The bounded interior lies on the traversal's left.
    Counterclockwise,
    /// The bounded interior lies on the traversal's right.
    Clockwise,
}

/// Immutable path contents with separate evidence for internal joins and the optional
/// closing seam.
#[derive(Debug)]
struct CurvePathData2 {
    /// Traversal order used for endpoint adjacency and concatenation of native spans.
    curves: Vec<Curve2>,
    /// Policy that established successive endpoint matches, if available for replay.
    connectivity_policy: Option<CurveContext>,
    /// Policy that established the final-to-initial match when closure was certified.
    closure_policy: Option<CurveContext>,
    /// Complete concatenation of promoted spans retained for compatible callers.
    native_bezier_fragments: PolicyEvaluationCache<Vec<NativeBezierFragment2>>,
    /// Reusable arrangement input after validating the path as a closed boundary.
    boundary_loop: PolicyEvaluationCache<CurveRegionBoundaryLoop2>,
    /// Enclosure of the entire path with the qualification used to compute it.
    bounds: PolicyEvaluationCache<Aabb2>,
}

/// Exact affine chart from a support parameter to its public curve parameter.
///
/// The endpoints are the images of local zero and one. Native span charts
/// ascend; a reversed retained span can have a descending chart.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveSpanRange2 {
    /// Authored parameter at local zero.
    start: Real,
    /// Authored parameter at local one.
    end: Real,
}

/// Exact native Bezier/conic fragment and its public parameter interval.
#[derive(Clone, Debug)]
pub struct NativeBezierFragment2 {
    /// Exact polynomial or rational piece evaluated in a local unit chart.
    curve: BezierSubcurve2,
    /// Public parameter images of the piece's two ends in traversal order.
    span_range: CurveSpanRange2,
    /// Source identity and chart correspondence used to recognize related restrictions.
    lineage: CurveParameterLineage2,
}

impl PartialEq for NativeBezierFragment2 {
    /// Compare span geometry and public chart independently of the proof used to obtain
    /// them.
    fn eq(&self, other: &Self) -> bool {
        self.curve == other.curve && self.span_range == other.span_range
    }
}

impl CurveGeometry2 {
    /// Borrows a circle already established for a native rational Bézier chart.
    /// The center and squared radius alone certify support, while tangent contacts
    /// require separate construction evidence.
    pub(crate) fn retained_bezier_circle(
        &self,
    ) -> Option<&triomphe::Arc<crate::rational_bezier::RationalQuadraticCircle2>> {
        match self {
            Self::RationalQuadraticBezier(curve) => curve.retained_circular_conic(),
            Self::RationalBezier(curve) => curve.retained_circular_conic(),
            _ => None,
        }
    }

    /// Wraps one authored Bézier span without converting its controls.
    pub(crate) fn from_bezier(curve: BezierSubcurve2) -> Self {
        match curve {
            BezierSubcurve2::Quadratic(curve) => Self::QuadraticBezier(curve),
            BezierSubcurve2::Cubic(curve) => Self::CubicBezier(curve),
            BezierSubcurve2::RationalQuadratic(curve) => Self::RationalQuadraticBezier(curve),
            BezierSubcurve2::Rational(curve) => Self::RationalBezier(curve),
        }
    }

    /// Recover the native chart for a materialized boundary piece.
    /// Both published curves and temporary pair operands must preserve
    /// any retained tangent contacts and the exact endpoint representations.
    pub(crate) fn from_materialized(curve: BezierSubcurve2) -> Self {
        // Region topology carries straight pieces as degree-elevated
        // quadratics. With a midpoint control the quadratic chart is the
        // line's own chart, so the line is the faithful public curve.
        // Parallel-tangency evidence lives on the quadratic; keep it there.
        if let crate::BezierSubcurve2::Quadratic(quadratic) = &curve
            && quadratic.retained_parallel_line_tangent_contacts().is_empty()
            && quadratic.retained_exact_line_image().is_some()
            && [
                Real::from(2_i8) * quadratic.control().x()
                    - quadratic.start().x()
                    - quadratic.end().x(),
                Real::from(2_i8) * quadratic.control().y()
                    - quadratic.start().y()
                    - quadratic.end().y(),
            ]
            .iter()
            .all(|offset| offset.zero_status() == hyperreal::ZeroKnowledge::Zero)
            // The fragment's own endpoints are the loop's shared vertex
            // representations; a cached image may hold equal copies.
            && let Some(image) = quadratic.retained_exact_line_image()
            && let Ok(line) = image.with_endpoint_representations(
                quadratic.start().clone(),
                quadratic.end().clone(),
            )
        {
            return Self::Line(line);
        }
        Self::from_bezier(curve)
    }

    /// Returns this geometry's curve family.
    pub const fn family(&self) -> CurveFamily2 {
        match self {
            Self::Line(_) => CurveFamily2::Line,
            Self::CircularArc(_) => CurveFamily2::CircularArc,
            Self::QuadraticBezier(_) => CurveFamily2::QuadraticBezier,
            Self::CubicBezier(_) => CurveFamily2::CubicBezier,
            Self::RationalQuadraticBezier(_) => CurveFamily2::RationalQuadraticBezier,
            Self::RationalBezier(_) => CurveFamily2::RationalBezier,
            Self::PolynomialBSpline(_) => CurveFamily2::PolynomialBSpline,
            Self::Nurbs(_) => CurveFamily2::Nurbs,
        }
    }

    /// Returns the exact start point.
    pub fn start(&self) -> &Point2 {
        match self {
            Self::Line(curve) => curve.start(),
            Self::CircularArc(curve) => curve.start(),
            Self::QuadraticBezier(curve) => curve.start(),
            Self::CubicBezier(curve) => curve.start(),
            Self::RationalQuadraticBezier(curve) => curve.start(),
            Self::RationalBezier(curve) => curve.start(),
            Self::PolynomialBSpline(curve) => curve.start(),
            Self::Nurbs(curve) => curve.start(),
        }
    }

    /// Returns the exact end point.
    pub fn end(&self) -> &Point2 {
        match self {
            Self::Line(curve) => curve.end(),
            Self::CircularArc(curve) => curve.end(),
            Self::QuadraticBezier(curve) => curve.end(),
            Self::CubicBezier(curve) => curve.end(),
            Self::RationalQuadraticBezier(curve) => curve.end(),
            Self::RationalBezier(curve) => curve.end(),
            Self::PolynomialBSpline(curve) => curve.end(),
            Self::Nurbs(curve) => curve.end(),
        }
    }
}

impl Curve2 {
    /// Install a validated spline without changing its validation receipt.
    /// A refused chart or carrier blocks construction for that spline family.
    fn wrap_spline(outcome: CurveOutcome<CurveGeometry2>) -> ExactCurveResult<CurveOutcome<Self>> {
        let family = outcome.value.family();
        Self::try_from(outcome.value)
            .map(|curve| CurveOutcome::new(curve, outcome.certainty))
            .map_err(|cause| ExactCurveError::invalid(CurveOperation2::Construction, family, cause))
    }

    /// Construct the finite segment traversed from `start` to `end`. The chord
    /// retains both point definitions, including selected intersections and
    /// corner constructions whose coordinates have no standalone representation.
    ///
    /// This chord uses point-ordered parameters for restriction, even when
    /// both endpoints have coordinates. For a native line with an affine
    /// scalar chart, wrap a [`LineSeg2`] instead.
    ///
    /// ```
    /// use hypercurve::{Curve2, CurveParameterRange2, LineSeg2, Point2, Real};
    ///
    /// let line = LineSeg2::try_new(Point2::from_values(0, 0), Point2::from_values(4, 0))?;
    /// let half = (Real::one() / Real::from(2))?;
    /// let range = CurveParameterRange2::try_new(half.into(), Real::one().into())?;
    /// let right = Curve2::try_from(line)?.restrict_source(range)?;
    /// assert_eq!(right.start().coordinates(), Some(&Point2::from_values(2, 0)));
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    ///
    /// The active predicate context must establish a strictly ordered coordinate
    /// for the two endpoints. Coincident endpoints are invalid. An unresolved
    /// construction returns a typed blocker. Refused storage for the chord,
    /// its retained fragment or the curve returns a construction blocker
    /// with [`crate::UncertaintyReason::StorageUnavailable`]. Scalar arithmetic has
    /// separate allocation requirements. The default context is strict.
    /// An enclosing [`crate::evaluate_under`] records any provisional decision.
    pub fn try_line(start: CurvePoint2, end: CurvePoint2) -> crate::ExactCurveResult<Self> {
        Self::try_line_with_policy(start, end, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Construction,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
            })
    }

    /// [`Self::try_line`] under an explicit predicate policy.
    pub(crate) fn try_line_with_policy(
        start: CurvePoint2,
        end: CurvePoint2,
        policy: &CurveContext,
    ) -> crate::CurveResult<Classification<Self>> {
        let fragment = decided!(
            crate::BezierAlgebraicChord2::try_new(start, end, policy)?,
            Ok
        );
        Self::try_from(fragment).map(Classification::Decided)
    }

    /// Constructs an exact analytic Bezier parallel on a finite oriented
    /// source-parameter range.
    ///
    /// The range may extend beyond the authored unit chart. Source poles are
    /// excluded at every distance; zero distance permits stationary or constant
    /// sources without requiring a normal. Source singularities are forbidden
    /// on a nonzero-distance range. Parallel cusps may be range endpoints, where
    /// later arrangement splitting owns the vertex, but may not remain in the
    /// open interior. The curve retains the procedural parallel; no fitted
    /// Bezier or sampled endpoint is introduced. A refused carrier or endpoint
    /// projection slot blocks construction before any lazy projection is attempted.
    pub fn try_analytic_parallel(
        parallel: crate::BezierParallel2,
        range: crate::BezierParameterRange2,
    ) -> crate::ExactCurveResult<Self> {
        Self::try_analytic_parallel_with_policy(
            parallel,
            range,
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid_unattributed(
                crate::CurveOperation2::Construction,
                cause,
            )
        })
        .and_then(|value| {
            crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
        })
    }

    /// [`Self::try_analytic_parallel`] under an explicit predicate policy.
    pub(crate) fn try_analytic_parallel_with_policy(
        parallel: crate::BezierParallel2,
        range: crate::BezierParameterRange2,
        policy: &CurveContext,
    ) -> crate::CurveResult<Classification<Self>> {
        let fragment = decided!(
            crate::BezierParallelFragment2::try_new(parallel, range, policy)?,
            Ok
        );
        Self::try_from(fragment).map(Classification::Decided)
    }

    /// Construct a polynomial B-spline on its active knot interval.
    /// A refused chart or curve blocks construction with
    /// [`crate::UncertaintyReason::StorageUnavailable`].
    pub fn try_polynomial_bspline(
        degree: usize,
        control_points: Vec<Point2>,
        knots: Vec<Real>,
    ) -> crate::ExactCurveResult<Self> {
        Self::try_polynomial_bspline_with_policy(
            degree,
            control_points,
            knots,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::try_polynomial_bspline`] under an explicit predicate policy.
    pub(crate) fn try_polynomial_bspline_with_policy(
        degree: usize,
        control_points: Vec<Point2>,
        knots: Vec<Real>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        PolynomialSplineCurve2::try_new_with_policy(degree, control_points, knots, policy)
            .and_then(|outcome| Self::wrap_spline(outcome.map(CurveGeometry2::PolynomialBSpline)))
    }

    /// Construct a nonperiodic NURBS from affine controls and expanded knots.
    /// See [`NurbsCurve2::try_new`] for the active domain and weight checks.
    /// Construction is strict by default. An enclosing [`crate::provisional`]
    /// scope records any approximate decision needed for validation.
    /// Refused chart or curve storage blocks construction.
    pub fn try_nurbs(
        degree: usize,
        control_points: Vec<Point2>,
        weights: Vec<Real>,
        knots: Vec<Real>,
    ) -> crate::ExactCurveResult<Self> {
        Self::try_nurbs_with_policy(
            degree,
            control_points,
            weights,
            knots,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::try_nurbs`] under an explicit predicate policy.
    pub(crate) fn try_nurbs_with_policy(
        degree: usize,
        control_points: Vec<Point2>,
        weights: Vec<Real>,
        knots: Vec<Real>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        NurbsCurve2::try_new_with_policy(degree, control_points, weights, knots, policy)
            .and_then(|outcome| Self::wrap_spline(outcome.map(CurveGeometry2::Nurbs)))
    }

    /// Validate one period of a polynomial B-spline and retain its knot
    /// chart. Refused chart or curve storage blocks construction.
    pub fn try_periodic_polynomial_bspline(
        degree: usize,
        control_points: Vec<Point2>,
        period_knots: Vec<Real>,
    ) -> crate::ExactCurveResult<Self> {
        Self::try_periodic_polynomial_bspline_with_policy(
            degree,
            control_points,
            period_knots,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::try_periodic_polynomial_bspline`] under an explicit predicate policy.
    pub(crate) fn try_periodic_polynomial_bspline_with_policy(
        degree: usize,
        control_points: Vec<Point2>,
        period_knots: Vec<Real>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        PolynomialSplineCurve2::try_new_periodic_with_policy(
            degree,
            control_points,
            period_knots,
            policy,
        )
        .and_then(|outcome| Self::wrap_spline(outcome.map(CurveGeometry2::PolynomialBSpline)))
    }

    /// Validate one period of a NURBS and retain its weighted controls.
    /// Refused chart or curve storage blocks construction.
    pub fn try_periodic_nurbs(
        degree: usize,
        control_points: Vec<Point2>,
        weights: Vec<Real>,
        period_knots: Vec<Real>,
    ) -> crate::ExactCurveResult<Self> {
        Self::try_periodic_nurbs_with_policy(
            degree,
            control_points,
            weights,
            period_knots,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::try_periodic_nurbs`] under an explicit predicate policy.
    pub(crate) fn try_periodic_nurbs_with_policy(
        degree: usize,
        control_points: Vec<Point2>,
        weights: Vec<Real>,
        period_knots: Vec<Real>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        NurbsCurve2::try_new_periodic_with_policy(
            degree,
            control_points,
            weights,
            period_knots,
            policy,
        )
        .and_then(|outcome| Self::wrap_spline(outcome.map(CurveGeometry2::Nurbs)))
    }

    /// Returns a directly stored native representation of this curve image.
    ///
    /// Selected domains and analytic images remain exact when this view is
    /// absent. General operations use the retained carrier and domain directly.
    pub fn geometry(&self) -> Option<&CurveGeometry2> {
        match &self.data.carrier {
            CurveCarrier2::Native(geometry) => Some(geometry),
            CurveCarrier2::Restricted(_)
            | CurveCarrier2::SourceRange(_)
            | CurveCarrier2::Polynomial(_) => None,
        }
    }

    /// Returns the curve family, including generated analytic parallels.
    pub fn family(&self) -> CurveFamily2 {
        if self.polynomial_branch().is_some() {
            return CurveFamily2::ImplicitPolynomial;
        }
        if let Some(range) = self.source_range() {
            return range.source.family();
        }
        if let Some(geometry) = self.geometry() {
            return geometry.family();
        }
        Self::retained_family(self.retained_fragment().expect("every curve has a carrier"))
    }

    /// Determine a retained fragment's family without allocating a curve.
    /// A selected fiber uses its underlying rational or analytic support.
    pub(crate) fn retained_family(fragment: &crate::BezierSplitFragment2) -> CurveFamily2 {
        match fragment {
            crate::BezierSplitFragment2::Materialized { curve, .. }
            | crate::BezierSplitFragment2::RetainedBezier {
                source_curve: curve,
                ..
            } => crate::curve_support::subcurve_family(curve),
            crate::BezierSplitFragment2::AnalyticParallel(_) => CurveFamily2::AnalyticParallel,
            crate::BezierSplitFragment2::Polynomial(_) => CurveFamily2::ImplicitPolynomial,
            crate::BezierSplitFragment2::AlgebraicChord(_) => CurveFamily2::Line,
            crate::BezierSplitFragment2::AlgebraicCuspSemicircle(_) => CurveFamily2::CircularArc,
            crate::BezierSplitFragment2::SelectedFiber(fragment) => {
                if fragment.rational_curve().is_some() {
                    CurveFamily2::RationalBezier
                } else {
                    CurveFamily2::AnalyticParallel
                }
            }
        }
    }

    /// Returns the exact start point without reconstructing selected coordinates.
    pub fn start(&self) -> CurvePoint2 {
        self.endpoint(true)
    }

    /// Returns the exact end point without reconstructing selected coordinates.
    pub fn end(&self) -> CurvePoint2 {
        self.endpoint(false)
    }

    /// Select the endpoint in traversal order, reusing stored points or a shared fragment reference.
    fn endpoint(&self, start: bool) -> CurvePoint2 {
        if let Some(branch) = self.polynomial_branch() {
            return branch.endpoint(start);
        }
        if let Some(range) = self.source_range() {
            return range.endpoints[usize::from(start == range.reversed)].clone();
        }
        if let Some(geometry) = self.geometry() {
            return CurvePoint2::from(
                if start {
                    geometry.start()
                } else {
                    geometry.end()
                }
                .clone(),
            );
        }
        match self.retained_fragment().expect("every curve has a carrier") {
            crate::BezierSplitFragment2::AlgebraicChord(chord) => {
                if start { chord.start() } else { chord.end() }.clone()
            }
            crate::BezierSplitFragment2::SelectedFiber(fragment) => if start {
                fragment.start_point()
            } else {
                fragment.end_point()
            }
            .clone(),
            _ => {
                let CurveCarrier2::Restricted(carrier) = &self.data.carrier else {
                    unreachable!("native endpoints handled above")
                };
                CurvePoint2::from_endpoint(carrier.clone(), start)
            }
        }
    }

    /// Borrow the fragment of a restricted carrier. Authored ranges keep a separate source witness.
    pub(crate) fn retained_fragment(&self) -> Option<&crate::BezierSplitFragment2> {
        match &self.data.carrier {
            CurveCarrier2::Native(_)
            | CurveCarrier2::SourceRange(_)
            | CurveCarrier2::Polynomial(_) => None,
            CurveCarrier2::Restricted(carrier) => Some(&carrier.fragment),
        }
    }

    /// Keep a polynomial branch or materialized subcurve in its native representation.
    /// A midpoint quadratic with a proved line image may reuse that line when
    /// the endpoint representations transfer and no parallel tangency evidence is lost.
    /// Transfer an existing polynomial box. Other fragments retain their
    /// selected support and range. Failure to reserve any carrier, lineage
    /// or projection slot returns a storage error before publication.
    pub(crate) fn from_retained_fragment(
        fragment: crate::BezierSplitFragment2,
    ) -> crate::CurveResult<Self> {
        match fragment {
            crate::BezierSplitFragment2::Polynomial(branch) => {
                let data = CurveData2::new(CurveCarrier2::Polynomial(branch), None);
                Ok(Self {
                    data: crate::storage::share(data)?,
                })
            }
            crate::BezierSplitFragment2::Materialized { curve, .. } => {
                Self::try_from(CurveGeometry2::from_materialized(curve))
            }
            fragment => {
                Self::from_shared_retained_fragment(CurveRestrictedCarrier2::share(fragment)?)
            }
        }
    }

    /// Borrow a fragment for a new curve. A polynomial branch needs its own
    /// box, so reserve that storage explicitly before sharing the curve.
    pub(crate) fn from_borrowed_fragment(
        fragment: &crate::BezierSplitFragment2,
    ) -> crate::CurveResult<Self> {
        let owned = match fragment {
            crate::BezierSplitFragment2::Polynomial(branch) => {
                crate::BezierSplitFragment2::Polynomial(crate::storage::require_slots(
                    crate::storage::boxed((**branch).clone()),
                )?)
            }
            other => other.clone(),
        };
        Self::from_retained_fragment(owned)
    }

    /// Share the existing strict endpoint projections. A refused curve
    /// owner leaves the caller's fragment and its evidence unchanged.
    pub(crate) fn from_shared_retained_fragment(
        carrier: Shared<CurveRestrictedCarrier2>,
    ) -> crate::CurveResult<Self> {
        let data = CurveData2::new(CurveCarrier2::Restricted(carrier), None);
        Ok(Self {
            data: crate::storage::share(data)?,
        })
    }

    /// Returns the shared exact domain in the retained carrier's parameter chart.
    pub fn parameter_domain(&self) -> &crate::CurveParameterRange2 {
        if let Some(branch) = self.polynomial_branch() {
            return &branch.range;
        }
        if let Some(range) = self.source_range() {
            return &range.range;
        }
        self.data.parameter_domain.get_or_init(|| {
            if let Some(fragment) = self.retained_fragment() {
                return fragment.curve_region_parameter_range();
            }
            let range = geometry_parameter_range(self.geometry().expect("native curve"));
            crate::CurveParameterRange2::new_validated(
                CurveParameter2::from(range.start().clone()),
                CurveParameter2::from(range.end().clone()),
            )
        })
    }

    /// Borrows the parameters of [`Self::start`] and [`Self::end`], in traversal order.
    ///
    /// A retained source restriction can traverse its increasing parameter
    /// domain backwards. Reversing an authored native curve instead reflects
    /// its parameterization, so its directed endpoints remain increasing.
    /// This view preserves selected parameters and does not evaluate points.
    pub fn parameter_endpoints(&self) -> (&CurveParameter2, &CurveParameter2) {
        let domain = self.parameter_domain();
        if self.source_traversal_is_reversed() {
            (domain.end(), domain.start())
        } else {
            (domain.start(), domain.end())
        }
    }

    /// Return the native unit or knot interval. Generated and implicit charts require
    /// their own evaluation path and report unsupported here.
    pub(crate) fn native_parameter_domain(&self) -> ExactCurveResult<ParamRange> {
        self.geometry()
            .map(geometry_parameter_range)
            .ok_or_else(|| {
                ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    self.family(),
                    crate::UncertaintyReason::Unsupported,
                )
            })
    }

    /// Returns the exact period when this top-level curve is periodic.
    pub fn period(&self) -> Option<&Real> {
        match self.geometry() {
            Some(CurveGeometry2::PolynomialBSpline(curve)) => curve.period(),
            Some(CurveGeometry2::Nurbs(curve)) => curve.period(),
            _ => None,
        }
    }

    /// Returns whether this curve carries explicit periodic semantics.
    pub fn is_periodic(&self) -> bool {
        self.period().is_some()
    }

    /// Sufficient supporting-line and point-order chart identity for retained
    /// straight chords, using their exact support relation and monotone axis.
    /// Finite restrictions remain separate: this does not assert equal domains.
    /// A false result is absence of this proof, not general curve inequality.
    pub fn has_same_point_ordered_line_support_chart(
        &self,
        other: &Self,
    ) -> crate::ExactCurveResult<bool> {
        let (
            Some(crate::BezierSplitFragment2::AlgebraicChord(a)),
            Some(crate::BezierSplitFragment2::AlgebraicChord(b)),
        ) = (self.retained_fragment(), other.retained_fragment())
        else {
            return Ok(false);
        };
        ExactCurveError::principal_query(
            CurveOperation2::Intersection,
            resolve_certified_operation(&crate::policy::principal_context(), |policy| {
                a.same_point_order_chart(b, policy)
            }),
        )
    }

    /// Affine map from this curve's parameters to those of its reversal.
    ///
    /// Native curves reverse their scalar interval. Retained source charts
    /// preserve their parameters; a point-ordered straight chord instead uses
    /// the order-dual map `-t`, retaining the identical support point. The map
    /// does not assert numeric scalar coordinates for geometric parameters.
    pub fn reversal_parameter_affine_map(&self) -> crate::ExactCurveResult<(Real, Real)> {
        if matches!(
            self.retained_fragment(),
            Some(crate::BezierSplitFragment2::AlgebraicChord(_))
        ) {
            return Ok((-Real::one(), Real::zero()));
        }
        if self.geometry().is_none() {
            return Ok((Real::one(), Real::zero()));
        }
        let (start, end) = self.parameter_endpoints();
        let offset = start
            .scalar()
            .zip(end.scalar())
            .map(|(start, end)| start + end)
            .ok_or_else(|| {
                ExactCurveError::blocked(
                    CurveOperation2::Reversal,
                    self.family(),
                    crate::UncertaintyReason::Unsupported,
                )
            })?;
        Ok((-Real::one(), offset))
    }

    /// Returns the same exact curve image with traversal direction reversed.
    /// A polynomial branch shares its chart and map history. If the new
    /// branch box or curve owner cannot be allocated, reversal is blocked.
    /// A native reversal needs a fresh curve owner. A parallel receipt
    /// also needs a replay step unless two consecutive reversals cancel.
    /// Retained curves
    /// reserve their fragment and lazy projection slots
    /// before publication. Refusing this storage blocks reversal and leaves
    /// the original curve usable.
    ///
    /// Authored native curves reflect their public parameter mapping as
    /// `u -> start + end - u`. Retained source restrictions keep their source
    /// chart and reverse traversal independently of parameter order. A
    /// point-ordered chord reverses its order chart; use
    /// [`Self::reversal_parameter_affine_map`] to transport parameters.
    pub fn reversed(&self) -> crate::ExactCurveResult<Self> {
        self.reversed_with_policy(&crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::reversed`] under an explicit predicate policy.
    pub(crate) fn reversed_with_policy(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_curve_operation(
            CurveOperation2::Reversal,
            Some(self.family()),
            policy,
            |attempt| self.reversed_raw(attempt),
        )
    }

    /// Reverse traversal while preserving selected source domains on retained carriers.
    /// Propagate failures to reverse a native chart or its lineage.
    pub(crate) fn reversed_raw(&self, policy: &CurveContext) -> ExactCurveResult<Self> {
        if let Some(branch) = self.polynomial_branch() {
            return Self::from_polynomial_branch(branch.reversed(), CurveOperation2::Reversal);
        }
        if self.source_range().is_some() {
            return self
                .reverse_source_range(policy)
                .map_err(|error| error.with_operation(CurveOperation2::Reversal));
        }
        if let Some(fragment) = self.retained_fragment() {
            return fragment
                .reversed()
                .and_then(Self::from_retained_fragment)
                .map_err(|cause| {
                    ExactCurveError::invalid(CurveOperation2::Reversal, self.family(), cause)
                });
        }
        let geometry = match self.geometry() {
            Some(CurveGeometry2::Line(curve)) => CurveGeometry2::Line(curve.reversed()),
            Some(CurveGeometry2::CircularArc(curve)) => {
                CurveGeometry2::CircularArc(curve.reversed().map_err(|cause| {
                    ExactCurveError::invalid(CurveOperation2::Reversal, self.family(), cause)
                })?)
            }
            Some(CurveGeometry2::QuadraticBezier(curve)) => CurveGeometry2::QuadraticBezier(
                curve.reversed_with_retained_provenance().map_err(|cause| {
                    ExactCurveError::invalid(
                        CurveOperation2::Reversal,
                        CurveFamily2::QuadraticBezier,
                        cause,
                    )
                })?,
            ),
            Some(CurveGeometry2::CubicBezier(curve)) => {
                CurveGeometry2::CubicBezier(CubicBezier2::new(
                    curve.end().clone(),
                    curve.control2().clone(),
                    curve.control1().clone(),
                    curve.start().clone(),
                ))
            }
            Some(CurveGeometry2::RationalQuadraticBezier(curve)) => {
                CurveGeometry2::RationalQuadraticBezier(
                    RationalQuadraticBezier2::try_new_with_common_weight_sign_and_implicit_conic(
                        curve.end().clone(),
                        curve.control().clone(),
                        curve.start().clone(),
                        curve.end_weight().clone(),
                        curve.control_weight().clone(),
                        curve.start_weight().clone(),
                        curve.common_nonzero_weight_sign(policy),
                        curve.retained_implicit_quadratic_conic().cloned(),
                        curve.retained_circular_conic().cloned(),
                    )
                    .map_err(|cause| {
                        ExactCurveError::invalid(
                            CurveOperation2::Reversal,
                            CurveFamily2::RationalQuadraticBezier,
                            cause,
                        )
                    })?,
                )
            }
            Some(CurveGeometry2::RationalBezier(curve)) => {
                CurveGeometry2::RationalBezier(curve.reversed()?)
            }
            Some(CurveGeometry2::PolynomialBSpline(curve)) => {
                CurveGeometry2::PolynomialBSpline(curve.reversed_raw(policy)?)
            }
            Some(CurveGeometry2::Nurbs(curve)) => {
                CurveGeometry2::Nurbs(curve.reversed_raw(policy)?)
            }
            None => unreachable!("retained reversal handled above"),
        };
        Self::from_geometry_with_lineage(
            geometry,
            self.data
                .lineage
                .as_ref()
                .expect("native lineage")
                .reversed()
                .map_err(|cause| {
                    ExactCurveError::invalid(CurveOperation2::Reversal, self.family(), cause)
                })?,
        )
        .map_err(|cause| ExactCurveError::invalid(CurveOperation2::Reversal, self.family(), cause))
    }

    /// Applies an exact planar similarity while preserving curve family and source.
    ///
    /// For a native rational quadratic, preserve the weights and map any
    /// retained circle and tangent contacts. A standalone implicit equation
    /// is discarded. Failure to map a retained contact fails the transform.
    /// A selected graph shares its existing rational maps and requires
    /// fresh storage for both endpoint images, the transformed branch
    /// and its curve owner. A native image needs storage for the composed
    /// similarity, the curve and any nonidentity fidelity edit. Refusing
    /// these reservations blocks the transform with
    /// [`crate::UncertaintyReason::StorageUnavailable`]. Scalar arithmetic
    /// and individual geometry families can allocate separately.
    pub fn transform_similarity(&self, transform: &Similarity2) -> crate::ExactCurveResult<Self> {
        self.transform_similarity_with_policy(transform, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::transform_similarity`] under an explicit predicate policy.
    pub(crate) fn transform_similarity_with_policy(
        &self,
        transform: &Similarity2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_curve_operation(
            CurveOperation2::Transformation,
            Some(self.family()),
            policy,
            |attempt| self.transform_similarity_raw(transform, attempt),
        )
    }

    /// Map the carrier by the supplied similarity, retaining weights on rational
    /// controls and delegating branch and fragment transport to their own authorities.
    pub(crate) fn transform_similarity_raw(
        &self,
        transform: &Similarity2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        if let Some(branch) = self.polynomial_branch() {
            return Self::from_polynomial_branch(
                branch.transformed(transform, policy).map_err(|cause| {
                    ExactCurveError::invalid(CurveOperation2::Transformation, self.family(), cause)
                })?,
                CurveOperation2::Transformation,
            );
        }

        if self.source_range().is_some() {
            return self
                .transform_source_range(transform, policy)
                .map_err(|error| error.with_operation(CurveOperation2::Transformation));
        }
        if let Some(fragment) = self.retained_fragment() {
            return crate::bezier_region::transform_curve_fragment_similarity(
                fragment, transform, policy,
            )
            .and_then(|image| {
                Self::from_retained_fragment(image).map_err(|cause| {
                    ExactCurveError::invalid(CurveOperation2::Transformation, self.family(), cause)
                })
            });
        }
        let geometry = match self.geometry() {
            Some(CurveGeometry2::Line(curve)) => CurveGeometry2::Line(
                curve
                    .transform_similarity(transform)
                    .map_err(|cause| self.transform_error(cause))?,
            ),
            Some(CurveGeometry2::CircularArc(curve)) => CurveGeometry2::CircularArc(
                curve
                    .transform_similarity(transform)
                    .map_err(|cause| self.transform_error(cause))?,
            ),
            Some(CurveGeometry2::QuadraticBezier(curve)) => CurveGeometry2::QuadraticBezier(
                curve
                    .transform_similarity_with_retained_provenance(transform)
                    .map_err(|cause| self.transform_error(cause))?,
            ),
            Some(CurveGeometry2::CubicBezier(curve)) => {
                let points = curve
                    .control_points()
                    .map(|point| transform.transform_point(point));
                CurveGeometry2::CubicBezier(CubicBezier2::new(
                    points[0].clone(),
                    points[1].clone(),
                    points[2].clone(),
                    points[3].clone(),
                ))
            }
            Some(CurveGeometry2::RationalQuadraticBezier(curve)) => {
                CurveGeometry2::RationalQuadraticBezier(
                    curve
                        .transform_similarity_with_retained_provenance(transform)
                        .map_err(|cause| self.transform_error(cause))?,
                )
            }
            Some(CurveGeometry2::RationalBezier(curve)) => CurveGeometry2::RationalBezier(
                curve
                    .transform_similarity(transform)
                    .map_err(|cause| self.transform_error(cause))?,
            ),
            Some(CurveGeometry2::PolynomialBSpline(curve)) => CurveGeometry2::PolynomialBSpline(
                curve.transform_similarity_raw(transform, policy)?,
            ),
            Some(CurveGeometry2::Nurbs(curve)) => {
                CurveGeometry2::Nurbs(curve.transform_similarity_raw(transform, policy)?)
            }
            None => unreachable!("retained transformation handled above"),
        };
        Self::from_geometry_with_lineage(
            geometry,
            self.data
                .lineage
                .as_ref()
                .expect("native lineage")
                .transformed(transform)
                .map_err(|cause| self.transform_error(cause))?,
        )
        .map_err(|cause| self.transform_error(cause))
    }

    /// Splits this curve exactly at a strict interior public parameter.
    ///
    /// The two pieces are returned in traversal order. Selected parameters
    /// retain the source chart and endpoint evidence; repeated cuts share the
    /// original source. Native scalar subdivision uses `[0, 1]` domains except
    /// for splines, which retain the authored knot intervals. Inspect each
    /// result's [`Self::parameter_domain`] before evaluating it.
    ///
    /// At a discontinuous spline knot, each piece keeps its own one-sided
    /// endpoint. Refusing either native curve owner or its parallel replay
    /// step blocks both pieces. Retry the split on the original curve.
    #[inline(always)]
    pub fn split_at(&self, parameter: CurveParameter2) -> crate::ExactCurveResult<(Self, Self)> {
        self.split_at_with_policy(parameter, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::split_at`] under an explicit predicate policy.
    pub(crate) fn split_at_with_policy(
        &self,
        parameter: CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<(Self, Self)>> {
        resolve_curve_operation(
            CurveOperation2::Subdivision,
            Some(self.family()),
            policy,
            |attempt| self.split_at_parameter(parameter, attempt),
        )
    }

    /// Require a strictly interior cut and return both traversals in order. Use the
    /// native knot splitter for splines and exact restrictions elsewhere.
    pub(crate) fn split_at_raw(
        &self,
        parameter: Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<(Self, Self)> {
        let domain = self.native_parameter_domain()?;
        validate_strict_split_parameter(
            domain.start(),
            &parameter,
            domain.end(),
            self.family(),
            policy,
        )?;
        match self.geometry() {
            Some(CurveGeometry2::PolynomialBSpline(curve)) => {
                let (left, right) = curve.split_at_raw(parameter.clone(), policy)?;
                let left_lineage = self.lineage_subrange(domain.start(), &parameter)?;
                let right_lineage = self.lineage_subrange(&parameter, domain.end())?;
                Ok((
                    Self::from_geometry_with_lineage(
                        CurveGeometry2::PolynomialBSpline(left),
                        left_lineage,
                    )
                    .map_err(|cause| self.subdivision_error(cause))?,
                    Self::from_geometry_with_lineage(
                        CurveGeometry2::PolynomialBSpline(right),
                        right_lineage,
                    )
                    .map_err(|cause| self.subdivision_error(cause))?,
                ))
            }
            Some(CurveGeometry2::Nurbs(curve)) => {
                let (left, right) = curve.split_at_raw(parameter.clone(), policy)?;
                let left_lineage = self.lineage_subrange(domain.start(), &parameter)?;
                let right_lineage = self.lineage_subrange(&parameter, domain.end())?;
                Ok((
                    Self::from_geometry_with_lineage(CurveGeometry2::Nurbs(left), left_lineage)
                        .map_err(|cause| self.subdivision_error(cause))?,
                    Self::from_geometry_with_lineage(CurveGeometry2::Nurbs(right), right_lineage)
                        .map_err(|cause| self.subdivision_error(cause))?,
                ))
            }
            _ => Ok((
                self.subcurve_raw(domain.start().clone(), parameter.clone(), policy)?,
                self.subcurve_raw(parameter, domain.end().clone(), policy)?,
            )),
        }
    }

    /// Returns the exact curve image over a strictly ordered public range.
    ///
    /// A full-domain request returns a clone sharing retained facts. Selected
    /// ranges preserve the original source chart, curve family and endpoint
    /// evidence across all covered arc or spline spans. Traversal direction
    /// is unchanged. Native scalar ranges use `[0, 1]` result domains except
    /// for splines, which retain the authored knot interval. A refused
    /// native curve owner blocks a proper restriction.
    #[inline(always)]
    pub fn subcurve(
        &self,
        start: CurveParameter2,
        end: CurveParameter2,
    ) -> crate::ExactCurveResult<Self> {
        self.subcurve_with_policy(start, end, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::subcurve`] under an explicit predicate policy.
    pub(crate) fn subcurve_with_policy(
        &self,
        start: CurveParameter2,
        end: CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_curve_operation(
            CurveOperation2::Subdivision,
            Some(self.family()),
            policy,
            |attempt| {
                let domain = self.parameter_domain();
                if &start == domain.start() && &end == domain.end() {
                    return Ok(self.clone());
                }
                self.subcurve_at_parameters(start, end, attempt)
            },
        )
    }

    /// Restrict within the carrier's parameter domain, sharing a whole-domain result and
    /// preserving source correspondence where established. Unresolved endpoint order
    /// blocks the cut.
    pub(crate) fn subcurve_raw(
        &self,
        start: Real,
        end: Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let domain = self.native_parameter_domain()?;
        if &start == domain.start() && &end == domain.end() {
            return Ok(self.clone());
        }
        validate_subcurve_range(
            domain.start(),
            &start,
            &end,
            domain.end(),
            self.family(),
            policy,
        )?;
        if crate::classify::compare_reals(&start, domain.start(), policy)
            == Some(std::cmp::Ordering::Equal)
            && crate::classify::compare_reals(&end, domain.end(), policy)
                == Some(std::cmp::Ordering::Equal)
        {
            return Ok(self.clone());
        }
        self.retain_root_image_injectivity(policy)?;
        let lineage = self.lineage_subrange(&start, &end)?;
        let geometry = match self.geometry() {
            None => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Subdivision,
                    self.family(),
                    crate::UncertaintyReason::Unsupported,
                ));
            }
            Some(CurveGeometry2::Line(curve)) => CurveGeometry2::Line(
                curve
                    .fragment_between_with_certified_direction(
                        curve
                            .point_at(start)
                            .map_err(|cause| self.subdivision_error(cause))?,
                        curve
                            .point_at(end)
                            .map_err(|cause| self.subdivision_error(cause))?,
                        false,
                    )
                    .map_err(|cause| self.subdivision_error(cause))?,
            ),
            Some(CurveGeometry2::CircularArc(curve)) => {
                let sub_start = self
                    .point_at_side_raw(&start, CurveParameterSide2::Automatic, policy)
                    .map_err(|error| remap_operation(error, CurveOperation2::Subdivision))?;
                let sub_end = self
                    .point_at_side_raw(&end, CurveParameterSide2::Automatic, policy)
                    .map_err(|error| remap_operation(error, CurveOperation2::Subdivision))?;
                let constructor = if curve.endpoints_on_stored_circle_are_certified() {
                    CircularArc2::new_with_certified_radius
                } else {
                    CircularArc2::new_unchecked_with_radius
                };
                CurveGeometry2::CircularArc(
                    constructor(
                        sub_start,
                        sub_end,
                        curve.center().clone(),
                        curve.radius_squared(),
                        curve.is_clockwise(),
                        None,
                    )
                    .map_err(|cause| self.subdivision_error(cause))?
                    .with_retained_circular_conic(curve.retained_circular_conic().cloned()),
                )
            }
            Some(CurveGeometry2::QuadraticBezier(curve)) => CurveGeometry2::QuadraticBezier(
                curve
                    .subcurve_between_exact_with_policy(&start, &end, policy)
                    .map_err(|cause| self.subdivision_error(cause))?,
            ),
            Some(CurveGeometry2::CubicBezier(curve)) => CurveGeometry2::CubicBezier(
                curve
                    .subcurve_between_exact_with_policy(&start, &end, policy)
                    .map_err(|cause| self.subdivision_error(cause))?,
            ),
            Some(CurveGeometry2::RationalQuadraticBezier(curve)) => CurveGeometry2::from_bezier(
                match curve
                    .subcurve_between_exact_native(&start, &end, policy)
                    .map_err(|cause| self.subdivision_error(cause))?
                {
                    Classification::Decided(curve) => curve,
                    Classification::Uncertain(reason) => {
                        return Err(ExactCurveError::blocked(
                            CurveOperation2::Subdivision,
                            self.family(),
                            reason,
                        ));
                    }
                },
            ),
            Some(CurveGeometry2::RationalBezier(curve)) => CurveGeometry2::RationalBezier(
                match curve
                    .subcurve_between_exact_with_policy(&start, &end, policy)
                    .map_err(|cause| self.subdivision_error(cause))?
                {
                    Classification::Decided(curve) => curve,
                    Classification::Uncertain(reason) => {
                        return Err(ExactCurveError::blocked(
                            CurveOperation2::Subdivision,
                            self.family(),
                            reason,
                        ));
                    }
                },
            ),
            Some(CurveGeometry2::PolynomialBSpline(curve)) => CurveGeometry2::PolynomialBSpline(
                curve
                    .subcurve_raw(start, end, policy)
                    .map_err(|error| remap_operation(error, CurveOperation2::Subdivision))?,
            ),
            Some(CurveGeometry2::Nurbs(curve)) => CurveGeometry2::Nurbs(
                curve
                    .subcurve_raw(start, end, policy)
                    .map_err(|error| remap_operation(error, CurveOperation2::Subdivision))?,
            ),
        };
        Self::from_geometry_with_lineage(geometry, lineage)
            .map_err(|cause| self.subdivision_error(cause))
    }

    /// Publish geometry with its established parameter correspondence and
    /// fresh caches. A refused owner drops the unpublished geometry and
    /// lineage together. Existing handles keep their own source proofs.
    fn from_geometry_with_lineage(
        geometry: CurveGeometry2,
        lineage: CurveParameterLineage2,
    ) -> crate::CurveResult<Self> {
        crate::storage::share(CurveData2::new(
            CurveCarrier2::Native(geometry),
            Some(lineage),
        ))
        .map(|data| Self { data })
    }

    /// Transport the endpoints to the root chart. Keep the parent's edit history
    /// until the caller selects a restriction or a native span for replay.
    fn lineage_range(&self, start: &Real, end: &Real) -> ExactCurveResult<CurveParameterLineage2> {
        let source = self.data.lineage.as_ref().expect("native lineage");
        Ok(CurveParameterLineage2 {
            root: Shared::clone(&source.root),
            range: ParamRange::new(
                self.lineage_parameter_at(start)?,
                self.lineage_parameter_at(end)?,
            ),
            image_transform: source.image_transform.clone(),
            fidelity_replay: source.fidelity_replay.clone(),
        })
    }

    /// Record the native restriction only after both endpoints map to the source.
    /// A refused edit blocks subdivision before the child can escape.
    fn lineage_subrange(
        &self,
        start: &Real,
        end: &Real,
    ) -> ExactCurveResult<CurveParameterLineage2> {
        let mut lineage = self.lineage_range(start, end)?;
        lineage.fidelity_replay = lineage
            .record_fidelity_edit(|| {
                ParallelFidelityEdit2::Restriction(
                    start.clone(),
                    end.clone(),
                    !matches!(
                        self.geometry(),
                        Some(
                            CurveGeometry2::CircularArc(_)
                                | CurveGeometry2::PolynomialBSpline(_)
                                | CurveGeometry2::Nurbs(_)
                        )
                    ),
                )
            })
            .map_err(|cause| self.subdivision_error(cause))?;
        Ok(lineage)
    }

    /// Map a native parameter into its root chart. Structurally identical charts
    /// reuse the supplied parameter. A structural match with either native endpoint
    /// reuses its stored root expression. Other inputs use the affine map.
    pub(crate) fn lineage_parameter_at(&self, parameter: &Real) -> ExactCurveResult<Real> {
        let domain = self.native_parameter_domain()?;
        let range = &self.data.lineage.as_ref().expect("native lineage").range;
        if domain == *range {
            return Ok(parameter.clone());
        }
        if parameter == domain.start() {
            return Ok(range.start().clone());
        }
        if parameter == domain.end() {
            return Ok(range.end().clone());
        }
        let local = ((parameter - domain.start()) / (domain.end() - domain.start()))
            .map_err(|cause| self.subdivision_error(cause.into()))?;
        Ok(range.parameter_at_unit(&local))
    }

    /// Cache a positive proof only for a full-domain quadratic or cubic Bézier with a
    /// certified injective axis. A shorter restriction cannot establish injectivity of its root.
    fn retain_root_image_injectivity(&self, policy: &CurveContext) -> ExactCurveResult<()> {
        let root = &self.data.lineage.as_ref().expect("native lineage").root;
        if root.image_is_injective.get().is_some()
            || !matches!(
                self.family(),
                CurveFamily2::QuadraticBezier | CurveFamily2::CubicBezier
            )
        {
            return Ok(());
        }
        let range = &self.data.lineage.as_ref().expect("native lineage").range;
        let certified = policy.strict_predicate_pass(|| {
            let covers_root_domain =
                (crate::classify::compare_reals(range.start(), root.domain.start(), policy)
                    == Some(std::cmp::Ordering::Equal)
                    && crate::classify::compare_reals(range.end(), root.domain.end(), policy)
                        == Some(std::cmp::Ordering::Equal))
                    || (crate::classify::compare_reals(range.start(), root.domain.end(), policy)
                        == Some(std::cmp::Ordering::Equal)
                        && crate::classify::compare_reals(
                            range.end(),
                            root.domain.start(),
                            policy,
                        ) == Some(std::cmp::Ordering::Equal));
            if !covers_root_domain {
                return Ok(false);
            }
            let Some(evaluators) =
                crate::error::optional_exact_proof(self.rational_evaluators_with_policy(policy))?
            else {
                return Ok(false);
            };
            let Some([span]) = ExactCurveError::decided_for(
                CurveOperation2::Subdivision,
                self.family(),
                crate::policy::optional_predicate(evaluators),
            )?
            else {
                return Ok(false);
            };
            ExactCurveError::decided_for(
                CurveOperation2::Subdivision,
                self.family(),
                span.has_certified_injective_axis(policy),
            )
        })?;
        if certified {
            let _ = root.image_is_injective.set(true);
        }
        Ok(())
    }

    /// Recognize a common injective chart only when both native curves also share its image
    /// transform. A false result leaves the general geometric comparison available.
    pub(crate) fn shares_certified_parameter_lineage(&self, other: &Self) -> bool {
        match (&self.data.lineage, &other.data.lineage) {
            (Some(first), Some(second)) => {
                Shared::ptr_eq(&first.root, &second.root)
                    && first.image_transform == second.image_transform
                    && first.root.image_is_injective.get() == Some(&true)
            }
            _ => false,
        }
    }

    /// Attach this curve's family and the subdivision operation to a construction
    /// failure.
    fn subdivision_error(&self, cause: CurveError) -> ExactCurveError {
        ExactCurveError::invalid(CurveOperation2::Subdivision, self.family(), cause)
    }

    /// Identify a failed similarity construction by operation and original curve family.
    fn transform_error(&self, cause: CurveError) -> ExactCurveError {
        ExactCurveError::invalid(CurveOperation2::Transformation, self.family(), cause)
    }

    /// Evaluates this curve at an exact parameter.
    ///
    /// Native line, arc, and Bezier parameters use `[0, 1]`. Arc parameters
    /// traverse exact rational quadratic spans in sweep order. Spline
    /// parameters use their authored knot domain. Generated curves use their
    /// retained source chart, including selected parameters; reversing such a
    /// curve changes traversal without changing that chart. The returned point
    /// retains its exact evidence even when it has no scalar coordinate view.
    pub fn point_at(&self, parameter: &CurveParameter2) -> crate::ExactCurveResult<CurvePoint2> {
        self.point_at_with_policy(parameter, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::point_at`] under an explicit predicate policy.
    pub(crate) fn point_at_with_policy(
        &self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurvePoint2>> {
        self.point_at_side_with_policy(parameter, CurveParameterSide2::Automatic, policy)
    }

    /// Evaluates an exact point with explicit spline-knot side policy.
    pub fn point_at_side(
        &self,
        parameter: &CurveParameter2,
        side: CurveParameterSide2,
    ) -> crate::ExactCurveResult<CurvePoint2> {
        self.point_at_side_with_policy(parameter, side, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::point_at_side`] under an explicit predicate policy.
    pub(crate) fn point_at_side_with_policy(
        &self,
        parameter: &CurveParameter2,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurvePoint2>> {
        resolve_curve_operation(
            CurveOperation2::Evaluation,
            Some(self.family()),
            policy,
            |attempt| self.point_at_parameter_with_policy(parameter, side, attempt),
        )
    }

    /// Evaluate in the carrier's chart. Honor one-sided knot choices on splines and
    /// retain selected point evidence when scalar coordinates are unavailable.
    pub(crate) fn point_at_side_raw(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Point2> {
        match self.geometry() {
            Some(CurveGeometry2::PolynomialBSpline(curve)) => {
                curve.point_at_side_raw(parameter, side, policy)
            }
            Some(CurveGeometry2::Nurbs(curve)) => curve.point_at_side_raw(parameter, side, policy),
            Some(geometry) => {
                let location = validate_unit_parameter(parameter, geometry.family(), policy)?;
                if let Some(endpoint) = retained_native_endpoint(geometry, location, policy) {
                    return Ok(endpoint);
                }
                match geometry {
                    CurveGeometry2::Line(curve) => {
                        curve.point_at(parameter.clone()).map_err(|cause| {
                            ExactCurveError::invalid(
                                CurveOperation2::Evaluation,
                                CurveFamily2::Line,
                                cause,
                            )
                        })
                    }
                    CurveGeometry2::CircularArc(_) => {
                        let fragments = match self.native_bezier_fragments_raw(policy)? {
                            Classification::Decided(fragments) => fragments,
                            Classification::Uncertain(reason) => {
                                return Err(ExactCurveError::blocked(
                                    CurveOperation2::Evaluation,
                                    CurveFamily2::CircularArc,
                                    reason,
                                ));
                            }
                        };
                        evaluate_promoted_arc(fragments, parameter, policy)
                    }
                    CurveGeometry2::QuadraticBezier(curve) => {
                        curve.point_at(parameter.clone()).map_err(|cause| {
                            ExactCurveError::invalid(
                                CurveOperation2::Evaluation,
                                CurveFamily2::QuadraticBezier,
                                cause,
                            )
                        })
                    }
                    CurveGeometry2::CubicBezier(curve) => {
                        curve.point_at(parameter.clone()).map_err(|cause| {
                            ExactCurveError::invalid(
                                CurveOperation2::Evaluation,
                                CurveFamily2::CubicBezier,
                                cause,
                            )
                        })
                    }
                    CurveGeometry2::RationalQuadraticBezier(curve) => {
                        match curve.point_at_with_policy(parameter.clone(), policy) {
                            Classification::Decided(point) => Ok(point),
                            Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                                CurveOperation2::Evaluation,
                                CurveFamily2::RationalQuadraticBezier,
                                reason,
                            )),
                        }
                    }
                    CurveGeometry2::RationalBezier(curve) => {
                        match curve.point_at_classified(parameter, policy) {
                            Classification::Decided(point) => Ok(point),
                            Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                                CurveOperation2::Evaluation,
                                CurveFamily2::RationalBezier,
                                reason,
                            )),
                        }
                    }
                    CurveGeometry2::PolynomialBSpline(_) | CurveGeometry2::Nurbs(_) => {
                        unreachable!("spline evaluation handled before native parameter dispatch")
                    }
                }
            }
            None => Err(ExactCurveError::blocked(
                CurveOperation2::Evaluation,
                self.family(),
                crate::UncertaintyReason::Unsupported,
            )),
        }
    }

    /// Evaluates an explicitly periodic spline at any exactly wrappable parameter.
    pub fn point_at_wrapped(&self, parameter: &Real) -> crate::ExactCurveResult<Point2> {
        self.point_at_wrapped_with_policy(parameter, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::point_at_wrapped`] under an explicit predicate policy.
    pub(crate) fn point_at_wrapped_with_policy(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Point2>> {
        self.point_at_wrapped_side_with_policy(parameter, CurveParameterSide2::Automatic, policy)
    }

    /// Evaluates a periodic spline with explicit side selection at wrapped seams.
    pub fn point_at_wrapped_side(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
    ) -> crate::ExactCurveResult<Point2> {
        self.point_at_wrapped_side_with_policy(parameter, side, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::point_at_wrapped_side`] under an explicit predicate policy.
    pub(crate) fn point_at_wrapped_side_with_policy(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Point2>> {
        resolve_curve_operation(
            CurveOperation2::Evaluation,
            Some(self.family()),
            policy,
            |attempt| self.point_at_wrapped_side_raw(parameter, side, attempt),
        )
    }

    /// Apply periodic parameter wrapping and a knot-side choice through the spline
    /// evaluator. Other families lack this periodic chart.
    pub(crate) fn point_at_wrapped_side_raw(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Point2> {
        match self.geometry() {
            Some(CurveGeometry2::PolynomialBSpline(curve)) => {
                curve.point_at_wrapped_side_raw(parameter, side, policy)
            }
            Some(CurveGeometry2::Nurbs(curve)) => {
                curve.point_at_wrapped_side_raw(parameter, side, policy)
            }
            _ => Err(ExactCurveError::invalid(
                CurveOperation2::Evaluation,
                self.family(),
                CurveError::CurveIsNotPeriodic,
            )),
        }
    }

    /// Evaluates the exact first derivative in this curve's public parameter.
    ///
    /// Native curves use `[0, 1]`; spline curves use their authored knot
    /// domain. Promoted rational evaluators are built once per shared curve and
    /// preserve source-span parameter scaling.
    ///
    /// Selected algebraic parameters on authored spans return selected-field
    /// vectors without rounding the parameter.
    pub fn derivative_at(
        &self,
        parameter: &CurveParameter2,
    ) -> crate::ExactCurveResult<CurveVector2> {
        self.derivative_at_with_policy(parameter, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::derivative_at`] under an explicit predicate policy.
    pub(crate) fn derivative_at_with_policy(
        &self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurveVector2>> {
        self.derivative_at_side_with_policy(parameter, CurveParameterSide2::Automatic, policy)
    }

    /// Evaluates an exact first derivative with explicit knot-boundary side policy.
    pub fn derivative_at_side(
        &self,
        parameter: &CurveParameter2,
        side: CurveParameterSide2,
    ) -> crate::ExactCurveResult<CurveVector2> {
        self.derivative_at_side_with_policy(parameter, side, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::derivative_at_side`] under an explicit predicate policy.
    pub(crate) fn derivative_at_side_with_policy(
        &self,
        parameter: &CurveParameter2,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurveVector2>> {
        resolve_curve_operation(
            CurveOperation2::Evaluation,
            Some(self.family()),
            policy,
            |attempt| {
                let mut derivatives =
                    self.general_derivatives_at_side(parameter, 1, side, attempt)?;
                Ok(derivatives.pop().expect("one derivative requested"))
            },
        )
    }

    /// Evaluates the first periodic derivative at any wrappable parameter.
    pub fn derivative_at_wrapped(&self, parameter: &Real) -> crate::ExactCurveResult<CurveVector2> {
        self.derivative_at_wrapped_with_policy(parameter, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::derivative_at_wrapped`] under an explicit predicate policy.
    pub(crate) fn derivative_at_wrapped_with_policy(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurveVector2>> {
        self.derivative_at_wrapped_side_with_policy(
            parameter,
            CurveParameterSide2::Automatic,
            policy,
        )
    }

    /// Evaluates the first periodic derivative with explicit seam-side selection.
    pub fn derivative_at_wrapped_side(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
    ) -> crate::ExactCurveResult<CurveVector2> {
        self.derivative_at_wrapped_side_with_policy(
            parameter,
            side,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::derivative_at_wrapped_side`] under an explicit predicate policy.
    pub(crate) fn derivative_at_wrapped_side_with_policy(
        &self,
        parameter: &Real,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurveVector2>> {
        resolve_curve_operation(
            CurveOperation2::Evaluation,
            Some(self.family()),
            policy,
            |attempt| {
                let mut derivatives =
                    self.derivatives_at_wrapped_side_raw(parameter, 1, side, attempt)?;
                Ok(CurveVector2::represented(
                    derivatives.pop().expect("one derivative requested"),
                ))
            },
        )
    }

    /// Evaluates exact derivatives through `max_order` in the public parameter.
    ///
    /// The returned vector stores orders `1..=max_order`. Native curves use
    /// `[0, 1]`; spline curves use their authored knot domain. Implicit graph
    /// branches use their original first coordinate, including after traversal
    /// reversal. A regular graph point requires nonzero `Fy`; singular-chart
    /// limits remain typed blockers. Rational spans accept source-bound query
    /// parameters and return correlated coordinate images. Spline spans retain
    /// the authored-domain scale at every derivative order. Selected circles
    /// with represented unit frames retain this same source-chart convention.
    /// Their represented or shared polynomial-point parameters return exact
    /// coordinate images, including derivative magnitude, without reconstructing
    /// an angular root. Native affine lines also accept retained scalar fibers in
    /// their unit interval for all derivative orders. A retained chord with
    /// represented endpoints accepts a normalized affine parameter in `[0, 1]`
    /// or a point-ordered parameter on
    /// that finite chord. Its first derivative is the directed endpoint difference
    /// and higher derivatives are zero. It checks the parameter even at order zero.
    /// Checked output or workspace reservations that cannot fit report
    /// [`StorageUnavailable`](crate::UncertaintyReason::StorageUnavailable).
    pub fn derivatives_at(
        &self,
        parameter: &CurveParameter2,
        max_order: usize,
    ) -> crate::ExactCurveResult<Vec<CurveVector2>> {
        self.derivatives_at_with_policy(parameter, max_order, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::derivatives_at`] under an explicit predicate policy.
    pub(crate) fn derivatives_at_with_policy(
        &self,
        parameter: &CurveParameter2,
        max_order: usize,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Vec<CurveVector2>>> {
        self.derivatives_at_side_with_policy(
            parameter,
            max_order,
            CurveParameterSide2::Automatic,
            policy,
        )
    }

    /// Evaluates exact derivatives with explicit retained-fragment side policy.
    pub fn derivatives_at_side(
        &self,
        parameter: &CurveParameter2,
        max_order: usize,
        side: CurveParameterSide2,
    ) -> crate::ExactCurveResult<Vec<CurveVector2>> {
        self.derivatives_at_side_with_policy(
            parameter,
            max_order,
            side,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::derivatives_at_side`] under an explicit predicate policy.
    pub(crate) fn derivatives_at_side_with_policy(
        &self,
        parameter: &CurveParameter2,
        max_order: usize,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Vec<CurveVector2>>> {
        resolve_curve_operation(
            CurveOperation2::Evaluation,
            Some(self.family()),
            policy,
            |attempt| self.general_derivatives_at_side(parameter, max_order, side, attempt),
        )
    }

    /// Dispatches represented parameters to the scalar kernel and selected
    /// parameters to the authored span's algebraic derivative images.
    pub(super) fn general_derivatives_at_side(
        &self,
        parameter: &CurveParameter2,
        max_order: usize,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurveVector2>> {
        if let Some(branch) = self.polynomial_branch() {
            return branch.derivatives_at(parameter, max_order, policy);
        }
        if let Some(range) = self.source_range() {
            return range.derivatives_at(parameter, max_order, side, policy);
        }
        if self.geometry().is_none() {
            return self.retained_derivatives_at(parameter, max_order, policy);
        }
        if let Some(scalar) = parameter.scalar() {
            return curve_evaluation::derivative_vectors(
                self.derivatives_at_side_raw(scalar, max_order, side, policy)?
                    .into_iter()
                    .map(CurveVector2::represented),
                self.family(),
            );
        }
        self.selected_derivatives_at(parameter, max_order, side, policy)
    }

    /// Evaluate a native derivative in the selected parameter’s chart. For a
    /// retained scalar on a line, interval membership suffices. Other curves
    /// select a rational span, preserve the knot side at a span boundary,
    /// and apply its chart scale at each order.
    fn selected_derivatives_at(
        &self,
        parameter: &CurveParameter2,
        max_order: usize,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurveVector2>> {
        let family = self.family();
        let invalid = |cause| ExactCurveError::invalid(CurveOperation2::Evaluation, family, cause);
        let blocked =
            |reason| ExactCurveError::blocked(CurveOperation2::Evaluation, family, reason);
        /// Attach the native family and evaluation stage to an undecided span predicate.
        fn decided<T>(value: Classification<T>, family: CurveFamily2) -> ExactCurveResult<T> {
            match value {
                Classification::Decided(value) => Ok(value),
                Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    family,
                    reason,
                )),
            }
        }
        if let Some(CurveGeometry2::Line(line)) = self.geometry()
            && (parameter.as_selected_fiber().is_some()
                || parameter.as_recursive_projective().is_some())
        {
            if !decided(
                CurveParameterDomain2::new(self.parameter_domain(), None)
                    .contains_finite_parameter(parameter, policy)
                    .map_err(invalid)?,
                family,
            )? {
                return Err(invalid(CurveError::InvalidCurveParameter));
            }
            return curve_evaluation::line_derivatives(line, max_order);
        }
        let fragments =
            self.native_bezier_fragments_for_operation(policy, CurveOperation2::Evaluation)?;
        let evaluators =
            self.rational_evaluators_for_operation(policy, CurveOperation2::Evaluation)?;
        for (fragment, evaluator) in fragments.iter().zip(evaluators) {
            let (start, end) = fragment.parameter_range();
            let start_order = decided(
                parameter
                    .cmp_by_refinement(&CurveParameter2::from(start.clone()), policy)
                    .map_err(invalid)?,
                family,
            )?;
            let end_order = decided(
                parameter
                    .cmp_by_refinement(&CurveParameter2::from(end.clone()), policy)
                    .map_err(invalid)?,
                family,
            )?;
            // A selected root equal to a knot is that represented knot.
            if start_order.is_eq() {
                return self.general_derivatives_at_side(
                    &CurveParameter2::from(start.clone()),
                    max_order,
                    side,
                    policy,
                );
            }
            if end_order.is_eq() {
                return self.general_derivatives_at_side(
                    &CurveParameter2::from(end.clone()),
                    max_order,
                    side,
                    policy,
                );
            }
            if !(start_order.is_gt() && end_order.is_lt()) {
                continue;
            }
            let width = end - start;
            let scale = (Real::one() / &width).map_err(|cause| invalid(cause.into()))?;
            let offset = -(start * &scale);
            let local = decided(
                parameter
                    .affine_image_unbounded(&scale, &offset, policy)
                    .map_err(invalid)?,
                family,
            )?;
            if let Some(query) = local.as_polynomial_query() {
                curve_evaluation::validate_rational_point(evaluator, &local, family, policy)?;
                return query.rational_derivatives(evaluator, max_order, &scale, policy);
            }
            let Some(crate::BezierParameter2::Algebraic(local)) = local.as_bezier_parameter()
            else {
                return Err(blocked(crate::UncertaintyReason::Unsupported));
            };
            let images = decided(
                evaluator
                    .derivatives_at_algebraic_parameter(local, max_order, policy)
                    .map_err(invalid)?,
                family,
            )?;
            // Chain rule: order k scales by (1 / width)^k.
            let mut chart_factor = Real::one();
            return curve_evaluation::derivative_vectors(
                images.iter().map(|image| {
                    chart_factor = &chart_factor * &scale;
                    CurveVector2 {
                        data: CurveVectorData2::Selected {
                            vector: crate::BezierAlgebraicTangentVector2::from_image(image),
                            chart_factor: chart_factor.clone(),
                        },
                    }
                }),
                family,
            );
        }
        Err(invalid(CurveError::InvalidBezierParameter))
    }

    /// Resolve derivatives in public parameter units. At a shared span endpoint require
    /// matching derivatives unless a side was chosen, and propagate unresolved
    /// comparisons.
    pub(crate) fn derivatives_at_side_raw(
        &self,
        parameter: &Real,
        max_order: usize,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurveDerivative2>> {
        match self.geometry() {
            Some(CurveGeometry2::PolynomialBSpline(curve)) => {
                return curve.derivatives_at_side_raw(parameter, max_order, side, policy);
            }
            Some(CurveGeometry2::Nurbs(curve)) => {
                return curve.derivatives_at_side_raw(parameter, max_order, side, policy);
            }
            _ => {}
        }
        let fragments = match self.native_bezier_fragments_raw(policy)? {
            Classification::Decided(fragments) => fragments,
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    self.family(),
                    reason,
                ));
            }
        };
        let (first, last) = select_native_fragments(fragments, parameter, self.family(), policy)?;
        let first_derivatives =
            self.derivatives_on_native_fragment(first, parameter, max_order, policy)?;
        if first == last || side == CurveParameterSide2::Left {
            return Ok(first_derivatives);
        }
        let last_derivatives =
            self.derivatives_on_native_fragment(last, parameter, max_order, policy)?;
        if side == CurveParameterSide2::Right {
            return Ok(last_derivatives);
        }
        certify_matching_derivatives(first_derivatives, last_derivatives, self.family(), policy)
    }

    /// Evaluates periodic derivatives through `max_order` at any wrappable parameter.
    pub fn derivatives_at_wrapped(
        &self,
        parameter: &Real,
        max_order: usize,
    ) -> crate::ExactCurveResult<Vec<CurveVector2>> {
        self.derivatives_at_wrapped_with_policy(
            parameter,
            max_order,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::derivatives_at_wrapped`] under an explicit predicate policy.
    pub(crate) fn derivatives_at_wrapped_with_policy(
        &self,
        parameter: &Real,
        max_order: usize,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Vec<CurveVector2>>> {
        self.derivatives_at_wrapped_side_with_policy(
            parameter,
            max_order,
            CurveParameterSide2::Automatic,
            policy,
        )
    }

    /// Evaluates periodic derivatives with explicit side selection at wrapped seams.
    pub fn derivatives_at_wrapped_side(
        &self,
        parameter: &Real,
        max_order: usize,
        side: CurveParameterSide2,
    ) -> crate::ExactCurveResult<Vec<CurveVector2>> {
        self.derivatives_at_wrapped_side_with_policy(
            parameter,
            max_order,
            side,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::derivatives_at_wrapped_side`] under an explicit predicate policy.
    pub(crate) fn derivatives_at_wrapped_side_with_policy(
        &self,
        parameter: &Real,
        max_order: usize,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Vec<CurveVector2>>> {
        resolve_curve_operation(
            CurveOperation2::Evaluation,
            Some(self.family()),
            policy,
            |attempt| {
                curve_evaluation::derivative_vectors(
                    self.derivatives_at_wrapped_side_raw(parameter, max_order, side, attempt)?
                        .into_iter()
                        .map(CurveVector2::represented),
                    self.family(),
                )
            },
        )
    }

    /// Request one-sided or common derivatives after periodic wrapping on a spline.
    /// Reject families without a wrapped evaluator.
    pub(crate) fn derivatives_at_wrapped_side_raw(
        &self,
        parameter: &Real,
        max_order: usize,
        side: CurveParameterSide2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurveDerivative2>> {
        match self.geometry() {
            Some(CurveGeometry2::PolynomialBSpline(curve)) => {
                curve.derivatives_at_wrapped_side_raw(parameter, max_order, side, policy)
            }
            Some(CurveGeometry2::Nurbs(curve)) => {
                curve.derivatives_at_wrapped_side_raw(parameter, max_order, side, policy)
            }
            _ => Err(ExactCurveError::invalid(
                CurveOperation2::Evaluation,
                self.family(),
                CurveError::CurveIsNotPeriodic,
            )),
        }
    }

    /// Evaluate a native unit span and scale its order-k derivative by the inverse kth
    /// power of the public chart width.
    fn derivatives_on_native_fragment(
        &self,
        fragment_index: usize,
        parameter: &Real,
        max_order: usize,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurveDerivative2>> {
        let fragments = match self.native_bezier_fragments_raw(policy)? {
            Classification::Decided(fragments) => fragments,
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    self.family(),
                    reason,
                ));
            }
        };
        let (start, end) = fragments[fragment_index].parameter_range();
        let width = end - start;
        let local = ((parameter - start) / &width).map_err(|cause| {
            ExactCurveError::invalid(CurveOperation2::Evaluation, self.family(), cause.into())
        })?;
        let evaluators = match self.rational_evaluators_with_policy(policy)? {
            Classification::Decided(evaluators) => evaluators,
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    self.family(),
                    reason,
                ));
            }
        };
        let evaluator = &evaluators[fragment_index];
        let local_derivatives = match if max_order == 1 {
            evaluator
                .derivative_at_classified(&local, policy)
                .map(|derivative| vec![derivative])
        } else {
            evaluator.derivatives_at_classified(&local, max_order, policy)
        } {
            Classification::Decided(derivatives) => derivatives,
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    self.family(),
                    reason,
                ));
            }
        };
        let inverse_width = (Real::one() / width).map_err(|cause| {
            ExactCurveError::invalid(CurveOperation2::Evaluation, self.family(), cause.into())
        })?;
        let mut scale = Real::one();
        Ok(local_derivatives
            .into_iter()
            .map(|derivative| {
                scale *= &inverse_width;
                derivative.scaled(&scale)
            })
            .collect())
    }

    /// Borrows conservative exact bounds retained for this shared immutable curve.
    ///
    /// Only successful strict bounds are cached. An exhausted or undecided
    /// attempt leaves the cache empty so a later query can retry.
    pub fn bounds(&self) -> ExactCurveResult<&Aabb2> {
        decided_bounds(
            resolve_cached_evaluation(&self.data.bounds, &CurveContext::STRICT, |_| {
                compute_curve_bounds(self).map(Classification::Decided)
            })?,
            self.family(),
        )
    }

    /// Returns retained exact native Bezier fragments for topology ingestion.
    ///
    /// A decided promotion is cached for reuse under compatible policies.
    /// Arc and spline spans retain their source order and exact parameter
    /// intervals. A carrier without directly stored native geometry can return
    /// an unsupported native-topology error. Refusing the fragment list or
    /// a native-span replay step reports [`StorageUnavailable`](crate::UncertaintyReason::StorageUnavailable)
    /// and leaves the cache open for retry. For an authored restriction,
    /// [`Self::source_restriction`] exposes the native source and its exact trim.
    #[inline(always)]
    pub fn native_bezier_fragments(&self) -> crate::ExactCurveResult<&[NativeBezierFragment2]> {
        self.native_bezier_fragments_with_policy(&crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::native_bezier_fragments`] under an explicit predicate policy.
    pub(crate) fn native_bezier_fragments_with_policy(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<&[NativeBezierFragment2]>> {
        resolve_certified_operation(policy, |attempt| {
            self.native_bezier_fragments_for_operation(attempt, CurveOperation2::NativeTopology)
        })
    }

    /// Borrow the complete native span decomposition under a compatible policy,
    /// preserving undecided promotion and construction errors separately.
    #[inline]
    pub(crate) fn native_bezier_fragments_raw(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<&[NativeBezierFragment2]>> {
        Ok(
            match resolve_cached_evaluation(
                &self.data.native_bezier_fragments,
                policy,
                |attempt| promote_native_bezier_fragments(self, attempt),
            )? {
                Classification::Decided(fragments) => Classification::Decided(fragments.as_slice()),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// Require decided native spans and attribute promotion failures and blockers to the
    /// consuming operation.
    #[inline]
    pub(crate) fn native_bezier_fragments_for_operation(
        &self,
        policy: &CurveContext,
        operation: CurveOperation2,
    ) -> ExactCurveResult<&[NativeBezierFragment2]> {
        match self
            .native_bezier_fragments_raw(policy)
            .map_err(|error| error.with_operation(operation))?
        {
            Classification::Decided(fragments) => Ok(fragments),
            Classification::Uncertain(reason) => {
                Err(ExactCurveError::blocked(operation, self.family(), reason))
            }
        }
    }

    /// Rationalize the native spans in order and cache the complete evaluator slice
    /// under the promotion policy. Reserve the list once and discard any
    /// completed prefix if a later span fails to lift into homogeneous form.
    pub(crate) fn rational_evaluators_with_policy(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<&[RationalBezier2]>> {
        Ok(
            match resolve_cached_evaluation(&self.data.rational_evaluators, policy, |attempt| {
                let fragments = decided!(self.native_bezier_fragments_raw(attempt)?, Ok);
                // The requesting operation supplies the context for a
                // refused control row just as it does for the outer list.
                match crate::storage::collect_exact(
                    fragments.iter().map(|fragment| {
                        rationalize_subcurve(fragment.native_curve(), self.family())
                    }),
                ) {
                    Err(ExactCurveError::Blocked(blocker)) => {
                        Ok(Classification::Uncertain(blocker.reason()))
                    }
                    result => result,
                }
            })? {
                Classification::Decided(evaluators) => {
                    Classification::Decided(evaluators.as_slice())
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// Require rational evaluators for a consuming operation, retaining the underlying
    /// cause or uncertainty reason.
    pub(crate) fn rational_evaluators_for_operation(
        &self,
        policy: &CurveContext,
        operation: CurveOperation2,
    ) -> ExactCurveResult<&[RationalBezier2]> {
        match self
            .rational_evaluators_with_policy(policy)
            .map_err(|error| error.with_operation(operation))?
        {
            Classification::Decided(evaluators) => Ok(evaluators),
            Classification::Uncertain(reason) => {
                Err(ExactCurveError::blocked(operation, self.family(), reason))
            }
        }
    }
}

impl PartialEq for Curve2 {
    /// Use shared storage as a fast path and compare carrier values independently of
    /// cached calculations.
    fn eq(&self, other: &Self) -> bool {
        Shared::ptr_eq(&self.data, &other.data) || self.data.carrier == other.data.carrier
    }
}

impl CurvePath2 {
    /// Proves the orientation of a simple closed path without requiring an area integral.
    ///
    /// Complete carrier-pair replay must establish one unpinched closed chain
    /// of injective spans without overlaps or internal splits. The existing
    /// arrangement winding predicates then determine its bounded interior. A loop
    /// on a shared injective map can use the source loop’s orientation and the
    /// certified sign of the map’s Jacobian on its source rectangle.
    /// An open path is invalid. If simplicity or winding cannot be proved,
    /// the query returns a typed blocker. Geometric uncertainty can lead to
    /// another witness. Work or storage refusal during a winding proof stops
    /// the query and retains the failed operation and known curve families.
    /// A final work check covers cancellation after the last side ray.
    /// In particular, a single periodic carrier may require subdivision before
    /// its individual spans have the required injectivity certificate.
    pub fn simple_loop_orientation(&self) -> crate::ExactCurveResult<CurveLoopOrientation2> {
        resolve_certified_operation(&crate::policy::principal_context(), |attempt| {
            let orientation = crate::curve_region_boolean::simple_loop_orientation(self, attempt)?;
            ExactCurveError::decided_for(
                CurveOperation2::Classification,
                self.curves()[0].family(),
                crate::policy::decided_after_work(orientation),
            )
        })
        .map(CurveOutcome::into_value)
    }

    /// Store the ordered edges with the supplied endpoint proof contexts. Start fresh
    /// caches for promoted spans, bounds and the derived boundary loop.
    /// Refusing the shared owner drops the curve list before publication.
    fn from_connected_curves(
        curves: Vec<Curve2>,
        connectivity_policy: Option<CurveContext>,
        closure_policy: Option<CurveContext>,
    ) -> crate::CurveResult<Self> {
        Ok(Self {
            data: crate::storage::share(CurvePathData2 {
                curves,
                connectivity_policy,
                closure_policy,
                native_bezier_fragments: PolicyEvaluationCache::new(),
                boundary_loop: PolicyEvaluationCache::new(),
                bounds: PolicyEvaluationCache::new(),
            })?,
        })
    }

    /// Reassemble a nonempty loop whose adjacent endpoints and closing seam the
    /// caller has already certified under the supplied context.
    pub(crate) fn from_certified_closed_curves(
        curves: Vec<Curve2>,
        policy: CurveContext,
    ) -> crate::CurveResult<Self> {
        debug_assert!(!curves.is_empty());
        Self::from_connected_curves(curves, Some(policy), Some(policy))
    }

    /// Reassemble a nonempty loop whose consecutive endpoint objects compare equal,
    /// including the closing seam. Debug builds check this caller precondition.
    pub(crate) fn from_structurally_closed_curves(curves: Vec<Curve2>) -> crate::CurveResult<Self> {
        debug_assert!(!curves.is_empty());
        debug_assert!(
            curves
                .iter()
                .zip(curves.iter().cycle().skip(1))
                .take(curves.len())
                .all(|(left, right)| left.end() == right.start())
        );
        Self::from_connected_curves(
            curves,
            Some(CurveContext::STRICT),
            Some(CurveContext::STRICT),
        )
    }

    /// Constructs a nonempty ordered path with exactly connected endpoints.
    /// A refused shared path owner blocks construction with
    /// [`crate::UncertaintyReason::StorageUnavailable`] after checking the joins.
    pub fn try_new(curves: Vec<Curve2>) -> ExactCurveResult<Self> {
        Self::try_new_with_policy(curves, &crate::policy::principal_context())
            .map(CurveOutcome::into_value)
    }

    /// [`Self::try_new`] under an explicit endpoint policy.
    ///
    /// The outcome reports when connectivity consumed the authorized 512-bit
    /// terminal. No approximate coordinate replacement is performed.
    pub(crate) fn try_new_with_policy(
        curves: Vec<Curve2>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_certified_operation(policy, |attempt| Self::try_new_raw(curves, attempt))
    }

    /// Check each shared junction in the caller's observation. Cache a
    /// strict connectivity proof only when every comparison was certified.
    /// Closure is optional. Defer a seam involving retained images until a
    /// closed-path consumer requests their evidence.
    pub(crate) fn try_new_raw(
        curves: Vec<Curve2>,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        if curves.is_empty() {
            return Err(ExactCurveError::invalid(
                CurveOperation2::Construction,
                CurveFamily2::Line,
                CurveError::EmptyCurvePath,
            ));
        }
        ExactCurveError::decided(
            CurveOperation2::Construction,
            crate::policy::decided_after_work(()),
        )?;
        let last = curves.last().expect("nonempty path").end();
        let strict_closure_certified = last.coordinates().is_some() && last == curves[0].start();
        let mut strict_connectivity_certified = true;
        for adjacent in curves.windows(2) {
            let equality = adjacent[0]
                .end()
                .coincides_with_with_policy(&adjacent[1].start(), policy);
            strict_connectivity_certified &= equality.certainty == crate::CurveCertainty::Certified;
            match equality.into_value() {
                Classification::Decided(true) => {}
                Classification::Decided(false) => {
                    return Err(ExactCurveError::invalid(
                        CurveOperation2::Construction,
                        adjacent[1].family(),
                        CurveError::DisconnectedCurvePath,
                    ));
                }
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Construction,
                        adjacent[1].family(),
                        reason,
                    ));
                }
            }
        }
        ExactCurveError::decided(
            CurveOperation2::Construction,
            crate::policy::decided_after_work(()),
        )?;
        Self::from_connected_curves(
            curves,
            Some(if strict_connectivity_certified {
                policy.strict_counterpart()
            } else {
                policy.retained_object_policy()
            }),
            strict_closure_certified.then_some(CurveContext::STRICT),
        )
        .map_err(|cause| {
            ExactCurveError::invalid_unattributed(CurveOperation2::Construction, cause)
        })
    }

    /// Returns curves in traversal order.
    pub fn curves(&self) -> &[Curve2] {
        &self.data.curves
    }

    /// Returns the exact path start point.
    pub fn start(&self) -> CurvePoint2 {
        self.data.curves[0].start()
    }

    /// Returns the exact path end point.
    pub fn end(&self) -> CurvePoint2 {
        self.data
            .curves
            .last()
            .expect("validated path is nonempty")
            .end()
    }

    /// A transported path still promises all original junctions. Consume
    /// their qualification in this operation or recheck them under the
    /// requested policy. An open path has no closing seam to prove.
    fn require_transport_connectivity(
        &self,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<()> {
        let proof = validate_curve_path_connectivity(self, policy)
            .map_err(|error| error.with_operation(operation))?;
        ExactCurveError::decided(operation, proof)
    }

    /// Returns the same connected path with traversal direction reversed.
    ///
    /// Reuses compatible internal join evidence. If the current policy requires
    /// stronger evidence, a junction that cannot be reestablished blocks reversal.
    pub fn reversed(&self) -> crate::ExactCurveResult<Self> {
        self.reversed_with_policy(&crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::reversed`] under an explicit predicate policy.
    pub(crate) fn reversed_with_policy(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_curve_operation(CurveOperation2::Reversal, None, policy, |attempt| {
            self.reversed_raw(attempt)
        })
    }

    /// Recheck or replay the internal joins before reversing both the path order and
    /// each individual traversal.
    pub(crate) fn reversed_raw(&self, policy: &CurveContext) -> ExactCurveResult<Self> {
        self.require_transport_connectivity(CurveOperation2::Reversal, policy)?;
        let curves = ExactCurveError::decided(
            CurveOperation2::Reversal,
            crate::storage::collect_exact(
                self.curves()
                    .iter()
                    .rev()
                    .map(|curve| curve.reversed_raw(policy)),
            )?,
        )?;
        Self::from_connected_curves(
            curves,
            self.data.connectivity_policy,
            self.data.closure_policy,
        )
        .map_err(|cause| ExactCurveError::invalid_unattributed(CurveOperation2::Reversal, cause))
    }

    /// Applies an exact planar similarity to every curve in the connected path.
    ///
    /// Requires the original joins to hold under the current policy. A qualified
    /// input may require fresh endpoint comparisons before the map can proceed.
    pub fn transform_similarity(&self, transform: &Similarity2) -> crate::ExactCurveResult<Self> {
        self.transform_similarity_with_policy(transform, &crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::transform_similarity`] under an explicit predicate policy.
    pub(crate) fn transform_similarity_with_policy(
        &self,
        transform: &Similarity2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Self>> {
        resolve_curve_operation(CurveOperation2::Transformation, None, policy, |attempt| {
            self.transform_similarity_raw(transform, attempt)
        })
    }

    /// Require the input connectivity evidence before transporting the ordered curves
    /// through a common similarity.
    pub(crate) fn transform_similarity_raw(
        &self,
        transform: &Similarity2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        self.require_transport_connectivity(CurveOperation2::Transformation, policy)?;
        let curves = ExactCurveError::decided(
            CurveOperation2::Transformation,
            crate::storage::collect_exact(
                self.curves()
                    .iter()
                    .map(|curve| curve.transform_similarity_raw(transform, policy)),
            )?,
        )?;
        Self::from_connected_curves(
            curves,
            self.data.connectivity_policy,
            self.data.closure_policy,
        )
        .map_err(|cause| {
            ExactCurveError::invalid_unattributed(CurveOperation2::Transformation, cause)
        })
    }

    /// Solves and applies an exact chord-setback chamfer at one path vertex.
    ///
    /// Each nonnegative setback is the Euclidean chord distance from the
    /// original corner along its incident curve. All selected cuts and their
    /// point witnesses remain exact in the returned path and can be reused by
    /// later operations. Finite trimming searches the complete authored
    /// domain, including selected major arcs and every spline span. Internal
    /// chart boundaries do not become trim limits or duplicate contacts;
    /// reconstruction retains the chart on the surviving side of each cut.
    ///
    /// [`CurveCornerMode2::TrimOrExtend`] includes incident support extensions,
    /// with rational extensions stopping at the first pole. Circular
    /// extensions exclude every closed authored sweep on the same support,
    /// including its endpoints and contacts on other spline charts. Exact
    /// circle contacts retain their point evidence through chart inversion
    /// and reconstruction. Candidates are returned in deterministic order.
    /// Reconstruction shares the exact chain
    /// machinery used by regions, with a native scalar specialization where
    /// its coordinates and parameters are already available.
    ///
    /// A cancelled or exhausted work scope blocks publication, including a
    /// no-solution result. A refused reservation for contacts or surviving
    /// candidates reports `StorageUnavailable` and discards the entire set.
    /// Retry in a fresh scope with sufficient resources.
    pub fn chamfer_vertex_by_setbacks(
        &self,
        vertex_index: usize,
        previous_setback: Real,
        next_setback: Real,
        mode: CurveCornerMode2,
    ) -> crate::ExactCurveResult<CurveCornerSolutions2<Self>> {
        self.chamfer_vertex_by_setbacks_with_policy(
            vertex_index,
            previous_setback,
            next_setback,
            mode,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::chamfer_vertex_by_setbacks`] under an explicit predicate policy.
    pub(crate) fn chamfer_vertex_by_setbacks_with_policy(
        &self,
        vertex_index: usize,
        previous_setback: Real,
        next_setback: Real,
        mode: CurveCornerMode2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurveCornerSolutions2<Self>>> {
        resolve_corner_edit(CurveOperation2::Chamfer, policy, |attempt| {
            self.chamfer_vertex_by_setbacks_raw(
                vertex_index,
                previous_setback,
                next_setback,
                mode,
                attempt,
            )
        })
    }

    /// Validate the incident curves and nonnegative distances, then pair
    /// admissible cuts in the authored charts. Discard collapsed or crossed
    /// pairs and rebuild the others, retaining selected points where needed.
    /// The caller supplies the predicate observation and work checks.
    pub(crate) fn chamfer_vertex_by_setbacks_raw(
        &self,
        vertex_index: usize,
        previous_setback: Real,
        next_setback: Real,
        mode: CurveCornerMode2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveCornerSolutions2<Self>> {
        let (previous_index, next_index) =
            self.corner_curve_indices(vertex_index, CurveOperation2::Chamfer, policy)?;
        let previous = &self.data.curves[previous_index];
        let next = &self.data.curves[next_index];
        let previous_sign = validate_corner_design_value(
            &previous_setback,
            CurveOperation2::Chamfer,
            previous.family(),
            policy,
        )?;
        let next_sign = validate_corner_design_value(
            &next_setback,
            CurveOperation2::Chamfer,
            next.family(),
            policy,
        )?;
        if previous_sign == RealSign::Zero && next_sign == RealSign::Zero {
            return Ok(CurveCornerSolutions2::NoSolution(
                CurveCornerNoSolution2::ZeroDesignValue,
            ));
        }
        let mut previous_source = crate::bezier_region::CornerCarrierPreparation2::from_curve(
            previous,
            true,
            CurveOperation2::Chamfer,
        )?;
        let mut next_source = crate::bezier_region::CornerCarrierPreparation2::from_curve(
            next,
            false,
            CurveOperation2::Chamfer,
        )?;
        previous_source.prepare(CurveOperation2::Chamfer, policy)?;
        next_source.prepare(CurveOperation2::Chamfer, policy)?;
        let previous_carrier =
            previous_source.exact_carrier(true, CurveOperation2::Chamfer, policy)?;
        let next_carrier = next_source.exact_carrier(false, CurveOperation2::Chamfer, policy)?;
        let previous_retained_arc = previous_carrier.retained_rational_arc().cloned();
        let next_retained_arc = next_carrier.retained_rational_arc().cloned();
        let previous_cuts = previous.chamfer_cuts_in_authored_domain(
            previous_carrier,
            previous_source.source_chart(),
            &previous_setback,
            previous_sign,
            true,
            mode,
            policy,
        );
        let solutions = combine_chamfer_cuts(
            previous_cuts,
            || {
                next.chamfer_cuts_in_authored_domain(
                    next_carrier,
                    next_source.source_chart(),
                    &next_setback,
                    next_sign,
                    false,
                    mode,
                    policy,
                )
            },
            previous.family(),
            policy,
        )?;
        let reconstruct = |solution: ChamferCorner2| {
            if previous_index == next_index
                && !previous.corner_cuts_leave_authored_interval(
                    &solution.previous,
                    &solution.next,
                    CurveOperation2::Chamfer,
                    policy,
                )?
            {
                return Ok(None);
            }
            if !corner_has_native_reconstruction(
                previous,
                &solution.previous,
                previous_retained_arc.as_deref(),
            ) || !corner_has_native_reconstruction(
                next,
                &solution.next,
                next_retained_arc.as_deref(),
            ) {
                return self.reconstruct_selected_chamfer(
                    previous_index,
                    next_index,
                    solution,
                    previous_retained_arc.as_deref(),
                    next_retained_arc.as_deref(),
                    policy,
                );
            }
            let previous_point = solution.previous.exact_point().cloned().ok_or_else(|| {
                ExactCurveError::blocked(
                    CurveOperation2::Chamfer,
                    previous.family(),
                    crate::UncertaintyReason::Unsupported,
                )
            })?;
            let next_point = solution.next.exact_point().cloned().ok_or_else(|| {
                ExactCurveError::blocked(
                    CurveOperation2::Chamfer,
                    next.family(),
                    crate::UncertaintyReason::Unsupported,
                )
            })?;
            let chamfer = LineSeg2::try_new(previous_point, next_point)
                .and_then(Curve2::try_from)
                .map_err(|cause| {
                    ExactCurveError::invalid(CurveOperation2::Chamfer, previous.family(), cause)
                })?;
            if previous_index == next_index {
                return self
                    .with_single_curve_corner_replaced(
                        previous_index,
                        &solution.previous,
                        &solution.next,
                        chamfer,
                        CurveOperation2::Chamfer,
                        policy,
                    )
                    .map(Some);
            }
            let previous_trim = materialize_corner_side(
                previous,
                &solution.previous,
                true,
                CurveOperation2::Chamfer,
                policy,
            )?;
            let next_trim = materialize_corner_side(
                next,
                &solution.next,
                false,
                CurveOperation2::Chamfer,
                policy,
            )?;
            self.with_corner_replaced(
                vertex_index,
                previous_index,
                next_index,
                previous_trim,
                chamfer,
                next_trim,
                CurveOperation2::Chamfer,
                policy,
            )
            .map(Some)
        };
        let mut order = ChamferOrder::default();
        let paths = filter_map_corner_solutions(CurveOperation2::Chamfer, solutions, |solution| {
            order.record(
                solution.previous.placement,
                solution.next.placement,
                reconstruct(solution)?,
            )
        })?;
        Ok(order.finish(paths))
    }

    /// Solves and applies an exact circular fillet of the requested radius.
    ///
    /// Fillet centers are intersections of equal signed-radius offsets of the
    /// two incident curves. Both modes search every finite rational chart of
    /// selected source restrictions, polynomial B-splines and NURBS. Authored
    /// endpoints remain open; an internal seam belongs to the side surviving
    /// the trim, including its one-sided tangent. Distinct source locations
    /// remain distinct candidates, and two cuts on one closed authored curve
    /// must leave a nonempty interval.
    ///
    /// Lines, circular arcs and retained exact line/circle images preserve
    /// their direct support kernels. General Bezier pairs use certified
    /// analytic-parallel incidence and retain selected contact evidence for
    /// subsequent operations. A radius leaving a continuous family requires
    /// additional exact center or contact constraints in [`CurveFillet2`].
    /// Contact parameters use the incident input curves' charts. Stationary
    /// contacts retain the one-sided tangent of the source that survives the
    /// cut; a vanishing authored derivative does not discard that contact.
    ///
    /// `TrimOrExtend` additionally extends each incident boundary chart;
    /// other charts keep their finite domains. Bezier extensions search the
    /// endpoint-adjacent regular cells, stopping at poles or source-speed
    /// zeros. A circular contact already owned by the closed authored sweep
    /// cannot be republished as an extension. Certified circular charts use
    /// their full projective continuation even with a noncircular partner.
    /// A selected incident restriction whose carrier does not retain that
    /// circular support still uses its analytic incident domain.
    ///
    /// A cancelled or exhausted work scope blocks publication, including a
    /// no-solution result. A refused reservation for contacts or surviving
    /// candidates reports `StorageUnavailable` and discards the entire set.
    /// Retry in a fresh scope with sufficient resources.
    pub fn fillet_vertex(
        &self,
        vertex_index: usize,
        request: &CurveFillet2,
        mode: CurveCornerMode2,
    ) -> crate::ExactCurveResult<CurveCornerSolutions2<Self>> {
        self.fillet_vertex_with_policy(
            vertex_index,
            request,
            mode,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::fillet_vertex`] under an explicit predicate policy.
    pub(crate) fn fillet_vertex_with_policy(
        &self,
        vertex_index: usize,
        request: &CurveFillet2,
        mode: CurveCornerMode2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<CurveCornerSolutions2<Self>>> {
        resolve_corner_edit(CurveOperation2::Fillet, policy, |attempt| {
            self.fillet_vertex_raw(vertex_index, request, mode, attempt)
        })
    }

    /// Validate the radius and select contacts across all finite charts or
    /// use one incident carrier pair. Map accepted solutions back into the
    /// path. The caller owns work checks and the certainty observation.
    pub(crate) fn fillet_vertex_raw(
        &self,
        vertex_index: usize,
        request: &CurveFillet2,
        mode: CurveCornerMode2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveCornerSolutions2<Self>> {
        let radius = &request.radius;
        let (previous_index, next_index) =
            self.corner_curve_indices(vertex_index, CurveOperation2::Fillet, policy)?;
        let previous = &self.data.curves[previous_index];
        let next = &self.data.curves[next_index];
        let radius_sign = validate_corner_design_value(
            radius,
            CurveOperation2::Fillet,
            previous.family(),
            policy,
        )?;
        if radius_sign == RealSign::Zero {
            return Ok(CurveCornerSolutions2::NoSolution(
                CurveCornerNoSolution2::ZeroDesignValue,
            ));
        }
        if let Some(solutions) = self.fillets_in_authored_domain(
            vertex_index,
            previous_index,
            next_index,
            request,
            mode,
            policy,
        )? {
            return Ok(solutions);
        }
        let mut previous_source = crate::bezier_region::CornerCarrierPreparation2::from_curve(
            previous,
            true,
            CurveOperation2::Fillet,
        )?;
        let mut next_source = crate::bezier_region::CornerCarrierPreparation2::from_curve(
            next,
            false,
            CurveOperation2::Fillet,
        )?;
        previous_source.prepare(CurveOperation2::Fillet, policy)?;
        next_source.prepare(CurveOperation2::Fillet, policy)?;
        let previous_carrier =
            previous_source.exact_carrier(true, CurveOperation2::Fillet, policy)?;
        let next_carrier = next_source.exact_carrier(false, CurveOperation2::Fillet, policy)?;
        let previous_retained_arc = previous_carrier.retained_rational_arc().cloned();
        let next_retained_arc = next_carrier.retained_rational_arc().cloned();
        let placement = curve_fillet::PathFilletPlacement2::new(
            self,
            vertex_index,
            [previous_index, next_index],
            [previous_source.source_chart(), next_source.source_chart()],
            [None, None],
            [previous_retained_arc, next_retained_arc],
            [
                previous_source.promoted_parallel(),
                next_source.promoted_parallel(),
            ],
            [None, None],
        );
        let binding = placement.constraints(request);
        let solutions = solve_exact_fillet_corner(
            previous_carrier,
            next_carrier,
            radius,
            radius_sign,
            mode,
            false,
            previous.family(),
            next.family(),
            Some(&binding),
            policy,
        )?;
        filter_map_corner_solutions(CurveOperation2::Fillet, solutions, |solution| {
            placement.publish(solution, radius, policy)
        })
    }

    /// Find the incoming and outgoing curves at a vertex. Index zero joins
    /// the last curve to the first and requires certified closure.
    fn corner_curve_indices(
        &self,
        vertex_index: usize,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<(usize, usize)> {
        let curve_count = self.data.curves.len();
        if vertex_index >= curve_count {
            return Err(ExactCurveError::invalid(
                operation,
                self.data.curves[0].family(),
                CurveError::InvalidCurveRange,
            ));
        }
        if vertex_index == 0 {
            certify_closed_path(self, operation, policy)?;
            return Ok((curve_count - 1, 0));
        }
        Ok((vertex_index - 1, vertex_index))
    }

    /// At a single-curve seam, place the new connector first and follow it with the
    /// surviving interval of the original traversal.
    /// Reserve one connector slot plus the surviving body. A refused
    /// reservation blocks the edit before path validation.
    fn with_single_curve_corner_replaced(
        &self,
        curve_index: usize,
        previous_cut: &CornerCut2,
        next_cut: &CornerCut2,
        inserted: Curve2,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let body = materialize_single_curve_corner_body(
            &self.data.curves[curve_index],
            previous_cut,
            next_cut,
            operation,
            policy,
        )?;
        let mut curves =
            corner_storage(operation, crate::storage::workspace(body.curve_count() + 1))?;
        curves.push(inserted);
        body.append_to(&mut curves);
        Self::try_new_raw(curves, policy).map_err(|error| remap_operation(error, operation))
    }

    /// Splice the connector between the cut neighbors in traversal order, starting with
    /// the connector when editing the closing seam. Reserve both spline
    /// continuations, if present, before moving either side. Storage and
    /// validation failures retain the requested edit operation.
    #[allow(clippy::too_many_arguments)]
    fn with_corner_replaced(
        &self,
        vertex_index: usize,
        previous_index: usize,
        next_index: usize,
        previous_trim: MaterializedCornerSide2,
        inserted: Curve2,
        next_trim: MaterializedCornerSide2,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let slots = self.data.curves.len()
            + previous_trim.extra_curve_count()
            + next_trim.extra_curve_count()
            + 1;
        let mut curves = corner_storage(operation, crate::storage::workspace(slots))?;
        if vertex_index == 0 {
            curves.push(inserted);
            debug_assert_ne!(previous_index, next_index);
            next_trim.append_to(&mut curves);
            if next_index + 1 < previous_index {
                curves.extend(
                    self.data.curves[next_index + 1..previous_index]
                        .iter()
                        .cloned(),
                );
            }
            previous_trim.append_to(&mut curves);
        } else {
            curves.extend(self.data.curves[..previous_index].iter().cloned());
            previous_trim.append_to(&mut curves);
            curves.push(inserted);
            next_trim.append_to(&mut curves);
            curves.extend(self.data.curves[next_index + 1..].iter().cloned());
        }
        Self::try_new_raw(curves, policy).map_err(|error| remap_operation(error, operation))
    }

    /// Borrows conservative exact bounds retained across all immutable path curves.
    ///
    /// Only successful strict bounds are cached; a failed attempt can be retried.
    pub fn bounds(&self) -> ExactCurveResult<&Aabb2> {
        decided_bounds(
            resolve_cached_evaluation(&self.data.bounds, &CurveContext::STRICT, |_| {
                let mut bounds = self.data.curves[0].bounds()?.clone();
                for curve in &self.data.curves[1..] {
                    bounds = decided_bounds(bounds.union(curve.bounds()?), curve.family())?;
                }
                Ok::<_, ExactCurveError>(Classification::Decided(bounds))
            })?,
            self.data.curves[0].family(),
        )
    }

    /// Classifies an exact point against this closed path.
    ///
    /// Native full circles use their radial predicate directly. Other paths
    /// reuse the retained exact Bezier boundary classifier.
    pub fn classify_point(
        &self,
        point: &CurvePoint2,
    ) -> crate::ExactCurveResult<ContourPointLocation> {
        self.classify_point_with_policy(point, &crate::policy::principal_context())
            .and_then(|outcome| {
                crate::ExactCurveError::decided(
                    crate::CurveOperation2::Classification,
                    outcome.into_value(),
                )
            })
    }

    /// [`Self::classify_point`] under an explicit predicate policy.
    pub(crate) fn classify_point_with_policy(
        &self,
        point: &CurvePoint2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<Classification<ContourPointLocation>>> {
        resolve_certified_operation(policy, |attempt| {
            if let Some(coordinates) = point.coordinates() {
                match self.classify_point_raw(coordinates, attempt)? {
                    Classification::Uncertain(
                        crate::UncertaintyReason::Unsupported | crate::UncertaintyReason::Boundary,
                    ) => {}
                    outcome => return Ok(outcome),
                }
            }
            // A path retains its trace, including zero-area retracing. Use its
            // raw loop and parity semantics; region regularization could erase it.
            let raw = match crate::CurveRegion2::try_from_boundary_paths_raw(
                std::slice::from_ref(self),
                attempt,
            ) {
                Ok(raw) => raw,
                Err(ExactCurveError::Blocked(blocker)) => {
                    return Ok(Classification::Uncertain(blocker.reason()));
                }
                Err(error) => {
                    return Err(remap_operation(error, CurveOperation2::Classification));
                }
            };
            crate::bezier_region::classify_point_evidence_against_retained_loop(
                &raw, 0, point, attempt,
            )
            .map_err(|cause| {
                ExactCurveError::invalid(
                    CurveOperation2::Classification,
                    self.curves()[0].family(),
                    cause,
                )
            })
        })
    }

    /// Classify against a closed path using native disk or arc-and-chord predicates
    /// where applicable and the validated boundary otherwise. Preserve join
    /// qualification on shortcut results.
    pub(crate) fn classify_point_raw(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<ContourPointLocation>> {
        crate::policy::classify_result_with_work(|| {
            if let [curve] = self.curves()
                && let Some(CurveGeometry2::CircularArc(arc)) = curve.geometry()
                && crate::classify::is_zero(&arc.start().distance_squared(arc.end()), policy)
                    == Some(true)
            {
                let radial_delta = point.distance_squared(arc.center()) - arc.radius_squared_ref();
                return Ok(match crate::classify::real_sign(&radial_delta, policy) {
                    Some(hyperreal::RealSign::Negative) => {
                        Classification::Decided(ContourPointLocation::Inside)
                    }
                    Some(hyperreal::RealSign::Zero) => {
                        Classification::Decided(ContourPointLocation::Boundary)
                    }
                    Some(hyperreal::RealSign::Positive) => {
                        Classification::Decided(ContourPointLocation::Outside)
                    }
                    None => Classification::Uncertain(crate::UncertaintyReason::RealSign),
                });
            }
            if let Some((arc_curve, arc, chord)) = native_arc_chord_path(self) {
                decided!(
                    validate_curve_path_connectivity(self, policy)
                        .map_err(|error| error.with_operation(CurveOperation2::Classification))?,
                    Ok
                );
                match classify_native_arc_chord_path(arc_curve, arc, chord, point, policy)? {
                    Classification::Decided(location) => {
                        return Ok(Classification::Decided(location));
                    }
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Ok(Classification::Uncertain(reason));
                    }
                    Classification::Uncertain(_) => {}
                }
            }

            let boundary = decided!(
                self.boundary_loop_raw(policy)
                    .map_err(|error| remap_operation(error, CurveOperation2::Classification))?,
                Ok
            );
            boundary.classify_point_raw(point, policy).map_err(|cause| {
                ExactCurveError::invalid(
                    CurveOperation2::Classification,
                    self.curves()[0].family(),
                    cause,
                )
            })
        })
    }

    /// Promotes this path once and borrows exact native Bezier fragments in traversal order.
    #[inline(always)]
    pub fn native_bezier_fragments(&self) -> crate::ExactCurveResult<&[NativeBezierFragment2]> {
        self.native_bezier_fragments_with_policy(&crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::native_bezier_fragments`] under an explicit predicate policy.
    pub(crate) fn native_bezier_fragments_with_policy(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<&[NativeBezierFragment2]>> {
        resolve_certified_operation(policy, |attempt| {
            match self.native_bezier_fragments_raw(attempt)? {
                Classification::Decided(fragments) => Ok(fragments),
                Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                    CurveOperation2::NativeTopology,
                    self.data.curves[0].family(),
                    reason,
                )),
            }
        })
    }

    /// Cache the complete sequence of native fragments in path order. A refused lookup
    /// during either pass prevents publication.
    #[inline]
    pub(crate) fn native_bezier_fragments_raw(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<&[NativeBezierFragment2]>> {
        self.collect_native_fragments(policy, Curve2::native_bezier_fragments_raw)
    }

    /// Size the flattened path and then copy the same immutable spans.
    /// The lookup must return stable spans for each curve, but a later read
    /// can still fail under cancellation or work denial. Cache only a
    /// complete traversal, with no partially copied prefix on refusal.
    fn collect_native_fragments<'a>(
        &'a self,
        policy: &CurveContext,
        mut lookup: impl FnMut(
            &'a Curve2,
            &CurveContext,
        ) -> ExactCurveResult<Classification<&'a [NativeBezierFragment2]>>,
    ) -> ExactCurveResult<Classification<&'a [NativeBezierFragment2]>> {
        Ok(
            match resolve_cached_evaluation(
                &self.data.native_bezier_fragments,
                policy,
                |attempt| {
                    let mut capacity = 0_usize;
                    for curve in &self.data.curves {
                        let native = decided!(lookup(curve, attempt)?, Ok);
                        let Some(total) = capacity.checked_add(native.len()) else {
                            return Ok(Classification::Uncertain(
                                crate::UncertaintyReason::StorageUnavailable,
                            ));
                        };
                        capacity = total;
                    }
                    let mut fragments = decided!(crate::storage::workspace(capacity), Ok);
                    for curve in &self.data.curves {
                        let native = decided!(lookup(curve, attempt)?, Ok);
                        fragments.extend_from_slice(native);
                    }
                    Ok(Classification::Decided(fragments))
                },
            )? {
                Classification::Decided(fragments) => Classification::Decided(fragments.as_slice()),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// Borrows the cached exact boundary of this closed path.
    ///
    /// Authored spans and generated selected curves retain their exact support,
    /// parameter and endpoint evidence. The outcome records any consumption of
    /// the `APPROXIMATE_512` terminal while validating the closed chain.
    pub fn boundary_loop(&self) -> crate::ExactCurveResult<&CurveRegionBoundaryLoop2> {
        self.boundary_loop_with_policy(&crate::policy::principal_context())
            .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::boundary_loop`] under an explicit predicate policy.
    pub(crate) fn boundary_loop_with_policy(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<&CurveRegionBoundaryLoop2>> {
        resolve_certified_operation(policy, |attempt| match self.boundary_loop_raw(attempt)? {
            Classification::Decided(boundary) => Ok(boundary),
            Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                CurveOperation2::Arrangement,
                self.data.curves[0].family(),
                reason,
            )),
        })
    }

    /// Borrow or construct the policy-qualified closed boundary and report construction
    /// failures as arrangement errors.
    pub(crate) fn boundary_loop_raw(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<&CurveRegionBoundaryLoop2>> {
        resolve_cached_evaluation(&self.data.boundary_loop, policy, |attempt| {
            CurveRegionBoundaryLoop2::from_path(self, attempt)
        })
        .map_err(|error| error.with_operation(CurveOperation2::Arrangement))
    }
}

/// Consume a compatible connectivity or closure proof. A stricter
/// pass must recheck the geometry if the original proof was qualified.
pub(crate) fn replay_path_certificate(
    retained: Option<CurveContext>,
    policy: &CurveContext,
) -> bool {
    retained.is_some_and(|retained| {
        matches!(
            policy.consume_retained_policy(retained),
            Classification::Decided(())
        )
    })
}

/// Require both adjacent continuity and a closed seam for arrangement.
/// A proved gap is invalid. An undecided junction retains its blocker.
pub(crate) fn validate_closed_curve_path_connectivity(
    path: &CurvePath2,
    policy: &CurveContext,
) -> ExactCurveResult<Classification<()>> {
    match validate_curve_path_connectivity(path, policy)? {
        Classification::Decided(()) => {}
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    }
    match curve_path_is_closed(path, policy) {
        Classification::Decided(true) => Ok(Classification::Decided(())),
        Classification::Decided(false) => Err(ExactCurveError::invalid(
            CurveOperation2::Arrangement,
            path.curves()[0].family(),
            CurveError::OpenCurvePath,
        )),
        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
    }
}

/// Replay consecutive junctions when the retained path certificate cannot
/// be consumed. Leave the seam to the caller, since open paths are valid.
pub(crate) fn validate_curve_path_connectivity(
    path: &CurvePath2,
    policy: &CurveContext,
) -> ExactCurveResult<Classification<()>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    if !replay_path_certificate(path.data.connectivity_policy, policy) {
        for adjacent in path.curves().windows(2) {
            match adjacent[0].end().same_point(&adjacent[1].start(), policy) {
                Classification::Decided(true) => {}
                Classification::Decided(false) => {
                    return Err(ExactCurveError::invalid(
                        CurveOperation2::Arrangement,
                        adjacent[1].family(),
                        CurveError::DisconnectedCurvePath,
                    ));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
    }
    Ok(crate::policy::decided_after_work(()))
}

/// Compare the final and initial endpoints under the requested policy,
/// reusing the seam certificate only if this pass can consume its evidence.
pub(crate) fn curve_path_is_closed(
    path: &CurvePath2,
    policy: &CurveContext,
) -> Classification<bool> {
    crate::policy::classify_with_work(|| {
        if replay_path_certificate(path.data.closure_policy, policy) {
            Classification::Decided(true)
        } else {
            path.end().same_point(&path.start(), policy)
        }
    })
}

/// Recognize an arc and a line in either order when the closing seam matches
/// structurally. The caller checks their internal join.
fn native_arc_chord_path(path: &CurvePath2) -> Option<(&Curve2, &CircularArc2, &LineSeg2)> {
    if path.start() != path.end() {
        return None;
    }
    match path.curves() {
        [first, second] => match (first.geometry(), second.geometry()) {
            (Some(CurveGeometry2::CircularArc(arc)), Some(CurveGeometry2::Line(chord))) => {
                Some((first, arc, chord))
            }
            (Some(CurveGeometry2::Line(chord)), Some(CurveGeometry2::CircularArc(arc))) => {
                Some((second, arc, chord))
            }
            _ => None,
        },
        _ => None,
    }
}

/// Reject points beyond the disk, check the swept rim and distinguish the chord sides
/// using a point on the arc. Preserve undecided geometric comparisons.
fn classify_native_arc_chord_path(
    arc_curve: &Curve2,
    arc: &CircularArc2,
    chord: &LineSeg2,
    point: &Point2,
    policy: &CurveContext,
) -> ExactCurveResult<Classification<ContourPointLocation>> {
    let radial_delta = point.distance_squared(arc.center()) - arc.radius_squared_ref();
    match crate::classify::real_sign(&radial_delta, policy) {
        Some(RealSign::Positive) => {
            return Ok(Classification::Decided(ContourPointLocation::Outside));
        }
        Some(RealSign::Zero) => {
            return Ok(match arc.contains_sweep_point_with_policy(point, policy) {
                Classification::Decided(true) => {
                    Classification::Decided(ContourPointLocation::Boundary)
                }
                Classification::Decided(false) => {
                    Classification::Decided(ContourPointLocation::Outside)
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            });
        }
        Some(RealSign::Negative) => {}
        None => {
            return Ok(Classification::Uncertain(
                crate::UncertaintyReason::RealSign,
            ));
        }
    }

    let point_side = match chord.classify_point_with_policy(point, policy) {
        Classification::Decided(LineSide::On) => {
            return Ok(Classification::Decided(ContourPointLocation::Boundary));
        }
        Classification::Decided(side) => side,
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let representative = decided!(
        arc.representative_point_with_policy(policy)
            .map_err(|cause| {
                ExactCurveError::invalid(CurveOperation2::NativeTopology, arc_curve.family(), cause)
            })?,
        Ok
    );
    let arc_side = match chord.classify_point_with_policy(&representative, policy) {
        Classification::Decided(LineSide::On) => {
            return Err(ExactCurveError::invalid(
                CurveOperation2::NativeTopology,
                arc_curve.family(),
                CurveError::Topology(
                    "circular-segment arc representative lies on its chord".into(),
                ),
            ));
        }
        Classification::Decided(side) => side,
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    Ok(Classification::Decided(if point_side == arc_side {
        ContourPointLocation::Inside
    } else {
        ContourPointLocation::Outside
    }))
}

impl PartialEq for CurvePath2 {
    /// Compare the ordered curve sequence independently of path proofs and cached
    /// results.
    fn eq(&self, other: &Self) -> bool {
        self.data.curves == other.data.curves
    }
}

/// Build a one-curve path in the original native chart. Preserve
/// traversal and endpoints without requiring closure or changing families.
impl TryFrom<CurveGeometry2> for CurvePath2 {
    /// Construction can be blocked by storage refusal or interrupted work.
    type Error = ExactCurveError;

    /// Retain the original parameter lineage and pass the single span
    /// through the same path admission as [`Self::try_new`].
    fn try_from(geometry: CurveGeometry2) -> Result<Self, Self::Error> {
        let family = geometry.family();
        let curves = crate::policy::curve_result_with_work(|| {
            let curve = Curve2::try_from(geometry)?;
            crate::storage::require_slots(crate::storage::singleton(curve))
        })
        .map_err(|cause| ExactCurveError::invalid(CurveOperation2::Construction, family, cause))?;
        Self::try_new(curves)
    }
}

impl TryFrom<crate::Segment2> for Curve2 {
    /// Storage for the original parameter chart or curve was refused.
    type Error = CurveError;

    /// Preserve a directed wire segment in its native line or arc chart.
    fn try_from(segment: crate::Segment2) -> crate::CurveResult<Self> {
        match segment {
            crate::Segment2::Line(line) => Self::try_from(line),
            crate::Segment2::Arc(arc) => Self::try_from(arc),
        }
    }
}

impl TryFrom<LineSeg2> for Curve2 {
    /// Storage for the original parameter chart or curve was refused.
    type Error = CurveError;
    /// Keep the directed segment in the native affine line chart.
    fn try_from(value: LineSeg2) -> crate::CurveResult<Self> {
        Self::try_from(CurveGeometry2::Line(value))
    }
}

impl TryFrom<CircularArc2> for Curve2 {
    /// Storage for the original parameter chart or curve was refused.
    type Error = CurveError;
    /// Retain the original circle and sweep for native arc predicates.
    fn try_from(value: CircularArc2) -> crate::CurveResult<Self> {
        Self::try_from(CurveGeometry2::CircularArc(value))
    }
}

impl TryFrom<QuadraticBezier2> for Curve2 {
    /// Storage for the original parameter chart or curve was refused.
    type Error = CurveError;
    /// Keep the polynomial quadratic and its available support evidence.
    fn try_from(value: QuadraticBezier2) -> crate::CurveResult<Self> {
        Self::try_from(CurveGeometry2::QuadraticBezier(value))
    }
}

impl TryFrom<CubicBezier2> for Curve2 {
    /// Storage for the original parameter chart or curve was refused.
    type Error = CurveError;
    /// Keep the cubic in its native polynomial basis.
    fn try_from(value: CubicBezier2) -> crate::CurveResult<Self> {
        Self::try_from(CurveGeometry2::CubicBezier(value))
    }
}

impl TryFrom<RationalQuadraticBezier2> for Curve2 {
    /// Storage for the original parameter chart or curve was refused.
    type Error = CurveError;
    /// Preserve the weighted quadratic and its conic representation.
    fn try_from(value: RationalQuadraticBezier2) -> crate::CurveResult<Self> {
        Self::try_from(CurveGeometry2::RationalQuadraticBezier(value))
    }
}

impl TryFrom<CurveGeometry2> for Curve2 {
    /// Storage for the original parameter chart or curve was refused.
    type Error = CurveError;
    /// Retain the native span with its original parameter chart. Clones
    /// share both owners. If either reservation fails, return
    /// [`CurveError::StorageUnavailable`] without publishing a partial curve.
    fn try_from(value: CurveGeometry2) -> crate::CurveResult<Self> {
        let root = crate::storage::share(CurveParameterLineageRoot2::for_geometry(&value))?;
        Self::from_geometry_with_lineage(value, CurveParameterLineage2::new(root))
    }
}

impl TryFrom<BezierSubcurve2> for Curve2 {
    /// Storage for the original parameter chart or curve was refused.
    type Error = CurveError;
    /// Select the native geometry variant matching the supplied Bézier piece.
    fn try_from(value: BezierSubcurve2) -> crate::CurveResult<Self> {
        Self::try_from(CurveGeometry2::from_bezier(value))
    }
}

impl TryFrom<RationalBezier2> for Curve2 {
    /// Storage for the original parameter chart or curve was refused.
    type Error = CurveError;
    /// Keep a general rational span without reducing its degree.
    fn try_from(value: RationalBezier2) -> crate::CurveResult<Self> {
        Self::try_from(CurveGeometry2::RationalBezier(value))
    }
}

impl TryFrom<PolynomialSplineCurve2> for Curve2 {
    /// Storage for the original parameter chart or curve was refused.
    type Error = CurveError;
    /// Keep the polynomial spline intact for evaluation in its knot chart.
    fn try_from(value: PolynomialSplineCurve2) -> crate::CurveResult<Self> {
        Self::try_from(CurveGeometry2::PolynomialBSpline(value))
    }
}

impl TryFrom<NurbsCurve2> for Curve2 {
    /// Storage for the original parameter chart or curve was refused.
    type Error = CurveError;
    /// Preserve rational spline weights and the native knot domain.
    fn try_from(value: NurbsCurve2) -> crate::CurveResult<Self> {
        Self::try_from(CurveGeometry2::Nurbs(value))
    }
}

impl TryFrom<crate::BezierAlgebraicChord2> for Curve2 {
    /// A required fragment, endpoint or curve owner could not be reserved.
    type Error = CurveError;
    /// Retain the exact selected endpoints of a generated straight chord.
    fn try_from(value: crate::BezierAlgebraicChord2) -> crate::CurveResult<Self> {
        Self::from_retained_fragment(crate::BezierSplitFragment2::AlgebraicChord(value))
    }
}

impl TryFrom<crate::BezierParallelFragment2> for Curve2 {
    /// A required fragment, endpoint or curve owner could not be reserved.
    type Error = CurveError;
    /// Retain the signed normal construction and its selected source interval.
    fn try_from(value: crate::BezierParallelFragment2) -> crate::CurveResult<Self> {
        Self::from_retained_fragment(crate::BezierSplitFragment2::AnalyticParallel(value))
    }
}

impl TryFrom<crate::BezierAlgebraicCuspSemicircleFragment2> for Curve2 {
    /// A required fragment, endpoint or curve owner could not be reserved.
    type Error = CurveError;
    /// Keep the cusp semicircle's algebraic frame and restricted traversal.
    fn try_from(value: crate::BezierAlgebraicCuspSemicircleFragment2) -> crate::CurveResult<Self> {
        Self::from_retained_fragment(crate::BezierSplitFragment2::AlgebraicCuspSemicircle(value))
    }
}

impl TryFrom<crate::bezier_split::BezierSelectedFiberFragment2> for Curve2 {
    /// A required fragment, endpoint or curve owner could not be reserved.
    type Error = CurveError;
    /// Keep the shared selected fiber and its endpoint dependencies available to
    /// subsequent operations.
    fn try_from(
        value: crate::bezier_split::BezierSelectedFiberFragment2,
    ) -> crate::CurveResult<Self> {
        Self::from_retained_fragment(crate::BezierSplitFragment2::SelectedFiber(value))
    }
}

impl CurveSpanRange2 {
    /// Keep independently supplied endpoint expressions in traversal order.
    pub(crate) fn from_endpoints(start: Real, end: Real) -> Self {
        Self { start, end }
    }

    /// Construct the endpoint images when the source supplies an affine map.
    pub(crate) fn from_affine_chart(scale: &Real, offset: &Real) -> Self {
        Self {
            start: offset.clone(),
            end: offset + scale,
        }
    }

    /// Returns the public parameter images of local zero and one, in that order.
    pub fn endpoints(&self) -> (&Real, &Real) {
        (&self.start, &self.end)
    }
}

impl NativeBezierFragment2 {
    /// Returns the promoted exact native curve geometry.
    pub fn curve(&self) -> CurveGeometry2 {
        CurveGeometry2::from_bezier(self.curve.clone())
    }

    /// Borrow the local Bézier piece without cloning the geometry or changing the public
    /// chart.
    pub(crate) const fn native_curve(&self) -> &BezierSubcurve2 {
        &self.curve
    }

    /// Returns this span's exact interval in the top-level curve parameterization.
    pub fn parameter_range(&self) -> (&Real, &Real) {
        self.span_range.endpoints()
    }

    /// Returns this span's exact public parameter interval.
    pub const fn span_range(&self) -> &CurveSpanRange2 {
        &self.span_range
    }

    /// Returns whether one exact coordinate certifies this fragment's image as
    /// injective on its complete local parameter interval.
    ///
    /// A `false` result is deliberately only a missing certificate; callers
    /// that require simple-path topology must retain that distinction instead
    /// of assuming the fragment self-intersects. Cancellation or exhausted
    /// work blocks classification even if the span has a cached proof.
    /// A refused control row or coordinate workspace blocks classification
    /// before another coordinate is tried.
    pub fn has_certified_injective_axis(&self) -> crate::ExactCurveResult<bool> {
        self.has_certified_injective_axis_with_policy(&crate::policy::principal_context())
    }

    /// [`Self::has_certified_injective_axis`] under an explicit predicate policy.
    pub(crate) fn has_certified_injective_axis_with_policy(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<bool> {
        let family = crate::curve_support::subcurve_family(&self.curve);
        curve_operation_with_work(CurveOperation2::Classification, Some(family), || {
            ExactCurveError::decided_for(
                CurveOperation2::Classification,
                family,
                rationalize_subcurve(&self.curve, family)
                    .map_err(|error| error.with_operation(CurveOperation2::Classification))?
                    .has_certified_injective_axis(policy),
            )
        })
    }

    /// Publishes the prepared span as an exact curve over `[0, 1]`.
    ///
    /// The result preserves the span's native geometry and original parameter
    /// lineage. It shares the control net and root certificates, without
    /// reconstructing a spline or retaining its former owner.
    /// A refused owner or stopped work scope blocks construction. Keep a
    /// clone of the prepared span if the caller needs to retry.
    pub fn into_curve(self) -> ExactCurveResult<Curve2> {
        let geometry = CurveGeometry2::from_bezier(self.curve);
        let family = geometry.family();
        curve_operation_with_work(CurveOperation2::Construction, Some(family), || {
            Curve2::from_geometry_with_lineage(geometry, self.lineage).map_err(|cause| {
                ExactCurveError::invalid(CurveOperation2::Construction, family, cause)
            })
        })
    }
}

/// Choose a conservative enclosure from the actual carrier, combining native span boxes
/// where necessary. Propagate a blocked bound instead of omitting that span.
fn compute_curve_bounds(curve: &Curve2) -> ExactCurveResult<Aabb2> {
    if let Some(branch) = curve.polynomial_branch() {
        return branch.bounds();
    }
    let policy = crate::CurveContext::STRICT;
    if let Some(spans) = curve.restricted_source_spans(&policy, CurveOperation2::NativeTopology)? {
        let mut bounds = decided_bounds(
            crate::bezier_region::retained_fragment_query_bounds(&spans[0].fragment, &policy),
            curve.family(),
        )?;
        for span in &spans[1..] {
            let next = decided_bounds(
                crate::bezier_region::retained_fragment_query_bounds(&span.fragment, &policy),
                curve.family(),
            )?;
            bounds = decided_bounds(bounds.union(&next), curve.family())?;
        }
        return Ok(bounds);
    }
    if let Some(fragment) = curve.retained_fragment() {
        return decided_bounds(
            crate::bezier_region::retained_fragment_query_bounds(fragment, &policy),
            curve.family(),
        );
    }
    match curve.geometry() {
        Some(CurveGeometry2::Line(line)) => decided_bounds(Aabb2::from_line(line), curve.family()),
        Some(CurveGeometry2::CircularArc(arc)) => decided_bounds(
            Aabb2::from_arc(arc).map_err(|cause| {
                ExactCurveError::invalid(CurveOperation2::NativeTopology, curve.family(), cause)
            })?,
            curve.family(),
        ),
        _ => {
            let fragments = curve
                .native_bezier_fragments_for_operation(&policy, CurveOperation2::NativeTopology)?;
            let mut bounds = decided_subcurve_bounds(fragments[0].native_curve(), curve.family())?;
            for fragment in &fragments[1..] {
                let fragment_bounds =
                    decided_subcurve_bounds(fragment.native_curve(), curve.family())?;
                bounds = decided_bounds(bounds.union(&fragment_bounds), curve.family())?;
            }
            Ok(bounds)
        }
    }
}

/// Use control hulls for polynomial pieces and certified rational bounds for weighted
/// pieces, requiring a decided box.
fn decided_subcurve_bounds(
    curve: &BezierSubcurve2,
    family: CurveFamily2,
) -> ExactCurveResult<Aabb2> {
    let bounds = match curve {
        BezierSubcurve2::Quadratic(curve) => curve.control_hull_box(),
        BezierSubcurve2::Cubic(curve) => curve.control_hull_box(),
        BezierSubcurve2::RationalQuadratic(curve) => curve.certified_bounds(),
        BezierSubcurve2::Rational(curve) => curve.certified_bounds_classified(),
    };
    decided_bounds(bounds, family)
}

/// Turn an undecided enclosure into a native topology blocker for the original family.
fn decided_bounds<T>(bounds: Classification<T>, family: CurveFamily2) -> ExactCurveResult<T> {
    match bounds {
        Classification::Decided(bounds) => Ok(bounds),
        Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
            CurveOperation2::NativeTopology,
            family,
            reason,
        )),
    }
}

/// Locate the first and last closed spans containing the parameter. An unorderable
/// comparison blocks selection and a missing span rejects the parameter.
fn select_native_fragments(
    fragments: &[NativeBezierFragment2],
    parameter: &Real,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<(usize, usize)> {
    let mut first = None;
    let mut last = None;
    for (index, fragment) in fragments.iter().enumerate() {
        let (start, end) = fragment.parameter_range();
        match (
            crate::classify::compare_reals(start, parameter, policy),
            crate::classify::compare_reals(parameter, end, policy),
        ) {
            (
                Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal),
                Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal),
            ) => {
                first.get_or_insert(index);
                last = Some(index);
            }
            (Some(_), Some(_)) => {}
            _ => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    family,
                    crate::UncertaintyReason::Ordering,
                ));
            }
        }
    }
    first.zip(last).ok_or_else(|| {
        ExactCurveError::invalid(
            CurveOperation2::Evaluation,
            family,
            CurveError::InvalidCurveParameter,
        )
    })
}

/// Compare both derivative lists componentwise, distinguishing a genuine one-sided
/// difference from an undecidable scalar comparison.
fn certify_matching_derivatives(
    first: Vec<CurveDerivative2>,
    second: Vec<CurveDerivative2>,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Vec<CurveDerivative2>> {
    debug_assert_eq!(first.len(), second.len());
    for (first_derivative, second_derivative) in first.iter().zip(&second) {
        match (
            crate::classify::compare_reals(first_derivative.dx(), second_derivative.dx(), policy),
            crate::classify::compare_reals(first_derivative.dy(), second_derivative.dy(), policy),
        ) {
            (Some(std::cmp::Ordering::Equal), Some(std::cmp::Ordering::Equal)) => {}
            (Some(_), Some(_)) => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    family,
                    crate::UncertaintyReason::Boundary,
                ));
            }
            _ => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    family,
                    crate::UncertaintyReason::RealSign,
                ));
            }
        }
    }
    Ok(first)
}

/// Reattribute a lower-level error to the public operation while retaining its
/// diagnostic.
fn remap_operation(error: ExactCurveError, operation: CurveOperation2) -> ExactCurveError {
    error.with_operation(operation)
}

/// Use the authored knot interval for either spline family and the unit chart for other
/// native geometry.
fn geometry_parameter_range(geometry: &CurveGeometry2) -> ParamRange {
    let (start, end) = match geometry {
        CurveGeometry2::PolynomialBSpline(curve) => curve.parameter_domain(),
        CurveGeometry2::Nurbs(curve) => curve.parameter_domain(),
        _ => return ParamRange::new(Real::zero(), Real::one()),
    };
    ParamRange::new(start.clone(), end.clone())
}

/// Build the rational evaluator for one polynomial or weighted piece, tagging invalid
/// conversion with the source family.
pub(crate) fn rationalize_subcurve(
    curve: &BezierSubcurve2,
    family: CurveFamily2,
) -> ExactCurveResult<RationalBezier2> {
    RationalBezier2::try_from_subcurve(curve)
        .map_err(|cause| ExactCurveError::invalid(CurveOperation2::NativeTopology, family, cause))
}

/// Decompose directly stored geometry into exact native spans with source lineage.
/// Lines use a degree-elevated quadratic. A restricted or implicit carrier has
/// no direct decomposition here and returns an unsupported classification.
fn promote_native_bezier_fragments(
    curve: &Curve2,
    policy: &CurveContext,
) -> ExactCurveResult<Classification<Vec<NativeBezierFragment2>>> {
    let native_index = std::cell::Cell::new(0usize);
    let native = |native_curve, parameter_start: Real, parameter_end: Real| {
        let index = native_index.get();
        native_index.set(index + 1);
        let mut lineage = curve
            .lineage_range(&parameter_start, &parameter_end)
            .map_err(|error| error.with_operation(CurveOperation2::NativeTopology))?;
        if !matches!(
            curve.geometry(),
            Some(
                CurveGeometry2::QuadraticBezier(_)
                    | CurveGeometry2::CubicBezier(_)
                    | CurveGeometry2::RationalQuadraticBezier(_)
                    | CurveGeometry2::RationalBezier(_)
            )
        ) {
            lineage.fidelity_replay = lineage
                .record_fidelity_edit(|| ParallelFidelityEdit2::NativeSpan(index))
                .map_err(|cause| {
                    ExactCurveError::invalid(CurveOperation2::NativeTopology, curve.family(), cause)
                })?;
        }
        Ok(NativeBezierFragment2 {
            lineage,
            curve: native_curve,
            span_range: CurveSpanRange2 {
                start: parameter_start,
                end: parameter_end,
            },
        })
    };
    let single = |piece| {
        Ok(crate::storage::singleton(native(
            piece,
            Real::zero(),
            Real::one(),
        )?))
    };
    match curve.geometry() {
        None => Ok(Classification::Uncertain(
            crate::UncertaintyReason::Unsupported,
        )),
        Some(CurveGeometry2::Line(line)) => single(BezierSubcurve2::Quadratic(
            QuadraticBezier2::from_line_segment(line.clone()).map_err(|cause| {
                ExactCurveError::invalid(CurveOperation2::NativeTopology, curve.family(), cause)
            })?,
        )),
        Some(CurveGeometry2::CircularArc(value)) => {
            let decomposition = decided!(value.rational_bezier_decomposition_raw(policy)?, Ok);
            crate::storage::collect_exact(decomposition.spans().iter().map(|span| {
                let (start, end) = span.parameter_range();
                native(
                    BezierSubcurve2::RationalQuadratic(span.curve().clone()),
                    start.clone(),
                    end.clone(),
                )
            }))
        }
        Some(CurveGeometry2::QuadraticBezier(value)) => {
            single(BezierSubcurve2::Quadratic(value.clone()))
        }
        Some(CurveGeometry2::CubicBezier(value)) => single(BezierSubcurve2::Cubic(value.clone())),
        Some(CurveGeometry2::RationalQuadraticBezier(value)) => {
            single(BezierSubcurve2::RationalQuadratic(value.clone()))
        }
        Some(CurveGeometry2::RationalBezier(value)) => {
            single(BezierSubcurve2::Rational(value.clone()))
        }
        Some(CurveGeometry2::PolynomialBSpline(value)) => {
            let decomposition = decided!(value.bezier_decomposition_with_policy(policy)?, Ok);
            crate::storage::collect_exact(
                decomposition
                    .native_spans()
                    .iter()
                    .zip(decomposition.intervals())
                    .map(|(curve, (start, end))| native(curve.clone(), start.clone(), end.clone())),
            )
        }
        Some(CurveGeometry2::Nurbs(value)) => {
            let decomposition = decided!(value.bezier_decomposition_with_policy(policy)?, Ok);
            let subcurves = decided!(value.native_subcurves_raw(policy)?, Ok);
            debug_assert_eq!(decomposition.spans().len(), subcurves.len());
            crate::storage::collect_exact(decomposition.spans().iter().zip(subcurves).map(
                |(span, curve)| {
                    let (start, end) = span.knot_interval();
                    native(curve.clone(), start.clone(), end.clone())
                },
            ))
        }
    }
}

/// Find the first covering rational quadratic span and evaluate it in local units.
/// Preserve comparison, chart division and rational evaluation failures.
fn evaluate_promoted_arc(
    fragments: &[NativeBezierFragment2],
    parameter: &Real,
    policy: &CurveContext,
) -> ExactCurveResult<Point2> {
    for fragment in fragments {
        let (start, end) = fragment.parameter_range();
        let lower = crate::classify::compare_reals(start, parameter, policy);
        let upper = crate::classify::compare_reals(parameter, end, policy);
        match (lower, upper) {
            (
                Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal),
                Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal),
            ) => {
                let local = ((parameter - start) / (end - start)).map_err(|cause| {
                    ExactCurveError::invalid(
                        CurveOperation2::Evaluation,
                        CurveFamily2::CircularArc,
                        cause.into(),
                    )
                })?;
                let BezierSubcurve2::RationalQuadratic(curve) = fragment.native_curve() else {
                    return Err(ExactCurveError::invalid(
                        CurveOperation2::Evaluation,
                        CurveFamily2::CircularArc,
                        CurveError::Topology(
                            "circular arc promoted to a non-rational-quadratic span".into(),
                        ),
                    ));
                };
                return match curve.point_at_with_policy(local, policy) {
                    Classification::Decided(point) => Ok(point),
                    Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                        CurveOperation2::Evaluation,
                        CurveFamily2::CircularArc,
                        reason,
                    )),
                };
            }
            (Some(_), Some(_)) => {}
            _ => {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    CurveFamily2::CircularArc,
                    crate::UncertaintyReason::Ordering,
                ));
            }
        }
    }
    Err(ExactCurveError::invalid(
        CurveOperation2::Evaluation,
        CurveFamily2::CircularArc,
        CurveError::InvalidCurveParameter,
    ))
}

/// Require a scalar in the closed unit interval, distinguishing an undecided endpoint
/// comparison from an out-of-range value.
fn validate_unit_parameter(
    parameter: &Real,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<crate::classify::ClosedUnitIntervalLocation> {
    use crate::classify::ClosedUnitIntervalLocation;

    match crate::classify::closed_unit_interval_location(parameter, policy) {
        Some(ClosedUnitIntervalLocation::Outside) => Err(ExactCurveError::invalid(
            CurveOperation2::Evaluation,
            family,
            CurveError::InvalidCurveParameter,
        )),
        Some(location) => Ok(location),
        None => Err(ExactCurveError::blocked(
            CurveOperation2::Evaluation,
            family,
            crate::UncertaintyReason::Ordering,
        )),
    }
}

/// Recover an available native endpoint directly, guarding weighted endpoint access
/// against a vanishing denominator.
fn retained_native_endpoint(
    geometry: &CurveGeometry2,
    location: crate::classify::ClosedUnitIntervalLocation,
    policy: &CurveContext,
) -> Option<Point2> {
    use crate::classify::ClosedUnitIntervalLocation;

    let (endpoint, weight) = match (geometry, location) {
        (_, ClosedUnitIntervalLocation::Outside | ClosedUnitIntervalLocation::Interior) => {
            return None;
        }
        (CurveGeometry2::RationalQuadraticBezier(curve), ClosedUnitIntervalLocation::Start) => {
            (curve.start(), Some(curve.start_weight()))
        }
        (CurveGeometry2::RationalQuadraticBezier(curve), ClosedUnitIntervalLocation::End) => {
            (curve.end(), Some(curve.end_weight()))
        }
        (CurveGeometry2::RationalBezier(curve), ClosedUnitIntervalLocation::Start) => {
            (curve.start(), curve.weights().next())
        }
        (CurveGeometry2::RationalBezier(curve), ClosedUnitIntervalLocation::End) => {
            (curve.end(), curve.weights().next_back())
        }
        (geometry, ClosedUnitIntervalLocation::Start) => (geometry.start(), None),
        (geometry, ClosedUnitIntervalLocation::End) => (geometry.end(), None),
    };
    if weight.is_none_or(|weight| crate::classify::is_zero(weight, policy) == Some(false)) {
        Some(endpoint.clone())
    } else {
        None
    }
}

/// Location of a contact relative to the finite incident traversal, used to choose how
/// to rebuild its end.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum CornerPlacement2 {
    /// Keep a restricted portion up to the selected cut.
    Trim,
    /// Use the existing junction without moving this contact.
    Corner,
    /// Continue the supporting curve past the finite traversal.
    Extension,
}

/// Supply a present scalar parameter for a cut whose chart is already known.
fn exact_corner_parameter(parameter: Real) -> Option<CurveParameter2> {
    Some(CurveParameter2::from(BezierParameter2::Exact(parameter)))
}

/// One incident contact selected by the solver, before construction of the surviving
/// span.
#[derive(Clone, Debug)]
pub(crate) struct CornerCut2 {
    /// Canonical carrier-local parameter when the consuming representation
    /// needs it. Native fillet arcs may defer their sweep parameter because
    /// exact Cartesian incidence is sufficient for reconstruction.
    parameter: Option<CurveParameter2>,
    /// Exact incidence witness, possibly sharing a selected solution with the center.
    point: CurvePoint2,
    /// How the incident curve must change to reach the contact.
    placement: CornerPlacement2,
}

impl CornerCut2 {
    /// Apply an optional affine chart to an available cut parameter, including
    /// extensions outside the unit span. Preserve deferred parameters and report a
    /// blocked image.
    fn map_source_parameter(
        &mut self,
        chart: Option<(&Real, &Real)>,
        operation: CurveOperation2,
        family: CurveFamily2,
        policy: &CurveContext,
    ) -> ExactCurveResult<()> {
        if let (Some((scale, offset)), Some(parameter)) = (chart, &self.parameter) {
            self.parameter = Some(
                match parameter
                    .affine_image_unbounded(scale, offset, policy)
                    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
                {
                    Classification::Decided(parameter) => parameter,
                    Classification::Uncertain(reason) => {
                        return Err(ExactCurveError::blocked(operation, family, reason));
                    }
                },
            );
        }
        Ok(())
    }

    /// Borrow the Cartesian contact only when its coordinates already have scalar
    /// representations.
    fn exact_point(&self) -> Option<&Point2> {
        self.point.coordinates()
    }

    /// Transfer a parameterized contact to reconstruction with no replacement yet. A
    /// deferred arc cut needs its chart recovered first.
    pub(crate) fn into_retained_evidence(self) -> Option<CornerTrimCut2> {
        let parameter = self.parameter?;
        Some(CornerTrimCut2 {
            parameter,
            point: self.point,
            placement: self.placement,
            replacement: None,
        })
    }

    /// Borrow an available scalar parameter without projecting a selected solution.
    fn exact_parameter(&self) -> Option<&Real> {
        self.parameter.as_ref()?.scalar()
    }
}

/// Parameterized contact carried from corner selection into boundary reconstruction.
#[derive(Clone, Debug)]
pub(crate) struct CornerTrimCut2 {
    /// Cut value in the chart used to reconstruct the incident piece.
    pub(crate) parameter: CurveParameter2,
    /// Incidence evidence retained even when evaluating the parameter independently
    /// would require projection.
    pub(crate) point: CurvePoint2,
    /// Whether reconstruction trims, preserves the junction or extends the support.
    pub(crate) placement: CornerPlacement2,
    /// The exact replacement span, in the same chart as this cut.
    pub(crate) replacement: Option<Arc<crate::BezierSplitFragment2>>,
}

impl CornerTrimCut2 {
    /// Expose a replacement as a Bézier piece only when it has already been
    /// materialized.
    pub(crate) fn replacement_curve(&self) -> Option<&BezierSubcurve2> {
        match self.replacement.as_deref()? {
            crate::BezierSplitFragment2::Materialized { curve, .. } => Some(curve),
            _ => None,
        }
    }
}

/// Track the publication order of surviving chamfers without reordering
/// incidence, reconstruction or region normalization predicates. Already
/// grouped candidates need only four counts, including the unique case.
#[derive(Default)]
pub(crate) struct ChamferOrder {
    /// Group sizes indexed by incoming and outgoing extension bits.
    counts: [usize; 4],
    /// Empty until the first inversion. Then one group number per survivor,
    /// reused as a destination permutation at publication.
    groups: Vec<usize>,
}

impl ChamferOrder {
    /// Record only successful reconstructions, after any smooth-seam
    /// reclassification. A refused permutation blocks the entire edit.
    pub(crate) fn record<T>(
        &mut self,
        previous: CornerPlacement2,
        next: CornerPlacement2,
        candidate: Option<T>,
    ) -> ExactCurveResult<Option<T>> {
        if candidate.is_none() {
            return Ok(None);
        }
        let group = 2 * usize::from(previous == CornerPlacement2::Extension)
            + usize::from(next == CornerPlacement2::Extension);
        if self.groups.is_empty() && self.counts[group + 1..].iter().any(|&count| count != 0) {
            // The earlier groups were in order, so their counts reconstruct the prefix.
            let len = self.counts.iter().sum::<usize>() + 1;
            self.groups = ExactCurveError::decided(
                CurveOperation2::Chamfer,
                crate::policy::classification_after_work(crate::storage::workspace(len)),
            )?;
            for (index, count) in self.counts.into_iter().enumerate() {
                self.groups.extend(std::iter::repeat_n(index, count));
            }
        }
        if !self.groups.is_empty() {
            ExactCurveError::decided(
                CurveOperation2::Chamfer,
                crate::policy::classification_after_work(crate::storage::push(
                    &mut self.groups,
                    group,
                )),
            )?;
        }
        self.counts[group] += 1;
        Ok(candidate)
    }

    /// Assign consecutive destinations in discovery order within each
    /// group and apply the permutation in place. The input must contain
    /// exactly the recorded survivors, still in reconstruction order.
    pub(crate) fn finish<T>(
        mut self,
        mut solutions: CurveCornerSolutions2<T>,
    ) -> CurveCornerSolutions2<T> {
        debug_assert_eq!(
            self.counts.iter().sum::<usize>(),
            solutions.candidate_count()
        );
        if self.groups.is_empty() {
            return solutions;
        }
        let CurveCornerSolutions2::Multiple(values) = &mut solutions else {
            unreachable!("a placement inversion requires two survivors")
        };
        let mut start = 0;
        let mut offsets = self.counts.map(|count| {
            let first = start;
            start += count;
            first
        });
        for slot in &mut self.groups {
            let next = &mut offsets[*slot];
            *slot = *next;
            *next += 1;
        }
        for i in 0..values.len() {
            while self.groups[i] != i {
                let target = self.groups[i];
                self.groups.swap(i, target);
                values.swap(i, target);
            }
        }
        solutions
    }
}

/// Pair of incident cuts defining the directed straight connector.
#[derive(Clone, Debug)]
pub(crate) struct ChamferCorner2 {
    /// Departure from the incoming traversal at its chord setback.
    previous: CornerCut2,
    /// Arrival on the outgoing traversal at its chord setback.
    next: CornerCut2,
}

impl ChamferCorner2 {
    /// Return both parameterized chamfer contacts in traversal order if neither cut is
    /// deferred.
    pub(crate) fn into_retained_cut_evidence(self) -> Option<(CornerTrimCut2, CornerTrimCut2)> {
        Some((
            self.previous.into_retained_evidence()?,
            self.next.into_retained_evidence()?,
        ))
    }
}

/// Selected circular connector and the two incidences needed to trim its neighbors.
#[derive(Clone, Debug)]
pub(crate) struct FilletCorner2 {
    /// Tangency contact on the incoming support.
    previous: CornerCut2,
    /// Tangency contact on the outgoing support.
    next: CornerCut2,
    /// Common solution of the center constraints, retaining correlated algebraic
    /// coordinates.
    center: CurvePoint2,
    /// Whether traversal from the previous contact to the next follows the clockwise
    /// sweep.
    clockwise: bool,
    /// Optional construction evidence for recovering the arc without independently
    /// materializing its radials.
    retained_frame: Option<RetainedFilletFrame2>,
}

/// A radial construction anchored at one contact of a retained circular fillet.
#[derive(Clone, Debug)]
pub(crate) struct RetainedFilletFrame2 {
    /// Select the incoming contact as anchor when true and the outgoing contact
    /// otherwise.
    pub(crate) anchor_is_previous: bool,
    /// Source of the exact direction used to recover the anchor from the center.
    pub(crate) radial_frame: RetainedFilletRadialFrame2,
    /// Signed multiple of the unit direction locating the contact relative to the
    /// center.
    pub(crate) radial_distance: Real,
    /// Additional relations supplied by the center solve when available for
    /// reconstruction.
    pub(crate) anchor_evidence: Option<RetainedFilletAnchorEvidence2>,
}

/// Alternative constructions of a fillet radial that keep the required source or
/// selected field intact.
#[derive(Clone, Debug)]
pub(crate) enum RetainedFilletRadialFrame2 {
    /// A unit direction whose two scalar coordinates are directly available.
    RepresentedUnitNormal(
        /// Cartesian components of the exact normal before applying the signed radial
        /// distance.
        (Real, Real),
    ),
    /// The fillet center is arbitrary retained evidence and the local radial
    /// is one algebraic chord's exact unit left normal. This is the general
    /// projective line/line frame when neither direction is a represented
    /// `Real` vector.
    ChordNormal {
        /// Directed chord whose left normal supplies the radial.
        anchor: crate::BezierAlgebraicChord2,
        /// Predicate context retained for recovering the selected chord direction.
        policy: CurveContext,
    },
    /// Construct the radial from two concentric circles using a represented support
    /// center.
    ConcentricArc {
        /// Common center of the incident circle and the fillet center locus.
        support_center: Point2,
        /// Signed divisor converting the center displacement to the required unit
        /// direction.
        normal_denominator: Real,
    },
    /// The fillet center is a retained contact on `support`; its start radial
    /// direction is the selected support radius divided by
    /// `normal_denominator`. This keeps an independent two-field circle-pair
    /// contact compact instead of adjoining or flattening its coordinates.
    SelectedConcentric {
        /// Algebraic circle carrying the selected fillet center.
        support: crate::bezier_offset::BezierAlgebraicCuspSemicircle2,
        /// Exact choice of center on that circle, retaining its field dependencies.
        center_parameter: crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2,
        /// Signed scale dividing the support radius vector to produce a unit radial.
        normal_denominator: Real,
    },
    /// The center lies on `center_support` at `center_parameter`; its source
    /// unit left normal is the fillet's start radial direction. This retains a
    /// general non-PH frame without adjoining the selected speed square root.
    ParallelNormal {
        /// Analytic center locus with the source tangent needed for the normal.
        center_support: BezierParallel2,
        /// Parameter identifying the selected center on its parallel.
        center_parameter: CurveParameter2,
        /// Context for deciding the normal in the retained source field.
        policy: CurveContext,
    },
}

/// Center locus and available parameter from the analytic parallel intersection.
#[derive(Clone, Debug)]
pub(crate) struct RetainedFilletCenterParallel2 {
    /// Signed normal parallel used to construct this candidate center.
    pub(crate) support: BezierParallel2,
    /// The exact construction parameter on the analytic center support.
    /// Selected fibers remain local here; reconstruction must never require
    /// their degree-multiplied global projection merely to recover a tangent
    /// frame that the center solve already certified.
    pub(crate) parameter: Option<CurveParameter2>,
}

/// Tangent relations and optional source charts retained across center solving and
/// fillet publication.
#[derive(Clone, Debug)]
pub(crate) struct RetainedFilletAnchorEvidence2 {
    /// Known cross-product sign of the incident tangent directions, distinguishing the
    /// turn and parallel case.
    pub(crate) cross: Option<RealSign>,
    /// Known dot-product sign of the incident tangents, distinguishing alignment from
    /// opposition when collinear.
    pub(crate) dot: Option<RealSign>,
    /// Optional analytic center frame supplied by a represented carrier that
    /// deliberately entered the shared analytic intersection authority.
    pub(crate) center_parallel: Option<RetainedFilletCenterParallel2>,
    /// Traversal orientation of a selected analytic anchor relative to its
    /// homogeneous source tangent.
    pub(crate) source_direction: Option<RealSign>,
    /// Optional rational anchor evaluator used in place of reconstructing one from the
    /// incident span.
    pub(crate) canonical_anchor_curve: Option<RationalBezier2>,
    /// A direct arc/Bezier center whose circular cut must be recovered in the
    /// selected center fiber after the retained fillet circle is built.
    pub(crate) deferred_arc_contact: Option<RetainedDeferredArcFilletContact2>,
}

/// Information needed to recover the circular contact after selecting the center on an
/// offset support.
#[derive(Clone, Debug)]
pub(crate) struct RetainedDeferredArcFilletContact2 {
    /// Incident sweep and any selected rational restriction owning the contact.
    pub(crate) source: ExactCornerArc2,
    /// Radius of the original incident circle before applying the center offset.
    pub(crate) source_radius: Real,
    /// Oriented radius of the center locus used to invert the radial offset map.
    pub(crate) signed_center_radius: Real,
    /// Whether this arc supplies the incoming contact of the fillet.
    pub(crate) arc_is_previous: bool,
    /// Owns extension permission and whether the cut already names an
    /// authored source chart rather than a deferred canonical circle cell.
    pub(crate) domain: FilletContactDomain2,
    /// The exact full-circle center parameter selected by the common
    /// circle-pair authority. When present, retained fillet construction
    /// reuses this pair field as its radial frame instead of reconstructing
    /// the same center through a second circular-tangent solve.
    pub(crate) selected_center:
        Option<crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2>,
    /// Exact source-circle chart parameter inherited from the affine radial
    /// offset map. `None` retains the older deferred-search path used when the
    /// center solver did not traverse the circular carrier itself.
    pub(crate) contact_seed: Option<RetainedArcFilletContactSeed2>,
}

/// A known inverse image of the circular contact in a projective chart.
#[derive(Clone, Debug)]
pub(crate) struct RetainedArcFilletContactSeed2 {
    /// Identifies the particular swept or complementary cell containing the contact.
    pub(crate) cell: RetainedArcFilletContactCell2,
    /// Exact local parameter of the contact in that cell.
    pub(crate) parameter: CurveParameter2,
}

/// Distinguish cells of the original arc from cells available only for extension.
#[derive(Clone, Copy, Debug)]
pub(crate) enum RetainedArcFilletContactCell2 {
    /// One canonical projective cell of the authored circular sweep.
    Authored(
        /// Cell index in the decomposition of the source sweep.
        usize,
    ),
    /// One canonical projective cell of the complementary sweep.
    Complement(
        /// Cell index in the decomposition used to search beyond the source sweep.
        usize,
    ),
}

impl FilletCorner2 {
    /// Move both parameterized contacts, center, orientation and optional frame
    /// together. Return no record if either parameter still needs recovery.
    pub(crate) fn into_retained_cut_evidence(
        self,
    ) -> Option<(
        CornerTrimCut2,
        CornerTrimCut2,
        CurvePoint2,
        bool,
        Option<RetainedFilletFrame2>,
    )> {
        Some((
            self.previous.into_retained_evidence()?,
            self.next.into_retained_evidence()?,
            self.center,
            self.clockwise,
            self.retained_frame,
        ))
    }
}

/// Resolve storage shared by the entire edit. A path, chain or solution
/// list can span several families. Preserve the operation without assigning
/// a refusal to either side, and honor cancellation at the reservation.
pub(crate) fn corner_storage<T>(
    operation: CurveOperation2,
    storage: Classification<T>,
) -> ExactCurveResult<T> {
    ExactCurveError::decided(operation, crate::policy::classification_after_work(storage))
}

/// Attribute an undecidable cut or incidence to its original support.
/// A recorded work refusal takes precedence over a later geometric answer.
pub(crate) fn decided_corner<T>(
    value: Classification<T>,
    operation: CurveOperation2,
    family: CurveFamily2,
) -> ExactCurveResult<T> {
    ExactCurveError::decided_for(
        operation,
        family,
        crate::policy::classification_after_work(value),
    )
}

/// Collect candidates in solve order without allocating a vector for the empty or unique
/// case.
enum CornerSolutionAccumulator<T> {
    /// No candidate has survived the domain filters so far.
    Empty,
    /// A single result can still be published directly.
    One(
        /// First admissible candidate, held inline until a second arrives.
        T,
    ),
    /// A choice among several surviving candidates is required.
    Multiple(
        /// Candidates in order of discovery across all contributing systems.
        Vec<T>,
    ),
}

impl<T> CornerSolutionAccumulator<T> {
    /// Keep the first candidate inline. A second needs two slots, and
    /// further results may need growth. Refusal aborts the entire edit.
    fn push(&mut self, operation: CurveOperation2, candidate: T) -> ExactCurveResult<()> {
        match self {
            Self::Empty => *self = Self::One(candidate),
            Self::One(_) => {
                let mut values = corner_storage(operation, crate::storage::workspace(2))?;
                let Self::One(first) = std::mem::replace(self, Self::Empty) else {
                    unreachable!()
                };
                values.push(first);
                values.push(candidate);
                *self = Self::Multiple(values);
            }
            Self::Multiple(values) => {
                corner_storage(operation, crate::storage::push(values, candidate))?
            }
        }
        Ok(())
    }

    /// Expose the accumulated multiplicity, using the supplied exclusion reason only for
    /// an empty collection.
    fn finish(self, empty_reason: CurveCornerNoSolution2) -> CurveCornerSolutions2<T> {
        match self {
            Self::Empty => CurveCornerSolutions2::NoSolution(empty_reason),
            Self::One(candidate) => CurveCornerSolutions2::Unique(candidate),
            Self::Multiple(candidates) => CurveCornerSolutions2::Multiple(candidates),
        }
    }

    /// Append surviving solutions in solve order. Forward a proved
    /// exclusion to the caller and stop immediately on a storage failure.
    fn append(
        &mut self,
        operation: CurveOperation2,
        solutions: CurveCornerSolutions2<T>,
    ) -> ExactCurveResult<Option<CurveCornerNoSolution2>> {
        let reason = solutions.no_solution_reason();
        for candidate in solutions.into_candidate_iter() {
            self.push(operation, candidate)?;
        }
        Ok(reason)
    }
}

/// Ordered incident contacts with inline storage for the first two roots.
#[derive(Default)]
struct CornerCuts2 {
    /// First admissible cut in solver order, if any.
    first: Option<CornerCut2>,
    /// Second admissible cut before overflow storage is needed.
    second: Option<CornerCut2>,
    /// Distinct contacts beyond the first two in discovery order.
    overflow: Vec<CornerCut2>,
}

impl CornerCuts2 {
    /// Keep two cuts inline. Report failed growth with the incident
    /// family so callers cannot pair an incomplete set of contacts.
    fn push(
        &mut self,
        operation: CurveOperation2,
        family: CurveFamily2,
        cut: CornerCut2,
    ) -> ExactCurveResult<()> {
        if self.first.is_none() {
            self.first = Some(cut);
        } else if self.second.is_none() {
            self.second = Some(cut);
        } else {
            decided_corner(
                crate::storage::push(&mut self.overflow, cut),
                operation,
                family,
            )?;
        }
        Ok(())
    }

    /// Visit all cuts in insertion order regardless of storage location.
    fn iter(&self) -> impl Iterator<Item = &CornerCut2> {
        self.first
            .iter()
            .chain(self.second.iter())
            .chain(self.overflow.iter())
    }

    /// Visit every cut mutably in solver order for operations such as parameter
    /// remapping.
    fn iter_mut(&mut self) -> impl Iterator<Item = &mut CornerCut2> {
        self.first
            .iter_mut()
            .chain(self.second.iter_mut())
            .chain(self.overflow.iter_mut())
    }

    /// Report whether this incident side excludes every contact pair by having no cuts.
    fn is_empty(&self) -> bool {
        self.first.is_none() && self.second.is_none() && self.overflow.is_empty()
    }
}

/// Borrow a native segment or a quadratic's retained exact line image. Other carriers
/// require their own incidence predicates.
fn exact_linear_corner_line(curve: &Curve2) -> Option<&LineSeg2> {
    match curve.geometry() {
        None => None,
        Some(CurveGeometry2::Line(line)) => Some(line),
        Some(CurveGeometry2::QuadraticBezier(curve)) => curve.retained_exact_line_image(),
        Some(CurveGeometry2::CircularArc(_))
        | Some(CurveGeometry2::CubicBezier(_))
        | Some(CurveGeometry2::RationalQuadraticBezier(_))
        | Some(CurveGeometry2::RationalBezier(_))
        | Some(CurveGeometry2::PolynomialBSpline(_))
        | Some(CurveGeometry2::Nurbs(_)) => None,
    }
}

/// Prepared incident support with enough source information to return cuts in the
/// original curve's chart.
pub(crate) enum ExactCornerCarrier2<'a> {
    /// Selected branch of an implicit polynomial.
    Polynomial(
        /// Branch with its chart, selection and finite bounds.
        &'a crate::PolynomialCurveBranch2,
    ),
    /// Native affine segment with a directly usable parameterization.
    Line(
        /// Directed endpoints supplying the line and its finite extent.
        &'a LineSeg2,
    ),
    /// A certified straight image whose quadratic parameterization still owns the cut.
    PromotedLine(
        /// Quadratic carrying proof of its exact segment image.
        &'a QuadraticBezier2,
    ),
    /// Authored circle with its finite sweep.
    Arc(
        /// Native incident arc in traversal order.
        &'a CircularArc2,
    ),
    /// Recognized circular support with an independently restricted rational chart.
    RetainedRationalArc(
        /// Shared parent, selected interval and affine parameter map.
        Arc<RetainedRationalCornerArc2>,
    ),
    /// Direct polynomial or weighted Bézier piece.
    Bezier(
        /// Curve owning the original controls and reusable evaluators.
        &'a Curve2,
    ),
    /// End span chosen from a spline according to the incident side.
    NativeBezierSpan(
        /// Promoted geometry with the interval of the original spline.
        &'a NativeBezierFragment2,
    ),
    /// Generated straight connector with retained algebraic incidence.
    AlgebraicChord(
        /// Chord with its selected endpoints and supporting direction.
        &'a crate::BezierAlgebraicChord2,
    ),
    /// Normal parallel retaining the source and its regular interval.
    AnalyticParallel(
        /// Parallel construction and its restricted source chart.
        &'a crate::BezierParallelFragment2,
    ),
    /// Jointly selected support and exact source restriction.
    SelectedFiber(
        /// Source evaluator with jointly selected parameters and endpoint evidence.
        &'a crate::bezier_split::BezierSelectedFiberFragment2,
    ),
    /// Circular cusp connector with an algebraic construction frame.
    AlgebraicCusp(
        /// Selected portion of the cusp semicircle in traversal order.
        &'a crate::BezierAlgebraicCuspSemicircleFragment2,
    ),
}

/// Source of a polynomial or rational corner evaluator and its public parameter map.
#[derive(Clone, Copy, Debug)]
enum ExactCornerBezier2<'a> {
    /// A single native piece already using the unit chart.
    Direct(
        /// Owner of the direct Bézier controls.
        &'a Curve2,
    ),
    /// A local unit piece promoted from an authored interval.
    NativeSpan(
        /// Promoted span with its public parameter interval.
        &'a NativeBezierFragment2,
    ),
}

/// Circular incidence authority paired with any chart needed to reconstruct rational
/// cuts.
#[derive(Clone, Debug)]
pub(crate) enum ExactCornerArc2 {
    /// Use the sweep's native endpoint conventions.
    Native(
        /// Directed native arc defining the contact domain.
        CircularArc2,
    ),
    /// Consult the retained restriction and parameter map for contact ownership.
    RetainedRational(
        /// Shared circular chart preserving the selected source interval.
        Arc<RetainedRationalCornerArc2>,
    ),
}

/// A certified circular parent together with its actual exact interval.
/// The same range owner represents ordinary, spline, and selected charts;
/// restricting a circle never changes its full circular continuation.
#[derive(Clone, Debug)]
pub(crate) struct RetainedRationalCornerArc2 {
    /// Exact finite subset of the rational evaluator, including selected endpoints and
    /// traversal.
    pub(crate) fragment: crate::bezier_split::BezierSelectedFiberFragment2,
    /// Certified parent arc used for circular predicates and continuation.
    support: CircularArc2,
    /// Scale and offset mapping evaluator parameters back to the source curve.
    parameter_map: (Real, Real),
}

impl RetainedRationalCornerArc2 {
    /// Attach needed circular provenance and try to undo degree elevation once for
    /// subsequent inversions. Keep the original degree when no reduction applies and
    /// propagate undecided reduction.
    fn prepare_evaluator(
        evaluator: RationalBezier2,
        support: &CircularArc2,
        operation: CurveOperation2,
        family: CurveFamily2,
        policy: &CurveContext,
    ) -> ExactCurveResult<RationalBezier2> {
        let evaluator = if evaluator.retained_circular_conic().is_some()
            || matches!(
                evaluator.control_weight_sign(),
                Classification::Decided(RealSign::Positive | RealSign::Negative)
            ) {
            evaluator
        } else {
            let (implicit_conic, circular_conic) = circular_conic_provenance(support)
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?;
            evaluator.with_implicit_quadratic_conic(implicit_conic, Some(circular_conic))
        };
        // Collapse degree elevation once, before either contact enumeration
        // or publication asks for the inverse of this parameterized circle.
        match evaluator
            .materialized_quadratic_representative(policy)
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
        {
            Classification::Decided(Some(quadratic)) => RationalBezier2::try_from(&quadratic)
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause)),
            Classification::Decided(None) => Ok(evaluator),
            Classification::Uncertain(reason) => {
                Err(ExactCurveError::blocked(operation, family, reason))
            }
        }
    }

    /// Construct a circular chart from a single direct evaluator or one promoted span,
    /// retaining the affine map back to its public interval.
    fn from_source(
        source: ExactCornerBezier2<'_>,
        support: CircularArc2,
        operation: CurveOperation2,
        family: CurveFamily2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let evaluator = match source {
            ExactCornerBezier2::Direct(source) => {
                let [evaluator] = source.rational_evaluators_for_operation(policy, operation)?
                else {
                    return Err(ExactCurveError::invalid(
                        operation,
                        family,
                        CurveError::Topology(
                            "a circular chart must have one rational evaluator".into(),
                        ),
                    ));
                };
                evaluator.clone()
            }
            ExactCornerBezier2::NativeSpan(fragment) => {
                RationalBezier2::try_from_subcurve(fragment.native_curve())
                    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
            }
        };
        let evaluator = Self::prepare_evaluator(evaluator, &support, operation, family, policy)?;
        let fragment = crate::bezier_split::BezierSelectedFiberFragment2::new(
            crate::bezier_split::BezierSelectedFiberSource2::Rational(evaluator),
            CurveParameterRange2::new_validated(Real::zero().into(), Real::one().into()),
            support.start().clone().into(),
            support.end().clone().into(),
        );
        let (start, end) = source.parameter_range();
        Ok(Self {
            fragment,
            support,
            parameter_map: (end - start, start.clone()),
        })
    }

    /// Try the selected rational or strictly recognized circular parallel
    /// representation. Preserve parallel endpoint evidence and traversal, declining
    /// specialization when recognition is inconclusive.
    pub(crate) fn from_fragment(
        fragment: &crate::BezierSplitFragment2,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<Arc<Self>>> {
        match fragment {
            crate::BezierSplitFragment2::SelectedFiber(fragment) => {
                Self::from_selected(fragment, operation, policy)
            }
            crate::BezierSplitFragment2::AnalyticParallel(fragment) => {
                let family = CurveFamily2::AnalyticParallel;
                let curve = match policy
                    .strict_predicate_pass(|| {
                        fragment
                            .parallel()
                            .exact_circular_parallel_component(policy)
                    })
                    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
                {
                    Classification::Decided(Some(curve)) => curve,
                    Classification::Decided(None) | Classification::Uncertain(_) => {
                        return Ok(None);
                    }
                };
                let range = CurveParameterRange2::from_bezier_range(fragment.range().clone());
                let point = |parameter: &BezierParameter2| match fragment
                    .parallel()
                    .point_evidence_on_regular_range(&parameter.clone().into(), &range, policy)
                    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
                {
                    Classification::Decided(point) => Ok(point),
                    Classification::Uncertain(reason) => {
                        Err(ExactCurveError::blocked(operation, family, reason))
                    }
                };
                let start = point(fragment.range().start())?;
                let end = point(fragment.range().end())?;
                let selected = crate::bezier_split::BezierSelectedFiberFragment2::new(
                    crate::bezier_split::BezierSelectedFiberSource2::Rational(curve),
                    range,
                    start,
                    end,
                );
                Self::from_selected(
                    &if fragment.is_reversed() {
                        selected.reversed()
                    } else {
                        selected
                    },
                    operation,
                    policy,
                )
            }
            _ => Ok(None),
        }
    }

    /// Recognize a selected circular source and enclose exterior parameters in a finite
    /// parent chart when needed. Keep the actual selected limits, orientation and
    /// inverse chart map.
    fn from_selected(
        fragment: &crate::bezier_split::BezierSelectedFiberFragment2,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<Arc<Self>>> {
        let source = match fragment.source() {
            crate::bezier_split::BezierSelectedFiberSource2::Rational(source) => {
                std::borrow::Cow::Borrowed(source)
            }
            crate::bezier_split::BezierSelectedFiberSource2::AnalyticParallel(parallel) => {
                match policy
                    .strict_predicate_pass(|| parallel.exact_circular_parallel_component(policy))
                    .map_err(|cause| {
                        ExactCurveError::invalid(operation, CurveFamily2::AnalyticParallel, cause)
                    })? {
                    Classification::Decided(Some(source)) => std::borrow::Cow::Owned(source),
                    Classification::Decided(None) | Classification::Uncertain(_) => {
                        return Ok(None);
                    }
                }
            }
        };
        let family = CurveFamily2::RationalBezier;
        let mut support = match rational_bezier_circular_arc(&source, policy)
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
        {
            Classification::Decided(Some(support)) => support,
            Classification::Decided(None) | Classification::Uncertain(_) => return Ok(None),
        };
        let mut contained = true;
        for (parameter, boundary, outside) in [
            (
                fragment.range().start(),
                Real::zero(),
                std::cmp::Ordering::Less,
            ),
            (
                fragment.range().end(),
                Real::one(),
                std::cmp::Ordering::Greater,
            ),
        ] {
            match policy
                .strict_predicate_pass(|| parameter.cmp_by_refinement(&boundary.into(), policy))
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
            {
                Classification::Decided(order) if order != outside => {}
                Classification::Decided(_) => {
                    contained = false;
                    break;
                }
                Classification::Uncertain(_) => return Ok(None),
            }
        }
        let mut evaluator =
            Self::prepare_evaluator(source.into_owned(), &support, operation, family, policy)?;
        let mut range = fragment.range().clone();
        let mut parameter_map = (Real::one(), Real::zero());
        if !contained {
            // A finite outer interval schedules one pole-free parent chart;
            // its exact selected endpoints still decide every cut. Mapping
            // the result back preserves the authored source parameter even
            // when the surviving range lies beyond either original endpoint.
            let (lower, upper) = match crate::bezier_split::CurveParameterDomain2::new(&range, None)
                .finite_envelope(policy)
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
            {
                Classification::Decided((_, [lower, upper])) => (lower.clone(), upper.clone()),
                Classification::Uncertain(_) => return Ok(None),
            };
            let scale = &upper - &lower;
            evaluator = match policy
                .strict_predicate_pass(|| {
                    evaluator.subcurve_between_affine_exact(&lower, &upper, policy)
                })
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
            {
                Classification::Decided(evaluator) => evaluator,
                Classification::Uncertain(_) => return Ok(None),
            };
            support = match rational_bezier_circular_arc(&evaluator, policy)
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
            {
                Classification::Decided(Some(support)) => support,
                Classification::Decided(None) | Classification::Uncertain(_) => return Ok(None),
            };
            evaluator = Self::prepare_evaluator(evaluator, &support, operation, family, policy)?;
            let inverse_scale = (Real::one() / &scale)
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause.into()))?;
            let inverse_offset = -(&lower * &inverse_scale);
            let map = |parameter: &CurveParameter2| match parameter
                .affine_image_unbounded(&inverse_scale, &inverse_offset, policy)
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
            {
                Classification::Decided(parameter) => Ok(parameter),
                Classification::Uncertain(reason) => {
                    Err(ExactCurveError::blocked(operation, family, reason))
                }
            };
            range = CurveParameterRange2::new_validated(map(range.start())?, map(range.end())?);
            parameter_map = (scale, lower);
        }
        let mut retained = crate::bezier_split::BezierSelectedFiberFragment2::new(
            crate::bezier_split::BezierSelectedFiberSource2::Rational(evaluator),
            range,
            if fragment.is_reversed() {
                fragment.end_point()
            } else {
                fragment.start_point()
            }
            .clone(),
            if fragment.is_reversed() {
                fragment.start_point()
            } else {
                fragment.end_point()
            }
            .clone(),
        );
        let support = if fragment.is_reversed() {
            retained = retained.reversed();
            support
                .reversed()
                .map_err(|cause| crate::ExactCurveError::invalid(operation, family, cause))?
        } else {
            support
        };
        Ok(Some(Arc::new(Self {
            fragment: retained,
            support,
            parameter_map,
        })))
    }

    /// Borrow the circular parent for predicates that also need to consider
    /// continuation.
    pub(crate) fn support(&self) -> &CircularArc2 {
        &self.support
    }

    /// Choose the incoming end or outgoing start in the retained chart, accounting for
    /// reversed traversal.
    fn corner_parameter(&self, previous: bool) -> &CurveParameter2 {
        if previous != self.fragment.is_reversed() {
            self.fragment.range().end()
        } else {
            self.fragment.range().start()
        }
    }

    /// Map a rational chart parameter back to its original interval, preserving selected
    /// parameters through an unbounded affine image.
    fn curve_parameter(
        &self,
        parameter: &CurveParameter2,
        operation: CurveOperation2,
        family: CurveFamily2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveParameter2> {
        let (scale, offset) = &self.parameter_map;
        if scale == &Real::one() && offset == &Real::zero() {
            return Ok(parameter.clone());
        }
        if let Some(parameter) = parameter.scalar() {
            return Ok((offset + scale * parameter).into());
        }
        match parameter
            .affine_image_unbounded(scale, offset, policy)
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
        {
            Classification::Decided(parameter) => Ok(parameter),
            Classification::Uncertain(reason) => {
                Err(ExactCurveError::blocked(operation, family, reason))
            }
        }
    }

    /// Invert incidence on a rational circle in the available coordinate field. Return
    /// no preimage when absent and block ambiguous represented roots or undecided
    /// inversion.
    pub(crate) fn parameter_at_incident_point(
        source: &RationalBezier2,
        point: &CurvePoint2,
        operation: CurveOperation2,
        family: CurveFamily2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<CurveParameter2>> {
        let result = if let Some(point) = point.coordinates() {
            match source
                .retained_circle_point_parameters(point, policy)
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
            {
                Classification::Decided(parameters) => {
                    let parameter = match parameters.as_slice() {
                        [] => None,
                        [parameter] => Some(parameter.clone().into()),
                        _ => {
                            return Err(ExactCurveError::blocked(
                                operation,
                                family,
                                crate::UncertaintyReason::Boundary,
                            ));
                        }
                    };
                    Classification::Decided(parameter)
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            }
        } else {
            crate::bezier_offset::quadratic_conic_parameter_at_incident_point(point, source, policy)
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
        };
        match result {
            Classification::Decided(parameter) => Ok(parameter),
            Classification::Uncertain(reason) => {
                Err(ExactCurveError::blocked(operation, family, reason))
            }
        }
    }

    /// Filter a known incident point by selected range, corner ownership and extension
    /// permission. For continuation beyond the chart retain the point and the junction
    /// parameter.
    fn cut_at_incident_point(
        &self,
        point: CurvePoint2,
        previous: bool,
        mode: CurveCornerMode2,
        include_corner: bool,
        operation: CurveOperation2,
        family: CurveFamily2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<CornerCut2>> {
        let source = self
            .fragment
            .rational_curve()
            .expect("a rational circular chart");
        if let Some(parameter) =
            Self::parameter_at_incident_point(source, &point, operation, family, policy)?
        {
            let compare = |boundary: &CurveParameter2| match parameter
                .cmp_by_refinement(boundary, policy)
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
            {
                Classification::Decided(order) => Ok(order),
                Classification::Uncertain(reason) => {
                    Err(ExactCurveError::blocked(operation, family, reason))
                }
            };
            let start_order = compare(self.fragment.range().start())?;
            let end_order = compare(self.fragment.range().end())?;
            if start_order.is_eq() || end_order.is_eq() {
                if !include_corner || !compare(self.corner_parameter(previous))?.is_eq() {
                    return Ok(None);
                }
            } else if !start_order.is_gt() || !end_order.is_lt() {
                if mode != CurveCornerMode2::TrimOrExtend {
                    return Ok(None);
                }
                return Ok(Some(CornerCut2 {
                    point,
                    parameter: Some(self.curve_parameter(&parameter, operation, family, policy)?),
                    placement: CornerPlacement2::Extension,
                }));
            }
            return Ok(Some(CornerCut2 {
                point,
                parameter: Some(self.curve_parameter(&parameter, operation, family, policy)?),
                placement: CornerPlacement2::Trim,
            }));
        }
        if mode != CurveCornerMode2::TrimOrExtend {
            return Ok(None);
        }
        Ok(Some(CornerCut2 {
            point,
            parameter: Some(self.curve_parameter(
                self.corner_parameter(previous),
                operation,
                family,
                policy,
            )?),
            placement: CornerPlacement2::Extension,
        }))
    }
}

/// Decomposes the complementary sweep of one certified circular support into
/// exact projective cells. Quarter turns avoid the midpoint radical required
/// by a generic major-arc construction and give both center solving and
/// retained publication the same full-circle domain authority.
pub(crate) fn retained_arc_complement_projective_spans(
    support: &CircularArc2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Vec<RationalQuadraticBezier2>> {
    use crate::segment::ArcSweepPointLocation2;

    let mut current = support.end().clone();
    let target = support.start();
    let mut spans = ExactCurveError::decided_for(operation, family, crate::storage::workspace(4))?;
    for _ in 0..4 {
        if &current == target {
            return Ok(spans);
        }
        let radial = current.delta_from(support.center());
        let next_radial = if support.is_clockwise() {
            (radial.1, -radial.0)
        } else {
            (-radial.1, radial.0)
        };
        let next = support.center().translated(next_radial.0, next_radial.1);
        let quarter = CircularArc2::new_with_certified_radius(
            current.clone(),
            next.clone(),
            support.center().clone(),
            support.radius_squared(),
            support.is_clockwise(),
            None,
        )
        .map_err(|cause| crate::ExactCurveError::invalid(operation, family, cause))?;
        let reaches_target = match quarter.strict_sweep_point_location(target, policy) {
            Classification::Decided(
                ArcSweepPointLocation2::Interior | ArcSweepPointLocation2::Endpoint,
            ) => true,
            Classification::Decided(ArcSweepPointLocation2::Outside) => false,
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(operation, family, reason));
            }
        };
        let cell = if reaches_target {
            CircularArc2::new_with_certified_radius(
                current,
                target.clone(),
                support.center().clone(),
                support.radius_squared(),
                support.is_clockwise(),
                None,
            )
            .map_err(|cause| crate::ExactCurveError::invalid(operation, family, cause))?
        } else {
            quarter
        };
        let decomposition = match cell
            .rational_bezier_decomposition_raw(policy)
            .map_err(|error| error.with_operation(operation))?
        {
            Classification::Decided(decomposition) => decomposition,
            Classification::Uncertain(reason) => {
                return Err(ExactCurveError::blocked(operation, family, reason));
            }
        };
        ExactCurveError::decided_for(
            operation,
            family,
            crate::storage::reserve_for_append(&mut spans, decomposition.spans().len()),
        )?;
        spans.extend(
            decomposition
                .spans()
                .iter()
                .map(|span| span.curve().clone()),
        );
        if reaches_target {
            return Ok(spans);
        }
        current = next;
    }
    Err(ExactCurveError::invalid(
        operation,
        family,
        CurveError::Topology(
            "an exact circular complement did not close within one revolution".into(),
        ),
    ))
}

/// Builds the one authoritative projective-cell cover used by both arc
/// center solving and retained fillet publication. Shared authored-cell
/// boundaries belong to the earlier cell; complementary endpoints are
/// excluded because the authored sweep already owns them. A failed table
/// reservation or chart promotion blocks the fillet on its input family.
fn retained_arc_fillet_projective_cells(
    support: &CircularArc2,
    mode: CurveCornerMode2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Vec<(RationalBezier2, bool, bool, RetainedArcFilletContactCell2)>> {
    let authored = match support
        .rational_bezier_decomposition_raw(policy)
        .map_err(|error| error.with_operation(CurveOperation2::Fillet))?
    {
        Classification::Decided(decomposition) => decomposition,
        Classification::Uncertain(reason) => {
            return Err(ExactCurveError::blocked(
                CurveOperation2::Fillet,
                family,
                reason,
            ));
        }
    };
    let complement = if mode == CurveCornerMode2::TrimOrExtend {
        retained_arc_complement_projective_spans(support, CurveOperation2::Fillet, family, policy)?
    } else {
        Vec::new()
    };
    let complement_count = complement.len();
    // Each sweep consists of at most one revolution in finite charts.
    let mut cells = decided_corner(
        crate::storage::workspace(authored.spans().len().saturating_add(complement_count)),
        CurveOperation2::Fillet,
        family,
    )?;
    let promote = |span: &RationalQuadraticBezier2| {
        RationalBezier2::try_from(span)
            .map_err(|cause| ExactCurveError::invalid(CurveOperation2::Fillet, family, cause))
    };
    for (index, span) in authored.spans().iter().enumerate() {
        cells.push((
            promote(span.curve())?,
            index == 0,
            true,
            RetainedArcFilletContactCell2::Authored(index),
        ));
    }
    for (index, span) in complement.iter().enumerate() {
        cells.push((
            promote(span)?,
            false,
            index + 1 != complement_count,
            RetainedArcFilletContactCell2::Complement(index),
        ));
    }
    Ok(cells)
}

/// Transports one already-selected center contact radially onto the authored
/// arc circle and recovers its exact projective cell parameter. This is an
/// inverse parameter map, not a new tangent solve: the simple line/circle root
/// remains the sole construction root and the conic inverse preserves it in
/// the retained recursive quadratic field.
#[allow(clippy::too_many_arguments)]
fn retained_arc_fillet_contact_seed(
    support: &CircularArc2,
    offset_half: &crate::bezier_offset::BezierAlgebraicCuspSemicircle2,
    offset_parameter: &crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2,
    source_radius: &Real,
    signed_center_radius: &Real,
    mode: CurveCornerMode2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<RetainedArcFilletContactSeed2>> {
    let radial_scale = (source_radius / signed_center_radius)
        .map_err(|cause| ExactCurveError::invalid(CurveOperation2::Fillet, family, cause.into()))?;
    let target_circle = match offset_half
        .scaled_radial_distance(&radial_scale, policy)
        .map_err(|cause| ExactCurveError::invalid(CurveOperation2::Fillet, family, cause))?
    {
        Classification::Decided(Some(circle)) => circle,
        Classification::Decided(None) => {
            return Err(ExactCurveError::invalid(
                CurveOperation2::Fillet,
                family,
                CurveError::Topology(
                    "a nonzero concentric conic transport collapsed its circle".into(),
                ),
            ));
        }
        Classification::Uncertain(reason) => {
            return Err(ExactCurveError::blocked(
                CurveOperation2::Fillet,
                family,
                reason,
            ));
        }
    };
    let point = match offset_parameter
        .concentric_offset_point_evidence(offset_half, &target_circle, policy)
        .map_err(|cause| ExactCurveError::invalid(CurveOperation2::Fillet, family, cause))?
    {
        Classification::Decided(Some(point)) => point,
        Classification::Decided(None) => {
            return Err(ExactCurveError::blocked(
                CurveOperation2::Fillet,
                family,
                crate::UncertaintyReason::Unsupported,
            ));
        }
        Classification::Uncertain(reason) => {
            return Err(ExactCurveError::blocked(
                CurveOperation2::Fillet,
                family,
                reason,
            ));
        }
    };
    let cells = retained_arc_fillet_projective_cells(support, mode, family, policy)?;
    let mut retained = None;
    let mut unresolved = None;
    for (curve, include_start, include_end, cell) in cells {
        let parameter = match crate::bezier_offset::quadratic_conic_parameter_at_incident_point(
            &point, &curve, policy,
        )
        .map_err(|cause| ExactCurveError::invalid(CurveOperation2::Fillet, family, cause))?
        {
            Classification::Decided(Some(parameter)) => parameter,
            Classification::Decided(None) => continue,
            Classification::Uncertain(reason) => {
                unresolved.get_or_insert(reason);
                continue;
            }
        };
        let boundary_order = |boundary: Real| {
            parameter
                .cmp_by_refinement(
                    &CurveParameter2::from(BezierParameter2::Exact(boundary)),
                    policy,
                )
                .map_err(|cause| ExactCurveError::invalid(CurveOperation2::Fillet, family, cause))
                .and_then(|order| match order {
                    Classification::Decided(order) => Ok(order),
                    Classification::Uncertain(reason) => Err(ExactCurveError::blocked(
                        CurveOperation2::Fillet,
                        family,
                        reason,
                    )),
                })
        };
        if (!include_start && boundary_order(Real::zero())?.is_eq())
            || (!include_end && boundary_order(Real::one())?.is_eq())
        {
            continue;
        }
        if retained.is_some() {
            return Err(ExactCurveError::invalid(
                CurveOperation2::Fillet,
                family,
                CurveError::Topology(
                    "one selected center contact mapped to multiple arc projective cells".into(),
                ),
            ));
        }
        retained = Some(RetainedArcFilletContactSeed2 { cell, parameter });
    }
    match (retained, unresolved) {
        (Some(retained), _) => Ok(Some(retained)),
        (None, Some(reason)) => Err(ExactCurveError::blocked(
            CurveOperation2::Fillet,
            family,
            reason,
        )),
        (None, None) => Ok(None),
    }
}

impl ExactCornerArc2 {
    /// Borrow the circle and sweep from either native or retained storage.
    pub(crate) fn support(&self) -> &CircularArc2 {
        match self {
            Self::Native(arc) => arc,
            Self::RetainedRational(retained) => &retained.support,
        }
    }

    /// Return the additional rational chart only when the sweep has one.
    pub(crate) fn retained_rational_arc(&self) -> Option<&Arc<RetainedRationalCornerArc2>> {
        match self {
            Self::Native(_) => None,
            Self::RetainedRational(arc) => Some(arc),
        }
    }

    /// Recover the incident endpoint in public units using native zero or one, or the
    /// retained chart and traversal.
    fn corner_parameter(
        &self,
        previous: bool,
        operation: CurveOperation2,
        family: CurveFamily2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveParameter2> {
        match self {
            Self::Native(_) => Ok(if previous { Real::one() } else { Real::zero() }.into()),
            Self::RetainedRational(arc) => {
                arc.curve_parameter(arc.corner_parameter(previous), operation, family, policy)
            }
        }
    }

    /// Returns the exact concentric support image of this certified arc.
    ///
    /// The authoritative circle kernels need only the transformed support;
    /// mapping a rational evaluator's controls and weights would allocate a
    /// duplicate carrier that is immediately decomposed back into canonical
    /// projective circle cells.
    fn concentric_offset_support(
        &self,
        source_radius: &Real,
        signed_radius: &Real,
        operation: CurveOperation2,
        family: CurveFamily2,
    ) -> ExactCurveResult<CircularArc2> {
        let scale = (signed_radius / source_radius)
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause.into()))?;
        let center = self.support().center();
        let transform = |point: &Point2| {
            let radial = point.delta_from(center);
            center.translated(&radial.0 * &scale, &radial.1 * &scale)
        };
        CircularArc2::new_with_certified_radius(
            transform(self.support().start()),
            transform(self.support().end()),
            center.clone(),
            signed_radius * signed_radius,
            self.support().is_clockwise(),
            None,
        )
        .map_err(|cause| ExactCurveError::invalid(operation, family, cause))
    }
}

impl<'a> ExactCornerCarrier2<'a> {
    /// Borrow the segment used by the line solver for native and certified quadratic
    /// line images.
    fn line_source(&self) -> Option<&'a LineSeg2> {
        match self {
            Self::Line(source) => Some(source),
            Self::PromotedLine(source) => source.retained_exact_line_image(),
            _ => None,
        }
    }

    /// Borrow the rational circle chart only for a carrier prepared with that evidence.
    pub(crate) fn retained_rational_arc(&self) -> Option<&Arc<RetainedRationalCornerArc2>> {
        match self {
            Self::RetainedRationalArc(arc) => Some(arc),
            _ => None,
        }
    }
}

/// Probe a direct weighted span for circular support. An inconclusive recognition leaves
/// the general Bézier solver available.
fn retained_rational_arc_support(
    curve: &Curve2,
    operation: CurveOperation2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CircularArc2>> {
    let support = match curve.geometry() {
        Some(CurveGeometry2::RationalQuadraticBezier(conic)) => {
            rational_quadratic_circular_arc(conic, policy)
        }
        Some(CurveGeometry2::RationalBezier(rational)) => {
            rational_bezier_circular_arc(rational, policy)
        }
        _ => return Ok(None),
    }
    .map_err(|cause| ExactCurveError::invalid(operation, curve.family(), cause))?;
    Ok(match support {
        Classification::Decided(support) => support,
        Classification::Uncertain(_) => None,
    })
}

/// Test a promoted weighted span for circular support, propagating an inconclusive
/// decision to the caller.
fn native_span_circular_arc(
    fragment: &NativeBezierFragment2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CircularArc2>> {
    let support = match fragment.native_curve() {
        BezierSubcurve2::RationalQuadratic(curve) => rational_quadratic_circular_arc(curve, policy),
        BezierSubcurve2::Rational(curve) => rational_bezier_circular_arc(curve, policy),
        BezierSubcurve2::Quadratic(_) | BezierSubcurve2::Cubic(_) => return Ok(None),
    }
    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?;
    match support {
        Classification::Decided(support) => Ok(support),
        Classification::Uncertain(reason) => {
            Err(ExactCurveError::blocked(operation, family, reason))
        }
    }
}

/// Prepare the side of a curve incident at the junction. Select the appropriate terminal
/// spline span and preserve specialized line, circle and generated support evidence when
/// available.
pub(crate) fn exact_corner_carrier<'a>(
    curve: &'a Curve2,
    previous: bool,
    operation: CurveOperation2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<ExactCornerCarrier2<'a>>> {
    if let Some(branch) = curve.polynomial_branch() {
        return Ok(Some(ExactCornerCarrier2::Polynomial(branch)));
    }
    match curve.geometry() {
        Some(CurveGeometry2::Line(line)) => return Ok(Some(ExactCornerCarrier2::Line(line))),
        Some(CurveGeometry2::QuadraticBezier(source))
            if source.retained_exact_line_image().is_some() =>
        {
            return Ok(Some(ExactCornerCarrier2::PromotedLine(source)));
        }
        _ => {}
    }
    let retained = |support: CircularArc2| -> ExactCurveResult<ExactCornerCarrier2<'a>> {
        Ok(ExactCornerCarrier2::RetainedRationalArc(Arc::new(
            RetainedRationalCornerArc2::from_source(
                ExactCornerBezier2::Direct(curve),
                support,
                operation,
                curve.family(),
                policy,
            )?,
        )))
    };
    let bezier = || ExactCornerCarrier2::Bezier(curve);
    Ok(match curve.geometry() {
        None => {
            let Some(fragment) = curve.retained_fragment() else {
                return Err(ExactCurveError::blocked(
                    operation,
                    curve.family(),
                    crate::UncertaintyReason::Unsupported,
                ));
            };
            if let Some(arc) =
                RetainedRationalCornerArc2::from_fragment(fragment, operation, policy)?
            {
                return Ok(Some(ExactCornerCarrier2::RetainedRationalArc(arc)));
            }
            match fragment {
                crate::BezierSplitFragment2::AlgebraicChord(chord) => {
                    Some(ExactCornerCarrier2::AlgebraicChord(chord))
                }
                crate::BezierSplitFragment2::AnalyticParallel(fragment) => {
                    Some(ExactCornerCarrier2::AnalyticParallel(fragment))
                }
                crate::BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => {
                    Some(ExactCornerCarrier2::AlgebraicCusp(fragment))
                }
                crate::BezierSplitFragment2::SelectedFiber(fragment) => {
                    Some(ExactCornerCarrier2::SelectedFiber(fragment))
                }
                crate::BezierSplitFragment2::Polynomial(branch) => {
                    Some(ExactCornerCarrier2::Polynomial(branch))
                }
                crate::BezierSplitFragment2::RetainedBezier { .. }
                | crate::BezierSplitFragment2::Materialized { .. } => None,
            }
        }
        Some(CurveGeometry2::CircularArc(arc)) => Some(ExactCornerCarrier2::Arc(arc)),
        Some(CurveGeometry2::RationalQuadraticBezier(_))
        | Some(CurveGeometry2::RationalBezier(_)) => Some(
            match retained_rational_arc_support(curve, operation, policy)? {
                Some(support) => retained(support)?,
                None => bezier(),
            },
        ),
        Some(CurveGeometry2::QuadraticBezier(_)) | Some(CurveGeometry2::CubicBezier(_)) => {
            Some(bezier())
        }
        Some(CurveGeometry2::PolynomialBSpline(_)) | Some(CurveGeometry2::Nurbs(_)) => {
            let fragments = match curve
                .native_bezier_fragments_raw(policy)
                .map_err(|error| error.with_operation(operation))?
            {
                Classification::Decided(fragments) => fragments,
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(operation, curve.family(), reason));
                }
            };
            let fragment = if previous {
                fragments.last()
            } else {
                fragments.first()
            }
            .ok_or_else(|| {
                ExactCurveError::invalid(
                    operation,
                    curve.family(),
                    CurveError::Topology(
                        "spline corner carrier did not promote an incident native span".into(),
                    ),
                )
            })?;
            Some(
                match native_span_circular_arc(fragment, operation, curve.family(), policy)? {
                    Some(support) => ExactCornerCarrier2::RetainedRationalArc(Arc::new(
                        RetainedRationalCornerArc2::from_source(
                            ExactCornerBezier2::NativeSpan(fragment),
                            support,
                            operation,
                            curve.family(),
                            policy,
                        )?,
                    )),
                    None => ExactCornerCarrier2::NativeBezierSpan(fragment),
                },
            )
        }
        Some(CurveGeometry2::Line(_)) => None,
    })
}

/// Construct the signed left parallel of a direct or promoted corner span, attaching the
/// consuming operation and original family to invalid geometry.
fn exact_corner_bezier_parallel(
    source: ExactCornerBezier2<'_>,
    distance: Real,
    operation: CurveOperation2,
    family: CurveFamily2,
) -> ExactCurveResult<BezierParallel2> {
    let parallel = match source {
        ExactCornerBezier2::Direct(source) => match source.geometry() {
            None => unreachable!("direct Bezier corner requires its native definition"),
            Some(CurveGeometry2::QuadraticBezier(source)) => source.parallel_left(distance),
            Some(CurveGeometry2::CubicBezier(source)) => source.parallel_left(distance),
            Some(CurveGeometry2::RationalQuadraticBezier(source)) => source.parallel_left(distance),
            Some(CurveGeometry2::RationalBezier(source)) => source.parallel_left(distance),
            Some(CurveGeometry2::Line(_))
            | Some(CurveGeometry2::CircularArc(_))
            | Some(CurveGeometry2::PolynomialBSpline(_))
            | Some(CurveGeometry2::Nurbs(_)) => {
                unreachable!("only direct Bezier corner carriers request an analytic parallel")
            }
        },
        ExactCornerBezier2::NativeSpan(fragment) => match fragment.native_curve() {
            BezierSubcurve2::Quadratic(source) => source.parallel_left(distance),
            BezierSubcurve2::Cubic(source) => source.parallel_left(distance),
            BezierSubcurve2::RationalQuadratic(source) => source.parallel_left(distance),
            BezierSubcurve2::Rational(source) => source.parallel_left(distance),
        },
    };
    parallel.map_err(|cause| ExactCurveError::invalid(operation, family, cause))
}

impl<'a> ExactCornerBezier2<'a> {
    /// Borrow the parameter images of local zero and one for mapping contacts back to
    /// the source.
    fn parameter_range(self) -> (&'a Real, &'a Real) {
        match self {
            Self::Direct(source) => source
                .parameter_domain()
                .scalar_endpoints()
                .expect("direct native Bezier domain"),
            Self::NativeSpan(fragment) => fragment.parameter_range(),
        }
    }

    /// Borrow the terminal point of the incoming piece or the initial point of the
    /// outgoing piece.
    fn corner(self, previous: bool) -> &'a Point2 {
        match self {
            Self::Direct(source) => {
                let geometry = source.geometry().expect("direct native Bezier corner");
                if previous {
                    geometry.end()
                } else {
                    geometry.start()
                }
            }
            Self::NativeSpan(fragment) => {
                if previous {
                    fragment.native_curve().end()
                } else {
                    fragment.native_curve().start()
                }
            }
        }
    }

    /// Lift a scalar or selected local contact into the public parameter interval,
    /// allowing extension outside its endpoints.
    fn curve_parameter(
        self,
        parameter: &CurveParameter2,
        operation: CurveOperation2,
        family: CurveFamily2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveParameter2> {
        let (start, end) = self.parameter_range();
        let scale = end - start;
        if let Some(parameter) = parameter.scalar() {
            return Ok((start + scale * parameter).into());
        }
        // Selected cuts name the same authored chart as stored scalar cuts.
        // Keep their local field while transporting the span's affine map;
        // a spline's knot interval is not generally the unit interval.
        match parameter
            .affine_image_unbounded(&scale, start, policy)
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
        {
            Classification::Decided(parameter) => Ok(parameter),
            Classification::Uncertain(reason) => {
                Err(ExactCurveError::blocked(operation, family, reason))
            }
        }
    }
}

/// Reconstruct candidates in solve order and keep only admitted results.
/// Preserve a prior exclusion. If reconstruction excludes every candidate,
/// report an empty trim domain. Allocation or callback failure discards
/// the entire prefix. A sole survivor needs no output vector.
pub(crate) fn filter_map_corner_solutions<T, U>(
    operation: CurveOperation2,
    solutions: CurveCornerSolutions2<T>,
    mut map: impl FnMut(T) -> ExactCurveResult<Option<U>>,
) -> ExactCurveResult<CurveCornerSolutions2<U>> {
    curve_operation_with_work(operation, None, || {
        let reason = solutions
            .no_solution_reason()
            .unwrap_or(CurveCornerNoSolution2::OutsideTrimDomain);
        let mut mapped = CornerSolutionAccumulator::Empty;
        for candidate in solutions.into_candidate_iter() {
            if let Some(value) = map(candidate)? {
                mapped.push(operation, value)?;
            }
        }
        Ok(mapped.finish(reason))
    })
}

/// Poll shared work on entry and before publishing a curve operation,
/// including a cache hit or a full-domain clone. Retain the affected family
/// for single-curve queries and preserve the callback's own diagnostics.
#[inline]
pub(crate) fn resolve_curve_operation<T>(
    operation: CurveOperation2,
    family: Option<CurveFamily2>,
    policy: &CurveContext,
    evaluate: impl FnOnce(&CurveContext) -> ExactCurveResult<T>,
) -> ExactCurveResult<CurveOutcome<T>> {
    resolve_certified_operation(policy, |attempt| {
        curve_operation_with_work(operation, family, || evaluate(attempt))
    })
}

/// Check a raw operation inside the caller's active policy. This also covers
/// direct replay by other kernels without starting another certainty scope.
#[inline]
pub(crate) fn curve_operation_with_work<T>(
    operation: CurveOperation2,
    family: Option<CurveFamily2>,
    evaluate: impl FnOnce() -> ExactCurveResult<T>,
) -> ExactCurveResult<T> {
    let check = || match family {
        Some(family) => {
            ExactCurveError::decided_for(operation, family, crate::policy::decided_after_work(()))
        }
        None => ExactCurveError::decided(operation, crate::policy::decided_after_work(())),
    };
    check()?;
    let value = evaluate()?;
    check()?;
    Ok(value)
}

/// Run a path or region edit under its predicate policy. Poll before solving
/// and before releasing any completed candidate set, including an empty one.
/// Preserve diagnostics from a failed solve and charge no units for polling.
pub(crate) fn resolve_corner_edit<T>(
    operation: CurveOperation2,
    policy: &CurveContext,
    solve: impl FnOnce(&CurveContext) -> ExactCurveResult<CurveCornerSolutions2<T>>,
) -> ExactCurveResult<CurveOutcome<CurveCornerSolutions2<T>>> {
    resolve_curve_operation(operation, None, policy, solve)
}

/// Require a certified or policy-qualified nonnegative radius or setback.
/// Zero is valid input. The caller decides whether it leaves a corner to edit.
pub(crate) fn validate_corner_design_value(
    value: &Real,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<RealSign> {
    match crate::classify::real_sign(value, policy) {
        Some(sign @ (RealSign::Zero | RealSign::Positive)) => Ok(sign),
        Some(RealSign::Negative) => Err(ExactCurveError::invalid(
            operation,
            family,
            CurveError::InvalidCornerOptions,
        )),
        None => Err(ExactCurveError::blocked(
            operation,
            family,
            crate::UncertaintyReason::RealSign,
        )),
    }
}

/// Solve chord setbacks on two prepared carriers. A zero pair yields no
/// edit. Otherwise combine their finite and permitted extension contacts
/// under the supplied policy, preserving smooth-run ownership.
#[allow(clippy::too_many_arguments)]
pub(crate) fn solve_exact_chamfer_corner(
    previous: ExactCornerCarrier2<'_>,
    next: ExactCornerCarrier2<'_>,
    previous_setback: &Real,
    next_setback: &Real,
    previous_sign: RealSign,
    next_sign: RealSign,
    mode: CurveCornerMode2,
    previous_logical_run: bool,
    next_logical_run: bool,
    previous_family: CurveFamily2,
    next_family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<CurveCornerSolutions2<ChamferCorner2>> {
    if previous_sign == RealSign::Zero && next_sign == RealSign::Zero {
        return Ok(CurveCornerSolutions2::NoSolution(
            CurveCornerNoSolution2::ZeroDesignValue,
        ));
    }
    let previous_cuts = corner_chamfer_cuts(
        previous,
        previous_setback,
        previous_sign,
        true,
        mode,
        previous_logical_run,
        CurveOperation2::Chamfer,
        previous_family,
        policy,
    );
    combine_chamfer_cuts(
        previous_cuts,
        || {
            corner_chamfer_cuts(
                next,
                next_setback,
                next_sign,
                false,
                mode,
                next_logical_run,
                CurveOperation2::Chamfer,
                next_family,
                policy,
            )
        },
        previous_family,
        policy,
    )
}

/// Pair distinct contacts in solve order. An empty side excludes all pairs,
/// even if the first geometric predicate was inconclusive. Invalid inputs
/// and resource failures are terminal. Avoid requesting the other side when
/// the first side already excludes the edit or has a terminal error.
fn combine_chamfer_cuts(
    previous_cuts: ExactCurveResult<CornerCuts2>,
    next_cuts: impl FnOnce() -> ExactCurveResult<CornerCuts2>,
    previous_family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<CurveCornerSolutions2<ChamferCorner2>> {
    let outside = CurveCornerSolutions2::NoSolution(CurveCornerNoSolution2::OutsideTrimDomain);
    let previous_cuts = match previous_cuts {
        Ok(cuts) if cuts.is_empty() => return Ok(outside),
        Err(ExactCurveError::Blocked(blocker)) if !blocker.reason().is_resource_failure() => {
            if crate::error::optional_exact_proof(next_cuts())?.is_some_and(|cuts| cuts.is_empty())
            {
                return Ok(outside);
            }
            return Err(ExactCurveError::Blocked(blocker));
        }
        other => other?,
    };
    let next_cuts = next_cuts()?;
    if next_cuts.is_empty() {
        return Ok(outside);
    }
    let mut candidates = CornerSolutionAccumulator::Empty;
    for previous in previous_cuts.iter() {
        for next in next_cuts.iter() {
            match previous.point.same_point(&next.point, policy) {
                Classification::Decided(true) => continue,
                Classification::Decided(false) => candidates.push(
                    CurveOperation2::Chamfer,
                    ChamferCorner2 {
                        previous: previous.clone(),
                        next: next.clone(),
                    },
                )?,
                Classification::Uncertain(reason) => {
                    return Err(ExactCurveError::blocked(
                        CurveOperation2::Chamfer,
                        previous_family,
                        reason,
                    ));
                }
            }
        }
    }
    Ok(candidates.finish(CurveCornerNoSolution2::DegenerateCandidate))
}

/// Solve a validated nonnegative radius against two incident carriers under the
/// requested domain and constraints. Zero excludes an edit and a pair of line images
/// uses the line solver.
#[allow(clippy::too_many_arguments)]
pub(crate) fn solve_exact_fillet_corner(
    previous: ExactCornerCarrier2<'_>,
    next: ExactCornerCarrier2<'_>,
    radius: &Real,
    radius_sign: RealSign,
    mode: CurveCornerMode2,
    retain_selected_circle_endpoints: bool,
    previous_family: CurveFamily2,
    next_family: CurveFamily2,
    constraints: Option<&FilletConstraintBinding2<'_>>,
    policy: &CurveContext,
) -> ExactCurveResult<CurveCornerSolutions2<FilletCorner2>> {
    match radius_sign {
        RealSign::Zero => {
            return Ok(CurveCornerSolutions2::NoSolution(
                CurveCornerNoSolution2::ZeroDesignValue,
            ));
        }
        RealSign::Positive => {}
        RealSign::Negative => unreachable!("negative corner values are rejected"),
    }
    if let (Some(previous_line), Some(next_line)) = (previous.line_source(), next.line_source()) {
        return solve_line_fillet_corner(
            previous_line,
            next_line,
            radius,
            mode,
            previous_family,
            next_family,
            constraints,
            policy,
        );
    }
    solve_carrier_fillet_corner(
        previous,
        next,
        radius,
        retain_selected_circle_endpoints,
        [FilletContactDomain2::AuthoredCurve(mode); 2],
        previous_family,
        next_family,
        constraints,
        policy,
    )
}

/// Source of a directed line used to locate a fillet center. The
/// support can determine incidence but an authored parameter or a
/// retained chord may still be required to recover the actual trim.
#[derive(Clone, Copy)]
enum FilletLinearSource2<'a> {
    /// Cartesian segment or exact linear image of a quadratic.
    Native {
        /// Directed segment supplying the unit tangent and normal.
        source: &'a LineSeg2,
        /// Original parameterization when the line came from a quadratic.
        parameterization: Option<&'a QuadraticBezier2>,
        /// Construction contacts shared with analytic parallels.
        parallel_tangent_contacts: &'a [crate::bezier::BezierParallelLineTangentContact2],
    },
    /// Preserve the original finite domain behind a support witness.
    AlgebraicChord(
        /// Selected endpoints, direction evidence and replay policy.
        &'a crate::BezierAlgebraicChord2,
    ),
}

/// Exercise storage refusal before publication and exact retry on the same curve.
#[cfg(test)]
#[path = "native_storage_tests.rs"]
mod native_storage_tests;

/// Exercise authored parameter domains, exact corner selection, trimming and
/// transformation of generated geometry.
#[cfg(test)]
mod tests {
    use super::*;

    /// Translate in both axes so transformed junctions require the original
    /// connectivity claim even though the matrix has no rounding error.
    fn translation() -> Similarity2 {
        Similarity2::try_from_real_affine(
            1.into(),
            0.into(),
            0.into(),
            1.into(),
            3.into(),
            4.into(),
        )
        .unwrap()
    }

    /// A traversal tag must fit in the shared reference and keep every point
    /// within two machine words on the supported 64-bit host.
    #[test]
    #[cfg(target_pointer_width = "64")]
    fn compact_endpoint_selector() {
        assert_eq!(std::mem::size_of::<crate::curve_point::CurveEndpoint2>(), 8);
        assert_eq!(std::mem::size_of::<CurvePoint2>(), 16);
    }

    /// Refuse the shared fragment with its projection slots and the final owner.
    /// The zero parallel of (2t,t²) retains its exact endpoints and orientation
    /// through a double reversal, including after a failed construction.
    #[test]
    fn retained_parallel_owner_retry() {
        use crate::storage::interrupt_owner;
        use crate::test_support::{assert_storage_blocker, check_rational_dispatch, point as p};
        let parallel = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 1))
            .parallel_left(Real::zero())
            .unwrap();
        let make = || {
            Curve2::try_analytic_parallel(
                parallel.clone(),
                BezierParameterRange2::try_new(
                    BezierParameter2::Exact(Real::zero()),
                    BezierParameter2::Exact(Real::one()),
                )
                .unwrap(),
            )
        };
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            crate::evaluate_under(policy, || {
                let chain = || {
                    let source = make().unwrap();
                    let reversed = source.reversed().unwrap();
                    let restored = reversed.reversed().unwrap();
                    assert_eq!(source, restored);
                    assert!(source.start().coincides_with(&reversed.end()).unwrap());
                    assert!(source.end().coincides_with(&reversed.start()).unwrap());
                    assert!(restored.start().coincides_with(&p(0, 0).into()).unwrap());
                    assert!(restored.end().coincides_with(&p(2, 1).into()).unwrap());
                };
                chain();
                let a = make().unwrap();
                let b = make().unwrap();
                assert!(a.start().shares_storage(&a.start()));
                assert!(!a.start().shares_storage(&a.end()));
                assert!(!a.start().shares_storage(&b.start()));
                assert_eq!(a.start(), b.start());
                assert_ne!(a.start(), b.end());
                #[cfg(feature = "svg")]
                assert_storage_blocker(
                    interrupt_owner::<CurveData2, _>(0, None, || a.start().endpoint_source()),
                    CurveOperation2::Evaluation,
                );
                for failure in [
                    interrupt_owner::<CurveRestrictedCarrier2, _>(0, None, make),
                    interrupt_owner::<CurveData2, _>(0, None, make),
                ] {
                    assert_storage_blocker(failure, CurveOperation2::Construction);
                    check_rational_dispatch((4, 262), chain);
                }
            })
            .certified()
            .unwrap();
        }
    }

    /// A path and its transformed copies have distinct shared owners.
    /// Reserve the output before traversal and keep the original path
    /// usable after either refusal.
    #[test]
    fn path_publication_storage_retry() {
        use crate::storage::{interrupt_owner, refuse_workspace_for};
        use crate::test_support::{certified, point as p};

        let points = [p(0, 0), p(2, 0), p(2, 1)];
        let edges: Vec<Curve2> = points
            .windows(2)
            .map(|w| {
                LineSeg2::try_new(w[0].clone(), w[1].clone())
                    .unwrap()
                    .try_into()
                    .unwrap()
            })
            .collect();
        let transform = translation();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let build = || CurvePath2::try_new_with_policy(edges.clone(), &policy);
            let blocked = |op| {
                ExactCurveError::blocked_unattributed(
                    op,
                    crate::UncertaintyReason::StorageUnavailable,
                )
            };
            assert_eq!(
                interrupt_owner::<CurvePathData2, _>(0, None, build).unwrap_err(),
                blocked(CurveOperation2::Construction)
            );
            let path = certified(build().unwrap());
            let reverse = || path.reversed_with_policy(&policy);
            let shift = || path.transform_similarity_with_policy(&transform, &policy);
            for failure in [
                interrupt_owner::<CurvePathData2, _>(0, None, reverse),
                refuse_workspace_for::<Curve2, _>(2, reverse),
            ] {
                assert_eq!(failure.unwrap_err(), blocked(CurveOperation2::Reversal));
            }
            for failure in [
                interrupt_owner::<CurvePathData2, _>(0, None, shift),
                refuse_workspace_for::<Curve2, _>(2, shift),
            ] {
                assert_eq!(
                    failure.unwrap_err(),
                    blocked(CurveOperation2::Transformation)
                );
            }
            let reversed = certified(reverse().unwrap());
            assert_eq!(reversed.start(), path.end());
            assert_eq!(reversed.end(), path.start());
            let shifted = certified(shift().unwrap());
            assert_eq!(shifted.start().coordinates(), Some(&p(3, 4)));
            assert_eq!(shifted.end().coordinates(), Some(&p(5, 5)));
            assert_eq!(shifted.curves().len(), 2);
            assert_eq!(path.curves(), edges);
        }
    }

    /// Reversal and similarity transport every internal join. They must
    /// consume its original qualification, or prove it again in strict mode.
    #[test]
    fn curve_path_transport_replays_qualified_connectivity() {
        use crate::test_support::{point as p, terminally_unresolved_zero};
        use crate::{CurveCertainty, PredicatePolicy, evaluate_under};
        let right = Real::one() + terminally_unresolved_zero();
        let path = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
            CurvePath2::try_new(vec![
                LineSeg2::try_new(p(0, 0), p(1, 0))
                    .unwrap()
                    .try_into()
                    .unwrap(),
                LineSeg2::try_new(Point2::new(right, Real::zero()), p(2, 1))
                    .unwrap()
                    .try_into()
                    .unwrap(),
            ])
            .unwrap()
        });
        assert_eq!(path.certainty(), CurveCertainty::Approximate512Consumed);
        let source = path.into_unverified();
        let transform = translation();
        let run = |path: &CurvePath2, reverse| {
            if reverse {
                path.reversed()
            } else {
                path.transform_similarity(&transform)
            }
        };
        for reverse in [true, false] {
            let result = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
                run(&source, reverse).unwrap()
            });
            assert_eq!(result.certainty(), CurveCertainty::Approximate512Consumed);
            let derived = result.into_unverified();
            let endpoints = if reverse {
                (p(2, 1), p(0, 0))
            } else {
                (p(3, 4), p(5, 5))
            };
            assert_eq!(derived.start().coordinates(), Some(&endpoints.0));
            assert_eq!(derived.end().coordinates(), Some(&endpoints.1));
            for input in [&source, &derived] {
                let operation = if reverse {
                    CurveOperation2::Reversal
                } else {
                    CurveOperation2::Transformation
                };
                assert!(
                    matches!(run(input,reverse), Err(ExactCurveError::Blocked(b)) if b.operation()==operation && b.reason()==crate::UncertaintyReason::RealSign)
                );
            }
        }
    }

    /// Cancellation at the final owner must suppress publication, even
    /// for a span whose chart and control net are already available.
    #[test]
    fn native_publication_cancellation_and_retry() {
        use crate::storage::interrupt_owner;
        use crate::test_support::{after_denial, point as p, weighted_cubic};
        use crate::{CurveOperation2::*, UncertaintyReason::BudgetExhausted};
        let line = LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap();
        let rational = weighted_cubic();
        let curve = Curve2::try_from(rational.clone()).unwrap();
        let span = &curve.native_bezier_fragments().unwrap()[0];
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            for operation in [Construction, Reversal] {
                let run = || {
                    if operation == Construction {
                        span.clone().into_curve()
                    } else {
                        curve.reversed()
                    }
                };
                let token = crate::CancellationToken::new();
                let attempt = crate::evaluate_with_cancellable_budget(
                    policy,
                    crate::WorkBudget::UNLIMITED,
                    &token,
                    || {
                        let result = interrupt_owner::<CurveData2, _>(0, Some(token.clone()), run);
                        assert_eq!(
                            result.unwrap_err(),
                            ExactCurveError::blocked(
                                operation,
                                CurveFamily2::RationalBezier,
                                BudgetExhausted
                            )
                        );
                    },
                );
                assert_eq!(
                    attempt.result.unwrap_err().kind(),
                    crate::WorkKind::Cancellation
                );
                let retry = crate::evaluate_under(policy, run)
                    .certified()
                    .unwrap()
                    .unwrap();
                assert_eq!(
                    retry.start(),
                    if operation == Construction {
                        curve.start()
                    } else {
                        curve.end()
                    }
                );
            }
        }
        after_denial(|| {
            assert_eq!(
                rational.reversed().unwrap_err(),
                ExactCurveError::blocked(Reversal, CurveFamily2::RationalBezier, BudgetExhausted)
            );
            assert_eq!(
                line.point_at(r!(1 / 2)),
                Err(crate::CurveError::UncertainFiniteCurveProjection {
                    reason: BudgetExhausted
                })
            );
        });
        assert_eq!(rational.reversed().unwrap().end(), rational.start());
        assert_eq!(line.point_at(r!(1 / 2)).unwrap(), p(2, 0));
    }

    /// Endpoint reuse, full restrictions and represented arithmetic must
    /// observe denied work just like warm promotion and derivative caches.
    #[test]
    fn curve_dispatch_after_work_denial() {
        use crate::test_support::point as p;
        use CurveOperation2::*;
        let line = Curve2::try_from(LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap()).unwrap();
        let path = CurvePath2::try_new(vec![line.clone()]).unwrap();
        let circle = CurvePath2::try_new(vec![
            CircularArc2::try_from_center(p(1, 0), p(1, 0), p(0, 0), false)
                .unwrap()
                .try_into()
                .unwrap(),
        ])
        .unwrap();
        let transform = translation();
        let t = CurveParameter2::from(r!(1 / 2));
        let start = CurveParameter2::from(Real::zero());
        let end = CurveParameter2::from(Real::one());
        let vector = line.derivative_at(&t).unwrap();
        let origin = CurvePoint2::from(p(0, 0));
        assert_eq!(path.native_bezier_fragments().unwrap().len(), 1);
        crate::test_support::after_denial(|| {
            let blocked = |op, err| matches!(err,Some(ExactCurveError::Blocked(b)) if b.operation()==op && b.reason()==crate::UncertaintyReason::BudgetExhausted);
            assert_eq!(
                [
                    blocked(Reversal, line.reversed().err()),
                    blocked(Transformation, line.transform_similarity(&transform).err()),
                    blocked(Subdivision, line.subcurve(start.clone(), end.clone()).err()),
                    blocked(Subdivision, line.split_at(t.clone()).err()),
                    blocked(Evaluation, line.point_at(&start).err()),
                    blocked(Evaluation, line.point_at(&t).err()),
                    blocked(Evaluation, line.derivative_at(&t).err()),
                    blocked(
                        Classification,
                        vector.coordinate_sign(crate::Axis2::X).err()
                    ),
                    blocked(Evaluation, vector.coordinate_image().err()),
                    blocked(Reversal, path.reversed().err()),
                    blocked(Transformation, path.transform_similarity(&transform).err()),
                    blocked(Classification, circle.classify_point(&origin).err()),
                    blocked(NativeTopology, path.native_bezier_fragments().err()),
                ],
                [true; 13]
            );
        });
        let reversed = line.subcurve(start, end).unwrap().reversed().unwrap();
        let (left, right) = reversed.split_at(t.clone()).unwrap();
        assert_eq!(left.end().coordinates(), Some(&p(1, 0)));
        assert_eq!(left.end(), right.start());
        assert_eq!(
            reversed
                .derivative_at(&t)
                .unwrap()
                .coordinate_sign(crate::Axis2::X)
                .unwrap(),
            RealSign::Negative
        );
        assert_eq!(
            path.transform_similarity(&transform)
                .unwrap()
                .end()
                .coordinates(),
            Some(&p(5, 4))
        );
        assert_eq!(path.native_bezier_fragments().unwrap().len(), 1);
        assert_eq!(
            circle.classify_point(&origin).unwrap(),
            ContourPointLocation::Inside
        );
    }

    /// A closed seam alone cannot validate the other junction of a
    /// circular segment, even for a point outside the supporting disk.
    #[test]
    fn arc_chord_classification_replays_qualified_join() {
        use crate::test_support::{point as p, terminally_unresolved_zero};
        use crate::{CurveCertainty, PredicatePolicy, evaluate_under};
        let arc = CircularArc2::try_from_center(p(1, 0), p(-1, 0), p(0, 0), false).unwrap();
        let start = Point2::new(terminally_unresolved_zero() - Real::one(), Real::zero());
        let chord = LineSeg2::try_new(start, p(1, 0)).unwrap();
        let path = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
            CurvePath2::try_new(vec![arc.try_into().unwrap(), chord.try_into().unwrap()]).unwrap()
        });
        assert_eq!(path.certainty(), CurveCertainty::Approximate512Consumed);
        let path = path.into_unverified();
        let outside = CurvePoint2::from(p(0, 2));
        let locate = || path.classify_point(&outside);
        let provisional = evaluate_under(PredicatePolicy::APPROXIMATE_512, locate);
        assert_eq!(
            provisional.certainty(),
            CurveCertainty::Approximate512Consumed
        );
        assert_eq!(
            provisional.into_unverified().unwrap(),
            ContourPointLocation::Outside
        );
        assert!(matches!(locate(),Err(ExactCurveError::Blocked(b))
            if b.operation()==CurveOperation2::Classification && b.reason()==crate::UncertaintyReason::RealSign));
    }

    /// Deny the first or second copy after sizing two cached spans.
    /// No panic or partial cache entry may survive the refusal.
    #[test]
    fn path_fragment_second_pass_denial() {
        use crate::test_support::point as p;
        use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
        for refused_read in [3, 4] {
            let curves = vec![
                Curve2::try_from(LineSeg2::try_new(p(0, 0), p(2, 0)).unwrap()).unwrap(),
                Curve2::try_from(LineSeg2::try_new(p(2, 0), p(2, 3)).unwrap()).unwrap(),
            ];
            let path = CurvePath2::try_new(curves).unwrap();
            for curve in path.curves() {
                assert_eq!(curve.native_bezier_fragments().unwrap().len(), 1);
            }
            let mut reads = 0;
            let run = with_budget(WorkBudget::ZERO, || {
                let result = path
                    .collect_native_fragments(&CurveContext::STRICT, |curve, policy| {
                        reads += 1;
                        if reads == refused_read {
                            consume(WorkKind::RootRefinement, 1).unwrap_err();
                        }
                        curve.native_bezier_fragments_raw(policy)
                    })
                    .unwrap();
                assert!(matches!(
                    result,
                    Classification::Uncertain(crate::UncertaintyReason::BudgetExhausted)
                ));
            });
            assert_eq!(run.result.unwrap_err().kind(), WorkKind::RootRefinement);
            assert_eq!(reads, refused_read);
            let spans = path.native_bezier_fragments().unwrap();
            assert_eq!(spans.len(), 2);
            assert_eq!(spans[0].curve().start(), &p(0, 0));
            assert_eq!(spans[0].curve().end(), &p(2, 0));
            assert_eq!(spans[1].curve().start(), &p(2, 0));
            assert_eq!(spans[1].curve().end(), &p(2, 3));
        }
    }

    /// The solver can finish constructing a candidate after cancellation or
    /// denied work. Neither that candidate nor an empty result may escape.
    #[test]
    fn corner_publication_observes_late_refusal() {
        use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for op in [CurveOperation2::Chamfer, CurveOperation2::Fillet] {
                for candidate in [
                    CurveCornerSolutions2::Unique(()),
                    CurveCornerSolutions2::NoSolution(CurveCornerNoSolution2::OutsideTrimDomain),
                ] {
                    let outcome = with_budget(WorkBudget::ZERO, || {
                        let result = resolve_corner_edit(op, &policy, |_| {
                            consume(WorkKind::RootRefinement, 1).unwrap_err();
                            Ok(candidate)
                        });
                        assert_eq!(
                            result.err(),
                            Some(ExactCurveError::blocked_unattributed(
                                op,
                                crate::UncertaintyReason::BudgetExhausted
                            ))
                        );
                    });
                    assert_eq!(outcome.result.unwrap_err().kind(), WorkKind::RootRefinement);
                }
            }
        }
    }

    /// An empty second cut set can exclude a geometric candidate even when
    /// the first side is undecided. It cannot erase a refusal or an invalid
    /// source. Retain the failing side's family in the diagnostic.
    #[test]
    fn chamfer_cuts_preserve_terminal_failures() {
        use crate::UncertaintyReason::{BudgetExhausted, Ordering, StorageUnavailable};
        let op = CurveOperation2::Chamfer;
        let family = CurveFamily2::QuadraticBezier;
        let geometric = ExactCurveError::blocked(op, family, Ordering);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let combine = |previous, next| combine_chamfer_cuts(previous, || next, family, &policy);
            assert!(matches!(
                combine(Err(geometric.clone()), Ok(CornerCuts2::default())),
                Ok(CurveCornerSolutions2::NoSolution(
                    CurveCornerNoSolution2::OutsideTrimDomain
                ))
            ));
            for error in [
                ExactCurveError::blocked(op, family, BudgetExhausted),
                ExactCurveError::blocked(op, family, StorageUnavailable),
                ExactCurveError::invalid(op, family, CurveError::InvalidCurveParameter),
            ] {
                assert_eq!(
                    combine(Err(error.clone()), Ok(CornerCuts2::default())).err(),
                    Some(error.clone())
                );
                assert_eq!(
                    combine_chamfer_cuts(
                        Err(error.clone()),
                        || panic!("terminal failure must stop enumeration"),
                        family,
                        &policy
                    )
                    .err(),
                    Some(error.clone())
                );
                assert_eq!(
                    combine(Err(geometric.clone()), Err(error.clone())).err(),
                    Some(error)
                );
            }
        }
    }

    /// Cut a native offset line in both directions and check endpoint images, shared
    /// support and the signed distance of a second offset.
    #[test]
    fn native_line_subcurves_keep_support_offset_and_traversal() {
        let policy = CurveContext::STRICT;
        let center = Point2::new(Real::from(2).sqrt().unwrap(), Real::from(3).sqrt().unwrap());
        let source = LineSeg2::try_new(
            center.clone(),
            center.translated(Real::from(5), Real::from(-3)),
        )
        .unwrap();
        let half = r!(1 / 2);
        let step = r!(1 / 8);
        let offset = source.offset_left(half.clone()).unwrap();
        let other = source.offset_left(-half.clone()).unwrap();
        let start = (Real::one() / Real::from(3).sqrt().unwrap()).unwrap();
        let end = r!(3 / 4);
        for reversed in [false, true] {
            let line = if reversed {
                offset.reversed()
            } else {
                offset.clone()
            };
            let curve = Curve2::try_from(line.clone()).unwrap();
            let result = curve
                .subcurve(start.clone().into(), end.clone().into())
                .unwrap();
            let Some(CurveGeometry2::Line(image)) = result.geometry() else {
                panic!("a native line subcurve");
            };
            assert_eq!(image.start(), &line.point_at(start.clone()).unwrap());
            assert_eq!(image.end(), &line.point_at(end.clone()).unwrap());
            assert!(image.shares_support_line(&offset));
            assert_eq!(
                image.retained_offset_relation(&other, &policy),
                Some(crate::segment::RetainedLineRelation2::ParallelDistinct)
            );
            let repeated = image.offset_left(step.clone()).unwrap();
            let expected = source
                .offset_left(if reversed {
                    &half - &step
                } else {
                    &half + &step
                })
                .unwrap();
            assert_eq!(
                repeated.retained_offset_relation(&expected, &policy),
                Some(crate::segment::RetainedLineRelation2::Coincident)
            );
        }
    }

    /// Require a shared center component at offset 81/128 and reject coincident centers
    /// outside the compatible tangent band.
    #[test]
    fn distinct_parallel_sources_keep_a_shared_fillet_center_family() {
        let q = |n: i64, d: i64| (Real::from(n) / Real::from(d)).unwrap();
        // P(t)=(3t/8,9t^2/64). The reversed offsets 41/64 and 5/8
        // join at (0,41/64). Their common clockwise radius-1/128 center
        // support is the offset 81/128. At t=5/9 the two original
        // derivative scales are -17/2197 and 37/2197, respectively.
        let source = QuadraticBezier2::new(
            Point2::from_values(0, 0),
            Point2::new(q(3, 16), Real::zero()),
            Point2::new(q(3, 8), q(9, 64)),
        )
        .parallel_left(Real::zero())
        .unwrap();
        let original = [
            source.with_distance(q(41, 64)).unwrap(),
            source.with_distance(q(5, 8)).unwrap(),
        ];
        let radius = q(1, 128);
        let center_distance = q(81, 128);
        let parameter = CurveParameter2::from(q(5, 9));
        let range = CurveParameterRange2::new_validated(
            CurveParameter2::from(q(5, 9) - q(1, 10_000)),
            CurveParameter2::from(q(5, 9) + q(1, 10_000)),
        );
        let contacts = [
            Point2::new(q(-95, 2496), q(4753, 7488)),
            Point2::new(q(-5, 156), q(4645, 7488)),
        ];
        let center = Point2::new(q(-175, 4992), q(4699, 7488));
        for point in &contacts {
            let dx = point.x() - center.x();
            let dy = point.y() - center.y();
            assert_eq!(&dx * &dx + &dy * &dy, &radius * &radius);
        }
        assert_ne!(contacts[0], contacts[1]);
        let domains = [FilletContactDomain2::AuthoredCurve(CurveCornerMode2::TrimOnly); 2];
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let point_at = |parallel: &BezierParallel2, parameter: &CurveParameter2| {
                analytic_parallel_point_evidence(
                    parallel,
                    parameter,
                    CurveOperation2::Fillet,
                    CurveFamily2::AnalyticParallel,
                    &policy,
                )
                .unwrap()
            };
            for (parallel, expected) in original.iter().zip(&contacts) {
                assert_eq!(
                    point_at(parallel, &parameter)
                        .same_point(&CurvePoint2::from(expected.clone()), &policy,),
                    Classification::Decided(true)
                );
            }
            assert_eq!(
                point_at(
                    &source.with_distance(center_distance.clone()).unwrap(),
                    &parameter
                )
                .same_point(&CurvePoint2::from(center.clone()), &policy),
                Classification::Decided(true)
            );
            let selected = original.each_ref().map(|parallel| {
                crate::bezier_split::BezierSelectedFiberFragment2::new(
                    crate::bezier_split::BezierSelectedFiberSource2::AnalyticParallel(
                        parallel.clone(),
                    ),
                    range.clone(),
                    point_at(parallel, range.start()),
                    point_at(parallel, range.end()),
                )
                .reversed()
            });
            for reversed in [false, true] {
                let curves = if reversed {
                    [selected[1].reversed(), selected[0].reversed()]
                } else {
                    selected.clone()
                };
                let prepared = curves.each_ref().map(|curve| {
                    PreparedFilletCarrier2::new(
                        ExactCornerCarrier2::SelectedFiber(curve),
                        CurveFamily2::AnalyticParallel,
                        domains[0],
                        &policy,
                    )
                    .unwrap()
                });
                let signed_radius = if reversed {
                    radius.clone()
                } else {
                    -radius.clone()
                };
                let previous_offsets = prepared[0]
                    .offsets(&signed_radius, CurveFamily2::AnalyticParallel, &policy)
                    .unwrap();
                let next_offsets = prepared[1]
                    .offsets(&signed_radius, CurveFamily2::AnalyticParallel, &policy)
                    .unwrap();
                let is_shared = |offset: &&FilletOffsetCarrier2<'_, '_>| {
                    matches!(
                        offset, FilletOffsetCarrier2::Parallel { support, .. }
                        if support.distance() == &center_distance
                    )
                };
                let previous = previous_offsets
                    .iter()
                    .flatten()
                    .find(is_shared)
                    .expect("the previous normal sheet reaches the rational center");
                let next = next_offsets
                    .iter()
                    .flatten()
                    .find(is_shared)
                    .expect("the next normal sheet reaches the same rational center");
                let accepted = |parameter: &CurveParameter2| {
                    [previous, next].into_iter().zip(&prepared).enumerate().all(
                        |(axis, (offset, prepared))| {
                            prepared
                                .accepts_offset_contact(
                                    offset,
                                    Some(parameter),
                                    axis == 0,
                                    &signed_radius,
                                    CurveFamily2::AnalyticParallel,
                                    &policy,
                                )
                                .unwrap()
                        },
                    )
                };
                assert!(accepted(&parameter));
                // Coincident centers alone do not establish original tangent
                // orientation. Outside the opposite-sign cusp band these
                // same center supports are incompatible normal sheets.
                assert!(!accepted(&CurveParameter2::from(Real::zero())));
                assert!(!accepted(&CurveParameter2::from(Real::one())));
                let constraints = [
                    prepared[0]
                        .component_normal_constraint(
                            previous,
                            &signed_radius,
                            hypersolve::CurveResultantParameter::First,
                            CurveFamily2::AnalyticParallel,
                        )
                        .unwrap()
                        .unwrap(),
                    prepared[1]
                        .component_normal_constraint(
                            next,
                            &signed_radius,
                            hypersolve::CurveResultantParameter::Second,
                            CurveFamily2::AnalyticParallel,
                        )
                        .unwrap()
                        .unwrap(),
                ];
                let centers = fillet_offset_centers(
                    previous,
                    next,
                    domains,
                    CurveFamily2::AnalyticParallel,
                    CurveFamily2::AnalyticParallel,
                    Some(&constraints),
                    &policy,
                )
                .expect("the exact common center support must classify");
                assert!(
                    !centers.components.is_empty(),
                    "different original offsets have a noncollapsed diagonal center family"
                );
                assert!(centers.components.iter().any(|component| {
                    component
                        .contains_pair(&parameter, &parameter, &policy)
                        .unwrap()
                        == Classification::Decided(true)
                }));
                for outside in [Real::zero(), Real::one()] {
                    let outside = CurveParameter2::from(outside);
                    for component in &centers.components {
                        assert_eq!(
                            component
                                .contains_pair(&outside, &outside, &policy)
                                .unwrap(),
                            Classification::Decided(false)
                        );
                    }
                }
            }
        }
    }

    /// Recover the exact trim at u = 7/9 beyond a parabola offset cusp and verify sweep
    /// orientation under reversal.
    #[test]
    fn selected_parallel_fillet_keeps_contacts_beyond_interior_cusps() {
        let q = |n: i64, d: i64| (Real::from(n) / Real::from(d)).unwrap();
        // P(u)=(x,x^2), x=(12u-6)/5, with left offset 1. Its
        // midpoint traverses against P, but u=7/9 (x=2/3) agrees with P.
        let source = QuadraticBezier2::new(
            Point2::new(q(-6, 5), q(36, 25)),
            Point2::new(Real::zero(), q(-36, 25)),
            Point2::new(q(6, 5), q(36, 25)),
        )
        .parallel_left(Real::one())
        .unwrap();
        let start = Point2::new(q(-18, 65), q(593, 325));
        let end = Point2::new(q(18, 65), q(593, 325));
        let line =
            LineSeg2::try_new(end.clone(), end.translated(Real::zero(), Real::one())).unwrap();
        let selected = crate::bezier_split::BezierSelectedFiberFragment2::new(
            crate::bezier_split::BezierSelectedFiberSource2::AnalyticParallel(source),
            CurveParameterRange2::unit(),
            start.into(),
            end.into(),
        );
        // The tangent at x=2/3 is (3,4)/5. A circle of radius 80/39
        // centered at (-346/195,1331/585) is tangent there and to the
        // upward line through the source endpoint. Both contacts are strict
        // trims: u=7/9 and v=1318/2925. All design values are rational.
        let center = CurvePoint2::from(Point2::new(q(-346, 195), q(1331, 585)));
        let source_parameter = CurveParameter2::from(q(7, 9));
        let line_parameter = q(1318, 2925);
        let radius = q(80, 39);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for reversed in [false, true] {
                let reversed_selected = selected.reversed();
                let reversed_line = line.reversed();
                let (previous, next, previous_family, next_family) = if reversed {
                    (
                        ExactCornerCarrier2::Line(&reversed_line),
                        ExactCornerCarrier2::SelectedFiber(&reversed_selected),
                        CurveFamily2::Line,
                        CurveFamily2::AnalyticParallel,
                    )
                } else {
                    (
                        ExactCornerCarrier2::SelectedFiber(&selected),
                        ExactCornerCarrier2::Line(&line),
                        CurveFamily2::AnalyticParallel,
                        CurveFamily2::Line,
                    )
                };
                let solutions = solve_carrier_fillet_corner(
                    previous,
                    next,
                    &radius,
                    true,
                    [FilletContactDomain2::AuthoredCurve(CurveCornerMode2::TrimOnly); 2],
                    previous_family,
                    next_family,
                    None,
                    &policy,
                )
                .unwrap();
                let candidates = solutions.into_solutions();
                let expected_line = CurveParameter2::from(if reversed {
                    Real::one() - &line_parameter
                } else {
                    line_parameter.clone()
                });
                let candidate = candidates.iter().find(|candidate| {
                    let (source_cut, line_cut) = if reversed {
                        (&candidate.next, &candidate.previous)
                    } else {
                        (&candidate.previous, &candidate.next)
                    };
                    source_cut.parameter.as_ref().is_some_and(|parameter| {
                        parameter.same_value(&source_parameter, &policy).unwrap()
                            == Classification::Decided(true)
                    }) && line_cut.parameter.as_ref().is_some_and(|parameter| {
                        parameter.same_value(&expected_line, &policy).unwrap()
                            == Classification::Decided(true)
                    })
                });
                let candidate = candidate
                    .expect("the exact tangent circle on the outer source branch must be retained");
                assert_eq!(candidate.clockwise, reversed);
                assert_eq!(
                    candidate.center.same_point(&center, &policy),
                    Classification::Decided(true)
                );
            }
        }
    }

    /// Allow both extensions across a source cusp and require the tangency at u = 7/9
    /// and v = −43/320.
    #[test]
    fn parallel_fillet_extension_keeps_contacts_across_source_cusps() {
        let q = |n: i64, d: i64| (Real::from(n) / Real::from(d)).unwrap();
        let source = QuadraticBezier2::new(
            Point2::new(q(-6, 5), q(36, 25)),
            Point2::new(Real::zero(), q(-36, 25)),
            Point2::new(q(6, 5), q(36, 25)),
        )
        .parallel_left(Real::one())
        .unwrap();
        // The finite source x-range [0,3/8] has negative derivative scale.
        // Extending to x=2/3 crosses its cusp and reaches positive scale.
        let start = Point2::from_values(0, 1);
        let end = Point2::new(q(-9, 40), q(301, 320));
        let range = BezierParameterRange2::new_validated(
            BezierParameter2::Exact(q(1, 2)),
            BezierParameter2::Exact(q(21, 32)),
        );
        let selected = crate::bezier_split::BezierSelectedFiberFragment2::new(
            crate::bezier_split::BezierSelectedFiberSource2::AnalyticParallel(source.clone()),
            CurveParameterRange2::from_bezier_range(range.clone()),
            start.into(),
            end.clone().into(),
        );
        let line =
            LineSeg2::try_new(end.clone(), end.translated(Real::zero(), -Real::one())).unwrap();
        // Radius 11/216, center (-47/270,43/40), contacts u=7/9 and
        // v=-43/320. Both contacts extend their respective authored curves.
        let center = CurvePoint2::from(Point2::new(q(-47, 270), q(43, 40)));
        let source_parameter = CurveParameter2::from(q(7, 9));
        let line_parameter = q(-43, 320);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let Classification::Decided(retained) =
                crate::BezierParallelFragment2::try_new(source.clone(), range.clone(), &policy)
                    .unwrap()
            else {
                panic!("the finite source fragment is regular and cusp-free")
            };
            for is_selected in [false, true] {
                for reversed in [false, true] {
                    let reversed_selected = selected.reversed();
                    let reversed_retained = retained.reversed();
                    let reversed_line = line.reversed();
                    for mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                        let carrier = match (is_selected, reversed) {
                            (false, false) => ExactCornerCarrier2::AnalyticParallel(&retained),
                            (false, true) => {
                                ExactCornerCarrier2::AnalyticParallel(&reversed_retained)
                            }
                            (true, false) => ExactCornerCarrier2::SelectedFiber(&selected),
                            (true, true) => ExactCornerCarrier2::SelectedFiber(&reversed_selected),
                        };
                        let (previous, next, previous_family, next_family) = if reversed {
                            (
                                ExactCornerCarrier2::Line(&reversed_line),
                                carrier,
                                CurveFamily2::Line,
                                CurveFamily2::AnalyticParallel,
                            )
                        } else {
                            (
                                carrier,
                                ExactCornerCarrier2::Line(&line),
                                CurveFamily2::AnalyticParallel,
                                CurveFamily2::Line,
                            )
                        };
                        let solutions = solve_carrier_fillet_corner(
                            previous,
                            next,
                            &q(11, 216),
                            true,
                            [FilletContactDomain2::AuthoredCurve(mode); 2],
                            previous_family,
                            next_family,
                            None,
                            &policy,
                        )
                        .unwrap();
                        let candidates = solutions.into_solutions();
                        let expected_line = CurveParameter2::from(if reversed {
                            Real::one() - &line_parameter
                        } else {
                            line_parameter.clone()
                        });
                        let candidate = candidates.iter().find(|candidate| {
                            let (source_cut, line_cut) = if reversed {
                                (&candidate.next, &candidate.previous)
                            } else {
                                (&candidate.previous, &candidate.next)
                            };
                            source_cut.parameter.as_ref().is_some_and(|parameter| {
                                parameter.same_value(&source_parameter, &policy).unwrap()
                                    == Classification::Decided(true)
                            }) && line_cut.parameter.as_ref().is_some_and(|parameter| {
                                parameter.same_value(&expected_line, &policy).unwrap()
                                    == Classification::Decided(true)
                            })
                        });
                        assert_eq!(
                            candidate.is_some(),
                            mode == CurveCornerMode2::TrimOrExtend,
                            "a cusp changes orientation, not the authorized extension domain"
                        );
                        if let Some(candidate) = candidate {
                            assert_eq!(candidate.clockwise, reversed);
                            assert_eq!(candidate.previous.placement, CornerPlacement2::Extension);
                            assert_eq!(candidate.next.placement, CornerPlacement2::Extension);
                            assert_eq!(
                                candidate.center.same_point(&center, &policy),
                                Classification::Decided(true)
                            );
                        }
                    }
                }
            }
        }
    }

    /// Check dot and cross signs at both outer contacts against the source derivative,
    /// including reversed traversal.
    #[test]
    fn fillet_center_contacts_keep_source_orientation_across_support_cusps() {
        let p = Point2::from_values;
        let half = r!(1 / 2);
        let quarter = r!(1 / 4);
        let curve = QuadraticBezier2::new(p(4, 0), p(3, 4), p(2, 0));
        let authored = Curve2::try_from(curve.clone()).unwrap();
        let line = LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let prepared = PreparedFilletCarrier2::new(
                ExactCornerCarrier2::Line(&line),
                CurveFamily2::Line,
                FilletContactDomain2::AuthoredCurve(CurveCornerMode2::TrimOnly),
                &policy,
            )
            .unwrap();
            let [Some(previous), None] = prepared
                .offsets(&half, CurveFamily2::Line, &policy)
                .unwrap()
            else {
                panic!("a line has one oriented center support");
            };
            let parallel = curve.parallel_left(Real::zero()).unwrap();
            let Classification::Decided(retained) = crate::BezierParallelFragment2::try_new(
                parallel.clone(),
                BezierParameterRange2::new_validated(
                    BezierParameter2::Exact(Real::zero()),
                    BezierParameter2::Exact(Real::one()),
                ),
                &policy,
            )
            .unwrap() else {
                panic!("the zero-distance cap is regular");
            };
            let selected = crate::bezier_split::BezierSelectedFiberFragment2::new(
                crate::bezier_split::BezierSelectedFiberSource2::AnalyticParallel(parallel.clone()),
                CurveParameterRange2::unit(),
                p(4, 0).into(),
                p(2, 0).into(),
            );
            let reversed_retained = retained.reversed();
            let reversed_selected = selected.reversed();
            for (source, reversed) in [
                (
                    FilletParallelSource2::Direct(ExactCornerBezier2::Direct(&authored)),
                    false,
                ),
                (FilletParallelSource2::Retained(&retained), false),
                (FilletParallelSource2::Selected(&selected), false),
                (FilletParallelSource2::Retained(&reversed_retained), true),
                (FilletParallelSource2::Selected(&reversed_selected), true),
            ] {
                let next = FilletOffsetCarrier2::Parallel {
                    source,
                    support: parallel.with_distance(half.clone()).unwrap(),
                };
                let centers = fillet_offset_centers(
                    &previous,
                    &next,
                    [FilletContactDomain2::AuthoredCurve(CurveCornerMode2::TrimOnly); 2],
                    CurveFamily2::Line,
                    CurveFamily2::QuadraticBezier,
                    None,
                    &policy,
                )
                .unwrap();
                assert_eq!(centers.iter().count(), 2);
                for center in centers.iter() {
                    let parameter = center.next_parameter.as_ref().unwrap();
                    let Classification::Decided(side) = parameter
                        .polynomial_sign(&[-half.clone(), Real::one()], &policy)
                        .unwrap()
                    else {
                        panic!("each contact lies on one side of the cap");
                    };
                    let boundary = if side == RealSign::Negative {
                        quarter.clone()
                    } else {
                        Real::one() - &quarter
                    };
                    assert_eq!(
                        parameter
                            .polynomial_sign(&[-boundary, Real::one()], &policy)
                            .unwrap(),
                        Classification::Decided(side)
                    );
                    // P'=(-2,8-16t): its dot with the positive x-axis is
                    // negative, and P' x (1,0) has the sign of t-1/2.
                    // At these outer contacts the offset scale is positive;
                    // at the unrelated midpoint it is negative (radius 1/4).
                    let evidence = center.retained_anchor_evidence.as_ref().unwrap();
                    assert_eq!(
                        evidence.dot,
                        Some(if reversed {
                            RealSign::Positive
                        } else {
                            RealSign::Negative
                        })
                    );
                    assert_eq!(
                        evidence.cross,
                        Some(if reversed {
                            reverse_fillet_sign(side)
                        } else {
                            side
                        })
                    );
                    assert_eq!(
                        evidence.source_direction,
                        Some(if reversed {
                            RealSign::Negative
                        } else {
                            RealSign::Positive
                        })
                    );
                }
            }
        }
    }
    /// Require opposite local orientations for degree-135 selected roots on opposite
    /// sides of a cusp despite blocked projection.
    #[test]
    fn parallel_derivative_orientation_replays_unprojectable_selected_fibers() {
        let p = Point2::from_values;
        let half = r!(1 / 2);
        let parallel = QuadraticBezier2::new(p(4, 0), p(3, 4), p(2, 0))
            .parallel_left(half.clone())
            .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            // u^135 = 1/(2*scale^9). The first root lies in (0.99,1),
            // the second in (0.49,0.5), on opposite sides of a support cusp.
            for (scale, expected) in [(1, RealSign::Positive), (32_768, RealSign::Negative)] {
                let selected = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
                    half.clone(),
                    scale,
                    &policy,
                );
                assert!(matches!(
                    selected.promoted_bezier_parameter(&policy).unwrap(),
                    Classification::Uncertain(_)
                ));
                let parameter = CurveParameter2::from_selected_fiber(selected);
                assert_eq!(
                    parallel
                        .parallel_derivative_scale_sign(&parameter, &policy)
                        .unwrap(),
                    Classification::Decided(expected)
                );
            }
        }
    }

    /// Vary the two circular extension permissions independently and check which center
    /// contacts survive publication.
    #[test]
    fn fillet_domains_control_each_circular_contact_independently() {
        let line =
            LineSeg2::try_new(Point2::from_values(-3, 0), Point2::from_values(0, 0)).unwrap();
        let arc = CircularArc2::try_from_center(
            Point2::from_values(1, 0),
            Point2::from_values(0, -1),
            Point2::from_values(0, 0),
            true,
        )
        .unwrap();
        let radius = r!(1 / 4);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            // These finite charts need not meet at the authored vertex. Each
            // extension permission belongs to its own source and is applied
            // both to center enumeration and to contact publication.
            for (previous_mode, next_mode, count) in [
                (CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOnly, 0),
                (
                    CurveCornerMode2::TrimOrExtend,
                    CurveCornerMode2::TrimOnly,
                    1,
                ),
                (
                    CurveCornerMode2::TrimOnly,
                    CurveCornerMode2::TrimOrExtend,
                    2,
                ),
                (
                    CurveCornerMode2::TrimOrExtend,
                    CurveCornerMode2::TrimOrExtend,
                    4,
                ),
            ] {
                let solutions = solve_carrier_fillet_corner(
                    ExactCornerCarrier2::Line(&line),
                    ExactCornerCarrier2::Arc(&arc),
                    &radius,
                    false,
                    [
                        FilletContactDomain2::AuthoredCurve(previous_mode),
                        FilletContactDomain2::AuthoredCurve(next_mode),
                    ],
                    CurveFamily2::Line,
                    CurveFamily2::CircularArc,
                    None,
                    &policy,
                )
                .unwrap();
                assert_eq!(
                    solutions.solutions().len(),
                    count,
                    "previous={previous_mode:?}, next={next_mode:?}, policy={policy:?}"
                );
            }
        }
    }

    /// Check that admitting continuation of one analytic parallel leaves the opposite
    /// contact restricted to its finite source.
    #[test]
    fn fillet_parallel_domains_expand_only_the_authorized_source() {
        let half = r!(1 / 2);
        let first = QuadraticBezier2::new(
            Point2::from_values(0, 0),
            Point2::new(half.clone(), Real::zero()),
            Point2::from_values(1, 0),
        );
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for exterior_is_previous in [false, true] {
                let x = if exterior_is_previous {
                    Real::from(2) + &half
                } else {
                    Real::one() + &half
                };
                let y = if exterior_is_previous {
                    Real::zero()
                } else {
                    Real::from(2)
                };
                let second = QuadraticBezier2::new(
                    Point2::new(x.clone(), y.clone()),
                    Point2::new(x.clone(), &y + Real::one()),
                    Point2::new(x, &y + Real::from(2)),
                );
                let first_curve = Curve2::try_from(first.clone()).unwrap();
                let second_curve = Curve2::try_from(second.clone()).unwrap();
                let previous = FilletOffsetCarrier2::Parallel {
                    source: FilletParallelSource2::Direct(ExactCornerBezier2::Direct(&first_curve)),
                    support: first.parallel_left(Real::one()).unwrap(),
                };
                let next = FilletOffsetCarrier2::Parallel {
                    source: FilletParallelSource2::Direct(ExactCornerBezier2::Direct(
                        &second_curve,
                    )),
                    support: second.parallel_left(Real::one()).unwrap(),
                };
                for previous_mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                    for next_mode in [CurveCornerMode2::TrimOnly, CurveCornerMode2::TrimOrExtend] {
                        let centers = fillet_offset_centers(
                            &previous,
                            &next,
                            [
                                FilletContactDomain2::AuthoredCurve(previous_mode),
                                FilletContactDomain2::AuthoredCurve(next_mode),
                            ],
                            CurveFamily2::QuadraticBezier,
                            CurveFamily2::QuadraticBezier,
                            None,
                            &policy,
                        )
                        .unwrap();
                        let expected = if exterior_is_previous {
                            previous_mode
                        } else {
                            next_mode
                        } == CurveCornerMode2::TrimOrExtend;
                        assert!(centers.coincident.is_none());
                        assert_eq!(
                            centers.iter().count(),
                            usize::from(expected),
                            "exterior_previous={exterior_is_previous}, previous={previous_mode:?}, next={next_mode:?}, policy={policy:?}"
                        );
                        if let Some(center) = centers.iter().next() {
                            let expected_parameters = if exterior_is_previous {
                                [Real::one() + &half, half.clone()]
                            } else {
                                [half.clone(), -&half]
                            };
                            for (previous, expected) in
                                [true, false].into_iter().zip(expected_parameters)
                            {
                                assert_eq!(
                                    center
                                        .parameter(previous)
                                        .unwrap()
                                        .cmp_by_refinement(&expected.into(), &policy)
                                        .unwrap(),
                                    Classification::Decided(std::cmp::Ordering::Equal)
                                );
                            }
                        }
                    }
                }
            }
        }
    }

    /// Build the same clamped quadratic as a polynomial B-spline and a unit-weight NURBS
    /// on `[3,7]` so unit-chart leakage changes the cut.
    fn corner_splines_in_shifted_knot_domain(policy: &CurveContext) -> [Curve2; 2] {
        let controls = vec![
            Point2::from_values(0, 0),
            Point2::from_values(0, 1),
            Point2::from_values(1, 2),
        ];
        let knots = vec![3, 3, 3, 7, 7, 7]
            .into_iter()
            .map(Real::from)
            .collect::<Vec<_>>();
        [
            crate::test_support::certified(
                Curve2::try_polynomial_bspline_with_policy(
                    2,
                    controls.clone(),
                    knots.clone(),
                    policy,
                )
                .unwrap(),
            ),
            crate::test_support::certified(
                Curve2::try_nurbs_with_policy(2, controls, vec![Real::one(); 3], knots, policy)
                    .unwrap(),
            ),
        ]
    }

    /// Require a nonscalar cut parameter in the original knot chart and certified
    /// coincidence between its evaluated image and the retained cut.
    fn assert_spline_cut_replays_in_authored_chart(
        curve: &Curve2,
        cut: &CornerCut2,
        policy: &CurveContext,
    ) {
        let parameter = cut
            .parameter
            .as_ref()
            .expect("a spline cut retains its parameter");
        assert!(
            parameter.scalar().is_none(),
            "the fixture must exercise selected transport"
        );
        let point = curve
            .point_at_with_policy(parameter, policy)
            .expect("selected cut lies in the authored knot domain");
        assert_eq!(point.certainty, crate::CurveCertainty::Certified);
        let equal = point.value.coincides_with_with_policy(&cut.point, policy);
        assert_eq!(equal.certainty, crate::CurveCertainty::Certified);
        assert_eq!(equal.value, Classification::Decided(true));
    }

    /// Reevaluate selected chamfer cuts on both spline families in their shifted knot
    /// chart and certify incidence.
    #[test]
    fn selected_spline_chamfer_cuts_reenter_the_authored_parameter_domain() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for curve in corner_splines_in_shifted_knot_domain(&policy) {
                for previous in [false, true] {
                    let carrier =
                        exact_corner_carrier(&curve, previous, CurveOperation2::Chamfer, &policy)
                            .unwrap()
                            .unwrap();
                    let cuts = corner_chamfer_cuts(
                        carrier,
                        &Real::one(),
                        RealSign::Positive,
                        previous,
                        CurveCornerMode2::TrimOnly,
                        false,
                        CurveOperation2::Chamfer,
                        curve.family(),
                        &policy,
                    )
                    .unwrap();
                    assert!(!cuts.is_empty());
                    for cut in cuts.iter() {
                        assert_spline_cut_replays_in_authored_chart(&curve, cut, &policy);
                    }
                }
            }
        }
    }

    /// Require selected fillet tangencies to replay on the original spline over `[3,7]`
    /// with certified coincidence.
    #[test]
    fn selected_spline_fillet_cuts_reenter_the_authored_parameter_domain() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for curve in corner_splines_in_shifted_knot_domain(&policy) {
                let line = Curve2::try_from(
                    LineSeg2::try_new(Point2::from_values(-4, 0), Point2::from_values(0, 0))
                        .unwrap(),
                )
                .unwrap();
                let solutions = solve_exact_fillet_corner(
                    exact_corner_carrier(&line, true, CurveOperation2::Fillet, &policy)
                        .unwrap()
                        .unwrap(),
                    exact_corner_carrier(&curve, false, CurveOperation2::Fillet, &policy)
                        .unwrap()
                        .unwrap(),
                    &Real::one(),
                    RealSign::Positive,
                    CurveCornerMode2::TrimOnly,
                    false,
                    line.family(),
                    curve.family(),
                    None,
                    &policy,
                )
                .unwrap();
                let solutions = solutions.into_solutions();
                assert!(!solutions.is_empty());
                let cuts: Vec<_> = solutions
                    .into_iter()
                    .map(|solution| solution.next)
                    .collect();
                for cut in &cuts {
                    assert_spline_cut_replays_in_authored_chart(&curve, cut, &policy);
                }
            }
        }
    }

    /// Check reuse of distinct endpoint projections, release of the owning curve and
    /// certified bounds after release.
    #[test]
    fn retained_endpoints_share_projections_without_retaining_the_curve_owner() {
        let parallel = QuadraticBezier2::new(
            Point2::from_values(0, 0),
            Point2::from_values(2, 2),
            Point2::from_values(4, 0),
        )
        .parallel_left(Real::one())
        .unwrap();
        let range = BezierParameterRange2::new_validated(
            BezierParameter2::Exact(Real::zero()),
            BezierParameter2::Exact(Real::one()),
        );
        let Classification::Decided(fragment) =
            crate::BezierParallelFragment2::try_new(parallel, range, &CurveContext::STRICT)
                .unwrap()
        else {
            panic!("regular analytic parallel")
        };
        let curve =
            Curve2::from_retained_fragment(crate::BezierSplitFragment2::AnalyticParallel(fragment))
                .unwrap();
        let owner = Shared::clone(&curve.data);
        let start = curve.start();
        let end = curve.end();
        for _ in 0..16 {
            assert!(start.shares_storage(&curve.start()));
            assert!(end.shares_storage(&curve.end()));
        }
        assert!(!start.shares_storage(&end));
        drop(curve);
        // The observer must now hold the only reference. Destroy the
        // complete carrier before checking the surviving endpoint bounds.
        drop(Shared::try_unwrap(owner).expect("endpoints retained their former curve owner"));
        for point in [start, end] {
            let bounds = point.bounds_with_policy(&CurveContext::STRICT);
            assert_eq!(bounds.certainty, crate::CurveCertainty::Certified);
            assert!(matches!(bounds.value, Classification::Decided(_)));
        }
    }

    /// Restrict a polynomial from an exterior parameter to zero and check the original
    /// start as the new end.
    #[test]
    fn polynomial_exterior_subcurve_can_end_at_parameter_zero() {
        let source = CubicBezier2::new(
            Point2::from_values(0, 0),
            Point2::from_values(1, 2),
            Point2::from_values(3, 2),
            Point2::from_values(4, 0),
        );
        let start = -Real::one();
        let middle = (-Real::one() / Real::from(2_i8)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let exterior = source
                .subcurve_between_affine_exact(&start, &Real::zero(), &policy)
                .expect("a finite exterior interval ending at zero must materialize");
            assert_eq!(exterior.start(), &source.point_at(start.clone()).unwrap());
            assert_eq!(exterior.end(), source.start());
            assert_eq!(
                exterior.point_at(r!(1 / 2)).unwrap(),
                source.point_at(middle.clone()).unwrap()
            );
        }
    }

    /// Check the endpoints and midpoint of a seam edit's direct cubic body for both
    /// interior cuts and two-sided extension.
    #[test]
    fn represented_single_curve_seam_materializes_one_direct_bezier_interval() {
        let cubic = CubicBezier2::new(
            Point2::from_values(0, 0),
            Point2::from_values(2, 0),
            Point2::from_values(0, 2),
            Point2::from_values(0, 0),
        );
        let source = Curve2::try_from(cubic.clone()).unwrap();
        let next_parameter = r!(1 / 4);
        let previous_parameter = r!(3 / 4);
        let next_point = cubic.point_at(next_parameter.clone()).unwrap();
        let previous_point = cubic.point_at(previous_parameter.clone()).unwrap();
        let next = CornerCut2 {
            parameter: exact_corner_parameter(next_parameter),
            point: next_point.clone().into(),
            placement: CornerPlacement2::Trim,
        };
        let previous = CornerCut2 {
            parameter: exact_corner_parameter(previous_parameter),
            point: previous_point.clone().into(),
            placement: CornerPlacement2::Trim,
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let MaterializedCornerBody2::One(body) = materialize_single_curve_corner_body(
                &source,
                &previous,
                &next,
                CurveOperation2::Chamfer,
                &policy,
            )
            .expect("one represented seam interval must materialize once") else {
                panic!("one direct Bezier seam must remain one exact interval");
            };
            assert_eq!(body.family(), CurveFamily2::CubicBezier);
            assert_eq!(body.start(), crate::CurvePoint2::from(next_point.clone()));
            assert_eq!(body.end(), crate::CurvePoint2::from(previous_point.clone()));
            let Some(CurveGeometry2::CubicBezier(body)) = body.geometry() else {
                unreachable!();
            };
            assert_eq!(
                body.point_at(r!(1 / 2)).unwrap(),
                cubic.point_at(r!(1 / 2)).unwrap()
            );
        }

        let next_parameter = (-Real::one() / Real::from(4_i8)).unwrap();
        let previous_parameter = r!(5 / 4);
        let next_point = cubic.point_at(next_parameter.clone()).unwrap();
        let previous_point = cubic.point_at(previous_parameter.clone()).unwrap();
        let next = CornerCut2 {
            parameter: exact_corner_parameter(next_parameter),
            point: next_point.clone().into(),
            placement: CornerPlacement2::Extension,
        };
        let previous = CornerCut2 {
            parameter: exact_corner_parameter(previous_parameter),
            point: previous_point.clone().into(),
            placement: CornerPlacement2::Extension,
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let MaterializedCornerBody2::One(body) = materialize_single_curve_corner_body(
                &source,
                &previous,
                &next,
                CurveOperation2::Chamfer,
                &policy,
            )
            .expect("one direct Bezier exterior seam interval must materialize") else {
                panic!("one direct Bezier exterior seam must remain one exact interval");
            };
            assert_eq!(body.start(), crate::CurvePoint2::from(next_point.clone()));
            assert_eq!(body.end(), crate::CurvePoint2::from(previous_point.clone()));
            let Some(CurveGeometry2::CubicBezier(body)) = body.geometry() else {
                unreachable!();
            };
            assert_eq!(
                body.point_at(r!(1 / 2)).unwrap(),
                cubic.point_at(r!(1 / 2)).unwrap()
            );
        }
    }

    /// Isolate the positive root of `d t² = 1` in the unit interval. The fixture requires
    /// a single root there.
    fn selected_inverse_square_parameter(
        denominator: i8,
        policy: &CurveContext,
    ) -> BezierParameter2 {
        let polynomial = match crate::BezierParameterPolynomial::try_new_power_basis_with_policy(
            vec![-Real::one(), Real::zero(), Real::from(denominator)],
            policy,
        )
        .expect("the selected inverse-square polynomial is valid")
        {
            Classification::Decided(polynomial) => polynomial,
            Classification::Uncertain(reason) => {
                panic!("the selected inverse-square polynomial must decide: {reason:?}")
            }
        };
        let roots = match polynomial
            .isolate_unit_interval_roots_with_policy(policy)
            .expect("the selected inverse-square roots isolate")
        {
            Classification::Decided(roots) => roots,
            Classification::Uncertain(reason) => {
                panic!("the selected inverse-square root must decide: {reason:?}")
            }
        };
        let [parameter] = roots.as_slice() else {
            panic!("one positive inverse-square root must lie in the unit interval")
        };
        parameter.clone()
    }

    /// Exercise a chord lacking a represented support or tangent and require additional
    /// extension solutions with recursive parameter evidence.
    #[test]
    fn native_arc_and_nonrepresented_chord_share_extension_projection() {
        let radius = r!(1 / 100);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let selected_parameter = selected_inverse_square_parameter(2, &policy);
            let diagonal = RationalBezier2::try_new(
                vec![Point2::from_values(0, 0), Point2::from_values(1, 1)],
                vec![Real::one(); 2],
            )
            .unwrap();
            let corner = crate::tests::decided(
                crate::rational_bezier_general::exact_contact_point_evidence(
                    &diagonal,
                    &selected_parameter,
                    &policy,
                )
                .unwrap(),
            );
            let translated = |point: &CurvePoint2, x, y| {
                match crate::BezierAlgebraicChord2::translated_endpoint(
                    point,
                    &Real::from(x),
                    &Real::from(y),
                    &policy,
                )
                .unwrap()
                {
                    Classification::Decided(point) => point,
                    Classification::Uncertain(reason) => {
                        panic!("the selected translation must decide: {reason:?}")
                    }
                }
            };
            let previous = crate::BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
                translated(&corner, 0, -4),
                corner,
                crate::bezier_offset::BezierAlgebraicChordAxisDirection2::PositiveY,
                &policy,
            )
            .unwrap();
            let half = r!(1 / 2);
            let selected_coordinate = half.sqrt().unwrap();
            let arc_start = Point2::new(selected_coordinate.clone(), selected_coordinate.clone());
            let arc_end = Point2::new(
                &selected_coordinate + Real::one(),
                &selected_coordinate + Real::one(),
            );
            let arc_center = Point2::new(
                selected_coordinate.clone(),
                &selected_coordinate + Real::one(),
            );
            let arc = CircularArc2::try_from_center(arc_start, arc_end.clone(), arc_center, false)
                .expect("the native quarter circle is valid");
            let closing = match crate::BezierAlgebraicChord2::try_new(
                CurvePoint2::from(arc_end),
                previous.start().clone(),
                &policy,
            )
            .unwrap()
            {
                Classification::Decided(chord) => chord,
                Classification::Uncertain(reason) => {
                    panic!("the closing selected chord must decide: {reason:?}")
                }
            };
            assert!(closing.exact_line().is_none());
            assert!(
                closing
                    .strict_provenance_support_line(&policy)
                    .unwrap()
                    .is_none()
            );
            assert!(closing.certified_unit_tangent().is_none());

            for reversed in [false, true] {
                let constraint_reversed_closing = closing.reversed().unwrap();
                let constraint_reversed_arc = arc.reversed().unwrap();
                let solve = |mode| {
                    if reversed {
                        solve_exact_fillet_corner(
                            ExactCornerCarrier2::AlgebraicChord(&constraint_reversed_closing),
                            ExactCornerCarrier2::Arc(&constraint_reversed_arc),
                            &radius,
                            RealSign::Positive,
                            mode,
                            false,
                            CurveFamily2::RationalBezier,
                            CurveFamily2::CircularArc,
                            None,
                            &policy,
                        )
                    } else {
                        solve_exact_fillet_corner(
                            ExactCornerCarrier2::Arc(&arc),
                            ExactCornerCarrier2::AlgebraicChord(&closing),
                            &radius,
                            RealSign::Positive,
                            mode,
                            false,
                            CurveFamily2::CircularArc,
                            CurveFamily2::RationalBezier,
                            None,
                            &policy,
                        )
                    }
                };
                let trim = solve(CurveCornerMode2::TrimOnly)
                    .expect("the native arc/chord trim solve must complete");
                let extended = solve(CurveCornerMode2::TrimOrExtend)
                    .expect("the native arc/chord extension solve must complete");
                assert!(!trim.solutions().is_empty());
                assert!(extended.solutions().len() > trim.solutions().len());
                let retains_recursive_parameter = |corner: &FilletCorner2| {
                    corner
                        .retained_frame
                        .as_ref()
                        .and_then(|frame| frame.anchor_evidence.as_ref())
                        .and_then(|evidence| evidence.deferred_arc_contact.as_ref())
                        .and_then(|deferred| deferred.contact_seed.as_ref())
                        .is_some_and(|seed| seed.parameter.as_recursive_projective().is_some())
                };
                assert!(extended.solutions().iter().any(retains_recursive_parameter));
            }
        }
    }

    /// Materialize the rational extension to t = 3/2 before the pole at two and check
    /// the endpoint (3, 9).
    #[test]
    fn represented_rational_corner_extension_materializes_before_its_pole() {
        let half = r!(1 / 2);
        let quarter = r!(1 / 4);
        let source = Curve2::try_from(
            RationalBezier2::try_new(
                vec![
                    Point2::from_values(0, 0),
                    Point2::new(half, Real::zero()),
                    Point2::from_values(1, 1),
                ],
                vec![Real::one(), r!(1 / 2), quarter],
            )
            .unwrap(),
        )
        .unwrap();
        let parameter = r!(3 / 2);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let extended = materialize_corner_cut(
                &source,
                &CornerCut2 {
                    parameter: exact_corner_parameter(parameter.clone()),
                    point: Point2::from_values(3, 9).into(),
                    placement: CornerPlacement2::Extension,
                },
                true,
                CurveOperation2::Chamfer,
                &policy,
            )
            .expect("the represented pre-pole interval must materialize");
            assert_eq!(
                extended.start(),
                crate::CurvePoint2::from(Point2::from_values(0, 0).clone())
            );
            assert_eq!(
                extended.end(),
                crate::CurvePoint2::from(Point2::from_values(3, 9).clone())
            );
        }
    }

    /// Require the setback √68 to select exactly the pre-pole contact (3, 9) at t = 3/2
    /// under both policies.
    #[test]
    fn rational_chamfer_solver_retains_pre_pole_extension() {
        let half = r!(1 / 2);
        let quarter = r!(1 / 4);
        let previous = Curve2::try_from(
            RationalBezier2::try_new(
                vec![
                    Point2::from_values(0, 0),
                    Point2::new(half.clone(), Real::zero()),
                    Point2::from_values(1, 1),
                ],
                vec![Real::one(), half, quarter],
            )
            .unwrap(),
        )
        .unwrap();
        let next = Curve2::try_from(
            LineSeg2::try_new(Point2::from_values(1, 1), Point2::from_values(1, 12)).unwrap(),
        )
        .unwrap();
        let setback = Real::from(68_i8).sqrt().unwrap();
        let expected_parameter = r!(3 / 2);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let previous_carrier =
                exact_corner_carrier(&previous, true, CurveOperation2::Chamfer, &policy)
                    .unwrap()
                    .unwrap();
            let next_carrier =
                exact_corner_carrier(&next, false, CurveOperation2::Chamfer, &policy)
                    .unwrap()
                    .unwrap();
            let solution = solve_exact_chamfer_corner(
                previous_carrier,
                next_carrier,
                &setback,
                &Real::zero(),
                RealSign::Positive,
                RealSign::Zero,
                CurveCornerMode2::TrimOrExtend,
                false,
                false,
                previous.family(),
                next.family(),
                &policy,
            )
            .expect("the shared solver must retain the pre-pole rational contact");
            let CurveCornerSolutions2::Unique(solution) = solution else {
                panic!("the pre-pole rational contact must be unique");
            };
            assert_eq!(
                solution.previous.exact_parameter(),
                Some(&expected_parameter)
            );
            assert_eq!(
                solution.previous.exact_point(),
                Some(&Point2::from_values(3, 9))
            );
        }
    }

    /// Check that the normal frame retains its center support, selected parameter,
    /// strict policy and signed distance −2.
    #[test]
    fn parallel_fillet_frame_retains_selected_normal_and_radial_distance() {
        let source = QuadraticBezier2::new(
            Point2::from_values(0, 0),
            Point2::from_values(1, 0),
            Point2::from_values(2, 1),
        );
        let authored = Curve2::try_from(source.clone()).unwrap();
        let support = source.parallel_left(Real::from(2_i8)).unwrap();
        let center_parameter = BezierParameter2::Exact(
            (Real::one() / Real::from(2_i8)).expect("one half is represented"),
        );
        let parameter = CurveParameter2::from(center_parameter.clone());
        let carrier = FilletOffsetCarrier2::Parallel {
            source: FilletParallelSource2::Direct(ExactCornerBezier2::Direct(&authored)),
            support: support.clone(),
        };
        let frame = carrier
            .retained_fillet_frame(
                true,
                Some(&parameter),
                Some(RetainedFilletAnchorEvidence2 {
                    cross: Some(RealSign::Positive),
                    dot: Some(RealSign::Zero),
                    center_parallel: None,
                    source_direction: None,
                    canonical_anchor_curve: None,
                    deferred_arc_contact: None,
                }),
                false,
                CurveFamily2::QuadraticBezier,
                &CurveContext::STRICT,
            )
            .unwrap()
            .expect("a general parallel retains one radial frame");
        assert_eq!(frame.radial_distance, Real::from(-2_i8));
        assert_eq!(
            frame.anchor_evidence.as_ref().and_then(|value| value.cross),
            Some(RealSign::Positive)
        );
        match frame.radial_frame {
            RetainedFilletRadialFrame2::ParallelNormal {
                center_support,
                center_parameter: retained_parameter,
                policy,
            } => {
                assert_eq!(center_support, support);
                assert_eq!(retained_parameter, center_parameter.into());
                assert_eq!(policy, CurveContext::STRICT);
            }
            other => panic!("expected a selected parallel-normal frame, got {other:?}"),
        }
    }

    /// Keep a degree-135 contact in its local field for fillet reconstruction when
    /// direct global promotion is blocked.
    #[test]
    fn resource_blocked_selected_parallel_parameter_retains_local_fillet_frame() {
        let half = r!(1 / 2);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let selected = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
                half.clone(),
                32_768,
                &policy,
            );
            assert!(matches!(
                selected.promoted_bezier_parameter(&policy).unwrap(),
                Classification::Uncertain(_)
            ));
            // In Bernstein form `t^15` has only its last coefficient.
            // Therefore this degree-15 exact line evaluates to
            // `(3/5 + 32768*t^15, 4/5)`.  Its selected contact with the unit
            // circle about `(alpha, 0)` is transverse and has global
            // parameter degree 135.
            let three_fifths = r!(3 / 5);
            let four_fifths = r!(4 / 5);
            let mut control_points =
                vec![Point2::new(three_fifths.clone(), four_fifths.clone()); 15];
            control_points.push(Point2::new(
                &three_fifths + Real::from(32_768_i32),
                four_fifths,
            ));
            let target = RationalBezier2::try_new(control_points, vec![Real::one(); 16])
                .expect("the degree-15 selected-contact carrier is rational");
            let parallel = target.parallel_left(Real::zero()).unwrap();
            let authored = Curve2::try_from(target).unwrap();
            let analytic = FilletOffsetCarrier2::Parallel {
                source: FilletParallelSource2::Direct(ExactCornerBezier2::Direct(&authored)),
                support: parallel.clone(),
            };
            let parameter = CurveParameter2::from_selected_fiber(selected);
            let frame = analytic
                .retained_fillet_frame(
                    true,
                    Some(&parameter),
                    Some(RetainedFilletAnchorEvidence2 {
                        cross: Some(RealSign::Negative),
                        dot: Some(RealSign::Positive),
                        center_parallel: Some(RetainedFilletCenterParallel2 {
                            support: parallel,
                            parameter: Some(parameter.clone()),
                        }),
                        source_direction: Some(RealSign::Positive),
                        canonical_anchor_curve: None,
                        deferred_arc_contact: None,
                    }),
                    false,
                    CurveFamily2::QuadraticBezier,
                    &policy,
                )
                .unwrap()
                .expect("the selected fillet retains one exact radial frame");
            let RetainedFilletRadialFrame2::ParallelNormal {
                center_parameter, ..
            } = &frame.radial_frame
            else {
                panic!("a local root retains the same parallel-normal frame as a native root")
            };
            assert!(
                center_parameter == &parameter,
                "the original selected center must survive"
            );
            let retained = frame
                .anchor_evidence
                .as_ref()
                .and_then(|evidence| evidence.center_parallel.as_ref())
                .and_then(|center| center.parameter.as_ref())
                .and_then(CurveParameter2::as_selected_fiber)
                .expect("the fillet frame retains its local selected parameter");
            assert!(matches!(
                retained.promoted_bezier_parameter(&policy).unwrap(),
                Classification::Uncertain(_)
            ));
        }
    }

    /// Clip a continuous family of fillet centers in the selected field and require a
    /// component without isolated centers.
    #[test]
    fn selected_parallel_fillet_clips_a_positive_dimensional_center_component_locally() {
        let line = |height: i8| {
            QuadraticBezier2::from_line_segment(
                LineSeg2::try_new(
                    Point2::new(Real::zero(), Real::from(height)),
                    Point2::new(Real::one(), Real::from(height)),
                )
                .unwrap(),
            )
            .unwrap()
        };
        let half = r!(1 / 2);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let selected = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
                half.clone(),
                32_768,
                &policy,
            );
            assert!(matches!(
                selected.promoted_bezier_parameter(&policy).unwrap(),
                Classification::Uncertain(_)
            ));
            let range = crate::CurveParameterRange2::new_validated(
                CurveParameter2::from(BezierParameter2::Exact(Real::zero())),
                CurveParameter2::from_selected_fiber(selected.clone()),
            );
            let source_fragment = |height: i8| {
                let source = line(height).parallel_left(Real::zero()).unwrap();
                let end =
                    CurvePoint2::from(crate::BezierAnalyticParallelPoint2::new_selected_fiber(
                        source.clone(),
                        selected.clone(),
                        &policy,
                    ));
                (
                    crate::bezier_split::BezierSelectedFiberFragment2::new(
                        crate::bezier_split::BezierSelectedFiberSource2::AnalyticParallel(
                            source.clone(),
                        ),
                        range.clone(),
                        CurvePoint2::from(Point2::new(Real::zero(), Real::from(height))),
                        end,
                    ),
                    source,
                )
            };
            let (first_source, first_parallel) = source_fragment(0);
            let (second_source, second_parallel) = source_fragment(2);
            let first_support = first_parallel.with_distance(Real::one()).unwrap();
            let second_support = second_parallel.with_distance(Real::from(-1_i8)).unwrap();
            let previous = FilletOffsetCarrier2::Parallel {
                source: FilletParallelSource2::Selected(&first_source),
                support: first_support,
            };
            let next = FilletOffsetCarrier2::Parallel {
                source: FilletParallelSource2::Selected(&second_source),
                support: second_support,
            };

            let centers = fillet_offset_centers(
                &previous,
                &next,
                [FilletContactDomain2::AuthoredCurve(CurveCornerMode2::TrimOnly); 2],
                CurveFamily2::QuadraticBezier,
                CurveFamily2::QuadraticBezier,
                None,
                &policy,
            )
            .expect("a selected positive-dimensional center component must clip locally");
            assert!(!centers.components.is_empty());
            for parameter in [range.start(), range.end()] {
                assert!(centers.components.iter().any(|component| {
                    component
                        .contains_pair(parameter, parameter, &policy)
                        .unwrap()
                        == Classification::Decided(true)
                }));
            }
            assert!(centers.iter().next().is_none());
        }
    }

    /// Require a mapped contact on an algebraic cusp circle to retain its local
    /// selection and collapse its bounds to the exact point.
    #[test]
    fn selected_cusp_rational_contact_retains_mapped_point() {
        let half = r!(1 / 2);
        // P(t)=(t^2, t^3-t/2) keeps the center parameter and radial frame
        // genuinely algebraic while P(sqrt(1/2))=(1/2, 0). The short x-axis
        // cutter therefore has one represented fiber root at the leftmost
        // circle point without collapsing the selected frame itself.
        let one_third = r!(1 / 3);
        let one_sixth = r!(1 / 6);
        let support = CubicBezier2::new(
            Point2::from_values(0, 0),
            Point2::new(Real::zero(), -one_sixth),
            Point2::new(one_third.clone(), -one_third),
            Point2::new(Real::one(), half.clone()),
        )
        .parallel_left(Real::zero())
        .unwrap();
        let rational = RationalBezier2::try_new(
            vec![Point2::from_values(-1, 0), Point2::from_values(0, 0)],
            vec![Real::one(); 2],
        )
        .unwrap();

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let center_parameter = selected_inverse_square_parameter(2, &policy);
            let Classification::Decided(Some(circle)) =
                crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                    support.clone(),
                    center_parameter.into(),
                    Real::one(),
                    false,
                    &policy,
                )
                .unwrap()
            else {
                panic!("the selected circle must construct");
            };

            let Classification::Decided((
                crate::bezier_offset::BezierAlgebraicCuspSemicircleRationalIntersections2::SelectedFiber { contacts, overlaps: unexpected_overlaps },
                _,
            )) = circle
                .rational_intersections_with_parameter_map(&rational, &crate::CurveParameterRange2::unit(), &policy)
                .expect("the selected-circle kernel must retain the rational contact locally")
            else {
                panic!("the selected half must publish its local rational-contact fiber");
            };
            assert!(unexpected_overlaps.is_empty(), "unexpected overlaps");
            let [contact] = contacts.as_slice() else {
                panic!("the selected half must retain exactly its left-axis contact");
            };
            let parameter = contact.other_parameter();
            // This small fixture can project globally, but the fillet path has
            // no reason to pay for it. Nearby degree-135 fixtures prove that
            // imposing the same projection universally is also incomplete.
            assert!(matches!(
                parameter.promoted_bezier_parameter(&policy).unwrap(),
                Classification::Decided(_)
            ));
            assert!(matches!(
                contact.point_evidence(),
                CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
            ));
            let Classification::Decided(bounds) =
                crate::bezier_offset::algebraic_chord_endpoint_bounds_refined(
                    &contact.point_evidence(),
                    8,
                    &policy,
                )
            else {
                panic!("the retained selected contact point must refine without promotion");
            };
            let expected = Point2::new(-half.clone(), Real::zero());
            assert_eq!(bounds.min(), &expected);
            assert_eq!(bounds.max(), &expected);
        }
    }

    /// Check that complete resultant promotion recovers the same root after the
    /// scheduled promotion declines it.
    #[test]
    fn resource_blocked_selected_parameter_has_exact_cold_promotion() {
        let half = r!(1 / 2);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let selected = crate::bezier_offset::degree_nine_selected_fiber_parameter_for_test(
                half.clone(),
                32_768,
                &policy,
            );
            assert!(matches!(
                selected.promoted_bezier_parameter(&policy).unwrap(),
                Classification::Uncertain(_)
            ));
            let Classification::Decided(promoted) = selected
                .promoted_bezier_parameter_complete(&policy)
                .unwrap()
            else {
                panic!("the cold exact resultant must remove only the scheduling cap");
            };
            assert_eq!(
                selected.cmp_bezier_parameter(&promoted, &policy).unwrap(),
                Classification::Decided(std::cmp::Ordering::Equal)
            );
        }
    }

    /// Retain the center `(1/2,0)` via a quadratic image at `1/√2` to exercise rational
    /// recovery for a clockwise unit semicircle.
    fn rationalizable_selected_semicircle(
        policy: &CurveContext,
    ) -> crate::bezier_offset::BezierAlgebraicCuspSemicircle2 {
        let polynomial = crate::BezierParameterPolynomial::try_new_power_basis_with_policy(
            vec![Real::from(-1_i8), Real::zero(), Real::from(2_i8)],
            policy,
        )
        .expect("the selected quadratic is valid");
        let Classification::Decided(polynomial) = polynomial else {
            panic!("the selected quadratic must be decided");
        };
        let interval =
            crate::BezierParameterInterval::try_new_with_policy(r!(2 / 3), r!(3 / 4), policy)
                .expect("the selected interval is valid");
        let Classification::Decided(interval) = interval else {
            panic!("the selected interval must be decided");
        };
        let parameter =
            crate::BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, policy)
                .expect("the selected root is isolated");
        let Classification::Decided(parameter) = parameter else {
            panic!("the selected root must be decided");
        };
        let center_source = RationalBezier2::try_new(
            vec![
                Point2::new(Real::zero(), Real::zero()),
                Point2::new(Real::zero(), Real::zero()),
                Point2::new(Real::one(), Real::zero()),
            ],
            vec![Real::one(), Real::one(), Real::one()],
        )
        .expect("the selected center source is valid");
        let center = CurvePoint2::from(crate::tests::decided(
            center_source
                .point_at_algebraic_parameter(&parameter, policy)
                .expect("the selected center retains its exact image"),
        ));
        let support =
            crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_retained_axis_aligned_center(
                &center,
                (1, 0),
                Real::one(),
                true,
                policy,
            )
            .expect("the selected center defines a semicircle");
        let Classification::Decided(Some(support)) = support else {
            panic!("the nonzero selected semicircle must be decided");
        };
        support
    }

    /// Compare trim and projective extension candidates for a retained parallel and a
    /// direct Bézier representation.
    #[test]
    fn retained_parallel_and_direct_bezier_share_projective_fillet_extension() {
        let first = QuadraticBezier2::new(
            Point2::from_values(0, 0),
            Point2::from_values(1, 0),
            Point2::from_values(2, 0),
        );
        let second = QuadraticBezier2::new(
            Point2::from_values(2, 0),
            Point2::from_values(2, 1),
            Point2::from_values(2, 2),
        );
        let first_curve = Curve2::try_from(first.clone()).unwrap();
        let second_curve = Curve2::try_from(second.clone()).unwrap();
        let reversed_first_curve =
            Curve2::try_from(first.reversed_with_retained_provenance().unwrap()).unwrap();
        let reversed_second_curve =
            Curve2::try_from(second.reversed_with_retained_provenance().unwrap()).unwrap();
        let retained = crate::BezierParallelFragment2::from_certified_range(
            first.parallel_left(Real::zero()).unwrap(),
            BezierParameterRange2::new_validated(
                BezierParameter2::Exact(Real::zero()),
                BezierParameter2::Exact(Real::one()),
            ),
            false,
        );
        let radius = r!(1 / 2);

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for reversed in [false, true] {
                let constraint_reversed_retained = retained.reversed();
                let solve = |retained_source: bool, mode| {
                    match (retained_source, reversed) {
                        (false, false) => solve_exact_fillet_corner(
                            ExactCornerCarrier2::Bezier(&first_curve),
                            ExactCornerCarrier2::Bezier(&second_curve),
                            &radius,
                            RealSign::Positive,
                            mode,
                            false,
                            CurveFamily2::QuadraticBezier,
                            CurveFamily2::QuadraticBezier,
                            None,
                            &policy,
                        ),
                        (false, true) => solve_exact_fillet_corner(
                            ExactCornerCarrier2::Bezier(&reversed_second_curve),
                            ExactCornerCarrier2::Bezier(&reversed_first_curve),
                            &radius,
                            RealSign::Positive,
                            mode,
                            false,
                            CurveFamily2::QuadraticBezier,
                            CurveFamily2::QuadraticBezier,
                            None,
                            &policy,
                        ),
                        (true, false) => solve_exact_fillet_corner(
                            ExactCornerCarrier2::AnalyticParallel(&retained),
                            ExactCornerCarrier2::Bezier(&second_curve),
                            &radius,
                            RealSign::Positive,
                            mode,
                            false,
                            CurveFamily2::QuadraticBezier,
                            CurveFamily2::QuadraticBezier,
                            None,
                            &policy,
                        ),
                        (true, true) => solve_exact_fillet_corner(
                            ExactCornerCarrier2::Bezier(&reversed_second_curve),
                            ExactCornerCarrier2::AnalyticParallel(&constraint_reversed_retained),
                            &radius,
                            RealSign::Positive,
                            mode,
                            false,
                            CurveFamily2::QuadraticBezier,
                            CurveFamily2::QuadraticBezier,
                            None,
                            &policy,
                        ),
                    }
                    .expect("the shared parallel-pair extension kernel must decide")
                };
                let direct_extension = solve(false, CurveCornerMode2::TrimOrExtend);
                let retained_extension = solve(true, CurveCornerMode2::TrimOrExtend);
                assert_eq!(
                    retained_extension.solutions().len(),
                    direct_extension.solutions().len()
                );
                assert!(!direct_extension.solutions().is_empty());
            }
        }
    }

    /// Compare fillet candidates on a selected circle and its direct rational
    /// representation, requiring a nonempty extension solve.
    #[test]
    fn selected_circle_and_direct_bezier_share_projective_fillet_extension() {
        let source = QuadraticBezier2::new(
            Point2::new((-Real::one() / Real::from(2_i8)).unwrap(), Real::zero()),
            Point2::new(
                (-Real::from(3_i8) / Real::from(2_i8)).unwrap(),
                Real::zero(),
            ),
            Point2::new(
                (-Real::from(5_i8) / Real::from(2_i8)).unwrap(),
                Real::zero(),
            ),
        );
        let direct = Curve2::try_from(source.clone()).unwrap();
        let reversed_direct =
            Curve2::try_from(source.reversed_with_retained_provenance().unwrap()).unwrap();
        let retained = crate::BezierParallelFragment2::from_certified_range(
            source.parallel_left(Real::zero()).unwrap(),
            BezierParameterRange2::new_validated(
                BezierParameter2::Exact(Real::zero()),
                BezierParameter2::Exact(Real::one()),
            ),
            false,
        );
        let radius = r!(1 / 4);

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let semicircle = rationalizable_selected_semicircle(&policy);
            let fragment = match crate::BezierAlgebraicCuspSemicircleFragment2::try_new(
                semicircle,
                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(Real::zero()),
                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(Real::one()),
                false,
                &policy,
            )
            .unwrap()
            {
                Classification::Decided(fragment) => fragment,
                Classification::Uncertain(reason) => {
                    panic!("the selected source half must decide: {reason:?}")
                }
            };
            for reversed in [false, true] {
                let constraint_reversed_fragment = fragment.reversed();
                let constraint_reversed_retained = retained.reversed();
                let solve = |retained_source: bool, mode| {
                    match (retained_source, reversed) {
                        (false, false) => solve_exact_fillet_corner(
                            ExactCornerCarrier2::AlgebraicCusp(&fragment),
                            ExactCornerCarrier2::Bezier(&direct),
                            &radius,
                            RealSign::Positive,
                            mode,
                            false,
                            CurveFamily2::RationalBezier,
                            CurveFamily2::QuadraticBezier,
                            None,
                            &policy,
                        ),
                        (false, true) => solve_exact_fillet_corner(
                            ExactCornerCarrier2::Bezier(&reversed_direct),
                            ExactCornerCarrier2::AlgebraicCusp(&constraint_reversed_fragment),
                            &radius,
                            RealSign::Positive,
                            mode,
                            false,
                            CurveFamily2::QuadraticBezier,
                            CurveFamily2::RationalBezier,
                            None,
                            &policy,
                        ),
                        (true, false) => solve_exact_fillet_corner(
                            ExactCornerCarrier2::AlgebraicCusp(&fragment),
                            ExactCornerCarrier2::AnalyticParallel(&retained),
                            &radius,
                            RealSign::Positive,
                            mode,
                            false,
                            CurveFamily2::RationalBezier,
                            CurveFamily2::QuadraticBezier,
                            None,
                            &policy,
                        ),
                        (true, true) => solve_exact_fillet_corner(
                            ExactCornerCarrier2::AnalyticParallel(&constraint_reversed_retained),
                            ExactCornerCarrier2::AlgebraicCusp(&constraint_reversed_fragment),
                            &radius,
                            RealSign::Positive,
                            mode,
                            false,
                            CurveFamily2::QuadraticBezier,
                            CurveFamily2::RationalBezier,
                            None,
                            &policy,
                        ),
                    }
                    .expect("the selected-circle/parallel extension kernel must decide")
                };
                let direct_extension = solve(false, CurveCornerMode2::TrimOrExtend);
                let retained_extension = solve(true, CurveCornerMode2::TrimOrExtend);
                assert_eq!(
                    direct_extension.solutions().len(),
                    retained_extension.solutions().len()
                );
                assert!(!direct_extension.solutions().is_empty());
            }
        }
    }

    /// Compare native line and Bézier contact counts on a selected circle and require
    /// additional solutions when extension is allowed.
    #[test]
    fn selected_circle_and_native_line_share_projective_fillet_extension() {
        let start = Point2::new((-Real::one() / Real::from(2_i8)).unwrap(), Real::zero());
        let end = Point2::new(
            (-Real::from(5_i8) / Real::from(2_i8)).unwrap(),
            Real::zero(),
        );
        let line = LineSeg2::try_new(start.clone(), end.clone()).unwrap();
        let reversed_line = line.reversed();
        let direct = Curve2::try_from(QuadraticBezier2::new(
            start,
            Point2::new(
                (-Real::from(3_i8) / Real::from(2_i8)).unwrap(),
                Real::zero(),
            ),
            end,
        ))
        .unwrap();
        let reversed_direct = Curve2::try_from(match direct.geometry() {
            Some(CurveGeometry2::QuadraticBezier(source)) => {
                source.reversed_with_retained_provenance().unwrap()
            }
            _ => unreachable!(),
        })
        .unwrap();
        let radius = r!(1 / 4);

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let semicircle = rationalizable_selected_semicircle(&policy);
            let fragment = match crate::BezierAlgebraicCuspSemicircleFragment2::try_new(
                semicircle,
                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(Real::zero()),
                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(Real::one()),
                false,
                &policy,
            )
            .unwrap()
            {
                Classification::Decided(fragment) => fragment,
                Classification::Uncertain(reason) => {
                    panic!("the selected source half must decide: {reason:?}")
                }
            };
            for reversed in [false, true] {
                let constraint_reversed_fragment = fragment.reversed();
                let solve = |native: bool, mode| {
                    match (native, reversed) {
                        (true, false) => solve_exact_fillet_corner(
                            ExactCornerCarrier2::AlgebraicCusp(&fragment),
                            ExactCornerCarrier2::Line(&line),
                            &radius,
                            RealSign::Positive,
                            mode,
                            false,
                            CurveFamily2::RationalBezier,
                            CurveFamily2::Line,
                            None,
                            &policy,
                        ),
                        (true, true) => solve_exact_fillet_corner(
                            ExactCornerCarrier2::Line(&reversed_line),
                            ExactCornerCarrier2::AlgebraicCusp(&constraint_reversed_fragment),
                            &radius,
                            RealSign::Positive,
                            mode,
                            false,
                            CurveFamily2::Line,
                            CurveFamily2::RationalBezier,
                            None,
                            &policy,
                        ),
                        (false, false) => solve_exact_fillet_corner(
                            ExactCornerCarrier2::AlgebraicCusp(&fragment),
                            ExactCornerCarrier2::Bezier(&direct),
                            &radius,
                            RealSign::Positive,
                            mode,
                            false,
                            CurveFamily2::RationalBezier,
                            CurveFamily2::QuadraticBezier,
                            None,
                            &policy,
                        ),
                        (false, true) => solve_exact_fillet_corner(
                            ExactCornerCarrier2::Bezier(&reversed_direct),
                            ExactCornerCarrier2::AlgebraicCusp(&constraint_reversed_fragment),
                            &radius,
                            RealSign::Positive,
                            mode,
                            false,
                            CurveFamily2::QuadraticBezier,
                            CurveFamily2::RationalBezier,
                            None,
                            &policy,
                        ),
                    }
                    .unwrap_or_else(|error| {
                        panic!(
                            "the selected-circle/line extension kernel must decide: policy={policy:?}, reversed={reversed}, native={native}, mode={mode:?}, error={error:?}"
                        )
                    })
                };
                let direct_trim = solve(false, CurveCornerMode2::TrimOnly);
                let direct_extension = solve(false, CurveCornerMode2::TrimOrExtend);
                let native_trim = solve(true, CurveCornerMode2::TrimOnly);
                let native_extension = solve(true, CurveCornerMode2::TrimOrExtend);
                assert_eq!(native_trim.solutions().len(), direct_trim.solutions().len());
                assert_eq!(
                    native_extension.solutions().len(),
                    direct_extension.solutions().len(),
                    "the native fast path must enumerate both selected-circle charts",
                );
                assert!(native_extension.solutions().len() > native_trim.solutions().len());
            }
        }
    }

    /// Guard the eight-byte path handle and sixteen-byte borrowed corner carrier against
    /// inline storage growth.
    #[test]
    #[cfg(target_pointer_width = "64")]
    fn curve_path_carrier_keeps_compact_policy_aware_boundary_storage() {
        assert_eq!(core::mem::size_of::<CurvePath2>(), 8);
        assert_eq!(core::mem::size_of::<ExactCornerCarrier2<'_>>(), 16);
    }

    /// Distinguish disjoint restrictions from positive overlap on the same selected
    /// circular support.
    #[test]
    fn selected_circular_fillet_overlap_is_clipped_to_the_finite_fragment() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let support = rationalizable_selected_semicircle(&policy);
            let intersections = support
                .pair_intersections(&support, &policy)
                .expect("an identical selected support must intersect exactly");
            let Classification::Decided(
                crate::bezier_offset::BezierAlgebraicCuspSemicirclePairIntersections2::Overlap(
                    overlap,
                ),
            ) = intersections
            else {
                panic!("an identical selected support must publish one pair overlap");
            };
            let eighth = r!(1 / 8);
            let quarter = r!(1 / 4);
            let half = r!(1 / 2);
            let three_quarters = &half + &quarter;
            let fragment = |start: Real, end: Real| {
                let fragment = crate::BezierAlgebraicCuspSemicircleFragment2::try_new(
                    support.clone(),
                    crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(start),
                    crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(end),
                    false,
                    &policy,
                )
                .expect("the selected fragment range is valid");
                let Classification::Decided(fragment) = fragment else {
                    panic!("the selected fragment must be decided");
                };
                fragment
            };
            let first = fragment(Real::zero(), quarter.clone());
            let disjoint = fragment(half, three_quarters);
            assert!(
                !retained_fillet_cusp_pair_overlap_is_positive(
                    &first,
                    &disjoint,
                    &overlap,
                    CurveFamily2::RationalBezier,
                    &policy,
                )
                .expect("disjoint finite overlap clipping must classify")
            );

            let overlapping = fragment(eighth.clone(), &quarter + &eighth);
            assert!(
                retained_fillet_cusp_pair_overlap_is_positive(
                    &first,
                    &overlapping,
                    &overlap,
                    CurveFamily2::RationalBezier,
                    &policy,
                )
                .expect("positive finite overlap clipping must classify")
            );
        }
    }

    /// Accept a shared authored sweep and reject its complementary sweep after clipping
    /// against the selected circle fragment.
    #[test]
    fn retained_arc_selected_circle_overlap_clips_both_authored_sweeps() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let support = rationalizable_selected_semicircle(&policy);
            let center = support
                .center_point_image(&policy)
                .unwrap()
                .exact_point(&CurveContext::STRICT)
                .unwrap()
                .expect("the fixture center is exactly rational");
            let start = support
                .start_point_image(&policy)
                .unwrap()
                .exact_point(&CurveContext::STRICT)
                .unwrap()
                .expect("the fixture start is exactly rational");
            let end = support
                .end_point_image(&policy)
                .unwrap()
                .exact_point(&CurveContext::STRICT)
                .unwrap()
                .expect("the fixture end is exactly rational");
            let authored = CircularArc2::try_from_center(
                start.clone(),
                end.clone(),
                center.clone(),
                support.is_clockwise(),
            )
            .expect("the authored selected half has one native arc chart");
            let complementary =
                CircularArc2::try_from_center(end, start, center, support.is_clockwise())
                    .expect("the opposite half has one native arc chart");
            let eighth = r!(1 / 8);
            let three_eighths = r!(3 / 8);
            let fragment = crate::BezierAlgebraicCuspSemicircleFragment2::try_new(
                support,
                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(eighth),
                crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2::Exact(three_eighths),
                false,
                &policy,
            )
            .expect("the selected finite range is valid");
            let Classification::Decided(fragment) = fragment else {
                panic!("the selected finite range must decide");
            };
            assert!(
                retained_fillet_arc_cusp_overlap_is_positive(
                    &authored,
                    &fragment,
                    CurveFamily2::CircularArc,
                    CurveFamily2::RationalBezier,
                    &policy,
                )
                .expect("the shared authored sweep must classify")
            );
            assert!(
                !retained_fillet_arc_cusp_overlap_is_positive(
                    &complementary,
                    &fragment,
                    CurveFamily2::CircularArc,
                    CurveFamily2::RationalBezier,
                    &policy,
                )
                .expect("the disjoint authored sweeps must classify")
            );
        }
    }

    /// Require a single diameter endpoint with a concentric frame and no spurious
    /// selected center on the deferred arc.
    #[test]
    fn retained_arc_selected_circle_endpoint_contact_uses_exact_fallback_frame() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let one = Real::one();
            let arc = CircularArc2::try_from_center(
                Point2::from_values(1, 0),
                Point2::from_values(0, 1),
                Point2::from_values(0, 0),
                false,
            )
            .expect("the source quarter circle is valid");
            let source_arc = ExactCornerArc2::Native(arc.clone());
            let arc_carrier = FilletOffsetCarrier2::Arc {
                source: &source_arc,
                source_radius: &one,
                signed_radius: one.clone(),
            };
            let cusp_center = Point2::from_values(2, 0);
            let cusp_axis = QuadraticBezier2::new(
                cusp_center.clone(),
                cusp_center.translated(Real::zero(), Real::from(-1_i8)),
                cusp_center.translated(Real::zero(), Real::from(-2_i8)),
            );
            let cusp_circle = match crate::bezier_offset::BezierAlgebraicCuspSemicircle2::from_selected_parallel_normal(
                cusp_axis.parallel_left(Real::zero()).unwrap(),
                BezierParameter2::Exact(Real::zero()).into(),
                one.clone(),
                false,
                &policy,
            )
            .unwrap() {
                Classification::Decided(Some(circle)) => circle,
                other => panic!("the exact selected circle must construct: {other:?}"),
            };
            let cusp_source =
                crate::BezierAlgebraicCuspSemicircleFragment2::full(cusp_circle.clone(), &policy);
            let cusp_carrier = FilletOffsetCarrier2::AlgebraicCusp {
                source: &cusp_source,
                support: cusp_source.clone(),
            };
            let centers = fillet_offset_centers(
                &arc_carrier,
                &cusp_carrier,
                [FilletContactDomain2::AuthoredCurve(CurveCornerMode2::TrimOrExtend); 2],
                CurveFamily2::CircularArc,
                CurveFamily2::RationalBezier,
                None,
                &policy,
            )
            .expect("the endpoint-only circle pair must solve exactly");
            assert!(centers.coincident.is_none());
            let mut retained = centers.iter();
            let center = retained
                .next()
                .expect("the externally tangent circles must have one center contact");
            assert!(
                retained.next().is_none(),
                "the externally tangent circles must have only one center contact"
            );
            let expected = Point2::from_values(1, 0);
            assert_eq!(center.point.coordinates(), Some(&expected));
            let evidence = center
                .retained_anchor_evidence
                .clone()
                .expect("the endpoint contact must retain its tangent relation");
            assert_eq!(evidence.cross, Some(RealSign::Zero));
            assert!(evidence.dot.is_some());
            assert!(
                evidence
                    .deferred_arc_contact
                    .as_ref()
                    .is_some_and(|deferred| deferred.selected_center.is_none()),
                "an exact diameter endpoint must not masquerade as a mapped pair center",
            );
            let frame = arc_carrier
                .retained_fillet_frame(
                    true,
                    None,
                    Some(evidence),
                    false,
                    CurveFamily2::CircularArc,
                    &policy,
                )
                .expect("the exact endpoint frame must construct")
                .expect("the arc must retain a reconstruction frame");
            assert!(matches!(
                frame.radial_frame,
                RetainedFilletRadialFrame2::ConcentricArc { .. }
            ));
        }
    }

    /// Warm a boundary through a qualified internal join, then check strict refusal and
    /// qualified reuse for regions and point queries in two coordinate representations.
    #[test]
    fn boundary_cache_revalidates_approximate_internal_path_joins() {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let unresolved_zero = &sine * &sine + &cosine * &cosine - Real::one();
        // Preserve the original identity as a newly certified proof case.
        assert_eq!(
            unresolved_zero.exact_rational_normal_form(),
            Some(hyperreal::Rational::zero())
        );
        // A separate angle-addition identity retains the terminal-policy control.
        let unresolved_zero = crate::test_support::terminally_unresolved_zero();
        let left_x = Real::from(4_i8);
        let right_x = left_x.clone() + unresolved_zero;
        let lower_left = Point2::new(Real::zero(), Real::zero());
        let upper_left = Point2::new(Real::zero(), Real::from(2_i8));
        let lower_right_left_form = Point2::new(left_x, Real::zero());
        let lower_right_right_form = Point2::new(right_x.clone(), Real::zero());
        let upper_right = Point2::new(right_x, Real::from(2_i8));
        let curves = vec![
            Curve2::try_from(LineSeg2::try_new(lower_left.clone(), lower_right_left_form).unwrap())
                .unwrap(),
            Curve2::try_from(
                LineSeg2::try_new(lower_right_right_form, upper_right.clone()).unwrap(),
            )
            .unwrap(),
            Curve2::try_from(LineSeg2::try_new(upper_right, upper_left.clone()).unwrap()).unwrap(),
            Curve2::try_from(LineSeg2::try_new(upper_left, lower_left).unwrap()).unwrap(),
        ];
        let constructed = resolve_certified_operation(&CurveContext::APPROXIMATE_512, |attempt| {
            CurvePath2::try_new_raw(curves, attempt)
        })
        .expect("the terminal policy must construct the symbolically connected path");
        assert_eq!(
            constructed.certainty,
            crate::CurveCertainty::Approximate512Consumed
        );
        let path = constructed.value;

        let boundary = path
            .boundary_loop_with_policy(&CurveContext::APPROXIMATE_512)
            .expect("the terminal policy must validate every path join");
        assert_eq!(
            boundary.certainty,
            crate::CurveCertainty::Approximate512Consumed
        );
        assert_eq!(boundary.value.len(), 4);

        let strict_boundary = path
            .boundary_loop_with_policy(&CurveContext::STRICT)
            .unwrap_err();
        assert!(matches!(
            strict_boundary,
            ExactCurveError::Blocked(blocker)
                if blocker.operation() == CurveOperation2::Arrangement
                    && blocker.reason() == crate::UncertaintyReason::RealSign
        ));

        let strict_region = crate::CurveRegion2::try_from_boundary_paths_with_policy(
            std::slice::from_ref(&path),
            crate::FillRule::EvenOdd,
            &CurveContext::STRICT,
        )
        .unwrap_err();
        assert!(matches!(
            strict_region,
            ExactCurveError::Blocked(blocker)
                if blocker.operation() == CurveOperation2::Construction
                    && blocker.reason() == crate::UncertaintyReason::RealSign
        ));
        let approximate_region = crate::CurveRegion2::try_from_boundary_paths_with_policy(
            std::slice::from_ref(&path),
            crate::FillRule::EvenOdd,
            &CurveContext::APPROXIMATE_512,
        )
        .expect("region construction must revalidate the terminal internal join");
        assert_eq!(
            approximate_region.certainty,
            crate::CurveCertainty::Approximate512Consumed
        );

        let coordinates = Point2::from_values(1, 1);
        let endpoint = CurvePoint2::from_endpoint(
            crate::curve::CurveRestrictedCarrier2::share(
                crate::BezierSplitFragment2::Materialized {
                    start: crate::BezierParameter2::Exact(Real::zero()),
                    end: crate::BezierParameter2::Exact(Real::one()),
                    curve: crate::BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
                        coordinates.clone(),
                        Point2::from_values(2, 1),
                        Point2::from_values(3, 1),
                    )),
                },
            )
            .unwrap(),
            true,
        );
        assert!(endpoint.coordinates().is_none());
        for point in [coordinates.into(), endpoint] {
            let approximate = path
                .classify_point_with_policy(&point, &CurveContext::APPROXIMATE_512)
                .expect("the terminal policy must classify through the retained boundary");
            assert_eq!(
                approximate.certainty,
                crate::CurveCertainty::Approximate512Consumed
            );
            assert_eq!(
                approximate.value,
                Classification::Decided(ContourPointLocation::Inside)
            );

            let strict = path
                .classify_point_with_policy(&point, &CurveContext::STRICT)
                .expect("strict classification preserves uncertainty as query evidence");
            assert_eq!(strict.certainty, crate::CurveCertainty::Certified);
            assert_eq!(
                strict.value,
                Classification::Uncertain(crate::UncertaintyReason::RealSign)
            );
        }
    }
}
