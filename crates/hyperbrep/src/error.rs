//! Errors shared by exact geometry and validated model construction.

use std::fmt;

use hyperlimit::{Escalation, RefinementNeed};
use hyperreal::Problem;

#[cfg(test)]
pub(crate) mod refusals;

/// Search independent witnesses in caller order. Only errors explicitly
/// accepted by the caller as inconclusive may wait for a later proof.
/// Return the first such error if no witness succeeds. Resource failures
/// and invalid input must stop the search immediately.
pub(crate) fn any_proved_by<E>(
    candidates: impl IntoIterator<Item = Result<bool, E>>,
    can_defer: impl Fn(&E) -> bool,
) -> Result<bool, E> {
    let mut unresolved = None;
    for candidate in candidates {
        match candidate {
            Ok(true) => return Ok(true),
            Ok(false) => {}
            Err(error) if can_defer(&error) => {
                unresolved.get_or_insert(error);
            }
            Err(error) => return Err(error),
        }
    }
    unresolved.map_or(Ok(false), Err)
}

/// A nonzero line generator does not revolve into a right circular cone.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum NonConicalGeneratorReason {
    /// The generator is parallel to the revolution axis.
    Parallel,
    /// The generator is perpendicular to the revolution axis.
    Perpendicular,
    /// The generator has axial and radial components but misses the axis.
    Skew,
}

/// Failure while constructing or evaluating exact geometry.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum GeometryError {
    /// An enclosing exact operation stopped before a geometric proof could complete.
    WorkBudget(
        /// The original work limit or cancellation receipt, including the denied request.
        crate::BudgetExceeded,
    ),
    /// Polynomial decomposition or a required fiber proof failed during
    /// reconstruction or intersection. The solver error remains available
    /// through [`std::error::Error::source`].
    PolynomialTopology(
        /// The solver status for the failed decomposition, including its domain or resource limit.
        hypersolve::bivariate_topology::BivariateTopologyError,
    ),
    /// Polynomial elimination stopped while seeking a represented coordinate candidate.
    PolynomialResultant(
        /// The original solver status, including a refused algebraic promotion.
        hypersolve::CurveIntersectionResultantStatus,
    ),
    /// A parameter domain or restriction failed its chart requirements.
    /// For example, a finite trim needs strictly increasing endpoints within
    /// its source domain. A singleton interval has zero width.
    InvalidParameterDomain,
    /// A requested parameter lies outside the curve's exact domain.
    ParameterOutsideDomain,
    /// A curve has too few control points.
    TooFewControlPoints,
    /// Control-point and weight counts differ.
    WeightCountMismatch,
    /// A tensor-product surface control net is empty, ragged, or too small.
    InvalidControlNetShape,
    /// A tensor-product surface control net and weight net have different shapes.
    SurfaceWeightShapeMismatch,
    /// A rational curve weight was not certified strictly positive.
    InvalidWeight,
    /// A NURBS degree is zero or not smaller than the control-point count.
    InvalidDegree,
    /// A NURBS knot vector has the wrong length.
    InvalidKnotCount,
    /// A NURBS knot vector is not certified nondecreasing.
    InvalidKnotOrder,
    /// A finite non-periodic NURBS knot vector is not clamped at both ends.
    UnclampedNurbs,
    /// A NURBS knot multiplicity exceeds the supported degree contract.
    InvalidKnotMultiplicity,
    /// Exact scalar arithmetic failed with its original, queryable cause.
    ///
    /// In particular, [`Problem::DivideByZero`] proves a zero denominator,
    /// [`Problem::UnknownZero`] cannot certify a nonzero denominator, and
    /// [`Problem::Exhausted`] reports a resource or refinement limit. Callers
    /// must not interpret the latter two as geometric degeneracy.
    Numeric(
        /// The scalar problem returned by the operation on exact values.
        Problem,
    ),
    /// A model transform was not certified affine.
    NonAffineTransform,
    /// An affine model transform was not certified invertible.
    SingularTransform,
    /// A geometry family cannot yet be retained by the requested transform.
    UnsupportedTransform,
    /// A line's endpoints denote the same mathematical point.
    DegenerateLine,
    /// Circular or elliptic arc angle bounds do not define a supported sweep.
    InvalidArcSweep,
    /// Ellipse radii are not certified strictly positive.
    InvalidEllipseRadii,
    /// A plane basis is linearly dependent.
    DegeneratePlaneBasis,
    /// An extrusion direction is not certified nonzero.
    DegenerateExtrusionDirection,
    /// A revolution axis is not certified to be a unit vector.
    InvalidRevolutionAxis,
    /// Exact recognition proved that the line does not generate a cone.
    /// This does not claim that its general surface of revolution is invalid.
    NonConicalGenerator(
        /// The certified relation between the generator line and the revolution axis.
        NonConicalGeneratorReason,
    ),
    /// An analytic surface frame is not certified orthonormal.
    InvalidSurfaceFrame,
    /// An analytic surface radius is not certified strictly positive.
    InvalidRadius,
    /// A cone semi-angle is not certified inside `(0, pi/2)`.
    InvalidConeAngle,
    /// Torus radii do not define a positive non-self-intersecting ring torus.
    InvalidTorusRadii,
    /// A surface parameter lies outside its canonical nonperiodic domain.
    SurfaceParameterOutsideDomain,
    /// Surface first partials are linearly dependent at this parameter.
    SingularSurfaceParameter,
    /// A zero vector has no unit direction.
    DegenerateVector,
    /// The requested derivative is not implemented for this curve family.
    UnsupportedDerivative,
    /// Curve derivatives use positive orders; order zero denotes a point.
    InvalidDerivativeOrder,
    /// The requested subdivision is not implemented for this curve family.
    UnsupportedSubdivision,
    /// A subdivision parameter lies at a curve-domain boundary.
    SplitAtBoundary,
    /// The curve and query representations lack a complete inverse for this request.
    UnsupportedParameterLocation,
    /// A certified parameter cannot enter an operation requiring a stored `Real`.
    UnrepresentableParameter,
    /// A selected point cannot enter an operation requiring stored coordinates.
    UnrepresentablePoint,
    /// The carrier cannot yet evaluate a retained parameter without a scalar view.
    UnsupportedSelectedEvaluation,
    /// A spline basis could not be constructed under its exact coefficient contract.
    SplineBasisSubstitution(
        /// The knot-span substitution status returned for the supplied degree, knots and controls.
        hypersolve::BsplineKnotSpanSubstitutionStatus,
    ),
    /// The requested intersection family combination is unsupported.
    UnsupportedIntersection,
    /// Exact measurement is not implemented for this validated geometry family.
    UnsupportedMeasurement,
    /// The pcurve family cannot yet form an authoritative face contour.
    UnsupportedPcurveContour,
    /// A tensor-image curve requires a positive-weight rational Bézier tensor.
    UnsupportedImageSurface,
    /// A point is not on the requested finite curve.
    PointNotOnCurve,
    /// A point is not on the requested surface carrier.
    PointNotOnSurface,
    /// Hypercurve rejected or could not certify a planar curve operation.
    /// Planar queries preserve the operation and family when work or storage runs out.
    PlanarCurve(
        /// The original exact-operation error, including any retained curve family and blocker.
        hypercurve::ExactCurveError,
    ),
    /// A planar construction failed. Inspect the scalar cause for cancellation
    /// or exhaustion before treating the input as invalid.
    PlanarCurveConstruction(
        /// The low-level planar invariant or construction failure.
        hypercurve::CurveError,
    ),
    /// An exact planar classification supplied only a reason for uncertainty.
    PlanarClassificationUnresolved(
        /// The predicate, boundary, capability or resource reason that prevented a decision.
        hypercurve::UncertaintyReason,
    ),
    /// The predicate pipeline could not return a certified decision.
    /// [`RefinementNeed::StorageUnavailable`] stops the operation even
    /// when another witness might have resolved the geometry.
    PredicateUnresolved {
        /// Additional predicate capability that was requested.
        needed: RefinementNeed,
        /// Last escalation stage reached.
        stage: Escalation,
    },
}

/// Scan the span report before allowing any alternative proof. Resource
/// failures take precedence over an undefined predicate, then the first
/// remaining diagnosis controls the caller's fallback. A shared component
/// is distinct from an explicit undefined predicate even though projecting
/// it to a scalar uncertainty reason also produces `Boundary`.
pub(crate) fn first_pair_blocker<'a>(
    mut pairs: impl Iterator<Item = &'a hypercurve::CurveIntersectionPairBlockerKind2>,
) -> GeometryResult<Option<&'a hypercurve::CurveIntersectionPairBlockerKind2>> {
    use hypercurve::{CurveIntersectionPairBlockerKind2::Uncertain, UncertaintyReason};
    let first = pairs.next();
    let mut boundary = false;
    for pair in first.into_iter().chain(pairs) {
        if let Uncertain(reason) = pair {
            if reason.is_resource_failure() {
                return Err(GeometryError::PlanarClassificationUnresolved(*reason));
            }
            boundary |= *reason == UncertaintyReason::Boundary;
        }
    }
    if boundary {
        return Err(GeometryError::PlanarClassificationUnresolved(
            UncertaintyReason::Boundary,
        ));
    }
    Ok(first)
}

/// A spatial contact list requires every promoted span pair. Preserve
/// explicit predicate failures. A missing overlap correspondence or
/// incomplete replay cannot supply the requested spatial intersection.
pub(crate) fn require_complete_intersection(
    report: &hypercurve::CurveIntersectionResult2,
) -> GeometryResult<()> {
    use hypercurve::CurveIntersectionPairBlockerKind2::*;
    match first_pair_blocker(report.blockers().iter().map(|pair| pair.kind()))? {
        Some(Uncertain(reason)) => Err(GeometryError::PlanarClassificationUnresolved(*reason)),
        Some(IncompleteReplay | SharedComponent) => Err(GeometryError::UnsupportedIntersection),
        None => Ok(()),
    }
}

/// Drive the projection decision at the report boundary. A shared
/// support alone can yield to a new view. A proved undefined predicate
/// on another span cannot be bypassed by choosing that view.
#[test]
fn mixed_span_blocker_priority() {
    use hypercurve::{CurveIntersectionPairBlockerKind2::*, UncertaintyReason};
    for reason in [
        UncertaintyReason::StorageUnavailable,
        UncertaintyReason::BudgetExhausted,
    ] {
        assert_eq!(
            first_pair_blocker([Uncertain(UncertaintyReason::Boundary), Uncertain(reason)].iter()),
            Err(GeometryError::PlanarClassificationUnresolved(reason))
        );
    }
    for first in [
        SharedComponent,
        IncompleteReplay,
        Uncertain(UncertaintyReason::Ordering),
    ] {
        assert_eq!(
            first_pair_blocker([first.clone(), Uncertain(UncertaintyReason::Predicate)].iter()),
            Ok(Some(&first))
        );
        assert_eq!(
            first_pair_blocker([first, Uncertain(UncertaintyReason::Boundary)].iter()),
            Err(GeometryError::PlanarClassificationUnresolved(
                UncertaintyReason::Boundary
            ))
        );
    }
}

impl GeometryError {
    /// Project a partial planar intersection report into the BREP error channel.
    /// Preserve resource refusals and undefined predicates before projecting
    /// the first remaining diagnosis. A complete report has no pair error.
    pub(crate) fn from_intersection_blockers(
        report: &hypercurve::CurveIntersectionResult2,
    ) -> Option<Self> {
        match first_pair_blocker(report.blockers().iter().map(|pair| pair.kind())) {
            Ok(kind) => {
                kind.map(|kind| Self::PlanarClassificationUnresolved(kind.uncertainty_reason()))
            }
            Err(error) => Some(error),
        }
    }

    /// Whether a scalar, solver or planar construction reported cancellation,
    /// exhausted work or unavailable storage. Inspect scalar causes inside
    /// both planar error forms before allowing another proof.
    pub(crate) fn is_resource_failure(&self) -> bool {
        match self {
            GeometryError::WorkBudget(_)
            | GeometryError::PredicateUnresolved {
                needed: RefinementNeed::StorageUnavailable,
                ..
            }
            | GeometryError::Numeric(
                hyperreal::Problem::Exhausted | hyperreal::Problem::Cancelled,
            )
            | GeometryError::PlanarCurveConstruction(hypercurve::CurveError::StorageUnavailable)
            | GeometryError::PlanarCurve(hypercurve::ExactCurveError::Invalid {
                cause: hypercurve::CurveError::StorageUnavailable,
                ..
            })
            | GeometryError::PlanarCurveConstruction(hypercurve::CurveError::Scalar(
                Problem::Exhausted | Problem::Cancelled,
            ))
            | GeometryError::PlanarCurve(hypercurve::ExactCurveError::Invalid {
                cause: hypercurve::CurveError::Scalar(Problem::Exhausted | Problem::Cancelled),
                ..
            })
            | GeometryError::SplineBasisSubstitution(
                hypersolve::BsplineKnotSpanSubstitutionStatus::StorageUnavailable
                | hypersolve::BsplineKnotSpanSubstitutionStatus::BudgetExhausted,
            )
            | GeometryError::PolynomialResultant(
                hypersolve::CurveIntersectionResultantStatus::BudgetExhausted
                | hypersolve::CurveIntersectionResultantStatus::StorageUnavailable,
            )
            | GeometryError::PolynomialTopology(
                hypersolve::bivariate_topology::BivariateTopologyError::BudgetExhausted
                | hypersolve::bivariate_topology::BivariateTopologyError::StorageUnavailable,
            ) => true,
            GeometryError::PlanarClassificationUnresolved(reason)
            | GeometryError::PlanarCurveConstruction(
                hypercurve::CurveError::UncertainFiniteCurveProjection { reason }
                | hypercurve::CurveError::UncertainSimilarityTransform { reason },
            )
            | GeometryError::PlanarCurve(hypercurve::ExactCurveError::Invalid {
                cause:
                    hypercurve::CurveError::UncertainFiniteCurveProjection { reason }
                    | hypercurve::CurveError::UncertainSimilarityTransform { reason },
                ..
            }) => reason.is_resource_failure(),
            GeometryError::PlanarCurve(hypercurve::ExactCurveError::Blocked(cause)) => {
                cause.reason().is_resource_failure()
            }
            _ => false,
        }
    }

    /// Only a predicate that lacks a geometric decision can defer to a
    /// different witness or a stable input order. A refused buffer is final
    /// for this attempt, regardless of the predicate stage.
    pub(crate) fn is_predicate_uncertainty(&self) -> bool {
        matches!(self, Self::PredicateUnresolved { .. }) && !self.is_resource_failure()
    }

    /// Whether an independent exact witness may settle a comparison after
    /// this proof path declined. Resource, boundary and invalid-input errors
    /// must reach the caller even when another witness is available.
    pub(crate) fn allows_alternative_proof(&self) -> bool {
        use hypercurve::UncertaintyReason;
        let reason = match self {
            Self::PredicateUnresolved { .. } => return self.is_predicate_uncertainty(),
            Self::Numeric(Problem::UnknownZero)
            | Self::UnsupportedParameterLocation
            | Self::UnsupportedSelectedEvaluation => return true,
            Self::PlanarCurve(hypercurve::ExactCurveError::Blocked(blocker)) => blocker.reason(),
            Self::PlanarClassificationUnresolved(reason)
            | Self::PlanarCurveConstruction(
                hypercurve::CurveError::UncertainFiniteCurveProjection { reason }
                | hypercurve::CurveError::UncertainSimilarityTransform { reason },
            ) => *reason,
            _ => return false,
        };
        matches!(
            reason,
            UncertaintyReason::RealSign
                | UncertaintyReason::Predicate
                | UncertaintyReason::Ordering
                | UncertaintyReason::Unsupported
        )
    }
}

impl fmt::Display for GeometryError {
    /// Describe the failed operation, including the stored reason or predicate stage where available.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::WorkBudget(receipt) => receipt.fmt(formatter),
            Self::PolynomialTopology(status) => {
                write!(formatter, "polynomial topology failed: {status}")
            }
            Self::PolynomialResultant(status) => {
                write!(formatter, "polynomial elimination failed: {status:?}")
            }
            Self::InvalidParameterDomain => formatter.write_str("invalid parameter domain"),
            Self::ParameterOutsideDomain => {
                formatter.write_str("parameter lies outside the exact curve domain")
            }
            Self::TooFewControlPoints => formatter.write_str("too few control points"),
            Self::WeightCountMismatch => {
                formatter.write_str("control-point and weight counts differ")
            }
            Self::InvalidControlNetShape => {
                formatter.write_str("invalid tensor-product surface control-net shape")
            }
            Self::SurfaceWeightShapeMismatch => {
                formatter.write_str("surface control-point and weight nets have different shapes")
            }
            Self::InvalidWeight => {
                formatter.write_str("rational curve weights must be certified positive")
            }
            Self::InvalidDegree => formatter.write_str("invalid NURBS degree"),
            Self::InvalidKnotCount => formatter.write_str("invalid NURBS knot count"),
            Self::InvalidKnotOrder => {
                formatter.write_str("NURBS knots are not certified nondecreasing")
            }
            Self::UnclampedNurbs => formatter.write_str("NURBS knot vector is not clamped"),
            Self::InvalidKnotMultiplicity => formatter.write_str("invalid NURBS knot multiplicity"),
            Self::Numeric(problem) => {
                write!(formatter, "exact scalar arithmetic failed: {problem}")
            }
            Self::NonAffineTransform => formatter.write_str("model transform is not affine"),
            Self::SingularTransform => formatter.write_str("model transform is singular"),
            Self::UnsupportedTransform => formatter.write_str("geometry transform is unsupported"),
            Self::DegenerateLine => formatter.write_str("line endpoints are mathematically equal"),
            Self::InvalidArcSweep => formatter.write_str("invalid arc sweep"),
            Self::InvalidEllipseRadii => formatter.write_str("invalid ellipse radii"),
            Self::DegeneratePlaneBasis => {
                formatter.write_str("plane parameter directions are linearly dependent")
            }
            Self::DegenerateExtrusionDirection => {
                formatter.write_str("extrusion direction must be nonzero")
            }
            Self::InvalidRevolutionAxis => {
                formatter.write_str("revolution axis must be a unit vector")
            }
            Self::InvalidSurfaceFrame => {
                formatter.write_str("analytic surface frame is not orthonormal")
            }
            Self::InvalidRadius => formatter.write_str("surface radius must be positive"),
            Self::InvalidConeAngle => formatter.write_str("invalid cone semi-angle"),
            Self::NonConicalGenerator(reason) => {
                write!(formatter, "line generator is not conical: {reason:?}")
            }
            Self::InvalidTorusRadii => formatter.write_str("invalid ring-torus radii"),
            Self::SurfaceParameterOutsideDomain => {
                formatter.write_str("parameter lies outside the exact surface domain")
            }
            Self::SingularSurfaceParameter => formatter.write_str("surface parameter is singular"),
            Self::DegenerateVector => formatter.write_str("zero vector has no unit direction"),
            Self::UnsupportedDerivative => formatter.write_str("curve derivative is unsupported"),
            Self::InvalidDerivativeOrder => {
                formatter.write_str("curve derivative order must be positive")
            }
            Self::UnsupportedSubdivision => formatter.write_str("curve subdivision is unsupported"),
            Self::SplitAtBoundary => {
                formatter.write_str("curve subdivision requires an interior parameter")
            }
            Self::UnsupportedParameterLocation => {
                formatter.write_str("curve parameter location is unsupported")
            }
            Self::UnrepresentableParameter => {
                formatter.write_str("certified curve parameter is not representable by Real")
            }
            Self::UnrepresentablePoint => {
                formatter.write_str("selected point has no stored scalar coordinate view")
            }
            Self::UnsupportedSelectedEvaluation => {
                formatter.write_str("selected-parameter evaluation is unsupported for this carrier")
            }
            Self::UnsupportedIntersection => {
                formatter.write_str("geometry intersection is unsupported")
            }
            Self::UnsupportedMeasurement => {
                formatter.write_str("exact measurement is unsupported for this geometry")
            }
            Self::UnsupportedImageSurface => {
                formatter.write_str("tensor-image curves require a rational Bézier tensor surface")
            }
            Self::UnsupportedPcurveContour => {
                formatter.write_str("pcurve family is unsupported in face contours")
            }
            Self::PointNotOnCurve => formatter.write_str("point is not on the finite curve"),
            Self::PointNotOnSurface => formatter.write_str("point is not on the surface carrier"),
            Self::PlanarCurve(error) => write!(formatter, "planar curve operation failed: {error}"),
            Self::SplineBasisSubstitution(status) => {
                write!(formatter, "spline basis substitution failed: {status:?}")
            }
            Self::PlanarCurveConstruction(error) => {
                write!(formatter, "planar curve construction failed: {error}")
            }
            Self::PlanarClassificationUnresolved(reason) => {
                write!(formatter, "planar classification unresolved: {reason:?}")
            }
            Self::PredicateUnresolved { needed, stage } => {
                write!(
                    formatter,
                    "exact predicate unresolved at {stage:?}; needed {needed:?}"
                )
            }
        }
    }
}

impl std::error::Error for GeometryError {
    /// Expose the work receipt, topology solver error, scalar cause or planar operation error.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::WorkBudget(receipt) => Some(receipt),
            Self::PolynomialTopology(error) => Some(error),
            Self::Numeric(problem) => Some(problem),
            Self::PlanarCurve(error) => Some(error),
            Self::PlanarCurveConstruction(error) => Some(error),
            _ => None,
        }
    }
}

impl From<hypersolve::PolynomialProofError> for GeometryError {
    /// Preserve a shared work receipt. A refused coefficient buffer
    /// ends the construction with numeric exhaustion.
    fn from(error: hypersolve::PolynomialProofError) -> Self {
        match error {
            hypersolve::PolynomialProofError::BudgetExceeded(receipt) => Self::WorkBudget(receipt),
            hypersolve::PolynomialProofError::StorageUnavailable => {
                Self::Numeric(Problem::Exhausted)
            }
        }
    }
}

impl From<std::collections::TryReserveError> for GeometryError {
    /// Report an unavailable collection as numeric exhaustion. The solver
    /// can refuse a coefficient table or any of its rows. Neither failure
    /// permits an alternate geometric proof.
    fn from(_: std::collections::TryReserveError) -> Self {
        Self::Numeric(Problem::Exhausted)
    }
}

impl From<Problem> for GeometryError {
    /// Retain the scalar cause in the numeric error variant.
    fn from(value: Problem) -> Self {
        Self::Numeric(value)
    }
}

impl From<hypercurve::ExactCurveError> for GeometryError {
    /// Keep the failed planar operation and its certificate or input diagnostic.
    fn from(value: hypercurve::ExactCurveError) -> Self {
        Self::PlanarCurve(value)
    }
}

impl From<hypercurve::CurveError> for GeometryError {
    /// Preserve the low-level planar cause when construction fails before an operation result.
    fn from(value: hypercurve::CurveError) -> Self {
        Self::PlanarCurveConstruction(value)
    }
}

/// Result of an exact geometry operation.
pub type GeometryResult<T> = Result<T, GeometryError>;

/// Allow an alternate proof for geometric uncertainty. Work and storage
/// refusals must stop the consumer with the original operation and family,
/// even when a later candidate could decide the same predicate.
pub(crate) fn classified<T>(
    result: hypercurve::ExactCurveResult<T>,
) -> Result<hypercurve::Classification<T>, hypercurve::ExactCurveError> {
    match result {
        Ok(value) => Ok(hypercurve::Classification::Decided(value)),
        Err(hypercurve::ExactCurveError::Blocked(blocker))
            if !blocker.reason().is_resource_failure() =>
        {
            Ok(hypercurve::Classification::Uncertain(blocker.reason()))
        }
        Err(error) => Err(error),
    }
}

/// Like [`classified`] for an optional query, such as the bounds of a region
/// or its native line/arc view: an absent value is unsupported here.
pub(crate) fn classified_present<T>(
    result: hypercurve::ExactCurveResult<Option<T>>,
) -> Result<hypercurve::Classification<T>, hypercurve::ExactCurveError> {
    classified(result).map(|classification| match classification {
        hypercurve::Classification::Decided(Some(value)) => {
            hypercurve::Classification::Decided(value)
        }
        hypercurve::Classification::Decided(None) => {
            hypercurve::Classification::Uncertain(hypercurve::UncertaintyReason::Unsupported)
        }
        hypercurve::Classification::Uncertain(reason) => {
            hypercurve::Classification::Uncertain(reason)
        }
    })
}
