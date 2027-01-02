//! Error types for curve construction and topology operations.

use std::fmt;

use crate::{CurveFamily2, UncertaintyReason};

/// A curve value or a native construction, arithmetic, or topology diagnostic.
pub type CurveResult<T> = Result<T, CurveError>;

/// A principal operation's value, contextual failure, or typed decision blocker.
/// A caller using a provisional predicate policy obtains the certainty separately
/// through [`crate::evaluate_under`].
pub type ExactCurveResult<T> = Result<T, ExactCurveError>;

/// Keep a completed optional proof or allow an alternative after a geometric blocker.
///
/// Preserve resource refusals and invalid inputs with their original operation,
/// curve families and cause.
pub(crate) fn optional_exact_proof<T>(attempt: ExactCurveResult<T>) -> ExactCurveResult<Option<T>> {
    match attempt {
        Ok(value) => Ok(Some(value)),
        Err(ExactCurveError::Blocked(blocker)) if !blocker.reason().is_resource_failure() => {
            Ok(None)
        }
        Err(error) => Err(error),
    }
}

/// Exact kernel operation that failed or could not be certified.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CurveOperation2 {
    /// Validate and construct a curve carrier.
    Construction,
    /// Decompose a spline into exact Bezier spans.
    BezierDecomposition,
    /// Insert an exact knot without changing a spline's image.
    KnotInsertion,
    /// Remove one exact knot occurrence without changing a spline's parameterized image.
    KnotRemoval,
    /// Elevate a curve's polynomial degree without changing its parameterized image.
    DegreeElevation,
    /// Interpolate exact point constraints into a Bézier or spline carrier.
    Interpolation,
    /// Split or trim an exact curve in its public parameter domain.
    Subdivision,
    /// Replace one path vertex with an exact line chamfer.
    Chamfer,
    /// Replace one path vertex with an exact tangent circular fillet.
    Fillet,
    /// Construct an exact parallel boundary offset.
    Offset,
    /// Derive a straight-skeleton trajectory, event, or inward wavefront graph.
    StraightSkeleton,
    /// Reverse exact traversal while preserving the curve image.
    Reversal,
    /// Map the curve exactly under an admitted transformation.
    Transformation,
    /// Promote retained curve evidence into native topology.
    NativeTopology,
    /// Evaluate an exact curve at a retained parameter.
    Evaluation,
    /// Classify an exact geometric property or relation.
    Classification,
    /// Intersect exact curves.
    Intersection,
    /// Build an exact curve arrangement.
    Arrangement,
    /// Evaluate a regularized region Boolean operation.
    Boolean,
}

/// Context for an exact operation that could not certify a required branch.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ExactCurveBlocker {
    /// Operation reporting the missing decision or capability.
    operation: CurveOperation2,
    /// First participating support, when attribution is available.
    family: Option<CurveFamily2>,
    /// Second support on a pairwise decision, in operand order.
    counterpart_family: Option<CurveFamily2>,
    /// Predicate, capability or resource condition that prevented completion.
    reason: UncertaintyReason,
}

impl ExactCurveBlocker {
    /// Constructs a contextual exact-operation blocker.
    pub(crate) const fn new(
        operation: CurveOperation2,
        family: CurveFamily2,
        reason: UncertaintyReason,
    ) -> Self {
        Self {
            operation,
            family: Some(family),
            counterpart_family: None,
            reason,
        }
    }

    /// Returns the blocked operation.
    pub const fn operation(self) -> CurveOperation2 {
        self.operation
    }

    /// Returns the first participating support, or `None` for an unattributed path or region.
    pub const fn family(self) -> Option<CurveFamily2> {
        self.family
    }

    /// Returns the other curve family when the blocked decision concerned a
    /// pair of supports, such as one Boolean carrier pair.
    pub const fn counterpart_family(self) -> Option<CurveFamily2> {
        self.counterpart_family
    }

    /// Returns the decision, capability or resource condition that stopped work.
    pub const fn reason(self) -> UncertaintyReason {
        self.reason
    }
}

/// Contextual failure from a top-level exact curve operation.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ExactCurveError {
    /// A curve invariant failed or a native operation returned a diagnostic.
    /// Inspect the cause before rejecting geometry. For example, periodic
    /// evaluation preserves [`CurveError::Scalar`] with `hyperreal::Problem::Cancelled`
    /// here so the caller can clear the signal and retry.
    Invalid {
        /// Operation that detected the invalid state.
        operation: CurveOperation2,
        /// Curve family being processed, when the state concerned one support.
        family: Option<CurveFamily2>,
        /// Underlying invariant failure or native diagnostic.
        cause: CurveError,
    },
    /// The operation could not complete under its representation, policy, or resources.
    Blocked(
        /// Operation, participating supports when known, and the condition that stopped work.
        ExactCurveBlocker,
    ),
}

impl ExactCurveError {
    /// Re-enters an internal classification interface without interpreting a
    /// blocker as invalid geometry. The consuming operation supplies its own
    /// operation and support context when it requires a definite decision.
    pub(crate) fn classify_result<T>(
        result: ExactCurveResult<T>,
    ) -> CurveResult<crate::Classification<T>> {
        match result {
            Ok(value) => Ok(crate::Classification::Decided(value)),
            Err(Self::Blocked(blocker)) => Ok(crate::Classification::Uncertain(blocker.reason())),
            Err(Self::Invalid { cause, .. }) => Err(cause),
        }
    }

    /// Attribute a native failure to one support. A missing sampler names
    /// its own family. Storage refusals, blocked decisions, undecided
    /// similarity or connection tests and incompatible replay policies
    /// become blockers. Other diagnostics remain available as causes.
    pub(crate) fn invalid(
        operation: CurveOperation2,
        family: CurveFamily2,
        cause: CurveError,
    ) -> Self {
        match cause {
            CurveError::UnsupportedFiniteCurveProjection { family } => {
                Self::blocked(operation, family, UncertaintyReason::Unsupported)
            }
            CurveError::StorageUnavailable => {
                Self::blocked(operation, family, UncertaintyReason::StorageUnavailable)
            }
            CurveError::Blocked { reason }
            | CurveError::UncertainSimilarityTransform { reason } => {
                Self::blocked(operation, family, reason)
            }
            CurveError::AmbiguousCurveStringConnection => {
                Self::blocked(operation, family, UncertaintyReason::RealSign)
            }
            CurveError::IncompatiblePredicatePolicy => {
                Self::blocked(operation, family, UncertaintyReason::Predicate)
            }
            cause => Self::Invalid {
                operation,
                family: Some(family),
                cause,
            },
        }
    }

    /// Apply the same conversion as [`Self::invalid`] to a region or path.
    /// Only an unsupported sampler supplies its own family here.
    pub(crate) fn invalid_unattributed(operation: CurveOperation2, cause: CurveError) -> Self {
        match cause {
            CurveError::UnsupportedFiniteCurveProjection { family } => {
                Self::blocked(operation, family, UncertaintyReason::Unsupported)
            }
            CurveError::StorageUnavailable => {
                Self::blocked_unattributed(operation, UncertaintyReason::StorageUnavailable)
            }
            CurveError::Blocked { reason }
            | CurveError::UncertainSimilarityTransform { reason } => {
                Self::blocked_unattributed(operation, reason)
            }
            CurveError::AmbiguousCurveStringConnection => {
                Self::blocked_unattributed(operation, UncertaintyReason::RealSign)
            }
            CurveError::IncompatiblePredicatePolicy => {
                Self::blocked_unattributed(operation, UncertaintyReason::Predicate)
            }
            cause => Self::Invalid {
                operation,
                family: None,
                cause,
            },
        }
    }

    /// Constructs a region- or path-level blocker with operation context.
    pub(crate) const fn blocked_unattributed(
        operation: CurveOperation2,
        reason: UncertaintyReason,
    ) -> Self {
        Self::Blocked(ExactCurveBlocker {
            operation,
            family: None,
            counterpart_family: None,
            reason,
        })
    }

    /// Constructs a blocker with operation context.
    pub(crate) const fn blocked(
        operation: CurveOperation2,
        family: CurveFamily2,
        reason: UncertaintyReason,
    ) -> Self {
        Self::Blocked(ExactCurveBlocker::new(operation, family, reason))
    }

    /// Wraps an exact blocker for a decision about two supports.
    pub(crate) const fn blocked_pair(
        operation: CurveOperation2,
        family: CurveFamily2,
        counterpart_family: CurveFamily2,
        reason: UncertaintyReason,
    ) -> Self {
        Self::Blocked(ExactCurveBlocker {
            operation,
            family: Some(family),
            counterpart_family: Some(counterpart_family),
            reason,
        })
    }

    /// Converts an undecided region- or path-level classification into a
    /// blocker with operation context.
    pub(crate) fn decided<T>(
        operation: CurveOperation2,
        value: crate::Classification<T>,
    ) -> ExactCurveResult<T> {
        match value {
            crate::Classification::Decided(value) => Ok(value),
            crate::Classification::Uncertain(reason) => {
                Err(Self::blocked_unattributed(operation, reason))
            }
        }
    }

    /// Converts an undecided classification about one curve family into a
    /// blocker with operation context.
    pub(crate) fn decided_for<T>(
        operation: CurveOperation2,
        family: CurveFamily2,
        value: crate::Classification<T>,
    ) -> ExactCurveResult<T> {
        match value {
            crate::Classification::Decided(value) => Ok(value),
            crate::Classification::Uncertain(reason) => {
                Err(Self::blocked(operation, family, reason))
            }
        }
    }

    /// Converts a policy-scoped region- or path-level query result into the
    /// principal exact result, attributing failures to `operation`.
    /// This consumes the classification alone. Callers that need a
    /// certainty receipt must retain the enclosing policy outcome.
    pub(crate) fn principal_query<T>(
        operation: CurveOperation2,
        result: CurveResult<crate::CurveOutcome<crate::Classification<T>>>,
    ) -> ExactCurveResult<T> {
        match result {
            Ok(outcome) => Self::decided(operation, outcome.into_value()),
            Err(cause) => Err(Self::invalid_unattributed(operation, cause)),
        }
    }

    /// Returns the operation that failed.
    pub const fn operation(&self) -> CurveOperation2 {
        match self {
            Self::Invalid { operation, .. } => *operation,
            Self::Blocked(blocker) => blocker.operation(),
        }
    }

    /// Returns the attributed family, including the first support of a pairwise blocker.
    pub const fn family(&self) -> Option<CurveFamily2> {
        match self {
            Self::Invalid { family, .. } => *family,
            Self::Blocked(blocker) => blocker.family(),
        }
    }

    /// Attribute the failure to an enclosing operation, retaining its cause or both blocker families and reason.
    pub(crate) fn with_operation(self, operation: CurveOperation2) -> Self {
        match self {
            Self::Invalid { family, cause, .. } => Self::Invalid {
                operation,
                family,
                cause,
            },
            Self::Blocked(blocker) => Self::Blocked(ExactCurveBlocker {
                operation,
                ..blocker
            }),
        }
    }
}

impl fmt::Display for ExactCurveBlocker {
    /// Name the operation, reason and any participating support families in operand order.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match (self.family, self.counterpart_family) {
            (Some(family), Some(counterpart)) => write!(
                f,
                "exact {:?} for {:?} against {:?} was blocked by {:?}",
                self.operation, family, counterpart, self.reason
            ),
            (Some(family), None) => write!(
                f,
                "exact {:?} for {:?} was blocked by {:?}",
                self.operation, family, self.reason
            ),
            (None, _) => write!(
                f,
                "exact {:?} was blocked by {:?}",
                self.operation, self.reason
            ),
        }
    }
}

impl fmt::Display for ExactCurveError {
    /// Include operation context with the native cause or delegate to the blocker description.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid {
                operation,
                family,
                cause: CurveError::Scalar(hyperreal::Problem::Cancelled),
            } => {
                write!(f, "scalar calculation cancelled during exact {operation:?}")?;
                if let Some(family) = family {
                    write!(f, " for {family:?}")?;
                }
                Ok(())
            }
            Self::Invalid {
                operation,
                family,
                cause,
            } => {
                match family {
                    Some(family) => write!(f, "invalid {:?} during exact {:?}", family, operation)?,
                    None => write!(f, "invalid state during exact {:?}", operation)?,
                }
                write!(f, ": {cause}")
            }
            Self::Blocked(blocker) => blocker.fmt(f),
        }
    }
}

impl std::error::Error for ExactCurveError {
    /// Expose the native failure on an invalid operation. A blocker carries its reason directly.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Invalid { cause, .. } => Some(cause),
            Self::Blocked(_) => None,
        }
    }
}

/// Native diagnostics from curve construction, scalar arithmetic, topology, and projection.
/// Principal exact operations add operation context through [`ExactCurveError`].
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CurveError {
    /// A required buffer or shared allocation was refused. No geometry was published.
    /// A fresh attempt may succeed when storage becomes available.
    StorageUnavailable,
    /// Retained evidence is valid under its construction policy, but the
    /// requested predicate policy cannot replay it. This is not invalid input.
    IncompatiblePredicatePolicy,
    /// A line segment has equal endpoints.
    ZeroLengthLine,
    /// Two parallel or coincident supporting lines do not define one point.
    ParallelLineSupports,
    /// A circular arc has zero radius.
    ZeroRadiusArc,
    /// A rational Bezier weight is structurally zero.
    ZeroRationalBezierWeight,
    /// The source quadratic denominator vanishes somewhere on the closed unit interval.
    RationalQuadraticDenominatorZero,
    /// Projected weights lose a nonzero sign or a finite rational quadratic chart.
    InvalidDisplayWeights,
    /// A general rational Bezier control/weight layout is invalid.
    InvalidRationalBezier,
    /// A requested degree elevation is lower than the source degree or overflows.
    InvalidDegreeElevation,
    /// NURBS interpolation points, parameters, weights, or knots are inconsistent.
    InvalidNurbsInterpolation,
    /// The exact NURBS interpolation coefficient matrix is singular.
    SingularNurbsInterpolation {
        /// Pivot at which singularity was certified.
        pivot: usize,
    },
    /// Exact interpolation solve division is unsupported by the current scalar package.
    UnsupportedNurbsInterpolationDivision {
        /// Pivot or solution column that required the unsupported division.
        index: usize,
    },
    /// Exact replay certified a nonzero NURBS interpolation residual.
    InconsistentNurbsInterpolationSolution {
        /// Constraint row whose solved coordinate did not replay.
        row: usize,
    },
    /// A NURBS homogeneous denominator is exactly zero at an evaluation parameter.
    ZeroNurbsDenominator,
    /// A rational query has a zero denominator at its original retained point.
    ZeroRationalPointDenominator,
    /// A circular arc start/end pair does not lie on a common supplied circle.
    RadiusMismatch,
    /// Circular-arc endpoint/orientation evidence does not define a valid finite sweep.
    InvalidArcSweep,
    /// The bulge cannot select the required directed arc or distinguish it from a straight segment.
    AmbiguousBulge,
    /// A curve string needs at least two vertices or one segment.
    InsufficientVertices,
    /// A curve string cannot be empty when built through checked constructors.
    EmptyCurveString,
    /// A top-level exact curve path cannot be empty.
    EmptyCurvePath,
    /// Adjacent curve-string segments are not connected.
    DisconnectedCurveString,
    /// Adjacent curve-string segment connectivity could not be classified.
    AmbiguousCurveStringConnection,
    /// Adjacent top-level curves do not share an endpoint.
    DisconnectedCurvePath,
    /// A closed-boundary operation received an open top-level curve path.
    OpenCurvePath,
    /// Nested and top-level retained source identities disagree.
    ConflictingCurveSource,
    /// Polyline reconstruction options contain non-finite or unsupported values.
    InvalidReconstructionOptions,
    /// Bezier flattening options cannot certify a positive error budget.
    InvalidFlatteningOptions,
    /// Bezier parallel verification options cannot certify a positive error budget.
    InvalidBezierOffsetOptions,
    /// Exact region-offset corner options are outside their defined domain.
    InvalidOffsetOptions,
    /// Exact fillet or chamfer design options are outside their defined domain.
    InvalidCornerOptions,
    /// The fillet request leaves a continuous family of admissible contacts.
    FilletConstraintRequired,
    /// Finite projection options contain non-finite or unsupported values.
    InvalidFiniteProjectionOptions,
    /// The finite projection has no admitted sampler for this exact family.
    UnsupportedFiniteCurveProjection {
        /// Exact family whose geometry is retained without a sampled result.
        family: CurveFamily2,
    },
    /// A required decision or construction could not complete. This can
    /// happen before any geometry is produced, for example when a work
    /// scope is cancelled during event admission. Principal operations
    /// can add support and operation context via [`ExactCurveError::Blocked`].
    Blocked {
        /// Unresolved predicate, missing capability or resource refusal.
        reason: UncertaintyReason,
    },
    /// Edge-preview tolerances are negative or non-finite.
    InvalidPreviewOptions,
    /// Retained import record metadata is inconsistent or non-finite.
    InvalidImportRecord,
    /// A column or determinant test disproved a nonsingular similarity,
    /// or a finite input failed the adapter's admission conditions.
    InvalidSimilarityTransform,
    /// Strict admission could not certify a similarity. The same matrix
    /// may admit an independent proof or a retry with more work.
    UncertainSimilarityTransform {
        /// An undecided scalar sign or a refusal by the shared work scope.
        reason: UncertaintyReason,
    },
    /// The determinant of the planar affine map is certified zero.
    InvalidAffineTransform,
    /// A Bézier parameter violates the operation's domain or root requirements.
    /// For example, a value inside the unit interval can fail a root test.
    InvalidBezierParameter,
    /// A Bezier segment range is outside the stored path facts.
    InvalidBezierRange,
    /// A native curve parameter is certified outside its accepted domain.
    InvalidCurveParameter,
    /// A native curve trim range is empty, reversed, or outside the source path.
    InvalidCurveRange,
    /// A certified positive-length overlap has a zero parameter range.
    DegenerateOverlapRange,
    /// A Bezier parameter polynomial is structurally invalid.
    InvalidBezierPolynomial,
    /// The requested operation cannot use this algebraic root selection.
    /// Its bracket may fail to isolate one root, or a valid selection
    /// may belong to an incompatible equation.
    InvalidBezierAlgebraicParameter,
    /// A requested Bezier arc length is certified outside the curve length range.
    InvalidBezierArcLengthTarget,
    /// A polynomial B-spline has invalid degree, knot, or control-net structure.
    InvalidBSpline,
    /// One-period spline controls or knot breaks cannot define a periodic carrier.
    InvalidPeriodicSpline,
    /// A wrapped-parameter operation was requested from a non-periodic curve.
    CurveIsNotPeriodic,
    /// A declared periodic spline does not close exactly at its canonical seam.
    PeriodicSplineSeamMismatch,
    /// Polyline reconstruction needs coordinates with finite `f64` approximations.
    NonFiniteReconstructionPoint,
    /// Finite projection needs coordinates with finite `f64` approximations.
    NonFiniteProjectionPoint,
    /// A topology pipeline referenced inconsistent internal state.
    Topology(
        /// Diagnostic from the curve topology pipeline.
        String,
    ),
    /// A curve algorithm could not establish a required scalar decision.
    Real(
        /// Curve-level description supplied by the caller.
        String,
    ),
    /// Hyperreal rejected a scalar operation or could not complete its decision.
    Scalar(
        /// Original arithmetic diagnostic, also available from [`std::error::Error::source`].
        hyperreal::Problem,
    ),
    /// A finite hole retained at least three vertices after its material ring collapsed.
    HoleWithoutMaterial,
    /// Hypertri could not triangulate the supplied finite rings.
    #[cfg(feature = "triangulation")]
    Triangulation(
        /// Native predicate, input, capability or ear-clipping failure.
        hypertri::Error,
    ),
    /// The selected-algebra solver could not maintain a required field invariant.
    FieldInvariant(
        /// Original diagnostic describing the failed retained-field operation.
        hypersolve::FieldInvariantError,
    ),
}

impl fmt::Display for CurveError {
    /// Format the native diagnostic, including any solver index, family, reason, or message.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnsupportedFiniteCurveProjection { family } => {
                write!(f, "finite curve projection is unsupported for {family:?}")
            }
            Self::Blocked { reason } => {
                write!(f, "curve operation blocked by {reason:?}")
            }
            Self::StorageUnavailable => write!(f, "curve storage is unavailable"),
            Self::IncompatiblePredicatePolicy => {
                write!(
                    f,
                    "retained evidence cannot be replayed under the requested predicate policy"
                )
            }
            Self::ZeroLengthLine => write!(f, "line segment has zero length"),
            Self::ParallelLineSupports => write!(f, "line supports are parallel or coincident"),
            Self::ZeroRadiusArc => write!(f, "circular arc has zero radius"),
            Self::RationalQuadraticDenominatorZero => {
                write!(f, "rational quadratic denominator vanishes on [0, 1]")
            }
            Self::InvalidDisplayWeights => write!(
                f,
                "display weights lose a weight sign or introduce a denominator zero"
            ),
            Self::ZeroRationalBezierWeight => {
                write!(f, "rational Bezier weight is structurally zero")
            }
            Self::InvalidRationalBezier => write!(f, "invalid rational Bezier control layout"),
            Self::InvalidDegreeElevation => write!(f, "invalid curve degree elevation target"),
            Self::InvalidNurbsInterpolation => write!(f, "invalid NURBS interpolation inputs"),
            Self::SingularNurbsInterpolation { pivot } => {
                write!(f, "NURBS interpolation matrix is singular at pivot {pivot}")
            }
            Self::UnsupportedNurbsInterpolationDivision { index } => write!(
                f,
                "NURBS interpolation exact division is unsupported at index {index}"
            ),
            Self::InconsistentNurbsInterpolationSolution { row } => {
                write!(
                    f,
                    "NURBS interpolation solution failed at constraint row {row}"
                )
            }
            Self::ZeroNurbsDenominator => {
                write!(f, "NURBS denominator is zero at the evaluation parameter")
            }
            Self::RadiusMismatch => write!(f, "arc endpoints do not share the supplied radius"),
            Self::InvalidArcSweep => write!(f, "circular arc sweep evidence is invalid"),
            Self::AmbiguousBulge => write!(f, "bulge sign or zero status is ambiguous"),
            Self::InsufficientVertices => write!(f, "curve string has insufficient vertices"),
            Self::EmptyCurveString => write!(f, "curve string has no segments"),
            Self::EmptyCurvePath => write!(f, "curve path has no curves"),
            Self::DisconnectedCurveString => write!(f, "curve string segments are disconnected"),
            Self::AmbiguousCurveStringConnection => {
                write!(f, "curve string segment connectivity is ambiguous")
            }
            Self::DisconnectedCurvePath => {
                write!(f, "adjacent curve path endpoints are disconnected")
            }
            Self::OpenCurvePath => write!(f, "curve path is not closed"),
            Self::ConflictingCurveSource => {
                write!(f, "top-level and retained curve source identities conflict")
            }
            Self::InvalidReconstructionOptions => {
                write!(f, "polyline reconstruction options are invalid")
            }
            Self::InvalidFlatteningOptions => write!(f, "Bezier flattening options are invalid"),
            Self::InvalidBezierOffsetOptions => {
                write!(f, "Bezier parallel verification options are invalid")
            }
            Self::InvalidOffsetOptions => write!(f, "region offset options are invalid"),
            Self::FilletConstraintRequired => write!(
                f,
                "fillet requires an additional exact center or contact constraint"
            ),
            Self::InvalidCornerOptions => write!(f, "corner edit options are invalid"),
            Self::InvalidFiniteProjectionOptions => {
                write!(f, "finite projection options are invalid")
            }
            Self::InvalidPreviewOptions => write!(f, "curve preview options are invalid"),
            Self::InvalidImportRecord => write!(f, "retained import record is invalid"),
            Self::InvalidSimilarityTransform => {
                write!(f, "invalid planar similarity transform")
            }
            Self::UncertainSimilarityTransform { reason } => {
                write!(f, "could not certify a planar similarity ({reason:?})")
            }
            Self::InvalidAffineTransform => write!(f, "invalid planar affine transform"),
            Self::InvalidBezierParameter => {
                write!(
                    f,
                    "Bezier parameter violates the domain or root requirements"
                )
            }
            Self::InvalidBezierRange => write!(f, "Bezier segment range is invalid"),
            Self::InvalidCurveParameter => write!(f, "curve parameter is invalid"),
            Self::InvalidCurveRange => write!(f, "curve trim range is invalid"),
            Self::DegenerateOverlapRange => {
                write!(f, "positive-length overlap has a zero parameter range")
            }
            Self::InvalidBezierPolynomial => write!(f, "Bezier parameter polynomial is invalid"),
            Self::InvalidBezierAlgebraicParameter => {
                write!(f, "Bezier root selection is invalid for this operation")
            }
            Self::InvalidBezierArcLengthTarget => {
                write!(
                    f,
                    "Bezier arc-length target is outside the certified length range"
                )
            }
            Self::InvalidBSpline => write!(f, "B-spline degree, knots, or controls are invalid"),
            Self::InvalidPeriodicSpline => {
                write!(f, "periodic spline controls or knot breaks are invalid")
            }
            Self::CurveIsNotPeriodic => write!(f, "curve does not have periodic semantics"),
            Self::PeriodicSplineSeamMismatch => {
                write!(
                    f,
                    "periodic spline does not close exactly at its canonical seam"
                )
            }
            Self::NonFiniteReconstructionPoint => {
                write!(f, "polyline reconstruction point is not finite")
            }
            Self::NonFiniteProjectionPoint => write!(f, "finite projection point is not finite"),
            Self::Topology(message) => write!(f, "topology operation failed: {message}"),
            Self::FieldInvariant(source) => write!(f, "topology operation failed: {source}"),
            Self::ZeroRationalPointDenominator => {
                write!(f, "rational point query has a zero denominator")
            }
            Self::Real(message) => write!(f, "Real operation failed: {message}"),
            Self::Scalar(source) => write!(f, "Real operation failed: {source}"),
            Self::HoleWithoutMaterial => write!(f, "finite hole has no owning material ring"),
            #[cfg(feature = "triangulation")]
            Self::Triangulation(source) => write!(f, "topology operation failed: {source}"),
        }
    }
}

impl std::error::Error for CurveError {
    /// Expose the original diagnostic from scalar arithmetic, selected-field arithmetic, or triangulation.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Scalar(source) => Some(source),
            Self::FieldInvariant(source) => Some(source),
            #[cfg(feature = "triangulation")]
            Self::Triangulation(source) => Some(source),
            _ => None,
        }
    }
}

impl From<hypersolve::PolynomialProofError> for CurveError {
    /// Distinguish a refused reservation from a shared work denial.
    /// The latter retains only the reason here. Inspect the enclosing
    /// work scope for the detailed receipt.
    fn from(error: hypersolve::PolynomialProofError) -> Self {
        match error {
            hypersolve::PolynomialProofError::BudgetExceeded(_) => Self::Blocked {
                reason: UncertaintyReason::BudgetExhausted,
            },
            hypersolve::PolynomialProofError::StorageUnavailable => Self::StorageUnavailable,
        }
    }
}

impl From<std::collections::TryReserveError> for CurveError {
    /// A refused reservation prevents construction. Keep it
    /// distinct from a geometric rejection or an undecided sign.
    fn from(_: std::collections::TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

impl From<hyperreal::Problem> for CurveError {
    /// Preserve the original error category without allocating a diagnostic string.
    fn from(value: hyperreal::Problem) -> Self {
        Self::Scalar(value)
    }
}

impl From<hypersolve::FieldInvariantError> for CurveError {
    /// Retain the solver's diagnostic as a downcastable cause.
    fn from(error: hypersolve::FieldInvariantError) -> Self {
        Self::FieldInvariant(error)
    }
}

#[cfg(test)]
/// Check support attribution when an enclosing operation reports a pairwise blocker.
mod blocker_tests {
    use super::*;

    #[test]
    /// Rewrap a Boolean blocker as an offset and check both family names and the single-support control.
    fn pair_blocker_names_both_families_through_operation_rewrapping() {
        let blocked = ExactCurveError::blocked_pair(
            CurveOperation2::Boolean,
            CurveFamily2::RationalBezier,
            CurveFamily2::Line,
            UncertaintyReason::Predicate,
        )
        .with_operation(CurveOperation2::Offset);
        let ExactCurveError::Blocked(blocker) = blocked else {
            panic!("a pair blocker stays blocked");
        };
        assert_eq!(blocker.operation(), CurveOperation2::Offset);
        assert_eq!(blocker.family(), Some(CurveFamily2::RationalBezier));
        assert_eq!(blocker.counterpart_family(), Some(CurveFamily2::Line));
        assert_eq!(
            blocker.to_string(),
            "exact Offset for RationalBezier against Line was blocked by Predicate"
        );
        let single = ExactCurveError::blocked(
            CurveOperation2::Boolean,
            CurveFamily2::Line,
            UncertaintyReason::RealSign,
        );
        assert_eq!(
            single.to_string(),
            "exact Boolean for Line was blocked by RealSign"
        );
    }
}
