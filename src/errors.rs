//! Typed failures from CSG grammar and native geometry operations.
//!
//! [`ValidationError`] retains operation-specific payloads; [`ValidationError::kind`]
//! groups them for callers and bindings. The category is deliberately coarser than
//! the native diagnostic and is not a substitute for inspecting the variant.
//! Successful empty geometry is represented by the operation's value, not an error.

use hypercurve::{CurveError, ExactCurveError};

/// Failure from an operation that combines native and exact curve APIs.
///
/// Native constructors check primitives and contours. Principal operations
/// on paths or regions can also report a blocker with its original reason
/// and participating families. Inspect that reason before deciding whether
/// a retry is appropriate. Both variants expose the original diagnostic
/// through [`std::error::Error::source`].
#[derive(Clone, Debug, thiserror::Error, Eq, PartialEq)]
pub enum CurveOperationError {
    /// A native curve check failed, possibly during arithmetic or allocation.
    #[error("{0}")]
    Native(
        /// Original diagnostic from the primitive or contour operation.
        #[from]
        CurveError,
    ),
    /// A principal operation rejected its input or could not complete.
    #[error("{0}")]
    Exact(
        /// Retained operation, support context and invalidity or blocker.
        #[from]
        ExactCurveError,
    ),
}

/// Failure in a CSG construction or modeling operation.
///
/// Also exported as [`crate::Error`]. Native diagnostics remain in typed payloads
/// except for the text-only [`Self::Geometry`] fallback. Derived `From`
/// implementations wrap the variants marked `#[from]`; their classification is
/// computed by [`Self::kind`] rather than stored separately.
///
/// [`Self::Scalar`] and [`Self::PolynomialTopology`] expose the original
/// arithmetic or solver diagnostic through [`std::error::Error::source`].
#[derive(Debug, Clone, thiserror::Error, PartialEq)]
#[non_exhaustive]
pub enum ValidationError {
    /// Lazy expression evaluation failed at the specified path from its root.
    /// An empty path identifies the root evaluation, including arrangement
    /// failures that cannot be attributed to an individual operand.
    #[error("CSG expression node {node_path:?}: {source}")]
    Expression {
        /// Route from the expression root to the failing node; empty means the root.
        node_path: Vec<crate::solid_expr::SolidExprChild>,
        /// Underlying failure; classification recursively follows this error.
        #[source]
        source: Box<ValidationError>,
    },
    /// A length or radius required to be nonnegative was classified negative.
    #[error("{name} must be nonnegative")]
    NegativeParameter {
        /// Name of the dimension classified negative.
        name: &'static str,
    },
    /// A scale or period that must be strictly positive is zero or negative.
    #[error("{name} must be positive")]
    NonPositiveParameter {
        /// Name of the parameter requiring a strictly positive value.
        name: &'static str,
    },
    /// An operation requires a nonzero component or parameter.
    #[error("{name} must be nonzero")]
    ZeroParameter {
        /// Name of the parameter required to be nonzero.
        name: &'static str,
    },
    /// Extraction encountered a degenerate output triangle and published no mesh.
    #[error("output triangle {triangle_index} is degenerate")]
    DegenerateOutputTriangle {
        /// Index of the rejected output triangle.
        triangle_index: usize,
    },
    /// A tessellation count does not meet the constructor's minimum.
    #[error("{name} must be at least {min}, got {actual}")]
    InvalidResolution {
        /// Name of the rejected tessellation count.
        name: &'static str,
        /// Smallest accepted count.
        min: usize,
        /// Supplied tessellation count.
        actual: usize,
    },
    /// The requested analytic primitive is outside the supported representation.
    #[error("unsupported primitive: {reason}")]
    UnsupportedPrimitive {
        /// Unsupported representation or construction requirement.
        reason: &'static str,
    },
    /// A valid transform cannot be represented by the target geometry carrier.
    #[error("unsupported transform: {reason}")]
    UnsupportedTransform {
        /// Restriction that prevents representing the transformed geometry.
        reason: &'static str,
    },
    /// A transform has no finite image under the admitted homogeneous map.
    #[error("unbounded transform: {reason}")]
    UnboundedTransform {
        /// Reason the homogeneous image cannot be represented as finite geometry.
        reason: &'static str,
    },
    /// A certified-only consumer rejected a completed result whose receipt
    /// records consumption of the 512-bit approximation terminal.
    #[error("certified result required but the operation consumed the 512-bit approximation")]
    ApproximateOutcome,
    /// A required predicate could not return a decision. Inspect the
    /// refinement before retrying. A refused reservation maps to
    /// [`ValidationErrorKind::ResourceUnavailable`] under either policy.
    #[error("{predicate} is undecided under {policy:?}{}", .refinement.map(|r| format!(": {r}")).unwrap_or_default())]
    PredicateUndecided {
        /// Name of the required decision that remained unresolved.
        predicate: &'static str,
        /// Predicate policy under which the decision was attempted.
        policy: hyperlimit::PredicatePolicy,
        /// Original classifier request and stage. Scalar guards and
        /// exact representation checks may have no classifier request.
        #[source]
        refinement: Option<hyperlimit::PredicateRefinement>,
    },
    /// Authored attribute rows could not be aligned with the native mesh.
    #[cfg(feature = "attributed")]
    #[error("{0}")]
    AttributeAlignment(
        /// Counts for the rejected metadata or normal array.
        #[from]
        crate::AttributeAlignmentError,
    ),
    /// A geometry buffer length or byte size cannot be represented on this platform.
    #[error("geometry buffer capacity exceeds platform limits")]
    CapacityOverflow,
    /// Reserving a geometry buffer failed before a complete result was published.
    #[error("could not allocate geometry buffer for {elements} elements")]
    AllocationFailed {
        /// Requested element count, not a byte count or configured work budget.
        elements: usize,
    },
    /// A checked scalar or lattice operation failed, retaining its native cause.
    #[error("{0}")]
    Scalar(
        /// Original scalar failure; inspect it to distinguish domain and decision errors.
        #[from]
        hyperreal::Problem,
    ),
    /// A scalar operation contradicted a precondition already accepted during
    /// construction. This is a geometry failure. For example, a sweep can
    /// encounter a zero divisor after accepting a direction as nonzero.
    #[error("{operation} violated a scalar precondition under {policy:?}: {source}")]
    ScalarInvariant {
        /// Construction step at which the contradiction arose.
        operation: &'static str,
        /// Policy used to admit the construction, which may permit approximation.
        policy: hyperlimit::PredicatePolicy,
        /// Definite scalar diagnostic from the failed operation.
        #[source]
        source: hyperreal::Problem,
    },
    /// A native mesh operation failed, retaining its typed cause.
    #[error("{0}")]
    Mesh(
        /// Original mesh validation, arrangement, or operation diagnostic.
        #[from]
        hypermesh::HypermeshError,
    ),
    /// Exact mass integration failed before a report could be returned.
    #[error("{0}")]
    MassProperties(
        /// Native material, mesh or scalar diagnostic from Hyperphysics.
        #[source]
        hyperphysics::PhysicsError,
    ),
    /// Native graphics-buffer construction failed, retaining its typed cause.
    #[error("{0}")]
    Gpu(
        /// Original graphics export or normal-construction diagnostic.
        #[from]
        hypermesh::GpuMeshError,
    ),
    /// An exposed pixel edge had no unused continuation at this grid corner.
    /// The tracer discards the incomplete walk and any already traced contours.
    #[cfg(feature = "image-io")]
    #[error("raster boundary is open at grid vertex ({x}, {y})")]
    OpenRasterBoundary {
        /// Column boundary where traversal stopped.
        x: u32,
        /// Row boundary where traversal stopped.
        y: u32,
    },
    /// A closed pixel walk has zero signed area, so it cannot define a loop role.
    #[cfg(feature = "image-io")]
    #[error("raster contour has zero signed area")]
    DegenerateRasterContour,
    /// A native exact curve operation failed, retaining its context and cause.
    #[error("{0}")]
    ExactCurve(
        /// Native exact-operation failure, including blocker context when present.
        #[from]
        ExactCurveError,
    ),
    /// Polynomial topology reconstruction failed with its original solver cause.
    /// A refused proof buffer maps to [`ValidationErrorKind::ResourceUnavailable`].
    /// Degree, refinement and work limits map to [`ValidationErrorKind::ResourceExhausted`].
    #[error("polynomial topology failed: {0}")]
    PolynomialTopology(
        /// Original solver failure, including the specific limit or invalid input.
        #[from]
        hypercurve::BivariateTopologyError,
    ),
    /// Native contour construction failed, retaining its original diagnostic.
    #[error("{0}")]
    Curve(
        /// Native curve invariant or construction diagnostic.
        #[from]
        CurveError,
    ),
    /// Native sampled-field extraction failed, retaining its typed diagnostic.
    #[error("{0}")]
    SurfaceNets(
        /// Original sampled 3D extraction diagnostic.
        #[from]
        hypermesh::SurfaceNetsError,
    ),
    /// Native planar sampled-field extraction failed, retaining its typed cause.
    #[error("{0}")]
    MarchingSquares(
        /// Original sampled planar extraction diagnostic.
        #[from]
        hypercurve::MarchingSquaresError,
    ),
    /// The font face could not be parsed; retains the parser's diagnostic.
    #[cfg(feature = "truetype-text")]
    #[error("invalid font face: {0}")]
    FontFace(
        /// Font parser failure for the requested face.
        #[source]
        ttf_parser::FaceParsingError,
    ),
    /// A required font table is absent or malformed.
    #[cfg(feature = "truetype-text")]
    #[error("invalid or missing font table {table}")]
    InvalidFontTable {
        /// Name of the missing or malformed table.
        table: &'static str,
    },
    /// The font's character map has no glyph for the requested character.
    #[cfg(feature = "truetype-text")]
    #[error("font has no glyph for {character:?}")]
    MissingFontGlyph {
        /// Character absent from the selected font map.
        character: char,
    },
    /// The selected glyph did not supply a complete valid outline.
    #[cfg(feature = "truetype-text")]
    #[error("invalid outline for font glyph {glyph_id}")]
    InvalidFontOutline {
        /// Font-local glyph identifier whose outline was rejected.
        glyph_id: u16,
    },
    /// A parser-emitted outline coordinate could not be imported.
    #[cfg(feature = "truetype-text")]
    #[error("invalid coordinate in font glyph {glyph_id}: {source}")]
    FontCoordinate {
        /// Font-local glyph identifier supplying the invalid coordinate.
        glyph_id: u16,
        /// Original coordinate import failure.
        #[source]
        source: hyperreal::Problem,
    },
    /// Native Hershey text construction failed without publishing partial text.
    #[cfg(feature = "hershey-text")]
    #[error("{0}")]
    HersheyText(
        /// Original stroke-font construction diagnostic.
        #[from]
        hypercurve::hershey::TextError,
    ),
    /// Native triangulation failed before a modeling surface was published.
    #[error("{0}")]
    Triangulation(
        /// Original triangulation diagnostic.
        #[from]
        hypertri::Error,
    ),
    /// A retained implicit-field construction failed before grid sampling.
    #[cfg(any(feature = "sdf", feature = "metaballs"))]
    #[error("{0}")]
    SdfEvaluation(
        /// Original retained-field construction or evaluation diagnostic.
        #[from]
        hypersdf::SdfEvaluationError,
    ),
    /// A retained expression could not be evaluated at this grid sample.
    #[cfg(any(feature = "sdf", feature = "metaballs"))]
    #[error("SDF sample {sample:?}: {source}")]
    SdfSample {
        /// XYZ grid indices of the failed sample, not world-space coordinates.
        sample: [usize; 3],
        /// Original evaluation failure at the named grid sample.
        #[source]
        source: hypersdf::SdfEvaluationError,
    },
    /// Operation requires corresponding loops with the same number of vertices.
    #[error("operation requires loops with the same number of vertices, {left} != {right}")]
    MismatchedVertexCount {
        /// Vertex count of the first loop.
        left: usize,
        /// Vertex count of the corresponding second loop.
        right: usize,
    },
    /// A required index is outside a collection.
    #[error("index {index} is out of range for length {len}")]
    IndexOutOfRangeWithLen {
        /// Attempted index.
        index: usize,
        /// Collection length; valid indices are strictly smaller.
        len: usize,
    },
    /// Feature arguments do not describe supported geometry.
    #[error("invalid arguments")]
    InvalidArguments,
    /// A named integer field is below the supported minimum.
    #[error("{name} must not be less than {min}")]
    FieldLessThan {
        /// Name of the rejected integer field.
        name: &'static str,
        /// Smallest accepted value; this variant does not store the supplied value.
        min: i32,
    },
    /// A native geometry dependency rejected the requested construction.
    #[error("{0}")]
    Geometry(
        /// Textual diagnostic; no typed error source is retained.
        String,
    ),
    /// An input number has no exact real value, such as a NaN, an infinity, a
    /// zero denominator or malformed decimal text.
    #[error("number has no exact real value: {0}")]
    InvalidNumber(
        /// Original scalar failure; inspect it to distinguish domain and decision errors.
        #[source]
        hyperreal::Problem,
    ),
}

/// Stable failure categories exposed by modeling operations and bindings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum ValidationErrorKind {
    /// Input violates an admitted precondition or invariant.
    InvalidInput,
    /// A required representation, operation, or font glyph is unavailable.
    Unsupported,
    /// A required decision or unambiguous construction was not established.
    Undecided,
    /// Resource, capacity, or cancellation failure grouped by the current mapping.
    ///
    /// Includes representational overflow and cancellation. Inspect the native
    /// payload before concluding that a configured work budget was exhausted.
    ResourceExhausted,
    /// The kernel reported unavailable storage or a checked reservation failed.
    ///
    /// This includes refusal of an addressable modeling, font or grid buffer.
    /// A later retry may succeed. Only fallible allocations can report this.
    ResourceUnavailable,
    /// The requested result or homogeneous image cannot be represented as finite.
    Unbounded,
    /// Geometry or scalar processing failed outside the more specific categories.
    Geometry,
}

impl ValidationErrorKind {
    /// Machine-readable category used as the JavaScript geometry exception code.
    ///
    /// These labels identify this coarse category, not the native error variant
    /// or its payload. `Geometry` maps to `"geometry_failure"`.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::InvalidInput => "invalid_input",
            Self::Unsupported => "unsupported",
            Self::Undecided => "undecided",
            Self::ResourceExhausted => "resource_exhausted",
            Self::ResourceUnavailable => "resource_unavailable",
            Self::Unbounded => "unbounded",
            Self::Geometry => "geometry_failure",
        }
    }
}

/// Map a curve uncertainty reason without conflating storage failure and work limits.
/// Boundary ambiguity is classified as invalid input; unresolved sign/order
/// predicates remain undecided. This helper does not perform a new predicate.
const fn uncertainty_reason_kind(
    reason: hypercurve::UncertaintyReason,
) -> ValidationErrorKind {
    use hypercurve::UncertaintyReason;
    match reason {
        UncertaintyReason::RealSign
        | UncertaintyReason::Predicate
        | UncertaintyReason::Ordering => ValidationErrorKind::Undecided,
        UncertaintyReason::Boundary => ValidationErrorKind::InvalidInput,
        UncertaintyReason::Unsupported => ValidationErrorKind::Unsupported,
        UncertaintyReason::BudgetExhausted => ValidationErrorKind::ResourceExhausted,
        UncertaintyReason::StorageUnavailable => ValidationErrorKind::ResourceUnavailable,
    }
}

/// Classify a native scalar failure. An interrupted or exhausted computation
/// shares the binding's resource category. The source distinguishes explicit
/// cancellation from `Exhausted`, which carries no limit or work count.
const fn scalar_error_kind(problem: hyperreal::Problem) -> ValidationErrorKind {
    use hyperreal::Problem;
    match problem {
        Problem::UnknownZero | Problem::UnknownCertificate => ValidationErrorKind::Undecided,
        Problem::Exhausted | Problem::Cancelled => ValidationErrorKind::ResourceExhausted,
        Problem::DivideByZero
        | Problem::SqrtNegative
        | Problem::NotANumber
        | Problem::Infinity
        | Problem::DimensionMismatch
        | Problem::StructureMismatch => ValidationErrorKind::InvalidInput,
        _ => ValidationErrorKind::Geometry,
    }
}

/// Preserve storage refusal across required predicate boundaries. Composite
/// decisions without a specific refinement remain ordinary undecided results.
const fn predicate_error_kind(
    refinement: Option<hyperlimit::PredicateRefinement>,
) -> ValidationErrorKind {
    match refinement {
        Some(hyperlimit::PredicateRefinement {
            needed: hyperlimit::RefinementNeed::StorageUnavailable,
            ..
        }) => ValidationErrorKind::ResourceUnavailable,
        _ => ValidationErrorKind::Undecided,
    }
}

/// Preserve Hypertri's distinction between invalid rings or simplex shapes, undecided predicates,
/// unsupported triangulations, count limits, reservation failures and failure to find an ear.
const fn triangulation_error_kind(source: &hypertri::Error) -> ValidationErrorKind {
    match source {
        hypertri::Error::EarcutCounterOverflow
        | hypertri::Error::CollinearLineCountOverflow => {
            ValidationErrorKind::ResourceExhausted
        },
        hypertri::Error::ReservationFailed { .. } => ValidationErrorKind::ResourceUnavailable,
        hypertri::Error::Scalar(problem) => scalar_error_kind(*problem),
        hypertri::Error::PredicateUndecided { refinement, .. } => {
            predicate_error_kind(*refinement)
        },
        hypertri::Error::InvalidInput { .. }
        | hypertri::Error::InvalidRingIndex(_)
        | hypertri::Error::InvalidSimplex(_) => ValidationErrorKind::InvalidInput,
        hypertri::Error::UnsupportedFeature { .. } => ValidationErrorKind::Unsupported,
        hypertri::Error::NoEarFound => ValidationErrorKind::Geometry,
    }
}

/// Retain typed kernel failures through a contextual exact operation. Other invalid
/// curve states use the enclosing adapter's existing invalid-state category.
const fn exact_curve_error_kind(
    source: &ExactCurveError,
    invalid: ValidationErrorKind,
) -> ValidationErrorKind {
    match source {
        ExactCurveError::Blocked(blocker) => uncertainty_reason_kind(blocker.reason()),
        ExactCurveError::Invalid {
            cause: CurveError::UncertainSimilarityTransform { reason },
            ..
        } => uncertainty_reason_kind(*reason),
        ExactCurveError::Invalid {
            cause: CurveError::StorageUnavailable,
            ..
        } => ValidationErrorKind::ResourceUnavailable,
        ExactCurveError::Invalid {
            cause: CurveError::Scalar(problem),
            ..
        } => scalar_error_kind(*problem),
        ExactCurveError::Invalid {
            cause: CurveError::Triangulation(source),
            ..
        } => triangulation_error_kind(source),
        ExactCurveError::Invalid {
            cause: CurveError::FieldInvariant(_),
            ..
        } => ValidationErrorKind::Geometry,
        ExactCurveError::Invalid { .. } => invalid,
    }
}

/// Classify a lower-level curve diagnostic for the modeling boundary.
/// Projection and similarity blockers keep their reason category. Ambiguous connection/bulge and
/// policy incompatibility are undecided. Typed scalar causes keep their own
/// category. Text-only scalar and topology diagnostics use the geometry category.
const fn curve_error_kind(source: &CurveError) -> ValidationErrorKind {
    match source {
        CurveError::StorageUnavailable => ValidationErrorKind::ResourceUnavailable,
        CurveError::UncertainFiniteCurveProjection { reason }
        | CurveError::UncertainSimilarityTransform { reason } => {
            uncertainty_reason_kind(*reason)
        },
        CurveError::UnsupportedFiniteCurveProjection { .. } => {
            ValidationErrorKind::Unsupported
        },
        CurveError::IncompatiblePredicatePolicy
        | CurveError::AmbiguousBulge
        | CurveError::AmbiguousCurveStringConnection => ValidationErrorKind::Undecided,
        CurveError::UnsupportedNurbsInterpolationDivision { .. } => {
            ValidationErrorKind::Unsupported
        },
        CurveError::Scalar(problem) => scalar_error_kind(*problem),
        CurveError::Triangulation(source) => triangulation_error_kind(source),
        CurveError::Topology(_) | CurveError::Real(_) | CurveError::FieldInvariant(_) => {
            ValidationErrorKind::Geometry
        },
        _ => ValidationErrorKind::InvalidInput,
    }
}

impl ValidationError {
    /// Return the binding-facing category by inspecting the retained diagnostic.
    ///
    /// Expression wrappers recurse into their source. Other wrappers use explicit
    /// variant mappings and fallbacks; no geometric validation or retry occurs.
    /// Scalar and topology failures can share a category. Resource exhaustion
    /// includes both capacity overflow and cancellation. Preserve the error
    /// itself when deciding whether to retry, change inputs or report missing support.
    ///
    /// A checked buffer reservation failure maps to `ResourceUnavailable`,
    /// including a field predicate requesting unavailable storage. Direct and
    /// sampled field evaluations share the native scalar classification.
    /// This method cannot recover from an abort in an infallible allocation.
    pub const fn kind(&self) -> ValidationErrorKind {
        match self {
            Self::Expression { source, .. } => source.kind(),
            Self::Mesh(error)
            | Self::Gpu(hypermesh::GpuMeshError::BufferStorage(error))
            | Self::SurfaceNets(hypermesh::SurfaceNetsError::BufferStorage(error)) => {
                match error {
                    hypermesh::HypermeshError::Triangulation(source) => {
                        triangulation_error_kind(source)
                    },
                    hypermesh::HypermeshError::Scalar {
                        source: problem, ..
                    }
                    | hypermesh::HypermeshError::TriangulationScalar(problem)
                    | hypermesh::HypermeshError::SegmentPlaneScalar(problem)
                    | hypermesh::HypermeshError::ProjectiveScalar(problem)
                    | hypermesh::HypermeshError::SectionEdgeScalar {
                        source: problem, ..
                    } => scalar_error_kind(*problem),
                    hypermesh::HypermeshError::PredicateUndecided { refinement, .. }
                    | hypermesh::HypermeshError::ConvexHullPredicate { refinement, .. } => {
                        predicate_error_kind(*refinement)
                    },
                    hypermesh::HypermeshError::UnknownClassification => {
                        ValidationErrorKind::Undecided
                    },
                    hypermesh::HypermeshError::ReservationFailed { .. } => {
                        ValidationErrorKind::ResourceUnavailable
                    },
                    hypermesh::HypermeshError::CapacityOverflow { .. }
                    | hypermesh::HypermeshError::ResourceLimitExceeded { .. }
                    | hypermesh::HypermeshError::OperationCancelled { .. }
                    | hypermesh::HypermeshError::WindingOverflow => {
                        ValidationErrorKind::ResourceExhausted
                    },
                    hypermesh::HypermeshError::PointAtInfinity
                    | hypermesh::HypermeshError::UnboundedProjectiveTriangle { .. }
                    | hypermesh::HypermeshError::UnboundedBooleanOutput { .. } => {
                        ValidationErrorKind::Unbounded
                    },
                    hypermesh::HypermeshError::OpenOutput { .. }
                    | hypermesh::HypermeshError::SurfaceArrangementFailed { .. } => {
                        ValidationErrorKind::Geometry
                    },
                    _ => ValidationErrorKind::InvalidInput,
                }
            },
            Self::Gpu(error) => match error {
                hypermesh::GpuMeshError::TriangleNormalUndecided { .. }
                | hypermesh::GpuMeshError::TriangleNormalFailed {
                    source:
                        hyperreal::Problem::UnknownZero | hyperreal::Problem::UnknownCertificate,
                    ..
                } => ValidationErrorKind::Undecided,
                hypermesh::GpuMeshError::VertexCountExceededU32
                | hypermesh::GpuMeshError::AttributeProjectionCancelled { .. }
                | hypermesh::GpuMeshError::TriangleNormalFailed {
                    source: hyperreal::Problem::Exhausted | hyperreal::Problem::Cancelled,
                    ..
                } => ValidationErrorKind::ResourceExhausted,
                hypermesh::GpuMeshError::TriangleNormalFailed { .. }
                | hypermesh::GpuMeshError::AttributeApproximationFailed { .. } => {
                    ValidationErrorKind::Geometry
                },
                _ => ValidationErrorKind::InvalidInput,
            },
            Self::MassProperties(error) => match error {
                hyperphysics::PhysicsError::UndecidedDensity { .. }
                | hyperphysics::PhysicsError::UnknownSignedVolume { .. } => {
                    ValidationErrorKind::Undecided
                },
                hyperphysics::PhysicsError::TriangleIndexOutOfBounds
                | hyperphysics::PhysicsError::EmptyTriangleMesh
                | hyperphysics::PhysicsError::NonPositiveDensity
                | hyperphysics::PhysicsError::ZeroVolume => ValidationErrorKind::InvalidInput,
                hyperphysics::PhysicsError::MassPropertyDivision(problem) => {
                    scalar_error_kind(*problem)
                },
                _ => ValidationErrorKind::Geometry,
            },
            Self::Curve(source) => curve_error_kind(source),
            #[cfg(feature = "truetype-text")]
            Self::MissingFontGlyph { .. } => ValidationErrorKind::Unsupported,
            #[cfg(feature = "hershey-text")]
            Self::HersheyText(source) => match source {
                hypercurve::hershey::TextError::UndecidedSize { .. } => {
                    ValidationErrorKind::Undecided
                },
                hypercurve::hershey::TextError::ZeroSize => ValidationErrorKind::InvalidInput,
                hypercurve::hershey::TextError::Curve(source) => curve_error_kind(source),
                hypercurve::hershey::TextError::Font(source) => match source {
                    hypercurve::hershey::HersheyError::NoSuchGlyph(_)
                    | hypercurve::hershey::HersheyError::NoSuchGlyphIndex(_) => {
                        ValidationErrorKind::Unsupported
                    },
                    hypercurve::hershey::HersheyError::InvalidGlyph(_) => {
                        ValidationErrorKind::InvalidInput
                    },
                    hypercurve::hershey::HersheyError::CapacityOverflow => {
                        ValidationErrorKind::ResourceExhausted
                    },
                    hypercurve::hershey::HersheyError::AllocationFailed { .. } => {
                        ValidationErrorKind::ResourceUnavailable
                    },
                },
            },
            Self::Triangulation(source) => triangulation_error_kind(source),
            Self::MarchingSquares(source) => match source {
                hypercurve::MarchingSquaresError::GridTooSmall { .. }
                | hypercurve::MarchingSquaresError::SampleCountMismatch { .. }
                | hypercurve::MarchingSquaresError::AxisNotIncreasing { .. }
                | hypercurve::MarchingSquaresError::BoundaryNotExterior { .. } => {
                    ValidationErrorKind::InvalidInput
                },
                hypercurve::MarchingSquaresError::CapacityOverflow => {
                    ValidationErrorKind::ResourceExhausted
                },
                hypercurve::MarchingSquaresError::AllocationFailed { .. } => {
                    ValidationErrorKind::ResourceUnavailable
                },
                hypercurve::MarchingSquaresError::PredicateUndecided { .. } => {
                    ValidationErrorKind::Undecided
                },
                hypercurve::MarchingSquaresError::Scalar(problem) => {
                    scalar_error_kind(*problem)
                },
                hypercurve::MarchingSquaresError::Region(source) => {
                    exact_curve_error_kind(source, ValidationErrorKind::Geometry)
                },
                _ => ValidationErrorKind::Geometry,
            },
            #[cfg(any(feature = "sdf", feature = "metaballs"))]
            Self::SdfSample { source, .. } | Self::SdfEvaluation(source) => match source {
                hypersdf::SdfEvaluationError::InvalidDomain { .. } => {
                    ValidationErrorKind::InvalidInput
                },
                hypersdf::SdfEvaluationError::Undecided { needed, stage, .. } => {
                    predicate_error_kind(Some(hyperlimit::PredicateRefinement {
                        needed: *needed,
                        stage: *stage,
                    }))
                },
                hypersdf::SdfEvaluationError::Scalar { source, .. } => {
                    scalar_error_kind(*source)
                },
                _ => ValidationErrorKind::Geometry,
            },
            Self::PolynomialTopology(error) => match error {
                hypercurve::BivariateTopologyError::StorageUnavailable => {
                    ValidationErrorKind::ResourceUnavailable
                },
                hypercurve::BivariateTopologyError::InvalidDomain
                | hypercurve::BivariateTopologyError::ParameterOutsideDomain
                | hypercurve::BivariateTopologyError::ZeroPolynomial => {
                    ValidationErrorKind::InvalidInput
                },
                hypercurve::BivariateTopologyError::UnsupportedCoefficient
                | hypercurve::BivariateTopologyError::VerticalComponent => {
                    ValidationErrorKind::Unsupported
                },
                hypercurve::BivariateTopologyError::DegreeLimit
                | hypercurve::BivariateTopologyError::RefinementLimit
                | hypercurve::BivariateTopologyError::BudgetExhausted => {
                    ValidationErrorKind::ResourceExhausted
                },
                hypercurve::BivariateTopologyError::Undecided => {
                    ValidationErrorKind::Undecided
                },
            },
            Self::Scalar(problem) => scalar_error_kind(*problem),
            Self::ExactCurve(source) => {
                exact_curve_error_kind(source, ValidationErrorKind::InvalidInput)
            },
            Self::SurfaceNets(error) => match error {
                hypermesh::SurfaceNetsError::EdgeInterpolation { source, .. } => {
                    scalar_error_kind(*source)
                },
                hypermesh::SurfaceNetsError::UnknownSampleSign { .. }
                | hypermesh::SurfaceNetsError::PredicateUndecided { .. } => {
                    ValidationErrorKind::Undecided
                },
                hypermesh::SurfaceNetsError::SampleCountOverflow { .. } => {
                    ValidationErrorKind::ResourceExhausted
                },
                hypermesh::SurfaceNetsError::GridTooSmall { .. }
                | hypermesh::SurfaceNetsError::SampleCountMismatch { .. } => {
                    ValidationErrorKind::InvalidInput
                },
                _ => ValidationErrorKind::Geometry,
            },
            Self::UnsupportedPrimitive { .. } | Self::UnsupportedTransform { .. } => {
                ValidationErrorKind::Unsupported
            },
            Self::UnboundedTransform { .. } => ValidationErrorKind::Unbounded,
            Self::InvalidNumber(_) => ValidationErrorKind::InvalidInput,
            Self::PredicateUndecided { refinement, .. } => predicate_error_kind(*refinement),
            Self::ApproximateOutcome => ValidationErrorKind::Undecided,
            #[cfg(feature = "attributed")]
            Self::AttributeAlignment(_) => ValidationErrorKind::InvalidInput,
            Self::CapacityOverflow => ValidationErrorKind::ResourceExhausted,
            Self::AllocationFailed { .. } => ValidationErrorKind::ResourceUnavailable,
            #[cfg(feature = "image-io")]
            Self::OpenRasterBoundary { .. } | Self::DegenerateRasterContour => {
                ValidationErrorKind::Geometry
            },
            Self::Geometry(_)
            | Self::DegenerateOutputTriangle { .. }
            | Self::ScalarInvariant { .. } => ValidationErrorKind::Geometry,
            _ => ValidationErrorKind::InvalidInput,
        }
    }
}
