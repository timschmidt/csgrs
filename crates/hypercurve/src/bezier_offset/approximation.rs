//! Polynomial approximations of exact analytic parallels: Blend2D and
//! Levien-style candidates, the conservative same-parameter verifier, and
//! the certificates it publishes. A verified distance bound concerns the
//! correspondence at matching parameters. Filled-region topology has its own
//! admission checks. Provisional callers must retain their certainty receipt.

use super::*;
use crate::storage::{require_slots, workspace};

/// Blend2D quadratic parallel candidate with an exact radial-excursion bound.
///
/// At each endpoint a nonzero signed distance selects the left or right normal
/// and its absolute value gives the displacement length. Over the unit interval,
/// `radial_error_bound` bounds the excess of `|candidate(t) - source(t)|` over
/// that absolute distance. Certification of the approximation to the analytic
/// parallel uses [`BezierParallel2::verify_polynomial_candidate`].
#[derive(Clone, Debug, PartialEq)]
pub struct Blend2dQuadraticOffsetCandidate2 {
    /// Polynomial with displaced endpoints and a middle control on the sum of the two endpoint
    /// normals. Zero displacement returns the original quadratic.
    pub(super) curve: QuadraticBezier2,
    /// Upper bound on the excess radial displacement beyond the requested absolute distance.
    pub(super) radial_error_bound: Real,
    /// Endpoint tangent dot product divided by the two lengths for a nonzero offset. The
    /// identity construction stores one without evaluating either tangent.
    pub(super) tangent_cosine: Real,
    /// Signed distance in the source’s left-normal convention.
    pub(super) distance: Real,
}

impl Blend2dQuadraticOffsetCandidate2 {
    /// Returns the exact-scalar quadratic candidate.
    pub const fn curve(&self) -> &QuadraticBezier2 {
        &self.curve
    }

    /// Returns the Blend2D radial-excursion error bound.
    pub const fn radial_error_bound(&self) -> &Real {
        &self.radial_error_bound
    }

    /// Returns the endpoint tangent cosine used by the offset construction.
    /// At zero distance the identity construction stores one, including when
    /// an endpoint tangent vanishes.
    pub const fn tangent_cosine(&self) -> &Real {
        &self.tangent_cosine
    }

    /// Returns the signed left-offset distance.
    pub const fn distance(&self) -> &Real {
        &self.distance
    }
}

/// Deterministic two-quadratic reduction of one cubic Bezier span.
#[derive(Clone, Debug, PartialEq)]
pub struct Blend2dCubicQuadraticReduction2 {
    /// Quadratic on a local unit interval corresponding to the first half of the cubic.
    pub(super) first: QuadraticBezier2,
    /// Quadratic on a local unit interval corresponding to the second half of the cubic.
    pub(super) second: QuadraticBezier2,
    /// Norm of the cubic’s third control difference divided by 54, bounding the positional
    /// error on either half.
    pub(super) same_parameter_error_bound: Real,
}

/// Endpoint-tangent cubic candidate in the style of Levien's offset fitter.
///
/// The candidate always interpolates both exact parallel endpoints and tangent
/// directions. When the endpoint tangents are independent and the solved arms
/// are positive, their two scalar lengths additionally interpolate the exact
/// parallel midpoint. Acceptance still comes exclusively from the conservative
/// verifier; this construction is an optimization, not a certificate.
#[derive(Clone, Debug, PartialEq)]
pub struct LevienCubicOffsetCandidate2 {
    /// Cubic joining both exact parallel endpoints with controls on the endpoint tangent lines.
    pub(super) curve: CubicBezier2,
    /// True when the independent-tangent solve found two positive arms. False selects the
    /// Hermite fallback, which makes no midpoint claim.
    pub(super) matched_midpoint: bool,
    /// Signed left-normal distance of the parallel used to construct the candidate.
    pub(super) distance: Real,
}

impl LevienCubicOffsetCandidate2 {
    /// Returns the cubic fitting candidate.
    pub const fn curve(&self) -> &CubicBezier2 {
        &self.curve
    }

    /// Returns whether positive tangent-arm solving also matched the exact midpoint.
    pub const fn matched_midpoint(&self) -> bool {
        self.matched_midpoint
    }

    /// Returns the signed left-offset distance.
    pub const fn distance(&self) -> &Real {
        &self.distance
    }
}

/// Polynomial Bézier submitted for verification against a source parallel.
/// A successful check returns a [certificate](CertifiedBezierParallelApproximation2).
#[derive(Clone, Debug, PartialEq)]
pub enum BezierParallelApproximationCurve2 {
    /// Quadratic candidate.
    Quadratic(
        /// Polynomial control net in its local unit parameter.
        QuadraticBezier2,
    ),
    /// Cubic candidate.
    Cubic(
        /// Polynomial control net in its local unit parameter.
        CubicBezier2,
    ),
}

/// Options for conservative same-parameter parallel verification.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierParallelVerificationOptions {
    /// Positive upper limit on Euclidean distance between source parallel and candidate at
    /// matching parameters.
    pub(super) max_error: Real,
    /// Maximum subdivision depth, counted from zero at the original span. Candidate
    /// construction and verification each use this limit.
    pub(super) max_depth: usize,
}

impl BezierParallelVerificationOptions {
    /// Require a positive Euclidean tolerance and a nonzero subdivision depth.
    /// A nonpositive tolerance or zero depth is invalid. An unresolved sign
    /// blocks construction. Depth limits each subdivision tree independently.
    /// Both trees use a fallible work list with at most one waiting right
    /// sibling per level. A depth limit bounds neither total scalar work
    /// nor bytes retained by the controls. A complete tree can have
    /// `2^max_depth` leaves.
    pub fn try_new(max_error: Real, max_depth: usize) -> crate::ExactCurveResult<Self> {
        Self::try_new_with_policy(max_error, max_depth, &crate::policy::principal_context())
    }

    /// Admit the bound with the caller’s predicate policy, including STRICT during replay.
    pub(crate) fn try_new_with_policy(
        max_error: Real,
        max_depth: usize,
        policy: &CurveContext,
    ) -> crate::ExactCurveResult<Self> {
        let operation = CurveOperation2::Construction;
        let invalid = || {
            ExactCurveError::invalid_unattributed(operation, CurveError::InvalidBezierOffsetOptions)
        };
        if max_depth == 0 {
            return Err(invalid());
        }
        match real_sign(&max_error, policy) {
            Some(RealSign::Positive) => {}
            Some(RealSign::Negative | RealSign::Zero) => return Err(invalid()),
            None => {
                let reason = if hypersolve::work_budget::exhaustion().is_some() {
                    UncertaintyReason::BudgetExhausted
                } else {
                    UncertaintyReason::RealSign
                };
                return Err(ExactCurveError::blocked_unattributed(operation, reason));
            }
        }
        Ok(Self {
            max_error,
            max_depth,
        })
    }

    /// Returns the requested same-parameter Euclidean error bound.
    pub const fn max_error(&self) -> &Real {
        &self.max_error
    }

    /// Returns the maximum number of bisections on a branch, starting
    /// at depth zero. The verifier can accept a leaf at this depth.
    pub const fn max_depth(&self) -> usize {
        self.max_depth
    }
}

/// A same-parameter bound for one polynomial and the parallel supplied
/// to the verifier. Keep the source and the evaluation certainty with
/// this result. The certificate stores neither the source controls nor
/// the proof tree. It makes no claim about winding or simplicity.
#[derive(Clone, Debug, PartialEq)]
pub struct CertifiedBezierParallelApproximation2 {
    /// Candidate whose local unit parameter was used for the error proof.
    pub(super) curve: BezierParallelApproximationCurve2,
    /// Requested tolerance met on every accepted leaf. It can exceed the actual error.
    pub(super) error_bound: Real,
    /// Number of intervals covering the candidate in the successful proof, including a single
    /// unsplit interval.
    pub(super) leaf_count: usize,
    /// Largest number of successive dyadic bisections in the verification tree.
    pub(super) maximum_depth: usize,
    /// Signed left-normal displacement against which this candidate was checked.
    pub(super) distance: Real,
}

/// One source-parameter span and its certified polynomial parallel approximation.
#[derive(Clone, Debug, PartialEq)]
pub struct CertifiedBezierParallelSpan2 {
    /// Beginning of the inclusive interval in the original source parameter.
    pub(super) source_start: Real,
    /// End of the inclusive interval in the original source parameter.
    pub(super) source_end: Real,
    /// Verification result in the local unit chart of this source interval.
    pub(super) approximation: CertifiedBezierParallelApproximation2,
}

impl CertifiedBezierParallelSpan2 {
    /// Returns the inclusive source parameter at the beginning of this span.
    pub const fn source_start(&self) -> &Real {
        &self.source_start
    }

    /// Returns the inclusive source parameter at the end of this span.
    pub const fn source_end(&self) -> &Real {
        &self.source_end
    }

    /// Returns the certified polynomial approximation for this span.
    pub const fn approximation(&self) -> &CertifiedBezierParallelApproximation2 {
        &self.approximation
    }
}

/// Connected sequence of certified polynomial approximations to one exact parallel.
#[derive(Clone, Debug, PartialEq)]
pub struct CertifiedBezierParallelPath2 {
    /// Ordered polynomial pieces with their respective intervals in the original chart.
    pub(super) spans: Vec<CertifiedBezierParallelSpan2>,
    /// Requested bound shared by all span certificates.
    pub(super) error_bound: Real,
    /// Deepest subdivision used to choose a candidate, independently of the depth needed to
    /// verify it.
    pub(super) construction_maximum_depth: usize,
    /// Sum of accepted verification leaves over the returned spans.
    pub(super) verification_leaf_count: usize,
}

/// Certified primitive-parallel image of an ordered top-level curve path.
///
/// Zero displacement preserves the original path and earlier receipts.
/// At nonzero distance each output carries a receipt for its immediate
/// source. Native lines, arcs and recognized Pythagorean hodographs use
/// exact images. Fitted spans carry a same-parameter Euclidean bound.
/// The bound describes this displacement only. It provides no guarantee
/// about self-intersections, winding or error accumulated in prior edits.
#[derive(Clone, Debug)]
pub struct CertifiedCurvePathParallel2 {
    /// Connected exact primitives and fitted polynomials in traversal order, with applicable
    /// per-curve fidelity receipts.
    pub(super) path: CurvePath2,
    /// Per-span upper bound recorded for the path. A proved identity offset records zero.
    pub(super) max_parallel_error: Real,
    /// Number of input path elements, including elements replaced by multiple output spans.
    pub(super) source_curve_count: usize,
    /// Length of the connected output curve sequence.
    pub(super) output_curve_count: usize,
    /// Input elements handled by identity, exact primitive offset or exact PH construction.
    pub(super) exact_source_curve_count: usize,
    /// Input polynomial curves replaced by independently verified candidate spans.
    pub(super) approximated_source_curve_count: usize,
    /// Total accepted leaves for fitted pieces. Exact native pieces add zero.
    pub(super) verification_leaf_count: usize,
}

impl CertifiedCurvePathParallel2 {
    /// Returns the exact/native and certified-polynomial parallel path.
    pub const fn path(&self) -> &CurvePath2 {
        &self.path
    }

    /// Returns the per-span parallel Hausdorff bound. For nonzero distance
    /// this is the requested tolerance, including when every span stayed exact.
    pub const fn max_parallel_error(&self) -> &Real {
        &self.max_parallel_error
    }

    /// Returns the number of authored source curves.
    pub const fn source_curve_count(&self) -> usize {
        self.source_curve_count
    }

    /// Returns the number of exact and fitted output curves.
    pub const fn output_curve_count(&self) -> usize {
        self.output_curve_count
    }

    /// Returns the number of source curves whose parallel stayed exact.
    pub const fn exact_source_curve_count(&self) -> usize {
        self.exact_source_curve_count
    }

    /// Returns the number of source curves replaced by verified polynomial spans.
    pub const fn approximated_source_curve_count(&self) -> usize {
        self.approximated_source_curve_count
    }

    /// Returns the aggregate verifier leaf count for all fitted spans.
    pub const fn verification_leaf_count(&self) -> usize {
        self.verification_leaf_count
    }

    /// Consumes the certificate and returns its connected path.
    pub fn into_path(self) -> CurvePath2 {
        self.path
    }
}

impl CertifiedBezierParallelPath2 {
    /// Certify the identity map over the entire source interval in one leaf.
    /// The caller has proved that the signed displacement is zero.
    /// Even this identity certificate requires one available span slot.
    pub(super) fn from_unchanged_source(
        curve: BezierParallelApproximationCurve2,
        distance: Real,
        options: &BezierParallelVerificationOptions,
    ) -> Classification<Self> {
        if hypersolve::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        let approximation = CertifiedBezierParallelApproximation2 {
            curve,
            error_bound: options.max_error.clone(),
            leaf_count: 1,
            maximum_depth: 0,
            distance,
        };
        Classification::Decided(Self {
            spans: decided!(crate::storage::singleton(CertifiedBezierParallelSpan2 {
                source_start: Real::zero(),
                source_end: Real::one(),
                approximation,
            })),
            error_bound: options.max_error.clone(),
            construction_maximum_depth: 0,
            verification_leaf_count: 1,
        })
    }

    /// Returns the ordered certified source spans.
    pub fn spans(&self) -> &[CertifiedBezierParallelSpan2] {
        &self.spans
    }

    /// Returns the requested bound proved independently for every span.
    pub const fn error_bound(&self) -> &Real {
        &self.error_bound
    }

    /// Returns the deepest candidate-generation subdivision.
    pub const fn construction_maximum_depth(&self) -> usize {
        self.construction_maximum_depth
    }

    /// Returns the aggregate verifier leaf count across all spans.
    pub const fn verification_leaf_count(&self) -> usize {
        self.verification_leaf_count
    }
}

impl CertifiedBezierParallelApproximation2 {
    /// Returns the certified polynomial Bezier candidate.
    pub const fn curve(&self) -> &BezierParallelApproximationCurve2 {
        &self.curve
    }

    /// Returns the proven same-parameter Euclidean bound.
    ///
    /// This is also a conservative Hausdorff bound because the shared
    /// parameter supplies a continuous correspondence in both directions.
    pub const fn error_bound(&self) -> &Real {
        &self.error_bound
    }

    /// Returns the number of accepted verification leaves.
    pub const fn leaf_count(&self) -> usize {
        self.leaf_count
    }

    /// Returns the deepest exact bisection used by verification.
    pub const fn maximum_depth(&self) -> usize {
        self.maximum_depth
    }

    /// Returns the signed left-offset distance.
    pub const fn distance(&self) -> &Real {
        &self.distance
    }
}

impl Blend2dCubicQuadraticReduction2 {
    /// Returns the quadratic covering source parameters `[0, 1/2]`.
    pub const fn first(&self) -> &QuadraticBezier2 {
        &self.first
    }

    /// Returns the quadratic covering source parameters `[1/2, 1]`.
    pub const fn second(&self) -> &QuadraticBezier2 {
        &self.second
    }

    /// Returns the exact same-parameter Euclidean error bound for either half.
    pub const fn same_parameter_error_bound(&self) -> &Real {
        &self.same_parameter_error_bound
    }
}

impl From<QuadraticBezier2> for BezierParallelApproximationCurve2 {
    /// Wrap the degree-2 polynomial without changing its controls or parameter.
    fn from(value: QuadraticBezier2) -> Self {
        Self::Quadratic(value)
    }
}

impl From<CubicBezier2> for BezierParallelApproximationCurve2 {
    /// Wrap the degree-3 polynomial without changing its controls or parameter.
    fn from(value: CubicBezier2) -> Self {
        Self::Cubic(value)
    }
}

/// Source or candidate polynomial in the local unit chart of a verifier cell. Splitting both
/// nodes at the same parameter transports the correspondence.
#[derive(Clone)]
pub(super) enum PolynomialBezierNode2 {
    /// Three controls with a linear first derivative.
    Quadratic(
        /// Polynomial control net in its local unit parameter.
        QuadraticBezier2,
    ),
    /// Four controls with a quadratic first derivative.
    Cubic(
        /// Polynomial control net in its local unit parameter.
        CubicBezier2,
    ),
}

impl PolynomialBezierNode2 {
    /// Clone the candidate into the initial verification cell while retaining it for
    /// publication on success.
    pub(super) fn from_candidate(candidate: &BezierParallelApproximationCurve2) -> Self {
        match candidate {
            BezierParallelApproximationCurve2::Quadratic(curve) => Self::Quadratic(curve.clone()),
            BezierParallelApproximationCurve2::Cubic(curve) => Self::Cubic(curve.clone()),
        }
    }

    /// Evaluate at the local midpoint and propagate work or point storage refusal.
    pub(super) fn point_at_half(&self) -> CurveResult<Point2> {
        let half = (Real::one() / Real::from(2_i8)).expect("division by two is exact");
        match self {
            Self::Quadratic(curve) => curve.point_at(half),
            Self::Cubic(curve) => curve.point_at(half),
        }
    }

    /// Return the two exact de Casteljau halves in increasing parameter order. Each child uses
    /// a new unit chart. Failed control storage or line restriction yields no pair to verify.
    pub(super) fn split_half(&self) -> CurveResult<(Self, Self)> {
        let half = (Real::one() / Real::from(2_i8))?;
        Ok(match self {
            Self::Quadratic(curve) => {
                let (left, right) = curve.split_at_exact(half)?;
                (Self::Quadratic(left), Self::Quadratic(right))
            }
            Self::Cubic(curve) => {
                let (left, right) = curve.split_at_exact(half)?;
                (Self::Cubic(left), Self::Cubic(right))
            }
        })
    }

    /// Scale adjacent control differences by the local degree. Borrow
    /// the point references and reserve the entire derivative row before
    /// computing its first vector.
    fn derivative_controls(&self) -> Classification<Vec<(Real, Real)>> {
        let controls: &[&Point2] = match self {
            Self::Quadratic(curve) => &curve.control_points(),
            Self::Cubic(curve) => &curve.control_points(),
        };
        let degree = Real::from((controls.len() - 1) as u64);
        let mut row = decided!(workspace(controls.len() - 1));
        for pair in controls.windows(2) {
            let delta = pair[1].delta_from(pair[0]);
            row.push((&degree * delta.0, &degree * delta.1));
        }
        Classification::Decided(row)
    }

    /// Differentiate in the same unit chart. A quadratic has one
    /// acceleration control and a cubic has two. A refused row cannot
    /// supply a zero acceleration bound.
    fn second_derivative_controls(&self) -> Classification<Vec<(Real, Real)>> {
        let derivative = decided!(self.derivative_controls());
        let degree = derivative.len() - 1;
        let scale = Real::from(degree as u64);
        let mut row = decided!(workspace(degree));
        for pair in derivative.windows(2) {
            row.push((
                &scale * (&pair[1].0 - &pair[0].0),
                &scale * (&pair[1].1 - &pair[0].1),
            ));
        }
        Classification::Decided(row)
    }

    /// Evaluate the retained parallel at the local midpoint. Propagate undefined normals,
    /// predicate uncertainty and construction errors.
    pub(super) fn exact_parallel_midpoint(
        &self,
        distance: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Point2>> {
        let source = match self {
            Self::Quadratic(curve) => curve.parallel_left(distance.clone())?,
            Self::Cubic(curve) => curve.parallel_left(distance.clone())?,
        };
        let half = (Real::one() / Real::from(2_i8))?;
        source.point_at_with_policy(&half, policy)
    }
}

/// Preserve an exact leaf count across verification cells, fitted spans
/// and path components. A count outside the receipt's storage width is
/// unrepresentable even when each individual proof completed.
pub(super) fn combined_leaf_count(previous: usize, additional: usize) -> Classification<usize> {
    match previous.checked_add(additional) {
        Some(total) => crate::policy::decided_after_work(total),
        None => Classification::Uncertain(UncertaintyReason::StorageUnavailable),
    }
}

/// Accumulates verification work across a single depth-first candidate proof.
#[derive(Default)]
pub(super) struct ParallelVerificationTrace {
    /// Accepted cells so far. Only a completely verified tree publishes the count.
    pub(super) leaf_count: usize,
    /// Deepest cell visited, with zero denoting the whole unit interval.
    pub(super) maximum_depth: usize,
    /// Set when the depth limit prevents a needed split. Callers use it to distinguish this
    /// case from earlier predicate failures.
    pub(super) depth_limit_reached: bool,
}

/// Visit the dyadic cells of a fit or verification in source order.
/// The visitor returns no children for an accepted leaf. For a split,
/// keep only the right child pending while visiting the left. The caller
/// permits a split only below its depth limit. A refused reservation or
/// interrupted visit discards all pending siblings before returning.
pub(super) fn visit_parallel_cells<T>(
    mut cell: T,
    mut depth: usize,
    mut visit: impl FnMut(T, usize) -> CurveResult<Classification<Option<(T, T)>>>,
) -> CurveResult<Classification<()>> {
    let mut pending = Vec::new();
    loop {
        match decided!(
            crate::policy::classify_result_with_work(|| visit(cell, depth))?,
            Ok
        ) {
            Some((left, right)) => {
                depth += 1;
                decided!(crate::storage::push(&mut pending, (right, depth)), Ok);
                cell = left;
            }
            None => match pending.pop() {
                Some(next) => (cell, depth) = next,
                None => return Ok(Classification::Decided(())),
            },
        }
    }
}

/// Verify corresponding source and candidate cells. Both halves use
/// the same local parameter. Count a leaf only after its entire bound
/// succeeds, and stop at the first unresolved cell.
pub(super) fn verify_parallel_node(
    source: PolynomialBezierNode2,
    candidate: PolynomialBezierNode2,
    distance: Option<&Real>,
    options: &BezierParallelVerificationOptions,
    policy: &CurveContext,
    depth: usize,
    trace: &mut ParallelVerificationTrace,
) -> CurveResult<Classification<()>> {
    visit_parallel_cells((source, candidate), depth, |(source, candidate), depth| {
        if decided!(
            verify_parallel_cell(&source, &candidate, distance, options, policy, depth, trace)?,
            Ok
        ) {
            return Ok(Classification::Decided(None));
        }
        let (source_left, source_right) = source.split_half()?;
        let (candidate_left, candidate_right) = candidate.split_half()?;
        Ok(Classification::Decided(Some((
            (source_left, candidate_left),
            (source_right, candidate_right),
        ))))
    })
}

/// Bound the matching-parameter error by the midpoint error plus half
/// the derivative bound on this unit chart. A proved zero displacement
/// needs no normal. Otherwise a positive speed bound is required.
/// True accepts this cell. False requests a split and is returned only
/// below the limit. At the limit, record a needed split for SVG replay.
fn verify_parallel_cell(
    source: &PolynomialBezierNode2,
    candidate: &PolynomialBezierNode2,
    distance: Option<&Real>,
    options: &BezierParallelVerificationOptions,
    policy: &CurveContext,
    depth: usize,
    trace: &mut ParallelVerificationTrace,
) -> CurveResult<Classification<bool>> {
    trace.maximum_depth = trace.maximum_depth.max(depth);
    let exact_midpoint = match distance {
        Some(distance) => decided!(source.exact_parallel_midpoint(distance, policy)?, Ok),
        None => source.point_at_half()?,
    };
    let candidate_midpoint = candidate.point_at_half()?;
    let midpoint_error = exact_midpoint
        .distance_squared(&candidate_midpoint)
        .sqrt()?;
    let source_derivatives = decided!(source.derivative_controls(), Ok);
    let error_derivative_upper = if let Some(distance) = distance {
        let source_accelerations = decided!(source.second_derivative_controls(), Ok);
        let candidate_derivatives = decided!(candidate.derivative_controls(), Ok);
        let minimum_source_speed = match derivative_hull_minimum_speed(&source_derivatives, policy)?
        {
            Classification::Decided(Some(speed)) => speed,
            Classification::Decided(None) => {
                if depth >= options.max_depth {
                    trace.depth_limit_reached = true;
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                return Ok(Classification::Decided(false));
            }
            Classification::Uncertain(reason) => {
                if reason.is_resource_failure() {
                    return Ok(Classification::Uncertain(reason));
                }
                if depth >= options.max_depth {
                    trace.depth_limit_reached = true;
                    return Ok(Classification::Uncertain(reason));
                }
                return Ok(Classification::Decided(false));
            }
        };
        let source_acceleration_upper = vector_control_norm_sum(&source_accelerations)?;
        let difference = derivative_difference_bound(source_derivatives, candidate_derivatives)?;
        let normal_derivative_upper = (source_acceleration_upper / minimum_source_speed)?;
        difference + distance.abs() * normal_derivative_upper
    } else {
        derivative_difference_bound(
            source_derivatives,
            decided!(candidate.derivative_controls(), Ok),
        )?
    };
    let leaf_error_upper = midpoint_error + (error_derivative_upper / Real::from(2_i8))?;
    match compare_reals(&leaf_error_upper, &options.max_error, policy) {
        Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal) => {
            trace.leaf_count = decided!(combined_leaf_count(trace.leaf_count, 1), Ok);
            Ok(Classification::Decided(true))
        }
        Some(std::cmp::Ordering::Greater) if depth < options.max_depth => {
            Ok(Classification::Decided(false))
        }
        Some(std::cmp::Ordering::Greater) => {
            trace.depth_limit_reached = true;
            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
        }
        None => Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
    }
}

/// Sum Euclidean lengths of vector controls. Nonnegative Bernstein weights give a conservative
/// norm bound over the unit interval. An empty sum is zero.
pub(super) fn vector_control_norm_sum(controls: &[(Real, Real)]) -> CurveResult<Real> {
    let mut sum = Real::zero();
    for (x, y) in controls {
        sum = &sum + (x * x + y * y).sqrt()?;
    }
    Ok(sum)
}

/// Match the two nonempty derivative nets by degree elevation.
/// Reuse the source row for the source-minus-candidate coefficients
/// before summing their norms. Only the lower degree needs a new row.
fn derivative_difference_bound(
    first: Vec<(Real, Real)>,
    second: Vec<(Real, Real)>,
) -> CurveResult<Real> {
    let target_len = first.len().max(second.len());
    let mut first = elevate_vector_bernstein(first, target_len)?;
    let second = elevate_vector_bernstein(second, target_len)?;
    for (a, b) in first.iter_mut().zip(second) {
        *a = (&a.0 - b.0, &a.1 - b.1);
    }
    vector_control_norm_sum(&first)
}

/// Elevate a nonempty vector control net to the requested control
/// count, preserving endpoints and parameterization. Keep the old net
/// for a matching count. Refused growth stops the proof.
fn elevate_vector_bernstein(
    mut elevated: Vec<(Real, Real)>,
    target_len: usize,
) -> CurveResult<Vec<(Real, Real)>> {
    while elevated.len() < target_len {
        let next_degree = elevated.len();
        let mut next = require_slots(workspace(next_degree + 1))?;
        next.push(elevated[0].clone());
        for index in 1..next_degree {
            let left_weight = (Real::from(index as u64) / Real::from(next_degree as u64))?;
            let right_weight = Real::one() - &left_weight;
            next.push((
                &elevated[index - 1].0 * &left_weight + &elevated[index].0 * &right_weight,
                &elevated[index - 1].1 * &left_weight + &elevated[index].1 * &right_weight,
            ));
        }
        next.push(elevated[next_degree - 1].clone());
        elevated = next;
    }
    Ok(elevated)
}

/// Compute the distance from the origin to the axis-aligned control box as a lower bound on
/// speed. An empty net or a box containing the origin supplies no positive bound. Ordering and
/// sign tests can remain unresolved.
pub(super) fn derivative_hull_minimum_speed(
    controls: &[(Real, Real)],
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Real>>> {
    if controls.is_empty() {
        return Ok(Classification::Decided(None));
    }
    let (minimum_x, maximum_x) = decided!(
        coordinate_extrema(controls.iter().map(|control| &control.0), policy)?,
        Ok
    );
    let (minimum_y, maximum_y) = decided!(
        coordinate_extrema(controls.iter().map(|control| &control.1), policy)?,
        Ok
    );
    let minimum_abs_x = decided!(
        interval_minimum_absolute(&minimum_x, &maximum_x, policy),
        Ok
    );
    let minimum_abs_y = decided!(
        interval_minimum_absolute(&minimum_y, &maximum_y, policy),
        Ok
    );
    let lower_squared = &minimum_abs_x * &minimum_abs_x + &minimum_abs_y * &minimum_abs_y;
    match real_sign(&lower_squared, policy) {
        Some(RealSign::Positive) => Ok(Classification::Decided(Some(lower_squared.sqrt()?))),
        Some(RealSign::Zero) => Ok(Classification::Decided(None)),
        Some(RealSign::Negative) => Err(CurveError::Topology(
            "derivative hull lower squared speed was certified negative".to_owned(),
        )),
        None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
}

/// Find the least and greatest control coordinate under the supplied policy. An empty iterator
/// is an internal topology error. A missing comparison yields ordering uncertainty.
pub(super) fn coordinate_extrema<'a>(
    mut values: impl Iterator<Item = &'a Real>,
    policy: &CurveContext,
) -> CurveResult<Classification<(Real, Real)>> {
    let first = values
        .next()
        .ok_or_else(|| CurveError::Topology("empty derivative control hull".to_owned()))?;
    let mut minimum = first.clone();
    let mut maximum = first.clone();
    for value in values {
        match compare_reals(value, &minimum, policy) {
            Some(std::cmp::Ordering::Less) => minimum = value.clone(),
            Some(_) => {}
            None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
        }
        match compare_reals(value, &maximum, policy) {
            Some(std::cmp::Ordering::Greater) => maximum = value.clone(),
            Some(_) => {}
            None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
        }
    }
    Ok(Classification::Decided((minimum, maximum)))
}

/// Distance from zero to an ordered closed scalar interval. Return zero when its endpoints
/// straddle zero and propagate an undecided endpoint sign.
pub(super) fn interval_minimum_absolute(
    minimum: &Real,
    maximum: &Real,
    policy: &CurveContext,
) -> Classification<Real> {
    match (real_sign(minimum, policy), real_sign(maximum, policy)) {
        (Some(RealSign::Positive), Some(_)) => Classification::Decided(minimum.clone()),
        (Some(_), Some(RealSign::Negative)) => Classification::Decided(maximum.abs()),
        (Some(_), Some(_)) => Classification::Decided(Real::zero()),
        _ => Classification::Uncertain(UncertaintyReason::RealSign),
    }
}
