//! Exact parallel construction: hodograph offsets, singularities and spans.

#[cfg(test)]
/// Resource denial, retry and evidence transfer through verified offsets.
mod tests;

use super::*;
use crate::curve::{
    ParallelFidelityConstruction2, ParallelFidelityReceipt2, ParallelFidelitySource2,
};
use crate::policy::{decided_after_work, optional_predicate};
use crate::storage::reserve_for_append;
use triomphe::Arc as Shared;

/// Exact rational parallel certified from a homogeneous Pythagorean hodograph.
#[derive(Clone, Debug, PartialEq)]
pub struct CertifiedPythagoreanHodographOffset2 {
    /// Homogeneous Bézier net materialized for the signed offset on the unit source chart.
    pub(in crate::bezier_offset) curve: RationalBezier2,
    /// Root-free polynomial square root of H·H, oriented positively on the original unit chart.
    pub(in crate::bezier_offset) speed_polynomial: Arc<BezierParameterPolynomial>,
    /// Degree of the original Bernstein net before materializing the parallel.
    pub(in crate::bezier_offset) source_degree: usize,
    /// Signed displacement along the unit left normal of the source.
    pub(in crate::bezier_offset) distance: Real,
}

/// Exact rational image selected by one regular analytic-parallel range.
///
/// `support_line` is only an infinite-support certificate for a line-valued
/// branch. The rational curve retains its original global parameterization
/// and may retrace or extend beyond that finite witness segment.
#[derive(Debug)]
pub(crate) struct BezierParallelRationalComponent2 {
    /// Parameterized rational support to be consumed on the selected regular range.
    pub(in crate::bezier_offset) curve: RationalBezier2,
    /// Optional segment supplying the infinite supporting line for incidence predicates.
    pub(in crate::bezier_offset) support_line: Option<LineSeg2>,
    /// Selected source domain for this orientation of the normal.
    pub(in crate::bezier_offset) regular_range: CurveParameterRange2,
}

impl BezierParallelRationalComponent2 {
    /// Borrow the rational support. The caller must apply the selected range when clipping
    /// contacts.
    pub(crate) const fn curve(&self) -> &RationalBezier2 {
        &self.curve
    }

    /// Borrow the optional line witness without restricting the rational image to its finite
    /// endpoints.
    pub(crate) const fn support_line(&self) -> Option<&LineSeg2> {
        self.support_line.as_ref()
    }

    /// Borrow the range on which this component and its normal sheet were selected.
    pub(crate) const fn regular_range(&self) -> &CurveParameterRange2 {
        &self.regular_range
    }
}

impl CertifiedPythagoreanHodographOffset2 {
    /// Returns the exact rational Bezier carrying the parallel image.
    pub const fn curve(&self) -> &RationalBezier2 {
        &self.curve
    }

    /// Returns `sigma`, where the homogeneous tangent numerator satisfies `H dot H = sigma^2`.
    pub fn speed_polynomial(&self) -> &[Real] {
        self.speed_polynomial.coefficients()
    }

    /// Returns the homogeneous source degree.
    pub const fn source_degree(&self) -> usize {
        self.source_degree
    }

    /// Returns the homogeneous degree of the exact rational parallel.
    pub fn rational_degree(&self) -> usize {
        self.curve.degree()
    }

    /// Returns the signed left-offset distance.
    pub const fn distance(&self) -> &Real {
        &self.distance
    }
}

/// Exact singularity evidence for a retained Bezier parallel.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierParallelSingularityAnalysis2 {
    /// Closed finite source range on which poles were excluded and roots classified.
    pub(in crate::bezier_offset) range: CurveParameterRange2,
    /// Isolated roots of the source tangent numerator’s squared norm on the range.
    pub(in crate::bezier_offset) source_singularities: Vec<BezierParameter2>,
    /// Roots on the selected normal sheet where a regular source gives a stationary parallel.
    pub(in crate::bezier_offset) parallel_cusps: Vec<BezierParameter2>,
    /// Degree of H·H after polynomial normalization. For rational sources the physical squared
    /// speed also has a denominator W⁴.
    pub(in crate::bezier_offset) source_speed_squared_degree: usize,
    /// Degree of the nonzero squared cusp equation, including degree zero. Absent for zero
    /// distance and for a certified cusp-free opposite sheet when the squared equation vanishes
    /// identically.
    pub(in crate::bezier_offset) parallel_cusp_polynomial_degree: Option<usize>,
}

impl BezierParallelSingularityAnalysis2 {
    /// Returns the closed exact range covered by this analysis.
    pub const fn range(&self) -> &CurveParameterRange2 {
        &self.range
    }

    /// Returns every isolated parameter where the source derivative vanishes.
    pub fn source_singularities(&self) -> &[BezierParameter2] {
        &self.source_singularities
    }

    /// Returns every isolated regular-source parameter where the parallel derivative vanishes.
    pub fn parallel_cusps(&self) -> &[BezierParameter2] {
        &self.parallel_cusps
    }

    /// Partitions this exact range into increasing cells with regular interiors. Singular
    /// endpoints stay in their original authority; consumers choose the
    /// appropriate one-sided frame. Merge the ordered source and cusp roots,
    /// using one cut for equal events. Refuse unavailable storage for the
    /// maximum cell count before emitting a range. An unordered or exterior
    /// event is a topology error and denied work invalidates the partition.
    pub(crate) fn regular_subranges(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<CurveParameterRange2>>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        let [lower, upper] = decided!(self.range.ordered_endpoints(policy)?, Ok);
        let mut sources = self.source_singularities.iter().peekable();
        let mut cusps = self.parallel_cusps.iter().peekable();
        let mut start = lower.clone();
        let capacity = sources.len().saturating_add(cusps.len()).saturating_add(1);
        let mut ranges = decided!(crate::storage::workspace(capacity), Ok);
        loop {
            let boundary = match (sources.peek(), cusps.peek()) {
                (Some(source), Some(cusp)) => {
                    match source.cmp_by_refinement_with_policy(cusp, policy)? {
                        Classification::Decided(std::cmp::Ordering::Less) => sources.next(),
                        Classification::Decided(std::cmp::Ordering::Greater) => cusps.next(),
                        Classification::Decided(std::cmp::Ordering::Equal) => {
                            cusps.next();
                            sources.next()
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                (Some(_), None) => sources.next(),
                (None, Some(_)) => cusps.next(),
                (None, None) => break,
            };
            let boundary = CurveParameter2::from(boundary.unwrap().clone());
            match boundary.cmp_by_refinement(&start, policy)? {
                Classification::Decided(std::cmp::Ordering::Equal) => continue,
                Classification::Decided(std::cmp::Ordering::Greater) => {}
                Classification::Decided(std::cmp::Ordering::Less) => {
                    return Err(CurveError::Topology(
                        "parallel singularities are not ordered inside their range".into(),
                    ));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            match boundary.cmp_by_refinement(upper, policy)? {
                Classification::Decided(std::cmp::Ordering::Equal) => break,
                Classification::Decided(std::cmp::Ordering::Less) => {}
                Classification::Decided(std::cmp::Ordering::Greater) => {
                    return Err(CurveError::Topology(
                        "parallel singularity lies outside its range".into(),
                    ));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            ranges.push(CurveParameterRange2::new_validated(start, boundary.clone()));
            start = boundary;
        }
        ranges.push(CurveParameterRange2::new_validated(start, upper.clone()));
        Ok(crate::policy::decided_after_work(ranges))
    }

    /// Returns whether the source normal is defined over the requested closed range.
    pub fn source_is_regular(&self) -> bool {
        self.source_singularities.is_empty()
    }

    /// Returns whether the parallel is cusp-free on every regular source span in the range.
    pub fn parallel_is_cusp_free(&self) -> bool {
        self.parallel_cusps.is_empty()
    }

    /// Returns the degree of the squared tangent numerator, H·H.
    pub const fn source_speed_squared_degree(&self) -> usize {
        self.source_speed_squared_degree
    }

    /// Returns the degree of the nonzero squared cusp equation when retained.
    /// A nonzero constant equation has degree zero.
    pub const fn parallel_cusp_polynomial_degree(&self) -> Option<usize> {
        self.parallel_cusp_polynomial_degree
    }
}

/// Solves polynomial-quadratic parallel cusps in the canonical scalar tower.
///
/// A quadratic source has affine tangent, quadratic speed squared `S(t)`, and
/// constant signed curvature term `K=d(P'' x P')`.  On a regular source the
/// selected cusp equation is `K + S(t)^(3/2)=0`.  It has no solution for
/// nonnegative `K`; for negative `K` it reduces exactly to the quadratic
/// `S(t)-cuberoot(K^2)=0`.  Solving that equation directly avoids retaining the
/// degree-six polynomial introduced by squaring.  The linear/quadratic formula
/// is itself the exact construction certificate; it does not ask a generic
/// scalar equality predicate to rediscover cancellation in nested radicals.
/// An unresolved coefficient or discriminant sign declines this shortcut.
/// The caller admits candidate parameters to its selected range.
pub(super) fn exact_quadratic_parallel_cusp_candidates(
    speed_squared: &[Real],
    signed_curvature_term: &[Real],
    policy: &CurveContext,
) -> CurveResult<Option<Vec<Real>>> {
    let curvature = polynomial_trim_structural_zeros(signed_curvature_term.to_vec());
    let [curvature] = curvature.as_slice() else {
        return Ok(None);
    };
    match real_sign(curvature, policy) {
        Some(RealSign::Positive | RealSign::Zero) => return Ok(Some(Vec::new())),
        Some(RealSign::Negative) => {}
        None => return Ok(None),
    }
    let target_speed_squared = (curvature * curvature).root_n(3)?;
    let mut equation = speed_squared.to_vec();
    equation[0] = &equation[0] - target_speed_squared;
    let equation = polynomial_trim_structural_zeros(equation);
    let candidates = match equation.as_slice() {
        [constant] => match real_sign(constant, policy) {
            Some(RealSign::Positive | RealSign::Negative) => Vec::new(),
            Some(RealSign::Zero) | None => return Ok(None),
        },
        [constant, linear] => match real_sign(linear, policy) {
            Some(RealSign::Positive | RealSign::Negative) => {
                vec![((-constant.clone()) / linear)?]
            }
            Some(RealSign::Zero) | None => return Ok(None),
        },
        [constant, linear, quadratic] => {
            match real_sign(quadratic, policy) {
                Some(RealSign::Positive | RealSign::Negative) => {}
                Some(RealSign::Zero) | None => return Ok(None),
            }
            let discriminant = linear * linear - Real::from(4_i8) * quadratic * constant;
            match real_sign(&discriminant, policy) {
                Some(RealSign::Negative) => Vec::new(),
                Some(RealSign::Zero) => {
                    vec![((-linear.clone()) / (Real::from(2_i8) * quadratic))?]
                }
                Some(RealSign::Positive) => {
                    let denominator = Real::from(2_i8) * quadratic;
                    let vertex = ((-linear.clone()) / &denominator)?;
                    let delta = (discriminant / (&denominator * &denominator))?.sqrt()?;
                    vec![&vertex - &delta, vertex + delta]
                }
                None => return Ok(None),
            }
        }
        _ => return Ok(None),
    };
    // These represented values carry the selected unsquared cusp identity.
    // The consuming range owns admission; pointwise derivative replay needs
    // the identity without discovering roots on an unrelated interval.
    Ok(Some(candidates))
}

impl QuadraticBezier2 {
    /// Retains this quadratic's exact analytic left parallel.
    /// Refusal of either shared parallel record returns a storage error.
    pub fn parallel_left(&self, distance: Real) -> CurveResult<BezierParallel2> {
        BezierParallel2::from_source(BezierParallelSource2::Quadratic(self.clone()), distance)
    }

    /// Retains this quadratic's exact analytic right parallel.
    /// Negates the distance and propagates storage errors from [`Self::parallel_left`].
    pub fn parallel_right(&self, distance: Real) -> CurveResult<BezierParallel2> {
        self.parallel_left(-distance)
    }

    /// Displace each endpoint by the signed distance along its left unit normal.
    /// The middle control moves along the sum of those normals. At zero distance
    /// the candidate is the original quadratic, including at stationary endpoints.
    ///
    /// A nonzero displacement requires nonvanishing endpoint tangents whose
    /// normals are not opposed. A vanishing length or normal sum blocks the
    /// construction at the boundary. Unresolved sign checks can also block it.
    /// The candidate carries a radial-excursion bound. To bound the error at
    /// matching parameters, use [`BezierParallel2::verify_polynomial_candidate`].
    pub fn blend2d_offset_left_candidate(
        &self,
        distance: Real,
    ) -> crate::ExactCurveResult<Blend2dQuadraticOffsetCandidate2> {
        self.blend2d_offset_left_candidate_with_policy(
            distance,
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid(
                crate::CurveOperation2::Offset,
                crate::CurveFamily2::QuadraticBezier,
                cause,
            )
        })
        .and_then(|value| {
            crate::ExactCurveError::decided_for(
                crate::CurveOperation2::Offset,
                crate::CurveFamily2::QuadraticBezier,
                value,
            )
        })
    }

    /// [`Self::blend2d_offset_left_candidate`] under an explicit predicate policy.
    pub(crate) fn blend2d_offset_left_candidate_with_policy(
        &self,
        distance: Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Blend2dQuadraticOffsetCandidate2>> {
        if real_sign(&distance, policy) == Some(RealSign::Zero) {
            return Ok(Classification::Decided(Blend2dQuadraticOffsetCandidate2 {
                curve: self.clone(),
                radial_error_bound: Real::zero(),
                tangent_cosine: Real::one(),
                distance,
            }));
        }
        let start_delta = self.control().delta_from(self.start());
        let end_delta = self.end().delta_from(self.control());
        let start_length_squared =
            &start_delta.0 * &start_delta.0 + &start_delta.1 * &start_delta.1;
        let end_length_squared = &end_delta.0 * &end_delta.0 + &end_delta.1 * &end_delta.1;
        for length_squared in [&start_length_squared, &end_length_squared] {
            match real_sign(length_squared, policy) {
                Some(RealSign::Positive) => {}
                Some(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Some(RealSign::Negative) => {
                    return Err(CurveError::Topology(
                        "Bezier tangent squared norm was certified negative".to_owned(),
                    ));
                }
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        }
        let start_length = start_length_squared.sqrt()?;
        let end_length = end_length_squared.sqrt()?;
        let start_normal = (
            ((Real::zero() - &start_delta.1) / &start_length)?,
            (start_delta.0.clone() / &start_length)?,
        );
        let end_normal = (
            ((Real::zero() - &end_delta.1) / &end_length)?,
            (end_delta.0.clone() / &end_length)?,
        );
        let normal_sum = (
            &start_normal.0 + &end_normal.0,
            &start_normal.1 + &end_normal.1,
        );
        let normal_sum_squared = &normal_sum.0 * &normal_sum.0 + &normal_sum.1 * &normal_sum.1;
        match real_sign(&normal_sum_squared, policy) {
            Some(RealSign::Positive) => {}
            Some(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Some(RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "summed unit-normal squared norm was certified negative".to_owned(),
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        let tangent_cosine = ((&start_delta.0 * &end_delta.0 + &start_delta.1 * &end_delta.1)
            / (&start_length * &end_length))?;
        let one_plus_cosine = Real::one() + &tangent_cosine;
        match real_sign(&one_plus_cosine, policy) {
            Some(RealSign::Positive) => {}
            Some(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Some(RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "endpoint tangent cosine was certified below -1".to_owned(),
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        let middle_scale = ((&distance * Real::from(2_i8)) / &normal_sum_squared)?;
        let candidate = QuadraticBezier2::new(
            self.start()
                .translated(&distance * &start_normal.0, &distance * &start_normal.1),
            self.control()
                .translated(&middle_scale * &normal_sum.0, &middle_scale * &normal_sum.1),
            self.end()
                .translated(&distance * &end_normal.0, &distance * &end_normal.1),
        );
        let half_secant = ((Real::from(2_i8) / &one_plus_cosine)?).sqrt()?;
        let maximum_radial_distance = ((distance.abs() * (Real::from(3_i8) + &tangent_cosine))
            / Real::from(4_i8))?
            * half_secant;
        let radial_error_bound = maximum_radial_distance - distance.abs();
        Ok(Classification::Decided(Blend2dQuadraticOffsetCandidate2 {
            curve: candidate,
            radial_error_bound,
            tangent_cosine,
            distance,
        }))
    }

    /// Builds the deterministic Blend2D quadratic right-parallel candidate.
    pub fn blend2d_offset_right_candidate(
        &self,
        distance: Real,
    ) -> crate::ExactCurveResult<Blend2dQuadraticOffsetCandidate2> {
        self.blend2d_offset_right_candidate_with_policy(
            distance,
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid(
                crate::CurveOperation2::Offset,
                crate::CurveFamily2::QuadraticBezier,
                cause,
            )
        })
        .and_then(|value| {
            crate::ExactCurveError::decided_for(
                crate::CurveOperation2::Offset,
                crate::CurveFamily2::QuadraticBezier,
                value,
            )
        })
    }

    /// [`Self::blend2d_offset_right_candidate`] under an explicit predicate policy.
    pub(crate) fn blend2d_offset_right_candidate_with_policy(
        &self,
        distance: Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Blend2dQuadraticOffsetCandidate2>> {
        self.blend2d_offset_left_candidate_with_policy(-distance, policy)
    }

    /// Construct and verify Blend2D quadratic spans on the source interval.
    /// A certified zero distance returns the original quadratic in one span.
    /// A geometric decline permits bisection within the depth limit. Denied
    /// work or storage stops construction without returning a prefix.
    pub fn approximate_parallel_blend2d_certified(
        &self,
        distance: Real,
        options: &BezierParallelVerificationOptions,
    ) -> crate::ExactCurveResult<CertifiedBezierParallelPath2> {
        self.approximate_parallel_blend2d_certified_with_policy(
            distance,
            options,
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid(
                crate::CurveOperation2::Offset,
                crate::CurveFamily2::QuadraticBezier,
                cause,
            )
        })
        .and_then(|value| {
            crate::ExactCurveError::decided_for(
                crate::CurveOperation2::Offset,
                crate::CurveFamily2::QuadraticBezier,
                value,
            )
        })
    }

    /// [`Self::approximate_parallel_blend2d_certified`] under an explicit predicate policy.
    pub(crate) fn approximate_parallel_blend2d_certified_with_policy(
        &self,
        distance: Real,
        options: &BezierParallelVerificationOptions,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CertifiedBezierParallelPath2>> {
        if hypersolve::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        if crate::classify::is_zero(&distance, &CurveContext::STRICT) == Some(true) {
            return Ok(CertifiedBezierParallelPath2::from_unchanged_source(
                self.clone().into(),
                distance,
                options,
            ));
        }
        let analysis = decided!(
            self.parallel_left(distance.clone())?
                .singularity_analysis_with_policy(&CurveParameterRange2::unit(), policy)?,
            Ok
        );
        if !analysis.source_is_regular() {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        let mut trace = ParallelPathConstructionTrace::default();
        match construct_quadratic_parallel_spans(
            self.clone(),
            Real::zero(),
            Real::one(),
            &distance,
            options,
            policy,
            0,
            &mut trace,
        )? {
            Classification::Decided(()) => {
                Ok(Classification::Decided(CertifiedBezierParallelPath2 {
                    spans: trace.spans,
                    error_bound: options.max_error.clone(),
                    construction_maximum_depth: trace.maximum_depth,
                    verification_leaf_count: trace.verification_leaf_count,
                }))
            }
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }
}

impl CubicBezier2 {
    /// Retains this cubic's exact analytic left parallel.
    /// Refusal of either shared parallel record returns a storage error.
    pub fn parallel_left(&self, distance: Real) -> CurveResult<BezierParallel2> {
        BezierParallel2::from_source(BezierParallelSource2::Cubic(self.clone()), distance)
    }

    /// Retains this cubic's exact analytic right parallel.
    /// Negates the distance and propagates storage errors from [`Self::parallel_left`].
    pub fn parallel_right(&self, distance: Real) -> CurveResult<BezierParallel2> {
        self.parallel_left(-distance)
    }

    /// Reduces this cubic to two joined quadratics using the Blend2D construction.
    pub fn blend2d_two_quadratic_reduction(&self) -> CurveResult<Blend2dCubicQuadraticReduction2> {
        let one_quarter = (Real::one() / Real::from(4_i8))?;
        let three_quarters = &one_quarter * Real::from(3_i8);
        let one_half = (Real::one() / Real::from(2_i8))?;
        let first_control = Point2::new(
            self.start().x() * &one_quarter + self.control1().x() * &three_quarters,
            self.start().y() * &one_quarter + self.control1().y() * &three_quarters,
        );
        let second_control = Point2::new(
            self.end().x() * &one_quarter + self.control2().x() * &three_quarters,
            self.end().y() * &one_quarter + self.control2().y() * &three_quarters,
        );
        let midpoint = first_control.lerp(&second_control, one_half);
        let third_difference_x = self.start().x() - self.control1().x() * Real::from(3_i8)
            + self.control2().x() * Real::from(3_i8)
            - self.end().x();
        let third_difference_y = self.start().y() - self.control1().y() * Real::from(3_i8)
            + self.control2().y() * Real::from(3_i8)
            - self.end().y();
        let third_difference_norm = (&third_difference_x * &third_difference_x
            + &third_difference_y * &third_difference_y)
            .sqrt()?;
        Ok(Blend2dCubicQuadraticReduction2 {
            first: QuadraticBezier2::new(self.start().clone(), first_control, midpoint.clone()),
            second: QuadraticBezier2::new(midpoint, second_control, self.end().clone()),
            same_parameter_error_bound: (third_difference_norm / Real::from(54_i8))?,
        })
    }

    /// Fit and verify an endpoint-tangent cubic first, then try Blend2D
    /// quadratic candidates on the original cubic’s halves if needed.
    /// A certified zero distance returns the source cubic in one span.
    /// A candidate whose scalar proof runs out of precision can give
    /// way to another fit. Explicit cancellation, denied shared work
    /// or refused span storage stops the whole construction.
    /// Every reduced candidate is verified against the original cubic.
    pub fn approximate_parallel_blend2d_certified(
        &self,
        distance: Real,
        options: &BezierParallelVerificationOptions,
    ) -> crate::ExactCurveResult<CertifiedBezierParallelPath2> {
        self.approximate_parallel_blend2d_certified_with_policy(
            distance,
            options,
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid(
                crate::CurveOperation2::Offset,
                crate::CurveFamily2::CubicBezier,
                cause,
            )
        })
        .and_then(|value| {
            crate::ExactCurveError::decided_for(
                crate::CurveOperation2::Offset,
                crate::CurveFamily2::CubicBezier,
                value,
            )
        })
    }

    /// [`Self::approximate_parallel_blend2d_certified`] under an explicit predicate policy.
    pub(crate) fn approximate_parallel_blend2d_certified_with_policy(
        &self,
        distance: Real,
        options: &BezierParallelVerificationOptions,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CertifiedBezierParallelPath2>> {
        if hypersolve::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        if crate::classify::is_zero(&distance, &CurveContext::STRICT) == Some(true) {
            return Ok(CertifiedBezierParallelPath2::from_unchanged_source(
                self.clone().into(),
                distance,
                options,
            ));
        }
        let analysis = decided!(
            self.parallel_left(distance.clone())?
                .singularity_analysis_with_policy(&CurveParameterRange2::unit(), policy)?,
            Ok
        );
        if !analysis.source_is_regular() {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        let mut trace = ParallelPathConstructionTrace::default();
        match construct_cubic_parallel_spans(
            self.clone(),
            Real::zero(),
            Real::one(),
            &distance,
            options,
            policy,
            0,
            &mut trace,
        )? {
            Classification::Decided(()) => {
                Ok(Classification::Decided(CertifiedBezierParallelPath2 {
                    spans: trace.spans,
                    error_bound: options.max_error.clone(),
                    construction_maximum_depth: trace.maximum_depth,
                    verification_leaf_count: trace.verification_leaf_count,
                }))
            }
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }
}

impl RationalQuadraticBezier2 {
    /// Retain the signed left parallel in the original parameter chart.
    /// Preserve any implicit conic and circle evidence. Refusing space for
    /// controls or weights returns [`CurveError::StorageUnavailable`].
    /// Construction alone does not prove regularity on the whole span.
    /// Refusal of either shared parallel record returns a storage error.
    pub fn parallel_left(&self, distance: Real) -> CurveResult<BezierParallel2> {
        BezierParallel2::from_source(
            BezierParallelSource2::Rational(RationalBezier2::try_from(self)?),
            distance,
        )
    }

    /// Negate the signed distance and use [`Self::parallel_left`], with
    /// the same conic evidence, storage errors and regularity limits.
    pub fn parallel_right(&self, distance: Real) -> CurveResult<BezierParallel2> {
        self.parallel_left(-distance)
    }
}

impl RationalBezier2 {
    /// Retains this arbitrary-degree rational Bezier's exact analytic left parallel.
    /// Refusal of either shared parallel record returns a storage error.
    pub fn parallel_left(&self, distance: Real) -> CurveResult<BezierParallel2> {
        BezierParallel2::from_source(BezierParallelSource2::Rational(self.clone()), distance)
    }

    /// Retains this arbitrary-degree rational Bezier's exact analytic right parallel.
    /// Negates the distance and propagates storage errors from [`Self::parallel_left`].
    pub fn parallel_right(&self, distance: Real) -> CurveResult<BezierParallel2> {
        self.parallel_left(-distance)
    }
}

impl CurvePath2 {
    /// Construct the connected left parallel of an ordered path.
    ///
    /// A zero distance returns the original path with its existing receipts.
    /// For nonzero distances, native lines and arcs stay exact. A
    /// point-ordered chord with two stored coordinate pairs also yields
    /// an exact line. Its receipt retains the directed chord and its point
    /// chart. Chords requiring selected endpoint constructions remain
    /// unsupported here.
    ///
    /// Bézier sources must be regular and the parallel cusp-free. A certified
    /// Pythagorean hodograph yields an exact rational image. Other polynomial
    /// quadratics and cubics may use verified fits within the requested
    /// tolerance. Other rational spans, splines and retained restrictions
    /// have no fitting fallback here.
    ///
    /// Adjacent output endpoints must coincide under strict predicates.
    /// A closed input also requires a closed output under the active policy.
    /// A proved gap returns `Unsupported`. This method adds no corner joins.
    /// Denied work, unavailable output slots or an unrepresentable verifier
    /// count prevent publication of the complete path. Retry the construction
    /// on the original path after restoring resources. A refused shared
    /// construction blocks the path as a whole. Refusing a source selection
    /// or a span receipt reports [`crate::UncertaintyReason::StorageUnavailable`]
    /// for that source family. Scalar arithmetic can allocate separately.
    pub fn approximate_parallel_blend2d_certified(
        &self,
        distance: Real,
        options: &BezierParallelVerificationOptions,
    ) -> crate::ExactCurveResult<CertifiedCurvePathParallel2> {
        self.approximate_parallel_blend2d_certified_with_policy(
            distance,
            options,
            &crate::policy::principal_context(),
        )
        .and_then(|value| crate::ExactCurveError::decided(crate::CurveOperation2::Offset, value))
    }

    /// [`Self::approximate_parallel_blend2d_certified`] under an explicit predicate policy.
    pub(crate) fn approximate_parallel_blend2d_certified_with_policy(
        &self,
        distance: Real,
        options: &BezierParallelVerificationOptions,
        policy: &CurveContext,
    ) -> ExactCurveResult<Classification<CertifiedCurvePathParallel2>> {
        if hypersolve::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        let source_curve_count = self.curves().len();
        if real_sign(&distance, policy) == Some(RealSign::Zero) {
            return Ok(decided_after_work(CertifiedCurvePathParallel2 {
                path: self.clone(),
                max_parallel_error: Real::zero(),
                source_curve_count,
                output_curve_count: source_curve_count,
                exact_source_curve_count: source_curve_count,
                approximated_source_curve_count: 0,
                verification_leaf_count: 0,
            }));
        }
        if real_sign(&distance, policy).is_none() {
            return Ok(crate::policy::classification_after_work(
                Classification::Uncertain(UncertaintyReason::RealSign),
            ));
        }

        let fidelity_construction = crate::storage::share(ParallelFidelityConstruction2 {
            path: self.clone(),
            distance: distance.clone(),
            max_verification_depth: options.max_depth(),
            qualified: std::sync::OnceLock::new(),
        })
        .map_err(|cause| ExactCurveError::invalid_unattributed(CurveOperation2::Offset, cause))?;
        let mut output = Vec::new();
        let mut exact_source_curve_count = 0;
        let mut approximated_source_curve_count = 0;
        let mut verification_leaf_count = 0;
        for (index, source) in self.curves().iter().enumerate() {
            decided!(decided_after_work(()), Ok);
            let fidelity_source = crate::storage::share(ParallelFidelitySource2 {
                construction: fidelity_construction.clone(),
                index,
            })
            .map_err(|cause| parallel_path_error(source, cause))?;
            // Use only the finite endpoints for the displacement. The
            // receipt still names the original curve in the shared path.
            let represented;
            let geometry = if let Some(crate::BezierSplitFragment2::AlgebraicChord(chord)) =
                source.retained_fragment()
            {
                chord
                    .validate_policy(policy)
                    .map_err(|cause| parallel_path_error(source, cause))?;
                decided!(chord.consume_policy(policy), Ok);
                represented = chord.exact_line().map(CurveGeometry2::Line);
                represented.as_ref()
            } else {
                source.geometry()
            };
            match geometry {
                None => return Ok(Classification::Uncertain(UncertaintyReason::Unsupported)),
                Some(CurveGeometry2::Line(line)) => {
                    decided!(
                        append_exact_parallel(
                            &mut output,
                            line.offset_left(distance.clone())
                                .and_then(Curve2::try_from)
                                .map_err(|cause| parallel_path_error(source, cause))?,
                            &fidelity_source,
                        )
                        .map_err(|cause| parallel_path_error(source, cause))?,
                        Ok
                    );
                    exact_source_curve_count += 1;
                }
                Some(CurveGeometry2::CircularArc(arc)) => {
                    let offset = decided!(
                        arc.offset_left_with_policy(distance.clone(), policy)
                            .map_err(|cause| parallel_path_error(source, cause))?,
                        Ok
                    );
                    decided!(
                        append_exact_parallel(
                            &mut output,
                            Curve2::try_from(offset)
                                .map_err(|cause| parallel_path_error(source, cause))?,
                            &fidelity_source,
                        )
                        .map_err(|cause| parallel_path_error(source, cause))?,
                        Ok
                    );
                    exact_source_curve_count += 1;
                }
                Some(CurveGeometry2::QuadraticBezier(curve)) => {
                    match append_polynomial_parallel(
                        curve
                            .parallel_left(distance.clone())
                            .map_err(|cause| parallel_path_error(source, cause))?,
                        || {
                            curve.approximate_parallel_blend2d_certified_with_policy(
                                distance.clone(),
                                options,
                                policy,
                            )
                        },
                        policy,
                        &mut output,
                        &mut verification_leaf_count,
                        &fidelity_source,
                    )
                    .map_err(|cause| parallel_path_error(source, cause))?
                    {
                        Classification::Decided(true) => exact_source_curve_count += 1,
                        Classification::Decided(false) => approximated_source_curve_count += 1,
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                Some(CurveGeometry2::CubicBezier(curve)) => {
                    match append_polynomial_parallel(
                        curve
                            .parallel_left(distance.clone())
                            .map_err(|cause| parallel_path_error(source, cause))?,
                        || {
                            curve.approximate_parallel_blend2d_certified_with_policy(
                                distance.clone(),
                                options,
                                policy,
                            )
                        },
                        policy,
                        &mut output,
                        &mut verification_leaf_count,
                        &fidelity_source,
                    )
                    .map_err(|cause| parallel_path_error(source, cause))?
                    {
                        Classification::Decided(true) => exact_source_curve_count += 1,
                        Classification::Decided(false) => approximated_source_curve_count += 1,
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                Some(CurveGeometry2::RationalQuadraticBezier(curve)) => {
                    match append_exact_rational_parallel(
                        curve
                            .parallel_left(distance.clone())
                            .map_err(|cause| parallel_path_error(source, cause))?,
                        policy,
                        &mut output,
                        &fidelity_source,
                    )
                    .map_err(|cause| parallel_path_error(source, cause))?
                    {
                        Classification::Decided(true) => exact_source_curve_count += 1,
                        Classification::Decided(false) => {
                            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                Some(CurveGeometry2::RationalBezier(curve)) => {
                    match append_exact_rational_parallel(
                        curve
                            .parallel_left(distance.clone())
                            .map_err(|cause| parallel_path_error(source, cause))?,
                        policy,
                        &mut output,
                        &fidelity_source,
                    )
                    .map_err(|cause| parallel_path_error(source, cause))?
                    {
                        Classification::Decided(true) => exact_source_curve_count += 1,
                        Classification::Decided(false) => {
                            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                Some(CurveGeometry2::PolynomialBSpline(_)) | Some(CurveGeometry2::Nurbs(_)) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                }
            }
        }

        decided!(verify_parallel_junctions(&output), Ok);
        let source_closed = self.start().same_point(&self.end(), policy);
        let output_closed = output
            .first()
            .zip(output.last())
            .map_or(Classification::Decided(false), |(first, last)| {
                first.start().same_point(&last.end(), policy)
            });
        decided!(verify_parallel_closure(source_closed, output_closed), Ok);
        let output_curve_count = output.len();
        let path = CurvePath2::try_new(output)?;
        if hypersolve::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        let retained = policy.retained_object_policy();
        fidelity_construction
            .qualified
            .set(retained != retained.strict_counterpart())
            .expect("one publication per construction");
        Ok(Classification::Decided(CertifiedCurvePathParallel2 {
            path,
            max_parallel_error: options.max_error().clone(),
            source_curve_count,
            output_curve_count,
            exact_source_curve_count,
            approximated_source_curve_count,
            verification_leaf_count,
        }))
    }
}

/// Reserve one path slot before attaching the unit-chart receipt.
/// Exact primitives and rational offsets add no verification leaves.
fn append_exact_parallel(
    output: &mut Vec<Curve2>,
    curve: Curve2,
    source: &Shared<ParallelFidelitySource2>,
) -> CurveResult<Classification<()>> {
    decided!(decided_after_work(()), Ok);
    decided!(reserve_for_append(output, 1), Ok);
    output.push(curve.with_parallel_fidelity(ParallelFidelityReceipt2 {
        source: Shared::clone(source),
        source_range: crate::ParamRange::new(Real::zero(), Real::one()),
        metric: crate::CurveParallelFidelityMetric2::ExactImage,
        error_bound: Real::zero(),
        verification_leaf_count: 0,
        #[cfg(feature = "svg")]
        candidate: None,
    })?);
    Ok(Classification::Decided(()))
}

/// Check the entire unit interval before trying the exact rational
/// construction. Return true after appending its image. False means
/// a regular cusp-free input lacks a recognized PH certificate. Only
/// polynomial callers may then try fitting. A refusal blocks both paths.
fn append_exact_rational_parallel(
    parallel: BezierParallel2,
    policy: &CurveContext,
    output: &mut Vec<Curve2>,
    fidelity_source: &Shared<ParallelFidelitySource2>,
) -> CurveResult<Classification<bool>> {
    let singularities = decided!(
        parallel.singularity_analysis_with_policy(&CurveParameterRange2::unit(), policy)?,
        Ok
    );
    if !singularities.source_is_regular() || !singularities.parallel_is_cusp_free() {
        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
    }
    let Some(exact) = decided!(
        parallel.exact_pythagorean_hodograph_offset_with_policy(policy)?,
        Ok
    ) else {
        return Ok(decided_after_work(false));
    };
    Ok(append_exact_parallel(
        output,
        Curve2::try_from(exact.curve().clone())?,
        fidelity_source,
    )?
    .map(|()| true))
}

/// Try exact PH materialization on a regular cusp-free chart first. Otherwise call the fitter
/// and attach its source intervals, bounds and leaf counts. Return true for an exact component
/// and false for verified fitted spans. Check count width and reserve
/// the whole fitted run before changing the output or the leaf total.
pub(super) fn append_polynomial_parallel<F>(
    parallel: BezierParallel2,
    approximate: F,
    policy: &CurveContext,
    output: &mut Vec<Curve2>,
    verification_leaf_count: &mut usize,
    fidelity_source: &Shared<ParallelFidelitySource2>,
) -> CurveResult<Classification<bool>>
where
    F: FnOnce() -> CurveResult<Classification<CertifiedBezierParallelPath2>>,
{
    if decided!(
        append_exact_rational_parallel(parallel, policy, output, fidelity_source)?,
        Ok
    ) {
        return Ok(Classification::Decided(true));
    }
    let fitted = decided!(approximate()?, Ok);
    let total = decided!(
        combined_leaf_count(*verification_leaf_count, fitted.verification_leaf_count()),
        Ok
    );
    decided!(reserve_for_append(output, fitted.spans().len()), Ok);
    for span in fitted.spans() {
        let curve = match span.approximation().curve() {
            BezierParallelApproximationCurve2::Quadratic(curve) => Curve2::try_from(curve.clone())?,
            BezierParallelApproximationCurve2::Cubic(curve) => Curve2::try_from(curve.clone())?,
        };
        output.push(curve.with_parallel_fidelity(ParallelFidelityReceipt2 {
            source: Shared::clone(fidelity_source),
            source_range: crate::ParamRange::new(
                span.source_start().clone(),
                span.source_end().clone(),
            ),
            metric: crate::CurveParallelFidelityMetric2::SameParameterEuclidean,
            error_bound: span.approximation().error_bound().clone(),
            verification_leaf_count: span.approximation().leaf_count(),
            #[cfg(feature = "svg")]
            candidate: None,
        })?);
    }
    *verification_leaf_count = total;
    Ok(Classification::Decided(false))
}

/// Prove each interior junction under strict predicates in traversal
/// order. A proved gap needs a join. An inconclusive equality retains
/// its original reason. Empty and singleton slices have no junctions.
fn verify_parallel_junctions(curves: &[Curve2]) -> Classification<()> {
    for pair in curves.windows(2) {
        if !decided!(
            pair[0]
                .end()
                .same_point(&pair[1].start(), &CurveContext::STRICT)
        ) {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        }
    }
    decided_after_work(())
}

/// Require closure only for a closed input. Both seam comparisons
/// have already run. Work or storage denial on either one must survive
/// even if the input is open and output closure is immaterial.
fn verify_parallel_closure(
    source: Classification<bool>,
    output: Classification<bool>,
) -> Classification<()> {
    if source == Classification::Decided(false) && !output.is_resource_failure() {
        return decided_after_work(());
    }
    let (closed, joined) = decided!(crate::policy::classification_after_work(source.zip(output)));
    if closed && !joined {
        Classification::Uncertain(UncertaintyReason::Unsupported)
    } else {
        Classification::Decided(())
    }
}

/// Attribute a per-element construction error to the offset operation and the original curve
/// family.
pub(super) fn parallel_path_error(source: &Curve2, cause: CurveError) -> ExactCurveError {
    ExactCurveError::invalid(CurveOperation2::Offset, source.family(), cause)
}

/// Convert each coordinate of the Bernstein controls to ascending monomial coefficients,
/// preserving the common parameter. Propagate conversion errors.
pub(super) fn polynomial_control_power_basis(
    controls: &[&Point2],
) -> CurveResult<(Vec<Real>, Vec<Real>)> {
    Ok((
        bernstein_to_power_coefficients(controls.iter().map(|point| point.x().clone()).collect())?,
        bernstein_to_power_coefficients(controls.iter().map(|point| point.y().clone()).collect())?,
    ))
}

/// Admit an interior split. A proved exterior parameter is invalid, either endpoint
/// is a boundary, and an unresolved comparison leaves the split undecided.
pub(super) fn strict_interior_unit_parameter(
    parameter: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    match in_closed_unit_interval(parameter, policy) {
        Some(true) => {}
        Some(false) => return Err(CurveError::InvalidBezierParameter),
        None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
    }
    Ok(
        match (
            compare_reals(parameter, &Real::zero(), policy),
            compare_reals(parameter, &Real::one(), policy),
        ) {
            (Some(std::cmp::Ordering::Greater), Some(std::cmp::Ordering::Less)) => {
                Classification::Decided(())
            }
            (Some(std::cmp::Ordering::Equal), _) | (_, Some(std::cmp::Ordering::Equal)) => {
                Classification::Uncertain(UncertaintyReason::Boundary)
            }
            _ => Classification::Uncertain(UncertaintyReason::Ordering),
        },
    )
}

/// The first nonzero Taylor coefficient determines the exact local sign.
/// Reuse the parameter's existing field/root authority without scalar images
/// or root isolation; an identically zero polynomial stays zero.
pub(super) fn parameter_polynomial_side_sign(
    coefficients: &[Real],
    parameter: &CurveParameter2,
    side: BezierParameterRayDirection2,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    let mut derivative = Cow::Borrowed(coefficients);
    let mut reverse = false;
    while !derivative.is_empty() {
        match parameter.polynomial_sign(&derivative, policy)? {
            Classification::Decided(RealSign::Zero) => {}
            Classification::Decided(sign) => {
                return Ok(Classification::Decided(if reverse {
                    product_sign(sign, RealSign::Negative)
                } else {
                    sign
                }));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        derivative = Cow::Owned(decided!(
            coefficient_storage(polynomial_derivative(&derivative)),
            Ok
        ));
        reverse ^= side == BezierParameterRayDirection2::Decreasing;
    }
    Ok(Classification::Decided(RealSign::Zero))
}

/// At zero source speed the identity offset retains multiplier +1. A nonzero offset
/// has no regular source tangent here and uses the zero marker for side replay.
/// An unresolved sign can still carry an independent proof that the distance is nonzero.
pub(super) fn stationary_parallel_scale(
    distance: &Real,
    distance_sign: Option<RealSign>,
) -> Classification<RealSign> {
    match distance_sign {
        Some(RealSign::Zero) => Classification::Decided(RealSign::Positive),
        Some(_) => Classification::Decided(RealSign::Zero),
        None if distance.zero_status() == ZeroKnowledge::NonZero => {
            Classification::Decided(RealSign::Zero)
        }
        None => crate::policy::classification_after_work(Classification::Uncertain(
            UncertaintyReason::RealSign,
        )),
    }
}

/// On a regular source, sign(1-d*kappa) is sign(S^(3/2)+K).
/// K>=0 needs no squared equation; K<0 reverses sign(K^2-S^3).
pub(super) fn parallel_derivative_scale_from_curvature_sign(
    curvature: Classification<RealSign>,
    norm_sign: impl FnOnce() -> CurveResult<Classification<RealSign>>,
) -> CurveResult<Classification<RealSign>> {
    match curvature {
        Classification::Decided(RealSign::Positive | RealSign::Zero) => {
            Ok(Classification::Decided(RealSign::Positive))
        }
        Classification::Decided(RealSign::Negative) => {
            Ok(norm_sign()?.map(|sign| product_sign(sign, RealSign::Negative)))
        }
        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
    }
}

/// Form Hₓ² + Hᵧ² from the polynomial tangent numerator. For rational sources this is squared
/// speed multiplied by W⁴.
pub(super) fn parallel_speed_squared_polynomial(
    differential: &BezierParallelDifferential2,
) -> Vec<Real> {
    polynomial_add(
        &polynomial_multiply(&differential.tangent_x, &differential.tangent_x),
        &polynomial_multiply(&differential.tangent_y, &differential.tangent_y),
    )
}

/// Form d W² (H′ₓ Hᵧ − H′ᵧ Hₓ), taking W = 1 for polynomial sources. Its sign selects the
/// normal sheet of the squared cusp equation.
pub(super) fn parallel_signed_curvature_polynomial(
    differential: &BezierParallelDifferential2,
    weight: Option<&[Real]>,
    distance: &Real,
) -> Vec<Real> {
    let curvature_cross = polynomial_subtract(
        &polynomial_multiply(&differential.tangent_derivative_x, &differential.tangent_y),
        &polynomial_multiply(&differential.tangent_derivative_y, &differential.tangent_x),
    );
    let curvature_cross = match weight {
        Some(weight) => polynomial_multiply(&polynomial_multiply(weight, weight), &curvature_cross),
        None => curvature_cross,
    };
    polynomial_scale(&curvature_cross, distance)
}

/// Differentiate (X/W,Y/W) in that order, sharing W′. Return the
/// two numerators over W². A zero of W still needs separate domain
/// admission. Refused derivative or product storage drops both rows.
pub(super) fn rational_parametric_tangent_numerator(
    curve: &RationalParametricCurve2,
) -> CurveResult<[Vec<Real>; 2]> {
    let weight_derivative = polynomial_derivative(&curve.weight)?;
    let tangent = |numerator: &[Real]| {
        hypersolve::bivariate_arithmetic::polynomial_product_difference(
            &polynomial_derivative(numerator)?,
            &curve.weight,
            numerator,
            &weight_derivative,
        )
        .ok_or(CurveError::StorageUnavailable)
    };
    Ok([tangent(&curve.x_numerator)?, tangent(&curve.y_numerator)?])
}

/// Remove a nonconstant exact polynomial GCD only when division succeeds in both coordinates.
/// Preserve both rows on an ordinary decline and stop on a resource
/// failure. Callers retain the original denominator guards.
pub(super) fn reduce_exact_rational_parameter_map(
    numerator: Vec<Real>,
    denominator: Vec<Real>,
) -> CurveResult<(Vec<Real>, Vec<Real>)> {
    if let Some(gcd) =
        greatest_common_divisor_univariate_polynomials_exact(&numerator, &denominator)?
        && gcd.len() > 1
        && let (Some(numerator), Some(denominator)) = (
            divide_univariate_polynomial_exact(&numerator, &gcd)?,
            divide_univariate_polynomial_exact(&denominator, &gcd)?,
        )
    {
        return Ok((numerator, denominator));
    }
    Ok((numerator, denominator))
}

/// For an algebraic source parameter, select unit-range roots of yD − N in that fiber. The
/// outer None declines scalar parameters. A decided inner None excludes any unit-range image. A
/// degenerate fiber or ambiguous multiplicity gives uncertainty.
pub(super) fn selected_rational_parameter_image(
    numerator: &[Real],
    denominator: &[Real],
    source: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Option<Classification<Option<BezierParameter2>>>> {
    let BezierParameter2::Algebraic(source) = source else {
        return Ok(None);
    };
    let degree = numerator.len().max(denominator.len());
    let incidence = BivariatePolynomial::new(
        (0..degree)
            .map(|index| {
                vec![
                    -numerator.get(index).cloned().unwrap_or_else(Real::zero),
                    denominator.get(index).cloned().unwrap_or_else(Real::zero),
                ]
            })
            .collect(),
    );
    Ok(Some(
        match selected_fiber_parameters(
            &incidence,
            &BezierParameter2::Algebraic(source.clone()),
            &crate::CurveParameterRange2::unit(),
            policy,
        )? {
            Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(
                mut parameters,
            )) => match parameters.len() {
                0 => Classification::Decided(None),
                1 => Classification::Decided(parameters.pop()),
                _ => Classification::Uncertain(UncertaintyReason::Predicate),
            },
            Classification::Decided(
                BezierAlgebraicFiberProjection2::IdenticallyZero
                | BezierAlgebraicFiberProjection2::Degenerate,
            ) => Classification::Uncertain(UncertaintyReason::Boundary),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        },
    ))
}

/// Private accumulation for a single adaptive polynomial construction. A failed child can leave
/// tentative spans here. The public path is assembled only after every child succeeds.
#[derive(Default)]
pub(super) struct ParallelPathConstructionTrace {
    /// Verified candidates in increasing original source-parameter order.
    pub(in crate::bezier_offset) spans: Vec<CertifiedBezierParallelSpan2>,
    /// Deepest visited generation cell, independently of verifier depth.
    pub(in crate::bezier_offset) maximum_depth: usize,
    /// Sum of the successful per-candidate leaf counts in spans.
    pub(in crate::bezier_offset) verification_leaf_count: usize,
}

impl ParallelPathConstructionTrace {
    /// Commit one verified span and its leaf count together. A blocked
    /// append leaves the accepted prefix intact for the caller to drop.
    fn accept(
        &mut self,
        source_start: Real,
        source_end: Real,
        approximation: CertifiedBezierParallelApproximation2,
    ) -> Classification<()> {
        let total = decided!(combined_leaf_count(
            self.verification_leaf_count,
            approximation.leaf_count()
        ));
        decided!(crate::storage::push(
            &mut self.spans,
            CertifiedBezierParallelSpan2 {
                source_start,
                source_end,
                approximation
            }
        ));
        self.verification_leaf_count = total;
        Classification::Decided(())
    }
}

/// A scalar `Problem::Exhausted` can mean the sign search for this
/// candidate was inconclusive. Permit a fresh, independently verified
/// fit only while the shared work scope remains available. Preserve
/// explicit cancellation, resource refusals and structural errors.
fn optional_cubic_fit<T>(
    attempt: CurveResult<Classification<T>>,
) -> CurveResult<Classification<Option<T>>> {
    match attempt {
        Ok(result) => Ok(optional_predicate(result)),
        Err(error @ CurveError::Scalar(hyperreal::Problem::Cancelled)) => Err(error),
        Err(CurveError::Real(_) | CurveError::Scalar(_)) => Ok(decided_after_work(None)),
        Err(error) => Err(error),
    }
}

#[allow(clippy::too_many_arguments)]
/// Verify the Blend2D candidate on this source cell. If the fit cannot be certified, bisect the
/// source and its original parameter interval, visiting the left child first. A depth cutoff
/// leaves the path unpublished.
pub(super) fn construct_quadratic_parallel_spans(
    source: QuadraticBezier2,
    source_start: Real,
    source_end: Real,
    distance: &Real,
    options: &BezierParallelVerificationOptions,
    policy: &CurveContext,
    depth: usize,
    trace: &mut ParallelPathConstructionTrace,
) -> CurveResult<Classification<()>> {
    trace.maximum_depth = trace.maximum_depth.max(depth);
    if let Some(candidate) = decided!(
        optional_predicate(
            source.blend2d_offset_left_candidate_with_policy(distance.clone(), policy)?
        ),
        Ok
    ) {
        let parallel = source.parallel_left(distance.clone())?;
        if let Some(approximation) = decided!(
            optional_predicate(parallel.verify_polynomial_candidate_with_policy(
                candidate.curve().clone().into(),
                options,
                policy,
            )?),
            Ok
        ) {
            return Ok(trace.accept(source_start, source_end, approximation));
        }
    }
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    if depth >= options.max_depth {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    }
    let half = (Real::one() / Real::from(2_i8))?;
    let midpoint = (&source_start + &source_end) * &half;
    let (left, right) = source.split_at_exact(half)?;
    match construct_quadratic_parallel_spans(
        left,
        source_start,
        midpoint.clone(),
        distance,
        options,
        policy,
        depth + 1,
        trace,
    )? {
        Classification::Decided(()) => {}
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }
    construct_quadratic_parallel_spans(
        right,
        midpoint,
        source_end,
        distance,
        options,
        policy,
        depth + 1,
        trace,
    )
}

#[allow(clippy::too_many_arguments)]
/// Try a verified endpoint-tangent cubic before reducing to two quadratic candidates. Pass each
/// original cubic half to the verifier so reduction error remains part of the measured
/// displacement.
pub(super) fn construct_cubic_parallel_spans(
    source: CubicBezier2,
    source_start: Real,
    source_end: Real,
    distance: &Real,
    options: &BezierParallelVerificationOptions,
    policy: &CurveContext,
    depth: usize,
    trace: &mut ParallelPathConstructionTrace,
) -> CurveResult<Classification<()>> {
    trace.maximum_depth = trace.maximum_depth.max(depth);
    let parallel = source.parallel_left(distance.clone())?;
    if let Some(candidate) = decided!(
        optional_cubic_fit(parallel.levien_cubic_candidate_with_policy(policy))?,
        Ok
    ) && let Some(approximation) = decided!(
        optional_cubic_fit(parallel.verify_polynomial_candidate_with_policy(
            candidate.curve().clone().into(),
            options,
            policy,
        ))?,
        Ok
    ) {
        return Ok(trace.accept(source_start, source_end, approximation));
    }
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    if depth >= options.max_depth {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    }
    let half = (Real::one() / Real::from(2_i8))?;
    let midpoint = (&source_start + &source_end) * &half;
    let (source_left, source_right) = source.split_at_exact(half.clone())?;
    let reduction = source.blend2d_two_quadratic_reduction()?;
    match construct_cubic_reduced_half(
        source_left,
        reduction.first().clone(),
        source_start,
        midpoint.clone(),
        distance,
        options,
        policy,
        depth + 1,
        trace,
    )? {
        Classification::Decided(()) => {}
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }
    construct_cubic_reduced_half(
        source_right,
        reduction.second().clone(),
        midpoint,
        source_end,
        distance,
        options,
        policy,
        depth + 1,
        trace,
    )
}

#[allow(clippy::too_many_arguments)]
/// Fit the reduced quadratic on this half but certify the candidate against the original
/// cubic’s parallel. Fall back to another cubic construction step if depth permits.
pub(super) fn construct_cubic_reduced_half(
    source: CubicBezier2,
    reduced: QuadraticBezier2,
    source_start: Real,
    source_end: Real,
    distance: &Real,
    options: &BezierParallelVerificationOptions,
    policy: &CurveContext,
    depth: usize,
    trace: &mut ParallelPathConstructionTrace,
) -> CurveResult<Classification<()>> {
    trace.maximum_depth = trace.maximum_depth.max(depth);
    if let Some(candidate) = decided!(
        optional_cubic_fit(
            reduced.blend2d_offset_left_candidate_with_policy(distance.clone(), policy)
        )?,
        Ok
    ) {
        let parallel = source.parallel_left(distance.clone())?;
        if let Some(approximation) = decided!(
            optional_cubic_fit(parallel.verify_polynomial_candidate_with_policy(
                candidate.curve().clone().into(),
                options,
                policy,
            ))?,
            Ok
        ) {
            return Ok(trace.accept(source_start, source_end, approximation));
        }
    }
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    if depth >= options.max_depth {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    }
    construct_cubic_parallel_spans(
        source,
        source_start,
        source_end,
        distance,
        options,
        policy,
        depth,
        trace,
    )
}

/// Builds the squared image equation for
/// `z = translated/weight + frame/sqrt(speed_squared)`.
///
/// The positive radical sheet is deliberately not encoded by squaring; the
/// caller selects it later with exact convergent bounds from the retained
/// analytic point.
pub(super) fn polynomial_unit_frame_coordinate_relation(
    translated: &[Real],
    weight: &[Real],
    frame: &[Real],
    speed_squared: &[Real],
) -> BivariatePolynomial {
    let weight_squared = polynomial_multiply(weight, weight);
    let constant = polynomial_subtract(
        &polynomial_multiply(&polynomial_multiply(translated, translated), speed_squared),
        &polynomial_multiply(&weight_squared, &polynomial_multiply(frame, frame)),
    );
    let linear = polynomial_scale(
        &polynomial_multiply(&polynomial_multiply(weight, translated), speed_squared),
        &Real::from(-2_i8),
    );
    let quadratic = polynomial_multiply(&weight_squared, speed_squared);
    let coefficients = [constant, linear, quadratic];
    let source_count = coefficients.iter().map(Vec::len).max().unwrap_or(1);
    BivariatePolynomial::new(
        (0..source_count)
            .map(|source_power| {
                coefficients
                    .iter()
                    .map(|coefficient| {
                        coefficient
                            .get(source_power)
                            .cloned()
                            .unwrap_or_else(Real::zero)
                    })
                    .collect()
            })
            .collect(),
    )
}

/// Certifies an oriented PH speed on the requested finite domain. Complete
/// source fields retain their unit certificate across distances; primitive
/// regular fields carry their own range proof. Uncertainty is not absence.
pub(super) fn certify_ph_speed_on_range(
    tangent_x: &[Real],
    tangent_y: &[Real],
    orientation_parameter: &Real,
    range: &CurveParameterRange2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Arc<BezierParameterPolynomial>>>> {
    let speed_squared = polynomial_add(
        &polynomial_multiply(tangent_x, tangent_x),
        &polynomial_multiply(tangent_y, tangent_y),
    );
    let mut speed = match polynomial_square_root(&speed_squared, policy)? {
        Classification::Decided(Some(speed)) => speed,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let speed_at_orientation = Real::eval_poly(&speed, orientation_parameter);
    match real_sign(&speed_at_orientation, policy) {
        Some(RealSign::Positive) => {}
        Some(RealSign::Negative) => {
            speed = polynomial_scale(&speed, &Real::from(-1_i8));
        }
        Some(RealSign::Zero) => return Ok(Classification::Decided(None)),
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
    let speed_polynomial = match polynomial_from_coefficients(speed, policy)? {
        Classification::Decided(Some(polynomial)) => polynomial,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let speed_roots = decided!(
        CurveParameterDomain2::new(range, None).finite_roots(&speed_polynomial, policy)?,
        Ok
    );
    if !speed_roots.is_empty() {
        return Ok(Classification::Decided(None));
    }
    Ok(Classification::Decided(Some(Arc::new(speed_polynomial))))
}

/// Normalize ascending coefficients under the supplied policy. Represent the invalid zero
/// polynomial by a decided None and propagate undecided normalization and other errors.
pub(super) fn polynomial_from_coefficients(
    coefficients: Vec<Real>,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParameterPolynomial>>> {
    match BezierParameterPolynomial::try_new_power_basis_with_policy(coefficients, policy) {
        Ok(Classification::Decided(polynomial)) => Ok(Classification::Decided(Some(polynomial))),
        Err(CurveError::InvalidBezierPolynomial) => Ok(Classification::Decided(None)),
        Ok(Classification::Uncertain(reason)) => Ok(Classification::Uncertain(reason)),
        Err(error) => Err(error),
    }
}
