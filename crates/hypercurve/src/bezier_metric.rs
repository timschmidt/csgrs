//! Arc-length enclosures and inverse queries on polynomial Bézier curves.
//!
//! Each subarc is at least as long as its chord. In the Bernstein basis
//! the derivative is a convex combination of the degree-scaled control
//! edges. Integrating the triangle inequality gives the polygon length
//! as an upper bound. Exact de Casteljau subdivision permits summing both
//! bounds over consecutive leaves, including reversals and stationary points.
//!
//! Inversion uses continuity and monotonicity of the accumulated length.
//! A target below an upper estimate alone need never be attained. The
//! returned bracket needs evidence on both sides. Predicate decisions
//! under a provisional policy inherit the enclosing certainty receipt.

use hyperreal::{Problem, Real};
use std::cmp::Ordering;

use crate::classify::{compare_reals, in_closed_unit_interval, is_zero};
use crate::{
    BezierParameterInterval, Classification, CubicBezier2, CurveContext, CurveError, CurveFamily2,
    CurveOperation2, CurveResult, ExactCurveError, ExactCurveResult, Point2, QuadraticBezier2,
    UncertaintyReason,
};

/// Enclosure of distance travelled, counting repeated traversal.
///
/// Endpoints are exact scalar expressions. The true length need not be
/// algebraic, even for rational controls. Keep the surrounding policy
/// receipt when a parameter or branch was chosen provisionally.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierLengthBounds2 {
    /// Sum of endpoint chord lengths over the chosen partition.
    lower: Real,
    /// Sum of control polygon lengths on the same partition.
    upper: Real,
}

/// A closed parameter interval containing a solution of the prefix-length
/// equation under the calling policy. The zero target selects the start
/// even for a constant curve. There is no uniqueness claim.
///
/// Retain the source curve and any [policy receipt](crate::Provisional)
/// for replay. The interval stores neither the curve nor its certainty.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierArcLengthParameterRegion2 {
    /// Requested distance along the original traversal from parameter zero.
    target_length: Real,
    /// Ordered parameter endpoints. Only accumulated length must be monotone.
    parameter_span: BezierParameterInterval,
    /// Enclosure at the right endpoint that establishes sufficient length.
    prefix_bounds_at_span_end: BezierLengthBounds2,
}

impl BezierArcLengthParameterRegion2 {
    /// Store a bracket after the caller has established both inequalities.
    const fn new(
        target_length: Real,
        parameter_span: BezierParameterInterval,
        prefix_bounds_at_span_end: BezierLengthBounds2,
    ) -> Self {
        Self {
            target_length,
            parameter_span,
            prefix_bounds_at_span_end,
        }
    }

    /// Returns the requested arc length.
    pub const fn target_length(&self) -> &Real {
        &self.target_length
    }

    /// Returns the closed parameter span `[start, end]` that contains the
    /// inverse query.
    pub fn parameter_span(&self) -> (&Real, &Real) {
        (self.parameter_span.start(), self.parameter_span.end())
    }

    /// Returns prefix length bounds at the span end parameter.
    ///
    /// Its lower bound reaches or exceeds the target under the query policy.
    /// The left endpoint is established during the search and has no stored
    /// length interval of its own.
    pub const fn prefix_bounds_at_span_end(&self) -> &BezierLengthBounds2 {
        &self.prefix_bounds_at_span_end
    }
}

impl BezierLengthBounds2 {
    /// Store a chord and polygon sum. The caller establishes their order.
    const fn new(lower: Real, upper: Real) -> Self {
        Self { lower, upper }
    }

    /// Returns the chord sum, a lower bound on distance travelled.
    pub const fn lower(&self) -> &Real {
        &self.lower
    }

    /// Returns the control polygon sum, an upper bound on distance travelled.
    pub const fn upper(&self) -> &Real {
        &self.upper
    }

    /// Returns whether the metric interval has zero width as a structural fact.
    ///
    /// A match proves a singleton enclosure. A mismatch can also mean
    /// that equal values have different scalar representations.
    pub fn is_exact(&self) -> bool {
        self.lower == self.upper
    }

    /// Returns the exact interval width `upper - lower`.
    pub fn width(&self) -> Real {
        &self.upper - &self.lower
    }
}

impl QuadraticBezier2 {
    /// Bound the whole quadratic by its chord and two control edges.
    /// Reversals count toward length. Scalar failures propagate. Cancellation
    /// or a previously denied work scope stops the calculation with
    /// `CurveError::Scalar` carrying `Cancelled` or `Exhausted`.
    pub fn length_bounds(&self) -> CurveResult<BezierLengthBounds2> {
        length_bounds_for_controls(&self.control_points())
    }

    /// Sum chord and polygon lengths after `max_depth` exact bisections per path.
    /// Depth zero gives [the original enclosure](Self::length_bounds).
    ///
    /// The leaf count `2^max_depth` must fit `usize` or the scalar sum returns
    /// `CurveError::Scalar` with `OutOfRange`. Each node polls for denied work.
    /// A refused point allocation returns [`CurveError::StorageUnavailable`].
    /// The tree grows exponentially. Neither this index check nor a root
    /// refinement budget bounds scalar expression growth, time or memory.
    pub fn refined_length_bounds(&self, max_depth: usize) -> CurveResult<BezierLengthBounds2> {
        check_metric_work()?;
        let leaves = metric_leaf_count(max_depth).ok_or(Problem::OutOfRange)?;
        refined_length_bounds_for_controls(&self.control_points().map(Clone::clone), leaves)
    }

    /// Bound the prefix from zero through `t` without further bisections.
    /// See [the refined query](Self::refined_prefix_length_bounds) for failures.
    pub fn prefix_length_bounds(&self, t: Real) -> ExactCurveResult<BezierLengthBounds2> {
        self.refined_prefix_length_bounds(t, 0)
    }

    /// Split at `t` in the closed unit interval and bound the left subcurve
    /// at [the requested depth](Self::refined_length_bounds). A proved exterior
    /// value is invalid. Unresolved order, unindexable leaf counts, refused point
    /// storage and denied work block evaluation. Keep the receipt from
    /// [`crate::evaluate_under`] when allowing provisional comparisons.
    pub fn refined_prefix_length_bounds(
        &self,
        t: Real,
        max_depth: usize,
    ) -> ExactCurveResult<BezierLengthBounds2> {
        metric_query(CurveFamily2::QuadraticBezier, |policy| {
            prefix_length_bounds_for_controls(
                &self.control_points().map(Clone::clone),
                t,
                max_depth,
                policy,
            )
        })
    }

    /// Bracket a parameter at the requested distance from the start.
    ///
    /// Zero selects parameter zero. Positive targets use length enclosures
    /// with [`metric_depth` bisections per path](Self::refined_length_bounds).
    /// Equally spaced controls on the directed chord admit direct division.
    /// Otherwise up to `search_depth` midpoint comparisons narrow a closed
    /// span. Overlapping bounds can stop this search early.
    ///
    /// A negative target or one proved too large is invalid. If the
    /// remaining right endpoint cannot prove reachability, `Ordering`
    /// blocks the query. Increasing `metric_depth` can resolve this gap.
    /// Unindexable partitions, refused point storage and denied work
    /// block evaluation, including the constant-speed test. Provisional
    /// decisions require the surrounding [certainty receipt](crate::Provisional).
    pub fn inverse_length_parameter_region(
        &self,
        target_length: Real,
        search_depth: usize,
        metric_depth: usize,
    ) -> ExactCurveResult<BezierArcLengthParameterRegion2> {
        metric_query(CurveFamily2::QuadraticBezier, |policy| {
            inverse_length_parameter_region_for_controls(
                &self.control_points().map(Clone::clone),
                target_length,
                search_depth,
                metric_depth,
                policy,
            )
        })
    }
}

impl CubicBezier2 {
    /// Bound the whole cubic by its chord and three control edges.
    /// Reversals count toward length. Scalar failures propagate. Cancellation
    /// or a previously denied work scope stops the calculation with
    /// `CurveError::Scalar` carrying `Cancelled` or `Exhausted`.
    pub fn length_bounds(&self) -> CurveResult<BezierLengthBounds2> {
        length_bounds_for_controls(&self.control_points())
    }

    /// Sum chord and polygon lengths after `max_depth` exact bisections per path.
    /// Depth zero gives [the original enclosure](Self::length_bounds).
    ///
    /// The leaf count `2^max_depth` must fit `usize` or the scalar sum returns
    /// `CurveError::Scalar` with `OutOfRange`. Each node polls for denied work.
    /// A refused point allocation returns [`CurveError::StorageUnavailable`].
    /// The tree grows exponentially. Neither this index check nor a root
    /// refinement budget bounds scalar expression growth, time or memory.
    pub fn refined_length_bounds(&self, max_depth: usize) -> CurveResult<BezierLengthBounds2> {
        check_metric_work()?;
        let leaves = metric_leaf_count(max_depth).ok_or(Problem::OutOfRange)?;
        refined_length_bounds_for_controls(&self.control_points().map(Clone::clone), leaves)
    }

    /// Bound the prefix from zero through `t` without further bisections.
    /// See [the refined query](Self::refined_prefix_length_bounds) for failures.
    pub fn prefix_length_bounds(&self, t: Real) -> ExactCurveResult<BezierLengthBounds2> {
        self.refined_prefix_length_bounds(t, 0)
    }

    /// Split at `t` in the closed unit interval and bound the left subcurve
    /// at [the requested depth](Self::refined_length_bounds). A proved exterior
    /// value is invalid. Unresolved order, unindexable leaf counts, refused point
    /// storage and denied work block evaluation. Keep the receipt from
    /// [`crate::evaluate_under`] when allowing provisional comparisons.
    pub fn refined_prefix_length_bounds(
        &self,
        t: Real,
        max_depth: usize,
    ) -> ExactCurveResult<BezierLengthBounds2> {
        metric_query(CurveFamily2::CubicBezier, |policy| {
            prefix_length_bounds_for_controls(
                &self.control_points().map(Clone::clone),
                t,
                max_depth,
                policy,
            )
        })
    }

    /// Bracket a parameter at the requested distance from the start.
    ///
    /// Zero selects parameter zero. Positive targets use length enclosures
    /// with [`metric_depth` bisections per path](Self::refined_length_bounds).
    /// Equally spaced controls on the directed chord admit direct division.
    /// Otherwise up to `search_depth` midpoint comparisons narrow a closed
    /// span. Overlapping bounds can stop this search early.
    ///
    /// A negative target or one proved too large is invalid. If the
    /// remaining right endpoint cannot prove reachability, `Ordering`
    /// blocks the query. Increasing `metric_depth` can resolve this gap.
    /// Unindexable partitions, refused point storage and denied work
    /// block evaluation, including the constant-speed test. Provisional
    /// decisions require the surrounding [certainty receipt](crate::Provisional).
    pub fn inverse_length_parameter_region(
        &self,
        target_length: Real,
        search_depth: usize,
        metric_depth: usize,
    ) -> ExactCurveResult<BezierArcLengthParameterRegion2> {
        metric_query(CurveFamily2::CubicBezier, |policy| {
            inverse_length_parameter_region_for_controls(
                &self.control_points().map(Clone::clone),
                target_length,
                search_depth,
                metric_depth,
                policy,
            )
        })
    }
}

/// Attach the family once to a policy-dependent metric query. A shared
/// denial overrides even a scalar error while the outer scope retains
/// the first refusal. An unresolved divisor remains a sign blocker.
fn metric_query<T>(
    family: CurveFamily2,
    query: impl FnOnce(&CurveContext) -> CurveResult<Classification<T>>,
) -> ExactCurveResult<T> {
    let operation = CurveOperation2::Evaluation;
    let result =
        crate::policy::classify_with_work(|| match query(&crate::policy::principal_context()) {
            Ok(value) => value.map(Ok),
            Err(CurveError::Scalar(Problem::UnknownZero)) => {
                Classification::Uncertain(UncertaintyReason::RealSign)
            }
            Err(error) => Classification::Decided(Err(error)),
        });
    ExactCurveError::decided_for(operation, family, result)?
        .map_err(|cause| ExactCurveError::invalid(operation, family, cause))
}

/// Stop scalar summation at a cancelled or otherwise denied work scope.
/// Length subdivision itself consumes no root or promotion units.
fn check_metric_work() -> CurveResult<()> {
    if let Some(denied) = hypersolve::work_budget::exhaustion() {
        return Err(CurveError::Scalar(
            if denied.kind() == crate::WorkKind::Cancellation {
                Problem::Cancelled
            } else {
                Problem::Exhausted
            },
        ));
    }
    Ok(())
}

/// The full binary partition needs one summand per leaf. Check the
/// shift before recursing so even a depth wider than `u32` cannot wrap.
fn metric_leaf_count(depth: usize) -> Option<usize> {
    1usize.checked_shl(u32::try_from(depth).ok()?)
}

/// Bound a nonempty control polygon by its chord and consecutive edges.
/// The input order is traversal order, including repeated vertices.
fn length_bounds_for_controls(controls: &[&Point2]) -> CurveResult<BezierLengthBounds2> {
    check_metric_work()?;
    let lower = distance(controls[0], controls[controls.len() - 1])?;
    let mut upper = Real::zero();
    for edge in controls.windows(2) {
        upper = &upper + distance(edge[0], edge[1])?;
    }
    check_metric_work()?;
    Ok(BezierLengthBounds2::new(lower, upper))
}

/// Construct the nonnegative Euclidean length, propagating scalar failure.
fn distance(first: &Point2, second: &Point2) -> CurveResult<Real> {
    Ok(first.distance_squared(second).sqrt()?)
}

/// Accumulate exactly the requested power-of-two leaf count in traversal
/// order. A failed leaf discards both local sums.
fn refined_length_bounds_for_controls<const N: usize>(
    controls: &[Point2; N],
    leaves: usize,
) -> CurveResult<BezierLengthBounds2> {
    let mut lower = Real::zero();
    let mut upper = Real::zero();
    accumulate_refined_length_bounds(controls, leaves, &mut lower, &mut upper)?;
    check_metric_work()?;
    Ok(BezierLengthBounds2::new(lower, upper))
}

/// Validate the public parameter before splitting. An unindexable
/// partition is a storage restriction, independent of predicate certainty.
fn prefix_length_bounds_for_controls<const N: usize>(
    controls: &[Point2; N],
    t: Real,
    max_depth: usize,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierLengthBounds2>> {
    match in_closed_unit_interval(&t, policy) {
        Some(true) => {}
        Some(false) => return Err(CurveError::InvalidBezierParameter),
        None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
    }
    let Some(leaves) = metric_leaf_count(max_depth) else {
        return Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable,
        ));
    };
    let prefix = prefix_controls_at(controls, t)?;
    refined_length_bounds_for_controls(&prefix, leaves).map(Classification::Decided)
}

/// Maintain a left endpoint whose prefix is at most the target. Each
/// successful move of the right endpoint proves its prefix is sufficient.
/// If it never moves, the total lower bound must establish that inequality.
fn inverse_length_parameter_region_for_controls<const N: usize>(
    controls: &[Point2; N],
    target_length: Real,
    search_depth: usize,
    metric_depth: usize,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierArcLengthParameterRegion2>> {
    match compare_reals(&target_length, &Real::zero(), policy) {
        Some(Ordering::Less) => return Err(CurveError::InvalidBezierArcLengthTarget),
        Some(Ordering::Equal) => {
            let zero_bounds = BezierLengthBounds2::new(Real::zero(), Real::zero());
            let span = match arc_length_span(Real::zero(), Real::zero()) {
                Ok(span) => span,
                Err(reason) => return Ok(Classification::Uncertain(reason)),
            };
            return Ok(Classification::Decided(
                BezierArcLengthParameterRegion2::new(target_length, span, zero_bounds),
            ));
        }
        Some(Ordering::Greater) => {}
        None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
    }

    let Some(leaves) = metric_leaf_count(metric_depth) else {
        return Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable,
        ));
    };
    let total_bounds = refined_length_bounds_for_controls(controls, leaves)?;
    match compare_reals(&target_length, total_bounds.upper(), policy) {
        Some(Ordering::Greater) => return Err(CurveError::InvalidBezierArcLengthTarget),
        Some(Ordering::Less | Ordering::Equal) => {}
        None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
    }

    match exact_linear_parameter_inverse_length_region(controls, target_length.clone(), policy)? {
        Classification::Decided(Some(region)) => return Ok(Classification::Decided(region)),
        Classification::Decided(None) => {}
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }

    let mut low = Real::zero();
    let mut high = Real::one();
    let mut reached = None;
    let two = Real::from(2_i8);
    for _ in 0..search_depth {
        check_metric_work()?;
        let mid = ((&low + &high) / &two)?;
        let mid_bounds = decided!(
            prefix_length_bounds_for_controls(controls, mid.clone(), metric_depth, policy)?,
            Ok
        );
        let lower_cmp = compare_reals(&target_length, mid_bounds.lower(), policy);
        let upper_cmp = compare_reals(&target_length, mid_bounds.upper(), policy);
        match (lower_cmp, upper_cmp) {
            (Some(Ordering::Equal), Some(Ordering::Equal)) => {
                let span = match arc_length_span(mid.clone(), mid) {
                    Ok(span) => span,
                    Err(reason) => return Ok(Classification::Uncertain(reason)),
                };
                return Ok(Classification::Decided(
                    BezierArcLengthParameterRegion2::new(target_length, span, mid_bounds),
                ));
            }
            (Some(Ordering::Less | Ordering::Equal), _) => {
                high = mid;
                reached = Some(mid_bounds);
            }
            (_, Some(Ordering::Greater)) => low = mid,
            (Some(_), Some(_)) => break,
            _ => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
        }
    }

    let high_bounds = match reached {
        Some(bounds) => bounds,
        None => match compare_reals(&target_length, total_bounds.lower(), policy) {
            Some(Ordering::Less | Ordering::Equal) => total_bounds,
            Some(Ordering::Greater) | None => {
                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
            }
        },
    };
    let span = match arc_length_span(low, high) {
        Ok(span) => span,
        Err(reason) => return Ok(Classification::Uncertain(reason)),
    };
    Ok(Classification::Decided(
        BezierArcLengthParameterRegion2::new(target_length, span, high_bounds),
    ))
}

/// For a positive target on an affine parameterization, divide by
/// the chord length. Return `None` only when the shortcut does not apply.
fn exact_linear_parameter_inverse_length_region(
    controls: &[Point2],
    target_length: Real,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierArcLengthParameterRegion2>>> {
    match controls_are_degree_elevated_linear_parameterization(controls, policy) {
        Classification::Decided(true) => {}
        Classification::Decided(false) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }

    let (Some(start), Some(end)) = (controls.first(), controls.last()) else {
        return Ok(Classification::Decided(None));
    };
    let total = distance(start, end)?;
    match compare_reals(&target_length, &total, policy) {
        Some(Ordering::Greater) => return Err(CurveError::InvalidBezierArcLengthTarget),
        Some(Ordering::Less | Ordering::Equal) => {}
        None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
    }
    match compare_reals(&total, &Real::zero(), policy) {
        Some(Ordering::Equal) => return Err(CurveError::InvalidBezierArcLengthTarget),
        Some(Ordering::Greater) => {}
        Some(Ordering::Less) => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
        None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
    }

    let parameter = (target_length.clone() / total)?;
    let bounds = BezierLengthBounds2::new(target_length.clone(), target_length.clone());
    let span = match arc_length_span(parameter.clone(), parameter) {
        Ok(span) => span,
        Err(reason) => return Ok(Classification::Uncertain(reason)),
    };
    Ok(Classification::Decided(Some(
        BezierArcLengthParameterRegion2::new(target_length, span, bounds),
    )))
}

/// Require strict evidence of nondecreasing endpoints even in a
/// provisional query. The span constructor also permits singletons.
fn arc_length_span(start: Real, end: Real) -> Result<BezierParameterInterval, UncertaintyReason> {
    match BezierParameterInterval::try_new_with_policy(start, end, &CurveContext::STRICT) {
        Ok(Classification::Decided(span)) => Ok(span),
        Ok(Classification::Uncertain(reason)) => Err(reason),
        Err(_) => Err(UncertaintyReason::Ordering),
    }
}

/// Compare each interior control with the matching affine fraction of
/// the chord. A nonzero squared separation rules out constant velocity.
/// A refused comparison point blocks the query before testing distance.
fn controls_are_degree_elevated_linear_parameterization(
    controls: &[Point2],
    policy: &CurveContext,
) -> Classification<bool> {
    let Some(start) = controls.first() else {
        return Classification::Decided(false);
    };
    let Some(end) = controls.last() else {
        return Classification::Decided(false);
    };
    if controls.len() <= 1 {
        return Classification::Decided(false);
    }

    let degree = match positive_usize_as_real(controls.len() - 1) {
        Ok(degree) => degree,
        Err(reason) => return Classification::Uncertain(reason),
    };
    for (index, control) in controls
        .iter()
        .enumerate()
        .skip(1)
        .take(controls.len().saturating_sub(2))
    {
        let index = match positive_usize_as_real(index) {
            Ok(index) => index,
            Err(reason) => return Classification::Uncertain(reason),
        };
        let parameter = match index / &degree {
            Ok(parameter) => parameter,
            Err(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
        };
        let expected = decided!(
            Point2::try_from(start.affine_coordinates(
                end,
                &(Real::one() - &parameter),
                &parameter
            ))
            .map_or_else(crate::policy::projection_failure, Classification::Decided)
        );
        match is_zero(&expected.distance_squared(control), policy) {
            Some(true) => {}
            Some(false) => return Classification::Decided(false),
            None => return Classification::Uncertain(UncertaintyReason::RealSign),
        }
    }
    Classification::Decided(true)
}

/// Halve an admitted power-of-two leaf count at each internal node.
/// Visit the left side first so the sums retain their scalar grouping.
fn accumulate_refined_length_bounds<const N: usize>(
    controls: &[Point2; N],
    leaves: usize,
    lower: &mut Real,
    upper: &mut Real,
) -> CurveResult<()> {
    if leaves == 1 {
        let refs = controls.each_ref();
        let bounds = length_bounds_for_controls(&refs)?;
        *lower = &*lower + bounds.lower;
        *upper = &*upper + bounds.upper;
        return Ok(());
    }

    check_metric_work()?;
    let (left, right) = subdivide_controls_half(controls)?;
    accumulate_refined_length_bounds(&left, leaves / 2, lower, upper)?;
    accumulate_refined_length_bounds(&right, leaves / 2, lower, upper)
}

/// Bisect by addition and exact division, retaining both children in
/// traversal order. The final point is shared across the cut.
fn subdivide_controls_half<const N: usize>(
    controls: &[Point2; N],
) -> CurveResult<([Point2; N], [Point2; N])> {
    let mut right = controls.clone();
    let left = subdivision_prefix(controls, Some(&mut right), |a, b| {
        let two = Real::from(2_i8);
        Ok([((&a[0] + &b[0]) / &two)?, ((&a[1] + &b[1]) / two)?])
    })?;
    Ok((left, right))
}

/// Restrict to the chart from zero to `t`. Length and Green integral
/// queries check membership in the unit interval before entering this
/// affine construction. Only the prefix needs point storage.
pub(crate) fn prefix_controls_at<const N: usize>(
    controls: &[Point2; N],
    t: Real,
) -> CurveResult<[Point2; N]> {
    let one_minus_t = Real::one() - &t;
    subdivision_prefix(controls, None, |a, b| {
        Ok(Point2::blend_coordinates(
            a.each_ref(),
            b.each_ref(),
            &one_minus_t,
            &t,
        ))
    })
}

/// Read the two edges of the de Casteljau triangle from one shrinking
/// row. Each forward update reads the still unmodified pair at i and
/// i+1. The first entry of each new row extends the prefix. When the
/// caller supplies a copy of the source for the suffix, the last entry
/// fills that polygon backwards towards the cut.
///
/// The public sources have three or four controls. An empty net has no
/// endpoints. Failed arithmetic or point allocation discards the partial
/// construction in the caller before either child can escape.
fn subdivision_prefix<const N: usize>(
    controls: &[Point2; N],
    mut suffix: Option<&mut [Point2; N]>,
    blend: impl Fn(&[Real; 2], &[Real; 2]) -> CurveResult<[Real; 2]>,
) -> CurveResult<[Point2; N]> {
    if N == 0 {
        return Err(CurveError::InvalidBezierRange);
    }
    let mut prefix = controls.clone();
    let mut row = controls.each_ref().map(|p| [p.x().clone(), p.y().clone()]);
    for (depth, slot) in prefix.iter_mut().enumerate().skip(1) {
        let width = N - depth;
        for i in 0..width {
            row[i] = blend(&row[i], &row[i + 1])?;
        }
        *slot = Point2::try_from(row[0].clone())?;
        if let Some(right) = suffix.as_deref_mut() {
            right[width - 1] = if width == 1 {
                slot.clone()
            } else {
                Point2::try_from(row[width - 1].clone())?
            };
        }
    }
    Ok(prefix)
}

/// Convert a control index or degree exactly. Indices beyond `i32` are
/// unsupported here. The caller supplies a positive degree for division.
fn positive_usize_as_real(value: usize) -> Result<Real, UncertaintyReason> {
    i32::try_from(value)
        .map(Real::from)
        .map_err(|_| UncertaintyReason::Unsupported)
}

/// Check inverse witnesses, refinement limits and policy behavior.
#[cfg(test)]
mod tests {
    use super::*;

    /// Constant velocity two on the horizontal axis.
    fn linear_quadratic() -> QuadraticBezier2 {
        QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0))
    }

    /// Zero distance selects the start and an exact prefix.
    #[test]
    fn inverse_length_zero_target_returns_zero_parameter_certificate() {
        let curve = linear_quadratic();
        let region = curve
            .inverse_length_parameter_region(Real::zero(), 4, 2)
            .unwrap();

        assert_eq!(region.parameter_span().0, &Real::zero());
        assert_eq!(region.parameter_span().1, &Real::zero());
        assert!(region.prefix_bounds_at_span_end().is_exact());
    }

    /// Degree elevation preserves the linear distance law.
    #[test]
    fn inverse_length_linear_image_keeps_exact_parameter_certificate() {
        let curve = linear_quadratic();
        let half = r!(1 / 2);
        let region = curve
            .inverse_length_parameter_region(Real::one(), 4, 2)
            .unwrap();

        assert_eq!(region.parameter_span().0, &half);
        assert_eq!(region.parameter_span().1, &half);
        assert_eq!(region.prefix_bounds_at_span_end().lower(), &Real::one());
        assert_eq!(region.prefix_bounds_at_span_end().upper(), &Real::one());
    }

    /// Prefix-length inversion accepts a singleton but requires strict
    /// ordering even inside a provisional callback.
    #[test]
    fn inverse_bracket_requires_ordered_endpoints() {
        let single = arc_length_span(r!(1), r!(1)).unwrap();
        assert_eq!((single.start(), single.end()), (&r!(1), &r!(1)));
        assert_eq!(
            arc_length_span(r!(1), r!(0)),
            Err(UncertaintyReason::Ordering)
        );
        let zero = crate::test_support::terminally_unresolved_zero();
        let attempted = crate::provisional(|| arc_length_span(r!(0), zero));
        assert_eq!(
            attempted.into_unverified(),
            Err(UncertaintyReason::Ordering)
        );
    }

    /// Both triangle constructors reject an absent source.
    #[test]
    fn metric_subdivision_rejects_empty_controls() {
        assert_eq!(
            subdivide_controls_half(&[]),
            Err(CurveError::InvalidBezierRange)
        );
        assert_eq!(
            prefix_controls_at(&[], Real::zero()),
            Err(CurveError::InvalidBezierRange)
        );
    }

    /// Collinearity alone does not license division by total length.
    #[test]
    fn degree_elevated_linear_certificate_checks_parameters_exactly() {
        let linear = vec![pt!(0, 0), pt!(1, 0), pt!(2, 0), pt!(3, 0)];
        assert_eq!(
            controls_are_degree_elevated_linear_parameterization(&linear, &CurveContext::STRICT),
            Classification::Decided(true)
        );

        let nonlinear_speed = vec![pt!(0, 0), pt!(1, 0), pt!(4, 0)];
        assert_eq!(
            controls_are_degree_elevated_linear_parameterization(
                &nonlinear_speed,
                &CurveContext::STRICT
            ),
            Classification::Decided(false)
        );
    }

    /// This quadratic traces x = 4t(1-t) and turns at x = 1.
    fn retraced_quadratic() -> QuadraticBezier2 {
        QuadraticBezier2::new(pt!(0, 0), pt!(2, 0), pt!(0, 0))
    }

    /// A length-four polygon can enclose a curve of total variation two.
    /// A whole-domain bracket cannot certify that length three is attained.
    #[test]
    fn inverse_requires_reachability_even_without_search() {
        let curve = retraced_quadratic();
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            let coarse = crate::evaluate_under(policy, || {
                curve.inverse_length_parameter_region(r!(3), 0, 0)
            });
            let coarse = coarse.certified().unwrap();
            assert!(
                matches!(coarse, Err(crate::ExactCurveError::Blocked(b))
                if b.reason() == UncertaintyReason::Ordering
                && b.operation() == crate::CurveOperation2::Evaluation
                && b.family() == Some(crate::CurveFamily2::QuadraticBezier)),
                "{coarse:?}"
            );
            let refined = crate::evaluate_under(policy, || {
                curve.inverse_length_parameter_region(r!(3), 0, 1)
            });
            assert!(matches!(
                refined.certified().unwrap(),
                Err(crate::ExactCurveError::Invalid {
                    cause: CurveError::InvalidBezierArcLengthTarget,
                    ..
                })
            ));
        }
    }

    /// This cubic follows x = 6t(1-t). Its entire length is three,
    /// even though bisection can keep advancing toward one for target four.
    #[test]
    fn narrowing_a_span_does_not_prove_a_cubic_reaches_its_target() {
        let curve = CubicBezier2::new(pt!(0, 0), pt!(2, 0), pt!(2, 0), pt!(0, 0));
        let result = curve.inverse_length_parameter_region(r!(4), 5, 0);
        assert!(
            matches!(result, Err(crate::ExactCurveError::Blocked(b))
            if b.family() == Some(crate::CurveFamily2::CubicBezier)
            && b.reason() == UncertaintyReason::Ordering),
            "{result:?}"
        );
        assert!(matches!(
            curve.inverse_length_parameter_region(r!(4), 5, 1),
            Err(crate::ExactCurveError::Invalid {
                cause: CurveError::InvalidBezierArcLengthTarget,
                ..
            })
        ));
    }

    /// The zero shortcut, exact division, prefix splitting and ordinary
    /// search all respect a refusal already recorded by their caller.
    #[test]
    fn denied_metric_queries_keep_the_first_work_receipt() {
        use crate::{PredicatePolicy, WorkBudget, WorkKind};
        let q = retraced_quadratic();
        let c = CubicBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0), pt!(3, 0));
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let run = crate::evaluate_with_budget(policy, WorkBudget::ZERO, || {
                hypersolve::work_budget::consume(WorkKind::RootRefinement, 1).unwrap_err();
                let attempts = [
                    q.inverse_length_parameter_region(r!(0), 1, 1).map(drop),
                    q.inverse_length_parameter_region(r!(1), 1, 1).map(drop),
                    c.inverse_length_parameter_region(r!(1), 1, 1).map(drop),
                    q.prefix_length_bounds(r!(1)).map(drop),
                    c.prefix_length_bounds(r!(0)).map(drop),
                    c.refined_prefix_length_bounds(r!(1 / 2), 1).map(drop),
                    q.refined_prefix_length_bounds(r!(1 / 2), 1).map(drop),
                ];
                assert!(
                    attempts.iter().all(
                        |result| matches!(result, Err(crate::ExactCurveError::Blocked(b))
                    if b.reason() == UncertaintyReason::BudgetExhausted)
                    ),
                    "{attempts:?}"
                );
                assert_eq!(
                    c.length_bounds(),
                    Err(CurveError::Scalar(hyperreal::Problem::Exhausted))
                );
            });
            assert_eq!(run.result.unwrap_err().kind(), WorkKind::RootRefinement);
            let retry = crate::evaluate_with_budget(policy, WorkBudget::ZERO, || {
                c.inverse_length_parameter_region(r!(1), 1, 1)
            });
            let region = retry.result.unwrap().certified().unwrap().unwrap();
            assert_eq!(region.parameter_span(), (&r!(1 / 3), &r!(1 / 3)));
        }
    }

    /// Direct bounds also observe cancellation before publishing a
    /// completed enclosure, with a fresh attempt free to retry.
    #[test]
    fn cancelled_metric_enclosures_are_retryable() {
        let curve = retraced_quadratic();
        let token = crate::CancellationToken::new();
        let run = hypersolve::work_budget::with_cancellable_budget(
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                token.cancel();
                let direct = curve.length_bounds();
                let refined = curve.refined_length_bounds(1);
                assert_eq!(
                    direct,
                    Err(CurveError::Scalar(hyperreal::Problem::Cancelled))
                );
                assert_eq!(refined, direct);
            },
        );
        assert_eq!(
            run.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        let refined = curve.refined_length_bounds(1).unwrap();
        assert_eq!(refined.lower(), &r!(2));
        assert_eq!(refined.upper(), &r!(2));
    }

    /// Reject an unindexable number of leaf contributions before walking
    /// the tree, including depths that would truncate in a u32 shift.
    #[test]
    fn metric_leaf_count_must_fit_the_index_type() {
        let q = retraced_quadratic();
        for depth in [usize::MAX, usize::BITS as usize] {
            assert_eq!(
                q.refined_length_bounds(depth),
                Err(CurveError::Scalar(hyperreal::Problem::OutOfRange))
            );
            for result in [
                q.refined_prefix_length_bounds(r!(1), depth).map(drop),
                q.inverse_length_parameter_region(r!(1), 2, depth).map(drop),
            ] {
                assert!(
                    matches!(result, Err(crate::ExactCurveError::Blocked(b))
                    if b.reason() == UncertaintyReason::StorageUnavailable),
                    "{result:?}"
                );
            }
        }
    }

    /// The first half alone proves the target reachable even though
    /// the unsplit chord has length zero. Replay the shortened prefix.
    #[test]
    fn a_midpoint_can_supply_the_missing_length_witness() {
        let curve = retraced_quadratic();
        let region = curve
            .inverse_length_parameter_region(r!(1 / 2), 1, 0)
            .unwrap();
        assert_eq!(region.parameter_span(), (&r!(0), &r!(1 / 2)));
        assert_eq!(region.target_length(), &r!(1 / 2));
        assert_eq!(region.prefix_bounds_at_span_end().lower(), &r!(1));
        let (first, second) = curve
            .split_at_exact(region.parameter_span().1.clone())
            .unwrap();
        assert_eq!(
            first.length_bounds().unwrap(),
            *region.prefix_bounds_at_span_end()
        );
        assert_eq!(second.length_bounds().unwrap().lower(), &r!(1));
        let quarter = first
            .inverse_length_parameter_region(r!(3 / 4), 1, 0)
            .unwrap();
        assert_eq!(quarter.parameter_span(), (&r!(1 / 2), &r!(1 / 2)));
        assert_eq!(
            first.point_at(quarter.parameter_span().0.clone()).unwrap(),
            curve.point_at(r!(1 / 4)).unwrap()
        );
    }

    /// A nonlinear line law x = 2t + 2t² reaches 3/2 at one half,
    /// whereas dividing that length by the total would give 3/8.
    #[test]
    fn nonlinear_line_speed_requires_a_prefix() {
        let q = QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(4, 0));
        let result = q.inverse_length_parameter_region(r!(3 / 2), 1, 0).unwrap();
        assert_eq!(result.parameter_span(), (&r!(1 / 2), &r!(1 / 2)));
        assert_eq!(result.prefix_bounds_at_span_end().width(), r!(0));
        assert_eq!(result.prefix_bounds_at_span_end().lower(), &r!(3 / 2));
    }

    /// The cubic (3t - t³, 3t²) has speed 3(1+t²) and length
    /// 3t + t³. Both traversal directions must enclose this exact integral.
    #[test]
    fn hodograph_integral_is_inside_the_length_and_inverse_bounds() {
        let c = CubicBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 1), pt!(2, 3));
        let reversed = CubicBezier2::new(pt!(2, 3), pt!(2, 1), pt!(1, 0), pt!(0, 0));
        for (curve, t, length) in [
            (c, r!(3 / 4), r!(171 / 64)),
            (reversed, r!(1 / 4), r!(85 / 64)),
        ] {
            for depth in [0, 1, 2] {
                for (bounds, exact) in [
                    (curve.refined_length_bounds(depth).unwrap(), r!(4)),
                    (
                        curve
                            .refined_prefix_length_bounds(t.clone(), depth)
                            .unwrap(),
                        length.clone(),
                    ),
                ] {
                    assert!(crate::test_support::real_order(bounds.lower(), &exact).is_lt());
                    assert!(crate::test_support::real_order(bounds.upper(), &exact).is_gt());
                }
            }
            let result = curve
                .inverse_length_parameter_region(length.clone(), 4, 1)
                .unwrap();
            let (low, high) = result.parameter_span();
            assert!(
                crate::test_support::real_order(low, &t).is_le()
                    && crate::test_support::real_order(&t, high).is_le()
                    && crate::test_support::real_order(&(high - low), &(r!(1 / 2))).is_le()
            );
            assert!(
                crate::test_support::real_order(
                    result.prefix_bounds_at_span_end().lower(),
                    &length
                )
                .is_ge()
            );
            assert_eq!(
                *result.prefix_bounds_at_span_end(),
                curve.refined_prefix_length_bounds(high.clone(), 1).unwrap()
            );
        }
    }

    /// The provisional zero branch must retain its receipt. A later
    /// strict retry still needs evidence of the target's order.
    #[test]
    fn an_unresolved_target_cannot_be_promoted_by_inverse_replay() {
        let curve = linear_quadratic();
        let target = crate::test_support::terminally_unresolved_zero();
        let query = || curve.inverse_length_parameter_region(target.clone(), 2, 0);
        let first = query();
        assert!(
            matches!(first, Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::Ordering)
        );
        let provisional = crate::evaluate_under(crate::PredicatePolicy::APPROXIMATE_512, query);
        assert!(!provisional.is_certified());
        assert_eq!(
            provisional
                .as_unverified()
                .as_ref()
                .unwrap()
                .parameter_span(),
            (&r!(0), &r!(0))
        );
        assert_eq!(query(), first);
    }

    /// A constant curve attains only zero. Invalid parameters and
    /// negative targets retain their distinct input diagnostics.
    #[test]
    fn constant_curve_keeps_input_errors_distinct() {
        let c = CubicBezier2::new(pt!(1, 1), pt!(1, 1), pt!(1, 1), pt!(1, 1));
        let result = c.inverse_length_parameter_region(r!(0), 0, 0).unwrap();
        assert_eq!(result.parameter_span(), (&r!(0), &r!(0)));
        assert_eq!(result.prefix_bounds_at_span_end().upper(), &r!(0));
        for t in [r!(-1), r!(2)] {
            assert!(matches!(
                c.prefix_length_bounds(t.clone()),
                Err(ExactCurveError::Invalid {
                    cause: CurveError::InvalidBezierParameter,
                    ..
                })
            ));
            assert!(matches!(
                c.inverse_length_parameter_region(t, 1, 0),
                Err(ExactCurveError::Invalid {
                    cause: CurveError::InvalidBezierArcLengthTarget,
                    ..
                })
            ));
        }
    }
}

#[cfg(test)]
mod storage_tests;
