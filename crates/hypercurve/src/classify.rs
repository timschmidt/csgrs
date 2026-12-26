//! Classification helpers for curve topology.
//!
//! A decided result has the certainty permitted by the curve context. Strict
//! topology callers propagate an unresolved sign or order. A context permitting
//! a provisional terminal records its consumption. Edge preview can compare
//! finite approximations at the display boundary.

use std::cmp::Ordering;

use hyperreal::{Real, RealSign, ZeroKnowledge};

use crate::{CurveContext, Point2};

/// Either the predicate’s answer or the typed reason the kernel could not decide it.
pub use hypersolve::classification::Classification;
/// Classifies geometric uncertainty and identifies work or storage refusals that stop replay.
pub use hypersolve::classification::UncertaintyReason;

/// Side of an oriented line.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineSide {
    /// Point lies to the left of the oriented line.
    Left,
    /// Point lies to the right of the oriented line.
    Right,
    /// Point lies on the line.
    On,
}

impl LineSide {
    /// Interpret the sign of the signed area determinant in traversal order.
    pub(crate) const fn from_real_sign(sign: RealSign) -> Self {
        match sign {
            RealSign::Positive => Self::Left,
            RealSign::Negative => Self::Right,
            RealSign::Zero => Self::On,
        }
    }

    /// Convert a consumed orientation predicate to the corresponding side of the directed line.
    pub(crate) const fn from_predicate_sign(sign: hypersolve::PredicateSign) -> Self {
        match sign {
            hypersolve::PredicateSign::Positive => Self::Left,
            hypersolve::PredicateSign::Negative => Self::Right,
            hypersolve::PredicateSign::Zero => Self::On,
        }
    }
}

/// Locate a point relative to the line from `from` to `to`. A zero determinant gives
/// `On`, including for a degenerate defining pair. Preview consumes the scalar sign
/// directly. Other contexts try the orientation predicate before the scalar fallback.
pub(crate) fn classify_oriented_line(
    from: &Point2,
    to: &Point2,
    point: &Point2,
    policy: &CurveContext,
) -> Classification<LineSide> {
    if policy.is_edge_preview() {
        // Preview mode is a display/editing classifier. Use the current Real
        // approximation consistently here instead of sending rotated radical
        // expressions into the certified predicate path, otherwise arc sweep
        // checks can reject legitimate preview intersections before the exact
        // segment relation has a chance to retain them as candidates.
        let det = orient2_real_expr(from, to, point);
        return real_sign(&det, policy)
            .map(LineSide::from_real_sign)
            .map(Classification::Decided)
            .unwrap_or(Classification::Uncertain(UncertaintyReason::RealSign));
    }

    {
        // This is the orientation determinant used throughout planar
        // computational geometry. When available, route it through hyperlimit's
        // certified predicate path rather than comparing approximate floats,
        // matching robust-predicate practice for topology
        // branches.
        let predicate_outcome = hyperlimit::orient2(
            &predicate_point(from),
            &predicate_point(to),
            &predicate_point(point),
            policy.predicate_policy(),
        );
        match policy.consume_predicate(predicate_outcome) {
            Some(value) => Classification::Decided(LineSide::from_predicate_sign(value)),
            None => {
                let det = orient2_real_expr(from, to, point);
                real_sign(&det, policy)
                    .map(LineSide::from_real_sign)
                    .map(Classification::Decided)
                    .unwrap_or(Classification::Uncertain(UncertaintyReason::Predicate))
            }
        }
    }
}

/// Form the exact determinant of the vectors from `from` to `to` and to `point`.
/// Its sign gives orientation and its magnitude is twice the triangle area.
pub(crate) fn orient2_real_expr(from: &Point2, to: &Point2, point: &Point2) -> Real {
    let abx = to.x() - from.x();
    let aby = to.y() - from.y();
    let acx = point.x() - from.x();
    let acy = point.y() - from.y();
    (&abx * &acy) - (&aby * &acx)
}

pub(crate) use hypersolve::classification::product_sign;

/// Order two values from the sign of the first minus the second.
pub(crate) fn sign_order(sign: RealSign) -> Ordering {
    match sign {
        RealSign::Negative => Ordering::Less,
        RealSign::Zero => Ordering::Equal,
        RealSign::Positive => Ordering::Greater,
    }
}

/// Use known zero evidence first. Edge preview can use a finite binary64 value.
/// Otherwise consume the policy-controlled sign predicate, returning `None` if undecided.
pub(crate) fn real_sign(value: &Real, policy: &CurveContext) -> Option<RealSign> {
    if value.zero_status() == ZeroKnowledge::Zero {
        return Some(RealSign::Zero);
    }

    if policy.is_edge_preview()
        && let Some(value) = value.to_f64_lossy()
        && value.is_finite()
    {
        // Edge-preview mode is allowed to collapse a hyperreal value to the
        // current `f64` approximation before committing a UI/display branch.
        // This keeps radical expressions from carrying stale structural signs
        // into broad-phase and sweep tests.
        return if value > 0.0 {
            Some(RealSign::Positive)
        } else if value < 0.0 {
            Some(RealSign::Negative)
        } else {
            Some(RealSign::Zero)
        };
    }

    policy
        .consume_predicate(hypersolve::classify_real_sign_predicate(
            value,
            policy.predicate_policy(),
        ))
        .map(|sign| match sign {
            hypersolve::PredicateSign::Negative => RealSign::Negative,
            hypersolve::PredicateSign::Zero => RealSign::Zero,
            hypersolve::PredicateSign::Positive => RealSign::Positive,
        })
}

/// Decide the scalar sign under the supplied policy and preserve a denied work
/// scope even when structural evidence or a terminal sign was available.
pub(crate) fn classified_real_sign(
    value: &Real,
    policy: &CurveContext,
) -> Classification<RealSign> {
    crate::policy::classification_after_work(real_sign(value, policy).map_or(
        Classification::Uncertain(UncertaintyReason::RealSign),
        Classification::Decided,
    ))
}

/// Use known zero or nonzero evidence without refinement, then ask for the sign
/// under the supplied context if zero knowledge is incomplete.
pub(crate) fn is_zero(value: &Real, policy: &CurveContext) -> Option<bool> {
    match value.zero_status() {
        ZeroKnowledge::Zero => Some(true),
        ZeroKnowledge::NonZero => Some(false),
        ZeroKnowledge::Unknown => real_sign(value, policy).map(|sign| sign == RealSign::Zero),
    }
}

/// Order shared references and exact rational pairs directly. Other pairs use
/// the comparison predicate outside preview, then the sign of the difference
/// if needed. An unresolved sign leaves the ordering unknown.
#[track_caller]
pub(crate) fn compare_reals(left: &Real, right: &Real, policy: &CurveContext) -> Option<Ordering> {
    if std::ptr::eq(left, right) {
        return Some(Ordering::Equal);
    }
    if let (Some(left), Some(right)) = (left.exact_rational_ref(), right.exact_rational_ref()) {
        return left.partial_cmp(right);
    }

    if !policy.is_edge_preview() {
        // Curve parameter ordering is a topology predicate: it decides whether
        // an intersection root lies on a segment, whether two split markers
        // coincide, and how degenerate overlaps are classified. Route the sign
        // of `left - right` through hyperlimit's predicate pipeline so scalar
        // ordering has the same certified/unknown boundary as orientation.
        // This follows the exactness model's exact geometric computation split between exact
        // predicate decisions and approximate edge views.
        if let Some(ordering) = policy.consume_predicate(hypersolve::compare_real_predicate(
            left,
            right,
            policy.predicate_policy(),
        )) {
            return Some(ordering);
        }
    }

    let delta = left - right;
    real_sign(&delta, policy).map(|sign| match sign {
        RealSign::Negative => Ordering::Less,
        RealSign::Zero => Ordering::Equal,
        RealSign::Positive => Ordering::Greater,
    })
}

/// Require a parameter comparison or a fact derived from it, such as
/// membership in a closed chart. A missing proof blocks admission with
/// ordering uncertainty. An interrupted work scope takes precedence
/// even when the comparison returned a value.
pub(crate) fn require_parameter_order<T>(value: Option<T>) -> crate::CurveResult<T> {
    crate::policy::require_projection(value.map_or(
        Classification::Uncertain(UncertaintyReason::Ordering),
        Classification::Decided,
    ))
}

/// In edge preview, order two finite rendered parameters by their binary64 values.
/// Otherwise use the context’s scalar comparison for the split markers.
pub(crate) fn compare_reals_for_split_ordering(
    left: &Real,
    right: &Real,
    policy: &CurveContext,
) -> Option<Ordering> {
    if policy.is_edge_preview()
        && let (Some(left), Some(right)) = (left.to_f64_lossy(), right.to_f64_lossy())
        && left.is_finite()
        && right.is_finite()
    {
        // Split marker ordering feeds display/event reconstruction, not a
        // certified topology decision, in `EdgePreview`. Comparing the same
        // finite values that will be rendered avoids artificial branch
        // vertices from unsimplified radical expressions; this is the same
        // finite-output boundary finite-output segment intersection treats as separate from exact segment
        // intersection predicates.
        return left.partial_cmp(&right);
    }

    compare_reals(left, right, policy)
}

/// Return the inputs in ascending order, preserving ties, or `None` if the order is undecided.
pub(crate) fn sort_pair(a: Real, b: Real, policy: &CurveContext) -> Option<(Real, Real)> {
    match compare_reals(&a, &b, policy)? {
        Ordering::Greater => Some((b, a)),
        Ordering::Less | Ordering::Equal => Some((a, b)),
    }
}

/// Select the greater input, keeping the first on equality. An unresolved comparison yields `None`.
pub(crate) fn max_real(a: Real, b: Real, policy: &CurveContext) -> Option<Real> {
    match compare_reals(&a, &b, policy)? {
        Ordering::Less => Some(b),
        Ordering::Equal | Ordering::Greater => Some(a),
    }
}

/// Select the lesser input, keeping the first on equality. An unresolved comparison yields `None`.
pub(crate) fn min_real(a: Real, b: Real, policy: &CurveContext) -> Option<Real> {
    match compare_reals(&a, &b, policy)? {
        Ordering::Greater => Some(b),
        Ordering::Less | Ordering::Equal => Some(a),
    }
}

/// Position of a parameter relative to the closed source interval from zero to one.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum ClosedUnitIntervalLocation {
    /// Below zero or above one.
    Outside,
    /// Equal to zero, the first source parameter.
    Start,
    /// Strictly between the endpoints.
    Interior,
    /// Equal to one, the last source parameter.
    End,
}

/// Classify a parameter against zero and one. Edge preview first rejects finite
/// values beyond its tolerance band. Remaining values use the context’s two
/// endpoint comparisons, either of which can leave the location undecided.
pub(crate) fn closed_unit_interval_location(
    value: &Real,
    policy: &CurveContext,
) -> Option<ClosedUnitIntervalLocation> {
    // Edge-preview f64 parameters are candidate filters only: decisively
    // out-of-range values cannot represent finite segment hits, while
    // near-boundary values still use the comparison policy of this context.
    if policy.is_edge_preview()
        && let Some(approx) = value.to_f64_lossy()
    {
        let tolerance = crate::policy::preview_tolerance()
            .map(|tolerance| tolerance.absolute.max(tolerance.relative))
            .unwrap_or(1e-12);
        if approx.is_finite() && (approx < -tolerance || approx > 1.0 + tolerance) {
            return Some(ClosedUnitIntervalLocation::Outside);
        }
    }

    let zero = Real::zero();
    let one = Real::one();
    let lower = compare_reals(value, &zero, policy)?;
    let upper = compare_reals(value, &one, policy)?;
    Some(
        if matches!(lower, Ordering::Less) || matches!(upper, Ordering::Greater) {
            ClosedUnitIntervalLocation::Outside
        } else if matches!(lower, Ordering::Equal) {
            ClosedUnitIntervalLocation::Start
        } else if matches!(upper, Ordering::Equal) {
            ClosedUnitIntervalLocation::End
        } else {
            ClosedUnitIntervalLocation::Interior
        },
    )
}

/// Include both endpoints when testing the parameter domain, propagating an unknown location.
pub(crate) fn in_closed_unit_interval(value: &Real, policy: &CurveContext) -> Option<bool> {
    closed_unit_interval_location(value, policy)
        .map(|location| location != ClosedUnitIntervalLocation::Outside)
}

/// Recognize either endpoint of the unit parameter domain, propagating an unknown location.
pub(crate) fn at_unit_interval_endpoint(value: &Real, policy: &CurveContext) -> Option<bool> {
    closed_unit_interval_location(value, policy).map(|location| {
        matches!(
            location,
            ClosedUnitIntervalLocation::Start | ClosedUnitIntervalLocation::End
        )
    })
}

/// Clone the exact coordinate handles into the orientation predicate’s input type.
fn predicate_point(point: &Point2) -> hyperlimit::Point2 {
    hyperlimit::Point2::new(point.x().clone(), point.y().clone())
}
