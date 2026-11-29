//! Central predicate-policy boundary for retained SDF evaluation.
//!
//! Comparisons that construct a scalar, interval, transform, gradient, or
//! topology certificate must remain strict: an approximate branch choice
//! cannot be repaired by a later predicate. Only a terminal decision whose
//! report retains `Certainty::Approximate` may use Hyperlimit's configured
//! final approximation.

use core::cmp::Ordering;

use hyperlimit::{Escalation, Point3, PredicateOutcome, PredicatePolicy, RefinementNeed};
use hyperreal::Real;

/// Policy for comparisons whose result feeds another exact construction.
pub(crate) const CONSTRUCTION_PREDICATE_POLICY: PredicatePolicy = PredicatePolicy::STRICT;

/// Policy for terminal decisions retained with their certainty evidence.
pub(crate) const FINAL_PREDICATE_POLICY: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

/// Compare retained scalars without allowing a terminal approximate branch.
#[inline(always)]
pub(crate) fn compare_reals_for_construction(
    left: &Real,
    right: &Real,
) -> PredicateOutcome<Ordering> {
    hyperlimit::compare_reals(left, right, CONSTRUCTION_PREDICATE_POLICY)
}

/// Compare retained scalars for a final report-bearing decision.
#[inline(always)]
pub(crate) fn compare_reals_for_final_decision(
    left: &Real,
    right: &Real,
) -> PredicateOutcome<Ordering> {
    hyperlimit::compare_reals(left, right, FINAL_PREDICATE_POLICY)
}

/// Order one pair of closed-interval endpoints under the construction policy.
/// Equal endpoints keep their original order. An unresolved order carries its
/// refinement request back to the consuming field or interval report.
pub(crate) fn ordered_endpoints<'a>(
    a: &'a Real,
    b: &'a Real,
) -> Result<(&'a Real, &'a Real), (RefinementNeed, Escalation)> {
    match compare_reals_for_construction(a, b) {
        PredicateOutcome::Decided {
            value: Ordering::Greater,
            ..
        } => Ok((b, a)),
        PredicateOutcome::Decided { .. } => Ok((a, b)),
        PredicateOutcome::Unknown { needed, stage } => Err((needed, stage)),
    }
}

/// Construct componentwise low and high corners for a box given any two
/// opposite corners. Each axis is ordered independently under strict policy.
pub(crate) fn ordered_box_corners(
    a: &Point3,
    b: &Point3,
) -> Result<(Point3, Point3), (RefinementNeed, Escalation)> {
    let (lx, hx) = ordered_endpoints(&a.x, &b.x)?;
    let (ly, hy) = ordered_endpoints(&a.y, &b.y)?;
    let (lz, hz) = ordered_endpoints(&a.z, &b.z)?;
    Ok((
        Point3::new(lx.clone(), ly.clone(), lz.clone()),
        Point3::new(hx.clone(), hy.clone(), hz.clone()),
    ))
}
