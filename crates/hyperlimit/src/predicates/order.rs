//! Policy-controlled ordering, equality and selection over exact Real values.
//!
//! These helpers are predicates rather than algebra: ordering is a decision
//! about scalar values, so its local certainty belongs in
//! [`crate::PredicateOutcome`]. Approximate terminals retain
//! their qualification; a later exact comparison does not reconstruct source
//! provenance lost before these calls.
//!
//! Coordinate equality searches for a sufficient unequal-coordinate witness;
//! lexicographic order instead requires earlier coordinates to compare Equal
//! before inspecting later ones. Reference selection and reciprocal/clamp
//! construction retain decision receipts. A terminal tie can change the
//! reference selected by min or max. A clamp can instead retain an exact
//! expression for the projection when the value ties a bound.

use crate::predicate::PredicatePolicy;
use core::cmp::Ordering;

use crate::geometry::{Point2, Point3};
use crate::predicate::{Certainty, Escalation, PredicateOutcome, RefinementNeed, Sign};
use crate::predicates::decision::{DecisionTrace, decided, max_certainty, max_stage};
use crate::real::{add_ref, positive_difference, sub_ref};
use crate::resolve::{map_outcome, resolve_real_sign_direct};
use hyperreal::{CertifiedRealOrdering, Problem, Rational, Real, RealOrderingCertificate};

/// Decide the sign of one Real value with an explicit predicate policy.
///
/// Delegates to the direct scalar resolver with RealRefinement as its unresolved
/// hint. Decided may be Approximate; Zero with that label is not a zero proof.
pub fn classify_real_sign_with_policy(
    value: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<Sign> {
    resolve_real_sign_direct(value, policy, RefinementNeed::RealRefinement)
}

/// Construct a reciprocal after deciding nonzero status through the supplied
/// predicate policy.
///
/// The returned outcome retains the certainty and escalation stage of the
/// denominator decision. This is the construction counterpart to
/// [`crate::classify_real_sign`]: downstream exact geometry can reuse one policy
/// decision instead of asking `Real` division to repeat the same potentially
/// expensive refinement for every coordinate.
///
/// An unresolved sign returns [`PredicateOutcome::Unknown`] without inversion.
/// A decided sign qualifies the entire scalar result, including failures.
/// Zero yields `Problem::DivideByZero`. With [`Certainty::Approximate`] this
/// records a terminal refusal and leaves mathematical zero unproved. A nonzero
/// sign permits inversion without a second sign query. Scalar errors propagate
/// with that same decision receipt.
pub fn reciprocal_real_with_policy(
    value: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<Result<Real, Problem>> {
    map_outcome(
        classify_real_sign_with_policy(value, policy),
        |sign| match sign {
            Sign::Zero => Err(Problem::DivideByZero),
            Sign::Negative | Sign::Positive => value.inverse_ref_assuming_nonzero(),
        },
    )
}

/// Multiply only after a successful inverse, retaining the denominator receipt
/// on either scalar result. Even a zero numerator requires a denominator decision.
pub(crate) fn divide_real_with_policy(
    numerator: &Real,
    denominator: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<Result<Real, Problem>> {
    map_outcome(
        reciprocal_real_with_policy(denominator, policy),
        |inverse| inverse.map(|value| numerator * value),
    )
}

/// Decides two signs, batching structurally rational inputs before scalar cascades.
///
/// Two rational coordinates return Exact/Exact. Otherwise both scalar sign
/// resolvers execute, left then right, even if the first is Unknown. Two decided
/// signs join the weakest certainty and highest-ranked stage. An unresolved
/// result forwards the first Unknown's hint/stage, without the other receipt.
pub fn classify_real_sign_pair_with_policy(
    left: &Real,
    right: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<(Sign, Sign)> {
    if let (Some(left), Some(right)) = (left.exact_rational_ref(), right.exact_rational_ref()) {
        crate::trace_dispatch!("hyperlimit", "classify_real_sign_pair", "exact-rational");
        return PredicateOutcome::decided(
            (exact_rational_sign(left), exact_rational_sign(right)),
            Certainty::Exact,
            Escalation::Exact,
        );
    }

    crate::trace_dispatch!("hyperlimit", "classify_real_sign_pair", "scalar-cascades");
    match (
        classify_real_sign_with_policy(left, policy),
        classify_real_sign_with_policy(right, policy),
    ) {
        (
            PredicateOutcome::Decided {
                value: left,
                certainty: left_certainty,
                stage: left_stage,
            },
            PredicateOutcome::Decided {
                value: right,
                certainty: right_certainty,
                stage: right_stage,
            },
        ) => PredicateOutcome::decided(
            (left, right),
            max_certainty(left_certainty, right_certainty),
            max_stage(left_stage, right_stage),
        ),
        (PredicateOutcome::Unknown { needed, stage }, _)
        | (_, PredicateOutcome::Unknown { needed, stage }) => {
            PredicateOutcome::unknown(needed, stage)
        }
    }
}

/// Compare two Real values with an explicit predicate escalation policy.
///
/// This keeps Real ordering on the same exact predicate pipeline as
/// orientation and incidence tests. Higher crates use it for leftmost-vertex
/// selection, ray-crossing tests, interval comparisons, and deterministic tie
/// breaking without importing primitive-float ordering into topology code.
/// Numerical structure may be carried by Real objects, while geometric
/// decisions ask a predicate layer to certify signs.
///
/// Two structurally rational operands compare directly with Exact/Exact receipt.
/// Otherwise tries the scalar's certified comparison down to precision -512;
/// only an unresolved comparison constructs a difference for the policy sign
/// resolver. The precision threshold is not a total-work or memory bound.
/// Success preserves certificate-derived stage, or the fallback qualification;
/// approximate Equal is not a proof of equality. Unknown remains explicit.
#[inline]
pub fn compare_reals_with_policy(
    left: &Real,
    right: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<Ordering> {
    if let (Some(left), Some(right)) = (left.exact_rational_ref(), right.exact_rational_ref()) {
        crate::trace_dispatch!("hyperlimit", "compare_reals", "exact-rational");
        return PredicateOutcome::decided(
            left.partial_cmp(right)
                .expect("exact rational ordering is total"),
            Certainty::Exact,
            Escalation::Exact,
        );
    }

    match left.certified_cmp_until(right, PredicatePolicy::MAX_REFINEMENT_PRECISION) {
        CertifiedRealOrdering::Known {
            ordering,
            certificate,
        } => {
            let stage = ordering_certificate_stage(certificate);
            crate::trace_dispatch!("hyperlimit", "compare_reals", "certified-real-ordering");
            PredicateOutcome::decided(ordering, Certainty::Exact, stage)
        }
        CertifiedRealOrdering::Unknown { .. } => {
            let difference = sub_ref(left, right);
            crate::trace_dispatch!("hyperlimit", "compare_reals", "difference-sign-cascade");
            map_outcome(
                classify_real_sign_with_policy(&difference, policy),
                ordering_from_sign,
            )
        }
    }
}

/// Maps structural, rational and refinement ordering certificates to local stages.
/// This classification records proof kind, not chronological execution order.
#[inline(always)]
fn ordering_certificate_stage(certificate: RealOrderingCertificate) -> Escalation {
    match certificate {
        RealOrderingCertificate::StructuralEquality
        | RealOrderingCertificate::StructuralFacts
        | RealOrderingCertificate::DifferenceStructuralFacts => Escalation::Structural,
        RealOrderingCertificate::ExactRationalComparison => Escalation::Exact,
        RealOrderingCertificate::BoundedRefinement { .. } => Escalation::Refined,
    }
}

/// Converts a difference sign to Less, Equal or Greater without another decision.
#[inline(always)]
const fn ordering_from_sign(sign: Sign) -> Ordering {
    match sign {
        Sign::Negative => Ordering::Less,
        Sign::Zero => Ordering::Equal,
        Sign::Positive => Ordering::Greater,
    }
}

/// Return whether `left <= right` under the policy-controlled Real ordering predicate.
/// Retains its certainty, stage and any unresolved outcome.
pub fn real_le_with_policy(
    left: &Real,
    right: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    map_outcome(compare_reals_with_policy(left, right, policy), |ordering| {
        matches!(ordering, Ordering::Less | Ordering::Equal)
    })
}

/// Return whether `left >= right` under the policy-controlled Real ordering predicate.
/// Retains its certainty, stage and any unresolved outcome.
pub fn real_ge_with_policy(
    left: &Real,
    right: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    map_outcome(compare_reals_with_policy(left, right, policy), |ordering| {
        matches!(ordering, Ordering::Greater | Ordering::Equal)
    })
}

/// Return the smaller of two Real references using the policy-controlled ordering predicate.
///
/// Equal selects `left`, preserving reference identity. A terminal tie
/// can select a strictly larger value. Retain the qualification and avoid
/// using that reference as a certified lower bound. Unknown selects neither.
pub fn real_min_with_policy<'a>(
    left: &'a Real,
    right: &'a Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<&'a Real> {
    map_outcome(compare_reals_with_policy(left, right, policy), |ordering| {
        if ordering == Ordering::Greater {
            right
        } else {
            left
        }
    })
}

/// Return the larger of two Real references using the policy-controlled ordering predicate.
///
/// Equal selects `left`, preserving reference identity. A terminal tie
/// can select a strictly smaller value. Retain the qualification and avoid
/// using that reference as a certified upper bound. Unknown selects neither.
pub fn real_max_with_policy<'a>(
    left: &'a Real,
    right: &'a Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<&'a Real> {
    map_outcome(compare_reals_with_policy(left, right, policy), |ordering| {
        if ordering == Ordering::Less {
            right
        } else {
            left
        }
    })
}

/// Result of projecting onto the ordered closed interval supplied to
/// [`crate::real_clamp`]. Keep the enclosing decision's certainty and stage.
/// Derived equality compares variants and scalar representations.
/// Use [`crate::compare_reals`] for numerical comparison of two projections.
#[derive(Clone, Debug, PartialEq)]
pub enum RealClamp {
    /// Bound order was certified. A terminal value comparison still
    /// qualifies the projection even when its exact expression is retained.
    Clamped(
        /// Nearest value in the closed interval.
        Real,
    ),
    /// The lower bound compared greater than the upper bound.
    /// No projection exists in this order. No bounds were swapped.
    ReversedBounds,
    /// Bound order used the approximate terminal. A tie can hide a
    /// reversed interval. Establish the order before relying on this value.
    UnverifiedBounds(
        /// Projection conditional on the supplied lower bound being
        /// less than or equal to the upper bound.
        Real,
    ),
}

/// Project a scalar onto the closed interval `[min, max]`.
///
/// Compare the bounds first. A reversed pair yields [`RealClamp::ReversedBounds`]
/// with the comparison receipt. The first unresolved comparison returns
/// [`PredicateOutcome::Unknown`] with its own refinement need and stage.
/// An approximate bound order yields only a [`RealClamp::UnverifiedBounds`]
/// candidate, including when the bounds appear equal.
///
/// Compare the value to the lower bound next. Only a strict undershoot
/// skips the upper comparison. For certified comparisons, return a clone
/// of a violated bound or the original value inside the interval.
/// An approximate tie can hide a displacement on either side. For ordered
/// bounds `[a, b]` the projection is `x + max(a − x, 0) − max(x − b, 0)`.
/// Form just the uncertain corrections with exact absolute differences.
/// Each can introduce a square root. A certified singleton needs no such
/// expression. The receipt retains every consumed terminal decision.
/// The precision policy does not bound expression growth or total work.
///
/// ```
/// use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy, Real, RealClamp, real_clamp};
///
/// let result = real_clamp(5.into(), &1.into(), &3.into(), PredicatePolicy::STRICT);
/// match result {
///     PredicateOutcome::Decided {
///         value: RealClamp::Clamped(value), certainty: Certainty::Exact, ..
///     } => assert_eq!(value, Real::from(3)),
///     other => panic!("expected an exact projection, got {other:?}"),
/// }
/// ```
pub fn real_clamp_with_policy(
    value: Real,
    min: &Real,
    max: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<RealClamp> {
    let mut trace = DecisionTrace::default();
    let order = match decided(compare_reals_with_policy(min, max, policy), &mut trace) {
        Ok(Ordering::Greater) => {
            return PredicateOutcome::decided(
                RealClamp::ReversedBounds,
                trace.certainty,
                trace.stage,
            );
        }
        Ok(order) => order,
        Err(unknown) => return unknown.into_outcome(),
    };
    let verified = trace.certainty != Certainty::Approximate;
    let finish = |value, trace: DecisionTrace| {
        let projection = if verified {
            RealClamp::Clamped(value)
        } else {
            RealClamp::UnverifiedBounds(value)
        };
        PredicateOutcome::decided(projection, trace.certainty, trace.stage)
    };

    let terminal_tie = |comparison| {
        matches!(
            comparison,
            PredicateOutcome::Decided {
                value: Ordering::Equal,
                certainty: Certainty::Approximate,
                ..
            }
        )
    };
    let lower = compare_reals_with_policy(&value, min, policy);
    match decided(lower, &mut trace) {
        Ok(Ordering::Less) => return finish(min.clone(), trace),
        Ok(_) => {}
        Err(unknown) => return unknown.into_outcome(),
    }
    let upper = compare_reals_with_policy(&value, max, policy);
    match decided(upper, &mut trace) {
        Ok(Ordering::Greater) => return finish(max.clone(), trace),
        Ok(_) => {}
        Err(unknown) => return unknown.into_outcome(),
    }
    let lower_tie = terminal_tie(lower);
    let upper_tie = terminal_tie(upper);
    if !lower_tie && !upper_tie {
        return finish(value, trace);
    }
    if verified && order == Ordering::Equal {
        return finish(min.clone(), trace);
    }
    let above = upper_tie.then(|| positive_difference(&value, max));
    let raised = if lower_tie {
        add_ref(&value, &positive_difference(min, &value))
    } else {
        value
    };
    let clamped = match above {
        Some(excess) => sub_ref(&raised, &excess),
        None => raised,
    };
    finish(clamped, trace)
}

/// Compare two 2D points lexicographically by `(x, y)` with an explicit policy.
///
/// Compares x first and y only after a decided Equal x. An Unknown x stops
/// immediately even if y could prove inequality; use [`crate::point2_equal`]
/// for the unordered coordinate-equality question. Receipts join only consumed
/// comparisons, retaining approximate qualification. Certified results can
/// support event queues and canonicalization; no polygon or sweep topology is
/// established by this coordinate order alone.
pub fn compare_point2_lexicographic_with_policy(
    left: &Point2,
    right: &Point2,
    policy: PredicatePolicy,
) -> PredicateOutcome<Ordering> {
    match compare_reals_with_policy(&left.x, &right.x, policy) {
        PredicateOutcome::Decided {
            value: Ordering::Equal,
            certainty: x_certainty,
            stage: x_stage,
        } => match compare_reals_with_policy(&left.y, &right.y, policy) {
            PredicateOutcome::Decided {
                value,
                certainty: y_certainty,
                stage: y_stage,
            } => PredicateOutcome::decided(
                value,
                max_certainty(x_certainty, y_certainty),
                max_stage(x_stage, y_stage),
            ),
            PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
        },
        decided_or_unknown => decided_or_unknown,
    }
}

/// Return whether two 2D points have equal coordinates with an explicit
/// predicate escalation policy.
///
/// Point equality compares exact Real coordinate values under a decision policy.
/// Keeping it here avoids each arrangement, curve, or triangulation crate
/// reimplementing coordinate comparison with different uncertainty handling.
/// One certified unequal coordinate suffices, even if another is undecided.
/// Equality requires evidence for every coordinate. Lexicographic ordering
/// retains its separate, ordered-coordinate contract.
///
/// Rational x inequality returns immediately; rational equality of x followed
/// by rational y decides directly. Otherwise searches coordinates with STRICT
/// first, continuing past Unknown to seek a certified inequality witness. Only
/// an unresolved strict pass is retried under a different requested policy.
/// A terminal result preserves Approximate and must not be used as exact
/// equality or as source/construction identity.
pub fn point2_equal_with_policy(
    left: &Point2,
    right: &Point2,
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    if let (Some(left_x), Some(right_x)) =
        (left.x.exact_rational_ref(), right.x.exact_rational_ref())
    {
        if left_x != right_x {
            crate::trace_dispatch!("hyperlimit", "point2_equal", "exact-rational-x");
            return PredicateOutcome::decided(false, Certainty::Exact, Escalation::Exact);
        }
        if let (Some(left_y), Some(right_y)) =
            (left.y.exact_rational_ref(), right.y.exact_rational_ref())
        {
            crate::trace_dispatch!("hyperlimit", "point2_equal", "exact-rational-xy");
            return PredicateOutcome::decided(
                left_y == right_y,
                Certainty::Exact,
                Escalation::Exact,
            );
        }
    }

    crate::trace_dispatch!("hyperlimit", "point2_equal", "coordinate-witnesses");
    coordinates_equal(&[(&left.x, &right.x), (&left.y, &right.y)], policy)
}

/// Conjoins coordinate equalities, searching for a sufficient false witness.
///
/// Traverses pairs in order under STRICT, retaining the first Unknown while
/// continuing to later pairs. A false comparison suffices immediately and
/// supplies its own receipt, independent of earlier equal/unknown coordinates.
/// All true comparisons join their receipts; an empty slice is Exact/Structural
/// true. Only a still-Unknown strict result triggers a second pass under a
/// different requested policy, which may consume approximate decisions.
fn coordinates_equal(pairs: &[(&Real, &Real)], policy: PredicatePolicy) -> PredicateOutcome<bool> {
    let evaluate = |policy| {
        let mut result = PredicateOutcome::decided(true, Certainty::Exact, Escalation::Structural);
        for &(left, right) in pairs {
            result = result.and(map_outcome(
                compare_reals_with_policy(left, right, policy),
                |ordering| ordering == Ordering::Equal,
            ));
            if result.value() == Some(false) {
                return result;
            }
        }
        result
    };
    // Search all coordinates for an admissible proof before consuming any
    // approximate terminal. An unrelated undecided coordinate is not a
    // dependency of a certified inequality witness.
    let certified = evaluate(PredicatePolicy::STRICT);
    if matches!(certified, PredicateOutcome::Unknown { .. }) && policy != PredicatePolicy::STRICT {
        evaluate(policy)
    } else {
        certified
    }
}

/// Compare two 3D points lexicographically by `(x, y, z)` with an explicit
/// policy.
///
/// This is the 3D counterpart to [`crate::compare_point2_lexicographic`].
/// Only Equal advances to the next coordinate; a non-equal result or Unknown
/// stops. Successful comparisons join consumed certainty/stages, so approximate
/// equality of earlier coordinates qualifies the final order too. This ordered
/// question differs from [`crate::point3_equal`]'s search for any inequality.
pub fn compare_point3_lexicographic_with_policy(
    left: &Point3,
    right: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<Ordering> {
    match compare_reals_with_policy(&left.x, &right.x, policy) {
        PredicateOutcome::Decided {
            value: Ordering::Equal,
            certainty: x_certainty,
            stage: x_stage,
        } => match compare_reals_with_policy(&left.y, &right.y, policy) {
            PredicateOutcome::Decided {
                value: Ordering::Equal,
                certainty: y_certainty,
                stage: y_stage,
            } => match compare_reals_with_policy(&left.z, &right.z, policy) {
                PredicateOutcome::Decided {
                    value,
                    certainty: z_certainty,
                    stage: z_stage,
                } => PredicateOutcome::decided(
                    value,
                    max_certainty(max_certainty(x_certainty, y_certainty), z_certainty),
                    max_stage(max_stage(x_stage, y_stage), z_stage),
                ),
                PredicateOutcome::Unknown { needed, stage } => {
                    PredicateOutcome::unknown(needed, stage)
                }
            },
            PredicateOutcome::Decided {
                value,
                certainty: y_certainty,
                stage: y_stage,
            } => PredicateOutcome::decided(
                value,
                max_certainty(x_certainty, y_certainty),
                max_stage(x_stage, y_stage),
            ),
            PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
        },
        decided_or_unknown => decided_or_unknown,
    }
}

/// Return whether two 3D points have equal coordinates with an explicit
/// predicate escalation policy.
///
/// Point equality compares exact Real coordinate values under a decision policy.
/// Keeping the 3D form beside [`crate::point2_equal`] gives callers a direct semantic
/// API for vertex identity and normal-row deduplication instead of requiring a
/// zero-radius sphere classification.
/// A certified unequal coordinate suffices; equality requires every coordinate.
/// Searches x, y, z under STRICT first, continuing past unresolved coordinates.
/// Only an unresolved strict pass is retried under a different requested policy;
/// any terminal qualification survives in the result. Coordinate equality does
/// not establish a shared source, selected root or construction identity.
pub fn point3_equal_with_policy(
    left: &Point3,
    right: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    coordinates_equal(
        &[
            (&left.x, &right.x),
            (&left.y, &right.y),
            (&left.z, &right.z),
        ],
        policy,
    )
}

/// Classifies an exact rational against zero using its total numeric ordering.
#[inline(always)]
fn exact_rational_sign(value: &Rational) -> Sign {
    match value
        .partial_cmp(&Rational::zero())
        .expect("exact rational ordering is total")
    {
        Ordering::Less => Sign::Negative,
        Ordering::Equal => Sign::Zero,
        Ordering::Greater => Sign::Positive,
    }
}

/// Ordering values, symbolic proof replay, qualification and construction controls.
#[cfg(test)]
mod tests {
    use super::*;

    /// Allows the terminal while exact and cached proofs remain preferred.
    const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

    /// Converts an integer fixture directly to an exact Real.
    fn real(value: i32) -> hyperreal::Real {
        hyperreal::Real::from(value)
    }

    /// Retains a proved unit-circle identity before supplying a separate
    /// angle-addition zero for unresolved/terminal-policy tests.
    fn terminally_unresolved_zero() -> Real {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let original = &sine * &sine + &cosine * &cosine - Real::one();
        // Preserve the original identity as a newly certified proof case.
        assert_eq!(
            original.exact_rational_normal_form(),
            Some(hyperreal::Rational::zero())
        );
        // A separate angle-addition identity retains the terminal-policy control.
        crate::test_support::terminally_unresolved_zero()
    }

    /// Checks rational sign values, Unknown in either position and positive pi/e signs.
    #[test]
    fn paired_signs_batch_exact_rationals_and_preserve_unknowns() {
        assert_eq!(
            crate::classify_real_sign_pair(&real(-1), &real(0), APPROX).value(),
            Some((Sign::Negative, Sign::Zero))
        );

        let undecidable = terminally_unresolved_zero();
        assert!(matches!(
            classify_real_sign_pair_with_policy(&real(1), &undecidable, PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            classify_real_sign_pair_with_policy(&undecidable, &real(1), PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));
        assert_eq!(
            classify_real_sign_pair_with_policy(&Real::pi(), &Real::e(), PredicatePolicy::STRICT)
                .value(),
            Some((Sign::Positive, Sign::Positive))
        );
    }

    /// Checks Less, Equal and Greater values on integers, without asserting a dispatch path.
    #[test]
    fn real_ordering_uses_exact_difference_sign() {
        assert_eq!(
            crate::compare_reals(&real(1), &real(2), APPROX).value(),
            Some(Ordering::Less)
        );
        assert_eq!(
            crate::compare_reals(&real(2), &real(2), APPROX).value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            crate::compare_reals(&real(3), &real(2), APPROX).value(),
            Some(Ordering::Greater)
        );
    }

    /// Mirrored rational chart angles must agree under either policy,
    /// while an angular perturbation of 10⁻⁵⁰ changes both coordinates.
    #[test]
    fn reflected_rational_angles_retain_exact_receipts() {
        let gap: Real = "1e-50".parse().unwrap();
        for policy in [PredicatePolicy::STRICT, APPROX] {
            for (n, d) in [(1, 3), (-1, 4), (2, 3), (5, 7), (6, 7), (8, 1), (-25, 3)] {
                let phase = Real::new(Rational::fraction(n, d).unwrap());
                let angle = Real::tau() - &phase;
                for (coordinate, expected) in [
                    (Real::sin as fn(Real) -> Real, -phase.clone().sin()),
                    (Real::cos, phase.cos()),
                ] {
                    let same = coordinate(angle.clone());
                    let near = coordinate(&angle + &gap);
                    for request in [policy, PredicatePolicy::STRICT] {
                        assert!(matches!(
                            compare_reals_with_policy(&expected, &same, request),
                            PredicateOutcome::Decided {
                                value: Ordering::Equal,
                                certainty: Certainty::Exact,
                                ..
                            }
                        ));
                        assert!(matches!(
                            compare_reals_with_policy(&expected, &near, request),
                            PredicateOutcome::Decided {
                                value: Ordering::Less | Ordering::Greater,
                                certainty: Certainty::Exact,
                                ..
                            }
                        ));
                    }
                }
            }
        }
    }

    /// Compare both coordinates after positive and negative whole turns.
    /// For nonzero algebraic a and δ here, a + δ/2 cannot be a multiple
    /// of π/2, so neither coordinate can coincide after the perturbation.
    #[test]
    fn signed_periodic_coordinates_preserve_small_angular_gaps() {
        let gap: Real = "1e-50".parse().unwrap();
        for radicand in [2, 3, 5, 6, 7, 8, 10, 11, 13, 17, 31, 97] {
            for sign in [-1, 1] {
                let phase = real(radicand).sqrt().unwrap() * real(sign);
                for turns in [-4, -1, 1, 4] {
                    let shifted = &phase + real(turns) * Real::tau();
                    for coordinate in [Real::sin, Real::cos] {
                        let value = coordinate(phase.clone());
                        let same = coordinate(shifted.clone());
                        let near = coordinate(&shifted + &gap);
                        assert!(
                            matches!(
                                compare_reals_with_policy(&value, &same, PredicatePolicy::STRICT),
                                PredicateOutcome::Decided {
                                    value: Ordering::Equal,
                                    certainty: Certainty::Exact,
                                    ..
                                }
                            ),
                            "sign {sign}, radicand {radicand}, turns {turns}"
                        );
                        assert!(
                            matches!(
                                compare_reals_with_policy(&value, &near, PredicatePolicy::STRICT),
                                PredicateOutcome::Decided {
                                    value: Ordering::Less | Ordering::Greater,
                                    certainty: Certainty::Exact,
                                    ..
                                }
                            ),
                            "sign {sign}, radicand {radicand}, turns {turns}"
                        );
                    }
                }
            }
        }
    }

    /// Checks strict equality and zero difference of two nested symbolic parameter formulas.
    #[test]
    fn exact_normal_form_resolves_nested_parameter_replay() {
        let root_two = real(2).sqrt().unwrap();
        let root_two_over_pi = (root_two.clone() / Real::pi()).unwrap();
        let half = (real(1) / real(2)).unwrap();
        let shared_offset = root_two.clone() * real(3) + half;
        let contact = (((root_two.clone() * real(4) - shared_offset.clone()) * Real::pi())
            * root_two_over_pi.clone()
            / real(4))
        .unwrap();
        let domain = (((root_two * real(2) - shared_offset) * Real::pi()) * root_two_over_pi
            / real(4))
        .unwrap()
            + real(1);

        assert_eq!(
            compare_reals_with_policy(&contact, &domain, PredicatePolicy::STRICT).value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            classify_real_sign_with_policy(&(contact - domain), PredicatePolicy::STRICT).value(),
            Some(Sign::Zero)
        );
    }

    /// Checks that a 2^-600 residual is proved positive and retained in scalar
    /// facts, with exact Structural receipts on warm and fresh comparisons/equality.
    #[test]
    fn exact_normal_form_precedes_terminal_approximate_equality() {
        // Rebuild the symbolic cancellation plus a positive residual for cold comparisons.
        let fresh_positive = || {
            let root_two = real(2).sqrt().unwrap();
            let root_two_over_pi = (root_two.clone() / Real::pi()).unwrap();
            let half = (real(1) / real(2)).unwrap();
            let shared_offset = root_two.clone() * real(3) + half;
            let contact = (((root_two.clone() * real(4) - shared_offset.clone()) * Real::pi())
                * root_two_over_pi.clone()
                / real(4))
            .unwrap();
            let domain = (((root_two * real(2) - shared_offset) * Real::pi()) * root_two_over_pi
                / real(4))
            .unwrap()
                + real(1);
            let tiny = real(2).powi_i64(-600).unwrap();
            contact - domain + tiny
        };
        let positive = fresh_positive();

        assert_eq!(positive.immediate_sign(), None);
        assert_eq!(
            classify_real_sign_with_policy(&positive, APPROX),
            PredicateOutcome::decided(Sign::Positive, Certainty::Exact, Escalation::Structural)
        );
        // The first symbolic proof must be retained, not recomputed or
        // replaced by terminal approximate equality on a later query.
        assert_eq!(
            positive.immediate_sign(),
            Some(hyperreal::RealSign::Positive)
        );
        assert_eq!(
            compare_reals_with_policy(&positive, &Real::zero(), APPROX),
            PredicateOutcome::decided(Ordering::Greater, Certainty::Exact, Escalation::Structural)
        );
        assert_eq!(
            compare_reals_with_policy(&fresh_positive(), &Real::zero(), APPROX),
            PredicateOutcome::decided(Ordering::Greater, Certainty::Exact, Escalation::Structural)
        );

        let left = Point2::new(positive, Real::zero());
        let right = Point2::new(Real::zero(), Real::zero());
        assert_eq!(
            point2_equal_with_policy(&left, &right, APPROX),
            PredicateOutcome::decided(false, Certainty::Exact, Escalation::Structural)
        );
        assert_eq!(
            point2_equal_with_policy(&Point2::new(fresh_positive(), Real::zero()), &right, APPROX),
            PredicateOutcome::decided(false, Certainty::Exact, Escalation::Structural)
        );
    }

    /// Checks y ordering after equal x values.
    #[test]
    fn point2_lexicographic_ordering_uses_y_as_tie_breaker() {
        let left = Point2::new(real(1), real(4));
        let right = Point2::new(real(1), real(5));

        assert_eq!(
            crate::compare_point2_lexicographic(&left, &right, APPROX).value(),
            Some(Ordering::Less)
        );
    }

    /// Checks rational equal/unequal points and a matching symbolic y coordinate.
    #[test]
    fn point2_equal_uses_exact_coordinate_ordering() {
        let left = Point2::new(real(1), real(4));
        let same = Point2::new(real(1), real(4));
        let different = Point2::new(real(1), real(5));

        assert_eq!(
            crate::point2_equal(&left, &same, APPROX).value(),
            Some(true)
        );
        assert_eq!(
            crate::point2_equal(&left, &different, APPROX).value(),
            Some(false)
        );
        assert_eq!(
            crate::point2_equal(&left, &Point2::new(real(2), real(4)), APPROX).value(),
            Some(false)
        );

        let symbolic_left = Point2::new(real(1), Real::pi());
        let symbolic_same = Point2::new(real(1), Real::pi());
        assert_eq!(
            point2_equal_with_policy(&symbolic_left, &symbolic_same, PredicatePolicy::STRICT)
                .value(),
            Some(true)
        );
    }

    /// Checks z ordering after equal x and y values.
    #[test]
    fn point3_lexicographic_ordering_uses_z_as_second_tie_breaker() {
        let left = Point3::new(real(1), real(4), real(6));
        let right = Point3::new(real(1), real(4), real(7));

        assert_eq!(
            crate::compare_point3_lexicographic(&left, &right, APPROX).value(),
            Some(Ordering::Less)
        );
    }

    /// Checks equal rational spatial points and a differing z coordinate.
    #[test]
    fn point3_equal_uses_exact_coordinate_ordering() {
        let left = Point3::new(real(1), real(4), real(6));
        let same = Point3::new(real(1), real(4), real(6));
        let different = Point3::new(real(1), real(4), real(7));

        assert_eq!(
            crate::point3_equal(&left, &same, APPROX).value(),
            Some(true)
        );
        assert_eq!(
            crate::point3_equal(&left, &different, APPROX).value(),
            Some(false)
        );
    }

    /// Checks bound/min/max/clamp values, reversed-bound rejection and strict
    /// unresolved decisions at bound ordering and each value-bound comparison.
    #[test]
    fn real_min_max_clamp_and_bounds_use_order_predicates() {
        let low = real(1);
        let mid = real(2);
        let high = real(3);

        assert_eq!(crate::real_le(&low, &mid, APPROX).value(), Some(true));
        assert_eq!(crate::real_ge(&high, &mid, APPROX).value(), Some(true));
        assert_eq!(crate::real_min(&high, &low, APPROX).value(), Some(&low));
        assert_eq!(crate::real_min(&low, &high, APPROX).value(), Some(&low));
        assert_eq!(crate::real_max(&high, &low, APPROX).value(), Some(&high));
        assert_eq!(crate::real_max(&low, &high, APPROX).value(), Some(&high));
        assert_eq!(
            crate::real_clamp(mid.clone(), &low, &high, APPROX),
            PredicateOutcome::decided(RealClamp::Clamped(mid), Certainty::Exact, Escalation::Exact)
        );
        assert_eq!(
            crate::real_clamp(real(0), &low, &high, APPROX),
            PredicateOutcome::decided(
                RealClamp::Clamped(low.clone()),
                Certainty::Exact,
                Escalation::Exact
            )
        );
        assert_eq!(
            crate::real_clamp(real(4), &low, &high, APPROX),
            PredicateOutcome::decided(
                RealClamp::Clamped(high),
                Certainty::Exact,
                Escalation::Exact
            )
        );

        assert_eq!(
            real_clamp_with_policy(real(2), &real(3), &real(1), PredicatePolicy::STRICT),
            PredicateOutcome::decided(
                RealClamp::ReversedBounds,
                Certainty::Exact,
                Escalation::Exact
            )
        );

        let unresolved = terminally_unresolved_zero();
        assert!(matches!(
            real_clamp_with_policy(real(1), &unresolved, &real(0), PredicatePolicy::STRICT,),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            real_clamp_with_policy(real(0), &unresolved, &real(10), PredicatePolicy::STRICT,),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            real_clamp_with_policy(
                unresolved.clone(),
                &real(0),
                &real(10),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            real_clamp_with_policy(unresolved, &real(-10), &real(0), PredicatePolicy::STRICT,),
            PredicateOutcome::Unknown { .. }
        ));
    }

    /// Checks lexicographic early decisions/Unknowns and selected certificate,
    /// sign and rank mappings; it does not instrument dispatch counts.
    #[test]
    fn lexicographic_unknowns_and_ranking_helpers_cover_all_stages() {
        let unresolved = terminally_unresolved_zero();
        let zero = Real::zero();

        assert!(matches!(
            compare_point2_lexicographic_with_policy(
                &Point2::new(zero.clone(), unresolved.clone()),
                &Point2::new(zero.clone(), zero.clone()),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert_eq!(
            compare_point2_lexicographic_with_policy(
                &Point2::new(real(-1), zero.clone()),
                &Point2::new(real(1), zero.clone()),
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(Ordering::Less)
        );

        assert_eq!(
            compare_point3_lexicographic_with_policy(
                &Point3::new(zero.clone(), real(-1), zero.clone()),
                &Point3::new(zero.clone(), real(1), zero.clone()),
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(Ordering::Less)
        );
        assert_eq!(
            compare_point3_lexicographic_with_policy(
                &Point3::new(real(-1), zero.clone(), zero.clone()),
                &Point3::new(real(1), zero.clone(), zero.clone()),
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(Ordering::Less)
        );
        assert!(matches!(
            compare_point3_lexicographic_with_policy(
                &Point3::new(zero.clone(), unresolved.clone(), zero.clone()),
                &Point3::new(zero.clone(), zero.clone(), zero.clone()),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            compare_point3_lexicographic_with_policy(
                &Point3::new(zero.clone(), zero.clone(), unresolved),
                &Point3::new(zero.clone(), zero.clone(), zero),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));

        assert_eq!(
            ordering_certificate_stage(RealOrderingCertificate::ExactRationalComparison),
            Escalation::Exact
        );
        assert_eq!(ordering_from_sign(Sign::Negative), Ordering::Less);
        assert_eq!(ordering_from_sign(Sign::Zero), Ordering::Equal);
        assert_eq!(ordering_from_sign(Sign::Positive), Ordering::Greater);
        assert_eq!(exact_rational_sign(&Rational::new(-1)), Sign::Negative);
        assert_eq!(exact_rational_sign(&Rational::zero()), Sign::Zero);
        assert_eq!(exact_rational_sign(&Rational::new(1)), Sign::Positive);
        assert_eq!(
            max_certainty(Certainty::Exact, Certainty::Filtered),
            Certainty::Filtered
        );
        assert_eq!(
            max_certainty(Certainty::Exact, Certainty::Approximate),
            Certainty::Approximate
        );
        assert_eq!(
            max_stage(Escalation::Structural, Escalation::Filter),
            Escalation::Filter
        );
        assert_eq!(
            max_stage(Escalation::Exact, Escalation::Refined),
            Escalation::Refined
        );
        assert_eq!(
            max_stage(Escalation::Exact, Escalation::Undecided),
            Escalation::Undecided
        );
    }

    /// Checks the reciprocal relation for two, canonical zero failure and strict
    /// Unknown propagation; no refinement-reuse count is asserted.
    #[test]
    fn reciprocal_reuses_the_policy_nonzero_decision() {
        let reciprocal = crate::reciprocal_real(&real(2), APPROX)
            .value()
            .expect("the reciprocal is decided")
            .expect("two is nonzero");
        assert_eq!(
            crate::compare_reals(&(real(2) * reciprocal), &real(1), APPROX).value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            crate::reciprocal_real(&real(0), APPROX),
            PredicateOutcome::decided(
                Err(Problem::DivideByZero),
                Certainty::Exact,
                Escalation::Structural
            )
        );

        let undecidable = terminally_unresolved_zero();
        assert!(matches!(
            reciprocal_real_with_policy(&undecidable, PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));
    }
}
