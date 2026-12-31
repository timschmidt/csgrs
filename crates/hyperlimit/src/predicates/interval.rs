//! Closed-interval classifiers over exact Real endpoints with explicit policy.
//!
//! The functions here classify Real ranges by policy-controlled comparisons of
//! endpoints and queried values. They are intentionally Real predicates, not bounding
//! box or sweep-line data structures; higher crates own those objects and call
//! this module for interval decisions and their certainty receipts.
//!
//! Decided results join the weakest consumed certainty and highest stage rank.
//! They can be approximate under a terminal-permitting policy. The first
//! unresolved comparison stops the classifier and returns that child's hint
//! and stage, without an earlier decision history or source provenance.

use crate::predicate::{Certainty, PredicatePolicy};
use crate::predicates::decision::{DecisionTrace, UnknownDecision, decided};
use core::cmp::Ordering;

use crate::classify::{ClosedIntervalIntersection, RealIntervalLocation};
use crate::predicate::PredicateOutcome;
use crate::predicates::order::compare_reals_with_policy;
use hyperreal::Real;

/// Classify `value` relative to a closed interval with an explicit predicate
/// escalation policy.
///
/// Endpoints may be supplied in either order; this function first normalizes
/// them by policy-controlled Real comparison. The result is useful for segment parameter
/// checks, bounding-box point tests, and candidate filtering in arrangement or
/// triangulation code. The interval itself is not a geometric object here.
/// Interval tests are candidate filters; final topology must still be certified
/// by geometric predicates with admissible certainty.
///
/// A certified order lets a comparison at or below the lower endpoint
/// finish the test. With approximate order, compare against both endpoints.
/// In that case exclusion needs two strict comparisons in the same
/// direction. Two matches give AtLowerEndpoint, as for a singleton. Decided
/// results preserve the weakest consumed certainty, including Approximate;
/// an unresolved child is forwarded without further comparisons.
pub fn classify_real_closed_interval_with_policy(
    value: &Real,
    first: &Real,
    second: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<RealIntervalLocation> {
    let mut trace = DecisionTrace::default();
    let (lower, upper) = match ordered_pair(first, second, policy, &mut trace) {
        Ok(pair) => pair,
        Err(unknown) => return unknown.into_outcome(),
    };

    let certified_order = trace.certainty != Certainty::Approximate;
    let lower_cmp = match decided(compare_reals_with_policy(value, lower, policy), &mut trace) {
        Ok(ordering) => ordering,
        Err(unknown) => return unknown.into_outcome(),
    };
    use Ordering::{Equal, Greater, Less};
    if certified_order && lower_cmp != Greater {
        let location = if lower_cmp == Less {
            RealIntervalLocation::Below
        } else {
            RealIntervalLocation::AtLowerEndpoint
        };
        return PredicateOutcome::decided(location, trace.certainty, trace.stage);
    }
    let upper_cmp = match decided(compare_reals_with_policy(value, upper, policy), &mut trace) {
        Ok(ordering) => ordering,
        Err(unknown) => return unknown.into_outcome(),
    };
    let location = match (lower_cmp, upper_cmp) {
        (Less, Less) => RealIntervalLocation::Below,
        (Greater, Greater) => RealIntervalLocation::Above,
        (Equal, Less | Equal) | (Less, Equal) => RealIntervalLocation::AtLowerEndpoint,
        (Equal, Greater) | (Greater, Equal) => RealIntervalLocation::AtUpperEndpoint,
        (Less, Greater) | (Greater, Less) => RealIntervalLocation::Interior,
    };
    PredicateOutcome::decided(location, trace.certainty, trace.stage)
}

/// Return whether `value` lies in a closed interval with an explicit predicate
/// escalation policy.
///
/// Accepts either endpoint order and includes both boundaries. Maps the
/// location classifier without discarding its certainty, stage or Unknown.
pub fn real_in_closed_interval_with_policy(
    value: &Real,
    first: &Real,
    second: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    match classify_real_closed_interval_with_policy(value, first, second, policy) {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => PredicateOutcome::decided(value.is_inside_or_boundary(), certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Classify two closed Real intervals with an explicit predicate escalation
/// policy.
///
/// Endpoint order does not matter for either interval. `Touching` means the
/// normalized upper endpoint of one equals the other's lower endpoint.
/// The remaining nonseparated case is Overlapping. For positive-length inputs
/// these distinguish singleton contact from positive-length intersection.
///
/// A zero-length interval strictly inside another is also Overlapping (for
/// example `[1,1]` and `[0,2]`), despite their singleton intersection. The
/// public result drops the internal zero-extent flag, so this label alone is
/// insufficient evidence for positive-length overlap. This is a limitation
/// of the current classification, not a proof of a larger intersection.
/// If either input order is approximate, separation requires every pair
/// of endpoints across the two intervals to agree on a strict direction.
/// Certainty and stage survive the projection, including approximate results.
pub fn classify_closed_interval_intersection_with_policy(
    first_start: &Real,
    first_end: &Real,
    second_start: &Real,
    second_end: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<ClosedIntervalIntersection> {
    match classify_closed_interval_intersection_with_extent_policy(
        first_start,
        first_end,
        second_start,
        second_end,
        policy,
    ) {
        PredicateOutcome::Decided {
            value: (relation, _),
            certainty,
            stage,
        } => PredicateOutcome::decided(relation, certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Internal interval report that retains whether either input has zero extent.
///
/// AABB classifiers need this fact in addition to the overlap relation. Keeping
/// it in the interval normalization pass avoids repeating the same endpoint
/// comparisons. The Boolean is true if either normalization comparison returns
/// Equal; under an approximate policy it carries the outcome's qualification.
///
/// Normalize the first interval and then the second. Approximate order
/// requires checking the original endpoints for separation. Otherwise
/// compare first upper against second lower, and only if greater
/// compare second upper against first lower. Less separates, Equal
/// touches, and two Greater results give Overlapping even for a contained
/// point interval. Return the first Unknown unchanged. Successful paths
/// join all consumed receipts.
pub(crate) fn classify_closed_interval_intersection_with_extent_policy(
    first_start: &Real,
    first_end: &Real,
    second_start: &Real,
    second_end: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<(ClosedIntervalIntersection, bool)> {
    let mut trace = DecisionTrace::default();
    let (first_lower, first_upper, first_zero_extent) =
        match ordered_pair_with_zero_extent(first_start, first_end, policy, &mut trace) {
            Ok(pair) => pair,
            Err(unknown) => return unknown.into_outcome(),
        };
    let (second_lower, second_upper, second_zero_extent) =
        match ordered_pair_with_zero_extent(second_start, second_end, policy, &mut trace) {
            Ok(pair) => pair,
            Err(unknown) => return unknown.into_outcome(),
        };
    let zero_extent = first_zero_extent || second_zero_extent;
    if trace.certainty == Certainty::Approximate {
        // An approximate order may put the true extremum at either end.
        // Opposite strict directions rule out separation and end contact.
        let (mut less, mut greater, mut equal) = (false, false, false);
        for (a, b) in [
            (first_upper, second_lower),
            (first_lower, second_upper),
            (first_lower, second_lower),
            (first_upper, second_upper),
        ] {
            match decided(compare_reals_with_policy(a, b, policy), &mut trace) {
                Ok(Ordering::Less) => less = true,
                Ok(Ordering::Greater) => greater = true,
                Ok(Ordering::Equal) => equal = true,
                Err(unknown) => return unknown.into_outcome(),
            }
            if less && greater {
                break;
            }
        }
        let relation = if less && greater {
            ClosedIntervalIntersection::Overlapping
        } else if equal {
            ClosedIntervalIntersection::Touching
        } else {
            ClosedIntervalIntersection::Disjoint
        };
        return PredicateOutcome::decided((relation, zero_extent), trace.certainty, trace.stage);
    }

    match decided(
        compare_reals_with_policy(first_upper, second_lower, policy),
        &mut trace,
    ) {
        Ok(Ordering::Less) => {
            return PredicateOutcome::decided(
                (ClosedIntervalIntersection::Disjoint, zero_extent),
                trace.certainty,
                trace.stage,
            );
        }
        Ok(Ordering::Equal) => {
            return PredicateOutcome::decided(
                (ClosedIntervalIntersection::Touching, zero_extent),
                trace.certainty,
                trace.stage,
            );
        }
        Ok(Ordering::Greater) => {}
        Err(unknown) => return unknown.into_outcome(),
    }

    match decided(
        compare_reals_with_policy(second_upper, first_lower, policy),
        &mut trace,
    ) {
        Ok(Ordering::Less) => PredicateOutcome::decided(
            (ClosedIntervalIntersection::Disjoint, zero_extent),
            trace.certainty,
            trace.stage,
        ),
        Ok(Ordering::Equal) => PredicateOutcome::decided(
            (ClosedIntervalIntersection::Touching, zero_extent),
            trace.certainty,
            trace.stage,
        ),
        Ok(Ordering::Greater) => PredicateOutcome::decided(
            (ClosedIntervalIntersection::Overlapping, zero_extent),
            trace.certainty,
            trace.stage,
        ),
        Err(unknown) => unknown.into_outcome(),
    }
}

/// Return whether two closed Real intervals intersect with an explicit
/// predicate escalation policy.
///
/// Maps Touching and Overlapping to true, including contained singleton
/// intervals. Retains the classifier's qualification and unresolved outcome.
pub fn closed_intervals_intersect_with_policy(
    first_start: &Real,
    first_end: &Real,
    second_start: &Real,
    second_end: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    match classify_closed_interval_intersection_with_policy(
        first_start,
        first_end,
        second_start,
        second_end,
        policy,
    ) {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => PredicateOutcome::decided(value.intersects(), certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Borrows endpoints in decided ascending order, omitting the zero-extent flag.
///
/// Updates the local receipt on success; forwards an unresolved comparison.
fn ordered_pair<'a>(
    first: &'a Real,
    second: &'a Real,
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Result<(&'a Real, &'a Real), UnknownDecision> {
    let (lower, upper, _) = ordered_pair_with_zero_extent(first, second, policy, trace)?;
    Ok((lower, upper))
}

/// Orders borrowed endpoints and reports whether their policy comparison is Equal.
///
/// Greater swaps references; Less and Equal preserve input order. Joins a
/// decided comparison into `trace`, while Unknown leaves the trace untouched.
/// The Boolean is not an unqualified equality proof if the receipt is Approximate.
fn ordered_pair_with_zero_extent<'a>(
    first: &'a Real,
    second: &'a Real,
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Result<(&'a Real, &'a Real, bool), UnknownDecision> {
    Ok(
        match decided(compare_reals_with_policy(first, second, policy), trace)? {
            Ordering::Greater => (second, first, false),
            Ordering::Less => (first, second, false),
            Ordering::Equal => (first, second, true),
        },
    )
}

/// Interval locations, separating comparisons and receipt aggregation controls.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::predicate::RefinementNeed;
    use crate::predicate::{Certainty, Escalation};
    use crate::predicates::decision::{certainty_rank, max_certainty, max_stage, stage_rank};

    /// Terminal-permitting policy used by the exact integer wrapper fixtures.
    const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

    /// Converts an integer fixture to an exact Real.
    fn real(value: i32) -> hyperreal::Real {
        hyperreal::Real::from(value)
    }

    /// Retains the now-proved unit-circle identity and returns a separate
    /// angle-addition zero for strict unresolved-comparison controls.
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

    /// Checks lower endpoint, reversed-order interior, above and included upper values.
    #[test]
    fn real_interval_classifies_ordered_and_reversed_endpoints() {
        assert_eq!(
            crate::classify_real_closed_interval(&real(1), &real(1), &real(4), APPROX).value(),
            Some(RealIntervalLocation::AtLowerEndpoint)
        );
        assert_eq!(
            crate::classify_real_closed_interval(&real(3), &real(4), &real(1), APPROX).value(),
            Some(RealIntervalLocation::Interior)
        );
        assert_eq!(
            crate::classify_real_closed_interval(&real(5), &real(1), &real(4), APPROX).value(),
            Some(RealIntervalLocation::Above)
        );
        assert_eq!(
            crate::real_in_closed_interval(&real(4), &real(1), &real(4), APPROX).value(),
            Some(true)
        );
    }

    /// Checks positive-length disjoint, touching and overlapping fixtures plus
    /// the Boolean wrapper on reversed endpoints, comparing values only.
    #[test]
    fn closed_interval_intersection_distinguishes_disjoint_touching_and_overlap() {
        assert_eq!(
            crate::classify_closed_interval_intersection(
                &real(0),
                &real(1),
                &real(2),
                &real(3),
                APPROX
            )
            .value(),
            Some(ClosedIntervalIntersection::Disjoint)
        );
        assert_eq!(
            crate::classify_closed_interval_intersection(
                &real(0),
                &real(2),
                &real(2),
                &real(3),
                APPROX
            )
            .value(),
            Some(ClosedIntervalIntersection::Touching)
        );
        assert_eq!(
            crate::classify_closed_interval_intersection(
                &real(0),
                &real(3),
                &real(2),
                &real(4),
                APPROX
            )
            .value(),
            Some(ClosedIntervalIntersection::Overlapping)
        );
        assert_eq!(
            crate::closed_intervals_intersect(&real(4), &real(2), &real(1), &real(2), APPROX)
                .value(),
            Some(true)
        );
    }

    /// Checks every location label and an outside Boolean under strict policy.
    #[test]
    fn real_interval_covers_every_location_and_boolean_result() {
        for (value, expected) in [
            (-1, RealIntervalLocation::Below),
            (0, RealIntervalLocation::AtLowerEndpoint),
            (1, RealIntervalLocation::Interior),
            (2, RealIntervalLocation::AtUpperEndpoint),
            (3, RealIntervalLocation::Above),
        ] {
            assert_eq!(
                classify_real_closed_interval_with_policy(
                    &real(value),
                    &real(0),
                    &real(2),
                    PredicatePolicy::STRICT,
                )
                .value(),
                Some(expected),
            );
        }

        assert_eq!(
            real_in_closed_interval_with_policy(
                &real(-1),
                &real(0),
                &real(2),
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(false),
        );
    }

    /// Places an unresolved zero at normalization and separating comparisons.
    /// Checks Unknown presence, not its particular hint, stage or dispatch count.
    #[test]
    fn interval_classifiers_preserve_unknowns_at_each_comparison_stage() {
        /// Tests the outcome variant without consuming or comparing failure details.
        fn is_unknown<T>(outcome: PredicateOutcome<T>) -> bool {
            matches!(outcome, PredicateOutcome::Unknown { .. })
        }

        let unresolved = terminally_unresolved_zero();

        // Endpoint normalization, lower comparison, and upper comparison.
        assert!(is_unknown(classify_real_closed_interval_with_policy(
            &real(0),
            &unresolved,
            &real(0),
            PredicatePolicy::STRICT,
        )));
        assert!(is_unknown(classify_real_closed_interval_with_policy(
            &unresolved,
            &real(0),
            &real(1),
            PredicatePolicy::STRICT,
        )));
        assert!(is_unknown(classify_real_closed_interval_with_policy(
            &unresolved,
            &real(-1),
            &real(0),
            PredicatePolicy::STRICT,
        )));
        assert!(is_unknown(real_in_closed_interval_with_policy(
            &unresolved,
            &real(0),
            &real(1),
            PredicatePolicy::STRICT,
        )));

        // First normalization, second normalization, first separating
        // comparison, and the reverse separating comparison.
        assert!(is_unknown(
            classify_closed_interval_intersection_with_policy(
                &unresolved,
                &real(0),
                &real(1),
                &real(2),
                PredicatePolicy::STRICT,
            )
        ));
        assert!(is_unknown(
            classify_closed_interval_intersection_with_policy(
                &real(1),
                &real(2),
                &unresolved,
                &real(0),
                PredicatePolicy::STRICT,
            )
        ));
        assert!(is_unknown(
            classify_closed_interval_intersection_with_policy(
                &real(-1),
                &unresolved,
                &real(0),
                &real(1),
                PredicatePolicy::STRICT,
            )
        ));
        assert!(is_unknown(
            classify_closed_interval_intersection_with_policy(
                &unresolved,
                &real(2),
                &real(-1),
                &real(0),
                PredicatePolicy::STRICT,
            )
        ));
        assert!(is_unknown(closed_intervals_intersect_with_policy(
            &real(-1),
            &unresolved,
            &real(0),
            &real(1),
            PredicatePolicy::STRICT,
        )));
    }

    /// Exercises reverse separation/contact and a disjoint Boolean with reversed bounds.
    #[test]
    fn reverse_interval_separation_and_contact_are_distinguished() {
        assert_eq!(
            classify_closed_interval_intersection_with_policy(
                &real(2),
                &real(3),
                &real(0),
                &real(1),
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(ClosedIntervalIntersection::Disjoint),
        );
        assert_eq!(
            classify_closed_interval_intersection_with_policy(
                &real(1),
                &real(3),
                &real(0),
                &real(1),
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(ClosedIntervalIntersection::Touching),
        );
        assert_eq!(
            closed_intervals_intersect_with_policy(
                &real(3),
                &real(2),
                &real(1),
                &real(0),
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(false),
        );
    }

    /// Checks every certainty/stage rank pair, one trace update and Unknown rejection.
    #[test]
    fn decision_trace_rankings_are_total() {
        let certainties = [
            Certainty::Exact,
            Certainty::Filtered,
            Certainty::Approximate,
        ];
        for left in certainties {
            for right in certainties {
                assert_eq!(
                    certainty_rank(max_certainty(left, right)),
                    certainty_rank(left).max(certainty_rank(right)),
                );
            }
        }

        let stages = [
            Escalation::Structural,
            Escalation::Filter,
            Escalation::Exact,
            Escalation::Refined,
            Escalation::Undecided,
        ];
        for left in stages {
            for right in stages {
                assert_eq!(
                    stage_rank(max_stage(left, right)),
                    stage_rank(left).max(stage_rank(right)),
                );
            }
        }

        let mut trace = DecisionTrace::default();
        assert!(matches!(
            decided(
                PredicateOutcome::decided(7_u8, Certainty::Filtered, Escalation::Filter),
                &mut trace,
            ),
            Ok(7)
        ));
        assert_eq!(trace.certainty, Certainty::Filtered);
        assert_eq!(trace.stage, Escalation::Filter);
        assert!(
            decided::<u8>(
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided),
                &mut trace,
            )
            .is_err()
        );
    }

    /// The displaced endpoint is on the closed interval in both input
    /// orders. A terminal tie in normalization cannot erase that endpoint.
    #[test]
    fn terminal_extent_keeps_endpoint_membership() {
        let zero = real(0);
        for (sign, location) in [
            (-1, RealIntervalLocation::AtLowerEndpoint),
            (1, RealIntervalLocation::AtUpperEndpoint),
        ] {
            let (delta, hidden) = crate::test_support::terminal_displacement(sign);
            for (a, b) in [(&zero, &hidden), (&hidden, &zero)] {
                let classify = |policy| crate::classify_real_closed_interval(&delta, a, b, policy);
                let strict = classify(PredicatePolicy::STRICT);
                assert!(matches!(strict, PredicateOutcome::Unknown { .. }));
                assert_eq!(
                    classify(APPROX),
                    PredicateOutcome::decided(
                        location,
                        Certainty::Approximate,
                        Escalation::Refined
                    )
                );
                assert_eq!(
                    crate::real_in_closed_interval(&delta, a, b, APPROX).value(),
                    Some(true)
                );
                assert_eq!(classify(PredicatePolicy::STRICT), strict);
            }
        }
    }

    /// A singleton probe touches the displaced endpoint even when the
    /// interval appears collapsed. Check both corner and operand orders.
    #[test]
    fn terminal_extent_keeps_singleton_intersection() {
        let zero = real(0);
        for sign in [-1, 1] {
            let (delta, hidden) = crate::test_support::terminal_displacement(sign);
            for (a, b) in [(&zero, &hidden), (&hidden, &zero)] {
                for (l, h, r, s) in [(a, b, &delta, &delta), (&delta, &delta, a, b)] {
                    assert_eq!(
                        crate::classify_closed_interval_intersection(l, h, r, s, APPROX),
                        PredicateOutcome::decided(
                            ClosedIntervalIntersection::Touching,
                            Certainty::Approximate,
                            Escalation::Refined
                        )
                    );
                    assert_eq!(
                        crate::closed_intervals_intersect(l, h, r, s, APPROX).value(),
                        Some(true)
                    );
                }
            }
        }
    }

    /// Approximate endpoint order still permits disjointness on either
    /// side and containment in a strictly larger interval.
    #[test]
    fn terminal_extent_checks_both_directions_before_rejecting() {
        let zero = real(0);
        let (_, hidden) = crate::test_support::terminal_displacement(1);
        for (a, b) in [(&zero, &hidden), (&hidden, &zero)] {
            for (outside, expected) in [
                (-1, RealIntervalLocation::Below),
                (1, RealIntervalLocation::Above),
            ] {
                let q = real(outside);
                assert_eq!(
                    crate::classify_real_closed_interval(&q, a, b, APPROX),
                    PredicateOutcome::decided(
                        expected,
                        Certainty::Approximate,
                        Escalation::Refined
                    )
                );
                assert_eq!(
                    crate::classify_closed_interval_intersection(a, b, &q, &q, APPROX),
                    PredicateOutcome::decided(
                        ClosedIntervalIntersection::Disjoint,
                        Certainty::Approximate,
                        Escalation::Refined
                    )
                );
            }
            assert_eq!(
                crate::classify_closed_interval_intersection(a, b, &real(-1), &real(1), APPROX),
                PredicateOutcome::decided(
                    ClosedIntervalIntersection::Overlapping,
                    Certainty::Approximate,
                    Escalation::Refined
                )
            );
        }
    }

    /// A qualified order uses up to four cross comparisons. Certified
    /// disjoint intervals retain the one-comparison separation path.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn terminal_extent_cross_comparison_counts() {
        use hyperreal::dispatch_trace;
        let zero = real(0);
        let (_, hidden) = crate::test_support::terminal_displacement(-1);
        for (bound, policy, count) in [
            (&zero, APPROX, 3),
            (&zero, PredicatePolicy::STRICT, 3),
            (&hidden, APPROX, 6),
        ] {
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(|| {
                crate::closed_intervals_intersect(&zero, bound, &real(1), &real(2), policy)
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(result.value(), Some(false));
            assert_eq!(trace.operation_count("hyperlimit", "compare_reals"), count);
        }
    }
}
