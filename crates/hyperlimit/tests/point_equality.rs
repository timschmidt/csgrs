//! A different coordinate proves inequality even when another is undecided.
//!
//! These controls separate the coordinate-equality witness search from the
//! ordered dependencies of lexicographic comparison, and retain a symbolic
//! identity whose equality is now certified.
use hyperlimit::{Certainty, Point2, Point3, PredicateOutcome, PredicatePolicy, Real};

/// Builds sin²(e)+cos²(e)-1, retained as the original exact-equality fixture.
fn original_unit_circle_zero() -> Real {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    &sine * &sine + &cosine * &cosine - Real::one()
}

/// Share the angle-addition fixture with scalar and composite policy tests.
#[path = "../src/test_support/terminal.rs"]
mod terminal;
use terminal::terminally_unresolved_zero as unknown_zero;

/// Checks a later certified unequal coordinate under strict/approximate/strict
/// policies, rebuilding inputs each iteration rather than testing shared-cache replay.
#[test]
fn point_inequality_uses_any_certified_coordinate_witness() {
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let unknown = unknown_zero();
        let left = Point2::new(unknown.clone(), Real::one());
        let right = Point2::new(Real::zero(), Real::zero());
        assert!(matches!(
            hyperlimit::point2_equal(&left, &right, policy),
            PredicateOutcome::Decided {
                value: false,
                certainty: Certainty::Exact | Certainty::Filtered,
                ..
            }
        ));
        let left = Point3::new(unknown.clone(), unknown, Real::one());
        let right = Point3::new(Real::zero(), Real::zero(), Real::zero());
        assert!(matches!(
            hyperlimit::point3_equal(&left, &right, policy),
            PredicateOutcome::Decided {
                value: false,
                certainty: Certainty::Exact | Certainty::Filtered,
                ..
            }
        ));
    }
}

/// Checks that unresolved equality needs all coordinates, while unresolved x
/// prevents lexicographic order even when y is provably different.
#[test]
fn equality_still_needs_all_coordinates_and_ordering_keeps_its_contract() {
    let left = Point2::new(unknown_zero(), Real::zero());
    let right = Point2::new(Real::zero(), Real::zero());
    assert!(matches!(
        hyperlimit::point2_equal(&left, &right, PredicatePolicy::STRICT),
        PredicateOutcome::Unknown { .. }
    ));
    let different_y = Point2::new(left.x.clone(), Real::one());
    assert!(matches!(
        hyperlimit::compare_point2_lexicographic(&different_y, &right, PredicatePolicy::STRICT),
        PredicateOutcome::Unknown { .. }
    ));
}

/// Reuses the original identity through strict/approximate/strict queries and
/// requires certified point equality, lexicographic order and spatial inequality.
#[test]
fn original_unit_circle_points_now_have_certified_equality_and_order() {
    let left = Point2::new(original_unit_circle_zero(), Real::zero());
    let right = Point2::new(Real::zero(), Real::zero());
    let different_y = Point2::new(left.x.clone(), Real::one());
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        assert!(matches!(
            hyperlimit::point2_equal(&left, &right, policy),
            PredicateOutcome::Decided {
                value: true,
                certainty: Certainty::Exact | Certainty::Filtered,
                ..
            }
        ));
        assert!(matches!(
            hyperlimit::compare_point2_lexicographic(&different_y, &right, policy),
            PredicateOutcome::Decided {
                value: core::cmp::Ordering::Greater,
                certainty: Certainty::Exact | Certainty::Filtered,
                ..
            }
        ));
        let left3 = Point3::new(left.x.clone(), left.x.clone(), Real::one());
        let right3 = Point3::new(Real::zero(), Real::zero(), Real::zero());
        assert!(matches!(
            hyperlimit::point3_equal(&left3, &right3, policy),
            PredicateOutcome::Decided {
                value: false,
                certainty: Certainty::Exact | Certainty::Filtered,
                ..
            }
        ));
    }
}

/// Rotate (4,3)/5 by the direction (12,5)/13. The result is (33,56)/65,
/// so its first-quadrant half angle has direction (7,4)/√65. Require
/// exact point equality and compare the ordinate after a 2⁻⁶⁰⁰ change.
/// Rebuild for each policy, including a serialized replay when enabled.
#[test]
fn atan_sum_point_equality_and_order() {
    use core::cmp::Ordering;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let first = (Real::from(3) / Real::from(4)).unwrap().atan().unwrap();
        let second = (Real::from(5) / Real::from(12)).unwrap().atan().unwrap();
        let a = ((first + second) / Real::from(2)).unwrap();
        let length = Real::from(65).sqrt().unwrap();
        let point = Point2::new(&length * a.clone().cos(), length * a.sin());
        let check = |point: &Point2| {
            let target = Point2::new(Real::from(7), Real::from(4));
            let equality = hyperlimit::point2_equal(point, &target, policy);
            assert!(
                matches!(
                    equality,
                    PredicateOutcome::Decided {
                        value: true,
                        certainty: Certainty::Exact,
                        ..
                    }
                ),
                "{equality:?}"
            );
            let tiny = Real::from(2).powi_i64(-600).unwrap();
            for (dy, expected) in [
                (-&tiny, Ordering::Greater),
                (Real::zero(), Ordering::Equal),
                (tiny, Ordering::Less),
            ] {
                let other = Point2::new(target.x.clone(), &target.y + dy);
                let order = hyperlimit::compare_point2_lexicographic(point, &other, policy);
                assert!(
                    matches!(
                        order,
                        PredicateOutcome::Decided {
                            value,
                            certainty: Certainty::Exact,
                            ..
                        } if value == expected
                    ),
                    "{order:?}"
                );
            }
        };
        let verify = |point: &Point2| {
            #[cfg(feature = "dispatch-trace")]
            {
                use hyperreal::dispatch_trace as trace;
                trace::reset();
                trace::with_recording(|| check(point));
                let paths = trace::take_trace();
                assert_eq!(
                    paths.path_count("hyperlimit", "resolve_real_sign_direct", "radical-tower"),
                    8
                );
                assert_eq!(
                    paths.path_count("hyperlimit", "approximate_real_sign", "decided"),
                    0
                );
            }
            #[cfg(not(feature = "dispatch-trace"))]
            check(point);
        };
        #[cfg(feature = "serde")]
        let encoded = serde_json::to_vec(&point).unwrap();
        verify(&point);
        #[cfg(feature = "serde")]
        {
            assert_eq!(encoded, serde_json::to_vec(&point).unwrap());
            let decoded = serde_json::from_slice(&encoded).unwrap();
            verify(&decoded);
            assert_eq!(encoded, serde_json::to_vec(&decoded).unwrap());
        }
    }
}

/// The half-angle formula gives tan(π/8) = √2 − 1. Compare points with
/// these two expressions for the same abscissa, then perturb the tangent
/// by ±2⁻⁶⁰⁰. The later coordinate must only break ties for equal angles.
/// Reuse each pair across policy changes and exclude approximate decisions.
#[test]
fn quadratic_atan_abscissa_controls_lexicographic_order() {
    use core::cmp::Ordering;
    for side in [-1, 0, 1] {
        let delta = Real::from(side) * Real::from(2).powi_i64(-600).unwrap();
        let argument = Real::from(2).sqrt().unwrap() - Real::one() + delta;
        let point = Point2::new(argument.atan().unwrap(), Real::zero());
        let target = Point2::new((Real::pi() / Real::from(8)).unwrap(), Real::zero());
        let below = Point2::new(target.x.clone(), -Real::one());
        for policy in [
            PredicatePolicy::STRICT,
            PredicatePolicy::APPROXIMATE_512,
            PredicatePolicy::STRICT,
        ] {
            let equal = hyperlimit::point2_equal(&point, &target, policy);
            assert!(
                matches!(equal,
                    PredicateOutcome::Decided { value, certainty: Certainty::Exact, .. }
                        if value == (side == 0)
                ),
                "{equal:?}"
            );
            for (other, tie) in [(&target, Ordering::Equal), (&below, Ordering::Greater)] {
                let order = hyperlimit::compare_point2_lexicographic(&point, other, policy);
                assert!(
                    matches!(order,
                        PredicateOutcome::Decided { value, certainty: Certainty::Exact, .. }
                            if value == side.cmp(&0).then(tie)
                    ),
                    "{order:?}"
                );
            }
        }
    }
}

/// A stored negative rational acos retains its magnitude even when
/// direct construction would fold the angle to 2π/3. Increasing that
/// magnitude increases the angle. Require both point predicates to
/// distinguish displacements of 2⁻⁶⁰⁰ across policy changes.
#[cfg(feature = "serde")]
#[test]
fn replayed_acos_orders_points_around_two_thirds_pi() {
    use hyperreal::Rational;
    use serde_json::json;

    let tiny = Rational::new(2).powi((-600).into()).unwrap();
    for side in [-1, 0, 1] {
        let magnitude = Rational::fraction(1, 2).unwrap() + Rational::new(side) * &tiny;
        let wire = json!({
            "rational": Rational::one(),
            "class": "Irrational",
            "computable": {"internal": {"AcosNegativeRational": magnitude}},
        });
        let angle = Real::from_json(&wire.to_string()).unwrap();
        let left = Point2::new(angle, Real::zero());
        let right = Point2::new(
            (Real::pi() * Real::from(2) / Real::from(3)).unwrap(),
            Real::zero(),
        );
        for policy in [
            PredicatePolicy::STRICT,
            PredicatePolicy::APPROXIMATE_512,
            PredicatePolicy::STRICT,
        ] {
            let equal = hyperlimit::point2_equal(&left, &right, policy);
            assert!(
                matches!(equal,
                    PredicateOutcome::Decided { value, certainty: Certainty::Exact, .. }
                    if value == (side == 0)
                ),
                "{equal:?}"
            );
            let order = hyperlimit::compare_point2_lexicographic(&left, &right, policy);
            assert!(
                matches!(order,
                    PredicateOutcome::Decided { value, certainty: Certainty::Exact, .. }
                    if value == side.cmp(&0)
                ),
                "{order:?}"
            );
        }
    }
}

/// A retained weighted sum of complementary angles defines an exact
/// abscissa. A displacement smaller than 2⁻⁵¹² must take priority over
/// the ordinate, which breaks the tie only at zero. Repeat after
/// scaling the entire abscissa by 2⁻⁶⁰⁰ to exercise binary offsets.
#[test]
fn retained_angle_dot_product_orders_points() {
    use core::cmp::Ordering;
    let a = (Real::from(3) / Real::from(5)).unwrap().asin().unwrap();
    let b = (Real::from(4) / Real::from(5)).unwrap().asin().unwrap();
    let tiny = Real::from(2).powi_i64(-600).unwrap();
    for side in [0, -1, 1] {
        let weight = Real::from(side) * &tiny - (Real::one() / Real::from(2)).unwrap();
        for scale in [Real::one(), tiny.clone()] {
            let x = Real::active_dot3_refs(
                [&(&a * &scale), &(&b * &scale), &(Real::pi() * &scale)],
                [&Real::one(), &Real::one(), &weight],
            );
            let point = Point2::new(x, Real::zero());
            let target = Point2::new(Real::zero(), Real::zero());
            let lower = Point2::new(Real::zero(), -Real::one());
            for policy in [
                PredicatePolicy::STRICT,
                PredicatePolicy::APPROXIMATE_512,
                PredicatePolicy::STRICT,
            ] {
                let equal = hyperlimit::point2_equal(&point, &target, policy);
                assert!(
                    matches!(equal,
                        PredicateOutcome::Decided { value, certainty: Certainty::Exact, .. }
                            if value == (side == 0)
                    ),
                    "{equal:?}"
                );
                let order = hyperlimit::compare_point2_lexicographic(&point, &lower, policy);
                assert!(
                    matches!(order,
                        PredicateOutcome::Decided { value, certainty: Certainty::Exact, .. }
                            if value == side.cmp(&0).then(Ordering::Greater)
                    ),
                    "{order:?}"
                );
            }
        }
    }
}

/// The tangent sum of the two acute angles is one. A perturbation
/// of the second tangent by ±2⁻⁶⁰⁰ fixes the order before a later
/// coordinate can break ties. No approximate terminal is needed.
#[test]
fn principal_arctangent_sums_order_points() {
    use core::cmp::Ordering;
    let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
    let a = q(1_i32, 2_i32).atan().unwrap();
    let tiny = Real::from(2).powi_i64(-600).unwrap();
    let origin = Point2::new(Real::zero(), Real::zero());
    let lower = Point2::new(Real::zero(), -Real::one());
    for side in [-1, 0, 1] {
        let b = (q(1, 3) + Real::from(side) * &tiny).atan().unwrap();
        let x = Real::active_dot3_refs(
            [&a, &b, &Real::pi()],
            [&Real::one(), &Real::one(), &q(-1, 4)],
        );
        let point = Point2::new(x, Real::zero());
        for policy in [
            PredicatePolicy::STRICT,
            PredicatePolicy::APPROXIMATE_512,
            PredicatePolicy::STRICT,
        ] {
            let equal = hyperlimit::point2_equal(&point, &origin, policy);
            assert!(
                matches!(equal, PredicateOutcome::Decided { value, certainty: Certainty::Exact, .. } if value == (side == 0)),
                "{equal:?}"
            );
            let order = hyperlimit::compare_point2_lexicographic(&point, &lower, policy);
            assert!(
                matches!(order, PredicateOutcome::Decided { value, certainty: Certainty::Exact, .. } if value == side.cmp(&0).then(Ordering::Greater)),
                "{order:?}"
            );
        }
    }
}
