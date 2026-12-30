//! Compare point-cloud extrema with an integer oracle under exact translation and scaling.
use hypercurve::{Aabb2, Classification, Point2, PredicatePolicy, Real, evaluate_under};

/// Require the symbolic difference to normalize to the exact rational zero.
fn equal(actual: &Real, expected: &Real) {
    assert_eq!(
        (actual - expected).exact_rational_normal_form(),
        Real::zero().exact_rational()
    );
}

/// Permute triples with ties and compare their certified extrema before and after
/// warming the coordinate enclosures. Negative scale reverses the integer order.
#[test]
fn bbox_point_permutations_match_an_independent_integer_extrema_oracle() {
    let permutations = [
        [0, 1, 2],
        [0, 2, 1],
        [1, 0, 2],
        [1, 2, 0],
        [2, 0, 1],
        [2, 1, 0],
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for scale in ["1", "-3", "1e400", "1e-400"] {
            for warm in [false, true] {
                for order in permutations {
                    for x in [[-2, 0, 3], [3, 3, -2], [0, 0, 0]] {
                        for y in [[5, -7, 1], [5, 5, -7], [0, 0, 0]] {
                            let scale: Real = scale.parse().unwrap();
                            let positive = scale.exact_rational_ref().unwrap()
                                > Real::zero().exact_rational_ref().unwrap();
                            let origin = Real::pi() + Real::from(53).sqrt().unwrap();
                            let map = |value: i32| (&origin + Real::from(value)) * &scale;
                            let points = order.map(|i| Point2::new(map(x[i]), map(y[i])));
                            if warm {
                                for point in &points {
                                    point.x().certified_rational_interval(-128).unwrap();
                                    point.y().certified_rational_interval(-128).unwrap();
                                }
                            }
                            let outcome = evaluate_under(policy, || Aabb2::from_points(&points))
                                .certified()
                                .unwrap();
                            let Classification::Decided(bounds) = outcome else {
                                panic!("integer-separated translated coordinates must decide")
                            };
                            for (lower, upper, values) in [
                                (bounds.min_x(), bounds.max_x(), x),
                                (bounds.min_y(), bounds.max_y(), y),
                            ] {
                                let lo = *values.iter().min().unwrap();
                                let hi = *values.iter().max().unwrap();
                                equal(lower, &map(if positive { lo } else { hi }));
                                equal(upper, &map(if positive { hi } else { lo }));
                            }
                        }
                    }
                }
            }
        }
    }
}

/// Empty input has no finite tight box. Singletons, duplicates and pairs separated
/// by 10⁻⁴⁰⁰ at a coordinate of 10⁴⁰⁰ retain their exact extrema.
#[test]
fn bbox_empty_singleton_duplicate_and_pair_inputs_preserve_exact_extrema() {
    assert!(matches!(
        Aabb2::from_points(std::iter::empty()),
        Classification::Uncertain(hypercurve::UncertaintyReason::Unsupported)
    ));
    let huge: Real = "1e400".parse().unwrap();
    let tiny: Real = "1e-400".parse().unwrap();
    let first = Point2::new(huge.clone(), -huge.clone());
    let second = Point2::new(&huge + &tiny, -&huge - &tiny);
    for (points, distinct) in [
        (vec![first.clone()], false),
        (vec![first.clone(), first.clone()], false),
        (vec![first.clone(), second.clone()], true),
        (vec![second.clone(), first.clone()], true),
    ] {
        let Classification::Decided(bounds) = Aabb2::from_points(&points) else {
            panic!("rational inputs must decide")
        };
        equal(bounds.min_x(), &huge);
        equal(bounds.max_y(), &(-&huge));
        let width = if distinct { &tiny } else { &Real::zero() };
        equal(&(bounds.max_x() - bounds.min_x()), width);
        equal(&(bounds.max_y() - bounds.min_y()), width);
        equal(
            bounds.max_x(),
            if distinct { second.x() } else { first.x() },
        );
        equal(
            bounds.min_y(),
            if distinct { second.y() } else { first.y() },
        );
    }
}

/// Vertical segments one exact 10⁻⁴⁰⁰ apart at x = 10⁴⁰⁰ have overlapping
/// y ranges. Every pair must be separated along x, even on a warm retry.
#[test]
fn path_bounds_preserve_a_tiny_gap_at_a_large_translation() {
    use hypercurve::{CurvePath2, LineSeg2};

    let x: Real = "1e400".parse().unwrap();
    let gap: Real = "1e-400".parse().unwrap();
    let vertical = |x: &Real, a: i32, b: i32| {
        LineSeg2::try_new(
            Point2::new(x.clone(), a.into()),
            Point2::new(x.clone(), b.into()),
        )
        .unwrap()
        .try_into()
        .unwrap()
    };
    let left = CurvePath2::try_new(vec![vertical(&x, -1, 0), vertical(&x, 0, 1)]).unwrap();
    let right = CurvePath2::try_new(vec![vertical(&(&x + &gap), 1, -1)]).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (a, b) in [(&left, &right), (&right, &left)] {
            let split = evaluate_under(policy, || a.intersection_topology(b))
                .certified()
                .unwrap()
                .unwrap();
            assert_eq!(split.result().authored_curve_pair_count(), 2);
            assert_eq!(split.result().candidate_curve_pair_count(), 0);
            assert!(split.result().is_disjoint());
            for (pieces, path) in [(split.first(), a), (split.second(), b)] {
                assert_eq!(pieces.len(), path.curves().len());
                for (i, piece) in pieces.iter().enumerate() {
                    assert_eq!(piece.curve_index(), i);
                    assert_eq!(piece.curves(), &path.curves()[i..=i]);
                }
            }
        }
    }
    equal(
        &(right.bounds().unwrap().min_x() - left.bounds().unwrap().max_x()),
        &gap,
    );
}
