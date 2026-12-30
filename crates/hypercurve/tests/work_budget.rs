//! Work denial, cancellation, retry and publication at public curve operation boundaries.

use std::cmp::Ordering;

use hypercurve::{
    BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, BudgetExceeded, CancellationToken, Curve2, CurveCertainty,
    ExactCurveError, Point2, PredicatePolicy, RationalBezier2, Real, UncertaintyReason, WorkBudget,
    WorkKind, WorkUsage, evaluate_with_budget, evaluate_with_cancellable_budget,
};

/// Construct a rational fixture scalar with a nonzero denominator.
fn rational(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Deny refinement on overlapping isolators of simple and double roots, then
/// certify the order on the same inputs and check the charged work under both policies.
#[test]
fn overlapping_simple_and_even_roots_retry_under_a_larger_budget() {
    for coefficients in [vec![-1, 0, 2], vec![1, 0, -4, 0, 4]] {
        let polynomial = BezierParameterPolynomial::try_new_power_basis(
            coefficients.into_iter().map(Real::from).collect(),
        )
        .unwrap();
        let interval = BezierParameterInterval::try_new(rational(2, 3), rational(3, 4)).unwrap();
        let irrational = BezierParameter2::Algebraic(
            BezierAlgebraicParameter2::try_isolate(polynomial, interval).unwrap(),
        );
        let rational = BezierParameter2::Exact(rational(353_553, 500_000));
        for policy in [
            PredicatePolicy::STRICT,
            PredicatePolicy::APPROXIMATE_512,
            PredicatePolicy::STRICT,
        ] {
            for limit in [0, 1] {
                let exhausted = evaluate_with_budget(
                    policy,
                    WorkBudget {
                        refinements: limit,
                        promotions: 0,
                    },
                    || {
                        let result = rational.cmp_by_refinement(&irrational);
                        assert!(matches!(
                            result,
                            Err(ExactCurveError::Blocked(blocker))
                                if blocker.reason() == UncertaintyReason::BudgetExhausted
                        ));
                        result
                    },
                );
                assert_eq!(
                    exhausted.result.unwrap_err(),
                    BudgetExceeded::new(
                        WorkKind::RootRefinement,
                        u64::try_from(limit).unwrap(),
                        u64::try_from(limit).unwrap(),
                        1
                    )
                    .unwrap()
                );
                assert_eq!(exhausted.usage.refinements, limit);
                assert_eq!(exhausted.usage.promotions, 0);
            }
            let completed = evaluate_with_budget(
                policy,
                WorkBudget {
                    refinements: 128,
                    promotions: 0,
                },
                || rational.cmp_by_refinement(&irrational),
            );
            assert!(completed.usage.refinements > 1);
            let completed = completed.result.unwrap();
            assert_eq!(completed.certainty(), CurveCertainty::Certified);
            assert_eq!(completed.certified().unwrap().unwrap(), Ordering::Less);
        }
    }
}

/// Ordering two distinct rational parameters needs neither refinement nor promotion.
#[test]
fn zero_budget_reuses_direct_exact_ordering() {
    let left = BezierParameter2::Exact(rational(1, 3));
    let right = BezierParameter2::Exact(rational(1, 2));
    let outcome = evaluate_with_budget(PredicatePolicy::STRICT, WorkBudget::ZERO, || {
        left.cmp_by_refinement(&right)
    });
    assert_eq!(outcome.usage, WorkUsage::default());
    assert_eq!(
        outcome.result.unwrap().certified().unwrap().unwrap(),
        Ordering::Less
    );
}

/// Denied elimination returns the typed operand-pair blocker before publishing
/// geometry. A larger budget must recover all three crossings on the same operands.
#[test]
fn rational_curve_intersections_retry_after_denied_elimination() {
    let (first, second) = crossing_rational_cubics();
    let denied = evaluate_with_budget(
        PredicatePolicy::STRICT,
        WorkBudget {
            refinements: 4096,
            promotions: 0,
        },
        || {
            let error = first.intersect_curve(&second).unwrap_err();
            let ExactCurveError::Blocked(blocker) = error else {
                panic!("expected a resource blocker, got {error:?}");
            };
            assert_eq!(
                blocker.operation(),
                hypercurve::CurveOperation2::Intersection
            );
            assert_eq!(blocker.family(), Some(first.family()));
            assert_eq!(blocker.counterpart_family(), Some(second.family()));
            assert_eq!(blocker.reason(), UncertaintyReason::BudgetExhausted);
        },
    );
    assert_eq!(
        denied.result.unwrap_err().kind(),
        WorkKind::AlgebraicPromotion
    );
    assert_eq!(denied.usage.promotions, 0);
    let retry = evaluate_with_budget(
        PredicatePolicy::STRICT,
        WorkBudget {
            refinements: 4096,
            promotions: 128,
        },
        || first.intersect_curve(&second),
    );
    assert!(retry.usage.promotions > 0);
    let retry = retry.result.unwrap();
    assert_eq!(retry.certainty(), CurveCertainty::Certified);
    let actual = retry.certified().unwrap().unwrap();
    assert!(actual.is_complete());
    assert!(actual.blockers().is_empty());
    assert_eq!(actual.contacts().len(), 3);
    assert_crossings(actual.contacts());
    let expected = first.intersect_curve(&second).unwrap();
    assert_eq!(actual.contacts(), expected.contacts());
    assert_eq!(actual.overlaps(), expected.overlaps());
    assert_eq!(actual.span_pair_count(), expected.span_pair_count());
}

/// A quintic shares its refinement allowance across subdivisions. Retry after
/// both small budgets and compare every isolated root to the uncapped solve.
#[test]
fn polynomial_isolation_shares_a_total_subdivision_budget() {
    let polynomial = BezierParameterPolynomial::try_new_power_basis(
        [-36, 1368, -11034, 31728, -38280, 16620]
            .into_iter()
            .map(Real::from)
            .collect(),
    )
    .unwrap();
    let expected = polynomial.isolate_unit_interval_roots().unwrap();
    assert_eq!(expected.len(), 5);
    // Five disjoint sign changes exhaust the degree. Each interval
    // therefore selects one simple root independently of the full solve.
    for end in [4, 19, 67, 70, 74] {
        let bounds =
            BezierParameterInterval::try_new(rational(end - 1, 100), rational(end, 100)).unwrap();
        let selected = BezierParameter2::Algebraic(
            BezierAlgebraicParameter2::try_isolate(polynomial.clone(), bounds).unwrap(),
        );
        assert_eq!(
            expected
                .iter()
                .filter(|root| root.cmp_by_refinement(&selected).unwrap().is_eq())
                .count(),
            1
        );
    }
    for limit in [0, 1] {
        let failed = evaluate_with_budget(
            PredicatePolicy::STRICT,
            WorkBudget {
                refinements: limit,
                promotions: 0,
            },
            || polynomial.isolate_unit_interval_roots(),
        );
        assert_eq!(failed.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(failed.usage.refinements, limit);
    }
    let complete = evaluate_with_budget(
        PredicatePolicy::STRICT,
        WorkBudget {
            refinements: 512,
            promotions: 0,
        },
        || polynomial.isolate_unit_interval_roots(),
    );
    assert!(complete.usage.refinements > 1);
    assert_eq!(
        complete.result.unwrap().certified().unwrap().unwrap(),
        expected
    );
}

/// Construct fresh rational cubic operands with equal x charts and reflected y
/// coordinates. Their three isolated crossings exercise elimination and retry.
fn crossing_rational_cubics() -> (Curve2, Curve2) {
    let curve = |points: [(i32, i32); 4]| {
        Curve2::try_from(
            RationalBezier2::try_new(
                points
                    .into_iter()
                    .map(|(x, y)| Point2::from_values(x, y))
                    .collect(),
                [1, 2, 2, 1].into_iter().map(Real::from).collect(),
            )
            .unwrap(),
        )
        .unwrap()
    };
    (
        curve([(0, 0), (0, 1), (1, 0), (1, 1)]),
        curve([(0, 1), (0, 0), (1, 1), (1, 0)]),
    )
}

/// Start with cancellation already requested, then reuse both operands with a
/// fresh token and compare all three contacts to independently allocated inputs.
#[test]
fn cancelled_intersections_publish_nothing_and_retry_with_a_new_token() {
    let (first, second) = crossing_rational_cubics();
    let cancelled = CancellationToken::new();
    cancelled.cancel();
    let denied = evaluate_with_cancellable_budget(
        PredicatePolicy::STRICT,
        WorkBudget::UNLIMITED,
        &cancelled,
        || {
            // Inner consumers see an ordinary resource blocker, never contacts.
            match first.intersect_curve(&second) {
                Ok(partial) => {
                    assert!(!partial.is_complete());
                    assert!(partial.contacts().is_empty());
                }
                Err(ExactCurveError::Blocked(blocker)) => {
                    assert_eq!(blocker.reason(), UncertaintyReason::BudgetExhausted);
                }
                Err(other) => panic!("unexpected failure {other:?}"),
            }
        },
    );
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(denied.usage, WorkUsage::default());
    // A cancelled attempt leaves no cached blocker on these curves.
    let retry = evaluate_with_cancellable_budget(
        PredicatePolicy::STRICT,
        WorkBudget::UNLIMITED,
        &CancellationToken::new(),
        || first.intersect_curve(&second),
    );
    assert!(retry.usage.promotions > 0);
    let retry = retry.result.unwrap().certified().unwrap().unwrap();
    assert!(retry.is_complete());
    assert_eq!(retry.contacts().len(), 3);
    assert_crossings(retry.contacts());
    let (fresh_first, fresh_second) = crossing_rational_cubics();
    let expected = fresh_first.intersect_curve(&fresh_second).unwrap();
    assert_eq!(retry.contacts(), expected.contacts());
    assert_eq!(retry.overlaps(), expected.overlaps());
}

/// Another thread cancels while fresh intersections run. Each attempt either
/// observes the request and publishes nothing, or completed first with the
/// contacts of an independently checked reference run. No partial result escapes.
#[cfg(not(all(
    target_arch = "wasm32",
    target_os = "wasi",
    target_env = "p1",
    not(target_feature = "atomics")
)))]
#[test]
fn concurrent_cancellation_never_publishes_a_partial_intersection() {
    let (first, second) = crossing_rational_cubics();
    let expected = first.intersect_curve(&second).unwrap();
    assert_crossings(expected.contacts());
    let mut outcomes = [0_usize; 2];
    for delay in [0_u64, 1, 5, 20] {
        let token = CancellationToken::new();
        let worker = {
            let token = token.clone();
            std::thread::spawn(move || {
                let (first, second) = crossing_rational_cubics();
                evaluate_with_cancellable_budget(
                    PredicatePolicy::STRICT,
                    WorkBudget::UNLIMITED,
                    &token,
                    || first.intersect_curve(&second),
                )
            })
        };
        std::thread::sleep(std::time::Duration::from_millis(delay));
        token.cancel();
        let outcome = worker.join().unwrap();
        match outcome.result {
            Err(exceeded) => {
                assert_eq!(exceeded.kind(), WorkKind::Cancellation);
                outcomes[0] += 1;
            }
            Ok(provisional) => {
                let actual = provisional.certified().unwrap().unwrap();
                assert!(actual.is_complete());
                assert_eq!(actual.contacts(), expected.contacts());
                outcomes[1] += 1;
            }
        }
    }
    assert_eq!(outcomes.iter().sum::<usize>(), 4);
}

/// Cancel inside a zero-work callback. The outer publication check must release
/// its payload and restore the enclosing budget before a fresh zero-budget retry.
#[test]
fn cancellation_at_publication_cannot_escape_as_a_provisional_value() {
    use std::sync::Arc;
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let retained = Arc::new(Point2::new(Real::from(3), Real::from(4)));
        let token = CancellationToken::new();
        let cancelled =
            evaluate_with_cancellable_budget(policy, WorkBudget::UNLIMITED, &token, || {
                token.cancel();
                Arc::clone(&retained)
            });
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert_eq!(cancelled.usage, WorkUsage::default());
        assert_eq!(Arc::strong_count(&retained), 1);
        assert!(!hypersolve::work_budget::is_active());

        let fresh = CancellationToken::new();
        let retry = evaluate_with_cancellable_budget(policy, WorkBudget::ZERO, &fresh, || {
            Arc::clone(&retained)
        });
        assert_eq!(retry.usage, WorkUsage::default());
        let value = retry.result.unwrap().certified().unwrap();
        assert_eq!(value.as_ref(), retained.as_ref());
        assert_eq!(Arc::strong_count(&retained), 2);
        drop(value);
        assert_eq!(Arc::strong_count(&retained), 1);
        assert!(!hypersolve::work_budget::is_active());
    }
}

/// Prove the denominator of 2(t−3/4)/(t−3/4) at the positive root of
/// 2t¹⁷−1. The starting bracket straddles the excluded parameter. Each local bisection
/// consumes one refinement, and retry on the same root gives the exact constant.
#[test]
fn coprime_projective_denominator_charges_local_bisections() {
    let mut coefficients = vec![Real::zero(); 18];
    coefficients[0] = -Real::one();
    coefficients[17] = Real::from(2);
    let root = BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(coefficients).unwrap(),
            BezierParameterInterval::try_new(rational(1, 2), Real::one()).unwrap(),
        )
        .unwrap(),
    );
    let image = || {
        root.projective_image(
            &[rational(-3, 2), Real::from(2)],
            &[rational(-3, 4), Real::one()],
        )
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for limit in [0, 7] {
            let denied = evaluate_with_budget(
                policy,
                WorkBudget {
                    refinements: limit,
                    promotions: 0,
                },
                || {
                    assert!(matches!(image(), Err(ExactCurveError::Blocked(blocker))
                    if blocker.reason() == UncertaintyReason::BudgetExhausted));
                },
            );
            let receipt = denied.result.unwrap_err();
            assert_eq!(receipt.kind(), WorkKind::RootRefinement);
            assert_eq!(
                (receipt.limit(), receipt.used(), receipt.requested()),
                (limit as u64, limit as u64, 1)
            );
            assert_eq!(denied.usage.refinements, limit);
        }
        let retry = evaluate_with_budget(
            policy,
            WorkBudget {
                refinements: 8,
                promotions: 0,
            },
            image,
        );
        assert_eq!(retry.usage.refinements, 8);
        let result = retry.result.unwrap().certified().unwrap().unwrap();
        assert_eq!(result.scalar(), Some(&Real::from(2)));
        assert_eq!(
            result
                .cmp_by_refinement(&BezierParameter2::Exact(Real::from(2)))
                .unwrap(),
            Ordering::Equal
        );
    }
}

/// After a denied refinement, even a representable parameter with denominator one
/// must report the shared refusal inside the callback. A fresh zero budget admits it.
#[test]
fn retained_projective_denominator_preserves_enclosing_denial() {
    let root = BezierParameter2::Exact(rational(1, 2));
    let identity =
        || root.projective_image(&[Real::zero(), Real::one()], &[Real::one(), Real::zero()]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let denied = evaluate_with_budget(policy, WorkBudget::ZERO, || {
            hypersolve::work_budget::consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert!(matches!(identity(), Err(ExactCurveError::Blocked(blocker))
                if blocker.reason() == UncertaintyReason::BudgetExhausted));
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let retry = evaluate_with_budget(policy, WorkBudget::ZERO, identity);
        assert_eq!(retry.usage, WorkUsage::default());
        assert_eq!(retry.result.unwrap().certified().unwrap().unwrap(), root);
    }
}

/// The classification projection must preserve each explicit reason, including resource failures.
/// Shared-component ownership and incomplete candidate replay have different downstream meanings.
#[test]
fn span_pair_blocker_projection_preserves_the_reason() {
    use hypercurve::CurveIntersectionPairBlockerKind2 as Kind;
    for reason in [
        UncertaintyReason::RealSign,
        UncertaintyReason::Ordering,
        UncertaintyReason::Boundary,
        UncertaintyReason::Predicate,
        UncertaintyReason::Unsupported,
        UncertaintyReason::BudgetExhausted,
        UncertaintyReason::StorageUnavailable,
    ] {
        assert_eq!(Kind::Uncertain(reason).uncertainty_reason(), reason);
    }
    assert_eq!(
        Kind::IncompleteReplay.uncertainty_reason(),
        UncertaintyReason::Predicate
    );
    assert_eq!(
        Kind::SharedComponent.uncertainty_reason(),
        UncertaintyReason::Boundary
    );
}

/// Path preparation must propagate a denied rational pair's original families and reason;
/// the same paths must expose all three crossings once promotion is allowed.
#[test]
fn path_intersection_preserves_denied_pair_and_recovers_all_crossings() {
    let (left, right) = crossing_rational_cubics();
    let families = (left.family(), right.family());
    let left = hypercurve::CurvePath2::try_new(vec![left]).unwrap();
    let right = hypercurve::CurvePath2::try_new(vec![right]).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let denied = evaluate_with_budget(
            policy,
            WorkBudget {
                refinements: 4096,
                promotions: 0,
            },
            || {
                let error = left.intersect_path(&right).unwrap_err();
                assert!(matches!(error, ExactCurveError::Blocked(blocker)
                if blocker.reason() == UncertaintyReason::BudgetExhausted
                && blocker.family() == Some(families.0)
                && blocker.counterpart_family() == Some(families.1)
                && blocker.operation() == hypercurve::CurveOperation2::Intersection));
            },
        );
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let retry = evaluate_with_budget(
            policy,
            WorkBudget {
                refinements: 4096,
                promotions: 128,
            },
            || left.intersect_path(&right),
        );
        let report = retry.result.unwrap().certified().unwrap().unwrap();
        assert!(report.is_complete());
        assert_eq!(report.contacts().len(), 3);
        assert!(!report.is_disjoint());
        assert_crossings(report.contacts().iter().map(|pair| {
            assert_eq!(
                (pair.first_curve_index(), pair.second_curve_index()),
                (0, 0)
            );
            pair.contact()
        }));
        assert!(report.overlaps().is_empty());
    }
}

/// Cancel the parent after a nested solve has produced all three contacts.
/// Both publication boundaries must deny the result and keep the same usage.
/// On retry, the common strictly increasing x coordinate forces equal
/// parameters. The y equation factors as (2t−1)(7t²−7t+1) = 0.
#[test]
fn nested_cancellation_after_intersection_preserves_charges_and_retry() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let (first, second) = crossing_rational_cubics();
        let token = CancellationToken::new();
        let mut child_usage = None;
        let cancelled = BudgetExceeded::new(WorkKind::Cancellation, 0, 0, 0).unwrap();
        let parent =
            evaluate_with_cancellable_budget(policy, WorkBudget::UNLIMITED, &token, || {
                let child = evaluate_with_budget(policy, WorkBudget::UNLIMITED, || {
                    let report = first.intersect_curve(&second).unwrap();
                    assert!(report.is_complete());
                    assert_eq!(report.contacts().len(), 3);
                    token.cancel();
                    report
                });
                assert_eq!(child.result.unwrap_err(), cancelled);
                child_usage = Some(child.usage);
            });
        assert_eq!(parent.result.unwrap_err(), cancelled);
        assert!(parent.usage.promotions > 0);
        assert_eq!(child_usage, Some(parent.usage));
        assert!(!hypersolve::work_budget::is_active());

        let fresh = CancellationToken::new();
        let retry = evaluate_with_cancellable_budget(policy, WorkBudget::UNLIMITED, &fresh, || {
            first.intersect_curve(&second)
        });
        let report = retry.result.unwrap().certified().unwrap().unwrap();
        assert!(report.is_complete());
        assert!(report.overlaps().is_empty());
        assert_crossings(report.contacts());
    }
}

/// The common x chart is strictly increasing, so both parameters must
/// agree. At height 1/2 the Bernstein numerator difference factors as
/// (2t−1)(7t²−7t+1). Check each root exactly once, in any output order.
fn assert_crossings<'a>(
    contacts: impl IntoIterator<Item = &'a hypercurve::CurveIntersectionContact2>,
) {
    use hypercurve::{Axis2, CurveParameter2, CurvePoint2};

    let quadratic =
        BezierParameterPolynomial::try_new_power_basis([1, -7, 7].map(Real::from).to_vec())
            .unwrap();
    let outer = |lo, hi| {
        CurveParameter2::from(BezierParameter2::Algebraic(
            BezierAlgebraicParameter2::try_isolate(
                quadratic.clone(),
                BezierParameterInterval::try_new(lo, hi).unwrap(),
            )
            .unwrap(),
        ))
    };
    let roots = [
        outer(rational(1, 6), rational(1, 5)),
        CurveParameter2::from(rational(1, 2)),
        outer(rational(4, 5), rational(5, 6)),
    ];
    let half = rational(1, 2);
    let center = CurvePoint2::from(Point2::new(half.clone(), half.clone()));
    let middle = &roots[1];
    let mut counts = [0; 3];
    for contact in contacts {
        let left = contact.first().local_parameter();
        let right = contact.second().local_parameter();
        assert_eq!(left.compare(right).unwrap(), Ordering::Equal);
        assert_eq!(
            contact
                .point()
                .compare_coordinate(&center, Axis2::Y)
                .unwrap(),
            Ordering::Equal
        );
        let side = left.compare(middle).unwrap();
        assert_eq!(
            contact
                .point()
                .compare_coordinate(&center, Axis2::X)
                .unwrap(),
            side
        );
        // The quadratic changes sign across each outer interval.
        let slot = match side {
            Ordering::Less => {
                assert_eq!(
                    left.compare(&rational(1, 6).into()).unwrap(),
                    Ordering::Greater
                );
                assert_eq!(
                    left.compare(&rational(1, 5).into()).unwrap(),
                    Ordering::Less
                );
                0
            }
            Ordering::Equal => 1,
            Ordering::Greater => {
                assert_eq!(
                    left.compare(&rational(4, 5).into()).unwrap(),
                    Ordering::Greater
                );
                assert_eq!(
                    left.compare(&rational(5, 6).into()).unwrap(),
                    Ordering::Less
                );
                2
            }
        };
        assert_eq!(left.compare(&roots[slot]).unwrap(), Ordering::Equal);
        counts[slot] += 1;
    }
    assert_eq!(counts, [1, 1, 1]);
}
