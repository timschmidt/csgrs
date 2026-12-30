//! Exercise strict BREP callbacks, admitted solver work, and retry after denial.

use hyperbrep::{
    BudgetExceeded, Curve3, CurveParameterLocation, GeometryError, OperationContext, Point3, Real,
    STRICT_PREDICATES, WorkBudget, WorkKind, WorkUsage,
};

/// Build an exact coefficient or expected root from two small integers with nonzero denominator.
fn rational(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Build a degree-five rational Bézier whose five distinct roots map to the spatial origin.
fn five_root_curve() -> Curve3 {
    // Bernstein form of the monic product with roots 1/8, 1/4, 1/2, 3/4, 7/8.
    let controls = [-105, 241, -381, 381, -241, 105]
        .map(|n| Point3::new(rational(n, 10240), Real::zero(), Real::zero()));
    Curve3::rational_bezier(controls.to_vec(), vec![Real::one(); 6]).unwrap()
}

/// Deny the first refinement, retry on the same curve, and check every exact preimage.
#[test]
fn brep_parameter_location_retries_after_resource_exhaustion() {
    let curve = five_root_curve();
    let zero = OperationContext::strict(WorkBudget::ZERO);
    assert_eq!(zero.predicate_policy(), STRICT_PREDICATES);
    let denied = zero.evaluate(|| curve.parameters_of(Point3::origin()));
    assert_eq!(
        denied.result.unwrap_err(),
        BudgetExceeded::new(WorkKind::RootRefinement, 0, 0, 1).unwrap()
    );
    assert_eq!(denied.usage, WorkUsage::default());
    let enough = OperationContext::strict(WorkBudget {
        refinements: 512,
        promotions: 0,
    });
    let retry = enough.evaluate(|| curve.parameters_of(Point3::origin()));
    assert!(retry.usage.refinements > 0);
    assert_eq!(retry.usage.promotions, 0);
    let CurveParameterLocation::Parameters(parameters) = retry.result.unwrap().unwrap() else {
        panic!("the complete curve has five exact preimages of the origin");
    };
    assert_eq!(parameters.len(), 5);
    for (parameter, expected) in parameters
        .iter()
        .zip([1, 2, 4, 6, 7].map(|n| rational(n, 8)))
    {
        assert_eq!(parameter.try_real(), Some(&expected));
    }
}

/// Size the parent for one successful query and verify that a second reports the exhausted parent.
#[test]
fn nested_brep_queries_share_the_parent_allowance() {
    let curve = five_root_curve();
    let enough = OperationContext::strict(WorkBudget {
        refinements: 512,
        promotions: 0,
    });
    let single = enough.evaluate(|| curve.parameters_of(Point3::origin()));
    single.result.unwrap().unwrap();
    assert!(single.usage.refinements > 0);
    let parent = OperationContext::strict(WorkBudget {
        refinements: single.usage.refinements,
        promotions: 0,
    });
    let attempted = parent.evaluate(|| {
        let first = enough.evaluate(|| curve.parameters_of(Point3::origin()));
        first.result.unwrap().unwrap();
        assert_eq!(first.usage, single.usage);
        let second = enough.evaluate(|| curve.parameters_of(Point3::origin()));
        assert!(second.result.is_err());
        // An ignored nested failure cannot publish success in the parent.
        42
    });
    assert_eq!(attempted.usage, single.usage);
    let denied = attempted.result.unwrap_err();
    assert_eq!(denied.kind(), WorkKind::RootRefinement);
    assert_eq!(
        denied.limit(),
        u64::try_from(single.usage.refinements).unwrap()
    );
    assert_eq!(
        denied.used(),
        u64::try_from(single.usage.refinements).unwrap()
    );
    assert_eq!(denied.requested(), 1);
}

/// Refuse work in a zero-budget child and complete the same query within the enclosing allowance.
#[test]
fn a_smaller_child_can_fail_without_exhausting_its_parent() {
    let curve = five_root_curve();
    let parent = OperationContext::strict(WorkBudget {
        refinements: 512,
        promotions: 0,
    });
    let attempted = parent.evaluate(|| {
        let child = OperationContext::strict(WorkBudget::ZERO)
            .evaluate(|| curve.parameters_of(Point3::origin()));
        assert!(child.result.is_err());
        curve.parameters_of(Point3::origin())
    });
    assert!(attempted.usage.refinements > 0);
    assert!(matches!(
        attempted.result.unwrap().unwrap(),
        CurveParameterLocation::Parameters(parameters) if parameters.len() == 5
    ));
    assert!(!hypersolve::work_budget::is_active());
}

/// Observe an enclosing cancellation at publication even when the BREP callback uses no solver units.
#[test]
fn enclosing_cancellation_prevents_publication_of_an_uncharged_result() {
    use hypersolve::work_budget::{CancellationToken, with_cancellable_budget};

    let token = CancellationToken::new();
    let context = OperationContext::strict(WorkBudget::ZERO);
    let enclosing = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        let inner = context.evaluate(|| {
            token.cancel();
            Point3::origin()
        });
        assert_eq!(inner.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert_eq!(inner.usage, WorkUsage::default());
    });
    assert_eq!(enclosing.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert_eq!(
        context.evaluate(Point3::origin).result.unwrap(),
        Point3::origin()
    );
}

/// Check a warm bound and a degenerate-line error with no charged solver work.
#[test]
fn cheap_geometry_and_domain_errors_remain_distinct_from_resource_failure() {
    let zero = OperationContext::strict(WorkBudget::ZERO);
    let line = Curve3::line(
        Point3::origin(),
        Point3::new(Real::one(), Real::one(), Real::one()),
    )
    .unwrap();
    let bounds = line.bounds().unwrap();
    let warm = zero.evaluate(|| line.bounds());
    assert_eq!(warm.result.unwrap().unwrap(), bounds);
    assert_eq!(warm.usage, WorkUsage::default());
    let invalid = zero.evaluate(|| Curve3::line(Point3::origin(), Point3::origin()));
    assert_eq!(
        invalid.result.unwrap().unwrap_err(),
        GeometryError::DegenerateLine
    );
    assert_eq!(invalid.usage, WorkUsage::default());
}

/// Evaluate a unit segment just past its end. The positive exponential
/// difference is too small for the strict parameter ordering in this fixture.
fn endpoint_query() -> impl Fn() -> hypercurve::ExactCurveResult<hypercurve::CurvePoint2> {
    use hypercurve::{Curve2, LineSeg2, Point2};

    let curve = Curve2::try_from(
        LineSeg2::try_new(Point2::from_values(0, 0), Point2::from_values(1, 0)).unwrap(),
    )
    .unwrap();
    let tiny: Real = "1e-2000".parse().unwrap();
    let parameter = (Real::one() + (Real::pi() + &tiny + &tiny).exp().unwrap()
        - (Real::pi() + tiny).exp().unwrap())
    .into();
    move || curve.point_at(&parameter)
}

/// Compare the strict refusal with the enclosing provisional evaluation of the same uncertain parameter.
#[test]
fn explicit_context_suspends_and_restores_an_ambient_approximation() {
    use hypercurve::CurveCertainty;

    let query = endpoint_query();
    let zero = OperationContext::strict(WorkBudget::ZERO);
    let outer = hypercurve::provisional(|| {
        let attempted = zero.evaluate(&query);
        assert!(attempted.result.unwrap().is_err());
        assert_eq!(attempted.usage, WorkUsage::default());
        query()
    });
    assert_eq!(outer.certainty(), CurveCertainty::Approximate512Consumed);
    assert!(outer.into_unverified().is_ok());
}

/// A callback can request a provisional or preview operation. A strict BREP
/// scope must still return the strict domain decision and restore its caller.
#[test]
fn strict_callback_keeps_nested_curve_operations_strict() {
    use hypercurve::{
        CurveCertainty, CurveFamily2, CurveOperation2, CurvePreviewOptions, ExactCurveError,
        UncertaintyReason,
    };

    let query = endpoint_query();
    let strict = hypercurve::evaluate_under(STRICT_PREDICATES, &query)
        .certified()
        .unwrap();
    assert!(matches!(&strict, Err(ExactCurveError::Blocked(blocker))
        if blocker.operation() == CurveOperation2::Evaluation
            && blocker.family() == Some(CurveFamily2::Line)
            && blocker.reason() == UncertaintyReason::Ordering));
    let preview = CurvePreviewOptions::try_approximate_512(1.0, 1.0).unwrap();
    let outer = hypercurve::provisional(|| {
        let provisional = OperationContext::strict(WorkBudget::ZERO)
            .evaluate(|| hypercurve::provisional(&query))
            .result
            .unwrap();
        assert_eq!(provisional.certified(), Some(strict.clone()));
        let attempt = OperationContext::strict(WorkBudget::ZERO).evaluate(|| {
            let nested = hypercurve::provisional(|| preview.evaluate(&query));
            (nested.certainty(), nested.into_unverified())
        });
        assert_eq!(attempt.result.unwrap(), (CurveCertainty::Certified, strict));
        assert_eq!(attempt.usage, WorkUsage::default());
        query()
    });
    assert_eq!(outer.certainty(), CurveCertainty::Approximate512Consumed);
    assert!(outer.into_unverified().is_ok());
}

/// Return a domain error after spending the child's last unit. On every
/// panic strategy the parent must retain that charge and regain its own
/// remaining allowance. A fresh evaluation starts with an unused counter.
#[test]
fn callback_error_restores_scope_without_refunding_parent_work() {
    use hypersolve::work_budget::{consume, is_active};

    let parent = OperationContext::strict(WorkBudget {
        refinements: 2,
        promotions: 0,
    });
    let child = OperationContext::strict(WorkBudget {
        refinements: 1,
        promotions: 0,
    });
    let charge = || consume(WorkKind::RootRefinement, 1);
    let denied = BudgetExceeded::new(WorkKind::RootRefinement, 2, 2, 1).unwrap();
    let attempted = parent.evaluate(|| {
        let failed = child.evaluate(|| {
            charge().unwrap();
            Curve3::line(Point3::origin(), Point3::origin())
        });
        assert_eq!(failed.usage.refinements, 1);
        assert_eq!(
            failed.result.unwrap().unwrap_err(),
            GeometryError::DegenerateLine
        );
        charge().unwrap();
        assert_eq!(charge(), Err(denied));
    });
    assert_eq!(attempted.usage.refinements, 2);
    assert_eq!(attempted.result, Err(denied));
    assert!(!is_active());
    let retry = child.evaluate(charge);
    assert_eq!(retry.usage.refinements, 1);
    assert_eq!(retry.result, Ok(Ok(())));
}

/// Unwind after one admitted refinement, exhaust the parent and retry
/// with a fresh child frame. An aborting panic cannot restore a caller.
#[cfg(panic = "unwind")]
#[test]
fn unwinding_restores_scope_without_refunding_parent_work() {
    use hypersolve::work_budget::{consume, is_active};

    let parent = OperationContext::strict(WorkBudget {
        refinements: 2,
        promotions: 0,
    });
    let child = OperationContext::strict(WorkBudget {
        refinements: 1,
        promotions: 0,
    });
    let attempted = parent.evaluate(|| {
        let panic = std::panic::catch_unwind(|| {
            child.evaluate(|| {
                consume(WorkKind::RootRefinement, 1).unwrap();
                panic!("deliberate unwind after admitted work");
            })
        });
        assert!(panic.is_err());
        consume(WorkKind::RootRefinement, 1).unwrap();
        assert!(consume(WorkKind::RootRefinement, 1).is_err());
    });
    assert_eq!(attempted.usage.refinements, 2);
    assert_eq!(attempted.result.unwrap_err().used(), 2);
    assert!(!is_active());
    let fresh = child.evaluate(|| consume(WorkKind::RootRefinement, 1));
    fresh.result.unwrap().unwrap();
    assert_eq!(fresh.usage.refinements, 1);
}

/// Require the pair's resource blocker after denied promotion and locate all three contacts on retry.
#[test]
fn promotion_exhaustion_cannot_publish_a_partial_curve_intersection() {
    use hypercurve::{
        BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
        BezierParameterPolynomial, Curve2, CurveOperation2, CurveParameter2, ExactCurveError,
        Point2, RationalBezier2, UncertaintyReason,
    };

    let curve = |points: [(i32, i32); 4]| {
        Curve2::try_from(
            RationalBezier2::try_new(
                points
                    .into_iter()
                    .map(|(x, y)| Point2::from_values(x, y))
                    .collect(),
                [1, 2, 2, 1].map(Real::from).to_vec(),
            )
            .unwrap(),
        )
        .unwrap()
    };
    let first = curve([(0, 0), (0, 1), (1, 0), (1, 1)]);
    let second = curve([(0, 1), (0, 0), (1, 1), (1, 0)]);
    let limited = OperationContext::strict(WorkBudget {
        refinements: 4096,
        promotions: 0,
    });
    let denied = limited.evaluate(|| {
        let Err(ExactCurveError::Blocked(blocker)) = first.intersect_curve(&second) else {
            panic!("denied elimination must report an operand-pair blocker");
        };
        assert_eq!(blocker.operation(), CurveOperation2::Intersection);
        assert_eq!(blocker.family(), Some(first.family()));
        assert_eq!(blocker.counterpart_family(), Some(second.family()));
        assert_eq!(blocker.reason(), UncertaintyReason::BudgetExhausted);
    });
    assert_eq!(
        denied.result.unwrap_err().kind(),
        WorkKind::AlgebraicPromotion
    );
    assert_eq!(denied.usage.promotions, 0);
    let retry = OperationContext::strict(WorkBudget {
        refinements: 4096,
        promotions: 128,
    })
    .evaluate(|| first.intersect_curve(&second));
    assert!(retry.usage.promotions > 0);
    let intersection = retry.result.unwrap().unwrap();
    assert!(intersection.is_complete());
    assert!(intersection.blockers().is_empty());
    assert!(intersection.overlaps().is_empty());
    // Equal x parameters reduce the y equality to (2t-1)(7t²-7t+1)=0.
    assert_eq!(intersection.contacts().len(), 3);
    let polynomial =
        BezierParameterPolynomial::try_new_power_basis([1, -7, 7].map(Real::from).to_vec())
            .unwrap();
    let root = |lo, hi| {
        CurveParameter2::from(BezierParameter2::Algebraic(
            BezierAlgebraicParameter2::try_isolate(
                polynomial.clone(),
                BezierParameterInterval::try_new(lo, hi).unwrap(),
            )
            .unwrap(),
        ))
    };
    for expected in [
        root(Real::zero(), rational(1, 4)),
        rational(1, 2).into(),
        root(rational(3, 4), Real::one()),
    ] {
        let matches = intersection
            .contacts()
            .iter()
            .filter(|contact| {
                [contact.first(), contact.second()].iter().all(|location| {
                    location
                        .local_parameter()
                        .compare(&expected)
                        .unwrap()
                        .is_eq()
                })
            })
            .count();
        assert_eq!(matches, 1);
    }
}
