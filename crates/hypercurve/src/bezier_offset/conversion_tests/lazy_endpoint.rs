//! Check lazy endpoint consumers at the boundary between a retained circle and a curve point.

use super::*;

/// The selected unit semicircle starts at (1, 0). Qualifying its range must
/// qualify both identity and projection, even across independent observations.
#[test]
fn lazy_circle_endpoint_retains_range_qualification() {
    let approximate = CurveContext::APPROXIMATE_512;
    let strict = CurveContext::STRICT;
    let circle = synthetic_independent_unit_cusp_semicircle(&strict);
    for qualified in [false, true] {
        let built = crate::policy::resolve_certified_value(&approximate, |policy| {
            if qualified {
                policy.observe_approximate_512();
            }
            BezierAlgebraicCuspSemicircleFragment2::full(circle.clone(), policy).unwrap()
        });
        let curve: Curve2 = built.value.try_into().unwrap();
        let point = curve.start();
        let exact = CurvePoint2::from(pt!(1, 0));
        for policy in [strict, approximate, strict, approximate] {
            let fragment = curve.retained_fragment().unwrap();
            let join = crate::policy::resolve_certified_value(&policy, |attempt| {
                crate::bezier_region::curve_fragment_endpoints_equal(
                    fragment, true, fragment, true, attempt,
                )
            });
            let equal = point.coincides_with_with_policy(&point, &policy);
            assert_eq!(join, equal);
            let order = point
                .compare_coordinate_with_policy(&point, Axis2::X, &policy)
                .unwrap();
            let bounds = point.bounds_with_policy(&policy);
            if qualified && policy == strict {
                assert_eq!(
                    equal.value,
                    Classification::Uncertain(UncertaintyReason::Unsupported)
                );
                assert_eq!(
                    order.value,
                    Classification::Uncertain(UncertaintyReason::Unsupported)
                );
                assert_eq!(
                    bounds.value,
                    Classification::Uncertain(UncertaintyReason::Unsupported)
                );
                assert!(point.definition().is_err());
            } else {
                assert_eq!(equal.value, Classification::Decided(true));
                assert_eq!(
                    order.value,
                    Classification::Decided(std::cmp::Ordering::Equal)
                );
                assert!(
                    crate::test_support::decided(bounds.value)
                        .contains_point(&pt!(1, 0))
                        .unwrap()
                );
                let independent = point.coincides_with_with_policy(&exact, &policy);
                assert_eq!(independent.value, Classification::Decided(true));
                for certainty in [
                    equal.certainty,
                    order.certainty,
                    bounds.certainty,
                    independent.certainty,
                ] {
                    assert_eq!(certainty, built.certainty);
                }
            }
        }
        if qualified {
            approximate.strict_predicate_pass(|| {
                assert_eq!(
                    point.coincides_with_with_policy(&point, &approximate).value,
                    Classification::Uncertain(UncertaintyReason::Unsupported)
                );
            });
        }
    }
}

/// A previously denied nested operation stops cold and cached projection.
/// A fresh zero-work scope can still read an already certified point.
#[test]
fn lazy_circle_endpoint_refuses_exhausted_projection_and_recovers() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let strict = CurveContext::STRICT;
    let curve: Curve2 = BezierAlgebraicCuspSemicircleFragment2::full(
        synthetic_independent_unit_cusp_semicircle(&strict),
        &strict,
    )
    .unwrap()
    .try_into()
    .unwrap();
    let point = curve.start();
    for _ in 0..2 {
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert!(
                matches!(point.definition(), Err(crate::ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::BudgetExhausted)
            );
            assert!(
                matches!(point.coincides_with(&point), Err(crate::ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::BudgetExhausted)
            );
            assert!(
                matches!(point.bounds(), Err(crate::ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::BudgetExhausted)
            );
            assert_eq!(
                point.same_point_by_coordinate_evidence(&point, &strict),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert!(denied.result.is_err());
        assert!(
            point
                .definition()
                .unwrap()
                .into_point()
                .unwrap()
                .coincides_with(&pt!(1, 0).into())
                .unwrap()
        );
        let warm = with_budget(WorkBudget::ZERO, || point.definition());
        assert!(warm.result.unwrap().is_ok());
        assert_eq!(warm.usage.refinements, 0);
        assert_eq!(warm.usage.promotions, 0);
    }
}
