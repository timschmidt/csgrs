//! Retained charts require a live work scope even when lookup needs no solver.

use super::*;
use crate::test_support::{after_denial, check_rational_dispatch, decided_ok, sqrt_half_parameter};
use crate::{BezierAlgebraicChord2, LineSeg2, WorkBudget};
use CurveOperation2::{Construction, Evaluation, Intersection, NativeTopology, Subdivision};
use UncertaintyReason::BudgetExhausted;

/// Curve-independent chart operations have no family attribution.
fn exhausted(operation: CurveOperation2) -> ExactCurveError {
    ExactCurveError::blocked_unattributed(operation, BudgetExhausted)
}

/// Identity preserves both the selected root and the point-ordered chart.
/// Zero allowance is enough to clone a cut until an actual charge fails.
#[test]
fn identity() {
    let root = CurveParameter2::from(BezierParameter2::Algebraic(sqrt_half_parameter()));
    let chord = decided_ok(BezierAlgebraicChord2::try_new(
        pt!(0, 0).into(),
        pt!(4, 0).into(),
        &CurveContext::STRICT,
    ));
    let end = CurveParameter2::from_algebraic_chord(chord.end_parameter());
    for cut in [root, end, r!(2).into()] {
        let query = || cut.affine_image(&r!(1), &r!(0));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            crate::evaluate_under(policy.predicate_policy(), || {
                after_denial(|| assert_eq!(query(), Err(exhausted(Evaluation))));
                let retry = hypersolve::work_budget::with_budget(WorkBudget::ZERO, || {
                    check_rational_dispatch((0, 0), query)
                });
                assert_eq!(retry.result.unwrap().unwrap(), cut);
            })
            .certified()
            .unwrap();
        }
    }
}

/// A native line can borrow its chart without materializing another curve.
fn line(start: i32, end: i32) -> Curve2 {
    Curve2::try_from(LineSeg2::try_new(pt!(start, 0), pt!(end, 0)).unwrap()).unwrap()
}

/// A borrowed chart remains a topology query. An interior cut must locate
/// the same point on both sides of the conversion after retry.
#[test]
fn borrowed_chart() {
    let source = line(0, 4);
    let mid: CurveParameter2 = r!(5 / 8).into();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        crate::evaluate_under(policy.predicate_policy(), || {
            let chart = source.scalar_chart().unwrap();
            after_denial(|| {
                assert_eq!(
                    source.scalar_chart().unwrap_err(),
                    ExactCurveError::blocked(NativeTopology, CurveFamily2::Line, BudgetExhausted)
                );
                assert_eq!(
                    chart.parameter(&mid).unwrap_err(),
                    ExactCurveError::blocked(Evaluation, CurveFamily2::Line, BudgetExhausted)
                );
            });
            let chart = check_rational_dispatch((0, 0), || source.scalar_chart()).unwrap();
            assert!(std::ptr::eq(chart.curve(), &source));
            let mapped = check_rational_dispatch((0, 4), || chart.parameter(&mid)).unwrap();
            assert_eq!(mapped, mid);
            assert_eq!(
                chart.curve().point_at(&mapped).unwrap().coordinates(),
                Some(&pt!(r!(5 / 2), 0))
            );
        })
        .certified()
        .unwrap();
    }
}

/// The absence of a polynomial query must be distinguishable from refusal.
#[test]
fn absent_recipe() {
    let cut = CurveParameter2::from(r!(2));
    after_denial(|| {
        assert_eq!(
            cut.retained_rational_form().unwrap_err(),
            exhausted(Construction)
        )
    });
    assert!(
        check_rational_dispatch((0, 0), || cut.retained_rational_form())
            .unwrap()
            .is_none()
    );
}

/// For x = 4t = 6 − 4u the overlap runs from (1/2,1) to (1,1/2).
fn overlap() -> CurveIntersectionOverlap2 {
    let result = line(0, 4).intersect_curve(&line(6, 2)).unwrap();
    assert!(result.is_complete());
    let [pair] = result.overlaps() else {
        panic!("expected one shared segment")
    };
    pair.clone()
}

/// Both directions and the empty and full restrictions must check work.
/// An excluded endpoint is absent only on a completed query.
#[test]
fn paired_lookup() {
    let mut pair = overlap();
    pair.endpoint_inclusion = [false, true];
    let start: CurveParameter2 = r!(1 / 2).into();
    let end: CurveParameter2 = r!(1).into();
    let mid: CurveParameter2 = r!(3 / 4).into();
    let full = || [end.clone(), start.clone()];
    let singleton = || [mid.clone(), mid.clone()];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        crate::evaluate_under(policy.predicate_policy(), || {
            after_denial(|| {
                for t in [&start, &mid, &end, &r!(0).into()] {
                    assert_eq!(pair.second_parameter(t), Err(exhausted(Intersection)));
                    assert_eq!(pair.first_parameter(t), Err(exhausted(Intersection)));
                }
                assert_eq!(pair.restrict(full(), full()), Err(exhausted(Subdivision)));
                assert_eq!(
                    pair.restrict(singleton(), full()),
                    Err(exhausted(Subdivision))
                );
            });
            assert_eq!(pair.second_parameter(&start).unwrap(), None);
            assert_eq!(pair.first_parameter(&end).unwrap(), None);
            assert_eq!(pair.second_parameter(&end).unwrap(), Some(start.clone()));
            assert_eq!(pair.first_parameter(&start).unwrap(), Some(end.clone()));
            assert_eq!(pair.second_parameter(&mid).unwrap(), Some(mid.clone()));
            assert_eq!(pair.first_parameter(&mid).unwrap(), Some(mid.clone()));
            assert_eq!(pair.restrict(full(), full()).unwrap().as_ref(), Some(&pair));
            assert!(pair.restrict(singleton(), full()).unwrap().is_none());
        })
        .certified()
        .unwrap();
    }
}

/// Boolean splitting republishes an already certified pair of cuts.
#[test]
fn paired_publication() {
    let pair = overlap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let publish = || {
            pair.with_paired_ranges(pair.first_range.clone(), pair.second_range.clone(), &policy)
        };
        after_denial(|| assert_eq!(publish(), Ok(Classification::Uncertain(BudgetExhausted))));
        assert_eq!(decided_ok(check_rational_dispatch((0, 0), publish)), pair);
    }
}

/// Family selection consults the retained correspondence directly.
#[test]
fn direct_transport() {
    let pair = overlap();
    let t: CurveParameter2 = r!(5 / 8).into();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for forward in [true, false] {
            let map = || {
                pair.parameter_correspondence
                    .map_parameter(&t, forward, &policy)
            };
            after_denial(|| assert_eq!(map(), Ok(Classification::Uncertain(BudgetExhausted))));
            assert_eq!(
                decided_ok(check_rational_dispatch((0, 7), map)),
                Some(r!(7 / 8).into())
            );
        }
    }
}

/// Negation reuses the same point on the reversed support. It cannot
/// silently discard a positive displacement, even in a provisional scope.
/// Strict monotonicity of exp proves the mathematical sign of the gap.
#[test]
fn near_negation() {
    let tiny: Real = "1e-2000".parse().unwrap();
    let gap = (Real::pi() + &tiny * r!(2)).exp().unwrap() - (Real::pi() + tiny).exp().unwrap();
    let cut = CurveParameter2::from_algebraic_chord(
        decided_ok(BezierAlgebraicChord2::try_new(
            pt!(0, 0).into(),
            pt!(4, 0).into(),
            &CurveContext::STRICT,
        ))
        .start_parameter(),
    );
    for policy in [CurveContext::APPROXIMATE_512, CurveContext::STRICT] {
        crate::evaluate_under(policy.predicate_policy(), || {
            let negate = || cut.affine_image(&r!(-1), &r!(0));
            let opposite = check_rational_dispatch((0, 0), negate).unwrap();
            assert!(opposite.is_algebraic_chord());
            assert_eq!(
                opposite
                    .affine_image(&r!(-1), &r!(0))
                    .unwrap()
                    .compare(&cut)
                    .unwrap(),
                std::cmp::Ordering::Equal
            );
            for (scale, offset) in [(r!(-1), gap.clone()), (r!(-1) + &gap, r!(0))] {
                assert_eq!(
                    cut.affine_image(&scale, &offset),
                    Err(ExactCurveError::blocked_unattributed(
                        Evaluation,
                        UncertaintyReason::RealSign
                    ))
                );
            }
            assert_eq!(
                cut.affine_image(&r!(-1), &r!(1)),
                Err(ExactCurveError::blocked_unattributed(
                    Evaluation,
                    UncertaintyReason::Unsupported
                ))
            );
            after_denial(|| assert_eq!(negate(), Err(exhausted(Evaluation))));
        })
        .certified()
        .unwrap();
    }
}

/// Cancellation after preparing the overlap cannot yield either a new
/// component or a claimed absence. The same evidence remains reusable.
#[test]
fn cancelled_transport() {
    let pair = overlap();
    let cut = r!(5 / 8).into();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let token = crate::CancellationToken::new();
        let map = || pair.second_parameter(&cut);
        let cancelled = crate::evaluate_with_cancellable_budget(
            policy.predicate_policy(),
            WorkBudget::UNLIMITED,
            &token,
            || {
                token.cancel();
                assert_eq!(map(), Err(exhausted(Intersection)));
                assert_eq!(
                    pair.with_paired_ranges(
                        pair.first_range.clone(),
                        pair.second_range.clone(),
                        &policy
                    ),
                    Ok(Classification::Uncertain(BudgetExhausted))
                );
            },
        );
        assert_eq!(
            cancelled.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        assert_eq!(
            crate::evaluate_under(policy.predicate_policy(), map)
                .certified()
                .unwrap()
                .unwrap(),
            Some(r!(7 / 8).into())
        );
    }
}

/// A root lacks a line definition. A chord cut names its selected point
/// on the oriented support, even after the order chart is negated.
#[test]
fn line_definition() {
    let root = CurveParameter2::from(BezierParameter2::Algebraic(sqrt_half_parameter()));
    let line = decided_ok(BezierAlgebraicChord2::try_new(
        pt!(0, 0).into(),
        pt!(4, 0).into(),
        &CurveContext::STRICT,
    ));
    let cut = CurveParameter2::from_algebraic_chord(line.start_parameter());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        crate::evaluate_under(policy.predicate_policy(), || {
            let opposite = cut.affine_image(&r!(-1), &r!(0)).unwrap();
            let view = || opposite.point_ordered_line_definition();
            after_denial(|| {
                assert_eq!(
                    root.point_ordered_line_definition().unwrap_err(),
                    exhausted(Evaluation)
                );
                assert_eq!(
                    view().unwrap_err(),
                    ExactCurveError::blocked(Evaluation, CurveFamily2::Line, BudgetExhausted)
                );
            });
            assert!(root.point_ordered_line_definition().unwrap().is_none());
            let (chart, point) = view().unwrap().unwrap();
            assert_eq!(chart.start().coordinates(), Some(&pt!(4, 0)));
            assert_eq!(chart.end().coordinates(), Some(&pt!(0, 0)));
            assert_eq!(point.coordinates(), Some(&pt!(0, 0)));
            crate::test_support::assert_same_point(
                &chart.point_at(&opposite).unwrap(),
                &point,
                &policy,
            );
        })
        .certified()
        .unwrap();
    }
}
