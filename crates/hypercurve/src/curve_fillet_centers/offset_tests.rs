//! Fillet center support, construction receipts and denied work.

use super::*;

/// On either signed continuation, a radius-two center is admissible on
/// the full circle. A work refusal must reach fillet selection as a
/// blocker with the incident family, even for an obvious miss.
#[test]
fn circle_offset_center_refusal() {
    let source = ExactCornerArc2::Native(
        CircularArc2::try_from_center(pt!(1, 0), pt!(0, 1), pt!(0, 0), false).unwrap(),
    );
    let radius = Real::one();
    for signed_radius in [r!(2), r!(-2)] {
        let support = FilletOffsetCarrier2::Arc {
            source: &source,
            source_radius: &radius,
            signed_radius,
        };
        for (x, hit) in [(-2, true), (1, false), (3, false)] {
            let point = CurvePoint2::from(Point2::from_values(x, 0));
            let query = || {
                point_on_fillet_offset(
                    &point,
                    &support,
                    true,
                    FilletContactDomain2::AuthoredCurve(CurveCornerMode2::TrimOnly),
                    CurveFamily2::CircularArc,
                    &CurveContext::STRICT,
                )
            };
            crate::test_support::after_denial(|| {
                let Err(ExactCurveError::Blocked(blocker)) = query() else {
                    panic!("a refused circle check must block fillet selection")
                };
                assert_eq!(blocker.operation(), CurveOperation2::Fillet);
                assert_eq!(blocker.family(), Some(CurveFamily2::CircularArc));
                assert_eq!(blocker.reason(), crate::UncertaintyReason::BudgetExhausted);
            });
            assert_eq!(query().unwrap(), hit);
        }
    }
}

/// Translating an eastbound source up by one yields y=1. Full-support
/// membership includes the continuation, with trim placement decided later.
#[test]
fn line_offset_center_refusal() {
    let line = LineSeg2::try_new(pt!(0, 0), pt!(2, 0)).unwrap();
    let policy = CurveContext::STRICT;
    let family = CurveFamily2::Line;
    let domain = FilletContactDomain2::AuthoredCurve(CurveCornerMode2::TrimOnly);
    let source =
        PreparedFilletCarrier2::new(ExactCornerCarrier2::Line(&line), family, domain, &policy)
            .unwrap();
    let [Some(support), None] = source.offsets(&Real::one(), family, &policy).unwrap() else {
        panic!("expected one line")
    };
    for (y, expected) in [(1, true), (2, false)] {
        let point = CurvePoint2::from(Point2::from_values(3, y));
        let query = || point_on_fillet_offset(&point, &support, true, domain, family, &policy);
        crate::test_support::after_denial(|| {
            assert_eq!(
                query(),
                Err(ExactCurveError::blocked(
                    CurveOperation2::Fillet,
                    family,
                    crate::UncertaintyReason::BudgetExhausted
                ))
            )
        });
        assert_eq!(query().unwrap(), expected);
    }
}

/// A left offset of a counterclockwise unit arc collapses to its
/// center at one unit and passes to the opposite radial side at two.
/// Neither outcome may escape after shared work has been denied.
#[test]
fn circle_offset_construction_refusal() {
    let source = PreparedFilletCarrier2::Arc {
        source: ExactCornerArc2::Native(
            CircularArc2::try_from_center(pt!(1, 0), pt!(0, 1), pt!(0, 0), false).unwrap(),
        ),
        radius: Real::one(),
    };
    let family = CurveFamily2::CircularArc;
    for distance in [1, 2] {
        let build = || source.offsets(&Real::from(distance), family, &CurveContext::STRICT);
        crate::test_support::after_denial(|| {
            assert_eq!(
                build().err(),
                Some(ExactCurveError::blocked(
                    CurveOperation2::Fillet,
                    family,
                    crate::UncertaintyReason::BudgetExhausted
                ))
            )
        });
        match build().unwrap() {
            [Some(FilletOffsetCarrier2::Point { point, .. }), None] => {
                assert_eq!(distance, 1);
                assert_eq!(point.coordinates(), Some(&pt!(0, 0)));
            }
            [Some(FilletOffsetCarrier2::Arc { signed_radius, .. }), None] => {
                assert_eq!(distance, 2);
                assert_eq!(signed_radius, r!(-1));
            }
            _ => panic!("one circular offset expected"),
        }
    }
}

/// Preserve an eastward chord's policy when preparation substitutes a
/// unit segment on its support. Both the offset and a later membership
/// query in a fresh observation depend on that directed source.
#[test]
fn qualified_line_offset() {
    use crate::{CurveCertainty, PredicatePolicy, evaluate_under};
    let policy = CurveContext::APPROXIMATE_512;
    let observe = PredicatePolicy::APPROXIMATE_512;
    let chord = evaluate_under(observe, || {
        policy.observe_approximate_512();
        crate::BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
            pt!(2, 1).into(),
            pt!(4, 1).into(),
            crate::bezier_offset::BezierAlgebraicChordAxisDirection2::PositiveX,
            &policy,
        )
        .unwrap()
    })
    .into_unverified();
    let family = CurveFamily2::Line;
    let domain = FilletContactDomain2::AuthoredCurve(CurveCornerMode2::TrimOnly);
    let prepare = || {
        PreparedFilletCarrier2::new(
            ExactCornerCarrier2::AlgebraicChord(&chord),
            family,
            domain,
            &policy,
        )
    };
    let source = evaluate_under(observe, prepare);
    assert_eq!(source.certainty(), CurveCertainty::Approximate512Consumed);
    let source = source.into_unverified().unwrap();
    let offset = || source.offsets(&Real::one(), family, &policy);
    let supports = evaluate_under(observe, offset);
    assert_eq!(supports.certainty(), CurveCertainty::Approximate512Consumed);
    let [Some(support), None] = supports.into_unverified().unwrap() else {
        panic!("one line expected")
    };
    assert!(matches!(support, FilletOffsetCarrier2::Line { .. }));
    let query =
        || point_on_fillet_offset(&pt!(3, 2).into(), &support, true, domain, family, &policy);
    let hit = evaluate_under(observe, query);
    assert_eq!(hit.certainty(), CurveCertainty::Approximate512Consumed);
    assert!(hit.into_unverified().unwrap());
    for reason in [
        policy.strict_predicate_pass(prepare).err(),
        policy.strict_predicate_pass(offset).err(),
        policy.strict_predicate_pass(query).err(),
    ] {
        assert_eq!(
            reason,
            Some(ExactCurveError::blocked(
                CurveOperation2::Fillet,
                family,
                crate::UncertaintyReason::Unsupported
            ))
        );
    }
}

/// Preparation must block before an exact line direction or a
/// precomputed radius can escape the denied scope.
#[test]
fn preparation_refusal() {
    let line = LineSeg2::try_new(pt!(0, 0), pt!(2, 0)).unwrap();
    let arc = CircularArc2::try_from_center(pt!(1, 0), pt!(0, 1), pt!(0, 0), false).unwrap();
    for family in [CurveFamily2::Line, CurveFamily2::CircularArc] {
        let query = || {
            PreparedFilletCarrier2::new(
                if family == CurveFamily2::Line {
                    ExactCornerCarrier2::Line(&line)
                } else {
                    ExactCornerCarrier2::Arc(&arc)
                },
                family,
                FilletContactDomain2::AuthoredCurve(CurveCornerMode2::TrimOnly),
                &CurveContext::STRICT,
            )
        };
        crate::test_support::after_denial(|| {
            assert_eq!(
                query().err(),
                Some(ExactCurveError::blocked(
                    CurveOperation2::Fillet,
                    family,
                    crate::UncertaintyReason::BudgetExhausted
                ))
            )
        });
        query().unwrap();
    }
}

/// The unit parallel of (t,t²) has scale 1−2/(1+4t²)^(3/2).
/// Both signs occur on `[0,1]`. Failure during a speculative one-sheet
/// analysis must block preparation. A fresh solve retains both offsets.
#[test]
fn parallel_sheets() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    let policy = CurveContext::STRICT;
    let parallel =
        crate::QuadraticBezier2::new(pt!(0, 0), Point2::new(r!(1 / 2), r!(0)), pt!(1, 1))
            .parallel_left(Real::one())
            .unwrap();
    let c = (Real::one() / r!(5).sqrt().unwrap()).unwrap();
    let fragment = crate::bezier_split::BezierSelectedFiberFragment2::new(
        crate::bezier_split::BezierSelectedFiberSource2::AnalyticParallel(parallel),
        crate::CurveParameterRange2::new_validated(r!(0).into(), r!(1).into()),
        pt!(0, 1).into(),
        Point2::new(r!(1) - r!(2) * &c, r!(1) + &c).into(),
    );
    let family = CurveFamily2::AnalyticParallel;
    let prepare = || {
        PreparedFilletCarrier2::new(
            ExactCornerCarrier2::SelectedFiber(&fragment),
            family,
            FilletContactDomain2::AuthoredCurve(CurveCornerMode2::TrimOnly),
            &policy,
        )
    };
    let result = with_budget(WorkBudget::ZERO, || {
        let attempt = prepare();
        assert_eq!(
            attempt.err(),
            Some(ExactCurveError::blocked(
                CurveOperation2::Fillet,
                family,
                crate::UncertaintyReason::BudgetExhausted
            ))
        );
    });
    assert!(result.result.is_err());
    let source = prepare().unwrap();
    let offsets = source.offsets(&r!(1 / 4), family, &policy).unwrap();
    for (offset, distance) in offsets.into_iter().zip([r!(5 / 4), r!(3 / 4)]) {
        let Some(FilletOffsetCarrier2::Parallel { support, .. }) = offset else {
            panic!("both regular sides must survive")
        };
        assert_eq!(support.distance(), &distance);
    }
}
