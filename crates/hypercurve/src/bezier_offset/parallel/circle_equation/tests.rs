//! Exact circle equations, selection of a normal sheet and retries
//! after a refused coefficient row or a cancelled root search.

use super::*;
use crate::QuadraticBezier2;
use crate::storage::interrupt_workspace_for;
use crate::test_support::{after_denial, check_rational_dispatch, decided_ok};
use BezierParameterRayDirection2::{Decreasing, Increasing};
use RealSign::{Negative, Positive};
use hypersolve::work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget};

/// The unit left parallel of (2t,−1) is (2t,0). Prepare the differential
/// so that faults target incidence and leave the source usable.
fn line() -> BezierParallel2 {
    let parallel = QuadraticBezier2::new(pt!(0, -1), pt!(1, -1), pt!(2, -1))
        .parallel_left(r!(1))
        .unwrap();
    parallel.differential().unwrap();
    parallel
}

/// At center (1,0) and radius 1/2 the near sheet meets the circle at
/// 1/4 and 3/4. The remote sheet y = −2 has no real contact.
/// Keep every stored high zero through the final subtraction.
#[test]
fn equation_rows() {
    let p = line();
    let source = p.source_power_basis().unwrap();
    let differential = p.differential().unwrap();
    let solve = || CircleEquation::new(&source, differential, &pt!(1, 0), &r!(1 / 4), p.distance());
    for (len, count) in [(1, 3), (3, 2), (4, 4), (5, 4)] {
        for skip in 0..count {
            assert!(matches!(
                interrupt_workspace_for::<Real, _>(len, skip, None, solve),
                Err(CurveError::StorageUnavailable)
            ));
        }
    }
    let eq = solve().unwrap();
    assert_eq!(eq.radial, [r!(11 / 4), r!(-4), r!(4), r!(0), r!(0)]);
    assert_eq!(eq.normal, [r!(-4), r!(0), r!(0), r!(0)]);
    let speed = parallel_speed_squared_polynomial(differential).unwrap();
    let relation = || eq.squared_relation(&speed);
    for (len, skip) in [(9, 0), (11, 0), (7, 0), (11, 1)] {
        assert_eq!(
            interrupt_workspace_for::<Real, _>(len, skip, None, relation),
            Err(CurveError::StorageUnavailable)
        );
    }
    assert_eq!(
        relation().unwrap(),
        [
            r!(57 / 4),
            r!(-88),
            r!(152),
            r!(-128),
            r!(64),
            r!(0),
            r!(0),
            r!(0),
            r!(0),
            r!(0),
            r!(0)
        ]
    );
}

/// Refuse every source coefficient row. The radius-1/2 circle
/// centered on the source cuts it at 1/4 and 3/4. Normalization
/// discards the high zeros only after all coefficients are available.
#[test]
fn source_rows() {
    let p = line();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || p.source_circle_polynomial(&pt!(1, -1), &r!(1 / 4), &policy);
        for (len, count) in [(1, 3), (3, 2), (5, 4)] {
            for skip in 0..count {
                assert!(matches!(
                    interrupt_workspace_for::<Real, _>(len, skip, None, query),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                ));
            }
        }
        after_denial(|| {
            assert!(matches!(
                query(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ))
        });
        let equation = decided_ok(check_rational_dispatch((0, 22), query));
        assert_eq!(equation.coefficients(), [r!(3 / 4), r!(-4), r!(4)]);
        assert_eq!(
            decided_ok(p.source_circle_incidence(
                &pt!(1, -1),
                &r!(1 / 4),
                &CurveParameterRange2::unit(),
                &policy
            )),
            [r!(1 / 4), r!(3 / 4)].map(BezierParameter2::Exact)
        );
    }
}

/// Refusal of either eleven-slot row blocks the full contact set.
/// Cancel during the last subtraction, then require both radial signs
/// on retry. The zero displacement uses the unsquared radial row.
#[test]
fn finite_crossings() {
    let p = line();
    let z = p.with_distance(r!(0)).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            p.circle_incidence_with_tangent_field(
                &pt!(1, 0),
                &r!(1 / 4),
                &CurveParameterRange2::unit(),
                &[],
                None,
                &policy,
            )
        };
        let zero = || {
            z.circle_incidence_with_tangent_field(
                &pt!(1, -1),
                &r!(1 / 4),
                &CurveParameterRange2::unit(),
                &[],
                None,
                &policy,
            )
        };
        let refused = Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        for skip in 0..2 {
            assert_eq!(
                interrupt_workspace_for::<Real, _>(11, skip, None, query).unwrap(),
                refused
            );
        }
        assert_eq!(
            interrupt_workspace_for::<Real, _>(5, 3, None, zero).unwrap(),
            refused
        );
        let token = CancellationToken::new();
        let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            assert_eq!(
                interrupt_workspace_for::<Real, _>(11, 1, Some(token.clone()), query).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
        let expected = [
            (BezierParameter2::Exact(r!(1 / 4)), Some(Negative)),
            (BezierParameter2::Exact(r!(3 / 4)), Some(Positive)),
        ];
        assert_eq!(
            decided_ok(check_rational_dispatch((100, 133), query)),
            expected
        );
        assert_eq!(
            decided_ok(check_rational_dispatch((27, 25), zero)),
            expected
        );
        assert_eq!(
            decided_ok(
                crate::evaluate_under(policy.predicate_policy(), || p.circle_incidence(
                    &pt!(1, 0),
                    &r!(1 / 4),
                    &CurveParameterRange2::unit(),
                    &[],
                    &policy
                ))
                .certified()
                .unwrap()
            ),
            expected
        );
    }
}

/// Continuing past t = 1 encounters the near and far sides of the
/// circle at 5/4 and 7/4. A ray does not report derivative signs.
/// Denied work and failed storage must leave both charts reusable.
#[test]
fn exterior_contacts() {
    let p = line();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let ray = decided_ok(p.incident_domain_from_parameter(&r!(1).into(), Increasing, &policy));
        let query = || p.circle_incidence_on_incident_ray(&pt!(3, 0), &r!(1 / 4), &ray, &policy);
        let source = || {
            p.source_circle_incidence_on_incident_ray(
                &pt!(3, -1),
                &r!(1 / 4),
                &r!(1),
                Increasing,
                &policy,
            )
        };
        for skip in 0..2 {
            assert_eq!(
                interrupt_workspace_for::<Real, _>(11, skip, None, query).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        after_denial(|| {
            assert_eq!(
                query().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert_eq!(
                source().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        let expected = [r!(5 / 4), r!(7 / 4)].map(BezierParameter2::Exact);
        assert_eq!(
            decided_ok(check_rational_dispatch((60, 23), source)),
            expected
        );
        assert_eq!(
            decided_ok(check_rational_dispatch((230, 125), query)),
            expected.map(|t| (t, None))
        );
        let reverse =
            decided_ok(p.incident_domain_from_parameter(&r!(0).into(), Decreasing, &policy));
        assert_eq!(
            decided_ok(p.circle_incidence_on_incident_ray(
                &pt!(-1, 0),
                &r!(1 / 4),
                &reverse,
                &policy
            )),
            [r!(-1 / 4), r!(-3 / 4)].map(|t| (BezierParameter2::Exact(t), None))
        );
    }
}

/// The second normal sheet of the chosen line is y = −2. A small
/// circle centered there meets the squared relation twice but has
/// no contact on the unit left offset, even with a negative weight.
#[test]
fn opposite_sheet() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for gauge in [1, -3] {
            let p =
                RationalBezier2::try_new(vec![pt!(0, -1), pt!(2, -1)], vec![Real::from(gauge); 2])
                    .unwrap()
                    .parallel_left(r!(1))
                    .unwrap();
            let solve = |y| {
                p.circle_incidence_with_tangent_field(
                    &pt!(1, y),
                    &r!(1 / 4),
                    &CurveParameterRange2::unit(),
                    &[],
                    None,
                    &policy,
                )
            };
            assert!(decided_ok(solve(-2)).is_empty());
            assert_eq!(
                decided_ok(solve(0)),
                [
                    (BezierParameter2::Exact(r!(1 / 4)), Some(Negative)),
                    (BezierParameter2::Exact(r!(3 / 4)), Some(Positive))
                ]
            );
            let ray =
                decided_ok(p.incident_domain_from_parameter(&r!(1).into(), Increasing, &policy));
            assert!(
                decided_ok(p.circle_incidence_on_incident_ray(
                    &pt!(3, -2),
                    &r!(1 / 4),
                    &ray,
                    &policy
                ))
                .is_empty()
            );
        }
    }
}

/// The rational line x = t/(2−t) reaches x = 4 at 8/5, then
/// x = −2 at 4 on a different affine component. Changing the common
/// weight sign preserves the barrier. Refuse the filter’s denominator copy
/// and its output slots independently of circle root isolation.
#[test]
fn pole_barrier() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let p = RationalBezier2::try_new(vec![pt!(0, 0), pt!(1, 0)], vec![r!(-2), r!(-1)])
            .unwrap()
            .parallel_left(r!(0))
            .unwrap();
        p.source_power_basis().unwrap();
        let query = || {
            p.source_circle_incidence_on_incident_ray(
                &pt!(1, 0),
                &r!(9),
                &r!(1),
                Increasing,
                &policy,
            )
        };
        let filter = || {
            source_ray_contacts(
                vec![
                    BezierParameter2::Exact(r!(8 / 5)),
                    BezierParameter2::Exact(r!(4)),
                ],
                Some(&[r!(-2), r!(1)]),
                &r!(1),
                Increasing,
                &policy,
            )
        };
        for result in [
            storage::refuse_workspace_for::<Real, _>(2, filter),
            storage::refuse_workspace_for::<BezierParameter2, _>(2, filter),
        ] {
            assert_eq!(
                result.unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        assert_eq!(decided_ok(filter()), [BezierParameter2::Exact(r!(8 / 5))]);
        assert_eq!(decided_ok(query()), [BezierParameter2::Exact(r!(8 / 5))]);
    }
}

/// For x = (2t−1)² the unique contact with the circle centered
/// at (1,0) of radius one is a stationary double root. The zero
/// offset needs no tangent. A nonzero shift still needs a frame.
#[test]
fn stationary_contact() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let p = QuadraticBezier2::new(pt!(1, 0), pt!(-1, 0), pt!(1, 0))
            .parallel_left(r!(0))
            .unwrap();
        let range = CurveParameterRange2::unit();
        let query = || p.circle_incidence(&pt!(1, 0), &r!(1), &range, &[], &policy);
        let t = BezierParameter2::Exact(r!(1 / 2));
        assert_eq!(
            decided_ok(p.source_circle_incidence(&pt!(1, 0), &r!(1), &range, &policy)),
            std::slice::from_ref(&t)
        );
        after_denial(|| {
            assert_eq!(
                query().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
        let actual = decided_ok(
            crate::evaluate_under(policy.predicate_policy(), query)
                .certified()
                .unwrap(),
        );
        assert_eq!(actual, [(t, Some(RealSign::Zero))]);
        assert!(p.data.source.differential.get().is_none());
        let shifted = p.with_distance(r!(1)).unwrap();
        assert_eq!(
            shifted
                .circle_incidence(&pt!(1, 0), &r!(1), &range, &[], &policy)
                .unwrap(),
            Classification::Uncertain(UncertaintyReason::Boundary)
        );
    }
}

/// The line y = −1 touches the unit circle centered at (1,0).
/// A multiplicity of four in the squared relation removes the
/// two radial factors. Refusing the radial copy must leave the
/// complete certificate available for another solve.
#[test]
fn certified_source_tangent() {
    let p = line().with_distance(r!(0)).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || {
            p.circle_incidence_with_tangent_field(
                &pt!(1, 0),
                &r!(1),
                &CurveParameterRange2::unit(),
                &[(r!(1 / 2), 4)],
                None,
                &policy,
            )
        };
        assert_eq!(
            interrupt_workspace_for::<Real, _>(5, 4, None, query).unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            decided_ok(query()),
            [(BezierParameter2::Exact(r!(1 / 2)), Some(RealSign::Zero))]
        );
    }
}
