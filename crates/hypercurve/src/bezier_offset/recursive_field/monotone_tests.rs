//! Compare distinct contacts of one equation and multiple views of a single selection.

use super::*;
use crate::test_support::decided_ok;
use std::cmp::Ordering;

/// The x-axis meets (2t,16t²−16t+3) at 1/4 and 3/4. The two
/// monotone brackets share their defining system and touch at 1/2.
fn crossings(policy: &CurveContext) -> [BezierRecursiveProjectiveParameter2; 2] {
    let parallel = QuadraticBezier2::new(pt!(0, 3), pt!(1, -5), pt!(2, 3))
        .parallel_left(Real::zero())
        .unwrap();
    let chord = decided_ok(BezierAlgebraicChord2::try_new(
        pt!(0, 0).into(),
        pt!(2, 0).into(),
        policy,
    ));
    let system = crate::storage::share(
        decided_ok(
            chord.recursive_projective_parallel_system_with_frame(&parallel, None, false, policy),
        )
        .unwrap(),
    )
    .unwrap();
    for t in [r!(1 / 4), r!(3 / 4)] {
        assert_eq!(
            decided_ok(system.incidence_sign_at_real(&t, policy)),
            RealSign::Zero
        );
    }
    [(r!(0), r!(1 / 2)), (r!(1 / 2), r!(1))].map(|(lo, hi)| {
        let sign = |t| decided_ok(system.incidence_sign_at_real(t, policy));
        let signs = (sign(&lo), sign(&hi));
        decided_ok(BezierRecursiveProjectiveParameter2::new_monotone(
            system.clone(),
            chord.clone(),
            parallel.clone(),
            lo,
            hi,
            signs.0,
            signs.1,
            policy,
        ))
    })
}

/// The equation alone cannot prove equality even when the brackets
/// touch. Check both the nonprojecting and full comparison paths.
#[test]
fn monotone_selections_keep_distinct_roots() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let [a, b] = crossings(&policy);
        assert_eq!(
            decided_ok(a.cmp_by_native_refinement(&b, &policy)),
            Ordering::Less
        );
        assert_eq!(
            decided_ok(b.cmp_by_native_refinement(&a, &policy)),
            Ordering::Greater
        );
        assert_eq!(decided_ok(a.cmp_by_refinement(&b, &policy)), Ordering::Less);
        assert_eq!(
            decided_ok(b.cmp_by_refinement(&a, &policy)),
            Ordering::Greater
        );
    }
}

/// Translating only the second visit gives 1/2, above 1/4.
/// Substituting one common source into the two maps reverses the order.
#[test]
fn monotone_selections_keep_independent_images() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let [a, b] = crossings(&policy);
        let shifted = decided_ok(b.projective_image_unbounded(
            &[r!(-1 / 4), r!(1)],
            &[r!(1), r!(0)],
            &policy,
        ));
        assert_eq!(
            decided_ok(a.cmp_by_refinement(&shifted, &policy)),
            Ordering::Less
        );
        assert_eq!(
            decided_ok(shifted.cmp_by_refinement(&a, &policy)),
            Ordering::Greater
        );
        // Reversing t in the second chart gives the same scalar as
        // the first root without sharing the underlying selection.
        let reflected =
            decided_ok(b.projective_image_unbounded(&[r!(1), r!(-1)], &[r!(1), r!(0)], &policy));
        assert_eq!(
            decided_ok(a.cmp_by_refinement(&reflected, &policy)),
            Ordering::Equal
        );
        assert_eq!(
            decided_ok(reflected.cmp_by_refinement(&a, &policy)),
            Ordering::Equal
        );
    }
}

/// At the first root the maps t/(1+t) and (1+5t)/(5+5t) give
/// 1/5 and 9/25. The cleared difference is −1−t, with the
/// quadratic slot retained. Both image intervals overlap.
#[test]
fn monotone_selections_compare_two_maps() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let [a, _] = crossings(&policy);
        let first =
            decided_ok(a.projective_image_unbounded(&[r!(0), r!(1)], &[r!(1), r!(1)], &policy));
        let second =
            decided_ok(a.projective_image_unbounded(&[r!(1), r!(5)], &[r!(5), r!(5)], &policy));
        let compare = || decided_ok(first.cmp_by_refinement(&second, &policy));
        assert_eq!(
            crate::test_support::check_rational_dispatch((0, 14), compare),
            Ordering::Less
        );
        assert_eq!(
            decided_ok(second.cmp_by_refinement(&first, &policy)),
            Ordering::Greater
        );
        let direct = matching_rows::<Real>(3, || {
            assert_eq!(
                decided_ok(
                    a.monotone_authority()
                        .unwrap()
                        .source_polynomial_sign(&[r!(-1), r!(-1), r!(0)], &policy)
                ),
                RealSign::Negative
            );
        });
        assert_eq!(
            matching_rows::<Real>(3, || assert_eq!(compare(), Ordering::Less)),
            direct
        );
    }
}

/// Zero-step, zero-polynomial and affine shortcuts cannot publish
/// results from a scope in which work has already been refused.
#[test]
fn monotone_selections_honor_denial() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let [root, _] = crossings(&policy);
        let a = root.monotone_authority().unwrap();
        let exact = decided_ok(a.refined_by(1, &policy));
        assert_eq!(exact.exact_source_value(), Some(&r!(1 / 4)));
        crate::test_support::after_denial(|| {
            let blocked = [
                matches!(
                    a.refined_by(0, &policy).unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ),
                matches!(
                    a.source_polynomial_sign(&[r!(0)], &policy).unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ),
                matches!(
                    a.mapped_polynomial_sign(&[r!(0)], &policy).unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ),
                matches!(
                    a.composed_map(&[r!(0), r!(1)], &[r!(1), r!(0)], &policy)
                        .unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ),
                matches!(
                    exact.promoted_source_parameter(&policy).unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ),
                matches!(
                    exact.order_to_real(&r!(1 / 4), &policy).unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ),
            ];
            assert_eq!(blocked, [true; 6]);
        });
        assert_eq!(
            decided_ok(a.refined_by(0, &policy)).exact_source_value(),
            Some(&r!(1 / 4))
        );
    }
}

/// An interrupted interval owner cannot leave a cached decline or
/// a preparing marker. The next call has to rebuild and share it.
#[test]
fn monotone_selections_retry_interval_owner() {
    let [root, _] = crossings(&CurveContext::STRICT);
    let a = root.monotone_authority().unwrap();
    let query = || a.prepared_interval_system();
    assert!(matches!(
        crate::storage::interrupt_owner::<BezierRecursiveProjectiveChordParallelIntervalSystem2, _>(
            0, None, query
        ),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    ));
    let token = crate::CancellationToken::new();
    let denied = hypersolve::work_budget::with_cancellable_budget(
        crate::WorkBudget::UNLIMITED,
        &token,
        || {
            assert!(matches!(
                crate::storage::interrupt_owner::<
                    BezierRecursiveProjectiveChordParallelIntervalSystem2,
                    _,
                >(0, Some(token.clone()), query),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        },
    );
    assert_eq!(
        denied.result.unwrap_err().kind(),
        crate::WorkKind::Cancellation
    );
    let prepared = crate::test_support::decided(query()).unwrap();
    let again = crate::test_support::decided(query()).unwrap();
    assert!(triomphe::Arc::ptr_eq(&prepared, &again));
}

/// Over [0,3/8] the parabola decreases strictly through the x-axis.
/// Refusing the shared incidence system must stop the production
/// constructor. Retry on the same carriers and reuse the contact.
#[test]
fn monotone_selections_retry_system_owner() {
    use crate::classify::LineSide;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let [root, _] = crossings(&policy);
        let a = root.monotone_authority().unwrap();
        let range = CurveParameterRange2::new_validated(r!(0).into(), r!(3 / 8).into());
        let run = || {
            a.side_chord
                .retained_monotone_parallel_contact_on_region_range(
                    &a.side_parallel,
                    &range,
                    [LineSide::Left, LineSide::Right],
                    RealSign::Negative,
                    &policy,
                )
        };
        assert!(matches!(
            crate::storage::interrupt_owner::<BezierRecursiveProjectiveChordParallelSystem2, _>(
                0, None, run
            ),
            Err(CurveError::StorageUnavailable)
        ));
        let hit = decided_ok(run()).unwrap();
        assert_eq!(hit.tangent_cross_sign, RealSign::Negative);
        assert_eq!(
            decided_ok(
                hit.parallel_parameter
                    .cmp_by_refinement(&r!(1 / 4).into(), &policy)
            ),
            Ordering::Equal
        );
        assert!(
            hit.point
                .coincides_with(&Point2::new(r!(1 / 2), r!(0)).into())
                .unwrap()
        );
    }
}

/// The first source bracket includes x=0, so the initial enclosure
/// cannot prove strict chord membership. Denying the first bisection
/// must stop clipping before it asks for another endpoint proof.
#[test]
fn monotone_selections_clip_failure() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let [root, _] = crossings(&policy);
        let a = root.monotone_authority().unwrap();
        let mut parameter = CurveParameter2::from_recursive_projective(root.clone());
        let clip = |parameter: &mut CurveParameter2| {
            a.side_chord.clip_monotone_contact(
                &a.side_parallel,
                None,
                RealSign::Positive,
                parameter,
                &policy,
            )
        };
        let denied = crate::storage::interrupt_owner::<
            BezierRecursiveProjectiveChordParallelIntervalSystem2,
            _,
        >(0, None, || clip(&mut parameter));
        assert!(
            matches!(
                denied,
                Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable
                ))
            ),
            "{denied:?}"
        );
        let clipped = crate::test_support::check_rational_dispatch((0, 183), || {
            decided_ok(clip(&mut parameter))
        });
        assert_eq!(clipped, Some(true));
        assert_eq!(
            decided_ok(parameter.cmp_by_refinement(&r!(1 / 4).into(), &policy)),
            Ordering::Equal
        );
    }
}

/// The first visit t=1/4 maps to t+1/4=1/2. On the original
/// parallel this is (1,-1), below both the x-axis and y=-x/2.
/// The fractional map t/(1+t) gives 1/5, at height 11/25.
/// An inverse map restores the original chart up to scale.
#[test]
fn monotone_selections_require_the_contact_parameter() {
    use crate::classify::LineSide;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let [root, _] = crossings(&policy);
        let source = root.monotone_authority().unwrap();
        let chord = &source.side_chord;
        let parallel = &source.side_parallel;
        let shifted = decided_ok(root.projective_image_unbounded(
            &[r!(1 / 4), r!(1)],
            &[r!(1), r!(0)],
            &policy,
        ));
        let query = |t: &BezierRecursiveProjectiveParameter2, target: &BezierAlgebraicChord2| {
            let parameter = CurveParameter2::from_recursive_projective(t.clone());
            let pt = BezierAnalyticParallelPoint2::new_with_region_parameter_and_tangent_distance(
                parallel.clone(),
                &parameter,
                r!(0),
                &policy,
            )
            .unwrap();
            let certified = t.certifies_monotone_chord_parallel_contact(target, parallel);
            let side = target
                .retained_procedural_point_side(&pt.into(), &policy)
                .unwrap();
            (certified, side)
        };
        assert_eq!(query(&root, chord), (true, Some(LineSide::On)));
        assert_eq!(query(&shifted, chord), (false, Some(LineSide::Right)));
        let diagonal = decided_ok(BezierAlgebraicChord2::try_new(
            chord.start().clone(),
            pt!(2, -1).into(),
            &policy,
        ));
        assert_eq!(query(&shifted, &diagonal), (false, Some(LineSide::Right)));
        let fraction =
            decided_ok(root.projective_image_unbounded(&[r!(0), r!(1)], &[r!(1), r!(1)], &policy));
        assert_eq!(query(&fraction, chord), (false, Some(LineSide::Left)));
        let restored = decided_ok(fraction.projective_image_unbounded(
            &[r!(0), r!(2)],
            &[r!(2), r!(-2)],
            &policy,
        ));
        assert_eq!(query(&restored, chord), (true, Some(LineSide::On)));
        let reversed = root.unit_complement().unwrap();
        assert_eq!(query(&reversed, chord), (false, Some(LineSide::On)));
    }
}
