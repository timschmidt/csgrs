//! Storage and work boundaries for A + B√S over recursive coefficients.

use super::*;
use crate::test_support::{after_denial, check_rational_dispatch, decided_ok};
use hypersolve::work_budget::{CancellationToken, WorkBudget, WorkKind, with_cancellable_budget};

/// The initially empty memo shared by copies of one signed equation.
pub(super) type Norm = OnceLock<Vec<RecursiveQuadraticValue>>;

/// Refuse the selected owner, then signal cancellation at the same
/// reservation. Both must stop publication even for optional shortcuts.
#[track_caller]
pub(super) fn owner<T: ?Sized, R>(skip: usize, run: impl Fn() -> CurveResult<Classification<R>>) {
    let interrupt = |token| crate::storage::interrupt_owner::<T, _>(skip, token, &run);
    assert!(matches!(
        interrupt(None),
        Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable
        ))
    ));
    let cancel = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &cancel, || {
        assert!(matches!(
            interrupt(Some(cancel.clone())),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ));
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
}

/// The chord on y=0 meets (t,t−1) at t=1. The determinant and
/// both coordinate differences need separate norm caches.
#[test]
fn chord_owners() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parallel = pair_radial_replay::diagonal();
        let chord = decided_ok(BezierAlgebraicChord2::try_new(
            pt!(0, 0).into(),
            pt!(2, 0).into(),
            &policy,
        ));
        let build = || {
            chord.recursive_projective_parallel_system_with_frame(&parallel, None, true, &policy)
        };
        owner::<[RecursiveQuadraticValue], _>(0, build);
        for skip in 0..3 {
            owner::<Norm, _>(skip, build);
        }
        let system = decided_ok(build()).unwrap();
        check_rational_dispatch((0, 3), || decided_ok(build()).unwrap());
        assert_eq!(
            decided_ok(system.incidence_sign_at_real(&Real::one(), &policy)),
            RealSign::Zero
        );
    }
}

/// Incidence, half selection, diameter, radius and tangent dot share
/// one speed polynomial but each has its own magnitude difference.
#[test]
fn circle_owners() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let parallel = pair_radial_replay::diagonal();
        let circle = independent_pair_radial_unit_circle(&policy);
        let build = || circle.recursive_circle_target_system(&parallel, false, true, &policy);
        owner::<[RecursiveQuadraticValue], _>(0, build);
        for skip in 0..5 {
            owner::<Norm, _>(skip, build);
        }
        owner::<BezierDirectPairRadialParallelFastPath2, _>(0, build);
        owner::<BezierRecursiveCircleTargetSystem2, _>(0, build);
        let system = decided_ok(build());
        check_rational_dispatch((202, 5092), || decided_ok(build()));
        check_rational_dispatch((4, 331), || {
            system.expression_projection(&system.circle).unwrap()
        });
        for other in [
            &system.selected_half_plane,
            &system.diameter,
            &system.radius_squared_denominator,
            &system.tangent_dot_source,
        ] {
            assert!(std::ptr::eq(
                &*system.circle.speed_squared,
                &*other.speed_squared
            ));
            assert!(!std::ptr::eq(
                &*system.circle.squared_magnitude,
                &*other.squared_magnitude
            ));
        }
        assert!(system.direct_pair_fast_path.is_some());
    }
}

/// Projection of an existing norm should allocate exactly the same
/// number of coefficient rows as projecting the borrowed slice directly.
#[test]
fn project_cached_norm() {
    let policy = CurveContext::STRICT;
    let parallel = pair_radial_replay::diagonal();
    let circle = independent_pair_radial_unit_circle(&policy);
    let system = decided_ok(circle.recursive_circle_target_system(&parallel, false, true, &policy));
    let norm = system.circle.squared_magnitude_difference().unwrap();
    let expected = system.projection.as_ref().unwrap();
    let direct = matching_rows::<RecursiveQuadraticValue>(norm.len(), || {
        assert_eq!(&system.projected_polynomial(norm).unwrap(), expected);
    });
    assert_eq!(
        matching_rows::<RecursiveQuadraticValue>(norm.len(), || {
            assert_eq!(
                &system.expression_projection(&system.circle).unwrap(),
                expected
            );
        }),
        direct
    );
}

/// A sign callback can consume the remaining work and still return a
/// sign. Check every boundary, including the same-sign shortcut.
#[test]
fn sign_denial() {
    use hypersolve::work_budget::{consume, with_budget};
    let policy = CurveContext::STRICT;
    let parallel = pair_radial_replay::diagonal();
    let circle = independent_pair_radial_unit_circle(&policy);
    let system = decided_ok(circle.recursive_circle_target_system(&parallel, false, true, &policy));
    let exhausted = Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    after_denial(|| {
        assert_eq!(
            system
                .circle
                .sign_with_positive_speed(&policy, |_| unreachable!())
                .unwrap(),
            exhausted
        );
    });
    for limit in 1..=4 {
        let mut calls = 0;
        let result = with_budget(WorkBudget::ZERO, || {
            let sign = system
                .circle
                .sign_with_positive_speed(&policy, |_| {
                    calls += 1;
                    if calls == limit {
                        consume(WorkKind::RootRefinement, 1).unwrap_err();
                    }
                    Ok(Classification::Decided(if limit == 4 && calls == 3 {
                        RealSign::Negative
                    } else {
                        RealSign::Positive
                    }))
                })
                .unwrap();
            assert_eq!(sign, exhausted);
        });
        assert_eq!(result.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(calls, limit);
    }
}

/// Cancellation during lazy identity creation leaves both the key
/// and the previous target's equation cache available for retry.
#[test]
fn cancel_key() {
    let policy = CurveContext::STRICT;
    let circle = independent_pair_radial_unit_circle(&policy);
    let first = pair_radial_replay::diagonal();
    let second = pair_radial_replay::diagonal();
    let query = |target: &BezierParallel2| circle.recursive_circle_parallel_system(target, &policy);
    let warm = decided_ok(query(&first));
    let cancel = CancellationToken::new();
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &cancel, || {
        assert!(matches!(
            crate::storage::interrupt_owner::<(), _>(0, Some(cancel.clone()), || query(&second)),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ));
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert!(second.data.equation_key.get().is_none());
    assert!(std::ptr::eq(&*warm, &*decided_ok(query(&first))));
    assert!(!std::ptr::eq(&*warm, &*decided_ok(query(&second))));
}
