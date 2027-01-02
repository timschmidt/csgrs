//! Exercise publication and replay of selected semicircle intervals.
//! The unit upper half-circle has cuts (1,0), (0,1), (−1,0) at 0, 1/2, 1.

use super::*;
use crate::storage::interrupt_owner;
use crate::test_support::{
    after_denial, assert_storage_blocker, decided_ok, qualified_observation,
};

/// Target just the range owner, independently of the selected frame or its caches.
type Data = crate::bezier_offset::BezierAlgebraicCuspSemicircleFragmentData2;
/// A directed interval on the unit half-circle, possibly restricted at the apex.
type Half = BezierAlgebraicCuspSemicircleFragment2;

/// Refuse and cancel the same range allocation before retrying on the original inputs.
#[track_caller]
fn retry<T>(build: impl Fn() -> CurveResult<T>) -> T {
    parallel_expression::owner::<Data, _>(0, || {
        crate::policy::classify_resource_errors(build().map(Classification::Decided))
    });
    build().unwrap()
}

/// A unique record can change in place. A shared one must detach exactly when
/// its claims change. Preserve the original claims through failed publication.
#[test]
fn tangent_claims_detach_only_for_a_changed_shared_record() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = synthetic_independent_unit_cusp_semicircle(&policy);
        let raw = retry(|| Half::full(circle.clone(), &policy));
        let marked = retry(|| raw.clone().with_certified_tangent_endpoints());
        let cleared = retry(|| marked.clone().without_certified_tangent_endpoints());
        for start in [false, true] {
            assert!(!raw.certified_tangent_endpoint(start));
            assert!(marked.certified_tangent_endpoint(start));
            assert!(!cleared.certified_tangent_endpoint(start));
        }
        let same = marked.clone().with_certified_tangent_endpoints().unwrap();
        assert!(triomphe::Arc::ptr_eq(&same.data, &marked.data));
        let address = triomphe::Arc::as_ptr(&raw.data);
        let unique = raw.with_certified_tangent_endpoints().unwrap();
        assert_eq!(address, triomphe::Arc::as_ptr(&unique.data));
        assert!(unique.certified_tangent_endpoint(true));
        assert!(unique.certified_tangent_endpoint(false));
        assert_eq!(unique, marked);
    }
}

/// Reversal swaps traversal endpoints without moving cached source images.
/// Translation and the inward parallel must compute images on their own supports.
#[test]
fn reversed_and_transported_endpoint_images() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let circle = synthetic_independent_unit_cusp_semicircle(&policy);
        let make = || {
            Half::try_new(
                circle.clone(),
                BezierAlgebraicCuspSemicircleParameter2::Exact(r!(0)),
                BezierAlgebraicCuspSemicircleParameter2::Exact(r!(1)),
                false,
                &policy,
            )
        };
        parallel_expression::owner::<Data, _>(0, make);
        let source = decided_ok(make());
        let image =
            |half: &Half, start| decided_ok(half.endpoint_point_image(start, &policy)).unwrap();
        let first = image(&source, true);
        let last = image(&source, false);
        assert_eq!(first.exact_point(&policy).unwrap(), Some(pt!(1, 0)));
        assert_eq!(last.exact_point(&policy).unwrap(), Some(pt!(-1, 0)));
        let reversed =
            retry(|| crate::test_support::check_rational_dispatch((0, 0), || source.reversed()));
        assert!(image(&reversed, false).shares_storage(&first));
        assert!(image(&reversed, true).shares_storage(&last));
        let retained = crate::Curve2::from_retained_fragment(
            crate::BezierSplitFragment2::AlgebraicCuspSemicircle(source.clone()),
        )
        .unwrap();
        assert_storage_blocker(
            interrupt_owner::<Data, _>(0, None, || retained.reversed()),
            crate::CurveOperation2::Reversal,
        );
        let back = retained.reversed().unwrap();
        assert!(matches!(back.retained_fragment(),
            Some(crate::BezierSplitFragment2::AlgebraicCuspSemicircle(actual)) if actual == &reversed));
        let translation =
            Similarity2::try_from_real_affine(r!(1), r!(0), r!(0), r!(1), r!(2), r!(3)).unwrap();
        let moved = retry(|| source.transform_similarity(&translation));
        let offset = || source.offset_left(&r!(1 / 2), &policy);
        parallel_expression::owner::<Data, _>(0, offset);
        let inward = decided_ok(offset()).unwrap();
        for (changed, a, b) in [
            (moved, pt!(3, 3), pt!(1, 3)),
            (inward, pt!(r!(1 / 2), 0), pt!(r!(-1 / 2), 0)),
        ] {
            assert!(changed.data.start_point_image.get().is_none());
            assert!(changed.data.end_point_image.get().is_none());
            assert_eq!(image(&changed, true).exact_point(&policy).unwrap(), Some(a));
            assert_eq!(
                image(&changed, false).exact_point(&policy).unwrap(),
                Some(b)
            );
        }
        assert!(image(&source, true).shares_storage(&first));
        assert!(image(&source, false).shares_storage(&last));
    }
}

/// Give only the second traversal interval an approximate dependency.
/// Even an identical shared cut cannot upgrade either the operation or
/// the joined interval. Restricting again must preserve the dependency.
#[test]
fn merged_range_replays_both_inputs_after_denial() {
    use BezierAlgebraicCuspSemicircleParameter2::Exact;
    let strict = CurveContext::STRICT;
    let policy = CurveContext::APPROXIMATE_512;
    let whole = Half::full(synthetic_independent_unit_cusp_semicircle(&strict), &strict)
        .unwrap()
        .with_certified_tangent_endpoints()
        .unwrap();
    for reversed in [false, true] {
        let mid = Exact(r!(1 / 2));
        let piece = |lower: bool, ctx: &CurveContext| {
            let (a, b) = if lower {
                (whole.start_parameter(), &mid)
            } else {
                (&mid, whole.end_parameter())
            };
            whole.restrict_certified(a, b, reversed, ctx)
        };
        let first = retry(|| piece(!reversed, &strict));
        let second = crate::policy::resolve_certified_operation(&policy, |ctx| {
            ctx.observe_approximate_512();
            piece(reversed, ctx)
        })
        .unwrap()
        .value;
        assert!(first.certified_tangent_endpoint(true));
        assert!(!first.certified_tangent_endpoint(false));
        assert!(!second.certified_tangent_endpoint(true));
        assert!(second.certified_tangent_endpoint(false));
        assert!(matches!(
            first.coalesced_with_next(&second, &strict),
            Err(CurveError::IncompatiblePredicatePolicy)
        ));
        let join = || first.coalesced_with_next(&second, &policy);
        after_denial(|| {
            assert!(matches!(
                join(),
                Err(CurveError::Blocked {
                    reason: UncertaintyReason::BudgetExhausted
                })
            ))
        });
        let merged = retry(|| qualified_observation(join)).unwrap();
        assert_eq!(merged.is_reversed(), reversed);
        assert!(merged.certified_tangent_endpoint(true));
        assert!(merged.certified_tangent_endpoint(false));
        assert!(
            merged
                .start_parameter()
                .shares_exact_evidence(whole.start_parameter())
        );
        assert!(
            merged
                .end_parameter()
                .shares_exact_evidence(whole.end_parameter())
        );
        let trimmed = qualified_observation(|| {
            merged.restrict_certified(whole.start_parameter(), &mid, reversed, &policy)
        })
        .unwrap();
        let parallel = decided_ok(qualified_observation(|| {
            merged.offset_left(&r!(1 / 2), &policy)
        }))
        .unwrap();
        for result in [merged.reversed().unwrap(), trimmed, parallel, merged] {
            result.validate_policy(&policy).unwrap();
            assert!(matches!(
                result.validate_policy(&strict),
                Err(CurveError::IncompatiblePredicatePolicy)
            ));
        }
    }
}
