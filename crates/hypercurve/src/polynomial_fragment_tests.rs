//! Refuse storage at each handoff of a selected graph. A fresh attempt
//! must still see the original chart, endpoints and traversal.

use super::BezierSplitFragment2;
use crate::bezier_region::{path_retained_fragments, transform_curve_fragment_similarity};
use crate::curve_region_boolean::CurveRegionBooleanContext;
use crate::curve_support::CurveSupport2;
use crate::storage::{interrupt_growth, interrupt_owner, refuse_workspace_for};
use crate::test_support::{assert_same_point, point, polynomial_diagonal};
use crate::{
    Classification, Curve2, CurveContext, CurveError, CurveOperation2, CurveParameterRange2,
    CurvePath2, CurveRegion2, ExactCurveError, PolynomialCurveBranch2, Real, RegionPointLocation,
    Similarity2, UncertaintyReason::StorageUnavailable,
};

/// Both ways to restrict the diagonal to `[0,1]` must retain the selected
/// origin at the end of the reversed piece. A second reversal restores it.
#[test]
fn restriction_and_reversal_retry() {
    let curve = polynomial_diagonal();
    let range = CurveParameterRange2::try_new(Real::zero().into(), Real::one().into()).unwrap();
    let ends = [range.start(), range.end()].map(|t| curve.point_at(t).unwrap());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let op = CurveOperation2::Subdivision;
        let spans = curve.source_spans(&policy, op).unwrap();
        let support = CurveSupport2::from_fragment(&spans[0].fragment);
        let restrict = || support.restrict_with_policy(range.clone(), None, true, &policy);
        assert_eq!(
            interrupt_owner::<PolynomialCurveBranch2, _>(0, None, restrict).unwrap_err(),
            ExactCurveError::blocked(op, curve.family(), StorageUnavailable)
        );
        let fragment = restrict().unwrap();
        let retain =
            || support.restrict_certified(range.clone(), Some(ends.clone()), true, &policy);
        assert_eq!(
            interrupt_owner::<PolynomialCurveBranch2, _>(0, None, retain).unwrap_err(),
            CurveError::StorageUnavailable
        );
        for piece in [fragment, retain().unwrap()] {
            let BezierSplitFragment2::Polynomial(branch) = &piece else {
                panic!("lost polynomial branch")
            };
            assert!(branch.is_reversed());
            assert_same_point(&branch.endpoint(true), &ends[1], &policy);
            assert_same_point(&branch.endpoint(false), &ends[0], &policy);
            assert_eq!(
                interrupt_owner::<PolynomialCurveBranch2, _>(0, None, || piece.reversed())
                    .unwrap_err(),
                CurveError::StorageUnavailable
            );
            assert_eq!(piece.reversed().unwrap().reversed().unwrap(), piece);
        }
    }
}

/// Translate the graph by (1,2) and verify both endpoint images.
#[test]
fn transform_retry() {
    let curve = polynomial_diagonal();
    let shift = Similarity2::try_from_real_affine(
        1.into(),
        0.into(),
        0.into(),
        1.into(),
        1.into(),
        2.into(),
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let spans = curve
            .source_spans(&policy, CurveOperation2::Transformation)
            .unwrap();
        let query = || transform_curve_fragment_similarity(&spans[0].fragment, &shift, &policy);
        assert_eq!(
            interrupt_owner::<PolynomialCurveBranch2, _>(0, None, query).unwrap_err(),
            ExactCurveError::blocked(
                CurveOperation2::Transformation,
                curve.family(),
                StorageUnavailable
            )
        );
        let BezierSplitFragment2::Polynomial(branch) = query().unwrap() else {
            panic!("lost transformed branch")
        };
        assert_same_point(&branch.endpoint(true), &point(0, 1).into(), &policy);
        assert_same_point(&branch.endpoint(false), &point(2, 3).into(), &policy);
    }
}

/// The empty region cannot contain the diagonal. Even this answer
/// must respect a denied work scope before testing the other operand.
#[test]
fn trim_location_retry() {
    let curve = polynomial_diagonal();
    let region = CurveRegion2::empty();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let spans = curve
            .source_spans(&policy, CurveOperation2::Boolean)
            .unwrap();
        let context =
            CurveRegionBooleanContext::try_new_curve_boundary(&[(0, &spans[0])], &region, &policy)
                .unwrap();
        let query = || context.trim_piece_location(0, &curve, curve.parameter_domain());
        crate::test_support::after_denial(|| {
            assert_eq!(
                query().unwrap_err(),
                ExactCurveError::blocked(
                    CurveOperation2::Boolean,
                    curve.family(),
                    crate::UncertaintyReason::BudgetExhausted
                )
            );
        });
        assert_eq!(query().unwrap(), RegionPointLocation::Outside);
    }
}

/// One slot per path curve covers the diagonal but a two-span spline
/// needs a further reservation. Neither refusal may publish a prefix.
#[test]
fn path_retry() {
    let curve = polynomial_diagonal();
    let path = CurvePath2::try_new(vec![curve.clone()]).unwrap();
    let spline = Curve2::try_polynomial_bspline(
        1,
        vec![point(0, 0), point(1, 0), point(1, 1)],
        vec![0.into(), 0.into(), 1.into(), 2.into(), 2.into()],
    )
    .unwrap();
    let joint = CurvePath2::try_new(vec![spline]).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || path_retained_fragments(&path, &policy);
        let denied = Classification::Uncertain(StorageUnavailable);
        crate::test_support::after_denial(|| {
            assert_eq!(
                query().unwrap(),
                Classification::Uncertain(crate::UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(
            refuse_workspace_for::<BezierSplitFragment2, _>(1, query).unwrap(),
            denied
        );
        let expected = curve
            .source_spans(&policy, CurveOperation2::Arrangement)
            .unwrap();
        let retained = query().unwrap();
        assert_eq!(
            retained,
            Classification::Decided(vec![expected[0].fragment.clone()])
        );
        let Classification::Decided(parts) = retained else {
            unreachable!()
        };
        let BezierSplitFragment2::Polynomial(branch) = &parts[0] else {
            panic!("lost diagonal")
        };
        assert!(std::ptr::eq(&**branch, curve.polynomial_branch().unwrap()));
        let expand = || path_retained_fragments(&joint, &policy);
        assert_eq!(
            interrupt_growth::<BezierSplitFragment2, _>(0, None, expand).unwrap(),
            denied
        );
        let Classification::Decided(parts) = expand().unwrap() else {
            panic!("spline retry blocked")
        };
        assert_eq!(parts.len(), 2);
        for (part, ends) in parts
            .iter()
            .zip([[point(0, 0), point(1, 0)], [point(1, 0), point(1, 1)]])
        {
            let BezierSplitFragment2::Materialized { curve, .. } = part else {
                panic!("expected native span")
            };
            assert_eq!(curve.endpoint_refs(), (&ends[0], &ends[1]));
        }
    }
}

/// A borrowed span, a support copy and a reconstructed curve all retain
/// the same selected graph. Only the curve needs fresh evaluation caches.
#[test]
fn share_unchanged_branch() {
    use crate::bezier_offset::allocations;
    let curve = polynomial_diagonal();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let op = CurveOperation2::Subdivision;
        let row = curve.source_spans(&policy, op).unwrap();
        let before = allocations();
        let support = CurveSupport2::from_fragment(&row[0].fragment);
        let copy = support.clone();
        let fragment = row[0].fragment.clone();
        assert_eq!(allocations(), before);
        let CurveSupport2::Polynomial(branch) = copy else {
            panic!("lost diagonal support")
        };
        let original = curve.polynomial_branch().unwrap();
        assert!(std::ptr::eq(&*branch, original));
        let rebuilt = Curve2::from_retained_fragment(fragment).unwrap();
        assert!(std::ptr::eq(rebuilt.polynomial_branch().unwrap(), original));
        assert_eq!(rebuilt, curve);
        assert_same_point(&rebuilt.start(), &point(-1, -1).into(), &policy);
        assert_same_point(&rebuilt.end(), &point(1, 1).into(), &policy);
    }
}

/// Refuse or cancel the second open graph’s endpoint pair. The first
/// carrier must be dropped and both traversals must survive a fresh query.
#[test]
fn endpoint_pair_retry() {
    let curve = polynomial_diagonal();
    let region = CurveRegion2::empty();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let reverse = curve.reversed_with_policy(&policy).unwrap().into_value();
        let op = CurveOperation2::Boolean;
        let first = curve.source_spans(&policy, op).unwrap();
        let second = reverse.source_spans(&policy, op).unwrap();
        let query = || {
            CurveRegionBooleanContext::try_new_curve_boundary(
                &[(0, &first[0]), (1, &second[0])],
                &region,
                &policy,
            )
        };
        assert_eq!(
            interrupt_owner::<[crate::CurvePoint2; 2], _>(1, None, query).err(),
            Some(ExactCurveError::blocked(
                op,
                curve.family(),
                StorageUnavailable
            ))
        );
        let token = crate::CancellationToken::new();
        let cancelled = hypersolve::work_budget::with_cancellable_budget(
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                let stopped =
                    interrupt_owner::<[crate::CurvePoint2; 2], _>(1, Some(token.clone()), query);
                assert_eq!(
                    stopped.err(),
                    Some(ExactCurveError::blocked(
                        op,
                        curve.family(),
                        crate::UncertaintyReason::BudgetExhausted
                    ))
                );
            },
        );
        assert_eq!(
            cancelled.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        let context = query().unwrap();
        for (index, graph) in [&curve, &reverse].into_iter().enumerate() {
            assert_eq!(
                context
                    .trim_piece_location(index, graph, graph.parameter_domain())
                    .unwrap(),
                RegionPointLocation::Outside
            );
        }
        assert_same_point(&reverse.start(), &point(1, 1).into(), &policy);
        assert_same_point(&reverse.end(), &point(-1, -1).into(), &policy);
    }
}
