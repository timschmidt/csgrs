//! Exercise ordered role and fill evidence through region publication.

use super::*;
use crate::storage::{interrupt_owner, with_refused_workspace};
use CurveRegionLoopRole::{Hole, Material};

/// Three separated analytic loops avoid the interned one- and two-loop lists.
fn disjoint_three(policy: &CurveContext) -> Vec<CurveRegionBoundaryLoop2> {
    vec![
        analytic_loop(4, 0, 0, policy),
        analytic_loop(2, 10, 4, policy),
        analytic_loop(2, 20, 8, policy),
    ]
}

/// A second proof must agree with the first, even on a unique handle.
/// Keep the original normalized side and ownership answers on other handles.
#[test]
fn conflicting_loop_roles() {
    let region = shared_disjoint_loops()
        .with_certified_all_material_loop_roles(2)
        .unwrap();
    assert!(matches!(
        region
            .clone()
            .with_certified_loop_roles(vec![Material, Hole]),
        Err(CurveError::Topology(_))
    ));
    assert_eq!(region.loop_roles().unwrap(), [Material; 2]);
    assert_eq!(region.filled_side_is_left().unwrap(), [true; 2]);
    assert!(matches!(
        region.with_certified_loop_roles(vec![Hole, Material]),
        Err(CurveError::Topology(_))
    ));
}

/// Interrupt the role slice and the detached carrier. The source has a
/// complete side proof and must remain usable even if the copy fails.
#[test]
fn detached_role_storage() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let source = CurveRegion2::new(disjoint_three(&policy))
            .unwrap()
            .with_regularized_filled_left_topology(&policy)
            .unwrap();
        let attach = || source.clone().with_certified_all_material_loop_roles(3);
        for boundary in source.boundary_loops() {
            assert_eq!(boundary.rational_evaluators().unwrap().len(), 4);
        }
        // Role and boundary tables have three entries. Each of three
        // loops copies four fragments, source indices and evaluator slots.
        for (len, skip) in (0..2).map(|n| (3, n)).chain((0..9).map(|n| (4, n))) {
            assert_eq!(
                with_refused_workspace(len, skip, attach).unwrap_err(),
                CurveError::StorageUnavailable
            );
            assert!(source.data.certified_loop_roles.is_none());
        }
        let token = crate::CancellationToken::new();
        let attempt = crate::evaluate_with_cancellable_budget(
            policy.predicate_policy(),
            crate::WorkBudget::UNLIMITED,
            &token,
            || {
                assert_eq!(
                    interrupt_owner::<CurveRegionData2, _>(0, Some(token.clone()), attach)
                        .unwrap_err(),
                    CurveError::UncertainFiniteCurveProjection {
                        reason: UncertaintyReason::BudgetExhausted
                    }
                );
            },
        );
        assert_eq!(
            attempt.result.unwrap_err().kind(),
            crate::WorkKind::Cancellation
        );
        let copy = attach().unwrap();
        assert_eq!(copy.loop_roles().unwrap(), [Material; 3]);
        assert!(std::ptr::eq(
            source.filled_side_is_left().unwrap(),
            copy.filled_side_is_left().unwrap()
        ));
        for (before, after) in source.boundary_loops().iter().zip(copy.boundary_loops()) {
            assert_eq!(before.arrangement_sources(), after.arrangement_sources());
        }
        assert!(source.data.certified_loop_roles.is_none());
    }
}

/// Deny the owned role, rule and side tables in order. A successful retry
/// preserves the distinct authored rules and the explicit orientation.
#[test]
fn authored_role_storage() {
    // The analytic fixture also needs three-slot reservations.
    // Arm the fault only after all three source loops have been validated.
    let loops = disjoint_three(&CurveContext::STRICT);
    let make = || {
        CurveRegion2::try_new_with_loop_topology(
            loops.clone(),
            vec![Material; 3],
            vec![FillRule::NonZero, FillRule::EvenOdd, FillRule::NonZero],
            vec![CurveBoundaryInteriorSide2::Left; 3],
        )
    };
    for skip in 0..3 {
        assert_eq!(
            with_refused_workspace(3, skip, make).unwrap_err(),
            CurveError::StorageUnavailable
        );
    }
    for refused in [
        interrupt_owner::<[CurveRegionLoopRole], _>(0, None, make),
        interrupt_owner::<[FillRule], _>(0, None, make),
        interrupt_owner::<[bool], _>(0, None, make),
    ] {
        assert_eq!(refused.unwrap_err(), CurveError::StorageUnavailable);
    }
    let raw = make().unwrap();
    assert_eq!(
        raw.data.authored_fill_rules().unwrap(),
        [FillRule::NonZero, FillRule::EvenOdd, FillRule::NonZero]
    );
    assert_eq!(raw.loop_roles().unwrap(), [Material; 3]);
    assert_eq!(raw.filled_side_is_left().unwrap(), [true; 3]);
}

/// A refused carrier cannot become a successful empty region.
#[test]
fn region_owner_storage() {
    let loops = disjoint_three(&CurveContext::STRICT);
    let make = || CurveRegion2::new(loops.clone());
    assert_eq!(
        interrupt_owner::<CurveRegionData2, _>(0, None, make).unwrap_err(),
        CurveError::StorageUnavailable
    );
    assert_eq!(make().unwrap().into_boundary_loops(), loops);
}

/// A failed control copy on one retained edge cannot poison later
/// incidence queries or a clone of the same boundary.
#[test]
fn retained_evaluators_retry() {
    let mut parts = single_quadratic_loop_region(false)
        .into_boundary_loops()
        .pop()
        .unwrap()
        .fragments;
    let BezierSplitFragment2::Materialized { start, end, curve } = parts[1].clone() else {
        unreachable!()
    };
    parts[1] = BezierSplitFragment2::RetainedBezier {
        reversed: false,
        start,
        end,
        source_curve: curve,
        start_image: None,
        end_image: None,
    };
    let boundary = CurveRegionBoundaryLoop2::new(parts, &CurveContext::STRICT).unwrap();
    assert_eq!(
        with_refused_workspace(3, 0, || boundary.rational_evaluators()).unwrap_err(),
        CurveError::StorageUnavailable
    );
    let copy = boundary.clone();
    for candidate in [&boundary, &copy] {
        let entries = candidate.rational_evaluators().unwrap();
        assert!(matches!(entries, [None, Some(_), None, None]));
        assert!(std::ptr::eq(
            entries,
            candidate.rational_evaluators().unwrap()
        ));
        assert_eq!(
            candidate
                .classify_point_raw(&p(2, 1), &CurveContext::STRICT)
                .unwrap(),
            Classification::Decided(ContourPointLocation::Boundary)
        );
    }
}

/// Optional line merging may decline on geometry. Refusing its adjacency
/// or output row must stop public admission for either role.
#[test]
fn native_compaction_storage() {
    use crate::events::tests::rectangle;
    let outer = rectangle(0, 0, 8, 8);
    let inner = rectangle(2, 2, 6, 6);
    for policy in [
        crate::PredicatePolicy::STRICT,
        crate::PredicatePolicy::APPROXIMATE_512,
    ] {
        crate::evaluate_under(policy, || {
            let admit =
                || CurveRegion2::try_from_native_contours(vec![outer.clone()], vec![inner.clone()]);
            for skip in 0..4 {
                assert!(matches!(with_refused_workspace(4, skip, admit),
                    Err(ExactCurveError::Blocked(blocker))
                    if blocker.operation() == CurveOperation2::Construction
                        && blocker.reason() == UncertaintyReason::StorageUnavailable));
            }
            let region = admit().unwrap();
            assert_eq!(region.loop_roles().unwrap(), [Material, Hole]);
            assert_eq!(region.filled_side_is_left().unwrap(), [true; 2]);
            assert_eq!(
                region.classify_point(&p(3, 3).into()).unwrap(),
                crate::RegionPointLocation::Outside
            );
            assert_eq!(
                region.classify_point(&p(1, 1).into()).unwrap(),
                crate::RegionPointLocation::Inside
            );
        })
        .certified()
        .unwrap();
    }
}

/// Qualification requires independent owner storage. A failed publication
/// must leave the strict source usable, and retry must retain the dependency.
#[test]
fn qualified_owner_retry() {
    let source = shared_disjoint_loops()
        .with_certified_all_material_loop_roles(2)
        .unwrap();
    let qualify = || {
        crate::evaluate_under(crate::PredicatePolicy::APPROXIMATE_512, || {
            let ctx = CurveContext::APPROXIMATE_512;
            ctx.observe_approximate_512();
            source.clone().with_consumed_topology_policy(&ctx)
        })
    };
    let refused = interrupt_owner::<CurveRegionData2, _>(0, None, qualify);
    assert_eq!(refused.certainty(), CurveCertainty::Approximate512Consumed);
    assert_eq!(
        refused.into_unverified().unwrap_err(),
        CurveError::StorageUnavailable
    );
    let retry = qualify();
    assert_eq!(retry.certainty(), CurveCertainty::Approximate512Consumed);
    let qualified = retry.into_unverified().unwrap();
    assert_eq!(source.loop_roles().unwrap(), [Material; 2]);
    assert!(
        matches!(qualified.loop_roles(), Err(ExactCurveError::Blocked(blocker))
        if blocker.reason() == UncertaintyReason::Predicate)
    );
    let replay = crate::evaluate_under(crate::PredicatePolicy::APPROXIMATE_512, || {
        qualified.loop_roles()
    });
    assert_eq!(replay.certainty(), CurveCertainty::Approximate512Consumed);
    assert_eq!(replay.into_unverified().unwrap(), [Material; 2]);
    assert_eq!(source.filled_side_is_left().unwrap(), [true; 2]);
}

/// Denying either the contour row or its segments must leave the shared
/// native view uninitialized. Retry recovers the original square, with no
/// terminal consumption even under the permissive policy.
#[test]
fn native_view_storage_retry() {
    use crate::storage::refuse_workspace_for;
    for policy in [
        crate::PredicatePolicy::STRICT,
        crate::PredicatePolicy::APPROXIMATE_512,
    ] {
        crate::evaluate_under(policy, || {
            let region = single_quadratic_loop_region(false)
                .with_certified_all_material_loop_roles(1)
                .unwrap();
            let alias = region.clone();
            let view = || region.native_contours_fast_path();
            let refusal = ExactCurveError::blocked_unattributed(
                CurveOperation2::NativeTopology,
                UncertaintyReason::StorageUnavailable,
            );
            assert_eq!(
                refuse_workspace_for::<Contour2, _>(1, view).err(),
                Some(refusal.clone())
            );
            assert_eq!(
                refuse_workspace_for::<Segment2, _>(4, view).err(),
                Some(refusal)
            );
            let recovered = alias.native_contours_fast_path().unwrap().unwrap();
            let [outer] = recovered.material_contours() else {
                panic!("one square")
            };
            assert!(recovered.hole_contours().is_empty());
            assert!(outer.has_same_exact_boundary(&crate::events::tests::rectangle(0, 0, 2, 2)));
            assert!(std::ptr::eq(
                outer,
                &view().unwrap().unwrap().material_contours()[0]
            ));
        })
        .certified()
        .unwrap();
    }
}

/// A certified role cannot supply a missing line contour or segment.
/// Both allocations must be retried before the view is usable.
#[test]
fn line_view_storage_retry() {
    use crate::storage::refuse_workspace_for;
    let region = single_quadratic_loop_region(false)
        .with_certified_all_material_loop_roles(1)
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let query = || region.certified_line_image_region(&policy).unwrap();
        for result in [
            refuse_workspace_for::<Contour2, _>(1, query),
            refuse_workspace_for::<Segment2, _>(4, query),
        ] {
            assert!(matches!(
                result,
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
        }
        let recovered = crate::test_support::decided(query());
        assert!(recovered.hole_contours().is_empty());
        assert_eq!(
            recovered.material_contours(),
            [crate::events::tests::rectangle(0, 0, 2, 2)]
        );
    }
}

/// Refusal of either destination withholds the entire frame. Regrouping
/// moves both segment arrays even when restoring a different fill rule.
#[test]
fn native_role_tables_retry() {
    use crate::events::tests::rectangle;
    use CurveBoundaryInteriorSide2::{Left, Right};
    let outer = rectangle(0, 0, 8, 8);
    let inner = rectangle(2, 2, 6, 6);
    let frame =
        CurveRegion2::try_from_native_contours(vec![outer.clone()], vec![inner.clone()]).unwrap();
    let region = CurveRegion2::try_new_with_loop_topology(
        frame.into_boundary_loops(),
        vec![Material, Hole],
        vec![FillRule::EvenOdd, FillRule::NonZero],
        vec![Left, Right],
    )
    .unwrap();
    let group =
        || region.region_from_line_contours(vec![outer.clone(), inner.clone()], &[Material, Hole]);
    for skip in 0..2 {
        assert_eq!(
            with_refused_workspace(1, skip, group),
            Err(CurveError::StorageUnavailable)
        );
    }
    let addresses = [outer.segments().as_ptr(), inner.segments().as_ptr()];
    let result = region
        .region_from_line_contours(vec![outer, inner], &[Material, Hole])
        .unwrap();
    let [material] = result.material_contours() else {
        panic!("one outer loop")
    };
    let [hole] = result.hole_contours() else {
        panic!("one hole")
    };
    assert_eq!(
        [material.segments().as_ptr(), hole.segments().as_ptr()],
        addresses
    );
    assert_eq!(material.fill_rule(), FillRule::EvenOdd);
    assert_eq!(hole.fill_rule(), FillRule::NonZero);
    assert_eq!(material.segments(), rectangle(0, 0, 8, 8).segments());
    assert_eq!(hole.segments(), rectangle(2, 2, 6, 6).segments());
}

/// Failure to build a square's first native view cannot be hidden by affine
/// transport. A retry must re-admit the translated square with its fill intact.
#[test]
fn similarity_retries_native_square() {
    let map = crate::Similarity2::try_from_real_affine(
        1.into(),
        0.into(),
        0.into(),
        1.into(),
        3.into(),
        4.into(),
    )
    .unwrap();
    let region = single_quadratic_loop_region(false)
        .with_certified_all_material_loop_roles(1)
        .unwrap();
    assert!(!region.has_algebraic_fragments());
    let run = || region.transform_similarity(&map);
    let error = crate::storage::refuse_workspace_for::<Contour2, _>(1, run).unwrap_err();
    assert!(matches!(error, ExactCurveError::Blocked(b)
        if b.operation() == CurveOperation2::Transformation
            && b.reason() == UncertaintyReason::StorageUnavailable));
    let image = run().unwrap();
    let view = image.native_contours_fast_path().unwrap().unwrap();
    assert!(view.hole_contours().is_empty());
    let [outer] = view.material_contours() else {
        panic!("one translated square")
    };
    assert!(outer.has_same_exact_boundary(&crate::events::tests::rectangle(3, 4, 5, 6)));
}

/// Refuse the path segment array or either role table while rebuilding
/// a native view. A second path still contributes a hole on retry.
#[test]
fn native_path_storage_retry() {
    let paths = [
        crate::test_support::triangle_path(0, 10),
        crate::test_support::triangle_path(1, 2),
    ];
    let run = || {
        native_region_from_curve_paths(
            &paths,
            &[Material, Hole],
            &[FillRule::NonZero, FillRule::EvenOdd],
        )
    };
    for skip in 0..2 {
        assert_eq!(
            crate::storage::interrupt_workspace_for::<Segment2, _>(3, skip, None, run),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(
            crate::storage::interrupt_growth::<Contour2, _>(skip, None, run),
            Err(CurveError::StorageUnavailable)
        );
    }
    let region = run().unwrap().unwrap();
    assert_eq!(region.material_contours()[0].fill_rule(), FillRule::NonZero);
    assert_eq!(region.hole_contours()[0].fill_rule(), FillRule::EvenOdd);
}
