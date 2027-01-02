//! Exact boundary samples, role evidence and ownership through component extraction.

use super::*;
use crate::storage::{interrupt_workspace, with_refused_workspace};
use crate::test_support::{after_denial, cubic_loop, decided_ok, perforated_triangle};
use crate::{CancellationToken, WorkBudget, WorkKind};

/// A rational arc closed by a quadratic chord. Supply the exact midpoint
/// of the two endpoints so the chord is linear in its parameter.
/// Materialized admission leaves the power coefficients cold.
fn materialized_cap(
    ctx: &CurveContext,
    arc: RationalBezier2,
    midpoint: Point2,
) -> CurveRegionBoundaryLoop2 {
    let chord = crate::QuadraticBezier2::new(arc.end().clone(), midpoint, arc.start().clone());
    let segments = [
        BezierSubcurve2::Rational(arc),
        BezierSubcurve2::Quadratic(chord),
    ];
    let fragments = segments
        .into_iter()
        .map(|curve| BezierSplitFragment2::Materialized {
            start: crate::BezierParameter2::Exact(r!(0)),
            end: crate::BezierParameter2::Exact(r!(1)),
            curve,
        })
        .collect();
    CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(fragments, None, ctx).unwrap()
}

/// A refused row or shared slice must leave the boundary cold. Retry the
/// same loop and check that a warm cache still observes the work budget.
#[test]
fn boundary_curve_view_owner_retry() {
    use crate::storage::{interrupt_owner, refuse_workspace_for};
    use crate::test_support::assert_storage_blocker;
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let boundary = materialized_cap(&ctx, crate::test_support::weighted_cubic(), pt!(2, 0));
        let view = || boundary.curves();
        let denied = || {
            after_denial(|| {
                assert!(
                    matches!(view(),Err(ExactCurveError::Blocked(b)) if b.reason()==UncertaintyReason::BudgetExhausted)
                )
            })
        };
        denied();
        assert_storage_blocker(
            refuse_workspace_for::<Curve2, _>(2, view),
            CurveOperation2::Evaluation,
        );
        assert_storage_blocker(
            interrupt_owner::<[Curve2], _>(0, None, view),
            CurveOperation2::Evaluation,
        );
        assert!(boundary.curves.get().is_none());
        let curves = view().unwrap();
        assert_eq!(curves.len(), 2);
        assert_eq!(curves[0].family(), crate::CurveFamily2::RationalBezier);
        assert_eq!(curves[1].family(), crate::CurveFamily2::QuadraticBezier);
        assert_eq!(curves[0].start(), curves[1].end());
        assert_eq!(curves[0].end(), curves[1].start());
        denied();
        assert!(std::ptr::eq(curves, view().unwrap()));
    }
}

/// A refused power basis on the first retained fragment must not select
/// the straight return edge. Check the full arc at t = 1/2 and the
/// admitted half arc at t = 1/4. At t = 1/4 the weighted Bernstein coefficients
/// are proportional to 27, 54, 27, 4 and sum to 112 in these units.
#[test]
fn retained_sample_refusal() {
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let boundary = materialized_cap(&ctx, crate::test_support::weighted_cubic(), pt!(2, 0));
        let query = || retained_loop_sample_point_evidence(&boundary, &ctx);
        for skip in 0..6 {
            assert_eq!(
                with_refused_workspace(4, skip, query).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        let token = CancellationToken::new();
        let run = crate::evaluate_with_cancellable_budget(
            ctx.predicate_policy(),
            WorkBudget::UNLIMITED,
            &token,
            || {
                assert_eq!(
                    interrupt_workspace(4, 5, Some(token.clone()), query).unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            },
        );
        assert_eq!(run.result.unwrap_err().kind(), WorkKind::Cancellation);
        let trimmed = cubic_loop(&ctx);
        let warm = || retained_loop_sample_point_evidence(&trimmed, &ctx);
        after_denial(|| {
            assert_eq!(
                warm().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
        for _ in 0..2 {
            let point = decided_ok(query());
            assert_eq!(
                point.coordinates(),
                Some(&Point2::new(r!(49 / 20), r!(9 / 4)))
            );
            assert_eq!(
                decided_ok(warm()).coordinates(),
                Some(&Point2::new(r!(151 / 112), r!(243 / 112)))
            );
        }
    }
}

/// A profile and both parallel lists of owned holes require storage.
/// No outcome may expose indices without their corresponding borrowed loops.
#[test]
fn hole_assignment_refusal() {
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let region = perforated_triangle();
        let query = || region.boundary_profiles();
        let denied = ExactCurveError::blocked_unattributed(
            CurveOperation2::Classification,
            UncertaintyReason::StorageUnavailable,
        );
        crate::evaluate_under(ctx.predicate_policy(), || {
            for skip in 0..3 {
                assert_eq!(with_refused_workspace(1, skip, query), Err(denied.clone()));
            }
            assert_eq!(with_refused_workspace(2, 0, query), Err(denied.clone()));
            let groups = query().unwrap();
            assert_eq!(groups.len(), 1);
            let group = &groups[0];
            assert_eq!(group.material_loop_index(), 0);
            assert_eq!(group.hole_loop_indices(), [1]);
            assert!(std::ptr::eq(group.material(), &region.boundary_loops()[0]));
            assert_eq!(group.holes().len(), 1);
            assert!(std::ptr::eq(group.holes()[0], &region.boundary_loops()[1]));
            for skip in 0..2 {
                let mut pending = CurveRegionProfile2 {
                    hole_loop_indices: Vec::new(),
                    holes: Vec::new(),
                    ..group.clone()
                };
                let hole = &region.boundary_loops()[1];
                assert_eq!(
                    with_refused_workspace(1, skip, || pending.assign_hole(1, hole)),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
                assert!(pending.holes().is_empty());
                assert!(pending.hole_loop_indices().is_empty());
                assert_eq!(pending.assign_hole(1, hole), Classification::Decided(()));
                assert_eq!(&pending, group);
            }
        })
        .certified()
        .unwrap();
        let token = CancellationToken::new();
        let run = crate::evaluate_with_cancellable_budget(
            ctx.predicate_policy(),
            WorkBudget::UNLIMITED,
            &token,
            || {
                assert_eq!(
                    interrupt_workspace(1, 2, Some(token.clone()), query),
                    Err(ExactCurveError::blocked_unattributed(
                        CurveOperation2::Classification,
                        UncertaintyReason::BudgetExhausted
                    ))
                );
            },
        );
        assert_eq!(run.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert_eq!(query().unwrap()[0].hole_loop_indices(), [1]);
    }
}

/// The sample, optional bounds and role tables are separate two-slot
/// reservations. Failure of any one leaves the nesting decision retryable.
#[test]
fn retained_role_tables() {
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let region = perforated_triangle();
        let query = || region.regularized_retained_loop_roles_raw(&ctx);
        for skip in 0..3 {
            assert_eq!(
                with_refused_workspace(2, skip, query).unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        assert_eq!(
            decided_ok(query()),
            [CurveRegionLoopRole::Material, CurveRegionLoopRole::Hole]
        );
    }
}

/// Two disjoint exteriors force the general component path. Deny the
/// result list, then the boundary, role and side tables and both shared owners.
/// Each recovered component retains its source and is itself reusable.
#[test]
fn component_tables() {
    use crate::test_support::triangle_path;
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        crate::evaluate_under(ctx.predicate_policy(), || {
            let region = CurveRegion2::try_from_boundary_paths(
                &[triangle_path(0, 3), triangle_path(4, 3)],
                crate::FillRule::EvenOdd,
            )
            .unwrap();
            let query = || region.material_components();
            let expected = region.boundary_loops();
            assert_eq!(expected.len(), 2);
            let denied = ExactCurveError::blocked_unattributed(
                CurveOperation2::Construction,
                UncertaintyReason::StorageUnavailable,
            );
            assert_eq!(with_refused_workspace(2, 2, query), Err(denied.clone()));
            for skip in 0..6 {
                assert_eq!(with_refused_workspace(1, skip, query), Err(denied.clone()));
            }
            for skip in 0..2 {
                assert_eq!(
                    storage::interrupt_owner::<CurveRegionData2, _>(skip, None, query),
                    Err(denied.clone())
                );
            }
            let components = query().unwrap();
            assert_eq!(components.len(), 2);
            for (part, source) in components.iter().zip(expected) {
                assert_eq!(part.boundary_loops(), std::slice::from_ref(source));
                assert_eq!(part.loop_roles().unwrap(), [CurveRegionLoopRole::Material]);
                assert_eq!(part.filled_side_is_left().unwrap(), [true]);
                let again = part.material_components().unwrap();
                assert_eq!(again.len(), 1);
                assert!(Shared::ptr_eq(&part.data, &again[0].data));
                assert_eq!(
                    with_refused_workspace(1, 2, || part.material_components()),
                    Err(denied.clone())
                );
            }
            assert!(
                CurveRegion2::default()
                    .material_components()
                    .unwrap()
                    .is_empty()
            );
        })
        .certified()
        .unwrap();
    }
}

/// Check both nesting and ownership without relying on the public
/// role cache for the nesting pass. The triangular hole needs three
/// orientation predicates per pass in both cold and warm queries.
#[cfg(feature = "dispatch-trace")]
#[test]
fn ownership_dispatch() {
    use hyperreal::dispatch_trace;
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let region = perforated_triangle();
        for _ in 0..2 {
            dispatch_trace::reset();
            let outcome = dispatch_trace::with_recording(|| {
                crate::evaluate_under(ctx.predicate_policy(), || {
                    (
                        decided_ok(region.regularized_retained_loop_roles_raw(&ctx)),
                        region.boundary_profiles().unwrap(),
                        region.material_components().unwrap(),
                    )
                })
            });
            let trace = dispatch_trace::take_trace();
            let (roles, groups, components) = outcome.certified().unwrap();
            assert_eq!(
                roles,
                [CurveRegionLoopRole::Material, CurveRegionLoopRole::Hole]
            );
            assert_eq!(groups[0].hole_loop_indices(), [1]);
            assert_eq!(components.len(), 1);
            assert_eq!(
                trace.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
                9
            );
            assert_eq!(trace.path_count("real", "div", "same-class"), 14);
        }
    }
}

/// The parabola (2t,t²) lies in `[0,2]` × `[0,1]`. Its midpoint powers
/// can be warm while its three affine controls are still cold. Denying
/// that net must stop both nesting and the selected query at (−√½,0).
#[test]
fn ownership_bound_refusal() {
    use crate::test_support::{decided, homogeneous_parabola, sqrt_half_parameter, triangle_path};
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let cap = materialized_cap(&ctx, homogeneous_parabola(), Point2::new(r!(1), r!(1 / 2)));
        let sample = decided_ok(retained_loop_sample_point_evidence(&cap, &ctx));
        assert_eq!(sample.coordinates(), Some(&Point2::new(r!(1), r!(1 / 4))));
        let line =
            RationalBezier2::try_new(vec![pt!(0, 0), pt!(-1, 0)], vec![r!(1), r!(1)]).unwrap();
        let selected = decided_ok(line.point_at_algebraic_parameter(&sqrt_half_parameter(), &ctx));
        let predicate = decided_ok(selected.predicate_evaluator(&ctx));
        let outside = || algebraic_point_outside_loop_bounds(&predicate, &cap, &ctx);
        let native = CurveRegion2::from_certified_boundary_loops(vec![cap.clone()]).unwrap();
        let bounds = || native.native_boundary_bounds(&ctx);
        let triangle =
            CurveRegion2::try_from_boundary_paths(&[triangle_path(4, 3)], crate::FillRule::EvenOdd)
                .unwrap();
        let pair = CurveRegion2::from_certified_boundary_loops(vec![
            cap.clone(),
            triangle.boundary_loops()[0].clone(),
        ])
        .unwrap();
        let roles = || pair.regularized_retained_loop_roles_raw(&ctx);
        let refused = UncertaintyReason::StorageUnavailable;
        assert_eq!(
            with_refused_workspace(3, 0, outside).unwrap(),
            Classification::Uncertain(refused)
        );
        assert_eq!(
            with_refused_workspace(3, 0, roles).unwrap(),
            Classification::Uncertain(refused)
        );
        for n in [1, 3] {
            assert_eq!(
                with_refused_workspace(n, 0, bounds),
                Classification::Uncertain(refused)
            );
        }
        let boxes = decided(bounds()).unwrap();
        assert_eq!(boxes.len(), 1);
        assert_eq!(boxes[0].min(), &pt!(0, 0));
        assert_eq!(boxes[0].max(), &pt!(2, 1));
        assert!(decided_ok(outside()));
        assert_eq!(decided_ok(roles()), [CurveRegionLoopRole::Material; 2]);
        after_denial(|| {
            assert_eq!(
                outside().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert_eq!(
                pair.loop_roles_raw(&ctx).unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert!(decided_ok(outside()));
    }
}

/// Project (2t², 4t²) at the positive root of 2t² − 1. A refused
/// coefficient copy must leave the image retryable and distinguish storage
/// failure from a missing boundary witness.
#[test]
fn retained_endpoint_image_storage_retry() {
    let source = BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
        pt!(0, 0),
        pt!(0, 0),
        pt!(2, 4),
    ));
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = crate::test_support::sqrt_half_parameter();
        let image = crate::test_support::decided(
            crate::BezierAlgebraicEndpointImage2::from_source_curve_first_order(
                &source, &root, &ctx,
            ),
        );
        let parameter = BezierParameter2::Algebraic(root);
        let query = || retained_bezier_endpoint_point(&parameter, Some(&image), &source, &ctx);
        assert_eq!(
            crate::storage::refuse_workspace_for::<Real, _>(3, query),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(query(), Classification::Decided(pt!(1, 2)));
        assert_eq!(
            retained_bezier_endpoint_point(&parameter, None, &source, &ctx),
            Classification::Uncertain(UncertaintyReason::Boundary)
        );
    }
}

/// Denying the first coefficient row during replay must stop admission.
/// Reconstructing a second image must not erase a one-shot refusal.
#[test]
fn endpoint_admission_refusal() {
    let source = BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
        pt!(0, 0),
        pt!(0, 0),
        pt!(2, 4),
    ));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = crate::test_support::sqrt_half_parameter();
        let image = crate::test_support::decided(
            BezierAlgebraicEndpointImage2::from_source_curve_first_order(&source, &root, &policy),
        );
        let parameter = BezierParameter2::Algebraic(root);
        let replay =
            || validate_retained_source_endpoint_image(&parameter, &source, Some(&image), &policy);
        assert_eq!(
            crate::storage::refuse_workspace_for::<Real, _>(3, replay),
            Err(CurveError::UncertainFiniteCurveProjection {
                reason: UncertaintyReason::StorageUnavailable
            })
        );
        replay().unwrap();
        assert_eq!(
            retained_bezier_endpoint_point(&parameter, Some(&image), &source, &policy),
            Classification::Decided(pt!(1, 2))
        );
    }
}

/// Translating by (3, −1) must rebuild the image at (4, 1). Refusing
/// its source box blocks transformation without changing the original.
#[test]
fn endpoint_transform_refusal() {
    let source = BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
        pt!(0, 0),
        pt!(0, 0),
        pt!(2, 4),
    ));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = crate::test_support::sqrt_half_parameter();
        let cut = BezierParameter2::Algebraic(root);
        let range = BezierParameterRange2::from_exact(r!(0), r!(1));
        let split = decided_ok(source.split_at_parameters_refined(&range, &[cut], &policy));
        let fragment = &split.fragments()[0];
        let translate = || {
            transform_retained_region_fragment(
                fragment,
                &r!(1),
                &r!(0),
                &r!(0),
                &r!(1),
                &r!(3),
                &r!(-1),
                &std::cell::OnceCell::new(),
                &mut BezierAlgebraicCuspSemicircleSimilarityCache2::default(),
                &policy,
            )
        };
        assert_eq!(
            crate::storage::refuse_box_for::<BezierSubcurve2, _>(translate).unwrap_err(),
            ExactCurveError::blocked(
                CurveOperation2::Transformation,
                CurveFamily2::RationalBezier,
                UncertaintyReason::StorageUnavailable
            )
        );
        for (part, expected) in [(fragment, pt!(1, 2)), (&translate().unwrap(), pt!(4, 1))] {
            let BezierSplitFragment2::RetainedBezier {
                end,
                end_image,
                source_curve,
                ..
            } = part
            else {
                panic!("expected the selected cut")
            };
            assert_eq!(
                retained_bezier_endpoint_point(end, end_image.as_ref(), source_curve, &policy),
                Classification::Decided(expected)
            );
        }
    }
}
