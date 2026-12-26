//! Regressions for selected parameter displays and ownership of sampled rings.

use super::*;
use crate::storage::{interrupt_workspace, with_refused_workspace};
use crate::test_support::{after_denial, decided, sqrt_half_parameter, weighted_cubic};
use crate::{
    CancellationToken, CurveOperation2, ExactCurveError, FillRule, LineSeg2, PredicatePolicy,
    UncertaintyReason, WorkBudget, WorkKind,
};

/// The weighted cubic reaches (49/20, 9/4) at t = 1/2. Return along the
/// chord with its midpoint as the quadratic control to close the cycle.
fn cubic_loop(policy: &CurveContext) -> CurveRegionBoundaryLoop2 {
    let start = BezierParameter2::Exact(r!(0));
    let arc = BezierSplitFragment2::RetainedBezier {
        start: start.clone(),
        end: BezierParameter2::Exact(r!(1 / 2)),
        reversed: false,
        source_curve: BezierSubcurve2::Rational(weighted_cubic()),
        start_image: None,
        end_image: None,
    };
    let chord = BezierSplitFragment2::Materialized {
        start,
        end: BezierParameter2::Exact(r!(1)),
        curve: BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
            Point2::new(r!(49 / 20), r!(9 / 4)),
            Point2::new(r!(49 / 40), r!(9 / 8)),
            pt!(0, 0),
        )),
    };
    CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(vec![arc, chord], None, policy)
        .unwrap()
}

/// A denied bracket cannot serve as a fresh enclosure even if the original
/// endpoints are usable. The zero-step retry preserves both bounds around
/// the positive root of 2t² − 1 and their midpoint.
#[test]
fn display_interval_work() {
    use crate::bezier_offset::BezierAlgebraicCuspSemicircleParameter2 as Angle;
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = BezierParameter2::Algebraic(sqrt_half_parameter());
        let parameter = CurveParameter2::from(root.clone());
        let chart = Angle::Exact(r!(1 / 2));
        let start = BezierParameter2::Exact(r!(0));
        let interval = || finite_region_parameter_projection(&parameter, 0, &ctx);
        let angle = || finite_cusp_parameter_projection(&chart, 0, &ctx);
        let pair = || finite_parameter_pair(&start, &root, &ctx);
        after_denial(|| {
            let error = CurveError::UncertainFiniteCurveProjection {
                reason: UncertaintyReason::BudgetExhausted,
            };
            assert_eq!(
                finite_parameter_representative(&root, &ctx),
                Err(error.clone())
            );
            assert_eq!(pair(), Err(error.clone()));
            assert_eq!(interval().err(), Some(error.clone()));
            assert_eq!(angle().err(), Some(error));
        });
        let bounds = interval().unwrap();
        assert_eq!(
            (bounds.lower, bounds.value, bounds.upper),
            (r!(1 / 2), r!(3 / 4), r!(1))
        );
        assert_eq!(pair().unwrap(), (r!(0), r!(3 / 4)));
        let bounds = angle().unwrap();
        assert_eq!(
            (bounds.lower, bounds.value, bounds.upper),
            (r!(1 / 2), r!(1 / 2), r!(1 / 2))
        );
    }
}

/// A four-control split restricts the weighted cubic to [1/2,1].
/// Its positive-weight hull fits a width of four on each axis.
/// A refused split used to select 11/16 from a later bracket.
#[test]
fn selected_trim_refusal() {
    let opts = FiniteProjectionOptions::try_new(32.0).unwrap();
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = BezierParameter2::Algebraic(sqrt_half_parameter());
        let source = BezierSubcurve2::Rational(weighted_cubic());
        let select = || finite_sample_parameter_representative(&root, &source, &opts, &ctx);
        let denied = Err(CurveError::UncertainFiniteCurveProjection {
            reason: UncertaintyReason::BudgetExhausted,
        });
        after_denial(|| assert_eq!(select(), denied));
        let token = CancellationToken::new();
        let attempt = crate::evaluate_with_cancellable_budget(
            ctx.predicate_policy(),
            WorkBudget::UNLIMITED,
            &token,
            || {
                assert_eq!(
                    interrupt_workspace(4, 0, Some(token.clone()), select),
                    denied
                );
            },
        );
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
        for skip in 0..3 {
            assert_eq!(
                with_refused_workspace(4, skip, select),
                Err(CurveError::UncertainFiniteCurveProjection {
                    reason: UncertaintyReason::StorageUnavailable
                })
            );
        }
        for _ in 0..2 {
            let selected = crate::evaluate_under(ctx.predicate_policy(), select)
                .certified()
                .unwrap()
                .unwrap();
            assert_eq!(selected, r!(3 / 4));
        }
    }
}

/// Both export paths need the same exact half-curve. A failed restriction
/// must preserve the prefix and cannot advertise an unsupported family.
#[test]
fn retained_fragment_refusal() {
    let opts = FiniteProjectionOptions::try_new(32.0).unwrap();
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let boundary = cubic_loop(&ctx);
        let fragment = &boundary.fragments()[0];
        let path = || project_curve_region_loop_to_curve_path(&boundary, &ctx);
        let mut points = vec![[0.0, 0.0]];
        let append = |points: &mut Vec<_>| {
            append_curve_fragment_samples(points, fragment, &opts, &ctx, usize::MAX)
        };
        let refused = CurveError::UncertainFiniteCurveProjection {
            reason: UncertaintyReason::StorageUnavailable,
        };
        for skip in 0..2 {
            assert_eq!(
                with_refused_workspace(2, skip, path).err(),
                Some(refused.clone())
            );
        }
        for skip in 0..4 {
            assert_eq!(
                with_refused_workspace(4, skip, path).err(),
                Some(refused.clone())
            );
        }
        assert_eq!(
            with_refused_workspace(4, 0, || append(&mut points)),
            Err(refused)
        );
        assert_eq!(points, [[0.0, 0.0]]);
        append(&mut points).unwrap();
        assert_eq!(points, [[0.0, 0.0], [2.45, 2.25]]);
        let projected = path().unwrap().unwrap();
        let curves = projected.curves();
        assert_eq!(curves.len(), 2);
        let join = CurvePoint2::from(Point2::new(r!(49 / 20), r!(9 / 4)));
        assert!(curves[0].end().coincides_with(&join).unwrap());
        assert!(curves[1].start().coincides_with(&join).unwrap());
        assert!(curves[1].end().coincides_with(&curves[0].start()).unwrap());
        let public =
            CurvePath2::try_new(vec![Curve2::from_retained_fragment(fragment.clone())]).unwrap();
        crate::evaluate_under(ctx.predicate_policy(), || {
            let query = || public.project_to_finite_polyline(&opts);
            assert_eq!(
                with_refused_workspace(4, 0, query),
                Err(ExactCurveError::blocked_unattributed(
                    CurveOperation2::Evaluation,
                    UncertaintyReason::StorageUnavailable
                ))
            );
            assert_eq!(query().unwrap().points(), points);
        })
        .certified()
        .unwrap();
    }
}

/// Two positively oriented right triangles, one strictly inside the other.
/// Even-odd fill selects a hole regardless of the input winding.
fn perforated_triangle() -> CurveRegion2 {
    let triangle = |x: i32, n: i32| {
        let v = [(x, x), (x + n, x), (x, x + n)].map(|(x, y)| Point2::from_values(x, y));
        CurvePath2::try_new(
            (0..3)
                .map(|i| {
                    LineSeg2::try_new(v[i].clone(), v[(i + 1) % 3].clone())
                        .unwrap()
                        .into()
                })
                .collect(),
        )
        .unwrap()
    };
    CurveRegion2::try_from_boundary_paths(&[triangle(0, 10), triangle(1, 2)], FillRule::EvenOdd)
        .unwrap()
}

/// Refuse the ring array, projected paths, joint tables and output
/// segments. Retry on the same region and verify both oriented cycles.
#[test]
fn profile_storage() {
    let opts = FiniteProjectionOptions::try_new(0.01).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let region = perforated_triangle();
        let profiles = region.boundary_profiles().unwrap();
        let sample = || profiles[0].sample_to_linear_contours(&opts);
        let denied = ExactCurveError::blocked_unattributed(
            CurveOperation2::Evaluation,
            UncertaintyReason::StorageUnavailable,
        );
        crate::evaluate_under(policy, || {
            for query in [
                CurveRegion2::project_to_finite_profiles,
                CurveRegion2::project_to_finite_profiles_exact,
            ] {
                assert_eq!(
                    with_refused_workspace(2, 0, || query(&region, &opts)),
                    Err(denied.clone())
                );
                let grouped = query(&region, &opts).unwrap();
                assert_eq!(grouped.len(), 1);
                assert_eq!(
                    grouped[0].material().points(),
                    [[0., 0.], [10., 0.], [0., 10.], [0., 0.]]
                );
                assert_eq!(grouped[0].holes().len(), 1);
                assert_eq!(
                    grouped[0].holes()[0].points(),
                    [[3., 1.], [1., 1.], [1., 3.], [3., 1.]]
                );
            }
            assert_eq!(
                with_refused_workspace(2, 0, || region.project_to_finite_curve_paths()).err(),
                Some(denied.clone())
            );
            assert_eq!(region.project_to_finite_curve_paths().unwrap().len(), 2);
            for (len, skip) in [(3, 0), (3, 1), (3, 2), (1, 0), (1, 1)] {
                assert_eq!(
                    with_refused_workspace(len, skip, sample).err(),
                    Some(denied.clone())
                );
            }
            let (material, holes) = sample().unwrap();
            assert_eq!(material.segments().len(), 3);
            assert_eq!(holes.len(), 1);
            assert_eq!(holes[0].segments().len(), 3);
        })
        .certified()
        .unwrap();
    }
}

/// Display-only grouping uses the smallest containing material and
/// preserves the first owner on a tie. Overflow must not decide parity.
#[test]
fn display_ownership() {
    let ring = |x: f64, n: f64| {
        FinitePolyline2::new(vec![[x, x], [x + n, x], [x, x + n], [x, x]], 0.01, true)
    };
    let group = || {
        group_display_rings(
            vec![
                Some(ring(2., 1.)),
                Some(ring(0., 20.)),
                Some(ring(1., 6.)),
                Some(ring(1., 6.)),
            ],
            &[false, true, true, true],
        )
    };
    for skip in 0..3 {
        assert_eq!(
            with_refused_workspace(1, skip, group).unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
    }
    let groups = decided(group().unwrap());
    assert_eq!(groups.len(), 3);
    assert!(groups[0].holes().is_empty() && groups[2].holes().is_empty());
    assert_eq!(groups[1].holes(), [ring(2., 1.)]);
    assert_eq!(
        group_display_rings(vec![Some(ring(0., f64::MAX))], &[true]),
        Err(CurveError::NonFiniteProjectionPoint)
    );
    assert_eq!(
        finite_ring_contains_point(
            &[[0., -f64::MAX], [1., f64::MAX], [0., -f64::MAX]],
            [0., 0.]
        ),
        Err(CurveError::NonFiniteProjectionPoint)
    );
}

/// The first restriction proves root-chart injectivity. A warm source
/// needs eight fewer structural signs. Both policies must still evaluate
/// the same endpoint divisions, hole containment and modeling joins.
#[cfg(feature = "dispatch-trace")]
#[test]
fn display_chart_dispatch() {
    use hyperreal::dispatch_trace;
    let opts = FiniteProjectionOptions::try_new(32.0).unwrap();
    for ctx in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let root = BezierParameter2::Algebraic(sqrt_half_parameter());
        let boundary = cubic_loop(&ctx);
        let arc = &boundary.fragments()[0];
        let BezierSplitFragment2::RetainedBezier { source_curve, .. } = arc else {
            unreachable!()
        };
        let region = perforated_triangle();
        let grouped = region.boundary_profiles().unwrap();
        for cold in [true, false] {
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(|| {
                crate::evaluate_under(ctx.predicate_policy(), || {
                    let t =
                        finite_sample_parameter_representative(&root, source_curve, &opts, &ctx)
                            .unwrap();
                    let mut points = Vec::new();
                    append_curve_fragment_samples(&mut points, arc, &opts, &ctx, usize::MAX)
                        .unwrap();
                    let path = project_curve_region_loop_to_curve_path(&boundary, &ctx)
                        .unwrap()
                        .unwrap();
                    (t, points, path)
                })
            });
            let trace = dispatch_trace::take_trace();
            let (t, points, path) = result.certified().unwrap();
            assert_eq!(t, r!(3 / 4));
            assert_eq!(points, [[0., 0.], [2.45, 2.25]]);
            assert_eq!(path.curves().len(), 2);
            assert_eq!(trace.path_count("real", "div", "same-class"), 35);
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "resolve_real_sign_direct",
                    "structural-real-facts"
                ),
                if cold { 16 } else { 8 }
            );
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(|| {
                crate::evaluate_under(ctx.predicate_policy(), || {
                    let display = region.project_to_finite_profiles(&opts).unwrap();
                    let exact = region.project_to_finite_profiles_exact(&opts).unwrap();
                    let contours = grouped[0].sample_to_linear_contours(&opts).unwrap();
                    (display, exact, contours)
                })
            });
            let trace = dispatch_trace::take_trace();
            let (display, exact, (_, holes)) = result.certified().unwrap();
            assert_eq!(display, exact);
            assert_eq!(holes.len(), 1);
            assert_eq!(
                trace.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
                6
            );
            assert_eq!(
                trace.path_count("real", "product_sum", "exact-rational-known-shared-denom"),
                60
            );
        }
    }
}

/// Removing the repeated closing vertex leaves four slots before the
/// interior duplicate is collapsed. Area and triangulation must both
/// preserve a refused normalization and recover the same triangle.
#[cfg(feature = "triangulation")]
#[test]
fn ring_normalization_storage() {
    let ring = [[0., 0.], [4., 0.], [4., 0.], [0., 3.], [0., 0.]];
    let area = || try_finite_ring_signed_area(&ring);
    let triangles = || crate::triangulate_finite_rings(&ring, &[]);
    assert_eq!(
        with_refused_workspace(4, 0, area),
        Err(CurveError::UncertainFiniteCurveProjection {
            reason: UncertaintyReason::StorageUnavailable
        })
    );
    assert_eq!(
        with_refused_workspace(4, 0, triangles).err(),
        Some(ExactCurveError::blocked_unattributed(
            CurveOperation2::Subdivision,
            UncertaintyReason::StorageUnavailable
        ))
    );
    assert_eq!(area().unwrap(), 6.);
    let result = triangles().unwrap();
    assert_eq!(result.len(), 1);
    for i in [0, 1, 3] {
        assert!(result[0].contains(&ring[i]));
    }
}
