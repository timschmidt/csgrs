//! Regressions for native Bézier promotion and reusable evaluator caches.

use super::*;
use crate::storage::with_refused_workspace;
use crate::test_support::{certified, decided_ok, point as p, ratio};

/// Require a typed storage refusal with the original curve family.
fn refused(curve: &Curve2, operation: CurveOperation2) -> ExactCurveError {
    ExactCurveError::blocked(
        operation,
        curve.family(),
        crate::UncertaintyReason::StorageUnavailable,
    )
}

/// Importing a native line keeps its original affine chart. Stop
/// before publishing any path if either curve owner, the one-element
/// list or the path owner is refused. Retry from the same endpoints.
#[test]
fn single_native_path_storage_retry() {
    use crate::storage::{interrupt_owner, refuse_workspace_for};
    let line = CurveGeometry2::Line(LineSeg2::try_new(p(1, 2), p(5, 4)).unwrap());
    let build = || CurvePath2::try_from(line.clone());
    for denied in [
        interrupt_owner::<CurveParameterLineageRoot2, _>(0, None, build),
        interrupt_owner::<CurveData2, _>(0, None, build),
        refuse_workspace_for::<Curve2, _>(1, build),
    ] {
        assert_eq!(
            denied.unwrap_err(),
            ExactCurveError::blocked(
                CurveOperation2::Construction,
                CurveFamily2::Line,
                crate::UncertaintyReason::StorageUnavailable
            )
        );
    }
    assert_eq!(
        interrupt_owner::<CurvePathData2, _>(0, None, build).unwrap_err(),
        ExactCurveError::blocked_unattributed(
            CurveOperation2::Construction,
            crate::UncertaintyReason::StorageUnavailable
        )
    );
    crate::test_support::after_denial(|| {
        assert_eq!(
            build().unwrap_err(),
            ExactCurveError::blocked(
                CurveOperation2::Construction,
                CurveFamily2::Line,
                crate::UncertaintyReason::BudgetExhausted
            )
        );
    });
    let path = build().unwrap();
    assert_eq!(path.curves().len(), 1);
    assert_eq!(path.curves()[0].geometry(), Some(&line));
    assert_eq!(
        path.curves()[0]
            .point_at(&ratio(1, 2).into())
            .unwrap()
            .coordinates(),
        Some(&p(3, 3))
    );
}

/// All single-span families must report refusal before publishing native
/// fragments or evaluators. Check the local chart and midpoint on retry.
#[test]
fn native_single_span_storage_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let cases: [(Curve2, _, _); 5] = [
            (
                LineSeg2::try_new(p(0, 0), p(4, 0))
                    .unwrap()
                    .try_into()
                    .unwrap(),
                3,
                p(2, 0),
            ),
            (
                QuadraticBezier2::new(p(0, 0), p(2, 4), p(4, 0))
                    .try_into()
                    .unwrap(),
                3,
                p(2, 2),
            ),
            (
                CubicBezier2::new(p(0, 0), p(0, 4), p(4, 4), p(4, 0))
                    .try_into()
                    .unwrap(),
                4,
                p(2, 3),
            ),
            (
                RationalQuadraticBezier2::try_new(
                    p(0, 0),
                    p(2, 4),
                    p(3, 6),
                    2.into(),
                    3.into(),
                    4.into(),
                )
                .unwrap()
                .try_into()
                .unwrap(),
                3,
                p(2, 4),
            ),
            (
                RationalBezier2::try_new(vec![p(0, 0), p(3, 6)], vec![1.into(), 2.into()])
                    .unwrap()
                    .try_into()
                    .unwrap(),
                0,
                p(2, 4),
            ),
        ];
        for (curve, lift_size, midpoint) in cases {
            let native = || curve.native_bezier_fragments_with_policy(&policy);
            assert_eq!(
                with_refused_workspace(1, 0, native).unwrap_err(),
                refused(&curve, CurveOperation2::NativeTopology)
            );
            let spans = certified(native().unwrap());
            assert_eq!(spans.len(), 1);
            assert_eq!(spans[0].parameter_range(), (&Real::zero(), &Real::one()));
            let evaluate =
                || curve.rational_evaluators_for_operation(&policy, CurveOperation2::Evaluation);
            assert_eq!(
                with_refused_workspace(1, 0, evaluate).unwrap_err(),
                refused(&curve, CurveOperation2::Evaluation)
            );
            if lift_size != 0 {
                // Affine points, weights, then homogeneous controls.
                for skip in 0..3 {
                    assert_eq!(
                        with_refused_workspace(lift_size, skip, evaluate).unwrap_err(),
                        refused(&curve, CurveOperation2::Evaluation)
                    );
                }
            }
            let evaluators = evaluate().unwrap();
            assert_eq!(evaluators.len(), 1);
            assert_eq!(evaluators[0].point_at(&ratio(1, 2)).unwrap(), midpoint);
            assert!(std::ptr::eq(
                spans,
                curve.native_bezier_fragments().unwrap()
            ));
        }
    }
}

/// Two independent quadratic charts share the repeated knot at four.
/// Refusing the second lift must discard the prefix. A strict retry
/// differentiates in the public chart of width four on the right.
#[test]
fn native_spline_storage_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let points = vec![p(0, 0), p(2, 2), p(4, 0), p(6, 4), p(8, 0)];
        let knots = [2, 2, 2, 4, 4, 8, 8, 8].map(Real::from).to_vec();
        for curve in [
            Curve2::try_polynomial_bspline(2, points.clone(), knots.clone()).unwrap(),
            Curve2::try_nurbs(2, points, vec![Real::one(); 5], knots).unwrap(),
        ] {
            match curve.geometry().unwrap() {
                CurveGeometry2::PolynomialBSpline(s) => {
                    decided_ok(s.bezier_decomposition_with_policy(&policy));
                }
                CurveGeometry2::Nurbs(s) => {
                    decided_ok(s.native_subcurves_raw(&policy));
                }
                _ => unreachable!(),
            }
            let native = || curve.native_bezier_fragments_with_policy(&policy);
            assert_eq!(
                with_refused_workspace(2, 0, native).unwrap_err(),
                refused(&curve, CurveOperation2::NativeTopology)
            );
            let spans = certified(native().unwrap());
            assert_eq!(spans.len(), 2);
            assert_eq!(spans[0].parameter_range(), (&2.into(), &4.into()));
            assert_eq!(spans[1].parameter_range(), (&4.into(), &8.into()));
            let at = CurveParameter2::from(Real::from(6));
            let evaluate =
                || curve.rational_evaluators_for_operation(&policy, CurveOperation2::Evaluation);
            for (len, skip) in [(2, 0), (3, 3), (3, 4), (3, 5)] {
                assert_eq!(
                    with_refused_workspace(len, skip, evaluate).unwrap_err(),
                    refused(&curve, CurveOperation2::Evaluation)
                );
            }
            let evaluators = curve
                .rational_evaluators_for_operation(
                    &CurveContext::STRICT,
                    CurveOperation2::Evaluation,
                )
                .unwrap();
            assert_eq!(evaluators.len(), 2);
            assert_eq!(evaluators[0].point_at(&ratio(1, 2)).unwrap(), p(2, 1));
            assert_eq!(evaluators[1].point_at(&ratio(1, 2)).unwrap(), p(6, 2));
            assert_eq!(
                certified(
                    curve
                        .derivatives_at_with_policy(&at, 2, &CurveContext::STRICT)
                        .unwrap()
                ),
                [
                    CurveVector2::from(CurveDerivative2::new(1.into(), 0.into())),
                    CurveVector2::from(CurveDerivative2::new(0.into(), (-1).into())),
                ]
            );
        }
    }
}

/// The same control row serves three different queries. A refused
/// lift must identify the caller even after native decomposition succeeds.
#[test]
fn native_lift_storage_context() {
    let curve = Curve2::try_from(QuadraticBezier2::new(p(0, 0), p(2, 4), p(4, 0))).unwrap();
    let fragment = &curve.native_bezier_fragments().unwrap()[0];
    let at = CurveParameter2::from(ratio(1, 2));
    for skip in 0..3 {
        let classification = CurveOperation2::Classification;
        for (operation, error) in [
            (
                CurveOperation2::Evaluation,
                with_refused_workspace(3, skip, || curve.derivative_at(&at)).unwrap_err(),
            ),
            (
                classification,
                with_refused_workspace(3, skip, || curve.has_certified_injective_image())
                    .unwrap_err(),
            ),
            (
                classification,
                with_refused_workspace(3, skip, || fragment.has_certified_injective_axis())
                    .unwrap_err(),
            ),
        ] {
            assert_eq!(error, refused(&curve, operation));
        }
    }
    assert_eq!(
        curve.derivative_at(&at).unwrap(),
        CurveVector2::from(CurveDerivative2::new(4.into(), 0.into()))
    );
    assert!(curve.has_certified_injective_image().unwrap());
    assert!(fragment.has_certified_injective_axis().unwrap());
}

/// The two rational charts of the upper semicircle meet at its top.
/// A refused list must preserve their traversal and circle evidence.
#[test]
fn native_arc_storage_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let arc = CircularArc2::try_from_center(p(1, 0), p(-1, 0), p(0, 0), false).unwrap();
        arc.rational_bezier_decomposition().unwrap();
        let curve = Curve2::try_from(arc).unwrap();
        let native = || curve.native_bezier_fragments_with_policy(&policy);
        assert_eq!(
            with_refused_workspace(2, 0, native).unwrap_err(),
            refused(&curve, CurveOperation2::NativeTopology)
        );
        let spans = certified(native().unwrap());
        assert_eq!(spans.len(), 2);
        assert_eq!(spans[0].parameter_range(), (&Real::zero(), &ratio(1, 2)));
        assert_eq!(spans[1].parameter_range(), (&ratio(1, 2), &Real::one()));
        let evaluators = curve
            .rational_evaluators_for_operation(&policy, CurveOperation2::Evaluation)
            .unwrap();
        assert_eq!(evaluators.len(), 2);
        assert_eq!(evaluators[0].point_at(&Real::one()).unwrap(), p(0, 1));
        assert_eq!(evaluators[1].point_at(&Real::zero()).unwrap(), p(0, 1));
        assert!(
            evaluators
                .iter()
                .all(|e| e.retained_circular_conic().is_some())
        );
    }
}

/// Denying a promoted semicircle chart must leave neither a partial authored
/// sweep nor a partial extension. Only the first authored cell owns the start.
#[test]
fn arc_cell_promotion() {
    let arc = CircularArc2::try_from_center(p(1, 0), p(-1, 0), p(0, 0), false).unwrap();
    let family = CurveFamily2::CircularArc;
    let expected = ExactCurveError::blocked(
        CurveOperation2::Fillet,
        family,
        crate::UncertaintyReason::StorageUnavailable,
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let cells = || {
            retained_arc_fillet_projective_cells(
                &arc,
                CurveCornerMode2::TrimOrExtend,
                family,
                &policy,
            )
        };
        /// Evaluator, two endpoint ownership bits and authored or extension chart.
        type Cell = (RationalBezier2, bool, bool, RetainedArcFilletContactCell2);
        let refused = crate::storage::refuse_workspace_for::<Cell, _>(4, cells);
        assert_eq!(refused.err(), Some(expected.clone()));
        for skip in 0..4 {
            let denied = crate::storage::interrupt_workspace_for::<Point2, _>(3, skip, None, cells);
            assert_eq!(denied.err(), Some(expected.clone()));
        }
        let result = cells().unwrap();
        assert_eq!(result.len(), 4);
        let points = [p(1, 0), p(0, 1), p(-1, 0), p(0, -1), p(1, 0)];
        for (index, (span, left, right, source)) in result.iter().enumerate() {
            assert_eq!(span.start(), &points[index]);
            assert_eq!(span.end(), &points[index + 1]);
            assert_eq!((*left, *right), (index == 0, index != 3));
            match source {
                RetainedArcFilletContactCell2::Authored(i) => assert_eq!(*i, index),
                RetainedArcFilletContactCell2::Complement(i) => assert_eq!(*i + 2, index),
            }
        }
    }
}

/// Deny work, cancel the homogeneous lift and refuse each row. The midpoint remains
/// (1, 2/3) after a failed attempt and a fresh promotion.
#[test]
fn quadratic_promotion_storage() {
    let conic = crate::RationalQuadraticBezier2::try_unit_end_weights(
        p(0, 0),
        p(1, 1),
        p(2, 0),
        Real::from(2),
    )
    .unwrap();
    let promote = || RationalBezier2::try_from(&conic);
    crate::test_support::after_denial(|| {
        assert_eq!(
            promote().unwrap_err(),
            CurveError::UncertainFiniteCurveProjection {
                reason: crate::UncertaintyReason::BudgetExhausted,
            }
        );
    });
    let token = crate::CancellationToken::new();
    let interrupted = crate::evaluate_with_cancellable_budget(
        CurveContext::STRICT.predicate_policy(),
        crate::WorkBudget::UNLIMITED,
        &token,
        || {
            let result = crate::storage::interrupt_workspace_for::<crate::HomogeneousControl2, _>(
                3,
                0,
                Some(token.clone()),
                promote,
            );
            assert_eq!(
                result.unwrap_err(),
                CurveError::UncertainFiniteCurveProjection {
                    reason: crate::UncertaintyReason::BudgetExhausted,
                }
            );
        },
    );
    assert_eq!(
        interrupted.result.unwrap_err().kind(),
        crate::WorkKind::Cancellation
    );
    for attempt in [
        crate::storage::refuse_workspace_for::<Point2, _>(3, promote),
        crate::storage::refuse_workspace_for::<Real, _>(3, promote),
        crate::storage::refuse_workspace_for::<crate::HomogeneousControl2, _>(3, promote),
    ] {
        assert_eq!(attempt.unwrap_err(), CurveError::StorageUnavailable);
    }
    let image = promote().unwrap();
    assert_eq!(
        image.point_at(&ratio(1, 2)).unwrap(),
        Point2::new(Real::one(), ratio(2, 3))
    );
}

/// Promote a diameter followed by the upper semicircle. Refusals on the
/// second segment must retain its circular family and drop the first
/// segment's private lineage. A path-level refusal has no single family.
#[test]
fn native_ring_owner_retry() {
    use crate::storage::{interrupt_owner, refuse_workspace_for};
    use crate::{Contour2, CurveRegion2, RegionPointLocation, Segment2, UncertaintyReason};

    let contour = Contour2::try_new(vec![
        Segment2::Line(LineSeg2::try_new(p(-2, 0), p(2, 0)).unwrap()),
        Segment2::Arc(CircularArc2::try_from_center(p(2, 0), p(-2, 0), p(0, 0), false).unwrap()),
    ])
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let admit = || {
            CurveRegion2::try_from_native_material_contours_with_policy(
                vec![contour.clone()],
                &policy,
            )
        };
        for (failure, family) in [
            (
                interrupt_owner::<CurveParameterLineageRoot2, _>(0, None, admit),
                Some(CurveFamily2::Line),
            ),
            (
                interrupt_owner::<CurveParameterLineageRoot2, _>(1, None, admit),
                Some(CurveFamily2::CircularArc),
            ),
            (
                interrupt_owner::<CurveData2, _>(1, None, admit),
                Some(CurveFamily2::CircularArc),
            ),
            (interrupt_owner::<CurvePathData2, _>(0, None, admit), None),
            (refuse_workspace_for::<Curve2, _>(2, admit), None),
        ] {
            assert!(matches!(failure, Err(ExactCurveError::Blocked(b))
                if b.operation() == CurveOperation2::Construction
                && b.family() == family
                && b.reason() == UncertaintyReason::StorageUnavailable));
        }
        let region = certified(admit().unwrap());
        for (y, location) in [
            (-1, RegionPointLocation::Outside),
            (0, RegionPointLocation::Boundary),
            (1, RegionPointLocation::Inside),
            (2, RegionPointLocation::Boundary),
        ] {
            assert_eq!(region.classify_point(&p(0, y).into()).unwrap(), location);
        }
    }
}

/// Five source edges promote before the two candidate pair operands.
/// Each additional materialized line needs its own parameter chart and
/// curve owner. A failed attempt must not seed a partial regularization.
#[test]
fn native_pair_operand_storage_retry() {
    use crate::{Contour2, CurveRegion2, UncertaintyReason, storage::interrupt_owner};
    let rows = [[0, 0], [4, 0], [4, 1], [2, 3], [0, 1]].map(|p| p.map(Real::from));
    let contour = Contour2::from_real_ring(&rows).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let admit = || {
            CurveRegion2::try_from_native_material_contours_with_policy(
                vec![contour.clone()],
                &policy,
            )
        };
        let blocked = ExactCurveError::blocked(
            CurveOperation2::Construction,
            CurveFamily2::Line,
            UncertaintyReason::StorageUnavailable,
        );
        for skip in [5, 6] {
            assert_eq!(
                interrupt_owner::<CurveParameterLineageRoot2, _>(skip, None, admit).unwrap_err(),
                blocked
            );
            assert_eq!(
                interrupt_owner::<CurveData2, _>(skip, None, admit).unwrap_err(),
                blocked
            );
        }
        let region = certified(admit().unwrap());
        let profiles = region.boundary_profiles().unwrap();
        assert_eq!(profiles.len(), 1);
        let (outer, holes) = profiles[0].linear_contours().unwrap().unwrap();
        assert!(holes.is_empty());
        assert_eq!(outer.segments(), contour.segments());
    }
}

/// Wrapping a validated spline must preserve both its family and the
/// validation receipt. Neither shared owner may escape a refused attempt.
#[test]
fn native_spline_owner_retry() {
    use crate::storage::interrupt_owner;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for periodic in [false, true] {
            for rational in [false, true] {
                let family = if rational {
                    CurveFamily2::Nurbs
                } else {
                    CurveFamily2::PolynomialBSpline
                };
                let build = || {
                    let points = vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)];
                    let weights = vec![Real::one(); 4];
                    let knots = if periodic {
                        (0..=4).map(Real::from).collect()
                    } else {
                        [0, 0, 0, 1, 2, 2, 2].map(Real::from).to_vec()
                    };
                    match (periodic, rational) {
                        (false, false) => {
                            Curve2::try_polynomial_bspline_with_policy(2, points, knots, &policy)
                        }
                        (true, false) => Curve2::try_periodic_polynomial_bspline_with_policy(
                            2, points, knots, &policy,
                        ),
                        (false, true) => {
                            Curve2::try_nurbs_with_policy(2, points, weights, knots, &policy)
                        }
                        (true, true) => Curve2::try_periodic_nurbs_with_policy(
                            2, points, weights, knots, &policy,
                        ),
                    }
                };
                for failure in [
                    interrupt_owner::<CurveParameterLineageRoot2, _>(0, None, build),
                    interrupt_owner::<CurveData2, _>(0, None, build),
                ] {
                    assert_eq!(
                        failure.unwrap_err(),
                        ExactCurveError::blocked(
                            CurveOperation2::Construction,
                            family,
                            crate::UncertaintyReason::StorageUnavailable
                        )
                    );
                }
                let curve = certified(build().unwrap());
                assert_eq!(curve.family(), family);
                let spans = certified(curve.native_bezier_fragments_with_policy(&policy).unwrap());
                assert_eq!(spans.len(), if periodic { 4 } else { 2 });
                assert_eq!(spans[0].parameter_range(), (&Real::zero(), &Real::one()));
            }
        }
    }
}

/// Native wrapping copies parameter evidence without evaluating the
/// geometry. A refused chart or carrier leaves the same input reusable.
#[test]
fn native_chart_owner_retry() {
    use crate::storage::interrupt_owner;
    use crate::test_support::check_rational_dispatch;
    let source = crate::Segment2::Line(LineSeg2::try_new(p(0, 0), p(4, 2)).unwrap());
    let wrap = || Curve2::try_from(source.clone());
    for failure in [
        interrupt_owner::<CurveParameterLineageRoot2, _>(0, None, wrap),
        interrupt_owner::<CurveData2, _>(0, None, wrap),
    ] {
        assert_eq!(failure.unwrap_err(), CurveError::StorageUnavailable);
    }
    let curve = check_rational_dispatch((0, 0), wrap).unwrap();
    let mid = ratio(1, 2).into();
    let (left, right) = curve.reversed().unwrap().split_at(mid).unwrap();
    assert_eq!(left.start().coordinates(), Some(&p(4, 2)));
    assert_eq!(left.end().coordinates(), Some(&p(2, 1)));
    assert_eq!(right.start().coordinates(), Some(&p(2, 1)));
    assert_eq!(right.end().coordinates(), Some(&p(0, 0)));
}

/// The second native span fails after SVG parsing has accumulated a line.
/// Keep its quadratic family, discard the prefix and replay the complete path.
#[cfg(feature = "svg")]
#[test]
fn native_svg_owner_retry() {
    use crate::storage::interrupt_owner;
    let parse = || crate::parse_svg_path_data("M0 0 L2 0 Q4 4 6 0");
    for failure in [
        interrupt_owner::<CurveParameterLineageRoot2, _>(1, None, parse),
        interrupt_owner::<CurveData2, _>(1, None, parse),
    ] {
        assert_eq!(
            failure.unwrap_err(),
            crate::SvgError::Exact(ExactCurveError::blocked(
                CurveOperation2::Construction,
                CurveFamily2::QuadraticBezier,
                crate::UncertaintyReason::StorageUnavailable,
            ))
        );
    }
    let paths = parse().unwrap();
    assert_eq!(paths.len(), 1);
    let curves = paths[0].path().curves();
    assert_eq!(curves.len(), 2);
    assert_eq!(curves[0].end().coordinates(), Some(&p(2, 0)));
    assert_eq!(
        curves[1]
            .point_at(&ratio(1, 2).into())
            .unwrap()
            .coordinates(),
        Some(&p(4, 2))
    );
}

/// Deny the map on a fresh chart and after a previous image. A retry
/// composes the translation exactly and keeps the original chart reusable.
#[test]
fn native_similarity_owner_retry() {
    use crate::storage::interrupt_owner;
    let source = Curve2::try_from(LineSeg2::try_new(p(0, 1), p(4, 1)).unwrap()).unwrap();
    let translation = Similarity2::try_from_real_affine(
        1.into(),
        0.into(),
        0.into(),
        1.into(),
        3.into(),
        4.into(),
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let mut curve = source.clone();
        for i in [1, 2] {
            let apply = || curve.transform_similarity_with_policy(&translation, &policy);
            assert_eq!(
                interrupt_owner::<Similarity2, _>(0, None, apply).unwrap_err(),
                refused(&curve, CurveOperation2::Transformation)
            );
            curve = certified(apply().unwrap());
            assert_eq!(curve.start().coordinates(), Some(&p(3 * i, 1 + 4 * i)));
            let (left, right) = curve.split_at(ratio(1, 2).into()).unwrap();
            assert_eq!(left.end().coordinates(), Some(&p(2 + 3 * i, 1 + 4 * i)));
            assert_eq!(left.end(), right.start());
        }
        assert_eq!(source.start().coordinates(), Some(&p(0, 1)));
    }
}

/// Edits share the verified root. Refuse each new step, including the
/// second child of a split, and recover the same chart on retry.
#[test]
fn parallel_fidelity_edit_storage_retry() {
    use crate::storage::{interrupt_growth, interrupt_owner};
    use crate::{BezierParallelVerificationOptions, CurveParallelFidelityTransform2};
    let source = Curve2::try_from(LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap()).unwrap();
    let path = CurvePath2::try_new(vec![source.clone()]).unwrap();
    let options = BezierParallelVerificationOptions::try_new(ratio(1, 20), 8).unwrap();
    let shift = |x: i32| {
        Similarity2::try_from_real_affine(
            1.into(),
            0.into(),
            0.into(),
            1.into(),
            Real::from(x),
            0.into(),
        )
        .unwrap()
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let offset = decided_ok(path.approximate_parallel_blend2d_certified_with_policy(
            Real::one(),
            &options,
            &policy,
        ));
        let curve = &offset.path().curves()[0];
        let reverse = || curve.reversed_with_policy(&policy);
        assert_eq!(
            interrupt_owner::<ParallelFidelityStep2, _>(0, None, reverse).unwrap_err(),
            refused(curve, CurveOperation2::Reversal)
        );
        let reversed = certified(reverse().unwrap());
        assert_eq!(reversed.start().coordinates(), Some(&p(4, 1)));
        let restored = certified(reversed.reversed_with_policy(&policy).unwrap());
        assert!(
            restored
                .data
                .lineage
                .as_ref()
                .unwrap()
                .fidelity_replay
                .is_none()
        );
        assert_eq!(
            restored.parallel_fidelity().unwrap().source_curve(),
            &source
        );

        let split = || curve.split_at_with_policy(ratio(1, 2).into(), &policy);
        for skip in 0..2 {
            assert_eq!(
                interrupt_owner::<ParallelFidelityStep2, _>(skip, None, split).unwrap_err(),
                refused(curve, CurveOperation2::Subdivision)
            );
        }
        let (left, right) = certified(split().unwrap());
        assert_eq!(left.end().coordinates(), Some(&p(2, 1)));
        assert_eq!(left.end(), right.start());
        for half in [&left, &right] {
            let proof = half.parallel_fidelity().unwrap();
            assert_eq!(proof.source_curve(), &source);
            assert!(proof.image_transforms().unwrap().is_empty());
        }
        let decompose = || curve.native_bezier_fragments_with_policy(&policy);
        assert_eq!(
            interrupt_owner::<ParallelFidelityStep2, _>(0, None, decompose).unwrap_err(),
            refused(curve, CurveOperation2::NativeTopology)
        );
        let spans = certified(decompose().unwrap());
        let span = spans[0].clone().into_curve().unwrap();
        assert_eq!(span.parallel_fidelity().unwrap().source_curve(), &source);
        assert_eq!(span.end().coordinates(), Some(&p(4, 1)));

        let translate = || left.transform_similarity_with_policy(&shift(3), &policy);
        assert_eq!(
            interrupt_owner::<ParallelFidelityStep2, _>(0, None, translate).unwrap_err(),
            refused(&left, CurveOperation2::Transformation)
        );
        let first = certified(translate().unwrap());
        let back = certified(first.reversed_with_policy(&policy).unwrap());
        let image = certified(
            back.transform_similarity_with_policy(&shift(5), &policy)
                .unwrap(),
        );
        let proof = image.parallel_fidelity().unwrap();
        assert_eq!(
            interrupt_growth::<CurveParallelFidelityTransform2<'_>, _>(0, None, || proof
                .image_transforms())
            .unwrap_err(),
            refused(&image, CurveOperation2::Evaluation)
        );
        let maps = proof.image_transforms().unwrap();
        let [
            CurveParallelFidelityTransform2::Similarity(a),
            CurveParallelFidelityTransform2::Similarity(b),
        ] = maps.as_slice()
        else {
            panic!("reversal separates the translations")
        };
        assert_eq!(a.affine_components().4, &Real::from(3));
        assert_eq!(b.affine_components().4, &Real::from(5));
        assert_eq!(image.start().coordinates(), Some(&p(10, 1)));
        assert_eq!(image.end().coordinates(), Some(&p(8, 1)));
        assert_eq!(proof.source_curve(), &source);
        assert_eq!(proof.error_bound(), Real::zero());
    }
}
