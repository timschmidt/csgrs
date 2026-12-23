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

/// All single-span families must report refusal before publishing native
/// fragments or evaluators. Check the local chart and midpoint on retry.
#[test]
fn native_single_span_storage_retry() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let cases: [(Curve2, _, _); 5] = [
            (
                LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap().into(),
                3,
                p(2, 0),
            ),
            (
                QuadraticBezier2::new(p(0, 0), p(2, 4), p(4, 0)).into(),
                3,
                p(2, 2),
            ),
            (
                CubicBezier2::new(p(0, 0), p(0, 4), p(4, 4), p(4, 0)).into(),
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
                .into(),
                3,
                p(2, 4),
            ),
            (
                RationalBezier2::try_new(vec![p(0, 0), p(3, 6)], vec![1.into(), 2.into()])
                    .unwrap()
                    .into(),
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
    let curve = Curve2::from(QuadraticBezier2::new(p(0, 0), p(2, 4), p(4, 0)));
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
        let curve = Curve2::from(arc);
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
