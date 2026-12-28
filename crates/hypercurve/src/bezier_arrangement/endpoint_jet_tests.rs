//! Exact local jets and traversal on retained finite Bézier intervals.
use super::*;
use crate::test_support::decided;

/// C(t) = (2t − t², 0) has a stationary point at one. Each selected
/// interval is regular, including the two intervals outside the unit chart.
#[test]
fn retained_regular_intervals_do_not_require_regular_unit_endpoints() {
    let quadratic = crate::QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(1, 0));
    let rational = crate::RationalQuadraticBezier2::try_unit_end_weights(
        pt!(0, 0),
        pt!(1, 0),
        pt!(1, 0),
        Real::one(),
    )
    .unwrap();
    let sources = [
        BezierSubcurve2::Quadratic(quadratic),
        BezierSubcurve2::RationalQuadratic(rational.clone()),
        BezierSubcurve2::Rational(
            crate::RationalBezier2::try_from(&rational)
                .unwrap()
                .elevated_to_degree(4)
                .unwrap(),
        ),
    ];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (a, b) in [(r!(0), r!(1 / 2)), (r!(-2), r!(-1)), (r!(2), r!(3))] {
            for source in &sources {
                for reversed in [false, true] {
                    let fragment = BezierArrangementFragment2::new(
                        0,
                        0,
                        BezierSplitFragment2::RetainedBezier {
                            start: BezierParameter2::Exact(a.clone()),
                            end: BezierParameter2::Exact(b.clone()),
                            reversed,
                            source_curve: source.clone(),
                            start_image: None,
                            end_image: None,
                        },
                    );
                    let data = decided(
                        retained_endpoint_data(
                            &fragment,
                            RetainedEndpointScope::TangentOrder,
                            &policy,
                        )
                        .unwrap(),
                    );
                    let (t, sign) = if reversed { (&b, -1) } else { (&a, 1) };
                    let expected = Real::from(sign) * (Real::from(2) - Real::from(2) * t);
                    let tangent = retained_native_vector(data.start_tangent.as_ref()).unwrap();
                    assert_eq!(tangent.dx, expected);
                    assert_eq!(tangent.dy, Real::zero());
                    let acceleration =
                        retained_native_vector(data.start_second_derivative.as_ref()).unwrap();
                    assert_eq!(acceleration.dx, r!(-2));
                    let graph = BezierArrangementGraph2::from_certified_fragments(vec![fragment]);
                    let traversal = decided(graph.traverse_retained_with_tangent_order(&policy));
                    assert_eq!(traversal.chains()[0].fragment_indices(), [0]);
                    assert!(!traversal.chains()[0].is_closed());
                }
            }
        }
    }
}

/// For C(t)=(3t,t³), a two-branch walk at an exterior cut must prefer the
/// continuation tangent to its incoming line. Backward traversal negates
/// both odd derivatives and leaves the acceleration unchanged.
#[test]
fn exterior_cubic_endpoint_jets_select_the_continuation() {
    let cubic = crate::CubicBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0), pt!(3, 1));
    let polynomial = BezierSubcurve2::Cubic(cubic);
    let rational = crate::RationalBezier2::try_from_subcurve(&polynomial).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for source in [&polynomial, &BezierSubcurve2::Rational(rational.clone())] {
            for reversed in [false, true] {
                let t = if reversed { 3 } else { 2 };
                let direction = if reversed { -1 } else { 1 };
                let point = |delta: i32, dy: i32| {
                    Point2::from_values(
                        3 * t + delta * 3 * direction,
                        t * t * t + delta * 3 * t * t * direction + dy,
                    )
                };
                let line = |id, a, b, c| {
                    BezierArrangementFragment2::new(
                        id,
                        0,
                        BezierSplitFragment2::Materialized {
                            start: BezierParameter2::Exact(r!(0)),
                            end: BezierParameter2::Exact(r!(1)),
                            curve: BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
                                a, b, c,
                            )),
                        },
                    )
                };
                let incoming = line(0, point(-2, 0), point(-1, 0), point(0, 0));
                let branch = BezierArrangementFragment2::new(
                    1,
                    0,
                    BezierSplitFragment2::RetainedBezier {
                        start: BezierParameter2::Exact(r!(2)),
                        end: BezierParameter2::Exact(r!(3)),
                        reversed,
                        source_curve: source.clone(),
                        start_image: None,
                        end_image: None,
                    },
                );
                let other = line(2, point(0, 0), point(1, direction), point(2, 2 * direction));
                let data = decided(
                    retained_endpoint_data(&branch, RetainedEndpointScope::TangentOrder, &policy)
                        .unwrap(),
                );
                for (actual, dx, dy) in [
                    (data.start_tangent, 3 * direction, 3 * t * t * direction),
                    (data.start_second_derivative, 0, 6 * t),
                    (data.start_third_derivative, 0, 6 * direction),
                ] {
                    let v = retained_native_vector(actual.as_ref()).unwrap();
                    assert_eq!((&v.dx, &v.dy), (&Real::from(dx), &Real::from(dy)));
                }
                let graph = BezierArrangementGraph2::from_certified_fragments(vec![
                    incoming, other, branch,
                ]);
                for certs in [&[][..], &[None, None, None][..]] {
                    let walk =
                        decided(graph.traverse_retained_with_certified_successors(certs, &policy));
                    assert_eq!(walk.chains()[0].fragment_indices(), [0, 2]);
                }
            }
        }
    }
}

/// For C(t)=(2t/(1+t),0) a pole at −1 remains a boundary blocker.
/// A regular cut beyond the pole uses the quotient derivatives at that cut.
/// A stationary polynomial endpoint separately leaves its direction unresolved.
#[test]
fn retained_local_jets_distinguish_poles_and_stationary_points() {
    let rational =
        crate::RationalBezier2::try_new(vec![pt!(0, 0), pt!(1, 0)], vec![r!(1), r!(2)]).unwrap();
    let source = BezierSubcurve2::Rational(rational.clone());
    let stationary = BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
        pt!(0, 0),
        pt!(1, 0),
        pt!(1, 0),
    ));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let side = |source: &BezierSubcurve2, t: Real| {
            retained_endpoint_side_data(
                &BezierParameter2::Exact(t),
                None,
                Some(source),
                None,
                RetainedEndpointScope::TangentOrder,
                &policy,
            )
        };
        assert!(matches!(
            side(&source, r!(-1)),
            Classification::Uncertain(UncertaintyReason::Boundary)
        ));
        assert!(matches!(
            side(&stationary, r!(1)),
            Classification::Uncertain(UncertaintyReason::RealSign)
        ));
        for (t, authored) in [(r!(0), source.start()), (r!(1), source.end())] {
            let selected = decided(side(&source, t)).unwrap();
            let Some(RetainedEndpointKey::Exact(point)) = selected.point else {
                panic!("an authored endpoint has exact coordinates");
            };
            assert_eq!(point.as_ref(), authored);
            assert_eq!(point.identity(), authored.identity());
        }
        let jet = decided(side(&source, r!(-2))).unwrap();
        for (v, n) in [
            (jet.tangent, 2),
            (jet.second_derivative, 4),
            (jet.third_derivative, 12),
        ] {
            let v = retained_native_vector(v.as_ref()).unwrap();
            assert_eq!(v.dx, Real::from(n));
            assert_eq!(v.dy, Real::zero());
        }
        assert_eq!(
            rational.derivatives_at_classified(&r!(-2), 3, &policy),
            Classification::Uncertain(UncertaintyReason::Ordering)
        );
    }
}
