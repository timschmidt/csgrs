//! Local angular order at regular tangencies, checked against explicit monomials.
use super::*;

/// Make the arc (12t, sign·t^degree) on the unit interval. Unit weights also
/// admit the quartic, whose first three normal derivatives vanish at zero.
fn monomial(degree: usize, sign: i32) -> BezierSubcurve2 {
    let controls: Vec<_> = (0..=degree)
        .map(|i| Point2::from_values((12 * i / degree) as i32, if i == degree { sign } else { 0 }))
        .collect();
    if degree == 2 {
        return BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
            controls[0].clone(),
            controls[1].clone(),
            controls[2].clone(),
        ));
    }
    BezierSubcurve2::Rational(
        crate::RationalBezier2::try_new(controls, vec![Real::one(); degree + 1]).unwrap(),
    )
}

/// Include an incoming straight segment so the graph itself supplies the angular cut.
fn edge(index: usize, curve: BezierSubcurve2) -> BezierArrangementFragment2 {
    BezierArrangementFragment2::new(
        index,
        0,
        BezierSplitFragment2::Materialized {
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
            curve,
        },
    )
}

/// In local coordinates, slopes at the same small positive x are ordered first
/// by sign, then by the first nonzero power. Move the angular cut and repeat
/// after permuting the candidates. Filled-left traversal reverses each half.
#[test]
fn zero_curvature_successors_use_the_departure_side_at_the_cut() {
    // Increasing signed slopes: -t², -t³, -t⁴, 0, t⁴, t³, t².
    let branches = [(2, -1), (3, -1), (4, -1), (2, 0), (4, 1), (3, 1), (2, 1)];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for (dx, dy, ccw, filled) in [
            (1, 0, [3, 4, 5, 6, 0, 1, 2], [6, 5, 4, 3, 2, 1, 0]),
            (-1, 0, [0, 1, 2, 3, 4, 5, 6], [2, 1, 0, 6, 5, 4, 3]),
            (0, 1, [0, 1, 2, 3, 4, 5, 6], [6, 5, 4, 3, 2, 1, 0]),
        ] {
            for (i, &(a, sa)) in branches.iter().enumerate() {
                for (j, &(b, sb)) in branches.iter().enumerate() {
                    if i == j {
                        continue;
                    }
                    let incoming = crate::QuadraticBezier2::new(
                        Point2::from_values(-2 * dx, -2 * dy),
                        Point2::from_values(-dx, -dy),
                        pt!(0, 0),
                    );
                    let graph = BezierArrangementGraph2::from_certified_fragments(vec![
                        edge(0, BezierSubcurve2::Quadratic(incoming)),
                        edge(1, monomial(a, sa)),
                        edge(2, monomial(b, sb)),
                    ]);
                    for (left, order) in [(false, ccw), (true, filled)] {
                        let result =
                            graph.traverse_retained_with_successor_rule(&[], left, &policy);
                        let chosen = if order.iter().find(|&&n| n == i || n == j) == Some(&i) {
                            1
                        } else {
                            2
                        };
                        assert!(
                            matches!(result,Classification::Decided(ref walk) if walk.chains()[0].fragment_indices()==[0,chosen]),
                            "incoming ({dx},{dy}), branches {i} and {j}, filled-left {left}, expected {chosen}, got {result:?}"
                        );
                    }
                }
            }
        }
    }
}

/// At the midpoint of the quintic y=(2t−1)^5 the oriented odd derivative
/// changes sign under reversal. Reflect x as well to keep the outgoing tangent
/// pointing right. A vertical incoming direction puts both germs in one half.
#[test]
fn fifth_order_departure_at_forward_and_reversed_selected_cuts() {
    use crate::tests::decided;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let polynomial = decided(
            crate::BezierParameterPolynomial::try_new_power_basis_with_policy(
                vec![Real::from(-1), Real::from(2)],
                &policy,
            )
            .unwrap(),
        );
        let interval = decided(
            crate::BezierParameterInterval::try_new_with_policy(Real::zero(), Real::one(), &policy)
                .unwrap(),
        );
        let root = decided(
            crate::BezierAlgebraicParameter2::try_isolate_with_policy(
                polynomial, interval, &policy,
            )
            .unwrap(),
        );
        for reversed in [false, true] {
            let orientation = if reversed { -1 } else { 1 };
            let controls = (0..=5)
                .map(|i| {
                    Point2::from_values(orientation * (2 * i - 5), if i % 2 == 0 { -1 } else { 1 })
                })
                .collect();
            let curve = BezierSubcurve2::Rational(
                crate::RationalBezier2::try_new(controls, vec![Real::one(); 6]).unwrap(),
            );
            for selected in [false, true] {
                let (cut, image) = if selected {
                    (
                        BezierParameter2::Algebraic(root.clone()),
                        Some(
                            BezierAlgebraicEndpointImage2::from_source_curve_first_order(
                                &curve, &root, &policy,
                            ),
                        ),
                    )
                } else {
                    (
                        BezierParameter2::Exact(Real::from(Rational::fraction(1, 2).unwrap())),
                        None,
                    )
                };
                let (start, end, start_image, end_image) = if reversed {
                    (BezierParameter2::Exact(Real::zero()), cut, None, image)
                } else {
                    (cut, BezierParameter2::Exact(Real::one()), image, None)
                };
                let branch = BezierArrangementFragment2::new(
                    1,
                    0,
                    BezierSplitFragment2::RetainedBezier {
                        reversed,
                        start,
                        end,
                        source_curve: curve.clone(),
                        start_image,
                        end_image,
                    },
                );
                let incoming = BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
                    pt!(0, -2),
                    pt!(0, -1),
                    pt!(0, 0),
                ));
                let graph = BezierArrangementGraph2::from_certified_fragments(vec![
                    edge(0, incoming),
                    branch,
                    edge(2, monomial(2, 0)),
                ]);
                for filled_left in [false, true] {
                    let walk = decided(graph.traverse_retained_with_successor_rule(
                        &[],
                        filled_left,
                        &policy,
                    ));
                    let expected = if reversed != filled_left { 1 } else { 2 };
                    assert_eq!(
                        walk.chains()[0].fragment_indices(),
                        [0, expected],
                        "reversed {reversed}, selected {selected}, filled-left {filled_left}"
                    );
                }
            }
        }
    }
}
