//! Polynomial sections retain authored rational parameter charts.

use hypercurve::{
    Curve2, CurveParameterRange2, CurvePoint2, Point2, PolynomialCurveSet2, QuadraticBezier2,
    RationalQuadraticBezier2, Real,
};
use hypersolve::bivariate_topology::{
    BivariateCurveDomain, BivariateTopologyConfig, decompose_bivariate_curve,
};
use hypersolve::{AlgebraicFiberRootIsolationConfig, BivariatePolynomial};
use std::cmp::Ordering;

/// Read each row as ascending powers of y and each successive row as the next power of x.
fn polynomial(rows: &[&[i32]]) -> BivariatePolynomial {
    BivariatePolynomial::new(
        rows.iter()
            .map(|row| row.iter().copied().map(Real::from).collect())
            .collect(),
    )
}

/// Select the graph branches in the rectangle [−1,1] × [−2,2] using the default topology and fiber limits.
fn curves(equation: BivariatePolynomial) -> PolynomialCurveSet2 {
    let topology = decompose_bivariate_curve(
        &equation,
        &BivariateCurveDomain {
            first: [(-1).into(), 1.into()],
            second: [(-2).into(), 2.into()],
        },
        BivariateTopologyConfig::default(),
    )
    .unwrap();
    PolynomialCurveSet2::from_topology(topology, AlgebraicFiberRootIsolationConfig::default())
        .unwrap()
}

/// Form an exact rational fixture coordinate from integers with a nonzero denominator.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Require the original bivariate equation to vanish at the retained point.
fn on(point: &CurvePoint2, equation: BivariatePolynomial) {
    assert_eq!(
        point
            .rational_form(equation, polynomial(&[&[1]]))
            .unwrap()
            .compare_to_real(&Real::zero())
            .unwrap(),
        Ordering::Equal
    );
}

/// The graph equation 5 + 5y + y⁵ − x used to select transverse contacts.
fn quintic() -> BivariatePolynomial {
    polynomial(&[&[5, 5, 0, 0, 0, 1], &[-1]])
}

/// The unit-circle equation x² + y² − 1 for checking section and overlap points.
fn circle_equation() -> BivariatePolynomial {
    polynomial(&[&[-1, 0, 1], &[], &[1]])
}

/// Parameterize the clockwise unit quarter-circle from (1,0) to (0,−1) with rational weights.
fn quarter_circle() -> Curve2 {
    // x=(1-t^2)/(1+t^2), y=-2t/(1+t^2), with rational Bernstein weights.
    RationalQuadraticBezier2::try_new(
        Point2::from_values(1, 0),
        Point2::from_values(1, -1),
        Point2::from_values(0, -1),
        1.into(),
        1.into(),
        2.into(),
    )
    .unwrap()
    .try_into()
    .unwrap()
}

/// Check the unique fourth-quadrant contact against both equations and both parameterizations.
/// Swap operands to check its tangent sign, replay the point, and intersect the split pieces.
fn finite_contact(branch: &Curve2, curve: &Curve2, other_equation: &BivariatePolynomial) {
    for (a, b, swapped) in [(branch, curve, false), (curve, branch, true)] {
        let result = a.intersect_curve(b).unwrap();
        assert!(result.is_complete() && result.overlaps().is_empty());
        assert_eq!(result.contacts().len(), 1);
        let topology = a.intersection_topology(b).unwrap();
        assert_eq!((topology.first().len(), topology.second().len()), (2, 2));
        assert_eq!(topology.result().contacts().len(), 1);
        let contact = &topology.result().contacts()[0];
        on(contact.point(), quintic());
        on(contact.point(), other_equation.clone());
        assert_eq!(
            contact
                .point()
                .affine_form(1.into(), 0.into(), 0.into())
                .compare_to_real(&Real::zero())
                .unwrap(),
            Ordering::Greater
        );
        assert_eq!(
            contact
                .point()
                .affine_form(0.into(), 1.into(), 0.into())
                .compare_to_real(&Real::zero())
                .unwrap(),
            Ordering::Less
        );
        assert_eq!(
            contact.tangent_cross_sign(),
            Some(if swapped {
                hyperreal::RealSign::Positive
            } else {
                hyperreal::RealSign::Negative
            })
        );
        assert!(contact.is_certified_transverse());
        for (curve, location) in [(a, contact.first()), (b, contact.second())] {
            assert!(
                curve
                    .point_at(&location.parameter().unwrap())
                    .unwrap()
                    .coincides_with(contact.point())
                    .unwrap()
            );
        }
        let replay = contact.point().definition().unwrap().into_point().unwrap();
        on(&replay, quintic());
        on(&replay, other_equation.clone());
        let next = topology.first()[0]
            .intersection_topology(&topology.second()[0])
            .unwrap();
        assert_eq!((next.first().len(), next.second().len()), (1, 1));
        assert_eq!(next.result().contacts().len(), 1);
    }
}

/// Intersect both signs of the parameterized parabola (t²,±t) with the quintic.
/// Only the negative-ordinate span contributes a contact.
#[test]
fn polynomial_spans_keep_finite_polynomial_contacts() {
    let set = curves(quintic());
    let negative = Curve2::try_from(QuadraticBezier2::new(
        Point2::from_values(0, 0),
        Point2::new(0.into(), q(-1, 2)),
        Point2::from_values(1, -1),
    ))
    .unwrap();
    finite_contact(
        &set.curves()[0],
        &negative,
        &polynomial(&[&[0, 0, 1], &[-1]]),
    );
    let positive = Curve2::try_from(QuadraticBezier2::new(
        Point2::from_values(0, 0),
        Point2::new(0.into(), q(1, 2)),
        Point2::from_values(1, 1),
    ))
    .unwrap();
    for (a, b) in [(&set.curves()[0], &positive), (&positive, &set.curves()[0])] {
        assert!(a.intersection_topology(b).unwrap().result().is_disjoint());
    }
}

/// Recover the transverse quintic contact on the rational quarter-circle and consume both restrictions.
#[test]
fn rational_spans_keep_finite_polynomial_contacts() {
    let set = curves(quintic());
    finite_contact(&set.curves()[0], &quarter_circle(), &circle_equation());
}

/// Clip both parameter ranges of a common parabola, check x = −1/2 and −1/4, and reintersect.
#[test]
fn polynomial_spans_keep_common_component_correspondence() {
    let set = curves(polynomial(&[&[0, 1], &[], &[-1]]));
    assert_eq!(set.curves().len(), 1);
    let branch = &set.curves()[0];
    let quadratic = Curve2::try_from(QuadraticBezier2::new(
        Point2::from_values(-1, 1),
        Point2::from_values(0, -1),
        Point2::from_values(1, 1),
    ))
    .unwrap();
    for (a, b, swapped) in [(branch, &quadratic, false), (&quadratic, branch, true)] {
        let topology = a.intersection_topology(b).unwrap();
        assert!(topology.result().contacts().is_empty());
        assert_eq!(topology.result().overlaps().len(), 1);
        let overlap = &topology.result().overlaps()[0];
        let branch_range = [q(-3, 4).into(), q(-1, 4).into()];
        let curve_range = [q(1, 4).into(), q(1, 2).into()];
        let clipped = if swapped {
            overlap.restrict(curve_range, branch_range)
        } else {
            overlap.restrict(branch_range, curve_range)
        }
        .unwrap()
        .unwrap();
        let mut points = Vec::new();
        for (s, t) in [
            (
                clipped.first_range().start(),
                clipped.second_range().start(),
            ),
            (clipped.first_range().end(), clipped.second_range().end()),
        ] {
            let point = a.point_at(s).unwrap();
            assert!(point.coincides_with(&b.point_at(t).unwrap()).unwrap());
            on(&point, polynomial(&[&[0, 1], &[], &[-1]]));
            points.push(point);
        }
        for expected in [q(-1, 2), q(-1, 4)] {
            assert!(points.iter().any(|point| {
                point
                    .affine_form(1.into(), 0.into(), 0.into())
                    .compare_to_real(&expected)
                    .unwrap()
                    == Ordering::Equal
            }));
        }
        let first = a
            .restrict_source(
                CurveParameterRange2::try_new(
                    clipped.first_range().start().clone(),
                    clipped.first_range().end().clone(),
                )
                .unwrap(),
            )
            .unwrap();
        let second = b
            .restrict_source(
                CurveParameterRange2::try_new(
                    clipped.second_range().start().clone(),
                    clipped.second_range().end().clone(),
                )
                .unwrap(),
            )
            .unwrap();
        let next = first.intersection_topology(&second).unwrap();
        assert_eq!(next.result().overlaps().len(), 1);
        assert_eq!((next.first().len(), next.second().len()), (1, 1));
    }
}

/// Match the reversed traversal of the lower circle branch to the rational quarter-circle in both orders.
#[test]
fn rational_spans_keep_common_component_correspondence() {
    let set = curves(circle_equation());
    assert_eq!(set.curves().len(), 2);
    let negative = &set.curves()[0];
    let circle = quarter_circle();
    for (a, b) in [(negative, &circle), (&circle, negative)] {
        let topology = a.intersection_topology(b).unwrap();
        assert!(topology.result().contacts().is_empty());
        assert_eq!(topology.result().overlaps().len(), 1);
        let overlap = &topology.result().overlaps()[0];
        assert_eq!(
            overlap.orientation(),
            hypercurve::CurveOverlapOrientation2::Reversed
        );
        for (s, t) in [
            (
                overlap.first_range().start(),
                overlap.second_range().start(),
            ),
            (overlap.first_range().end(), overlap.second_range().end()),
        ] {
            let point = a.point_at(s).unwrap();
            on(&point, circle_equation());
            assert!(point.coincides_with(&b.point_at(t).unwrap()).unwrap());
        }
    }
}

/// Evaluate the positive-abscissa cusp branch at the selected x from a horizontal cut at y = 1/2.
#[test]
fn polynomial_branch_consumes_retained_rational_abscissa() {
    // C(t)=(t^3,t^2); at y=1/2 the positive t and x=t^3 remain correlated.
    let cubic = Curve2::try_from(hypercurve::CubicBezier2::new(
        Point2::from_values(0, 0),
        Point2::from_values(0, 0),
        Point2::new(0.into(), q(1, 3)),
        Point2::from_values(1, 1),
    ))
    .unwrap();
    let line = Curve2::try_from(
        hypercurve::LineSeg2::try_new(
            Point2::new(0.into(), q(1, 2)),
            Point2::new(1.into(), q(1, 2)),
        )
        .unwrap(),
    )
    .unwrap();
    let contact = cubic.intersect_curve(&line).unwrap();
    assert_eq!(contact.contacts().len(), 1);
    let point = contact.contacts()[0].point().clone();
    assert!(point.coordinates().is_none());
    on(&point, polynomial(&[&[0, 0, 0, 1], &[], &[-1]]));
    let x = point
        .affine_form(1.into(), 0.into(), 0.into())
        .parameter()
        .unwrap();
    drop(contact);
    drop(cubic);
    drop(line);
    let set = curves(polynomial(&[&[0, 0, 0, 1], &[], &[-1]]));
    assert_eq!(set.curves().len(), 2);
    let branch = &set.curves()[1];
    assert_eq!(
        branch
            .parameter_domain()
            .start()
            .compare(&Real::zero().into())
            .unwrap(),
        Ordering::Equal
    );
    let replay = branch.point_at(&x).unwrap();
    assert!(replay.coincides_with(&point).unwrap());
    on(&replay, polynomial(&[&[0, 0, 0, 1], &[], &[-1]]));
    assert_eq!(
        replay
            .affine_form(0.into(), 1.into(), 0.into())
            .compare_to_real(&q(1, 2))
            .unwrap(),
        Ordering::Equal
    );
}

/// Reuse x from a cut of (t²,t⁵) after dropping the source. Check both the branch equation and 4x⁵ = 1.
#[test]
fn polynomial_branch_consumes_fifth_degree_rational_abscissa() {
    // C(t)=(t^2,t^5), so at y=1/2 the source x solves 4x^5=1.
    let controls = (0..=5)
        .map(|i| {
            Point2::new(
                q(i * (i - 1), 20),
                if i == 5 { Real::one() } else { Real::zero() },
            )
        })
        .collect();
    let source = Curve2::try_from(
        hypercurve::RationalBezier2::try_new(controls, vec![Real::one(); 6]).unwrap(),
    )
    .unwrap();
    let line = Curve2::try_from(
        hypercurve::LineSeg2::try_new(
            Point2::new(0.into(), q(1, 2)),
            Point2::new(1.into(), q(1, 2)),
        )
        .unwrap(),
    )
    .unwrap();
    let contact = source.intersect_curve(&line).unwrap();
    assert_eq!(contact.contacts().len(), 1);
    let point = contact.contacts()[0].point().clone();
    assert!(point.coordinates().is_none());
    let equation = polynomial(&[&[0, 0, 1], &[], &[], &[], &[], &[-1]]);
    on(&point, equation.clone());
    let x = point
        .affine_form(1.into(), 0.into(), 0.into())
        .parameter()
        .unwrap();
    drop(contact);
    drop(source);
    drop(line);
    let set = curves(equation.clone());
    assert_eq!(set.curves().len(), 2);
    let replay = set.curves()[1].point_at(&x).unwrap();
    assert!(replay.coincides_with(&point).unwrap());
    on(&replay, equation);
    on(&replay, polynomial(&[&[-1], &[], &[], &[], &[], &[4]]));
    assert_eq!(
        replay
            .affine_form(0.into(), 1.into(), 0.into())
            .compare_to_real(&q(1, 2))
            .unwrap(),
        Ordering::Equal
    );
}

/// Carry the selected x = t² of a quintic root into a second graph and compare the two exact points.
#[test]
fn polynomial_branch_consumes_generic_quintic_abscissa_without_projection() {
    let polynomial = hypercurve::BezierParameterPolynomial::try_new_power_basis(
        [-5, 5, 1, 0, 0, 1].into_iter().map(Real::from).collect(),
    )
    .unwrap();
    let roots = polynomial.isolate_unit_interval_roots().unwrap();
    assert_eq!(roots.len(), 1);
    let parameter = roots[0].clone().into();
    let source = Curve2::try_from(QuadraticBezier2::new(
        Point2::from_values(0, 0),
        Point2::new(0.into(), q(-1, 2)),
        Point2::from_values(1, -1),
    ))
    .unwrap();
    let point = source.point_at(&parameter).unwrap();
    assert!(point.coordinates().is_none());
    on(&point, quintic());
    on(&point, polynomial_from_parabola());
    let x = point
        .affine_form(1.into(), 0.into(), 0.into())
        .parameter()
        .unwrap();
    assert!(x.as_bezier_parameter().is_none());
    drop(source);
    drop(roots);
    let set = curves(quintic());
    let replay = set.curves()[0].point_at(&x).unwrap();
    assert!(replay.coincides_with(&point).unwrap());
    on(&replay, quintic());
    on(&replay, polynomial_from_parabola());
}

/// The sideways parabola y² − x on which the parameterization (t²,−t) lies.
fn polynomial_from_parabola() -> BivariatePolynomial {
    polynomial(&[&[0, 0, 1], &[-1]])
}

/// Order possibly reversed overlap endpoints before passing them to source restriction.
fn ascending(
    a: hypercurve::CurveParameter2,
    b: hypercurve::CurveParameter2,
) -> CurveParameterRange2 {
    if a.compare(&b).unwrap() == Ordering::Greater {
        CurveParameterRange2::try_new(b, a).unwrap()
    } else {
        CurveParameterRange2::try_new(a, b).unwrap()
    }
}

/// Keep the forward and reverse visits of a quartic to the same parabola and clip each independently.
#[test]
fn rational_components_keep_monotone_visits_and_algebraic_clips() {
    let equation = polynomial(&[&[0, 1], &[], &[-1]]);
    let set = curves(equation.clone());
    // C(t)=((2t-1)^2,(2t-1)^4) visits the same parabola twice.
    let curve = Curve2::try_from(
        hypercurve::RationalBezier2::try_new(
            vec![
                Point2::from_values(1, 1),
                Point2::from_values(0, -1),
                Point2::new(q(-1, 3), 1.into()),
                Point2::from_values(0, -1),
                Point2::from_values(1, 1),
            ],
            vec![Real::one(); 5],
        )
        .unwrap(),
    )
    .unwrap();
    for (a, b, swapped) in [
        (&set.curves()[0], &curve, false),
        (&curve, &set.curves()[0], true),
    ] {
        let topology = a.intersection_topology(b).unwrap();
        assert!(topology.result().contacts().is_empty());
        assert_eq!(topology.result().overlaps().len(), 2);
        assert_eq!((topology.first().len(), topology.second().len()), (2, 2));
        let mut orientations = Vec::new();
        for overlap in topology.result().overlaps() {
            orientations.push(overlap.orientation());
            let x = [q(1, 4).into(), q(1, 2).into()];
            let t = [Real::zero().into(), Real::one().into()];
            let clipped = if swapped {
                overlap.restrict(t, x)
            } else {
                overlap.restrict(x, t)
            }
            .unwrap()
            .unwrap();
            for (s, t) in [
                (
                    clipped.first_range().start(),
                    clipped.second_range().start(),
                ),
                (clipped.first_range().end(), clipped.second_range().end()),
            ] {
                let point = a.point_at(s).unwrap();
                on(&point, equation.clone());
                assert!(point.coincides_with(&b.point_at(t).unwrap()).unwrap());
            }
            let first = a
                .restrict_source(ascending(
                    clipped.first_range().start().clone(),
                    clipped.first_range().end().clone(),
                ))
                .unwrap();
            let second = b
                .restrict_source(ascending(
                    clipped.second_range().start().clone(),
                    clipped.second_range().end().clone(),
                ))
                .unwrap();
            let next = first.intersection_topology(&second).unwrap();
            assert_eq!(next.result().overlaps().len(), 1);
            assert_eq!((next.first().len(), next.second().len()), (1, 1));
            assert!(
                clipped
                    .restrict(
                        [Real::zero().into(), Real::one().into()],
                        [Real::zero().into(), Real::one().into()]
                    )
                    .unwrap()
                    .is_some()
            );
        }
        assert!(orientations.contains(&hypercurve::CurveOverlapOrientation2::Same));
        assert!(orientations.contains(&hypercurve::CurveOverlapOrientation2::Reversed));
    }
}

/// Keep isolated shared endpoints on a different circle or nodal branch even when there is no overlap.
#[test]
fn rational_common_support_keeps_other_branch_endpoint_contacts() {
    let set = curves(circle_equation());
    let positive = &set.curves()[1];
    let rational = quarter_circle();
    for (a, b) in [(positive, &rational), (&rational, positive)] {
        let result = a.intersect_curve(b).unwrap();
        assert!(result.overlaps().is_empty());
        assert_eq!(result.contacts().len(), 1);
        let hit = &result.contacts()[0];
        assert!(
            hit.point()
                .coincides_with(&Point2::from_values(1, 0).into())
                .unwrap()
        );
        assert!(!hit.is_certified_transverse());
    }
    let set = curves(polynomial(&[&[0, 0, 1], &[], &[-1]]));
    assert_eq!(set.curves().len(), 4);
    let other = &set.curves()[2];
    assert_eq!(
        other
            .point_at(&q(1, 2).into())
            .unwrap()
            .affine_form(0.into(), 1.into(), 0.into())
            .compare_to_real(&Real::zero())
            .unwrap(),
        Ordering::Less
    );
    let diagonal = Curve2::try_from(QuadraticBezier2::new(
        Point2::from_values(-1, -1),
        Point2::from_values(0, 0),
        Point2::from_values(1, 1),
    ))
    .unwrap();
    let result = other.intersect_curve(&diagonal).unwrap();
    assert!(result.overlaps().is_empty());
    assert_eq!(result.contacts().len(), 1);
    assert!(
        result.contacts()[0]
            .point()
            .coincides_with(&Point2::from_values(0, 0).into())
            .unwrap()
    );
    assert_eq!(result.contacts()[0].tangent_cross_sign(), None);
}

/// Separate a tangent, two crossings and a near miss against y = x². A half-span trim retains one crossing.
#[test]
fn polynomial_rational_sections_keep_finite_domains_and_tangency() {
    let equation = polynomial(&[&[0, 1], &[], &[-1]]);
    let set = curves(equation.clone());
    for (y, count, tangent) in [
        (Real::zero(), 1, true),
        (q(1, 4), 2, false),
        (-q(1, 1 << 20), 0, false),
    ] {
        let line = Curve2::try_from(QuadraticBezier2::new(
            Point2::new((-1).into(), y.clone()),
            Point2::new(0.into(), y.clone()),
            Point2::new(1.into(), y.clone()),
        ))
        .unwrap();
        for (a, b) in [(&set.curves()[0], &line), (&line, &set.curves()[0])] {
            let topology = a.intersection_topology(b).unwrap();
            assert!(topology.result().overlaps().is_empty());
            assert_eq!(topology.result().contacts().len(), count);
            for contact in topology.result().contacts() {
                on(contact.point(), equation.clone());
                assert_eq!(
                    contact
                        .point()
                        .affine_form(0.into(), 1.into(), 0.into())
                        .compare_to_real(&y)
                        .unwrap(),
                    Ordering::Equal
                );
                assert_eq!(
                    contact.tangent_cross_sign() == Some(hyperreal::RealSign::Zero),
                    tangent
                );
            }
        }
    }
    let horizontal = Curve2::try_from(QuadraticBezier2::new(
        Point2::new((-1).into(), q(1, 4)),
        Point2::new(0.into(), q(1, 4)),
        Point2::new(1.into(), q(1, 4)),
    ))
    .unwrap();
    let restricted = horizontal
        .restrict_source(CurveParameterRange2::try_new(q(1, 2).into(), Real::one().into()).unwrap())
        .unwrap();
    let result = set.curves()[0].intersect_curve(&restricted).unwrap();
    assert_eq!(result.contacts().len(), 1);
    assert_eq!(
        result.contacts()[0]
            .point()
            .affine_form(1.into(), 0.into(), 0.into())
            .compare_to_real(&q(1, 2))
            .unwrap(),
        Ordering::Equal
    );
}

/// Consume the native clockwise circular arc in the quintic contact and replay checks.
#[test]
fn polynomial_rational_sections_consume_native_circular_charts() {
    let set = curves(quintic());
    let arc = Curve2::try_from(
        hypercurve::CircularArc2::try_from_center(
            Point2::from_values(1, 0),
            Point2::from_values(0, -1),
            Point2::from_values(0, 0),
            true,
        )
        .unwrap(),
    )
    .unwrap();
    finite_contact(&set.curves()[0], &arc, &circle_equation());
}

/// Reconstruct endpoints of two parabolic overlaps from the original spline knots for both spline families.
#[test]
fn polynomial_rational_sections_keep_spline_source_charts() {
    let controls = vec![
        Point2::from_values(-1, 1),
        Point2::new(q(-1, 2), 0.into()),
        Point2::new(q(1, 2), 0.into()),
        Point2::from_values(1, 1),
    ];
    let knots: Vec<_> = [-2, -2, -2, 0, 2, 2, 2]
        .into_iter()
        .map(Real::from)
        .collect();
    let polynomial_spline = Curve2::try_from(
        hypercurve::PolynomialSplineCurve2::try_new(2, controls.clone(), knots.clone()).unwrap(),
    )
    .unwrap();
    let rational_spline = Curve2::try_from(
        hypercurve::NurbsCurve2::try_new(2, controls, vec![Real::one(); 4], knots).unwrap(),
    )
    .unwrap();
    let equation = polynomial(&[&[0, 1], &[], &[-1]]);
    let set = curves(equation.clone());
    for spline in [polynomial_spline, rational_spline] {
        for (a, b) in [(&set.curves()[0], &spline), (&spline, &set.curves()[0])] {
            let topology = a.intersection_topology(b).unwrap();
            assert!(topology.result().contacts().is_empty());
            assert_eq!(topology.result().overlaps().len(), 2);
            for overlap in topology.result().overlaps() {
                for (s, t) in [
                    (
                        overlap.first_range().start(),
                        overlap.second_range().start(),
                    ),
                    (overlap.first_range().end(), overlap.second_range().end()),
                ] {
                    let s = a
                        .parameter_from_span(overlap.first_span_index(), s)
                        .unwrap();
                    let t = b
                        .parameter_from_span(overlap.second_span_index(), t)
                        .unwrap();
                    let point = a.point_at(&s).unwrap();
                    on(&point, equation.clone());
                    assert!(point.coincides_with(&b.point_at(&t).unwrap()).unwrap());
                }
            }
        }
        let restricted = spline
            .restrict_source(
                CurveParameterRange2::try_new(Real::from(-1).into(), Real::one().into()).unwrap(),
            )
            .unwrap();
        let topology = set.curves()[0].intersection_topology(&restricted).unwrap();
        assert_eq!(topology.result().overlaps().len(), 2);
        assert_eq!(topology.second().len(), 2);
    }
}

/// Check the transformed quintic equation, signed tangents and replayed locations under rotation and reflection.
#[test]
fn polynomial_rational_sections_keep_transformed_charts() {
    let set = curves(quintic());
    let source = Curve2::try_from(QuadraticBezier2::new(
        Point2::from_values(0, 0),
        Point2::new(0.into(), q(-1, 2)),
        Point2::from_values(1, -1),
    ))
    .unwrap();
    for (transform, world, reflected) in [
        (
            hypercurve::Similarity2::try_from_real_affine(
                0.into(),
                (-1).into(),
                1.into(),
                0.into(),
                3.into(),
                4.into(),
            )
            .unwrap(),
            polynomial(&[&[267, -1], &[-410], &[270], &[-90], &[15], &[-1]]),
            false,
        ),
        (
            hypercurve::Similarity2::try_from_real_affine(
                (-1).into(),
                0.into(),
                0.into(),
                1.into(),
                2.into(),
                (-3).into(),
            )
            .unwrap(),
            polynomial(&[&[261, 410, 270, 90, 15, 1], &[1]]),
            true,
        ),
    ] {
        let branch = set.curves()[0].transform_similarity(&transform).unwrap();
        let rational = source.transform_similarity(&transform).unwrap();
        for (a, b, swapped) in [(&branch, &rational, false), (&rational, &branch, true)] {
            let topology = a.intersection_topology(b).unwrap();
            assert_eq!(topology.result().contacts().len(), 1);
            let hit = &topology.result().contacts()[0];
            on(hit.point(), world.clone());
            assert_eq!(
                hit.tangent_cross_sign(),
                Some(if reflected ^ swapped {
                    hyperreal::RealSign::Positive
                } else {
                    hyperreal::RealSign::Negative
                })
            );
            for (curve, location) in [(a, hit.first()), (b, hit.second())] {
                assert!(
                    curve
                        .point_at(&location.parameter().unwrap())
                        .unwrap()
                        .coincides_with(hit.point())
                        .unwrap()
                );
            }
            let next = topology.first()[0]
                .intersection_topology(&topology.second()[0])
                .unwrap();
            assert_eq!(next.result().contacts().len(), 1);
        }
    }
}

/// Each branch of y² = x³ shares one closed visit with (t²,t³), including the cusp exactly once per overlap.
#[test]
fn rational_cusp_component_keeps_one_overlap_without_duplicate_contact() {
    let equation = polynomial(&[&[0, 0, 1], &[], &[], &[-1]]);
    let set = curves(equation.clone());
    assert_eq!(set.curves().len(), 2);
    // With t=2u-1, C(u)=(t^2,t^3); the two visits meet at the cusp.
    let cusp = Curve2::try_from(hypercurve::CubicBezier2::new(
        Point2::from_values(1, -1),
        Point2::new(q(-1, 3), 1.into()),
        Point2::new(q(-1, 3), (-1).into()),
        Point2::from_values(1, 1),
    ))
    .unwrap();
    for branch in set.curves() {
        for (a, b) in [(branch, &cusp), (&cusp, branch)] {
            let topology = a.intersection_topology(b).unwrap();
            assert_eq!(topology.result().overlaps().len(), 1);
            assert!(topology.result().contacts().is_empty());
            let overlap = &topology.result().overlaps()[0];
            for (s, t) in [
                (
                    overlap.first_range().start(),
                    overlap.second_range().start(),
                ),
                (overlap.first_range().end(), overlap.second_range().end()),
            ] {
                let s = a
                    .parameter_from_span(overlap.first_span_index(), s)
                    .unwrap();
                let t = b
                    .parameter_from_span(overlap.second_span_index(), t)
                    .unwrap();
                let point = a.point_at(&s).unwrap();
                on(&point, equation.clone());
                assert!(point.coincides_with(&b.point_at(&t).unwrap()).unwrap());
            }
        }
    }
}

/// Rotate or reflect both descriptions of the parabola, then reverse either traversal and check endpoint pairing.
#[test]
fn rational_common_components_keep_transforms_and_traversal() {
    let set = curves(polynomial(&[&[0, 1], &[], &[-1]]));
    let source = Curve2::try_from(QuadraticBezier2::new(
        Point2::from_values(-1, 1),
        Point2::from_values(0, -1),
        Point2::from_values(1, 1),
    ))
    .unwrap();
    for (transform, equation) in [
        (
            hypercurve::Similarity2::try_from_real_affine(
                0.into(),
                (-1).into(),
                1.into(),
                0.into(),
                3.into(),
                4.into(),
            )
            .unwrap(),
            polynomial(&[&[13, -8, 1], &[1]]),
        ),
        (
            hypercurve::Similarity2::try_from_real_affine(
                (-1).into(),
                0.into(),
                0.into(),
                1.into(),
                2.into(),
                (-3).into(),
            )
            .unwrap(),
            polynomial(&[&[-1, 1], &[4], &[-1]]),
        ),
    ] {
        for ar in [false, true] {
            for br in [false, true] {
                let mut branch = set.curves()[0].transform_similarity(&transform).unwrap();
                let mut rational = source.transform_similarity(&transform).unwrap();
                if ar {
                    branch = branch.reversed().unwrap();
                }
                if br {
                    rational = rational.reversed().unwrap();
                }
                for (a, b) in [(&branch, &rational), (&rational, &branch)] {
                    let topology = a.intersection_topology(b).unwrap();
                    assert!(topology.result().contacts().is_empty());
                    assert_eq!(topology.result().overlaps().len(), 1);
                    let overlap = &topology.result().overlaps()[0];
                    assert_eq!(
                        overlap.orientation(),
                        if ar ^ br {
                            hypercurve::CurveOverlapOrientation2::Reversed
                        } else {
                            hypercurve::CurveOverlapOrientation2::Same
                        }
                    );
                    for (s, t) in [
                        (
                            overlap.first_range().start(),
                            overlap.second_range().start(),
                        ),
                        (overlap.first_range().end(), overlap.second_range().end()),
                    ] {
                        let point = a.point_at(s).unwrap();
                        on(&point, equation.clone());
                        assert!(point.coincides_with(&b.point_at(t).unwrap()).unwrap());
                    }
                }
            }
        }
    }
}

/// Transport a selected abscissa through the graph’s sole span and require a typed error for span one.
#[test]
fn polynomial_overlap_parameters_use_original_source_chart() {
    let set = curves(quintic());
    let branch = &set.curves()[0];
    let roots = hypercurve::BezierParameterPolynomial::try_new_power_basis(
        [-5, 5, 1, 0, 0, 1].into_iter().map(Real::from).collect(),
    )
    .unwrap()
    .isolate_unit_interval_roots()
    .unwrap();
    let source = Curve2::try_from(QuadraticBezier2::new(
        Point2::from_values(0, 0),
        Point2::new(0.into(), q(-1, 2)),
        Point2::from_values(1, -1),
    ))
    .unwrap();
    let point = source.point_at(&roots[0].clone().into()).unwrap();
    let x = point
        .affine_form(1.into(), 0.into(), 0.into())
        .parameter()
        .unwrap();
    assert!(x.as_bezier_parameter().is_none());
    let mapped = branch.parameter_from_span(0, &x).unwrap();
    assert_eq!(mapped.compare(&x).unwrap(), Ordering::Equal);
    assert!(
        branch
            .point_at(&mapped)
            .unwrap()
            .coincides_with(&point)
            .unwrap()
    );
    assert!(matches!(
        branch.parameter_from_span(1, &x),
        Err(hypercurve::ExactCurveError::Invalid { .. })
    ));
}

/// Consume the exact contact of (t⁷,−t) with the quintic, retaining its degree-seven root relation.
#[test]
fn polynomial_rational_sections_keep_degree_seven_source_relations() {
    // C(t)=(t^7,-t); the contact parameter solves t^7+t^5+5t-5=0.
    let source = Curve2::try_from(
        hypercurve::RationalBezier2::try_new(
            (0..=7)
                .map(|i| Point2::new(if i == 7 { Real::one() } else { Real::zero() }, q(-i, 7)))
                .collect(),
            vec![Real::one(); 8],
        )
        .unwrap(),
    )
    .unwrap();
    let set = curves(quintic());
    finite_contact(
        &set.curves()[0],
        &source,
        &polynomial(&[&[0, 0, 0, 0, 0, 0, 0, 1], &[1]]),
    );
}

/// Exhaust a zero budget, retry the same intersection, then recut its pieces and verify certified point replay.
#[test]
fn polynomial_rational_sections_retry_and_replay() {
    let (a, b, point) = {
        let set = curves(quintic());
        let source = Curve2::try_from(QuadraticBezier2::new(
            Point2::from_values(0, 0),
            Point2::new(0.into(), q(-1, 2)),
            Point2::from_values(1, -1),
        ))
        .unwrap();
        let denied = hypersolve::work_budget::with_budget(
            hypersolve::work_budget::WorkBudget::ZERO,
            || {
                assert!(
                    matches!(set.curves()[0].intersect_curve(&source),Err(hypercurve::ExactCurveError::Blocked(blocker)) if blocker.reason()==hypercurve::UncertaintyReason::BudgetExhausted)
                );
            },
        );
        let reached = denied.result.unwrap_err();
        assert_eq!((reached.limit(), reached.used()), (0, 0));
        assert!(reached.requested() > 0);
        let retry = hypersolve::work_budget::with_budget(
            hypersolve::work_budget::WorkBudget {
                refinements: 100_000,
                promotions: 100_000,
            },
            || set.curves()[0].intersection_topology(&source),
        );
        let topology = retry.result.unwrap().unwrap();
        assert_eq!(topology.result().contacts().len(), 1);
        (
            topology.first()[0].clone(),
            topology.second()[0].clone(),
            topology.result().contacts()[0].point().clone(),
        )
    };
    let replay = point.definition().unwrap().into_point().unwrap();
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
        hypercurve::PredicatePolicy::STRICT,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            let next = a.intersection_topology(&b).unwrap();
            assert_eq!(next.result().contacts().len(), 1);
            assert_eq!((next.first().len(), next.second().len()), (1, 1));
            let hit = &next.result().contacts()[0];
            on(hit.point(), quintic());
            on(hit.point(), polynomial(&[&[0, 0, 1], &[-1]]));
            assert!(hit.point().coincides_with(&replay).unwrap());
        });
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
        outcome.certified().unwrap();
    }
}

/// Clip twice at a selected algebraic abscissa, compare corresponding points, and reintersect under both policies.
#[test]
fn rational_overlaps_keep_selected_trims_across_policies() {
    let roots = hypercurve::BezierParameterPolynomial::try_new_power_basis(
        [-5, 5, 1, 0, 0, 1].into_iter().map(Real::from).collect(),
    )
    .unwrap()
    .isolate_unit_interval_roots()
    .unwrap();
    let source = Curve2::try_from(QuadraticBezier2::new(
        Point2::from_values(0, 0),
        Point2::new(0.into(), q(-1, 2)),
        Point2::from_values(1, -1),
    ))
    .unwrap();
    let selected = source
        .point_at(&roots[0].clone().into())
        .unwrap()
        .affine_form(1.into(), 0.into(), 0.into())
        .parameter()
        .unwrap();
    assert!(selected.as_bezier_parameter().is_none());
    let equation = polynomial(&[&[0, 1], &[], &[-1]]);
    let set = curves(equation.clone());
    let rational = Curve2::try_from(QuadraticBezier2::new(
        Point2::from_values(-1, 1),
        Point2::from_values(0, -1),
        Point2::from_values(1, 1),
    ))
    .unwrap();
    let overlap = set.curves()[0]
        .intersect_curve(&rational)
        .unwrap()
        .overlaps()[0]
        .clone();
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
        hypercurve::PredicatePolicy::STRICT,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            let clipped = overlap
                .restrict(
                    [selected.clone(), q(3, 4).into()],
                    [Real::zero().into(), Real::one().into()],
                )
                .unwrap()
                .unwrap();
            assert_eq!(
                clipped.first_range().start().compare(&selected).unwrap(),
                Ordering::Equal
            );
            let again = clipped
                .restrict(
                    [Real::from(-1).into(), Real::one().into()],
                    [Real::zero().into(), Real::one().into()],
                )
                .unwrap()
                .unwrap();
            assert_eq!(
                again.first_range().start().compare(&selected).unwrap(),
                Ordering::Equal
            );
            assert_eq!(
                again.first_range().end().compare(&q(3, 4).into()).unwrap(),
                Ordering::Equal
            );
            for (s, t) in [
                (again.first_range().start(), again.second_range().start()),
                (again.first_range().end(), again.second_range().end()),
            ] {
                let point = set.curves()[0].point_at(s).unwrap();
                on(&point, equation.clone());
                assert!(
                    point
                        .coincides_with(&rational.point_at(t).unwrap())
                        .unwrap()
                );
            }
            let a = set.curves()[0]
                .restrict_source(ascending(
                    again.first_range().start().clone(),
                    again.first_range().end().clone(),
                ))
                .unwrap();
            let b = rational
                .restrict_source(ascending(
                    again.second_range().start().clone(),
                    again.second_range().end().clone(),
                ))
                .unwrap();
            let next = a.intersection_topology(&b).unwrap();
            assert_eq!(next.result().overlaps().len(), 1);
            assert_eq!((next.first().len(), next.second().len()), (1, 1));
        });
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
        outcome.certified().unwrap();
    }
}

/// Replay and reintersect the exact quintic contact with (t³⁷,−t), exercising a source degree above 32.
#[test]
fn polynomial_rational_sections_keep_degree_thirty_seven_source_relations() {
    // C(t)=(t^37,-t), retaining the base selection t^37+t^5+5t-5=0.
    let source = Curve2::try_from(
        hypercurve::RationalBezier2::try_new(
            (0..=37)
                .map(|i| Point2::new(if i == 37 { Real::one() } else { Real::zero() }, q(-i, 37)))
                .collect(),
            vec![Real::one(); 38],
        )
        .unwrap(),
    )
    .unwrap();
    let set = curves(quintic());
    let mut y = vec![Real::zero(); 38];
    y[37] = Real::one();
    finite_contact(
        &set.curves()[0],
        &source,
        &BivariatePolynomial::new(vec![y, vec![Real::one()]]),
    );
}

/// The point (0,1) lies on the upper semicircle alone. Its whole
/// nonunit spline span pairs with x = 0 even after a proper trim.
#[test]
fn constant_rational_span_selects_one_graph_fiber() {
    use hypercurve::CurveParameterSet2::{Range, Single};
    let set = curves(circle_equation());
    let [lower, upper] = set.curves() else {
        panic!("expected two semicircles")
    };
    let point = Point2::from_values(0, 1);
    let spline = Curve2::try_nurbs(
        1,
        vec![point.clone(); 2],
        vec![1.into(), 3.into()],
        [2, 2, 8, 8].map(Real::from).to_vec(),
    )
    .unwrap();
    let trim = spline
        .restrict_source(
            CurveParameterRange2::try_new(Real::from(3).into(), Real::from(6).into()).unwrap(),
        )
        .unwrap();
    let expected = CurvePoint2::from(point);
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        hypercurve::evaluate_under(policy, || {
            for (source, lo, hi) in [(&spline, 2, 8), (&trim, 3, 6)] {
                for (branch, count) in [(lower, 0), (upper, 1)] {
                    for (a, b, first) in [(branch, source, true), (source, branch, false)] {
                        let result = a.intersect_curve(b).unwrap();
                        assert!(
                            result.is_complete()
                                && result.contacts().is_empty()
                                && result.overlaps().is_empty()
                        );
                        assert_eq!(result.parameter_components().len(), count);
                        if count == 0 {
                            continue;
                        }
                        let part = &result.parameter_components()[0];
                        assert!(part.point().coincides_with(&expected).unwrap());
                        let (Single(x), Range(range), index) = (if first {
                            (
                                part.first_parameters(),
                                part.second_parameters(),
                                part.second_span_index(),
                            )
                        } else {
                            (
                                part.second_parameters(),
                                part.first_parameters(),
                                part.first_span_index(),
                            )
                        }) else {
                            panic!("one graph visit paired with one span")
                        };
                        assert_eq!(x.compare(&Real::zero().into()).unwrap(), Ordering::Equal);
                        assert!(
                            branch
                                .point_at(x)
                                .unwrap()
                                .coincides_with(&expected)
                                .unwrap()
                        );
                        for (end, value) in [(range.start(), lo), (range.end(), hi)] {
                            let t = source.parameter_from_span(index, end).unwrap();
                            assert_eq!(
                                t.compare(&Real::from(value).into()).unwrap(),
                                Ordering::Equal
                            );
                            assert!(
                                source
                                    .point_at(&t)
                                    .unwrap()
                                    .coincides_with(&expected)
                                    .unwrap()
                            );
                        }
                    }
                }
            }
        })
        .certified()
        .unwrap();
    }
}

/// (0,W,W) with W = 2t−1 represents (0,1) away from the original
/// denominator zero. Only a trim excluding it can be a closed fiber.
#[test]
fn constant_graph_fiber_preserves_the_original_pole() {
    let source = Curve2::try_from(
        hypercurve::RationalBezier2::from_homogeneous_controls(
            [-1, 0, 1]
                .map(|w| hypercurve::HomogeneousControl2::new(0.into(), w.into(), w.into()))
                .to_vec(),
        )
        .unwrap(),
    )
    .unwrap();
    let set = curves(circle_equation());
    let branch = &set.curves()[1];
    assert!(
        matches!(source.intersect_curve(branch), Err(hypercurve::ExactCurveError::Blocked(blocker))
            if blocker.reason() == hypercurve::UncertaintyReason::Boundary)
    );
    let finite = source
        .restrict_source(
            CurveParameterRange2::try_new(Real::zero().into(), q(1, 4).into()).unwrap(),
        )
        .unwrap();
    let result = finite.intersect_curve(branch).unwrap();
    assert!(result.is_complete());
    assert_eq!(result.parameter_components().len(), 1);
}
