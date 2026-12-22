//! Protect rational curve and tensor operations against refused control storage.

use super::*;

/// Degree-two representation of (x, 2x, -x) with x = 6t/(1+t).
/// The spline uses u = 2 + 4t and the Bézier uses t directly.
fn profile(spline: bool) -> Curve3 {
    let points = [0, 2, 3].map(|x| p(x, 2 * x, -x)).into();
    let weights = [2, 3, 4].map(r).into();
    if spline {
        Curve3::nurbs(2, points, weights, [2, 2, 2, 6, 6, 6].map(r).into()).unwrap()
    } else {
        Curve3::rational_bezier(points, weights).unwrap()
    }
}

/// A failed first evaluation leaves no row to reuse. Once published,
/// the same row survives a scratch failure and serves an exact retry.
#[test]
fn control_storage_publication() {
    for spline in [false, true] {
        let curve = profile(spline);
        let cache = match &curve.data.geometry {
            CurveGeometry3::RationalBezier(c) => &c.homogeneous_controls,
            CurveGeometry3::Nurbs(c) => &c.homogeneous_controls,
            _ => unreachable!(),
        };
        let mid = Parameter::from_real(if spline { r(4) } else { q(1, 2) });
        let run = || curve.point_at(&mid);
        exhausted::<HomogeneousPoint3, _>(0, run);
        assert!(cache.get().is_none());
        assert_eq!(run().unwrap().try_coordinates(), Some(&p(2, 4, -2)));
        let row = cache.get().unwrap();
        exhausted::<HomogeneousPoint3, _>(0, run);
        assert_eq!(run().unwrap().try_coordinates(), Some(&p(2, 4, -2)));
        assert!(std::ptr::eq(row, cache.get().unwrap()));
    }
}

/// The quotient's third derivative is 36/(1+t)^4 even though both
/// homogeneous polynomials have degree at most two. Changing to u
/// scales that derivative by 1/64.
#[test]
fn control_storage_derivative() {
    for spline in [false, true] {
        let curve = profile(spline);
        let mid = Parameter::from_real(if spline { r(4) } else { q(1, 2) });
        curve.point_at(&mid).unwrap();
        let run = || curve.derivative_at(&mid, 3);
        if spline {
            exhausted::<Vec<HomogeneousPoint3>, _>(0, run);
        }
        for i in 0..if spline { 6 } else { 3 } {
            exhausted::<HomogeneousPoint3, _>(i, run);
        }
        exhausted::<Vector3, _>(0, run);
        let n = if spline { 1 } else { 64 };
        assert_eq!(
            run().unwrap().try_coordinates().unwrap().0,
            [q(n, 9), q(2 * n, 9), q(-n, 9)]
        );
    }
}

/// Check the two exact control polygons, weights and clamping after a
/// midpoint cut. Re-evaluate each half at its own midpoint to recover
/// the parent at t=1/4 and t=3/4.
#[test]
fn control_storage_curve_split() {
    for spline in [false, true] {
        let curve = profile(spline);
        let cut = if spline { r(4) } else { q(1, 2) };
        let run = || curve.split_at(&cut);
        exhausted::<HomogeneousPoint3, _>(0, run);
        curve.evaluate_real(&cut).unwrap();
        for i in 0..if spline { 4 } else { 3 } {
            exhausted::<HomogeneousPoint3, _>(i, run);
        }
        for i in 0..if spline { 6 } else { 2 } {
            exhausted::<Real, _>(i, run);
        }
        for i in 0..2 {
            exhausted::<Point3, _>(i, run);
        }
        let (left, right) = run().unwrap();
        assert_points_equal(&left.end().unwrap(), &p(2, 4, -2));
        assert_points_equal(&right.start().unwrap(), &p(2, 4, -2));
        for (piece, start, x, expected) in [
            (left, 2, [r(0), q(6, 5), r(2)], [r(2), q(5, 2), r(3)]),
            (right, 4, [r(2), q(18, 7), r(3)], [r(3), q(7, 2), r(4)]),
        ] {
            let (points, weights) = if spline {
                let net = piece.nurbs_geometry().unwrap();
                assert_eq!(net.degree, 2);
                let end = start + 2;
                assert_eq!(net.knots, [start, start, start, end, end, end].map(r));
                (net.control_points, net.weights)
            } else {
                let net = piece.rational_bezier_geometry().unwrap();
                (net.control_points, net.weights)
            };
            let middle = x[1].clone();
            let lift = |x: Real| Point3::new(x.clone(), r(2) * &x, -x);
            assert_eq!(weights, expected);
            assert_eq!(points, x.map(lift));
            let parameter = if spline { r(start + 1) } else { q(1, 2) };
            assert_points_equal(&piece.evaluate_real(&parameter).unwrap(), &lift(middle));
        }
    }
}

/// Product patch with x = 6t/(1+t), y = 2s and z = xy. For NURBS
/// use the affine charts u = 2 + 4t and v = -3 + 8s.
fn patch(spline: bool) -> (Surface, Point2) {
    let points = [0, 2]
        .map(|v| [0, 2, 3].map(|x| p(x, v, x * v)).into())
        .into();
    let weights = vec![[2, 3, 4].map(r).to_vec(); 2];
    if spline {
        (
            Surface::nurbs(
                2,
                1,
                points,
                weights,
                [2, 2, 2, 6, 6, 6].map(r).into(),
                [-3, -3, 5, 5].map(r).into(),
            )
            .unwrap(),
            Point2::new(r(4), r(1)),
        )
    } else {
        (
            Surface::rational_bezier(points, weights).unwrap(),
            Point2::new(q(1, 2), q(1, 2)),
        )
    }
}

/// Deny both columns and the per-axis reduction buffers. At the midpoint
/// the chain rule gives z_u = x_u and z_v = 2 y_v in either chart.
#[test]
fn control_storage_partials() {
    for spline in [false, true] {
        let (surface, mid) = patch(spline);
        let uv = retained_uv(&mid);
        assert_eq!(
            surface.point_at(&uv).unwrap().try_coordinates(),
            Some(&p(2, 1, 2))
        );
        let run = || surface.partials_at(&uv);
        for i in 0..if spline { 20 } else { 5 } {
            exhausted::<HomogeneousPoint3, _>(i, run);
        }
        if spline {
            for i in 0..4 {
                exhausted::<Vec<HomogeneousPoint3>, _>(i, run);
            }
        }
        let partials = run().unwrap();
        let dx = if spline { q(2, 3) } else { q(8, 3) };
        let dy = if spline { q(1, 4) } else { r(2) };
        assert_eq!(
            partials.u().try_coordinates().unwrap().0,
            [dx.clone(), r(0), dx]
        );
        assert_eq!(
            partials.v().try_coordinates().unwrap().0,
            [r(0), dy.clone(), r(2) * dy]
        );
    }
}

/// Refuse the row and column splits, both transpositions, inserted knots
/// and the affine grids of both children. Check both seam traces at their
/// midpoint and at a corner to detect swapped or reversed axes.
#[test]
fn control_storage_patch_split() {
    for spline in [false, true] {
        let (surface, mid) = patch(spline);
        surface.evaluate_real(&mid).unwrap();
        for u in [false, true] {
            let run = || {
                if u {
                    surface.split_u_at(&mid.x)
                } else {
                    surface.split_v_at(&mid.y)
                }
            };
            for i in 0..if u { 2 } else { 5 } {
                exhausted::<Vec<HomogeneousPoint3>, _>(i, run);
            }
            let rows = match (spline, u) {
                (true, true) => 8,
                (false, true) => 6,
                (_, false) => 16,
            };
            for i in 0..rows {
                exhausted::<HomogeneousPoint3, _>(i, run);
            }
            for i in 0..2 {
                exhausted::<Vec<Point3>, _>(i, run);
                exhausted::<Vec<Real>, _>(i, run);
            }
            for i in 0..4 {
                exhausted::<Point3, _>(i, run);
            }
            let factors = match (spline, u) {
                (true, true) => 14,
                (true, false) => 15,
                (false, _) => 4,
            };
            for i in 0..factors {
                exhausted::<Real, _>(i, run);
            }
            let (low, high) = run().unwrap();
            for (piece, edge) in [(low, 1), (high, 0)] {
                let mut uv = mid.clone();
                if u {
                    if !spline {
                        uv.x = r(edge);
                    }
                } else if !spline {
                    uv.y = r(edge);
                }
                assert_points_equal(&piece.evaluate_real(&uv).unwrap(), &p(2, 1, 2));
                if u {
                    uv.y = if spline { r(5) } else { r(1) };
                    assert_points_equal(&piece.evaluate_real(&uv).unwrap(), &p(2, 2, 4));
                } else {
                    uv.x = if spline { r(6) } else { r(1) };
                    assert_points_equal(&piece.evaluate_real(&uv).unwrap(), &p(3, 1, 3));
                }
            }
        }
    }
}

/// Each quadratic span has unit weights. Inserting the simple interior
/// knot gives shared x=3, with the original [2,4] and [4,6] charts.
/// A refusal while decomposing must stay distinct from an absent family.
#[test]
fn control_storage_spans() {
    let curve = Curve3::nurbs(
        2,
        [0, 2, 4, 6].map(|x| p(x, 0, 0)).into(),
        vec![r(1); 4],
        [2, 2, 2, 4, 6, 6, 6].map(r).into(),
    )
    .unwrap();
    let run = || rational_span::spans(&curve);
    exhausted::<HomogeneousPoint3, _>(0, run);
    exhausted::<Real, _>(0, run);
    exhausted::<(Curve3, ParameterDomain), _>(0, run);
    exhausted::<rational_span::Span, _>(0, run);
    let spans = run().unwrap().unwrap();
    assert_eq!(spans.len(), 2);
    for (span, start, xs) in [(&spans[0], 2, [0, 2, 3]), (&spans[1], 4, [3, 4, 6])] {
        let global = span.global(q(1, 2).into()).unwrap();
        assert_eq!(global.try_real(), Some(&r(start + 1)));
        assert_eq!(span.controls.len(), 3);
        for (control, x) in span.controls.iter().zip(xs) {
            assert_eq!(control.w, r(1));
            assert_eq!(control.project().unwrap(), p(x, 0, 0));
        }
    }
}

/// Freeze comparison counts across both policies and cache states.
/// The count includes native interval validation and both rebuilt children.
#[cfg(feature = "dispatch-trace")]
#[test]
fn control_storage_dispatch() {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        hypercurve::evaluate_under(policy, || {
            for spline in [false, true] {
                let counts = if spline {
                    [6, 6, 47, 12, 12, 83, 77]
                } else {
                    [2, 2, 15, 4, 4, 15, 15]
                };
                for (operation, count) in counts.into_iter().enumerate() {
                    let curve = profile(spline);
                    let (surface, mid) = patch(spline);
                    let uv = retained_uv(&mid);
                    let t = Parameter::from_real(mid.x.clone());
                    for _ in 0..2 {
                        dispatch_trace::reset();
                        dispatch_trace::with_recording(|| match operation {
                            0 => drop(curve.point_at(&t).unwrap()),
                            1 => drop(curve.derivative_at(&t, 3).unwrap()),
                            2 => drop(curve.split_at(&mid.x).unwrap()),
                            3 => drop(surface.point_at(&uv).unwrap()),
                            4 => drop(surface.partials_at(&uv).unwrap()),
                            5 => drop(surface.split_u_at(&mid.x).unwrap()),
                            _ => drop(surface.split_v_at(&mid.y).unwrap()),
                        });
                        let trace = dispatch_trace::take_trace();
                        assert_eq!(
                            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                            count,
                            "{policy:?} spline={spline} operation={operation}"
                        );
                    }
                }
            }
        })
        .certified()
        .unwrap();
    }
}
