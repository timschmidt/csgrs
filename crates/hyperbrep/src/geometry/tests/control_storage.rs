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
        let mid = Parameter::from(if spline { r(4) } else { q(1, 2) });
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
        let mid = Parameter::from(if spline { r(4) } else { q(1, 2) });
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
/// knot gives shared x=3, with the original `[2,4]` and `[4,6]` charts.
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
                    let t = Parameter::from(mid.x.clone());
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

/// A vertical chord meets the weighted profile at (2,4,-2), two
/// thirds along the chord. Refusal of either planar image must not
/// turn that exact visit into an empty or unsupported intersection.
#[test]
fn control_storage_line_projection() {
    let line = Curve3::line(p(2, 0, -2), p(2, 6, -2)).unwrap();
    for spline in [false, true] {
        let curve = profile(spline);
        let mid = Parameter::from(if spline { r(4) } else { q(1, 2) });
        let along = Parameter::from(q(2, 3));
        for (a, b, t, s) in [(&line, &curve, &along, &mid), (&curve, &line, &mid, &along)] {
            let run = || a.intersect_curve(b);
            for i in 0..2 {
                exhausted::<CurvePoint2, _>(i, run);
            }
            for i in 0..if spline { 5 } else { 3 } {
                exhausted::<Real, _>(i, run);
            }
            exhausted::<CurveCurvePoint, _>(0, run);
            let CurveCurveIntersection::Points(points) = run().unwrap() else {
                panic!("missing crossing")
            };
            assert_eq!(points.len(), 1);
            assert_eq!(points[0].first.compare(t).unwrap(), Ordering::Equal);
            assert_eq!(points[0].second.compare(s).unwrap(), Ordering::Equal);
            assert!(points[0].point.coincides_with(&p(2, 4, -2).into()).unwrap());
        }
    }
}

/// In the skew basis (1,0,0), (1,2,-1) the profile has planar
/// coordinates (0,x). Lifting in either traversal keeps every weight.
/// A negative affine map sends spline knots `[2,6]` to `[3,11]` and
/// reverses the two endpoints. Bézier children keep the unit chart.
#[test]
fn control_storage_plane_round_trip() {
    let origin = Point3::origin();
    let u = Vector3::x();
    let v = Vector3::from_xyz(r(1), r(2), r(-1));
    for spline in [false, true] {
        let source = profile(spline);
        let net = spline::rational_net(&source).unwrap();
        let authored = if spline {
            source.nurbs_geometry().unwrap().control_points
        } else {
            source.rational_bezier_geometry().unwrap().control_points
        };
        assert!(std::ptr::eq(net.controls, authored));
        let project = || project_curve_to_plane_frame(&source, &origin, &u, &v);
        exhausted::<CurvePoint2, _>(0, project);
        for i in 0..=usize::from(spline) {
            exhausted::<Real, _>(i, project);
        }
        let planar = project().unwrap().unwrap();
        let points = match planar.geometry().unwrap() {
            CurveGeometry2::RationalBezier(b) if !spline => {
                b.affine_control_points().unwrap().unwrap()
            }
            CurveGeometry2::Nurbs(n) if spline => n.affine_control_points().unwrap().unwrap(),
            _ => panic!("unexpected projected family"),
        };
        assert_eq!(points, [0, 2, 3].map(|x| CurvePoint2::new(r(0), r(x))));
        for reverse in [false, true] {
            let lift = || {
                if reverse {
                    lift_curve_from_plane_frame_with_affine_parameter(
                        &planar,
                        &origin,
                        &u,
                        &v,
                        &r(-2),
                        &r(15),
                    )
                } else {
                    lift_curve_from_plane_frame(&planar, &origin, &u, &v)
                }
            };
            exhausted::<Point3, _>(0, lift);
            for i in 0..=usize::from(spline) {
                exhausted::<Real, _>(i, lift);
            }
            let restored = lift().unwrap().unwrap();
            let (controls, weights, t) = if spline {
                let n = restored.nurbs_geometry().unwrap();
                let knots = if reverse {
                    [3, 3, 3, 11, 11, 11]
                } else {
                    [2, 2, 2, 6, 6, 6]
                };
                assert_eq!(n.knots, knots.map(r));
                assert_eq!(n.degree, 2);
                (
                    n.control_points,
                    n.weights,
                    if reverse { r(7) } else { r(4) },
                )
            } else {
                let b = restored.rational_bezier_geometry().unwrap();
                (b.control_points, b.weights, q(1, 2))
            };
            let xs = if reverse { [3, 2, 0] } else { [0, 2, 3] };
            let ws = if reverse { [4, 3, 2] } else { [2, 3, 4] };
            assert_eq!(controls, xs.map(|x| p(x, 2 * x, -x)));
            assert_eq!(weights, ws.map(r));
            assert_points_equal(&restored.evaluate_real(&t).unwrap(), &p(2, 4, -2));
        }
    }
}

/// Only the edge-validation lift admits the dedicated quadratic
/// variant. Validate scale first and reverse all three weights with
/// their controls, including the two unequal endpoint weights.
#[test]
fn control_storage_quadratic_lift() {
    let curve = Curve2::try_from(
        hypercurve::RationalQuadraticBezier2::try_new(
            CurvePoint2::from_values(0, 0),
            CurvePoint2::from_values(1, 2),
            CurvePoint2::from_values(3, 0),
            r(2),
            r(3),
            r(4),
        )
        .unwrap(),
    )
    .unwrap();
    let origin = Point3::origin();
    let (u, v) = (Vector3::x(), Vector3::y());
    assert!(
        lift_curve_from_plane_frame(&curve, &origin, &u, &v)
            .unwrap()
            .is_none()
    );
    let lift = |scale| {
        lift_curve_from_plane_frame_with_affine_parameter(&curve, &origin, &u, &v, &r(scale), &r(1))
    };
    assert_eq!(lift(0).unwrap_err(), GeometryError::InvalidParameterDomain);
    exhausted::<Point3, _>(0, || lift(-1));
    exhausted::<Real, _>(0, || lift(-1));
    let lifted = lift(-1).unwrap().unwrap();
    let net = lifted.rational_bezier_geometry().unwrap();
    assert_eq!(net.control_points, [p(3, 0, 0), p(1, 2, 0), p(0, 0, 0)]);
    assert_eq!(net.weights, [4, 3, 2].map(r));
}

/// Positive radii in one axial half-plane give an unambiguous meridian chart.
fn meridian_profile() -> Curve3 {
    Curve3::rational_bezier(
        vec![p(2, 0, 1), p(3, 0, 3), p(4, 0, 4)],
        vec![r(1), r(2), r(3)],
    )
    .unwrap()
}

/// A shared positive radial half-plane gives the original radius and
/// height chart. Refusing its temporary radial vectors is a resource
/// failure even though no result has yet been projected.
#[test]
fn control_storage_meridian() {
    let profile = meridian_profile();
    let origin = Point3::origin();
    let axis = Vector3::z();
    let surface = Surface::revolution(profile, origin.clone(), axis.clone()).unwrap();
    let SurfaceGeometry::Revolution(surface) = &surface.data.geometry else {
        unreachable!()
    };
    let run = || project_revolution_meridian(surface, &origin, &axis);
    exhausted::<Vector3, _>(0, run);
    exhausted::<CurvePoint2, _>(0, run);
    exhausted::<Real, _>(0, run);
    let projected = run().unwrap();
    assert_eq!(projected.radial_direction, Vector3::x());
    let Some(CurveGeometry2::RationalBezier(net)) = projected.curve.geometry() else {
        panic!()
    };
    assert_eq!(
        net.affine_control_points().unwrap().unwrap(),
        [(2, 1), (3, 3), (4, 4)].map(|(x, y)| CurvePoint2::new(r(x), r(y)))
    );
    assert!(net.weights().eq(&[1, 2, 3].map(r)));
}

/// The linear net crosses at 2/3. The coplanar quadratic reaches
/// the same contact only at its end, since y - 2x = -4(1-t)².
fn crossing_net(quadratic: bool) -> Curve3 {
    if quadratic {
        Curve3::rational_bezier(vec![p(2, 0, -2), p(3, 6, -3), p(2, 4, -2)], vec![r(1); 3])
    } else {
        Curve3::rational_bezier(vec![p(2, 0, -2), p(2, 6, -2)], vec![r(1); 2])
    }
    .unwrap()
}

/// Refusing either operand image or the retained contact aborts
/// the pair operation. Retry must recover both exact parameters.
#[test]
fn control_storage_pair_projection() {
    for spline in [false, true] {
        let curve = profile(spline);
        let mid = Parameter::from(if spline { r(4) } else { q(1, 2) });
        for quadratic in [false, true] {
            let other = crossing_net(quadratic);
            let along = Parameter::from(if quadratic { r(1) } else { q(2, 3) });
            for (a, b, t, s) in [
                (&other, &curve, &along, &mid),
                (&curve, &other, &mid, &along),
            ] {
                let run = || a.intersect_curve(b);
                for i in 0..2 {
                    exhausted::<CurvePoint2, _>(i, run);
                }
                exhausted::<CurveCurvePoint, _>(0, run);
                let CurveCurveIntersection::Points(points) = run().unwrap() else {
                    panic!("missing contact")
                };
                assert_eq!(points.len(), 1);
                assert_eq!(points[0].first.compare(t).unwrap(), Ordering::Equal);
                assert_eq!(points[0].second.compare(s).unwrap(), Ordering::Equal);
                assert!(points[0].point.coincides_with(&p(2, 4, -2).into()).unwrap());
            }
        }
    }
}

/// Freeze rational comparisons for both line projections, collinearity,
/// the spatial and planar net pairs and a skew miss. Plane selection
/// depends on operand order for the curved pair.
#[cfg(feature = "dispatch-trace")]
#[test]
fn control_storage_projection_dispatch() {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        hypercurve::evaluate_under(policy, || {
            for spline in [false, true] {
                let curve = profile(spline);
                let extra = if spline { 4 } else { 0 };
                for (case, (other, counts)) in [
                    (
                        Curve3::line(p(2, 0, -2), p(2, 6, -2)).unwrap(),
                        [21 + extra; 2],
                    ),
                    (
                        Curve3::line(p(0, 5, -2), p(4, 3, -2)).unwrap(),
                        [22 + extra; 2],
                    ),
                    (Curve3::line(p(0, 0, 0), p(4, 8, -4)).unwrap(), [7; 2]),
                    (crossing_net(false), [39 + extra; 2]),
                    (crossing_net(true), [29, 30 + extra]),
                    (Curve3::line(p(2, 0, -1), p(2, 6, -1)).unwrap(), [6; 2]),
                ]
                .into_iter()
                .enumerate()
                {
                    for (a, b, count) in [(&other, &curve, counts[0]), (&curve, &other, counts[1])]
                    {
                        for _ in 0..2 {
                            dispatch_trace::reset();
                            let result = dispatch_trace::with_recording(|| a.intersect_curve(b));
                            let trace = dispatch_trace::take_trace();
                            assert_eq!(
                                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                                count,
                                "{policy:?} spline={spline} case={case}"
                            );
                            match case {
                                2 => assert!(matches!(
                                    result,
                                    Err(GeometryError::UnsupportedIntersection)
                                )),
                                5 => assert!(matches!(result, Ok(CurveCurveIntersection::None))),
                                _ => {
                                    let CurveCurveIntersection::Points(points) = result.unwrap()
                                    else {
                                        panic!("missing contact")
                                    };
                                    assert_eq!(points.len(), 1);
                                }
                            }
                        }
                    }
                }
            }
        })
        .certified()
        .unwrap();
    }
}

/// Count frame products and validation decisions for both traversals.
/// Supplying the affine chart adds exactly one scale comparison.
#[cfg(feature = "dispatch-trace")]
#[test]
fn control_storage_chart_dispatch() {
    /// Repeat the same request to cover reuse of a planar affine row.
    fn check<T>(dots: u64, comparisons: u64, run: impl Fn() -> T) {
        use hyperreal::dispatch_trace;
        for _ in 0..2 {
            dispatch_trace::reset();
            drop(dispatch_trace::with_recording(&run));
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count("hyperlattice_vector", "method", "dot3"),
                dots
            );
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                comparisons
            );
        }
    }

    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        hypercurve::evaluate_under(policy, || {
            let origin = Point3::origin();
            let u = Vector3::x();
            let v = Vector3::from_xyz(r(1), r(2), r(-1));
            let axis = Vector3::z();
            let surface =
                Surface::revolution(meridian_profile(), origin.clone(), axis.clone()).unwrap();
            let SurfaceGeometry::Revolution(surface) = &surface.data.geometry else {
                unreachable!()
            };
            check(21, 7, || {
                project_revolution_meridian(surface, &origin, &axis).unwrap()
            });
            for (spline, comparisons) in [(false, 6), (true, 13)] {
                let source = profile(spline);
                let project = || {
                    project_curve_to_plane_frame(&source, &origin, &u, &v)
                        .unwrap()
                        .unwrap()
                };
                check(15, 0, project);
                let planar = project();
                check(0, comparisons, || {
                    lift_curve_from_plane_frame(&planar, &origin, &u, &v)
                        .unwrap()
                        .unwrap()
                });
                for scale in [-2, 2] {
                    check(0, comparisons + 1, || {
                        lift_curve_from_plane_frame_with_affine_parameter(
                            &planar,
                            &origin,
                            &u,
                            &v,
                            &r(scale),
                            &r(15),
                        )
                        .unwrap()
                        .unwrap()
                    });
                }
            }
        })
        .certified()
        .unwrap();
    }
}

/// At the middle u and the selected t³=1/2 the weighted patch gives
/// (2,2t,4t). Transport t into the authored spline chart without
/// materializing its root as an independent coordinate.
fn selected_patch(spline: bool) -> (Surface, hypercurve::CurvePoint2) {
    let (surface, mid) = patch(spline);
    let (scale, shift) = if spline { (8, -3) } else { (1, 0) };
    let uv = selected_pcurves::selected()
        .affine_point(r(0), mid.x, r(scale), r(shift))
        .unwrap();
    assert!(uv.coordinates().is_none());
    (surface, uv)
}

/// Refuse the homogeneous weight guard and the two charts' W²
/// copies. Retry must retain the selected point and both partials
/// in the original parameter units.
#[test]
fn selected_patch_storage_retry() {
    for spline in [false, true] {
        let (surface, uv) = selected_patch(spline);
        let point = || surface.point_at(&uv);
        let partials = || surface.partials_at(&uv);
        // Six tensor basis products supply X, Y, Z copies and W by move.
        // Bézier conversion uses one row table and four component grids.
        let before_guard = if spline { 18 } else { 5 };
        if spline {
            for skip in [0, 17] {
                exhausted::<Vec<Real>, _>(skip, point);
            }
        }
        exhausted::<Vec<Real>, _>(before_guard, point);
        let image = point().unwrap();
        assert_eq!(image.surface_source().unwrap().1, &uv);
        assert_eq!(
            image.compare_linear_form(&Vector3::x(), &r(2)),
            Ok(Ordering::Equal)
        );
        assert_eq!(
            image.compare_linear_form(&Vector3::new([r(0), r(-2), r(1)]), &r(0)),
            Ok(Ordering::Equal)
        );
        for skip in 1..=4 {
            exhausted::<Vec<Real>, _>(before_guard + skip, partials);
        }
        let result = partials().unwrap();
        let (dx, dy) = if spline {
            (q(2, 3), q(1, 4))
        } else {
            (q(8, 3), r(2))
        };
        assert_eq!(
            result.u().compare_coordinate(Axis::X, &dx),
            Ok(Ordering::Equal)
        );
        assert_eq!(
            result.v().compare_coordinate(Axis::Y, &dy),
            Ok(Ordering::Equal)
        );
        assert_eq!(
            result.v().compare_coordinate(Axis::Z, &(&dy * r(2))),
            Ok(Ordering::Equal)
        );
    }
}

/// Reject both outer grids and individual rows when forming coordinates
/// and plane tests. A refused generic direction cannot prove separation.
#[test]
fn selected_point_query_storage_retry() {
    let (surface, uv) = selected_patch(false);
    let image = surface.point_at(&uv).unwrap();
    let other = surface.point_at(&uv).unwrap();
    let reference = p(2, 0, 0).into();
    let coordinate = || image.compare_coordinate(&reference, Axis::X);
    let side = || image.compare_linear_form(&Vector3::new([r(1), r(2), r(-1)]), &r(2));
    for skip in 0..4 {
        exhausted::<Vec<Real>, _>(skip, coordinate);
        exhausted::<Vec<Real>, _>(skip, side);
    }
    exhausted::<Real, _>(0, coordinate);
    exhausted::<Real, _>(0, side);
    exhausted::<Vec<Real>, _>(7, || image.coincides_with(&other));
    exhausted::<Vec<Real>, _>(5, || image.bounds());
    assert_eq!(coordinate(), Ok(Ordering::Equal));
    assert_eq!(side(), Ok(Ordering::Equal));
    assert_eq!(image.coincides_with(&other), Ok(true));
    let bounds = image.bounds().unwrap();
    for axis in [Axis::X, Axis::Y, Axis::Z] {
        assert_ne!(
            image
                .compare_coordinate(&bounds.mins.clone().into(), axis)
                .unwrap(),
            Ordering::Less
        );
        assert_ne!(
            image
                .compare_coordinate(&bounds.maxs.clone().into(), axis)
                .unwrap(),
            Ordering::Greater
        );
    }
}

/// Project (2,2t,4t) onto a translated xy frame. The selected
/// plane point and the weighted image must both return (1,2t−1).
#[test]
fn selected_plane_frame_storage_retry() {
    let (surface, uv) = selected_patch(false);
    let plane = Surface::plane(
        Point3::origin(),
        Vector3::new([r(4), r(0), r(0)]),
        Vector3::new([r(0), r(2), r(4)]),
    )
    .unwrap();
    let expected = selected_pcurves::selected()
        .affine_point(r(0), r(1), r(2), r(-1))
        .unwrap();
    for (source, count) in [(surface, 11), (plane, 3)] {
        let image = source.point_at(&uv).unwrap();
        let project = || image.projected_to_plane_frame(&p(1, 1, 1), &Vector3::x(), &Vector3::y());
        for skip in 0..count {
            exhausted::<Vec<Real>, _>(skip, project);
        }
        let projected = project().unwrap();
        for axis in [hypercurve::Axis2::X, hypercurve::Axis2::Y] {
            assert_eq!(
                projected.compare_coordinate(&expected, axis).unwrap(),
                Ordering::Equal
            );
        }
    }
}

/// Preserve the original u coordinate and selected height through a
/// swept line, rational Bézier profile and native NURBS knot interval.
#[test]
fn selected_extrusion_storage_retry() {
    let line = Curve3::line(p(0, 0, 0), p(4, 8, -4)).unwrap();
    for (curve, u) in [
        (line, q(1, 2)),
        (profile(false), q(1, 2)),
        (profile(true), r(4)),
    ] {
        let wall = Surface::extrusion(curve, Vector3::z()).unwrap();
        let uv = selected_pcurves::selected()
            .affine_point(r(0), u, r(1), r(0))
            .unwrap();
        let run = || wall.point_at(&uv);
        for skip in 0..4 {
            exhausted::<Vec<Real>, _>(skip, run);
        }
        exhausted::<Real, _>(0, run);
        let image = run().unwrap();
        assert_eq!(image.surface_source().unwrap().1, &uv);
        assert_eq!(
            image.compare_linear_form(&Vector3::y(), &r(4)),
            Ok(Ordering::Equal)
        );
        assert_eq!(
            image.compare_linear_form(&Vector3::z(), &q(-5, 4)),
            Ok(Ordering::Greater)
        );
        assert_eq!(
            image.compare_linear_form(&Vector3::z(), &q(-9, 8)),
            Ok(Ordering::Less)
        );
    }
}

/// Record the selected point, plane-side and derivative decisions
/// for both rational charts and both predicate policies.
#[test]
#[cfg(feature = "dispatch-trace")]
fn selected_patch_dispatch() {
    use hyperreal::dispatch_trace;
    for spline in [false, true] {
        for policy in [
            hypercurve::PredicatePolicy::STRICT,
            hypercurve::PredicatePolicy::APPROXIMATE_512,
        ] {
            let (surface, uv) = selected_patch(spline);
            dispatch_trace::reset();
            let result = hypercurve::evaluate_under(policy, || {
                dispatch_trace::with_recording(|| {
                    let point = surface.point_at(&uv).unwrap();
                    let side = point.compare_linear_form(&Vector3::x(), &r(2)).unwrap();
                    let partials = surface.partials_at(&uv).unwrap();
                    (side, partials)
                })
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count("hypercurve", "point-polynomial-sign", "dispatch"),
                11
            );
            assert_eq!(
                trace.path_count(
                    "hypercurve",
                    "algebraic-parameter-sign",
                    "retained-interval-sign"
                ),
                if spline { 16 } else { 0 }
            );
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                if spline { 8 } else { 4 }
            );
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "resolve_real_sign_direct",
                    "structural-real-facts"
                ),
                if spline { 794 } else { 768 }
            );
            assert_eq!(
                trace.path_count("hypersolve", "represented-root-refinement", "advance"),
                11
            );
            let (side, partials) = result.certified().unwrap();
            assert_eq!(side, Ordering::Equal);
            assert_eq!(
                partials
                    .v()
                    .compare_coordinate(Axis::Z, &if spline { q(1, 2) } else { r(4) }),
                Ok(Ordering::Equal)
            );
        }
    }
}

/// Compare the selected v partial against a represented direction.
/// Its z component is 4. Neither a missing numerator nor a missing
/// denominator may discard a component of the direction.
#[test]
fn selected_partial_dot_storage_retry() {
    let (surface, uv) = selected_patch(false);
    let partials = surface.partials_at(&uv).unwrap();
    let axis = GeometricVector3::from_coordinates(Vector3::z());
    let run = || partials.v().compare_dot(&axis, &r(4));
    assert_eq!(run(), Ok(Ordering::Equal));
    for skip in 0..6 {
        exhausted::<Vec<Real>, _>(skip, run);
    }
    assert_eq!(run(), Ok(Ordering::Equal));
}

/// Reject planar controls, weights and (on a spline) knots separately.
/// A failed projection cannot become a cached zero or a partial curve.
fn refuse_projection<R>(spline: bool, run: impl Fn() -> GeometryResult<R>) {
    exhausted::<CurvePoint2, _>(0, &run);
    exhausted::<Real, _>(0, &run);
    if spline {
        exhausted::<Real, _>(1, run);
    }
}

/// The xy projection is a point even though the native line varies in z.
/// Coordinate and arbitrary linear queries must both survive a retry.
#[test]
fn selected_line_projection_storage() {
    let line = Curve3::line(p(2, 3, 4), p(2, 3, 7)).unwrap();
    let parameter = Parameter::from(selected_pcurves::selected());
    let point = line.point_at(&parameter).unwrap();
    let reference = p(2, 3, 6).into();
    let xy = || point.compare_coordinate(&reference, Axis::X);
    refuse_projection(false, xy);
    assert_eq!(xy(), Ok(Ordering::Equal));
    let z = || point.compare_coordinate(&reference, Axis::Z);
    refuse_projection(false, z);
    assert_eq!(z(), Ok(Ordering::Greater));
    let side = || point.compare_linear_form(&Vector3::new([r(3), r(-2), r(0)]), &r(0));
    refuse_projection(false, side);
    assert_eq!(side(), Ok(Ordering::Equal));
}

/// At the same selected t, use the native u=2+4t chart on the spline.
fn selected_profile(spline: bool) -> (Curve3, Parameter) {
    let t = Parameter::from(selected_pcurves::selected());
    let at = if spline {
        t.affine_image(&r(4), &r(2)).unwrap()
    } else {
        t
    };
    (profile(spline), at)
}

/// The x coordinate lies between 2 and 3 and y=2x. Keep the selected
/// source across refusals of a coordinate, plane map or linear form.
#[test]
fn selected_profile_projection_storage() {
    for spline in [false, true] {
        let (curve, at) = selected_profile(spline);
        let point = curve.point_at(&at).unwrap();
        let reference = p(2, 0, 0).into();
        let x = || point.compare_coordinate(&reference, Axis::X);
        refuse_projection(spline, x);
        assert_eq!(x(), Ok(Ordering::Greater));
        let offset = || point.linear_form_parameter(&Vector3::new([r(2), r(-1), r(0)]), &r(7));
        refuse_projection(spline, offset);
        assert_eq!(offset().unwrap().compare(&r(7).into()), Ok(Ordering::Equal));
        let plane = || point.projected_to_plane_frame(&p(1, 0, 0), &Vector3::x(), &Vector3::y());
        refuse_projection(spline, plane);
        let uv = plane().unwrap();
        assert_eq!(
            uv.affine_form(r(2), r(-1), r(2)).compare_to_real(&r(0)),
            Ok(Ordering::Equal)
        );
    }
}

/// The derivative validates xy before xz. A failure in xz leaves the
/// complete xy curve reusable. The subsequent directional comparison
/// needs its own checked image even with both axis projections warm.
#[test]
fn selected_derivative_projection_storage() {
    for spline in [false, true] {
        let (curve, at) = selected_profile(spline);
        let second = || curve.derivative_at(&at, 2);
        refuse_projection(spline, second);
        let xy = curve.projection(Axis::X).unwrap();
        refuse_projection(spline, second);
        assert!(std::ptr::eq(xy, curve.projection(Axis::Y).unwrap()));
        let derivative = second().unwrap();
        let test = || derivative.compare_linear_form(&Vector3::new([r(1), r(0), r(1)]), &r(0));
        refuse_projection(spline, test);
        assert_eq!(test(), Ok(Ordering::Equal));
    }
}

/// The two affine maps send (1,2,−1) to (3,2,−1) then (−1,−2,3).
/// Thus the transformed second derivative has x=12/(1+t)³, divided
/// by 16 on the spline. Translation must disappear before comparison.
#[test]
fn selected_derivative_projection_composition() {
    for spline in [false, true] {
        for policy in [
            hypercurve::PredicatePolicy::STRICT,
            hypercurve::PredicatePolicy::APPROXIMATE_512,
        ] {
            let (curve, at) = selected_profile(spline);
            let shear =
                Matrix4::from_row_major([1, 1, 0, 5, 0, 1, 0, 6, 0, 0, 1, 7, 0, 0, 0, 1].map(r));
            let swap =
                Matrix4::from_row_major([0, 0, 1, 8, 0, -1, 0, 9, 1, 0, 0, 10, 0, 0, 0, 1].map(r));
            let check = || {
                let image = curve
                    .derivative_at(&at, 2)
                    .unwrap()
                    .affine_image(&shear)
                    .unwrap()
                    .affine_image(&swap)
                    .unwrap();
                assert!(image.try_coordinates().is_none());
                let scale = if spline { 16 } else { 1 };
                assert_eq!(
                    image.compare_coordinate(Axis::X, &q(3, 2 * scale)),
                    Ok(Ordering::Greater)
                );
                assert_eq!(
                    image.compare_coordinate(Axis::X, &q(5, 2 * scale)),
                    Ok(Ordering::Less)
                );
                for normal in [[2, -1, 0], [3, 0, 1]] {
                    assert_eq!(
                        image.compare_linear_form(&Vector3::new(normal.map(r)), &r(0)),
                        Ok(Ordering::Equal)
                    );
                }
            };
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::reset();
            let result = hypercurve::evaluate_under(policy, || {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::with_recording(check);
                #[cfg(not(feature = "dispatch-trace"))]
                check();
            });
            assert!(result.certified().is_some());
            #[cfg(feature = "dispatch-trace")]
            {
                let trace = hyperreal::dispatch_trace::take_trace();
                assert_eq!(
                    trace.path_count(
                        "hypercurve",
                        "algebraic-parameter-sign",
                        "retained-interval-sign"
                    ),
                    6
                );
                assert_eq!(
                    trace.path_count("hyperlattice_vector", "method", "dot3"),
                    24
                );
                assert_eq!(
                    trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    // Debug builds also validate selected roots. Pin both
                    // profiles independently to the original projection path.
                    match (spline, cfg!(debug_assertions)) {
                        (false, true) => 317,
                        (false, false) => 257,
                        (true, true) => 404,
                        (true, false) => 314,
                    }
                );
                assert_eq!(
                    trace.path_count(
                        "hyperlimit",
                        "resolve_real_sign_direct",
                        "structural-real-facts"
                    ),
                    if spline { 52 } else { 34 }
                );
            }
        }
    }
}

/// The common endpoint has weights three and six. Aligning the second
/// span's scale gives [1, 3, 1] on a single linear spline. A refused
/// output row must leave both input spans usable for the next attempt.
#[test]
fn control_storage_joined_bezier_spans() {
    let curves = [(0, 1, 3), (2, 6, 2)].map(|(x, a, b)| {
        Curve2::try_from(
            RationalBezier2::try_new(
                vec![
                    CurvePoint2::new(r(x), r(0)),
                    CurvePoint2::new(r(x + 2), r(0)),
                ],
                vec![r(a), r(b)],
            )
            .unwrap(),
        )
        .unwrap()
    });
    let boundaries = [0, 1, 2].map(r);
    let join = || concatenate_rational_bezier_spans_as_nurbs(&curves, &boundaries);
    exhausted::<CurvePoint2, _>(0, join);
    exhausted::<Real, _>(0, join);
    exhausted::<Real, _>(1, join);
    let joined = join().unwrap();
    let Some(CurveGeometry2::Nurbs(spline)) = joined.geometry() else {
        panic!("expected two linear spans");
    };
    assert_eq!(spline.knots(), [0, 0, 1, 2, 2].map(r));
    assert!(spline.weights().eq(&[1, 3, 1].map(r)));
    for (t, x) in [(q(1, 2), q(3, 2)), (r(1), r(2)), (q(3, 2), q(5, 2))] {
        assert_eq!(spline.point_at(&t).unwrap(), CurvePoint2::new(x, r(0)));
    }
}
