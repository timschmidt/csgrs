//! Storage failures and exact source parameters at spatial curve contacts.
use super::*;

/// Exact pairs exercising the isolated, coincident and lifted routes.
/// The full circle starts at its easternmost point, so a visit there
/// has two distinct angular parameters even for a tangent line.
fn contact_pair(case: usize) -> (Curve3, Curve3) {
    let line = |a, b| Curve3::line(a, b).unwrap();
    let circle = |origin, radius| {
        Curve3::circle_arc(
            origin,
            Vector3::x(),
            Vector3::y(),
            r(radius),
            r(0),
            Real::tau(),
        )
        .unwrap()
    };
    let arc = |start, end| {
        Curve3::circle_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            r(1),
            start,
            end,
        )
        .unwrap()
    };
    let net = |a, b, c| Curve3::rational_bezier(vec![a, b, c], vec![r(1); 3]).unwrap();
    match case {
        0 => (line(p(-1, 0, 0), p(1, 0, 0)), line(p(0, -1, 0), p(0, 1, 0))),
        1 => (line(p(-2, 0, 0), p(2, 0, 0)), circle(Point3::origin(), 1)),
        2 => (line(p(1, 0, -1), p(1, 0, 1)), circle(Point3::origin(), 1)),
        3 => (circle(Point3::origin(), 5), circle(p(8, 0, 0), 5)),
        4 => (
            arc(r(0), q(3, 2) * Real::pi()),
            arc(Real::pi(), Real::tau()),
        ),
        5 => (
            circle(Point3::origin(), 5),
            net(p(-3, 4, 0), p(0, -2, 0), p(3, 4, 0)),
        ),
        6 => (
            circle(Point3::origin(), 5),
            net(p(2, 4, -1), p(4, 4, 0), p(2, 4, 1)),
        ),
        7 => (
            circle(Point3::origin(), 1),
            Curve3::ellipse_arc(
                Point3::origin(),
                Vector3::x(),
                Vector3::y(),
                r(2),
                r(1),
                r(0),
                Real::tau(),
            )
            .unwrap(),
        ),
        8 | 9 => {
            let uv = hypercurve::Point2::from_values;
            let cubic =
                hypercurve::CubicBezier2::new(uv(12, -9), uv(-4, 13), uv(-4, -13), uv(12, 9));
            let image =
                Curve3::planar_image(Curve2::from(cubic), p(0, 0, 2), Vector3::x(), Vector3::y())
                    .unwrap();
            let other = if case == 8 {
                line(p(3, 0, 0), p(3, 0, 4))
            } else {
                net(p(3, -2, 0), p(3, 0, 2), p(3, 2, 4))
            };
            (other, image)
        }
        10 => {
            let lift = |xs: &[(i32, i32)]| {
                let end = xs.len() as i32 - 1;
                let mut knots = vec![r(0)];
                knots.extend((0..=end).map(r));
                knots.push(r(end));
                let path = Curve2::try_nurbs(
                    1,
                    xs.iter()
                        .map(|&(x, y)| CurvePoint2::new(r(x), r(y)))
                        .collect(),
                    vec![r(1); xs.len()],
                    knots,
                )
                .unwrap();
                Curve3::planar_image(path, Point3::origin(), Vector3::x(), Vector3::y()).unwrap()
            };
            (
                lift(&[(0, 0), (1, 0), (2, 0), (3, 0)]),
                lift(&[(0, 0), (1, 0), (1, 1), (2, 1), (2, 0), (3, 0)]),
            )
        }
        11 => (line(p(1, -2, 0), p(1, 2, 0)), circle(Point3::origin(), 1)),
        12 => (
            circle(Point3::origin(), 1),
            net(
                p(1, 0, 0),
                Point3::new(q(1, 2), r(1), r(0)),
                Point3::new(q(-5, 2), q(3, 4), r(0)),
            ),
        ),
        13 => (line(p(0, 0, 0), p(1, 0, 0)), line(p(1, 0, 0), p(2, 0, 0))),
        _ => unreachable!(),
    }
}

/// Keep the west visit and both east seam visits. Swapping the
/// operands must preserve the original line chart.
#[test]
fn contact_storage_seam() {
    let (line, circle) = contact_pair(1);
    for (a, b, swapped) in [(&line, &circle, false), (&circle, &line, true)] {
        let run = || a.intersect_curve(b);
        exhausted::<CurveCurvePoint, _>(0, run);
        let CurveCurveIntersection::Points(points) = run().unwrap() else {
            panic!("missing visits")
        };
        assert_eq!(points.len(), 3);
        let mut visits = Vec::new();
        for item in points {
            let (angle, t) = if swapped {
                (item.first, item.second)
            } else {
                (item.second, item.first)
            };
            let west = angle.compare(&Real::pi().into()).unwrap() == Ordering::Equal;
            let x = if west { -1 } else { 1 };
            assert_eq!(t.compare(&q(2 + x, 4).into()).unwrap(), Ordering::Equal);
            assert!(
                item.point
                    .coincides_with(&p(x as i32, 0, 0).into())
                    .unwrap()
            );
            visits.push(angle);
        }
        for angle in [r(0), Real::pi(), Real::tau()] {
            assert!(
                visits
                    .iter()
                    .any(|t| t.compare(&angle.clone().into()).unwrap() == Ordering::Equal)
            );
        }
    }
}

/// The southwest quarter is shared and east is a separate endpoint.
/// Neither component can be published when the other fails to fit.
#[test]
fn contact_storage_components() {
    let (major, lower) = contact_pair(4);
    for (a, b) in [(&major, &lower), (&lower, &major)] {
        let run = || a.intersect_curve(b);
        exhausted::<Real, _>(0, run);
        exhausted::<Real, _>(1, run);
        exhausted::<bool, _>(0, run);
        exhausted::<CurveCurveOverlap, _>(0, run);
        exhausted::<CurveCurvePoint, _>(0, run);
        let CurveCurveIntersection::Components { points, overlaps } = run().unwrap() else {
            panic!("missing components")
        };
        assert_eq!((points.len(), overlaps.len()), (1, 1));
        assert!(points[0].point.coincides_with(&p(1, 0, 0).into()).unwrap());
        for range in [overlaps[0].first_range(), overlaps[0].second_range()] {
            assert_eq!(
                range.start().compare(&Real::pi().into()).unwrap(),
                Ordering::Equal
            );
            assert_eq!(
                range.end().compare(&(q(3, 2) * Real::pi()).into()).unwrap(),
                Ordering::Equal
            );
        }
    }
}

/// Every isolated branch needs a checked output, including a tangent,
/// a single endpoint and a line crossing outside the conic plane.
#[test]
fn contact_storage_isolated() {
    for (case, count) in [
        (0, 1),
        (2, 2),
        (3, 2),
        (5, 2),
        (6, 1),
        (7, 2),
        (11, 2),
        (12, 3),
        (13, 1),
    ] {
        let (a, b) = contact_pair(case);
        for (first, second) in [(&a, &b), (&b, &a)] {
            let run = || first.intersect_curve(second);
            exhausted::<CurveCurvePoint, _>(0, run);
            let CurveCurveIntersection::Points(points) = run().unwrap() else {
                panic!("missing contact in {case}")
            };
            assert_eq!(points.len(), count);
            for pair in points.windows(2) {
                assert_ne!(
                    pair[0].first.compare(&pair[1].first).unwrap(),
                    Ordering::Greater
                );
            }
        }
    }
}

/// A coplanar parabola meets the circle x²+y²=25 at both endpoints.
/// Refuse each projected axis, weight, product, numerator copy, unit
/// weight row, root buffer and visit list before accepting the retry.
#[test]
fn contact_storage_numerator() {
    let (circle, curve) = contact_pair(5);
    let run = || circle.intersect_curve(&curve);
    for skip in 0..8 {
        exhausted::<Real, _>(skip, run);
    }
    exhausted::<CurvePoint2, _>(0, run);
    exhausted::<(Parameter, hyperreal::RealSign), _>(0, run);
    for skip in 0..2 {
        exhausted::<Parameter, _>(skip, run);
    }
    let CurveCurveIntersection::Points(points) = run().unwrap() else {
        panic!("missing roots")
    };
    assert_eq!(points.len(), 2);
    for (item, (x, t)) in points.iter().zip([(3, 1), (-3, 0)]) {
        assert_eq!(item.second.compare(&r(t).into()).unwrap(), Ordering::Equal);
        assert!(item.point.coincides_with(&p(x, 4, 0).into()).unwrap());
    }
}

/// At the node (3,0,2) the cubic has two preimages. Both piercers
/// reach it at 1/2. A lost contact would change multiplicity even
/// though both spatial images are identical.
#[test]
fn contact_storage_multiple_visits() {
    for case in [8, 9] {
        let (piercer, image) = contact_pair(case);
        for (a, b, swapped) in [(&piercer, &image, false), (&image, &piercer, true)] {
            let run = || a.intersect_curve(b);
            exhausted::<CurveSurfacePoint, _>(0, run);
            exhausted::<CurveCurvePoint, _>(0, run);
            let CurveCurveIntersection::Points(points) = run().unwrap() else {
                panic!("missing visits")
            };
            assert_eq!(points.len(), 2);
            for (item, n) in points.iter().zip([1, 3]) {
                let (s, t) = if swapped {
                    (&item.second, &item.first)
                } else {
                    (&item.first, &item.second)
                };
                assert_eq!(s.compare(&q(1, 2).into()).unwrap(), Ordering::Equal);
                assert_eq!(t.compare(&q(n, 4).into()).unwrap(), Ordering::Equal);
                assert!(item.point.coincides_with(&p(3, 0, 2).into()).unwrap());
            }
        }
    }
}

/// The detour from (1,0) to (2,0) leaves exactly two common unit
/// segments. Map their midpoints through both charts and evaluate.
#[test]
fn contact_storage_disconnected() {
    let (straight, detour) = contact_pair(10);
    for (a, b, swapped) in [(&straight, &detour, false), (&detour, &straight, true)] {
        let run = || a.intersect_curve(b);
        exhausted::<CurveCurveOverlap, _>(0, run);
        let CurveCurveIntersection::Components { points, overlaps } = run().unwrap() else {
            panic!("missing overlaps")
        };
        assert!(points.is_empty());
        assert_eq!(overlaps.len(), 2);
        for (x, y) in [(1, 1), (5, 9)] {
            // The spatial images normalize the three- and five-span
            // source domains to the unit interval.
            let straight_mid = Parameter::from_real(q(x, 6));
            let detour_mid = Parameter::from_real(q(y, 10));
            let (s, t) = if swapped {
                (detour_mid, straight_mid)
            } else {
                (straight_mid, detour_mid)
            };
            let mut hits = 0;
            for pair in &overlaps {
                if let Some(other) = pair.second_parameter(&s).unwrap() {
                    assert_eq!(other.compare(&t).unwrap(), Ordering::Equal);
                    assert_eq!(
                        pair.first_parameter(&other)
                            .unwrap()
                            .unwrap()
                            .compare(&s)
                            .unwrap(),
                        Ordering::Equal
                    );
                    let expected = Point3::new(q(x, 2), r(0), r(0)).into();
                    assert!(a.point_at(&s).unwrap().coincides_with(&expected).unwrap());
                    assert!(
                        b.point_at(&other)
                            .unwrap()
                            .coincides_with(&expected)
                            .unwrap()
                    );
                    hits += 1;
                }
            }
            assert_eq!(hits, 1);
        }
    }
}

/// The first line through the planar node populates a cache. Freeze
/// the cold and warm comparison counts independently in each order.
#[cfg(feature = "dispatch-trace")]
#[test]
fn contact_storage_dispatch() {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        hypercurve::evaluate_under(policy, || {
            for (case, counts) in [
                [8, 8],
                [28, 28],
                [13, 13],
                [35, 35],
                [40, 38],
                [30, 31],
                [19, 19],
                [116, 116],
                [67, 68],
                [65, 64],
                [32, 32],
                [16, 16],
                // The selected cubic root has extra debug validation.
                if cfg!(debug_assertions) {
                    [55, 56]
                } else {
                    [45, 46]
                },
                [8, 8],
            ]
            .into_iter()
            .enumerate()
            {
                for (order, count) in counts.into_iter().enumerate() {
                    let (a, b) = contact_pair(case);
                    let (first, second) = if order == 0 { (&a, &b) } else { (&b, &a) };
                    for warm in [false, true] {
                        dispatch_trace::reset();
                        let hit = dispatch_trace::with_recording(|| first.intersect_curve(second))
                            .unwrap();
                        assert!(!matches!(hit, CurveCurveIntersection::None));
                        let trace = dispatch_trace::take_trace();
                        let expected = if warm && case == 8 { count - 21 } else { count };
                        assert_eq!(
                            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                            expected,
                            "{policy:?} case={case} order={order} warm={warm}"
                        );
                    }
                }
            }
        })
        .certified()
        .unwrap()
    }
}

/// An equation that vanishes everywhere has no finite root list.
/// Negative leading coefficient reverses the order of the two
/// formula roots. The repeated zero occupies only one slot.
#[test]
fn contact_storage_quadratic() {
    use CurveSurfaceContactKind::{Repeated, Simple};
    assert!(matches!(
        quadratic_roots(r(0), r(0), r(0)).unwrap(),
        QuadraticRoots::All
    ));
    for (coefficients, expected) in [
        ([0, 0, 1], [None, None]),
        ([1, 0, 1], [None, None]),
        ([0, 2, -1], [Some((q(1, 2), Simple)), None]),
        ([1, 2, 1], [Some((r(-1), Repeated)), None]),
        ([-1, 0, 4], [Some((r(2), Simple)), Some((r(-2), Simple))]),
    ] {
        let [a, b, c] = coefficients.map(r);
        let QuadraticRoots::Finite(roots) = quadratic_roots(a, b, c).unwrap() else {
            panic!("finite roots")
        };
        assert_eq!(roots, expected);
    }
}

/// The first NURBS span lies on the plane. Its right endpoint is
/// absorbed into [2,3]. A transverse crossing survives at u=9/2.
/// Check refusal in span collection, sorting and final assembly.
#[test]
fn contact_storage_plane_components() {
    let curve = Curve3::nurbs(
        1,
        vec![p(0, 0, 0), p(1, 0, 0), p(2, 0, 1), p(3, 0, -1)],
        vec![r(1); 4],
        [2, 2, 3, 4, 5, 5].map(r).into(),
    )
    .unwrap();
    let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let run = || plane.intersect_curve(&curve);
    for skip in 0..3 {
        exhausted::<ParameterRange, _>(skip, run);
    }
    for skip in 0..4 {
        exhausted::<CurveSurfacePoint, _>(skip, run);
    }
    let CurveSurfaceIntersection::Components(parts) = run().unwrap() else {
        panic!("missing parameter component")
    };
    let [overlap] = parts.overlaps() else {
        panic!("expected a single overlap")
    };
    assert_eq!(
        overlap.start().compare(&r(2).into()).unwrap(),
        Ordering::Equal
    );
    assert_eq!(
        overlap.end().compare(&r(3).into()).unwrap(),
        Ordering::Equal
    );
    let [point] = parts.points() else {
        panic!("expected a single point")
    };
    assert_eq!(
        point.parameter.compare(&q(9, 2).into()).unwrap(),
        Ordering::Equal
    );
    assert_eq!(point.kind, CurveSurfaceContactKind::Simple);
    assert!(
        point
            .point
            .coincides_with(&Point3::new(q(5, 2), r(0), r(0)).into())
            .unwrap()
    );
}

/// The unit wall between heights 0 and 2 cuts the diameter twice.
/// A line at radius one instead has a single closed overlap. Reject
/// refused quotient controls, profile images and both staging and
/// normalization buffers before retrying on the same surface.
#[test]
fn revolution_contact_storage_retry() {
    use crate::reservation::with_refused_layout;
    let wall = Surface::revolution(
        Curve3::line(p(1, 0, 0), p(1, 0, 2)).unwrap(),
        Point3::origin(),
        Vector3::z(),
    )
    .unwrap();
    let diameter = Curve3::line(p(-2, 0, 1), p(2, 0, 1)).unwrap();
    let run = || wall.intersect_curve(&diameter);
    exhausted::<Curve2, _>(0, run);
    // Each linear span has two weights, three displacements and an
    // axial projection array, each with two entries.
    for skip in 0..10 {
        assert_eq!(
            with_refused_layout::<Real, _>(Some(2), skip, run).unwrap_err(),
            GeometryError::Numeric(hyperreal::Problem::Exhausted)
        );
    }
    for skip in 0..2 {
        exhausted::<CurvePoint2, _>(skip, run);
        exhausted::<CurveSurfacePoint, _>(skip, run);
    }
    let CurveSurfaceIntersection::Points(points) = run().unwrap() else {
        panic!("two simple hits")
    };
    assert_eq!(points.len(), 2);
    for (hit, x, t) in [(&points[0], -1, q(1, 4)), (&points[1], 1, q(3, 4))] {
        assert_eq!(hit.kind, CurveSurfaceContactKind::Simple);
        assert_eq!(hit.parameter.try_real(), Some(&t));
        assert_points_equal(hit.point.try_coordinates().unwrap(), &p(x, 0, 1));
    }
    let generator = Curve3::line(p(0, 1, -1), p(0, 1, 3)).unwrap();
    let overlap = || wall.intersect_curve(&generator);
    for skip in 0..3 {
        exhausted::<ParameterRange, _>(skip, overlap);
    }
    let CurveSurfaceIntersection::Overlap(range) = overlap().unwrap() else {
        panic!("one closed interval")
    };
    assert_eq!(range.start().try_real(), Some(&q(1, 4)));
    assert_eq!(range.end().try_real(), Some(&q(3, 4)));
}

/// A radial minimum halfway along the segment must split the planar
/// sweep even when the first attempt cannot store the cut.
#[test]
fn revolution_turn_storage_retry() {
    let profile = Curve3::line(p(1, -1, 0), p(1, 1, 0)).unwrap();
    let surface = Surface::revolution(profile, Point3::origin(), Vector3::z()).unwrap();
    let range = ParameterRange::new(r(0).into(), r(1).into()).unwrap();
    let run = || surface.planar_revolution_cuts(&range);
    exhausted::<Real, _>(0, run);
    let cuts = run().unwrap().unwrap();
    assert_eq!(cuts.parameters, [q(1, 2)]);
    assert!(!cuts.recovered_turn);
}
