//! Contacts between generated tensor-image curves and further surfaces.

use hyperbrep::*;
use std::cmp::Ordering;

/// Construct an exact rational fixture value with a nonzero denominator.
fn q(n: i64, d: i64) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Take the nonnegative square root of a nonnegative fixture integer.
fn root(n: i64) -> Real {
    Real::from(n).sqrt().unwrap()
}

/// Build a Cartesian expectation from exact scalar coordinates, including radicals.
fn p(x: Real, y: Real, z: Real) -> Point3 {
    Point3::new(x, y, z)
}

/// Lift an integer triple into an exact spatial point.
fn pi(x: i64, y: i64, z: i64) -> Point3 {
    Point3::new(x.into(), y.into(), z.into())
}

/// The arc of `y^2 + z^2 = 2` from (7/5, 1/5) to (1/5, 7/5): the endpoint
/// directions have cosine 7/25, so the half-angle cosine and middle weight
/// are 4/5, and the tangents meet at (5/4, 5/4). The arc is swept along
/// x in `[-2, 2]`. Control rows follow the arc (parameter v) and columns follow
/// x = 4u - 2 (parameter u).
fn cylinder_patch() -> Surface {
    let arc = [
        (q(7, 5), q(1, 5), Real::one()),
        (q(5, 4), q(5, 4), q(4, 5)),
        (q(1, 5), q(7, 5), Real::one()),
    ];
    Surface::rational_bezier(
        arc.iter()
            .map(|(y, z, _)| {
                vec![
                    p((-2).into(), y.clone(), z.clone()),
                    p(2.into(), y.clone(), z.clone()),
                ]
            })
            .collect(),
        arc.iter()
            .map(|(_, _, w)| vec![w.clone(), w.clone()])
            .collect(),
    )
    .unwrap()
}

/// Construct the z-axis cylinder x² + y² = 1 in its standard frame.
fn unit_cylinder() -> Surface {
    Surface::cylinder(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        1.into(),
    )
    .unwrap()
}

/// Collect one or more curve components, rejecting empty, isolated and mixed outcomes.
fn sections(result: SurfaceSurfaceIntersection) -> Vec<SurfaceIntersectionCurve> {
    match result {
        SurfaceSurfaceIntersection::Curves(curves) => curves,
        SurfaceSurfaceIntersection::Curve(curve) => vec![*curve],
        other => panic!("curve components required, found {other:?}"),
    }
}

/// Compare a retained parameter with an independently specified scalar by exact value.
fn equal(parameter: &Parameter, expected: Real) -> bool {
    parameter.compare(&Parameter::from(expected)).unwrap() == Ordering::Equal
}

/// Decode and validate a fresh model, then require byte-identical JSON on export.
fn reload(model: &Model) -> Model {
    let json = model.to_json().unwrap();
    let cold = RawModel::from_json(&json, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(cold.to_json().unwrap(), json);
    cold
}

/// Build a one-edge model over the entire curve domain with both exact endpoint images.
fn edge_model(curve: &Curve3) -> Model {
    let mut builder = ModelBuilder::new();
    let start = builder
        .vertex(curve.point_at(curve.domain().start()).unwrap())
        .unwrap();
    let end = builder
        .vertex(curve.point_at(curve.domain().end()).unwrap())
        .unwrap();
    let id = builder.curve(curve.clone()).unwrap();
    builder
        .edge(&start, &end, &id, curve.domain().clone())
        .unwrap();
    builder.finish().unwrap()
}

/// Ordered (lower, upper) branches of the perpendicular-cylinder section.
fn cylinder_branches() -> [SurfaceIntersectionCurve; 2] {
    let mut branches = sections(
        unit_cylinder()
            .intersect_surface(&cylinder_patch())
            .unwrap(),
    );
    assert_eq!(branches.len(), 2);
    if branches[0]
        .curve()
        .domain()
        .start()
        .compare(branches[1].curve().domain().start())
        .unwrap()
        == Ordering::Greater
    {
        branches.swap(0, 1);
    }
    let second = branches.pop().unwrap();
    [branches.pop().unwrap(), second]
}

/// Require isolated intersections and replay each reported spatial point at its curve parameter.
fn contacts(surface: &Surface, curve: &Curve3) -> Vec<CurveSurfacePoint> {
    match surface.intersect_curve(curve).unwrap() {
        CurveSurfaceIntersection::Points(points) => {
            for point in &points {
                assert!(
                    point
                        .point
                        .coincides_with(&curve.point_at(&point.parameter).unwrap())
                        .unwrap()
                );
            }
            points
        }
        other => panic!("isolated contacts required, found {other:?}"),
    }
}

/// Construct the cutting plane spanned by the two supplied independent directions.
fn plane(origin: Point3, u: Vector3, v: Vector3) -> Surface {
    Surface::plane(origin, u, v).unwrap()
}

/// The plane y = 3/5 meets the loop where x = ±4/5 and z = sqrt(41)/5, at
/// s = (x + 2)/4 = 3/10 on the lower branch and 7/10 on the upper branch.
#[test]
fn generated_branches_meet_a_transverse_plane_exactly() {
    let [lower, upper] = cylinder_branches();
    let cut = plane(p(0.into(), q(3, 5), 0.into()), Vector3::z(), Vector3::x());
    let z = (root(41) / Real::from(5)).unwrap();
    for (branch, s, x) in [(&lower, q(3, 10), q(-4, 5)), (&upper, q(7, 10), q(4, 5))] {
        let points = contacts(&cut, branch.curve());
        assert_eq!(points.len(), 1);
        assert!(equal(&points[0].parameter, s));
        assert_eq!(points[0].kind, CurveSurfaceContactKind::Simple);
        assert!(
            points[0]
                .point
                .coincides_with(&p(x, q(3, 5), z.clone()).into())
                .unwrap()
        );
    }
    // The lower branch has a selected endpoint, so reversal negates the
    // source chart (s -> -s) rather than pivoting on scalar endpoints.
    let reversed = lower.curve().reversed().unwrap();
    let points = contacts(&cut, &reversed);
    assert_eq!(points.len(), 1);
    assert!(equal(&points[0].parameter, q(-3, 10)));
    assert!(
        points[0]
            .point
            .coincides_with(&p(q(-4, 5), q(3, 5), z.clone()).into())
            .unwrap()
    );
    // y = 1/10 lies below the patch's y range on the loop: no contact.
    let low = plane(p(0.into(), q(1, 10), 0.into()), Vector3::z(), Vector3::x());
    for branch in [&lower, &upper] {
        assert!(matches!(
            low.intersect_curve(branch.curve()).unwrap(),
            CurveSurfaceIntersection::None
        ));
    }
}

/// On the loop z^2 = 1 + x^2, so z = 1 touches it only at the event (0, 1, 1).
#[test]
fn tangent_plane_touches_the_branch_event_with_repeated_contacts() {
    let [lower, upper] = cylinder_branches();
    let top = plane(pi(0, 0, 1), Vector3::x(), Vector3::y());
    for branch in [&lower, &upper] {
        let points = contacts(&top, branch.curve());
        assert_eq!(points.len(), 1);
        assert!(equal(&points[0].parameter, q(1, 2)));
        assert_eq!(points[0].kind, CurveSurfaceContactKind::Repeated);
        assert!(points[0].point.coincides_with(&pi(0, 1, 1).into()).unwrap());
    }
}

/// With x^2 + y^2 = 1, y^2 + z^2 = 2 and x^2 + z^2 = 9/4, the sum gives
/// x^2 = 5/8, y^2 = 3/8 and z^2 = 13/8: one point on each branch.
#[test]
fn third_quadric_meets_each_generated_branch_once() {
    let [lower, upper] = cylinder_branches();
    let third = Surface::cylinder(
        Point3::origin(),
        Vector3::z(),
        Vector3::x(),
        Vector3::y(),
        q(3, 2),
    )
    .unwrap();
    let x = (root(10) / Real::from(4)).unwrap();
    let y = (root(6) / Real::from(4)).unwrap();
    let z = (root(26) / Real::from(4)).unwrap();
    for (branch, sign) in [(&lower, -1), (&upper, 1)] {
        let points = contacts(&third, branch.curve());
        assert_eq!(points.len(), 1);
        assert_eq!(points[0].kind, CurveSurfaceContactKind::Simple);
        assert!(points[0].parameter.try_real().is_none());
        assert!(equal(
            &points[0].parameter,
            ((x.clone() * Real::from(sign) + Real::from(2)) / Real::from(4)).unwrap()
        ));
        assert!(
            points[0]
                .point
                .coincides_with(&p(x.clone() * Real::from(sign), y.clone(), z.clone()).into())
                .unwrap()
        );
    }
}

/// The patch lies on its own cylinder, so every branch is contained in it.
#[test]
fn source_cylinder_contains_each_generated_branch() {
    let source = Surface::cylinder(
        Point3::origin(),
        Vector3::y(),
        Vector3::z(),
        Vector3::x(),
        root(2),
    )
    .unwrap();
    for branch in cylinder_branches() {
        assert!(matches!(
            source.intersect_curve(branch.curve()).unwrap(),
            CurveSurfaceIntersection::Contained
        ));
    }
}

/// Split the generated edge at a selected third-surface contact, replay it
/// cold and intersect the replayed edge again.
#[test]
fn selected_third_surface_contact_splits_and_replays() {
    let [lower, _] = cylinder_branches();
    let third = Surface::cylinder(
        Point3::origin(),
        Vector3::z(),
        Vector3::x(),
        Vector3::y(),
        q(3, 2),
    )
    .unwrap();
    let contact = contacts(&third, lower.curve()).remove(0);
    let split = edge_model(lower.curve())
        .edges()
        .next()
        .unwrap()
        .split(contact.parameter.clone())
        .unwrap();
    assert!(
        split
            .details()
            .vertex()
            .point()
            .coincides_with(&contact.point)
            .unwrap()
    );
    let cold = reload(split.model());
    assert_eq!(cold.edges().count(), 2);
    let replayed = cold.curves().next().unwrap().geometry().clone();
    let again = contacts(&third, &replayed);
    assert_eq!(again.len(), 1);
    assert_eq!(
        again[0].parameter.compare(&contact.parameter).unwrap(),
        Ordering::Equal
    );
    let cut = plane(p(0.into(), q(3, 5), 0.into()), Vector3::z(), Vector3::x());
    assert_eq!(contacts(&cut, &replayed).len(), 1);
}

/// A plane of constant x pulls back to a line of constant u, which the
/// topology's projection reports as a vertical component; it is now an exact
/// chord u = 1/2. The plane x = 0 meets the loop only at (0, 1, 1), where
/// x^2 + y^2 = 1 and y^2 + z^2 = 2 give y = z = 1, at s = (x + 2)/4 = 1/2:
/// the shared end of the two branches.
#[test]
fn axis_aligned_plane_cut_meets_the_branch_end_exactly() {
    let [lower, upper] = cylinder_branches();
    let cut = plane(Point3::origin(), Vector3::y(), Vector3::z());
    for branch in [&lower, &upper] {
        let found = contacts(&cut, branch.curve());
        assert_eq!(found.len(), 1);
        assert_eq!(
            found[0]
                .parameter
                .compare(&Parameter::from(q(1, 2)))
                .unwrap(),
            Ordering::Equal
        );
        assert!(found[0].point.coincides_with(&pi(0, 1, 1).into()).unwrap());
    }
}

/// Branches of the patch's sections by x^2 + y^2 = 1 and by x^2 + z^2 = 9/4
/// meet exactly where all three cylinders meet: x^2 = 5/8, y^2 = 3/8,
/// z^2 = 13/8, i.e. (±√10/4, √6/4, √26/4). Generated curves on different
/// tensors have no admitted shared chart.
#[test]
fn generated_curves_on_one_tensor_meet_exactly() {
    let first = cylinder_branches();
    let third = Surface::cylinder(
        Point3::origin(),
        Vector3::z(),
        Vector3::x(),
        Vector3::y(),
        q(3, 2),
    )
    .unwrap();
    let second = match third.intersect_surface(&cylinder_patch()).unwrap() {
        SurfaceSurfaceIntersection::Curves(curves) => curves,
        SurfaceSurfaceIntersection::Curve(curve) => vec![*curve],
        other => panic!("curve components required, found {other:?}"),
    };
    let x = (root(10) / Real::from(4)).unwrap();
    let y = (root(6) / Real::from(4)).unwrap();
    let z = (root(26) / Real::from(4)).unwrap();
    let mut found = Vec::new();
    for a in &first {
        for b in &second {
            match a.curve().intersect_curve(b.curve()).unwrap() {
                CurveCurveIntersection::None => {}
                CurveCurveIntersection::Points(points) => {
                    for point in points {
                        assert!(
                            point
                                .point
                                .coincides_with(&b.curve().point_at(&point.second).unwrap())
                                .unwrap()
                        );
                        assert!(
                            point
                                .point
                                .coincides_with(&a.curve().point_at(&point.first).unwrap())
                                .unwrap()
                        );
                        found.push(point.point);
                    }
                }
                other => panic!("isolated incidences required, found {other:?}"),
            }
        }
    }
    assert_eq!(found.len(), 2);
    for sign in [-1, 1] {
        let expected = GeometricPoint3::from(p(x.clone() * Real::from(sign), y.clone(), z.clone()));
        assert!(
            found
                .iter()
                .any(|point| point.coincides_with(&expected).unwrap())
        );
    }
    // A translated copy lies on a different exact tensor.
    let moved = edge_model(first[0].curve())
        .transformed(&Matrix4::affine_translation([
            Real::zero(),
            Real::zero(),
            Real::one(),
        ]))
        .unwrap();
    let moved = moved.curves().next().unwrap().geometry().clone();
    assert!(matches!(
        first[0].curve().intersect_curve(&moved),
        Err(GeometryError::UnsupportedIntersection)
    ));
}

/// The bilinear saddle patch z = xy over `[-1, 1]²` (x = 2v - 1, y = 2u - 1)
/// meets z = 0 along (2u - 1)(2v - 1) = 0: lines in both UV directions. The
/// generated curve u = t, v = t/2 is x = t - 1, y = 2t - 1, z = (t - 1)(2t - 1),
/// so it crosses z = 0 at t = 1/2, (-1/2, 0, 0), and ends on it at (0, 1, 0).
#[test]
fn tensor_image_meets_a_plane_through_crossing_axis_components() {
    let corners = [-1, 1];
    let saddle = Surface::rational_bezier(
        corners
            .iter()
            .map(|&x| corners.iter().map(|&y| pi(x, y, x * y)).collect())
            .collect(),
        vec![vec![Real::one(); 2]; 2],
    )
    .unwrap();
    let source = hypercurve::Curve2::try_from(
        hypercurve::LineSeg2::try_new(
            hypercurve::Point2::from_values(0, 0),
            hypercurve::Point2::new(Real::one(), q(1, 2)),
        )
        .unwrap(),
    )
    .unwrap();
    let curve = Curve3::tensor_image(saddle, source).unwrap();
    let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let CurveSurfaceIntersection::Points(points) = plane.intersect_curve(&curve).unwrap() else {
        panic!("isolated crossings required");
    };
    assert_eq!(points.len(), 2);
    let expected = [
        (q(1, 2), p(q(-1, 2), 0.into(), 0.into())),
        (Real::one(), pi(0, 1, 0)),
    ];
    for (parameter, point) in expected {
        assert!(points.iter().any(|contact| {
            contact
                .parameter
                .compare(&Parameter::from(parameter.clone()))
                .unwrap()
                == Ordering::Equal
                && contact.point.coincides_with(&point.clone().into()).unwrap()
        }));
    }
}

/// Lift the horizontal UV midline to (h(t),0,h(t)) with the given Bernstein
/// coefficients. The other rulings either vary y or collapse onto the generator.
fn cone_generator_image(heights: &[i64], collapsed_patch: bool) -> Curve3 {
    let ys = if collapsed_patch { [0, 0] } else { [-1, 1] };
    let patch = Surface::rational_bezier(
        ys.map(|y| heights.iter().map(|&h| pi(h, y, h)).collect())
            .to_vec(),
        vec![vec![Real::one(); heights.len()]; 2],
    )
    .unwrap();
    let source = hypercurve::LineSeg2::try_new(
        hypercurve::Point2::new(0.into(), q(1, 2)),
        hypercurve::Point2::new(1.into(), q(1, 2)),
    )
    .unwrap();
    Curve3::tensor_image(patch, source.try_into().unwrap()).unwrap()
}

/// S(u,v) = (u,v,2v−1) meets z = 0 exactly along v = 1/2.
fn midline_patch() -> Surface {
    Surface::rational_bezier(
        [0, 1]
            .map(|v| [0, 1].map(|u| pi(u, v, 2 * v - 1)).to_vec())
            .to_vec(),
        vec![vec![Real::one(); 2]; 2],
    )
    .unwrap()
}

/// Only the first span lies in z = 0. Its final UV point and the next
/// span's start differ at the same authored knot. A closed spatial
/// interval cannot select the left germ. Restricting the operand
/// first gives each half its own one-sided endpoint at the jump.
#[test]
fn tensor_plane_overlap_requires_an_evaluable_knot() {
    let source = hypercurve::Curve2::try_nurbs(
        1,
        [(0, 1), (1, 1), (1, 2), (2, 2)]
            .map(|(x, y)| hypercurve::Point2::new(q(x, 2), q(y, 2)))
            .to_vec(),
        vec![Real::one(); 4],
        [2, 2, 5, 5, 8, 8].map(Real::from).to_vec(),
    )
    .unwrap();
    let curve = Curve3::tensor_image(midline_patch(), source).unwrap();
    let plane = plane(Point3::origin(), Vector3::x(), Vector3::y());
    for (operand, inside, outside) in [(curve.clone(), 1, 5), (curve.reversed().unwrap(), 5, 1)] {
        let trim = |a| {
            operand
                .restrict_source(ParameterRange::new(q(a, 8).into(), q(a + 2, 8).into()).unwrap())
                .unwrap()
        };
        assert!(matches!(
            plane.intersect_curve(&trim(inside)).unwrap(),
            CurveSurfaceIntersection::Contained
        ));
        assert!(matches!(
            plane.intersect_curve(&trim(outside)).unwrap(),
            CurveSurfaceIntersection::None
        ));
        let knot = operand.point_at(&q(1, 2).into()).unwrap_err();
        assert!(
            matches!(&knot, GeometryError::PlanarCurve(hypercurve::ExactCurveError::Blocked(cause))
                if cause.reason() == hypercurve::UncertaintyReason::Boundary)
        );
        assert_eq!(plane.intersect_curve(&operand).unwrap_err(), knot);

        for (a, b, contained) in [(0, 4, inside == 1), (4, 8, inside == 5)] {
            let side = operand
                .restrict_source(ParameterRange::new(q(a, 8).into(), q(b, 8).into()).unwrap())
                .unwrap();
            let endpoint = side.point_at(&q(1, 2).into()).unwrap();
            let expected = if contained {
                p(q(1, 2), q(1, 2), Real::zero())
            } else {
                p(q(1, 2), Real::one(), Real::one())
            };
            assert!(endpoint.coincides_with(&expected.into()).unwrap());
            let result = plane.intersect_curve(&side).unwrap();
            assert!(matches!(
                (contained, result),
                (true, CurveSurfaceIntersection::Contained)
                    | (false, CurveSurfaceIntersection::None)
            ));
        }
    }
}

/// With a continuous joint at t = 5 the plane contains u in [1/8,1/2]
/// after trimming. Check both the retained and the local unit chart.
#[test]
fn tensor_plane_overlap_keeps_both_trim_charts() {
    let source = hypercurve::Curve2::try_nurbs(
        1,
        [(0, 1), (1, 1), (2, 2)]
            .map(|(u, v)| hypercurve::Point2::new(q(u, 2), q(v, 2)))
            .to_vec(),
        vec![Real::one(); 3],
        [2, 2, 5, 8, 8].map(Real::from).to_vec(),
    )
    .unwrap();
    let curve = Curve3::tensor_image(midline_patch(), source).unwrap();
    let plane = plane(Point3::origin(), Vector3::x(), Vector3::y());
    for (operand, reverse) in [(curve.clone(), false), (curve.reversed().unwrap(), true)] {
        let trim = ParameterRange::new(q(1, 8).into(), q(7, 8).into()).unwrap();
        for (part, outer) in [
            (operand.restrict_source(trim).unwrap(), 1),
            (operand.subcurve(&q(1, 8), &q(7, 8)).unwrap(), 0),
        ] {
            let CurveSurfaceIntersection::Overlap(range) = plane.intersect_curve(&part).unwrap()
            else {
                panic!("expected a proper closed overlap")
            };
            let limits = if reverse {
                [(4, 4), (8 - outer, 1)]
            } else {
                [(outer, 1), (4, 4)]
            };
            for (end, (t, u)) in [range.start(), range.end()].into_iter().zip(limits) {
                assert!(equal(end, q(t, 8)));
                assert!(
                    part.point_at(end)
                        .unwrap()
                        .coincides_with(&p(q(u, 8), q(1, 2), Real::zero()).into())
                        .unwrap()
                );
            }
            let retained = part.restrict_source(range).unwrap();
            assert!(matches!(
                plane.intersect_curve(&retained).unwrap(),
                CurveSurfaceIntersection::Contained
            ));
        }
    }
}

/// The source visits the apex for an entire knot span, returns below
/// the cone, then crosses the apex again on its final linear span.
/// The two closed components must survive reversal and restriction.
#[test]
fn cone_generator_retains_a_whole_apex_span_and_an_upper_interval() {
    let cone = Surface::cone(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        (Real::pi() / Real::from(4)).unwrap(),
    )
    .unwrap();
    for collapsed in [false, true] {
        let generator = cone_generator_image(&[-1, 1], collapsed);
        let source = hypercurve::Curve2::try_nurbs(
            1,
            [0, 1, 1, 0, 2]
                .map(|u| hypercurve::Point2::new(q(u, 2), q(1, 2)))
                .to_vec(),
            vec![Real::one(); 5],
            [2, 2, 4, 6, 10, 12, 12].map(Real::from).to_vec(),
        )
        .unwrap();
        let curve =
            Curve3::tensor_image(generator.tensor_geometry().unwrap().surface.clone(), source)
                .unwrap();
        for (operand, bounds) in [
            (curve.clone(), [(2, 4), (9, 10)]),
            (curve.reversed().unwrap(), [(0, 1), (6, 8)]),
        ] {
            let CurveSurfaceIntersection::Components(parts) =
                cone.intersect_curve(&operand).unwrap()
            else {
                panic!("two separated intervals")
            };
            assert!(parts.points().is_empty());
            assert_eq!(parts.overlaps().len(), 2);
            for (range, (a, b)) in parts.overlaps().iter().zip(bounds) {
                assert!(equal(range.start(), q(a, 10)));
                assert!(equal(range.end(), q(b, 10)));
                for (end, t) in [(range.start(), a), (range.end(), b)] {
                    let h = i64::from(t == 0 || t == 10);
                    assert!(
                        operand
                            .point_at(end)
                            .unwrap()
                            .coincides_with(&pi(h, 0, h).into())
                            .unwrap()
                    );
                }
                let retained = operand.restrict_source(range.clone()).unwrap();
                assert!(matches!(
                    cone.intersect_curve(&retained).unwrap(),
                    CurveSurfaceIntersection::Contained
                ));
            }
        }
    }
}

/// The double cone contains every generator here. The native cone contains
/// exactly those parameters with h(t) ≥ 0, including isolated apex visits.
#[test]
fn tensor_generator_contacts_respect_the_native_cone_nappe() {
    let cone = Surface::cone(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        (Real::pi() / Real::from(4)).unwrap(),
    )
    .unwrap();
    for collapsed in [false, true] {
        let solve = |heights: &[i64]| {
            cone.intersect_curve(&cone_generator_image(heights, collapsed))
                .unwrap()
        };
        assert!(matches!(solve(&[-2, -1]), CurveSurfaceIntersection::None));
        assert!(matches!(
            solve(&[1, 2]),
            CurveSurfaceIntersection::Contained
        ));
        let CurveSurfaceIntersection::Points(apex) = solve(&[-1, 0]) else {
            panic!("one apex visit")
        };
        assert_eq!(apex.len(), 1);
        assert_eq!(apex[0].kind, CurveSurfaceContactKind::Boundary);
        assert!(equal(&apex[0].parameter, Real::one()));
        assert!(
            apex[0]
                .point
                .coincides_with(&Point3::origin().into())
                .unwrap()
        );
        for (heights, start, end) in [
            ([-1, 1], q(1, 2), Real::one()),
            ([1, -1], Real::zero(), q(1, 2)),
        ] {
            let CurveSurfaceIntersection::Overlap(range) = solve(&heights) else {
                panic!("one retained half")
            };
            assert!(equal(range.start(), start));
            assert!(equal(range.end(), end));
            let retained = cone_generator_image(&heights, collapsed)
                .restrict_source(range)
                .unwrap()
                .reversed()
                .unwrap();
            assert!(matches!(
                cone.intersect_curve(&retained).unwrap(),
                CurveSurfaceIntersection::Contained
            ));
        }
        // h=1-8t+8t², whose two selected zeroes bound an excluded interior.
        let CurveSurfaceIntersection::Components(parts) = solve(&[1, -3, 1]) else {
            panic!("two disjoint ranges")
        };
        assert!(parts.points().is_empty());
        let [left, right] = parts.overlaps() else {
            panic!("two closed overlaps")
        };
        let delta = (root(2) / Real::from(4)).unwrap();
        assert!(equal(left.start(), Real::zero()));
        assert!(equal(left.end(), q(1, 2) - &delta));
        assert!(equal(right.start(), q(1, 2) + delta));
        assert!(equal(right.end(), Real::one()));
    }
}

/// A full-multiplicity knot jumps from the lower to the upper generator
/// without visiting the apex. One closed interval cannot select a knot germ.
#[test]
fn cone_overlap_preserves_a_discontinuous_knot_blocker() {
    let generator = cone_generator_image(&[-1, 1], true);
    let source = hypercurve::NurbsCurve2::try_new(
        1,
        [q(0, 1), q(1, 4), q(3, 4), q(1, 1)]
            .map(|u| hypercurve::Point2::new(u, q(1, 2)))
            .to_vec(),
        vec![Real::one(); 4],
        vec![0.into(), 0.into(), q(1, 2), q(1, 2), 1.into(), 1.into()],
    )
    .unwrap();
    let curve = Curve3::tensor_image(
        generator.tensor_geometry().unwrap().surface.clone(),
        source.try_into().unwrap(),
    )
    .unwrap();
    let cone = Surface::cone(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        (Real::pi() / Real::from(4)).unwrap(),
    )
    .unwrap();
    assert!(matches!(
        cone.intersect_curve(&curve),
        Err(GeometryError::UnsupportedIntersection)
    ));
}

/// On the UV diagonal, the plane residual is (2t−1)² for both patches.
/// One has a repeated ruling and the other has two distinct crossing rulings.
#[test]
fn plane_contact_uses_the_original_tensor_residual_at_a_multiple_zero() {
    let square = Surface::rational_bezier(
        [0, 1]
            .map(|y| vec![pi(0, y, 1), pi(1, y, -1), pi(2, y, 1)])
            .to_vec(),
        vec![vec![Real::one(); 3]; 2],
    )
    .unwrap();
    let product = Surface::rational_bezier(
        vec![
            vec![pi(0, 0, 1), pi(2, 0, -1)],
            vec![pi(0, 1, -1), pi(2, 1, 1)],
        ],
        vec![vec![Real::one(); 2]; 2],
    )
    .unwrap();
    let source = hypercurve::LineSeg2::try_new(
        hypercurve::Point2::from_values(0, 0),
        hypercurve::Point2::from_values(1, 1),
    )
    .unwrap();
    let plane = plane(Point3::origin(), Vector3::x(), Vector3::y());
    for patch in [square, product] {
        let curve = Curve3::tensor_image(patch, source.clone().try_into().unwrap()).unwrap();
        for curve in [curve.clone(), curve.reversed().unwrap()] {
            let hits = contacts(&plane, &curve);
            assert_eq!(hits.len(), 1);
            assert!(equal(&hits[0].parameter, q(1, 2)));
            assert!(
                hits[0]
                    .point
                    .coincides_with(&p(1.into(), q(1, 2), 0.into()).into())
                    .unwrap()
            );
            assert_eq!(hits[0].kind, CurveSurfaceContactKind::Repeated);
            let split = edge_model(&curve)
                .edges()
                .next()
                .unwrap()
                .split(hits[0].parameter.clone())
                .unwrap();
            let cold = reload(split.model());
            assert_eq!(cold.edges().count(), 2);
            let again = contacts(&plane, cold.curves().next().unwrap().geometry());
            assert_eq!(again.len(), 1);
            assert_eq!(again[0].kind, CurveSurfaceContactKind::Repeated);
            assert!(equal(&again[0].parameter, q(1, 2)));
        }
    }
}

/// The pullback u+v has one zero on the closed chart. Its derivative is two
/// along the diagonal and the entire parameter interval survives on a point source.
#[test]
fn isolated_chart_corner_preserves_the_source_derivative_and_preimage() {
    let patch = Surface::rational_bezier(
        [0, 1]
            .map(|v| [0, 1].map(|u| pi(u, v, u + v)).to_vec())
            .to_vec(),
        vec![vec![Real::one(); 2]; 2],
    )
    .unwrap();
    let plane = plane(Point3::origin(), Vector3::x(), Vector3::y());
    let origin = hypercurve::Point2::from_values(0, 0);
    let constant =
        hypercurve::RationalBezier2::try_new(vec![origin.clone(); 2], vec![Real::one(); 2])
            .unwrap();
    let curve = Curve3::tensor_image(patch.clone(), constant.try_into().unwrap()).unwrap();
    assert!(matches!(
        plane.intersect_curve(&curve).unwrap(),
        CurveSurfaceIntersection::Contained
    ));
    let diagonal =
        hypercurve::LineSeg2::try_new(origin.clone(), hypercurve::Point2::from_values(1, 1))
            .unwrap();
    let curve = Curve3::tensor_image(patch.clone(), diagonal.try_into().unwrap()).unwrap();
    let hits = contacts(&plane, &curve);
    assert_eq!(hits.len(), 1);
    assert!(equal(&hits[0].parameter, Real::zero()));
    assert_eq!(hits[0].kind, CurveSurfaceContactKind::Simple);

    // The first span stays at the corner. The last span visits it again.
    let spline = hypercurve::Curve2::try_nurbs(
        1,
        vec![
            origin.clone(),
            origin.clone(),
            hypercurve::Point2::from_values(1, 1),
            origin,
        ],
        vec![Real::one(); 4],
        [2, 2, 3, 5, 7, 7].map(Real::from).to_vec(),
    )
    .unwrap();
    let curve = Curve3::tensor_image(patch, spline).unwrap();
    for (operand, start, end, isolated) in [
        (curve.clone(), Real::zero(), q(1, 5), Real::one()),
        (
            curve.reversed().unwrap(),
            q(4, 5),
            Real::one(),
            Real::zero(),
        ),
    ] {
        let CurveSurfaceIntersection::Components(parts) = plane.intersect_curve(&operand).unwrap()
        else {
            panic!("one closed span and one separate endpoint")
        };
        let [range] = parts.overlaps() else {
            panic!("one interval")
        };
        assert!(equal(range.start(), start));
        assert!(equal(range.end(), end));
        let [hit] = parts.points() else {
            panic!("one isolated endpoint")
        };
        assert!(equal(&hit.parameter, isolated));
        assert_eq!(hit.kind, CurveSurfaceContactKind::Simple);
    }
}
