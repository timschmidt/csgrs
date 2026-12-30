//! Plane cuts of single-cell NURBS graphs without a translated or bilinear profile.

use super::*;
use hypersolve::BivariatePolynomial;

/// Express a unit-square Bernstein net on `u ∈ [2,4]`, `v ∈ [−3,1]`.
/// The physical graph parameters are s=(u−2)/2 and t=(v+3)/4.
fn patch(coordinates: [BivariatePolynomial; 3], weight: BivariatePolynomial) -> Surface {
    let (points, weights) = tensor_fixture::tensor_net(coordinates, weight);
    let u = points[0].len();
    let v = points.len();
    let knots = |a: i32, b: i32, n| {
        let mut knots = vec![Real::from(a); n];
        knots.extend(vec![Real::from(b); n]);
        knots
    };
    Surface::nurbs(
        u - 1,
        v - 1,
        points,
        weights,
        knots(2, 4, u),
        knots(-3, 1, v),
    )
    .unwrap()
}

/// Check the two independent factors (2s−1)(2t−1) through their four
/// incident endpoints. The loop crosses s=1/2 at t=1/4 and t=3/4.
pub(crate) fn topology() {
    use SurfaceSurfaceIntersection as Hit;
    let plane = plane();
    let graph = |z| patch([x(), y(), z], one());
    let cross = graph(polynomial(vec![
        vec![1.into(), (-2).into()],
        vec![(-2).into(), 4.into()],
    ]));
    let sections = branches(plane.intersect_surface(&cross).unwrap());
    assert_eq!(sections.len(), 4);
    let mut visits = [0; 5];
    for section in &sections {
        check_correspondence(section, &plane, &cross);
        assert_eq!(section.polynomial_contact_exponent(), Some(1));
        let mut center = 0;
        for endpoint in [
            section.curve().domain().start(),
            section.curve().domain().end(),
        ] {
            let uv = section.second_pcurve().point_at(endpoint).unwrap();
            let ordinal = [(3, -1), (2, -1), (4, -1), (3, -3), (3, 1)]
                .into_iter()
                .position(|(u, v)| {
                    uv.coincides_with(&hypercurve::Point2::from_values(u, v).into())
                        .unwrap()
                })
                .unwrap();
            visits[ordinal] += 1;
            center += usize::from(ordinal == 0);
        }
        assert_eq!(center, 1);
    }
    assert_eq!(visits, [4, 1, 1, 1, 1]);

    let ring = graph(circle());
    let arcs = branches(plane.intersect_surface(&ring).unwrap());
    assert_eq!(arcs.len(), 2);
    for (arc, v) in arcs.iter().zip([-2, 0]) {
        check_correspondence(arc, &plane, &ring);
        let uv = arc.second_pcurve().point_at(&Real::from(3).into()).unwrap();
        assert!(
            uv.coincides_with(&hypercurve::Point2::from_values(3, v).into())
                .unwrap()
        );
    }

    let isolated = graph(polynomial(vec![
        vec![q(1, 2), (-1).into(), 1.into()],
        vec![(-1).into()],
        vec![1.into()],
    ]));
    let Hit::Point(point) = plane.intersect_surface(&isolated).unwrap() else {
        panic!("one isolated point")
    };
    assert!(
        point
            .coincides_with(&Point3::new(q(1, 2), q(1, 2), 0.into()).into())
            .unwrap()
    );
    let contained = graph(polynomial(Vec::new()));
    for (a, b, which) in [
        (&plane, &contained, SurfaceIntersectionOperand::Second),
        (&contained, &plane, SurfaceIntersectionOperand::First),
    ] {
        assert!(
            matches!(a.intersect_surface(b).unwrap(), Hit::ContainedSurface(side) if side == which)
        );
    }
    assert!(matches!(
        plane.intersect_surface(&graph(one())).unwrap(),
        Hit::None
    ));
}

/// A folded plane projection cannot authorize a complete section. An
/// exhausted or cancelled proof must leave the original sources retryable.
pub(crate) fn retry() {
    use hypersolve::work_budget::{CancellationToken, WorkKind, with_cancellable_budget};
    let plane = plane();
    let folded = polynomial(vec![vec![q(1, 4)], vec![(-1).into()], vec![1.into()]]);
    let fold = patch([folded, y(), circle()], one());
    assert!(matches!(
        plane.intersect_surface(&fold),
        Err(GeometryError::UnsupportedIntersection)
    ));
    let ring = patch([x(), y(), circle()], one());
    let run = || plane.intersect_surface(&ring);
    let mut observed = None;
    let denied = OperationContext::strict(WorkBudget::ZERO).evaluate(|| observed = run().err());
    let receipt = denied.result.unwrap_err();
    assert_eq!(observed, Some(GeometryError::WorkBudget(receipt)));
    let token = CancellationToken::new();
    let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        observed = run().err();
    });
    let receipt = cancelled.result.unwrap_err();
    assert_eq!(receipt.kind(), WorkKind::Cancellation);
    assert_eq!(observed, Some(GeometryError::WorkBudget(receipt)));
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let hit = hypercurve::evaluate_under(policy, run)
            .certified()
            .unwrap()
            .unwrap();
        assert_eq!(branches(hit).len(), 2);
    }
}

/// A graph with W=1+s and Z=(2s−1)² retains the double vertical
/// branch u=3. Recover both parameterizations and cut at y=1/2.
pub(crate) fn replay() {
    super::super::model_replay::in_both(
        "single_span_section_replay",
        "HYPERBREP_SINGLE_SPAN_INPUT",
        || {
            let weight = polynomial(vec![vec![1.into()], vec![1.into()]]);
            let height = polynomial(vec![vec![1.into()], vec![(-4).into()], vec![4.into()]]);
            let patch = patch(
                [
                    x().product(&weight).unwrap(),
                    y().product(&weight).unwrap(),
                    height,
                ],
                weight,
            );
            let plane = plane();
            let sections = branches(plane.intersect_surface(&patch).unwrap());
            let [section] = sections.as_slice() else {
                panic!("one double branch")
            };
            check_correspondence(section, &plane, &patch);
            assert_eq!(section.polynomial_contact_exponent(), Some(2));
            let trim = section
                .subcurve(&Real::from(-2), &Real::zero())
                .unwrap()
                .reversed()
                .unwrap();
            assert_eq!(trim.polynomial_contact_exponent(), Some(2));
            check_correspondence(&trim, &plane, &patch);
            model_and_replay(&sections, &patch, "single-span-vertical")
                .to_json()
                .unwrap()
        },
        |archive| {
            let model = RawModel::from_json(archive, &ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(model.to_json().unwrap(), archive);
            assert_eq!(model.curves().count(), 1);
            revalidate_recorded_images(
                &model,
                &[(1.into(), 0.into()), (1.into(), 0.into())],
                "single-span",
            );
            let mut surfaces = model.surfaces();
            let surface = surfaces.next().unwrap().geometry();
            let plane = surfaces.next().unwrap().geometry();
            let sections = branches(surface.intersect_surface(plane).unwrap());
            let [section] = sections.as_slice() else {
                panic!("one branch with swapped operands")
            };
            assert_eq!(section.polynomial_contact_exponent(), Some(2));
            for v in [-3, -1, 1] {
                let parameter = Real::from(v).into();
                let uv = section.first_pcurve().point_at(&parameter).unwrap();
                assert!(
                    uv.coincides_with(&hypercurve::Point2::from_values(3, v).into())
                        .unwrap()
                );
                let expected = Point3::new(q(1, 2), q(v + 3, 4), 0.into()).into();
                assert!(
                    section
                        .curve()
                        .point_at(&parameter)
                        .unwrap()
                        .coincides_with(&expected)
                        .unwrap()
                );
            }
            let knife = Surface::plane(
                Point3::new(0.into(), q(1, 2), 0.into()),
                Vector3::x(),
                Vector3::z(),
            )
            .unwrap();
            let CurveSurfaceIntersection::Points(hits) = knife
                .intersect_curve(model.curves().next().unwrap().geometry())
                .unwrap()
            else {
                panic!("one transverse contact")
            };
            assert_eq!(hits.len(), 1);
            assert!(
                hits[0]
                    .point
                    .coincides_with(&Point3::new(q(1, 2), q(1, 2), 0.into()).into())
                    .unwrap()
            );
        },
    );
}
