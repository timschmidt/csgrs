//! Whole-image validation of generated tensor-image edges against their
//! retained tensor pcurves, through replay and affine transport.
//!
//! Generated branches come from the perpendicular cylinders x² + y² = 1
//! and y² + z² = 2. Authored graphs exercise trims, knot charts and
//! spatial incidence on weighted patches independent of those cylinders.

use hyperbrep::*;

/// Form an exact chart coordinate or weight with a nonzero integer denominator.
fn q(n: i64, d: i64) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Build a spatial control in the same Cartesian frame as the patch.
fn p(x: Real, y: Real, z: Real) -> Point3 {
    Point3::new(x, y, z)
}

/// Extrude a rational quadratic arc of y²+z²=2 from x=−2 to x=2.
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

/// Require both spatial branches of the unit z-axis cylinder on the rational patch.
fn branches() -> Vec<SurfaceIntersectionCurve> {
    let cylinder = Surface::cylinder(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        1.into(),
    )
    .unwrap();
    match cylinder.intersect_surface(&cylinder_patch()).unwrap() {
        SurfaceSurfaceIntersection::Curves(curves) => {
            assert_eq!(curves.len(), 2, "the two x branches meet at (0,1,1)");
            curves
        }
        other => panic!("two branches required, found {other:?}"),
    }
}

/// Stages one edge per branch on the patch with the retained tensor pcurves,
/// optionally pairing each edge with another branch's pcurve.
fn validate(
    sections: &[SurfaceIntersectionCurve],
    surface: &Surface,
    pcurve_of: impl Fn(usize) -> usize,
) -> Vec<Result<(), BuildError>> {
    let mut builder = ModelBuilder::new();
    let support = builder.surface(surface.clone()).unwrap();
    let mut results = Vec::new();
    for (index, section) in sections.iter().enumerate() {
        let curve = section.curve();
        let a = builder
            .vertex(curve.point_at(curve.domain().start()).unwrap())
            .unwrap();
        let b = builder
            .vertex(curve.point_at(curve.domain().end()).unwrap())
            .unwrap();
        let source = builder.curve(curve.clone()).unwrap();
        let edge = builder
            .edge(&a, &b, &source, curve.domain().clone())
            .unwrap();
        let materialized = sections[pcurve_of(index)]
            .second_pcurve()
            .materialize()
            .unwrap();
        let (scale, offset) = materialized.correspondence().affine_coefficients().unwrap();
        let pcurve = builder
            .pcurve(Pcurve::new(materialized.curve().clone()))
            .unwrap();
        results.push(builder.validate_edge_image(
            &edge,
            Direction::Forward,
            &pcurve,
            ParameterCorrespondence::affine(scale.clone(), offset.clone()).unwrap(),
            &support,
        ));
    }
    results
}

/// Validate each complete branch with the parameter curve retained for that same branch.
#[test]
fn generated_branches_validate_against_their_tensor_pcurves() {
    let sections = branches();
    for result in validate(&sections, &cylinder_patch(), |index| index) {
        result.unwrap();
    }
}

/// Exchanging branch pcurves breaks the start correspondence. Translating
/// the patch preserves the parameter data but changes the spatial image.
#[test]
fn mismatched_pcurves_and_tensors_are_rejected() {
    let sections = branches();
    for result in validate(&sections, &cylinder_patch(), |index| 1 - index) {
        assert_eq!(
            result,
            Err(BuildError::ParameterCorrespondenceMismatch {
                endpoint: Endpoint::Start
            })
        );
    }
    let shifted = Surface::rational_bezier(
        [
            (q(7, 5), q(1, 5), Real::one()),
            (q(5, 4), q(5, 4), q(4, 5)),
            (q(1, 5), q(7, 5), Real::one()),
        ]
        .iter()
        .map(|(y, z, _)| {
            vec![
                p((-2).into(), y.clone(), z.clone() + Real::one()),
                p(2.into(), y.clone(), z.clone() + Real::one()),
            ]
        })
        .collect(),
        vec![
            vec![Real::one(); 2],
            vec![q(4, 5), q(4, 5)],
            vec![Real::one(); 2],
        ],
    )
    .unwrap();
    for result in validate(&sections, &shifted, |index| index) {
        assert_eq!(result, Err(BuildError::EdgeUseSupportMismatch));
    }
}

/// A validated model with both branch edges and their tensor pcurves replays
/// from JSON. On the transformed patch, use the replayed curve and pcurve
/// records and recheck the original pcurves using the same parameter correspondences.
#[test]
fn validated_edges_replay_and_transform() {
    let sections = branches();
    let mut builder = ModelBuilder::new();
    let support = builder.surface(cylinder_patch()).unwrap();
    let mut original_images = Vec::new();
    for section in &sections {
        let curve = section.curve();
        let a = builder
            .vertex(curve.point_at(curve.domain().start()).unwrap())
            .unwrap();
        let b = builder
            .vertex(curve.point_at(curve.domain().end()).unwrap())
            .unwrap();
        let source = builder.curve(curve.clone()).unwrap();
        let edge = builder
            .edge(&a, &b, &source, curve.domain().clone())
            .unwrap();
        let materialized = section.second_pcurve().materialize().unwrap();
        let (scale, offset) = materialized.correspondence().affine_coefficients().unwrap();
        let original_pcurve = Pcurve::new(materialized.curve().clone());
        let pcurve = builder.pcurve(original_pcurve.clone()).unwrap();
        let correspondence =
            ParameterCorrespondence::affine(scale.clone(), offset.clone()).unwrap();
        builder
            .validate_edge_image(
                &edge,
                Direction::Forward,
                &pcurve,
                correspondence.clone(),
                &support,
            )
            .unwrap();
        original_images.push((original_pcurve, correspondence));
    }
    let model = builder.finish().unwrap();
    let json = model.to_json().unwrap();
    let cold = RawModel::from_json(&json, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(cold.to_json().unwrap(), json);
    // Uniform scale 2, rotation by (3/5, 4/5) about z, translation (1, 2, 3).
    let transform = Matrix4::from_row_major([
        q(6, 5),
        q(-8, 5),
        0.into(),
        1.into(),
        q(8, 5),
        q(6, 5),
        0.into(),
        2.into(),
        0.into(),
        0.into(),
        2.into(),
        3.into(),
        0.into(),
        0.into(),
        0.into(),
        1.into(),
    ]);
    let mapped = cold.transformed(&transform).unwrap();
    let surface = mapped.surfaces().next().unwrap().geometry().clone();
    assert_eq!(mapped.edges().len(), 2);
    assert_eq!(mapped.pcurves().len(), 2);
    let mut builder = ModelBuilder::new();
    let support = builder.surface(surface).unwrap();
    for ((edge_record, pcurve_record), (original_pcurve, correspondence)) in
        mapped.edges().zip(mapped.pcurves()).zip(original_images)
    {
        let curve = edge_record.curve().geometry().clone();
        let a = builder.vertex(edge_record.start().point().clone()).unwrap();
        let b = builder.vertex(edge_record.end().point().clone()).unwrap();
        let domain = edge_record.domain().clone();
        let source = builder.curve(curve).unwrap();
        let edge = builder.edge(&a, &b, &source, domain).unwrap();
        for geometry in [pcurve_record.geometry().clone(), original_pcurve] {
            let pcurve = builder.pcurve(geometry).unwrap();
            builder
                .validate_edge_image(
                    &edge,
                    Direction::Forward,
                    &pcurve,
                    correspondence.clone(),
                    &support,
                )
                .unwrap();
        }
    }
}

/// The identity patch has a bounded UV chart even though its supporting plane extends forever.
fn identity_patch() -> Surface {
    Surface::rational_bezier(
        [0, 1]
            .map(|v| [0, 1].map(|u| p(u.into(), v.into(), 0.into())).to_vec())
            .to_vec(),
        vec![vec![Real::one(); 2]; 2],
    )
    .unwrap()
}

/// Unit-weight quadratic with u=t. Its middle control is twice the peak
/// height when the endpoint heights are zero.
fn graph(heights: [i64; 3]) -> (hypercurve::Curve2, Curve3) {
    let uv = heights
        .iter()
        .enumerate()
        .map(|(i, v)| hypercurve::Point2::new(q(i as i64, 2), (*v).into()))
        .collect();
    let xyz = heights
        .iter()
        .enumerate()
        .map(|(i, v)| p(q(i as i64, 2), (*v).into(), Real::zero()))
        .collect();
    (
        hypercurve::RationalBezier2::try_new(uv, vec![Real::one(); 3])
            .unwrap()
            .try_into()
            .unwrap(),
        Curve3::rational_bezier(xyz, vec![Real::one(); 3]).unwrap(),
    )
}

/// Check the actual directed trim of a rational spatial edge against its UV graph.
fn graph_agreement(
    surface: &Surface,
    curve: &Curve3,
    uv: hypercurve::Curve2,
    range: ParameterRange,
    correspondence: ParameterCorrespondence,
) -> Result<(), BuildError> {
    let direction = if uv
        .parameter_endpoints()
        .0
        .compare(uv.parameter_endpoints().1)
        .unwrap()
        .is_lt()
    {
        Direction::Forward
    } else {
        Direction::Reversed
    };
    directed_graph_agreement(surface, curve, uv, range, direction, correspondence)
}

/// Stage the edge independently of its pcurve and check the requested traversal.
fn directed_graph_agreement(
    surface: &Surface,
    curve: &Curve3,
    uv: hypercurve::Curve2,
    range: ParameterRange,
    direction: Direction,
    correspondence: ParameterCorrespondence,
) -> Result<(), BuildError> {
    let mut model = ModelBuilder::new();
    let a = model
        .vertex(curve.point_at(range.start()).unwrap())
        .unwrap();
    let b = model.vertex(curve.point_at(range.end()).unwrap()).unwrap();
    let c = model.curve(curve.clone()).unwrap();
    let edge = model.edge(&a, &b, &c, range).unwrap();
    let support = model.surface(surface.clone()).unwrap();
    let uv = model.pcurve(Pcurve::new(uv)).unwrap();
    model.validate_edge_image(&edge, direction, &uv, correspondence, &support)
}

/// A control hull extending to v=2 still traces only v=4t(1-t) <= 1.
/// A height of four produces a real chart escape. Test both unsplit and trimmed lifts.
#[test]
fn tensor_lift_decides_the_curve_instead_of_its_control_hull() {
    let surface = identity_patch();
    for (height, valid) in [(2, true), (4, false)] {
        let (uv, _) = graph([0, height, 0]);
        let result = Curve3::tensor_image(surface.clone(), uv.clone());
        if valid {
            let mut model = ModelBuilder::new();
            model.curve(result.unwrap()).unwrap();
            let json = model.finish().unwrap().to_json().unwrap();
            let cold = RawModel::from_json(&json, &ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            let middle = cold
                .curves()
                .next()
                .unwrap()
                .geometry()
                .point_at(&q(1, 2).into())
                .unwrap();
            assert_eq!(
                middle.try_coordinates(),
                Some(&p(q(1, 2), Real::one(), Real::zero()))
            );
        } else {
            assert_eq!(
                result.unwrap_err(),
                GeometryError::SurfaceParameterOutsideDomain
            );
        }
        let trim = uv
            .restrict_source(
                hypercurve::CurveParameterRange2::try_new(Real::zero().into(), q(1, 8).into())
                    .unwrap(),
            )
            .unwrap();
        Curve3::tensor_image(surface.clone(), trim).unwrap();
    }
}

/// The complete parabola escapes at t=1/2 while its first eighth stays in
/// the patch. An authored trim retains that interval in either traversal.
#[test]
fn tensor_edge_domain_follows_the_retained_uv_interval() {
    let surface = identity_patch();
    let (uv, curve) = graph([0, 4, 0]);
    assert_eq!(
        graph_agreement(
            &surface,
            &curve,
            uv.clone(),
            curve.domain().clone(),
            ParameterCorrespondence::identity()
        ),
        Err(BuildError::Geometry(
            GeometryError::SurfaceParameterOutsideDomain
        ))
    );
    let end = q(1, 8);
    let range = ParameterRange::new(Real::zero().into(), end.clone().into()).unwrap();
    let trim = uv
        .restrict_source(
            hypercurve::CurveParameterRange2::try_new(Real::zero().into(), end.into()).unwrap(),
        )
        .unwrap();
    for path in [trim.clone(), trim.reversed().unwrap()] {
        graph_agreement(
            &surface,
            &curve,
            path,
            range.clone(),
            ParameterCorrespondence::identity(),
        )
        .unwrap();
    }
}

/// The source starts outside the patch. Its final half, v=2(1-t)^2,
/// is entirely inside, including after reversal. A spatial control change
/// in the interior must still invalidate the parameterized identity.
#[test]
fn trimmed_affine_graph_can_start_outside_its_patch_before_restriction() {
    let surface = identity_patch();
    let (uv, curve) = graph([2, 0, 0]);
    let trim = uv
        .restrict_source(
            hypercurve::CurveParameterRange2::try_new(q(1, 2).into(), Real::one().into()).unwrap(),
        )
        .unwrap();
    let range = ParameterRange::new(q(1, 2).into(), Real::one().into()).unwrap();
    let twisted = Curve3::rational_bezier(
        vec![
            p(0.into(), 2.into(), 2.into()),
            p(q(1, 2), 0.into(), (-1).into()),
            p(1.into(), 0.into(), 0.into()),
        ],
        vec![Real::one(); 3],
    )
    .unwrap();
    for path in [trim.clone(), trim.reversed().unwrap()] {
        graph_agreement(
            &surface,
            &curve,
            path.clone(),
            range.clone(),
            ParameterCorrespondence::identity(),
        )
        .unwrap();
        assert_eq!(
            graph_agreement(
                &surface,
                &twisted,
                path,
                range.clone(),
                ParameterCorrespondence::identity()
            ),
            Err(BuildError::EdgeUseSupportMismatch)
        );
    }
}

/// The native pcurve starts at spatial parameter 1/2, and the retained use
/// starts at 3/4. Its source proof needs the corresponding subcurve of the
/// spatial Bézier before the patch-domain check on the smaller UV interval.
#[test]
fn restricted_graph_allows_a_proper_affine_edge_interval() {
    let surface = identity_patch();
    let (_, curve) = graph([8, 0, 0]);
    let uv = hypercurve::Curve2::try_from(
        hypercurve::RationalBezier2::try_new(
            vec![
                hypercurve::Point2::new(q(1, 2), 2.into()),
                hypercurve::Point2::new(q(3, 4), 0.into()),
                hypercurve::Point2::from_values(1, 0),
            ],
            vec![Real::one(); 3],
        )
        .unwrap(),
    )
    .unwrap();
    let trim = uv
        .restrict_source(
            hypercurve::CurveParameterRange2::try_new(q(1, 2).into(), Real::one().into()).unwrap(),
        )
        .unwrap();
    let range = ParameterRange::new(q(3, 4).into(), Real::one().into()).unwrap();
    for path in [trim.clone(), trim.reversed().unwrap()] {
        graph_agreement(
            &surface,
            &curve,
            path,
            range.clone(),
            ParameterCorrespondence::affine(q(1, 2), q(1, 2)).unwrap(),
        )
        .unwrap();
    }
}

/// A NURBS chart can have different nonunit knot ranges on each axis.
/// The quadratic peaks at 12 or 14 with both endpoints on the lower side 10.
#[test]
fn rational_graph_uses_the_authored_nurbs_chart() {
    let knots = |a: i64, b: i64| vec![a.into(), a.into(), b.into(), b.into()];
    let surface = Surface::nurbs(
        1,
        1,
        [10, 12]
            .map(|v| [2, 6].map(|u| p(u.into(), v.into(), 0.into())).to_vec())
            .to_vec(),
        vec![vec![Real::one(); 2]; 2],
        knots(2, 6),
        knots(10, 12),
    )
    .unwrap();
    let curve_knots = vec![2.into(), 2.into(), 2.into(), 6.into(), 6.into(), 6.into()];
    for (middle, valid) in [(14, true), (18, false)] {
        let controls = [(2, 10), (4, middle), (6, 10)];
        let uv = hypercurve::Curve2::try_nurbs(
            2,
            controls
                .map(|(u, v)| hypercurve::Point2::from_values(u, v))
                .to_vec(),
            vec![Real::one(); 3],
            curve_knots.clone(),
        )
        .unwrap();
        let curve = Curve3::nurbs(
            2,
            controls
                .map(|(u, v)| p(u.into(), v.into(), 0.into()))
                .to_vec(),
            vec![Real::one(); 3],
            curve_knots.clone(),
        )
        .unwrap();
        let outcome = graph_agreement(
            &surface,
            &curve,
            uv,
            curve.domain().clone(),
            ParameterCorrespondence::identity(),
        );
        if valid {
            outcome.unwrap();
        } else {
            assert_eq!(
                outcome,
                Err(BuildError::Geometry(
                    GeometryError::SurfaceParameterOutsideDomain
                ))
            );
        }
    }
}

/// On S(u,v)=(u,v,uv), the last half of (t,2(1-t)^2) is in the patch.
/// The spatial quartic controls are the degree-elevated Bernstein forms
/// of t, 2(1-t)^2 and 2t(1-t)^2.
#[test]
fn restricted_bilinear_graph_keeps_its_nonplanar_support() {
    let patch = Surface::rational_bezier(
        [0, 1]
            .map(|v| {
                [0, 1]
                    .map(|u| p(u.into(), v.into(), (u * v).into()))
                    .to_vec()
            })
            .to_vec(),
        vec![vec![Real::one(); 2]; 2],
    )
    .unwrap();
    let (uv, _) = graph([2, 0, 0]);
    let curve = Curve3::rational_bezier(
        vec![
            p(0.into(), 2.into(), 0.into()),
            p(q(1, 4), 1.into(), q(1, 2)),
            p(q(1, 2), q(1, 3), q(1, 3)),
            p(q(3, 4), 0.into(), 0.into()),
            p(1.into(), 0.into(), 0.into()),
        ],
        vec![Real::one(); 5],
    )
    .unwrap();
    let trim = uv
        .restrict_source(
            hypercurve::CurveParameterRange2::try_new(q(1, 2).into(), Real::one().into()).unwrap(),
        )
        .unwrap();
    let range = ParameterRange::new(q(1, 2).into(), Real::one().into()).unwrap();
    for path in [trim.clone(), trim.reversed().unwrap()] {
        graph_agreement(
            &patch,
            &curve,
            path,
            range.clone(),
            ParameterCorrespondence::identity(),
        )
        .unwrap();
    }
}

/// A quadratic NURBS with interior knot 3 and domain [2, 6] reproduces
/// x = u at Greville controls 2, 5/2, 9/2, 6. Displacing an interior
/// control or changing its weight keeps the endpoints and straight
/// image but invalidates the affine parameter correspondence.
#[test]
fn line_on_tensor_requires_affine_speed_across_knot_spans() {
    use hypercurve::{LineSeg2, Point2};
    let line = Curve3::line(
        p(2.into(), 10.into(), 0.into()),
        p(6.into(), 10.into(), 0.into()),
    )
    .unwrap();
    for (second, weight, valid) in [(q(5, 2), 1, true), (q(5, 2), 2, false), (q(8, 3), 1, false)] {
        let xs = [2.into(), second, q(9, 2), 6.into()];
        let surface = Surface::nurbs(
            2,
            1,
            [10, 12]
                .map(|y| {
                    xs.iter()
                        .map(|x| p(x.clone(), y.into(), 0.into()))
                        .collect()
                })
                .to_vec(),
            vec![vec![1.into(), weight.into(), 1.into(), 1.into()]; 2],
            [2, 2, 2, 3, 6, 6, 6].map(Real::from).to_vec(),
            [10, 10, 12, 12].map(Real::from).to_vec(),
        )
        .unwrap();
        let validate = |start: Real, end: Real| {
            let at = |t: &Real| Point2::new(Real::from(2) + Real::from(4) * t, 10.into());
            graph_agreement(
                &surface,
                &line,
                LineSeg2::try_new(at(&start), at(&end))
                    .unwrap()
                    .try_into()
                    .unwrap(),
                ParameterRange::new(start.clone().into(), end.clone().into()).unwrap(),
                ParameterCorrespondence::affine(end - &start, start).unwrap(),
            )
        };
        let result = validate(Real::zero(), Real::one());
        if valid {
            result.unwrap();
            validate(q(1, 8), q(7, 8)).unwrap();
        } else {
            assert_eq!(result, Err(BuildError::EdgeUseSupportMismatch));
        }
    }
}

/// A rank-one weight matrix maps unit coordinates to (2u/(1+u), 3v/(1+2v)).
/// The spatial projection (t, 1/2) therefore has u=t/(2-t), v=1/4.
/// Elevate its homogeneous line to degree four to match the product of the
/// two quadratic inverse denominators. Apply the native chart’s scale and offset last.
fn projective_section(spline: bool) -> (Surface, hypercurve::Curve2) {
    let controls = [0, 1]
        .map(|v| [0, 1].map(|u| p(u.into(), v.into(), 0.into())).to_vec())
        .to_vec();
    let weights = vec![vec![1.into(), 2.into()], vec![3.into(), 6.into()]];
    let surface = if spline {
        Surface::nurbs(
            1,
            1,
            controls,
            weights,
            vec![2.into(), 2.into(), 5.into(), 5.into()],
            vec![(-3).into(), (-3).into(), 7.into(), 7.into()],
        )
    } else {
        Surface::rational_bezier(controls, weights)
    }
    .unwrap();
    let points = (0..=4)
        .map(|i| {
            let u = q(i, 8 - i);
            if spline {
                hypercurve::Point2::new(Real::from(2) + Real::from(3) * u, q(-1, 2))
            } else {
                hypercurve::Point2::new(u, q(1, 4))
            }
        })
        .collect();
    let uv =
        hypercurve::RationalBezier2::try_new(points, (0..=4).map(|i| Real::from(8 - i)).collect())
            .unwrap();
    (surface, uv.try_into().unwrap())
}

/// Lift the middle control away from the plane while keeping both ends and
/// the entire orthogonal projection fixed. The normal residual is 2h t(1-t).
fn lifted_section(height: Real) -> Curve3 {
    Curve3::rational_bezier(
        vec![
            p(0.into(), q(1, 2), 0.into()),
            p(q(1, 2), q(1, 2), height),
            p(1.into(), q(1, 2), 0.into()),
        ],
        vec![Real::one(); 3],
    )
    .unwrap()
}

/// Every height gives the same projected UV controls. Only the planar edge
/// agrees with the surface in space.
#[test]
fn projective_inverse_requires_spatial_incidence_in_both_directions() {
    for spline in [false, true] {
        let (surface, uv) = projective_section(spline);
        for (path, direction, map) in [
            (
                uv.clone(),
                Direction::Forward,
                ParameterCorrespondence::identity(),
            ),
            (
                uv.reversed().unwrap(),
                Direction::Reversed,
                ParameterCorrespondence::affine((-1).into(), 1.into()).unwrap(),
            ),
        ] {
            let check = |height| {
                let curve = lifted_section(height);
                directed_graph_agreement(
                    &surface,
                    &curve,
                    path.clone(),
                    curve.domain().clone(),
                    direction,
                    map.clone(),
                )
            };
            check(Real::zero()).unwrap();
            for h in [Real::one(), -Real::one(), "1e-1000".parse().unwrap()] {
                assert_eq!(
                    check(h),
                    Err(BuildError::EdgeUseSupportMismatch),
                    "{spline:?} {direction:?}"
                );
            }
        }
    }
}

/// An undecided control height must not certify a projection or prove
/// disagreement. Reusing the same curve after refinement proves exclusion.
#[test]
fn projective_inverse_retries_an_undecided_plane_residual() {
    let tiny: Real = "1e-2000".parse().unwrap();
    let height = (Real::pi() + &tiny + &tiny).exp().unwrap() - (Real::pi() + tiny).exp().unwrap();
    let curve = lifted_section(height.clone());
    let (surface, uv) = projective_section(true);
    let check = || {
        graph_agreement(
            &surface,
            &curve,
            uv.clone(),
            curve.domain().clone(),
            ParameterCorrespondence::identity(),
        )
    };
    assert!(matches!(
        check(),
        Err(BuildError::Geometry(
            GeometryError::PredicateUnresolved { .. }
        ))
    ));
    assert!(matches!(
        hypercurve::provisional(check).into_unverified(),
        Err(BuildError::Geometry(
            GeometryError::PredicateUnresolved { .. }
        ))
    ));
    assert_eq!(
        height.refine_sign_until(-8192),
        Some(hyperreal::RealSign::Positive)
    );
    assert_eq!(check(), Err(BuildError::EdgeUseSupportMismatch));
}

/// Rotate the plane and its normal together. The serialized records have
/// no edge-use certificate, so a new builder must decide incidence again.
#[test]
fn projective_inverse_rechecks_the_spatial_plane_after_transform_and_replay() {
    let (surface, uv) = projective_section(true);
    let mut builder = ModelBuilder::new();
    builder.surface(surface).unwrap();
    builder.pcurve(Pcurve::new(uv)).unwrap();
    for height in [Real::zero(), Real::one()] {
        builder.curve(lifted_section(height)).unwrap();
    }
    let map = Matrix4::from_row_major(
        [3, 0, -4, 7, 0, 5, 0, -2, 4, 0, 3, 11, 0, 0, 0, 1].map(Real::from),
    );
    let model = builder.finish().unwrap().transformed(&map).unwrap();
    let json = model.to_json().unwrap();
    let cold = RawModel::from_json(&json, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(cold.to_json().unwrap(), json);
    let patch = cold.surfaces().next().unwrap().geometry();
    let chart = cold.pcurves().next().unwrap().geometry().curve();
    assert_eq!(cold.curves().len(), 2);
    for (index, record) in cold.curves().enumerate() {
        let curve = record.geometry();
        let result = graph_agreement(
            patch,
            curve,
            chart.clone(),
            curve.domain().clone(),
            ParameterCorrespondence::identity(),
        );
        if index == 0 {
            result.unwrap();
        } else {
            assert_eq!(result, Err(BuildError::EdgeUseSupportMismatch));
        }
    }
}
