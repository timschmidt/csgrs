//! Fixtures for the cubic extrusion cut by the plane `z = x`.

use hyperbrep::*;
use hypercurve::{
    BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, Curve2, CurveParameter2, Point2 as Uv,
};

/// Construct an exact rational fixture coordinate with a nonzero denominator.
fn q(a: i32, b: i32) -> Real {
    (Real::from(a) / Real::from(b)).unwrap()
}
/// Isolate the root of `2t³ − 1` between 3/4 and 7/8, where the section reaches x = 1/2.
fn selected() -> CurveParameter2 {
    BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(vec![
                (-1).into(),
                0.into(),
                0.into(),
                2.into(),
            ])
            .unwrap(),
            BezierParameterInterval::try_new(q(3, 4), q(7, 8)).unwrap(),
        )
        .unwrap(),
    )
    .into()
}
/// Intersect a vertical extrusion of (t³, t, 0) with z = x to obtain (t³, t, t³).
/// Use either a clamped cubic NURBS or the unit-weight Bézier representation.
fn section(nurbs: bool) -> SurfaceIntersectionCurve {
    let points = (0..4)
        .map(|i| Point3::new(if i == 3 { 1.into() } else { 0.into() }, q(i, 3), 0.into()))
        .collect();
    let profile = if nurbs {
        Curve3::nurbs(
            3,
            points,
            vec![Real::one(); 4],
            vec![
                0.into(),
                0.into(),
                0.into(),
                0.into(),
                1.into(),
                1.into(),
                1.into(),
                1.into(),
            ],
        )
        .unwrap()
    } else {
        Curve3::rational_bezier(points, vec![Real::one(); 4]).unwrap()
    };
    let surface = Surface::extrusion(profile, Vector3::z()).unwrap();
    let plane = Surface::plane(
        Point3::origin(),
        Vector3::from_xyz(1.into(), 0.into(), 1.into()),
        Vector3::y(),
    )
    .unwrap();
    let SurfaceSurfaceIntersection::Curve(section) = surface.intersect_surface(&plane).unwrap()
    else {
        panic!("complete native section")
    };
    *section
}

/// Compare both selected UV images with independent affine images of the cubic root
/// on the original, reversed and restricted sections. Archive the chords starting
/// at those images and check the translated spatial vertex after reload.
/// Native runs can write the six source archives to `HYPERBREP_PCURVE_EVALUATION_ARTIFACT_DIR`.
pub fn selected_section_pcurves_preserve_images_and_replay() {
    let cutting = Surface::plane(
        Point3::new(q(1, 2), 0.into(), 0.into()),
        Vector3::y(),
        Vector3::z(),
    )
    .unwrap();
    let expected = [
        selected()
            .affine_point(1.into(), 0.into(), 0.into(), q(1, 2))
            .unwrap(),
        selected()
            .affine_point(0.into(), q(1, 2), 1.into(), 0.into())
            .unwrap(),
    ];
    for nurbs in [false, true] {
        let original = section(nurbs);
        for (index, trace) in [
            original.clone(),
            original.reversed().unwrap(),
            original.subcurve(&q(1, 4), &q(7, 8)).unwrap(),
        ]
        .into_iter()
        .enumerate()
        {
            let CurveSurfaceIntersection::Points(contacts) =
                cutting.intersect_curve(trace.curve()).unwrap()
            else {
                panic!("one selected contact")
            };
            assert_eq!(contacts.len(), 1);
            let contact = &contacts[0];
            assert!(contact.parameter.try_real().is_none());
            // The plane consumes the selected joint UV directly. Its point
            // agrees with the independent spatial section/cutting-plane result.
            let section_plane = Surface::plane(
                Point3::origin(),
                Vector3::from_xyz(1.into(), 0.into(), 1.into()),
                Vector3::y(),
            )
            .unwrap();
            let uv = trace.second_pcurve().point_at(&contact.parameter).unwrap();
            let surface_point = section_plane.point_at(&uv).unwrap();
            assert!(surface_point.try_coordinates().is_none());
            assert!(surface_point.coincides_with(&contact.point).unwrap());
            assert_eq!(
                surface_point
                    .compare_linear_form(&Vector3::x(), &q(1, 2))
                    .unwrap(),
                std::cmp::Ordering::Equal
            );
            let mut builder = ModelBuilder::new();
            builder.vertex(contact.point.clone()).unwrap();
            builder.curve(trace.curve().clone()).unwrap();
            for (pcurve, expected) in [trace.first_pcurve(), trace.second_pcurve()]
                .into_iter()
                .zip(&expected)
            {
                let image = pcurve.point_at(&contact.parameter).unwrap();
                assert!(image.coordinates().is_none());
                assert!(image.coincides_with(expected).unwrap());
                let chord = Curve2::try_line(image, Uv::from_values(4, 4).into()).unwrap();
                builder.pcurve(Pcurve::new(chord)).unwrap();
                assert!(matches!(
                    pcurve.point_at(&Real::from(-1).into()),
                    Err(GeometryError::ParameterOutsideDomain)
                ));
            }
            let json = builder.finish().unwrap().to_json().unwrap();
            #[cfg(not(target_arch = "wasm32"))]
            if let Ok(directory) = std::env::var("HYPERBREP_PCURVE_EVALUATION_ARTIFACT_DIR") {
                let directory = std::path::PathBuf::from(directory);
                std::fs::create_dir_all(&directory).unwrap();
                std::fs::write(
                    directory.join(format!("section-{nurbs}-{index}.json")),
                    &json,
                )
                .unwrap();
            }
            #[cfg(target_arch = "wasm32")]
            let _ = index;

            for _ in 0..3 {
                let restored = RawModel::from_json(&json, &ArchiveLimits::default())
                    .unwrap()
                    .validate()
                    .unwrap();
                assert_eq!(restored.to_json().unwrap(), json);
                assert_eq!(restored.pcurves().count(), expected.len());
                for (pcurve, expected) in restored.pcurves().zip(&expected) {
                    assert!(pcurve.curve().start().coincides_with(expected).unwrap());
                }
                let transform = Matrix4::from_row_major([
                    1.into(),
                    0.into(),
                    0.into(),
                    4.into(),
                    0.into(),
                    1.into(),
                    0.into(),
                    (-2).into(),
                    0.into(),
                    0.into(),
                    1.into(),
                    1.into(),
                    0.into(),
                    0.into(),
                    0.into(),
                    1.into(),
                ]);
                let moved = restored.transformed(&transform).unwrap();
                let moved =
                    RawModel::from_json(&moved.to_json().unwrap(), &ArchiveLimits::default())
                        .unwrap()
                        .validate()
                        .unwrap();
                assert!(
                    contact
                        .point
                        .transformed(&transform)
                        .unwrap()
                        .coincides_with(moved.vertices().next().unwrap().point())
                        .unwrap()
                );
            }
        }
    }
}

/// Exhaust a zero work budget, then require the same selected image and a
/// certified receipt under strict, approximate and strict policies in succession.
pub fn selected_evaluation_policy_budget_and_recovery() {
    let trace = section(false);
    let plane = Surface::plane(
        Point3::new(q(1, 2), 0.into(), 0.into()),
        Vector3::y(),
        Vector3::z(),
    )
    .unwrap();
    let evaluate = || -> GeometryResult<hypercurve::CurvePoint2> {
        let CurveSurfaceIntersection::Points(points) = plane.intersect_curve(trace.curve())? else {
            panic!("one selected section contact")
        };
        trace.first_pcurve().point_at(&points[0].parameter)
    };
    let denied = OperationContext::strict(WorkBudget::ZERO).evaluate(evaluate);
    assert_eq!(denied.result.unwrap_err().limit(), 0);
    let expected = selected()
        .affine_point(1.into(), 0.into(), 0.into(), q(1, 2))
        .unwrap();
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
        hypercurve::PredicatePolicy::STRICT,
    ] {
        let result = hypercurve::evaluate_under(policy, || {
            let image = evaluate().unwrap();
            assert!(image.coincides_with(&expected).unwrap());
        });
        assert_eq!(result.certainty(), hypercurve::CurveCertainty::Certified);
    }
}

/// In the extrusion chart the image is (t,t³). The plane chart exchanges
/// the coordinates. At the upper cut t³ = 1/2 and the lower cut is t = 1/4.
fn endpoints(plane: bool) -> [hypercurve::CurvePoint2; 2] {
    if plane {
        [
            Uv::new(q(1, 64), q(1, 4)).into(),
            selected()
                .affine_point(0.into(), q(1, 2), 1.into(), 0.into())
                .unwrap(),
        ]
    } else {
        [
            Uv::new(q(1, 4), q(1, 64)).into(),
            selected()
                .affine_point(1.into(), 0.into(), 0.into(), q(1, 2))
                .unwrap(),
        ]
    }
}

/// Save both directions of the graph and its plane projection, for each
/// profile family. Reversal of this selected interval sends s to −s.
pub fn carrier_archive() -> String {
    let mut builder = ModelBuilder::new();
    for nurbs in [false, true] {
        let trace = section(nurbs);
        for (plane, map) in [(false, trace.first_pcurve()), (true, trace.second_pcurve())] {
            let part = map.subcurve(&q(1, 4).into(), &selected().into()).unwrap();
            for chart in [part.clone(), part.reversed().unwrap()] {
                let materialized = chart.materialize().unwrap();
                let (first, last) = materialized.curve().parameter_endpoints();
                for (local, spatial) in [
                    (first, chart.domain().start()),
                    (last, chart.domain().end()),
                ] {
                    let value = materialized.spatial_parameter_at(local).unwrap();
                    assert_eq!(value.compare(spatial).unwrap(), std::cmp::Ordering::Equal);
                    let point = materialized.curve().point_at(local).unwrap();
                    assert!(
                        point
                            .coincides_with(&chart.point_at(spatial).unwrap())
                            .unwrap()
                    );
                }
                assert!(matches!(
                    materialized.spatial_parameter_at(&Real::one().into()),
                    Err(GeometryError::ParameterOutsideDomain)
                ));
                let local = q(1, 2).into();
                let mid = materialized.spatial_parameter_at(&local).unwrap();
                let expected = if plane {
                    Uv::new(q(1, 8), q(1, 2))
                } else {
                    Uv::new(q(1, 2), q(1, 8))
                };
                assert!(
                    chart
                        .point_at(&mid)
                        .unwrap()
                        .coincides_with(&expected.into())
                        .unwrap()
                );
                builder
                    .pcurve(Pcurve::new(materialized.curve().clone()))
                    .unwrap();
            }
        }
    }
    builder.finish().unwrap().to_json().unwrap()
}

/// Rebuild the cubic selector independently and check both directed
/// endpoint images, the interior and byte-stable native reserialization.
pub fn check_carrier_archive(document: &str) {
    let model = RawModel::from_json(document, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(model.pcurves().count(), 8);
    for (i, chart) in model.pcurves().enumerate() {
        let plane = i % 4 >= 2;
        let mut expected = endpoints(plane);
        if i % 2 == 1 {
            expected.reverse();
        }
        for (actual, point) in [chart.curve().start(), chart.curve().end()]
            .into_iter()
            .zip(expected)
        {
            assert!(actual.coincides_with(&point).unwrap());
        }
        let mid = chart.point_at(&q(1, 2).into()).unwrap();
        let point = if plane {
            Uv::new(q(1, 8), q(1, 2))
        } else {
            Uv::new(q(1, 2), q(1, 8))
        };
        assert!(mid.coincides_with(&point.into()).unwrap());
    }
    assert_eq!(model.to_json().unwrap(), document);
}

/// Both ambient policies must certify the same eight carrier definitions.
pub fn selected_section_carriers() {
    let mut previous = None;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let json = hypercurve::evaluate_under(policy, carrier_archive)
            .certified()
            .unwrap();
        check_carrier_archive(&json);
        if let Some(first) = previous.replace(json.clone()) {
            assert_eq!(first, json);
        }
    }
}
