//! Selected chart regression cases; the affine equations are independent oracles.

use super::*;
use hypercurve::{
    BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, CurveParameter2, CurveParameterRange2, QuadraticBezier2,
};

/// Construct a small exact ratio for parameter and coordinate expectations.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Isolate the unique real cube root of one half between 3/4 and 7/8.
pub(super) fn selected() -> CurveParameter2 {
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

/// Restrict the parabola (t,t²) from 1/4 through the selected cubic parameter.
fn retained() -> SurfaceIntersectionPcurve {
    let curve = Curve2::try_from(QuadraticBezier2::new(
        CurvePoint2::from_values(0, 0),
        CurvePoint2::new(q(1, 2), 0.into()),
        CurvePoint2::from_values(1, 1),
    ))
    .unwrap()
    .restrict_source(CurveParameterRange2::try_new(q(1, 4).into(), selected()).unwrap())
    .unwrap();
    SurfaceIntersectionPcurve::retained_curve(curve).unwrap()
}

/// Materialize the retained parabola while its upper endpoint has only a root selection.
#[test]
fn selected_retained_pcurve_materializes() {
    assert!(retained().materialize().is_ok());
}

/// Replay the represented restriction in original, reversed and trimmed-then-reversed charts.
#[test]
fn represented_retained_pcurves_keep_directed_parameter_correspondence() {
    let curve = Curve2::try_from(QuadraticBezier2::new(
        CurvePoint2::from_values(0, 0),
        CurvePoint2::new(q(1, 2), 0.into()),
        CurvePoint2::from_values(1, 1),
    ))
    .unwrap()
    .restrict_source(CurveParameterRange2::try_new(q(1, 4).into(), q(3, 4).into()).unwrap())
    .unwrap();
    let original = SurfaceIntersectionPcurve::retained_curve(curve).unwrap();
    for mapping in [
        original.clone(),
        original.reversed().unwrap(),
        original
            .subcurve(&q(3, 8).into(), &q(5, 8).into())
            .unwrap()
            .reversed()
            .unwrap(),
    ] {
        verify_selected_mapping(&mapping);
    }
}

/// Materialize both constant-axis choices with a selected endpoint and negative spatial-to-source slope.
#[test]
fn selected_iso_pcurve_materializes() {
    let domain = retained().domain;
    for axis in [TensorAxis::U, TensorAxis::V] {
        assert!(
            SurfaceIntersectionPcurve::tensor_iso(
                domain.clone(),
                3.into(),
                axis,
                (-2).into(),
                5.into(),
            )
            .materialize()
            .is_ok()
        );
    }
}

/// Compare both mapped endpoints and their spatial parameters, check the retained parabola at an interior point and validate native archive replay.
fn verify_selected_mapping(mapping: &SurfaceIntersectionPcurve) {
    let materialized = mapping.materialize().unwrap();
    if matches!(
        mapping.mapping,
        SurfaceIntersectionPcurveMapping::RetainedCurve { .. }
    ) {
        // The authored source is (t,t²); this is a separately derived point.
        let local = q(1, 2).into();
        assert!(
            materialized
                .curve()
                .point_at(&local)
                .unwrap()
                .coincides_with(&CurvePoint2::new(q(1, 2), q(1, 4)).into())
                .unwrap()
        );
        let expected = ((q(1, 2) - &mapping.source_offset) / &mapping.source_scale).unwrap();
        assert_eq!(
            materialized
                .spatial_parameter_at(&local)
                .unwrap()
                .compare(&expected.into())
                .unwrap(),
            Ordering::Equal
        );
    }
    let (first, last) = materialized.curve().parameter_endpoints();
    for (local, spatial) in [
        (first, mapping.domain.start()),
        (last, mapping.domain.end()),
    ] {
        assert_eq!(
            materialized
                .spatial_parameter_at(local)
                .unwrap()
                .compare(spatial)
                .unwrap(),
            Ordering::Equal
        );
        let source = spatial
            .curve_parameter()
            .affine_image(&mapping.source_scale, &mapping.source_offset)
            .unwrap();
        let expected = match &mapping.mapping {
            SurfaceIntersectionPcurveMapping::RetainedCurve { curve } => {
                curve.point_at(&source).unwrap()
            }
            SurfaceIntersectionPcurveMapping::TensorIsoU { constant } => source
                .affine_point(0.into(), constant.clone(), 1.into(), 0.into())
                .unwrap(),
            SurfaceIntersectionPcurveMapping::TensorIsoV { constant } => source
                .affine_point(1.into(), 0.into(), 0.into(), constant.clone())
                .unwrap(),
            _ => unreachable!(),
        };
        assert!(
            expected
                .coincides_with(&materialized.curve().point_at(local).unwrap())
                .unwrap()
        );
        assert!(
            expected
                .coincides_with(&mapping.point_at(spatial).unwrap())
                .unwrap()
        );
    }
    let mut builder = crate::ModelBuilder::new();
    builder
        .pcurve(crate::Pcurve::new(materialized.curve().clone()))
        .unwrap();
    let json = builder.finish().unwrap().to_json().unwrap();
    let restored = crate::RawModel::from_json(&json, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(restored.to_json().unwrap(), json);
    let restored = restored.pcurves().next().unwrap();
    assert!(
        restored
            .curve()
            .start()
            .coincides_with(&materialized.curve().start())
            .unwrap()
    );
    assert!(
        restored
            .curve()
            .end()
            .coincides_with(&materialized.curve().end())
            .unwrap()
    );
}

/// Exercise signed chart maps through reversal, selected and represented restriction, rejected ranges and archive replay.
#[test]
fn selected_charts_keep_affine_maps_reversal_restriction_and_archives() {
    let original = retained();
    let mut mappings = vec![original.clone()];
    let mut reflected = original.clone();
    reflected.source_scale = (-2).into();
    reflected.source_offset = 5.into();
    reflected.domain = original.domain.affine_image(&-q(1, 2), &q(5, 2)).unwrap();
    mappings.push(reflected);
    for axis in [TensorAxis::U, TensorAxis::V] {
        for scale in [-2, 3] {
            for offset in [-5, 5] {
                mappings.push(SurfaceIntersectionPcurve::tensor_iso(
                    original.domain.clone(),
                    3.into(),
                    axis,
                    scale.into(),
                    offset.into(),
                ));
            }
        }
    }
    for mapping in mappings {
        for mapping in [
            mapping.clone(),
            mapping.reversed().unwrap(),
            mapping.reversed().unwrap().reversed().unwrap(),
        ] {
            verify_selected_mapping(&mapping);
            // Retain the selected end while restricting the represented end.
            let (start, end) = (mapping.domain.start().clone(), mapping.domain.end().clone());
            assert!(matches!(
                mapping.subcurve(&end, &start),
                Err(GeometryError::InvalidParameterDomain)
            ));
            assert!(matches!(
                mapping.subcurve(&start, &start),
                Err(GeometryError::InvalidParameterDomain)
            ));
            assert!(matches!(
                mapping.subcurve(&Real::from(-100).into(), &end),
                Err(GeometryError::ParameterOutsideDomain)
            ));
            verify_selected_mapping(&mapping.subcurve(&start, &end).unwrap());
        }
    }
    let middle = original
        .subcurve(&q(1, 2).into(), original.domain.end())
        .unwrap();
    verify_selected_mapping(&middle);
    verify_selected_mapping(&middle.reversed().unwrap());
    // Both cut parameters may be represented even when the source endpoint is selected.
    let inner = original.subcurve(&q(1, 3).into(), &q(2, 3).into()).unwrap();
    verify_selected_mapping(&inner);
}

/// Check both angular seam identities, represented interior success, selected interior refusal and exterior rejection.
#[test]
fn angular_maps_keep_seams_and_reject_exterior_selected_parameters() {
    let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let circle = Curve3::circle_arc(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        2.into(),
        0.into(),
        Real::tau(),
    )
    .unwrap();
    for curve in [circle.clone(), circle.reversed().unwrap()] {
        let map = plane.planar_pcurve(&curve).unwrap().unwrap();
        for (local, expected) in [(Real::zero(), Real::zero()), (Real::one(), Real::tau())] {
            assert_eq!(
                map.spatial_parameter_at(&local.into())
                    .unwrap()
                    .compare(&expected.into())
                    .unwrap(),
                Ordering::Equal
            );
        }
        let exterior = selected().affine_image(&Real::one(), &Real::one()).unwrap();
        assert!(matches!(
            map.spatial_parameter_at(&exterior),
            Err(GeometryError::ParameterOutsideDomain)
        ));
        // Selected interior angular coordinates have no represented view.
        assert!(matches!(
            map.spatial_parameter_at(&selected()),
            Err(GeometryError::UnsupportedPcurveContour)
        ));
        assert!(map.spatial_parameter_at(&q(1, 2).into()).is_ok());
    }
}

/// Reject represented queries on either side of a materialized iso segment.
#[test]
fn materialized_parameter_map_checks_domain() {
    let mapping = SurfaceIntersectionPcurve::tensor_iso_v(ParameterRange::unit(), 3.into())
        .materialize()
        .unwrap();
    for outside in [-1, 2] {
        assert!(matches!(
            mapping.spatial_parameter_at(&Real::from(outside).into()),
            Err(GeometryError::ParameterOutsideDomain)
        ));
    }
}

/// Compare both coordinates against a scaled quarter turn and archive a chord using each selected image.
#[test]
fn projected_selected_planar_images_keep_the_source_chart() {
    let source = retained().materialize().unwrap().curve().clone();
    let origin = Point3::new(1.into(), 2.into(), 3.into());
    let spatial = Curve3::planar_image(
        source.clone(),
        origin.clone(),
        Vector3::x() * Real::from(2),
        Vector3::y() * Real::from(2),
    )
    .unwrap();
    // The target coordinates are (-2*y, 2*x) in the original source chart.
    let target = PlaneSurface {
        origin,
        u: -Vector3::y(),
        v: Vector3::x(),
    };
    let mapping = SurfaceIntersectionPcurve::plane_projection(spatial.clone(), &target);
    // Both new bounds are represented even though the upper source bound
    // is a selected cubic root. The unit midpoint maps to (1/2, 1/4).
    let trace = SurfaceIntersectionCurve::new(spatial, retained(), mapping.clone());
    let inner = trace.subcurve(&q(1, 3), &q(2, 3)).unwrap();
    let mid = Parameter::from(q(1, 2));
    assert!(
        inner
            .curve()
            .point_at(&mid)
            .unwrap()
            .coincides_with(&Point3::new(2.into(), q(5, 2), 3.into()).into())
            .unwrap()
    );
    for (chart, expected) in [
        (inner.first_pcurve(), CurvePoint2::new(q(1, 2), q(1, 4))),
        (inner.second_pcurve(), CurvePoint2::new(q(-1, 2), 1.into())),
    ] {
        assert!(chart.is_available());
        assert!(
            chart
                .point_at(&mid)
                .unwrap()
                .coincides_with(&expected.into())
                .unwrap()
        );
        assert!(chart.materialize().is_ok());
    }
    for reversed in [false, true] {
        let current = if reversed {
            mapping.reversed().unwrap()
        } else {
            mapping.clone()
        };
        let expected = if reversed {
            vec![source.end(), source.start()]
        } else {
            vec![source.start(), source.end()]
        };
        for (parameter, point) in [current.domain.start(), current.domain.end()]
            .into_iter()
            .zip(expected)
        {
            let image = current.point_at(parameter).unwrap();
            assert_eq!(
                image
                    .affine_form(1.into(), 0.into(), 0.into())
                    .compare(&point.affine_form(0.into(), (-2).into(), 0.into()))
                    .unwrap(),
                Ordering::Equal
            );
            assert_eq!(
                image
                    .affine_form(0.into(), 1.into(), 0.into())
                    .compare(&point.affine_form(2.into(), 0.into(), 0.into()))
                    .unwrap(),
                Ordering::Equal
            );
            let chord = Curve2::try_line(image, CurvePoint2::from_values(10, 10).into()).unwrap();
            let mut builder = crate::ModelBuilder::new();
            builder.pcurve(crate::Pcurve::new(chord)).unwrap();
            let json = builder.finish().unwrap().to_json().unwrap();
            assert_eq!(
                crate::RawModel::from_json(&json, &crate::ArchiveLimits::default())
                    .unwrap()
                    .validate()
                    .unwrap()
                    .to_json()
                    .unwrap(),
                json
            );
        }
        assert!(matches!(
            current.point_at(&Real::from(100).into()),
            Err(GeometryError::ParameterOutsideDomain)
        ));
    }
}

/// Distinguish a missing operand chart from an unavailable selected angular evaluation and keep both endpoint visits.
#[test]
fn unavailable_and_selected_angular_images_remain_typed() {
    let parameter = Parameter::from(selected());
    assert!(matches!(
        SurfaceIntersectionPcurve::unsupported(ParameterRange::unit()).point_at(&parameter),
        Err(GeometryError::UnsupportedIntersection)
    ));
    for domain in [ParameterRange::unit(), retained().domain] {
        let unavailable = SurfaceIntersectionPcurve::unsupported(domain);
        assert!(unavailable.clipping_carriers().unwrap().is_none());
        assert!(matches!(
            unavailable.materialize(),
            Err(GeometryError::UnsupportedIntersection)
        ));
    }
    let plane = PlaneSurface {
        origin: Point3::origin(),
        u: Vector3::x(),
        v: Vector3::y(),
    };
    let circle = Curve3::circle_arc(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        2.into(),
        0.into(),
        Real::tau(),
    )
    .unwrap();
    let mapping = SurfaceIntersectionPcurve::plane_projection(circle, &plane);
    assert!(matches!(
        mapping.point_at(&parameter),
        Err(GeometryError::UnsupportedSelectedEvaluation)
    ));
    for t in [Real::zero(), Real::tau()] {
        assert!(
            mapping
                .point_at(&t.into())
                .unwrap()
                .coincides_with(&CurvePoint2::from_values(2, 0).into())
                .unwrap()
        );
    }
}

/// The plane z=x in the frame where the u coordinate equals x.
fn section_plane() -> PlaneSurface {
    PlaneSurface {
        origin: Point3::origin(),
        u: Vector3::from_xyz(1.into(), 0.into(), 1.into()),
        v: Vector3::y(),
    }
}

/// Return `(t+2,0,0)` on the two unequal spans `[−2,3]` and `[3,7]`
/// and the plane z=x used to solve the ruling coefficient.
fn shifted_profile() -> (Curve3, PlaneSurface) {
    let profile = Curve3::nurbs(
        1,
        [0, 5, 9]
            .map(|x| Point3::new(x.into(), 0.into(), 0.into()))
            .to_vec(),
        vec![Real::one(); 3],
        vec![(-2).into(), (-2).into(), 3.into(), 7.into(), 7.into()],
    )
    .unwrap();
    let plane = section_plane();
    (profile, plane)
}

/// Evaluate an algebraic parameter on each spline span in both axis orders, including reversal and restriction.
#[test]
fn selected_linear_sections_use_all_native_spans_and_axis_charts() {
    let (profile, plane) = shifted_profile();
    for axis in [TensorAxis::U, TensorAxis::V] {
        // denominator -1 gives -x; the retained scale -2 and offset 5 give 2t+9.
        let mapping = SurfaceIntersectionPcurve::linear_plane_section(
            profile.clone(),
            &plane,
            (-1).into(),
            axis,
            (-2).into(),
            5.into(),
        );
        for shift in [0, 4] {
            let source = selected()
                .affine_image(&Real::one(), &Real::from(shift))
                .unwrap();
            let expected = match axis {
                TensorAxis::U => source
                    .affine_point(1.into(), 0.into(), 2.into(), 9.into())
                    .unwrap(),
                TensorAxis::V => source
                    .affine_point(2.into(), 9.into(), 1.into(), 0.into())
                    .unwrap(),
            };
            for reverse in [false, true] {
                let (current, parameter) = if reverse {
                    (
                        mapping.reversed().unwrap(),
                        source.affine_image(&(-1).into(), &5.into()).unwrap(),
                    )
                } else {
                    (mapping.clone(), source.clone())
                };
                let parameter = Parameter::from(parameter);
                assert!(
                    current
                        .point_at(&parameter)
                        .unwrap()
                        .coincides_with(&expected)
                        .unwrap()
                );
                assert!(
                    current
                        .subcurve(current.domain().start(), &parameter)
                        .unwrap()
                        .point_at(&parameter)
                        .unwrap()
                        .coincides_with(&expected)
                        .unwrap()
                );
            }
        }
    }
}

/// A selected cut may cross the knot at 3 or stay in the first span.
/// Both endpoint selectors and the spatial chart survive joining the
/// spans, clipping the result and reversing the retained interval.
#[test]
fn selected_graph_across_knots() {
    let (profile, plane) = shifted_profile();
    let map = SurfaceIntersectionPcurve::linear_plane_section(
        profile,
        &plane,
        1.into(),
        TensorAxis::U,
        1.into(),
        0.into(),
    );
    let root = Parameter::from(selected());
    for shift in [1, 4] {
        let end = root.affine_image(&Real::one(), &Real::from(shift)).unwrap();
        let part = map.subcurve(&root, &end).unwrap();
        for (chart, sign) in [(part.clone(), 1), (part.reversed().unwrap(), -1)] {
            let materialized = chart.materialize().unwrap();
            let clipped = chart.clipping_carriers().unwrap().unwrap();
            assert_eq!(clipped.len(), 1);
            for piece in [&materialized, &clipped[0]] {
                let (first, last) = piece.curve().parameter_endpoints();
                for (local, expected) in [
                    (first, chart.domain().start()),
                    (last, chart.domain().end()),
                ] {
                    let spatial = piece.spatial_parameter_at(local).unwrap();
                    assert_eq!(spatial.compare(expected).unwrap(), Ordering::Equal);
                    let uv = expected
                        .curve_parameter()
                        .affine_point(sign.into(), 0.into(), sign.into(), 2.into())
                        .unwrap();
                    assert!(
                        piece
                            .curve()
                            .point_at(local)
                            .unwrap()
                            .coincides_with(&uv)
                            .unwrap()
                    );
                }
            }
            if shift == 4 {
                let knot = Parameter::from(Real::from(3 * sign));
                assert!(
                    chart
                        .point_at(&knot)
                        .unwrap()
                        .coincides_with(&CurvePoint2::from_values(3, 5).into())
                        .unwrap()
                );
                assert_eq!(
                    materialized
                        .spatial_parameter_at(&Real::from(3).into())
                        .unwrap()
                        .compare(&knot)
                        .unwrap(),
                    Ordering::Equal
                );
            }
        }
    }
}

/// Classify a selected UV point inside, on and outside the square as its constant coordinate changes.
#[test]
fn face_classification_consumes_retained_pcurve_images() {
    let vertices = [(0, 0), (1, 0), (1, 1), (0, 1)];
    let boundary = hypercurve::CurvePath2::try_new(
        (0..4)
            .map(|i| {
                let (x, y) = vertices[i];
                let (a, b) = vertices[(i + 1) % 4];
                Curve2::try_from(
                    LineSeg2::try_new(
                        CurvePoint2::from_values(x, y),
                        CurvePoint2::from_values(a, b),
                    )
                    .unwrap(),
                )
                .unwrap()
            })
            .collect(),
    )
    .unwrap();
    let (model, face) = crate::construction::planar_face(
        &boundary,
        &[],
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    let parameter = Parameter::from(selected());
    for (constant, expected) in [
        (q(1, 2), hypercurve::ContourPointLocation::Inside),
        (Real::zero(), hypercurve::ContourPointLocation::Boundary),
        (Real::from(2), hypercurve::ContourPointLocation::Outside),
    ] {
        let mapping = SurfaceIntersectionPcurve::tensor_iso_v(ParameterRange::unit(), constant);
        let point = mapping.point_at(&parameter).unwrap();
        assert!(point.coordinates().is_none());
        assert_eq!(
            model
                .classify_surface_parameter_on_face(face, &point)
                .unwrap(),
            Classification::Decided(expected)
        );
    }
}

/// A line from x = 0 to 8 becomes x = 6 − 4t after subdivision and
/// reversal. A selected upper cut must follow this new unit chart in
/// both plane frames. A projection without a proof cannot supply a lift.
#[test]
fn selected_line_restriction_uses_the_current_certified_plane_charts() {
    let first = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let second = Surface::plane(
        Point3::new(1.into(), 2.into(), 0.into()),
        Vector3::y() * Real::from(2),
        -Vector3::x(),
    )
    .unwrap();
    let line = Curve3::line(Point3::origin(), Point3::new(8.into(), 0.into(), 0.into())).unwrap();
    let trace = SurfaceIntersectionCurve::on_coincident_planes(line, &first, &second)
        .unwrap()
        .subcurve(&q(1, 4), &q(3, 4))
        .unwrap()
        .reversed()
        .unwrap();
    let root = Parameter::from(selected());
    let range = ParameterRange::new(Real::zero().into(), root.clone()).unwrap();
    let restrict = || trace.restrict_source(range.clone());
    assert_eq!(
        crate::reservation::with_refused_reservation::<(), _>(0, restrict).err(),
        Some(GeometryError::Numeric(hyperreal::Problem::Exhausted))
    );
    let cut = restrict().unwrap();
    assert!(cut.curve().shares_parameterization(trace.curve()));
    let endpoint = cut.curve().point_at(&root).unwrap();
    assert!(
        endpoint
            .coincides_with(&trace.curve().point_at(&root).unwrap())
            .unwrap()
    );
    for (surface, chart) in [(&first, cut.first_pcurve()), (&second, cut.second_pcurve())] {
        assert!(chart.materialize().is_ok());
        let uv = chart.point_at(&root).unwrap();
        assert!(
            surface
                .point_at(&uv)
                .unwrap()
                .coincides_with(&endpoint)
                .unwrap()
        );
    }
    let mut unproved = trace;
    unproved.image_certificates = [false, false];
    assert!(matches!(
        unproved.restrict_source(range),
        Err(GeometryError::UnsupportedSelectedEvaluation)
    ));
}

/// The vertical chord through the selected cube root has geometric
/// parameters. Its directed cuts survive moves into and out of HyperBREP.
/// Evaluation and comparison still need a compatible chart.
#[test]
fn point_ordered_parameters_survive_spatial_conversion() {
    let t = selected();
    let at = |y: Real| {
        t.affine_point(Real::one(), Real::zero(), Real::zero(), y)
            .unwrap()
    };
    let chord = Pcurve::new(Curve2::try_line(at(0.into()), at(1.into())).unwrap());
    let start: Parameter = chord.start_parameter();
    let end: Parameter = chord.end_parameter();
    assert!(start.try_real().is_none() && end.try_real().is_none());
    assert!(start.curve_parameter().is_algebraic_chord());
    assert!(std::ptr::eq(
        start.curve_parameter(),
        start.curve_parameter()
    ));
    assert_eq!(start.compare(&end), Ok(Ordering::Less));
    assert!(matches!(
        start.compare(&Parameter::from(Real::zero())),
        Err(GeometryError::PlanarCurve(_))
    ));
    let cut = CurveParameter2::from(start);
    drop(chord);
    let (source, point) = cut.point_ordered_line_definition().unwrap().unwrap();
    assert!(point.coincides_with(&at(0.into())).unwrap());
    let reloaded = Pcurve::new(source);
    let start = Parameter::from(cut);
    assert!(
        reloaded
            .point_at(&start)
            .unwrap()
            .coincides_with(&point)
            .unwrap()
    );
    assert!(
        reloaded
            .point_at(&end)
            .unwrap()
            .coincides_with(&at(1.into()))
            .unwrap()
    );
}

/// A selected Bézier root remains the same cut through a split and
/// reversal. Directed endpoints may descend while the range increases.
#[test]
fn directed_parameter_round_trip() {
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let check = || {
            hypercurve::evaluate_under(policy, || {
                let cut = selected();
                let input = Parameter::from(cut.as_bezier_parameter().unwrap().clone());
                let pcurve = Pcurve::new(
                    QuadraticBezier2::new(
                        CurvePoint2::from_values(0, 0),
                        CurvePoint2::new(q(1, 2), 0.into()),
                        CurvePoint2::from_values(1, 1),
                    )
                    .try_into()
                    .unwrap(),
                );
                let (first, second) = pcurve.split_at(&input).unwrap();
                let reversed = first.reversed().unwrap();
                let start = reversed.start_parameter();
                let end = reversed.end_parameter();
                assert_eq!(start.compare(&end), Ok(Ordering::Greater));
                assert_eq!(
                    start.compare(&second.start_parameter()),
                    Ok(Ordering::Equal)
                );
                assert_eq!(end.try_real(), Some(&Real::zero()));
                assert!(start.try_real().is_none());
                assert!(matches!(
                    ParameterRange::new(start.clone(), end.clone()),
                    Err(GeometryError::InvalidParameterDomain)
                ));
                let range = ParameterRange::new(end, start).unwrap();
                let mapped = range.curve_range().unwrap();
                assert_eq!(mapped.end().compare(&cut).unwrap(), Ordering::Equal);
                let point = reversed.point_at(range.end()).unwrap();
                assert_eq!(
                    point
                        .affine_form(1.into(), 0.into(), 0.into())
                        .parameter()
                        .unwrap()
                        .compare(&cut)
                        .unwrap(),
                    Ordering::Equal
                );
            })
        };
        #[cfg(feature = "dispatch-trace")]
        {
            hyperreal::dispatch_trace::reset();
            assert!(
                hyperreal::dispatch_trace::with_recording(check)
                    .certified()
                    .is_some()
            );
            let trace = hyperreal::dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                10
            );
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "resolve_real_sign_direct",
                    "structural-real-facts"
                ),
                8
            );
        }
        #[cfg(not(feature = "dispatch-trace"))]
        assert!(check().certified().is_some());
    }
}

/// The degree-one support for a selected iso range needs two controls,
/// two weights and four knots. Refusing any row must leave the map usable.
#[test]
fn selected_iso_storage_retry() {
    use crate::reservation::with_refused_layout;
    let map = SurfaceIntersectionPcurve::tensor_iso_v(retained().domain, 3.into());
    let run = || map.materialize();
    for error in [
        with_refused_layout::<CurvePoint2, _>(Some(2), 0, run).unwrap_err(),
        with_refused_layout::<Real, _>(Some(2), 0, run).unwrap_err(),
        with_refused_layout::<Real, _>(Some(4), 0, run).unwrap_err(),
    ] {
        assert_eq!(error, GeometryError::Numeric(hyperreal::Problem::Exhausted));
    }
    verify_selected_mapping(&map);
    #[cfg(feature = "dispatch-trace")]
    {
        use hyperreal::dispatch_trace;
        dispatch_trace::reset();
        dispatch_trace::with_recording(|| {
            let mut builder = crate::ModelBuilder::new();
            builder
                .pcurve(Pcurve::new(run().unwrap().curve().clone()))
                .unwrap();
            builder.finish().unwrap().to_json().unwrap()
        });
        assert_eq!(
            dispatch_trace::take_trace().path_count("real", "constructor", "one"),
            13
        );
    }
}

/// Trace endpoints can have boundary owners on both charts. Deny
/// every retained row in turn, then verify orientation and contact
/// identity. An interior cut must drop only the replaced endpoint.
#[test]
fn selected_contact_storage_retry() {
    use crate::reservation::with_refused_reservation;
    use SurfaceIntersectionOperand::{First, Second};
    let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let line = Curve3::line(Point3::origin(), Point3::new(1.into(), 0.into(), 0.into())).unwrap();
    let source = SurfaceIntersectionCurve::on_plane(line, &plane).unwrap();
    let contact = |x: i32| {
        let point = Point3::new(x.into(), 0.into(), 0.into());
        SurfaceIntersectionBoundaryContact::new(
            Curve3::line(point.clone(), Point3::new(x.into(), 1.into(), 0.into())).unwrap(),
            Real::zero().into(),
            None,
            CurvePoint2::from_values(x, 0).into(),
            point.into(),
        )
    };
    let attach = || {
        let mut trace = source.clone();
        for operand in [First, Second] {
            trace = trace.with_boundary_contacts(operand, vec![contact(0)], vec![contact(1)])?;
        }
        Ok::<_, GeometryError>(trace)
    };
    for skip in 0..4 {
        assert_eq!(
            with_refused_reservation::<Vec<SurfaceIntersectionBoundaryContact>, _>(skip, attach)
                .unwrap_err(),
            GeometryError::Numeric(hyperreal::Problem::Exhausted)
        );
    }
    let trace = attach().unwrap();
    let reverse = trace.reversed().unwrap();
    let left = trace.subcurve(&Real::zero(), &q(3, 4)).unwrap();
    let right = trace
        .restrict_source(ParameterRange::new(selected().into(), Real::one().into()).unwrap())
        .unwrap();
    let inner = trace.subcurve(&q(1, 4), &q(3, 4)).unwrap();
    for operand in [First, Second] {
        let start = trace.start_boundary_contacts(operand);
        let end = trace.end_boundary_contacts(operand);
        for (actual, expected) in [
            (reverse.start_boundary_contacts(operand), end),
            (reverse.end_boundary_contacts(operand), start),
            (left.start_boundary_contacts(operand), start),
            (right.end_boundary_contacts(operand), end),
        ] {
            assert!(std::ptr::eq(actual, expected));
            assert_eq!(actual.len(), 1);
            assert!(
                actual[0]
                    .curve()
                    .shares_parameterization(expected[0].curve())
            );
            assert!(
                actual[0]
                    .spatial_point()
                    .coincides_with(expected[0].spatial_point())
                    .unwrap()
            );
        }
        assert!(left.end_boundary_contacts(operand).is_empty());
        assert!(right.start_boundary_contacts(operand).is_empty());
        assert!(inner.start_boundary_contacts(operand).is_empty());
        assert!(inner.end_boundary_contacts(operand).is_empty());
    }
}

/// A represented trim followed by reversal maps s to 8 − 4s.
/// Selected cuts must respect this shifted and reflected relation for
/// the projected line and the solved graph, including the local inverse.
#[test]
fn selected_native_line_charts() {
    let plane = section_plane();
    let profile =
        Curve3::line(Point3::origin(), Point3::new(8.into(), 0.into(), 0.into())).unwrap();
    let spatial =
        Curve3::line(Point3::origin(), Point3::new(8.into(), 0.into(), 8.into())).unwrap();
    let cut = Parameter::from(selected());
    for (i, map) in [
        SurfaceIntersectionPcurve::plane_projection(spatial, &plane),
        SurfaceIntersectionPcurve::linear_plane_section(
            profile,
            &plane,
            1.into(),
            TensorAxis::U,
            1.into(),
            0.into(),
        ),
    ]
    .into_iter()
    .enumerate()
    {
        let mapped = map
            .reparameterized_subcurve(&Real::one(), &q(1, 2), &ParameterDomain::unit())
            .unwrap();
        let selected = mapped.subcurve(&Real::zero().into(), &cut).unwrap();
        let materialized = selected.materialize().unwrap();
        let (_, end) = materialized.curve().parameter_endpoints();
        assert_eq!(
            materialized
                .spatial_parameter_at(end)
                .unwrap()
                .compare(&cut)
                .unwrap(),
            Ordering::Equal
        );
        let expected = if i == 0 {
            cut.curve_parameter()
                .affine_point((-4).into(), 8.into(), 0.into(), 0.into())
        } else {
            cut.curve_parameter()
                .affine_point(-q(1, 2), 1.into(), (-4).into(), 8.into())
        }
        .unwrap();
        assert!(
            materialized
                .curve()
                .end()
                .coincides_with(&expected)
                .unwrap()
        );
        assert!(
            selected
                .point_at(&cut)
                .unwrap()
                .coincides_with(&expected)
                .unwrap()
        );
    }
}

/// An already cancelled operation must not publish a selected graph
/// inside its callback. Retrying the identical chart remains possible.
#[test]
fn selected_graph_stop() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let (profile, plane) = shifted_profile();
    let map = SurfaceIntersectionPcurve::linear_plane_section(
        profile,
        &plane,
        1.into(),
        TensorAxis::U,
        1.into(),
        0.into(),
    )
    .subcurve(&Real::zero().into(), &selected().into())
    .unwrap();
    let token = CancellationToken::new();
    let mut error = None;
    let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        error = map.materialize().err();
    });
    assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
    assert!(
        error
            .as_ref()
            .is_some_and(GeometryError::is_resource_failure),
        "{error:?}"
    );
    map.materialize().unwrap();
}

/// One span maps its local Bézier chart to the native interval by
/// t = 2 + 8u. Reversing the upper half gives t = 10 − 4s. The
/// extrusion graph in swapped axes must be (8 − 4s, 10 − 4s).
#[test]
fn selected_single_span_chart() {
    let profile = Curve3::nurbs(
        1,
        vec![Point3::origin(), Point3::new(8.into(), 0.into(), 0.into())],
        vec![Real::one(); 2],
        [2, 2, 10, 10].map(Real::from).to_vec(),
    )
    .unwrap();
    let plane = section_plane();
    let cut = Parameter::from(selected());
    let map = SurfaceIntersectionPcurve::linear_plane_section(
        profile,
        &plane,
        1.into(),
        TensorAxis::V,
        1.into(),
        0.into(),
    )
    .reparameterized_subcurve(&10.into(), &6.into(), &ParameterDomain::unit())
    .unwrap()
    .subcurve(&Real::zero().into(), &cut)
    .unwrap();
    let carrier = map.materialize().unwrap();
    let (start, end) = carrier.curve().parameter_endpoints();
    assert_eq!(start.scalar(), Some(&Real::one()));
    assert_eq!(
        carrier
            .spatial_parameter_at(end)
            .unwrap()
            .compare(&cut)
            .unwrap(),
        Ordering::Equal
    );
    let expected = cut
        .curve_parameter()
        .affine_point((-4).into(), 8.into(), (-4).into(), 10.into())
        .unwrap();
    assert!(carrier.curve().end().coincides_with(&expected).unwrap());
    assert!(
        map.point_at(&cut)
            .unwrap()
            .coincides_with(&expected)
            .unwrap()
    );
    assert_eq!(
        carrier
            .spatial_parameter_at(&q(3, 4).into())
            .unwrap()
            .try_real(),
        Some(&q(1, 2))
    );
}
