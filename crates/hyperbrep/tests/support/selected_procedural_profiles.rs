//! Selected parameter, topology and replay witnesses for a clipped parallel profile.

/// Access nested archive records through their shared selection references.
#[path = "archive_graph.rs"]
mod archive_graph;
use hyperbrep::*;
use hypercurve::{
    BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, BezierParameterRange2, BooleanOp, Curve2, CurvePath2, CurveRegion2,
    CurveRegionLoopRole, FillRule, LineSeg2, Point2 as Uv, QuadraticBezier2,
};
use std::cmp::Ordering;

/// Build the unclipped parallel cap used as the Boolean operand.
#[allow(dead_code)]
#[path = "parallel_profile_extrusion.rs"]
pub(super) mod original;

/// Construct an exact fixture ratio with a nonzero denominator.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Offset the quadratic by one to the left and retain its interval from 1/4 to the positive cube root of 1/2.
fn source() -> Curve2 {
    let root = BezierAlgebraicParameter2::try_isolate(
        BezierParameterPolynomial::try_new_power_basis(vec![
            (-1).into(),
            0.into(),
            0.into(),
            2.into(),
        ])
        .unwrap(),
        BezierParameterInterval::try_new(q(3, 4), q(7, 8)).unwrap(),
    )
    .unwrap();
    Curve2::try_analytic_parallel(
        QuadraticBezier2::new(
            Uv::from_values(0, 0),
            Uv::from_values(2, 2),
            Uv::from_values(4, 0),
        )
        .parallel_left(Real::one())
        .unwrap(),
        BezierParameterRange2::try_new(
            BezierParameter2::Exact(q(1, 4)),
            BezierParameter2::Algebraic(root),
        )
        .unwrap(),
    )
    .unwrap()
}

/// Embed the planar chart in the world xy-plane with its original parameter domain.
fn lift(source: Curve2) -> Curve3 {
    Curve3::planar_image(source, Point3::origin(), Vector3::x(), Vector3::y()).unwrap()
}

/// Encode, validate, and re-encode a model. Native runs optionally write numbered archives to the requested fixture directory.
fn replay(model: &Model) -> Model {
    let json = model.to_json().expect("encode retained definitions");
    let restored = RawModel::from_json(&json, &ArchiveLimits::default())
        .expect("admit retained archive syntax")
        .validate()
        .expect("validate retained archive geometry");
    assert_eq!(restored.to_json().unwrap(), json);
    #[cfg(not(target_arch = "wasm32"))]
    if let Some(folder) = std::env::var_os("HYPERBREP_SELECTED_PROCEDURAL_ARTIFACT_DIR") {
        use std::sync::atomic::{AtomicUsize, Ordering};
        /// Reserve a distinct output filename for each archive written by this process.
        static NEXT: AtomicUsize = AtomicUsize::new(0);
        let folder = std::path::PathBuf::from(folder);
        std::fs::create_dir_all(&folder).unwrap();
        let index = NEXT.fetch_add(1, Ordering::Relaxed);
        std::fs::write(folder.join(format!("selected-{index:03}.json")), &json).unwrap();
    }
    restored
}

/// Split and reverse a translation from a selected origin, then reload and transform its retained definition.
pub fn selected_origin_lines_retain_source_and_replay() -> String {
    let source = lift(source());
    let origin = source.point_at(source.domain().end()).unwrap();
    let line =
        Curve3::translation(origin.clone(), Vector3::new([0.into(), 0.into(), 3.into()])).unwrap();
    assert_eq!(line.kind(), Curve3Kind::Translation);
    assert!(
        line.translation_geometry()
            .unwrap()
            .origin
            .coincides_with(&origin)
            .unwrap()
    );
    assert!(matches!(
        Curve3::translation(origin.clone(), Vector3::zeros()),
        Err(GeometryError::DegenerateLine)
    ));
    assert!(matches!(
        line.point_at(&Real::from(2).into()),
        Err(GeometryError::ParameterOutsideDomain)
    ));
    let middle = line.point_at(&q(1, 2).into()).unwrap();
    assert!(middle.try_coordinates().is_none());
    assert_eq!(
        middle.compare_coordinate(&origin, Axis::X).unwrap(),
        Ordering::Equal
    );
    assert_eq!(
        middle.compare_coordinate(&origin, Axis::Y).unwrap(),
        Ordering::Equal
    );
    assert_eq!(
        middle.compare_linear_form(&Vector3::z(), &q(3, 2)).unwrap(),
        Ordering::Equal
    );
    let (left, right) = line.split_at(&q(1, 2)).unwrap();
    assert!(
        left.point_at(left.domain().end())
            .unwrap()
            .coincides_with(&middle)
            .unwrap()
    );
    assert!(
        right
            .point_at(right.domain().start())
            .unwrap()
            .coincides_with(&middle)
            .unwrap()
    );
    let reversed = line.reversed().unwrap();
    assert!(
        reversed
            .point_at(reversed.domain().end())
            .unwrap()
            .coincides_with(&origin)
            .unwrap()
    );
    let mut builder = ModelBuilder::new();
    builder.vertex(origin).unwrap();
    builder.vertex(middle).unwrap();
    builder.curve(line).unwrap();
    let cold = replay(&builder.finish().unwrap());
    let geometry = cold.curves().next().unwrap();
    assert_eq!(geometry.geometry().kind(), Curve3Kind::Translation);
    geometry.geometry().bounds().unwrap();
    let reflected = replay(
        &cold
            .transformed(&Matrix4::from_row_major([
                (-2).into(),
                1.into(),
                0.into(),
                5.into(),
                0.into(),
                3.into(),
                1.into(),
                (-2).into(),
                0.into(),
                0.into(),
                2.into(),
                7.into(),
                0.into(),
                0.into(),
                0.into(),
                1.into(),
            ]))
            .unwrap(),
    );
    assert_eq!(
        reflected.curves().next().unwrap().geometry().kind(),
        Curve3Kind::Translation
    );
    reflected.to_json().unwrap()
}

/// Recover the archived midpoint in the sheared chart, then reuse its parameter
/// for splitting and check both child charts and reversed traversal.
pub fn verify_translation_inverse(json: &str) {
    let model = RawModel::from_json(json, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(model.to_json().unwrap(), json);
    let curve = model.curves().next().unwrap().geometry();
    let mut vertices = model.vertices();
    let start = vertices.next().unwrap().point();
    let middle = vertices.next().unwrap().point();
    assert!(middle.try_coordinates().is_none());
    let visit = |line: &Curve3, query: &GeometricPoint3, expected: Real| {
        let CurveParameterLocation::Parameters(visits) = line.parameters_of(query).unwrap() else {
            panic!("expected an isolated translation parameter");
        };
        assert_eq!(visits.len(), 1);
        assert_eq!(visits[0].try_real(), Some(&expected));
        assert!(
            line.point_at(&visits[0])
                .unwrap()
                .coincides_with(query)
                .unwrap()
        );
        visits[0].try_real().unwrap().clone()
    };
    let half = visit(curve, middle, q(1, 2));
    visit(curve, start, Real::zero());
    let (left, right) = curve.split_at(&half).unwrap();
    visit(&left, middle, Real::one());
    visit(&right, middle, Real::zero());
    visit(&left.reversed().unwrap(), start, Real::one());
    let quarter = left.point_at(&half.clone().into()).unwrap();
    visit(&curve.reversed().unwrap(), &quarter, q(3, 4));
    assert!(matches!(
        right.parameters_of(&quarter).unwrap(),
        CurveParameterLocation::None
    ));
    let gap = "1e-80".parse().unwrap();
    let off = middle
        .transformed(&Matrix4::affine_translation([
            gap,
            Real::zero(),
            Real::zero(),
        ]))
        .unwrap();
    assert!(matches!(
        curve.parameters_of(off).unwrap(),
        CurveParameterLocation::None
    ));
}

/// Compare the lifted and projected endpoint domains, split at one half, and evaluate the extrusion.
pub fn selected_profile_domains_retain_endpoints_and_projection() {
    let source = source();
    let pcurve = Pcurve::new(source.clone());
    let curve = lift(source);
    assert!(curve.domain().end().try_real().is_none());
    assert_eq!(
        curve
            .domain()
            .start()
            .compare(&pcurve.start_parameter())
            .unwrap(),
        Ordering::Equal
    );
    assert_eq!(
        curve
            .domain()
            .end()
            .compare(&pcurve.end_parameter())
            .unwrap(),
        Ordering::Equal
    );
    let endpoint = curve.point_at(curve.domain().end()).unwrap();
    assert!(endpoint.try_coordinates().is_none());
    assert_eq!(
        endpoint
            .compare_linear_form(&Vector3::z(), &Real::zero())
            .unwrap(),
        Ordering::Equal
    );
    assert!(matches!(
        curve.point_at(&Real::one().into()),
        Err(GeometryError::ParameterOutsideDomain)
    ));
    assert!(matches!(
        curve.domain().represented_domain(),
        Err(GeometryError::UnrepresentableParameter)
    ));
    curve.bounds().unwrap();
    let (left, right) = curve.split_at(&q(1, 2)).unwrap();
    assert_eq!(
        left.domain().end().compare(&q(1, 2).into()).unwrap(),
        Ordering::Equal
    );
    assert_eq!(
        right.domain().end().compare(curve.domain().end()).unwrap(),
        Ordering::Equal
    );
    assert!(
        left.point_at(left.domain().end())
            .unwrap()
            .coincides_with(&right.point_at(right.domain().start()).unwrap())
            .unwrap()
    );
    let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let projected = plane.planar_pcurve(&curve).unwrap().unwrap();
    let (scale, offset) = projected.correspondence().affine_coefficients().unwrap();
    assert_eq!(scale, &Real::one());
    assert_eq!(offset, &Real::zero());
    assert!(
        projected
            .curve()
            .end()
            .coincides_with(&pcurve.curve().end())
            .unwrap()
    );
    let extruded = Surface::extrusion(curve.clone(), Vector3::z()).unwrap();
    let SurfaceParameterDomain::Closed(range) = extruded.domain().u() else {
        panic!("finite profile chart");
    };
    assert_eq!(
        range.end().compare(curve.domain().end()).unwrap(),
        Ordering::Equal
    );
    let sample = extruded
        .point_at(&{
            let uv = &Point2::new(q(1, 2), 3.into());
            hypercurve::Point2::new(uv.x.clone(), uv.y.clone()).into()
        })
        .map(|point| {
            point
                .try_coordinates()
                .expect("represented surface fixture")
                .clone()
        })
        .unwrap();
    assert_eq!(sample, Point3::new(2.into(), 2.into(), 3.into()));
}

/// Check the negated selected domain, double reversal, projection and archived affine vertex images.
pub fn selected_profile_domains_reverse_transform_and_replay() {
    let curve = lift(source());
    let reversed = curve.reversed().unwrap();
    assert!(reversed.domain().start().try_real().is_none());
    assert_eq!(
        reversed
            .domain()
            .start()
            .compare(&(-q(7, 8)).into())
            .unwrap(),
        Ordering::Greater
    );
    assert_eq!(
        reversed
            .domain()
            .start()
            .compare(&(-q(3, 4)).into())
            .unwrap(),
        Ordering::Less
    );
    let point = curve.point_at(curve.domain().end()).unwrap();
    assert!(
        point
            .coincides_with(&reversed.point_at(reversed.domain().start()).unwrap())
            .unwrap()
    );
    let twice = reversed.reversed().unwrap();
    assert_eq!(
        twice.domain().end().compare(curve.domain().end()).unwrap(),
        Ordering::Equal
    );
    let transform = Matrix4::from_row_major([
        (-2).into(),
        1.into(),
        0.into(),
        7.into(),
        0.into(),
        3.into(),
        1.into(),
        (-1).into(),
        0.into(),
        0.into(),
        2.into(),
        5.into(),
        0.into(),
        0.into(),
        0.into(),
        1.into(),
    ]);
    for source in [curve, reversed] {
        let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        let projected = plane.planar_pcurve(&source).unwrap().unwrap();
        let lifted = lift(projected.curve().clone());
        assert!(
            lifted
                .point_at(lifted.domain().start())
                .unwrap()
                .coincides_with(&source.point_at(source.domain().start()).unwrap())
                .unwrap()
        );
        let mut builder = ModelBuilder::new();
        builder
            .vertex(source.point_at(source.domain().start()).unwrap())
            .unwrap();
        builder
            .vertex(source.point_at(source.domain().end()).unwrap())
            .unwrap();
        builder.curve(source.clone()).unwrap();
        let cold = replay(&builder.finish().unwrap());
        let restored = cold.curves().next().unwrap();
        assert_eq!(
            restored
                .geometry()
                .domain()
                .start()
                .compare(source.domain().start())
                .unwrap(),
            Ordering::Equal
        );
        assert_eq!(
            restored
                .geometry()
                .domain()
                .end()
                .compare(source.domain().end())
                .unwrap(),
            Ordering::Equal
        );
        let mapped = replay(&cold.transformed(&transform).unwrap());
        for (old, new) in cold.vertices().zip(mapped.vertices()) {
            assert!(
                old.point()
                    .transformed(&transform)
                    .unwrap()
                    .coincides_with(new.point())
                    .unwrap()
            );
        }
    }
}

/// Intersect the original cap with the closed rectangle [0, 1] × [−3, 3] under nonzero fill.
pub fn clipped_parallel_cap() -> CurveRegion2 {
    let points = [
        Uv::from_values(0, -3),
        Uv::from_values(1, -3),
        Uv::from_values(1, 3),
        Uv::from_values(0, 3),
    ];
    let path = CurvePath2::try_new(
        (0..4)
            .map(|i| {
                Curve2::try_from(
                    LineSeg2::try_new(points[i].clone(), points[(i + 1) % 4].clone()).unwrap(),
                )
                .unwrap()
            })
            .collect(),
    )
    .unwrap();
    let clip = CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[path],
        &[CurveRegionLoopRole::Material],
        &[FillRule::NonZero],
    )
    .unwrap();
    original::original_parallel_cap()
        .boolean_region(&clip, BooleanOp::Intersection)
        .unwrap()
}

/// Extrude one clipped cap and check interior, exterior and boundary points before and after reload.
pub fn full_clipped_parallel_cap_constructs_and_replays() {
    let region = clipped_parallel_cap();
    assert!(
        region
            .boundary_loops()
            .iter()
            .flat_map(|b| b.curves().unwrap())
            .any(|curve| curve.parameter_endpoints().0.scalar().is_none())
    );
    let bodies = builder::extrude_curve_region(&region, Real::zero(), Real::from(3)).unwrap();
    assert_eq!(bodies.len(), 1);
    let restored = replay(bodies.model());
    for model in [bodies.model(), &restored] {
        let solid = model.solids().next().unwrap();
        for (point, expected) in [
            (
                Point3::new(q(1, 2), 0.into(), 1.into()),
                SolidPointLocation::Inside,
            ),
            (
                Point3::new(2.into(), 0.into(), 1.into()),
                SolidPointLocation::Outside,
            ),
            (
                Point3::new(0.into(), 0.into(), 1.into()),
                SolidPointLocation::Boundary,
            ),
        ] {
            assert_eq!(solid.classify_point(&point).unwrap(), expected);
        }
    }
}

/// Classify six points against the union of the solids, optionally mapping each point into the transformed frame.
fn check_selected_cap(model: &Model, transform: Option<&Matrix4>) {
    let gap: Real = "1e-12".parse().unwrap();
    for (point, expected) in [
        (
            Point3::new(q(1, 2), 0.into(), 1.into()),
            SolidPointLocation::Inside,
        ),
        (
            Point3::new(2.into(), 0.into(), 1.into()),
            SolidPointLocation::Outside,
        ),
        (
            Point3::new(0.into(), 0.into(), 1.into()),
            SolidPointLocation::Boundary,
        ),
        (
            Point3::new(-&gap, 0.into(), 1.into()),
            SolidPointLocation::Outside,
        ),
        (
            Point3::new(gap.clone(), 0.into(), 1.into()),
            SolidPointLocation::Inside,
        ),
        (
            Point3::new(q(1, 2), 0.into(), -gap),
            SolidPointLocation::Outside,
        ),
    ] {
        let point = transform.map_or_else(
            || point.clone(),
            |map| map.transform_point3(&point).unwrap(),
        );
        let mut actual = SolidPointLocation::Outside;
        for solid in model.solids() {
            match solid.classify_point(&point).unwrap() {
                SolidPointLocation::Inside => {
                    actual = SolidPointLocation::Inside;
                    break;
                }
                SolidPointLocation::Boundary => actual = SolidPointLocation::Boundary,
                SolidPointLocation::Outside => {}
            }
        }
        assert_eq!(actual, expected);
    }
}

/// Split an axial edge at one half and a profile edge at a plane contact. Check both uses and replay each result.
pub fn selected_profile_solids_split_both_edge_directions() {
    let bodies =
        builder::extrude_curve_region(&clipped_parallel_cap(), 0.into(), 3.into()).unwrap();
    let cold = replay(bodies.model());
    let axial = cold
        .edges()
        .find(|edge| edge.curve().kind() == Curve3Kind::Translation)
        .unwrap();
    let split = axial.split(q(1, 2).into()).unwrap();
    assert_eq!(split.details().edge_uses().len(), 2);
    check_selected_cap(&replay(split.model()), None);
    let profile = cold
        .edges()
        .find(|edge| {
            edge.curve()
                .geometry()
                .planar_geometry()
                .is_some_and(|p| p.source.analytic_parallel().is_some())
        })
        .unwrap();
    let plane = Surface::plane(
        Point3::new(q(1, 2), 0.into(), 0.into()),
        Vector3::y(),
        Vector3::z(),
    )
    .unwrap();
    let CurveSurfaceIntersection::Points(points) =
        plane.intersect_curve(profile.curve().geometry()).unwrap()
    else {
        panic!("finite selected contact");
    };
    assert_eq!(points.len(), 1);
    let split = profile.split(points[0].parameter.clone()).unwrap();
    assert_eq!(split.details().edge_uses().len(), 2);
    check_selected_cap(&replay(split.model()), None);
}

/// Apply an orientation-reversing affine map and classify the transformed cap witnesses before and after reload.
pub fn selected_profile_solids_reflect_and_replay() {
    let bodies =
        builder::extrude_curve_region(&clipped_parallel_cap(), 0.into(), 3.into()).unwrap();
    let transform = Matrix4::from_row_major([
        (-2).into(),
        1.into(),
        0.into(),
        7.into(),
        0.into(),
        3.into(),
        1.into(),
        (-1).into(),
        0.into(),
        0.into(),
        2.into(),
        5.into(),
        0.into(),
        0.into(),
        0.into(),
        1.into(),
    ]);
    let mapped = replay(bodies.model()).transformed(&transform).unwrap();
    check_selected_cap(&mapped, Some(&transform));
    check_selected_cap(&replay(&mapped), Some(&transform));
}

/// Cut and rejoin the same slab twice, replay the pieces, and check mutual differences and empty operands.
pub fn selected_profile_solids_continue_slab_booleans() {
    let region = clipped_parallel_cap();
    let original = builder::extrude_curve_region(&region, 0.into(), 3.into()).unwrap();
    let cutter = builder::extrude_curve_region(&region, 1.into(), 2.into()).unwrap();
    let cold = replay(original.model());
    let mut current = BodySet::from_solid(cold.solids().next().unwrap());
    for _ in 0..2 {
        let middle = boolean::intersection(&current, &cutter).unwrap();
        let ends = boolean::difference(&current, &cutter).unwrap();
        assert_eq!(ends.len(), 2);
        for (model, states) in [
            (middle.model(), [false, true, false]),
            (ends.model(), [true, false, true]),
        ] {
            let cold = replay(model);
            for (z, inside) in [q(1, 2), q(3, 2), q(5, 2)].into_iter().zip(states) {
                assert_eq!(
                    cold.solids().any(|solid| solid
                        .classify_point(&Point3::new(q(1, 2), 0.into(), z.clone()))
                        .unwrap()
                        == SolidPointLocation::Inside),
                    inside
                );
            }
        }
        let joined = boolean::union(&ends, &middle).unwrap();
        let cold = replay(joined.model());
        current = BodySet::from_solid(cold.solids().next().unwrap());
        check_selected_cap(current.model(), None);
        assert!(boolean::difference(&current, &original).unwrap().is_empty());
        assert!(boolean::difference(&original, &current).unwrap().is_empty());
        let empty = boolean::difference(&current, &current).unwrap();
        assert!(empty.is_empty());
        assert_eq!(replay(empty.model()).counts().solids, 0);
        current = boolean::union(&empty, &current).unwrap();
    }
    check_selected_cap(
        boolean::difference(&current, &BodySet::empty())
            .unwrap()
            .model(),
        None,
    );
    assert!(
        boolean::intersection(&current, &BodySet::empty())
            .unwrap()
            .is_empty()
    );
    assert!(
        boolean::difference(&BodySet::empty(), &current)
            .unwrap()
            .is_empty()
    );
}

/// Transport both endpoints of every clipped boundary in both directions, including four point-ordered chord traversals.
pub fn selected_chord_charts_keep_original_boundary() {
    let region = clipped_parallel_cap();
    let mut changed = 0;
    for curve in region
        .boundary_loops()
        .iter()
        .flat_map(|b| b.curves().unwrap())
    {
        for source in [curve.clone(), curve.reversed().unwrap()] {
            let chart = source.scalar_chart().unwrap();
            assert_eq!(chart.source(), &source);
            let image = chart.curve();
            assert!(!image.parameter_domain().start().is_algebraic_chord());
            assert!(!image.parameter_domain().end().is_algebraic_chord());
            for (original, mapped) in [
                (
                    source.parameter_endpoints().0,
                    image.parameter_endpoints().0,
                ),
                (
                    source.parameter_endpoints().1,
                    image.parameter_endpoints().1,
                ),
            ] {
                assert_eq!(
                    chart.parameter(original).unwrap().compare(mapped).unwrap(),
                    Ordering::Equal
                );
                let uv = mapped
                    .affine_point(Real::one(), Real::zero(), Real::zero(), Real::from(3))
                    .unwrap();
                let u = uv
                    .affine_form(Real::one(), Real::zero(), Real::zero())
                    .parameter()
                    .unwrap();
                let v = uv
                    .affine_form(Real::zero(), Real::one(), Real::zero())
                    .parameter()
                    .unwrap();
                assert_eq!(u.compare(mapped).unwrap(), Ordering::Equal);
                assert_eq!(v.compare(&Real::from(3).into()).unwrap(), Ordering::Equal);
                assert_eq!(v.scalar(), Some(&Real::from(3)));
                assert!(
                    source
                        .point_at(original)
                        .unwrap()
                        .coincides_with(&image.point_at(mapped).unwrap())
                        .unwrap()
                );
            }
            if source.parameter_domain().start().is_algebraic_chord() {
                changed += 1;
                assert!(image.source_restriction().is_some());
            }
        }
    }
    assert_eq!(changed, 4);
}

/// Find the first matching object key depth-first in a fixture archive so one definition can be corrupted in isolation.
fn first_record_mut<'a>(
    value: &'a mut serde_json::Value,
    key: &str,
) -> Option<&'a mut serde_json::Value> {
    match value {
        serde_json::Value::Object(object) => {
            if object.contains_key(key) {
                return object.get_mut(key);
            }
            object.values_mut().find_map(|v| first_record_mut(v, key))
        }
        serde_json::Value::Array(values) => {
            values.iter_mut().find_map(|v| first_record_mut(v, key))
        }
        _ => None,
    }
}

/// Reject corrupted correspondence, geometry and selection records, check resource limits and readmit the valid archive.
pub fn selected_profile_archives_reject_forged_proofs_and_recover() {
    use serde_json::{Value, json};
    let bodies =
        builder::extrude_curve_region(&clipped_parallel_cap(), 0.into(), 3.into()).unwrap();
    let good: Value = serde_json::from_str(&bodies.model().to_json().unwrap()).unwrap();
    let admit = |value: &Value| {
        RawModel::from_json(&value.to_string(), &ArchiveLimits::default())
            .and_then(RawModel::validate)
    };
    let affine_index = good["selection"]["parameters"]
        .as_array()
        .unwrap()
        .iter()
        .position(|p| p.get("AffineForm").is_some())
        .unwrap();
    let parallel = format!("/selection/parameters/{affine_index}/AffineForm/point/Parallel");
    for mode in 0..7 {
        let mut raw = good.clone();
        match mode {
            0 => {
                first_record_mut(&mut raw["edge_uses"], "Coordinate").unwrap()["scale"] =
                    json!(Real::zero())
            }
            1 => {
                first_record_mut(&mut raw["edge_uses"], "Coordinate").unwrap()["scale"] =
                    json!(Real::from(2))
            }
            2 => {
                first_record_mut(&mut raw["curves"], "Translation").unwrap()["displacement"][0] =
                    json!(Real::one())
            }
            3 => {
                first_record_mut(&mut raw["selection"], "AffineForm").unwrap()["coefficients"][2] =
                    json!(Real::from(99))
            }
            4 => archive_graph::at_mut(&mut raw, &parallel)["distance"] = json!(Real::from(2)),
            5 => {
                archive_graph::at_mut(&mut raw, &parallel)["parameter"] =
                    json!({"Selected":1000000})
            }
            _ => {
                archive_graph::at_mut(&mut raw, &parallel)["parameter"] =
                    json!({"Selected":affine_index});
            }
        }
        let result = admit(&raw);
        assert!(
            matches!(
                result,
                Err(PersistenceError::Build(_))
                    | Err(PersistenceError::Validation(_))
                    | Err(PersistenceError::InvalidReference { .. })
            ),
            "forgery {mode}: {result:?}"
        );
        if mode == 0 {
            assert!(matches!(
                result,
                Err(PersistenceError::Build(
                    BuildError::DegenerateParameterCorrespondence
                ))
            ));
        }
        if mode >= 5 {
            assert!(matches!(
                result,
                Err(PersistenceError::InvalidReference { .. })
            ));
        }
        check_selected_cap(&admit(&good).unwrap(), None);
    }
    // Upstream scalar import guards remain visible at the native archive boundary.
    let real: Value = serde_json::to_value(Real::one()).unwrap();
    for computable in [
        Value::Null,
        json!({"internal":{"Inverse":{"internal":{"Ratio":serde_json::to_value(Real::zero()).unwrap()["rational"].clone()}}}}),
    ] {
        let mut raw = good.clone();
        let mut invalid = real.clone();
        invalid["class"] = json!("Irrational");
        invalid["computable"] = computable;
        first_record_mut(&mut raw["curves"], "PlanarImage").unwrap()["origin"][0] = invalid;
        assert!(matches!(admit(&raw), Err(PersistenceError::Json(_))));
        check_selected_cap(&admit(&good).unwrap(), None);
    }
    let reflected = bodies
        .model()
        .transformed(&Matrix4::from_row_major([
            (-1).into(),
            0.into(),
            0.into(),
            7.into(),
            0.into(),
            1.into(),
            0.into(),
            0.into(),
            0.into(),
            0.into(),
            1.into(),
            0.into(),
            0.into(),
            0.into(),
            0.into(),
            1.into(),
        ]))
        .unwrap();
    let mut raw: Value = serde_json::from_str(&reflected.to_json().unwrap()).unwrap();
    for (denominator, expected) in [
        (json!([]), hypercurve::CurveError::InvalidCurveParameter),
        (
            json!([Real::zero()]),
            hypercurve::CurveError::ZeroRationalPointDenominator,
        ),
    ] {
        first_record_mut(&mut raw, "RationalExpression")
            .expect("reflected correlated expression")["denominator"] = denominator;
        let error = admit(&raw).unwrap_err();
        assert!(
            matches!(
                &error,
                PersistenceError::Build(BuildError::Geometry(
                    GeometryError::PlanarCurve(hypercurve::ExactCurveError::Invalid { cause, .. })
                )) if cause == &expected
            ),
            "{error:?}"
        );
    }
    let limits = ArchiveLimits {
        records: 0,
        ..ArchiveLimits::default()
    };
    assert!(matches!(
        RawModel::from_json(&good.to_string(), &limits),
        Err(PersistenceError::ResourceLimit(ArchiveLimitExceeded {
            resource: ArchiveResource::Records,
            ..
        }))
    ));
    first_record_mut(&mut raw, "RationalExpression").unwrap()["x_numerator"] =
        json!(vec![Real::one(); 40]);
    let limits = ArchiveLimits {
        degree: 16,
        ..ArchiveLimits::default()
    };
    assert!(matches!(
        RawModel::from_json(&raw.to_string(), &limits),
        Err(PersistenceError::ResourceLimit(ArchiveLimitExceeded {
            resource: ArchiveResource::Degree,
            ..
        }))
    ));
    check_selected_cap(&admit(&good).unwrap(), None);
}

/// Extrude a perforated cap and a distant component in both loop orientations and classify points around the hole.
pub fn selected_profiles_keep_holes_components_and_reversal() {
    let original = clipped_parallel_cap();
    let outer =
        CurvePath2::try_new(original.boundary_loops()[0].curves().unwrap().to_vec()).unwrap();
    let p = [
        Uv::new(q(1, 4), q(-1, 2)),
        Uv::new(q(3, 4), q(-1, 2)),
        Uv::new(q(3, 4), q(1, 2)),
        Uv::new(q(1, 4), q(1, 2)),
    ];
    let hole = CurvePath2::try_new(
        (0..4)
            .map(|i| {
                Curve2::try_from(LineSeg2::try_new(p[i].clone(), p[(i + 1) % 4].clone()).unwrap())
                    .unwrap()
            })
            .collect(),
    )
    .unwrap();
    let shift = hypercurve::Similarity2::try_from_real_affine(
        1.into(),
        0.into(),
        0.into(),
        1.into(),
        3.into(),
        0.into(),
    )
    .unwrap();
    let distant = CurvePath2::try_new(
        outer
            .curves()
            .iter()
            .map(|c| c.transform_similarity(&shift).unwrap())
            .collect(),
    )
    .unwrap();
    let gap: Real = "1e-12".parse().unwrap();
    for reverse in [false, true] {
        let paths = [outer.clone(), hole.clone(), distant.clone()]
            .into_iter()
            .map(|p| if reverse { p.reversed().unwrap() } else { p })
            .collect::<Vec<_>>();
        let region = CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            &paths,
            &[
                CurveRegionLoopRole::Material,
                CurveRegionLoopRole::Hole,
                CurveRegionLoopRole::Material,
            ],
            &[FillRule::NonZero; 3],
        )
        .unwrap();
        let bodies = builder::extrude_curve_region(&region, 0.into(), 3.into()).unwrap();
        assert_eq!(bodies.len(), 2);
        let cold = replay(bodies.model());
        for (x, y, wanted) in [
            (q(1, 2), Real::zero(), SolidPointLocation::Outside),
            (q(1, 8), Real::zero(), SolidPointLocation::Inside),
            (q(1, 4), Real::zero(), SolidPointLocation::Boundary),
            (q(1, 4) - &gap, Real::zero(), SolidPointLocation::Inside),
            (q(1, 4) + &gap, Real::zero(), SolidPointLocation::Outside),
            (q(7, 2), Real::zero(), SolidPointLocation::Inside),
            (Real::from(2), Real::zero(), SolidPointLocation::Outside),
        ] {
            let point = Point3::new(x, y, 1.into());
            let locations = cold
                .solids()
                .map(|s| s.classify_point(&point).unwrap())
                .collect::<Vec<_>>();
            let actual = if locations.contains(&SolidPointLocation::Inside) {
                SolidPointLocation::Inside
            } else if locations.contains(&SolidPointLocation::Boundary) {
                SolidPointLocation::Boundary
            } else {
                SolidPointLocation::Outside
            };
            assert_eq!(actual, wanted);
        }
    }
}

/// Exhaust a zero-work validation budget and replay the valid cap with certified receipts under both policies.
pub fn selected_profiles_preserve_certainty_and_budget_recovery() {
    let bodies =
        builder::extrude_curve_region(&clipped_parallel_cap(), 0.into(), 3.into()).unwrap();
    let json = bodies.model().to_json().unwrap();
    let denied = OperationContext::strict(WorkBudget::ZERO).evaluate(|| {
        RawModel::from_json(&json, &ArchiveLimits::default())
            .unwrap()
            .validate()
    });
    assert_eq!(denied.result.unwrap_err().limit(), 0);
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
        hypercurve::PredicatePolicy::STRICT,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            let cold = replay(bodies.model());
            check_selected_cap(&cold, None);
        });
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
    }
    check_selected_cap(&replay(bodies.model()), None);
}
