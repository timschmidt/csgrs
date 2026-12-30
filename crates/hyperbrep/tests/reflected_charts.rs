//! Orientation-reversing transforms of models that share one pcurve between
//! surface charts with different reflection axes.
//!
//! The plane maps `u` to `−u`. The rational Bézier chart maps it to
//! `1 − u`, reflecting about `u = 1/2`. Both reverse the trim traversal.
//! The expected sets are those of the same models built without sharing,
//! and transforms must commute with Booleans: `T(A op B) = T(A) op T(B)`.

use hyperbrep::*;
use std::cmp::Ordering;

/// Construct the exact rational coordinates used by the sample grid and affine maps.
fn q(numerator: i64, denominator: i64) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Assemble an exact model-space sample without a floating-point conversion.
fn point(x: Real, y: Real, z: Real) -> Point3 {
    Point3::new(x, y, z)
}

/// Require a strict equality decision for two measured scalars.
fn exact(left: &Real, right: &Real) -> bool {
    hyperlimit::compare_reals(left, right, hyperlimit::PredicatePolicy::STRICT).value()
        == Some(Ordering::Equal)
}

/// Sum the volumes of the fixture’s solids, whose material interiors are disjoint.
fn volume(model: &Model) -> Real {
    model
        .solids()
        .fold(Real::zero(), |sum, solid| sum + solid.volume().unwrap())
}

/// Classify the sample in the union of the fixture solids, giving interior precedence over boundary.
fn locate(model: &Model, sample: &Point3) -> SolidPointLocation {
    let mut location = SolidPointLocation::Outside;
    for solid in model.solids() {
        match solid.classify_point(sample).unwrap() {
            SolidPointLocation::Inside => return SolidPointLocation::Inside,
            SolidPointLocation::Boundary => location = SolidPointLocation::Boundary,
            SolidPointLocation::Outside => {}
        }
    }
    location
}

/// Rebuild and validate the archived model and require deterministic serialization.
fn replay(model: &Model) -> Model {
    let json = model.to_json().unwrap();
    let replayed = RawModel::from_json(&json, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(replayed.to_json().unwrap(), json);
    replayed
}

/// Recognize the directed chart segment from (0,0) to (1,0) by its family and endpoint coordinates.
fn is_unit_segment(pcurve: PcurveRef<'_>) -> bool {
    let curve = pcurve.geometry();
    let start = curve.point_at(&curve.start_parameter()).unwrap();
    let end = curve.point_at(&curve.end_parameter()).unwrap();
    curve.kind() == hypercurve::CurveFamily2::Line
        && start.coordinates() == Some(&hypercurve::Point2::new(0.into(), 0.into()))
        && end.coordinates() == Some(&hypercurve::Point2::new(1.into(), 0.into()))
}

/// A unit-square sweep along a curved path. Its top cap (a plane chart) and
/// one side (a rational Bézier chart) each own the segment (0,0)→(1,0).
fn unit_square_sweep() -> BodySet {
    let square = [(0, 0), (1, 0), (1, 1), (0, 1)].map(|(x, y)| Point2::new(x.into(), y.into()));
    let path = Curve3::rational_bezier(
        vec![
            point(Real::zero(), Real::zero(), Real::zero()),
            point(Real::one(), Real::zero(), Real::one()),
            point(Real::zero(), Real::zero(), Real::from(4)),
        ],
        vec![Real::one(), Real::from(2), Real::from(3)],
    )
    .unwrap();
    builder::sweep_curve(&square, Vector3::x(), Vector3::y(), path).unwrap()
}

/// The same model with the top cap's use of that segment pointing at the
/// side's record, through the public edit API.
fn shared_pcurve_sweep(sweep: &BodySet) -> Model {
    let model = sweep.model();
    let mut cap_use = None;
    let mut side_use = None;
    for edge_use in model.edge_uses() {
        if !is_unit_segment(edge_use.pcurve()) {
            continue;
        }
        let face = edge_use.wire().face();
        match face.surface().geometry().kind() {
            SurfaceKind::Plane if face.orientation() == Orientation::Forward => {
                cap_use = Some(edge_use);
            }
            SurfaceKind::RationalBezier if side_use.is_none() => side_use = Some(edge_use),
            _ => {}
        }
    }
    let (cap_use, side_use) = (cap_use.unwrap(), side_use.unwrap());
    let mut edit = model.edit();
    edit.replace_edge_use(
        cap_use,
        cap_use.edge(),
        cap_use.direction(),
        side_use.pcurve(),
        cap_use.parameter_correspondence().clone(),
    )
    .unwrap();
    let shared = edit.commit().unwrap();
    let shared_uses = shared
        .edge_uses()
        .filter(|edge_use| edge_use.pcurve().index() == side_use.pcurve().index())
        .count();
    assert_eq!(shared_uses, 2);
    shared
}

/// Probe rational heights and lateral offsets inside, outside and on the swept fixtures.
fn samples() -> Vec<Point3> {
    let mut samples = Vec::new();
    for z in [Real::zero(), q(1, 2), Real::from(2), Real::from(4), q(9, 2)] {
        for (x, y) in [
            (q(1, 2), q(1, 2)),
            (Real::from(1), q(1, 2)),
            (Real::from(2), q(1, 2)),
            (q(3, 2), q(1, 4)),
            (q(1, 4), q(1, 4)),
            (-q(1, 2), q(1, 2)),
        ] {
            samples.push(point(x, y, z.clone()));
        }
    }
    samples
}

/// Exercise reflection alone, with uniform dilation, and with shear and unequal axial scales.
fn reversing_transforms() -> Vec<Matrix4> {
    vec![
        Matrix4::affine_nonuniform_scale([-Real::one(), Real::one(), Real::one()]),
        Matrix4::affine_nonuniform_scale([-Real::from(2), Real::from(2), Real::from(2)]),
        // A reflection composed with shear and nonuniform scale.
        Matrix4::from_row_major([
            -Real::from(2),
            Real::zero(),
            q(1, 2),
            Real::one(),
            Real::zero(),
            Real::from(3),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            q(1, 3),
            Real::from(4),
            -Real::one(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::one(),
        ]),
    ]
}

/// Check both directed images of the same unit segment in chart coordinates.
#[test]
fn shared_segment_reflects_about_zero_and_one_half() {
    let source = shared_pcurve_sweep(&unit_square_sweep());
    let moved = source.transformed(&reversing_transforms()[0]).unwrap();
    let shared = source
        .edge_uses()
        .find(|usage| {
            let face = usage.wire().face();
            face.surface().geometry().kind() == SurfaceKind::Plane
                && face.orientation() == Orientation::Forward
                && is_unit_segment(usage.pcurve())
        })
        .unwrap()
        .pcurve();
    let mut images = Vec::new();
    for (before, after) in source.edge_uses().zip(moved.edge_uses()) {
        if before.pcurve().index() != shared.index() {
            continue;
        }
        let (start, end) = match after.wire().face().surface().geometry().kind() {
            SurfaceKind::Plane => (-1, 0),
            SurfaceKind::RationalBezier => (0, 1),
            kind => panic!("unexpected shared chart {kind:?}"),
        };
        let curve = after.pcurve().geometry();
        for (parameter, u) in [
            (curve.start_parameter(), start),
            (curve.end_parameter(), end),
        ] {
            assert_eq!(
                curve.point_at(&parameter).unwrap().coordinates(),
                Some(&hypercurve::Point2::new(u.into(), 0.into()))
            );
        }
        images.push(start);
    }
    images.sort_unstable();
    assert_eq!(images, [-1, 0]);
}

#[test]
/// Check chart splitting, transformed volume, sampled membership, replay and inverse transport.
fn reflections_transport_a_pcurve_shared_across_chart_pivots() {
    let sweep = unit_square_sweep();
    let independent = sweep.model().clone();
    let shared = shared_pcurve_sweep(&sweep);
    let replayed = replay(&shared);
    assert!(exact(&volume(&shared), &volume(&independent)));
    for transform in reversing_transforms() {
        let scale = transform.determinant().abs();
        let expected_volume = &volume(&independent) * &scale;
        let reference = independent.transformed(&transform).unwrap();
        for source in [&shared, &replayed] {
            let moved = source.transformed(&transform).unwrap();
            let mut edit = source.edit();
            edit.transform(&transform).unwrap();
            let committed = edit.commit().unwrap();
            assert!(!committed.same_revision(source));
            assert_eq!(committed.counts().pcurves, moved.counts().pcurves);
            assert!(exact(&volume(&committed), &expected_volume));
            // One record per pivot: the shared segment splits once.
            assert_eq!(moved.counts().pcurves, source.counts().pcurves + 1);
            assert!(exact(&volume(&moved), &expected_volume));
            let moved_replay = replay(&moved);
            assert!(exact(&volume(&moved_replay), &expected_volume));
            for sample in samples() {
                let image = transform.transform_point3(&sample).unwrap();
                let expected = locate(&independent, &sample);
                assert_eq!(locate(&reference, &image), expected);
                assert_eq!(locate(&moved, &image), expected, "{sample:?}");
                assert_eq!(locate(&committed, &image), expected);
                assert_eq!(locate(&moved_replay, &image), expected);
            }
            // Reflecting back restores the set without another split.
            let restored = moved
                .transformed(&transform.clone().inverse().unwrap())
                .unwrap();
            assert_eq!(restored.counts().pcurves, moved.counts().pcurves);
            assert!(exact(&volume(&restored), &volume(&independent)));
            for sample in samples() {
                assert_eq!(locate(&restored, &sample), locate(&independent, &sample));
            }
        }
    }
}

#[test]
/// Compare both orders of transformation and Boolean evaluation on a slab cutting the sweep.
fn reflections_of_shared_pcurve_models_commute_with_booleans() {
    let sweep = unit_square_sweep();
    let shared = BodySet::from_solid(shared_pcurve_sweep(&sweep).solids().next().unwrap());
    let slab = builder::cuboid(
        point(-Real::from(2), -Real::from(2), Real::one()),
        point(Real::from(3), Real::from(3), Real::from(3)),
    )
    .unwrap();
    for transform in reversing_transforms() {
        let moved_shared = shared.transformed(&transform).unwrap();
        let moved_slab = slab.transformed(&transform).unwrap();
        for (operation, before, after) in [
            (
                "intersection",
                boolean::intersection(&shared, &slab).unwrap(),
                boolean::intersection(&moved_shared, &moved_slab).unwrap(),
            ),
            (
                "difference",
                boolean::difference(&shared, &slab).unwrap(),
                boolean::difference(&moved_shared, &moved_slab).unwrap(),
            ),
        ] {
            let image = before.transformed(&transform).unwrap();
            let scale = transform.determinant().abs();
            assert!(
                exact(&volume(after.model()), &(&volume(before.model()) * &scale)),
                "{operation}"
            );
            assert!(exact(&volume(image.model()), &volume(after.model())));
            for sample in samples() {
                let mapped = transform.transform_point3(&sample).unwrap();
                let expected = locate(before.model(), &sample);
                assert_eq!(
                    locate(after.model(), &mapped),
                    expected,
                    "{operation} {sample:?}"
                );
                assert_eq!(locate(image.model(), &mapped), expected);
            }
        }
    }
}

/// Exchange two single-wire face records, either moving the wires themselves
/// or moving their traversals into the destination wires.
fn swapped_faces(model: &Model, side: SurfaceKind, move_uses: bool) -> Edit {
    let cap = model
        .faces()
        .find(|f| {
            f.surface().geometry().kind() == SurfaceKind::Plane
                && f.orientation() == Orientation::Forward
        })
        .unwrap();
    let wall = model
        .faces()
        .find(|f| f.surface().geometry().kind() == side)
        .unwrap();
    let mut edit = model.edit();
    for (target, donor) in [(cap, wall), (wall, cap)] {
        let mut wire = donor.outer().unwrap();
        if move_uses {
            let uses = wire.edge_uses().collect::<Vec<_>>();
            wire = target.outer().unwrap();
            edit.replace_wire(wire, &uses).unwrap();
        }
        edit.replace_face(target, donor.surface(), donor.orientation(), wire, &[])
            .unwrap();
    }
    edit
}

/// A failed map must leave the exchange intact. Transforming in place must
/// then produce the same archive as transforming the committed exchange.
fn transform_exchange(mut edit: Edit, map: &Matrix4) -> Model {
    let source = edit.source().to_json().unwrap();
    let expected = edit.clone().commit().unwrap().transformed(map).unwrap();
    let singular = Matrix4::affine_nonuniform_scale([Real::one(), Real::one(), Real::zero()]);
    assert!(matches!(
        edit.transform(&singular),
        Err(EditError::Geometry(GeometryError::SingularTransform))
    ));
    edit.transform(map).unwrap();
    assert_eq!(edit.source().to_json().unwrap(), source);
    let moved = edit.commit().unwrap();
    assert_eq!(moved.to_json().unwrap(), expected.to_json().unwrap());
    replay(&moved)
}

/// Only the wall chart scales its height, even after swapping cap and wall slots.
#[test]
fn staged_cylinder_charts_follow_the_current_face() {
    let body = builder::cylinder(2.into(), 3.into()).unwrap();
    for move_uses in [false, true] {
        for x in [2, -2] {
            let map = Matrix4::affine_nonuniform_scale([x.into(), 2.into(), 2.into()]);
            let moved = transform_exchange(
                swapped_faces(body.model(), SurfaceKind::Cylinder, move_uses),
                &map,
            );
            assert!(exact(&volume(&moved), &(Real::from(96) * Real::pi())));
            for (radius, expected) in [
                (3, SolidPointLocation::Inside),
                (4, SolidPointLocation::Boundary),
                (5, SolidPointLocation::Outside),
            ] {
                assert_eq!(
                    locate(&moved, &point(radius.into(), 0.into(), 3.into())),
                    expected
                );
            }
        }
    }
}

/// Select the reflection pivot from the staged plane or Bézier chart for each use.
#[test]
fn staged_reflections_split_the_shared_segment_at_the_current_pivots() {
    let sweep = unit_square_sweep();
    let model = shared_pcurve_sweep(&sweep);
    for move_uses in [false, true] {
        let map = &reversing_transforms()[0];
        let moved = transform_exchange(
            swapped_faces(&model, SurfaceKind::RationalBezier, move_uses),
            map,
        );
        assert_eq!(moved.counts().pcurves, model.counts().pcurves + 1);
        assert!(exact(&volume(&moved), &Real::from(4)));
    }
}

/// Axial stretching preserves the circular profiles of a certified cylinder prism.
#[test]
fn staged_axial_stretch_uses_the_edited_prism_proof() {
    let body = builder::cylinder(2.into(), 3.into()).unwrap();
    let map = Matrix4::affine_nonuniform_scale([1.into(), 1.into(), 2.into()]);
    let moved = transform_exchange(
        swapped_faces(body.model(), SurfaceKind::Cylinder, true),
        &map,
    );
    assert!(exact(&volume(&moved), &(Real::from(24) * Real::pi())));
}

/// Identity needs no chart owner. Reflection must wait for the second
/// replacement to resolve a temporary duplicate, then accept a retry.
#[test]
fn staged_ambiguous_chart_can_be_repaired_after_refusal() {
    let body = builder::cylinder(2.into(), 3.into()).unwrap();
    let model = body.model();
    let cap = model
        .faces()
        .find(|f| f.surface().geometry().kind() == SurfaceKind::Plane)
        .unwrap();
    let wall = model
        .faces()
        .find(|f| f.surface().geometry().kind() == SurfaceKind::Cylinder)
        .unwrap();
    let mut edit = model.edit();
    edit.replace_face(
        cap,
        wall.surface(),
        wall.orientation(),
        wall.outer().unwrap(),
        &[],
    )
    .unwrap();
    edit.transform(&Matrix4::identity()).unwrap();
    let reflection = &reversing_transforms()[0];
    assert!(matches!(edit.transform(reflection),
        Err(EditError::Validation(report)) if matches!(report.errors(), [BuildError::WireAlreadyOwned(_)])));
    edit.replace_face(
        wall,
        cap.surface(),
        cap.orientation(),
        cap.outer().unwrap(),
        &[],
    )
    .unwrap();
    let moved = transform_exchange(edit, reflection);
    assert!(exact(&volume(&moved), &(Real::from(12) * Real::pi())));
}

/// All missing or multiply owned boundaries must be repairable through
/// the original references, even after a partial reverse lookup rebuild.
#[test]
fn staged_chart_transport_requires_one_owner_at_each_level() {
    let body = builder::cylinder(2.into(), 3.into()).unwrap();
    let model = body.model();
    let cap = model
        .faces()
        .find(|f| f.surface().geometry().kind() == SurfaceKind::Plane)
        .unwrap();
    let wire = cap.outer().unwrap();
    let uses = wire.edge_uses().collect::<Vec<_>>();
    let map = Matrix4::affine_nonuniform_scale([2.into(), 2.into(), 2.into()]);
    let mut edit = model.edit();
    let mut repeated = uses.clone();
    repeated.push(uses[0]);
    edit.replace_wire(wire, &repeated).unwrap();
    assert!(
        matches!(edit.transform(&map), Err(EditError::Validation(report))
        if matches!(report.errors(), [BuildError::EdgeUseAlreadyOwned(_)]))
    );
    edit.replace_wire(wire, &uses[1..]).unwrap();
    assert!(
        matches!(edit.transform(&map), Err(EditError::Validation(report))
        if matches!(report.errors(), [BuildError::OrphanEdgeUse(_)]))
    );
    edit.replace_wire(wire, &uses).unwrap();
    edit.replace_whole_face(cap, cap.surface(), cap.orientation())
        .unwrap();
    assert!(
        matches!(edit.transform(&map), Err(EditError::Validation(report))
        if matches!(report.errors(), [BuildError::OrphanWire(_)]))
    );
    edit.replace_face(cap, cap.surface(), cap.orientation(), wire, &[])
        .unwrap();
    let moved = transform_exchange(edit, &map);
    assert!(exact(&volume(&moved), &(Real::from(96) * Real::pi())));
}

/// Record the strict comparisons for a reflected dilation without
/// reparenting, including its affine and similarity checks.
#[cfg(feature = "dispatch-trace")]
#[test]
fn staged_reflection_checks_the_map_once() {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        dispatch_trace::reset();
        let receipt = hypercurve::evaluate_under(policy, || {
            let body = builder::cylinder(2.into(), 3.into()).unwrap();
            let map = &reversing_transforms()[1];
            let mut edit = body.model().edit();
            dispatch_trace::with_recording(|| edit.transform(map).unwrap());
            let trace = dispatch_trace::take_trace();
            let moved = edit.commit().unwrap();
            assert!(exact(&volume(&moved), &(Real::from(96) * Real::pi())));
            trace.path_count("hyperlimit", "compare_reals", "exact-rational")
        });
        assert_eq!(receipt.certainty(), hypercurve::CurveCertainty::Certified);
        assert_eq!(receipt.into_unverified(), 81);
    }
}
