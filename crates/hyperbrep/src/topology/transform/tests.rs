//! Check ownership of pcurve records when one similarity acts on different surface charts.
use super::*;

/// Scale a cylinder and a plane sharing a vertical chart segment.
/// Only the cylinder height doubles. Reflection reverses traversal
/// even on the displaced, unused planar record. Check the replayed
/// solid volume and planar face area independently.
#[test]
fn one_pcurve_shared_by_planar_and_axial_charts_is_separated_on_scaling() {
    let (cylinder, _) = crate::construction::cylinder(Real::one(), Real::one()).unwrap();
    let width = (Real::pi() / Real::from(2)).unwrap();
    let points = [
        CurvePoint2::new(Real::zero(), Real::zero()),
        CurvePoint2::new(width.clone(), Real::zero()),
        CurvePoint2::new(width, Real::one()),
        CurvePoint2::new(Real::zero(), Real::one()),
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
    let (plane, _) = crate::construction::planar_face(
        &path,
        &[],
        Point3::new(20.into(), 0.into(), 0.into()),
        Vector3::x(),
        Vector3::y(),
    )
    .unwrap();
    let mut builder = ArenaModelBuilder::new();
    cylinder.append_to_builder(&mut builder).unwrap();
    plane.append_to_builder(&mut builder).unwrap();
    let mut combined = builder.finish().unwrap();
    let mut target = None;
    let mut source = None;
    for (id, edge_use) in combined.edge_uses() {
        let Some(line) = combined.pcurve(edge_use.pcurve()).unwrap().line_segment() else {
            continue;
        };
        if line.start() != &points[3] || line.end() != &points[0] {
            continue;
        }
        let face = combined.data.wire_face[combined.data.edge_use_wire[id.index()].index()];
        let kind = combined.data.surfaces[combined.data.faces[face.index()].surface.index()].kind();
        if kind == SurfaceKind::Cylinder {
            source = Some(id);
        }
        if kind == SurfaceKind::Plane && combined.data.face_shell[face.index()].index() == 1 {
            target = Some(id);
        }
    }
    let planar_use = target.unwrap();
    let axial_use = source.unwrap();
    let unused = combined.edge_use(planar_use).unwrap().pcurve();
    let shared = combined.edge_use(axial_use).unwrap().pcurve();
    let data = Arc::make_mut(&mut combined.data);
    data.edge_uses[planar_use.index()].pcurve = shared;
    invalidate_model_certificates(data);
    let combined = combined.to_raw().unwrap().validate().unwrap();
    for reflected in [false, true] {
        let map = Matrix4::affine_nonuniform_scale([
            Real::from(if reflected { -2 } else { 2 }),
            Real::from(2),
            Real::from(2),
        ]);
        let moved = combined.transformed(&map).unwrap();
        assert_eq!(moved.counts().pcurves, combined.counts().pcurves + 1);
        let planar = moved.edge_use(planar_use).unwrap().pcurve();
        let axial = moved.edge_use(axial_use).unwrap().pcurve();
        assert_ne!(planar, axial);
        for (id, height) in [(planar, 1), (axial, 2), (unused, 1)] {
            let curve = moved.pcurve(id).unwrap().curve();
            let (start, end) = if reflected { (0, height) } else { (height, 0) };
            for (point, y) in [(curve.start(), start), (curve.end(), end)] {
                assert!(
                    point
                        .coincides_with(&CurvePoint2::from_values(0, y).into())
                        .unwrap()
                );
            }
        }
        let json = moved.to_json().unwrap();
        let replay = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(replay.to_json().unwrap(), json);
        let solid = replay.solids().next().unwrap().0;
        assert_eq!(
            compare_reals(
                &replay.solid_volume(solid).unwrap(),
                &(Real::from(8) * Real::pi()),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(std::cmp::Ordering::Equal)
        );
        let face = replay.faces().last().unwrap().0;
        assert_eq!(
            compare_reals(
                &replay.face_area(face).unwrap(),
                &(Real::from(2) * Real::pi()),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(std::cmp::Ordering::Equal)
        );
    }
}

/// Compare exact predicates against the parent dispatch paths.
/// Warm once per policy and require identical serialized output
/// when recording the second transform.
#[cfg(feature = "dispatch-trace")]
fn check_transform_dispatch(
    source: &ArenaModel,
    map: &Matrix4,
    rational: u64,
    certified: u64,
    signs: u64,
) {
    use hypercurve::PredicatePolicy;
    use hyperreal::dispatch_trace;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        hypercurve::evaluate_under(policy, || {
            let run = || source.transformed(map).unwrap();
            let warm = run();
            dispatch_trace::reset();
            let moved = dispatch_trace::with_recording(run);
            let counts = dispatch_trace::take_trace();
            assert_eq!(
                counts.path_count("hyperlimit", "compare_reals", "exact-rational"),
                rational
            );
            assert_eq!(
                counts.path_count("hyperlimit", "compare_reals", "certified-real-ordering"),
                certified
            );
            assert_eq!(
                counts.path_count(
                    "hyperlimit",
                    "resolve_real_sign_direct",
                    "structural-real-facts"
                ),
                signs
            );
            assert_eq!(moved.to_json().unwrap(), warm.to_json().unwrap());
        })
        .certified()
        .unwrap();
    }
}

/// Reject a specific initial array. Require the error at the model
/// boundary before any revision or stale cache can escape.
#[track_caller]
fn refuse<T>(count: usize, run: impl FnOnce() -> Result<ArenaModel, GeometryError>) {
    let result = crate::reservation::with_refused_layout::<T, _>(Some(count), 0, run);
    assert_eq!(
        result.unwrap_err(),
        GeometryError::Numeric(hyperreal::Problem::Exhausted)
    );
}

/// Check cold replay separately from volume. A copied revision must
/// retain the full incidence and directed chart descriptions.
#[track_caller]
fn replay(model: &ArenaModel, solid: SolidId, volume: Real) {
    let bytes = model.to_json().unwrap();
    let cold = crate::ImportedModel::from_json(&bytes, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(cold.to_json().unwrap(), bytes);
    for revision in [model, &cold] {
        assert_eq!(
            compare_reals(
                &revision.solid_volume(solid).unwrap(),
                &volume,
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(std::cmp::Ordering::Equal)
        );
    }
}

/// A rectangular through hole cuts two cap wires. Preserve all slot
/// identities and invalidate bounds and planar caches on success only.
#[test]
fn transform_storage_incidence() {
    let square = |lo: i32, hi: i32| {
        [(lo, lo), (hi, lo), (hi, hi), (lo, hi)].map(|(x, y)| Point2::new(x.into(), y.into()))
    };
    let (source, id) = crate::construction::extrude_region(
        &square(0, 4),
        &[square(1, 3).to_vec()],
        0.into(),
        4.into(),
    )
    .unwrap();
    let bytes = source.to_json().unwrap();
    source.bounds().unwrap();
    let cap = source.faces().next().unwrap().0;
    assert_eq!(source.face_contours(cap).unwrap().len(), 2);
    for x in [2, -2] {
        let map = Matrix4::affine_nonuniform_scale([x.into(), 2.into(), 2.into()]);
        let run = || source.transformed(&map);
        #[cfg(feature = "dispatch-trace")]
        check_transform_dispatch(&source, &map, 63, 0, 0);
        refuse::<Vertex>(16, run);
        refuse::<Curve3>(24, run);
        refuse::<Surface>(10, run);
        refuse::<Pcurve>(48, run);
        refuse::<EdgeUse>(48, run);
        refuse::<Edge>(24, run);
        refuse::<Wire>(12, run);
        refuse::<EdgeUseId>(4, run);
        refuse::<Face>(10, run);
        refuse::<WireId>(1, run);
        refuse::<Shell>(1, run);
        refuse::<FaceId>(10, run);
        refuse::<Solid>(1, run);
        refuse::<Vec<EdgeId>>(16, run);
        refuse::<EdgeId>(3, run);
        refuse::<Vec<EdgeUseId>>(24, run);
        refuse::<EdgeUseId>(2, run);
        refuse::<WireId>(48, run);
        refuse::<FaceId>(12, run);
        refuse::<ShellId>(10, run);
        refuse::<Option<SolidId>>(1, run);
        refuse::<bool>(1, run);
        refuse::<OnceLock<Vec<Contour2>>>(10, run);
        assert_eq!(source.to_json().unwrap(), bytes);
        assert!(source.data.bounds.get().is_some());
        assert!(source.data.face_contours[cap.index()].get().is_some());
        let moved = run().unwrap();
        assert!(moved.data.bounds.get().is_none());
        assert!(
            moved
                .data
                .face_contours
                .iter()
                .all(|slot| slot.get().is_none())
        );
        assert_eq!(moved.data.vertex_edges, source.data.vertex_edges);
        assert_eq!(moved.data.edge_uses_by_edge, source.data.edge_uses_by_edge);
        for (wire, original) in moved.data.wires.iter().zip(&source.data.wires) {
            if x < 0 {
                assert!(wire.edge_uses.iter().eq(original.edge_uses.iter().rev()));
            } else {
                assert_eq!(wire.edge_uses, original.edge_uses);
            }
        }
        replay(&moved, id, 384.into());
    }
}

/// Even an absent family needs a slot so secondary proofs remain
/// aligned with solid IDs. A whole sphere has no trim or edge tables.
#[test]
fn transform_storage_proof_tables() {
    let (source, id) = crate::construction::sphere(3.into()).unwrap();
    let run = || source.transformed(&Matrix4::identity());
    #[cfg(feature = "dispatch-trace")]
    check_transform_dispatch(&source, &Matrix4::identity(), 19, 1, 0);
    refuse::<Option<CertifiedCylinderShell>>(1, run);
    refuse::<Option<CertifiedSphereShell>>(1, run);
    refuse::<Option<CertifiedSpherePairShell>>(1, run);
    refuse::<Option<CertifiedConeFrustumShell>>(1, run);
    refuse::<Option<CertifiedTorusShell>>(1, run);
    refuse::<Option<CertifiedRevolutionShell>>(1, run);
    refuse::<Option<CertifiedLoftShell>>(1, run);
    refuse::<Option<CertifiedCurveSweepShell>>(1, run);
    refuse::<Option<CertifiedPrismShell>>(1, run);
    refuse::<Option<CertifiedAxialShell>>(1, run);
    refuse::<Option<CertifiedTensorGraphShell>>(1, run);
    replay(&run().unwrap(), id, Real::from(36) * Real::pi());
}

/// Axial scale and reflection have different chart grouping rules.
/// A nonsimilarity replaces cylindrical walls with extrusion supports.
#[test]
fn transform_storage_charts() {
    let (source, id) = crate::construction::cylinder(2.into(), 4.into()).unwrap();
    let n = source.data.pcurves.len();
    for x in [2, -2] {
        let map = Matrix4::affine_nonuniform_scale([x.into(), 2.into(), 2.into()]);
        let run = || source.transformed(&map);
        #[cfg(feature = "dispatch-trace")]
        check_transform_dispatch(&source, &map, 81, 16, 16);
        refuse::<Vec<(bool, Real, PcurveId)>>(n, run);
        assert_eq!(
            crate::reservation::with_refused_reservation::<(bool, Real, PcurveId), _>(0, run)
                .unwrap_err(),
            GeometryError::Numeric(hyperreal::Problem::Exhausted)
        );
        refuse::<Pcurve>(n, run);
        refuse::<EdgeUse>(source.data.edge_uses.len(), run);
        replay(&run().unwrap(), id, Real::from(128) * Real::pi());
    }
    let mirror = Matrix4::affine_nonuniform_scale([(-1).into(), 1.into(), 1.into()]);
    #[cfg(feature = "dispatch-trace")]
    check_transform_dispatch(&source, &mirror, 81, 16, 0);
    refuse::<Option<Real>>(n, || source.transformed(&mirror));
    replay(
        &source.transformed(&mirror).unwrap(),
        id,
        Real::from(16) * Real::pi(),
    );
    let stretch = Matrix4::affine_nonuniform_scale([1.into(), 1.into(), 2.into()]);
    #[cfg(feature = "dispatch-trace")]
    check_transform_dispatch(&source, &stretch, 92, 48, 0);
    refuse::<Surface>(source.data.surfaces.len(), || source.transformed(&stretch));
    let moved = source.transformed(&stretch).unwrap();
    assert!(moved.data.certified_prisms[id.index()].is_some());
    assert!(moved.data.certified_cylinders[id.index()].is_none());
    replay(&moved, id, Real::from(32) * Real::pi());
}

/// The translated section has constant area twelve. Preserve the
/// excluded hole after reflection and native replay.
#[test]
fn transform_storage_sweep() {
    let square = |lo: i32, hi: i32| {
        [(lo, lo), (hi, lo), (hi, hi), (lo, hi)].map(|(x, y)| Point2::new(x.into(), y.into()))
    };
    let path = Curve3::rational_bezier(
        [(0, 0), (1, 1), (0, 4)]
            .map(|(x, z)| Point3::new(x.into(), 0.into(), z.into()))
            .to_vec(),
        vec![1.into(), 2.into(), 3.into()],
    )
    .unwrap();
    let (source, id) = crate::construction::sweep_curve_region(
        &square(0, 4),
        &[square(1, 3).to_vec()],
        Vector3::x(),
        Vector3::y(),
        path,
    )
    .unwrap();
    let map = Matrix4::affine_nonuniform_scale([(-1).into(), 1.into(), 1.into()]);
    #[cfg(feature = "dispatch-trace")]
    check_transform_dispatch(&source, &map, 160, 0, 0);
    refuse::<Contour2>(1, || source.transformed(&map));
    let moved = source.transformed(&map).unwrap();
    let proof = moved.data.certified_curve_sweeps[id.index()]
        .as_ref()
        .unwrap();
    assert_eq!(proof.holes.len(), 1);
    assert_eq!(proof.holes[0].segments().len(), 4);
    replay(&moved, id, 48.into());
}

/// Restore a cyclically shifted wire before reflecting. A refused
/// owner refresh or later table copy must leave the staged edit reusable.
#[test]
fn transform_storage_staged_owners() {
    let source = crate::builder::cylinder(2.into(), 4.into()).unwrap();
    let model = source.model();
    let wire = model.wires().next().unwrap();
    let mut uses: Vec<_> = wire.edge_uses().collect();
    let mut edit = model.edit();
    uses.rotate_left(1);
    edit.replace_wire(wire, &uses).unwrap();
    uses.rotate_right(1);
    edit.replace_wire(wire, &uses).unwrap();
    let map = Matrix4::affine_nonuniform_scale([(-1).into(), 1.into(), 1.into()]);
    let exhausted = EditError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted));
    assert_eq!(
        crate::reservation::with_refused_layout::<bool, _>(
            Some(model.edge_uses().len()),
            0,
            || edit.transform(&map).map(|_| ())
        )
        .unwrap_err(),
        exhausted
    );
    assert_eq!(
        crate::reservation::with_refused_layout::<Face, _>(Some(6), 0, || edit
            .transform(&map)
            .map(|_| ()))
        .unwrap_err(),
        exhausted
    );
    edit.transform(&map).unwrap();
    let committed = edit.commit().unwrap();
    assert_eq!(
        committed.to_json().unwrap(),
        model.transformed(&map).unwrap().to_json().unwrap()
    );
}

/// Basis controls transform as vectors. Translation of the origin
/// must never enter them, even on retry with nonconstant weights.
#[test]
fn transform_storage_frame_controls() {
    let points = [1, 2, 3].map(|x| Point3::new(x.into(), 1.into(), 0.into()));
    let weights = [1, 2, 3].map(Real::from);
    let curve = Curve3::rational_bezier(points.to_vec(), weights.to_vec()).unwrap();
    let map = Matrix4::affine_translation([7.into(), 8.into(), 9.into()]);
    let run = || transform_vector_curve(&curve, &map);
    for failure in [
        crate::reservation::with_refused_layout::<Point3, _>(Some(3), 0, run),
        crate::reservation::with_refused_layout::<Real, _>(Some(3), 0, run),
    ] {
        assert_eq!(
            failure.unwrap_err(),
            GeometryError::Numeric(hyperreal::Problem::Exhausted)
        );
    }
    let result = run().unwrap();
    let net = result.rational_bezier_geometry().unwrap();
    assert_eq!(net.control_points, points);
    assert_eq!(net.weights, weights);
}
