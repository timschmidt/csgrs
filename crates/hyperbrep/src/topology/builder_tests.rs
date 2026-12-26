//! Admission-proof lifetime, whole-solid scope and replay regressions.

use super::*;
use crate::construction::{self, SphereVoid};
use std::cmp::Ordering;

/// Embed exact integer coordinates for the model and its query witnesses.
fn point(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(x.into(), y.into(), z.into())
}

/// Require strict equality of independently constructed scalar expressions.
fn exact(actual: Real, expected: Real) {
    assert_eq!(
        compare_reals(&actual, &expected, crate::STRICT_PREDICATES).value(),
        Some(Ordering::Equal)
    );
}

/// A spatial key comparison can refuse solver work even though the caller
/// supplied a deterministic insertion order. Only ordinary predicate
/// uncertainty may fall back to that order for these keys.
#[test]
fn trace_order_preserves_a_refused_coordinate_comparison() {
    let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let trace = |source_index, origin| {
        let exact_key = Curve3::translation(origin, Vector3::y()).unwrap();
        OrderedSurfaceCurveTrace {
            source_index,
            intersection: SurfaceIntersectionCurve::on_plane(exact_key.clone(), &plane).unwrap(),
            exact_key,
        }
    };
    // The abscissa is the unique unit root of 32t⁵ − 2t − 1.
    let selected = |y| {
        let roots = hypercurve::BezierParameterPolynomial::try_new_power_basis(
            [-1, -2, 0, 0, 0, 32].map(Real::from).to_vec(),
        )
        .unwrap()
        .isolate_unit_interval_roots()
        .unwrap();
        assert_eq!(roots.len(), 1);
        let t = Parameter::from(roots[0].clone());
        Curve3::line(point(0, y, 0), point(1, y, 0))
            .unwrap()
            .point_at(&t)
            .unwrap()
    };
    let left = trace(1, selected(0));
    let right = trace(0, selected(2));
    let mut observed = None;
    let denied = crate::OperationContext::strict(crate::WorkBudget::ZERO)
        .evaluate(|| observed = Some(compare_ordered_surface_curve_traces(&left, &right)));
    assert_eq!(
        denied.result.unwrap_err().kind(),
        crate::WorkKind::RootRefinement
    );
    assert!(
        matches!(observed, Some(Err(GeometryError::PlanarCurve(hypercurve::ExactCurveError::Blocked(b))))
        if b.reason() == hypercurve::UncertaintyReason::BudgetExhausted)
    );
    assert_eq!(
        compare_ordered_surface_curve_traces(&left, &right),
        Ok(Ordering::Less)
    );

    let delta = unresolved_positive_difference();
    let left = trace(1, Point3::origin().into());
    let right = trace(0, Point3::new(delta.clone(), 2.into(), 0.into()).into());
    assert_eq!(
        compare_ordered_surface_curve_traces(&left, &right),
        Ok(Ordering::Greater)
    );
    assert_eq!(
        delta.refine_sign_until(-8192),
        Some(hyperreal::RealSign::Positive)
    );
    assert_eq!(
        compare_ordered_surface_curve_traces(&left, &right),
        Ok(Ordering::Less)
    );
}

/// Discard whole-solid proofs in a private copy to exercise fresh
/// admission with the same endpoint and boundary-image evidence.
fn append_admitted(model: &ArenaModel, builder: &mut ArenaModelBuilder) -> Vec<SolidId> {
    let mut model = model.clone();
    Arc::make_mut(&mut model.data)
        .solid_certificates_valid
        .fill(false);
    model.append_to_builder(builder).unwrap()
}

/// Compare fresh, transferred and partial records across three families.
/// Check secondary prism recognition, cavity membership, exact measures
/// and deterministic replay even just outside the sphere.
#[test]
fn builder_certificates_survive_interleaved_admission_transfer_and_replay() {
    let (cylinder, _) = construction::cylinder(2.into(), 3.into()).unwrap();
    let (sphere, _) = construction::sphere_with_voids(
        5.into(),
        &[SphereVoid {
            center: Point3::origin(),
            radius: Real::one(),
        }],
    )
    .unwrap();
    let (cuboid, _) = construction::cuboid(point(10, 0, 0), point(12, 3, 4)).unwrap();
    let mut expected = None;
    for mode in 0..4 {
        let mut builder = ArenaModelBuilder::new();
        let mut ids = Vec::new();
        for model in [&cylinder, &sphere, &cuboid] {
            ids.extend(if mode == 1 {
                model.append_to_builder(&mut builder).unwrap()
            } else {
                append_admitted(model, &mut builder)
            });
        }
        if mode == 3 {
            // A partial record with no positive proof must still derive the
            // same whole-solid facts. Unlike a transfer, absence is no veto.
            for record in &mut builder.solid_certificates {
                if let BuilderSolidCertificates::Admitted(proofs) = record {
                    proofs.cylinder = None;
                    proofs.sphere = None;
                }
            }
        }
        let model = builder.finish().unwrap();
        assert!(model.data.certified_cylinders[ids[0].index()].is_some());
        // Retaining a sufficient cylinder proof must not hide the secondary
        // prism proof needed by the common-axis Boolean continuation.
        assert!(model.data.certified_prisms[ids[0].index()].is_some());
        assert!(model.data.certified_prisms[ids[1].index()].is_none());
        let json = model.to_json().unwrap();
        let replayed = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        for model in [&model, &replayed] {
            exact(
                model.solid_volume(ids[0]).unwrap(),
                Real::from(12) * Real::pi(),
            );
            exact(
                model.solid_volume(ids[1]).unwrap(),
                (Real::from(496) * Real::pi() / Real::from(3)).unwrap(),
            );
            exact(model.solid_volume(ids[2]).unwrap(), Real::from(24));
            for (point, location) in [
                (point(0, 0, 0), SolidPointLocation::Outside),
                (point(1, 0, 0), SolidPointLocation::Boundary),
                (point(2, 0, 0), SolidPointLocation::Inside),
                (point(5, 0, 0), SolidPointLocation::Boundary),
            ] {
                assert_eq!(model.classify_point(ids[1], &point).unwrap(), location);
            }
            let tiny = (Real::one() / Real::from(1_000_000_000_000_i64)).unwrap();
            assert_eq!(
                model
                    .classify_point(
                        ids[1],
                        &Point3::new(Real::from(5) + tiny, 0.into(), 0.into())
                    )
                    .unwrap(),
                SolidPointLocation::Outside
            );
            assert_eq!(model.to_json().unwrap(), json);
        }
        if let Some(previous) = &expected {
            assert_eq!(previous, &json);
        }
        expected = Some(json);
    }
}

/// Stage a boundaryless spherical shell with the chosen material side.
fn sphere_shell(
    builder: &mut ArenaModelBuilder,
    center: Point3,
    radius: i32,
    orientation: Orientation,
) -> ShellId {
    let surface = builder
        .surface(
            Surface::sphere(
                center,
                Vector3::x(),
                Vector3::y(),
                Vector3::z(),
                radius.into(),
            )
            .unwrap(),
        )
        .unwrap();
    let face = builder.whole_face(surface, orientation).unwrap();
    builder.shell(vec![face]).unwrap()
}

/// Reject a remote cavity and duplicate ownership without consuming
/// a solid slot or preventing a subsequent independent admission.
#[test]
fn builder_failed_nesting_and_ownership_leave_no_admitted_solid() {
    let mut builder = ArenaModelBuilder::new();
    let outer = sphere_shell(&mut builder, Point3::origin(), 5, Orientation::Forward);
    let outside = sphere_shell(&mut builder, point(10, 0, 0), 1, Orientation::Reversed);
    assert_eq!(
        builder.solid(outer, vec![outside]),
        Err(BuildError::VoidShellOutside(outside))
    );
    assert!(builder.solids.is_empty());
    let first = builder.solid(outer, Vec::new()).unwrap();
    assert_eq!(first.index(), 0);
    assert_eq!(
        builder.solid(outer, Vec::new()),
        Err(BuildError::ShellAlreadyOwned(outer))
    );
    assert_eq!(builder.solids.len(), 1);
    let second_shell = sphere_shell(&mut builder, point(20, 0, 0), 2, Orientation::Forward);
    let second = builder.solid(second_shell, Vec::new()).unwrap();
    let model = builder.finish().unwrap();
    exact(
        model.solid_volume(first).unwrap(),
        (Real::from(500) * Real::pi() / Real::from(3)).unwrap(),
    );
    exact(
        model.solid_volume(second).unwrap(),
        (Real::from(32) * Real::pi() / Real::from(3)).unwrap(),
    );
}

/// Add uses sharing the original lines after solid admission. Check
/// that the orphan wire blocks commit and shared endpoints survive.
#[test]
fn builder_admission_does_not_hide_later_orphans_or_mutate_shared_pcurves() {
    let (model, _) = construction::cuboid(point(0, 0, 0), point(2, 3, 4)).unwrap();
    let mut builder = ArenaModelBuilder::new();
    append_admitted(&model, &mut builder);
    let original = builder.wires[0].edge_uses.clone();
    let before = original
        .iter()
        .map(|id| {
            builder.pcurves[builder.edge_uses[id.index()].pcurve.index()]
                .line_segment()
                .unwrap()
        })
        .map(|line| (line.start().clone(), line.end().clone()))
        .collect::<Vec<_>>();
    let duplicate = original
        .iter()
        .map(|id| {
            let edge_use = builder.edge_uses[id.index()].clone();
            builder
                .edge_use(
                    edge_use.edge,
                    edge_use.direction,
                    edge_use.pcurve,
                    edge_use.parameter_correspondence,
                )
                .unwrap()
        })
        .collect();
    let orphan = builder
        .wire_with_simplicity_certificate(duplicate, true)
        .unwrap();
    for (id, (start, end)) in original.iter().zip(before) {
        let line = builder.pcurves[builder.edge_uses[id.index()].pcurve.index()]
            .line_segment()
            .unwrap();
        assert_eq!(line.start(), &start);
        assert_eq!(line.end(), &end);
    }
    assert_eq!(
        builder.finish().unwrap_err().errors(),
        &[BuildError::OrphanWire(orphan)]
    );
}

/// Shrink the sphere by replacing its support. Check both revisions
/// for the correct material at the same point and preserve source bytes.
#[test]
fn builder_replayed_surface_edit_cannot_reuse_a_stale_sphere_proof() {
    let (original, solid) = construction::sphere(5.into()).unwrap();
    let json = original.to_json().unwrap();
    let surface = original.surfaces().next().unwrap().0;
    let mut edit = original.edit();
    edit.replace_surface(
        surface,
        Surface::sphere(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            2.into(),
        )
        .unwrap(),
    )
    .unwrap();
    let changed = edit.commit().unwrap();
    exact(
        changed.solid_volume(solid).unwrap(),
        (Real::from(32) * Real::pi() / Real::from(3)).unwrap(),
    );
    assert_eq!(
        changed.classify_point(solid, &point(3, 0, 0)).unwrap(),
        SolidPointLocation::Outside
    );
    assert_eq!(
        original.classify_point(solid, &point(3, 0, 0)).unwrap(),
        SolidPointLocation::Inside
    );
    assert_eq!(original.to_json().unwrap(), json);
}

/// Remove family evidence from a private copy to verify that a curved
/// wall reaching the planar classifier produces a typed failure.
#[test]
fn generic_point_classification_rejects_uncertified_curved_faces() {
    let (cylinder, _) = construction::cylinder(2.into(), 3.into()).unwrap();
    let (solid, _) = cylinder.solids().next().unwrap();
    // Without its whole-solid family records, a curved shell reaches the
    // generic planar ray classifier. That path has no curved-face support and
    // must fail typed rather than assume every face is a plane.
    let mut uncertified = cylinder.clone();
    let data = Arc::make_mut(&mut uncertified.data);
    let index = solid.index();
    data.certified_cylinders[index] = None;
    data.certified_spheres[index] = None;
    data.certified_sphere_pairs[index] = None;
    data.certified_cone_frustums[index] = None;
    data.certified_tori[index] = None;
    data.certified_revolutions[index] = None;
    data.certified_lofts[index] = None;
    data.certified_curve_sweeps[index] = None;
    data.certified_prisms[index] = None;
    data.certified_axial_shells[index] = None;
    // An interior point is off both planar caps, so the curved wall decides.
    let interior = point(0, 0, 1);
    assert!(matches!(
        uncertified.classify_point(solid, &interior),
        Err(QueryError::Geometry(GeometryError::UnsupportedIntersection))
    ));
    // The certified model still answers through its family record.
    assert_eq!(
        cylinder.classify_point(solid, &interior).unwrap(),
        SolidPointLocation::Inside
    );
}

/// Copy a cavity and a box in source order, retaining the caller's
/// duplicate IDs in request order. Leave free geometry and an unrelated
/// solid behind even when copying into a nonempty destination.
#[test]
fn transfer_selected_dependencies_and_replay() {
    let (sphere, _) = construction::sphere_with_voids(
        5.into(),
        &[SphereVoid {
            center: Point3::origin(),
            radius: Real::one(),
        }],
    )
    .unwrap();
    let (cuboid, _) = construction::cuboid(point(10, 0, 0), point(12, 3, 4)).unwrap();
    let mut source = ArenaModelBuilder::new();
    source.vertex(point(50, 0, 0).into()).unwrap();
    cuboid.append_to_builder(&mut source).unwrap();
    let a = sphere.append_to_builder(&mut source).unwrap()[0];
    let b = cuboid.append_to_builder(&mut source).unwrap()[0];
    let source = source.finish().unwrap();
    let mut target = ArenaModelBuilder::new();
    let (prefix, _) = construction::sphere(2.into()).unwrap();
    prefix.append_to_builder(&mut target).unwrap();
    assert!(
        source
            .append_solids_to_builder(&mut target, &[])
            .unwrap()
            .is_empty()
    );
    assert_eq!(
        source.append_solids_to_builder(&mut target, &[b, SolidId(3)]),
        Err(BuildError::InvalidReference {
            kind: EntityKind::Solid,
            index: 3
        })
    );
    assert!(target.vertices.is_empty());
    assert_eq!(target.solids.len(), 1);
    let ids = source
        .append_solids_to_builder(&mut target, &[b, a, b])
        .unwrap();
    assert_eq!(ids, [SolidId(2), SolidId(1), SolidId(2)]);
    let model = target.finish().unwrap();
    let json = model.to_json().unwrap();
    let replay = crate::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    for model in [&model, &replay] {
        assert_eq!(model.data.vertices.len(), 8);
        assert_eq!(model.data.shells.len(), 4);
        assert_eq!(model.data.solids.len(), 3);
        exact(model.solid_volume(ids[0]).unwrap(), Real::from(24));
        exact(
            model.solid_volume(ids[1]).unwrap(),
            (Real::from(496) * Real::pi() / Real::from(3)).unwrap(),
        );
        assert_eq!(
            model.classify_point(ids[1], &Point3::origin()).unwrap(),
            SolidPointLocation::Outside
        );
        assert_eq!(
            model.classify_point(ids[1], &point(2, 0, 0)).unwrap(),
            SolidPointLocation::Inside
        );
        assert_eq!(model.to_json().unwrap(), json);
    }
}

/// Refuse reverse incidence, a wire, a shell and the returned IDs during disjoint union.
/// Neither operand nor its proofs may be consumed by a failed attempt.
#[test]
fn transfer_disjoint_union_storage_retry() {
    use crate::reservation::with_refused_reservation;
    let a = crate::builder::cuboid(point(0, 0, 0), point(2, 3, 4)).unwrap();
    let b = crate::builder::cuboid(point(10, 0, 0), point(11, 1, 1)).unwrap();
    let run = || crate::boolean::union(&a, &b);
    for result in [
        with_refused_reservation::<EdgeUseId, _>(0, run),
        // One incidence list for each of the first box's twelve edges
        // before remapping its first wire.
        with_refused_reservation::<EdgeUseId, _>(12, run),
        with_refused_reservation::<FaceId, _>(0, run),
        with_refused_reservation::<SolidId, _>(0, run),
    ] {
        assert!(matches!(
            result,
            Err(crate::boolean::BooleanError::Construction(
                construction::ConstructionError::Build(BuildError::Geometry(
                    GeometryError::Numeric(hyperreal::Problem::Exhausted)
                ))
            ))
        ));
    }
    assert!(matches!(
        with_refused_reservation::<SolidId, _>(2, run),
        Err(crate::boolean::BooleanError::Geometry(
            GeometryError::Numeric(hyperreal::Problem::Exhausted)
        ))
    ));
    let result = run().unwrap();
    let mut bodies = result.bodies();
    assert_eq!(bodies.len(), 2);
    exact(bodies.next().unwrap().volume().unwrap(), 24.into());
    exact(bodies.next().unwrap().volume().unwrap(), 1.into());
}

/// A wire must reserve both its slot and its face back-reference
/// before taking ownership of any use. Retry with the same cycle
/// while denying the next pcurve allocation. Only an actual addition
/// to the chart table may consume that refusal.
#[test]
fn transfer_wire_storage_retry() {
    use crate::reservation::with_refused_reservation;
    let (cuboid, _) = construction::cuboid(point(0, 0, 0), point(2, 3, 4)).unwrap();
    let mut builder = ArenaModelBuilder::new();
    cuboid.append_to_builder(&mut builder).unwrap();
    let wire = builder.wires.pop().unwrap();
    let owner = builder.wire_face.pop().unwrap();
    for id in &wire.edge_uses {
        builder.edge_use_wire[id.index()] = None;
    }
    builder.wires.shrink_to_fit();
    builder.wire_face.shrink_to_fit();
    let count = builder.wires.len();
    // Refuse in allocation order because earlier buffers can keep their capacity.
    let mut run = || builder.wire_with_simplicity_certificate(wire.edge_uses.clone(), true);
    for result in [
        with_refused_reservation::<EdgeUseId, _>(0, &mut run),
        with_refused_reservation::<Wire, _>(0, &mut run),
        with_refused_reservation::<Option<FaceId>, _>(0, &mut run),
    ] {
        assert_eq!(
            result,
            Err(BuildError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        );
    }
    assert_eq!(builder.wires.len(), count);
    assert_eq!(builder.wire_face.len(), count);
    assert!(
        wire.edge_uses
            .iter()
            .all(|id| builder.edge_use_wire[id.index()].is_none())
    );
    builder.pcurves.shrink_to_fit();
    let before = builder.pcurves.clone();
    refuse_slot::<Pcurve, _>(|| {
        let id = builder
            .wire_with_simplicity_certificate(wire.edge_uses, true)
            .unwrap();
        assert_eq!(id.index(), count);
        builder.pcurve(before[0].clone())
    });
    assert_eq!(builder.pcurves.len(), before.len());
    for (old, current) in before.iter().zip(&builder.pcurves) {
        assert!(std::ptr::eq(
            old.line_segment().unwrap(),
            current.line_segment().unwrap()
        ));
    }
    builder.wire_face[count] = owner;
    assert_eq!(
        builder.finish().unwrap().to_json().unwrap(),
        cuboid.to_json().unwrap()
    );
}

/// Keep the strict comparison path for disjoint selection and replay
/// under either enclosing policy after warming the operand caches.
#[cfg(feature = "dispatch-trace")]
#[test]
fn transfer_disjoint_union_dispatch() {
    use hypercurve::PredicatePolicy;
    use hyperreal::dispatch_trace;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        hypercurve::evaluate_under(policy, || {
            let a = crate::builder::cuboid(point(0, 0, 0), point(2, 3, 4)).unwrap();
            let b = crate::builder::cuboid(point(10, 0, 0), point(11, 1, 1)).unwrap();
            let run = || crate::boolean::union(&a, &b).unwrap();
            let warm = run();
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(run);
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                493
            );
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "certified-real-ordering"),
                0
            );
            assert_eq!(
                result.model().to_json().unwrap(),
                warm.model().to_json().unwrap()
            );
        })
        .certified()
        .unwrap();
    }
}

/// Require exact exhaustion on the selected growth attempt. The caller
/// checks ownership separately before retrying on the same builder.
#[track_caller]
fn refuse_slot<T, R: std::fmt::Debug>(run: impl FnOnce() -> Result<R, BuildError>) {
    assert_eq!(
        crate::reservation::with_refused_reservation::<T, _>(0, run).unwrap_err(),
        BuildError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))
    );
}

/// Rebuild the last face on its actual trim. Neither an absent face
/// slot nor a missing shell back-reference may claim the loop.
#[test]
fn builder_trimmed_face_storage_retry() {
    let (source, _) = construction::cuboid(point(0, 0, 0), point(2, 3, 4)).unwrap();
    let mut builder = ArenaModelBuilder::new();
    source.append_to_builder(&mut builder).unwrap();
    let face = builder.faces.pop().unwrap();
    let owner = builder.face_shell.pop().unwrap();
    let outer = face.outer().unwrap();
    builder.wire_face[outer.index()] = None;
    builder.faces.shrink_to_fit();
    builder.face_shell.shrink_to_fit();
    let mut run = || builder.face(face.surface, face.orientation, outer, Vec::new());
    refuse_slot::<Face, _>(&mut run);
    refuse_slot::<Option<ShellId>, _>(&mut run);
    assert!(builder.wire_face[outer.index()].is_none());
    assert_eq!((builder.faces.len(), builder.face_shell.len()), (5, 5));
    let rebuilt = builder
        .face(face.surface, face.orientation, outer, Vec::new())
        .unwrap();
    assert_eq!(rebuilt.index(), 5);
    assert_eq!(builder.wire_face[outer.index()], Some(rebuilt));
    builder.face_shell[rebuilt.index()] = owner;
    assert_eq!(
        builder.finish().unwrap().to_json().unwrap(),
        source.to_json().unwrap()
    );
}

/// Whole spherical supports have no wires. Still publish a face and
/// its reverse link together, then keep the sheet free of any solid.
#[test]
fn builder_whole_face_storage_retry() {
    let mut builder = ArenaModelBuilder::new();
    let surface = builder
        .surface(
            Surface::sphere(
                Point3::origin(),
                Vector3::x(),
                Vector3::y(),
                Vector3::z(),
                3.into(),
            )
            .unwrap(),
        )
        .unwrap();
    let mut run = || builder.whole_face(surface, Orientation::Forward);
    refuse_slot::<Face, _>(&mut run);
    refuse_slot::<Option<ShellId>, _>(&mut run);
    assert!(builder.faces.is_empty() && builder.face_shell.is_empty());
    let face = builder.whole_face(surface, Orientation::Forward).unwrap();
    assert_eq!(face.index(), 0);
    builder.shell(vec![face]).unwrap();
    assert_eq!(builder.finish().unwrap().data.shell_solid, [None]);
}

/// Re-admit a connected box after refusing the duplicate set, search
/// frontier and both shell slots. Preserve the original face order.
#[test]
fn builder_shell_storage_retry() {
    let (source, _) = construction::cuboid(point(0, 0, 0), point(2, 3, 4)).unwrap();
    let mut builder = ArenaModelBuilder::new();
    source.append_to_builder(&mut builder).unwrap();
    let faces = builder.shells.pop().unwrap().faces;
    let owner = builder.shell_solid.pop().unwrap();
    builder.shells.shrink_to_fit();
    builder.shell_solid.shrink_to_fit();
    builder.face_shell.fill(None);
    let mut run = || builder.shell(faces.clone());
    for skip in 0..2 {
        assert_eq!(
            crate::reservation::with_refused_reservation::<FaceId, _>(skip, &mut run),
            Err(BuildError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        );
    }
    refuse_slot::<Shell, _>(&mut run);
    refuse_slot::<Option<SolidId>, _>(&mut run);
    assert!(builder.shells.is_empty() && builder.shell_solid.is_empty());
    assert!(builder.face_shell.iter().all(Option::is_none));
    let shell = builder.shell(faces).unwrap();
    assert_eq!(shell.index(), 0);
    builder.shell_solid[0] = owner;
    assert_eq!(
        builder.finish().unwrap().to_json().unwrap(),
        source.to_json().unwrap()
    );
}

/// A failed proof slot must leave both concentric boundaries unowned.
/// Admitted and transferred cavity evidence should move into the
/// immutable model without allocating a second list of sphere voids.
#[test]
fn builder_solid_storage_retry() {
    let mut builder = ArenaModelBuilder::new();
    let outer = sphere_shell(&mut builder, Point3::origin(), 5, Orientation::Forward);
    let void = sphere_shell(&mut builder, Point3::origin(), 1, Orientation::Reversed);
    let mut run = || builder.solid(outer, vec![void]);
    refuse_slot::<ShellId, _>(&mut run);
    refuse_slot::<Solid, _>(&mut run);
    refuse_slot::<BuilderSolidCertificates, _>(&mut run);
    assert!(builder.solids.is_empty() && builder.solid_certificates.is_empty());
    assert_eq!(builder.shell_solid, [None, None]);
    let id = builder.solid(outer, vec![void]).unwrap();
    assert_eq!(id.index(), 0);
    for transfer in [false, true] {
        let staged = match &builder.solid_certificates[0] {
            BuilderSolidCertificates::Admitted(proof) => {
                assert!(!transfer);
                proof
            }
            BuilderSolidCertificates::Transferred(proof) => {
                assert!(transfer);
                proof
            }
        };
        let cavities = &staged.sphere.as_ref().unwrap().voids;
        assert_eq!(cavities.len(), 1);
        let storage = cavities.as_ptr();
        let model = builder.finish().unwrap();
        assert_eq!(
            model.data.certified_spheres[0]
                .as_ref()
                .unwrap()
                .voids
                .as_ptr(),
            storage
        );
        assert_eq!(model.data.shell_solid, [Some(id), Some(id)]);
        exact(
            model.solid_volume(id).unwrap(),
            (Real::from(496) * Real::pi() / Real::from(3)).unwrap(),
        );
        builder = ArenaModelBuilder::new();
        if !transfer {
            model.append_to_builder(&mut builder).unwrap();
        }
    }
}

/// Deny a final table after admission. Recreate the consumed builder
/// from the immutable source and check the full report and replay.
#[test]
fn builder_commit_storage_retry() {
    let (model, id) = construction::cuboid(point(0, 0, 0), point(2, 3, 4)).unwrap();
    let original = model.to_json().unwrap();
    let stage = || {
        let mut builder = ArenaModelBuilder::new();
        model.append_to_builder(&mut builder).unwrap();
        builder
    };
    /// Stage before injecting a refusal so only commit allocations can consume it.
    fn refuse<T>(builder: ArenaModelBuilder) {
        let result = crate::reservation::with_refused_reservation::<T, _>(0, || builder.finish());
        assert_eq!(
            result.unwrap_err().errors(),
            &[BuildError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            ))]
        );
    }
    refuse::<Option<CertifiedPrismShell>>(stage());
    refuse::<Option<CertifiedTensorGraphShell>>(stage());
    refuse::<WireId>(stage());
    refuse::<FaceId>(stage());
    refuse::<ShellId>(stage());
    refuse::<bool>(stage());
    refuse::<OnceLock<Vec<Contour2>>>(stage());
    let committed = stage().finish().unwrap();
    exact(committed.solid_volume(id).unwrap(), 24.into());
    assert_eq!(committed.to_json().unwrap(), original);
}

/// A candidate cannot reach the opposite face of a box through
/// excluded walls. Coincident copies with distinct uses of the same
/// spatial edges are connected sheets, even at high edge valence.
#[test]
fn builder_sheet_connectivity_scope() {
    let (source, _) = construction::cuboid(point(0, 0, 0), point(2, 3, 4)).unwrap();
    let mut builder = ArenaModelBuilder::new();
    source.append_to_builder(&mut builder).unwrap();
    builder.solids.clear();
    builder.solid_certificates.clear();
    builder.shell_solid.clear();
    let faces = builder.shells.pop().unwrap().faces;
    builder.face_shell.fill(None);
    let first = faces[0];
    let face = builder.face_ref(first).unwrap().clone();
    let wire = face.outer().unwrap();
    let uses = builder.wire_ref(wire).unwrap().edge_uses.clone();
    let opposite = *faces
        .iter()
        .find(|&&id| {
            let other = builder.face_ref(id).unwrap().outer().unwrap();
            builder.wire_ref(other).unwrap().edge_uses.iter().all(|id| {
                let edge = builder.edge_use_ref(*id).unwrap().edge;
                uses.iter()
                    .all(|id| builder.edge_use_ref(*id).unwrap().edge != edge)
            })
        })
        .unwrap();
    let mut copies = vec![first];
    for _ in 0..64 {
        let ids = uses
            .iter()
            .map(|id| {
                let usage = builder.edge_use_ref(*id).unwrap().clone();
                builder
                    .edge_use(
                        usage.edge,
                        usage.direction,
                        usage.pcurve,
                        usage.parameter_correspondence,
                    )
                    .unwrap()
            })
            .collect();
        let copy = builder.wire(ids).unwrap();
        copies.push(
            builder
                .face(face.surface, face.orientation, copy, Vec::new())
                .unwrap(),
        );
    }
    assert_eq!(
        builder.shell(vec![first, opposite]),
        Err(BuildError::DisconnectedShell)
    );
    assert_eq!(
        builder.shell(vec![first, first]),
        Err(BuildError::DuplicateFace(first))
    );
    assert!(builder.face_shell.iter().all(Option::is_none));
    let sheet = builder.shell(copies.clone()).unwrap();
    for &single in &faces[1..] {
        builder.shell(vec![single]).unwrap();
    }
    let model = builder.finish().unwrap();
    assert_eq!(model.data.shells[sheet.index()].faces, copies);
    let archive = model.to_json().unwrap();
    let replayed = crate::ImportedModel::from_json(&archive, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(replayed.data.shells[sheet.index()].faces, copies);
    assert_eq!(replayed.to_json().unwrap(), archive);
}

/// A refused vertex fan must prevent closed-shell admission without
/// claiming the otherwise valid shell. Retry from the same incidence.
#[test]
fn builder_manifold_storage_retry() {
    let (model, _) = construction::cuboid(point(0, 0, 0), point(2, 3, 4)).unwrap();
    let mut builder = ArenaModelBuilder::new();
    model.append_to_builder(&mut builder).unwrap();
    builder.solid_certificates.clear();
    let solid = builder.solids.pop().unwrap();
    builder.shell_solid.fill(None);
    refuse_slot::<(VertexId, (EdgeUseId, usize)), _>(|| builder.solid(solid.outer, Vec::new()));
    assert!(builder.solids.is_empty() && builder.solid_certificates.is_empty());
    assert_eq!(builder.shell_solid, [None]);
    let id = builder.solid(solid.outer, Vec::new()).unwrap();
    exact(
        builder.finish().unwrap().solid_volume(id).unwrap(),
        24.into(),
    );
}

/// Refuse a borrowed proof before claiming any shell. Neither a full
/// transfer nor a selection with duplicate requests may publish this
/// solid. Retry both from the same source and replay the result.
/// Refuse the same proof during translation and verify its measure
/// in the new frame before and after revalidation.
fn refuse_proof<T>(source: &ArenaModel, id: SolidId, skip: usize, volume: Real) {
    let archive = source.to_json().unwrap();
    for selected in [false, true] {
        let stage = |builder: &mut ArenaModelBuilder| {
            if selected {
                source.append_solids_to_builder(builder, &[id, id])
            } else {
                source.append_to_builder(builder)
            }
        };
        let mut failed = ArenaModelBuilder::new();
        let result =
            crate::reservation::with_refused_reservation::<T, _>(skip, || stage(&mut failed));
        assert_eq!(
            result,
            Err(BuildError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        );
        assert_eq!(failed.shells.len(), source.data.shells.len());
        assert!(failed.shell_solid.iter().all(Option::is_none));
        assert!(failed.solids.is_empty() && failed.solid_certificates.is_empty());
        assert_eq!(source.to_json().unwrap(), archive);

        let mut retry = ArenaModelBuilder::new();
        let ids = stage(&mut retry).unwrap();
        assert_eq!(ids, vec![id; if selected { 2 } else { 1 }]);
        let model = retry.finish().unwrap().revalidated().unwrap();
        exact(model.solid_volume(id).unwrap(), volume.clone());
        assert_eq!(model.to_json().unwrap(), archive);
    }
    let shift = Matrix4::affine_translation([4.into(), 0.into(), 0.into()]);
    let run = || source.transformed(&shift);
    assert_eq!(
        crate::reservation::with_refused_reservation::<T, _>(skip, run).unwrap_err(),
        GeometryError::Numeric(hyperreal::Problem::Exhausted)
    );
    assert_eq!(source.to_json().unwrap(), archive);
    let moved = run().unwrap();
    exact(moved.solid_volume(id).unwrap(), volume.clone());
    exact(
        moved.revalidated().unwrap().solid_volume(id).unwrap(),
        volume,
    );
}

/// Refuse the admission proof before assigning either shell. Reuse
/// both shells and check strict material ownership through transfer.
#[test]
fn transfer_proof_spherical_void() {
    let mut builder = ArenaModelBuilder::new();
    let outer = sphere_shell(&mut builder, Point3::origin(), 5, Orientation::Forward);
    let cavity = sphere_shell(&mut builder, point(2, 0, 0), 1, Orientation::Reversed);
    refuse_slot::<CertifiedSphereVoid, _>(|| builder.solid(outer, vec![cavity]));
    assert_eq!(builder.shell_solid, [None, None]);
    let id = builder.solid(outer, vec![cavity]).unwrap();
    let source = builder.finish().unwrap();
    refuse_proof::<CertifiedSphereVoid>(
        &source,
        id,
        0,
        (Real::from(496) * Real::pi() / Real::from(3)).unwrap(),
    );
    assert_eq!(
        source.classify_point(id, &point(2, 0, 0)).unwrap(),
        SolidPointLocation::Outside
    );
}

/// A contained cylinder has its own frame, radius and axial interval.
/// A refused frame during copy or translation must leave the original
/// classification and volume available for a later exact translation.
#[test]
fn transfer_proof_cylinder_void() {
    let (sphere, ball) = construction::sphere(3.into()).unwrap();
    let (cylinder, tool) = construction::cylinder(1.into(), 2.into()).unwrap();
    let crate::ArenaBooleanResult::Solid { model, solid } =
        crate::boolean_kernel::difference(&sphere, ball, &cylinder, tool).unwrap()
    else {
        panic!("one sphere with a cylindrical cavity");
    };
    let volume = Real::from(34) * Real::pi();
    refuse_proof::<CertifiedSphereCylinderVoid>(&model, solid, 0, volume.clone());
    let shift = Matrix4::affine_translation([4.into(), 0.into(), 0.into()]);
    let translate = || model.transformed(&shift);
    for failure in [
        crate::reservation::with_refused_reservation::<Option<CertifiedSphereShell>, _>(
            0, translate,
        ),
        crate::reservation::with_refused_reservation::<CertifiedSphereVoid, _>(0, translate),
        crate::reservation::with_refused_reservation::<CertifiedSphereCylinderVoid, _>(
            0, translate,
        ),
    ] {
        assert_eq!(
            failure.unwrap_err(),
            GeometryError::Numeric(hyperreal::Problem::Exhausted)
        );
    }
    let shifted = translate().unwrap().revalidated().unwrap();
    for (revision, x) in [(&model, 0), (&shifted, 4)] {
        exact(revision.solid_volume(solid).unwrap(), volume.clone());
        for (dx, location) in [
            (0, SolidPointLocation::Outside),
            (1, SolidPointLocation::Boundary),
            (2, SolidPointLocation::Inside),
        ] {
            assert_eq!(
                revision
                    .classify_point(solid, &point(x + dx, 0, 1))
                    .unwrap(),
                location
            );
        }
    }
}

/// The trapezoid above a square requires both ordered point lists.
/// Refuse the span array and each list separately, including failure
/// after the lower ring has already been copied.
#[test]
fn transfer_proof_convex_loft() {
    let section = |z: i32, points: [(i32, i32); 4]| construction::LoftSection {
        z: z.into(),
        profile: points
            .into_iter()
            .map(|(x, y)| Point2::new(x.into(), y.into()))
            .collect(),
    };
    let (model, solid) = construction::loft(&[
        section(0, [(0, 0), (2, 0), (2, 2), (0, 2)]),
        section(3, [(1, 1), (5, 1), (4, 5), (1, 5)]),
    ])
    .unwrap();
    let volume = (Real::from(51) / Real::from(2)).unwrap();
    refuse_proof::<CertifiedLoftSpan>(&model, solid, 0, volume.clone());
    for skip in 0..2 {
        refuse_proof::<CurvePoint2>(&model, solid, skip, volume.clone());
    }
}

/// The same square annulus defines a prism, a hollow solid of
/// revolution and a curved sweep. Their proofs retain three distinct
/// representations of the missing material.
#[test]
fn transfer_proof_section_holes() {
    let square = |lo: i32, hi: i32| {
        [(lo, lo), (hi, lo), (hi, hi), (lo, hi)].map(|(x, y)| Point2::new(x.into(), y.into()))
    };
    let outer = square(1, 5);
    let holes = [square(2, 4).to_vec()];
    let (model, solid) = construction::extrude_region(&outer, &holes, 0.into(), 4.into()).unwrap();
    refuse_proof::<CurvePath2>(&model, solid, 0, 48.into());

    // The two sections have the same centroid at radius three.
    let (model, solid) = construction::revolve_region(&outer, &holes).unwrap();
    refuse_proof::<CertifiedRevolutionBoundary>(&model, solid, 0, Real::from(72) * Real::pi());

    let path = Curve3::rational_bezier(
        vec![point(0, 0, 0), point(1, 0, 1), point(0, 0, 4)],
        vec![1.into(), 2.into(), 3.into()],
    )
    .unwrap();
    let (model, solid) =
        construction::sweep_curve_region(&outer, &holes, Vector3::x(), Vector3::y(), path).unwrap();
    refuse_proof::<Contour2>(&model, solid, 0, 48.into());
}

/// Check both one-face lists, the cavity shell list and the final
/// proof during construction. A retry must own both shells.
#[test]
fn transfer_proof_sphere_construction() {
    use crate::reservation::with_refused_reservation;
    let run = || {
        construction::sphere_with_voids(
            5.into(),
            &[SphereVoid {
                center: Point3::origin(),
                radius: 1.into(),
            }],
        )
    };
    for result in [
        with_refused_reservation::<FaceId, _>(0, run),
        with_refused_reservation::<FaceId, _>(1, run),
        with_refused_reservation::<ShellId, _>(0, run),
        with_refused_reservation::<CertifiedSphereVoid, _>(0, run),
    ] {
        assert!(matches!(
            result,
            Err(construction::ConstructionError::Build(
                BuildError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            ))
        ));
    }
    let (model, id) = run().unwrap();
    assert_eq!(model.data.shell_solid, [Some(id), Some(id)]);
    exact(
        model.solid_volume(id).unwrap(),
        (Real::from(496) * Real::pi() / Real::from(3)).unwrap(),
    );
}

/// Two perpendicular cuts leave a quarter of each source. Refuse
/// the sector normals on both analytic carriers before measuring
/// the same exact quarter after transfer and revalidation.
#[test]
fn transfer_proof_sector_normals() {
    let pi = Real::pi();
    for ((mut model, mut id), volume) in [
        (
            construction::torus(5.into(), 2.into()).unwrap(),
            Real::from(10) * &pi * &pi,
        ),
        (
            construction::cone_frustum(5.into(), 2.into(), 6.into()).unwrap(),
            (Real::from(39) * &pi / Real::from(2)).unwrap(),
        ),
    ] {
        for lower in [point(0, -20, -20), point(-20, 0, -20)] {
            let (tool, cutter) = construction::cuboid(lower, point(20, 20, 20)).unwrap();
            let crate::ArenaBooleanResult::Solid { model: part, solid } =
                crate::boolean_kernel::intersection(&model, id, &tool, cutter).unwrap()
            else {
                panic!("one connected sector");
            };
            model = part;
            id = solid;
        }
        refuse_proof::<Vector3>(&model, id, 0, volume);
    }
}

/// Move a decoded table into an empty arena without allocating another
/// one. Later batches must keep the existing prefix and its curve IDs.
#[test]
fn decoded_curve_table_transfer() {
    let line = |i| Curve3::line(point(i, 0, 0), point(i + 1, 0, 0)).unwrap();
    let batch = vec![line(0), line(1)];
    let storage = batch.as_ptr();
    let mut builder = ArenaModelBuilder::new();
    builder.append_curves(batch).unwrap();
    assert_eq!(builder.curves.as_ptr(), storage);
    builder.append_curves(vec![]).unwrap();
    builder.append_curves(vec![line(2)]).unwrap();
    assert_eq!(builder.curve(line(3)).unwrap().index(), 3);
    let model = builder.finish().unwrap();
    for i in 0..4 {
        let id = Curve3Id::from_index(i).unwrap();
        let curve = model.curve(id).unwrap();
        assert_eq!(
            curve.evaluate_real(&Real::zero()).unwrap(),
            point(i as i32, 0, 0)
        );
    }
}
