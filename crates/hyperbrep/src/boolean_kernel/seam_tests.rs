//! Spatial trace identity, periodic chart clipping and native replay at analytic face seams.
use super::*;
use crate::Vector3;
use crate::error::refusals::{Query, check};
use hypercurve::ExactCurveError;

/// Keep the planar blocker through the Boolean API, including its operation.
fn geometry_cause(error: BooleanError) -> GeometryError {
    let BooleanError::Geometry(error) = error else {
        panic!("{error:?}")
    };
    error
}

/// The square has many valid probes. They may not replace refused work.
fn check_face_probes(stage: Query) {
    let (model, _) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
    let face = model.faces().next().unwrap().0;
    let run = || face_interior_parameter_witnesses(&model, face);
    check(stage, run, geometry_cause);
    let probes = run().unwrap();
    assert_eq!(probes.len(), 8);
    for (point, uv) in probes {
        assert_eq!(
            face_surface(&model, face).evaluate_real(&uv).unwrap(),
            point
        );
        assert_eq!(
            model
                .classify_surface_parameter_on_face(
                    face,
                    &hypercurve::Point2::new(uv.x, uv.y).into()
                )
                .unwrap(),
            Classification::Decided(ContourPointLocation::Inside)
        );
    }
}

/// A failed chart extent cannot be replaced by vertex averages.
#[test]
fn planar_refusal_at_witness_bounds() {
    check_face_probes(Query::Bounds);
}

/// Even the first failed membership test must stop the witness search.
#[test]
fn planar_refusal_at_witness_classification() {
    check_face_probes(Query::Witness);
}

/// Refuse a witness array, then reuse the same face. Every recovered
/// chart parameter must still evaluate to its paired spatial point.
fn witness_storage(model: &ArenaModel, expected: usize, attempts: usize) {
    use crate::reservation::with_refused_reservation;
    let face = model.faces().next().unwrap().0;
    let run = || face_interior_parameter_witnesses(model, face);
    for skip in 0..attempts {
        assert!(matches!(
            with_refused_reservation::<(Point3, crate::Point2), _>(skip, run),
            Err(BooleanError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        ));
    }
    let pairs = run().unwrap();
    assert_eq!(pairs.len(), expected);
    for (point, uv) in pairs {
        assert_eq!(face_surface(model, face).evaluate_real(&uv).unwrap(), point);
    }
}

/// One whole sphere needs just one UV representative.
#[test]
fn whole_witness_storage_retry() {
    let (model, _) = crate::construction::sphere(2.into()).unwrap();
    witness_storage(&model, 1, 1);
}

/// Each spherical lens cap has four witnesses at the same interior latitude.
#[test]
fn cap_witness_storage_retry() {
    let (model, _) = sphere_pair_boolean(
        p(0, 0, 0),
        2.into(),
        p(0, 0, 2),
        2.into(),
        CertifiedSpherePairKind::Intersection,
    )
    .unwrap();
    witness_storage(&model, 4, 1);
}

/// Reject both the first four probes and growth after four successful
/// classifications. A partial set cannot stand in for the requested search.
#[test]
fn grid_witness_storage_retry() {
    let (model, _) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
    witness_storage(&model, 8, 2);
}

/// Check both the represented vertices and the grid candidate table.
/// The first witness is the square's center, strictly inside the face.
#[test]
fn grid_candidate_storage_retry() {
    let (model, _) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
    let face = model.faces().next().unwrap().0;
    let run = || planar_face_interior_witness(&model, face);
    for skip in 0..2 {
        assert!(matches!(
            crate::reservation::with_refused_reservation::<hypercurve::Point2, _>(skip, run),
            Err(BooleanError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        ));
    }
    let point = run().unwrap();
    assert_eq!(
        [point.x, point.y, point.z]
            .iter()
            .filter(|x| **x == Real::one())
            .count(),
        2
    );
}

/// The early cylinder test may ask for another proof only on a
/// geometric miss. Exercise the Boolean diagnostic directly, including
/// resource reasons currently caught earlier by the planar classifier.
#[test]
fn cylinder_ownership_fallback_reasons() {
    use UncertaintyReason::*;
    for reason in [BudgetExhausted, StorageUnavailable, Boundary] {
        assert!(matches!(
            optional_cylinder_ownership(Err(BooleanError::Unresolved(reason))),
            Err(BooleanError::Unresolved(found)) if found == reason
        ));
    }
    for reason in [Predicate, RealSign, Ordering, Unsupported] {
        assert_eq!(
            optional_cylinder_ownership(Err(BooleanError::Unresolved(reason))).unwrap(),
            FaceSelectionAction::BoundaryNeedsResolution
        );
    }
}

/// An unresolved predicate may leave ownership open. A refused predicate
/// workspace must stop the Boolean with its original request and stage.
#[test]
fn cylinder_predicate_storage() {
    use hyperlimit::{Escalation, RefinementNeed};
    let predicate = |needed| GeometryError::PredicateUnresolved {
        needed,
        stage: Escalation::Filter,
    };
    for needed in [
        RefinementNeed::Unsupported,
        RefinementNeed::RealRefinement,
        RefinementNeed::ExactArithmetic,
    ] {
        let error = predicate(needed);
        assert!(!error.is_resource_failure());
        assert!(error.allows_alternative_proof());
        assert_eq!(
            optional_cylinder_ownership(Err(BooleanError::Geometry(error))).unwrap(),
            FaceSelectionAction::BoundaryNeedsResolution
        );
    }
    let refusal = predicate(RefinementNeed::StorageUnavailable);
    let failure = BooleanError::Geometry(refusal.clone());
    assert!(matches!(
        optional_cylinder_ownership(Err(failure)),
        Err(BooleanError::Geometry(error)) if error == refusal
    ));
    assert!(refusal.is_resource_failure());
    assert!(!refusal.allows_alternative_proof());
}

/// Two independently built cylinders share every patch. Transfer a
/// witness at π/4, z = 2. Neither another chart nor a spatial query can
/// erase a failed lift. The first operand owns the shared material.
#[test]
fn cylinder_ownership_lift_retry() {
    let (a, left) = crate::construction::cylinder(2.into(), 4.into()).unwrap();
    let (b, right) = crate::construction::cylinder(2.into(), 4.into()).unwrap();
    let graph = intersection_graph(&a, left, &b, right).unwrap();
    let (face, _) = a
        .faces()
        .find(|(id, _)| face_surface(&a, *id).kind() == crate::SurfaceKind::Cylinder)
        .unwrap();
    let uv = crate::Point2::new((Real::pi() / Real::from(4)).unwrap(), 2.into());
    let witness = face_surface(&a, face).evaluate_real(&uv).unwrap();
    let run = || {
        optional_cylinder_ownership(resolve_coincident_boundary_action(
            &graph,
            BooleanOperation::Intersection,
            true,
            &a,
            face,
            &witness,
            &uv,
        ))
    };
    check(Query::Lift, run, geometry_cause);
    for skip in 0..2 {
        assert!(matches!(
            crate::reservation::with_refused_reservation::<hypercurve::Point2, _>(skip, run),
            Err(BooleanError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        ));
    }
    assert_eq!(run().unwrap(), FaceSelectionAction::Keep);
}

/// Two representatives of the cylinder seam lift to the same retained point.
/// The second affirmative decision cannot erase a resource refusal on the first.
#[test]
fn planar_refusal_at_periodic_lift() {
    let (model, _) = crate::construction::cylinder(2.into(), 4.into()).unwrap();
    let (face, _) = model
        .faces()
        .find(|(id, _)| face_surface(&model, *id).kind() == crate::SurfaceKind::Cylinder)
        .unwrap();
    let run = || {
        parameters_in_face_trim(
            &model,
            face,
            [Real::zero(), Real::tau()]
                .map(|u| hypercurve::Point2::new(u, 2.into()))
                .to_vec(),
        )
    };
    check(Query::Lift, run, std::convert::identity);
    assert_eq!(
        crate::reservation::with_refused_reservation::<hypercurve::Point2, _>(0, run),
        Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
    );
    assert_eq!(run().unwrap(), Classification::Decided(true));
}

/// The inner square has four straight supports on the larger coplanar cap.
/// Refused span extraction cannot be reported as missing line support.
#[test]
fn planar_refusal_at_clipped_spans() {
    let (small, _) = crate::construction::cuboid(p(1, 1, 0), p(3, 3, 1)).unwrap();
    let (large, _) = crate::construction::cuboid(p(0, 0, 0), p(4, 4, 1)).unwrap();
    let run = || {
        contained_face_boundary_traces_on_plane(
            &small,
            small.faces().next().unwrap().0,
            &large,
            large.faces().next().unwrap().0,
        )
    };
    check(Query::Spans, run, geometry_cause);
    assert_eq!(run().unwrap().unwrap().len(), 4);
}

/// A native line inverse must propagate refusal of the early side test
/// or the visit list and recover the midpoint on retry.
#[test]
fn planar_refusal_at_pcurve_side() {
    let line = crate::Pcurve::new(
        LineSeg2::try_new(
            hypercurve::Point2::from_values(0, 0),
            hypercurve::Point2::from_values(2, 0),
        )
        .unwrap()
        .try_into()
        .unwrap(),
    );
    let run = || line.parameters_at_point(&hypercurve::Point2::from_values(1, 0).into());
    check(Query::Side, run, std::convert::identity);
    assert_eq!(
        crate::reservation::with_refused_reservation::<crate::Parameter, _>(0, run).unwrap_err(),
        GeometryError::Numeric(hyperreal::Problem::Exhausted)
    );
    let visits = run().unwrap();
    assert_eq!(visits.len(), 1);
    let half = (Real::one() / Real::from(2)).unwrap();
    assert!(visits[0].compare(&half.into()).unwrap().is_eq());
}

/// Create a spatial fixture point with integer coordinates.
fn p(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(x.into(), y.into(), z.into())
}

/// Merge adjacent and overlapping line traces while retaining an exact decimal gap and complementary semicircles.
#[test]
fn collinear_trace_union_keeps_tiny_gaps_and_distinct_curved_images() {
    let mut traces = Vec::new();
    for (a, b) in [(0, 2), (4, 2), (1, 3), (7, 6)] {
        push_unique_planar_trace(&mut traces, Curve3::line(p(a, 0, 0), p(b, 0, 0)).unwrap())
            .unwrap();
    }
    assert_eq!(traces.len(), 2);
    let delta: Real = "1e-12".parse().unwrap();
    push_unique_planar_trace(
        &mut traces,
        Curve3::line(
            Point3::new(Real::from(4) + delta, 0.into(), 0.into()),
            p(5, 0, 0),
        )
        .unwrap(),
    )
    .unwrap();
    assert_eq!(traces.len(), 3);
    let mut arcs = Vec::new();
    for y in [Vector3::y(), -Vector3::y()] {
        push_unique_planar_trace(&mut arcs, circle(Vector3::x(), y, 0.into(), Real::pi())).unwrap();
    }
    assert_eq!(arcs.len(), 2);
}

/// Identify a reversed quarter in a different frame and join its true complement to a full period.
#[test]
fn partial_circle_dedup_uses_complete_anchored_map() {
    let plane = Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap();
    let retain = |c| SurfaceIntersectionCurve::on_plane(c, &plane).unwrap();
    let quarter = (Real::pi() / Real::from(2)).unwrap();
    let first = circle(Vector3::x(), Vector3::y(), 0.into(), quarter.clone());
    let equivalent = circle(Vector3::y(), Vector3::x(), 0.into(), quarter.clone());
    let result = circle_traces::coalesce_planar_images(
        &plane,
        vec![retain(first.clone()), retain(equivalent)],
    )
    .unwrap();
    assert_eq!(result.len(), 1);
    let complement = circle(Vector3::y(), -Vector3::x(), 0.into(), Real::tau() - quarter);
    let result =
        circle_traces::coalesce_planar_images(&plane, vec![retain(first), retain(complement)])
            .unwrap();
    assert_eq!(result.len(), 1);
    assert_eq!(
        exact_order(
            &(result[0].curve().domain().represented_end().unwrap()
                - result[0].curve().domain().represented_start().unwrap()),
            &Real::tau()
        )
        .unwrap(),
        Ordering::Equal
    );
}

/// Check the clipped torus against its integrated volume and point classifications, then replay four edge splits through native archives.
#[test]
fn rational_torus_latitude_retains_contact_through_all_incident_faces() {
    let (source, solid) = crate::construction::torus(10.into(), 5.into()).unwrap();
    let (cutter, cutter_solid) =
        crate::construction::cuboid(p(-40, -40, 3), p(40, 40, 40)).unwrap();
    let ArenaBooleanResult::Solid { model, solid, .. } = sets::boolean(
        &source,
        &[solid],
        &cutter,
        &[cutter_solid],
        BooleanOperation::Intersection,
    )
    .unwrap() else {
        panic!("one toroidal band")
    };
    // Integrating 4*pi*R*sqrt(r^2-z^2) from 3 to 5 gives this volume.
    let a = (Real::from(3) / Real::from(5)).unwrap().asin().unwrap();
    let expected = Real::from(20)
        * Real::pi()
        * (Real::from(25) * ((Real::pi() / Real::from(2)).unwrap() - a) - Real::from(12));
    assert_eq!(
        exact_order(&model.solid_volume(solid).unwrap(), &expected).unwrap(),
        Ordering::Equal
    );
    for (point, expected) in [
        (p(10, 0, 4), crate::SolidPointLocation::Inside),
        (p(10, 0, 2), crate::SolidPointLocation::Outside),
        (p(6, 0, 3), crate::SolidPointLocation::Boundary),
        (p(14, 0, 3), crate::SolidPointLocation::Boundary),
    ] {
        assert_eq!(model.classify_point(solid, &point).unwrap(), expected);
    }
    let replay = |model: &ArenaModel, label: &str| {
        let json = model.to_json().unwrap();
        let loaded =
            crate::persistence::ImportedModel::from_json(&json, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap_or_else(|error| panic!("{label}: {error:?}"));
        assert_eq!(loaded.to_json().unwrap(), json);
        assert_eq!(
            exact_order(&loaded.solid_volume(solid).unwrap(), &expected).unwrap(),
            Ordering::Equal
        );
        loaded
    };
    let mut loaded = replay(&model, "before subdivision");
    for iteration in 0..4 {
        let (edge_id, edge) = loaded.edges().next().unwrap();
        let parameter = ((edge.domain().start().try_real().unwrap()
            + edge.domain().end().try_real().unwrap())
            / Real::from(2))
        .unwrap();
        let (split, _) = loaded.split_edge(edge_id, parameter.into()).unwrap();
        loaded = replay(&split, &format!("after subdivision {}", iteration + 1));
    }
}
/// Make a radius-two circle arc at the origin in the supplied angular frame.
fn circle(x: Vector3, y: Vector3, start: Real, end: Real) -> Curve3 {
    Curve3::circle_arc(p(0, 0, 0), x, y, 2.into(), start, end).unwrap()
}

/// Check contact reuse across rotated, translated and unrelated charts and distinguish both parameter lifts of the seam.
#[test]
fn circular_clip_preimages_preserve_chart_scope_and_both_seam_ends() {
    let plane = Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap();
    let curve = circle(Vector3::x(), Vector3::y(), Real::zero(), Real::tau());
    let retained = SurfaceIntersectionCurve::on_plane(curve.clone(), &plane).unwrap();
    let carrier = retained.first_pcurve().materialize().unwrap();
    let start = Real::zero();
    let end = Real::one();
    let middle = (Real::one() / Real::from(2)).unwrap();
    let contact = |source: Curve3, parameter: Real| {
        SurfaceIntersectionBoundaryContact::new(
            source,
            parameter.into(),
            None,
            hypercurve::Point2::new((-2).into(), 0.into()).into(),
            p(-2, 0, 0).into(),
        )
    };
    let hint = contact(curve.clone(), Real::pi());
    let actual =
        retained_spatial_parameter(&carrier, &middle.clone().into(), &[hint], &curve).unwrap();
    assert_eq!(
        exact_order(actual.try_real().unwrap(), &Real::pi()).unwrap(),
        Ordering::Equal
    );
    // These source curves pass through the same point at pi/2. Neither that
    // shared point nor a shared circle support proves equal parameterization.
    for source in [
        circle(Vector3::y(), -Vector3::x(), Real::zero(), Real::tau()),
        Curve3::circle_arc(
            p(-1, 0, 0),
            Vector3::y(),
            -Vector3::x(),
            Real::one(),
            Real::zero(),
            Real::tau(),
        )
        .unwrap(),
    ] {
        let parameter = (Real::pi() / Real::from(2)).unwrap();
        assert!(
            points_exactly_equal(&source.evaluate_real(&parameter).unwrap(), &p(-2, 0, 0)).unwrap()
        );
        let actual = retained_spatial_parameter(
            &carrier,
            &middle.clone().into(),
            &[contact(source, parameter)],
            &curve,
        )
        .unwrap();
        assert_eq!(
            exact_order(actual.try_real().unwrap(), &Real::pi()).unwrap(),
            Ordering::Equal
        );
    }
    let shift = Real::from(100) * Real::tau();
    let shifted = circle(
        Vector3::x(),
        Vector3::y(),
        shift.clone(),
        &shift + Real::tau(),
    );
    let actual = retained_spatial_parameter(
        &carrier,
        &middle.clone().into(),
        &[contact(shifted, shift + Real::pi())],
        &curve,
    )
    .unwrap();
    assert_eq!(
        exact_order(actual.try_real().unwrap(), &Real::pi()).unwrap(),
        Ordering::Equal
    );
    // A seam contact has two exact lifts; the selected pcurve endpoint owns
    // which parameter identity is used.
    let seam = SurfaceIntersectionBoundaryContact::new(
        curve.clone(),
        Real::tau().into(),
        None,
        hypercurve::Point2::new(2.into(), 0.into()).into(),
        p(2, 0, 0).into(),
    );
    for (parameter, expected) in [(&start, Real::zero()), (&end, Real::tau())] {
        let actual = retained_spatial_parameter(
            &carrier,
            &parameter.clone().into(),
            std::slice::from_ref(&seam),
            &curve,
        )
        .unwrap();
        assert_eq!(
            exact_order(actual.try_real().unwrap(), &expected).unwrap(),
            Ordering::Equal
        );
    }
}

/// Clip the plane and cone pcurves of complementary half-frusta and replay both ends of retained fragments on each source chart.
#[test]
fn complete_circular_cone_cap_trim_replays_native_parameters() {
    let (source, solid) = crate::construction::cone_frustum(5.into(), 2.into(), 6.into()).unwrap();
    let (cutter, cutter_solid) =
        crate::construction::cuboid(p(0, -20, -20), p(20, 20, 20)).unwrap();
    let ArenaBooleanResult::Solid { model: half, .. } = sets::boolean(
        &source,
        &[solid],
        &cutter,
        &[cutter_solid],
        BooleanOperation::Intersection,
    )
    .unwrap() else {
        panic!("one half")
    };
    let ArenaBooleanResult::Solid { model: other, .. } = sets::boolean(
        &source,
        &[solid],
        &cutter,
        &[cutter_solid],
        BooleanOperation::Difference,
    )
    .unwrap() else {
        panic!("one complementary half")
    };
    let mut replayed = [0; 2];
    for (first, _) in half.faces() {
        for (second, _) in other.faces() {
            if face_surface(&half, first).kind() != crate::SurfaceKind::Plane
                || face_surface(&other, second).kind() != crate::SurfaceKind::Cone
            {
                continue;
            }
            let SurfaceSurfaceIntersection::Curve(trace) = face_surface(&half, first)
                .intersect_surface(face_surface(&other, second))
                .unwrap()
            else {
                continue;
            };
            for (slot, (model, face, pcurve, name)) in [
                (&half, first, trace.first_pcurve(), "plane"),
                (&other, second, trace.second_pcurve(), "cone"),
            ]
            .into_iter()
            .enumerate()
            {
                let region = planar_face_region(model, face).unwrap();
                for carrier in pcurve.clipping_carriers().unwrap().unwrap() {
                    let clipped = carrier
                        .curve()
                        .trim_inside_region_with_parameters(&region)
                        .unwrap_or_else(|error| panic!("{name} {face:?}: {error:?}"));
                    for fragment in clipped {
                        let range = fragment.parameter_range().unwrap();
                        for (local, source) in
                            [(Real::zero(), range.start()), (Real::one(), range.end())]
                        {
                            let expected = carrier.curve().point_at(source).unwrap();
                            let actual = fragment.curve().point_at(&local.into()).unwrap();
                            assert!(actual.coincides_with(&expected).unwrap(), "{name} {face:?}");
                        }
                        replayed[slot] += 1;
                    }
                }
            }
        }
    }
    assert!(replayed.iter().all(|count| *count > 0), "{replayed:?}");
}

/// Require directed endpoint agreement for equal finite line images under the supplied reversal.
#[test]
fn line_matching_compares_directed_endpoints() {
    let line = |start, end| Curve3::line(start, end).unwrap();
    let first = line(p(0, 0, 0), p(1, 0, 0));
    assert!(exact_edge_curve_equal(&first, &line(p(0, 0, 0), p(1, 0, 0)), false).unwrap());
    assert!(exact_edge_curve_equal(&line(p(1, 0, 0), p(0, 0, 0)), &first, true).unwrap());
    assert!(!exact_edge_curve_equal(&line(p(1, 0, 0), p(0, 0, 0)), &first, false).unwrap());
    // Disjoint, overlapping and parallel segments are different edge curves.
    for other in [
        line(p(0, 1, 0), p(1, 1, 0)),
        line(p(0, 0, 0), p(2, 0, 0)),
        line(p(0, 0, 0), p(0, 0, 1)),
    ] {
        assert!(!exact_edge_curve_equal(&first, &other, false).unwrap());
        assert!(!exact_edge_curve_equal(&first, &other, true).unwrap());
    }
}

/// Compare phase-shifted quarters, complementary halves and full turns against their support and requested traversal.
#[test]
fn complete_circle_matching_distinguishes_phase_support_and_traversal() {
    let half_pi = (Real::pi() / Real::from(2)).unwrap();
    let first = circle(Vector3::x(), Vector3::y(), Real::zero(), half_pi.clone());
    let rotated = circle(Vector3::y(), -Vector3::x(), -half_pi, Real::zero());
    assert!(exact_edge_curve_equal(&rotated, &first, false).unwrap());
    assert!(exact_edge_curve_equal(&rotated.reversed().unwrap(), &first, true).unwrap());
    assert!(!exact_edge_curve_equal(&rotated.reversed().unwrap(), &first, false).unwrap());
    let upper = circle(Vector3::x(), Vector3::y(), Real::zero(), Real::pi());
    let lower = circle(Vector3::x(), -Vector3::y(), Real::zero(), Real::pi());
    assert!(points_exactly_equal(&upper.start().unwrap(), &lower.start().unwrap()).unwrap());
    assert!(points_exactly_equal(&upper.end().unwrap(), &lower.end().unwrap()).unwrap());
    assert!(!exact_edge_curve_equal(&upper, &lower, false).unwrap());
    let wrong_support = Curve3::circle_arc(
        p(1, 0, 0),
        Vector3::x(),
        Vector3::y(),
        2.into(),
        Real::zero(),
        Real::pi(),
    )
    .unwrap();
    assert!(!exact_edge_curve_equal(&upper, &wrong_support, false).unwrap());
    let full = circle(Vector3::x(), Vector3::y(), Real::zero(), Real::tau());
    assert!(points_exactly_equal(&full.start().unwrap(), &full.end().unwrap()).unwrap());
    assert!(exact_edge_curve_equal(&full, &full, false).unwrap());
    assert!(!exact_edge_curve_equal(&full, &full, true).unwrap());
    assert!(exact_edge_curve_equal(&full.reversed().unwrap(), &full, true).unwrap());
}

/// Retain one full period among duplicate rotated and reflected quarter traces.
#[test]
fn complete_planar_circle_trace_union_handles_reflected_and_redundant_charts() {
    let plane = Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap();
    let quarter = (Real::pi() / Real::from(2)).unwrap();
    let mut traces = Vec::new();
    for (x, y) in [(Vector3::x(), Vector3::y()), (Vector3::y(), Vector3::x())] {
        for index in 0..4 {
            traces.push(
                SurfaceIntersectionCurve::on_plane(
                    circle(
                        x.clone(),
                        y.clone(),
                        &quarter * Real::from(index),
                        &quarter * Real::from(index + 1),
                    ),
                    &plane,
                )
                .unwrap(),
            );
        }
    }
    traces.push(
        SurfaceIntersectionCurve::on_plane(
            circle(Vector3::x(), Vector3::y(), Real::zero(), Real::tau()),
            &plane,
        )
        .unwrap(),
    );
    let result = coalesce_circle_traces(&plane, traces, SurfaceIntersectionOperand::First).unwrap();
    assert_eq!(result.len(), 1);
    assert_eq!(
        compare_reals(
            &(result[0].curve().domain().represented_end().unwrap()
                - result[0].curve().domain().represented_start().unwrap()),
            &Real::tau(),
            crate::STRICT_PREDICATES,
        )
        .value(),
        Some(Ordering::Equal)
    );
}

/// Join adjacent quarters on either side of a seam while retaining a nearby positive gap and the unrelated line.
#[test]
fn mixed_planar_trace_union_joins_complete_semicircles_without_filling_gaps() {
    let plane = Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap();
    let retain = |curve| SurfaceIntersectionCurve::on_plane(curve, &plane).unwrap();
    let quarter = (Real::pi() / Real::from(2)).unwrap();
    let first = circle(Vector3::x(), Vector3::y(), Real::zero(), quarter.clone());
    let second = circle(Vector3::x(), Vector3::y(), quarter.clone(), Real::pi());
    let line = Curve3::line(p(-20, 0, 0), p(20, 0, 0)).unwrap();
    let result = coalesce_circle_traces(
        &plane,
        vec![
            retain(first.clone()),
            retain(line.clone()),
            retain(second),
            retain(first.clone()),
        ],
        SurfaceIntersectionOperand::First,
    )
    .unwrap();
    assert_eq!(result.len(), 2);
    let arc = result
        .iter()
        .find(|trace| trace.curve().kind() == crate::Curve3Kind::CircleArc)
        .unwrap();
    assert!(
        exact_edge_curve_equal(
            arc.curve(),
            &circle(Vector3::x(), Vector3::y(), Real::zero(), Real::pi()),
            false,
        )
        .unwrap()
    );
    let last = circle(
        Vector3::x(),
        Vector3::y(),
        &quarter * Real::from(3),
        Real::tau(),
    );
    let wrapped = coalesce_circle_traces(
        &plane,
        vec![retain(first.clone()), retain(line.clone()), retain(last)],
        SurfaceIntersectionOperand::First,
    )
    .unwrap();
    assert_eq!(wrapped.len(), 2);
    let arc = wrapped
        .iter()
        .find(|trace| trace.curve().kind() == crate::Curve3Kind::CircleArc)
        .unwrap();
    assert!(
        exact_edge_curve_equal(
            arc.curve(),
            &circle(
                Vector3::x(),
                Vector3::y(),
                &quarter * Real::from(3),
                &quarter * Real::from(5)
            ),
            false,
        )
        .unwrap()
    );
    let delta = (Real::one() / Real::from(1_000_000_000_000_i64)).unwrap();
    let gap = circle(Vector3::x(), Vector3::y(), &quarter + delta, Real::pi());
    let result = coalesce_circle_traces(
        &plane,
        vec![retain(first), retain(line), retain(gap)],
        SurfaceIntersectionOperand::First,
    )
    .unwrap();
    assert_eq!(result.len(), 3);
}

/// Distinguish complementary and duplicate semicircles and check that a missing quarter prevents full-period coverage.
#[test]
fn native_circle_trace_union_requires_complete_coverage_in_actual_charts() {
    let plane = Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap();
    let retain = |curve| SurfaceIntersectionCurve::on_plane(curve, &plane).unwrap();
    let upper = circle(Vector3::x(), Vector3::y(), Real::zero(), Real::pi());
    let lower = circle(Vector3::x(), -Vector3::y(), Real::zero(), Real::pi());
    let result = coalesce_circle_traces(
        &plane,
        vec![retain(upper.clone()), retain(lower)],
        SurfaceIntersectionOperand::First,
    )
    .unwrap();
    assert_eq!(result.len(), 1);
    assert_eq!(
        compare_reals(
            &(result[0].curve().domain().represented_end().unwrap()
                - result[0].curve().domain().represented_start().unwrap()),
            &Real::tau(),
            crate::STRICT_PREDICATES
        )
        .value(),
        Some(Ordering::Equal)
    );
    let quarter = (Real::pi() / Real::from(2)).unwrap();
    let lower_quarter = circle(Vector3::x(), -Vector3::y(), Real::zero(), quarter);
    let result = coalesce_circle_traces(
        &plane,
        vec![retain(upper.clone()), retain(lower_quarter)],
        SurfaceIntersectionOperand::First,
    )
    .unwrap();
    assert_eq!(result.len(), 2);
    // Adjacent numerical domains describe the SAME upper semicircle here.
    // Discarding the retained angle offset would invent the missing lower half.
    let Curve3ExactData::EllipseArc(mut duplicate) = upper.exact_data() else {
        unreachable!()
    };
    duplicate.domain_start = Real::pi();
    duplicate.domain_end = Real::tau();
    let duplicate = Curve3::from_exact_data(Curve3ExactData::EllipseArc(duplicate)).unwrap();
    let result = coalesce_circle_traces(
        &plane,
        vec![retain(upper.clone()), retain(duplicate)],
        SurfaceIntersectionOperand::First,
    )
    .unwrap();
    // Complete-map deduplication now retains one copy of the same upper half.
    // In particular it must not invent the missing lower semicircle.
    assert_eq!(result.len(), 1);
    assert!(exact_edge_curve_equal(result[0].curve(), &upper, false).unwrap());
    assert_eq!(
        exact_order(
            &(result[0].curve().domain().represented_end().unwrap()
                - result[0].curve().domain().represented_start().unwrap()),
            &Real::pi()
        )
        .unwrap(),
        Ordering::Equal
    );
}

/// Replay endpoint coordinates and the spatial parameterization after angular shifts of up to a million turns.
#[test]
fn periodic_iso_lifts_retain_images_across_distant_signed_charts() {
    let (model, _) = crate::construction::torus(5.into(), 2.into()).unwrap();
    let face = FaceId::from_index(0).unwrap();
    let plane = Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap();
    let SurfaceSurfaceIntersection::Curves(traces) = face_surface(&model, face)
        .intersect_surface(&plane)
        .unwrap()
    else {
        panic!("two axial torus circles");
    };
    let half_pi = (Real::pi() / Real::from(2)).unwrap();
    let trace = traces[0].subcurve(&Real::zero(), &half_pi).unwrap();
    let run = || periodic_face_trace_lifts(&model, face, &trace, SurfaceIntersectionOperand::First);
    assert!(matches!(
        crate::reservation::with_refused_reservation::<SurfaceIntersectionCurve, _>(0, run),
        Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
    ));
    let baseline = run().unwrap();
    assert!(!baseline.is_empty());
    for turns in [-1_000_000, -1, 0, 1, 1_000_000] {
        let shifted = trace
            .translated_iso_pcurve(
                SurfaceIntersectionOperand::First,
                &(Real::from(turns) * Real::tau()),
                &Real::zero(),
            )
            .unwrap();
        let lifts =
            periodic_face_trace_lifts(&model, face, &shifted, SurfaceIntersectionOperand::First)
                .unwrap();
        assert_eq!(lifts.len(), baseline.len());
        for (actual, expected) in lifts.iter().zip(&baseline) {
            assert!(actual.curve().shares_parameterization(expected.curve()));
            for parameter in [
                actual.curve().domain().represented_start().unwrap(),
                actual.curve().domain().represented_end().unwrap(),
            ] {
                let a = actual
                    .first_pcurve()
                    .point_at(&Real::clone(parameter).into())
                    .map(crate::geometry::represented_test_surface_parameter)
                    .unwrap();
                let b = expected
                    .first_pcurve()
                    .point_at(&Real::clone(parameter).into())
                    .map(crate::geometry::represented_test_surface_parameter)
                    .unwrap();
                assert_eq!(
                    compare_reals(&a.x, &b.x, crate::STRICT_PREDICATES).value(),
                    Some(Ordering::Equal)
                );
                assert_eq!(
                    compare_reals(&a.y, &b.y, crate::STRICT_PREDICATES).value(),
                    Some(Ordering::Equal)
                );
            }
        }
    }
}

/// Exercise strict separation, touching and an undecided plane/box filter on a cuboid face.
#[test]
fn plane_bound_separation_keeps_touching_and_undecided_queries_unrejected() {
    let (model, _) = crate::construction::cuboid(p(0, 0, 0), p(8, 8, 8)).unwrap();
    let face = FaceId::from_index(0).unwrap();
    for (x, separated) in [(9, true), (8, false), (7, false)] {
        let plane = Surface::plane(p(x, 0, 0), Vector3::y(), Vector3::z()).unwrap();
        assert_eq!(
            plane_separates_finite_face(&plane, &model, face).unwrap(),
            separated
        );
    }
    let enclosure = Real::pi().certified_rational_interval(-2048).unwrap();
    let midpoint = ((Real::new(enclosure[0].clone()) + Real::new(enclosure[1].clone()))
        / Real::from(2))
    .unwrap();
    let x = Real::from(8) + Real::pi() - midpoint;
    let plane = Surface::plane(
        Point3::new(x.clone(), 0.into(), 0.into()),
        Vector3::y(),
        Vector3::z(),
    )
    .unwrap();
    let bounds = certified_face_bounds(&model, face).unwrap().unwrap();
    assert!(matches!(
        hyperlimit::classify_plane_aabb3(
            &hyperlimit::Plane3::new(p(1, 0, 0), -x),
            &bounds.mins,
            &bounds.maxs,
            crate::STRICT_PREDICATES
        ),
        PredicateOutcome::Unknown { .. }
    ));
    assert!(!plane_separates_finite_face(&plane, &model, face).unwrap());
}

/// Every witness on the unit-sphere rectangle must be strictly between
/// the two meridians and the two parallels, whichever edge starts the wire.
/// Its rim contains the equatorial X point and excludes both poles.
pub(crate) fn assert_spherical_rectangle(model: &ArenaModel, face: FaceId) {
    let witnesses = face_interior_parameter_witnesses(model, face).unwrap();
    assert!(!witnesses.is_empty());
    for (_, uv) in witnesses {
        for (value, divisor) in [(&uv.x, 2), (&uv.y, 6)] {
            assert_eq!(
                exact_order(value, &Real::zero()).unwrap(),
                Ordering::Greater
            );
            let upper = (Real::pi() / Real::from(divisor)).unwrap();
            assert_eq!(exact_order(value, &upper).unwrap(), Ordering::Less);
        }
    }
    for (point, retained) in [
        (p(1, 0, 0), true),
        (p(0, 0, 1), false),
        (p(0, 0, -1), false),
    ] {
        assert_eq!(
            point_in_supported_face_trim(model, face, &point).unwrap(),
            Some(Classification::Decided(retained)),
        );
    }
}

/// Test the chart predicate independently of spatial edge admission.
/// The lower arc has v = (2t − 1)², so the zero fiber has one interior
/// tangency at u = 2. The upper fiber overlaps an entire straight edge.
/// No longitude in this loop represents the canonical seam.
#[test]
fn collapsed_fiber_keeps_off_seam_tangency_and_overlap() {
    let [a, b, c] =
        [1, 2, 3].map(|u| hypercurve::Point2::from_values(u, if u == 2 { -1 } else { 1 }));
    let outer = CurvePath2::try_new(vec![
        Curve2::try_from(LineSeg2::try_new(c.clone(), a.clone()).unwrap()).unwrap(),
        Curve2::try_from(hypercurve::QuadraticBezier2::new(a, b, c)).unwrap(),
    ])
    .unwrap();
    for (v, retained) in [(-1, false), (0, true), (1, true), (2, false)] {
        assert_eq!(
            horizontal_fiber_meets_trim(&outer, &Real::from(v)).unwrap(),
            Classification::Decided(retained)
        );
    }
}

/// The frustum cuts the cone at z = 0 and z = 2. Each of the four
/// sectors must exclude the common apex at z = 4, including the two
/// whose angular intervals do not touch the seam.
#[test]
fn frustum_sectors_exclude_the_apex() {
    let (model, _) = crate::construction::cone_frustum(4.into(), 2.into(), 2.into()).unwrap();
    let mut count = 0;
    for (id, _) in model.faces() {
        if face_surface(&model, id).kind() == crate::SurfaceKind::Cone {
            assert_eq!(
                point_in_supported_face_trim(&model, id, &p(0, 0, 4)).unwrap(),
                Some(Classification::Decided(false)),
            );
            count += 1;
        }
    }
    assert_eq!(count, 4);
}

/// Select the unique unit root of 32t⁵ − 2t − 1. A positive scale
/// changes the defining coefficients without changing that root.
fn selected_abscissa(scale: i32) -> crate::Parameter {
    let roots = hypercurve::BezierParameterPolynomial::try_new_power_basis(
        [-1, -2, 0, 0, 0, 32]
            .map(|c| Real::from(c * scale))
            .to_vec(),
    )
    .unwrap()
    .isolate_unit_interval_roots()
    .unwrap();
    assert_eq!(roots.len(), 1);
    crate::Parameter::from(roots[0].clone())
}

/// Only an inconclusive duplicate test permits the reverse orientation
/// or a covering arc to supply an independent proof.
#[test]
fn trace_equality_fallback_preserves_terminal_errors() {
    let decision =
        |reason| optional_equality(Err(GeometryError::PlanarClassificationUnresolved(reason)));
    for reason in [UncertaintyReason::Ordering, UncertaintyReason::Unsupported] {
        assert_eq!(decision(reason), Ok(false));
    }
    for reason in [
        UncertaintyReason::Boundary,
        UncertaintyReason::StorageUnavailable,
        UncertaintyReason::BudgetExhausted,
    ] {
        assert_eq!(
            decision(reason),
            Err(GeometryError::PlanarClassificationUnresolved(reason))
        );
    }
    for error in [
        GeometryError::InvalidParameterDomain,
        GeometryError::Numeric(hyperreal::Problem::Cancelled),
    ] {
        assert_eq!(optional_equality(Err(error.clone())), Err(error));
    }
}

/// A refused lower or upper trim comparison cannot license another
/// stitching proof. Retry with the same selected endpoints and chart.
#[test]
fn selected_trim_comparison_retry() {
    let line = Curve3::line(p(0, 0, 0), p(1, 0, 0)).unwrap();
    for lower in [true, false] {
        let range = |scale| {
            if lower {
                crate::ParameterRange::new(selected_abscissa(scale), Real::one().into())
            } else {
                crate::ParameterRange::new(Real::zero().into(), selected_abscissa(scale))
            }
            .unwrap()
        };
        let first = range(1);
        let second = range(2);
        let run = || curve_domains_certify_same_parameterization(&line, &first, &line, &second);
        let mut observed = None;
        let denied = crate::OperationContext::strict(crate::WorkBudget::ZERO)
            .evaluate(|| observed = Some(run()));
        assert_eq!(
            denied.result.unwrap_err().kind(),
            crate::WorkKind::RootRefinement
        );
        assert!(
            matches!(observed, Some(Err(GeometryError::PlanarCurve(ExactCurveError::Blocked(b))))
                if b.reason() == UncertaintyReason::BudgetExhausted
                    && b.operation() == hypercurve::CurveOperation2::Classification),
            "{observed:?}"
        );
        assert_eq!(run(), Ok(true));
        assert_eq!(
            curve_domains_certify_same_parameterization(&line, &first, &line, line.domain()),
            Ok(false)
        );
    }
}

/// Complementary semicircles in reflected charts require both passes
/// over the circle groups and a union on the reference unit chart.
/// Refusing any of these arrays must leave the source traces reusable.
#[test]
fn circle_trace_storage_retry() {
    use crate::reservation::with_refused_reservation;
    let plane = Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap();
    let traces = [Vector3::y(), -Vector3::y()].map(|y| {
        SurfaceIntersectionCurve::on_plane(
            circle(Vector3::x(), y, Real::zero(), Real::pi()),
            &plane,
        )
        .unwrap()
    });
    let run = || coalesce_circle_traces(&plane, traces.to_vec(), SurfaceIntersectionOperand::First);
    let refused = |result: Result<Vec<SurfaceIntersectionCurve>, BooleanError>| {
        assert!(matches!(
            result,
            Err(BooleanError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        ));
    };
    for skip in 0..2 {
        refused(with_refused_reservation::<Vec<SurfaceIntersectionCurve>, _>(skip, run));
    }
    refused(with_refused_reservation::<hypercurve::ParamRange, _>(
        0, run,
    ));
    let full = run().unwrap();
    assert_eq!(full.len(), 1);
    let domain = full[0].curve().domain();
    assert_eq!(domain.represented_start().unwrap(), &Real::zero());
    assert_eq!(domain.represented_end().unwrap(), &Real::tau());
}

/// A common chart still needs a checked interval buffer before joining
/// adjacent quarters into the upper half of the circle.
#[test]
fn circle_interval_storage_retry() {
    let plane = Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap();
    let quarter = (Real::pi() / Real::from(2)).unwrap();
    let traces = [(Real::zero(), quarter.clone()), (quarter, Real::pi())].map(|(start, end)| {
        SurfaceIntersectionCurve::on_plane(circle(Vector3::x(), Vector3::y(), start, end), &plane)
            .unwrap()
    });
    let run = || coalesce_circle_traces(&plane, traces.to_vec(), SurfaceIntersectionOperand::First);
    assert!(matches!(
        crate::reservation::with_refused_reservation::<(Real, Real), _>(0, run),
        Err(BooleanError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    ));
    let half = run().unwrap();
    assert_eq!(half.len(), 1);
    let domain = half[0].curve().domain();
    assert_eq!(domain.represented_start().unwrap(), &Real::zero());
    assert_eq!(domain.represented_end().unwrap(), &Real::pi());
}

/// Compare independently selected copies of the same abscissa before
/// comparing their heights. The two translation curves are distinct
/// constant-v sections of the same extrusion. A refused root comparison
/// must stop duplicate removal even though the chart lines are disjoint.
#[test]
fn graph_trace_comparison_retry() {
    let section = |height: i32| {
        let parameter = selected_abscissa(1);
        let origin = Curve3::line(p(0, 0, height), p(1, 0, height))
            .unwrap()
            .point_at(&parameter)
            .unwrap();
        Curve3::translation(origin, Vector3::y()).unwrap()
    };
    let base = section(0);
    let surface = Surface::extrusion(base.clone(), Vector3::z()).unwrap();
    let curves = vec![
        SurfaceIntersectionCurve::from_iso_v_pcurves(base, 0.into(), 0.into()),
        SurfaceIntersectionCurve::from_iso_v_pcurves(section(2), 2.into(), 2.into()),
    ];
    let run = || unique_surface_traces(curves.clone(), SurfaceIntersectionOperand::First, &surface);
    let mut observed = None;
    let denied = crate::OperationContext::strict(crate::WorkBudget::ZERO)
        .evaluate(|| observed = Some(run()));
    assert_eq!(
        denied.result.unwrap_err().kind(),
        crate::WorkKind::RootRefinement
    );
    assert!(
        matches!(observed, Some(Err(BooleanError::Geometry(
        GeometryError::PlanarCurve(ExactCurveError::Blocked(b))
    ))) if b.reason() == UncertaintyReason::BudgetExhausted && b.operation() == hypercurve::CurveOperation2::Classification),
        "{observed:?}"
    );
    assert_eq!(run().unwrap().len(), 2);
}

/// An ordinary unsupported clip remains queryable in a partial graph.
/// A resource refusal must instead reach the caller with the original
/// planar operation. Retry on the same sphere and box in both orders.
fn check_conic_graph(stage: Query) {
    let (sphere, solid) = crate::construction::sphere(2.into()).unwrap();
    let (block, other) = crate::construction::cuboid(p(1, 1, -3), p(3, 3, 3)).unwrap();
    for swap in [false, true] {
        let run = || {
            if swap {
                intersection_graph(&block, other, &sphere, solid)
            } else {
                intersection_graph(&sphere, solid, &block, other)
            }
        };
        check(stage, run, geometry_cause);
        let graph = run().unwrap();
        assert_eq!(graph.unresolved_trim_pairs(), 0);
        assert_eq!(graph.trimmed_curve_fragments(), 2);
    }
}

/// The line y=4, z=0 meets the radius-five sphere at x=±3.
/// Retry selection on both sides of the separator after refusing its root list.
#[test]
fn canonical_edge_storage_retry() {
    let sphere = Surface::sphere(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        Vector3::z(),
        5.into(),
    )
    .unwrap();
    let line = Curve3::line(p(-6, 4, 0), p(6, 4, 0)).unwrap();
    for (n, x) in [(1, -3), (3, 3)] {
        let observed = (Real::from(n) / Real::from(4)).unwrap();
        let run = || canonical_surface_edge_parameter(&sphere, &line, &observed);
        assert_eq!(
            crate::reservation::with_refused_reservation::<Real, _>(0, run).unwrap_err(),
            GeometryError::Numeric(hyperreal::Problem::Exhausted)
        );
        let chosen = run().unwrap().unwrap();
        assert_eq!(exact_order(&chosen, &observed).unwrap(), Ordering::Equal);
        assert_eq!(line.evaluate_real(&chosen).unwrap(), p(x, 4, 0));
    }
}

/// The equator and the transverse section both end on the same box edge.
/// Each trim must recover both sphere roots and the correct visit at each end.
#[test]
fn canonical_edge_visits_on_both_sphere_sections() {
    let (sphere, solid) = crate::construction::sphere(5.into()).unwrap();
    let (block, other) = crate::construction::cuboid(p(-6, 4, 0), p(6, 7, 7)).unwrap();
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let graph = hypercurve::evaluate_under(policy, || {
            let run = || intersection_graph(&sphere, solid, &block, other);
            let error = crate::reservation::with_refused_reservation::<crate::Parameter, _>(0, run);
            assert_eq!(
                geometry_cause(error.unwrap_err()),
                GeometryError::Numeric(hyperreal::Problem::Exhausted)
            );
            #[cfg(feature = "dispatch-trace")]
            {
                use hyperreal::dispatch_trace;
                run().unwrap();
                dispatch_trace::reset();
                dispatch_trace::with_recording(run).unwrap();
                assert_eq!(
                    dispatch_trace::take_trace().path_count(
                        "hyperlimit",
                        "compare_reals",
                        "exact-rational"
                    ),
                    297
                );
            }
            run().unwrap()
        })
        .certified()
        .unwrap();
        assert_eq!(graph.unresolved_trim_pairs(), 0);
        assert_eq!(graph.trimmed_curve_fragments(), 2);
        let mut sections = [false; 2];
        for pair in graph.intersections() {
            let FacePairTrim::SurfaceCurveFragments(fragments) = pair.trim() else {
                continue;
            };
            let [fragment] = fragments.as_slice() else {
                panic!("one arc per face")
            };
            sections[usize::from(fragment.first_pcurve().is_available())] = true;
            let operand = SurfaceIntersectionOperand::Second;
            let mut visits = [false; 2];
            for (end, contacts) in [
                (
                    fragment.curve().domain().start(),
                    fragment.start_boundary_contacts(operand),
                ),
                (
                    fragment.curve().domain().end(),
                    fragment.end_boundary_contacts(operand),
                ),
            ] {
                let [contact] = contacts else {
                    panic!("one edge at the section endpoint")
                };
                let point = fragment.curve().point_at(end).unwrap();
                assert!(point.coincides_with(contact.spatial_point()).unwrap());
                let edge_point = contact.curve().point_at(contact.parameter()).unwrap();
                assert!(point.coincides_with(&edge_point).unwrap());
                for (seen, x) in visits.iter_mut().zip([-3, 3]) {
                    *seen |= edge_point.coincides_with(&p(x, 4, 0).into()).unwrap();
                }
            }
            assert_eq!(visits, [true; 2]);
        }
        assert_eq!(sections, [true; 2]);
    }
}

/// A rejected conic clip must not be counted as an unresolved pair.
#[test]
fn graph_refusal_at_conic_trim() {
    check_conic_graph(Query::ConicTrim);
}

/// A refused span must not discard a clipped conic's contact evidence.
#[test]
fn graph_refusal_at_conic_span() {
    check_conic_graph(Query::ConicSpan);
}

/// The slab cuts two cylinder latitudes in four quadrants apiece.
/// A refused chart clipping step prevents publication of the graph.
#[test]
fn graph_refusal_at_retained_trim() {
    let (cylinder, solid) = crate::construction::cylinder(2.into(), 4.into()).unwrap();
    let (slab, other) = crate::construction::cuboid(p(-3, -3, 1), p(3, 3, 3)).unwrap();
    let run = || intersection_graph(&cylinder, solid, &slab, other);
    check(Query::RetainedTrim, run, geometry_cause);
    let graph = run().unwrap();
    assert_eq!(graph.unresolved_trim_pairs(), 0);
    assert_eq!(graph.trimmed_curve_fragments(), 8);
}

/// The plane through the cone axis intersects the frustum along
/// two generators. Refusal at the supporting line must survive the
/// subsequent ray restriction and face-pair aggregation.
#[test]
fn graph_refusal_at_line_trim() {
    let (frustum, solid) = crate::construction::cone_frustum(4.into(), 1.into(), 3.into()).unwrap();
    let (cut, other) = crate::construction::cuboid(p(0, -5, -1), p(5, 5, 4)).unwrap();
    let run = || intersection_graph(&frustum, solid, &cut, other);
    check(Query::LineTrim, run, geometry_cause);
    let graph = run().unwrap();
    assert_eq!(graph.unresolved_trim_pairs(), 0);
    assert_eq!(graph.trimmed_curve_fragments(), 6);
}

/// Refuse storage at the first endpoint, while merging visits, and
/// while collecting the selected edge identities and transferred cuts.
#[test]
fn stitch_visit_storage_retry() {
    use crate::reservation::with_refused_reservation;
    let (a, left) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
    let (b, right) = crate::construction::cuboid(p(1, 1, 1), p(3, 3, 3)).unwrap();
    let graph = intersection_graph(&a, left, &b, right).unwrap();
    let selection = graph
        .select_first_faces(BooleanOperation::Intersection)
        .unwrap();
    let run = || selected_edge_endpoints(&selection);
    let exhausted = |result: Result<Vec<AtomicPoint>, BooleanError>| {
        assert!(matches!(
            result,
            Err(BooleanError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        ));
    };
    exhausted(with_refused_reservation::<AtomicPoint, _>(0, run));
    for skip in [0, 2] {
        exhausted(with_refused_reservation::<(Curve3, crate::Parameter), _>(
            skip, run,
        ));
    }
    let points = run().unwrap();
    assert_eq!(points.len(), 7);
    assert_eq!(
        points
            .iter()
            .map(|p| p.curve_parameters.len())
            .sum::<usize>(),
        24
    );
    let split = || atomize_selected_edges(&mut selection.clone(), &points);
    for result in [
        with_refused_reservation::<crate::EdgeId, _>(0, split),
        with_refused_reservation::<crate::Parameter, _>(0, split),
    ] {
        assert!(matches!(
            result,
            Err(BooleanError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        ));
    }
    split().unwrap();
    let ArenaBooleanResult::Solid { model, solid } = graph
        .stitch_selected_faces(BooleanOperation::Intersection)
        .unwrap()
    else {
        panic!("unit intersection")
    };
    assert_eq!(model.solid_volume(solid).unwrap(), Real::one());
}

/// Preserve previously ordered cuts on failed insertion or extension.
/// A repeated visit at an existing cut needs no new storage.
#[test]
fn ordered_cut_storage_retry() {
    use crate::reservation::with_refused_reservation;
    for new in [1, 3] {
        let mut cuts = vec![crate::Parameter::from(Real::from(2))];
        let insert = |cuts: &mut Vec<_>| insert_descending_parameter(cuts, Real::from(new).into());
        assert_eq!(
            with_refused_reservation::<crate::Parameter, _>(0, || insert(&mut cuts)),
            Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
        assert_eq!(cuts.len(), 1);
        assert_eq!(cuts[0].try_real(), Some(&Real::from(2)));
        insert(&mut cuts).unwrap();
        insert(&mut cuts).unwrap();
        assert_eq!(cuts.len(), 2);
        assert_eq!(cuts[0].compare(&cuts[1]).unwrap(), Ordering::Greater);
    }
}

/// A complete sphere has no chart boundary. It supplies neither an
/// exterior contour nor an empty planar region.
#[test]
fn planar_face_region_requires_exterior() {
    let (model, _) = crate::construction::sphere(2.into()).unwrap();
    let face = model.faces().next().unwrap().0;
    assert!(model.face_contours(face).unwrap().is_empty());
    assert!(model.face_curve_paths(face).unwrap().is_empty());
    assert!(matches!(
        planar_face_region(&model, face),
        Err(GeometryError::UnsupportedIntersection)
    ));
}

/// Refuse native region storage, either cut reservation or the lifted
/// result. Retry the lower square and check the ordered spatial endpoints.
#[test]
fn planar_face_trim_storage_retry() {
    use crate::reservation::with_refused_reservation;
    let (model, _) = crate::construction::cuboid(p(0, 0, 0), p(2, 2, 2)).unwrap();
    let (face, _) = model
        .faces()
        .find(|(id, _)| {
            let surface = face_surface(&model, *id);
            let (u, v) = surface.plane_directions().unwrap();
            [
                &surface.plane_origin().unwrap().z,
                &u.dot(&Vector3::z()),
                &v.dot(&Vector3::z()),
            ]
            .into_iter()
            .all(|z| *z == Real::zero())
        })
        .unwrap();
    model.face_contours(face).unwrap();
    let run = || trim_segment_to_planar_face(&model, face, &p(-1, 1, 0), &p(3, 1, 0));
    #[cfg(feature = "dispatch-trace")]
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        use hyperreal::dispatch_trace;
        hypercurve::evaluate_under(policy, || {
            run().unwrap();
            dispatch_trace::reset();
            dispatch_trace::with_recording(run).unwrap();
            assert_eq!(
                dispatch_trace::take_trace().path_count(
                    "hyperlimit",
                    "compare_reals",
                    "exact-rational"
                ),
                8
            );
        })
        .certified()
        .unwrap();
    }

    let error = GeometryError::Numeric(hyperreal::Problem::Exhausted);
    assert_eq!(
        with_refused_reservation::<hypercurve::Contour2, _>(0, run).unwrap_err(),
        error
    );
    for skip in 0..2 {
        assert_eq!(
            with_refused_reservation::<Real, _>(skip, run).unwrap_err(),
            error
        );
    }
    assert_eq!(
        with_refused_reservation::<Curve3, _>(0, run).unwrap_err(),
        error
    );
    let Classification::Decided(lines) = run().unwrap() else {
        panic!()
    };
    assert_eq!(lines.len(), 1);
    let line = &lines[0];
    assert_eq!(
        line.evaluate_real(line.domain().represented_start().unwrap())
            .unwrap(),
        p(0, 1, 0)
    );
    assert_eq!(
        line.evaluate_real(line.domain().represented_end().unwrap())
            .unwrap(),
        p(2, 1, 0)
    );
}

/// Equality needs no capacity. Refused growth at either end leaves
/// all previously ordered cuts in place.
#[test]
fn planar_line_cut_growth() {
    for x in [0, 2, 4] {
        let mut cuts = vec![Real::one(), Real::from(3)];
        let result = crate::reservation::with_refused_reservation::<Real, _>(0, || {
            insert_sorted_parameter(&mut cuts, Real::one()).unwrap();
            insert_sorted_parameter(&mut cuts, Real::from(x))
        });
        assert_eq!(
            result,
            Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
        assert_eq!(cuts, [Real::one(), Real::from(3)]);
        insert_sorted_parameter(&mut cuts, Real::from(x)).unwrap();
        assert_eq!(cuts.len(), 3);
        assert!(
            cuts.windows(2)
                .all(|pair| exact_order(&pair[0], &pair[1]).unwrap() == Ordering::Less)
        );
    }
}

/// A stepped union requires planar trim queries. Exercise both a point
/// on a face and an interior ray through the revision-bound public API.
#[test]
fn planar_face_union_query_retry() {
    use crate::SolidPointLocation::{Boundary, Inside, Outside};
    let left = crate::builder::cuboid(p(0, 0, 0), p(4, 4, 4)).unwrap();
    let right = crate::builder::cuboid(p(2, 2, 2), p(6, 6, 6)).unwrap();
    let graph = crate::boolean::intersection_graph(
        left.bodies().next().unwrap(),
        right.bodies().next().unwrap(),
    )
    .unwrap();
    let result = graph
        .stitch_selected_faces(BooleanOperation::Union)
        .unwrap();
    assert_eq!(result.bodies().len(), 1);
    let solid = result.bodies().next().unwrap();
    for (point, expected) in [(p(1, 1, 0), Boundary), (p(3, 3, 3), Inside)] {
        let query = || solid.classify_point(&point);
        assert_eq!(
            crate::reservation::with_refused_reservation::<Curve2, _>(0, query),
            Err(QueryError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        );
        assert_eq!(query().unwrap(), expected);
    }
    assert_eq!(solid.classify_point(&p(1, 1, 5)).unwrap(), Outside);
}

/// The lower extrusion edge visits the origin twice. Its first span
/// has x = 2u − 1, its second has x = 5 − 4u. The UV wire is a rectangle.
pub(crate) fn retraced_patch() -> (ArenaModel, FaceId, crate::EdgeId, [crate::Parameter; 2]) {
    let profile = Curve3::nurbs(
        1,
        vec![p(-1, 0, 0), p(1, 0, 0), p(-3, 0, 0)],
        vec![Real::one(); 3],
        [0, 0, 1, 2, 2].map(Real::from).into(),
    )
    .unwrap();
    let (model, face) =
        crate::construction::extrusion_patch(profile, Vector3::z(), 0.into(), 1.into()).unwrap();
    let edge = model.edges().next().unwrap().0;
    let visits = [(1, 2), (5, 4)]
        .map(|(n, d)| crate::Parameter::from((Real::from(n) / Real::from(d)).unwrap()));
    let curve = model.curve(model.edge(edge).unwrap().curve()).unwrap();
    for visit in &visits {
        assert!(
            curve
                .point_at(visit)
                .unwrap()
                .coincides_with(&Point3::origin().into())
                .unwrap()
        );
    }
    (model, face, edge, visits)
}

/// An endpoint donated by a later span must also split an earlier
/// straight trim of the same spline at the other preimage.
#[test]
fn stitch_retraced_trim() {
    let (model, _, edge, [first, second]) = retraced_patch();
    let (mut model, _) = model.split_edge(edge, Real::one().into()).unwrap();
    let curve = model
        .curve(model.edge(edge).unwrap().curve())
        .unwrap()
        .clone();
    let point = AtomicPoint {
        point: Point3::origin().into(),
        curve_parameters: vec![(curve, second)],
    };
    atomize_edge(&mut model, edge, &[point]).unwrap();
    assert_eq!(
        model
            .edge(edge)
            .unwrap()
            .domain()
            .end()
            .compare(&first)
            .unwrap(),
        Ordering::Equal
    );
    let replay = crate::ImportedModel::from_json(
        &model.to_json().unwrap(),
        &crate::ArchiveLimits::default(),
    )
    .unwrap()
    .validate()
    .unwrap();
    assert_eq!(replay.counts().edges, 6);
}

/// One in-trim witness cannot rule out a second in-trim visit. Check
/// that both cuts survive and repeated evidence causes no extra split.
#[test]
fn stitch_retraced_visits() {
    let (mut model, _, edge, visits) = retraced_patch();
    let curve = model
        .curve(model.edge(edge).unwrap().curve())
        .unwrap()
        .clone();
    let point = AtomicPoint {
        point: Point3::origin().into(),
        curve_parameters: vec![(curve.clone(), visits[0].clone())],
    };
    let split = |model: &mut ArenaModel| atomize_edge(model, edge, std::slice::from_ref(&point));
    let before = model.counts();
    assert!(matches!(
        crate::reservation::with_refused_reservation::<crate::Parameter, _>(1, || split(
            &mut model
        )),
        Err(BooleanError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    ));
    assert_eq!(model.counts(), before);
    split(&mut model).unwrap();
    let mut ranges = model
        .edges()
        .filter(|(_, piece)| model.curve(piece.curve()).unwrap().shares_identity(&curve))
        .map(|(_, piece)| piece.domain())
        .collect::<Vec<_>>();
    ranges.sort_by(|a, b| a.start().compare(b.start()).unwrap());
    assert_eq!(ranges.len(), 3);
    let [first, second] = visits;
    for (piece, pair) in ranges
        .iter()
        .zip([Real::zero().into(), first, second, Real::from(2).into()].windows(2))
    {
        assert_eq!(piece.start().compare(&pair[0]).unwrap(), Ordering::Equal);
        assert_eq!(piece.end().compare(&pair[1]).unwrap(), Ordering::Equal);
    }
}

/// A constant span at the origin starts at u = 2. Its interval
/// prevents finite subdivision there, but the first span still has
/// an isolated cut at u = 1/2.
#[test]
fn stitch_retraced_plateau() {
    let profile = Curve3::nurbs(
        1,
        vec![p(-1, 0, 0), p(1, 0, 0), p(0, 0, 0), p(0, 0, 0), p(-3, 0, 0)],
        vec![Real::one(); 5],
        [0, 0, 1, 2, 3, 4, 4].map(Real::from).into(),
    )
    .unwrap();
    let (mut model, _) =
        crate::construction::extrusion_patch(profile, Vector3::z(), 0.into(), 1.into()).unwrap();
    let edge = model.edges().next().unwrap().0;
    let curve = model
        .curve(model.edge(edge).unwrap().curve())
        .unwrap()
        .clone();
    let points = [AtomicPoint {
        point: Point3::origin().into(),
        curve_parameters: vec![(curve, Real::from(2).into())],
    }];
    assert!(matches!(
        atomize_edge(&mut model, edge, &points),
        Err(BooleanError::Geometry(
            GeometryError::UnsupportedIntersection
        ))
    ));
    let (mut model, _) = model.split_edge(edge, Real::one().into()).unwrap();
    atomize_edge(&mut model, edge, &points).unwrap();
    assert_eq!(
        model.edge(edge).unwrap().domain().end().try_real(),
        Some(&(Real::one() / Real::from(2)).unwrap())
    );
}

/// Join two spans of y=x²/4 presented in reverse storage order. The
/// second span uses twice the homogeneous scale of the first. Keep
/// only the two exterior contacts and the original operand's chart.
#[test]
fn conic_group_storage_retry() {
    use crate::reservation::with_refused_reservation;
    let plane = Surface::plane(p(0, 0, 0), Vector3::x(), Vector3::y()).unwrap();
    let contact = |x: i32, y: i32| {
        SurfaceIntersectionBoundaryContact::new(
            Curve3::line(p(x, y, 0), p(x, y + 1, 0)).unwrap(),
            Real::zero().into(),
            None,
            hypercurve::Point2::new(x.into(), y.into()).into(),
            p(x, y, 0).into(),
        )
    };
    for operand in [
        SurfaceIntersectionOperand::First,
        SurfaceIntersectionOperand::Second,
    ] {
        let span = |points: [Point3; 3], weight: i32, start, end| {
            let curve =
                Curve3::rational_bezier(points.to_vec(), vec![Real::from(weight); 3]).unwrap();
            SurfaceIntersectionCurve::on_single_plane(curve, &plane, operand)
                .unwrap()
                .with_boundary_contacts(operand, vec![start], vec![end])
                .unwrap()
        };
        let spans = [
            span(
                [p(2, 1, 0), p(3, 2, 0), p(4, 4, 0)],
                2,
                contact(2, 1),
                contact(4, 4),
            ),
            span(
                [p(0, 0, 0), p(1, 0, 0), p(2, 1, 0)],
                1,
                contact(0, 0),
                contact(2, 1),
            ),
        ];
        let run = || merge_adjacent_planar_surface_fragments(&plane, operand, spans.to_vec());
        // Both singletons, the joined group and the output sequence.
        for skip in 0..4 {
            let result = with_refused_reservation::<SurfaceIntersectionCurve, _>(skip, run);
            assert_eq!(
                result.unwrap_err(),
                GeometryError::Numeric(hyperreal::Problem::Exhausted)
            );
        }
        for result in [
            with_refused_reservation::<Vec<SurfaceIntersectionCurve>, _>(0, run),
            with_refused_reservation::<SurfaceIntersectionBoundaryContact, _>(0, run),
            with_refused_reservation::<SurfaceIntersectionBoundaryContact, _>(1, run),
            with_refused_reservation::<Point3, _>(0, run),
            with_refused_reservation::<Real, _>(0, run),
            with_refused_reservation::<Real, _>(1, run),
        ] {
            assert_eq!(
                result.unwrap_err(),
                GeometryError::Numeric(hyperreal::Problem::Exhausted)
            );
        }
        let joined = run().unwrap();
        let [trace] = joined.as_slice() else {
            panic!("expected a single connected trace")
        };
        let net = trace.curve().nurbs_geometry().unwrap();
        assert_eq!(net.degree, 2);
        assert_eq!(
            net.control_points,
            [p(0, 0, 0), p(1, 0, 0), p(2, 1, 0), p(3, 2, 0), p(4, 4, 0)]
        );
        assert_eq!(net.weights, [1, 1, 1, 1, 1].map(Real::from));
        assert_eq!(net.knots, [0, 0, 0, 1, 1, 2, 2, 2].map(Real::from));
        assert!(trace.pcurve(operand).is_available());
        assert_ne!(
            trace.first_pcurve().is_available(),
            trace.second_pcurve().is_available()
        );
        for (contacts, expected) in [
            (trace.start_boundary_contacts(operand), p(0, 0, 0)),
            (trace.end_boundary_contacts(operand), p(4, 4, 0)),
        ] {
            assert_eq!(contacts.len(), 1);
            assert_eq!(contacts[0].curve().start().unwrap(), expected);
        }
    }
}

/// The plane x=0 cuts the radius-five sphere in four complete quarters.
/// Exercise the joined NURBS in both ownership orders and require a
/// storage refusal to escape graph construction before publication.
#[test]
fn conic_quarter_graph_retry() {
    use hypercurve::PredicatePolicy;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        hypercurve::evaluate_under(policy, || {
            let (sphere, solid) = crate::construction::sphere(5.into()).unwrap();
            let (block, other) = crate::construction::cuboid(p(0, -6, -6), p(7, 6, 6)).unwrap();
            for swap in [false, true] {
                let run = || {
                    if swap {
                        intersection_graph(&block, other, &sphere, solid)
                    } else {
                        intersection_graph(&sphere, solid, &block, other)
                    }
                };
                let failure = crate::reservation::with_refused_reservation::<
                    Vec<SurfaceIntersectionCurve>,
                    _,
                >(0, run);
                assert_eq!(
                    geometry_cause(failure.unwrap_err()),
                    GeometryError::Numeric(hyperreal::Problem::Exhausted)
                );
                let graph = run().unwrap();
                assert_eq!(graph.trimmed_curve_fragments(), 1);
                let FacePairTrim::SurfaceCurveFragments(fragments) =
                    graph.intersections()[0].trim()
                else {
                    panic!("missing full section")
                };
                let trace = &fragments[0];
                let net = trace.curve().nurbs_geometry().unwrap();
                assert_eq!(net.degree, 2);
                assert_eq!(net.control_points.len(), 9);
                assert_eq!(
                    net.knots,
                    [0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 4].map(Real::from)
                );
                assert_eq!(trace.first_pcurve().is_available(), swap);
                assert_eq!(trace.second_pcurve().is_available(), !swap);
                for t in 0..=4 {
                    let point = trace.curve().evaluate_real(&Real::from(t)).unwrap();
                    assert_eq!(point.x, Real::zero());
                    assert_eq!(&point.y * &point.y + &point.z * &point.z, Real::from(25));
                }
                #[cfg(feature = "dispatch-trace")]
                {
                    use hyperreal::dispatch_trace;
                    dispatch_trace::reset();
                    dispatch_trace::with_recording(run).unwrap();
                    let counts = dispatch_trace::take_trace();
                    assert_eq!(
                        counts.path_count("hyperlimit", "compare_reals", "exact-rational"),
                        if swap { 222 } else { 221 }
                    );
                    assert_eq!(
                        counts.path_count("hyperlimit", "compare_reals", "certified-real-ordering"),
                        139
                    );
                }
            }
        })
        .certified()
        .unwrap();
    }
}

/// A frustum cut by x = 0 has generators from radius four to
/// radius one. Each generator belongs to both adjacent quarter faces.
/// Preserve both charts and the exact generator ends
/// after a failed reserve, in either operand order.
#[test]
fn ray_clip_retry() {
    use crate::reservation::with_refused_reservation;
    let (frustum, solid) = crate::construction::cone_frustum(4.into(), 1.into(), 3.into()).unwrap();
    let (cut, other) = crate::construction::cuboid(p(0, -5, -1), p(5, 5, 4)).unwrap();
    for reversed in [false, true] {
        let run = || {
            if reversed {
                intersection_graph(&cut, other, &frustum, solid)
            } else {
                intersection_graph(&frustum, solid, &cut, other)
            }
        };
        let graph = run().unwrap();
        assert_eq!(graph.unsupported_pairs(), 0);
        assert_eq!(graph.unresolved_trim_pairs(), 0);
        assert_eq!(graph.trimmed_curve_fragments(), 6);
        let mut visits = [Vec::new(), Vec::new()];
        for pair in graph.intersections() {
            if let FacePairTrim::SurfaceCurveFragments(parts) = pair.trim() {
                for part in parts {
                    let line = part.curve();
                    let a = line
                        .evaluate_real(line.domain().represented_start().unwrap())
                        .unwrap();
                    let b = line
                        .evaluate_real(line.domain().represented_end().unwrap())
                        .unwrap();
                    let side = if (a.y)
                        .certified_cmp_until(
                            &Real::zero(),
                            hyperreal::Real::DEFAULT_COMPARISON_FLOOR,
                        )
                        .ordering()
                        .unwrap()
                        .is_lt()
                    {
                        -1
                    } else {
                        1
                    };
                    assert!([p(0, 4 * side, 0), p(0, side, 3)].contains(&a), "{a:?}");
                    assert!([p(0, 4 * side, 0), p(0, side, 3)].contains(&b), "{b:?}");
                    assert_ne!(a, b);
                    assert!(part.first_pcurve().materialize().is_ok());
                    assert!(part.second_pcurve().materialize().is_ok());
                    let face = if reversed {
                        pair.second_face()
                    } else {
                        pair.first_face()
                    };
                    let seen = &mut visits[usize::from(side > 0)];
                    assert!(!seen.contains(&face));
                    seen.push(face);
                }
            }
        }
        assert_eq!(visits.map(|ids| ids.len()), [2, 2]);
        #[cfg(feature = "dispatch-trace")]
        for policy in [
            hypercurve::PredicatePolicy::STRICT,
            hypercurve::PredicatePolicy::APPROXIMATE_512,
        ] {
            use hyperreal::dispatch_trace;
            dispatch_trace::reset();
            let measured =
                hypercurve::evaluate_under(policy, || dispatch_trace::with_recording(run));
            let counts = dispatch_trace::take_trace();
            assert_eq!(
                measured
                    .certified()
                    .unwrap()
                    .unwrap()
                    .trimmed_curve_fragments(),
                6
            );
            assert_eq!(
                counts.path_count("hyperlimit", "compare_reals", "exact-rational"),
                if reversed { 1707 } else { 1686 }
            );
            assert_eq!(
                counts.path_count("hyperlimit", "compare_reals", "certified-real-ordering"),
                2036
            );
        }
        assert_eq!(
            geometry_cause(
                with_refused_reservation::<SurfaceIntersectionCurve, _>(0, run).unwrap_err()
            ),
            GeometryError::Numeric(hyperreal::Problem::Exhausted)
        );
        assert_eq!(run().unwrap().trimmed_curve_fragments(), 6);
    }
}

/// A repeated interval needs no capacity. A distinct interval should
/// leave earlier entries available for a complete retry after refusal.
#[test]
fn ray_interval_growth() {
    let mut intervals = vec![(Real::zero(), Real::one())];
    let result = crate::reservation::with_refused_reservation::<(Real, Real), _>(0, || {
        push_unique_line_interval(&mut intervals, Real::zero(), Real::one()).unwrap();
        push_unique_line_interval(&mut intervals, 1.into(), 2.into())
    });
    assert_eq!(
        result,
        Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
    );
    assert_eq!(intervals, [(0.into(), 1.into())]);
    push_unique_line_interval(&mut intervals, 1.into(), 2.into()).unwrap();
    assert_eq!(intervals, [(0.into(), 1.into()), (1.into(), 2.into())]);
}

/// Two finite clips have one common segment. Refusing the result table
/// cannot prove that their intersection is empty.
#[test]
fn ray_common_intervals_retry() {
    let run = || {
        let first = SupportedLineFaceTrim::Intervals(vec![(0.into(), 3.into())]);
        let second = SupportedLineFaceTrim::Intervals(vec![(1.into(), 4.into())]);
        common_line_trim_intervals(first, second)
    };
    assert_eq!(
        crate::reservation::with_refused_reservation::<(Real, Real), _>(0, run),
        Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
    );
    assert_eq!(run(), Ok(Some(vec![(1.into(), 3.into())])));
}

/// The arch y = x(4 − x) meets y = 3 at x = 1 and 3. This cap
/// has no native line and arc contour.
#[test]
fn nonnative_planar_line_cut() {
    let uv = hypercurve::Point2::from_values;
    let path = CurvePath2::try_new(vec![
        LineSeg2::try_new(uv(0, 0), uv(4, 0))
            .unwrap()
            .try_into()
            .unwrap(),
        hypercurve::QuadraticBezier2::new(uv(4, 0), uv(2, 8), uv(0, 0))
            .try_into()
            .unwrap(),
    ])
    .unwrap();
    let (model, _) = crate::construction::extrude_path(&path, 0.into(), 2.into()).unwrap();
    let face = model
        .faces()
        .find(|(id, _)| {
            let surface = face_surface(&model, *id);
            surface.plane_origin().is_some_and(|o| o.z == Real::zero())
                && surface.plane_directions().is_some_and(|(a, b)| {
                    a.dot(&Vector3::z()) == Real::zero() && b.dot(&Vector3::z()) == Real::zero()
                })
        })
        .unwrap()
        .0;
    assert!(matches!(
        model.face_contours(face),
        Err(GeometryError::UnsupportedPcurveContour)
    ));
    let run = || trim_segment_to_planar_face(&model, face, &p(-1, 3, 0), &p(5, 3, 0));
    let mut observed = None;
    let attempt = crate::OperationContext::strict(crate::WorkBudget::ZERO)
        .evaluate(|| observed = Some(run()));
    assert_eq!(
        attempt.result.unwrap_err().kind(),
        hypersolve::work_budget::WorkKind::RootRefinement
    );
    let Some(Err(GeometryError::PlanarCurve(ExactCurveError::Blocked(blocker)))) = observed else {
        panic!("missing line/arch work refusal");
    };
    assert_eq!(blocker.reason(), UncertaintyReason::BudgetExhausted);
    assert_eq!(
        blocker.operation(),
        hypercurve::CurveOperation2::Intersection
    );
    assert_eq!(blocker.family(), Some(hypercurve::CurveFamily2::Line));
    assert_eq!(
        blocker.counterpart_family(),
        Some(hypercurve::CurveFamily2::RationalBezier)
    );
    let Classification::Decided(lines) = run().unwrap() else {
        panic!()
    };
    assert_eq!(lines.len(), 1);
    let line = &lines[0];
    assert_eq!(
        line.evaluate_real(line.domain().represented_start().unwrap())
            .unwrap(),
        p(1, 3, 0)
    );
    assert_eq!(
        line.evaluate_real(line.domain().represented_end().unwrap())
            .unwrap(),
        p(3, 3, 0)
    );
}

/// Isolate the trim of one ray pair. A graph-level refusal alone
/// could hit the storage for an unrelated carrier.
#[test]
fn ray_fragment_retry() {
    use crate::reservation::with_refused_reservation;
    let (frustum, solid) = crate::construction::cone_frustum(4.into(), 1.into(), 3.into()).unwrap();
    let (cut, other) = crate::construction::cuboid(p(0, -5, -1), p(5, 5, 4)).unwrap();
    let graph = intersection_graph(&frustum, solid, &cut, other).unwrap();
    let (pair, rays) = graph
        .intersections()
        .iter()
        .find_map(|pair| match (pair.relation(), pair.trim()) {
            (
                FacePairRelation::Exact(SurfaceSurfaceIntersection::Rays(rays)),
                FacePairTrim::SurfaceCurveFragments(_),
            ) => Some((pair, rays)),
            _ => None,
        })
        .unwrap();
    let run =
        || trim_supported_surface_rays(&frustum, pair.first_face(), &cut, pair.second_face(), rays);
    let check = |out: Result<FacePairTrim, GeometryError>| {
        assert_eq!(
            out.unwrap_err(),
            GeometryError::Numeric(hyperreal::Problem::Exhausted)
        )
    };
    check(with_refused_reservation::<SurfaceIntersectionCurve, _>(
        0, run,
    ));
    check(with_refused_reservation::<(Real, Real), _>(0, run));
    check(with_refused_reservation::<Curve2, _>(0, run));
    assert!(matches!(run(),Ok(FacePairTrim::SurfaceCurveFragments(parts)) if parts.len()==1));
}
