//! Exercise single-vertex periodic edges through shell construction, splitting, replay and Booleans.

/// Exercise copying the selected component of a disconnected closed-edge solid set.
#[path = "support/closed_edge_sets.rs"]
mod body_sets;
/// Construct and verify the cylinder with two single-vertex circular edges.
#[path = "support/closed_cylinder.rs"]
mod fixture;
/// Send the native archive to a second process without carrying the producer's caches.
#[cfg(not(target_arch = "wasm32"))]
#[path = "support/model_replay.rs"]
mod model_replay;
use hyperbrep::*;

/// Build the archived radius-five seam either in the world frame or with the
/// supplied radial direction as the first axis. Both require exact incidence.
fn seam_model(x: Real, y: Real, turns: i32, anchored: bool) -> Result<Model, BuildError> {
    let radius = Real::from(5);
    let shift = Real::tau() * Real::from(turns);
    let (axis_x, axis_y, start) = if anchored {
        let u = (&x / &radius).unwrap();
        let v = (&y / &radius).unwrap();
        (
            Vector3::new([u.clone(), v.clone(), Real::zero()]),
            Vector3::new([-v, u, Real::zero()]),
            shift,
        )
    } else {
        (
            Vector3::x(),
            Vector3::y(),
            y.clone().try_atan2(x.clone()).unwrap() + shift,
        )
    };
    let circle = Curve3::circle_arc(
        Point3::origin(),
        axis_x,
        axis_y,
        radius,
        start.clone(),
        start + Real::tau(),
    )?;
    let mut builder = ModelBuilder::new();
    let vertex = builder.vertex(Point3::new(x, y, Real::zero()).into())?;
    let domain = circle.domain().clone();
    let carrier = builder.curve(circle)?;
    builder.edge(&vertex, &vertex, &carrier, domain)?;
    Ok(builder
        .finish()
        .expect("the single closed edge must validate"))
}

/// Exercise the original 24 frame and turn choices, then split at the
/// antipode and reload. A radial perturbation must fail at the owning layer.
#[test]
fn rational_seams_replay_in_both_frames_and_split_at_the_antipode() {
    for (x, y) in [(3, 4), (-3, 4), (-3, -4), (3, -4)] {
        for turns in [-2, 0, 3] {
            for anchored in [false, true] {
                let model =
                    fixture::replay(&seam_model(x.into(), y.into(), turns, anchored).unwrap());
                assert_eq!((model.counts().vertices, model.counts().edges), (1, 1));
                let edge = model.edges().next().unwrap();
                assert_eq!(edge.start(), edge.end());
                let CurveParameterLocation::Parameters(visits) =
                    edge.curve().parameters_of(edge.start().point()).unwrap()
                else {
                    panic!("both seam parameters are required");
                };
                assert_eq!(visits.len(), 2);
                assert!(visits[0].compare(edge.domain().start()).unwrap().is_eq());
                assert!(visits[1].compare(edge.domain().end()).unwrap().is_eq());
                let split = edge
                    .split((visits[0].try_real().unwrap() + Real::pi()).into())
                    .unwrap();
                let halves = fixture::replay(split.model());
                assert_eq!((halves.counts().vertices, halves.counts().edges), (2, 2));
                for sign in [1, -1] {
                    let expected =
                        Point3::new((sign * x).into(), (sign * y).into(), 0.into()).into();
                    assert!(
                        halves
                            .vertices()
                            .any(|v| v.point().coincides_with(&expected).unwrap())
                    );
                }
            }
        }
    }
    let displaced = Real::from(4) + (Real::one() / Real::from(1_000_000_000_000_i64)).unwrap();
    assert!(matches!(
        seam_model(3.into(), displaced.clone(), 0, false),
        Err(BuildError::EdgeEndpointMismatch {
            endpoint: Endpoint::Start
        })
    ));
    assert!(matches!(
        seam_model(3.into(), displaced, 0, true),
        Err(BuildError::Geometry(GeometryError::InvalidSurfaceFrame))
    ));
}

/// Keep the selected cylinders and consume the empty result of subtracting the final component.
#[test]
fn closed_edges_continue_through_disconnected_selections_and_empty_results() {
    body_sets::compose();
}

/// Vary the seam angle, chart period and cap traversal. Check incidence, measures and membership on repeated queries and replay.
#[test]
fn closed_circle_edges_keep_single_vertex_identity_and_replay() {
    for (angle, turns, reversed) in [
        (Real::zero(), 0, false),
        (Real::zero(), -2, true),
        ((Real::pi() / Real::from(2)).unwrap(), 3, false),
        (-Real::pi(), -1, true),
    ] {
        let model = fixture::build(angle, turns, reversed).unwrap();
        assert_eq!(
            (
                model.counts().vertices,
                model.counts().edges,
                model.counts().edge_uses,
                model.counts().faces
            ),
            (2, 3, 6, 3)
        );
        for model in [&model, &fixture::replay(&model)] {
            for vertex in model.vertices() {
                assert_eq!(vertex.edges().count(), 2);
            }
            for edge in model
                .edges()
                .filter(|e| e.curve().kind() == Curve3Kind::CircleArc)
            {
                assert_eq!(edge.start(), edge.end());
                assert_eq!(edge.uses().count(), 2);
            }
            fixture::check(model);
            fixture::check(model);
        }
    }
}

/// Split a circular cap and both uses of the seam, then reflect and reload the resulting cylinder.
#[test]
fn closed_edges_split_all_uses_and_preserve_the_seam_after_reflection() {
    for reversed in [false, true] {
        let model = fixture::build(Real::zero(), 0, reversed).unwrap();
        let edge = model
            .edges()
            .find(|e| e.curve().kind() == Curve3Kind::CircleArc)
            .unwrap();
        let split = edge.split(Real::pi().into()).unwrap().into_model();
        assert_eq!(
            (
                split.counts().vertices,
                split.counts().edges,
                split.counts().edge_uses
            ),
            (3, 4, 8)
        );
        fixture::check(&fixture::replay(&split));
        let seam = split
            .edges()
            .find(|e| e.curve().kind() == Curve3Kind::Line)
            .unwrap();
        let split = seam
            .split((Real::one() / Real::from(2)).unwrap().into())
            .unwrap()
            .into_model();
        assert_eq!(
            (
                split.counts().vertices,
                split.counts().edges,
                split.counts().edge_uses
            ),
            (4, 5, 10)
        );
        let reflected = split
            .transformed(&Matrix4::affine_nonuniform_scale([
                -Real::one(),
                Real::one(),
                Real::one(),
            ]))
            .unwrap();
        assert_eq!(reflected.counts(), split.counts());
        fixture::check(&fixture::replay(&reflected));
        assert_eq!((model.counts().vertices, model.counts().edges), (2, 3));
    }
}

/// Combine the single-vertex-edge fixture with the standard cylinder and check both orders of subtraction.
#[test]
fn closed_edges_compose_with_existing_cylinder_booleans() {
    let model = fixture::build(Real::zero(), 0, false).unwrap();
    let canonical = builder::cylinder(Real::from(2), Real::from(4)).unwrap();
    let a = BodySet::from_solid(model.solids().next().unwrap());
    let b = canonical;
    fixture::check(&fixture::replay(boolean::union(&a, &b).unwrap().model()));
    fixture::check(&fixture::replay(
        boolean::intersection(&a, &b).unwrap().model(),
    ));
    assert_eq!(boolean::difference(&a, &b).unwrap().bodies().count(), 0);
    assert_eq!(boolean::difference(&b, &a).unwrap().bodies().count(), 0);
}

/// Reject partial periods, nearby endpoints and a constant rational curve. Admit a full circle with one incident vertex.
#[test]
fn closed_edge_admission_requires_a_full_regular_period_and_actual_endpoint() {
    let mut b = ModelBuilder::new();
    let vertex = b
        .vertex(Point3::new(2.into(), 0.into(), 0.into()).into())
        .unwrap();
    let wrong = b
        .vertex(Point3::new(3.into(), 0.into(), 0.into()).into())
        .unwrap();
    let circle = b
        .curve(
            Curve3::circle_arc(
                Point3::origin(),
                Vector3::x(),
                Vector3::y(),
                Real::from(2),
                Real::zero(),
                Real::tau(),
            )
            .unwrap(),
        )
        .unwrap();
    let half = ParameterDomain::new(Real::zero(), Real::pi()).unwrap();
    assert!(matches!(
        b.edge(&vertex, &vertex, &circle, half.into()),
        Err(BuildError::ClosedEdgePeriodMismatch)
    ));
    let full = ParameterDomain::new(Real::zero(), Real::tau()).unwrap();
    let tiny = (Real::one() / Real::from(1_000_000_000_000_i64)).unwrap();
    for end in [Real::tau() - &tiny, Real::tau() + &tiny] {
        assert!(matches!(
            b.edge(
                &vertex,
                &vertex,
                &circle,
                ParameterDomain::new(Real::zero(), end).unwrap().into()
            ),
            Err(BuildError::ClosedEdgePeriodMismatch)
        ));
    }
    let nearly_incident = b
        .vertex(Point3::new(Real::from(2) + tiny, 0.into(), 0.into()).into())
        .unwrap();
    assert!(matches!(
        b.edge(
            &nearly_incident,
            &nearly_incident,
            &circle,
            full.clone().into()
        ),
        Err(BuildError::EdgeEndpointMismatch { .. })
    ));
    assert!(matches!(
        b.edge(&wrong, &wrong, &circle, full.clone().into()),
        Err(BuildError::EdgeEndpointMismatch { .. })
    ));
    let point = Point3::new(2.into(), 0.into(), 0.into());
    let constant = b
        .curve(
            Curve3::rational_bezier(
                vec![point.clone(), point.clone(), point],
                vec![Real::one(); 3],
            )
            .unwrap(),
        )
        .unwrap();
    assert!(matches!(
        b.edge(&vertex, &vertex, &constant, ParameterDomain::unit().into()),
        Err(BuildError::UnsupportedClosedEdge(
            Curve3Kind::RationalBezier
        ))
    ));
    b.edge(&vertex, &vertex, &circle, full.into()).unwrap();
    let model = b.finish().unwrap();
    assert_eq!(model.counts().edges, 1);
    assert_eq!(model.vertices().next().unwrap().edges().count(), 1);
    assert_eq!(fixture::replay(&model).counts().edges, 1);
}

/// Reload a full ellipse as a single-vertex edge, split at π, and check the two-edge result.
#[test]
fn a_regular_closed_ellipse_is_retained_without_inventing_split_vertices() {
    let mut b = ModelBuilder::new();
    let vertex = b
        .vertex(Point3::new(3.into(), 0.into(), 0.into()).into())
        .unwrap();
    let curve = b
        .curve(
            Curve3::ellipse_arc(
                Point3::origin(),
                Vector3::x(),
                Vector3::y(),
                3.into(),
                2.into(),
                Real::zero(),
                Real::tau(),
            )
            .unwrap(),
        )
        .unwrap();
    b.edge(
        &vertex,
        &vertex,
        &curve,
        ParameterDomain::new(Real::zero(), Real::tau())
            .unwrap()
            .into(),
    )
    .unwrap();
    let model = b.finish().unwrap();
    let loaded = fixture::replay(&model);
    let edge = loaded.edges().next().unwrap();
    assert_eq!(edge.start(), edge.end());
    assert_eq!(edge.start().edges().count(), 1);
    let split = edge.split(Real::pi().into()).unwrap().into_model();
    assert_eq!((split.counts().vertices, split.counts().edges), (2, 2));
    assert_eq!(fixture::replay(&split).counts(), split.counts());
}

/// Round-trip five parameters per circular edge use and distinguish the seam limits in both traversal directions.
#[test]
fn periodic_parameter_maps_keep_both_seam_endpoints_and_interior_locations() {
    for reversed in [false, true] {
        let model = fixture::build(Real::zero(), 2, reversed).unwrap();
        for model in [&model, &fixture::replay(&model)] {
            for edge in model
                .edges()
                .filter(|e| e.curve().kind() == Curve3Kind::CircleArc)
            {
                for use_ in edge.uses() {
                    let mut endpoints = Vec::new();
                    for i in 0..=4 {
                        let parameter: Parameter = (Real::tau() * Real::from(i) / Real::from(4))
                            .unwrap()
                            .into();
                        let uv_parameter = use_.pcurve_parameter_at(&parameter).unwrap();
                        assert_eq!(
                            use_.edge_parameter_at(&uv_parameter)
                                .unwrap()
                                .compare(&parameter)
                                .unwrap(),
                            std::cmp::Ordering::Equal
                        );
                        if i == 0 || i == 4 {
                            endpoints.push(uv_parameter);
                        }
                    }
                    assert_ne!(
                        endpoints[0].compare(&endpoints[1]).unwrap(),
                        std::cmp::Ordering::Equal
                    );
                }
            }
        }
    }
}

/// Corrupt six archived geometric or incidence relations and require validation to reject each decoded model.
#[test]
fn untrusted_closed_edge_domains_points_and_pcurves_are_rechecked() {
    let model = fixture::build(Real::zero(), 0, false).unwrap();
    let raw: serde_json::Value = serde_json::from_str(&model.to_json().unwrap()).unwrap();
    for fault in 0..6 {
        let mut bad = raw.clone();
        match fault {
            0 => bad["edges"][0]["domain"][1] = serde_json::json!({"Scalar": Real::pi()}),
            1 => bad["edges"][0]["end"] = serde_json::json!(1),
            2 => bad["vertices"][0]["Coordinates"][0] = serde_json::json!(Real::from(3)),
            3 => bad["pcurves"][0]["CircularArc"]["clockwise"] = serde_json::json!(false),
            4 => {
                bad["pcurves"][0]["CircularArc"]["end"] =
                    serde_json::json!([Real::zero(), Real::from(2)])
            }
            5 => {
                bad["edge_uses"][2]["parameter_correspondence"]["Affine"]["scale"] =
                    serde_json::json!(Real::pi())
            }
            _ => unreachable!(),
        }
        assert!(
            RawModel::from_json(&bad.to_string(), &ArchiveLimits::default())
                .unwrap()
                .validate()
                .is_err(),
            "accepted fault {fault}"
        );
    }
}

/// Serialize one circular edge with its single vertex evaluated at √2 radians.
fn symbolic_seam_archive() -> String {
    let start = Real::from(2).sqrt().unwrap();
    let curve = Curve3::circle_arc(
        Point3::origin(),
        Vector3::x(),
        Vector3::y(),
        5.into(),
        start.clone(),
        &start + Real::tau(),
    )
    .unwrap();
    let mut builder = ModelBuilder::new();
    let vertex = builder.vertex(curve.start().unwrap().into()).unwrap();
    let domain = curve.domain().clone();
    let carrier = builder.curve(curve).unwrap();
    builder.edge(&vertex, &vertex, &carrier, domain).unwrap();
    builder.finish().unwrap().to_json().unwrap()
}

/// Verify byte stability, both incidences and the two restrictions of the full carrier.
fn verify_symbolic_seam(document: &str) {
    let loaded = RawModel::from_json(document, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(loaded.to_json().unwrap(), document);
    assert_eq!((loaded.counts().vertices, loaded.counts().edges), (1, 1));
    let start = Real::from(2).sqrt().unwrap();
    let edge = loaded.edges().next().unwrap();
    assert_eq!(edge.start(), edge.end());
    let split = edge
        .split((start + Real::pi()).into())
        .unwrap()
        .into_model();
    assert_eq!((split.counts().vertices, split.counts().edges), (2, 2));
    let reloaded = fixture::replay(&split);
    for edge in reloaded.edges() {
        assert_ne!(edge.start(), edge.end());
    }
    for vertex in reloaded.vertices() {
        assert_eq!(vertex.edges().count(), 2);
    }
}

/// Recheck the seam in both processes on native hosts and in the guest on WebAssembly.
#[test]
fn full_turn_edge_with_symbolic_seam_survives_split_and_replay() {
    #[cfg(not(target_arch = "wasm32"))]
    model_replay::in_both(
        "full_turn_edge_with_symbolic_seam_survives_split_and_replay",
        "HYPERBREP_SYMBOLIC_SEAM_REPLAY",
        symbolic_seam_archive,
        verify_symbolic_seam,
    );
    #[cfg(target_arch = "wasm32")]
    verify_symbolic_seam(&symbolic_seam_archive());
}

/// Reuse the original start vertex after reversal and splitting remove the full-turn chart.
/// Recompute each half's endpoint parameters from the shared vertices after native replay.
#[test]
fn quarter_turn_reduction_replays_separate_elliptic_edges() {
    let build = || {
        let start = Real::from(2).sqrt().unwrap();
        let parent = Curve3::ellipse_arc(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            5.into(),
            3.into(),
            start.clone(),
            &start + Real::tau(),
        )
        .unwrap();
        let mut builder = ModelBuilder::new();
        let seam = builder.vertex(parent.start().unwrap().into()).unwrap();
        let (left, right) = parent
            .reversed()
            .unwrap()
            .split_at(&(start + Real::pi()))
            .unwrap();
        let join = builder.vertex(left.end().unwrap().into()).unwrap();
        for (from, to, half) in [(&seam, &join, left), (&join, &seam, right)] {
            let domain = half.domain().clone();
            let carrier = builder.curve(half).unwrap();
            builder.edge(from, to, &carrier, domain).unwrap();
        }
        builder.finish().unwrap().to_json().unwrap()
    };
    let verify = |document: &str| {
        let loaded = RawModel::from_json(document, &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        assert_eq!(loaded.to_json().unwrap(), document);
        assert_eq!((loaded.counts().vertices, loaded.counts().edges), (2, 2));
        let edges: Vec<_> = loaded.edges().collect();
        assert_ne!(edges[0].start(), edges[0].end());
        assert_eq!(edges[0].end(), edges[1].start());
        assert_eq!(edges[1].end(), edges[0].start());
        for edge in edges {
            for (vertex, expected) in [
                (edge.start(), edge.domain().start()),
                (edge.end(), edge.domain().end()),
            ] {
                let CurveParameterLocation::Parameters(parameters) =
                    edge.curve().parameters_of(vertex.point()).unwrap()
                else {
                    panic!("missing endpoint on the replayed half ellipse");
                };
                assert_eq!(parameters.len(), 1);
                assert_eq!(
                    parameters[0].compare(expected).unwrap(),
                    std::cmp::Ordering::Equal
                );
            }
        }
    };
    #[cfg(not(target_arch = "wasm32"))]
    model_replay::in_both(
        "quarter_turn_reduction_replays_separate_elliptic_edges",
        "HYPERBREP_SPLIT_ELLIPSE_REPLAY",
        build,
        verify,
    );
    #[cfg(target_arch = "wasm32")]
    verify(&build());
}
