//! Trace exact routing handoff, native replay and the separate projection
//! and omission records produced by fabrication and board interchange.

#![cfg(all(feature = "geometry", feature = "interchange", feature = "lceda"))]

#[path = "support/arc.rs"]
mod arc;

use hypercircuit::{
    AdapterKind, BoardId, BoardOutline, Circuit, CircuitId, FabricationPackage,
    KiCadExportOmission, KiCadExportOptions, KiCadImportOptions, KiCadImportReport,
    LayoutValidationIssue, LcedaExportOmission, LcedaProExportOptions, LcedaProExportReport,
    MaterializationOptions, Net, NetId, PcbDesignRules, PcbLayout, PcbRoute, PcbStackup, Real,
    RouteId, RoutingProblemReport, RoutingSolution, SemanticDocument, StackupLayer,
    StackupLayerKind, TransientPolicy,
};
use hyperlattice::Point2;
use hyperpath::{ArcDirection, CubicBezier, ExplicitCircularArc, LinePathSegment, TraceLayer};

/// Construct exact integer coordinates in the board’s length unit.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// A unit-width trace follows a line, a radius-five quarter turn and a
/// cubic on one copper layer. Both joints use identical endpoint coordinates.
fn fixture() -> (Circuit, PcbLayout) {
    let net = NetId::new("RF").unwrap();
    let circuit = Circuit::new(
        CircuitId::new("curved-route").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: net.clone(),
        is_ground: false,
    });
    let layer = TraceLayer(0);
    let arc = ExplicitCircularArc::new(
        p(5, 5),
        Real::from(5),
        p(5, 0),
        p(10, 5),
        ArcDirection::Ccw,
        hyperlimit::PredicatePolicy::STRICT,
    )
    .unwrap();
    let layout = PcbLayout {
        id: BoardId::new("curved-route").unwrap(),
        outline: BoardOutline {
            exterior: vec![p(-2, -2), p(17, -2), p(17, 8), p(-2, 8)]
                .try_into()
                .expect("integer polygon coordinates are strictly orderable"),
            cutouts: Vec::new(),
        },
        stackup: PcbStackup {
            layers: vec![StackupLayer {
                name: "F.Cu".into(),
                kind: StackupLayerKind::Conductor(layer),
                thickness: Real::one(),
                material: None,
            }],
        },
        land_patterns: Vec::new(),
        placements: Vec::new(),
        placement_constraints: Vec::new(),
        routes: vec![PcbRoute {
            id: RouteId::new("rf-bend").unwrap(),
            net,
            layer,
            width: Real::one(),
            segments: vec![
                LinePathSegment::new(p(0, 0), p(5, 0), hyperlimit::PredicatePolicy::STRICT)
                    .expect("integer line endpoints are strictly orderable")
                    .into(),
                arc.into(),
                CubicBezier::new(p(10, 5), p(11, 6), p(14, 6), p(15, 5)).into(),
            ],
        }],
        vias: Vec::new(),
        zones: Vec::new(),
        keepouts: Vec::new(),
        rules: PcbDesignRules::default(),
    };
    (circuit, layout)
}

/// Check the semantic carriers before and after routing and JSON replay.
/// The fabrication manifest records both polyline projections. KiCad
/// retains the arc and reports the cubic loss, while LCEDA reports both.
#[test]
fn exact_mixed_line_arc_bezier_route_survives_native_workflow_boundaries() {
    let (circuit, layout) = fixture();
    assert!(layout.validate(&circuit).is_valid());

    let routing = RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    assert!(routing.omissions.is_empty());
    assert_eq!(routing.problem.existing.traces().len(), 1);
    assert_eq!(routing.problem.existing.arcs().len(), 1);
    assert_eq!(routing.problem.existing.beziers().len(), 1);
    let accepted =
        RoutingSolution::from_hyperpath(&routing.problem, &routing.problem.existing).unwrap();
    assert_eq!(accepted.routes.len(), 3);
    assert!(accepted.omissions.is_empty());
    let original = &layout.routes[0];
    for (route, segment) in accepted.routes.iter().zip(&original.segments) {
        assert_eq!(route.net, original.net);
        assert_eq!(route.layer, original.layer);
        assert_eq!(route.width, original.width);
        assert_eq!(route.segments.as_slice(), std::slice::from_ref(segment));
    }
    let replay =
        RoutingProblemReport::from_layout(&circuit, &accepted.replace_in(&layout)).unwrap();
    assert_eq!(replay.problem.existing, routing.problem.existing);

    let materialized = layout
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            MaterializationOptions {
                route_arc_chord_error: 0.001,
                route_bezier_chord_error: 0.05,
                ..MaterializationOptions::default()
            },
        )
        .unwrap();
    assert_eq!(materialized.copper_features.len(), 1);
    assert!(materialized.copper_layers[0].copper.is_some());
    assert!(materialized.projections.iter().any(|projection| matches!(
        projection,
        hypercircuit::MaterializationProjection::CircularRoutePolyline { source, chord_error }
            if source == "rf-bend" && chord_error == "0.001"
    )));
    assert!(materialized.projections.iter().any(|projection| matches!(
        projection,
        hypercircuit::MaterializationProjection::CubicBezierRoutePolyline { source, chord_error }
            if source == "rf-bend" && chord_error == "0.05"
    )));
    let fabrication = FabricationPackage::from_materialization(&layout, &materialized).unwrap();
    assert!(fabrication.verify_integrity().is_empty());
    assert_eq!(
        fabrication.manifest.geometry_projections,
        materialized.projections
    );

    let svg = layout
        .to_svg(&circuit, hypercircuit::PcbSvgOptions::default())
        .unwrap();
    assert!(svg.svg.contains(" A "));
    assert!(svg.svg.contains(" C "));
    assert!(svg.svg.contains("data-source=\"rf-bend\""));

    let document = SemanticDocument::new(circuit.clone(), None)
        .unwrap()
        .with_pcb(layout.clone())
        .unwrap();
    let json = document.to_json_pretty().unwrap();
    assert!(json.contains("\"kind\": \"circular-arc\""));
    assert!(json.contains("\"kind\": \"cubic-bezier\""));
    assert_eq!(SemanticDocument::from_json(&json).unwrap(), document);

    let kicad = layout
        .export_kicad(&circuit, KiCadExportOptions::default())
        .unwrap();
    assert_eq!(kicad.board.matches("(arc ").count(), 1);
    assert!(kicad.omissions.iter().any(|omission| matches!(
        omission,
        KiCadExportOmission::CubicRouteBezier { route, segment: 2 }
            if route == "rf-bend"
    )));
    assert!(kicad.board.contains("(arc "));
    let imported = KiCadImportReport::from_str(
        &kicad.board,
        KiCadImportOptions::new(
            CircuitId::new("curved-import").unwrap(),
            BoardId::new("curved-import").unwrap(),
            Real::one(),
        ),
    )
    .unwrap();
    assert_eq!(imported.layout.routes.len(), 2);
    assert!(imported.layout.routes.iter().any(|route| matches!(
        route.segments.as_slice(),
        [hypercircuit::PcbRouteSegment::CircularArc(_)]
    )));

    let lceda = LcedaProExportReport::from_design(
        &circuit,
        None,
        Some(&layout),
        LcedaProExportOptions::millimeters(),
    )
    .unwrap();
    assert!(lceda.omissions.iter().any(|omission| matches!(
        omission,
        LcedaExportOmission::CircularRouteArc { route, segment: 1 }
            if route == "rf-bend"
    )));
    assert!(lceda.omissions.iter().any(|omission| matches!(
        omission,
        LcedaExportOmission::CubicRouteBezier { route, segment: 2 }
            if route == "rf-bend"
    )));
}

/// Width equal to the diameter collapses the inner radius. Require a
/// diagnostic carrying the identity of the whole mixed route.
#[test]
fn route_width_must_be_smaller_than_an_arc_diameter() {
    let (circuit, mut layout) = fixture();
    layout.routes[0].width = Real::from(10);

    assert!(
        layout
            .validate(&circuit)
            .issues
            .iter()
            .any(|issue| matches!(
                issue,
                LayoutValidationIssue::InvalidRouteArcWidth(route) if route.as_str() == "rf-bend"
            ))
    );
}

/// Split a complete copper turn at the antipode. Both exact halves must
/// survive decimal export, KiCad import and native replay with the same
/// orientation, shared endpoint, net, width and layer.
#[test]
fn complete_turn_is_two_directed_copper_arcs() {
    for direction in [ArcDirection::Ccw, ArcDirection::Cw] {
        let (circuit, mut layout) = fixture();
        let center = p(6, 3);
        let start = p(9, 7);
        let opposite = p(3, -1);
        let arc = ExplicitCircularArc::new(
            center.clone(),
            Real::from(5),
            start.clone(),
            start.clone(),
            direction,
            hyperlimit::PredicatePolicy::STRICT,
        )
        .unwrap();
        layout.routes[0].segments = vec![arc.into()];
        let report = layout
            .export_kicad(&circuit, KiCadExportOptions::default())
            .unwrap();
        assert_eq!(report.board.matches("(arc ").count(), 2);
        let mids = match direction {
            ArcDirection::Ccw => ["2 6", "10 0"],
            ArcDirection::Cw => ["10 0", "2 6"],
        };
        for (location, expected) in [
            ("quarter", mids[0]),
            ("mid", "3 -1"),
            ("three_quarter", mids[1]),
        ] {
            for (axis, value) in ["x", "y"].into_iter().zip(expected.split_whitespace()) {
                let path = format!("route.rf-bend.segment[0].{location}.{axis}");
                let tokens: Vec<_> = report
                    .numeric_projections
                    .iter()
                    .filter(|row| row.field == path)
                    .map(|row| row.emitted.as_str())
                    .collect();
                assert_eq!(tokens, [value], "{path}");
            }
        }
        for ((from, to), mid) in [("9 7", "3 -1"), ("3 -1", "9 7")].into_iter().zip(mids) {
            assert!(
                report
                    .board
                    .contains(&format!("(arc (start {from}) (mid {mid}) (end {to})"))
            );
        }
        let imported = KiCadImportReport::from_str(
            &report.board,
            KiCadImportOptions::new(
                CircuitId::new("ring").unwrap(),
                BoardId::new("ring").unwrap(),
                Real::one(),
            ),
        )
        .unwrap();
        let document = SemanticDocument::new(imported.circuit, None)
            .unwrap()
            .with_pcb(imported.layout)
            .unwrap();
        let restored = SemanticDocument::from_json(&document.to_json_pretty().unwrap()).unwrap();
        let routes = &restored.pcb.as_ref().unwrap().routes;
        assert_eq!(routes.len(), 2);
        for (route, (from, to)) in routes
            .iter()
            .zip([(&start, &opposite), (&opposite, &start)])
        {
            assert_eq!(route.net, layout.routes[0].net);
            assert_eq!(route.layer, layout.routes[0].layer);
            assert_eq!(route.width, layout.routes[0].width);
            let [hypercircuit::PcbRouteSegment::CircularArc(half)] = route.segments.as_slice()
            else {
                panic!("missing half turn")
            };
            assert_eq!(half.start(), from);
            assert_eq!(half.end(), to);
            assert_eq!(half.center(), &center);
            assert_eq!(half.radius(), &Real::from(5));
            assert_eq!(half.direction(), direction);
            assert_eq!(
                half.facts().sweep_class,
                hyperpath::ExplicitArcSweepClass::HalfTurn
            );
            assert!(half.facts().has_certified_endpoints());
        }
    }
}

/// At tenths precision the two endpoints and midpoint all round to x=1.
/// Reusing the same exact route at hundredths preserves the directed bend.
#[test]
fn collinear_copper_projection_requires_more_digits() {
    let (circuit, mut layout) = fixture();
    let endpoint = |y: i64| {
        Point2::new(
            (Real::from(24) / Real::from(25)).unwrap(),
            (Real::from(y) / Real::from(25)).unwrap(),
        )
    };
    let arc = ExplicitCircularArc::new(
        p(0, 0),
        Real::one(),
        endpoint(-7),
        endpoint(7),
        ArcDirection::Ccw,
        hyperlimit::PredicatePolicy::STRICT,
    )
    .unwrap();
    layout.routes[0].segments = vec![arc.into()];
    let error = layout
        .export_kicad(&circuit, KiCadExportOptions { decimal_places: 1 })
        .unwrap_err();
    assert!(
        matches!(&error, hypercircuit::KiCadExportError::ProjectedArc {
        field, expected: ArcDirection::Ccw,
        orientation: hyperlimit::PredicateOutcome::Decided { value: hyperlimit::Sign::Zero, certainty, .. }
    } if field == "route.rf-bend.segment[0].mid" && hyperlimit::PredicatePolicy::STRICT.accepts(*certainty)),
        "{error:?}"
    );
    let report = layout
        .export_kicad(&circuit, KiCadExportOptions { decimal_places: 2 })
        .unwrap();
    assert!(
        report
            .board
            .contains("(arc (start 0.96 -0.28) (mid 1 0) (end 0.96 0.28)")
    );
}

/// Certified endpoints can lack a structural cross sign. The clockwise
/// bend stays in the first quadrant and the complementary turn crosses
/// the third. Verify SVG flags and the KiCad round trip at sufficient precision.
#[test]
fn chord_selects_the_sweep_without_a_cached_cross_sign() {
    for direction in [ArcDirection::Ccw, ArcDirection::Cw] {
        let (circuit, mut board) = fixture();
        let arc = arc::algebraic_bend(direction);
        assert!(arc.facts().has_certified_endpoints());
        assert_eq!(
            arc.facts().sweep_class,
            hyperpath::ExplicitArcSweepClass::Unknown
        );
        board.routes[0].segments = vec![arc.into()];
        let preview = board.to_svg(&circuit, Default::default()).unwrap();
        let flags = match direction {
            ArcDirection::Ccw => "1 1",
            ArcDirection::Cw => "0 0",
        };
        assert!(preview.svg.contains(&format!(" A 1 1 0 {flags} ")));
        let exported = board
            .export_kicad(&circuit, KiCadExportOptions { decimal_places: 16 })
            .unwrap();
        assert_eq!(exported.board.matches("(arc ").count(), 1);
        for axis in ["x", "y"] {
            let path = format!("route.rf-bend.segment[0].mid.{axis}");
            let token = &exported
                .numeric_projections
                .iter()
                .find(|r| r.field == path)
                .unwrap()
                .emitted;
            assert!(token.trim_start_matches('-').starts_with("0.70710"));
            assert_eq!(token.starts_with('-'), direction == ArcDirection::Ccw);
        }
        let imported = KiCadImportReport::from_str(
            &exported.board,
            KiCadImportOptions::new(
                CircuitId::new("near").unwrap(),
                BoardId::new("near").unwrap(),
                Real::one(),
            ),
        )
        .unwrap();
        assert_eq!(imported.layout.routes.len(), 1);
        let [hypercircuit::PcbRouteSegment::CircularArc(arc)] =
            imported.layout.routes[0].segments.as_slice()
        else {
            panic!("missing arc")
        };
        assert_eq!(arc.direction(), direction);
        assert_eq!(
            arc.facts().sweep_class,
            match direction {
                ArcDirection::Ccw => hyperpath::ExplicitArcSweepClass::GreaterThanHalfTurn,
                ArcDirection::Cw => hyperpath::ExplicitArcSweepClass::LessThanHalfTurn,
            }
        );
    }
}

/// Mixed strokes must identify the offending control before publishing copper.
/// Permitting approximate predicates does not permit failed scalar rounding.
#[test]
fn mixed_route_reports_the_unrepresentable_control() {
    use hypercircuit::{GeometryMaterializationError, MaterializationContext};
    let (circuit, mut layout) = fixture();
    layout.routes[0].segments[2] = CubicBezier::new(
        p(10, 5),
        Point2::new(Real::from(11), "1e400".parse().unwrap()),
        p(14, 6),
        p(15, 5),
    )
    .into();
    for context in [
        MaterializationContext::STRICT,
        MaterializationContext::APPROXIMATE_512,
    ] {
        let error = layout
            .materialize(&circuit, &context, MaterializationOptions::default())
            .unwrap_err();
        assert_eq!(
            error,
            GeometryMaterializationError::Projection {
                field: "rf-bend[2].control0.y".into(),
                source: hyperreal::Problem::OutOfRange,
            }
        );
    }
}

/// A straight cubic takes the projected stroke path. Its two twelve-edge
/// caps survive layer aggregation and the projection remains visible in CAM.
#[test]
fn stroke_caps_survive_layer_aggregation() {
    use hypercircuit::{MaterializationContext, MaterializationProjection};
    let (circuit, mut layout) = fixture();
    layout.routes[0].width = Real::from(2);
    layout.routes[0].segments = vec![CubicBezier::new(p(0, 0), p(1, 0), p(3, 0), p(4, 0)).into()];
    for context in [
        MaterializationContext::STRICT,
        MaterializationContext::APPROXIMATE_512,
    ] {
        let report = layout
            .materialize(&circuit, &context, MaterializationOptions::default())
            .unwrap();
        assert!(matches!(report.projections.as_slice(),
            [MaterializationProjection::CubicBezierRoutePolyline {source, ..}] if source == "rf-bend"));
        for region in [
            &report.copper_features[0].profile,
            report.copper_layers[0].copper.as_ref().unwrap(),
        ] {
            let paths = region.boundary_paths().unwrap();
            assert_eq!(paths.len(), 1);
            assert_eq!(paths[0].curves().len(), 26);
        }
        let package = FabricationPackage::from_materialization(&layout, &report).unwrap();
        assert_eq!(package.manifest.geometry_projections, report.projections);
        assert!(package.verify_integrity().is_empty());
        #[cfg(feature = "drc")]
        {
            let audit = package.audit_cam_round_trip();
            assert!(audit.is_release_clean(), "{:?}", audit.issues);
        }
    }
}
