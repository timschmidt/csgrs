//! Exercise curved board boundaries across exact layout, interchange and fabrication.

#![cfg(feature = "interchange")]

#[cfg(feature = "drc")]
use hypercircuit::Design;
use hypercircuit::{
    AdapterKind, BoardContour, BoardContourSegment, BoardId, BoardOutline, Circuit, CircuitId,
    KiCadExportOmission, KiCadExportOptions, KiCadImportError, KiCadImportOptions,
    KiCadImportReport, NegotiatedRoutePolicy, NegotiatedRouteStatus, PcbDesignRules, PcbLayout,
    PcbStackup, PlacementSolvePolicy, Real, SemanticDocument, StackupLayer, StackupLayerKind,
    TransientPolicy,
};
#[cfg(feature = "geometry")]
use hypercircuit::{
    FabricationExportOptions, FabricationFileKind, FabricationPackage, MaterializationOptions,
    MaterializationProjection,
};
use hypercurve::{Classification, RegionPointLocation};
use hyperlattice::Point2;
use hyperlimit::PredicatePolicy;
use hyperpath::{ArcDirection, CubicBezier, ExplicitCircularArc, LinePathSegment, TraceLayer};

#[cfg(feature = "lceda")]
use hypercircuit::{LcedaExportOmission, LcedaProExportOptions, LcedaProExportReport};

/// Make an exact integer coordinate in board units.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Supply an empty static circuit for the layout and export adapters.
fn circuit() -> Circuit {
    Circuit::new(
        CircuitId::new("curved-outline").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
}

/// Close three straight edges with an upper semicircle of radius five.
fn exterior() -> BoardContour {
    BoardContour::from_segments(vec![
        LinePathSegment::new(p(0, 0), p(10, 0), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
        LinePathSegment::new(p(10, 0), p(10, 10), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
        ExplicitCircularArc::new(
            p(5, 10),
            Real::from(5),
            p(10, 10),
            p(0, 10),
            ArcDirection::Ccw,
            hyperlimit::PredicatePolicy::STRICT,
        )
        .unwrap()
        .into(),
        LinePathSegment::new(p(0, 10), p(0, 0), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
    ])
}

/// Build a hole whose upper boundary is a cubic Bézier span.
fn cubic_cutout() -> BoardContour {
    BoardContour::from_segments(vec![
        LinePathSegment::new(p(2, 2), p(4, 2), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
        LinePathSegment::new(p(4, 2), p(4, 4), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
        CubicBezier::new(p(4, 4), p(4, 5), p(2, 5), p(2, 4)).into(),
        LinePathSegment::new(p(2, 4), p(2, 2), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
    ])
}

/// Build the larger cubic-topped exterior for independent CAM projection evidence.
#[cfg(feature = "geometry")]
fn cubic_exterior() -> BoardContour {
    BoardContour::from_segments(vec![
        LinePathSegment::new(p(0, 0), p(10, 0), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
        LinePathSegment::new(p(10, 0), p(10, 10), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
        CubicBezier::new(p(10, 10), p(10, 12), p(0, 12), p(0, 10)).into(),
        LinePathSegment::new(p(0, 10), p(0, 0), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
    ])
}

/// Place the curved outline and optional cubic hole on an otherwise empty single-layer board.
fn layout(with_cubic_cutout: bool) -> PcbLayout {
    PcbLayout {
        id: BoardId::new("curved-outline").unwrap(),
        outline: BoardOutline {
            exterior: exterior(),
            cutouts: with_cubic_cutout.then(cubic_cutout).into_iter().collect(),
        },
        stackup: PcbStackup {
            layers: vec![StackupLayer {
                name: "F.Cu".into(),
                kind: StackupLayerKind::Conductor(TraceLayer(0)),
                thickness: Real::one(),
                material: Some("copper".into()),
            }],
        },
        land_patterns: Vec::new(),
        placements: Vec::new(),
        placement_constraints: Vec::new(),
        routes: Vec::new(),
        vias: Vec::new(),
        zones: Vec::new(),
        keepouts: Vec::new(),
        rules: PcbDesignRules::default(),
    }
}

/// Check native round-trip, SVG commands, KiCad support and board membership used by the placement and route consumers.
#[test]
fn mixed_curve_board_contours_round_trip_and_render_without_chord_loss() {
    let circuit = circuit();
    let layout = layout(true);
    assert!(layout.validate(&circuit).is_valid());

    let document = SemanticDocument::new(circuit.clone(), None)
        .unwrap()
        .with_pcb(layout.clone())
        .unwrap();
    let json = document.to_json_pretty().unwrap();
    assert!(json.contains("\"circular-arc\""));
    assert!(json.contains("\"cubic-bezier\""));
    assert_eq!(SemanticDocument::from_json(&json).unwrap(), document);

    let svg = layout.to_svg(&circuit, Default::default()).unwrap();
    assert!(svg.svg.contains(" A 5 5 "));
    assert!(svg.svg.contains(" C "));

    let kicad = layout
        .export_kicad(&circuit, KiCadExportOptions::default())
        .unwrap();
    assert!(kicad.board.contains("(gr_arc "));
    assert!(
        kicad
            .omissions
            .contains(&KiCadExportOmission::CubicBoardContourBezier {
                contour: "cutout[0]".into(),
                segment: 2,
            })
    );
    let imported = KiCadImportReport::from_str(
        &kicad.board,
        KiCadImportOptions::new(
            CircuitId::new("curved-import").unwrap(),
            BoardId::new("curved-import").unwrap(),
            Real::one(),
        ),
    )
    .unwrap();
    assert!(
        imported
            .layout
            .outline
            .exterior
            .segments()
            .iter()
            .any(|segment| matches!(segment, BoardContourSegment::CircularArc(_)))
    );

    let placement = layout.solve_placement(&circuit, &PlacementSolvePolicy::default());
    assert!(placement.issues.is_empty(), "{:?}", placement.issues);
    let boundary = layout
        .outline
        .boundary_geometry(PredicatePolicy::STRICT)
        .certified()
        .unwrap()
        .unwrap();
    assert_eq!(
        boundary
            .classify_point(&p(3, 3), PredicatePolicy::STRICT)
            .certified()
            .unwrap()
            .unwrap(),
        Classification::Decided(RegionPointLocation::Outside)
    );
    assert_eq!(
        boundary
            .contains_axis_aligned_box(&p(5, 5), &p(7, 7), PredicatePolicy::STRICT)
            .certified()
            .unwrap()
            .unwrap(),
        Classification::Decided(true)
    );
    assert_eq!(
        boundary
            .contains_axis_aligned_box(&p(1, 1), &p(3, 3), PredicatePolicy::STRICT)
            .certified()
            .unwrap()
            .unwrap(),
        Classification::Decided(false)
    );
    let mut arc_layout = layout.clone();
    arc_layout.outline.cutouts.clear();
    let arc_boundary = arc_layout
        .outline
        .boundary_geometry(PredicatePolicy::STRICT)
        .certified()
        .unwrap()
        .unwrap();
    let disc = arc_boundary
        .contains_disc(&p(5, 5), Real::one(), PredicatePolicy::STRICT)
        .certified()
        .unwrap()
        .unwrap();
    assert_eq!(disc, Classification::Decided(true), "{disc:?}");
    assert_eq!(
        arc_boundary
            .contains_disc(&p(5, 14), Real::from(2), PredicatePolicy::STRICT)
            .certified()
            .unwrap()
            .unwrap(),
        Classification::Decided(false)
    );
    assert_eq!(
        arc_boundary
            .contains_segment(&p(2, 2), &p(8, 2), Real::one(), PredicatePolicy::STRICT)
            .certified()
            .unwrap()
            .unwrap(),
        Classification::Decided(true)
    );
    assert_eq!(
        boundary
            .contains_disc(&p(6, 6), Real::one(), PredicatePolicy::STRICT)
            .certified()
            .unwrap()
            .unwrap(),
        Classification::Decided(true)
    );
    assert_eq!(
        layout
            .negotiated_autoroute(&circuit, NegotiatedRoutePolicy::default())
            .unwrap()
            .status,
        NegotiatedRouteStatus::Complete
    );
}

/// Require structural validation to report a broken join in the authored outline.
#[test]
fn disconnected_mixed_contours_fail_structural_validation() {
    let circuit = circuit();
    let mut layout = layout(false);
    layout.outline.exterior = BoardContour::from_segments(vec![
        LinePathSegment::new(p(0, 0), p(10, 0), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
        LinePathSegment::new(p(10, 1), p(0, 10), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
        LinePathSegment::new(p(0, 10), p(0, 0), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
    ]);
    assert!(
        layout
            .validate(&circuit)
            .issues
            .contains(&hypercircuit::LayoutValidationIssue::InvalidBoardContour)
    );
    assert!(matches!(
        SemanticDocument::new(circuit, None)
            .unwrap()
            .with_pcb(layout),
        Err(hypercircuit::SemanticInterchangeError::InvalidPcb { .. })
    ));
}

/// Check the exact arc in materialized geometry and the Gerber circular interpolation commands.
#[cfg(feature = "geometry")]
#[test]
fn arc_board_profile_materializes_exactly_and_emits_cam_arcs() {
    let circuit = circuit();
    let layout = layout(false);
    let materialized = layout
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            MaterializationOptions::default(),
        )
        .unwrap();
    assert!(!materialized.substrate.is_empty());

    #[cfg(feature = "drc")]
    {
        let handoff = hypercircuit::HyperDrcHandoff::from_materialization(&layout, &materialized);
        assert!(
            !handoff
                .board
                .board_outline
                .as_ref()
                .unwrap()
                .try_is_empty()
                .unwrap()
        );
        let readiness = handoff
            .run_readiness(&hypercircuit::DrcReadinessPolicy::default())
            .unwrap();
        assert!(readiness.is_release_clean(), "{:?}", readiness.violations);

        let legend = hyperdrc::PcbRegion::new(
            csgrs::curve::polygon_points(
                &[
                    hypercurve::Point2::new(Real::from(5), Real::from(12)),
                    hypercurve::Point2::new(Real::from(6), Real::from(12)),
                    hypercurve::Point2::new(Real::from(6), Real::from(13)),
                    hypercurve::Point2::new(Real::from(5), Real::from(13)),
                ],
                csgrs::GeometryContext::STRICT,
            )
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid planar fixture"),
            None,
        );
        assert!(
            hyperdrc::checks::silkscreen_board_edge_clearance(
                "legend",
                &legend,
                "board-outline",
                handoff.board.board_outline.as_ref().unwrap(),
                &hyperdrc::scalar::scalar("0.25"),
                &hyperdrc::scalar::scalar("1.0e-9"),
            )
            .is_empty()
        );
    }

    let package = FabricationPackage::from_materialization(&layout, &materialized).unwrap();
    let job = package
        .files
        .iter()
        .find(|file| file.kind == FabricationFileKind::GerberJob)
        .unwrap();
    let value: serde_json::Value = serde_json::from_slice(&job.bytes).unwrap();
    assert!(value["GeneralSpecs"].get("Size").is_none());
    assert!(value["GeneralSpecs"]["BoardThickness"].as_f64().unwrap() > 0.0);
    let profile = package
        .files
        .iter()
        .find(|file| {
            file.kind == FabricationFileKind::GerberX2 && file.name.ends_with("-Profile.gbr")
        })
        .unwrap();
    let profile = std::str::from_utf8(&profile.bytes).unwrap();
    assert!(profile.contains("G75*"));
    assert!(profile.contains("G03*"));

    #[cfg(feature = "drc")]
    {
        let audit = package.audit_cam_round_trip();
        assert!(audit.is_release_clean(), "{:?}", audit.issues);
    }
}

/// Require an explicit positive finite chord tolerance and per-contour projection evidence in CAM output.
#[cfg(feature = "geometry")]
#[test]
fn cubic_board_profile_requires_an_explicit_cam_projection_policy() {
    let circuit = circuit();
    let layout = layout(true);
    let materialized = layout
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            MaterializationOptions::default(),
        )
        .unwrap();
    let error = FabricationPackage::from_materialization(&layout, &materialized).unwrap_err();
    assert!(
        error
            .to_string()
            .contains("explicit fabrication projection policy")
    );

    let mut projected_layout = layout;
    projected_layout.outline.exterior = cubic_exterior();
    let materialized = projected_layout
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            MaterializationOptions::default(),
        )
        .unwrap();
    for chord_error in [0.0, f64::NAN] {
        let error = FabricationPackage::from_materialization_with_options(
            &projected_layout,
            &materialized,
            FabricationExportOptions::millimeters().with_cubic_contour_chord_error(chord_error),
        )
        .unwrap_err();
        assert!(error.to_string().contains("finite positive chord error"));
    }
    let package = FabricationPackage::from_materialization_with_options(
        &projected_layout,
        &materialized,
        FabricationExportOptions::millimeters().with_cubic_contour_chord_error(0.01),
    )
    .unwrap();
    let evidence = package
        .manifest
        .geometry_projections
        .iter()
        .filter_map(|projection| match projection {
            MaterializationProjection::CubicBezierBoardContourPolyline {
                source,
                segment,
                chord_error,
                generated_segments,
            } => Some((source, segment, chord_error, generated_segments)),
            _ => None,
        })
        .collect::<Vec<_>>();
    assert_eq!(evidence.len(), 2);
    assert!(
        evidence
            .iter()
            .any(|(source, segment, chord_error, generated)| {
                source.as_str() == "board.exterior"
                    && **segment == 2
                    && chord_error.as_str() == "0.01"
                    && **generated > 1
            })
    );
    assert!(
        evidence
            .iter()
            .any(|(source, segment, chord_error, generated)| {
                source.as_str() == "board.cutout[0]"
                    && **segment == 2
                    && chord_error.as_str() == "0.01"
                    && **generated > 1
            })
    );
    let profile = package
        .files
        .iter()
        .find(|file| {
            file.kind == FabricationFileKind::GerberX2 && file.name.ends_with("-Profile.gbr")
        })
        .unwrap();
    let profile = std::str::from_utf8(&profile.bytes).unwrap();
    assert!(profile.matches("G01*X").count() > 8);

    #[cfg(feature = "drc")]
    {
        let audit = package.audit_cam_round_trip();
        assert!(audit.is_release_clean(), "{:?}", audit.issues);

        let checked =
            Design::from_layout(CircuitId::new("curved-release").unwrap(), projected_layout)
                .finish()
                .unwrap();
        let release = checked
            .release_report(hypercircuit::ReleaseOptions {
                fabrication: FabricationExportOptions::millimeters()
                    .with_cubic_contour_chord_error(0.01),
                ..hypercircuit::ReleaseOptions::default()
            })
            .unwrap();
        assert_eq!(
            release
                .fabrication
                .manifest
                .geometry_projections
                .iter()
                .filter(|projection| matches!(
                    projection,
                    MaterializationProjection::CubicBezierBoardContourPolyline { .. }
                ))
                .count(),
            2
        );
        assert!(release.cam_round_trip.is_release_clean());
    }
}

/// Check that the LCEDA export identifies each curved segment replaced by a chord.
#[cfg(feature = "lceda")]
#[test]
fn lceda_curved_contour_chords_are_explicitly_audited() {
    let circuit = circuit();
    let layout = layout(true);
    let report = LcedaProExportReport::from_design(
        &circuit,
        None,
        Some(&layout),
        LcedaProExportOptions::millimeters(),
    )
    .unwrap();
    assert!(report.omissions.iter().any(|omission| matches!(
        omission,
        LcedaExportOmission::CurvedBoardContourChord { contour, segment: 2 }
            if contour == "board.exterior"
    )));
    assert!(report.omissions.iter().any(|omission| matches!(
        omission,
        LcedaExportOmission::CurvedBoardContourChord { contour, segment: 2 }
            if contour == "board.cutout[0]"
    )));
}

/// Import a rectangular board with a known straight route and optional extra board items.
fn rectangular_board(extra: &str) -> Result<KiCadImportReport, hypercircuit::KiCadImportError> {
    // Minimized from hyperdrc's rule-export.kicad_pcb, retaining its outline and routed net.
    let body = r#"(kicad_pcb (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
        (net 1 "probe") (segment (start 10 10) (end 20 10) (width 0.1) (layer "F.Cu") (net 1))
        (gr_rect (start 0 0) (end 30 20) (stroke (width 0.05) (type default)) (fill none) (layer "Edge.Cuts"))"#;
    import_board(&format!("{body}{extra})"))
}

/// Read board coordinates exactly, supplying the conductor thickness absent from KiCad.
fn import_board(board: &str) -> Result<KiCadImportReport, hypercircuit::KiCadImportError> {
    KiCadImportReport::from_str(
        board,
        KiCadImportOptions::new(
            CircuitId::new("rect-import").unwrap(),
            BoardId::new("rect-import").unwrap(),
            Real::one(),
        ),
    )
}

/// Check every directed edge including closure, allowing the starting corner to rotate.
fn assert_corner_cycle(contour: &BoardContour, expected: [Point2; 4]) {
    assert!(contour.is_valid());
    let corners = contour.linear_vertices().unwrap();
    assert_eq!(corners.len(), expected.len());
    let start = corners
        .iter()
        .position(|point| point == &expected[0])
        .unwrap();
    for (index, point) in expected.iter().enumerate() {
        assert_eq!(&corners[(start + index) % corners.len()], point);
    }
}

/// Retain a native rectangular perimeter through route-width editing and KiCad replay.
#[test]
fn rectangular_outline_survives_edit_and_export() {
    let mut imported = rectangular_board("").unwrap();
    let corners = [p(0, 0), p(30, 0), p(30, 20), p(0, 20)];
    assert_corner_cycle(&imported.layout.outline.exterior, corners.clone());
    assert!(imported.layout.outline.cutouts.is_empty());
    assert_eq!(imported.layout.routes.len(), 1);
    let width = (Real::one() / Real::from(4)).unwrap();
    imported.layout.routes[0].width = width.clone();
    let export = imported
        .layout
        .export_kicad(&imported.circuit, KiCadExportOptions::default())
        .unwrap();
    let replay = import_board(&export.board).unwrap();
    assert_corner_cycle(&replay.layout.outline.exterior, corners);
    assert!(replay.layout.outline.cutouts.is_empty());
    assert_eq!(replay.layout.routes, imported.layout.routes);
}

/// KiCad stores the rear reflection in the local corners. A positive quarter turn maps (x, y) to (y, -x).
#[test]
fn rear_footprint_rectangle_becomes_a_placed_cutout() {
    let imported = rectangular_board(
        r#"(footprint "hole" (layer "B.Cu") (at 12 12 90)
        (property "Reference" "H1")
        (fp_rect (start 1 1) (end 3 2) (layer "Edge.Cuts")))"#,
    )
    .unwrap();
    assert_corner_cycle(
        &imported.layout.outline.exterior,
        [p(0, 0), p(30, 0), p(30, 20), p(0, 20)],
    );
    assert_eq!(imported.layout.outline.cutouts.len(), 1);
    assert_corner_cycle(
        &imported.layout.outline.cutouts[0],
        [p(13, 11), p(13, 9), p(14, 9), p(14, 11)],
    );
}

/// A valid perimeter cannot hide a collapsed or unrecognized rectangular hole.
#[test]
fn invalid_rectangle_fails_even_with_a_valid_perimeter() {
    #[cfg(feature = "dispatch-trace")]
    let _recording = {
        hyperreal::dispatch_trace::reset();
        hyperreal::dispatch_trace::recording_scope()
    };
    assert!(matches!(
        rectangular_board(r#"(gr_rect (start 1 1) (end 1 2) (layer "Edge.Cuts"))"#),
        Err(KiCadImportError::DegenerateBoardRectangle(_))
    ));
    assert!(
        matches!(rectangular_board(r#"(gr_rect (start 1 1) (end 2 2) (radius 1) (layer "Edge.Cuts"))"#), Err(KiCadImportError::UnsupportedRectangleAttribute { attribute, .. }) if attribute == "radius")
    );
    for fields in [
        "(end 2 2)",
        "(start 1 1)",
        "(start 1) (end 2 2)",
        "(start 1 1) (end 2)",
        "(start 1 1 1) (end 2 2)",
        "(start 1 1) (end 2 2 3)",
        "(start 1 1) (start 2 2) (end 3 3)",
        "(start 1 1) (end 2 2) (end 3 3)",
    ] {
        let error =
            rectangular_board(&format!("(gr_rect {fields} (layer \"Edge.Cuts\"))")).unwrap_err();
        assert!(
            matches!(error, hypercircuit::KiCadImportError::Parse(ref message) if message.contains("rectangle")),
            "{error}"
        );
    }
    #[cfg(feature = "dispatch-trace")]
    {
        // Only the collapsed hole adds coordinates beyond the ten perimeters.
        let trace = hyperreal::dispatch_trace::snapshot_trace();
        assert_eq!(trace.path_count("rational", "parse", "integer"), 44);
        assert_eq!(
            trace.path_count("real", "certified_sign_until", "structural-facts"),
            10
        );
        assert_eq!(trace.correlation_summary().approximation_events, 0);
    }
}

/// No valid outer loop may conceal a broken chain, a collapsed edge or an ambiguous junction.
#[test]
fn malformed_edge_cuts_fail_beside_a_valid_perimeter() {
    use KiCadImportError::{BranchedBoardContour, DegenerateBoardContour, OpenBoardContour};
    let cases = [
        (
            r#"(gr_line (start 5 5) (end 7 5) (stroke (width 0.1) (type default)) (layer "Edge.Cuts"))"#,
            OpenBoardContour("outline[5]".into()),
        ),
        (
            r#"(gr_line (start 5 5) (end 7 5) (layer "Edge.Cuts"))
           (gr_arc (start 7 7) (mid 8 6) (end 7 5) (layer "Edge.Cuts"))"#,
            OpenBoardContour("outline[5]".into()),
        ),
        (
            r#"(footprint "hole" (at 12 12 90) (layer "B.Cu")
           (fp_line (start 1 1) (end 2 1) (layer "Edge.Cuts")))"#,
            OpenBoardContour("footprint[0].outline[4]".into()),
        ),
        (
            r#"(gr_line (start 5 5) (end 5 5) (layer "Edge.Cuts"))"#,
            DegenerateBoardContour("outline[5]".into()),
        ),
        (
            r#"(gr_arc (start 5 5) (mid 6 5) (end 7 5) (layer "Edge.Cuts"))"#,
            DegenerateBoardContour("outline[5]".into()),
        ),
        (
            r#"(gr_line (start 5 5) (end 7 5) (layer "Edge.Cuts"))
           (gr_line (start 5 5) (end 7 5) (layer "Edge.Cuts"))"#,
            DegenerateBoardContour("outline[5]".into()),
        ),
        (
            r#"(gr_arc (start 5 5) (mid 6 6) (end 7 5) (layer "Edge.Cuts"))
           (gr_line (start 5 5) (end 7 5) (layer "Edge.Cuts"))
           (gr_arc (start 5 5) (mid 4 4) (end 3 5) (layer "Edge.Cuts"))
           (gr_line (start 5 5) (end 3 5) (layer "Edge.Cuts"))"#,
            BranchedBoardContour("outline[7]".into()),
        ),
    ];
    for (extra, expected) in cases {
        assert_eq!(rectangular_board(extra).unwrap_err(), expected, "{extra}");
    }
}

/// The anchor polygon of two semicircles has zero area. Its enclosed disc contains the square.
#[test]
fn curved_perimeter_encloses_polygon_even_when_its_anchors_are_collinear() {
    let board = import_board(
        r#"(kicad_pcb (layers (0 "F.Cu" signal))
        (gr_rect (start 4 4) (end 6 6) (layer "Edge.Cuts"))
        (gr_arc (start 5 0) (mid 0 5) (end 5 10) (layer "Edge.Cuts"))
        (gr_arc (start 5 0) (mid 10 5) (end 5 10) (layer "Edge.Cuts")))"#,
    )
    .unwrap();
    let outline = board.layout.outline;
    assert!(outline.exterior.is_curved());
    assert_eq!(outline.exterior.segments().len(), 2);
    assert!(outline.exterior.is_valid());
    for segment in outline.exterior.segments() {
        let BoardContourSegment::CircularArc(arc) = segment else {
            panic!("expected a semicircle")
        };
        assert_eq!(arc.center(), &p(5, 5));
        assert_eq!(arc.radius(), &Real::from(5));
        assert_eq!(arc.direction(), ArcDirection::Ccw);
    }
    assert_eq!(outline.cutouts.len(), 1);
    assert_corner_cycle(&outline.cutouts[0], [p(4, 4), p(6, 4), p(6, 6), p(4, 6)]);
}

/// Empty identifiers from file contents must reach the caller as parse failures.
#[test]
fn empty_footprint_identifiers_are_errors() {
    for extra in [
        r#"(footprint "" (at 1 1))"#,
        r#"(footprint "hole" (at 1 1) (property "Reference" ""))"#,
    ] {
        assert!(
            matches!(rectangular_board(extra), Err(KiCadImportError::Parse(message)) if message.contains("footprint[0]")),
            "{extra}"
        );
    }
}

/// A circle extending beyond the board matters only where the selected sweep reaches it.
#[test]
fn a_short_arc_cutout_does_not_use_the_entire_circle_bounds() {
    let report = rectangular_board(
        r#"
        (gr_line (start 7 6) (end 7 14) (layer "Edge.Cuts"))
        (gr_arc (start 7 6) (mid 8 10) (end 7 14) (layer "Edge.Cuts"))"#,
    )
    .unwrap();
    assert!(!report.layout.outline.exterior.is_curved());
    assert_eq!(report.layout.outline.cutouts.len(), 1);
    assert!(report.layout.outline.cutouts[0].is_curved());
}

#[path = "support/symbolic.rs"]
mod symbolic;

/// Preserve both the strict refusal and the owning validator's diagnostic on bad thicknesses.
#[test]
fn conductor_thickness_errors_keep_their_evidence() {
    use hypercircuit::LayoutValidationIssue;
    let options = |value| {
        KiCadImportOptions::new(
            CircuitId::new("thickness").unwrap(),
            BoardId::new("thickness").unwrap(),
            value,
        )
    };
    let z = symbolic::symbolic_zero();
    let hyperlimit::PredicateOutcome::Unknown { needed, stage } =
        hyperlimit::classify_real_sign(&z, PredicatePolicy::STRICT)
    else {
        panic!("expected an unresolved sign")
    };
    assert_eq!(
        KiCadImportReport::from_str("", options(z)).unwrap_err(),
        KiCadImportError::UndecidedConductorThickness { needed, stage }
    );
    for invalid in [Real::zero(), Real::from(-1)] {
        assert_eq!(
            KiCadImportReport::from_str("", options(invalid)).unwrap_err(),
            KiCadImportError::InvalidConductorThickness
        );
    }
    assert_eq!(
        rectangular_board(r#"(setup (stackup (layer "F.Cu" (type "copper") (thickness 0))))"#)
            .unwrap_err(),
        KiCadImportError::InvalidImportedDesign {
            circuit_issues: vec![],
            layout_issues: vec![LayoutValidationIssue::NonPositiveLayerThickness(
                "F.Cu".into()
            )],
        }
    );
}

/// Approximate endpoint admission may construct a candidate. Decimal output
/// must not silently replace its qualified incidence with an ordinary arc.
#[test]
fn qualified_edge_cannot_lose_its_incidence_receipts() {
    let start = p(5, 0);
    let end = Point2::new(symbolic::symbolic_zero(), Real::from(5));
    let arc = ExplicitCircularArc::new(
        p(0, 0),
        Real::from(5),
        start.clone(),
        end.clone(),
        ArcDirection::Ccw,
        PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();
    let facts = arc.facts();
    assert!(!facts.has_certified_endpoints());
    let expected = hyperpath::ArcMidpointError::Uncertified(Box::new([
        facts.start_incidence,
        facts.end_incidence,
        facts.chord_order,
    ]));
    let mut board = layout(false);
    board.outline.exterior = BoardContour::from_segments(vec![
        arc.into(),
        LinePathSegment::new(end, start, PredicatePolicy::STRICT)
            .unwrap()
            .into(),
    ]);
    assert!(board.validate(&circuit()).is_valid());
    let error = board
        .export_kicad(&circuit(), KiCadExportOptions::default())
        .unwrap_err();
    assert_eq!(
        std::error::Error::source(&error)
            .unwrap()
            .downcast_ref::<hyperpath::ArcMidpointError>(),
        Some(&expected)
    );
    assert_eq!(
        error,
        hypercircuit::KiCadExportError::ArcMidpoint {
            field: "outline[0].mid".into(),
            source: expected
        }
    );
    assert!(error.to_string().contains("uncertified"), "{error:?}");
}

/// Rounding the translated unit arc to tenths gives (0.9, 0.6),
/// (0.6, 0.8), (0.4, 1). Their determinant is -0.02 despite the
/// positive exact turn. A nonzero determinant alone is insufficient.
#[test]
fn reversed_edge_projection_requires_more_digits() {
    let shift = (Real::one() / Real::from(20)).unwrap();
    let point = |x: i64, y: i64| {
        Point2::new(
            shift.clone() + (Real::from(x) / Real::from(185)).unwrap(),
            (Real::from(y) / Real::from(185)).unwrap(),
        )
    };
    let start = point(153, 104);
    let end = point(57, 176);
    let arc = ExplicitCircularArc::new(
        Point2::new(shift, Real::zero()),
        Real::one(),
        start.clone(),
        end.clone(),
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let mut board = layout(false);
    board.outline.exterior = BoardContour::from_segments(vec![
        arc.into(),
        LinePathSegment::new(end, start, PredicatePolicy::STRICT)
            .unwrap()
            .into(),
    ]);
    assert!(board.validate(&circuit()).is_valid());
    let error = board
        .export_kicad(&circuit(), KiCadExportOptions { decimal_places: 1 })
        .unwrap_err();
    assert!(
        matches!(&error, hypercircuit::KiCadExportError::ProjectedArc {
        field, expected: ArcDirection::Ccw,
        orientation: hyperlimit::PredicateOutcome::Decided { value: hyperlimit::Sign::Negative, certainty, .. }
    } if field == "outline[0].mid" && hyperlimit::PredicatePolicy::STRICT.accepts(*certainty)),
        "{error:?}"
    );
    let output = board
        .export_kicad(&circuit(), KiCadExportOptions { decimal_places: 3 })
        .unwrap();
    assert!(
        output
            .board
            .contains("(gr_arc (start 0.877 0.562) (mid 0.65 0.8) (end 0.358 0.951)")
    );
}

/// At the half-step tie the first two vertices of this valid board
/// project to the origin. Inches give enough grid separation to export.
#[cfg(feature = "geometry")]
#[test]
fn profile_grid_rejects_a_collapsed_line_after_unit_conversion() {
    use hypercircuit::{FabricationLengthUnit, FabricationPackageError, MaterializationContext};
    let mut layout = layout(false);
    layout.outline.exterior = BoardContour::polygon(vec![
        p(0, 0),
        Point2::new("5e-7".parse().unwrap(), Real::zero()),
        p(1, 1),
        p(0, 1),
    ])
    .unwrap();
    let materialized = layout
        .materialize(
            &circuit(),
            &MaterializationContext::STRICT,
            MaterializationOptions::default(),
        )
        .unwrap();
    let converted = FabricationPackage::from_materialization_with_options(
        &layout,
        &materialized,
        FabricationExportOptions {
            source_length_unit: FabricationLengthUnit::Inch,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(converted.verify_integrity().is_empty());
    let profile = converted
        .files
        .iter()
        .find(|file| file.name.ends_with("-Profile.gbr"))
        .unwrap();
    // 5e-7 inches is 12.7 grid steps.
    assert!(
        std::str::from_utf8(&profile.bytes)
            .unwrap()
            .contains("G01*X0000000013Y0000000000D01*")
    );
    #[cfg(feature = "drc")]
    {
        let audit = converted.audit_cam_round_trip();
        assert!(audit.is_release_clean(), "{:?}", audit.issues);
    }
    let error = FabricationPackage::from_materialization(&layout, &materialized).unwrap_err();
    assert!(
        matches!(error,FabricationPackageError::InvalidDimension(detail)
        if detail.contains("board.exterior[0]") && detail.contains("line"))
    );
}

/// An admitted exact sector still needs a representable circular command.
/// Changing the selected length unit changes the projected lattice.
#[cfg(feature = "geometry")]
#[test]
fn profile_grid_checks_the_encoded_circle_after_scaling() {
    let mut layout = layout(false);
    let circuit = circuit();
    let point = |x: &str, y: &str| Point2::new(x.parse().unwrap(), y.parse().unwrap());
    let center = p(0, 0);
    let start = point("1.000001", "0");
    let end = point("0.6000006", "0.8000008");
    layout.outline.exterior = BoardContour::from_segments(vec![
        LinePathSegment::new(center.clone(), start.clone(), PredicatePolicy::STRICT)
            .unwrap()
            .into(),
        ExplicitCircularArc::new(
            center.clone(),
            "1.000001".parse().unwrap(),
            start,
            end.clone(),
            ArcDirection::Ccw,
            PredicatePolicy::STRICT,
        )
        .unwrap()
        .into(),
        LinePathSegment::new(end, center, PredicatePolicy::STRICT)
            .unwrap()
            .into(),
    ]);
    let materialized = layout
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            MaterializationOptions::default(),
        )
        .unwrap();
    let result = FabricationPackage::from_materialization(&layout, &materialized);
    assert!(matches!(
        result.unwrap_err(),
        hypercircuit::FabricationPackageError::ArcRadiusMismatch {
            field, squared_delta: 800001
        } if &*field == "board.exterior[1]"
    ));
    let converted = FabricationPackage::from_materialization_with_options(
        &layout,
        &materialized,
        FabricationExportOptions {
            source_length_unit: hypercircuit::FabricationLengthUnit::Inch,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(converted.verify_integrity().is_empty());
    let profile = converted
        .files
        .iter()
        .find(|file| file.name.ends_with("-Profile.gbr"))
        .unwrap();
    // The encoded endpoint is exactly (3/5,4/5) times the grid radius.
    assert!(
        std::str::from_utf8(&profile.bytes)
            .unwrap()
            .contains("G03*X0015240015Y0020320020I-0025400025J0000000000D01*")
    );
    #[cfg(feature = "drc")]
    {
        let audit = converted.audit_cam_round_trip();
        assert!(audit.is_release_clean(), "{:?}", audit.issues);
    }
}
