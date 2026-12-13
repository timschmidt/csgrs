//! Stitching grid admission, exact clearance, serialized evidence and downstream fabrication.

#![cfg(all(
    feature = "geometry",
    feature = "interchange",
    feature = "lceda",
    feature = "drc"
))]

#[path = "support/symbolic.rs"]
mod symbolic;
use symbolic::symbolic_zero;

use hypercircuit::{
    AdapterKind, BoardContour, BoardId, BoardOutline, Circuit, CircuitId, CopperZone,
    CopperZoneIslandPolicy, CopperZoneStitchingPolicy, FabricationPackage, KeepoutId, KeepoutScope,
    LcedaProExportOptions, LcedaProExportReport, MaterializationOptions, Net, NetId,
    PcbDesignRules, PcbKeepout, PcbLayout, PcbStackup, PcbVia, Plating, Real, SemanticDocument,
    StackupLayer, StackupLayerKind, TransientPolicy, ViaId, ViaMaskIntent, ZoneId,
};
use hyperlattice::Point2;
use hyperpath::{ArcDirection, ExplicitCircularArc, LinePathSegment, TraceLayer};

/// Make an exact integer point in board units.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Define a two-layer ground zone with nine grid sites, one via keepout and one previously occupied site.
fn fixture(maximum_vias: usize) -> (Circuit, PcbLayout) {
    let ground = NetId::new("GND").unwrap();
    let circuit = Circuit::new(
        CircuitId::new("stitching").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: ground.clone(),
        is_ground: true,
    });
    let front = TraceLayer(0);
    let back = TraceLayer(1);
    let layout = PcbLayout {
        id: BoardId::new("stitching").unwrap(),
        outline: BoardOutline {
            exterior: vec![p(0, 0), p(20, 0), p(20, 20), p(0, 20)]
                .try_into()
                .expect("integer polygon coordinates are strictly orderable"),
            cutouts: Vec::new(),
        },
        stackup: PcbStackup {
            layers: vec![
                StackupLayer {
                    name: "F.Cu".into(),
                    kind: StackupLayerKind::Conductor(front),
                    thickness: Real::one(),
                    material: None,
                },
                StackupLayer {
                    name: "B.Cu".into(),
                    kind: StackupLayerKind::Conductor(back),
                    thickness: Real::one(),
                    material: None,
                },
            ],
        },
        land_patterns: Vec::new(),
        placements: Vec::new(),
        placement_constraints: Vec::new(),
        routes: Vec::new(),
        vias: vec![PcbVia {
            id: ViaId::new("authored-via").unwrap(),
            net: ground.clone(),
            start_layer: front,
            end_layer: back,
            center: p(14, 14),
            land_diameter: Real::from(2),
            drill_diameter: Real::one(),
            plating: Plating::Plated,
            mask: ViaMaskIntent::tented(),
        }],
        zones: vec![CopperZone {
            id: ZoneId::new("ground-zone").unwrap(),
            net: ground,
            layer: front,
            boundary: vec![p(0, 0), p(20, 0), p(20, 20), p(0, 20)],
            clearance: Real::zero(),
            fill: hypercircuit::CopperZoneFill::Solid,
            connection: hypercircuit::CopperZoneConnection::Solid,
            islands: CopperZoneIslandPolicy::retain_all(),
            stitching: Some(CopperZoneStitchingPolicy {
                pitch: Real::from(6),
                edge_clearance: Real::one(),
                start_layer: front,
                end_layer: back,
                land_diameter: Real::from(2),
                drill_diameter: Real::one(),
                mask: ViaMaskIntent::tented(),
                maximum_vias,
            }),
            priority: 0,
        }],
        keepouts: vec![PcbKeepout {
            id: KeepoutId::new("via-reserve").unwrap(),
            boundary: vec![p(7, 7), p(9, 7), p(9, 9), p(7, 9)],
            scope: KeepoutScope::Vias,
        }],
        rules: PcbDesignRules::default(),
    };
    (circuit, layout)
}

/// Check the seven accepted centers and per-zone counts through routing, SVG, native replay, EDA export, copper, drills and the fabrication manifest.
#[test]
fn deterministic_stitching_vias_feed_every_release_boundary() {
    let (circuit, layout) = fixture(100);
    assert!(layout.validate(&circuit).is_valid());

    let stitching = layout.realize_stitching_vias();
    assert!(stitching.is_complete());
    assert_eq!(stitching.vias.len(), 7);
    assert_eq!(stitching.vias[0].id.as_str(), "ground-zone-stitch-0-0");
    let legacy = serde_json::to_value(&stitching.evidence[0]).unwrap();
    assert!(legacy.get("stop").is_none());
    assert_eq!(
        serde_json::from_value::<hypercircuit::ZoneStitchingEvidence>(legacy).unwrap(),
        stitching.evidence[0]
    );
    assert_eq!(stitching.evidence[0].candidates, 9);
    assert_eq!(stitching.evidence[0].accepted, 7);
    assert_eq!(stitching.evidence[0].rejected.keepout, 1);
    assert_eq!(stitching.evidence[0].rejected.via_collision, 1);

    let routing = hypercircuit::RoutingProblemReport::from_layout(&circuit, &layout).unwrap();
    assert_eq!(routing.problem.existing.vias().len(), 8);
    assert_eq!(routing.problem.existing_vias.len(), 8);
    assert_eq!(routing.stitching_realizations, stitching.evidence);

    let preview = layout
        .to_svg(&circuit, hypercircuit::PcbSvgOptions::default())
        .unwrap();
    assert!(preview.svg.contains("ground-zone-stitch-0-0"));

    let kicad = layout
        .export_kicad(&circuit, hypercircuit::KiCadExportOptions::default())
        .unwrap();
    assert_eq!(kicad.board.matches("\n  (via ").count(), 8);
    assert!(!kicad.omissions.iter().any(|omission| matches!(
        omission,
        hypercircuit::KiCadExportOmission::ZoneStitchingIncomplete { .. }
    )));
    assert!(kicad.omissions.iter().any(|omission| matches!(
        omission,
        hypercircuit::KiCadExportOmission::ZoneStitchingPolicyLowered {
            zone,
            generated_vias: 7
        } if zone == "ground-zone"
    )));

    let lceda = LcedaProExportReport::from_design(
        &circuit,
        None,
        Some(&layout),
        LcedaProExportOptions::millimeters(),
    )
    .unwrap();
    assert!(lceda.record_stream.contains("\"hypercircuitStitching\""));
    assert_eq!(lceda.record_stream.matches("\"type\":\"VIA\"").count(), 8);

    let semantic = SemanticDocument::new(circuit.clone(), None)
        .unwrap()
        .with_pcb(layout.clone())
        .unwrap();
    assert_eq!(
        SemanticDocument::from_json(&semantic.to_json_pretty().unwrap()).unwrap(),
        semantic
    );

    let materialized = layout
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            MaterializationOptions::default(),
        )
        .unwrap();
    assert_eq!(materialized.drills.len(), 8);
    assert_eq!(materialized.stitching_realizations, stitching.evidence);
    assert!(materialized.copper_features.iter().any(|feature| {
        feature.source == "via:ground-zone-stitch-0-0"
            && feature.kind == hypercircuit::CopperFeatureKind::Via
    }));
    let handoff = hypercircuit::HyperDrcHandoff::from_materialization(&layout, &materialized);
    assert_eq!(
        handoff
            .board
            .copper
            .iter()
            .filter(|feature| feature.kind == hyperdrc::kicad::CopperKind::Via)
            .count(),
        16
    );
    let fabrication = FabricationPackage::from_materialization(&layout, &materialized).unwrap();
    assert!(fabrication.verify_integrity().is_empty());
    assert_eq!(
        fabrication.manifest.stitching_realizations,
        stitching.evidence
    );
}

/// Replace the top of the board with a directed semicircle and require decided clearance for the realized grid.
#[test]
fn stitching_uses_exact_arc_board_clearance_without_indeterminate_candidates() {
    let (circuit, mut layout) = fixture(100);
    layout.outline.exterior = BoardContour::from_segments(vec![
        LinePathSegment::new(p(0, 0), p(20, 0), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
        LinePathSegment::new(p(20, 0), p(20, 20), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
        ExplicitCircularArc::new(
            p(10, 20),
            Real::from(10),
            p(20, 20),
            p(0, 20),
            ArcDirection::Ccw,
            hyperlimit::PredicatePolicy::STRICT,
        )
        .unwrap()
        .into(),
        LinePathSegment::new(p(0, 20), p(0, 0), hyperlimit::PredicatePolicy::STRICT)
            .expect("integer line endpoints are strictly orderable")
            .into(),
    ]);
    assert!(layout.validate(&circuit).is_valid());
    let report = layout.realize_stitching_vias();
    assert!(report.is_complete(), "{:?}", report.evidence);
    assert_eq!(report.evidence[0].rejected.indeterminate, 0);
    assert!(!report.vias.is_empty());
}

/// Require a two-via cap to leave partial evidence and an incomplete-zone KiCad omission.
#[test]
fn stitching_cap_is_explicit_in_reports_and_exports() {
    let (circuit, layout) = fixture(2);
    let stitching = layout.realize_stitching_vias();
    assert_eq!(stitching.vias.len(), 2);
    assert!(stitching.evidence[0].truncated);
    assert!(!stitching.is_complete());

    let kicad = layout
        .export_kicad(&circuit, hypercircuit::KiCadExportOptions::default())
        .unwrap();
    assert!(kicad.omissions.iter().any(|omission| matches!(
        omission,
        hypercircuit::KiCadExportOmission::ZoneStitchingIncomplete { zone }
            if zone == "ground-zone"
    )));
}

/// A one-via cap bounds this regression even when the first invalid grid point is wrongly accepted.
#[test]
fn invalid_stitching_policy_never_publishes_a_candidate() {
    for pitch in [0, -1, 2] {
        let (circuit, mut layout) = fixture(1);
        layout.zones[0].stitching.as_mut().unwrap().pitch = pitch.into();
        assert!(!layout.validate(&circuit).is_valid());
        let report = layout.realize_stitching_vias();
        assert!(report.vias.is_empty(), "pitch {pitch} produced a via");
        assert_eq!(report.evidence[0].candidates, 0);
        assert_eq!(
            report.evidence[0].stop,
            Some(hypercircuit::ZoneStitchingStop::InvalidPolicy)
        );
        assert!(!report.is_complete());
    }
}

/// An empty grid cannot conceal a board construction failure.
#[test]
fn board_construction_precedes_empty_grid_success() {
    let (_, mut layout) = fixture(1);
    layout.outline.cutouts.push(BoardContour::default());
    layout.zones[0].boundary = vec![p(1, 1), p(2, 1), p(2, 2), p(1, 2)];
    let report = layout.realize_stitching_vias();
    assert_eq!(report.evidence[0].candidates, 0);
    assert_eq!(
        report.evidence[0].stop,
        Some(hypercircuit::ZoneStitchingStop::BoardConstruction)
    );
    assert_eq!(report.evidence[0].rejected.indeterminate, 0);
    assert!(
        matches!(report.first_board_failure, Some(hypercircuit::ZoneStitchingBoardFailure::Construction(
        hypercircuit::BoardBoundaryGeometryError::Exact { ref context,
            source: hypercurve::ExactCurveError::Invalid { cause: hypercurve::CurveError::EmptyCurvePath, .. }
        }
    )) if context == "board cutout 0")
    );
    assert!(!report.is_complete());
    layout.outline.cutouts.clear();
    let retry = layout.resolved_vias();
    assert!(retry.is_complete());
    assert_eq!(retry.vias, layout.vias);
    assert!(retry.first_board_failure.is_none());
}

/// Preserve the difference between undecided pitch and a proved invalid grid.
#[test]
fn undecided_pitch_stops_before_the_first_center() {
    let (_, mut layout) = fixture(1);
    layout.zones[0].stitching.as_mut().unwrap().pitch = symbolic_zero();
    let report = layout.realize_stitching_vias();
    assert!(report.vias.is_empty());
    assert_eq!(
        report.evidence[0].stop,
        Some(hypercircuit::ZoneStitchingStop::UndecidedPolicy)
    );
    assert!(!report.evidence[0].truncated);
    assert_eq!(report.evidence[0].candidates, 0);
}

/// A board edge at x = 4 meets the first radius-two clearance disc at its right extreme.
/// Retain the strict comparison failure, grid location and count when x is symbolically represented.
#[test]
fn candidate_board_uncertainty_retains_its_reason_and_first_grid_site() {
    let (_, mut layout) = fixture(1);
    layout.outline =
        BoardOutline::rectangle(Real::from(4) + symbolic_zero(), Real::from(20)).unwrap();
    let report = layout.realize_stitching_vias();
    assert!(
        matches!(&report.first_board_failure, Some(hypercircuit::ZoneStitchingBoardFailure::Undecided {
        zone, grid: [0, 0], reason: hypercurve::UncertaintyReason::Ordering
    }) if zone == &layout.zones[0].id),
        "{:?}",
        report.first_board_failure
    );
    assert!(!report.is_complete());
    assert!(report.evidence[0].rejected.indeterminate > 0);
    assert!(report.vias.is_empty());
}

/// Zone admission checks still apply when the nominal grid would emit no centers.
#[test]
fn invalid_zone_geometry_is_distinct_from_a_valid_empty_grid() {
    let (_, mut layout) = fixture(1);
    layout.zones[0].boundary = vec![p(2, 2), p(3, 2)];
    let rejected = layout.realize_stitching_vias();
    assert_eq!(
        rejected.evidence[0].stop,
        Some(hypercircuit::ZoneStitchingStop::InvalidZoneBoundary)
    );
    assert!(!rejected.is_complete());
    layout.zones[0].boundary.push(p(2, 3));
    layout.zones[0].layer = TraceLayer(9);
    let rejected = layout.realize_stitching_vias();
    assert_eq!(
        rejected.evidence[0].stop,
        Some(hypercircuit::ZoneStitchingStop::MissingZoneLayer)
    );
    layout.zones[0].layer = TraceLayer(0);
    let empty = layout.realize_stitching_vias();
    assert!(empty.is_complete());
    assert_eq!(empty.evidence[0].candidates, 0);
    assert!(empty.vias.is_empty());
}

/// Bounds and loop tests can stop before any center exists. Neither is a rejected candidate.
#[test]
fn undecided_grid_extent_is_not_counted_as_a_candidate_rejection() {
    let (_, mut layout) = fixture(1);
    let x = Real::from(4) + symbolic_zero();
    for boundary in [
        vec![
            p(0, 0),
            p(20, 0),
            p(20, 20),
            Point2::new(symbolic_zero(), 20.into()),
        ],
        vec![
            p(0, 0),
            Point2::new(x.clone(), 0.into()),
            Point2::new(x, 20.into()),
            p(0, 20),
        ],
    ] {
        layout.zones[0].boundary = boundary;
        let report = layout.realize_stitching_vias();
        assert!(!report.is_complete());
        assert_eq!(
            report.evidence[0].stop,
            Some(hypercircuit::ZoneStitchingStop::UndecidedGridExtent)
        );
        assert_eq!(report.evidence[0].candidates, 0);
        assert_eq!(report.evidence[0].rejected.indeterminate, 0);
    }
}
