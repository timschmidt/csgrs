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
                maximum_candidates: None,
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

    let stitching = layout.realize_stitching_vias().unwrap();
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
    assert!(
        !semantic
            .to_json_pretty()
            .unwrap()
            .contains("maximum_candidates")
    );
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
    let report = layout.realize_stitching_vias().unwrap();
    assert!(report.is_complete(), "{:?}", report.evidence);
    assert_eq!(report.evidence[0].rejected.indeterminate, 0);
    assert!(!report.vias.is_empty());
}

/// Require a two-via cap to leave partial evidence and an incomplete-zone KiCad omission.
#[test]
fn stitching_cap_is_explicit_in_reports_and_exports() {
    let (circuit, layout) = fixture(2);
    let stitching = layout.realize_stitching_vias().unwrap();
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

/// A generated land exists on every conductor in the inclusive span. Check
/// the buried land independently of the zone and of the two outer lands.
#[test]
fn stitching_respects_each_selected_land_layer() {
    let (circuit, mut layout) = fixture(100);
    for index in [2, 3] {
        layout.stackup.layers.push(StackupLayer {
            name: format!("L{index}"),
            kind: StackupLayerKind::Conductor(TraceLayer(index)),
            thickness: Real::one(),
            material: None,
        });
    }
    layout.zones[0].stitching.as_mut().unwrap().end_layer = TraceLayer(2);
    for (scope, blocked) in [
        (KeepoutScope::Copper(vec![TraceLayer(3)]), false),
        (KeepoutScope::Copper(vec![]), false),
        (KeepoutScope::Components, false),
        (KeepoutScope::All, true),
        (KeepoutScope::Vias, true),
        (KeepoutScope::Copper(vec![TraceLayer(1)]), true),
        (KeepoutScope::Copper(vec![TraceLayer(0)]), true),
        (KeepoutScope::Copper(vec![TraceLayer(2)]), true),
    ] {
        layout.keepouts[0].scope = scope.clone();
        assert!(layout.validate(&circuit).is_valid());
        let report = layout.realize_stitching_vias().unwrap();
        assert!(report.is_complete());
        assert_eq!(report.evidence[0].candidates, 9);
        assert_eq!(
            report.evidence[0].rejected.keepout,
            usize::from(blocked),
            "{scope:?}"
        );
        assert_eq!(report.evidence[0].accepted, 8 - usize::from(blocked));
        assert_eq!(
            report.vias.iter().any(|via| via.center == p(8, 8)),
            !blocked
        );
    }
    layout.keepouts[0].scope = KeepoutScope::Copper(vec![TraceLayer(1)]);
    let report = layout
        .materialize(
            &circuit,
            &hypercircuit::MaterializationContext::STRICT,
            MaterializationOptions::default(),
        )
        .unwrap();
    assert_eq!(report.drills.len(), 8);
    assert_eq!(report.stitching_realizations[0].rejected.keepout, 1);
    assert!(
        !report
            .copper_features
            .iter()
            .any(|f| f.source == "via:ground-zone-stitch-1-1")
    );
    let lands = report
        .copper_features
        .iter()
        .filter(|f| f.source == "via:ground-zone-stitch-1-0")
        .map(|f| f.layer)
        .collect::<Vec<_>>();
    assert_eq!(lands, [TraceLayer(0), TraceLayer(1), TraceLayer(2)]);
}

/// The via center lies outside this back-layer exclusion. Reject intrusion into
/// the one-unit edge clearance and allow exact equality at radius plus clearance.
#[test]
fn stitching_copper_clearance_includes_the_land_radius() {
    let (_, mut layout) = fixture(100);
    layout.keepouts[0].scope = KeepoutScope::Copper(vec![TraceLayer(1)]);
    for (left, blocked) in [(9, true), (10, false)] {
        layout.keepouts[0].boundary = vec![p(left, 7), p(11, 7), p(11, 9), p(left, 9)];
        let report = layout.realize_stitching_vias().unwrap();
        assert!(report.is_complete());
        assert_eq!(report.evidence[0].rejected.keepout, usize::from(blocked));
        assert_eq!(
            report.vias.iter().any(|via| via.center == p(8, 8)),
            !blocked
        );
    }
}

/// Both endpoints exist but layer 1 is absent. Do not publish a via or let
/// materialization manufacture copper on the absent layer.
#[test]
fn stitching_requires_a_contiguous_conductor_span() {
    let (circuit, mut layout) = fixture(100);
    layout.vias.clear();
    layout.stackup.layers[1].kind = StackupLayerKind::Conductor(TraceLayer(2));
    layout.zones[0].stitching.as_mut().unwrap().end_layer = TraceLayer(2);
    let report = layout.realize_stitching_vias().unwrap();
    assert_eq!(
        report.evidence[0].stop,
        Some(hypercircuit::ZoneStitchingStop::InvalidPolicy)
    );
    assert_eq!(report.evidence[0].candidates, 0);
    assert!(report.vias.is_empty());
    assert!(layout.validate(&circuit).issues.contains(
        &hypercircuit::LayoutValidationIssue::InvalidZonePolicy(layout.zones[0].id.clone())
    ));
    assert!(
        layout
            .materialize(
                &circuit,
                &hypercircuit::MaterializationContext::STRICT,
                MaterializationOptions::default()
            )
            .is_err()
    );
}

/// A one-via cap bounds this regression even when the first invalid grid point is wrongly accepted.
#[test]
fn invalid_stitching_policy_never_publishes_a_candidate() {
    for pitch in [0, -1, 2] {
        let (circuit, mut layout) = fixture(1);
        layout.zones[0].stitching.as_mut().unwrap().pitch = pitch.into();
        assert!(!layout.validate(&circuit).is_valid());
        let report = layout.realize_stitching_vias().unwrap();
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
    let report = layout.realize_stitching_vias().unwrap();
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
    let retry = layout.resolved_vias().unwrap();
    assert!(retry.is_complete());
    assert_eq!(retry.vias, layout.vias);
    assert!(retry.first_board_failure.is_none());
}

/// Preserve the difference between undecided pitch and a proved invalid grid.
#[test]
fn undecided_pitch_stops_before_the_first_center() {
    let (_, mut layout) = fixture(1);
    layout.zones[0].stitching.as_mut().unwrap().pitch = symbolic_zero();
    let report = layout.realize_stitching_vias().unwrap();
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
    let report = layout.realize_stitching_vias().unwrap();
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
    let rejected = layout.realize_stitching_vias().unwrap();
    assert_eq!(
        rejected.evidence[0].stop,
        Some(hypercircuit::ZoneStitchingStop::InvalidZoneBoundary)
    );
    assert!(!rejected.is_complete());
    layout.zones[0].boundary.push(p(2, 3));
    layout.zones[0].layer = TraceLayer(9);
    let rejected = layout.realize_stitching_vias().unwrap();
    assert_eq!(
        rejected.evidence[0].stop,
        Some(hypercircuit::ZoneStitchingStop::MissingZoneLayer)
    );
    layout.zones[0].layer = TraceLayer(0);
    let empty = layout.realize_stitching_vias().unwrap();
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
        let report = layout.realize_stitching_vias().unwrap();
        assert!(!report.is_complete());
        assert_eq!(
            report.evidence[0].stop,
            Some(hypercircuit::ZoneStitchingStop::UndecidedGridExtent)
        );
        assert_eq!(report.evidence[0].candidates, 0);
        assert_eq!(report.evidence[0].rejected.indeterminate, 0);
    }
}

/// A denial already recorded by an enclosing solver must reach the stitching entry point
/// before even an empty grid can be published.
#[test]
fn exhausted_stitching_does_not_publish_an_empty_grid() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let (_, mut layout) = fixture(1);
    layout.zones[0].boundary = vec![p(1, 1), p(2, 1), p(2, 2), p(1, 2)];
    let outer = with_budget(WorkBudget::ZERO, || {
        let denial = consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
        assert_eq!(
            layout.realize_stitching_vias(),
            Err(hypercircuit::ZoneStitchingError::WorkDenied(denial))
        );
        assert_eq!(
            layout.resolved_vias(),
            Err(hypercircuit::ZoneStitchingError::WorkDenied(denial))
        );
    });
    assert_eq!(
        outer.result.unwrap_err().kind(),
        WorkKind::AlgebraicPromotion
    );
}

/// Refuse the ninth site of a nine-site grid even though two sites are rejected.
/// An exact-fit allowance replays the full unbounded inventory and its evidence.
#[test]
fn site_allowance_counts_rejections_and_replays_the_complete_inventory() {
    let (circuit, mut layout) = fixture(100);
    let unrestricted = layout.realize_stitching_vias().unwrap();
    assert_eq!(unrestricted.evidence[0].candidates, 9);
    assert_eq!(unrestricted.vias.len(), 7);
    layout.zones[0]
        .stitching
        .as_mut()
        .unwrap()
        .maximum_candidates = Some(8);
    let expected = hypercircuit::ZoneStitchingError::CandidateLimit {
        zone: layout.zones[0].id.clone(),
        limit: 8,
    };
    assert_eq!(layout.resolved_vias().unwrap_err(), expected);
    assert_eq!(layout.realize_stitching_vias().unwrap_err(), expected);
    layout.zones[0]
        .stitching
        .as_mut()
        .unwrap()
        .maximum_candidates = Some(9);
    let document = SemanticDocument::new(circuit.clone(), None)
        .unwrap()
        .with_pcb(layout.clone())
        .unwrap();
    let restored = SemanticDocument::from_json(&document.to_json_pretty().unwrap()).unwrap();
    assert_eq!(restored, document);
    assert_eq!(layout.realize_stitching_vias().unwrap(), unrestricted);
    let export = LcedaProExportReport::from_design(
        &circuit,
        None,
        Some(&layout),
        LcedaProExportOptions::millimeters(),
    )
    .unwrap();
    assert!(export.record_stream.contains("\"maximumCandidates\":9"));
}

/// Exhausting a later zone discards the earlier zone's vias. On retry, each
/// zone gets its own allowance even when collisions reject every later site.
#[test]
fn later_zone_denial_discards_earlier_success() {
    let (_, mut layout) = fixture(100);
    layout.zones[0]
        .stitching
        .as_mut()
        .unwrap()
        .maximum_candidates = Some(9);
    let mut later = layout.zones[0].clone();
    later.id = ZoneId::new("overlapping-zone").unwrap();
    later.stitching.as_mut().unwrap().maximum_candidates = Some(8);
    let denial = hypercircuit::ZoneStitchingError::CandidateLimit {
        zone: later.id.clone(),
        limit: 8,
    };
    layout.zones.push(later);
    assert_eq!(layout.resolved_vias().unwrap_err(), denial);
    layout.zones[1]
        .stitching
        .as_mut()
        .unwrap()
        .maximum_candidates = Some(9);
    let retry = layout.realize_stitching_vias().unwrap();
    assert!(retry.is_complete());
    assert_eq!(retry.vias.len(), 7);
    assert_eq!(retry.evidence[0].accepted, 7);
    assert_eq!(retry.evidence[1].accepted, 0);
    assert_eq!(retry.evidence[1].candidates, 9);
    assert_eq!(retry.evidence[1].rejected.via_collision, 8);
    assert_eq!(retry.evidence[1].rejected.keepout, 1);
}

/// No candidate is required in an empty grid. Exhaustion at zero and successful
/// output truncation are distinct when a grid does contain sites.
#[test]
fn zero_site_allowance_and_output_cap_have_separate_semantics() {
    let (_, mut layout) = fixture(1);
    layout.zones[0]
        .stitching
        .as_mut()
        .unwrap()
        .maximum_candidates = Some(0);
    assert!(matches!(
        layout.realize_stitching_vias(),
        Err(hypercircuit::ZoneStitchingError::CandidateLimit { limit: 0, .. })
    ));
    layout.zones[0]
        .stitching
        .as_mut()
        .unwrap()
        .maximum_candidates = Some(1);
    let partial = layout.realize_stitching_vias().unwrap();
    assert!(partial.evidence[0].truncated);
    assert_eq!(partial.vias.len(), 1);
    layout.zones[0]
        .stitching
        .as_mut()
        .unwrap()
        .maximum_candidates = Some(0);
    layout.zones[0].boundary = vec![p(0, 0), p(3, 0), p(3, 100_000), p(0, 100_000)];
    let empty = layout.realize_stitching_vias().unwrap();
    assert!(empty.is_complete());
    assert_eq!(empty.evidence[0].candidates, 0);
}

/// Release, review, routing, pin access and repoured tuning cannot consume a prefix of an exhausted grid.
#[test]
fn consumers_preserve_stitching_site_denial() {
    use hypercircuit::*;
    use std::error::Error;
    let (circuit, mut layout) = fixture(100);
    layout.zones[0]
        .stitching
        .as_mut()
        .unwrap()
        .maximum_candidates = Some(1);
    let expected = ZoneStitchingError::CandidateLimit {
        zone: layout.zones[0].id.clone(),
        limit: 1,
    };
    let failures: Vec<Box<dyn Error>> = vec![
        Box::new(
            layout
                .to_svg(&circuit, PcbSvgOptions::default())
                .unwrap_err(),
        ),
        Box::new(
            layout
                .export_kicad(&circuit, KiCadExportOptions::default())
                .unwrap_err(),
        ),
        Box::new(
            LcedaProExportReport::from_design(
                &circuit,
                None,
                Some(&layout),
                LcedaProExportOptions::millimeters(),
            )
            .unwrap_err(),
        ),
        Box::new(RoutingProblemReport::from_layout(&circuit, &layout).unwrap_err()),
        Box::new(
            layout
                .materialize(
                    &circuit,
                    &MaterializationContext::STRICT,
                    MaterializationOptions::default(),
                )
                .unwrap_err(),
        ),
    ];
    for failure in failures {
        assert_eq!(
            failure
                .source()
                .and_then(|cause| cause.downcast_ref::<ZoneStitchingError>()),
            Some(&expected),
            "{failure}"
        );
    }
    let release = SemanticDocument::new(circuit.clone(), None)
        .unwrap()
        .with_pcb(layout.clone())
        .unwrap()
        .release_report(ReleaseOptions::default())
        .unwrap_err();
    assert!(
        matches!(release, ReleaseError::Materialization(GeometryMaterializationError::Stitching(ref cause)) if cause == &expected)
    );
    let router = layout
        .negotiated_autoroute(&circuit, NegotiatedRoutePolicy::default())
        .unwrap_err();
    assert_eq!(
        router
            .source()
            .and_then(|cause| cause.source())
            .and_then(|cause| cause.downcast_ref::<ZoneStitchingError>()),
        Some(&expected)
    );
    let access = layout.placement_pin_access(
        &circuit,
        &PlacementPinAccessPolicy {
            probe_distance: Real::one(),
            minimum_trace_width: Real::one(),
            minimum_clearance: Real::zero(),
        },
    );
    assert_eq!(
        access.issues,
        [PlacementPinAccessIssue::Stitching(expected.clone())]
    );
    let phase = layout.realize_phase_tuning_with_realized_zones(
        &circuit,
        &PhaseTuningGroupId::new("group").unwrap(),
        &MaterializationContext::STRICT,
        MaterializationOptions::default(),
    );
    assert_eq!(phase.issues, [PhaseTuningIssue::Stitching(expected)]);
    assert!(phase.tuned_routes.is_empty());
}

/// A cancelled solve returns the original token receipt, and a fresh scope can retry the same layout.
#[test]
fn cancellation_refuses_stitching_and_a_fresh_scope_recovers() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let (_, layout) = fixture(100);
    let token = CancellationToken::new();
    token.cancel();
    let mut inner = None;
    let outer = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        inner = Some(layout.realize_stitching_vias().unwrap_err());
    });
    let denied = outer.result.unwrap_err();
    assert_eq!(denied.kind(), WorkKind::Cancellation);
    assert_eq!(
        inner,
        Some(hypercircuit::ZoneStitchingError::WorkDenied(denied))
    );
    let retry = with_cancellable_budget(WorkBudget::UNLIMITED, &CancellationToken::new(), || {
        layout.realize_stitching_vias()
    })
    .result
    .unwrap()
    .unwrap();
    assert!(retry.is_complete());
    assert_eq!(retry.vias.len(), 7);
}

/// Native replay must enforce the same zone identity domain as the constructor.
/// Valid names preserve every character used to derive a grid via ID.
#[test]
fn stitching_zone_identity_is_validated_on_native_replay() {
    let (circuit, mut layout) = fixture(100);
    assert!(matches!(
        ZoneId::new(""),
        Err(hypercircuit::CircuitError::EmptyIdentifier)
    ));
    layout.zones[0].id = ZoneId::new(" Ω/zone ").unwrap();
    let document = SemanticDocument::new(circuit, None)
        .unwrap()
        .with_pcb(layout)
        .unwrap();
    let encoded = document.to_json_pretty().unwrap();
    let mut wire: serde_json::Value = serde_json::from_str(&encoded).unwrap();
    assert_eq!(wire["pcb"]["zones"][0]["id"], " Ω/zone ");
    wire["pcb"]["zones"][0]["id"] = serde_json::json!("");
    assert!(matches!(SemanticDocument::from_json(&wire.to_string()),
            Err(hypercircuit::SemanticInterchangeError::Json(message))
                if message.contains("circuit identifier is empty")));
    let replay = SemanticDocument::from_json(&encoded).unwrap();
    let vias = replay.pcb.unwrap().realize_stitching_vias().unwrap().vias;
    assert_eq!(vias[0].id.as_str(), " Ω/zone -stitch-0-0");
}
