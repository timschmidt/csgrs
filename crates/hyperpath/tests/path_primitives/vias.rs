//! Check layer spans, hole keepouts and fabrication decisions separately.

use super::*;

/// Apply the via land gap only when the trace layer belongs to the inclusive span.
#[test]
fn pcb_trace_via_clearance_respects_layer_span() {
    let trace = trace(1, 1, p(0, 0), p(10, 0), 2);
    let via =
        strict_new!(PcbViaStack; NetId(2), TraceLayer(0), TraceLayer(2), p(5, 5), r(2)).unwrap();
    let off_layer =
        strict_new!(PcbViaStack; NetId(2), TraceLayer(2), TraceLayer(3), p(5, 5), r(2)).unwrap();

    assert_eq!(
        check_trace_via_clearance(&trace, &via, &r(3), PredicatePolicy::STRICT).status,
        ClearanceStatus::CertifiedClear
    );
    assert_eq!(
        check_trace_via_clearance(&trace, &off_layer, &r(3), PredicatePolicy::STRICT).status,
        ClearanceStatus::NotApplicable
    );
}

/// Measure clearance to the two-unit drill inside a ten-unit land. Distinguish a missing
/// diameter from an unrelated layer.
#[test]
fn pcb_trace_via_drill_clearance_uses_exact_hole_keepout() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let via =
        strict_drilled_via!(NetId(2), TraceLayer(0), TraceLayer(2), p(5, 6), r(10), r(2)).unwrap();
    let no_drill =
        strict_new!(PcbViaStack; NetId(2), TraceLayer(0), TraceLayer(2), p(5, 6), r(10)).unwrap();
    let off_layer =
        strict_drilled_via!(NetId(2), TraceLayer(1), TraceLayer(2), p(5, 6), r(10), r(2)).unwrap();

    assert_eq!(
        check_trace_via_drill_clearance(&trace, &via, &r(4), PredicatePolicy::STRICT).status,
        ClearanceStatus::CertifiedClear
    );
    assert_eq!(
        check_trace_via_drill_clearance(&trace, &via, &r(5), PredicatePolicy::STRICT).status,
        ClearanceStatus::ClearanceViolation
    );
    assert_eq!(
        check_trace_via_drill_clearance(&trace, &no_drill, &r(1), PredicatePolicy::STRICT).status,
        ClearanceStatus::Unknown
    );
    assert_eq!(
        check_trace_via_drill_clearance(&trace, &off_layer, &r(1), PredicatePolicy::STRICT).status,
        ClearanceStatus::NotApplicable
    );
}

/// A drill cutting into the trace is a short even at zero requested clearance.
#[test]
fn pcb_trace_via_drill_clearance_reports_drill_cutting_copper() {
    let trace = trace(1, 0, p(0, 0), p(10, 0), 2);
    let via =
        strict_drilled_via!(NetId(2), TraceLayer(0), TraceLayer(2), p(5, 1), r(10), r(2)).unwrap();

    assert_eq!(
        check_trace_via_drill_clearance(&trace, &via, &r(0), PredicatePolicy::STRICT).status,
        ClearanceStatus::NoShortViolation
    );
}

/// Reject a descending layer span before a board layer count is supplied.
#[test]
fn pcb_via_rejects_reversed_layer_span() {
    let error = strict_new!(PcbViaStack; NetId(1), TraceLayer(3), TraceLayer(2), p(0, 0), r(1))
        .expect_err("reversed via layer span must be rejected");
    assert_eq!(error, hyperpath::ViaError::ReversedLayerSpan);
}

/// Classify through, blind, buried and single-layer spans on a four-layer board. Reject
/// zero layers and an out-of-range endpoint.
#[test]
fn pcb_via_classifies_layer_transitions_against_board_stackup() {
    let through =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(0), TraceLayer(3), p(0, 0), r(10)).unwrap();
    let blind =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(0), TraceLayer(1), p(0, 0), r(10)).unwrap();
    let buried =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(1), TraceLayer(2), p(0, 0), r(10)).unwrap();
    let land =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(2), TraceLayer(2), p(0, 0), r(10)).unwrap();
    let outside =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(2), TraceLayer(4), p(0, 0), r(10)).unwrap();

    let through_report = through.classify_layer_transition(4).unwrap();
    assert_eq!(through_report.class, ViaLayerTransitionClass::ThroughVia);
    assert_eq!(through_report.board_layer_count, 4);
    assert_eq!(through_report.spanned_layers, 4);
    assert_eq!(through_report.start_layer, TraceLayer(0));
    assert_eq!(through_report.end_layer, TraceLayer(3));

    assert_eq!(
        blind.classify_layer_transition(4).unwrap().class,
        ViaLayerTransitionClass::BlindVia
    );
    assert_eq!(
        buried.classify_layer_transition(4).unwrap().class,
        ViaLayerTransitionClass::BuriedVia
    );
    assert_eq!(
        land.classify_layer_transition(4).unwrap().class,
        ViaLayerTransitionClass::SingleLayerLand
    );
    assert_eq!(
        through.classify_layer_transition(0).unwrap_err(),
        hyperpath::ViaLayerError::EmptyBoard
    );
    assert_eq!(
        outside.classify_layer_transition(4).unwrap_err(),
        hyperpath::ViaLayerError::OutsideBoard
    );
}

/// Count shared layers inclusively. Distinguish a single common layer from adjacency and
/// check relative order on separated spans in both directions.
#[test]
fn pcb_via_classifies_layer_span_relations_exactly() {
    let first =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(1), TraceLayer(3), p(0, 0), r(10)).unwrap();
    let overlap =
        strict_new!(PcbViaStack; NetId(2), TraceLayer(2), TraceLayer(4), p(1, 0), r(10)).unwrap();
    let touching =
        strict_new!(PcbViaStack; NetId(2), TraceLayer(3), TraceLayer(5), p(1, 0), r(10)).unwrap();
    let adjacent =
        strict_new!(PcbViaStack; NetId(2), TraceLayer(4), TraceLayer(6), p(1, 0), r(10)).unwrap();
    let disjoint =
        strict_new!(PcbViaStack; NetId(2), TraceLayer(5), TraceLayer(6), p(1, 0), r(10)).unwrap();

    let overlap_report = first.classify_layer_span_with(&overlap);
    assert_eq!(
        overlap_report.relation,
        ViaLayerSpanRelation::OverlappingLayers
    );
    assert_eq!(overlap_report.overlap_start, Some(TraceLayer(2)));
    assert_eq!(overlap_report.overlap_end, Some(TraceLayer(3)));
    assert_eq!(overlap_report.shared_layers, 2);

    let touching_report = first.classify_layer_span_with(&touching);
    assert_eq!(
        touching_report.relation,
        ViaLayerSpanRelation::TouchingLayer
    );
    assert_eq!(touching_report.overlap_start, Some(TraceLayer(3)));
    assert_eq!(touching_report.overlap_end, Some(TraceLayer(3)));
    assert_eq!(touching_report.shared_layers, 1);

    let adjacent_report = first.classify_layer_span_with(&adjacent);
    assert_eq!(
        adjacent_report.relation,
        ViaLayerSpanRelation::AdjacentBelow
    );
    assert_eq!(adjacent_report.shared_layers, 0);
    assert_eq!(adjacent_report.overlap_start, None);
    assert_eq!(adjacent_report.overlap_end, None);
    assert_eq!(
        adjacent.classify_layer_span_with(&first).relation,
        ViaLayerSpanRelation::AdjacentAbove
    );
    assert_eq!(
        first.classify_layer_span_with(&disjoint).relation,
        ViaLayerSpanRelation::DisjointBelow
    );
    assert_eq!(
        disjoint.classify_layer_span_with(&first).relation,
        ViaLayerSpanRelation::DisjointAbove
    );
}

/// Every u16 layer identifier belongs to the maximal inclusive span and its self-overlap.
#[test]
fn via_layer_span_counts_all_representable_layer_ids() {
    let span = |first, last| {
        strict_new!(PcbViaStack;
            NetId(1), TraceLayer(first), TraceLayer(last), p(0, 0), r(10)
        )
        .unwrap()
    };
    let full = span(0, u16::MAX);
    let top = span(u16::MAX, u16::MAX);
    let overlap = full.classify_layer_span_with(&full);
    assert_eq!(overlap.relation, ViaLayerSpanRelation::OverlappingLayers);
    assert_eq!(overlap.overlap_start, Some(TraceLayer(0)));
    assert_eq!(overlap.overlap_end, Some(TraceLayer(u16::MAX)));
    assert_eq!(u64::from(overlap.shared_layers), 65_536);
    assert_eq!(u64::from(full.spanned_layer_count()), 65_536);
    for overlap in [
        full.classify_layer_span_with(&top),
        top.classify_layer_span_with(&full),
    ] {
        assert_eq!(overlap.relation, ViaLayerSpanRelation::TouchingLayer);
        assert_eq!(overlap.shared_layers, 1);
    }
    let legal_board = span(0, u16::MAX - 1);
    assert_eq!(
        legal_board
            .classify_layer_transition(u16::MAX)
            .unwrap()
            .spanned_layers,
        u16::MAX
    );
    assert_eq!(
        full.classify_layer_transition(u16::MAX).unwrap_err(),
        hyperpath::ViaLayerError::OutsideBoard
    );
}

/// The radius difference between a ten-unit land and four-unit drill meets a minimum of
/// three exactly and fails four.
#[test]
fn pcb_via_annular_ring_certifies_fabrication_requirement() {
    let via =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(2), p(0, 0), r(10), r(4)).unwrap();

    assert_eq!(
        via.certify_annular_ring(&r(3), PredicatePolicy::STRICT),
        ViaAnnularRingReport::Certified
    );
    assert_eq!(
        via.certify_annular_ring(&r(4), PredicatePolicy::STRICT),
        ViaAnnularRingReport::Violation
    );
}

/// Missing drill data takes precedence even over a negative minimum. Constructing a via
/// with a negative diameter fails separately.
#[test]
fn pcb_via_annular_ring_reports_missing_and_invalid_inputs() {
    let without_drill =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(0), TraceLayer(1), p(0, 0), r(10)).unwrap();
    let negative_drill = strict_drilled_via!(
        NetId(1),
        TraceLayer(0),
        TraceLayer(1),
        p(0, 0),
        r(10),
        r(-1),
    )
    .expect_err("negative drill diameter must be rejected");

    assert_eq!(
        without_drill.certify_annular_ring(&r(1), PredicatePolicy::STRICT),
        ViaAnnularRingReport::UnknownNoDrill
    );
    assert_eq!(
        without_drill.certify_annular_ring(&r(-1), PredicatePolicy::STRICT),
        ViaAnnularRingReport::UnknownNoDrill
    );
    assert_eq!(
        negative_drill,
        hyperpath::ViaError::Drill(hyperpath::DimensionError::Negative)
    );
}

/// Only the plated hole gets a ring verdict. Preserve distinct reports for a missing
/// drill, mechanical hole and unspecified plating.
#[test]
fn pcb_via_drill_policy_separates_plated_nonplated_and_missing_intent() {
    let missing =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(0), TraceLayer(1), p(0, 0), r(10)).unwrap();
    let plated =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(1), p(0, 0), r(10), r(4)).unwrap();
    let non_plated = strict_intent_via!(
        NetId(1),
        TraceLayer(0),
        TraceLayer(0),
        p(0, 0),
        r(10),
        r(4),
        ViaDrillIntent::NonPlated,
    )
    .unwrap();
    let unspecified = strict_intent_via!(
        NetId(1),
        TraceLayer(0),
        TraceLayer(0),
        p(0, 0),
        r(10),
        r(4),
        ViaDrillIntent::Unspecified,
    )
    .unwrap();

    let missing_report = missing.classify_drill_policy(&r(3), PredicatePolicy::STRICT);
    assert_eq!(missing_report.class, ViaDrillPolicyClass::MissingDrill);
    assert_eq!(missing_report.drill_diameter, None);
    assert_eq!(missing_report.annular_ring, None);

    let plated_report = plated.classify_drill_policy(&r(3), PredicatePolicy::STRICT);
    assert_eq!(plated_report.class, ViaDrillPolicyClass::PlatedCopperVia);
    assert_eq!(plated_report.intent, ViaDrillIntent::Plated);
    assert_eq!(plated_report.drill_diameter, Some(r(4)));
    assert_eq!(
        plated_report.annular_ring,
        Some(ViaAnnularRingReport::Certified)
    );

    let non_plated_report = non_plated.classify_drill_policy(&r(3), PredicatePolicy::STRICT);
    assert_eq!(
        non_plated_report.class,
        ViaDrillPolicyClass::NonPlatedMechanicalHole
    );
    assert_eq!(non_plated_report.intent, ViaDrillIntent::NonPlated);
    assert_eq!(non_plated_report.annular_ring, None);

    let unspecified_report = unspecified.classify_drill_policy(&r(3), PredicatePolicy::STRICT);
    assert_eq!(
        unspecified_report.class,
        ViaDrillPolicyClass::UnspecifiedDrilledHole
    );
    assert_eq!(unspecified_report.intent, ViaDrillIntent::Unspecified);
    assert_eq!(unspecified_report.annular_ring, None);
}

/// A plated four-layer through via meets the ring minimum and saturates the aspect ratio
/// limit of six.
#[test]
fn pcb_via_fabrication_policy_accepts_certified_plated_through_via() {
    let via =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(3), p(0, 0), r(20), r(4)).unwrap();
    let policy = ViaFabricationPolicy::through_only(4, r(24), r(3), r(6));
    let report = certify_via_fabrication_policy(&via, &policy, PredicatePolicy::STRICT).unwrap();

    assert_eq!(
        report.transition_policy.transition.class,
        ViaLayerTransitionClass::ThroughVia
    );
    assert!(report.transition_policy.allowed);
    assert_eq!(
        report.drill_policy.class,
        ViaDrillPolicyClass::PlatedCopperVia
    );
    assert_eq!(
        report.drill_policy.annular_ring,
        Some(ViaAnnularRingReport::Certified)
    );
    assert_eq!(report.aspect_ratio, ViaAspectRatioReport::Certified);
    assert_eq!(report.acceptance, ViaFabricationAcceptance::Accepted);
}

/// Isolate four independent rejection reasons under a through-only policy, covering a
/// blind span, thin ring, excessive aspect ratio and nonplated intent.
#[test]
fn pcb_via_fabrication_policy_reports_transition_annular_aspect_and_intent_failures() {
    let blind =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(1), p(0, 0), r(20), r(4)).unwrap();
    let through_only = ViaFabricationPolicy::through_only(4, r(24), r(3), r(6));
    let blind_report =
        certify_via_fabrication_policy(&blind, &through_only, PredicatePolicy::STRICT).unwrap();
    assert_eq!(
        blind_report.transition_policy.transition.class,
        ViaLayerTransitionClass::BlindVia
    );
    assert!(!blind_report.transition_policy.allowed);
    assert_eq!(
        blind_report.drill_policy.annular_ring,
        Some(ViaAnnularRingReport::Certified)
    );
    assert_eq!(blind_report.aspect_ratio, ViaAspectRatioReport::Certified);
    assert_eq!(blind_report.acceptance, ViaFabricationAcceptance::Rejected);

    let poor_ring =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(3), p(0, 0), r(8), r(4)).unwrap();
    let poor_ring_report =
        certify_via_fabrication_policy(&poor_ring, &through_only, PredicatePolicy::STRICT).unwrap();
    assert!(poor_ring_report.transition_policy.allowed);
    assert_eq!(
        poor_ring_report.aspect_ratio,
        ViaAspectRatioReport::Certified
    );
    assert_eq!(
        poor_ring_report.drill_policy.annular_ring,
        Some(ViaAnnularRingReport::Violation)
    );
    assert_eq!(
        poor_ring_report.acceptance,
        ViaFabricationAcceptance::Rejected
    );

    let poor_aspect =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(3), p(0, 0), r(20), r(3)).unwrap();
    let poor_aspect_report =
        certify_via_fabrication_policy(&poor_aspect, &through_only, PredicatePolicy::STRICT)
            .unwrap();
    assert!(poor_aspect_report.transition_policy.allowed);
    assert_eq!(
        poor_aspect_report.drill_policy.annular_ring,
        Some(ViaAnnularRingReport::Certified)
    );
    assert_eq!(
        poor_aspect_report.aspect_ratio,
        ViaAspectRatioReport::Violation
    );
    assert_eq!(
        poor_aspect_report.acceptance,
        ViaFabricationAcceptance::Rejected
    );

    let non_plated = strict_intent_via!(
        NetId(1),
        TraceLayer(0),
        TraceLayer(3),
        p(0, 0),
        r(20),
        r(4),
        ViaDrillIntent::NonPlated,
    )
    .unwrap();
    let non_plated_report =
        certify_via_fabrication_policy(&non_plated, &through_only, PredicatePolicy::STRICT)
            .unwrap();
    assert!(non_plated_report.transition_policy.allowed);
    assert_eq!(non_plated_report.drill_policy.annular_ring, None);
    assert_eq!(
        non_plated_report.aspect_ratio,
        ViaAspectRatioReport::Certified
    );
    assert_eq!(
        non_plated_report.drill_policy.class,
        ViaDrillPolicyClass::NonPlatedMechanicalHole
    );
    assert_eq!(
        non_plated_report.acceptance,
        ViaFabricationAcceptance::Rejected
    );
}

/// Missing drill evidence leaves acceptance unknown. Reject a span outside the stack and
/// invalid layer count, thickness, aspect limit and ring minimum.
#[test]
fn pcb_via_fabrication_policy_reports_unknown_and_invalid_inputs() {
    let missing =
        strict_new!(PcbViaStack; NetId(1), TraceLayer(0), TraceLayer(3), p(0, 0), r(20)).unwrap();
    let policy = ViaFabricationPolicy::through_only(4, r(24), r(3), r(6));
    let missing_report =
        certify_via_fabrication_policy(&missing, &policy, PredicatePolicy::STRICT).unwrap();
    assert_eq!(
        missing_report.aspect_ratio,
        ViaAspectRatioReport::UnknownNoDrill
    );
    assert_eq!(missing_report.acceptance, ViaFabricationAcceptance::Unknown);

    let outside =
        strict_drilled_via!(NetId(1), TraceLayer(0), TraceLayer(4), p(0, 0), r(20), r(4)).unwrap();
    assert_eq!(
        certify_via_fabrication_policy(&outside, &policy, PredicatePolicy::STRICT).unwrap_err(),
        ViaFabricationError::Layer(hyperpath::ViaLayerError::OutsideBoard)
    );
    assert_eq!(
        certify_via_fabrication_policy(
            &missing,
            &ViaFabricationPolicy::through_only(0, r(24), r(3), r(6)),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        ViaFabricationError::Layer(hyperpath::ViaLayerError::EmptyBoard)
    );
    assert_eq!(
        certify_via_fabrication_policy(
            &missing,
            &ViaFabricationPolicy::through_only(4, r(0), r(3), r(6)),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        ViaFabricationError::NonPositiveBoardThickness
    );
    assert_eq!(
        certify_via_fabrication_policy(
            &missing,
            &ViaFabricationPolicy::through_only(4, r(24), r(3), r(0)),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        ViaFabricationError::NonPositiveAspectRatio
    );
    assert_eq!(
        certify_via_fabrication_policy(
            &missing,
            &ViaFabricationPolicy::through_only(4, r(24), r(-1), r(6)),
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        ViaFabricationError::NegativeAnnularRing
    );
}

/// A unit-radius trace touches the five-unit land and clears the
/// unit-radius hole by four. Check both end layers and the interior.
/// Off the span even a missing drill is irrelevant. Within the span
/// a missing diameter leaves the drill rule unknown before net filtering.
#[test]
fn via_land_and_hole_use_distinct_radii_on_the_same_inclusive_span() {
    let via =
        strict_drilled_via!(NetId(2), TraceLayer(1), TraceLayer(3), p(5, 6), r(10), r(2)).unwrap();
    let missing =
        strict_new!(PcbViaStack; NetId(2), TraceLayer(1), TraceLayer(3), p(5, 6), r(10)).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for layer in 0..=4 {
            for net in [1, 2] {
                let wire = trace(net, layer, p(0, 0), p(10, 0), 2);
                let on_span = (1..=3).contains(&layer);
                let participating = on_span && net == 1;
                let land = check_trace_via_clearance(&wire, &via, &r(4), policy);
                let drill = check_trace_via_drill_clearance(&wire, &via, &r(4), policy);
                let unknown = check_trace_via_drill_clearance(&wire, &missing, &r(4), policy);
                assert_eq!(
                    land.status,
                    if participating {
                        ClearanceStatus::NoShortViolation
                    } else {
                        ClearanceStatus::NotApplicable
                    }
                );
                assert_eq!(
                    drill.status,
                    if participating {
                        ClearanceStatus::CertifiedClear
                    } else {
                        ClearanceStatus::NotApplicable
                    }
                );
                assert_eq!(
                    unknown.status,
                    if on_span {
                        ClearanceStatus::Unknown
                    } else {
                        ClearanceStatus::NotApplicable
                    }
                );
                assert_eq!(unknown.is_certified_clear(), !on_span);
                for result in [land, drill, unknown] {
                    assert_eq!(result.axis_gap, None);
                    assert_eq!(result.centerline_intersection, None);
                }
            }
        }
    }
}
