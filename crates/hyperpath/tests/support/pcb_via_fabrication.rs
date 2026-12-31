//! Check drilled via transitions and fabrication decisions on integer board stacks.

use super::routing_inputs::{p, positive, r};

use hyperlimit::PredicatePolicy;
use hyperpath::{
    NetId, PcbViaStack, TraceLayer, ViaAnnularRingReport, ViaAspectRatioReport, ViaDrillIntent,
    ViaDrillPolicyClass, ViaFabricationAcceptance, ViaFabricationError, ViaFabricationPolicy,
    ViaLayerTransitionClass, certify_via_fabrication_policy,
};

/// Decode ten bytes, ignoring shorter inputs. Order the two layer indices
/// independently of the board size so the span can exceed the stack.
/// Always retain a drill, even at diameter zero. Check rejection before
/// uncertainty for both through-only and unrestricted transition policies.
pub(super) fn check(data: &[u8]) {
    if data.len() < 10 {
        return;
    }

    let board_layers = u16::from(data[0] % 8) + 1;
    let mut start = u16::from(data[1] % 8);
    let mut end = u16::from(data[2] % 8);
    if start > end {
        std::mem::swap(&mut start, &mut end);
    }
    let land = i64::from(data[3] % 80);
    let drill = i64::from(data[4] % 64);
    let board_thickness = positive(data[5], 96);
    let minimum = i64::from(data[6] % 24);
    let aspect = positive(data[7], 16);
    let intent = match data[8] % 3 {
        0 => ViaDrillIntent::Plated,
        1 => ViaDrillIntent::NonPlated,
        _ => ViaDrillIntent::Unspecified,
    };
    let allow_all = data[9] & 1 == 1;

    let via = PcbViaStack::with_drill_intent(
        NetId(1),
        TraceLayer(start),
        TraceLayer(end),
        p(0, 0),
        r(land),
        r(drill),
        intent,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let policy = if allow_all {
        ViaFabricationPolicy::all_transitions(
            board_layers,
            r(board_thickness),
            r(minimum),
            r(aspect),
        )
    } else {
        ViaFabricationPolicy::through_only(board_layers, r(board_thickness), r(minimum), r(aspect))
    };

    let result = certify_via_fabrication_policy(&via, &policy, PredicatePolicy::STRICT);
    if end >= board_layers {
        assert_eq!(
            result,
            Err(ViaFabricationError::Layer(
                hyperpath::ViaLayerError::OutsideBoard
            ))
        );
        return;
    }
    let report = result.expect("ordered span on a nonempty board");
    let transition = &report.transition_policy.transition;
    let span = end - start + 1;
    let class = match (span, start == 0, end + 1 == board_layers) {
        (1, _, _) => ViaLayerTransitionClass::SingleLayerLand,
        (_, true, true) => ViaLayerTransitionClass::ThroughVia,
        (_, false, false) => ViaLayerTransitionClass::BuriedVia,
        _ => ViaLayerTransitionClass::BlindVia,
    };
    let allowed = allow_all || (span > 1 && span == board_layers);
    assert_eq!(transition.start_layer, TraceLayer(start));
    assert_eq!(transition.end_layer, TraceLayer(end));
    assert_eq!(transition.board_layer_count, board_layers);
    assert_eq!(transition.spanned_layers, span);
    assert_eq!(transition.class, class);
    assert_eq!(report.transition_policy.allowed, allowed);
    assert_eq!(report.drill_policy.intent, intent);
    assert_eq!(report.drill_policy.drill_diameter, Some(r(drill)));
    assert_eq!(
        report.drill_policy.class,
        match intent {
            ViaDrillIntent::Plated => ViaDrillPolicyClass::PlatedCopperVia,
            ViaDrillIntent::NonPlated => ViaDrillPolicyClass::NonPlatedMechanicalHole,
            ViaDrillIntent::Unspecified => ViaDrillPolicyClass::UnspecifiedDrilledHole,
        }
    );
    let annular_ok = land >= drill + 2 * minimum;
    let aspect_ok = board_thickness <= drill * aspect;
    assert_eq!(
        report.aspect_ratio,
        if aspect_ok {
            ViaAspectRatioReport::Certified
        } else {
            ViaAspectRatioReport::Violation
        }
    );
    if intent == ViaDrillIntent::Plated {
        assert_eq!(
            report.drill_policy.annular_ring,
            Some(if annular_ok {
                ViaAnnularRingReport::Certified
            } else {
                ViaAnnularRingReport::Violation
            })
        );
    } else {
        assert_eq!(report.drill_policy.annular_ring, None);
    }
    let expected = if !allowed
        || !aspect_ok
        || (intent == ViaDrillIntent::Plated && !annular_ok)
        || (intent == ViaDrillIntent::NonPlated && span > 1)
    {
        ViaFabricationAcceptance::Rejected
    } else if intent == ViaDrillIntent::Unspecified {
        ViaFabricationAcceptance::Unknown
    } else {
        ViaFabricationAcceptance::Accepted
    };
    assert_eq!(report.acceptance, expected);
}
