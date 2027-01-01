//! Exercise the distinction between carrier admission and board validation,
//! and preserve independent evidence of unequal geometry during routing.

use super::{fixture, p, symbolic::symbolic_zero};
use hypercircuit::{
    LayoutValidationIssue, PcbRouteSegment, Real, RoutingProblemReport, RoutingSolution,
    RoutingSolutionOmission, ViaId,
};
use hyperlattice::Point2;
use hyperlimit::{Escalation, PredicatePolicy, RefinementNeed};
use hyperpath::{
    ArcDirection, CubicBezier, DimensionError, ExplicitCircularArc, NetId, SpecctraRoute,
};

/// A directed quarter circle and a cubic that share the point (2, 1).
fn bend() -> [PcbRouteSegment; 2] {
    [
        ExplicitCircularArc::new(
            p(1, 1),
            Real::one(),
            p(1, 0),
            p(2, 1),
            ArcDirection::Ccw,
            PredicatePolicy::STRICT,
        )
        .unwrap()
        .into(),
        CubicBezier::new(p(2, 1), p(2, 2), p(3, 2), p(4, 2)).into(),
    ]
}

/// A curve-only route needs the same nonnegative width proof as a straight sweep.
/// The zero-width centerline is admissible geometry but cannot carry board copper.
#[test]
fn curve_width_admission() {
    let (circuit, mut layout) = fixture();
    let [arc, cubic] = bend();
    for segments in [vec![arc.clone()], vec![cubic.clone()], vec![arc, cubic]] {
        layout.routes[0].segments = segments;
        for (width, expected) in [
            (-Real::one(), DimensionError::Negative),
            (
                symbolic_zero(),
                DimensionError::Unresolved {
                    needed: RefinementNeed::RealRefinement,
                    stage: Escalation::Undecided,
                },
            ),
        ] {
            layout.routes[0].width = width;
            assert_eq!(
                layout.routes[0].to_hyperpath(NetId(7)).unwrap_err(),
                expected
            );
        }
        layout.routes[0].width = Real::zero();
        let lowered = layout.routes[0].to_hyperpath(NetId(7)).unwrap();
        assert_eq!(
            lowered.arcs().len() + lowered.beziers().len(),
            layout.routes[0].segments.len()
        );
        assert!(layout.validate(&circuit).issues.contains(
            &LayoutValidationIssue::NonPositiveRouteWidth(layout.routes[0].id.clone())
        ));
    }
}

/// An open x comparison cannot connect endpoints one unit apart in y.
#[test]
fn junction_inequality() {
    let (circuit, mut layout) = fixture();
    layout.routes[0].segments[1] = CubicBezier::new(
        Point2::new(Real::from(10) + symbolic_zero(), Real::from(6)),
        p(11, 6),
        p(12, 6),
        p(15, 8),
    )
    .into();
    assert_eq!(
        layout.validate(&circuit).issues,
        [LayoutValidationIssue::DisconnectedRoute(
            layout.routes[0].id.clone()
        )]
    );
}

/// An earlier source with an unresolved coordinate and a different y, land or drill
/// must neither block a later exact match nor donate its tented mask to a new via.
#[test]
fn via_inequality() {
    let (circuit, layout) = fixture();
    let mut handoff = RoutingProblemReport::from_layout(&circuit, &layout)
        .unwrap()
        .problem;
    let candidate = SpecctraRoute::with_vias(Vec::new(), handoff.existing.vias().to_vec());
    let original = &layout.vias[0];
    for (y, land, drill) in [(9, 2, 1), (8, 3, 1), (8, 2, 0)] {
        let mut unrelated = original.clone();
        unrelated.id = ViaId::new("other").unwrap();
        unrelated.center = Point2::new(Real::from(15) + symbolic_zero(), Real::from(y));
        unrelated.land_diameter = Real::from(land);
        unrelated.drill_diameter = Real::from(drill);
        handoff.existing_vias = vec![unrelated];
        let fresh = RoutingSolution::from_hyperpath(&handoff, &candidate).unwrap();
        assert_eq!(
            fresh.omissions,
            [RoutingSolutionOmission::ViaMaskIntentUnavailable(1)]
        );
        assert_eq!(fresh.vias[0].mask, hypercircuit::ViaMaskIntent::default());
        handoff.existing_vias.push(original.clone());
        let retained = RoutingSolution::from_hyperpath(&handoff, &candidate).unwrap();
        assert_eq!(retained.vias, layout.vias);
        assert!(retained.omissions.is_empty());
    }
}

/// A newly proposed via must not acquire the ID of a later matched source.
/// Reserve even a source that is absent from this particular candidate.
#[test]
fn fresh_via_ids_preserve_source_ownership() {
    let (circuit, mut layout) = fixture();
    layout.vias[0].id = ViaId::new("autoroute-via-1").unwrap();
    let mut problem = RoutingProblemReport::from_layout(&circuit, &layout)
        .unwrap()
        .problem;
    let mut reserved = layout.vias[0].clone();
    reserved.id = ViaId::new("autoroute-via-1-1").unwrap();
    reserved.center = p(23, 10);
    problem.existing_vias.push(reserved);
    let alias = problem.aliases.get(&layout.vias[0].net).unwrap();
    let mut new = layout.vias[0].clone();
    new.center = p(19, 6);
    let fresh = new.to_hyperpath(alias).unwrap();
    let source = problem.existing.vias()[0].clone();
    for vias in [vec![fresh.clone(), source], vec![fresh]] {
        let candidate = SpecctraRoute::with_vias(vec![], vias);
        let solution = RoutingSolution::from_hyperpath(&problem, &candidate).unwrap();
        assert_ne!(solution.vias[0].id, layout.vias[0].id);
        assert_eq!(solution.vias[0].id.as_str(), "autoroute-via-1-2");
        assert_eq!(solution.vias.len(), candidate.vias().len());
        assert_eq!(
            solution.vias[0].mask,
            hypercircuit::ViaMaskIntent::default()
        );
        if solution.vias.len() == 2 {
            assert_eq!(solution.vias[1], layout.vias[0]);
        }
        assert!(solution.replace_in(&layout).validate(&circuit).is_valid());
    }
}

/// Duplicate IDs within an externally edited proposal make appending ambiguous.
#[test]
fn append_rejects_duplicate_candidate_ids() {
    let (_, mut layout) = fixture();
    let routes = std::mem::take(&mut layout.routes);
    let vias = std::mem::take(&mut layout.vias);
    let duplicate = RoutingSolution {
        routes: vec![routes[0].clone(), routes[0].clone()],
        vias: vec![],
        omissions: vec![],
    };
    assert_eq!(
        duplicate.append_to(&layout),
        Err(hypercircuit::RoutingAdapterError::IdentityCollision(
            routes[0].id.as_str().to_owned()
        ))
    );
    let duplicate = RoutingSolution {
        routes: vec![],
        vias: vec![vias[0].clone(), vias[0].clone()],
        omissions: vec![],
    };
    assert_eq!(
        duplicate.append_to(&layout),
        Err(hypercircuit::RoutingAdapterError::IdentityCollision(
            vias[0].id.as_str().to_owned()
        ))
    );
}

/// An unresolved earlier source cannot be skipped in favor of a definite later match.
/// Preserve both identities, the first outstanding condition and its refinement request.
#[test]
fn source_precedence_requires_a_decision() {
    use hypercircuit::{RoutingAdapterError, ViaMatchCheck};
    let (circuit, layout) = fixture();
    let mut problem = RoutingProblemReport::from_layout(&circuit, &layout)
        .unwrap()
        .problem;
    let candidate = SpecctraRoute::with_vias(vec![], problem.existing.vias().to_vec());
    let later = layout.vias[0].clone();
    for check in [
        ViaMatchCheck::Center,
        ViaMatchCheck::LandDiameter,
        ViaMatchCheck::DrillDiameter,
    ] {
        let mut first = later.clone();
        first.id = ViaId::new("first").unwrap();
        first.mask = Default::default();
        match check {
            ViaMatchCheck::Center => first.center.x += symbolic_zero(),
            ViaMatchCheck::LandDiameter => first.land_diameter += symbolic_zero(),
            ViaMatchCheck::DrillDiameter => first.drill_diameter += symbolic_zero(),
        }
        problem.existing_vias = vec![first.clone(), later.clone()];
        assert_eq!(
            RoutingSolution::from_hyperpath(&problem, &candidate).unwrap_err(),
            RoutingAdapterError::IndeterminateCandidateVia {
                candidate: 0,
                existing: first.id,
                check,
                needed: RefinementNeed::RealRefinement,
                stage: Escalation::Undecided,
            }
        );
    }
    problem.existing_vias = vec![later.clone(), later.clone()];
    assert_eq!(
        RoutingSolution::from_hyperpath(&problem, &candidate).unwrap_err(),
        RoutingAdapterError::IdentityCollision(later.id.as_str().to_owned())
    );
}

/// A differing y coordinate certifies a nontrivial edge of a loop and an
/// artwork stroke. An uncertain join still cannot close the contour.
#[test]
fn edge_and_join_require_different_witnesses() {
    use hypercircuit::{BoardContour, LandPatternGraphicPrimitive};
    let (circuit, mut layout) = fixture();
    let start = p(0, 0);
    let end = Point2::new(symbolic_zero(), Real::one());
    layout.land_patterns[0].graphics[0].primitive = LandPatternGraphicPrimitive::Line {
        start: start.clone(),
        end: end.clone(),
    };
    assert!(layout.validate(&circuit).is_valid());
    let out = CubicBezier::new(start.clone(), p(1, 0), p(1, 1), end.clone());
    for (meeting, valid) in [(end, true), (p(0, 1), false)] {
        let back = CubicBezier::new(meeting, p(-1, 1), p(-1, 0), start.clone());
        let contour = BoardContour::from_segments(vec![out.clone().into(), back.into()]);
        assert_eq!(contour.is_valid(), valid);
    }
    let repeated = BoardContour::polygon(vec![p(0, 0), p(0, 0), p(1, 1)]).unwrap();
    assert!(!repeated.is_valid());
}

/// Empty geometry is a legal carrier, with the same width domain as any other route.
#[test]
fn empty_route_checks_its_width_before_lowering() {
    let (_, mut layout) = fixture();
    let route = &mut layout.routes[0];
    route.segments.clear();
    assert_eq!(
        route.to_hyperpath(NetId(7)).unwrap(),
        SpecctraRoute::default()
    );
    route.width = -Real::one();
    assert_eq!(route.to_hyperpath(NetId(7)), Err(DimensionError::Negative));
}

/// A path of many curved segments requires one certified width check.
#[cfg(feature = "dispatch-trace")]
#[test]
fn curve_width_is_checked_once() {
    use hyperreal::dispatch_trace;
    let (_, mut layout) = fixture();
    let route = &mut layout.routes[0];
    route.segments = bend().into_iter().cycle().take(128).collect();
    dispatch_trace::reset();
    let result = dispatch_trace::with_recording(|| route.to_hyperpath(NetId(7))).unwrap();
    let counts = dispatch_trace::take_trace();
    assert_eq!(result.arcs().len(), 64);
    assert_eq!(result.beziers().len(), 64);
    assert_eq!(
        counts.path_count("real", "certified_sign_until", "structural-facts"),
        1
    );
    assert_eq!(counts.correlation_summary().approximation_events, 0);
}
