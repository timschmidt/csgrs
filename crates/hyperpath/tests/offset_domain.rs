//! Domain and identity witnesses for exact local offsets and their circular sources.

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    ArcDirection, ArcOffsetError, BezierOffsetError, BezierParameter, CardinalPoint, CircularArc,
    CircularArcError, ExplicitCircularArc, LineOffsetError, LinePathSegment, OffsetSide,
    QuadraticBezier, offset_axis_aligned_segment, offset_cardinal_arc, offset_explicit_arc,
    offset_quadratic_bezier_sample,
};
use hyperreal::Real;

include!("../../hypersolve/tests/support/hidden_positive.rs");

/// Embed an integer Cartesian pair in the exact scalar domain.
fn point(x: i32, y: i32) -> Point2 {
    Point2::new(x.into(), y.into())
}

/// A subterminal negative distance cannot authorize motion to the opposite side of a line.
#[test]
fn line_offsets_require_a_certified_distance_sign() {
    let line = LinePathSegment::new(point(0, 1), point(3, 1), PredicatePolicy::STRICT).unwrap();
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        assert_eq!(
            offset_axis_aligned_segment(&line, -hidden_positive(), OffsetSide::Left, policy)
                .unwrap_err(),
            LineOffsetError::PredicateUnresolved
        );
    }
}

/// A negative distance must be refused before the concentric radius is constructed.
#[test]
fn circular_offsets_require_a_certified_distance_sign() {
    let start = CardinalPoint::East;
    let end = CardinalPoint::North;
    let cardinal = CircularArc::cardinal(
        point(0, 0),
        1.into(),
        start,
        end,
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let explicit = ExplicitCircularArc::new(
        point(0, 0),
        1.into(),
        point(1, 0),
        point(0, 1),
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        for side in [OffsetSide::Left, OffsetSide::Right] {
            assert_eq!(
                offset_cardinal_arc(&cardinal, -hidden_positive(), side, policy).unwrap_err(),
                ArcOffsetError::PredicateUnresolved
            );
            assert_eq!(
                offset_explicit_arc(&explicit, -hidden_positive(), side, policy).unwrap_err(),
                ArcOffsetError::PredicateUnresolved
            );
        }
    }
}

/// A regular sample with positive speed still needs a nonnegative distance.
#[test]
fn bezier_offsets_require_a_certified_distance_sign() {
    let curve = QuadraticBezier::new(point(0, 0), point(1, 0), point(2, 0));
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        assert_eq!(
            offset_quadratic_bezier_sample(
                &curve,
                BezierParameter::new(1, 2).unwrap(),
                -hidden_positive(),
                OffsetSide::Left,
                policy
            )
            .unwrap_err(),
            BezierOffsetError::PredicateUnresolved
        );
    }
}

/// A point segment has no unit normal, but a zero translation preserves its endpoint and facts.
#[test]
fn stationary_line_offset_is_an_identity_only_at_zero() {
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        let stationary = LinePathSegment::new(point(4, -2), point(4, -2), policy).unwrap();
        for side in [OffsetSide::Left, OffsetSide::Right] {
            let identity =
                offset_axis_aligned_segment(&stationary, Real::zero(), side, policy).unwrap();
            assert_eq!(identity.segment, stationary);
            assert_eq!(identity.side, side);
            assert_eq!(identity.distance, Real::zero());
            assert_eq!(
                offset_axis_aligned_segment(&identity.segment, 1.into(), side, policy).unwrap_err(),
                LineOffsetError::DegenerateSegment
            );
        }
    }
}

/// Source admission cannot classify a positive but unresolved radius as a collapsed circle.
#[test]
fn circular_radius_requires_a_certified_sign() {
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        let radius = hidden_positive();
        assert_eq!(
            CircularArc::cardinal(
                point(0, 0),
                radius.clone(),
                CardinalPoint::East,
                CardinalPoint::North,
                ArcDirection::Ccw,
                policy
            )
            .unwrap_err(),
            CircularArcError::PredicateUnresolved
        );
        assert_eq!(
            ExplicitCircularArc::new(
                point(0, 0),
                radius.clone(),
                Point2::new(radius.clone(), 0.into()),
                Point2::new(0.into(), radius),
                ArcDirection::Ccw,
                policy
            )
            .unwrap_err(),
            CircularArcError::PredicateUnresolved
        );
    }
}

/// A policy-qualified endpoint cannot supply an exact length or a certified subsequent offset.
#[test]
fn explicit_offsets_require_certified_source_incidence() {
    let outside = Point2::new(Real::one() + hidden_positive(), 0.into());
    for (start, end) in [(outside.clone(), point(0, 1)), (point(0, 1), outside)] {
        assert_eq!(
            ExplicitCircularArc::new(
                point(0, 0),
                1.into(),
                start.clone(),
                end.clone(),
                ArcDirection::Ccw,
                PredicatePolicy::STRICT
            )
            .unwrap_err(),
            CircularArcError::PredicateUnresolved,
        );
        let candidate = ExplicitCircularArc::new(
            point(0, 0),
            1.into(),
            start,
            end,
            ArcDirection::Ccw,
            PredicatePolicy::APPROXIMATE_512,
        )
        .unwrap();
        let facts = candidate.facts();
        assert!(!facts.has_certified_endpoints());
        let [off, on] = if candidate.start().y == Real::zero() {
            [facts.start_incidence, facts.end_incidence]
        } else {
            [facts.end_incidence, facts.start_incidence]
        };
        assert!(matches!(
            off,
            hyperlimit::PredicateOutcome::Decided {
                value: std::cmp::Ordering::Equal,
                certainty: hyperlimit::Certainty::Approximate,
                ..
            }
        ));
        assert!(matches!(on, hyperlimit::PredicateOutcome::Decided {
            value: std::cmp::Ordering::Equal, certainty, ..
        } if PredicatePolicy::STRICT.accepts(certainty)));
        assert!(candidate.certified_sweep_length().is_none());
        for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
            for distance in [Real::zero(), Real::one()] {
                assert_eq!(
                    offset_explicit_arc(&candidate, distance, OffsetSide::Right, policy)
                        .unwrap_err(),
                    ArcOffsetError::PredicateUnresolved
                );
            }
        }
    }
}

/// A terminal endpoint decision stays qualified through membership, pair queries and cell construction.
#[test]
fn terminal_incidence_cannot_seed_exact_arc_topology() {
    use hyperpath::{
        ExplicitArcIntersectionClass, ExplicitArcOverlapClass, ExplicitArcPointClassification,
        LineExplicitArcIntersectionClass, arrange_explicit_arcs,
        arrange_line_segments_with_explicit_arcs,
    };
    let origin = point(0, 0);
    let start = Point2::new(Real::one() + hidden_positive(), 0.into());
    let candidate = ExplicitCircularArc::new(
        origin.clone(),
        1.into(),
        start.clone(),
        start,
        ArcDirection::Ccw,
        PredicatePolicy::APPROXIMATE_512,
    )
    .unwrap();
    let full = ExplicitCircularArc::new(
        origin,
        1.into(),
        point(1, 0),
        point(1, 0),
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let diameter =
        LinePathSegment::new(point(-2, 0), point(2, 0), PredicatePolicy::STRICT).unwrap();
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        assert_eq!(
            candidate.classify_point(&point(0, 1), policy),
            ExplicitArcPointClassification::Unknown
        );
        assert_eq!(
            candidate.intersect_segment(&diameter, policy).class,
            LineExplicitArcIntersectionClass::Unknown
        );
        assert_eq!(
            candidate
                .intersect_axis_aligned_segment(&diameter, policy)
                .class,
            LineExplicitArcIntersectionClass::Unknown
        );
        for (a, b) in [(&candidate, &full), (&full, &candidate)] {
            assert_eq!(
                a.classify_same_circle_overlap(b, policy).class,
                ExplicitArcOverlapClass::Unknown
            );
            assert_eq!(
                a.intersect_arc(b, policy).class,
                ExplicitArcIntersectionClass::Unknown
            );
        }
        let arcs = [full.clone(), candidate.clone()];
        assert_eq!(
            arrange_explicit_arcs(&arcs, policy).unwrap_err(),
            hyperpath::ExplicitArcArrangementError::UncertifiedArc { arc: 1 }
        );
        assert_eq!(
            arrange_line_segments_with_explicit_arcs(&[], &arcs, policy).unwrap_err(),
            hyperpath::LineArrangementError::UncertifiedArc { arc: 1 }
        );
    }
}

/// Even a fully certified full turn needs a certified radius comparison for each new query point.
#[test]
fn terminal_incidence_cannot_put_a_new_point_on_a_certified_arc() {
    let circle = ExplicitCircularArc::new(
        point(0, 0),
        1.into(),
        point(1, 0),
        point(1, 0),
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let outside = Point2::new(Real::one() + hidden_positive(), 0.into());
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        assert_eq!(
            circle.classify_point(&outside, policy),
            hyperpath::ExplicitArcPointClassification::Unknown
        );
        assert_eq!(
            circle.classify_point(&point(0, 1), policy),
            hyperpath::ExplicitArcPointClassification::OnArc
        );
    }
}

/// Equal radii and an unresolved center separation cannot establish different supports.
#[test]
fn unknown_circle_identity_preserves_the_overlap_blocker() {
    let full = |x: Real| {
        let pole = Point2::new(x.clone(), 1.into());
        ExplicitCircularArc::new(
            Point2::new(x, 0.into()),
            1.into(),
            pole.clone(),
            pole,
            ArcDirection::Ccw,
            PredicatePolicy::STRICT,
        )
        .unwrap()
    };
    let first = full(0.into());
    let second = full(hidden_positive());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_eq!(
            first.classify_same_circle_overlap(&second, policy).class,
            hyperpath::ExplicitArcOverlapClass::Unknown
        );
    }
}

/// Closed cardinal sweeps are unions of four open quadrants and their incident poles.
/// Compare both orientations and all endpoint pairs with this independent finite set oracle.
#[test]
fn same_circle_overlap_matches_closed_quadrant_sets() {
    use hyperpath::ExplicitArcOverlapClass as Class;
    let poles = [point(1, 0), point(0, 1), point(-1, 0), point(0, -1)];
    let mut cases = Vec::new();
    for (start, a) in poles.iter().enumerate() {
        for (end, b) in poles.iter().enumerate() {
            for direction in [ArcDirection::Ccw, ArcDirection::Cw] {
                let arc = ExplicitCircularArc::new(
                    point(0, 0),
                    1.into(),
                    a.clone(),
                    b.clone(),
                    direction,
                    PredicatePolicy::STRICT,
                )
                .unwrap();
                let mut quadrants = 0u8;
                let mut vertices = 1u8 << start;
                let mut at = start;
                loop {
                    let next = (at + if direction == ArcDirection::Ccw { 1 } else { 3 }) % 4;
                    quadrants |= 1
                        << if direction == ArcDirection::Ccw {
                            at
                        } else {
                            next
                        };
                    vertices |= 1 << next;
                    at = next;
                    if at == end {
                        break;
                    }
                }
                cases.push((arc, quadrants, vertices));
            }
        }
    }
    for (a, qa, va) in &cases {
        for (b, qb, vb) in &cases {
            let expected = if qa == qb {
                Class::Equal
            } else if qa & qb == *qb {
                Class::FirstCoversSecond
            } else if qa & qb == *qa {
                Class::SecondCoversFirst
            } else if qa & qb != 0 {
                Class::Overlap
            } else if va & vb != 0 {
                Class::EndpointTouch
            } else {
                Class::Disjoint
            };
            let mut shared = Vec::new();
            for endpoint in [a.start(), a.end()] {
                if (endpoint == b.start() || endpoint == b.end()) && !shared.contains(endpoint) {
                    shared.push(endpoint.clone());
                }
            }
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                let report = a.classify_same_circle_overlap(b, policy);
                assert_eq!(
                    report.class, expected,
                    "quadrant masks {qa:04b} and {qb:04b}"
                );
                assert_eq!(report.shared_endpoints, shared);
            }
        }
    }
}

/// A route may return its original line for exactly zero extra length only.
/// The positive length in this fixture cannot be certified at the available precision.
#[test]
fn meanders_do_not_drop_a_nonzero_detour_before_offsetting() {
    use hyperpath::{
        MeanderError, alternating_detour_meander, keepout_aware_detour_meander,
        multi_detour_meander, nonuniform_detour_meander, obstacle_aware_detour_meander,
        single_detour_meander,
    };
    let source = LinePathSegment::new(point(0, 0), point(4, 0), PredicatePolicy::STRICT).unwrap();
    let side = OffsetSide::Left;
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        let h = hidden_positive();
        for error in [
            single_detour_meander(&source, h.clone(), side, policy).unwrap_err(),
            multi_detour_meander(&source, h.clone(), 2, side, policy).unwrap_err(),
            alternating_detour_meander(&source, h.clone(), 2, side, policy).unwrap_err(),
            nonuniform_detour_meander(&source, vec![h.clone(), 1.into()], side, policy)
                .unwrap_err(),
            obstacle_aware_detour_meander(&source, h.clone(), 2, side, vec![], policy).unwrap_err(),
            keepout_aware_detour_meander(&source, h, 2, side, vec![], policy).unwrap_err(),
        ] {
            assert_eq!(error, MeanderError::PredicateUnresolved);
        }
        let identity = single_detour_meander(&source, Real::zero(), side, policy).unwrap();
        assert_eq!(identity.segments, vec![source.clone()]);
    }
}

/// The exact scalar can encode this many bumps, but their segment and slot arrays cannot fit.
#[test]
fn unaddressable_meander_buffers_fail_before_generating_bumps() {
    use hyperpath::{
        MeanderError, classify_meander_placement_slots,
        classify_meander_placement_slots_with_keepouts, multi_detour_meander,
    };
    let policy = PredicatePolicy::STRICT;
    let source = LinePathSegment::new(point(0, 0), point(4, 0), policy).unwrap();
    let side = OffsetSide::Left;
    let count = i64::MAX as u64;
    assert_eq!(
        multi_detour_meander(&source, 1.into(), count, side, policy).unwrap_err(),
        MeanderError::BumpCountTooLarge
    );
    assert_eq!(
        classify_meander_placement_slots(&source, 1.into(), count, side, vec![], policy)
            .unwrap_err(),
        MeanderError::BumpCountTooLarge
    );
    assert_eq!(
        classify_meander_placement_slots_with_keepouts(
            &source,
            1.into(),
            count,
            side,
            vec![],
            policy
        )
        .unwrap_err(),
        MeanderError::BumpCountTooLarge
    );
    let retry = multi_detour_meander(&source, 2.into(), 2, side, policy).unwrap();
    assert_eq!(retry.segments.len(), 6);
    assert_eq!(retry.segments.first().unwrap().start(), source.start());
    assert_eq!(retry.segments.last().unwrap().end(), source.end());
}

/// Reuse the layout-selective allocator in this test executable to exercise refusal and retry.
#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;

/// The full segment-array request is fallible even when its byte layout fits the target.
#[test]
fn a_refused_detour_buffer_reports_its_size_and_can_be_retried() {
    use hyperpath::{MeanderError, multi_detour_meander};
    use std::alloc::Layout;
    let policy = PredicatePolicy::STRICT;
    let source = LinePathSegment::new(point(0, 0), point(7, 0), policy).unwrap();
    let segments = 21;
    let layout = Layout::array::<LinePathSegment>(segments).unwrap();
    let build = || multi_detour_meander(&source, 14.into(), 7, OffsetSide::Left, policy);
    assert_eq!(
        test_allocation::refuse(Some(layout), 0, build).unwrap_err(),
        MeanderError::StorageUnavailable {
            elements: segments,
            element_bytes: size_of::<LinePathSegment>(),
        }
    );
    let retry = build().unwrap();
    assert_eq!(retry.segments.len(), segments);
    assert_eq!(retry.amplitude, Real::one());
}

/// A shortening can satisfy the length equation but violates the extension
/// variable's lower bound. Replay must certify both claims explicitly.
#[test]
fn a_negative_length_extension_cannot_certify_a_shorter_target() {
    use hyperpath::{certify_length_extension, length_match_problem};
    let model = length_match_problem(4.into(), 3.into(), (-1).into());
    let report = certify_length_extension(&model);
    assert!(report.has_certified_violation());
    assert_eq!(report.certified_satisfied_rows, 1);
    assert_eq!(report.certified_violation_rows, 1);
    for extra in [0, 1] {
        let model = length_match_problem(4.into(), (4 + extra).into(), extra.into());
        assert!(certify_length_extension(&model).all_satisfied());
    }
}

/// The public segment list can change after construction. Neither the
/// proposal alone nor the measured length alone certifies both equalities.
#[test]
fn target_replay_checks_each_retained_meander_walk() {
    use hyperpath::{
        MeanderError, multi_detour_meander, nonuniform_detour_meander, single_detour_meander,
    };
    let side = OffsetSide::Left;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let source = LinePathSegment::new(point(0, 0), point(4, 0), policy).unwrap();
        let mut single = single_detour_meander(&source, 2.into(), side, policy).unwrap();
        let mut multi = multi_detour_meander(&source, 2.into(), 2, side, policy).unwrap();
        let mut uneven =
            nonuniform_detour_meander(&source, vec![0.into(), 1.into()], side, policy).unwrap();
        for report in [
            single.certify_target_length(6.into(), policy),
            multi.certify_target_length(6.into(), policy),
            uneven.certify_target_length(6.into(), policy),
        ] {
            assert!(report.unwrap().all_satisfied());
        }
        single.segments = vec![source.clone()];
        multi.segments = vec![source.clone()];
        uneven.segments = vec![source];
        for target in [4, 6] {
            for report in [
                single.certify_target_length(target.into(), policy),
                multi.certify_target_length(target.into(), policy),
                uneven.certify_target_length(target.into(), policy),
            ] {
                assert!(report.unwrap().has_certified_violation());
            }
        }
        multi.segments.clear();
        assert_eq!(multi.exact_axis_length(policy).unwrap(), Real::zero());
        let empty = multi.certify_target_length(6.into(), policy).unwrap();
        assert_eq!(empty.certified_satisfied_rows, 2);
        assert_eq!(empty.certified_violation_rows, 1);
        multi.segments = vec![LinePathSegment::new(point(0, 0), point(3, 4), policy).unwrap()];
        assert_eq!(
            multi.certify_target_length(6.into(), policy).unwrap_err(),
            MeanderError::UnsupportedSourceGeometry
        );
    }
}

/// Route emission reserves side choices independently of slot reports.
/// A refused buffer must not publish a partial route or prevent a retry.
#[test]
fn a_refused_meander_side_buffer_can_be_retried() {
    use hyperpath::{MeanderError, keepout_aware_detour_meander};
    use std::alloc::Layout;
    let policy = PredicatePolicy::STRICT;
    let source = LinePathSegment::new(point(0, 0), point(17, 0), policy).unwrap();
    let build =
        || keepout_aware_detour_meander(&source, 34.into(), 17, OffsetSide::Left, vec![], policy);
    let layout = Layout::array::<OffsetSide>(17).unwrap();
    assert_eq!(
        test_allocation::refuse(Some(layout), 0, build).unwrap_err(),
        MeanderError::StorageUnavailable {
            elements: 17,
            element_bytes: size_of::<OffsetSide>()
        }
    );
    let retry = build().unwrap();
    assert_eq!(retry.selected_sides, [OffsetSide::Left; 17]);
    assert_eq!(retry.meander.segments.len(), 51);
    assert!(
        retry
            .meander
            .certify_target_length(51.into(), policy)
            .unwrap()
            .all_satisfied()
    );
}

/// Squaring a nonzero component can hide its sign at the predicate floor.
/// The tangent still points right, so a unit left offset points north.
#[test]
fn tiny_axial_offset_uses_the_component_direction() {
    let start = BezierParameter::new(0, 1).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let x = hidden_positive() + Real::from(2).powi_i64(-350).unwrap();
        let curve = QuadraticBezier::new(point(0, 0), Point2::new(x, Real::zero()), point(1, 1));
        let sample =
            offset_quadratic_bezier_sample(&curve, start, 1.into(), OffsetSide::Left, policy)
                .unwrap();
        assert_eq!(sample.offset_point.unwrap(), point(0, 1));
    }
}

/// A known nonzero x component proves regularity even when neither
/// the y component nor the sum of squares separates from zero.
#[test]
fn tiny_oblique_offset_retains_the_differential() {
    let start = BezierParameter::new(0, 1).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let x = Real::from(2).powi_i64(-2048).unwrap();
        let curve = QuadraticBezier::new(
            point(0, 0),
            Point2::new(x.clone(), hidden_positive()),
            point(1, 1),
        );
        let sample =
            offset_quadratic_bezier_sample(&curve, start, 1.into(), OffsetSide::Left, policy)
                .unwrap();
        assert_eq!(sample.tangent.x, x * Real::from(2));
        assert_eq!(sample.normal.y, sample.tangent.x);
        assert_eq!(sample.normal.x, -sample.tangent.y);
        // The trigonometric identity leaves exactly x in the second
        // coordinate. Each positive magnitude must enclose sqrt(1/2).
        // Allow 2048 bits for the reciprocal scale before checking width.
        let displaced = sample.offset_point.unwrap();
        for component in [-displaced.x, displaced.y] {
            let [lo, hi] = component.certified_dyadic_interval(-2176).unwrap();
            let half = hyperreal::Rational::fraction(1, 2).unwrap();
            assert!(lo > hyperreal::Rational::from(0));
            assert!(&lo * &lo <= half && &hi * &hi >= half);
            assert!(hi - lo < hyperreal::Rational::fraction(1, 1 << 48).unwrap());
        }
    }
}

/// Use the cubic and both higher degree carriers with a tiny signed
/// vertical derivative. Each side must follow the original traversal.
#[test]
fn rescaled_offsets_preserve_orientation_across_degrees() {
    use hyperpath::{
        CubicBezier, HigherOrderBezier, offset_cubic_bezier_sample,
        offset_higher_order_bezier_sample,
    };
    let start = BezierParameter::new(0, 1).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for dy in [-1, 1] {
            let y = (hidden_positive() + Real::from(2).powi_i64(-350).unwrap()) * Real::from(dy);
            let control = Point2::new(Real::zero(), y);
            for n in 3..=5 {
                let mut controls = vec![point(0, 0); n + 1];
                controls[1] = control.clone();
                for (side, dx) in [(OffsetSide::Left, -dy), (OffsetSide::Right, dy)] {
                    let sample = if n == 3 {
                        let c = CubicBezier::new(
                            point(0, 0),
                            control.clone(),
                            point(0, 0),
                            point(0, 0),
                        );
                        offset_cubic_bezier_sample(&c, start, 3.into(), side, policy)
                    } else {
                        let h = HigherOrderBezier::new(controls.clone()).unwrap();
                        offset_higher_order_bezier_sample(&h, start, 3.into(), side, policy)
                    }
                    .unwrap();
                    assert_eq!(sample.offset_point.unwrap(), point(3 * dx, 0));
                }
            }
        }
    }
}

/// Identity, rejection and a regular sample must leave normalization
/// lazy until a positive distance and nonzero speed have both been proved.
#[cfg(feature = "dispatch-trace")]
#[test]
fn ordinary_offset_dispatch_only_normalizes_regular_motion() {
    use hyperreal::dispatch_trace;
    let t = BezierParameter::new(1, 2).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (step, distance, orders, roots) in [
            (1, 1, 1, 1),
            (1, 0, 0, 0),
            (0, 0, 0, 0),
            (0, 1, 1, 0),
            (1, -1, 0, 0),
        ] {
            let q = QuadraticBezier::new(point(0, 0), point(step, 0), point(2 * step, 0));
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(|| {
                offset_quadratic_bezier_sample(&q, t, distance.into(), OffsetSide::Left, policy)
            });
            let trace = dispatch_trace::take_trace();
            match (step, distance) {
                (_, -1) => assert_eq!(result.unwrap_err(), BezierOffsetError::NegativeDistance),
                (0, 1) => assert_eq!(result.unwrap_err(), BezierOffsetError::DegenerateTangent),
                _ => assert_eq!(result.unwrap().offset_point.unwrap(), point(step, distance)),
            }
            assert_eq!(trace.operation_count("hyperlimit", "compare_reals"), orders);
            assert_eq!(
                trace.operation_count("hyperlimit", "resolve_real_sign_direct"),
                1
            );
            assert_eq!(trace.operation_count("real", "sqrt"), roots);
            assert_eq!(trace.correlation_summary().approximation_events, 0);
        }
    }
}

/// The left and right candidates have the same squared distance and
/// zero tangent component. Only the requested side passes the third row.
#[test]
fn oblique_offsets_replay_the_selected_normal_in_hypersolve() {
    use hypersolve::{Problem, SolverPoint2, certify_candidate, context_from_problem};
    let curve = QuadraticBezier::new(point(0, 0), point(3, 4), point(6, 8));
    let t = BezierParameter::new(1, 2).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (side, expected, opposite) in [
            (OffsetSide::Left, point(-1, 7), point(7, 1)),
            (OffsetSide::Right, point(7, 1), point(-1, 7)),
        ] {
            let sample = offset_quadratic_bezier_sample(&curve, t, 5.into(), side, policy).unwrap();
            let displaced = sample.offset_point.unwrap();
            assert_eq!(displaced, expected);
            for (candidate, accepted) in [(displaced, true), (opposite, false)] {
                let mut problem = Problem::default();
                let bindings = SolverPoint2::new(
                    problem.add_variable("x", candidate.x),
                    problem.add_variable("y", candidate.y),
                );
                let model = hyperpath::bezier_offset_sample_constraints(
                    "oblique",
                    bindings,
                    sample.point.clone(),
                    sample.tangent.clone(),
                    sample.normal.clone(),
                    sample.offset_distance_squared.clone(),
                );
                for row in model.constraints {
                    problem.add_constraint(row);
                }
                let report = certify_candidate(&problem.analyze(), &context_from_problem(&problem));
                assert_eq!(report.rows.len(), 3);
                assert_eq!(report.all_satisfied(), accepted);
                assert!(
                    report.rows[..2]
                        .iter()
                        .all(|row| row.status.is_certified_satisfied())
                );
                assert_eq!(report.rows[2].status.is_certified_violation(), !accepted);
            }
        }
    }
}

/// The number of controls selects the Bernstein basis even for a
/// constant polynomial. Every other count must be rejected before indexing.
#[test]
fn higher_degree_construction_uses_the_control_count() {
    use hyperpath::{HigherOrderBezier, HigherOrderBezierError};
    for count in 0..=8 {
        let candidate = HigherOrderBezier::new(vec![point(7, 2); count]);
        if count == 5 || count == 6 {
            let curve = candidate.unwrap();
            assert_eq!(curve.facts().degree, count - 1);
            assert!(curve.facts().known_degenerate);
            let t = BezierParameter::new(i64::MAX, u64::MAX).unwrap();
            assert_eq!(curve.eval(t), point(7, 2));
            assert_eq!(curve.derivative(t), point(0, 0));
        } else {
            assert_eq!(
                candidate.unwrap_err(),
                HigherOrderBezierError::UnsupportedDegree
            );
        }
    }
}

/// A certified point segment has no direction. Its stored coordinate
/// orders already prove collapse before any normal can be chosen.
#[cfg(feature = "dispatch-trace")]
#[test]
fn collapsed_offset_uses_the_endpoint_certificate() {
    use hyperreal::dispatch_trace;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let p = Point2::new(Real::pi(), hidden_positive());
        let source = LinePathSegment::new(p.clone(), p, policy).unwrap();
        assert_eq!(
            source.facts().endpoint_order,
            [std::cmp::Ordering::Equal; 2]
        );
        for side in [OffsetSide::Left, OffsetSide::Right] {
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(|| {
                offset_axis_aligned_segment(&source, Real::one(), side, policy)
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(result.unwrap_err(), LineOffsetError::DegenerateSegment);
            assert_eq!(trace.operation_count("hyperlimit", "compare_reals"), 0);
            assert_eq!(trace.correlation_summary().approximation_events, 0);
        }
    }
}

/// Identity preserves the authored endpoints and all admission receipts.
/// Neither traversal needs a new radius proof or endpoint comparison.
#[cfg(feature = "dispatch-trace")]
#[test]
fn circular_identity_retains_the_original_certificate() {
    use hyperreal::dispatch_trace;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for direction in [ArcDirection::Ccw, ArcDirection::Cw] {
            let center = point(2, -3);
            let cardinal = CircularArc::cardinal(
                center.clone(),
                5.into(),
                CardinalPoint::West,
                CardinalPoint::West,
                direction,
                policy,
            )
            .unwrap();
            let explicit = ExplicitCircularArc::new(
                center,
                5.into(),
                point(5, 1),
                point(-2, 0),
                direction,
                policy,
            )
            .unwrap();
            for side in [OffsetSide::Left, OffsetSide::Right] {
                dispatch_trace::reset();
                let (a, b) = dispatch_trace::with_recording(|| {
                    (
                        offset_cardinal_arc(&cardinal, Real::zero(), side, policy).unwrap(),
                        offset_explicit_arc(&explicit, Real::zero(), side, policy).unwrap(),
                    )
                });
                let trace = dispatch_trace::take_trace();
                assert_eq!(a.arc, cardinal);
                assert_eq!(b.arc, explicit);
                assert_eq!((a.side, b.side), (side, side));
                assert_eq!((a.distance, b.distance), (Real::zero(), Real::zero()));
                assert_eq!(trace.operation_count("hyperlimit", "compare_reals"), 0);
                assert_eq!(
                    trace.operation_count("hyperlimit", "resolve_real_sign_direct"),
                    2
                );
                assert_eq!(trace.operation_count("real", "div"), 0);
                assert_eq!(trace.correlation_summary().approximation_events, 0);
            }
        }
    }
}

/// Positive extra length needs a parallel run. A point cannot supply
/// its normal, and the routing layer must preserve that cause.
#[test]
fn point_meander_preserves_the_offset_failure() {
    use hyperpath::{MeanderError, single_detour_meander};
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let source = LinePathSegment::new(point(3, 5), point(3, 5), policy).unwrap();
        for side in [OffsetSide::Left, OffsetSide::Right] {
            assert_eq!(
                single_detour_meander(&source, Real::one(), side, policy).unwrap_err(),
                MeanderError::Offset(LineOffsetError::DegenerateSegment)
            );
        }
    }
}

/// Check error transport directly. A refusal to divide does not imply
/// that either of the positive denominators is mathematically zero.
#[test]
fn scalar_refusals_remain_inspectable_after_wrapping() {
    use hyperpath::RationalQuadraticBezierError;
    use hyperreal::Problem;
    use std::error::Error;
    let arc = ArcOffsetError::EndpointScaleFailed(Problem::UnknownZero);
    let curve = RationalQuadraticBezierError::DenominatorFailure(Problem::UnknownZero);
    for error in [&arc as &dyn Error, &curve] {
        assert_eq!(
            error.source().unwrap().downcast_ref::<Problem>(),
            Some(&Problem::UnknownZero)
        );
        assert!(
            error
                .to_string()
                .contains(&Problem::UnknownZero.to_string())
        );
    }
    let cause = CircularArcError::PredicateUnresolved;
    assert_eq!(
        ArcOffsetError::InvalidArc(cause)
            .source()
            .unwrap()
            .downcast_ref::<CircularArcError>(),
        Some(&cause)
    );
    assert!(ArcOffsetError::RadiusWouldCollapse.source().is_none());
    assert!(
        RationalQuadraticBezierError::NegativeWeight
            .source()
            .is_none()
    );
}

/// Wrapping rectangles for the shared keepout test requires a separate
/// array. Refusal must leave no partial placement and allow retry.
#[test]
fn a_refused_rectangle_copy_returns_the_requested_layout() {
    use hyperpath::{
        MeanderError, MeanderKeepout, MeanderObstacle, classify_meander_placement_slots,
    };
    let policy = PredicatePolicy::STRICT;
    let base = LinePathSegment::new(point(0, 0), point(10, 0), policy).unwrap();
    let obstacle = MeanderObstacle {
        min: point(0, 2),
        max: point(1, 3),
    };
    let count = 17;
    let layout = std::alloc::Layout::array::<MeanderKeepout>(count).unwrap();
    let obstacles = vec![obstacle.clone(); count];
    let build = |rectangles| {
        classify_meander_placement_slots(&base, 1.into(), 1, OffsetSide::Left, rectangles, policy)
    };
    assert_eq!(
        test_allocation::refuse(Some(layout), 0, || build(obstacles)).unwrap_err(),
        MeanderError::StorageUnavailable {
            elements: count,
            element_bytes: size_of::<MeanderKeepout>(),
        }
    );
    let report = build(vec![obstacle; count]).unwrap();
    assert_eq!(report.obstacles.len(), count);
    assert_eq!(report.slots[0].selected_side, Some(OffsetSide::Left));
}
