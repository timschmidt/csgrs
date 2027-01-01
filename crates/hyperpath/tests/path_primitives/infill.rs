//! Check bead centerlines and the direction and endpoints of alternating passes.

use super::*;

/// A bead width of two places the first centerline one unit inward. Check horizontal
/// pitches at 1, 3 and 5 and the first vertical span.
#[test]
fn rectangular_beads_returns_exact_centerlines() {
    let region = strict_new!(RectangularPocket; p(0, 0), p(10, 6)).unwrap();
    let report = rectangular_beads(
        &region,
        BeadFillAxis::Horizontal,
        r(2),
        r(2),
        8,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.beads.len(), 3);
    assert_eq!(report.stop, RectangularScheduleStop::GeometryExhausted);
    assert_eq!(report.beads[0].index, 0);
    assert_eq!(report.beads[0].pitch_position, r(1));
    assert_eq!(report.beads[0].segment.start(), &p(0, 1));
    assert_eq!(report.beads[0].segment.end(), &p(10, 1));
    assert_eq!(report.beads[1].pitch_position, r(3));
    assert_eq!(report.beads[2].pitch_position, r(5));

    let vertical_region = strict_new!(RectangularPocket; p(0, 0), p(10, 6)).unwrap();
    let vertical = rectangular_beads(
        &vertical_region,
        BeadFillAxis::Vertical,
        r(2),
        r(4),
        8,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(vertical.beads.len(), 3);
    assert_eq!(vertical.beads[0].segment.start(), &p(1, 0));
    assert_eq!(vertical.beads[0].segment.end(), &p(1, 6));
}

/// Zero width, spacing and count have distinct diagnostics. A positive count cap returns
/// the retained prefix with its limit flag.
#[test]
fn rectangular_beads_rejects_invalid_inputs_and_respects_limit() {
    let region = strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap();
    assert_eq!(
        rectangular_beads(
            &region,
            BeadFillAxis::Horizontal,
            r(0),
            r(1),
            1,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RectangularBeadError::NonPositiveBeadWidth
    );
    assert_eq!(
        rectangular_beads(
            &region,
            BeadFillAxis::Horizontal,
            r(1),
            r(0),
            1,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RectangularBeadError::NonPositiveSpacing
    );
    assert_eq!(
        rectangular_beads(
            &region,
            BeadFillAxis::Horizontal,
            r(1),
            r(1),
            0,
            PredicatePolicy::STRICT
        )
        .unwrap_err(),
        RectangularBeadError::ZeroMaxBeads
    );
    let limited = rectangular_beads(
        &region,
        BeadFillAxis::Horizontal,
        r(2),
        r(1),
        2,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(limited.beads.len(), 2);
    assert_eq!(limited.stop, RectangularScheduleStop::LimitReached);
}

/// Alternate the direction of three horizontal deposition spans and connect them first
/// on the right boundary and then on the left.
#[test]
fn rectangular_serpentine_infill_graph_links_exact_bead_endpoints() {
    let region = strict_new!(RectangularPocket; p(0, 0), p(10, 6)).unwrap();
    let graph = rectangular_serpentine_infill_graph(
        region.clone(),
        BeadFillAxis::Horizontal,
        r(2),
        r(2),
        8,
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(graph.region, region);
    assert_eq!(graph.beads.len(), 3);
    assert_eq!(graph.stop, RectangularScheduleStop::GeometryExhausted);
    assert_eq!(graph.deposition_segments.len(), 3);
    assert_eq!(graph.links.len(), 2);
    assert_eq!(graph.deposition_segments[0].start(), &p(0, 1));
    assert_eq!(graph.deposition_segments[0].end(), &p(10, 1));
    assert_eq!(graph.deposition_segments[1].start(), &p(10, 3));
    assert_eq!(graph.deposition_segments[1].end(), &p(0, 3));
    assert_eq!(graph.deposition_segments[2].start(), &p(0, 5));
    assert_eq!(graph.deposition_segments[2].end(), &p(10, 5));
    assert_eq!(graph.links[0].from_bead, 0);
    assert_eq!(graph.links[0].to_bead, 1);
    assert_eq!(graph.links[0].connector.start(), &p(10, 1));
    assert_eq!(graph.links[0].connector.end(), &p(10, 3));
    assert_eq!(graph.links[1].connector.start(), &p(0, 3));
    assert_eq!(graph.links[1].connector.end(), &p(0, 5));
}

/// A bead wider than the available pitch extent leaves the infill builder without a path
/// to link.
#[test]
fn rectangular_serpentine_infill_graph_rejects_empty_beads() {
    assert_eq!(
        rectangular_serpentine_infill_graph(
            strict_new!(RectangularPocket; p(0, 0), p(10, 1)).unwrap(),
            BeadFillAxis::Horizontal,
            r(2),
            r(2),
            8,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        InfillGraphError::EmptyBeads
    );
}

/// The third vertical pass reaches the far pitch limit. Only a larger cap
/// tests the fourth pitch. Both schedules must retain the same directed path.
#[test]
fn vertical_serpentine_stop_depends_on_testing_the_next_pitch() {
    let region = strict_new!(RectangularPocket; p(-2,1),p(8,7)).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let plan = |cap| {
            rectangular_serpentine_infill_graph(
                region.clone(),
                BeadFillAxis::Vertical,
                r(2),
                r(4),
                cap,
                policy,
            )
            .unwrap()
        };
        let capped = plan(3);
        let full = plan(4);
        assert_eq!(capped.stop, RectangularScheduleStop::LimitReached);
        assert_eq!(full.stop, RectangularScheduleStop::GeometryExhausted);
        assert_eq!(capped.beads, full.beads);
        assert_eq!(capped.deposition_segments, full.deposition_segments);
        assert_eq!(capped.links, full.links);
        assert_eq!(full.beads.len(), 3);
        assert_eq!(full.deposition_segments.len(), 3);
        for (i, (x, start, end)) in [(-1, 1, 7), (3, 7, 1), (7, 1, 7)].into_iter().enumerate() {
            assert_eq!(full.beads[i].index, i);
            assert_eq!(full.beads[i].pitch_position, r(x));
            assert_eq!(full.deposition_segments[i].start(), &p(x, start));
            assert_eq!(full.deposition_segments[i].end(), &p(x, end));
        }
        assert_eq!(full.links.len(), 2);
        for (i, link) in full.links.iter().enumerate() {
            assert_eq!((link.from_bead, link.to_bead), (i, i + 1));
            assert_eq!(link.connector.start(), full.deposition_segments[i].end());
            assert_eq!(
                link.connector.end(),
                full.deposition_segments[i + 1].start()
            );
        }
    }
}
