//! Distinguish admissible rectangular insets from rings that can be linked.

use super::*;

/// A 20 by 12 pocket fits insets two and five. Verify both corner pairs and the
/// geometric stop before the next step of three.
#[test]
fn rectangular_pocket_rings_returns_exact_insets() {
    let pocket = strict_new!(RectangularPocket; p(0, 0), p(20, 12)).unwrap();
    let report = rectangular_pocket_rings(&pocket, r(2), r(3), 8, PredicatePolicy::STRICT).unwrap();

    assert_eq!(report.rings.len(), 2);
    assert_eq!(report.stop, RectangularScheduleStop::GeometryExhausted);
    assert_eq!(report.rings[0].index, 0);
    assert_eq!(report.rings[0].inset, r(2));
    assert_eq!(report.rings[0].min, p(2, 2));
    assert_eq!(report.rings[0].max, p(18, 10));
    assert_eq!(report.rings[1].index, 1);
    assert_eq!(report.rings[1].inset, r(5));
    assert_eq!(report.rings[1].min, p(5, 5));
    assert_eq!(report.rings[1].max, p(15, 7));
    assert_eq!(pocket.width(), r(20));
    assert_eq!(pocket.height(), r(12));
    assert!(pocket.exact_facts().all_exact_rational);
}

/// Separate reversed bounds and invalid tool, step and count inputs from a valid
/// schedule truncated after two rings.
#[test]
fn rectangular_pocket_rings_rejects_invalid_inputs_and_respects_limit() {
    assert_eq!(
        strict_new!(RectangularPocket; p(10, 0), p(0, 10)).unwrap_err(),
        RectangularPocketError::UnorderedBounds
    );
    let pocket = strict_new!(RectangularPocket; p(0, 0), p(100, 100)).unwrap();
    assert_eq!(
        rectangular_pocket_rings(&pocket, r(-1), r(1), 1, PredicatePolicy::STRICT).unwrap_err(),
        PocketRingError::NegativeToolRadius
    );
    assert_eq!(
        rectangular_pocket_rings(&pocket, r(1), r(0), 1, PredicatePolicy::STRICT).unwrap_err(),
        PocketRingError::NonPositiveStepover
    );
    assert_eq!(
        rectangular_pocket_rings(&pocket, r(1), r(1), 0, PredicatePolicy::STRICT).unwrap_err(),
        PocketRingError::ZeroMaxRings
    );
    let limited =
        rectangular_pocket_rings(&pocket, r(1), r(1), 2, PredicatePolicy::STRICT).unwrap();
    assert_eq!(limited.rings.len(), 2);
    assert_eq!(limited.stop, RectangularScheduleStop::LimitReached);
}

/// Trace all four directed sides of the first square and both legs of the
/// horizontal-then-vertical link to the next minimum corner.
#[test]
fn rectangular_pocket_link_graph_emits_retained_ring_segments_and_doglegs() {
    let pocket = strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap();
    let graph =
        rectangular_pocket_link_graph(pocket.clone(), r(1), r(2), 2, PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(graph.pocket, pocket);
    assert_eq!(graph.rings.len(), 2);
    assert_eq!(graph.stop, RectangularScheduleStop::LimitReached);
    assert_eq!(graph.ring_segments.len(), 8);
    assert_eq!(graph.links.len(), 2);
    assert_eq!(graph.ring_segments[0].ring_index, 0);
    assert_eq!(graph.ring_segments[0].side, PocketRingSide::MinY);
    assert_eq!(graph.ring_segments[0].segment.start(), &p(1, 1));
    assert_eq!(graph.ring_segments[0].segment.end(), &p(9, 1));
    assert_eq!(graph.ring_segments[1].side, PocketRingSide::MaxX);
    assert_eq!(graph.ring_segments[1].segment.start(), &p(9, 1));
    assert_eq!(graph.ring_segments[1].segment.end(), &p(9, 9));
    assert_eq!(graph.ring_segments[2].side, PocketRingSide::MaxY);
    assert_eq!(graph.ring_segments[2].segment.start(), &p(9, 9));
    assert_eq!(graph.ring_segments[2].segment.end(), &p(1, 9));
    assert_eq!(graph.ring_segments[3].side, PocketRingSide::MinX);
    assert_eq!(graph.ring_segments[3].segment.start(), &p(1, 9));
    assert_eq!(graph.ring_segments[3].segment.end(), &p(1, 1));

    assert_eq!(graph.links[0].from_ring, 0);
    assert_eq!(graph.links[0].to_ring, 1);
    assert_eq!(graph.links[0].leg_index, 0);
    assert_eq!(graph.links[0].segment.start(), &p(1, 1));
    assert_eq!(graph.links[0].segment.end(), &p(3, 1));
    assert_eq!(graph.links[1].leg_index, 1);
    assert_eq!(graph.links[1].segment.start(), &p(3, 1));
    assert_eq!(graph.links[1].segment.end(), &p(3, 3));
}

/// An oversized tool yields no rings. An exactly fitting tool yields a collapsed ring
/// that the link builder rejects separately.
#[test]
fn rectangular_pocket_link_graph_rejects_empty_and_collapsed_rings() {
    assert_eq!(
        rectangular_pocket_link_graph(
            strict_new!(RectangularPocket; p(0, 0), p(2, 2)).unwrap(),
            r(2),
            r(1),
            4,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        PocketLinkGraphError::EmptyRings
    );

    assert_eq!(
        rectangular_pocket_link_graph(
            strict_new!(RectangularPocket; p(0, 0), p(10, 10)).unwrap(),
            r(5),
            r(1),
            1,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        PocketLinkGraphError::DegenerateRing
    );
}

/// The graph error must preserve the underlying ring scheduler's negative-radius
/// diagnosis.
#[test]
fn rectangular_pocket_link_graph_reports_ring_input_errors() {
    assert_eq!(
        rectangular_pocket_link_graph(
            strict_new!(RectangularPocket; p(0, 0), p(2, 2)).unwrap(),
            r(-1),
            r(1),
            4,
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        PocketLinkGraphError::Rings(PocketRingError::NegativeToolRadius)
    );
}

/// Inset five leaves a point in a square and a segment in a taller pocket.
/// A two-ring cap stops before either collapse. Raising the cap lets the
/// scheduler retain the closed inset but prevents linking the whole schedule.
#[test]
fn collapsed_last_inset_invalidates_an_otherwise_linkable_schedule() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for height in [10, 12] {
            let pocket = strict_new!(RectangularPocket; p(0,0),p(10,height)).unwrap();
            let prefix =
                rectangular_pocket_link_graph(pocket.clone(), r(1), r(2), 2, policy).unwrap();
            assert_eq!(prefix.stop, RectangularScheduleStop::LimitReached);
            assert_eq!(prefix.ring_segments.len(), 8);
            let corners = [
                p(3, 3),
                p(7, 3),
                p(7, height - 3),
                p(3, height - 3),
                p(3, 3),
            ];
            for (edge, pair) in prefix.ring_segments[4..].iter().zip(corners.windows(2)) {
                assert_eq!(edge.ring_index, 1);
                assert_eq!(edge.segment.start(), &pair[0]);
                assert_eq!(edge.segment.end(), &pair[1]);
            }
            let full = rectangular_pocket_rings(&pocket, r(1), r(2), 4, policy).unwrap();
            assert_eq!(full.stop, RectangularScheduleStop::GeometryExhausted);
            assert_eq!(full.rings.len(), 3);
            assert_eq!(prefix.rings, full.rings[..2]);
            assert_eq!(full.rings[2].min, p(5, 5));
            assert_eq!(full.rings[2].max, p(5, height - 5));
            assert_eq!(
                rectangular_pocket_link_graph(pocket, r(1), r(2), 4, policy).unwrap_err(),
                PocketLinkGraphError::DegenerateRing
            );
        }
    }
}
