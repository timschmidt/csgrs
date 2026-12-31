#![no_main]
//! Check a unit-radius tool on integer stock against the arithmetic inset
//! sequence, its four oriented sides, and the two legs between adjacent seams.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    PocketLinkGraphError, PocketRingSide, RectangularPocket, RectangularScheduleStop,
    rectangular_pocket_link_graph,
};
use hyperreal::{Rational, Real};
use libfuzzer_sys::fuzz_target;

/// Embed a signed integer as an exact rational scalar.
fn r(value: i64) -> Real {
    Real::new(Rational::new(value))
}

/// Construct an exact Cartesian corner or bend.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Map one byte to the inclusive range from one to the supplied positive byte-sized maximum.
fn positive(byte: u8, max: i64) -> i64 {
    i64::from(byte % u8::try_from(max).unwrap()) + 1
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 4 {
        return;
    }

    let width = positive(data[0], 64) + 2;
    let height = positive(data[1], 64) + 2;
    let stepover = positive(data[2], 16);
    let max_rings = usize::from(data[3] % 24) + 1;
    let pocket =
        RectangularPocket::new(p(0, 0), p(width, height), PredicatePolicy::STRICT).unwrap();
    let insets: Vec<_> = (0..max_rings)
        .map(|i| 1 + i as i64 * stepover)
        .take_while(|d| 2 * d <= width.min(height))
        .collect();
    let collapsed = insets.iter().any(|d| 2 * d == width.min(height));
    match rectangular_pocket_link_graph(
        pocket,
        r(1),
        r(stepover),
        max_rings,
        PredicatePolicy::STRICT,
    ) {
        Ok(graph) => {
            assert!(!collapsed);
            let stop = if insets.len() == max_rings {
                RectangularScheduleStop::LimitReached
            } else {
                RectangularScheduleStop::GeometryExhausted
            };
            assert_eq!(graph.stop, stop);
            assert_eq!(graph.rings.len(), insets.len());
            assert_eq!(graph.ring_segments.len(), insets.len() * 4);
            assert_eq!(graph.links.len(), 2 * (insets.len() - 1));
            for (index, &d) in insets.iter().enumerate() {
                let corners = [
                    p(d, d),
                    p(width - d, d),
                    p(width - d, height - d),
                    p(d, height - d),
                ];
                assert_eq!(graph.rings[index].index, index);
                assert_eq!(graph.rings[index].inset, r(d));
                assert_eq!(graph.rings[index].min, corners[0]);
                assert_eq!(graph.rings[index].max, corners[2]);
                let sides = [
                    PocketRingSide::MinY,
                    PocketRingSide::MaxX,
                    PocketRingSide::MaxY,
                    PocketRingSide::MinX,
                ];
                for side in 0..4 {
                    let boundary = &graph.ring_segments[4 * index + side];
                    assert_eq!(boundary.ring_index, index);
                    assert_eq!(boundary.side, sides[side]);
                    assert_eq!(boundary.segment.start(), &corners[side]);
                    assert_eq!(boundary.segment.end(), &corners[(side + 1) % 4]);
                }
                if index > 0 {
                    let previous = insets[index - 1];
                    let chain = [p(previous, previous), p(d, previous), p(d, d)];
                    for leg in 0..2 {
                        let link = &graph.links[2 * (index - 1) + leg];
                        assert_eq!(
                            (link.from_ring, link.to_ring, link.leg_index),
                            (index - 1, index, leg)
                        );
                        assert_eq!(link.segment.start(), &chain[leg]);
                        assert_eq!(link.segment.end(), &chain[leg + 1]);
                    }
                }
            }
        }
        Err(PocketLinkGraphError::DegenerateRing) => assert!(collapsed),
        Err(error) => panic!("unexpected pocket link graph error: {error:?}"),
    }
});
