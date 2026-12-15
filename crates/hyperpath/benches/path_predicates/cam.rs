//! Native offsets and rectangular removal and deposition workloads.

use super::{Cases, p, r};
use hyperlimit::PredicatePolicy;
use hyperpath::{
    ArcDirection, BeadFillAxis, CardinalPoint, CircularArc, OffsetSide, RectangularPocket,
    RectangularScheduleStop, SupportFootprintStatus, intersect_rectangular_regions,
    offset_axis_aligned_segment, offset_cardinal_arc, rectangular_beads,
    rectangular_pocket_link_graph, rectangular_pocket_rings, rectangular_rest_material_graph,
    rectangular_serpentine_infill_graph, rectangular_support_footprint,
    subtract_rectangular_region,
};

/// Distinguish geometric termination from an item cap. Check the link counts,
/// support bounds, clipped region and independently computed remaining area.
pub(super) fn register(c: &mut impl Cases) {
    let offset_source = strict_segment!(p(0, 0), p(1000, 0));
    c.fallible(
        "axis_aligned_line_offset_exact",
        || {
            offset_axis_aligned_segment(
                &offset_source,
                r(25),
                OffsetSide::Left,
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(
                (v.segment.start(), v.segment.end()),
                (&p(0, 25), &p(1000, 25))
            )
        },
    );

    let pocket = strict_new!(RectangularPocket; p(0, 0), p(10_000, 6_000)).unwrap();
    c.fallible(
        "rectangular_pocket_offset_ring_schedule",
        || rectangular_pocket_rings(&pocket, r(125), r(250), 128, PredicatePolicy::STRICT),
        |v| {
            assert_eq!(v.stop, RectangularScheduleStop::GeometryExhausted);
            assert_eq!(v.rings.len(), 12)
        },
    );
    c.fallible(
        "rectangular_pocket_link_graph_immediate",
        || {
            rectangular_pocket_link_graph(
                pocket.clone(),
                r(125),
                r(250),
                24,
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.stop, RectangularScheduleStop::GeometryExhausted);
            assert_eq!(v.rings.len(), 12);
            assert_eq!(v.ring_segments.len(), 48);
            assert_eq!(v.links.len(), 22)
        },
    );
    c.fallible(
        "rectangular_additive_bead_schedule",
        || {
            rectangular_beads(
                &pocket,
                BeadFillAxis::Horizontal,
                r(400),
                r(350),
                256,
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.stop, RectangularScheduleStop::GeometryExhausted);
            assert_eq!(v.beads.len(), 17)
        },
    );
    c.fallible(
        "rectangular_serpentine_infill_graph_immediate",
        || {
            rectangular_serpentine_infill_graph(
                pocket.clone(),
                BeadFillAxis::Horizontal,
                r(400),
                r(350),
                256,
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.stop, RectangularScheduleStop::GeometryExhausted);
            assert_eq!(v.beads.len(), 17);
            assert_eq!(v.deposition_segments.len(), 17);
            assert_eq!(v.links.len(), 16)
        },
    );

    let support_overhang =
        strict_new!(RectangularPocket; p(1_000, 1_000), p(3_000, 2_000)).unwrap();
    let support_base = strict_new!(RectangularPocket; p(0, 0), p(10_000, 6_000)).unwrap();
    c.fallible(
        "rectangular_support_footprint_plan",
        || {
            rectangular_support_footprint(
                support_overhang.clone(),
                support_base.clone(),
                r(125),
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.status, SupportFootprintStatus::ContainedInBase);
            assert_eq!(v.footprint.min(), &p(875, 875));
            assert_eq!(v.footprint.max(), &p(3125, 2125))
        },
    );
    c.fallible(
        "rectangular_region_intersection",
        || {
            intersect_rectangular_regions(
                support_base.clone(),
                support_overhang.clone(),
                PredicatePolicy::STRICT,
            )
        },
        |v| assert_eq!(v.intersection.as_ref(), Some(&support_overhang)),
    );
    c.fallible(
        "rectangular_region_subtraction",
        || {
            subtract_rectangular_region(
                support_base.clone(),
                support_overhang.clone(),
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.intersection.as_ref(), Some(&support_overhang));
            assert_eq!(v.remainder.len(), 4)
        },
    );

    let rest_cutters = vec![
        strict_new!(RectangularPocket; p(1_000, 1_000), p(9_000, 5_000)).unwrap(),
        strict_new!(RectangularPocket; p(2_000, -1_000), p(4_000, 7_000)).unwrap(),
        strict_new!(RectangularPocket; p(6_000, 0), p(11_000, 6_000)).unwrap(),
    ];
    // One 1000 × 6000 strip survives on the left. The two outer
    // bands each contribute a further (1000 + 2000) × 1000.
    c.fallible(
        "rectangular_rest_material_graph",
        || {
            rectangular_rest_material_graph(
                pocket.clone(),
                rest_cutters.clone(),
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert!(v.all_area_certified());
            assert_eq!(v.remaining_area(), r(12_000_000));
            assert_eq!(v.removed_area(), r(48_000_000))
        },
    );

    let arc = CircularArc::cardinal(
        p(0, 0),
        r(100),
        CardinalPoint::East,
        CardinalPoint::North,
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    c.case(
        "cardinal_arc_exact_tangents",
        || (arc.start_tangent(), arc.end_tangent()),
        |v| assert_eq!(*v, (p(0, 100), p(-100, 0))),
    );
    c.fallible(
        "cardinal_arc_offset_exact",
        || offset_cardinal_arc(&arc, r(10), OffsetSide::Right, PredicatePolicy::STRICT),
        |v| assert_eq!(v.arc.radius(), &r(110)),
    );
}
