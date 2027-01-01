//! Certified decisions at the boundaries of closed rectangular CAM inputs and material covers.

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    BeadFillAxis, InfillGraphError, PocketLinkGraphError, PocketRingError, RectangularPocket,
    RectangularPocketError, RectangularRestMaterialError, RectangularScheduleStop,
    RegionBooleanError, SupportFootprintError, SupportFootprintStatus,
    intersect_rectangular_regions, rectangular_beads, rectangular_pocket_link_graph,
    rectangular_pocket_rings, rectangular_rest_material_graph, rectangular_serpentine_infill_graph,
    rectangular_support_footprint, subtract_rectangular_region,
};
use hyperreal::Real;

include!("../../hypersolve/tests/support/hidden_positive.rs");

/// Construct a closed rectangle with rational integer corners under strict ordering.
fn rect(x0: i32, y0: i32, x1: i32, y1: i32) -> RectangularPocket {
    RectangularPocket::new(
        Point2::new(x0.into(), y0.into()),
        Point2::new(x1.into(), y1.into()),
        PredicatePolicy::STRICT,
    )
    .unwrap()
}

/// A hidden negative width violates the rectangle domain even when terminal comparisons are allowed.
#[test]
fn reversed_bounds_cannot_enter_an_exact_pocket() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_eq!(
            RectangularPocket::new(
                Point2::new(hidden_positive(), 0.into()),
                Point2::new(0.into(), 4.into()),
                policy
            )
            .unwrap_err(),
            RectangularPocketError::PredicateUnresolved
        );
    }
}

/// A hidden negative radius cannot move the first ring outside its source.
#[test]
fn unresolved_radius_cannot_schedule_an_outward_ring() {
    let policy = PredicatePolicy::APPROXIMATE_512;
    let stock = rect(0, 0, 4, 4);
    assert_eq!(
        rectangular_pocket_rings(&stock, -hidden_positive(), 1.into(), 1, policy).unwrap_err(),
        PocketRingError::PredicateUnresolved
    );
    assert_eq!(
        rectangular_pocket_link_graph(stock, -hidden_positive(), 1.into(), 1, policy).unwrap_err(),
        PocketLinkGraphError::Rings(PocketRingError::PredicateUnresolved)
    );
}

/// A hidden negative expansion would shrink the support footprint.
#[test]
fn unresolved_margin_cannot_shrink_the_support() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let stock = rect(0, 0, 4, 4);
        assert_eq!(
            rectangular_support_footprint(stock.clone(), stock, -hidden_positive(), policy)
                .unwrap_err(),
            SupportFootprintError::PredicateUnresolved
        );
    }
}

/// A true gap below terminal precision cannot become a common edge or an area-certified cut record.
#[test]
fn a_hidden_gap_cannot_be_reported_as_touching() {
    let stock = rect(-2, 0, 0, 4);
    let cutter = RectangularPocket::new(
        Point2::new(hidden_positive(), 1.into()),
        Point2::new(2.into(), 3.into()),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_eq!(
            intersect_rectangular_regions(stock.clone(), cutter.clone(), policy).unwrap_err(),
            RegionBooleanError::UnknownComparison
        );
        assert_eq!(
            subtract_rectangular_region(stock.clone(), cutter.clone(), policy).unwrap_err(),
            RegionBooleanError::UnknownComparison
        );
        assert_eq!(
            rectangular_rest_material_graph(stock.clone(), [cutter.clone()], policy).unwrap_err(),
            RectangularRestMaterialError::RegionBoolean(RegionBooleanError::UnknownComparison)
        );
    }
}

/// A bead wider than the pitch interval has an undecided first placement at bounded precision.
#[test]
fn excessive_bead_width_cannot_create_a_centerline() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let stock = rect(0, 0, 4, 2);
        let width = Real::from(2) + hidden_positive();
        let report = rectangular_beads(
            &stock,
            BeadFillAxis::Horizontal,
            width.clone(),
            1.into(),
            1,
            policy,
        )
        .unwrap();
        assert!(report.beads.is_empty());
        assert_eq!(report.stop, RectangularScheduleStop::Unknown);
        assert_eq!(
            rectangular_serpentine_infill_graph(
                stock,
                BeadFillAxis::Horizontal,
                width,
                1.into(),
                1,
                policy
            )
            .unwrap_err(),
            InfillGraphError::PredicateUnresolved
        );
    }
}

/// One proved exterior side suffices even when a different side cannot be ordered.
#[test]
fn exterior_side_decides_containment() {
    let overhang = RectangularPocket::new(
        Point2::new(hidden_positive(), (-1).into()),
        Point2::new(2.into(), 3.into()),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let report =
            rectangular_support_footprint(overhang.clone(), rect(0, 0, 4, 4), 0.into(), policy)
                .unwrap();
        assert_eq!(report.status, SupportFootprintStatus::OutsideBase);
    }
}

/// Closed intersection keeps edge and point contacts, while regularized material has no such pieces.
#[test]
fn zero_area_stock_has_no_positive_area_remainder() {
    let policy = PredicatePolicy::STRICT;
    for stock in [rect(1, 1, 1, 3), rect(1, 1, 3, 1), rect(1, 1, 1, 1)] {
        for (cutter, expected_contact) in [
            (rect(0, 0, 5, 5), Some(stock.clone())),
            (rect(7, 7, 8, 8), None),
        ] {
            let difference =
                subtract_rectangular_region(stock.clone(), cutter.clone(), policy).unwrap();
            assert_eq!(difference.intersection, expected_contact);
            assert!(difference.remainder.is_empty());
            let graph = rectangular_rest_material_graph(stock.clone(), [cutter], policy).unwrap();
            assert!(graph.remaining().is_empty());
            assert!(graph.stages()[0].before().is_empty());
            assert!(graph.stages()[0].cuts().is_empty());
            assert!(graph.all_area_certified());
        }
    }
}

/// When a positive process parameter cannot be proved, preserve the unresolved sign through the schedule.
#[test]
fn undecided_stepover_width_and_pitch_report_their_evidence() {
    use hyperpath::RectangularBeadError;
    let stock = rect(0, 0, 6, 6);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_eq!(
            rectangular_pocket_rings(&stock, 0.into(), hidden_positive(), 1, policy).unwrap_err(),
            PocketRingError::PredicateUnresolved
        );
        for (width, pitch) in [(hidden_positive(), 1.into()), (1.into(), hidden_positive())] {
            assert_eq!(
                rectangular_beads(&stock, BeadFillAxis::Horizontal, width, pitch, 1, policy)
                    .unwrap_err(),
                RectangularBeadError::PredicateUnresolved
            );
        }
    }
}

/// Keep the last certified ring when the next inset straddles the extent decision.
#[test]
fn ring_stop_distinguishes_uncertainty_exhaustion_and_certified_prefix() {
    let radius = Real::one() + hidden_positive();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let first =
            rectangular_pocket_rings(&rect(0, 0, 2, 6), radius.clone(), 1.into(), 2, policy)
                .unwrap();
        assert!(first.rings.is_empty());
        assert_eq!(first.stop, RectangularScheduleStop::Unknown);
        assert_eq!(
            rectangular_pocket_link_graph(rect(0, 0, 2, 6), radius.clone(), 1.into(), 2, policy)
                .unwrap_err(),
            PocketLinkGraphError::UnknownComparison
        );
        let exhausted =
            rectangular_pocket_rings(&rect(0, 0, 2, 1), radius.clone(), 1.into(), 2, policy)
                .unwrap();
        assert!(exhausted.rings.is_empty());
        assert_eq!(exhausted.stop, RectangularScheduleStop::GeometryExhausted);
        let prefix =
            rectangular_pocket_link_graph(rect(0, 0, 4, 6), 1.into(), radius.clone(), 3, policy)
                .unwrap();
        assert_eq!(prefix.rings.len(), 1);
        assert_eq!(prefix.rings[0].min, Point2::new(1.into(), 1.into()));
        assert_eq!(prefix.ring_segments.len(), 4);
        assert!(prefix.links.is_empty());
        assert_eq!(prefix.stop, RectangularScheduleStop::Unknown);
    }
}

/// Separation on Y decides an empty intersection even when the two lower X coordinates cannot be ordered.
#[test]
fn separated_rectangles_do_not_require_an_unrelated_corner_selection() {
    let first = rect(0, 0, 4, 1);
    let second = RectangularPocket::new(
        Point2::new(hidden_positive(), 2.into()),
        Point2::new(3.into(), 3.into()),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (stock, cutter) in [(&first, &second), (&second, &first)] {
            let report =
                subtract_rectangular_region(stock.clone(), cutter.clone(), policy).unwrap();
            assert_eq!(
                report.relation,
                hyperpath::RectangularRegionRelation::Disjoint
            );
            assert_eq!(report.intersection, None);
            assert_eq!(report.remainder, vec![stock.clone()]);
        }
    }
}

/// Reversal on either axis suffices even when the other width
/// is hidden by the sine addition identity. No terminal is allowed.
#[test]
fn reversed_axis_decides_invalidity_despite_an_unresolved_width() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for reverse_x in [false, true] {
            let min = if reverse_x {
                Point2::new(Real::one(), hidden_positive())
            } else {
                Point2::new(hidden_positive(), Real::one())
            };
            let max = Point2::new(Real::zero(), Real::zero());
            let query = || RectangularPocket::new(min, max, policy);
            #[cfg(feature = "dispatch-trace")]
            let result = {
                use hyperreal::dispatch_trace as trace;
                trace::reset();
                let result = trace::with_recording(query);
                let counts = trace::take_trace();
                assert_eq!(
                    counts.operation_count("hyperlimit", "approximate_real_sign"),
                    0
                );
                assert_eq!(
                    counts.operation_count("hyperlimit", "compare_reals"),
                    if reverse_x { 1 } else { 2 }
                );
                result
            };
            #[cfg(not(feature = "dispatch-trace"))]
            let result = query();
            assert_eq!(result.unwrap_err(), RectangularPocketError::UnorderedBounds);
        }
    }
}

/// Each unit cut leaves at most one active rectangle. The total balance
/// still includes all 32,768 removals. Dropping that sum recursively used
/// to abort the process before the graph could reach its caller.
#[test]
fn long_strip_removal_returns_every_certified_stage() {
    let count = 32_768;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let graph = rectangular_rest_material_graph(
            rect(0, 0, count, 1),
            (0..count).map(|x| rect(x, 0, x + 1, 1)),
            policy,
        )
        .unwrap();
        assert_eq!(graph.stages().len(), count as usize);
        assert!(graph.all_area_certified());
        for (i, stage) in graph.stages().iter().enumerate() {
            assert_eq!(stage.cutter_index(), i);
            assert_eq!(stage.cuts().len(), 1);
            assert_eq!(stage.cuts()[0].subject_index, 0);
            assert_eq!(stage.cuts()[0].removed.as_ref(), Some(&graph.cutters()[i]));
            assert_eq!(stage.area_certification().certified_satisfied_rows, 1);
            assert_eq!(
                stage.area_certification().rows[0].signed_residual,
                Some(Real::zero())
            );
        }
        assert_eq!(graph.total_area_certification().certified_satisfied_rows, 1);
        assert_eq!(
            graph.total_area_certification().rows[0].signed_residual,
            Some(Real::zero())
        );
        assert!(graph.remaining().is_empty());
        assert_eq!(graph.removed_area(), Real::from(count));
        assert_eq!(graph.remaining_area(), Real::zero());
    }
}
