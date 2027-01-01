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

/// The optional removal takes the first strip. Each remaining rectangle
/// contributes one square unit. The original ordered subtraction replayed
/// correctly and then overflowed the stack when the caller dropped the row.
#[test]
fn caller_can_release_a_long_rectangle_equation_after_replay() {
    use hyperpath::{RectangularRegion, rectangular_difference_area_equation};
    use hypersolve::{Problem, certify_candidate, context_from_problem};

    let strip = |lo: i32, hi: i32| {
        RectangularRegion::new(
            Point2::new(lo.into(), 0.into()),
            Point2::new(hi.into(), 1.into()),
        )
    };
    let count = 32_768;
    let mut problem = Problem::default();
    problem.add_constraint(rectangular_difference_area_equation(
        "strip balance",
        strip(-1, count),
        Some(strip(-1, 0)),
        (0..count).map(|x| strip(x, x + 1)),
    ));
    let report = certify_candidate(&problem.analyze(), &context_from_problem(&problem));
    assert!(report.all_satisfied());
    assert_eq!(report.certified_satisfied_rows, 1);
    assert_eq!(report.rows[0].signed_residual, Some(Real::zero()));
    drop(problem);
}

/// Distinct square-root endpoints defeat rational folding. Evaluate and
/// release both the scalar result and the caller-owned expression for a
/// partition whose iterator supplies no positive lower size bound.
#[test]
fn long_algebraic_strip_balance_bounds_both_expression_depths() {
    use hyperpath::{RectangularRegion, rectangular_difference_area_equation};

    let span = |lo: i32, hi: i32| {
        RectangularRegion::new(
            Point2::new(Real::from(lo).sqrt().unwrap(), Real::zero()),
            Point2::new(Real::from(hi).sqrt().unwrap(), Real::one()),
        )
    };
    let count = 32_768;
    let mut indices = 0..count;
    let pieces = std::iter::from_fn(|| indices.next().map(|x| span(x, x + 1)));
    let row = rectangular_difference_area_equation("radical strips", span(0, count), None, pieces);
    let value = row.residual.eval_real(&Default::default()).unwrap();
    drop(value);
    drop(row);
}

/// Check complete and partial blocks around each doubling boundary.
/// Unequal strip widths make omissions and duplicate terms observable.
/// The stock has one extra square unit after accounting for the strips.
#[test]
fn area_balance_counts_every_piece_in_a_partial_block() {
    use hyperpath::{RectangularRegion, rectangular_difference_area_equation};
    use hypersolve::{Problem, certify_candidate, context_from_problem};

    let strip = |a: i32, b: i32| {
        RectangularRegion::new(
            Point2::new(a.into(), 0.into()),
            Point2::new(b.into(), 1.into()),
        )
    };
    for n in 0..=70 {
        #[cfg(feature = "dispatch-trace")]
        let recording = {
            hyperreal::dispatch_trace::reset();
            hyperreal::dispatch_trace::recording_scope()
        };
        let mut problem = Problem::default();
        problem.add_constraint(rectangular_difference_area_equation(
            "missing unit",
            strip(-1, n * n + 1),
            Some(strip(-1, 0)),
            (0..n).map(|i| strip(i * i, (i + 1) * (i + 1))),
        ));
        let report = certify_candidate(&problem.analyze(), &context_from_problem(&problem));
        #[cfg(feature = "dispatch-trace")]
        {
            drop(recording);
            let trace = hyperreal::dispatch_trace::take_trace();
            assert_eq!(trace.operation_count("real", "certified_sign_until"), 1);
            assert_eq!(
                trace.operation_count("hyperlimit", "approximate_real_sign"),
                0
            );
        }
        assert!(report.has_certified_violation());
        assert_eq!(
            report.rows[0].signed_residual,
            Some(Real::one()),
            "count {n}"
        );
    }
}

/// An exact interior cut conserves area, but the symbolic balance can
/// exceed the sign prover's reach. Preserve the failed stage, its row
/// and its precision floor through the standard error interface.
#[test]
fn unresolved_area_retains_its_solver_report() {
    use hypersolve::CertifiedCandidateStatus;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let stock = RectangularPocket::new(
            Point2::new(Real::one().sin(), Real::from(2).sin()),
            Point2::new(10.into(), 10.into()),
            policy,
        )
        .unwrap();
        let error = rectangular_rest_material_graph(
            stock,
            [rect(20, 20, 21, 21), rect(1, 1, 6, 5)],
            policy,
        )
        .unwrap_err();
        let boxed: Box<dyn std::error::Error + Send + Sync> = Box::new(error);
        assert_eq!(boxed.to_string(), "area balance for cutter 1 was undecided");
        assert!(boxed.source().is_none());
        let RectangularRestMaterialError::AreaCertificationFailed {
            cutter_index,
            report,
        } = boxed
            .downcast_ref::<RectangularRestMaterialError>()
            .unwrap()
        else {
            panic!("missing area evidence")
        };
        assert_eq!(*cutter_index, Some(1));
        assert_eq!(report.rows.len(), 1);
        assert!(report.has_only_uncertainty());
        assert!(!report.has_certified_violation());
        assert_eq!(report.bounded_unknown_rows, 1);
        assert_eq!(
            report.rows[0].name.as_ref(),
            "rectangular rest stage 1 area"
        );
        assert!(report.rows[0].signed_residual.is_some());
        assert!(matches!(
            report.rows[0].status,
            CertifiedCandidateStatus::BoundedUnknown {
                min_precision: -512
            }
        ));
    }
}

/// A cut inside stock with two transcendental extents has a known
/// geometric balance. Preserve the original difficult replay alongside
/// the smaller two-sine example, including its first cutter index.
#[test]
fn first_cut_retains_the_unresolved_transcendental_balance() {
    let policy = PredicatePolicy::STRICT;
    let stock = RectangularPocket::new(
        Point2::new(Real::e().cos(), Real::pi().cos()),
        Point2::new(Real::pi() * Real::pi(), Real::e() * Real::e()),
        policy,
    )
    .unwrap();
    let cutter = RectangularPocket::new(
        Point2::new(Real::one(), Real::one()),
        Point2::new(Real::pi() + Real::e(), Real::from(5) + Real::one().cos()),
        policy,
    )
    .unwrap();
    let RectangularRestMaterialError::AreaCertificationFailed {
        cutter_index,
        report,
    } = rectangular_rest_material_graph(stock, [cutter], policy).unwrap_err()
    else {
        panic!("missing first stage evidence")
    };
    assert_eq!(cutter_index, Some(0));
    assert!(report.has_only_uncertainty());
    assert_eq!(report.rows.len(), 1);
    assert_eq!(
        report.rows[0].name.as_ref(),
        "rectangular rest stage 0 area"
    );
}

/// Hand the graph error an unbound solver row to isolate the evaluation
/// failure path from geometric classification and an undecided balance.
#[test]
fn replay_and_rectangle_causes_survive_standard_error_propagation() {
    use hypersolve::{
        Constraint, EvalError, Expr, Problem, SymbolId, certify_candidate, context_from_problem,
    };
    use std::error::Error;

    let rectangle =
        RectangularRestMaterialError::RegionBoolean(RegionBooleanError::UnknownComparison);
    assert_eq!(
        rectangle
            .source()
            .unwrap()
            .downcast_ref::<RegionBooleanError>(),
        Some(&RegionBooleanError::UnknownComparison)
    );
    let mut problem = Problem::default();
    problem.add_constraint(Constraint::equality(
        "balance",
        Expr::symbol(SymbolId(0), "absent"),
    ));
    let report = certify_candidate(&problem.analyze(), &context_from_problem(&problem));
    assert_eq!(report.replay_failure_rows, 1);
    let error = RectangularRestMaterialError::AreaCertificationFailed {
        cutter_index: None,
        report,
    };
    assert_eq!(
        error.to_string(),
        "total stock area balance could not be certified"
    );
    assert!(matches!(
        error.source().unwrap().downcast_ref::<EvalError>(),
        Some(EvalError::Expr(_))
    ));
}
