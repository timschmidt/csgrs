//! Public sheet proposal ordering, fit evidence and subset replay.
use super::*;

/// A height whose relation to adjacent rational heights is undecided blocks both runs.
#[test]
fn symbolic_height_order_preserves_unresolved_neighbors() {
    let tiny = hyperreal::Rational::new(2).powi((-4096).into()).unwrap();
    let barrier = 16;
    let items = (0..33)
        .map(|i| {
            let height = Real::from(2)
                + if i == barrier {
                    unresolved_zero()
                } else {
                    Real::new(hyperreal::Rational::new(i) * tiny.clone())
                };
            SheetItem2::new(id(&i.to_string()), Rect2::new(2.into(), height).unwrap())
        })
        .collect::<Vec<_>>();
    let expected: Vec<_> = (0..barrier)
        .rev()
        .chain([barrier])
        .chain((barrier + 1..33).rev())
        .map(|i| id(&i.to_string()))
        .collect();
    let bin = SheetBin2::new(Rect2::new(1.into(), 3.into()).unwrap());
    for engine in [
        shelf_next_fit_decreasing_height_2d,
        shelf_first_fit_decreasing_height_2d,
        shelf_best_fit_decreasing_height_2d,
    ] {
        let report = engine(&bin, &items).unwrap();
        assert_eq!(report.rejected, expected);
        assert!(report.trace.undecided_orderings > 0);
    }
}

/// A later oversize axis settles a refused width comparison. Only the other omission needs evidence.
#[test]
fn every_engine_distinguishes_an_unresolved_fit_from_a_proved_conflict() {
    let width = Real::one() + unresolved_zero();
    let bin = SheetBin2::new(Rect2::new(1.into(), 2.into()).unwrap());
    let items = [
        SheetItem2::new(id("conflict"), Rect2::new(width.clone(), 3.into()).unwrap()),
        SheetItem2::new(id("unknown"), Rect2::new(width, 2.into()).unwrap()),
        SheetItem2::new(id("fits"), Rect2::new(1.into(), 1.into()).unwrap()),
    ];
    let portfolio =
        auto_sheet_portfolio_2d(&bin, &items, SheetPortfolioBudget2 { max_algorithms: 13 })
            .unwrap();
    assert_eq!(portfolio.reports.len(), 13);
    for report in portfolio.reports {
        assert_eq!(report.rejected, [id("conflict"), id("unknown")]);
        assert_eq!(report.undecided_fit_items, [id("unknown")]);
        assert_eq!(report.trace.undecided_candidate_fits, 1);
        assert_eq!(report.trace.undecided_orderings, 0);
        assert_eq!(report.replay.status, FeasibilityStatus::Feasible);
        assert_eq!(report.replay.objective.used_area, Real::one());
        assert_eq!(report.replay.objective.unplaced_items, 2);
    }
}

/// A unit square can go above the first after the right-hand fit is inconclusive.
#[test]
fn later_certified_fit_preserves_the_refusal_in_the_trace() {
    let bin = SheetBin2::new(Rect2::new(Real::from(2) + unresolved_zero(), 2.into()).unwrap());
    let items =
        ["a", "b"].map(|name| SheetItem2::new(id(name), Rect2::new(1.into(), 1.into()).unwrap()));
    let portfolio =
        auto_sheet_portfolio_2d(&bin, &items, SheetPortfolioBudget2 { max_algorithms: 13 })
            .unwrap();
    for report in portfolio.reports {
        assert_eq!(
            report.trace.undecided_candidate_fits, 1,
            "{:?}",
            report.heuristic
        );
        assert!(report.undecided_fit_items.is_empty());
        assert!(report.rejected.is_empty());
        assert_eq!(report.candidates[1].placement.x, Real::zero());
        assert_eq!(report.candidates[1].placement.y, Real::one());
        assert_eq!(report.replay.status, FeasibilityStatus::Feasible);
        assert_eq!(report.replay.objective.used_area, Real::from(2));
    }
}

/// Skyline retains the first item's right strip even after the second item fills it.
#[test]
fn skyline_residuals_record_the_placement_that_created_them() {
    let bin = SheetBin2::new(Rect2::new(2.into(), 1.into()).unwrap());
    let items =
        ["a", "b"].map(|name| SheetItem2::new(id(name), Rect2::new(1.into(), 1.into()).unwrap()));
    for engine in [skyline_bottom_left_2d, skyline_minimum_waste_2d] {
        let report = engine(&bin, &items).unwrap();
        assert_eq!(
            report.free_rects,
            [FreeRect2 {
                x: Real::one(),
                y: Real::zero(),
                width: Real::one(),
                height: Real::one()
            }]
        );
        assert_eq!(report.candidates[1].placement.x, report.free_rects[0].x);
        assert_eq!(report.replay.status, FeasibilityStatus::Feasible);
        assert_eq!(report.replay.objective.waste_area, Real::zero());
    }
}
