//! Evidence for comparisons between feasible layouts with different placed subsets.
use super::*;

/// Shelf order and source order admit different rectangles. Only their used areas
/// distinguish the two feasible, one-omission replays.
#[test]
fn sheet_portfolio_distinguishes_an_undecided_measure_from_an_exact_tie() {
    let bin = SheetBin2::new(Rect2::new(4.into(), 4.into()).unwrap());
    let quarter = Real::new(hyperreal::Rational::fraction(1, 4).unwrap());
    let shelf = SheetHeuristic2::NextFitDecreasingHeight;
    let skyline = SheetHeuristic2::SkylineBottomLeft;
    for (delta, winner, undecided) in [
        (Real::zero(), shelf, false),
        (unresolved_zero(), shelf, true),
        (quarter.clone(), skyline, false),
        (-quarter, shelf, false),
    ] {
        let items = [
            SheetItem2::new(
                id("wide"),
                Rect2::new(3.into(), Real::from(2) + delta).unwrap(),
            ),
            SheetItem2::new(id("tall"), Rect2::new(2.into(), 3.into()).unwrap()),
        ];
        let report =
            auto_sheet_portfolio_2d(&bin, &items, SheetPortfolioBudget2 { max_algorithms: 4 })
                .unwrap();
        for entry in &report.reports {
            assert_eq!(entry.replay.status, FeasibilityStatus::Feasible);
            assert_eq!(entry.replay.objective.unplaced_items, 1);
            assert!(entry.undecided_fit_items.is_empty());
        }
        assert_eq!(report.reports[0].rejected, [id("wide")]);
        assert_eq!(report.reports[3].rejected, [id("tall")]);
        assert_eq!(report.best.unwrap().heuristic, winner);
        let comparison = UndecidedPortfolioRanking {
            incumbent: SheetHeuristic2::NextFitDecreasingHeight,
            challenger: SheetHeuristic2::SkylineBottomLeft,
        };
        assert_eq!(
            report.undecided_rankings,
            if undecided { vec![comparison] } else { vec![] }
        );
    }
}

/// Volume order keeps the cube at an unresolved comparison. Max-side order
/// chooses the long box and leaves the portfolio to compare their used volumes.
#[test]
fn cuboid_portfolio_retains_the_algorithms_in_an_undecided_comparison() {
    let bin = Bin3 {
        size: AxisBox3::new(5.into(), 3.into(), 2.into()).unwrap(),
    };
    let items = [
        Item3 {
            id: id("cube"),
            size: AxisBox3::new(2.into(), 2.into(), 2.into()).unwrap(),
        },
        Item3 {
            id: id("long"),
            size: AxisBox3::new(4.into(), Real::from(2) + unresolved_zero(), 1.into()).unwrap(),
        },
    ];
    let report =
        auto_cuboid_portfolio_3d(&bin, &items, CuboidPortfolioBudget3 { max_algorithms: 3 })
            .unwrap();
    for entry in &report.reports {
        assert_eq!(entry.replay.feasibility.status, FeasibilityStatus::Feasible);
        assert_eq!(entry.replay.objective.unplaced_items, 1);
        assert!(entry.undecided_fit_items.is_empty());
    }
    assert_eq!(report.reports[0].rejected, [id("long")]);
    assert_eq!(report.reports[2].rejected, [id("cube")]);
    assert_eq!(
        report.best.unwrap().heuristic,
        CuboidHeuristic3::FirstFitDecreasingVolume
    );
    assert_eq!(
        report.undecided_rankings,
        [UndecidedPortfolioRanking {
            incumbent: CuboidHeuristic3::FirstFitDecreasingVolume,
            challenger: CuboidHeuristic3::FirstFitDecreasingMaxSide,
        }]
    );
}

/// Three shelf placements and three bottom-left placements have unresolved area
/// order. Minimum waste later fits a fourth rectangle, winning on omission count.
#[test]
fn later_improvement_keeps_the_earlier_incumbent_in_ranking_evidence() {
    let bin = SheetBin2::new(Rect2::new(6.into(), 5.into()).unwrap());
    let items = [
        ("floor", Real::from(4), 1),
        ("upright", Real::one(), 4),
        ("middle", Real::from(4), 2),
        ("strip", Real::from(5), 1),
        ("tall", Real::from(2) + unresolved_zero(), 4),
    ]
    .map(|(name, width, height)| {
        SheetItem2::new(id(name), Rect2::new(width, Real::from(height)).unwrap())
    });

    let report =
        auto_sheet_portfolio_2d(&bin, &items, SheetPortfolioBudget2 { max_algorithms: 5 }).unwrap();
    assert_eq!(report.reports[0].rejected, [id("middle"), id("strip")]);
    assert_eq!(report.reports[3].rejected, [id("strip"), id("tall")]);
    assert_eq!(
        report.undecided_rankings,
        [UndecidedPortfolioRanking {
            incumbent: SheetHeuristic2::NextFitDecreasingHeight,
            challenger: SheetHeuristic2::SkylineBottomLeft,
        }]
    );
    let best = report.best.unwrap();
    assert_eq!(best.heuristic, SheetHeuristic2::SkylineMinimumWaste);
    assert_eq!(best.rejected, [id("tall")]);
    assert_eq!(best.replay.status, FeasibilityStatus::Feasible);
    assert_eq!(best.replay.objective.used_area, Real::from(21));
}
