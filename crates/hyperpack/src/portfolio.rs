//! Replay-gated heuristic portfolio schedulers.
//!
//! Each runner evaluates a prefix of its fixed schedule. A successful report keeps
//! every attempted algorithm's replay and a clone of the selected report. A zero
//! budget returns before inspecting the inventory. A positive budget counts whole
//! algorithm calls and places no bound on their predicate work or report storage.
//! The portfolio records unresolved comparisons between replays independently of
//! the decisions made within each proposal. A selected result carries its own replay status. Selection proves
//! neither maximum packed measure nor global optimality.

use hyperreal::Real;

use crate::{
    Bin3, CuboidHeuristic3, CuboidHeuristicReport3, FeasibilityStatus, Item3, PackResult,
    SheetBin2, SheetHeuristic2, SheetHeuristicReport2, SheetItem2,
    cuboid_best_fit_decreasing_footprint_area_3d, cuboid_best_fit_decreasing_max_side_3d,
    cuboid_best_fit_decreasing_volume_3d, cuboid_extreme_point_decreasing_volume_3d,
    cuboid_first_fit_decreasing_footprint_area_3d, cuboid_first_fit_decreasing_max_side_3d,
    cuboid_first_fit_decreasing_volume_3d, cuboid_guillotine_best_volume_fit_3d,
    cuboid_laff_largest_area_fit_first_3d, cuboid_maximal_space_decreasing_volume_3d,
    guillotine_best_area_fit_2d, guillotine_best_long_side_fit_2d,
    guillotine_best_short_side_fit_2d, maxrects_best_area_fit_2d, maxrects_best_long_side_fit_2d,
    maxrects_best_short_side_fit_2d, maxrects_bottom_left_2d, maxrects_contact_point_2d,
    shelf_best_fit_decreasing_height_2d, shelf_first_fit_decreasing_height_2d,
    shelf_next_fit_decreasing_height_2d, skyline_bottom_left_2d, skyline_minimum_waste_2d,
};

/// Two replays with the same feasibility rank and unplaced count whose used areas
/// or volumes could not be ordered. Both labels identify entries in the same portfolio.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct UndecidedPortfolioRanking<H> {
    /// Algorithm retained when this comparison declined.
    pub incumbent: H,
    /// Later algorithm whose used area or volume was compared with the incumbent's.
    pub challenger: H,
}

/// Deterministic budget for a fixed 2D sheet heuristic portfolio.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SheetPortfolioBudget2 {
    /// Maximum number of candidate algorithms to run in portfolio order.
    pub max_algorithms: usize,
}

/// Completion status for a 2D sheet heuristic portfolio.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SheetPortfolioStatus2 {
    /// At least one algorithm was evaluated and a best report was selected.
    Complete,
    /// The budget allowed no algorithm evaluations.
    BudgetExhausted,
}

/// Deterministic report for a 2D sheet heuristic portfolio run.
#[derive(Clone, Debug, PartialEq)]
pub struct SheetPortfolioReport2 {
    /// Whether at least one scheduled algorithm returned a report.
    pub status: SheetPortfolioStatus2,
    /// Algorithms evaluated in deterministic order.
    pub evaluated: Vec<SheetHeuristic2>,
    /// Reports emitted by evaluated algorithms.
    pub reports: Vec<SheetHeuristicReport2>,
    /// Selected incumbent with its own replay status. See `undecided_rankings` for
    /// challengers retained in the schedule whose comparison declined.
    pub best: Option<SheetHeuristicReport2>,
    /// Comparisons with an unresolved used area, in schedule order. Earlier
    /// refusals remain here even if a later algorithm replaces the incumbent.
    pub undecided_rankings: Vec<UndecidedPortfolioRanking<SheetHeuristic2>>,
    /// Contains the zero-budget explanation when the evaluated prefix is empty.
    pub facts: Vec<String>,
}

/// Deterministic budget for a fixed 3D cuboid heuristic portfolio.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct CuboidPortfolioBudget3 {
    /// Maximum number of candidate algorithms to run in portfolio order.
    pub max_algorithms: usize,
}

/// Completion status for a 3D cuboid heuristic portfolio.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CuboidPortfolioStatus3 {
    /// At least one algorithm was evaluated and a best report was selected.
    Complete,
    /// The budget allowed no algorithm evaluations.
    BudgetExhausted,
}

/// Deterministic report for a 3D cuboid heuristic portfolio run.
#[derive(Clone, Debug, PartialEq)]
pub struct CuboidPortfolioReport3 {
    /// Whether at least one scheduled algorithm returned a report.
    pub status: CuboidPortfolioStatus3,
    /// Algorithms evaluated in deterministic order.
    pub evaluated: Vec<CuboidHeuristic3>,
    /// Reports emitted by evaluated algorithms.
    pub reports: Vec<CuboidHeuristicReport3>,
    /// Selected incumbent with its own replay status. See `undecided_rankings` for
    /// challengers retained in the schedule whose comparison declined.
    pub best: Option<CuboidHeuristicReport3>,
    /// Comparisons with an unresolved used volume, in schedule order. Earlier
    /// refusals remain here even if a later algorithm replaces the incumbent.
    pub undecided_rankings: Vec<UndecidedPortfolioRanking<CuboidHeuristic3>>,
    /// Contains the zero-budget explanation when the evaluated prefix is empty.
    pub facts: Vec<String>,
}

/// Runs a deterministic exact-replay-ranked 2D sheet heuristic portfolio.
///
/// The 13 entries cover shelf, skyline, MaxRects and guillotine in that order.
/// Rank feasibility as feasible, unknown, infeasible. Within a rank prefer fewer
/// unplaced items, then a proved larger used area. Fewer duplicate placements break
/// ties only after certified area equality. An undecided comparison keeps the
/// incumbent and records both algorithms if the equality check also declines. Exact ties retain
/// the first report. An algorithm error aborts the call without a partial report.
pub fn auto_sheet_portfolio_2d(
    bin: &SheetBin2,
    items: &[SheetItem2],
    budget: SheetPortfolioBudget2,
) -> PackResult<SheetPortfolioReport2> {
    if budget.max_algorithms == 0 {
        return Ok(SheetPortfolioReport2 {
            status: SheetPortfolioStatus2::BudgetExhausted,
            evaluated: Vec::new(),
            reports: Vec::new(),
            best: None,
            undecided_rankings: Vec::new(),
            facts: vec!["portfolio budget allowed no algorithms".into()],
        });
    }

    let algorithms = sheet_portfolio_algorithms();
    let mut evaluated = Vec::new();
    let mut reports = Vec::new();
    let mut best = None::<SheetHeuristicReport2>;
    let mut undecided_rankings = Vec::new();
    for (heuristic, algorithm) in algorithms.into_iter().take(budget.max_algorithms) {
        let report = algorithm(bin, items)?;
        if best
            .as_ref()
            .is_none_or(|current| sheet_report_better(&report, current, &mut undecided_rankings))
        {
            best = Some(report.clone());
        }
        evaluated.push(heuristic);
        reports.push(report);
    }

    Ok(SheetPortfolioReport2 {
        status: SheetPortfolioStatus2::Complete,
        evaluated,
        reports,
        best,
        undecided_rankings,
        facts: Vec::new(),
    })
}

/// Runs a deterministic exact-replay-ranked 3D cuboid heuristic portfolio.
///
/// The ten fixed-orientation entries start with six first/best-fit orderings, then
/// run extreme-point, maximal-space, guillotine and largest-area-fit-first (LAFF).
/// Replay ranking follows [`auto_sheet_portfolio_2d`] using volume. A zero budget
/// yields an empty report. An error from any attempted algorithm propagates.
pub fn auto_cuboid_portfolio_3d(
    bin: &Bin3,
    items: &[Item3],
    budget: CuboidPortfolioBudget3,
) -> PackResult<CuboidPortfolioReport3> {
    if budget.max_algorithms == 0 {
        return Ok(CuboidPortfolioReport3 {
            status: CuboidPortfolioStatus3::BudgetExhausted,
            evaluated: Vec::new(),
            reports: Vec::new(),
            best: None,
            undecided_rankings: Vec::new(),
            facts: vec!["portfolio budget allowed no algorithms".into()],
        });
    }

    let algorithms = cuboid_portfolio_algorithms();
    let mut evaluated = Vec::new();
    let mut reports = Vec::new();
    let mut best = None::<CuboidHeuristicReport3>;
    let mut undecided_rankings = Vec::new();
    for (heuristic, algorithm) in algorithms.into_iter().take(budget.max_algorithms) {
        let report = algorithm(bin, items)?;
        if best
            .as_ref()
            .is_none_or(|current| cuboid_report_better(&report, current, &mut undecided_rankings))
        {
            best = Some(report.clone());
        }
        evaluated.push(heuristic);
        reports.push(report);
    }

    Ok(CuboidPortfolioReport3 {
        status: CuboidPortfolioStatus3::Complete,
        evaluated,
        reports,
        best,
        undecided_rankings,
        facts: Vec::new(),
    })
}

/// Run one fixed-orientation sheet proposal and return its replay or packing error.
type SheetAlgorithm2 = fn(&SheetBin2, &[SheetItem2]) -> PackResult<SheetHeuristicReport2>;
/// Run one fixed-orientation cuboid proposal and return its replay or packing error.
type CuboidAlgorithm3 = fn(&Bin3, &[Item3]) -> PackResult<CuboidHeuristicReport3>;

/// Pair the thirteen public sheet algorithm labels with callbacks in budget-prefix order.
fn sheet_portfolio_algorithms() -> Vec<(SheetHeuristic2, SheetAlgorithm2)> {
    vec![
        (
            SheetHeuristic2::NextFitDecreasingHeight,
            shelf_next_fit_decreasing_height_2d,
        ),
        (
            SheetHeuristic2::FirstFitDecreasingHeight,
            shelf_first_fit_decreasing_height_2d,
        ),
        (
            SheetHeuristic2::BestFitDecreasingHeight,
            shelf_best_fit_decreasing_height_2d,
        ),
        (SheetHeuristic2::SkylineBottomLeft, skyline_bottom_left_2d),
        (
            SheetHeuristic2::SkylineMinimumWaste,
            skyline_minimum_waste_2d,
        ),
        (
            SheetHeuristic2::MaxRectsBestShortSideFit,
            maxrects_best_short_side_fit_2d,
        ),
        (
            SheetHeuristic2::MaxRectsBestLongSideFit,
            maxrects_best_long_side_fit_2d,
        ),
        (
            SheetHeuristic2::MaxRectsBestAreaFit,
            maxrects_best_area_fit_2d,
        ),
        (SheetHeuristic2::MaxRectsBottomLeft, maxrects_bottom_left_2d),
        (
            SheetHeuristic2::MaxRectsContactPoint,
            maxrects_contact_point_2d,
        ),
        (
            SheetHeuristic2::GuillotineBestAreaFit,
            guillotine_best_area_fit_2d,
        ),
        (
            SheetHeuristic2::GuillotineBestShortSideFit,
            guillotine_best_short_side_fit_2d,
        ),
        (
            SheetHeuristic2::GuillotineBestLongSideFit,
            guillotine_best_long_side_fit_2d,
        ),
    ]
}

/// Pair the ten public cuboid algorithm labels with callbacks in budget-prefix order.
fn cuboid_portfolio_algorithms() -> Vec<(CuboidHeuristic3, CuboidAlgorithm3)> {
    vec![
        (
            CuboidHeuristic3::FirstFitDecreasingVolume,
            cuboid_first_fit_decreasing_volume_3d,
        ),
        (
            CuboidHeuristic3::BestFitDecreasingVolume,
            cuboid_best_fit_decreasing_volume_3d,
        ),
        (
            CuboidHeuristic3::FirstFitDecreasingMaxSide,
            cuboid_first_fit_decreasing_max_side_3d,
        ),
        (
            CuboidHeuristic3::BestFitDecreasingMaxSide,
            cuboid_best_fit_decreasing_max_side_3d,
        ),
        (
            CuboidHeuristic3::FirstFitDecreasingFootprintArea,
            cuboid_first_fit_decreasing_footprint_area_3d,
        ),
        (
            CuboidHeuristic3::BestFitDecreasingFootprintArea,
            cuboid_best_fit_decreasing_footprint_area_3d,
        ),
        (
            CuboidHeuristic3::ExtremePointDecreasingVolume,
            cuboid_extreme_point_decreasing_volume_3d,
        ),
        (
            CuboidHeuristic3::MaximalSpaceDecreasingVolume,
            cuboid_maximal_space_decreasing_volume_3d,
        ),
        (
            CuboidHeuristic3::GuillotineBestVolumeFit,
            cuboid_guillotine_best_volume_fit_3d,
        ),
        (
            CuboidHeuristic3::LaffLargestAreaFitFirst,
            cuboid_laff_largest_area_fit_first_3d,
        ),
    ]
}

/// Decide whether this challenger displaces the incumbent under the sheet ranking.
fn sheet_report_better(
    candidate: &SheetHeuristicReport2,
    current: &SheetHeuristicReport2,
    undecided: &mut Vec<UndecidedPortfolioRanking<SheetHeuristic2>>,
) -> bool {
    let candidate_rank = feasibility_rank(candidate.replay.status);
    let current_rank = feasibility_rank(current.replay.status);
    if candidate_rank != current_rank {
        return candidate_rank < current_rank;
    }
    if candidate.replay.objective.unplaced_items != current.replay.objective.unplaced_items {
        return candidate.replay.objective.unplaced_items < current.replay.objective.unplaced_items;
    }
    prefer_used_measure(
        &candidate.replay.objective.used_area,
        &current.replay.objective.used_area,
        candidate.replay.objective.duplicate_placements
            < current.replay.objective.duplicate_placements,
        UndecidedPortfolioRanking {
            incumbent: current.heuristic,
            challenger: candidate.heuristic,
        },
        undecided,
    )
}

/// Apply the same ordered ranking to a cuboid replay, comparing used volume.
fn cuboid_report_better(
    candidate: &CuboidHeuristicReport3,
    current: &CuboidHeuristicReport3,
    undecided: &mut Vec<UndecidedPortfolioRanking<CuboidHeuristic3>>,
) -> bool {
    let candidate_rank = feasibility_rank(candidate.replay.feasibility.status);
    let current_rank = feasibility_rank(current.replay.feasibility.status);
    if candidate_rank != current_rank {
        return candidate_rank < current_rank;
    }
    if candidate.replay.objective.unplaced_items != current.replay.objective.unplaced_items {
        return candidate.replay.objective.unplaced_items < current.replay.objective.unplaced_items;
    }
    prefer_used_measure(
        &candidate.replay.objective.used_volume,
        &current.replay.objective.used_volume,
        candidate.replay.objective.duplicate_placements
            < current.replay.objective.duplicate_placements,
        UndecidedPortfolioRanking {
            incumbent: current.heuristic,
            challenger: candidate.heuristic,
        },
        undecided,
    )
}

/// A smaller rank wins. An undecided replay precedes a proved infeasible one.
fn feasibility_rank(status: FeasibilityStatus) -> u8 {
    match status {
        FeasibilityStatus::Feasible => 0,
        FeasibilityStatus::Unknown => 1,
        FeasibilityStatus::Infeasible => 2,
    }
}

/// Test strict improvement first, then check for a tie. Preserve a decision from
/// either query and use the duplicate count only on certified equality.
fn prefer_used_measure<H>(
    candidate: &Real,
    current: &Real,
    fewer_duplicates: bool,
    pair: UndecidedPortfolioRanking<H>,
    undecided: &mut Vec<UndecidedPortfolioRanking<H>>,
) -> bool {
    use std::cmp::Ordering;
    let first = crate::predicate::compare(candidate, current);
    if first == Some(Ordering::Greater) {
        return true;
    }
    match crate::predicate::compare(candidate, current).or(first) {
        Some(Ordering::Equal) => fewer_duplicates,
        Some(order) => order.is_gt(),
        None => {
            undecided.push(pair);
            false
        }
    }
}
