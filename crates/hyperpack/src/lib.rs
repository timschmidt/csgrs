//! Packing proposals, exact feasibility replay and bounded search.
//!
//! Stock, sheet and cuboid models use [`Real`] extents and stable [`ItemId`]s.
//! Replay checks containment and interior separation for supplied placements.
//! The objective counts unplaced inventory even when the placed subset is
//! feasible. Orientation, clearance, support and load have separate inputs and
//! verification functions. [`PackError`] describes input or construction errors.
//! An admitted replay can still return [`FeasibilityStatus::Unknown`].
//!
//! For example, a feasible shelf proposal on a unit sheet can omit a rectangle
//! that is wider than the sheet.
//!
//! ```
//! use hyperpack::{FeasibilityStatus, ItemId, Rect2, SheetBin2, SheetItem2,
//!     shelf_first_fit_decreasing_height_2d};
//!
//! let unit = Rect2::new(1.into(), 1.into())?;
//! let bin = SheetBin2::new(unit.clone());
//! let items = [
//!     SheetItem2::new(ItemId::new("tile")?, unit),
//!     SheetItem2::new(ItemId::new("strip")?, Rect2::new(2.into(), 1.into())?),
//! ];
//! let report = shelf_first_fit_decreasing_height_2d(&bin, &items)?;
//! assert_eq!(report.replay.status, FeasibilityStatus::Feasible);
//! assert_eq!(report.replay.objective.unplaced_items, 1);
//! assert_eq!(report.rejected, [items[1].id.clone()]);
//! assert!(report.undecided_fit_items.is_empty());
//! # Ok::<(), hyperpack::PackError>(())
//! ```

pub mod analysis;
pub mod bounds;
pub mod clearance;
pub mod domain;
pub mod error;
pub mod heuristic2d;
pub mod heuristic3d;
pub mod irregular2d;
pub mod model;
pub mod model_export;
pub mod multibin;
pub mod objective;
pub mod orientation;
pub mod portfolio;
mod predicate;
pub mod replay;
pub mod search;
pub mod sheet;
pub mod snapshot;
pub mod solver;
pub mod stock;
pub mod support;

/// Inventory analysis and placement ordering retain the exact dimension and grid evidence used by a cuboid model.
pub use analysis::{
    DemandClass3, PackingAnalysis3, PackingDimensionFacts3, PackingGridFacts3, PlacementOrder3,
    analyze_packing_3d, order_placements_3d,
};
/// Capacity and incompatibility bounds describe the limits certified for the supplied items and bin.
pub use bounds::{
    CapacityBoundReport2, CapacityBoundReport3, CapacityBoundStatus, PairIncompatibility2,
    PairIncompatibility3, PairIncompatibilityReport2, PairIncompatibilityReport3,
    capacity_bounds_2d, capacity_bounds_3d, pair_incompatibilities_2d, pair_incompatibilities_3d,
};
/// Clearance replay checks placed pairs at the requested gap and reports unresolved separations.
pub use clearance::{
    ClearancePairEvidence2, ClearancePairEvidence3, ClearanceReport2, ClearanceReport3,
    ClearanceStatus2, ClearanceStatus3, verify_clearance_2d, verify_clearance_3d,
};
/// Domain handoffs retain source, provenance and qualification for externally supplied packing constraints.
pub use domain::{
    DomainBoxFact3, DomainConstraintHandoff, DomainCrate, DomainFactStatus, DomainHandoffReport,
    DomainHandoffStatus, DomainImportReport3, import_domain_bin_3d, import_domain_items_3d,
    summarize_domain_handoffs,
};
/// Packing validation and snapshot operations propagate typed failures through this result interface.
pub use error::{PackError, PackResult};
/// Fixed-orientation sheet proposals retain their candidate trace, omissions and subset replay.
pub use heuristic2d::{
    FreeRect2, PlacementCandidate2, SheetHeuristic2, SheetHeuristicReport2, SheetHeuristicTrace2,
    guillotine_best_area_fit_2d, guillotine_best_long_side_fit_2d,
    guillotine_best_short_side_fit_2d, maxrects_best_area_fit_2d, maxrects_best_long_side_fit_2d,
    maxrects_best_short_side_fit_2d, maxrects_bottom_left_2d, maxrects_contact_point_2d,
    shelf_best_fit_decreasing_height_2d, shelf_first_fit_decreasing_height_2d,
    shelf_next_fit_decreasing_height_2d, skyline_bottom_left_2d, skyline_minimum_waste_2d,
};
/// Cuboid proposals retain site counts, unresolved decisions and replay of emitted placements.
pub use heuristic3d::{
    CandidatePoint3, CuboidHeuristic3, CuboidHeuristicReport3, CuboidHeuristicTrace3, FreeBox3,
    PlacementCandidate3, cuboid_best_fit_decreasing_footprint_area_3d,
    cuboid_best_fit_decreasing_max_side_3d, cuboid_best_fit_decreasing_volume_3d,
    cuboid_extreme_point_decreasing_volume_3d, cuboid_first_fit_decreasing_footprint_area_3d,
    cuboid_first_fit_decreasing_max_side_3d, cuboid_first_fit_decreasing_volume_3d,
    cuboid_guillotine_best_volume_fit_3d, cuboid_laff_largest_area_fit_first_3d,
    cuboid_maximal_space_decreasing_volume_3d,
};
/// Exact scalar used for model dimensions, placement coordinates and objective values.
pub use hyperreal::Real;
/// Convex line-contour packing uses exact configuration-space regions to propose or verify translations.
pub use irregular2d::{
    IrregularBottomLeftReport2, IrregularNoFitPair2, IrregularPackError2, IrregularPackResult2,
    IrregularPacking2, IrregularSheetItem2, IrregularSheetObjective2, IrregularSheetPlacement2,
    IrregularSheetVerification2,
};
/// Cuboid inventory, container and proposal records carry dimensions, identities and reported evidence.
pub use model::{
    AxisBox3, Bin3, ContainerFrame3, FreeSpaceReport3, HeuristicFamily, Item3, ItemId,
    LowerBoundReport, PackingReport3, Placement3,
};
/// No-overlap export retains placement bounds and alternative axis inequalities for a solver consumer.
pub use model_export::{
    ModelExportStatus2, ModelExportStatus3, NoOverlapDisjunct2, NoOverlapDisjunct3,
    NoOverlapModelReport2, NoOverlapModelReport3, PairNoOverlapDisjunction2,
    PairNoOverlapDisjunction3, PlacementDomain2, PlacementDomain3, export_no_overlap_model_2d,
    export_no_overlap_model_3d,
};
/// Named-bin replay combines per-bin geometry with inventory-wide assignment and cost accounting.
pub use multibin::{
    BinId, BinInstance3, BinReplay3, MultiBinObjective3, MultiBinPlacement3, MultiBinVerification3,
    verify_multi_bin_packing_3d,
};
/// Height and lexicographic objectives compare layouts through exact scalar decisions.
pub use objective::{
    HeightObjective3, ObjectiveComparison3, ObjectiveTerm3, compare_objectives_3d,
    height_objective_3d,
};
/// Cardinal cuboid orientations permute dimensions under the item’s allowed-orientation policy.
pub use orientation::{
    Orientation3, OrientationValidationReport3, OrientedItem3, OrientedPackingVerification3,
    OrientedPlacement3, verify_oriented_packing_3d,
};
/// Identifies both source replays when a portfolio cannot order their used measures.
pub use portfolio::UndecidedPortfolioRanking;
/// A portfolio ranks the evaluated prefix of a deterministic heuristic schedule and retains each replay.
pub use portfolio::{
    CuboidPortfolioBudget3, CuboidPortfolioReport3, CuboidPortfolioStatus3, SheetPortfolioBudget2,
    SheetPortfolioReport2, SheetPortfolioStatus2, auto_cuboid_portfolio_3d,
    auto_sheet_portfolio_2d,
};
/// Fixed-orientation cuboid replay returns geometric feasibility and separate inventory accounting.
pub use replay::{
    FeasibilityReplay3, FeasibilityStatus, ObjectiveReport3, PackingVerification3,
    verify_packing_3d,
};
/// Unresolved packing and ranking decisions across a search run.
pub use search::SearchUncertainty3;
/// Order and relocation searches retain replayed layouts, scoped work counts and their stopping reason.
pub use search::{
    BinEmptyingConfig3, BinEmptyingMove3, BinEmptyingReport3, BinEmptyingStatus3,
    LocalSearchConfig3, LocalSearchReport3, LocalSearchStatus3, MultiBinEvaluation3,
    MultistartConfig3, MultistartReport3, MultistartStatus3, OrderEvaluation3, OrderMove3,
    ReinsertMove3, ReinsertUnplacedConfig3, ReinsertUnplacedReport3, ReinsertUnplacedStatus3,
    SeededOrderEvaluation3, TabuSearchConfig3, TabuSearchReport3, TabuSearchStatus3, empty_bins_3d,
    local_search_order_3d, multistart_order_3d, reinsert_unplaced_order_3d, tabu_search_order_3d,
};
/// Rectangular sheet replay uses exact extents and translations, with optional cardinal orientation admission.
pub use sheet::{
    Orientation2, OrientationValidationReport2, OrientedSheetItem2, OrientedSheetPlacement2,
    OrientedSheetVerification2, Rect2, SheetBin2, SheetItem2, SheetObjective2, SheetPlacement2,
    SheetVerification2, verify_oriented_packing_2d, verify_packing_2d,
};
/// Snapshot readers and writers carry packing models and placements for subsequent replay.
pub use snapshot::{
    PackingSnapshot, snapshot_packing_3d_binary, snapshot_packing_3d_text,
    snapshot_sheet_2d_binary, snapshot_sheet_2d_text, snapshot_stock_1d_binary,
    snapshot_stock_1d_text,
};
/// Bounded one-bin search reports its incumbent and the limits or geometric blockers on completion.
pub use solver::{
    ExactSearchBlocker3, ExactSearchLimit3, ExactSearchReport3, ExactSearchStatus3,
    branch_and_bound_one_bin_3d,
};
/// One-dimensional stock replay checks closed containment and interior separation of placed lengths.
pub use stock::{
    StockBin1, StockItem1, StockObjective1, StockPlacement1, StockVerification1, verify_packing_1d,
};
/// Cuboid support and direct-stack load replay apply separately supplied contact and weight policies.
pub use support::{
    ItemWeight3, LoadEvidence3, LoadLimit3, LoadReport3, SupportEvidence3, SupportPolicy3,
    SupportReport3, SupportStatus3, verify_direct_stack_load_3d, verify_support_3d,
};
