//! Exact-aware 2D heuristic proposal reports.
//!
//! Shelf rows, skyline edge sites and local free-rectangle partitions propose
//! fixed-orientation placements of positive exact rectangles on one sheet.
//! Every engine replays its emitted subset against the source inventory.
//! Invalid public dimensions or identifiers can fail that replay. A feasible
//! subset can still leave items unplaced. Inspect the omissions and trace for
//! strict comparisons that declined during proposal generation.
//!
//! Shelf ordering can require quadratic work with symbolic heights. Skyline
//! tests each generated site against previous placements. These engines have
//! no total-work limit and provide no certificate of global optimality.

use hyperreal::{Real, RealSign};

use crate::{
    FeasibilityStatus, ItemId, PackResult, Rect2, SheetBin2, SheetItem2, SheetPlacement2,
    SheetVerification2, verify_packing_2d,
};

/// 2D heuristic family implemented by this module.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SheetHeuristic2 {
    /// Next-fit decreasing-height shelf proposal.
    NextFitDecreasingHeight,
    /// First-fit decreasing-height shelf proposal.
    FirstFitDecreasingHeight,
    /// Best-fit decreasing-height shelf proposal.
    BestFitDecreasingHeight,
    /// Bottom-left skyline-style proposal.
    SkylineBottomLeft,
    /// Minimum-waste skyline-style proposal.
    SkylineMinimumWaste,
    /// MaxRects best-short-side-fit proposal.
    MaxRectsBestShortSideFit,
    /// MaxRects best-long-side-fit proposal.
    MaxRectsBestLongSideFit,
    /// MaxRects best-area-fit proposal.
    MaxRectsBestAreaFit,
    /// MaxRects bottom-left proposal.
    MaxRectsBottomLeft,
    /// MaxRects contact-point proposal.
    MaxRectsContactPoint,
    /// Guillotine best-area-fit proposal.
    GuillotineBestAreaFit,
    /// Guillotine best-short-side-fit proposal.
    GuillotineBestShortSideFit,
    /// Guillotine best-long-side-fit proposal.
    GuillotineBestLongSideFit,
}

/// Exact rectangle retained by a proposal. Its interpretation depends on the engine.
#[derive(Clone, Debug, PartialEq)]
pub struct FreeRect2 {
    /// Exact x origin.
    pub x: Real,
    /// Exact y origin.
    pub y: Real,
    /// Exact width.
    pub width: Real,
    /// Exact height.
    pub height: Real,
}

/// Candidate placement emitted before exact replay acceptance.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacementCandidate2 {
    /// Proposed placement.
    pub placement: SheetPlacement2,
    /// Exact item size used by this fixed-orientation candidate.
    pub size: Rect2,
    /// Shelf, skyline point or partition index at the time this candidate was selected.
    pub shelf_index: usize,
}

/// Trace counters for a 2D heuristic proposal.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct SheetHeuristicTrace2 {
    /// Items considered in deterministic heuristic order.
    pub considered_items: usize,
    /// Candidate placements emitted.
    pub emitted_candidates: usize,
    /// Shelf count, largest selected skyline point index plus one, or the partition
    /// length after the latest accepted placement. Starts at zero in each engine.
    pub opened_shelves: usize,
    /// Items for which the engine emitted no placement.
    pub rejected_items: usize,
    /// Comparison charges at instrumented proposal sites. A compound test can short-circuit.
    pub exact_comparisons: usize,
    /// Unresolved height comparisons that stopped a shelf insertion.
    pub undecided_orderings: usize,
    /// Sheet-size or visited placement tests whose combined constraints remained undecided.
    /// Includes attempts followed by a certified placement elsewhere.
    pub undecided_candidate_fits: usize,
    /// Unresolved strict queries in candidate ranking, including tests at score tie-breaks.
    pub undecided_score_comparisons: usize,
    /// Contact-point sites whose full edge-contact sum could not be certified.
    pub undecided_contact_scores: usize,
    /// Residual rectangles omitted because their admission remained undecided.
    pub undecided_free_rects: usize,
    /// Origins inspected by skyline and partition scans. Shelf scans leave this zero.
    pub candidate_positions: usize,
}

impl SheetHeuristicTrace2 {
    /// Count an unresolved combined fit once. Only a certified fit can emit a site.
    fn certified_fit(&mut self, fit: Option<bool>) -> bool {
        if fit.is_none() {
            self.undecided_candidate_fits += 1;
        }
        fit == Some(true)
    }

    /// Test both extents against one bounding rectangle. Either oversize axis rules out a fit.
    fn size_fits(&mut self, size: &Rect2, width: &Real, height: &Real) -> bool {
        self.exact_comparisons += 2;
        self.certified_fit(crate::predicate::decide_all!(
            leq(&size.x, width),
            leq(&size.y, height)
        ))
    }

    /// An unresolved comparison keeps the incumbent ranking.
    fn score_test(&mut self, test: Option<bool>) -> bool {
        if test.is_none() {
            self.undecided_score_comparisons += 1;
        }
        test == Some(true)
    }

    /// Keep a residual only after its extent conditions are certified.
    fn keep_residual(&mut self, decision: Option<bool>) -> bool {
        if decision.is_none() {
            self.undecided_free_rects += 1;
        }
        decision == Some(true)
    }
}

/// Retain the order of all omissions and the subset affected by fit uncertainty.
#[derive(Default)]
struct Rejections2 {
    /// Items skipped during the proposal.
    ids: Vec<ItemId>,
    /// Skipped items whose fit counter advanced during their scan.
    undecided: Vec<ItemId>,
}

impl Rejections2 {
    /// Record one omitted item using the fit count saved before its first test.
    fn record(&mut self, item: &SheetItem2, before: usize, trace: &mut SheetHeuristicTrace2) {
        trace.rejected_items += 1;
        self.ids.push(item.id.clone());
        if trace.undecided_candidate_fits > before {
            self.undecided.push(item.id.clone());
        }
    }
}

/// Full proposal plus exact replay report for a 2D heuristic.
#[derive(Clone, Debug, PartialEq)]
pub struct SheetHeuristicReport2 {
    /// Heuristic family.
    pub heuristic: SheetHeuristic2,
    /// Candidate placements proposed before replay.
    pub candidates: Vec<PlacementCandidate2>,
    /// Shelf row tails and unused upper strip, or the current partition for MaxRects
    /// and guillotine. Skyline entries record right and top strips at placement time
    /// and can overlap occupied space in the final layout.
    pub free_rects: Vec<FreeRect2>,
    /// Trace counters.
    pub trace: SheetHeuristicTrace2,
    /// Replay of the emitted subset, with inventory-wide counts of placed and unplaced items.
    pub replay: SheetVerification2,
    /// Item ids rejected by the proposal stage.
    pub rejected: Vec<ItemId>,
    /// Rejected items with an undecided sheet-size or visited placement test.
    pub undecided_fit_items: Vec<ItemId>,
}

/// Verify selected placements and preserve each omission alongside the subset's replay.
fn replay_proposal(
    bin: &SheetBin2,
    items: &[SheetItem2],
    heuristic: SheetHeuristic2,
    candidates: Vec<PlacementCandidate2>,
    free_rects: Vec<FreeRect2>,
    trace: SheetHeuristicTrace2,
    rejected: Rejections2,
) -> PackResult<SheetHeuristicReport2> {
    let placements = candidates
        .iter()
        .map(|candidate| candidate.placement.clone())
        .collect::<Vec<_>>();
    let mut replay = verify_packing_2d(bin, items, &placements)?;
    if !rejected.ids.is_empty() && replay.status == FeasibilityStatus::Feasible {
        replay
            .facts
            .push("proposal rejected at least one item before replay".into());
    }

    Ok(SheetHeuristicReport2 {
        heuristic,
        candidates,
        free_rects,
        trace,
        replay,
        rejected: rejected.ids,
        undecided_fit_items: rejected.undecided,
    })
}

/// Proposes a fixed-orientation 2D layout with next-fit decreasing-height shelves.
///
/// Rational heights sort stably in decreasing order. With symbolic heights an item
/// moves left only across a certified smaller predecessor. An unresolved comparison
/// stops that insertion and increments the trace. The heuristic only emits a
/// proposal. Consumers should inspect [`SheetHeuristicReport2::replay`] before
/// treating placements as feasible.
pub fn shelf_next_fit_decreasing_height_2d(
    bin: &SheetBin2,
    items: &[SheetItem2],
) -> PackResult<SheetHeuristicReport2> {
    shelf_decreasing_height_2d(bin, items, SheetHeuristic2::NextFitDecreasingHeight)
}

/// Proposes a fixed-orientation 2D layout with first-fit decreasing-height shelves.
///
/// After the same height ordering as [`shelf_next_fit_decreasing_height_2d`],
/// choose the first shelf with certified width and height for the item. Try
/// a new row when no visited shelf has a certified fit. Replay checks the emitted subset.
pub fn shelf_first_fit_decreasing_height_2d(
    bin: &SheetBin2,
    items: &[SheetItem2],
) -> PackResult<SheetHeuristicReport2> {
    shelf_decreasing_height_2d(bin, items, SheetHeuristic2::FirstFitDecreasingHeight)
}

/// Proposes a fixed-orientation 2D layout with best-fit decreasing-height shelves.
///
/// After the same height ordering as [`shelf_next_fit_decreasing_height_2d`],
/// compare the shelves that can accept an item and choose the least
/// certified remaining width after placement. Uncertified best-fit comparisons
/// keep deterministic first-seen order.
pub fn shelf_best_fit_decreasing_height_2d(
    bin: &SheetBin2,
    items: &[SheetItem2],
) -> PackResult<SheetHeuristicReport2> {
    shelf_decreasing_height_2d(bin, items, SheetHeuristic2::BestFitDecreasingHeight)
}

/// Proposes a fixed-orientation 2D layout with bottom-left skyline candidates.
///
/// The candidate set is generated from exact edge events of already placed
/// rectangles. Among certified feasible candidates, the proposal chooses the
/// lowest `y` and then lowest `x`, a standard bottom-left heuristic rule. The
/// returned layout remains a proposal and is accepted only through exact replay.
pub fn skyline_bottom_left_2d(
    bin: &SheetBin2,
    items: &[SheetItem2],
) -> PackResult<SheetHeuristicReport2> {
    let mut trace = SheetHeuristicTrace2 {
        considered_items: items.len(),
        ..Default::default()
    };
    let mut candidates = Vec::<PlacementCandidate2>::new();
    let mut rejected = Rejections2::default();
    let mut free_rects = Vec::new();

    for item in items {
        let before = trace.undecided_candidate_fits;
        if !trace.size_fits(&item.size, &bin.size.x, &bin.size.y) {
            rejected.record(item, before, &mut trace);
            continue;
        }

        let mut best = None::<(Real, Real, usize)>;
        for (point_index, (x, y)) in skyline_candidate_points(&candidates)
            .into_iter()
            .enumerate()
        {
            trace.candidate_positions += 1;
            if !candidate_fits(bin, item, &candidates, &x, &y, &mut trace) {
                continue;
            }
            match &best {
                None => best = Some((x, y, point_index)),
                Some((best_x, best_y, _)) => {
                    trace.exact_comparisons += 1;
                    let lower_y = trace.score_test(lt(&y, best_y));
                    trace.exact_comparisons += 1;
                    let same_y_lower_x =
                        trace.score_test(exact_eq(&y, best_y)) && trace.score_test(lt(&x, best_x));
                    if lower_y || same_y_lower_x {
                        best = Some((x, y, point_index));
                    }
                }
            }
        }

        match best {
            Some((x, y, point_index)) => {
                candidates.push(PlacementCandidate2 {
                    placement: SheetPlacement2 {
                        item: item.id.clone(),
                        x: x.clone(),
                        y: y.clone(),
                    },
                    size: item.size.clone(),
                    shelf_index: point_index,
                });
                trace.emitted_candidates += 1;
                trace.opened_shelves = trace.opened_shelves.max(point_index + 1);
                push_skyline_residuals(&mut free_rects, bin, item, &x, &y, &mut trace);
            }
            None => {
                rejected.record(item, before, &mut trace);
            }
        }
    }

    replay_proposal(
        bin,
        items,
        SheetHeuristic2::SkylineBottomLeft,
        candidates,
        free_rects,
        trace,
        rejected,
    )
}

/// Proposes a fixed-orientation 2D layout with minimum-waste skyline candidates.
///
/// The candidate set is the same exact edge-event set used by
/// [`skyline_bottom_left_2d`]. Among certified feasible candidates, the
/// heuristic minimizes exact enclosing-rectangle residual area,
/// `(x + width) * (y + height) - item_area`, then uses bottom-left
/// tie-breaking. As with all heuristic paths here, the result is accepted only
/// through exact replay.
pub fn skyline_minimum_waste_2d(
    bin: &SheetBin2,
    items: &[SheetItem2],
) -> PackResult<SheetHeuristicReport2> {
    let mut trace = SheetHeuristicTrace2 {
        considered_items: items.len(),
        ..Default::default()
    };
    let mut candidates = Vec::<PlacementCandidate2>::new();
    let mut rejected = Rejections2::default();
    let mut free_rects = Vec::new();

    for item in items {
        let before = trace.undecided_candidate_fits;
        if !trace.size_fits(&item.size, &bin.size.x, &bin.size.y) {
            rejected.record(item, before, &mut trace);
            continue;
        }

        let mut best = None::<SkylineWasteChoice2>;
        for (point_index, (x, y)) in skyline_candidate_points(&candidates)
            .into_iter()
            .enumerate()
        {
            trace.candidate_positions += 1;
            if !candidate_fits(bin, item, &candidates, &x, &y, &mut trace) {
                continue;
            }
            let waste = skyline_candidate_waste(item, &x, &y);
            let choice = SkylineWasteChoice2 {
                x,
                y,
                point_index,
                waste,
            };
            match &best {
                None => best = Some(choice),
                Some(current) => {
                    trace.exact_comparisons += 1;
                    let lower_waste = trace.score_test(lt(&choice.waste, &current.waste));
                    trace.exact_comparisons += 1;
                    let same_waste = trace.score_test(exact_eq(&choice.waste, &current.waste));
                    if lower_waste
                        || (same_waste && skyline_bottom_left_better(&choice, current, &mut trace))
                    {
                        best = Some(choice);
                    }
                }
            }
        }

        match best {
            Some(choice) => {
                candidates.push(PlacementCandidate2 {
                    placement: SheetPlacement2 {
                        item: item.id.clone(),
                        x: choice.x.clone(),
                        y: choice.y.clone(),
                    },
                    size: item.size.clone(),
                    shelf_index: choice.point_index,
                });
                trace.emitted_candidates += 1;
                trace.opened_shelves = trace.opened_shelves.max(choice.point_index + 1);
                push_skyline_residuals(
                    &mut free_rects,
                    bin,
                    item,
                    &choice.x,
                    &choice.y,
                    &mut trace,
                );
            }
            None => {
                rejected.record(item, before, &mut trace);
            }
        }
    }

    replay_proposal(
        bin,
        items,
        SheetHeuristic2::SkylineMinimumWaste,
        candidates,
        free_rects,
        trace,
        rejected,
    )
}

/// Proposes a fixed-orientation 2D layout with a MaxRects best-short-side-fit scan.
///
/// Chooses a free rectangle minimizing the shorter leftover side, then the
/// longer leftover side. The free-rectangle split is intentionally conservative
/// and report-bearing; exact replay remains the acceptance gate.
pub fn maxrects_best_short_side_fit_2d(
    bin: &SheetBin2,
    items: &[SheetItem2],
) -> PackResult<SheetHeuristicReport2> {
    maxrects_2d(bin, items, SheetHeuristic2::MaxRectsBestShortSideFit)
}

/// Proposes a fixed-orientation 2D layout with MaxRects best-long-side-fit scoring.
///
/// This uses the same exact free-rectangle scan as
/// [`maxrects_best_short_side_fit_2d`], but prioritizes the longer leftover
/// side before the shorter leftover side. The layout is still only accepted
/// after exact replay.
pub fn maxrects_best_long_side_fit_2d(
    bin: &SheetBin2,
    items: &[SheetItem2],
) -> PackResult<SheetHeuristicReport2> {
    maxrects_2d(bin, items, SheetHeuristic2::MaxRectsBestLongSideFit)
}

/// Proposes a fixed-orientation 2D layout with MaxRects best-area-fit scoring.
///
/// This follows the common MaxRects BAF rule: minimize exact free-area waste
/// first, then exact short-side residual as a deterministic tie-breaker. Exact
/// replay remains the acceptance gate.
pub fn maxrects_best_area_fit_2d(
    bin: &SheetBin2,
    items: &[SheetItem2],
) -> PackResult<SheetHeuristicReport2> {
    maxrects_2d(bin, items, SheetHeuristic2::MaxRectsBestAreaFit)
}

/// Proposes a fixed-orientation 2D layout with MaxRects bottom-left scoring.
///
/// This scans the same exact free-rectangle set as the other MaxRects variants
/// and chooses the feasible free rectangle with lowest exact `y`, then lowest
/// exact `x`. Exact replay remains the acceptance gate.
pub fn maxrects_bottom_left_2d(
    bin: &SheetBin2,
    items: &[SheetItem2],
) -> PackResult<SheetHeuristicReport2> {
    maxrects_2d(bin, items, SheetHeuristic2::MaxRectsBottomLeft)
}

/// Proposes a fixed-orientation 2D layout with MaxRects contact-point scoring.
///
/// Maximizes exact edge contact against the bin boundary and already placed
/// rectangles, then uses exact short/long-side residuals as deterministic
/// tie-breakers, then lower `y`. An unresolved contact sum keeps the incumbent
/// and qualifies the trace. The contact score is proposal evidence; exact replay decides
/// whether the emitted placement set is accepted.
pub fn maxrects_contact_point_2d(
    bin: &SheetBin2,
    items: &[SheetItem2],
) -> PackResult<SheetHeuristicReport2> {
    maxrects_2d(bin, items, SheetHeuristic2::MaxRectsContactPoint)
}

/// Proposes a fixed-orientation 2D layout with guillotine best-area-fit splits.
///
/// Guillotine cutting recursively splits the remaining sheet with full-width or
/// full-height cuts, a classical restriction in cutting and packing. This
/// proposal chooses the feasible free rectangle with least exact area waste,
/// then splits the used rectangle into exact right and top residual rectangles.
/// Guillotine structure is a combinatorial restriction; feasibility is still
/// accepted only after exact replay.
pub fn guillotine_best_area_fit_2d(
    bin: &SheetBin2,
    items: &[SheetItem2],
) -> PackResult<SheetHeuristicReport2> {
    guillotine_2d(bin, items, SheetHeuristic2::GuillotineBestAreaFit)
}

/// Proposes a fixed-orientation 2D layout with guillotine best-short-side-fit splits.
///
/// This uses the same exact full-cut residual state as
/// [`guillotine_best_area_fit_2d`], but selects the feasible free rectangle
/// minimizing the shorter exact leftover side before area waste. The score only
/// chooses a proposal; exact replay remains authoritative.
pub fn guillotine_best_short_side_fit_2d(
    bin: &SheetBin2,
    items: &[SheetItem2],
) -> PackResult<SheetHeuristicReport2> {
    guillotine_2d(bin, items, SheetHeuristic2::GuillotineBestShortSideFit)
}

/// Proposes a fixed-orientation 2D layout with guillotine best-long-side-fit splits.
///
/// This selects the feasible free rectangle minimizing the longer exact
/// leftover side before area waste. The retained free rectangles are
/// guillotine scheduling evidence, not proof; acceptance still comes from
/// [`verify_packing_2d`].
pub fn guillotine_best_long_side_fit_2d(
    bin: &SheetBin2,
    items: &[SheetItem2],
) -> PackResult<SheetHeuristicReport2> {
    guillotine_2d(bin, items, SheetHeuristic2::GuillotineBestLongSideFit)
}

/// Scan source items against the current disjoint partition. Split only the selected cell.
/// A placement spanning several cells can be missed even when it fits the sheet.
fn maxrects_2d(
    bin: &SheetBin2,
    items: &[SheetItem2],
    heuristic: SheetHeuristic2,
) -> PackResult<SheetHeuristicReport2> {
    let mut trace = SheetHeuristicTrace2 {
        considered_items: items.len(),
        ..Default::default()
    };
    let mut free_rects = vec![FreeRect2 {
        x: Real::zero(),
        y: Real::zero(),
        width: bin.size.x.clone(),
        height: bin.size.y.clone(),
    }];
    let mut candidates = Vec::new();
    let mut rejected = Rejections2::default();

    for item in items {
        let before = trace.undecided_candidate_fits;
        if !trace.size_fits(&item.size, &bin.size.x, &bin.size.y) {
            rejected.record(item, before, &mut trace);
            continue;
        }

        let mut best = None::<MaxRectsChoice2>;
        for (free_index, free) in free_rects.iter().enumerate() {
            trace.candidate_positions += 1;
            if !trace.size_fits(&item.size, &free.width, &free.height) {
                continue;
            }
            let width_left = free.width.clone() - item.size.x.clone();
            let height_left = free.height.clone() - item.size.y.clone();
            let short_side = min_exact(&width_left, &height_left, &mut trace);
            let long_side = max_exact(&width_left, &height_left, &mut trace);
            let area_fit = free.width.clone() * free.height.clone() - item.size.area();
            let contact_score = if heuristic == SheetHeuristic2::MaxRectsContactPoint {
                let score = maxrects_contact_score(bin, item, free, &candidates, &mut trace);
                if score.is_none() {
                    trace.undecided_contact_scores += 1;
                }
                score
            } else {
                None
            };
            let choice = MaxRectsChoice2 {
                free_index,
                x: free.x.clone(),
                y: free.y.clone(),
                width_left,
                height_left,
                short_side,
                long_side,
                area_fit,
                contact_score,
            };
            match &best {
                None => best = Some(choice),
                Some(current) => {
                    if maxrects_choice_better(&choice, current, heuristic, &mut trace) {
                        best = Some(choice);
                    }
                }
            }
        }

        match best {
            Some(choice) => {
                let used = free_rects.remove(choice.free_index);
                candidates.push(PlacementCandidate2 {
                    placement: SheetPlacement2 {
                        item: item.id.clone(),
                        x: choice.x.clone(),
                        y: choice.y.clone(),
                    },
                    size: item.size.clone(),
                    shelf_index: choice.free_index,
                });
                trace.emitted_candidates += 1;
                split_maxrects_free_rect(&mut free_rects, &used, item, &choice, &mut trace);
                trace.opened_shelves = free_rects.len();
            }
            None => {
                rejected.record(item, before, &mut trace);
            }
        }
    }

    replay_proposal(
        bin, items, heuristic, candidates, free_rects, trace, rejected,
    )
}

/// Place each source item at a certified cell origin, then make a horizontal full-cell cut
/// and a vertical cut through the lower strip. Unplaced items leave the partition intact.
fn guillotine_2d(
    bin: &SheetBin2,
    items: &[SheetItem2],
    heuristic: SheetHeuristic2,
) -> PackResult<SheetHeuristicReport2> {
    let mut trace = SheetHeuristicTrace2 {
        considered_items: items.len(),
        ..Default::default()
    };
    let mut free_rects = vec![FreeRect2 {
        x: Real::zero(),
        y: Real::zero(),
        width: bin.size.x.clone(),
        height: bin.size.y.clone(),
    }];
    let mut candidates = Vec::new();
    let mut rejected = Rejections2::default();

    for item in items {
        let before = trace.undecided_candidate_fits;
        let mut best = None::<GuillotineChoice2>;
        for (free_index, free) in free_rects.iter().enumerate() {
            trace.candidate_positions += 1;
            if !trace.size_fits(&item.size, &free.width, &free.height) {
                continue;
            }
            let area_waste = free.width.clone() * free.height.clone() - item.size.area();
            let short_side = min_exact(
                &(free.width.clone() - item.size.x.clone()),
                &(free.height.clone() - item.size.y.clone()),
                &mut trace,
            );
            let long_side = max_exact(
                &(free.width.clone() - item.size.x.clone()),
                &(free.height.clone() - item.size.y.clone()),
                &mut trace,
            );
            let choice = GuillotineChoice2 {
                free_index,
                x: free.x.clone(),
                y: free.y.clone(),
                area_waste,
                short_side,
                long_side,
            };
            match &best {
                None => best = Some(choice),
                Some(current) => {
                    if guillotine_choice_better(&choice, current, heuristic, &mut trace) {
                        best = Some(choice);
                    }
                }
            }
        }

        match best {
            Some(choice) => {
                let used = free_rects.remove(choice.free_index);
                candidates.push(PlacementCandidate2 {
                    placement: SheetPlacement2 {
                        item: item.id.clone(),
                        x: choice.x.clone(),
                        y: choice.y.clone(),
                    },
                    size: item.size.clone(),
                    shelf_index: choice.free_index,
                });
                trace.emitted_candidates += 1;
                split_guillotine_free_rect(&mut free_rects, &used, item, &choice, &mut trace);
                trace.opened_shelves = free_rects.len();
            }
            None => {
                rejected.record(item, before, &mut trace);
            }
        }
    }

    replay_proposal(
        bin, items, heuristic, candidates, free_rects, trace, rejected,
    )
}

/// Visit items in stable decreasing-height proposal order, reusing eligible rows or
/// opening one above the preceding rows. Replay propagates inventory validation errors.
fn shelf_decreasing_height_2d(
    bin: &SheetBin2,
    items: &[SheetItem2],
    heuristic: SheetHeuristic2,
) -> PackResult<SheetHeuristicReport2> {
    let mut trace = SheetHeuristicTrace2 {
        considered_items: items.len(),
        ..Default::default()
    };
    let mut ordered: Vec<_> = items.iter().collect();
    crate::predicate::sort_descending_by(
        &mut ordered,
        |item| &item.size.y,
        &mut trace.exact_comparisons,
        &mut trace.undecided_orderings,
    );

    let mut shelves = Vec::<ShelfState2>::new();
    let mut candidates = Vec::new();
    let mut rejected = Rejections2::default();
    let mut next_shelf_y = Real::zero();

    for item in ordered {
        let before = trace.undecided_candidate_fits;
        if !trace.size_fits(&item.size, &bin.size.x, &bin.size.y) {
            rejected.record(item, before, &mut trace);
            continue;
        }

        let selected = select_shelf(bin, &shelves, item, heuristic, &mut trace);
        let selected = match selected {
            Some(index) => index,
            None => {
                trace.exact_comparisons += 1;
                if !trace.certified_fit(leq(
                    &(next_shelf_y.clone() + item.size.y.clone()),
                    &bin.size.y,
                )) {
                    rejected.record(item, before, &mut trace);
                    continue;
                }
                let index = shelves.len();
                shelves.push(ShelfState2 {
                    cursor_x: Real::zero(),
                    y: next_shelf_y.clone(),
                    height: item.size.y.clone(),
                    index,
                });
                next_shelf_y += item.size.y.clone();
                trace.opened_shelves += 1;
                index
            }
        };

        trace.exact_comparisons += 1;
        if !trace.certified_fit(leq(
            &(shelves[selected].cursor_x.clone() + item.size.x.clone()),
            &bin.size.x,
        )) {
            rejected.record(item, before, &mut trace);
            continue;
        }

        candidates.push(PlacementCandidate2 {
            placement: SheetPlacement2 {
                item: item.id.clone(),
                x: shelves[selected].cursor_x.clone(),
                y: shelves[selected].y.clone(),
            },
            size: item.size.clone(),
            shelf_index: shelves[selected].index,
        });
        trace.emitted_candidates += 1;
        shelves[selected].cursor_x = shelves[selected].cursor_x.clone() + item.size.x.clone();
    }

    let mut free_rects = Vec::new();
    for shelf in &shelves {
        push_shelf_remainder(
            &mut free_rects,
            &shelf.cursor_x,
            &shelf.y,
            &bin.size.x,
            &shelf.height,
            &mut trace,
        );
    }
    trace.exact_comparisons += 1;
    if trace.keep_residual(leq(&next_shelf_y, &bin.size.y)) {
        let remaining_height = bin.size.y.clone() - next_shelf_y.clone();
        trace.exact_comparisons += 1;
        if trace.keep_residual(positive(&remaining_height)) {
            free_rects.push(FreeRect2 {
                x: Real::zero(),
                y: next_shelf_y,
                width: bin.size.x.clone(),
                height: remaining_height,
            });
        }
    }

    replay_proposal(
        bin, items, heuristic, candidates, free_rects, trace, rejected,
    )
}

/// Start at the origin and append the lower-right and upper-left vertex of each
/// preceding placement in emission order. Repeated coordinates keep separate indices.
fn skyline_candidate_points(candidates: &[PlacementCandidate2]) -> Vec<(Real, Real)> {
    let mut points = vec![(Real::zero(), Real::zero())];
    for candidate in candidates {
        points.push((
            candidate.placement.x.clone() + candidate.size.x.clone(),
            candidate.placement.y.clone(),
        ));
        points.push((
            candidate.placement.x.clone(),
            candidate.placement.y.clone() + candidate.size.y.clone(),
        ));
    }
    points
}

/// Require closed sheet containment and interior separation from every placement.
/// A proved conflict settles the site even after an earlier undecided constraint.
fn candidate_fits(
    bin: &SheetBin2,
    item: &SheetItem2,
    candidates: &[PlacementCandidate2],
    x: &Real,
    y: &Real,
    trace: &mut SheetHeuristicTrace2,
) -> bool {
    trace.exact_comparisons += 4;
    let mut fit = crate::predicate::decide_all!(
        nonnegative(x),
        nonnegative(y),
        leq(&(x.clone() + item.size.x.clone()), &bin.size.x),
        leq(&(y.clone() + item.size.y.clone()), &bin.size.y),
    );
    for candidate in candidates {
        if fit == Some(false) {
            break;
        }
        trace.exact_comparisons += 4;
        fit = crate::predicate::decide_all!(
            fit,
            rects_disjoint(
                x,
                y,
                &item.size,
                &candidate.placement.x,
                &candidate.placement.y,
                &candidate.size,
            )
        );
    }
    trace.certified_fit(fit)
}

/// Append the right and upper strips at a chosen origin when each has proved positive
/// extent. Subsequent skyline placements can occupy these historical strips.
fn push_skyline_residuals(
    free_rects: &mut Vec<FreeRect2>,
    bin: &SheetBin2,
    item: &SheetItem2,
    x: &Real,
    y: &Real,
    trace: &mut SheetHeuristicTrace2,
) {
    let right_width = bin.size.x.clone() - (x.clone() + item.size.x.clone());
    if trace.keep_residual(crate::predicate::decide_all!(
        positive(&right_width),
        positive(&item.size.y)
    )) {
        free_rects.push(FreeRect2 {
            x: x.clone() + item.size.x.clone(),
            y: y.clone(),
            width: right_width,
            height: item.size.y.clone(),
        });
    }
    let top_height = bin.size.y.clone() - (y.clone() + item.size.y.clone());
    if trace.keep_residual(crate::predicate::decide_all!(
        positive(&top_height),
        positive(&item.size.x)
    )) {
        free_rects.push(FreeRect2 {
            x: x.clone(),
            y: y.clone() + item.size.y.clone(),
            width: item.size.x.clone(),
            height: top_height,
        });
    }
}

/// Certified skyline site with the quantities needed for waste and bottom-left ranking.
#[derive(Clone, Debug, PartialEq)]
struct SkylineWasteChoice2 {
    /// Left coordinate at the inspected edge event.
    x: Real,
    /// Bottom coordinate at the inspected edge event.
    y: Real,
    /// Position in the origin and vertex sequence for this item.
    point_index: usize,
    /// Origin-anchored bounding area less the item area.
    waste: Real,
}

/// Fitting partition cell and its exact residual and ranking data.
#[derive(Clone, Debug, PartialEq)]
struct MaxRectsChoice2 {
    /// Index before removing the selected cell.
    free_index: usize,
    /// Left edge of the selected cell.
    x: Real,
    /// Bottom edge of the selected cell.
    y: Real,
    /// Cell width less item width for the right strip.
    width_left: Real,
    /// Cell height less item height for the upper strip.
    height_left: Real,
    /// Exact minimum of the two remaining extents.
    short_side: Real,
    /// Exact maximum of the two remaining extents.
    long_side: Real,
    /// Cell area less item area.
    area_fit: Real,
    /// Full edge-contact sum for a decided contact-point scan. Other rules leave it absent.
    contact_score: Option<Real>,
}

/// Candidate lower-left cut in a fitting partition cell.
#[derive(Clone, Debug, PartialEq)]
struct GuillotineChoice2 {
    /// Index used to remove the chosen cell before splitting it.
    free_index: usize,
    /// Left edge of the cut cell.
    x: Real,
    /// Bottom edge of the cut cell.
    y: Real,
    /// Cell area less item area before either cut.
    area_waste: Real,
    /// Smaller of the two remaining extents.
    short_side: Real,
    /// Larger of the two remaining extents.
    long_side: Real,
}

/// Prefer a certified improvement in the two scores chosen by the cutting rule.
fn guillotine_choice_better(
    choice: &GuillotineChoice2,
    current: &GuillotineChoice2,
    heuristic: SheetHeuristic2,
    trace: &mut SheetHeuristicTrace2,
) -> bool {
    match heuristic {
        SheetHeuristic2::GuillotineBestAreaFit => score_pair_better(
            &choice.area_waste,
            &current.area_waste,
            &choice.short_side,
            &current.short_side,
            trace,
        ),
        SheetHeuristic2::GuillotineBestShortSideFit => score_pair_better(
            &choice.short_side,
            &current.short_side,
            &choice.area_waste,
            &current.area_waste,
            trace,
        ),
        SheetHeuristic2::GuillotineBestLongSideFit => score_pair_better(
            &choice.long_side,
            &current.long_side,
            &choice.area_waste,
            &current.area_waste,
            trace,
        ),
        _ => false,
    }
}

/// Compare admitted partition sites under the requested scoring rule. A missing
/// contact total leaves the incumbent in place even when a later tie-break is known.
fn maxrects_choice_better(
    choice: &MaxRectsChoice2,
    current: &MaxRectsChoice2,
    heuristic: SheetHeuristic2,
    trace: &mut SheetHeuristicTrace2,
) -> bool {
    match heuristic {
        SheetHeuristic2::MaxRectsBestShortSideFit => score_pair_better(
            &choice.short_side,
            &current.short_side,
            &choice.long_side,
            &current.long_side,
            trace,
        ),
        SheetHeuristic2::MaxRectsBestLongSideFit => score_pair_better(
            &choice.long_side,
            &current.long_side,
            &choice.short_side,
            &current.short_side,
            trace,
        ),
        SheetHeuristic2::MaxRectsBestAreaFit => score_pair_better(
            &choice.area_fit,
            &current.area_fit,
            &choice.short_side,
            &current.short_side,
            trace,
        ),
        SheetHeuristic2::MaxRectsBottomLeft => {
            score_pair_better(&choice.y, &current.y, &choice.x, &current.x, trace)
        }
        SheetHeuristic2::MaxRectsContactPoint => {
            let (Some(contact), Some(incumbent)) = (&choice.contact_score, &current.contact_score)
            else {
                return false;
            };
            score_pair_greater_then_less(
                contact,
                incumbent,
                &choice.short_side,
                &current.short_side,
                trace,
            ) || score_triple_contact_tie_better(choice, current, contact, incumbent, trace)
        }
        _ => false,
    }
}

/// Minimize the primary scalar, using the secondary only on certified equality.
/// The trace also observes the secondary comparison when the primary decides.
fn score_pair_better(
    left_primary: &Real,
    right_primary: &Real,
    left_secondary: &Real,
    right_secondary: &Real,
    trace: &mut SheetHeuristicTrace2,
) -> bool {
    trace.exact_comparisons += 1;
    let better_primary = trace.score_test(lt(left_primary, right_primary));
    trace.exact_comparisons += 1;
    let same_primary = trace.score_test(exact_eq(left_primary, right_primary));
    trace.exact_comparisons += 1;
    let better_secondary = trace.score_test(lt(left_secondary, right_secondary));
    better_primary || (same_primary && better_secondary)
}

/// Maximize total contact, minimizing the short residual on a certified tie.
fn score_pair_greater_then_less(
    left_primary: &Real,
    right_primary: &Real,
    left_secondary: &Real,
    right_secondary: &Real,
    trace: &mut SheetHeuristicTrace2,
) -> bool {
    trace.exact_comparisons += 1;
    let better_primary = trace.score_test(gt(left_primary, right_primary));
    trace.exact_comparisons += 1;
    let same_primary = trace.score_test(exact_eq(left_primary, right_primary));
    trace.exact_comparisons += 1;
    let better_secondary = trace.score_test(lt(left_secondary, right_secondary));
    better_primary || (same_primary && better_secondary)
}

/// After equal contact and equal short residual, minimize long residual then origin height.
fn score_triple_contact_tie_better(
    choice: &MaxRectsChoice2,
    current: &MaxRectsChoice2,
    contact: &Real,
    incumbent: &Real,
    trace: &mut SheetHeuristicTrace2,
) -> bool {
    trace.exact_comparisons += 2;
    trace.score_test(exact_eq(contact, incumbent))
        && trace.score_test(exact_eq(&choice.short_side, &current.short_side))
        && score_pair_better(
            &choice.long_side,
            &current.long_side,
            &choice.y,
            &current.y,
            trace,
        )
}

/// Sum boundary edge lengths and tangential overlaps at aligned edges. An undecided
/// alignment can leave the contact total unavailable, independently of site feasibility.
fn maxrects_contact_score(
    bin: &SheetBin2,
    item: &SheetItem2,
    free: &FreeRect2,
    candidates: &[PlacementCandidate2],
    trace: &mut SheetHeuristicTrace2,
) -> Option<Real> {
    let x0 = free.x.clone();
    let y0 = free.y.clone();
    let x1 = x0.clone() + item.size.x.clone();
    let y1 = y0.clone() + item.size.y.clone();
    let mut score = Real::zero();

    trace.exact_comparisons += 4;
    if exact_eq_zero(&x0)? {
        score += item.size.y.clone();
    }
    if exact_eq_zero(&y0)? {
        score += item.size.x.clone();
    }
    if exact_eq(&x1, &bin.size.x)? {
        score += item.size.y.clone();
    }
    if exact_eq(&y1, &bin.size.y)? {
        score += item.size.x.clone();
    }

    for candidate in candidates {
        let placed_x0 = candidate.placement.x.clone();
        let placed_y0 = candidate.placement.y.clone();
        let placed_x1 = placed_x0.clone() + candidate.size.x.clone();
        let placed_y1 = placed_y0.clone() + candidate.size.y.clone();

        trace.exact_comparisons += 2;
        add_edge_contact(
            &mut score,
            crate::predicate::decide_any!(exact_eq(&x1, &placed_x0), exact_eq(&placed_x1, &x0)),
            || exact_interval_overlap_length(&y0, &y1, &placed_y0, &placed_y1, trace),
        )?;
        trace.exact_comparisons += 2;
        add_edge_contact(
            &mut score,
            crate::predicate::decide_any!(exact_eq(&y1, &placed_y0), exact_eq(&placed_y1, &y0)),
            || exact_interval_overlap_length(&x0, &x1, &placed_x0, &placed_x1, trace),
        )?;
    }

    Some(score)
}

/// Aligned edges contribute their projected overlap. Zero overlap settles the
/// contribution even if collinearity is undecided. Separated edges skip the projection.
fn add_edge_contact(
    score: &mut Real,
    aligned: Option<bool>,
    overlap: impl FnOnce() -> Real,
) -> Option<()> {
    match aligned {
        Some(true) => *score += overlap(),
        Some(false) => {}
        None if exact_eq_zero(&overlap()) == Some(true) => {}
        None => return None,
    }
    Some(())
}

/// Evaluate max(0, min(ends) − max(starts)) for ordered closed intervals.
/// An unresolved endpoint comparison retains an exact absolute-value expression.
fn exact_interval_overlap_length(
    left_start: &Real,
    left_end: &Real,
    right_start: &Real,
    right_end: &Real,
    trace: &mut SheetHeuristicTrace2,
) -> Real {
    let start = max_exact(left_start, right_start, trace);
    let end = min_exact(left_end, right_end, trace);
    let length = end - start;
    trace.exact_comparisons += 1;
    match positive(&length) {
        Some(true) => length,
        Some(false) => Real::zero(),
        None => crate::predicate::half(&length + length.abs()),
    }
}

/// Retain the full-height strip to the right and item-width strip above.
/// Emit each only for certified positive dimensions.
fn split_maxrects_free_rect(
    free_rects: &mut Vec<FreeRect2>,
    used: &FreeRect2,
    item: &SheetItem2,
    choice: &MaxRectsChoice2,
    trace: &mut SheetHeuristicTrace2,
) {
    if trace.keep_residual(crate::predicate::decide_all!(
        positive(&choice.width_left),
        positive(&used.height)
    )) {
        free_rects.push(FreeRect2 {
            x: choice.x.clone() + item.size.x.clone(),
            y: choice.y.clone(),
            width: choice.width_left.clone(),
            height: used.height.clone(),
        });
    }
    if trace.keep_residual(crate::predicate::decide_all!(
        positive(&choice.height_left),
        positive(&item.size.x)
    )) {
        free_rects.push(FreeRect2 {
            x: choice.x.clone(),
            y: choice.y.clone() + item.size.y.clone(),
            width: item.size.x.clone(),
            height: choice.height_left.clone(),
        });
    }
}

/// Retain the item-height strip to the right and full-width strip above the cut.
fn split_guillotine_free_rect(
    free_rects: &mut Vec<FreeRect2>,
    used: &FreeRect2,
    item: &SheetItem2,
    choice: &GuillotineChoice2,
    trace: &mut SheetHeuristicTrace2,
) {
    let width_left = used.width.clone() - item.size.x.clone();
    let height_left = used.height.clone() - item.size.y.clone();
    if trace.keep_residual(positive(&width_left)) {
        free_rects.push(FreeRect2 {
            x: choice.x.clone() + item.size.x.clone(),
            y: choice.y.clone(),
            width: width_left,
            height: item.size.y.clone(),
        });
    }
    if trace.keep_residual(positive(&height_left)) {
        free_rects.push(FreeRect2 {
            x: choice.x.clone(),
            y: choice.y.clone() + item.size.y.clone(),
            width: used.width.clone(),
            height: height_left,
        });
    }
}

/// Area of the origin-anchored bounding rectangle less the candidate item area.
fn skyline_candidate_waste(item: &SheetItem2, x: &Real, y: &Real) -> Real {
    (x.clone() + item.size.x.clone()) * (y.clone() + item.size.y.clone()) - item.size.area()
}

/// Break a proved waste tie by lower height and then lower x on certified height equality.
fn skyline_bottom_left_better(
    candidate: &SkylineWasteChoice2,
    current: &SkylineWasteChoice2,
    trace: &mut SheetHeuristicTrace2,
) -> bool {
    trace.exact_comparisons += 1;
    let lower_y = trace.score_test(lt(&candidate.y, &current.y));
    trace.exact_comparisons += 1;
    let same_y_lower_x = trace.score_test(exact_eq(&candidate.y, &current.y))
        && trace.score_test(lt(&candidate.x, &current.x));
    lower_y || same_y_lower_x
}

/// One row with fixed base and height and a cursor just past the last placement.
#[derive(Clone, Debug, PartialEq)]
struct ShelfState2 {
    /// Left edge of the next proposal on this row.
    cursor_x: Real,
    /// Bottom coordinate shared by the row’s placements.
    y: Real,
    /// Height of the item that opened the row.
    height: Real,
    /// Row number in opening order.
    index: usize,
}

/// Return the latest, first or tightest certified fitting row according to the shelf rule.
fn select_shelf(
    bin: &SheetBin2,
    shelves: &[ShelfState2],
    item: &SheetItem2,
    heuristic: SheetHeuristic2,
    trace: &mut SheetHeuristicTrace2,
) -> Option<usize> {
    match heuristic {
        SheetHeuristic2::NextFitDecreasingHeight => {
            let last = shelves.len().checked_sub(1)?;
            if shelf_accepts(bin, &shelves[last], item, trace) {
                Some(last)
            } else {
                None
            }
        }
        SheetHeuristic2::FirstFitDecreasingHeight => shelves
            .iter()
            .enumerate()
            .find_map(|(index, shelf)| shelf_accepts(bin, shelf, item, trace).then_some(index)),
        SheetHeuristic2::BestFitDecreasingHeight => {
            let mut best = None::<(usize, Real)>;
            for (index, shelf) in shelves.iter().enumerate() {
                if !shelf_accepts(bin, shelf, item, trace) {
                    continue;
                }
                let remainder = bin.size.x.clone() - (shelf.cursor_x.clone() + item.size.x.clone());
                match &best {
                    None => best = Some((index, remainder)),
                    Some((_, best_remainder)) => {
                        trace.exact_comparisons += 1;
                        if trace.score_test(lt(&remainder, best_remainder)) {
                            best = Some((index, remainder));
                        }
                    }
                }
            }
            best.map(|(index, _)| index)
        }
        SheetHeuristic2::SkylineBottomLeft => None,
        SheetHeuristic2::SkylineMinimumWaste => None,
        SheetHeuristic2::MaxRectsBestShortSideFit => None,
        SheetHeuristic2::MaxRectsBestLongSideFit => None,
        SheetHeuristic2::MaxRectsBestAreaFit => None,
        SheetHeuristic2::MaxRectsBottomLeft => None,
        SheetHeuristic2::MaxRectsContactPoint => None,
        SheetHeuristic2::GuillotineBestAreaFit => None,
        SheetHeuristic2::GuillotineBestShortSideFit => None,
        SheetHeuristic2::GuillotineBestLongSideFit => None,
    }
}

/// Require horizontal containment beyond the current cursor and enough shelf height.
fn shelf_accepts(
    bin: &SheetBin2,
    shelf: &ShelfState2,
    item: &SheetItem2,
    trace: &mut SheetHeuristicTrace2,
) -> bool {
    trace.exact_comparisons += 2;
    trace.certified_fit(crate::predicate::decide_all!(
        leq(&(shelf.cursor_x.clone() + item.size.x.clone()), &bin.size.x),
        leq(&item.size.y, &shelf.height)
    ))
}

/// Record the unused tail from the cursor to the right sheet edge for a positive-area row.
fn push_shelf_remainder(
    free_rects: &mut Vec<FreeRect2>,
    cursor_x: &Real,
    cursor_y: &Real,
    bin_width: &Real,
    shelf_height: &Real,
    trace: &mut SheetHeuristicTrace2,
) {
    let width = bin_width.clone() - cursor_x.clone();
    if trace.keep_residual(crate::predicate::decide_all!(
        positive(&width),
        positive(shelf_height)
    )) {
        free_rects.push(FreeRect2 {
            x: cursor_x.clone(),
            y: cursor_y.clone(),
            width,
            height: shelf_height.clone(),
        });
    }
}

/// Decide a closed upper bound, preserving an unresolved strict comparison.
fn leq(left: &Real, right: &Real) -> Option<bool> {
    Some(!crate::predicate::compare(left, right)?.is_gt())
}

/// Decide strict improvement toward the smaller score under the packing predicate policy.
fn lt(left: &Real, right: &Real) -> Option<bool> {
    Some(crate::predicate::compare(left, right)?.is_lt())
}

/// Decide strict improvement toward the larger contact score.
fn gt(left: &Real, right: &Real) -> Option<bool> {
    Some(crate::predicate::compare(left, right)?.is_gt())
}

/// Require a certified comparison for both equality and inequality of scores or edges.
fn exact_eq(left: &Real, right: &Real) -> Option<bool> {
    crate::predicate::compare(left, right).map(std::cmp::Ordering::is_eq)
}

/// Test coincidence with a coordinate axis through the strict sign decision.
fn exact_eq_zero(value: &Real) -> Option<bool> {
    Some(crate::predicate::sign(value)? == RealSign::Zero)
}

/// Select the smaller operand when ordered. Retain (a + b − |a − b|)/2 otherwise.
fn min_exact(left: &Real, right: &Real, trace: &mut SheetHeuristicTrace2) -> Real {
    trace.exact_comparisons += 1;
    match leq(left, right) {
        Some(true) => left.clone(),
        Some(false) => right.clone(),
        None => crate::predicate::half((left + right) - (left - right).abs()),
    }
}

/// Charge the score comparison and retain an exact maximum even on refusal.
fn max_exact(left: &Real, right: &Real, trace: &mut SheetHeuristicTrace2) -> Real {
    trace.exact_comparisons += 1;
    crate::predicate::max_real(left, right)
}

/// Decide closed lower-bound admission for a coordinate or slack under strict policy.
pub(crate) fn nonnegative(value: &Real) -> Option<bool> {
    match crate::predicate::sign(value)? {
        RealSign::Negative => Some(false),
        RealSign::Zero | RealSign::Positive => Some(true),
    }
}

/// Certify interior separation on either axis, including boundary-only contact.
/// One separating direction suffices even if a previous comparison declined.
fn rects_disjoint(
    left_x: &Real,
    left_y: &Real,
    left_size: &Rect2,
    right_x: &Real,
    right_y: &Real,
    right_size: &Rect2,
) -> Option<bool> {
    crate::predicate::decide_any!(
        leq(&(left_x.clone() + left_size.x.clone()), right_x),
        leq(&(right_x.clone() + right_size.x.clone()), left_x),
        leq(&(left_y.clone() + left_size.y.clone()), right_y),
        leq(&(right_y.clone() + right_size.y.clone()), left_y),
    )
}

/// Decide whether a dimension or residual has strictly positive extent.
pub(crate) fn positive(value: &Real) -> Option<bool> {
    match crate::predicate::sign(value)? {
        RealSign::Positive => Some(true),
        RealSign::Negative | RealSign::Zero => Some(false),
    }
}

/// Scalar score and residual witnesses for symbolic sheet proposals.
#[cfg(test)]
mod tests;
