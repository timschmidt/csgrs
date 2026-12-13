//! Exact-aware 3D cuboid heuristic proposal reports.
//!
//! Engines try translations of fixed-orientation cuboids at selected sites.
//! A fit requires proof on every necessary axis and against every earlier box.
//! The replay classifies the emitted subset. Inspect `rejected` for omissions
//! and `undecided_fit_items` for skipped items with an unresolved candidate.
//! The frontier covers only the engine's sites. Free boxes may omit residuals
//! whose positive extents could not be certified.
//!
//! Dimensions must be strictly positive and inventory IDs unique. Replay
//! propagates typed input errors. A score comparison can also remain undecided,
//! in which case the engine keeps its incumbent. There is no total-work limit.

use hyperreal::Real;

use crate::heuristic2d::positive;
use crate::{
    AxisBox3, Bin3, FeasibilityStatus, Item3, ItemId, PackResult, PackingVerification3, Placement3,
    verify_packing_3d,
};

/// 3D cuboid heuristic family implemented by this module.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CuboidHeuristic3 {
    /// First certified fit in face order after decreasing-volume item sorting.
    FirstFitDecreasingVolume,
    /// Prefer a certified decrease in residual corner volume among fitting face sites.
    BestFitDecreasingVolume,
    /// First feasible exact corner point after decreasing-max-side sorting.
    FirstFitDecreasingMaxSide,
    /// Best feasible exact corner point after decreasing-max-side sorting.
    BestFitDecreasingMaxSide,
    /// First feasible exact corner point after decreasing footprint-area sorting.
    FirstFitDecreasingFootprintArea,
    /// Best feasible exact corner point after decreasing footprint-area sorting.
    BestFitDecreasingFootprintArea,
    /// Exact extreme-point scan after decreasing-volume item sorting.
    ExtremePointDecreasingVolume,
    /// Conservative exact free-box scan after decreasing-volume item sorting.
    MaximalSpaceDecreasingVolume,
    /// Conservative exact 3D guillotine free-box scan after decreasing volume.
    GuillotineBestVolumeFit,
    /// Largest-area-fit-first style proposal after decreasing footprint area.
    LaffLargestAreaFitFirst,
}

/// Exact candidate point inspected by a 3D cuboid heuristic.
#[derive(Clone, Debug, PartialEq)]
pub struct CandidatePoint3 {
    /// Exact x origin.
    pub x: Real,
    /// Exact y origin.
    pub y: Real,
    /// Exact z origin.
    pub z: Real,
}

/// Exact origin-bearing free box retained by a 3D free-space heuristic.
#[derive(Clone, Debug, PartialEq)]
pub struct FreeBox3 {
    /// Exact x origin.
    pub x: Real,
    /// Exact y origin.
    pub y: Real,
    /// Exact z origin.
    pub z: Real,
    /// Exact available dimensions.
    pub size: AxisBox3,
}

/// Candidate placement emitted before exact replay acceptance.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacementCandidate3 {
    /// Proposed placement.
    pub placement: Placement3,
    /// Exact item size used by this fixed-orientation candidate.
    pub size: AxisBox3,
    /// Zero-based index in the frontier or free-box list at the time of selection.
    pub point_index: usize,
}

/// Trace counters for a 3D cuboid heuristic proposal.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CuboidHeuristicTrace3 {
    /// Items considered in deterministic heuristic order.
    pub considered_items: usize,
    /// Candidate placements emitted.
    pub emitted_candidates: usize,
    /// Items for which the engine emitted no placement.
    pub rejected_items: usize,
    /// Comparison charges at instrumented proposal sites. Fit checks charge whole axis
    /// groups even on a short circuit. This counter excludes replay and scalar refinement.
    pub exact_comparisons: usize,
    /// Candidate points inspected by the proposal stage.
    pub candidate_points: usize,
    /// Visited candidate sites whose complete fit was undecided under strict predicates.
    pub undecided_candidate_fits: usize,
    /// Residual free boxes omitted because strict positivity of all extents was undecided.
    pub undecided_free_boxes: usize,
    /// Item ordering comparisons that could not certify which key was larger.
    pub undecided_orderings: usize,
    /// Unresolved comparisons while ranking certified fits by residual or coordinates.
    pub undecided_score_comparisons: usize,
}

impl CuboidHeuristicTrace3 {
    /// Start accounting for this inventory before building the ordering keys.
    fn new(considered_items: usize) -> Self {
        Self {
            considered_items,
            emitted_candidates: 0,
            rejected_items: 0,
            exact_comparisons: 0,
            candidate_points: 0,
            undecided_candidate_fits: 0,
            undecided_free_boxes: 0,
            undecided_orderings: 0,
            undecided_score_comparisons: 0,
        }
    }

    /// Compare scores under strict policy and count each unresolved query.
    fn compare_scores(&mut self, left: &Real, right: &Real) -> Option<std::cmp::Ordering> {
        let order = crate::predicate::compare(left, right);
        if order.is_none() {
            self.undecided_score_comparisons += 1;
        }
        order
    }
}

/// Full 3D proposal plus exact replay report.
#[derive(Clone, Debug, PartialEq)]
pub struct CuboidHeuristicReport3 {
    /// Heuristic family.
    pub heuristic: CuboidHeuristic3,
    /// Candidate placements proposed before replay.
    pub candidates: Vec<PlacementCandidate3>,
    /// Final face frontier for corner engines, or the sequence of inspected origins
    /// (including revisits) for free-box engines.
    pub points: Vec<CandidatePoint3>,
    /// Trace counters.
    pub trace: CuboidHeuristicTrace3,
    /// Exact replay of the emitted placements.
    pub replay: PackingVerification3,
    /// Every item left unplaced, in proposal order.
    pub rejected: Vec<ItemId>,
    /// Subset of rejected IDs with at least one undecided fit among the sites tried for that item.
    pub undecided_fit_items: Vec<ItemId>,
    /// Exact free boxes retained by free-space based heuristics.
    pub free_boxes: Vec<FreeBox3>,
}

/// Proposes a 3D cuboid layout with first-fit decreasing-volume corner points.
///
/// Items are sorted by non-increasing exact volume when the sign comparison can
/// be certified. An undecided key comparison stops that insertion. Each item takes the
/// first exact candidate point that passes proposal-time containment and
/// no-overlap checks. The resulting layout is still accepted only through
/// [`verify_packing_3d`].
pub fn cuboid_first_fit_decreasing_volume_3d(
    bin: &Bin3,
    items: &[Item3],
) -> PackResult<CuboidHeuristicReport3> {
    cuboid_ordered_corner_points_3d(bin, items, CuboidHeuristic3::FirstFitDecreasingVolume)
}

/// Proposes a 3D cuboid layout with best-fit decreasing-volume corner points.
///
/// This scans the same exact candidate points as
/// [`cuboid_first_fit_decreasing_volume_3d`], but chooses the feasible point
/// by comparing residual corner volume
/// `(bin_x - x - item_x) * (bin_y - y - item_y) * (bin_z - z - item_z)`, then
/// prefers lower `z`, `y`, and `x` on certified ties.
pub fn cuboid_best_fit_decreasing_volume_3d(
    bin: &Bin3,
    items: &[Item3],
) -> PackResult<CuboidHeuristicReport3> {
    cuboid_ordered_corner_points_3d(bin, items, CuboidHeuristic3::BestFitDecreasingVolume)
}

/// Proposes a 3D cuboid layout with first-fit decreasing-max-side corner points.
///
/// The ordering key is the exact maximum of each cuboid's three side lengths.
/// Longer rods and slabs take priority when their keys can be ordered.
pub fn cuboid_first_fit_decreasing_max_side_3d(
    bin: &Bin3,
    items: &[Item3],
) -> PackResult<CuboidHeuristicReport3> {
    cuboid_ordered_corner_points_3d(bin, items, CuboidHeuristic3::FirstFitDecreasingMaxSide)
}

/// Proposes a 3D cuboid layout with best-fit decreasing-max-side corner points.
///
/// It uses the same exact max-side ordering as
/// [`cuboid_first_fit_decreasing_max_side_3d`] and the same residual-volume
/// scoring as [`cuboid_best_fit_decreasing_volume_3d`].
pub fn cuboid_best_fit_decreasing_max_side_3d(
    bin: &Bin3,
    items: &[Item3],
) -> PackResult<CuboidHeuristicReport3> {
    cuboid_ordered_corner_points_3d(bin, items, CuboidHeuristic3::BestFitDecreasingMaxSide)
}

/// Proposes a 3D cuboid layout with first-fit decreasing-footprint-area points.
///
/// The ordering key is exact `x * y` footprint area. This is a simple layer-ish
/// baseline: broad bases are considered before narrow towers, then exact replay
/// decides whether the proposal is usable.
pub fn cuboid_first_fit_decreasing_footprint_area_3d(
    bin: &Bin3,
    items: &[Item3],
) -> PackResult<CuboidHeuristicReport3> {
    cuboid_ordered_corner_points_3d(
        bin,
        items,
        CuboidHeuristic3::FirstFitDecreasingFootprintArea,
    )
}

/// Proposes a 3D cuboid layout with best-fit decreasing-footprint-area points.
///
/// It uses the same exact footprint ordering as
/// [`cuboid_first_fit_decreasing_footprint_area_3d`] and exact residual-volume
/// scoring among feasible candidate points.
pub fn cuboid_best_fit_decreasing_footprint_area_3d(
    bin: &Bin3,
    items: &[Item3],
) -> PackResult<CuboidHeuristicReport3> {
    cuboid_ordered_corner_points_3d(bin, items, CuboidHeuristic3::BestFitDecreasingFootprintArea)
}

/// Proposes a 3D cuboid layout with exact extreme-point/DBLF-style scoring.
///
/// Candidate points are exact x/y/z face origins induced by already emitted
/// cuboids. Following the deepest-bottom-left-fill heuristic family, this
/// volume-ordered variant scans the fitting sites and prefers lower `y`, then
/// `z`, then `x` when those comparisons are certified.
pub fn cuboid_extreme_point_decreasing_volume_3d(
    bin: &Bin3,
    items: &[Item3],
) -> PackResult<CuboidHeuristicReport3> {
    cuboid_ordered_corner_points_3d(bin, items, CuboidHeuristic3::ExtremePointDecreasingVolume)
}

/// Proposes a 3D layout with conservative exact free-box splitting.
///
/// Keeps exact origin-bearing free boxes, places each decreasing-volume item at
/// the origin of the selected residual-volume box, and partitions that box into
/// right/front/top residual boxes. Those residual boxes are scheduling state;
/// the returned placements are trusted only after [`verify_packing_3d`] replay.
pub fn cuboid_maximal_space_decreasing_volume_3d(
    bin: &Bin3,
    items: &[Item3],
) -> PackResult<CuboidHeuristicReport3> {
    cuboid_free_boxes_3d(bin, items, CuboidHeuristic3::MaximalSpaceDecreasingVolume)
}

/// Proposes a 3D layout with exact guillotine-style residual splits.
///
/// Treats retained free boxes as a cut-feasible scheduling state. It places
/// each decreasing-volume cuboid in the selected residual-volume free box and
/// emits the right/front/top residual boxes induced by sequential orthogonal
/// cuts. The report retains the remaining boxes. Feasibility comes from replay.
pub fn cuboid_guillotine_best_volume_fit_3d(
    bin: &Bin3,
    items: &[Item3],
) -> PackResult<CuboidHeuristicReport3> {
    cuboid_free_boxes_3d(bin, items, CuboidHeuristic3::GuillotineBestVolumeFit)
}

/// Proposes a 3D cuboid layout with a LAFF-style largest-area-first order.
///
/// LAFF/largest-area-fit-first container packers prioritize broad base
/// footprints before smaller pieces, then build from low layers. This
/// implementation sorts by exact `x * y` footprint area, scans
/// face-induced candidate points and prefers lower `z`, then `y`, then `x`
/// on certified comparisons. [`verify_packing_3d`] checks emitted placements.
pub fn cuboid_laff_largest_area_fit_first_3d(
    bin: &Bin3,
    items: &[Item3],
) -> PackResult<CuboidHeuristicReport3> {
    cuboid_ordered_corner_points_3d(bin, items, CuboidHeuristic3::LaffLargestAreaFitFirst)
}

/// Visit the origin and face sites in generation order. Emit only proved fits and replay the subset.
fn cuboid_ordered_corner_points_3d(
    bin: &Bin3,
    items: &[Item3],
    heuristic: CuboidHeuristic3,
) -> PackResult<CuboidHeuristicReport3> {
    let mut trace = CuboidHeuristicTrace3::new(items.len());
    let ordered = ordered_items(items, heuristic, &mut trace);
    let mut undecided_fit_items = Vec::new();
    let mut candidates = Vec::<PlacementCandidate3>::new();
    let mut rejected = Vec::new();
    let mut points = vec![CandidatePoint3 {
        x: Real::zero(),
        y: Real::zero(),
        z: Real::zero(),
    }];

    for (item, _) in ordered {
        let prior_undecided = trace.undecided_candidate_fits;
        let mut best = None::<CuboidChoice3>;
        for (point_index, point) in points.iter().enumerate() {
            trace.candidate_points += 1;
            match candidate_fits(bin, item, &candidates, point, &mut trace) {
                Some(true) => {}
                Some(false) => continue,
                None => {
                    trace.undecided_candidate_fits += 1;
                    continue;
                }
            }
            let residual = residual_corner_volume(bin, item, point);
            let choice = CuboidChoice3 {
                point_index,
                point: point.clone(),
                residual,
            };
            match (&best, heuristic) {
                (None, _) => best = Some(choice),
                (Some(_), CuboidHeuristic3::FirstFitDecreasingVolume)
                | (Some(_), CuboidHeuristic3::FirstFitDecreasingMaxSide)
                | (Some(_), CuboidHeuristic3::FirstFitDecreasingFootprintArea)
                | (Some(_), CuboidHeuristic3::MaximalSpaceDecreasingVolume)
                | (Some(_), CuboidHeuristic3::GuillotineBestVolumeFit) => break,
                (Some(current), CuboidHeuristic3::BestFitDecreasingVolume)
                | (Some(current), CuboidHeuristic3::BestFitDecreasingMaxSide)
                | (Some(current), CuboidHeuristic3::BestFitDecreasingFootprintArea) => {
                    if cuboid_choice_better(&choice, current, &mut trace) {
                        best = Some(choice);
                    }
                }
                (Some(current), CuboidHeuristic3::ExtremePointDecreasingVolume) => {
                    if cuboid_deep_bottom_left_better(&choice, current, &mut trace) {
                        best = Some(choice);
                    }
                }
                (Some(current), CuboidHeuristic3::LaffLargestAreaFitFirst) => {
                    if cuboid_low_layer_better(&choice, current, &mut trace) {
                        best = Some(choice);
                    }
                }
            }
        }

        match best {
            Some(choice) => {
                candidates.push(PlacementCandidate3 {
                    placement: Placement3 {
                        item: item.id.clone(),
                        x: choice.point.x.clone(),
                        y: choice.point.y.clone(),
                        z: choice.point.z.clone(),
                    },
                    size: item.size.clone(),
                    point_index: choice.point_index,
                });
                trace.emitted_candidates += 1;
                points = candidate_points_from(&candidates);
            }
            None => {
                if trace.undecided_candidate_fits > prior_undecided {
                    undecided_fit_items.push(item.id.clone());
                }
                rejected.push(item.id.clone());
                trace.rejected_items += 1;
            }
        }
    }

    let placements = candidates
        .iter()
        .map(|candidate| candidate.placement.clone())
        .collect::<Vec<_>>();
    let mut replay = verify_packing_3d(bin, items, &placements)?;
    if !rejected.is_empty() && replay.feasibility.status == FeasibilityStatus::Feasible {
        replay
            .feasibility
            .facts
            .push("proposal rejected at least one item before replay".into());
    }

    Ok(CuboidHeuristicReport3 {
        heuristic,
        candidates,
        points,
        trace,
        replay,
        rejected,
        undecided_fit_items,
        free_boxes: Vec::new(),
    })
}

/// Score each retained partition and split only the selected one before replaying all placements.
fn cuboid_free_boxes_3d(
    bin: &Bin3,
    items: &[Item3],
    heuristic: CuboidHeuristic3,
) -> PackResult<CuboidHeuristicReport3> {
    let mut trace = CuboidHeuristicTrace3::new(items.len());
    let ordered = ordered_items(items, heuristic, &mut trace);
    let mut undecided_fit_items = Vec::new();
    let mut candidates = Vec::<PlacementCandidate3>::new();
    let mut rejected = Vec::new();
    let mut free_boxes = vec![FreeBox3 {
        x: Real::zero(),
        y: Real::zero(),
        z: Real::zero(),
        size: bin.size.clone(),
    }];
    let mut points = Vec::<CandidatePoint3>::new();

    for (item, _) in ordered {
        let prior_undecided = trace.undecided_candidate_fits;
        let mut best = None::<FreeBoxChoice3>;
        for (free_box_index, free_box) in free_boxes.iter().enumerate() {
            trace.candidate_points += 1;
            points.push(CandidatePoint3 {
                x: free_box.x.clone(),
                y: free_box.y.clone(),
                z: free_box.z.clone(),
            });
            match free_box_fits(free_box, item, &mut trace) {
                Some(true) => {}
                Some(false) => continue,
                None => {
                    trace.undecided_candidate_fits += 1;
                    continue;
                }
            }
            let residual = free_box.size.volume() - item.size.volume();
            let choice = FreeBoxChoice3 {
                free_box_index,
                point: CandidatePoint3 {
                    x: free_box.x.clone(),
                    y: free_box.y.clone(),
                    z: free_box.z.clone(),
                },
                residual,
            };
            match &best {
                None => best = Some(choice),
                Some(current) => {
                    if free_box_choice_better(&choice, current, &mut trace) {
                        best = Some(choice);
                    }
                }
            }
        }

        match best {
            Some(choice) => {
                let used_space = free_boxes.remove(choice.free_box_index);
                candidates.push(PlacementCandidate3 {
                    placement: Placement3 {
                        item: item.id.clone(),
                        x: choice.point.x.clone(),
                        y: choice.point.y.clone(),
                        z: choice.point.z.clone(),
                    },
                    size: item.size.clone(),
                    point_index: choice.free_box_index,
                });
                trace.emitted_candidates += 1;
                split_free_box_3d(&mut free_boxes, &used_space, item, &mut trace);
            }
            None => {
                if trace.undecided_candidate_fits > prior_undecided {
                    undecided_fit_items.push(item.id.clone());
                }
                rejected.push(item.id.clone());
                trace.rejected_items += 1;
            }
        }
    }

    let placements = candidates
        .iter()
        .map(|candidate| candidate.placement.clone())
        .collect::<Vec<_>>();
    let mut replay = verify_packing_3d(bin, items, &placements)?;
    if !rejected.is_empty() && replay.feasibility.status == FeasibilityStatus::Feasible {
        replay
            .feasibility
            .facts
            .push("proposal rejected at least one item before replay".into());
    }

    Ok(CuboidHeuristicReport3 {
        heuristic,
        candidates,
        points,
        trace,
        replay,
        rejected,
        undecided_fit_items,
        free_boxes,
    })
}

/// Cache one key per item. Rational keys admit a stable total sort. With symbolic keys,
/// insert across certified smaller neighbors only. An undecided pair forms a barrier
/// to that insertion. The partial-order path can take quadratic comparisons.
fn ordered_items<'a>(
    items: &'a [Item3],
    heuristic: CuboidHeuristic3,
    trace: &mut CuboidHeuristicTrace3,
) -> Vec<(&'a Item3, Real)> {
    let mut ordered: Vec<_> = items
        .iter()
        .map(|item| (item, sort_key(item, heuristic)))
        .collect();
    if ordered
        .iter()
        .all(|(_, key)| key.exact_rational_ref().is_some())
    {
        ordered.sort_by(|(_, left), (_, right)| {
            trace.exact_comparisons += 1;
            compare_desc(left, right).expect("strict rational ordering is total")
        });
    } else {
        for i in 1..ordered.len() {
            let mut dest = i;
            while dest > 0 {
                trace.exact_comparisons += 1;
                match compare_desc(&ordered[i].1, &ordered[dest - 1].1) {
                    Some(std::cmp::Ordering::Less) => dest -= 1,
                    None => {
                        trace.undecided_orderings += 1;
                        break;
                    }
                    _ => break,
                }
            }
            ordered[dest..=i].rotate_right(1);
        }
    }
    ordered
}

/// Choose exact volume, largest extent or base area according to the scheduled family.
fn sort_key(item: &Item3, heuristic: CuboidHeuristic3) -> Real {
    match heuristic {
        CuboidHeuristic3::FirstFitDecreasingVolume | CuboidHeuristic3::BestFitDecreasingVolume => {
            item.size.volume()
        }
        CuboidHeuristic3::FirstFitDecreasingMaxSide
        | CuboidHeuristic3::BestFitDecreasingMaxSide => {
            max_real(&max_real(&item.size.x, &item.size.y), &item.size.z)
        }
        CuboidHeuristic3::FirstFitDecreasingFootprintArea
        | CuboidHeuristic3::BestFitDecreasingFootprintArea => {
            item.size.x.clone() * item.size.y.clone()
        }
        CuboidHeuristic3::ExtremePointDecreasingVolume => item.size.volume(),
        CuboidHeuristic3::MaximalSpaceDecreasingVolume => item.size.volume(),
        CuboidHeuristic3::GuillotineBestVolumeFit => item.size.volume(),
        CuboidHeuristic3::LaffLargestAreaFitFirst => item.size.x.clone() * item.size.y.clone(),
    }
}

/// Use the ordered operand when certified. The identity (a + b + |a − b|)/2 retains the exact maximum on refusal.
fn max_real(left: &Real, right: &Real) -> Real {
    match leq(left, right) {
        Some(true) => right.clone(),
        Some(false) => left.clone(),
        None => {
            ((left + right) + (left - right).abs())
                * Real::new(hyperreal::Rational::fraction(1, 2).expect("nonzero denominator"))
        }
    }
}

/// A fitting face site and its residual score during one item scan.
#[derive(Clone, Debug, PartialEq)]
struct CuboidChoice3 {
    /// Index in the current face frontier.
    point_index: usize,
    /// Lower corner proposed for the current item.
    point: CandidatePoint3,
    /// Product of the three distances from the upper item corner to the bin walls.
    residual: Real,
}

/// A fitting partition and its score while choosing which box to split.
#[derive(Clone, Debug, PartialEq)]
struct FreeBoxChoice3 {
    /// Index to remove from the live free-box list when committing this proposal.
    free_box_index: usize,
    /// Origin of the selected residual partition.
    point: CandidatePoint3,
    /// Available box volume minus the current item's volume.
    residual: Real,
}

/// Emit the origin, then the positive x, y and z face origins per placement, retaining duplicate sites.
fn candidate_points_from(candidates: &[PlacementCandidate3]) -> Vec<CandidatePoint3> {
    let mut points = vec![CandidatePoint3 {
        x: Real::zero(),
        y: Real::zero(),
        z: Real::zero(),
    }];
    for candidate in candidates {
        points.push(CandidatePoint3 {
            x: candidate.placement.x.clone() + candidate.size.x.clone(),
            y: candidate.placement.y.clone(),
            z: candidate.placement.z.clone(),
        });
        points.push(CandidatePoint3 {
            x: candidate.placement.x.clone(),
            y: candidate.placement.y.clone() + candidate.size.y.clone(),
            z: candidate.placement.z.clone(),
        });
        points.push(CandidatePoint3 {
            x: candidate.placement.x.clone(),
            y: candidate.placement.y.clone(),
            z: candidate.placement.z.clone() + candidate.size.z.clone(),
        });
    }
    points
}

/// Check closed containment and all earlier placements. Any proved conflict defeats an undecided axis or pair.
fn candidate_fits(
    bin: &Bin3,
    item: &Item3,
    candidates: &[PlacementCandidate3],
    point: &CandidatePoint3,
    trace: &mut CuboidHeuristicTrace3,
) -> Option<bool> {
    let origin = [&point.x, &point.y, &point.z];
    trace.exact_comparisons += 6;
    let mut fits = crate::replay::contains(bin, &item.size, origin);
    for candidate in candidates {
        if fits == Some(false) {
            break;
        }
        trace.exact_comparisons += 6;
        fits = crate::predicate::decide_all!(
            fits,
            crate::replay::disjoint(
                &item.size,
                origin,
                &candidate.size,
                candidate.placement.coordinates()
            )
        );
    }
    fits
}

/// Multiply the three wall clearances beyond the translated upper corner for best-fit ranking.
fn residual_corner_volume(bin: &Bin3, item: &Item3, point: &CandidatePoint3) -> Real {
    (bin.size.x.clone() - (point.x.clone() + item.size.x.clone()))
        * (bin.size.y.clone() - (point.y.clone() + item.size.y.clone()))
        * (bin.size.z.clone() - (point.z.clone() + item.size.z.clone()))
}

/// Compare all three extents, retaining an undecided fit unless an axis proves an overrun.
fn free_box_fits(
    free_box: &FreeBox3,
    item: &Item3,
    trace: &mut CuboidHeuristicTrace3,
) -> Option<bool> {
    trace.exact_comparisons += 3;
    crate::predicate::decide_all!(
        leq(&item.size.x, &free_box.size.x),
        leq(&item.size.y, &free_box.size.y),
        leq(&item.size.z, &free_box.size.z),
    )
}

/// Prefer a proved smaller partition residual, then lower z, y and x on certified ties.
fn free_box_choice_better(
    choice: &FreeBoxChoice3,
    current: &FreeBoxChoice3,
    trace: &mut CuboidHeuristicTrace3,
) -> bool {
    trace.exact_comparisons += 1;
    if trace
        .compare_scores(&choice.residual, &current.residual)
        .is_some_and(std::cmp::Ordering::is_lt)
    {
        return true;
    }
    trace.exact_comparisons += 1;
    trace
        .compare_scores(&choice.residual, &current.residual)
        .is_some_and(std::cmp::Ordering::is_eq)
        && score_low_xyz(
            &choice.point.z,
            &current.point.z,
            &choice.point.y,
            &current.point.y,
            &choice.point.x,
            &current.point.x,
            trace,
        )
}

/// Partition a used box into right, front and top slabs. Keep positive interiors and count unresolved slabs.
fn split_free_box_3d(
    free_boxes: &mut Vec<FreeBox3>,
    used_space: &FreeBox3,
    item: &Item3,
    trace: &mut CuboidHeuristicTrace3,
) {
    let remaining_x = used_space.size.x.clone() - item.size.x.clone();
    let remaining_y = used_space.size.y.clone() - item.size.y.clone();
    let remaining_z = used_space.size.z.clone() - item.size.z.clone();

    let mut retain = |residual: FreeBox3| match crate::predicate::decide_all!(
        positive(&residual.size.x),
        positive(&residual.size.y),
        positive(&residual.size.z)
    ) {
        Some(true) => free_boxes.push(residual),
        Some(false) => {}
        None => trace.undecided_free_boxes += 1,
    };
    retain(FreeBox3 {
        x: &used_space.x + &item.size.x,
        y: used_space.y.clone(),
        z: used_space.z.clone(),
        size: AxisBox3 {
            x: remaining_x,
            y: used_space.size.y.clone(),
            z: used_space.size.z.clone(),
        },
    });
    retain(FreeBox3 {
        x: used_space.x.clone(),
        y: &used_space.y + &item.size.y,
        z: used_space.z.clone(),
        size: AxisBox3 {
            x: item.size.x.clone(),
            y: remaining_y,
            z: used_space.size.z.clone(),
        },
    });
    retain(FreeBox3 {
        x: used_space.x.clone(),
        y: used_space.y.clone(),
        z: &used_space.z + &item.size.z,
        size: AxisBox3 {
            x: item.size.x.clone(),
            y: item.size.y.clone(),
            z: remaining_z,
        },
    });
}

/// Compare residual corner volumes and use z, y, x on certified equality.
fn cuboid_choice_better(
    choice: &CuboidChoice3,
    current: &CuboidChoice3,
    trace: &mut CuboidHeuristicTrace3,
) -> bool {
    trace.exact_comparisons += 1;
    let lower_residual = trace
        .compare_scores(&choice.residual, &current.residual)
        .is_some_and(std::cmp::Ordering::is_lt);
    trace.exact_comparisons += 1;
    let same_residual = trace
        .compare_scores(&choice.residual, &current.residual)
        .is_some_and(std::cmp::Ordering::is_eq);
    if lower_residual {
        return true;
    }
    same_residual
        && score_low_xyz(
            &choice.point.z,
            &current.point.z,
            &choice.point.y,
            &current.point.y,
            &choice.point.x,
            &current.point.x,
            trace,
        )
}

/// Prefer lower y, then z, then x for the extreme-point rule.
fn cuboid_deep_bottom_left_better(
    choice: &CuboidChoice3,
    current: &CuboidChoice3,
    trace: &mut CuboidHeuristicTrace3,
) -> bool {
    score_low_xyz(
        &choice.point.y,
        &current.point.y,
        &choice.point.z,
        &current.point.z,
        &choice.point.x,
        &current.point.x,
        trace,
    )
}

/// Prefer lower z, then y, then x for the layer rule.
fn cuboid_low_layer_better(
    choice: &CuboidChoice3,
    current: &CuboidChoice3,
    trace: &mut CuboidHeuristicTrace3,
) -> bool {
    score_low_xyz(
        &choice.point.z,
        &current.point.z,
        &choice.point.y,
        &current.point.y,
        &choice.point.x,
        &current.point.x,
        trace,
    )
}

/// Compare lower coordinates lexicographically. Reaching a later axis requires equality on earlier axes.
fn score_low_xyz(
    left_primary: &Real,
    right_primary: &Real,
    left_secondary: &Real,
    right_secondary: &Real,
    left_tertiary: &Real,
    right_tertiary: &Real,
    trace: &mut CuboidHeuristicTrace3,
) -> bool {
    trace.exact_comparisons += 1;
    if trace
        .compare_scores(left_primary, right_primary)
        .is_some_and(std::cmp::Ordering::is_lt)
    {
        return true;
    }
    trace.exact_comparisons += 1;
    if !trace
        .compare_scores(left_primary, right_primary)
        .is_some_and(std::cmp::Ordering::is_eq)
    {
        return false;
    }
    trace.exact_comparisons += 1;
    if trace
        .compare_scores(left_secondary, right_secondary)
        .is_some_and(std::cmp::Ordering::is_lt)
    {
        return true;
    }
    trace.exact_comparisons += 1;
    trace
        .compare_scores(left_secondary, right_secondary)
        .is_some_and(std::cmp::Ordering::is_eq)
        && trace
            .compare_scores(left_tertiary, right_tertiary)
            .is_some_and(std::cmp::Ordering::is_lt)
}

/// Reverse a certified key comparison for decreasing order, preserving refusal.
fn compare_desc(left: &Real, right: &Real) -> Option<std::cmp::Ordering> {
    crate::predicate::compare(left, right).map(std::cmp::Ordering::reverse)
}

/// Accept a closed bound on Less or Equal and propagate an unresolved strict comparison.
fn leq(left: &Real, right: &Real) -> Option<bool> {
    Some(!crate::predicate::compare(left, right)?.is_gt())
}

/// Check exact max-side keys and three-valued residual partitioning independently of the site-selection loop.
#[cfg(test)]
mod tests {
    use super::*;

    /// Equal mathematical values with different definitions need an exact maximum and an undecided residual.
    #[test]
    fn unproved_equal_extents_keep_the_maximum_definition_and_qualify_the_split() {
        let zero = (Real::e() + Real::one()).sin()
            - Real::e().sin() * Real::one().cos()
            - Real::e().cos() * Real::one().sin();
        let one = Real::one();
        let near_one = &one + zero;
        let lower = Real::zero();
        let upper = Real::from(2);
        for (a, b) in [(&one, &near_one), (&near_one, &one)] {
            assert!(leq(a, b).is_none());
            let maximum = max_real(a, b);
            assert!(maximum.exact_rational_ref().is_none());
            assert_eq!(
                crate::predicate::compare(&lower, &maximum),
                Some(std::cmp::Ordering::Less)
            );
            assert_eq!(
                crate::predicate::compare(&maximum, &upper),
                Some(std::cmp::Ordering::Less)
            );
        }
        let used = FreeBox3 {
            x: lower.clone(),
            y: lower.clone(),
            z: lower,
            size: AxisBox3::new(near_one, upper.clone(), one.clone()).unwrap(),
        };
        let item = Item3 {
            id: ItemId::new("a").unwrap(),
            size: AxisBox3::new(one.clone(), one.clone(), one.clone()).unwrap(),
        };
        let mut boxes = Vec::new();
        let mut trace = CuboidHeuristicTrace3::new(1);
        split_free_box_3d(&mut boxes, &used, &item, &mut trace);
        assert_eq!(trace.undecided_free_boxes, 1);
        assert_eq!(boxes.len(), 1);
        assert_eq!(boxes[0].y, one);
        assert_eq!(boxes[0].size, item.size);
    }
}
