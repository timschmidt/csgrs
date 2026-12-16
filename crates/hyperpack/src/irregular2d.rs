//! Exact-aware irregular 2D sheet packing.
//!
//! Convex line contours receive exact no-fit regions from `hypercurve`.
//! Retained geometry is immutable and keyed by stable item ids, so it cannot
//! silently outlive the shapes from which it was built. Replay remains the
//! authority: unsupported curves, concave decomposition, and undecidable
//! predicates can leave overlap [`FeasibilityStatus::Unknown`]. A resource
//! refusal from an obstacle operation is an [`IrregularPackError2::ExactCurve`].

use std::{cmp::Ordering, collections::BTreeMap, fmt};

use hypercurve::{
    Contour2, ContourPointLocation, CurveError, ExactCurveError, Point2, Segment2,
    TranslationObstacle2, TranslationObstacleBlocker2, translation_obstacle_convex,
};
use hyperreal::{Real, RealSign};

use crate::{FeasibilityStatus, ItemId, PackError, SheetBin2};

/// Result alias for irregular packing operations that can fail in either crate.
pub type IrregularPackResult2<T> = Result<T, IrregularPackError2>;

/// Error surfaced while constructing or querying irregular geometry.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum IrregularPackError2 {
    /// Packing-model validation failed.
    Pack(#[doc = "Original packing admission diagnostic."] PackError),
    /// Exact curve construction or evaluation failed.
    Curve(#[doc = "Underlying curve construction or evaluation error."] CurveError),
    /// An exact curve operation reported invalid input or an undecided
    /// predicate with its operation context.
    ExactCurve(#[doc = "Operation-scoped curve diagnostic."] ExactCurveError),
}

impl fmt::Display for IrregularPackError2 {
    /// Describe the packing or curve operation that failed.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Pack(error) => write!(formatter, "packing validation failed: {error}"),
            Self::Curve(error) => write!(formatter, "curve operation failed: {error}"),
            Self::ExactCurve(error) => write!(formatter, "exact curve operation failed: {error}"),
        }
    }
}

impl std::error::Error for IrregularPackError2 {
    /// Expose the typed cause for every diagnostic variant.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Pack(error) => Some(error),
            Self::Curve(error) => Some(error),
            Self::ExactCurve(error) => Some(error),
        }
    }
}

impl From<PackError> for IrregularPackError2 {
    /// Retain the packing admission error for downstream inspection.
    fn from(error: PackError) -> Self {
        Self::Pack(error)
    }
}

impl From<CurveError> for IrregularPackError2 {
    /// Retain the underlying curve error.
    fn from(error: CurveError) -> Self {
        Self::Curve(error)
    }
}

impl From<ExactCurveError> for IrregularPackError2 {
    /// Retain the exact operation context.
    fn from(error: ExactCurveError) -> Self {
        Self::ExactCurve(error)
    }
}

/// One fixed-orientation irregular item represented by a closed contour.
#[derive(Clone, Debug, PartialEq)]
pub struct IrregularSheetItem2 {
    /// Stable item id.
    pub id: ItemId,
    /// Exact local-space boundary.
    pub shape: Contour2,
}

/// Translation-only placement of an irregular item.
#[derive(Clone, Debug, PartialEq)]
pub struct IrregularSheetPlacement2 {
    /// Placed item id.
    pub item: ItemId,
    /// Exact x translation.
    pub x: Real,
    /// Exact y translation.
    pub y: Real,
}

/// Cached no-fit result for one canonical unordered pair of item ids.
#[derive(Clone, Debug, PartialEq)]
pub struct IrregularNoFitPair2 {
    /// Smaller inventory ID, defining the stationary frame.
    fixed_item: ItemId,
    /// Larger inventory ID, defining the relative translation.
    moving_item: ItemId,
    /// Certified translation obstacle for this pair when available.
    obstacle: Option<TranslationObstacle2>,
    /// Construction reason retained for an unavailable obstacle.
    blocker: Option<TranslationObstacleBlocker2>,
}

impl IrregularNoFitPair2 {
    /// Canonically ordered stationary item id.
    pub const fn fixed_item(&self) -> &ItemId {
        &self.fixed_item
    }

    /// Canonically ordered moving item id.
    pub const fn moving_item(&self) -> &ItemId {
        &self.moving_item
    }

    /// Exact forbidden translation region, when construction succeeded.
    pub const fn obstacle(&self) -> Option<&TranslationObstacle2> {
        self.obstacle.as_ref()
    }

    /// Explicit reason the region was not built.
    pub const fn blocker(&self) -> Option<&TranslationObstacleBlocker2> {
        self.blocker.as_ref()
    }
}

/// Immutable item inventory and pairwise no-fit cache for repeated search.
#[derive(Clone, Debug, PartialEq)]
pub struct IrregularPacking2 {
    /// Owned source contours indexed by unique item ID.
    items: BTreeMap<ItemId, IrregularSheetItem2>,
    /// One construction result per pair of distinct IDs in canonical order.
    pairs: BTreeMap<(ItemId, ItemId), IrregularNoFitPair2>,
    /// Number of cached pairs with a usable translation obstacle.
    ready_pair_count: usize,
    /// Number of cached pairs without a usable translation obstacle.
    blocked_pair_count: usize,
}

impl IrregularPacking2 {
    /// Immutable item inventory retained with the cache.
    pub const fn items(&self) -> &BTreeMap<ItemId, IrregularSheetItem2> {
        &self.items
    }

    /// Canonically keyed unordered item-pair cache.
    pub const fn pairs(&self) -> &BTreeMap<(ItemId, ItemId), IrregularNoFitPair2> {
        &self.pairs
    }

    /// Number of pairs with an exact no-fit region.
    pub const fn ready_pair_count(&self) -> usize {
        self.ready_pair_count
    }

    /// Number of pairs carrying an explicit construction blocker.
    pub const fn blocked_pair_count(&self) -> usize {
        self.blocked_pair_count
    }
}

/// Exact objective/accounting summary for one irregular sheet.
#[derive(Clone, Debug, PartialEq)]
pub struct IrregularSheetObjective2 {
    /// Exact sheet area.
    pub bin_area: Real,
    /// Sum of placed contour areas, or `None` if an area was unavailable.
    pub used_area: Option<Real>,
    /// Exact `bin_area - used_area`, or `None` with unavailable area evidence.
    pub waste_area: Option<Real>,
    /// Number of item ids placed at least once.
    pub placed_items: usize,
    /// Number of item ids not placed.
    pub unplaced_items: usize,
    /// Number of placement records beyond the first for an item id.
    pub duplicate_placements: usize,
}

/// Authoritative replay report for an irregular sheet placement.
#[derive(Clone, Debug, PartialEq)]
pub struct IrregularSheetVerification2 {
    /// Overall exact feasibility status.
    pub status: FeasibilityStatus,
    /// Number of sheet-containment checks.
    pub containment_checks: usize,
    /// Number of cached no-overlap checks.
    pub no_overlap_checks: usize,
    /// Exact objective/accounting evidence.
    pub objective: IrregularSheetObjective2,
    /// Item ids not present in the proposal.
    pub unplaced: Vec<ItemId>,
    /// Item ids placed more than once.
    pub duplicates: Vec<ItemId>,
    /// Human-readable exact facts and explicit unknowns.
    pub facts: Vec<String>,
}

/// Deterministic bottom-left proposal report for retained irregular items.
#[derive(Clone, Debug, PartialEq)]
pub struct IrregularBottomLeftReport2 {
    /// Proposed placements in stable item-id order.
    pub placements: Vec<IrregularSheetPlacement2>,
    /// Items for which no exactly feasible candidate was found.
    pub unplaced: Vec<ItemId>,
    /// Number of candidate translations replayed.
    pub candidates_tested: usize,
    /// Number of candidate translations derived from cached no-fit boundaries.
    pub cache_boundary_candidates: usize,
    /// Number of candidates rejected because replay returned `Unknown`.
    pub unknown_candidates: usize,
    /// Number of candidate order comparisons that were undecidable.
    pub uncertain_orderings: usize,
    /// Authoritative replay of the final proposal.
    pub replay: IrregularSheetVerification2,
}

impl IrregularPacking2 {
    /// Construct an immutable item inventory and its exact pairwise no-fit cache.
    ///
    /// Each unordered pair is built under strict topology. Geometric blockers
    /// remain in the cache for inspection. Duplicate IDs, curve errors or
    /// resource refusals abort construction without publishing a partial cache.
    /// A single item has no pair to validate. Retained obstacle vertices
    /// carry the original segment indices into the two stored contours.
    #[inline]
    pub fn new(items: &[IrregularSheetItem2]) -> IrregularPackResult2<Self> {
        let item_map = items
            .iter()
            .cloned()
            .map(|item| (item.id.clone(), item))
            .collect::<BTreeMap<_, _>>();
        if item_map.len() != items.len() {
            return Err(PackError::DuplicateItem.into());
        }

        let ids = item_map.keys().cloned().collect::<Vec<_>>();
        let mut pairs = BTreeMap::new();
        let mut ready_pair_count = 0;
        let mut blocked_pair_count = 0;
        for fixed_index in 0..ids.len() {
            for moving_index in (fixed_index + 1)..ids.len() {
                let fixed_id = ids[fixed_index].clone();
                let moving_id = ids[moving_index].clone();
                let report = hypercurve::with_strict_topology(|| {
                    translation_obstacle_convex(
                        &item_map[&fixed_id].shape,
                        &item_map[&moving_id].shape,
                    )
                })?;
                let blocker = report.blocker().cloned();
                let obstacle = report.into_obstacle();
                if obstacle.is_some() {
                    ready_pair_count += 1;
                } else {
                    blocked_pair_count += 1;
                }
                pairs.insert(
                    (fixed_id.clone(), moving_id.clone()),
                    IrregularNoFitPair2 {
                        fixed_item: fixed_id,
                        moving_item: moving_id,
                        obstacle,
                        blocker,
                    },
                );
            }
        }

        Ok(Self {
            items: item_map,
            pairs,
            ready_pair_count,
            blocked_pair_count,
        })
    }
}

impl IrregularPacking2 {
    /// Propose a translation-only layout from sheet corners and cached no-fit vertices.
    ///
    /// Items are considered in stable id order. For each item, candidates include
    /// its sheet lower-left translation and full/x/y projections of every relevant
    /// cached no-fit boundary vertex. Exactly feasible candidates are ranked by y
    /// then x. This is a deterministic proposal heuristic, not an optimality proof;
    /// [`IrregularBottomLeftReport2::replay`] remains authoritative.
    #[inline]
    pub fn bottom_left(&self, bin: &SheetBin2) -> IrregularPackResult2<IrregularBottomLeftReport2> {
        let mut placements: Vec<IrregularSheetPlacement2> = Vec::new();
        let mut unplaced = Vec::new();
        let mut candidates_tested = 0;
        let mut cache_boundary_candidates = 0;
        let mut unknown_candidates = 0;
        let mut uncertain_orderings = 0;

        for item in self.items.values() {
            let Some((min_x, min_y, _, _)) = contour_bounds(&item.shape) else {
                unplaced.push(item.id.clone());
                continue;
            };
            let base_x = -min_x;
            let base_y = -min_y;
            let mut candidates = vec![(base_x.clone(), base_y.clone())];
            for placed in &placements {
                let pair = canonical_pair(self, &placed.item, &item.id);
                let Some(obstacle) = pair.obstacle() else {
                    continue;
                };
                let candidate_is_moving = pair.moving_item() == &item.id;
                for segment in obstacle.boundary().segments() {
                    let vertex = segment.start();
                    let (x, y) = if candidate_is_moving {
                        (&placed.x + vertex.x(), &placed.y + vertex.y())
                    } else {
                        (&placed.x - vertex.x(), &placed.y - vertex.y())
                    };
                    candidates.push((x.clone(), y.clone()));
                    candidates.push((x, base_y.clone()));
                    candidates.push((base_x.clone(), y));
                    cache_boundary_candidates += 3;
                }
            }

            let mut best: Option<IrregularSheetPlacement2> = None;
            for (x, y) in candidates {
                candidates_tested += 1;
                let candidate = IrregularSheetPlacement2 {
                    item: item.id.clone(),
                    x,
                    y,
                };
                let mut proposal = placements.clone();
                proposal.push(candidate.clone());
                match self.verify(bin, &proposal)?.status {
                    FeasibilityStatus::Infeasible => {}
                    FeasibilityStatus::Unknown => unknown_candidates += 1,
                    FeasibilityStatus::Feasible => match &best {
                        None => best = Some(candidate),
                        Some(current) => match compare_bottom_left(&candidate, current) {
                            Some(Ordering::Less) => best = Some(candidate),
                            Some(Ordering::Equal | Ordering::Greater) => {}
                            None => uncertain_orderings += 1,
                        },
                    },
                }
            }
            match best {
                Some(placement) => placements.push(placement),
                None => unplaced.push(item.id.clone()),
            }
        }

        let replay = self.verify(bin, &placements)?;
        Ok(IrregularBottomLeftReport2 {
            placements,
            unplaced,
            candidates_tested,
            cache_boundary_candidates,
            unknown_candidates,
            uncertain_orderings,
            replay,
        })
    }

    /// Replay translations against sheet containment and the retained no-fit cache.
    ///
    /// Boundary contact is allowed. A proved overlap, duplicate placement or
    /// sheet escape is infeasible even if another pair has no usable obstacle.
    /// Unplaced items are counted separately. This checks the supplied subset.
    /// An obstacle query that fails validation or runs out of resources returns
    /// [`IrregularPackError2::ExactCurve`] with the operation and cause.
    #[inline]
    pub fn verify(
        &self,
        bin: &SheetBin2,
        placements: &[IrregularSheetPlacement2],
    ) -> IrregularPackResult2<IrregularSheetVerification2> {
        bin.size.validate()?;
        let mut status = FeasibilityStatus::Feasible;
        let mut containment_checks = 0;
        let mut no_overlap_checks = 0;
        let mut facts = Vec::new();

        for placement in placements {
            let item = self
                .items
                .get(&placement.item)
                .ok_or(PackError::MissingItem)?;
            containment_checks += 1;
            match contained_in_sheet(bin, item, placement) {
                Some(true) => {}
                Some(false) => {
                    status = FeasibilityStatus::Infeasible;
                    facts.push(format!("{} outside sheet", placement.item.as_str()));
                }
                None => {
                    if status != FeasibilityStatus::Infeasible {
                        status = FeasibilityStatus::Unknown;
                    }
                    facts.push(format!(
                        "{} sheet containment was not exactly decidable",
                        placement.item.as_str()
                    ));
                }
            }
        }

        if status != FeasibilityStatus::Infeasible {
            for left_index in 0..placements.len() {
                for right_index in (left_index + 1)..placements.len() {
                    let left = &placements[left_index];
                    let right = &placements[right_index];
                    if left.item == right.item {
                        continue;
                    }
                    no_overlap_checks += 1;
                    match classify_pair(self, left, right)? {
                        PairStatus::SeparatedOrTouching => {}
                        PairStatus::Overlapping => {
                            status = FeasibilityStatus::Infeasible;
                            facts.push(format!(
                                "{} overlaps {}",
                                left.item.as_str(),
                                right.item.as_str()
                            ));
                        }
                        PairStatus::Unknown => {
                            if status != FeasibilityStatus::Infeasible {
                                status = FeasibilityStatus::Unknown;
                            }
                            facts.push(format!(
                                "{} / {} no-fit classification is unavailable",
                                left.item.as_str(),
                                right.item.as_str()
                            ));
                        }
                    }
                }
            }
        }

        let mut placement_counts = BTreeMap::<ItemId, usize>::new();
        for placement in placements {
            *placement_counts.entry(placement.item.clone()).or_default() += 1;
        }
        let mut unplaced = Vec::new();
        let mut duplicates = Vec::new();
        let mut used_area = Some(Real::zero());
        let mut placed_items = 0;
        for item in self.items.values() {
            let count = placement_counts.get(&item.id).copied().unwrap_or(0);
            match count {
                0 => unplaced.push(item.id.clone()),
                _ => {
                    placed_items += 1;
                    if count > 1 {
                        duplicates.push(item.id.clone());
                    }
                    used_area = match (used_area, absolute_contour_area(&item.shape)?) {
                        (Some(total), Some(area)) => Some(total + area * Real::from(count as i64)),
                        _ => None,
                    };
                }
            }
        }
        if !duplicates.is_empty() {
            status = FeasibilityStatus::Infeasible;
            for duplicate in &duplicates {
                facts.push(format!("{} placed more than once", duplicate.as_str()));
            }
        }
        if used_area.is_none() && status != FeasibilityStatus::Infeasible {
            status = FeasibilityStatus::Unknown;
            facts.push("one or more contour areas were unavailable".to_string());
        }

        let bin_area = bin.size.area();
        let waste_area = used_area.as_ref().map(|used_area| &bin_area - used_area);
        Ok(IrregularSheetVerification2 {
            status,
            containment_checks,
            no_overlap_checks,
            objective: IrregularSheetObjective2 {
                bin_area,
                used_area,
                waste_area,
                placed_items,
                unplaced_items: unplaced.len(),
                duplicate_placements: placement_counts
                    .values()
                    .map(|count| count.saturating_sub(1))
                    .sum(),
            },
            unplaced,
            duplicates,
            facts,
        })
    }
}

/// Interior-overlap decision from a relative translation in the cached obstacle frame.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum PairStatus {
    /// The relative translation lies on or outside the obstacle boundary.
    SeparatedOrTouching,
    /// The relative translation lies in the obstacle interior.
    Overlapping,
    /// A blocked construction or point classification left overlap undecided.
    Unknown,
}

/// Look up the cache entry for two distinct admitted IDs, regardless of placement order.
fn canonical_pair<'a>(
    packing: &'a IrregularPacking2,
    left: &ItemId,
    right: &ItemId,
) -> &'a IrregularNoFitPair2 {
    let key = if left < right {
        (left.clone(), right.clone())
    } else {
        (right.clone(), left.clone())
    };
    packing
        .pairs
        .get(&key)
        .expect("packing cache contains every distinct item pair")
}

/// Classify moving minus fixed translation in canonical ID order. Missing
/// geometry or an undecided predicate leaves overlap unknown. Keep resource
/// failures retryable and propagate invalid input with its operation.
fn classify_pair(
    packing: &IrregularPacking2,
    left: &IrregularSheetPlacement2,
    right: &IrregularSheetPlacement2,
) -> IrregularPackResult2<PairStatus> {
    let (fixed, moving) = if left.item < right.item {
        (left, right)
    } else {
        (right, left)
    };
    let pair = canonical_pair(packing, &fixed.item, &moving.item);
    let Some(obstacle) = pair.obstacle() else {
        return Ok(PairStatus::Unknown);
    };
    let translation = Point2::new(&moving.x - &fixed.x, &moving.y - &fixed.y);
    let location = hypercurve::with_strict_topology(|| obstacle.classify_translation(&translation));
    Ok(match location {
        Ok(ContourPointLocation::Inside) => PairStatus::Overlapping,
        Ok(ContourPointLocation::Boundary | ContourPointLocation::Outside) => {
            PairStatus::SeparatedOrTouching
        }
        Err(ExactCurveError::Blocked(b)) if !b.reason().is_resource_failure() => {
            PairStatus::Unknown
        }
        Err(error) => return Err(error.into()),
    })
}

/// Bound a closed, nonempty polygon by its vertices. Curved edges and undecided orders yield no bounds.
fn contour_bounds(contour: &Contour2) -> Option<(Real, Real, Real, Real)> {
    let first = contour.segments().first()?.start();
    let mut min_x = first.x().clone();
    let mut min_y = first.y().clone();
    let mut max_x = first.x().clone();
    let mut max_y = first.y().clone();
    for segment in contour.segments() {
        if !matches!(segment, Segment2::Line(_)) {
            return None;
        }
        let point = segment.start();
        update_min(&mut min_x, point.x())?;
        update_min(&mut min_y, point.y())?;
        update_max(&mut max_x, point.x())?;
        update_max(&mut max_y, point.y())?;
    }
    Some((min_x, min_y, max_x, max_y))
}

/// Replace the lower bound on a certified strict decrease.
fn update_min(current: &mut Real, candidate: &Real) -> Option<()> {
    if real_cmp(candidate, current)? == Ordering::Less {
        *current = candidate.clone();
    }
    Some(())
}

/// Replace the upper bound on a certified strict increase.
fn update_max(current: &mut Real, candidate: &Real) -> Option<()> {
    if real_cmp(candidate, current)? == Ordering::Greater {
        *current = candidate.clone();
    }
    Some(())
}

/// Rank by y and then x, with an unresolved coordinate order propagated to the search.
fn compare_bottom_left(
    left: &IrregularSheetPlacement2,
    right: &IrregularSheetPlacement2,
) -> Option<Ordering> {
    match real_cmp(&left.y, &right.y)? {
        Ordering::Equal => real_cmp(&left.x, &right.x),
        ordering => Some(ordering),
    }
}

/// Compare exact search coordinates with the packing replay policy.
fn real_cmp(left: &Real, right: &Real) -> Option<Ordering> {
    crate::predicate::compare(left, right)
}

/// Test translated polygon vertices against closed sheet edges. Curved edges or unresolved signs can stop the check.
fn contained_in_sheet(
    bin: &SheetBin2,
    item: &IrregularSheetItem2,
    placement: &IrregularSheetPlacement2,
) -> Option<bool> {
    for segment in item.shape.segments() {
        let Segment2::Line(line) = segment else {
            return None;
        };
        let x = line.start().x() + &placement.x;
        let y = line.start().y() + &placement.y;
        let remaining_x = &bin.size.x - &x;
        let remaining_y = &bin.size.y - &y;
        for value in [&x, &y, &remaining_x, &remaining_y] {
            match crate::predicate::sign(value)? {
                RealSign::Negative => return Some(false),
                RealSign::Zero | RealSign::Positive => {}
            }
        }
    }
    Some(true)
}

/// Recover unsigned area from signed area when its sign is certified. Propagate curve errors.
fn absolute_contour_area(contour: &Contour2) -> Result<Option<Real>, CurveError> {
    let Some(area) = contour.signed_area()? else {
        return Ok(None);
    };
    Ok(match crate::predicate::sign(&area) {
        Some(RealSign::Negative) => Some(-area),
        Some(RealSign::Zero | RealSign::Positive) => Some(area),
        None => None,
    })
}

/// Polygon cache construction, replay and proposal selection fixtures.
#[cfg(test)]
mod tests {
    use hypercurve::{Contour2, LineSeg2, Point2, Segment2};

    use super::*;
    use crate::Rect2;

    /// Convert a fixture integer exactly.
    fn r(value: i64) -> Real {
        Real::from(value)
    }

    /// Require a nonempty inventory key for a fixture.
    fn id(value: &str) -> ItemId {
        ItemId::new(value).unwrap()
    }

    /// Close an integer vertex loop with line segments.
    fn polygon(points: &[(i64, i64)]) -> Contour2 {
        let points = points
            .iter()
            .map(|&(x, y)| Point2::from_values(x, y))
            .collect::<Vec<_>>();
        let segments = (0..points.len())
            .map(|index| {
                Segment2::Line(
                    LineSeg2::try_new(
                        points[index].clone(),
                        points[(index + 1) % points.len()].clone(),
                    )
                    .unwrap(),
                )
            })
            .collect();
        Contour2::try_new(segments).unwrap()
    }

    /// Construct an origin-aligned polygonal inventory item.
    fn rectangle(name: &str, width: i64, height: i64) -> IrregularSheetItem2 {
        IrregularSheetItem2 {
            id: id(name),
            shape: polygon(&[(0, 0), (width, 0), (width, height), (0, height)]),
        }
    }

    /// Three distinct rectangles yield three ready unordered cache entries.
    #[test]
    fn constructs_one_canonical_cache_entry_per_unordered_pair() {
        let packing = IrregularPacking2::new(&[
            rectangle("a", 1, 1),
            rectangle("b", 2, 1),
            rectangle("c", 1, 2),
        ])
        .unwrap();

        assert_eq!(packing.pairs().len(), 3);
        assert_eq!(packing.ready_pair_count(), 3);
        assert_eq!(packing.blocked_pair_count(), 0);
    }

    /// Sharing a rectangle edge is admissible and a unit interior overlap is infeasible.
    #[test]
    fn replay_allows_boundary_contact_and_rejects_interior_overlap() {
        let bin = SheetBin2::new(Rect2::new(r(10), r(10)).unwrap());
        let packing =
            IrregularPacking2::new(&[rectangle("a", 2, 2), rectangle("b", 2, 2)]).unwrap();
        let touching = packing
            .verify(
                &bin,
                &[
                    IrregularSheetPlacement2 {
                        item: id("a"),
                        x: r(0),
                        y: r(0),
                    },
                    IrregularSheetPlacement2 {
                        item: id("b"),
                        x: r(2),
                        y: r(0),
                    },
                ],
            )
            .unwrap();
        assert_eq!(touching.status, FeasibilityStatus::Feasible);

        let overlapping = packing
            .verify(
                &bin,
                &[
                    IrregularSheetPlacement2 {
                        item: id("a"),
                        x: r(0),
                        y: r(0),
                    },
                    IrregularSheetPlacement2 {
                        item: id("b"),
                        x: r(1),
                        y: r(0),
                    },
                ],
            )
            .unwrap();
        assert_eq!(overlapping.status, FeasibilityStatus::Infeasible);
    }

    /// Two touching squares fill the sheet using cached obstacle vertices.
    #[test]
    fn bottom_left_reuses_no_fit_vertices_and_replays_the_proposal() {
        let bin = SheetBin2::new(Rect2::new(r(4), r(2)).unwrap());
        let packing =
            IrregularPacking2::new(&[rectangle("a", 2, 2), rectangle("b", 2, 2)]).unwrap();

        let report = packing.bottom_left(&bin).unwrap();

        assert_eq!(report.placements.len(), 2);
        assert!(report.unplaced.is_empty());
        assert!(report.cache_boundary_candidates > 0);
        assert_eq!(report.replay.status, FeasibilityStatus::Feasible);
        assert_eq!(report.placements[0].x, r(0));
        assert_eq!(report.placements[1].x, r(2));
    }

    /// A blocked concave pair leaves an independently certified rectangle collision in force.
    #[test]
    fn unknown_pair_preserves_proved_overlap_in_either_order() {
        let packing = IrregularPacking2::new(&[
            rectangle("a", 2, 2),
            rectangle("b", 2, 2),
            IrregularSheetItem2 {
                id: id("c"),
                shape: polygon(&[(0, 0), (2, 0), (1, 1), (2, 2), (0, 2)]),
            },
        ])
        .unwrap();
        let bin = SheetBin2::new(Rect2::new(r(10), r(10)).unwrap());
        for order in [["a", "b", "c"], ["c", "a", "b"]] {
            let placements = order.map(|name| IrregularSheetPlacement2 {
                item: id(name),
                x: if name == "c" { r(5) } else { r(0) },
                y: r(0),
            });
            let report = packing.verify(&bin, &placements).unwrap();
            assert_eq!(report.status, FeasibilityStatus::Infeasible);
            assert_eq!(report.no_overlap_checks, 3);
            assert!(report.facts.iter().any(|fact| fact.contains("overlaps")));
            assert!(report.facts.iter().any(|fact| fact.contains("unavailable")));
        }
    }

    /// A concave operand retains a construction blocker even when placements are far apart.
    #[test]
    fn concave_pairs_retain_a_blocker_and_replay_unknown() {
        let concave = IrregularSheetItem2 {
            id: id("concave"),
            shape: polygon(&[(0, 0), (2, 0), (1, 1), (2, 2), (0, 2)]),
        };
        let packing = IrregularPacking2::new(&[rectangle("box", 1, 1), concave]).unwrap();
        assert_eq!(packing.ready_pair_count(), 0);
        assert_eq!(packing.blocked_pair_count(), 1);
        assert!(packing.pairs().values().next().unwrap().blocker().is_some());

        let bin = SheetBin2::new(Rect2::new(r(10), r(10)).unwrap());
        let replay = packing
            .verify(
                &bin,
                &[
                    IrregularSheetPlacement2 {
                        item: id("box"),
                        x: r(0),
                        y: r(0),
                    },
                    IrregularSheetPlacement2 {
                        item: id("concave"),
                        x: r(5),
                        y: r(5),
                    },
                ],
            )
            .unwrap();
        assert_eq!(replay.status, FeasibilityStatus::Unknown);
    }

    /// An exhausted obstacle query must preserve its resource error through packing replay.
    #[test]
    fn cancelled_cache_and_replay_preserve_the_operation() {
        use hypercurve::{
            CancellationToken, CurveOperation2, UncertaintyReason, WorkBudget, WorkKind,
        };
        let items = [rectangle("a", 1, 1), rectangle("b", 1, 1)];
        let packing = IrregularPacking2::new(&items).unwrap();
        let bin = SheetBin2::new(Rect2::new(r(2), r(1)).unwrap());
        let placements = [("b", 1), ("a", 0)].map(|(name, x)| IrregularSheetPlacement2 {
            item: id(name),
            x: r(x),
            y: r(0),
        });
        let token = CancellationToken::new();
        let attempt = hypercurve::evaluate_with_cancellable_budget(
            hypercurve::PredicatePolicy::STRICT,
            WorkBudget::UNLIMITED,
            &token,
            || {
                token.cancel();
                let replay = packing.verify(&bin, &placements);
                let build = IrregularPacking2::new(&items);
                assert!(
                    matches!(&replay, Err(IrregularPackError2::ExactCurve(ExactCurveError::Blocked(b)))
                    if b.operation() == CurveOperation2::Classification
                    && b.reason() == UncertaintyReason::BudgetExhausted),
                    "replay returned {:?}",
                    replay.map(|v| v.status)
                );
                assert!(
                    matches!(build, Err(IrregularPackError2::ExactCurve(ExactCurveError::Blocked(b)))
                    if b.operation() == CurveOperation2::Construction
                    && b.reason() == UncertaintyReason::BudgetExhausted)
                );
            },
        );
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
        let retry = IrregularPacking2::new(&items).unwrap();
        assert_eq!(retry, packing);
        assert_eq!(
            retry.verify(&bin, &placements).unwrap().status,
            FeasibilityStatus::Feasible
        );
    }
}
