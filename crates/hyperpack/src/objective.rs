//! Exact objective reports beyond feasibility replay.
//!
//! Objective calculations are separate from geometric acceptance. A heuristic
//! may optimize height, cost, waste, or balance, but the resulting layout still
//! needs exact containment/no-overlap replay. Combinatorial decisions and scalar
//! comparisons expose certified evidence or explicit uncertainty instead of
//! relying on primitive-float tolerances.

use hyperreal::Real;
use std::cmp::Ordering;

use crate::{Bin3, Item3, PackError, PackResult, PackingVerification3, Placement3};

/// Exact used-height objective report for a 3D packing proposal.
#[derive(Clone, Debug, PartialEq)]
pub struct HeightObjective3 {
    /// Number of placement records evaluated.
    pub checked_placements: usize,
    /// Exact bin height.
    pub bin_height: Real,
    /// Largest top coordinate when at least one item is placed and every maximum comparison was certified.
    pub used_height: Option<Real>,
    /// Exact `bin_height - used_height` when used height is certified.
    pub remaining_height: Option<Real>,
    /// Number of exact max-height comparisons attempted.
    pub exact_comparisons: usize,
    /// Number of max-height comparisons that could not be certified.
    pub unknown_comparisons: usize,
    /// Human-readable objective facts.
    pub facts: Vec<String>,
}

/// One term in an exact lexicographic 3D objective policy.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ObjectiveTerm3 {
    /// Prefer fewer unplaced item ids.
    MinimizeUnplacedItems,
    /// Prefer fewer duplicate placement records.
    MinimizeDuplicatePlacements,
    /// Prefer larger exact used volume.
    MaximizeUsedVolume,
    /// Prefer smaller exact waste volume.
    MinimizeWasteVolume,
    /// Prefer smaller exact used height from [`HeightObjective3`].
    MinimizeUsedHeight,
    /// Prefer larger exact remaining height from [`HeightObjective3`].
    MaximizeRemainingHeight,
}

/// Exact lexicographic comparison report for two 3D packing candidates.
#[derive(Clone, Debug, PartialEq)]
pub struct ObjectiveComparison3 {
    /// Ordering in preference order. Less favors the left candidate and greater favors the right.
    pub ordering: Option<Ordering>,
    /// First term that decided the ordering, if any.
    pub decisive_term: Option<ObjectiveTerm3>,
    /// Number of policy terms inspected.
    pub compared_terms: usize,
    /// Number of policy terms that could not be certified.
    pub unknown_terms: usize,
    /// Human-readable comparison facts.
    pub facts: Vec<String>,
}

/// Computes exact used height for a proposed 3D layout.
///
/// The bin and entire inventory must pass extent and ID admission, including on an empty layout.
/// The report scans placement upper `z` coordinates, `placement.z + item.z`,
/// and records the certified maximum. Duplicate placements are intentionally
/// included because this is an objective scan over placement records, not a
/// quantity validator. Callers that need feasibility should pair this with
/// [`crate::verify_packing_3d`].
pub fn height_objective_3d(
    bin: &Bin3,
    items: &[Item3],
    placements: &[Placement3],
) -> PackResult<HeightObjective3> {
    let item_map = bin.validated_items(items)?;
    let mut used_height = None::<Real>;
    let mut exact_comparisons = 0_usize;
    let mut unknown_comparisons = 0_usize;
    let mut facts = Vec::new();

    for placement in placements {
        let item = item_map
            .get(&placement.item)
            .copied()
            .ok_or(PackError::MissingItem)?;
        let top = placement.z.clone() + item.size.z.clone();
        update_max(
            &mut used_height,
            &top,
            &mut exact_comparisons,
            &mut unknown_comparisons,
        );
    }

    if unknown_comparisons > 0 {
        facts.push(format!(
            "{unknown_comparisons} used-height comparisons were unknown"
        ));
    }
    let remaining_height = used_height
        .as_ref()
        .map(|height| bin.size.z.clone() - height.clone());

    Ok(HeightObjective3 {
        checked_placements: placements.len(),
        bin_height: bin.size.z.clone(),
        used_height,
        remaining_height,
        exact_comparisons,
        unknown_comparisons,
        facts,
    })
}

/// Compares two exact replayed 3D packing objectives lexicographically.
///
/// The comparison policy is explicit because bin count, unplaced demand,
/// utilization, height, load, and cost can each be primary for different
/// problem variants. Scalar comparisons return certified order/equality or
/// explicit unknowns. An empty policy ties. An undecided term stops the comparison even if a later
/// term would favor one candidate. The caller supplies the height report belonging to each layout.
pub fn compare_objectives_3d(
    left: &PackingVerification3,
    left_height: Option<&HeightObjective3>,
    right: &PackingVerification3,
    right_height: Option<&HeightObjective3>,
    policy: &[ObjectiveTerm3],
) -> ObjectiveComparison3 {
    let mut facts = Vec::new();
    let mut unknown_terms = 0_usize;

    for (index, term) in policy.iter().copied().enumerate() {
        let ordering = match term {
            ObjectiveTerm3::MinimizeUnplacedItems => Some(
                left.objective
                    .unplaced_items
                    .cmp(&right.objective.unplaced_items),
            ),
            ObjectiveTerm3::MinimizeDuplicatePlacements => Some(
                left.objective
                    .duplicate_placements
                    .cmp(&right.objective.duplicate_placements),
            ),
            ObjectiveTerm3::MaximizeUsedVolume => {
                compare_real_descending(&left.objective.used_volume, &right.objective.used_volume)
            }
            ObjectiveTerm3::MinimizeWasteVolume => {
                compare_real_ascending(&left.objective.waste_volume, &right.objective.waste_volume)
            }
            ObjectiveTerm3::MinimizeUsedHeight => compare_optional_real_ascending(
                left_height.and_then(|height| height.used_height.as_ref()),
                right_height.and_then(|height| height.used_height.as_ref()),
            ),
            ObjectiveTerm3::MaximizeRemainingHeight => compare_optional_real_descending(
                left_height.and_then(|height| height.remaining_height.as_ref()),
                right_height.and_then(|height| height.remaining_height.as_ref()),
            ),
        };

        match ordering {
            Some(Ordering::Equal) => {}
            Some(ordering) => {
                return ObjectiveComparison3 {
                    ordering: Some(ordering),
                    decisive_term: Some(term),
                    compared_terms: index + 1,
                    unknown_terms,
                    facts,
                };
            }
            None => {
                unknown_terms += 1;
                facts.push(format!("{term:?} comparison was unknown"));
                return ObjectiveComparison3 {
                    ordering: None,
                    decisive_term: None,
                    compared_terms: index + 1,
                    unknown_terms,
                    facts,
                };
            }
        }
    }

    ObjectiveComparison3 {
        ordering: Some(Ordering::Equal),
        decisive_term: None,
        compared_terms: policy.len(),
        unknown_terms,
        facts,
    }
}

/// Retain the greatest certified top and stop comparing after an unresolved candidate.
fn update_max(
    current: &mut Option<Real>,
    candidate: &Real,
    exact_comparisons: &mut usize,
    unknown_comparisons: &mut usize,
) {
    if *unknown_comparisons > 0 {
        return;
    }
    let Some(existing) = current.as_ref() else {
        *current = Some(candidate.clone());
        return;
    };
    *exact_comparisons += 1;
    match crate::predicate::compare(candidate, existing) {
        Some(Ordering::Greater) => *current = Some(candidate.clone()),
        Some(Ordering::Equal | Ordering::Less) => {}
        None => {
            *unknown_comparisons += 1;
            *current = None;
        }
    }
}

/// Prefer the smaller supplied height, leaving absent evidence undecided.
fn compare_optional_real_ascending(left: Option<&Real>, right: Option<&Real>) -> Option<Ordering> {
    compare_real_ascending(left?, right?)
}

/// Prefer the larger supplied headroom, leaving absent evidence undecided.
fn compare_optional_real_descending(left: Option<&Real>, right: Option<&Real>) -> Option<Ordering> {
    compare_real_descending(left?, right?)
}

/// Compare exact objective values in minimization order.
fn compare_real_ascending(left: &Real, right: &Real) -> Option<Ordering> {
    crate::predicate::compare(left, right)
}

/// Reverse certified scalar order for maximization, preserving an undecided comparison.
fn compare_real_descending(left: &Real, right: &Real) -> Option<Ordering> {
    compare_real_ascending(left, right).map(Ordering::reverse)
}
