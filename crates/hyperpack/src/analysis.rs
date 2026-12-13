//! Packing analysis and deterministic placement ordering.
//!
//! Placement ordering is a normalization report, not a new feasibility
//! checker. It canonicalizes record order and preserves evidence about any
//! uncertified comparisons. Acceptance still comes from the immediate exact
//! verifier: analysis may organize combinatorial data, but geometric decisions
//! stay certified or explicitly reported as unknown.

use std::cmp::Ordering;

use hyperreal::{Real, RealExactSetFacts};

use crate::{
    AxisBox3, Bin3, CapacityBoundReport3, FreeBox3, Item3, ItemId, PackResult,
    PairIncompatibilityReport3, Placement3,
    bounds::{capacity_bounds_3d_admitted, pair_incompatibilities_3d_admitted},
};

/// Demand group whose extents compare equal under the scalar representation’s equality operator.
#[derive(Clone, Debug, PartialEq)]
pub struct DemandClass3 {
    /// Representative exact dimensions for this class.
    pub size: AxisBox3,
    /// Item ids assigned to this class in deterministic order.
    pub item_ids: Vec<ItemId>,
    /// Exact total class volume.
    pub total_volume: Real,
}

impl DemandClass3 {
    /// Number of items in this demand class.
    #[must_use]
    pub fn count(&self) -> usize {
        self.item_ids.len()
    }
}

/// Exact dimensional summary for a packing problem.
#[derive(Clone, Debug, PartialEq)]
pub struct PackingDimensionFacts3 {
    /// Number of item records summarized.
    pub item_count: usize,
    /// Exact total volume of all items.
    pub total_item_volume: Real,
    /// Largest item x extent when all comparisons certified.
    pub max_item_x: Option<Real>,
    /// Largest item y extent when all comparisons certified.
    pub max_item_y: Option<Real>,
    /// Largest item z extent when all comparisons certified.
    pub max_item_z: Option<Real>,
    /// Exact comparisons used while computing maxima.
    pub exact_comparisons: usize,
    /// Max-dimension comparisons that could not be certified.
    pub unknown_max_comparisons: usize,
}

/// Common-scale and grid facts for a packing problem.
#[derive(Clone, Debug, PartialEq)]
pub struct PackingGridFacts3 {
    /// Coarse exact-rational facts for bin and item dimensions.
    pub scalar_facts: RealExactSetFacts,
    /// Whether all dimension scalars are exact rational integers.
    pub integer_grid: bool,
    /// Whether all dimension scalars can use a dyadic exact schedule.
    pub dyadic_schedule: bool,
    /// Whether all dimensions expose exact rationals with the same reduced denominator.
    pub shared_denominator_schedule: bool,
    /// Human-readable grid facts.
    pub facts: Vec<String>,
}

/// Exact structural analysis of a 3D packing problem.
///
/// It stores exact demand classes, common-scale facts, lower-bound reports, and
/// initial free-space state. The analysis remains advisory: every accepted
/// layout must still pass [`crate::verify_packing_3d`] instead of trusting summaries.
#[derive(Clone, Debug, PartialEq)]
pub struct PackingAnalysis3 {
    /// Exact bin dimensions.
    pub bin: Bin3,
    /// Demand classes sorted by their first item id.
    pub demand_classes: Vec<DemandClass3>,
    /// Exact dimensional facts.
    pub dimensions: PackingDimensionFacts3,
    /// Common-scale/grid facts over all bin and item dimensions.
    pub grid: PackingGridFacts3,
    /// Initial exact free-space cache. This starts with the whole bin.
    pub initial_free_boxes: Vec<FreeBox3>,
    /// Cached necessary total-volume and max-dimension lower bounds.
    pub capacity_bound: CapacityBoundReport3,
    /// Cached necessary pair-incompatibility lower bounds.
    pub pair_bound: PairIncompatibilityReport3,
    /// Human-readable analysis facts.
    pub facts: Vec<String>,
}

impl PackingAnalysis3 {
    /// Number of dimension scalars included in the common-scale analysis.
    #[must_use]
    pub fn scalar_value_count(&self) -> usize {
        self.grid.scalar_facts.len
    }

    /// Number of item records collapsed by grouping equal dimensions.
    #[must_use]
    pub fn demand_class_reduction(&self) -> usize {
        self.dimensions
            .item_count
            .saturating_sub(self.demand_classes.len())
    }

    /// Unordered pairs in a complete replay with one placement per item, saturated at `usize::MAX`.
    #[must_use]
    pub fn expected_replay_pair_checks(&self) -> usize {
        let n = self.dimensions.item_count;
        if n.is_multiple_of(2) {
            (n / 2).saturating_mul(n.saturating_sub(1))
        } else {
            n.saturating_mul(n / 2)
        }
    }
}

/// Deterministic 3D placement order and its exact comparison evidence.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacementOrder3 {
    /// Placements sorted into deterministic replay order when comparisons certify.
    pub placements: Vec<Placement3>,
    /// Number of input placement records.
    pub input_placements: usize,
    /// Exact coordinate comparisons performed while ordering.
    pub exact_comparisons: usize,
    /// Number of ordering comparisons that could not be certified.
    pub unknown_orderings: usize,
    /// Human-readable ordering facts.
    pub facts: Vec<String>,
}

/// Analyze a fixed-orientation inventory with unique IDs and certified positive extents.
///
/// The analysis pass collapses equal-dimension demand classes, scans
/// dimension scalars through [`Real::exact_set_facts`] for common-scale
/// scheduling evidence, caches necessary lower bounds, and records the initial
/// full-bin free-space frontier. It deliberately does not certify feasibility;
/// proposed placements still return through [`crate::verify_packing_3d`].
pub fn analyze_packing_3d(bin: &Bin3, items: &[Item3]) -> PackResult<PackingAnalysis3> {
    bin.validated_items(items)?;
    let mut demand_classes = demand_classes_3d(items);
    demand_classes.sort_by(|left, right| left.item_ids[0].cmp(&right.item_ids[0]));

    let scalars = [&bin.size.x, &bin.size.y, &bin.size.z].into_iter().chain(
        items
            .iter()
            .flat_map(|item| [&item.size.x, &item.size.y, &item.size.z]),
    );
    let scalar_facts = Real::exact_set_facts(scalars);
    let grid = grid_summary_3d(scalar_facts);
    let total_item_volume = demand_classes.iter().fold(Real::zero(), |total, class| {
        total + class.total_volume.clone()
    });
    let dimensions = dimension_facts_3d(items, total_item_volume);
    let capacity_bound = capacity_bounds_3d_admitted(bin, items);
    let pair_bound = pair_incompatibilities_3d_admitted(bin, items);
    let initial_free_boxes = vec![FreeBox3 {
        x: Real::zero(),
        y: Real::zero(),
        z: Real::zero(),
        size: bin.size.clone(),
    }];
    let mut facts = Vec::new();
    if !items.is_empty() && demand_classes.len() < items.len() {
        facts.push(format!(
            "{} item records collapsed into {} demand classes",
            items.len(),
            demand_classes.len()
        ));
    }
    if dimensions.unknown_max_comparisons > 0 {
        facts.push(format!(
            "{} max-dimension comparisons were unknown",
            dimensions.unknown_max_comparisons
        ));
    }
    if !scalar_facts.all_exact_rational {
        facts.push("at least one dimension lacks an exposed rational representation".into());
    }

    Ok(PackingAnalysis3 {
        bin: bin.clone(),
        demand_classes,
        dimensions,
        grid,
        initial_free_boxes,
        capacity_bound,
        pair_bound,
        facts,
    })
}

/// Order placement records for deterministic replay.
///
/// A stable sort groups item IDs. Within each group a placement moves left
/// across a neighbor only on a certified lexicographic decrease in z, y, x.
/// An unresolved comparison ends that insertion. Distinct IDs require no
/// coordinate comparisons. A group of m repeated IDs can take O(m²) comparisons.
pub fn order_placements_3d(placements: &[Placement3]) -> PlacementOrder3 {
    let mut ordered = placements.to_vec();
    ordered.sort_by(|left, right| left.item.cmp(&right.item));
    let mut exact_comparisons = 0;
    let mut unknown_orderings = 0;
    for group in ordered.chunk_by_mut(|left, right| left.item == right.item) {
        for i in 1..group.len() {
            let mut dest = i;
            while dest > 0
                && placement_origin_order(
                    &group[i],
                    &group[dest - 1],
                    &mut exact_comparisons,
                    &mut unknown_orderings,
                ) == Some(Ordering::Less)
            {
                dest -= 1;
            }
            group[dest..=i].rotate_right(1);
        }
    }
    let mut facts = Vec::new();
    if unknown_orderings > 0 {
        facts.push(format!(
            "{unknown_orderings} placement order comparisons were unknown"
        ));
    }
    PlacementOrder3 {
        placements: ordered,
        input_placements: placements.len(),
        exact_comparisons,
        unknown_orderings,
        facts,
    }
}

/// Decide z, then y, then x, stopping at the first strict difference or unresolved comparison.
fn placement_origin_order(
    left: &Placement3,
    right: &Placement3,
    exact_comparisons: &mut usize,
    unknown_orderings: &mut usize,
) -> Option<Ordering> {
    for (a, b) in [
        (&left.z, &right.z),
        (&left.y, &right.y),
        (&left.x, &right.x),
    ] {
        let order = compare_real(a, b, exact_comparisons, unknown_orderings)?;
        if order != Ordering::Equal {
            return Some(order);
        }
    }
    Some(Ordering::Equal)
}

/// Charge one coordinate comparison and count a strict ordering refusal separately.
fn compare_real(
    left: &Real,
    right: &Real,
    exact_comparisons: &mut usize,
    unknown_orderings: &mut usize,
) -> Option<Ordering> {
    *exact_comparisons += 1;
    match crate::predicate::compare(left, right) {
        Some(ordering) => Some(ordering),
        None => {
            *unknown_orderings += 1;
            None
        }
    }
}

/// Group equal stored dimension triples, sort member IDs, and sum exact item volumes.
fn demand_classes_3d(items: &[Item3]) -> Vec<DemandClass3> {
    let mut classes = Vec::<DemandClass3>::new();
    for item in items {
        if let Some(class) = classes.iter_mut().find(|class| class.size == item.size) {
            class.item_ids.push(item.id.clone());
            class.item_ids.sort();
            class.total_volume = class.total_volume.clone() + item.size.volume();
            continue;
        }
        classes.push(DemandClass3 {
            size: item.size.clone(),
            item_ids: vec![item.id.clone()],
            total_volume: item.size.volume(),
        });
    }
    classes
}

/// Accumulate per-axis maxima independently, retaining an unresolved axis as absent.
fn dimension_facts_3d(items: &[Item3], total_item_volume: Real) -> PackingDimensionFacts3 {
    let mut max_item_x = None::<Real>;
    let mut max_item_y = None::<Real>;
    let mut max_item_z = None::<Real>;
    let mut max_item_x_unknown = false;
    let mut max_item_y_unknown = false;
    let mut max_item_z_unknown = false;
    let mut exact_comparisons = 0_usize;
    let mut unknown_max_comparisons = 0_usize;

    for item in items {
        update_max(
            &mut max_item_x,
            &item.size.x,
            &mut max_item_x_unknown,
            &mut exact_comparisons,
            &mut unknown_max_comparisons,
        );
        update_max(
            &mut max_item_y,
            &item.size.y,
            &mut max_item_y_unknown,
            &mut exact_comparisons,
            &mut unknown_max_comparisons,
        );
        update_max(
            &mut max_item_z,
            &item.size.z,
            &mut max_item_z_unknown,
            &mut exact_comparisons,
            &mut unknown_max_comparisons,
        );
    }

    PackingDimensionFacts3 {
        item_count: items.len(),
        total_item_volume,
        max_item_x,
        max_item_y,
        max_item_z,
        exact_comparisons,
        unknown_max_comparisons,
    }
}

/// Track one maximum until an undecided ordering makes it unavailable for the rest of the scan.
fn update_max(
    current: &mut Option<Real>,
    candidate: &Real,
    uncertain: &mut bool,
    exact_comparisons: &mut usize,
    unknown_max_comparisons: &mut usize,
) {
    if *uncertain {
        return;
    }
    let Some(existing) = current.as_ref() else {
        *current = Some(candidate.clone());
        return;
    };
    match compare_real(
        candidate,
        existing,
        exact_comparisons,
        unknown_max_comparisons,
    ) {
        Some(Ordering::Greater) => *current = Some(candidate.clone()),
        Some(Ordering::Less | Ordering::Equal) => {}
        None => {
            *current = None;
            *uncertain = true;
        }
    }
}

/// Report integer, dyadic and shared-denominator schedules from the scalar inventory.
fn grid_summary_3d(scalar_facts: RealExactSetFacts) -> PackingGridFacts3 {
    let integer_grid = scalar_facts.has_integer_grid_schedule();
    let dyadic_schedule = scalar_facts.has_dyadic_schedule();
    let shared_denominator_schedule = scalar_facts.has_shared_denominator_schedule();
    let mut facts = Vec::new();
    if integer_grid {
        facts.push("all dimension scalars are exact rational integers".into());
    } else if dyadic_schedule {
        facts.push("all dimension scalars support a dyadic exact schedule".into());
    } else if shared_denominator_schedule {
        facts.push("all dimension scalars share one exact rational denominator".into());
    } else if scalar_facts.all_exact_rational {
        facts.push("dimension scalars are exact rationals with mixed denominators".into());
    } else {
        facts.push("a rational representation is unavailable for at least one dimension".into());
    }

    PackingGridFacts3 {
        scalar_facts,
        integer_grid,
        dyadic_schedule,
        shared_denominator_schedule,
        facts,
    }
}
