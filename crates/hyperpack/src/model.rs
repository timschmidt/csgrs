//! Packing models, placements, and proposal reports.

use std::collections::BTreeMap;

use hyperreal::Real;

use crate::{PackError, PackResult};

/// Stable item id.
#[derive(Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct ItemId(
    /// Nonempty source text used verbatim for ordering and inventory lookup.
    String,
);

/// Axis-aligned exact box dimensions.
#[derive(Clone, Debug, PartialEq)]
pub struct AxisBox3 {
    /// Width along x.
    pub x: Real,
    /// Depth along y.
    pub y: Real,
    /// Height along z.
    pub z: Real,
}

/// Packable item.
#[derive(Clone, Debug, PartialEq)]
pub struct Item3 {
    /// Item id.
    pub id: ItemId,
    /// Exact axis-aligned dimensions.
    pub size: AxisBox3,
}

/// Fixed-orientation container with its lower corner at the coordinate origin.
#[derive(Clone, Debug, PartialEq)]
pub struct Bin3 {
    /// Bin size.
    pub size: AxisBox3,
}

/// Coordinate frame/provenance for a container.
#[derive(Clone, Debug, PartialEq)]
pub struct ContainerFrame3 {
    /// Frame name.
    pub name: String,
    /// Exact grid or unit statement.
    pub unit: String,
}

/// Item placement at the lower-left-bottom origin.
#[derive(Clone, Debug, PartialEq)]
pub struct Placement3 {
    /// Placed item id.
    pub item: ItemId,
    /// x origin.
    pub x: Real,
    /// y origin.
    pub y: Real,
    /// z origin.
    pub z: Real,
}

impl Placement3 {
    /// Borrow the lower corner in x, y, z order for containment and pair replay.
    pub(crate) fn coordinates(&self) -> [&Real; 3] {
        [&self.x, &self.y, &self.z]
    }
}

/// Heuristic family that proposed a packing.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum HeuristicFamily {
    /// 2D shelf proposal.
    Shelf2,
    /// 2D skyline proposal.
    Skyline2,
    /// 2D MaxRects proposal.
    MaxRects2,
    /// 2D guillotine proposal.
    Guillotine2,
    /// 3D extreme-point proposal.
    ExtremePoint3,
    /// 3D maximal-space proposal.
    MaximalSpace3,
    /// 3D deepest-bottom-left-fill proposal.
    Dblf3,
    /// 3D layer proposal.
    Layer3,
    /// 3D LAFF proposal.
    Laff3,
}

/// Retained free-space summary after proposal or replay.
#[derive(Clone, Debug, PartialEq)]
pub struct FreeSpaceReport3 {
    /// Free boxes retained by a heuristic or exact replay.
    pub boxes: Vec<AxisBox3>,
    /// Producer’s claim about coverage of free space by the retained box dimensions.
    pub exact: bool,
}

/// Lower-bound or optimality-gap evidence.
#[derive(Clone, Debug, PartialEq)]
pub struct LowerBoundReport {
    /// Exact lower bound on used bins or objective value.
    pub lower_bound: Real,
    /// Optional exact incumbent objective.
    pub incumbent: Option<Real>,
    /// Human-readable method label.
    pub method: String,
}

/// Proposed placements, producer metadata and optional bound evidence.
/// Use [`crate::verify_packing_3d`] for the separate feasibility decision.
#[derive(Clone, Debug, PartialEq)]
pub struct PackingReport3 {
    /// Proposal heuristic family.
    pub heuristic: HeuristicFamily,
    /// Deterministic multistart seed.
    pub seed: u64,
    /// Placements proposed by the heuristic.
    pub placements: Vec<Placement3>,
    /// Free-space evidence.
    pub free_space: FreeSpaceReport3,
    /// Lower-bound evidence.
    pub lower_bound: Option<LowerBoundReport>,
}

impl ItemId {
    /// Preserve the supplied text verbatim, returning [`PackError::EmptyIdentifier`] for an empty string.
    pub fn new(value: impl Into<String>) -> PackResult<Self> {
        let value = value.into();
        if value.is_empty() {
            return Err(PackError::EmptyIdentifier);
        }
        Ok(Self(value))
    }

    /// Returns the id text.
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl AxisBox3 {
    /// Require three certified strictly positive extents, returning
    /// [`PackError::NonPositiveDimension`] for a proved violation or [`PackError::UndecidedSign`] when strict classification stops.
    pub fn new(x: Real, y: Real, z: Real) -> PackResult<Self> {
        let size = Self { x, y, z };
        size.validate()?;
        Ok(size)
    }

    /// Check each public extent before using positive lengths in a proof.
    pub(crate) fn validate(&self) -> PackResult<()> {
        for value in [&self.x, &self.y, &self.z] {
            crate::predicate::require_positive(value)?;
        }
        Ok(())
    }

    /// Multiply the current three extents in exact scalar arithmetic.
    pub fn volume(&self) -> Real {
        &self.x * &self.y * &self.z
    }
}

impl Bin3 {
    /// Index a quantity-one inventory and certify positive box and container extents.
    pub(crate) fn validated_items<'a>(
        &self,
        items: &'a [Item3],
    ) -> PackResult<BTreeMap<ItemId, &'a Item3>> {
        let map = unique_item_map(items, |item| item.id.clone())?;
        self.size.validate()?;
        for item in items {
            item.size.validate()?;
        }
        Ok(map)
    }
}

/// Index borrowed inventory by source identity, returning a typed error on duplicate keys.
#[inline]
pub(crate) fn unique_item_map<T, F>(items: &[T], mut item_id: F) -> PackResult<BTreeMap<ItemId, &T>>
where
    F: FnMut(&T) -> ItemId,
{
    let item_map = items
        .iter()
        .map(|item| (item_id(item), item))
        .collect::<BTreeMap<_, _>>();
    if item_map.len() != items.len() {
        return Err(PackError::DuplicateItem);
    }
    Ok(item_map)
}

/// Resolve every placement in order before a geometric early exit can withhold an unknown-id error.
pub(crate) fn placement_items<'a, 'i, T>(
    items: &BTreeMap<ItemId, &'a T>,
    ids: impl Iterator<Item = &'i ItemId>,
) -> PackResult<Vec<&'a T>> {
    ids.map(|id| items.get(id).copied().ok_or(PackError::MissingItem))
        .collect()
}
