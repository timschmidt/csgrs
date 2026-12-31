//! Hierarchical exact broad-phase bounds queries.
//!
//! Tree partitions schedule traversal. Only certified extrema support
//! subtree rejection. A terminal tie can leave a vertex outside the
//! selected interval, so qualified trees replay individual projections.
//! Final overlap tests follow the caller’s policy. A positive box test
//! alone does not establish intersection of the polygons.

mod extent;
use extent::Extent;
pub(crate) mod point;
/// Query an immutable point snapshot by source index. Changed coordinates require a fresh scan.
pub use point::ExactPointBvh;

use crate::Point3;
use crate::context::{DecisionContext, MeshCertainty, MeshContext, MeshOutcome};
use crate::error::{HypermeshError, HypermeshResult, reserve_more, reserved};
use crate::geometry::{axis_ref, validate_bounds_order};
use crate::polygon::{ApproxBounds, ApproxBoundsRef, ConvexPolygon};
use crate::predicate::compare_real_decision;

/// Maximum number of primitives visited together before a median split.
const LEAF_SIZE: usize = 8;

/// Outward binary32 bounds used only to certify broad-phase rejection.
///
/// An unavailable filter is encoded by an empty interval so the carrier stays
/// compact and has stable equality. Overlapping filters never establish an
/// exact intersection; they only decline to the ordinary exact predicate.
#[derive(Clone, Copy, Debug, PartialEq)]
struct CertifiedAabbFilter {
    /// Lower enclosure endpoints. The default x interval is empty.
    min: [f32; 3],
    /// Upper enclosure endpoints, rounded toward positive infinity.
    max: [f32; 3],
}

impl Default for CertifiedAabbFilter {
    /// Mark the filter unavailable with inverted infinite endpoints.
    fn default() -> Self {
        Self {
            min: [f32::INFINITY; 3],
            max: [f32::NEG_INFINITY; 3],
        }
    }
}

impl CertifiedAabbFilter {
    /// Build an outward rejection filter from the six selected coordinates.
    fn from_bounds(bounds: &ApproxBounds) -> Self {
        Self::from_bounds_ref(bounds.borrowed())
    }

    /// Decline unrepresentable or subnormal-scale endpoints and enclose all other axes.
    fn from_bounds_ref(bounds: ApproxBoundsRef<'_>) -> Self {
        let mut filter = Self::default();
        for axis in 0..3 {
            let Some(minimum) = certified_coordinate_enclosure(bounds.min[axis]) else {
                return Self::default();
            };
            let Some(maximum) = certified_coordinate_enclosure(bounds.max[axis]) else {
                return Self::default();
            };
            // A nonzero binary64 endpoint below the normal binary32 range
            // collapses into only a handful of subnormal scheduling buckets.
            // At that scale the compact filter is still conservative, but it
            // can admit far more work than the borrowed exact AABB predicate.
            // Mark the whole filter unavailable so overlap follows that exact
            // route instead. Exact zero remains fully representable.
            let minimum = minimum[0];
            let maximum = maximum[1];
            if (minimum != 0.0 && minimum.abs() < f64::from(f32::MIN_POSITIVE))
                || (maximum != 0.0 && maximum.abs() < f64::from(f32::MIN_POSITIVE))
            {
                return Self::default();
            }
            filter.min[axis] = outward_f32_lower(minimum);
            filter.max[axis] = outward_f32_upper(maximum);
        }
        filter
    }

    /// Bound one axis using the two primitives that supply its extrema.
    fn from_axis_filters(minimum: Self, maximum: Self, axis: usize) -> Self {
        if !minimum.is_available() || !maximum.is_available() {
            return Self::default();
        }
        let mut filter = Self {
            min: [f32::NEG_INFINITY; 3],
            max: [f32::INFINITY; 3],
        };
        filter.min[axis] = minimum.min[axis];
        filter.max[axis] = maximum.max[axis];
        filter
    }

    /// Test the x-axis sentinel shared by all unavailable filters.
    fn is_available(self) -> bool {
        self.min[0] <= self.max[0]
    }

    /// Return true only if the enclosures separate along at least one axis.
    fn definitely_disjoint(self, other: Self) -> bool {
        matches!(self.may_overlap(other), Some(false))
    }

    /// Return possible contact or proved separation, or None if either filter is unavailable.
    fn may_overlap(self, other: Self) -> Option<bool> {
        (self.is_available() && other.is_available()).then(|| {
            !(0..3).any(|axis| self.max[axis] < other.min[axis] || other.max[axis] < self.min[axis])
        })
    }
}

/// Narrow a binary64 lower endpoint and correct an upward rounding by one ULP.
fn outward_f32_lower(value: f64) -> f32 {
    let narrowed = value as f32;
    if f64::from(narrowed) > value {
        narrowed.next_down()
    } else {
        narrowed
    }
}

/// Narrow a binary64 upper endpoint and correct a downward rounding by one ULP.
fn outward_f32_upper(value: f64) -> f32 {
    let narrowed = value as f32;
    if f64::from(narrowed) < value {
        narrowed.next_up()
    } else {
        narrowed
    }
}

/// Return an exact binary64 dyadic singleton or a rational enclosure when available.
fn certified_coordinate_enclosure(value: &crate::Real) -> Option<[f64; 2]> {
    if let Some(exact) = value.to_f64_exact_dyadic() {
        return Some([exact, exact]);
    }
    value.exact_rational_ref()?.to_f64_enclosure()
}

/// Convert a node, range or polygon index to u32 and name the operation on overflow.
fn compact_bvh_index(value: usize, operation: &'static str) -> HypermeshResult<u32> {
    u32::try_from(value).map_err(|_| HypermeshError::CapacityOverflow { operation })
}

/// Bounds for one polygon in a polygon set.
#[derive(Clone, Debug, PartialEq)]
pub struct PolygonBounds {
    /// Source polygon index in the slice used to build the structure.
    pub polygon_index: usize,
    /// Selected coordinate extrema, qualified by the hierarchy’s build receipt.
    pub bounds: ApproxBounds,
}

/// A contiguous range in the tree permutation and the extrema of that range.
#[derive(Clone, Debug, PartialEq)]
struct BvhNode {
    /// Coordinates selected as minima and maxima under the build policy.
    bounds: ApproxBounds,
    /// Outward binary32 enclosure of the selected box, when representable.
    certified_filter: CertifiedAabbFilter,
    /// Half-open indices into the tree permutation.
    range: std::ops::Range<usize>,
    /// Child node indices in traversal order, or a leaf.
    children: Option<[usize; 2]>,
}

/// Median-partitioned box hierarchy used by point and polygon queries.
#[derive(Clone, Debug, Default, PartialEq)]
struct BoundsBvh {
    /// Source indices grouped by the median partitions.
    order: Vec<usize>,
    /// Preorder storage with the root at index zero for nonempty input.
    nodes: Vec<BvhNode>,
    /// Polygon filters in source order. Point queries use the node bounds.
    primitive_filters: Vec<CertifiedAabbFilter>,
    /// Optional per-node polygon indices supplying the six extrema for compaction.
    primitive_extrema: Option<Vec<[u32; 6]>>,
}

/// Keep an admissible build receipt in the query. Terminal comparisons
/// can tie distinct coordinates, so only certified extrema permit pruning.
/// Strict replay decides the projections independently of the build.
fn can_prune(decisions: &DecisionContext, certainty: MeshCertainty) -> bool {
    decisions.consume_fact(certainty) && certainty == MeshCertainty::Certified
}

impl BoundsBvh {
    /// Reserve the median tree and its initial source-order permutation.
    /// Each split halves a range up to rounding. The complete tree at
    /// the maximum depth therefore covers every node and extremum row.
    fn storage(count: usize, retain_extrema: bool) -> HypermeshResult<Self> {
        let mut order = reserved(count, "hierarchy permutation")?;
        order.extend(0..count);
        let nodes = bvh_node_capacity(count);
        Ok(Self {
            order,
            nodes: reserved(nodes, "hierarchy nodes")?,
            primitive_filters: Vec::new(),
            primitive_extrema: retain_extrema
                .then(|| reserved(nodes, "polygon hierarchy extremum indices"))
                .transpose()?,
        })
    }

    /// Build the polygon tree with optional per-node source extremum indices.
    fn build(
        decisions: &DecisionContext,
        primitives: &[PolygonBounds],
        retain_primitive_extrema: bool,
    ) -> HypermeshResult<Self> {
        if primitives.is_empty() {
            return Ok(Self {
                primitive_extrema: retain_primitive_extrema.then(Vec::new),
                ..Self::default()
            });
        }
        let count = primitives.len();
        let mut primitive_filters = reserved(count, "polygon hierarchy primitive filters")?;
        primitive_filters.extend(
            primitives
                .iter()
                .map(|p| CertifiedAabbFilter::from_bounds(&p.bounds)),
        );
        let mut approximate_centers = reserved(count, "polygon hierarchy centers")?;
        approximate_centers.extend(
            primitives
                .iter()
                .map(|p| std::array::from_fn(|axis| approximate_center(&p.bounds, axis))),
        );
        let mut tree = Self::storage(count, retain_primitive_extrema)?;
        tree.build_node(
            decisions,
            primitives,
            &approximate_centers,
            0,
            primitives.len(),
        )?;
        tree.primitive_filters = primitive_filters;
        Ok(tree)
    }

    /// Converts coordinates to partition keys once and indexes the source points.
    fn build_points(decisions: &DecisionContext, points: &[Point3]) -> HypermeshResult<Self> {
        let mut approximate_points = reserved(points.len(), "point hierarchy partition keys")?;
        approximate_points.extend(
            points
                .iter()
                .map(|point| std::array::from_fn(|axis| approximate_coordinate(point, axis))),
        );
        Self::build_points_with_approximate(decisions, points, &approximate_points)
    }

    /// Requires a key triple per point. Empty input produces an empty tree.
    fn build_points_with_approximate(
        decisions: &DecisionContext,
        points: &[Point3],
        approximate_points: &[[f64; 3]],
    ) -> HypermeshResult<Self> {
        if points.len() != approximate_points.len() {
            return Err(HypermeshError::PointCountMismatch {
                expected: points.len(),
                actual: approximate_points.len(),
            });
        }
        if points.is_empty() {
            return Ok(Self::default());
        }
        let mut tree = Self::storage(points.len(), false)?;
        tree.build_point_node(decisions, points, approximate_points, 0, points.len())?;
        Ok(tree)
    }

    /// Materialize a polygon node and its split axis before descending. Keep
    /// full coordinate boxes off the chain of recursive partition frames.
    #[inline(never)]
    fn push_polygon_node(
        &mut self,
        decisions: &DecisionContext,
        primitives: &[PolygonBounds],
        start: usize,
        end: usize,
    ) -> HypermeshResult<(usize, Option<usize>)> {
        let (bounds, extrema) = union_bounds(
            decisions,
            self.order[start..end]
                .iter()
                .map(|&index| (index, &primitives[index])),
            self.primitive_extrema.is_some(),
        )?;
        let children_axis = (end - start > LEAF_SIZE).then(|| longest_approximate_axis(&bounds));
        let node_index = self.nodes.len();
        self.nodes.push(BvhNode {
            certified_filter: CertifiedAabbFilter::from_bounds(&bounds),
            bounds,
            range: start..end,
            children: None,
        });
        if let Some(retained) = &mut self.primitive_extrema {
            retained.push(extrema.expect("requested primitive extrema are returned"));
        }
        Ok((node_index, children_axis))
    }

    /// Select union extrema for a nonempty permutation range and recursively median-split large nodes.
    fn build_node(
        &mut self,
        decisions: &DecisionContext,
        primitives: &[PolygonBounds],
        approximate_centers: &[[f64; 3]],
        start: usize,
        end: usize,
    ) -> HypermeshResult<usize> {
        let (node_index, children_axis) =
            self.push_polygon_node(decisions, primitives, start, end)?;
        let Some(axis) = children_axis else {
            return Ok(node_index);
        };

        let middle = start + (end - start) / 2;
        self.order[start..end].select_nth_unstable_by(middle - start, |&left, &right| {
            approximate_centers[left][axis]
                .total_cmp(&approximate_centers[right][axis])
                .then_with(|| left.cmp(&right))
        });
        let left = self.build_node(decisions, primitives, approximate_centers, start, middle)?;
        let right = self.build_node(decisions, primitives, approximate_centers, middle, end)?;
        self.nodes[node_index].children = Some([left, right]);
        Ok(node_index)
    }

    /// Computes policy-selected bounds before median partitioning a nonempty range.
    fn build_point_node(
        &mut self,
        decisions: &DecisionContext,
        points: &[Point3],
        approximate_points: &[[f64; 3]],
        start: usize,
        end: usize,
    ) -> HypermeshResult<usize> {
        let bounds = bounds_for_ordered_points(decisions, points, &self.order[start..end])?;
        let children_axis = (end - start > LEAF_SIZE).then(|| longest_approximate_axis(&bounds));
        let node_index = self.nodes.len();
        self.nodes.push(BvhNode {
            certified_filter: CertifiedAabbFilter::from_bounds(&bounds),
            bounds,
            range: start..end,
            children: None,
        });
        let Some(axis) = children_axis else {
            return Ok(node_index);
        };

        let middle = start + (end - start) / 2;
        self.order[start..end].select_nth_unstable_by(middle - start, |&left, &right| {
            approximate_points[left][axis]
                .total_cmp(&approximate_points[right][axis])
                .then_with(|| left.cmp(&right))
        });
        let left = self.build_point_node(decisions, points, approximate_points, start, middle)?;
        let right = self.build_point_node(decisions, points, approximate_points, middle, end)?;
        self.nodes[node_index].children = Some([left, right]);
        Ok(node_index)
    }

    /// Collect complete source-order matches for one query or pair row.
    /// A refused stack or result buffer never publishes a partial row.
    fn query(
        &self,
        decisions: &DecisionContext,
        query_bounds: &ApproxBounds,
        query_filter: CertifiedAabbFilter,
        primitives: &[PolygonBounds],
    ) -> HypermeshResult<Vec<usize>> {
        let mut matches = Vec::new();
        self.query_leaf_candidates(decisions, query_bounds, query_filter, |item_index| {
            let primitive = &primitives[item_index];
            let primitive_filter = self.primitive_filters.get(item_index).ok_or(
                HypermeshError::SurfaceArrangementFailed {
                    reason: "exact hierarchy primitive has no certified filter",
                },
            )?;
            if !primitive_filter.definitely_disjoint(query_filter)
                && bounds_overlap_decision(decisions, &primitive.bounds, query_bounds)?
            {
                reserve_more(&mut matches, 1, "polygon hierarchy matches")?;
                matches.push(primitive.polygon_index);
            }
            Ok(())
        })?;
        matches.sort_unstable();
        Ok(matches)
    }

    /// Traverse surviving nodes left first and offer every primitive in each candidate leaf.
    fn query_leaf_candidates<F>(
        &self,
        decisions: &DecisionContext,
        query_bounds: &ApproxBounds,
        query_filter: CertifiedAabbFilter,
        mut callback: F,
    ) -> HypermeshResult<()>
    where
        F: FnMut(usize) -> HypermeshResult<()>,
    {
        if self.nodes.is_empty() {
            return Ok(());
        }
        let mut stack = reserved(1, "polygon hierarchy query stack")?;
        stack.push(0);
        while let Some(node_index) = stack.pop() {
            let node = &self.nodes[node_index];
            match node.certified_filter.may_overlap(query_filter) {
                Some(false) => continue,
                Some(true) => {}
                None if !visit_node(bounds_overlap_decision(
                    decisions,
                    &node.bounds,
                    query_bounds,
                ))? =>
                {
                    continue;
                }
                None => {}
            }
            if let Some([left, right]) = node.children {
                reserve_more(&mut stack, 2, "polygon hierarchy query stack")?;
                stack.push(right);
                stack.push(left);
            } else {
                for &item_index in &self.order[node.range.clone()] {
                    callback(item_index)?;
                }
            }
        }
        Ok(())
    }
}

/// A node overlap test only decides whether to descend. Unresolved
/// aggregate bounds can still contain individually separable primitives.
/// Keep all other failures and require actual hits to pass the leaf test.
fn visit_node(overlap: HypermeshResult<bool>) -> HypermeshResult<bool> {
    match overlap {
        Err(HypermeshError::PredicateUndecided { .. }) => Ok(true),
        result => result,
    }
}

/// Reserve for a complete binary tree covering the upper power-of-two leaf count.
fn bvh_node_capacity(item_count: usize) -> usize {
    item_count
        .div_ceil(LEAF_SIZE)
        .next_power_of_two()
        .saturating_mul(2)
        .saturating_sub(1)
}

/// Polygon box hierarchy carrying the certainty of its extremum selections.
/// Queries on a qualified hierarchy scan primitive extents under either
/// policy. A certified primitive supplies its box directly. A qualified
/// primitive supplies vertex witnesses for each projection instead.
/// The approximate policy keeps a consumed build qualification. Strict
/// queries can independently prove overlap or return a predicate error.
#[derive(Clone, Debug, PartialEq)]
pub struct ExactBvh {
    /// Source-order boxes selected under the construction policy.
    primitives: Vec<PolygonBounds>,
    /// Median partitions and union boxes for pruning.
    tree: BoundsBvh,
    /// Aggregate receipt for the primitive and node extrema.
    certainty: MeshCertainty,
    /// Source snapshots only for primitive boxes that consumed a terminal.
    qualified_sources: Vec<(usize, ConvexPolygon)>,
}

impl Default for ExactBvh {
    /// An empty hierarchy requires no ordering evidence.
    fn default() -> Self {
        Self {
            primitives: Vec::new(),
            tree: BoundsBvh::default(),
            certainty: MeshCertainty::Certified,
            qualified_sources: Vec::new(),
        }
    }
}

#[derive(Clone, Copy)]
/// Preorder node encoded by a permutation range and one child offset.
struct CompactBvhNode {
    /// Half-open range of face indices in the compact order array.
    range: [u32; 2],
    /// Right child offset, or zero for a leaf. The left child follows its parent.
    right_child: u32,
}

/// Source-relative query tree retaining face selectors and separately materialized boxes.
pub(crate) struct ExactBvhQueryHierarchy<'a> {
    /// Borrow fixes the lifetime and identity of all source-relative indices.
    polygons: &'a [ConvexPolygon],
    /// Weakest primitive or node extremum used for this hierarchy.
    certainty: MeshCertainty,
    /// Source polygon indices grouped by tree partition.
    order: Box<[u32]>,
    /// Preorder tree addressed by the compact child offsets.
    nodes: Box<[CompactBvhNode]>,
    /// Six source polygon indices per node, minima followed by maxima.
    extrema: Box<[[u32; 6]]>,
    /// Outward coordinate filters in source polygon order.
    primitive_filters: Box<[CertifiedAabbFilter]>,
    /// Sorted exceptions for polygons whose selected boxes require separate storage.
    missing_bounds: Box<[(u32, ApproxBounds)]>,
}

/// Full hierarchy and immutable source slice held together until compaction.
pub(crate) struct PreparedPolygonHierarchy<'a> {
    /// Polygon order used by every extremum index.
    polygons: &'a [ConvexPolygon],
    /// Full bounds used by the initial pairwise intersection pass.
    pub(crate) hierarchy: ExactBvh,
}

impl<'a> PreparedPolygonHierarchy<'a> {
    /// Release the full tree and bind the compact indices to the same slice.
    pub(crate) fn compact(self) -> HypermeshResult<ExactBvhQueryHierarchy<'a>> {
        self.hierarchy.into_query_hierarchy(self.polygons)
    }
}

impl ExactBvh {
    /// Indexes the coordinate boxes of the supplied polygons in source order.
    /// Empty slices succeed. A polygon with no vertices has no box. Required
    /// vertex reconstruction, ordering or checked table reservation failures
    /// propagate. Nested source clones and scalar operations can still allocate
    /// outside the checked tables.
    pub fn build(
        context: &MeshContext,
        polygons: &[ConvexPolygon],
    ) -> HypermeshResult<MeshOutcome<Self>> {
        let decisions = DecisionContext::new(context);
        let tree = Self::build_decision(&decisions, polygons)?;
        Ok(decisions.finish(tree))
    }

    /// Build under an enclosing operation and propagate any consumed build qualification.
    pub(crate) fn build_decision(
        decisions: &DecisionContext,
        polygons: &[ConvexPolygon],
    ) -> HypermeshResult<Self> {
        Self::build_decision_with_extrema(decisions, polygons, false)
    }

    /// Retain node extremum provenance and borrow the input for later compaction.
    pub(crate) fn build_for_query_hierarchy_decision<'a>(
        decisions: &DecisionContext,
        polygons: &'a [ConvexPolygon],
    ) -> HypermeshResult<PreparedPolygonHierarchy<'a>> {
        let hierarchy = Self::build_decision_with_extrema(decisions, polygons, true)?;
        Ok(PreparedPolygonHierarchy {
            polygons,
            hierarchy,
        })
    }

    /// Isolate each primitive’s receipt to retain source geometry only for qualified boxes.
    fn build_decision_with_extrema(
        decisions: &DecisionContext,
        polygons: &[ConvexPolygon],
        retain_primitive_extrema: bool,
    ) -> HypermeshResult<Self> {
        let mut primitives = reserved(polygons.len(), "polygon hierarchy primitive boxes")?;
        let mut qualified_sources = Vec::new();
        let built = decisions.with_local_receipt(|| {
            for (polygon_index, polygon) in polygons.iter().enumerate() {
                let bounds = polygon_bounds(decisions, polygon)?;
                if bounds.certainty == MeshCertainty::Approximate512Consumed {
                    reserve_more(
                        &mut qualified_sources,
                        1,
                        "polygon hierarchy qualified sources",
                    )?;
                    qualified_sources.push((polygon_index, polygon.clone()));
                }
                primitives.push(PolygonBounds {
                    polygon_index,
                    bounds: bounds.value,
                });
            }
            BoundsBvh::build(decisions, &primitives, retain_primitive_extrema)
        })?;
        Ok(Self {
            primitives,
            tree: built.value,
            certainty: built.certainty,
            qualified_sources,
        })
    }

    /// Convert full nodes to checked compact offsets, retaining exceptional boxes in face order.
    fn into_query_hierarchy(
        mut self,
        polygons: &[ConvexPolygon],
    ) -> HypermeshResult<ExactBvhQueryHierarchy<'_>> {
        let mut extrema =
            self.tree
                .primitive_extrema
                .take()
                .ok_or(HypermeshError::SurfaceArrangementFailed {
                    reason: "exact source hierarchy retained no primitive extrema",
                })?;
        if extrema.len() != self.tree.nodes.len() {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "exact source hierarchy extrema and node counts differ",
            });
        }
        for node in &mut extrema {
            for source in node {
                let primitive = self.primitives.get(*source as usize).ok_or(
                    HypermeshError::SurfaceArrangementFailed {
                        reason: "compact source hierarchy references an absent primitive",
                    },
                )?;
                *source = compact_bvh_index(
                    primitive.polygon_index,
                    "compact source hierarchy polygon IDs",
                )?;
            }
        }
        let mut order = reserved(self.tree.order.len(), "compact source hierarchy face order")?;
        for item_index in self.tree.order {
            let polygon = self
                .primitives
                .get(item_index)
                .ok_or(HypermeshError::SurfaceArrangementFailed {
                    reason: "compact source hierarchy references an absent primitive",
                })?
                .polygon_index;
            order.push(compact_bvh_index(
                polygon,
                "compact source hierarchy polygon IDs",
            )?);
        }
        let mut nodes = reserved(self.tree.nodes.len(), "compact source hierarchy nodes")?;
        for (index, node) in self.tree.nodes.into_iter().enumerate() {
            let right_child = match node.children {
                Some([left, right]) => {
                    if left != index.saturating_add(1) {
                        return Err(HypermeshError::SurfaceArrangementFailed {
                            reason: "exact source hierarchy is not in preorder",
                        });
                    }
                    compact_bvh_index(right, "compact source hierarchy node IDs")?
                }
                None => 0,
            };
            nodes.push(CompactBvhNode {
                range: [
                    compact_bvh_index(node.range.start, "compact source hierarchy leaf offsets")?,
                    compact_bvh_index(node.range.end, "compact source hierarchy leaf offsets")?,
                ],
                right_child,
            });
        }
        let mut missing_bounds = Vec::new();
        for primitive in self.primitives {
            let polygon = polygons.get(primitive.polygon_index).ok_or(
                HypermeshError::SurfaceArrangementFailed {
                    reason: "compact source hierarchy references an absent polygon",
                },
            )?;
            let keep_box = match polygon.bounds_certainty() {
                Some(MeshCertainty::Certified) => false,
                Some(MeshCertainty::Approximate512Consumed) => {
                    polygon.retained_bounds() != Some(primitive.bounds.borrowed())
                }
                None => true,
            };
            if keep_box {
                reserve_more(
                    &mut missing_bounds,
                    1,
                    "compact source hierarchy sparse bounds",
                )?;
                missing_bounds.push((
                    compact_bvh_index(
                        primitive.polygon_index,
                        "compact source hierarchy polygon IDs",
                    )?,
                    primitive.bounds,
                ));
            }
        }
        if self.tree.primitive_filters.len() != polygons.len() {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "compact source hierarchy filter and polygon counts differ",
            });
        }
        Ok(ExactBvhQueryHierarchy {
            polygons,
            certainty: self.certainty,
            order: order.into_boxed_slice(),
            nodes: nodes.into_boxed_slice(),
            extrema: extrema.into_boxed_slice(),
            primitive_filters: self.tree.primitive_filters.into_boxed_slice(),
            missing_bounds: missing_bounds.into_boxed_slice(),
        })
    }

    /// Returns the number of indexed primitives.
    pub fn len(&self) -> usize {
        self.primitives.len()
    }

    /// Returns whether no primitives are indexed.
    pub fn is_empty(&self) -> bool {
        self.primitives.is_empty()
    }

    /// Weakest certainty used to select any primitive or node bound.
    pub const fn certainty(&self) -> MeshCertainty {
        self.certainty
    }

    /// Returns all primitive bounds in source order under the build receipt.
    /// Check [`Self::certainty`] before consuming them outside a hierarchy
    /// query. A terminal tie can exclude an actual extremum. Such a box
    /// cannot justify rejecting a polygon.
    pub fn primitives(&self) -> &[PolygonBounds] {
        &self.primitives
    }

    /// Returns the number of hierarchy nodes retained by the broad phase.
    pub fn node_count(&self) -> usize {
        self.tree.nodes.len()
    }

    /// Reports indices whose closed boxes overlap the ordered query bounds.
    /// Checks query endpoint order even for an empty tree.
    /// Hits arrive in source order after the whole query succeeds.
    /// Qualified extrema require a scan of all polygons. A terminal tie
    /// during the final test can qualify contact across an unresolved gap.
    pub fn query_bounds<F>(
        &self,
        context: &MeshContext,
        bounds: &ApproxBounds,
        callback: F,
    ) -> HypermeshResult<MeshOutcome<()>>
    where
        F: FnMut(usize),
    {
        let decisions = DecisionContext::new(context);
        validate_bounds_order(&decisions, [(&bounds.min, &bounds.max)])?;
        self.query_bounds_decision(&decisions, bounds, callback)?;
        Ok(decisions.finish(()))
    }

    /// Collect and sort matching indices before publishing any callbacks.
    pub(crate) fn query_bounds_decision<F>(
        &self,
        decisions: &DecisionContext,
        bounds: &ApproxBounds,
        mut callback: F,
    ) -> HypermeshResult<()>
    where
        F: FnMut(usize),
    {
        if !can_prune(decisions, self.certainty) {
            let query = Extent::Bounds(bounds.borrowed());
            let mut hits = Vec::new();
            for (i, primitive) in self.primitives.iter().enumerate() {
                if self
                    .primitive_extent(decisions, i)?
                    .overlaps(decisions, &query)?
                {
                    reserve_more(&mut hits, 1, "polygon hierarchy matches")?;
                    hits.push(primitive.polygon_index);
                }
            }
            for i in hits {
                callback(i);
            }
            return Ok(());
        }
        for index in self.tree.query(
            decisions,
            bounds,
            CertifiedAabbFilter::from_bounds(bounds),
            &self.primitives,
        )? {
            callback(index);
        }
        Ok(())
    }

    /// Reuse certified primitive boxes and re-evaluate only qualified sources.
    fn primitive_extent(
        &self,
        decisions: &DecisionContext,
        i: usize,
    ) -> HypermeshResult<Extent<'_>> {
        match self
            .qualified_sources
            .binary_search_by_key(&i, |(index, _)| *index)
        {
            Ok(j) => Extent::polygon(decisions, &self.qualified_sources[j].1),
            Err(_) => Ok(Extent::Bounds(self.primitives[i].bounds.borrowed())),
        }
    }

    /// Reports ordered index pairs whose closed primitive boxes overlap.
    /// Callbacks are ordered by left and then right index. Earlier left rows
    /// may have been emitted when a later row fails. A qualified left
    /// primitive or right hierarchy can require the Cartesian product.
    /// Left node extrema are unused and do not qualify the result.
    pub fn intersect_pairs<F>(
        &self,
        context: &MeshContext,
        other: &Self,
        callback: F,
    ) -> HypermeshResult<MeshOutcome<()>>
    where
        F: FnMut(usize, usize),
    {
        let decisions = DecisionContext::new(context);
        self.intersect_pairs_decision(&decisions, other, callback)?;
        Ok(decisions.finish(()))
    }

    /// Use left primitive boxes and the right tree according to their separate receipts.
    pub(crate) fn intersect_pairs_decision<F>(
        &self,
        decisions: &DecisionContext,
        other: &Self,
        mut callback: F,
    ) -> HypermeshResult<()>
    where
        F: FnMut(usize, usize),
    {
        if self.is_empty() || other.is_empty() {
            return Ok(());
        }
        // Only the right tree is traversed. The left contributes primitive boxes.
        let required = if self.qualified_sources.is_empty() {
            other.certainty
        } else {
            MeshCertainty::Approximate512Consumed
        };
        if !can_prune(decisions, required) {
            for (i, left) in self.primitives.iter().enumerate() {
                let extent = self.primitive_extent(decisions, i)?;
                let mut hits = Vec::new();
                for (j, right) in other.primitives.iter().enumerate() {
                    if extent.overlaps(decisions, &other.primitive_extent(decisions, j)?)? {
                        reserve_more(&mut hits, 1, "polygon hierarchy matches")?;
                        hits.push(right.polygon_index);
                    }
                }
                for j in hits {
                    callback(left.polygon_index, j);
                }
            }
            return Ok(());
        }
        for (primitive_index, primitive) in self.primitives.iter().enumerate() {
            let primitive_filter = self.tree.primitive_filters.get(primitive_index).ok_or(
                HypermeshError::SurfaceArrangementFailed {
                    reason: "exact hierarchy primitive has no certified filter",
                },
            )?;
            for right in other.tree.query(
                decisions,
                &primitive.bounds,
                *primitive_filter,
                &other.primitives,
            )? {
                callback(primitive.polygon_index, right);
            }
        }
        Ok(())
    }

    /// Calls `callback` once for each distinct conservative primitive pair in
    /// this hierarchy.
    ///
    /// On a certified tree a canonical node-pair traversal avoids querying the same hierarchy
    /// once per primitive and never visits both `(left, right)` and
    /// `(right, left)`. Certified outward filters may retain false-positive
    /// leaf pairs, which the consuming exact polygon predicate must classify;
    /// they can never omit an intersecting pair.
    #[cfg(test)]
    pub(crate) fn intersect_self_candidates_decision<F>(
        &self,
        decisions: &DecisionContext,
        callback: F,
    ) -> HypermeshResult<()>
    where
        F: FnMut(usize, usize),
    {
        self.intersect_self_candidates_excluding_decision(decisions, None, callback)
    }

    /// Calls `callback` once for each distinct conservative primitive pair in
    /// this hierarchy whose polygons do not share an exclusion group.
    ///
    /// `groups[polygon]` names the group of each source polygon, or
    /// [`NO_EXCLUSION_GROUP`]. A supplied map must cover exactly the input
    /// before any callbacks. A qualified tree rechecks projections in
    /// source order. On a certified tree, a node pair whose
    /// polygons all lie in one group is skipped before any bounds test. The
    /// traversal is otherwise the canonical node-pair traversal: certified
    /// outward filters may retain false-positive leaf pairs, which the
    /// consuming exact polygon predicate must classify, and no intersecting
    /// pair outside one group is omitted.
    pub(crate) fn intersect_self_candidates_excluding_decision<F>(
        &self,
        decisions: &DecisionContext,
        groups: Option<&[u32]>,
        mut callback: F,
    ) -> HypermeshResult<()>
    where
        F: FnMut(usize, usize),
    {
        if groups.is_some_and(|groups| groups.len() != self.len()) {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "exclusion groups and hierarchy primitives differ",
            });
        }
        if self.tree.nodes.is_empty() {
            return Ok(());
        }
        let group_of = |item: usize| -> HypermeshResult<u32> {
            let Some(groups) = groups else {
                return Ok(NO_EXCLUSION_GROUP);
            };
            let primitive =
                self.primitives
                    .get(item)
                    .ok_or(HypermeshError::SurfaceArrangementFailed {
                        reason: "exact self-intersection hierarchy references an absent primitive",
                    })?;
            groups.get(primitive.polygon_index).copied().ok_or(
                HypermeshError::SurfaceArrangementFailed {
                    reason: "exclusion groups and hierarchy primitives differ",
                },
            )
        };
        if !can_prune(decisions, self.certainty) {
            for i in 0..self.len() {
                let group = group_of(i)?;
                let left = self.primitive_extent(decisions, i)?;
                for j in i + 1..self.len() {
                    if group != NO_EXCLUSION_GROUP && group == group_of(j)? {
                        continue;
                    }
                    if left.overlaps(decisions, &self.primitive_extent(decisions, j)?)? {
                        callback(
                            self.primitives[i].polygon_index,
                            self.primitives[j].polygon_index,
                        );
                    }
                }
            }
            return Ok(());
        }
        let node_groups = match groups {
            Some(_) => Some(self.uniform_node_groups(&group_of)?),
            None => None,
        };

        let mut pending = reserved(1, "polygon hierarchy pair stack")?;
        pending.push((0_usize, 0_usize));
        while let Some((left_index, right_index)) = pending.pop() {
            let left = self.tree.nodes.get(left_index).ok_or(
                HypermeshError::SurfaceArrangementFailed {
                    reason: "exact self-intersection hierarchy reached an absent node",
                },
            )?;
            let right = self.tree.nodes.get(right_index).ok_or(
                HypermeshError::SurfaceArrangementFailed {
                    reason: "exact self-intersection hierarchy reached an absent node",
                },
            )?;
            if let Some(node_groups) = &node_groups {
                let group = node_groups[left_index];
                if group != NO_EXCLUSION_GROUP && group == node_groups[right_index] {
                    continue;
                }
            }
            if left_index != right_index {
                match left.certified_filter.may_overlap(right.certified_filter) {
                    Some(false) => continue,
                    Some(true) => {}
                    None if !visit_node(bounds_overlap_decision(
                        decisions,
                        &left.bounds,
                        &right.bounds,
                    ))? =>
                    {
                        continue;
                    }
                    None => {}
                }
            }

            match (left.children, right.children) {
                (Some([left_first, left_second]), Some([right_first, right_second]))
                    if left_index == right_index =>
                {
                    reserve_more(&mut pending, 3, "polygon hierarchy pair stack")?;
                    pending.push((left_second, right_second));
                    pending.push((left_first, right_second));
                    pending.push((left_first, right_first));
                }
                (Some([left_first, left_second]), Some([right_first, right_second])) => {
                    reserve_more(&mut pending, 4, "polygon hierarchy pair stack")?;
                    pending.push((left_second, right_second));
                    pending.push((left_second, right_first));
                    pending.push((left_first, right_second));
                    pending.push((left_first, right_first));
                }
                (Some([left_first, left_second]), None) => {
                    reserve_more(&mut pending, 2, "polygon hierarchy pair stack")?;
                    pending.push((left_second, right_index));
                    pending.push((left_first, right_index));
                }
                (None, Some([right_first, right_second])) => {
                    reserve_more(&mut pending, 2, "polygon hierarchy pair stack")?;
                    pending.push((left_index, right_second));
                    pending.push((left_index, right_first));
                }
                (None, None) => {
                    let left_items = self.tree.order.get(left.range.clone()).ok_or(
                        HypermeshError::SurfaceArrangementFailed {
                            reason: "exact self-intersection hierarchy has an invalid leaf range",
                        },
                    )?;
                    let right_items = self.tree.order.get(right.range.clone()).ok_or(
                        HypermeshError::SurfaceArrangementFailed {
                            reason: "exact self-intersection hierarchy has an invalid leaf range",
                        },
                    )?;
                    for (left_position, &left_item) in left_items.iter().enumerate() {
                        let right_items = if left_index == right_index {
                            &right_items[left_position + 1..]
                        } else {
                            right_items
                        };
                        for &right_item in right_items {
                            let group = group_of(left_item)?;
                            if group != NO_EXCLUSION_GROUP && group == group_of(right_item)? {
                                continue;
                            }
                            let left_primitive = self.primitives.get(left_item).ok_or(
                                HypermeshError::SurfaceArrangementFailed {
                                    reason: "exact self-intersection hierarchy references an absent primitive",
                                },
                            )?;
                            let right_primitive = self.primitives.get(right_item).ok_or(
                                HypermeshError::SurfaceArrangementFailed {
                                    reason: "exact self-intersection hierarchy references an absent primitive",
                                },
                            )?;
                            let left_filter = self.tree.primitive_filters.get(left_item).ok_or(
                                HypermeshError::SurfaceArrangementFailed {
                                    reason: "exact hierarchy primitive has no certified filter",
                                },
                            )?;
                            let right_filter = self.tree.primitive_filters.get(right_item).ok_or(
                                HypermeshError::SurfaceArrangementFailed {
                                    reason: "exact hierarchy primitive has no certified filter",
                                },
                            )?;
                            match left_filter.may_overlap(*right_filter) {
                                Some(false) => continue,
                                Some(true) => {}
                                None if !bounds_overlap_decision(
                                    decisions,
                                    &left_primitive.bounds,
                                    &right_primitive.bounds,
                                )? =>
                                {
                                    continue;
                                }
                                None => {}
                            }
                            let first = left_primitive
                                .polygon_index
                                .min(right_primitive.polygon_index);
                            let second = left_primitive
                                .polygon_index
                                .max(right_primitive.polygon_index);
                            if first != second {
                                callback(first, second);
                            }
                        }
                    }
                }
            }
        }
        Ok(())
    }

    /// For each node, the exclusion group shared by all its polygons, or
    /// [`NO_EXCLUSION_GROUP`]. Children follow their parent in node order.
    fn uniform_node_groups(
        &self,
        group_of: &impl Fn(usize) -> HypermeshResult<u32>,
    ) -> HypermeshResult<Vec<u32>> {
        let mut node_groups =
            reserved(self.tree.nodes.len(), "polygon hierarchy exclusion groups")?;
        node_groups.resize(self.tree.nodes.len(), NO_EXCLUSION_GROUP);
        for (index, node) in self.tree.nodes.iter().enumerate().rev() {
            node_groups[index] = match node.children {
                Some([first, second]) => {
                    let [first, second] = [first, second].map(|child| {
                        node_groups
                            .get(child)
                            .copied()
                            .filter(|_| child > index)
                            .ok_or(HypermeshError::SurfaceArrangementFailed {
                                reason: "exact self-intersection hierarchy reached an absent node",
                            })
                    });
                    let [first, second] = [first?, second?];
                    if first == second {
                        first
                    } else {
                        NO_EXCLUSION_GROUP
                    }
                }
                None => {
                    let items = self.tree.order.get(node.range.clone()).ok_or(
                        HypermeshError::SurfaceArrangementFailed {
                            reason: "exact self-intersection hierarchy has an invalid leaf range",
                        },
                    )?;
                    let mut uniform = None;
                    for &item in items {
                        let group = group_of(item)?;
                        match uniform {
                            None => uniform = Some(group),
                            Some(existing) if existing == group => {}
                            Some(_) => {
                                uniform = Some(NO_EXCLUSION_GROUP);
                                break;
                            }
                        }
                    }
                    uniform.unwrap_or(NO_EXCLUSION_GROUP)
                }
            };
        }
        Ok(node_groups)
    }
}

/// Marks a polygon outside every exclusion group.
pub(crate) const NO_EXCLUSION_GROUP: u32 = u32::MAX;

impl ExactBvhQueryHierarchy<'_> {
    /// Validate source identity before pruning and return the matching compact face IDs
    /// in source order. The winding ray consumes this table directly. Recheck primitive
    /// extents when construction consumed a terminal. A failed decision, malformed node
    /// or refused traversal or hit buffer returns no partial list.
    pub(crate) fn query_bounds_decision(
        &self,
        decisions: &DecisionContext,
        polygons: &[ConvexPolygon],
        bounds: &ApproxBounds,
    ) -> HypermeshResult<Vec<u32>> {
        if !std::ptr::eq(self.polygons, polygons) {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "compact source hierarchy requires its original polygon slice",
            });
        }
        if self.nodes.is_empty() {
            return Ok(Vec::new());
        }
        if !can_prune(decisions, self.certainty) {
            let query = Extent::Bounds(bounds.borrowed());
            let mut hits = Vec::new();
            for (i, polygon) in polygons.iter().enumerate() {
                let extent = match (polygon.bounds_certainty(), polygon.retained_bounds()) {
                    (Some(MeshCertainty::Certified), Some(bounds)) => Extent::Bounds(bounds),
                    _ => Extent::polygon(decisions, polygon)?,
                };
                if extent.overlaps(decisions, &query)? {
                    reserve_more(&mut hits, 1, "compact source query matches")?;
                    hits.push(compact_bvh_index(i, "compact source query face IDs")?);
                }
            }
            return Ok(hits);
        }
        let query_filter = CertifiedAabbFilter::from_bounds(bounds);
        let mut matches = Vec::new();
        let mut stack = reserved(1, "compact source query stack")?;
        stack.push(0_usize);
        while let Some(node_index) = stack.pop() {
            let node =
                self.nodes
                    .get(node_index)
                    .ok_or(HypermeshError::SurfaceArrangementFailed {
                        reason: "compact source hierarchy traversal reached an absent node",
                    })?;
            let node_extrema =
                self.extrema
                    .get(node_index)
                    .ok_or(HypermeshError::SurfaceArrangementFailed {
                        reason: "compact source hierarchy node has no exact extrema",
                    })?;
            if !visit_node(self.compact_bounds_overlap(
                decisions,
                polygons,
                node_extrema,
                bounds,
                query_filter,
            ))? {
                continue;
            }
            if node.right_child != 0 {
                reserve_more(&mut stack, 2, "compact source query stack")?;
                stack.push(node.right_child as usize);
                stack.push(
                    node_index
                        .checked_add(1)
                        .ok_or(HypermeshError::CapacityOverflow {
                            operation: "compact source hierarchy traversal",
                        })?,
                );
            } else {
                let faces = self
                    .order
                    .get(node.range[0] as usize..node.range[1] as usize)
                    .ok_or(HypermeshError::SurfaceArrangementFailed {
                        reason: "compact source hierarchy leaf range is invalid",
                    })?;
                for &face in faces {
                    let face_bounds = self.primitive_bounds(polygons, face)?;
                    if !self
                        .primitive_filter(face)?
                        .definitely_disjoint(query_filter)
                        && bounds_refs_overlap_decision(decisions, face_bounds, bounds.borrowed())?
                    {
                        reserve_more(&mut matches, 1, "compact source query matches")?;
                        matches.push(face);
                    }
                }
            }
        }
        matches.sort_unstable();
        Ok(matches)
    }

    /// Reject a node by a separating axis filter or compare its source extrema under policy.
    fn compact_bounds_overlap(
        &self,
        decisions: &DecisionContext,
        polygons: &[ConvexPolygon],
        extrema: &[u32; 6],
        query: &ApproxBounds,
        query_filter: CertifiedAabbFilter,
    ) -> HypermeshResult<bool> {
        for axis in 0..3 {
            let node_axis_filter = CertifiedAabbFilter::from_axis_filters(
                self.primitive_filter(extrema[axis])?,
                self.primitive_filter(extrema[axis + 3])?,
                axis,
            );
            match node_axis_filter.may_overlap(query_filter) {
                Some(false) => return Ok(false),
                Some(true) => continue,
                None => {}
            }
            let minimum = self.primitive_bound(polygons, extrema[axis], axis, false)?;
            let maximum = self.primitive_bound(polygons, extrema[axis + 3], axis, true)?;
            if compare_real_decision(decisions, minimum, axis_ref(&query.max, axis))?.is_gt()
                || compare_real_decision(decisions, maximum, axis_ref(&query.min, axis))?.is_lt()
            {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Look up a face filter and diagnose an invalid compact source index.
    fn primitive_filter(&self, polygon: u32) -> HypermeshResult<CertifiedAabbFilter> {
        self.primitive_filters.get(polygon as usize).copied().ok_or(
            HypermeshError::SurfaceArrangementFailed {
                reason: "compact source hierarchy references an absent primitive filter",
            },
        )
    }

    /// Resolve a single axis endpoint, giving separately materialized extrema priority.
    fn primitive_bound<'a>(
        &'a self,
        polygons: &'a [ConvexPolygon],
        polygon: u32,
        axis: usize,
        maximum: bool,
    ) -> HypermeshResult<&'a crate::Real> {
        let source_polygon =
            polygons
                .get(polygon as usize)
                .ok_or(HypermeshError::SurfaceArrangementFailed {
                    reason: "compact source hierarchy references an absent polygon",
                })?;
        self.missing_bounds
            .binary_search_by_key(&polygon, |(face, _)| *face)
            .ok()
            .map(|index| {
                let bounds = &self.missing_bounds[index].1;
                axis_ref(if maximum { &bounds.max } else { &bounds.min }, axis)
            })
            .or_else(|| source_polygon.retained_bound(axis, maximum))
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "compact source hierarchy has no exact primitive bounds",
            })
    }

    /// Resolve the whole primitive box from sparse storage or the bound source cycle.
    fn primitive_bounds<'a>(
        &'a self,
        polygons: &'a [ConvexPolygon],
        polygon: u32,
    ) -> HypermeshResult<ApproxBoundsRef<'a>> {
        let source_polygon =
            polygons
                .get(polygon as usize)
                .ok_or(HypermeshError::SurfaceArrangementFailed {
                    reason: "compact source hierarchy references an absent polygon",
                })?;
        self.missing_bounds
            .binary_search_by_key(&polygon, |(face, _)| *face)
            .ok()
            .map(|index| self.missing_bounds[index].1.borrowed())
            .or_else(|| source_polygon.retained_bounds())
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "compact source hierarchy has no exact primitive bounds",
            })
    }
}

/// Tests two closed boxes with ordered minima and maxima under the supplied
/// predicate policy. Touching counts as overlap. An undecided required
/// comparison returns the predicate error. Both operands are validated before
/// testing for separation. An inverted interval reports its axis.
pub fn bounds_overlap(
    context: &MeshContext,
    left: &ApproxBounds,
    right: &ApproxBounds,
) -> HypermeshResult<MeshOutcome<bool>> {
    let decisions = DecisionContext::new(context);
    validate_bounds_order(
        &decisions,
        [(&left.min, &left.max), (&right.min, &right.max)],
    )?;
    let overlaps = bounds_overlap_decision(&decisions, left, right)?;
    Ok(decisions.finish(overlaps))
}

/// Borrow the two ordered closed boxes and accumulate the overlap receipt in the caller.
pub(crate) fn bounds_overlap_decision(
    decisions: &DecisionContext,
    left: &ApproxBounds,
    right: &ApproxBounds,
) -> HypermeshResult<bool> {
    bounds_refs_overlap_decision(decisions, left.borrowed(), right.borrowed())
}

/// Dispatch the six borrowed intervals to Hyperlimit and report an unresolved overlap.
fn bounds_refs_overlap_decision(
    decisions: &DecisionContext,
    left: ApproxBoundsRef<'_>,
    right: ApproxBoundsRef<'_>,
) -> HypermeshResult<bool> {
    decisions.decide(
        hyperlimit::ordered_aabb3s_intersect_coordinates(
            left.min,
            left.max,
            right.min,
            right.max,
            decisions.policy(),
        ),
        "ordered AABB overlap",
    )
}

/// Select a nonempty range’s union box, optionally carrying the index of each extremum supplier.
fn union_bounds<'a>(
    decisions: &DecisionContext,
    mut bounds: impl Iterator<Item = (usize, &'a PolygonBounds)>,
    retain_extrema: bool,
) -> HypermeshResult<(ApproxBounds, Option<[u32; 6]>)> {
    let (first_index, first) = bounds.next().ok_or(HypermeshError::EmptyInput)?;
    let mut result = first.bounds.clone();
    let mut extrema = retain_extrema
        .then(|| {
            compact_bvh_index(first_index, "exact source hierarchy primitive IDs")
                .map(|first| [first; 6])
        })
        .transpose()?;
    for (current_index, current) in bounds {
        for axis in 0..3 {
            if compare_real_decision(
                decisions,
                axis_ref(&current.bounds.min, axis),
                axis_ref(&result.min, axis),
            )?
            .is_lt()
            {
                *axis_mut(&mut result.min, axis) = axis_ref(&current.bounds.min, axis).clone();
                if let Some(extrema) = &mut extrema {
                    extrema[axis] =
                        compact_bvh_index(current_index, "exact source hierarchy primitive IDs")?;
                }
            }
            if compare_real_decision(
                decisions,
                axis_ref(&current.bounds.max, axis),
                axis_ref(&result.max, axis),
            )?
            .is_gt()
            {
                *axis_mut(&mut result.max, axis) = axis_ref(&current.bounds.max, axis).clone();
                if let Some(extrema) = &mut extrema {
                    extrema[axis + 3] =
                        compact_bvh_index(current_index, "exact source hierarchy primitive IDs")?;
                }
            }
        }
    }
    Ok((result, extrema))
}

/// Scans source indices for the six extrema. Empty ranges and undecided
/// coordinate comparisons fail before any bounds are returned.
fn bounds_for_ordered_points(
    decisions: &DecisionContext,
    points: &[Point3],
    order: &[usize],
) -> HypermeshResult<ApproxBounds> {
    let (&first, rest) = order.split_first().ok_or(HypermeshError::EmptyInput)?;
    let mut result = ApproxBounds::new(points[first].clone(), points[first].clone());
    for &point_index in rest {
        let point = &points[point_index];
        for axis in 0..3 {
            if compare_real_decision(
                decisions,
                axis_ref(point, axis),
                axis_ref(&result.min, axis),
            )?
            .is_lt()
            {
                *axis_mut(&mut result.min, axis) = axis_ref(point, axis).clone();
            }
            if compare_real_decision(
                decisions,
                axis_ref(point, axis),
                axis_ref(&result.max, axis),
            )?
            .is_gt()
            {
                *axis_mut(&mut result.max, axis) = axis_ref(point, axis).clone();
            }
        }
    }
    Ok(result)
}

/// Chooses a BVH partition axis from the node's approximate exact-bound span.
///
/// This controls work ordering only. The node retains its selected coordinates
/// under the build receipt, independently of the scheduling approximations.
/// An unavailable or unordered lossy span contributes zero and leaves the
/// lower axis preferred deterministically.
fn longest_approximate_axis(bounds: &ApproxBounds) -> usize {
    let extents: [f64; 3] = std::array::from_fn(|axis| {
        match (
            axis_ref(&bounds.min, axis).to_f64_lossy(),
            axis_ref(&bounds.max, axis).to_f64_lossy(),
        ) {
            (Some(minimum), Some(maximum)) if minimum <= maximum => {
                let extent = maximum - minimum;
                if extent.is_nan() { 0.0 } else { extent }
            }
            _ => 0.0,
        }
    });
    let mut axis = 0;
    for candidate in 1..3 {
        if extents[candidate] > extents[axis] {
            axis = candidate;
        }
    }
    axis
}

/// Average approximate axis endpoints for partition scheduling, substituting available values on conversion failure.
fn approximate_center(bounds: &ApproxBounds, axis: usize) -> f64 {
    let min = axis_ref(&bounds.min, axis).to_f64_lossy().unwrap_or(0.0);
    let max = axis_ref(&bounds.max, axis).to_f64_lossy().unwrap_or(min);
    min + (max - min) * 0.5
}

/// Supplies a lossy partition key, using zero when conversion is unavailable.
fn approximate_coordinate(point: &Point3, axis: usize) -> f64 {
    axis_ref(point, axis).to_f64_lossy().unwrap_or(0.0)
}

/// Borrows a mutable Cartesian coordinate. An axis outside 0..3 is a caller error.
fn axis_mut(point: &mut Point3, axis: usize) -> &mut crate::Real {
    match axis {
        0 => &mut point.x,
        1 => &mut point.y,
        2 => &mut point.z,
        _ => panic!("axis must be 0, 1, or 2"),
    }
}

/// Reuse admissible source extrema or select a fresh box from reconstructed polygon vertices.
fn polygon_bounds(
    decisions: &DecisionContext,
    polygon: &ConvexPolygon,
) -> HypermeshResult<MeshOutcome<ApproxBounds>> {
    if let Some(certainty) = polygon.bounds_certainty()
        && decisions.consume_fact(certainty)
        && let Some(bounds) = polygon.retained_bounds()
    {
        return Ok(MeshOutcome {
            value: bounds.to_owned(),
            certainty,
        });
    }

    decisions.with_local_receipt(|| {
        let vertices = polygon.vertices_decision(decisions)?;
        let mut refs = reserved(vertices.len(), "polygon hierarchy vertex references")?;
        refs.extend(vertices.iter());
        ApproxBounds::for_points_decision(decisions, &refs)
    })
}

#[cfg(test)]
/// Broad-phase filter, permutation, policy and compact-source regression fixtures.
mod tests {
    use super::*;
    use crate::Real;
    use crate::context::MeshCertainty;
    use crate::test_support::approximate_convex_triangle;

    /// Lift three integer coordinates exactly for box and polygon fixtures.
    fn point(x: i64, y: i64, z: i64) -> Point3 {
        Point3::new(Real::from(x), Real::from(y), Real::from(z))
    }

    #[test]
    /// Check longest span, stable tie selection and fallback on an unavailable large coordinate.
    fn approximate_split_axis_uses_finite_span_and_stable_ties() {
        assert_eq!(
            longest_approximate_axis(&ApproxBounds::new(point(0, 0, 0), point(4, 14, 2))),
            1
        );
        assert_eq!(
            longest_approximate_axis(&ApproxBounds::new(point(0, 0, 0), point(4, 4, 1))),
            0
        );

        let huge = (0..1_100).fold(Real::one(), |value, _| &value + &value);
        let unavailable = ApproxBounds::new(
            Point3::new(huge.clone(), Real::zero(), Real::zero()),
            Point3::new(&huge + Real::one(), Real::zero(), Real::zero()),
        );
        assert_eq!(longest_approximate_axis(&unavailable), 0);
    }

    #[test]
    /// Check that narrowing encloses signed zeros, subnormals, fractions and extreme finite values.
    fn outward_binary32_conversion_contains_every_finite_binary64_input() {
        for value in [
            -f64::MAX,
            -f64::from(f32::MAX) * 2.0,
            -1.0 / 3.0,
            -f64::from_bits(1),
            -0.0,
            0.0,
            f64::from_bits(1),
            1.0 / 3.0,
            f64::from(f32::MAX) * 2.0,
            f64::MAX,
        ] {
            assert!(f64::from(outward_f32_lower(value)) <= value);
            assert!(f64::from(outward_f32_upper(value)) >= value);
        }
    }

    #[test]
    /// Distinguish a small rational gap hidden by binary32 rounding from a directly separable gap.
    fn certified_filter_only_rejects_exactly_disjoint_rational_bounds() {
        let third = Real::new(hyperlattice::Rational::fraction(1, 3).unwrap());
        let tiny = Real::new(hyperlattice::Rational::fraction(1, 1_000_000_000).unwrap());
        let left = ApproxBounds::new(
            point(0, 0, 0),
            Point3::new(third.clone(), third.clone(), third),
        );
        let near_right = ApproxBounds::new(
            Point3::new(
                &left.max.x + &tiny,
                &left.max.y + &tiny,
                &left.max.z + &tiny,
            ),
            point(2, 2, 2),
        );
        let far_right = ApproxBounds::new(point(3, 3, 3), point(4, 4, 4));

        // The tiny exact gap rounds into the same outward binary32 interval,
        // so it remains a safe false-positive scheduling candidate.
        assert_eq!(
            CertifiedAabbFilter::from_bounds(&left)
                .may_overlap(CertifiedAabbFilter::from_bounds(&near_right)),
            Some(true)
        );
        assert!(
            CertifiedAabbFilter::from_bounds(&left)
                .definitely_disjoint(CertifiedAabbFilter::from_bounds(&far_right))
        );

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            assert!(!bounds_overlap_decision(&decisions, &left, &near_right).unwrap());
            assert!(!bounds_overlap_decision(&decisions, &left, &far_right).unwrap());
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    #[test]
    /// Prove disjoint tiny boxes under both policies after the compact filter declines.
    fn subnormal_binary32_filter_declines_to_exact_policy_aware_overlap() {
        let tiny = Real::try_from(f64::from_bits((1023_u64 - 512) << 52)).unwrap();
        let twice_tiny = &tiny + &tiny;
        let thrice_tiny = &twice_tiny + &tiny;
        let left = ApproxBounds::new(point(0, 0, 0), Point3::new(Real::one(), Real::one(), tiny));
        let right = ApproxBounds::new(
            Point3::new(Real::zero(), Real::zero(), twice_tiny),
            Point3::new(Real::one(), Real::one(), thrice_tiny),
        );

        assert_eq!(
            CertifiedAabbFilter::from_bounds(&left)
                .may_overlap(CertifiedAabbFilter::from_bounds(&right)),
            None,
            "a collapsed binary32 scale should use the borrowed exact AABB predicate",
        );
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            assert!(!bounds_overlap_decision(&decisions, &left, &right).unwrap());
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    #[test]
    /// Check the symbolic fallback on two separated pi-translated boxes.
    fn unavailable_symbolic_filter_declines_to_exact_policy_aware_overlap() {
        let pi = Real::pi();
        let left = ApproxBounds::new(
            Point3::new(pi.clone(), Real::zero(), Real::zero()),
            Point3::new(pi.clone(), Real::one(), Real::one()),
        );
        let shifted = &pi + Real::from(2);
        let right = ApproxBounds::new(
            Point3::new(shifted.clone(), Real::zero(), Real::zero()),
            Point3::new(&shifted + Real::one(), Real::one(), Real::one()),
        );
        assert_eq!(
            CertifiedAabbFilter::from_bounds(&left)
                .may_overlap(CertifiedAabbFilter::from_bounds(&right)),
            None
        );

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            assert!(!bounds_overlap_decision(&decisions, &left, &right).unwrap());
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    #[test]
    /// Keep exact separation when large rational endpoints exceed the binary64 range.
    fn out_of_binary64_rational_filter_declines_to_exact_policy_aware_overlap() {
        let huge = (0..1_100).fold(Real::one(), |value, _| &value + &value);
        let left = ApproxBounds::new(
            Point3::new(huge.clone(), Real::zero(), Real::zero()),
            Point3::new(&huge + Real::one(), Real::one(), Real::one()),
        );
        let shifted = &huge + Real::from(2);
        let right = ApproxBounds::new(
            Point3::new(shifted.clone(), Real::zero(), Real::zero()),
            Point3::new(&shifted + Real::one(), Real::one(), Real::one()),
        );
        assert_eq!(
            CertifiedAabbFilter::from_bounds(&left)
                .may_overlap(CertifiedAabbFilter::from_bounds(&right)),
            None
        );

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            assert!(!bounds_overlap_decision(&decisions, &left, &right).unwrap());
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// Build twenty integer triangles with an x gap between neighboring faces.
    fn separated_triangles() -> Vec<ConvexPolygon> {
        (0_i64..20)
            .map(|index| {
                let x = index * 3;
                approximate_convex_triangle(
                    &point(x, 0, 0),
                    &point(x + 2, 0, 0),
                    &point(x, 2, 0),
                    0,
                    index as isize,
                )
            })
            .collect()
    }

    /// The last vertex of the first triangle touches the second at x = δ.
    /// Its build comparison against zero ties only at the policy terminal.
    fn terminal_contact() -> [ConvexPolygon; 2] {
        let delta = Real::from(2).powi_i64(-2100).unwrap();
        let hidden = crate::test_uncertainty::terminal_zero(Real::zero()) + &delta;
        let p = |x: Real, y: i64, z: i64| Point3::new(x, y.into(), z.into());
        [
            approximate_convex_triangle(&point(0, 0, 0), &point(0, 1, 0), &p(hidden, 0, 1), 0, 0),
            approximate_convex_triangle(
                &p(delta.clone(), 0, 0),
                &p(delta.clone(), 1, 0),
                &p(delta, 0, 1),
                1,
                0,
            ),
        ]
    }

    /// Winding must receive both faces at a contact lost in the selected box.
    #[test]
    fn terminal_contact_reaches_compact_winding_query() {
        let polygons = terminal_contact();
        let decisions = crate::test_support::approximate_decisions();
        let tree = ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons).unwrap();
        let query = tree.hierarchy.primitives()[1].bounds.clone();
        let compact = tree.compact().unwrap();
        let query_context = decisions.isolated();
        let matches = compact
            .query_bounds_decision(&query_context, &polygons, &query)
            .unwrap();
        assert_eq!(matches, [0, 1]);
        assert_eq!(
            query_context.certainty(),
            MeshCertainty::Approximate512Consumed
        );
    }

    /// The pairwise graph needs the same contact except inside one exclusion group.
    #[test]
    fn terminal_contact_reaches_pairwise_graph() {
        let polygons = terminal_contact();
        let decisions = crate::test_support::approximate_decisions();
        let tree = ExactBvh::build_decision(&decisions, &polygons).unwrap();
        for groups in [
            None,
            Some([1, 2]),
            Some([2, 2]),
            Some([NO_EXCLUSION_GROUP; 2]),
        ] {
            let mut pairs = Vec::new();
            let query_context = decisions.isolated();
            tree.intersect_self_candidates_excluding_decision(
                &query_context,
                groups.as_ref().map(|v| v.as_slice()),
                |a, b| pairs.push((a, b)),
            )
            .unwrap();
            assert_eq!(
                pairs,
                if groups == Some([2, 2]) {
                    vec![]
                } else {
                    vec![(0, 1)]
                }
            );
            assert_eq!(
                query_context.certainty(),
                MeshCertainty::Approximate512Consumed
            );
        }
    }

    /// A mixed group near the start of a leaf can end a uniformity scan early.
    /// Reject an incomplete group map before emitting even the first pair.
    #[test]
    fn exclusion_count_is_checked_before_visiting_pairs() {
        let source = separated_triangles().remove(0);
        let polygons = vec![source; 4];
        let decisions = crate::test_support::approximate_decisions();
        let tree = ExactBvh::build_decision(&decisions, &polygons).unwrap();
        for groups in [vec![1, 2, 3], vec![0; 5]] {
            let mut pairs = Vec::new();
            let result = tree.intersect_self_candidates_excluding_decision(
                &decisions,
                Some(&groups),
                |a, b| pairs.push((a, b)),
            );
            assert!(pairs.is_empty(), "{pairs:?}");
            assert!(matches!(
                result,
                Err(HypermeshError::SurfaceArrangementFailed {
                    reason: "exclusion groups and hierarchy primitives differ"
                })
            ));
        }
    }

    /// Refuse polygon filter storage or an initial query stack independently.
    /// A failed query publishes no hits and a retry returns all sources in order.
    #[test]
    fn hierarchy_storage_refusals_preserve_retry() {
        use crate::test_allocation::refuse;
        use crate::test_support::assert_refusal;
        use std::alloc::Layout;
        let polygons = separated_triangles();
        let decisions = crate::test_support::approximate_decisions();
        let build = || ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons);
        let nodes = bvh_node_capacity(polygons.len());
        for (layout, skip, stage) in [
            (
                Layout::array::<CertifiedAabbFilter>(polygons.len()).unwrap(),
                0,
                "polygon hierarchy primitive filters",
            ),
            (
                Layout::array::<[f64; 3]>(polygons.len()).unwrap(),
                usize::from(align_of::<f64>() == align_of::<f32>()),
                "polygon hierarchy centers",
            ),
            (
                Layout::array::<usize>(polygons.len()).unwrap(),
                0,
                "hierarchy permutation",
            ),
            (
                Layout::array::<BvhNode>(nodes).unwrap(),
                0,
                "hierarchy nodes",
            ),
            (
                Layout::array::<[u32; 6]>(nodes).unwrap(),
                0,
                "polygon hierarchy extremum indices",
            ),
        ] {
            assert_refusal(refuse(Some(layout), skip, build), stage);
        }
        let tree = build().unwrap().hierarchy;
        let bounds = ApproxBounds::new(point(-1, -1, -1), point(80, 3, 1));
        for (layout, stage) in [
            (Layout::new::<usize>(), "polygon hierarchy query stack"),
            (
                Layout::array::<usize>(16).unwrap(),
                "polygon hierarchy matches",
            ),
        ] {
            let mut hits = Vec::new();
            assert_refusal(
                refuse(Some(layout), 0, || {
                    tree.query_bounds_decision(&decisions, &bounds, |i| hits.push(i))
                }),
                stage,
            );
            assert!(hits.is_empty());
            tree.query_bounds_decision(&decisions, &bounds, |i| hits.push(i))
                .unwrap();
            assert_eq!(hits, (0..20).collect::<Vec<_>>());
        }
    }

    /// A root can straddle the query on y even though its only x contact
    /// is far away on y. Resolve the individual boxes before reporting
    /// undecided. A real unresolved primitive still blocks all callbacks.
    #[test]
    fn unresolved_node_descends_to_separating_primitives() {
        let strict = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&strict);
        let x = crate::test_uncertainty::terminal_zero(Real::zero());
        let far =
            approximate_convex_triangle(&point(0, 4, 0), &point(0, 5, 0), &point(0, 4, 1), 0, 0);
        let near =
            approximate_convex_triangle(&point(2, 0, 0), &point(2, 1, 0), &point(2, 0, 1), 0, 1);
        let polygons = [far, near];
        let query = ApproxBounds::new(
            Point3::new(x.clone(), 0.into(), 0.into()),
            Point3::new(x.clone(), 1.into(), 1.into()),
        );
        let tree = ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons).unwrap();
        let full = tree
            .hierarchy
            .query_bounds(&strict, &query, |_| panic!("disjoint boxes"));
        let compact = tree
            .compact()
            .unwrap()
            .query_bounds_decision(&decisions, &polygons, &query);
        assert!(
            matches!(
                full,
                Ok(MeshOutcome {
                    certainty: MeshCertainty::Certified,
                    ..
                })
            ),
            "{full:?}, {compact:?}"
        );
        assert_eq!(compact.unwrap(), []);
        let touching = ApproxBounds::new(query.min, Point3::new(x, 6.into(), 1.into()));
        let tree = ExactBvh::build(&strict, &polygons).unwrap().value;
        assert!(matches!(
            tree.query_bounds(&strict, &touching, |_| panic!("undecided query")),
            Err(HypermeshError::PredicateUndecided { .. })
        ));
    }

    /// Checked reservations cover point scheduling, the shared tree tables
    /// and both traversal stacks used to generate candidate pairs.
    #[test]
    fn hierarchy_partition_and_pair_storage_refusals() {
        use crate::test_allocation::refuse;
        use crate::test_support::assert_refusal;
        use std::alloc::Layout;
        let points: Vec<_> = (0..20).map(|i| point(i, 0, 0)).collect();
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let build = || ExactPointBvh::build(&context, &points);
        for (layout, stage) in [
            (
                Layout::array::<[f64; 3]>(points.len()).unwrap(),
                "point hierarchy partition keys",
            ),
            (
                Layout::array::<usize>(points.len()).unwrap(),
                "hierarchy permutation",
            ),
            (
                Layout::array::<BvhNode>(bvh_node_capacity(points.len())).unwrap(),
                "hierarchy nodes",
            ),
        ] {
            assert_refusal(refuse(Some(layout), 0, build), stage);
        }
        assert_eq!(build().unwrap().value.points(), points);
        let polygons = separated_triangles();
        let decisions = DecisionContext::new(&context);
        let tree = ExactBvh::build_decision(&decisions, &polygons).unwrap();
        let groups = [NO_EXCLUSION_GROUP; 20];
        let visit = || {
            tree.intersect_self_candidates_excluding_decision(&decisions, Some(&groups), |_, _| {
                panic!("separated")
            })
        };
        for (layout, stage) in [
            (
                Layout::array::<u32>(tree.node_count()).unwrap(),
                "polygon hierarchy exclusion groups",
            ),
            (
                Layout::new::<(usize, usize)>(),
                "polygon hierarchy pair stack",
            ),
            (
                Layout::array::<(usize, usize)>(4).unwrap(),
                "polygon hierarchy pair stack",
            ),
        ] {
            assert_refusal(refuse(Some(layout), 0, visit), stage);
            visit().unwrap();
        }
        assert_eq!(decisions.certainty(), MeshCertainty::Certified);
    }

    /// Refuse the traversal stack, a compact result block and
    /// strict replay storage. A retry must include all sources in order.
    #[test]
    fn compact_query_refusals_keep_winding_candidates_retryable() {
        let polygons = separated_triangles();
        let decisions =
            DecisionContext::new(&MeshContext::new(hyperlimit::PredicatePolicy::STRICT));
        let mut tree = ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons)
            .unwrap()
            .compact()
            .unwrap();
        let bounds = ApproxBounds::new(point(-1, -1, -1), point(80, 3, 1));
        for (replay, layout, stage) in [
            (
                false,
                std::alloc::Layout::new::<usize>(),
                "compact source query stack",
            ),
            (
                false,
                std::alloc::Layout::array::<u32>(16).unwrap(),
                "compact source query matches",
            ),
            (
                true,
                std::alloc::Layout::array::<u32>(16).unwrap(),
                "compact source query matches",
            ),
        ] {
            if replay {
                tree.certainty = MeshCertainty::Approximate512Consumed;
            }
            let query = || tree.query_bounds_decision(&decisions, &polygons, &bounds);
            crate::test_support::assert_refusal(
                crate::test_allocation::refuse(Some(layout), 0, query),
                stage,
            );
            let hits = query().unwrap();
            assert_eq!(hits, (0..20).collect::<Vec<_>>());
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// Compare the full-tree callback sequence and compact result for the same polygons.
    fn query_matches(
        decisions: &DecisionContext,
        polygons: &[ConvexPolygon],
        full: &ExactBvh,
        compact: &ExactBvhQueryHierarchy,
        bounds: &ApproxBounds,
    ) {
        let mut expected = Vec::new();
        full.query_bounds_decision(decisions, bounds, |face| expected.push(face))
            .unwrap();
        let actual = compact
            .query_bounds_decision(decisions, polygons, bounds)
            .unwrap();
        assert_eq!(
            actual
                .into_iter()
                .map(|face| face as usize)
                .collect::<Vec<_>>(),
            expected
        );
    }

    #[test]
    /// Check sparse bounds, compact node size and exact result order over a sweep of integer boxes.
    fn compact_query_hierarchy_matches_full_bvh_under_both_policies() {
        assert_eq!(std::mem::size_of::<CompactBvhNode>(), 12);
        let mut polygons = separated_triangles();
        polygons[9].approx_bounds = None;
        let queries = [
            ApproxBounds::new(point(-8, -8, -8), point(-1, 8, 8)),
            ApproxBounds::new(point(0, 0, 0), point(0, 0, 0)),
            ApproxBounds::new(point(8, -1, -1), point(31, 3, 1)),
            ApproxBounds::new(point(27, 0, 0), point(29, 2, 0)),
            ApproxBounds::new(point(-1, -1, -1), point(80, 3, 1)),
        ];

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let full = ExactBvh::build_decision(&decisions, &polygons).unwrap();
            let retained =
                ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons).unwrap();
            let before_compaction = decisions.certainty();
            let compact = retained.compact().unwrap();
            assert_eq!(decisions.certainty(), before_compaction);
            assert_eq!(compact.nodes.len(), compact.extrema.len());
            assert_eq!(compact.missing_bounds.len(), 1);
            for query in &queries {
                query_matches(&decisions, &polygons, &full, &compact, query);
            }
            for start in -4_i64..64 {
                for width in 0_i64..=4 {
                    let query = ApproxBounds::new(point(start, -1, -1), point(start + width, 3, 1));
                    query_matches(&decisions, &polygons, &full, &compact, &query);
                }
            }
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// Replay touching primitive projections under strict policy using the
    /// source vertices. Both compact and self-pair queries must inherit an
    /// approximate receipt when querying a qualified tree with that policy.
    #[test]
    fn compact_and_self_queries_replay_qualified_extrema() {
        let approximate = MeshContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);
        let strict = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let vertex = Point3::new(
            crate::test_uncertainty::terminal_zero(Real::zero()),
            0.into(),
            0.into(),
        );
        let polygon = crate::convex_triangle(
            &approximate,
            &vertex,
            &point(0, 1, 0),
            &point(0, 0, 1),
            0,
            0,
        )
        .unwrap()
        .value;
        let polygons = [polygon.clone(), polygon.inverted()];
        let prepared = ExactBvh::build_for_query_hierarchy_decision(
            &DecisionContext::new(&approximate),
            &polygons,
        )
        .unwrap();
        for (ctx, expected) in [
            (strict, MeshCertainty::Certified),
            (approximate, MeshCertainty::Approximate512Consumed),
        ] {
            let decisions = DecisionContext::new(&ctx);
            let mut pairs = Vec::new();
            prepared
                .hierarchy
                .intersect_self_candidates_decision(&decisions, |a, b| pairs.push((a, b)))
                .unwrap();
            assert_eq!(pairs, [(0, 1)]);
            assert_eq!(decisions.certainty(), expected);
            prepared
                .hierarchy
                .intersect_self_candidates_excluding_decision(&decisions, Some(&[0, 0]), |_, _| {
                    panic!("excluded pair")
                })
                .unwrap();
        }
        let compact = prepared.compact().unwrap();
        for (ctx, expected) in [
            (strict, MeshCertainty::Certified),
            (approximate, MeshCertainty::Approximate512Consumed),
        ] {
            let decisions = DecisionContext::new(&ctx);
            let hits = compact
                .query_bounds_decision(
                    &decisions,
                    &polygons,
                    &ApproxBounds::new(point(0, 0, 0), point(0, 0, 0)),
                )
                .unwrap();
            assert_eq!(hits, [0, 1]);
            assert_eq!(decisions.certainty(), expected);
        }
    }

    #[test]
    /// Require a certified empty result for an empty compact hierarchy.
    fn compact_query_hierarchy_handles_empty_input() {
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let compact = ExactBvh::build_for_query_hierarchy_decision(&decisions, &[])
                .unwrap()
                .compact()
                .unwrap();
            let matches = compact
                .query_bounds_decision(
                    &decisions,
                    &[],
                    &ApproxBounds::new(point(-1, -1, -1), point(1, 1, 1)),
                )
                .unwrap();
            assert!(matches.is_empty());
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    #[test]
    /// Compare candidate coverage and pair uniqueness with a quadratic exact-box scan.
    fn canonical_self_candidates_cover_exact_brute_force_under_both_policies() {
        let mut polygons = separated_triangles();
        polygons.extend((0_i64..12).map(|index| {
            approximate_convex_triangle(
                &point(index, 0, 0),
                &point(index + 4, 0, 0),
                &point(index, 4, 0),
                0,
                (20 + index) as isize,
            )
        }));

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let bvh = ExactBvh::build_decision(&decisions, &polygons).unwrap();
            let mut actual = Vec::new();
            bvh.intersect_self_candidates_decision(&decisions, |first, second| {
                actual.push((first, second));
            })
            .unwrap();
            actual.sort_unstable();

            let mut expected = Vec::new();
            for first in 0..bvh.primitives.len() {
                for second in first + 1..bvh.primitives.len() {
                    if bounds_overlap_decision(
                        &decisions,
                        &bvh.primitives[first].bounds,
                        &bvh.primitives[second].bounds,
                    )
                    .unwrap()
                    {
                        expected.push((
                            bvh.primitives[first].polygon_index,
                            bvh.primitives[second].polygon_index,
                        ));
                    }
                }
            }
            expected.sort_unstable();
            assert!(
                expected
                    .iter()
                    .all(|pair| actual.binary_search(pair).is_ok())
            );
            assert!(actual.iter().all(|(first, second)| first < second));
            assert!(actual.windows(2).all(|pair| pair[0] < pair[1]));
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    #[test]
    /// Check that excluded groups remove precisely their pairs and preserve traversal order.
    fn grouped_self_candidates_are_the_ungrouped_ones_outside_shared_groups() {
        // Overlapping triangles in runs along x, so the hierarchy has leaves
        // and internal nodes inside one run and across runs.
        let polygons = (0_i64..48)
            .map(|index| {
                let x = index + 4 * (index / 8);
                approximate_convex_triangle(
                    &point(x, 0, 0),
                    &point(x + 3, 0, 0),
                    &point(x, 3, (index % 3) - 1),
                    (index / 16) as isize,
                    index as isize,
                )
            })
            .collect::<Vec<_>>();
        let none = NO_EXCLUSION_GROUP;
        let patterns: Vec<(&str, Vec<u32>)> = vec![
            ("ungrouped", vec![none; 48]),
            ("one group", vec![0; 48]),
            ("runs", (0..48).map(|index| index / 8).collect()),
            ("interleaved", (0..48).map(|index| index % 3).collect()),
            (
                "mixed",
                (0..48)
                    .map(|index| if index % 5 == 0 { none } else { index / 12 })
                    .collect(),
            ),
            (
                "half ungrouped",
                (0..48)
                    .map(|index| if index < 24 { 7 } else { none })
                    .collect(),
            ),
        ];
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let bvh = ExactBvh::build_decision(&decisions, &polygons).unwrap();
            let mut all = Vec::new();
            bvh.intersect_self_candidates_decision(&decisions, |first, second| {
                all.push((first, second));
            })
            .unwrap();
            assert!(all.len() > 48);
            for (name, groups) in &patterns {
                let mut grouped = Vec::new();
                bvh.intersect_self_candidates_excluding_decision(
                    &decisions,
                    Some(groups),
                    |first, second| grouped.push((first, second)),
                )
                .unwrap();
                // The same pairs in the same order, less those in one group.
                let expected = all
                    .iter()
                    .copied()
                    .filter(|&(first, second)| {
                        groups[first] == none || groups[first] != groups[second]
                    })
                    .collect::<Vec<_>>();
                assert_eq!(grouped, expected, "{name}");
            }
            // A group list that does not cover every polygon is malformed.
            for groups in [vec![0; 47], Vec::new()] {
                assert!(matches!(
                    bvh.intersect_self_candidates_excluding_decision(
                        &decisions,
                        Some(&groups),
                        |_, _| {}
                    ),
                    Err(HypermeshError::SurfaceArrangementFailed {
                        reason: "exclusion groups and hierarchy primitives differ"
                    })
                ));
            }
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    #[test]
    /// Require the large-coordinate binary32 false positive to reach the exact consumer.
    fn canonical_self_candidates_retain_binary32_false_positives_for_exact_consumers() {
        let base = 1_i64 << 30;
        let polygons = vec![
            approximate_convex_triangle(
                &point(base, 0, 0),
                &point(base + 1, 0, 0),
                &point(base, 1, 0),
                0,
                0,
            ),
            approximate_convex_triangle(
                &point(base + 2, 0, 0),
                &point(base + 3, 0, 0),
                &point(base + 2, 1, 0),
                1,
                0,
            ),
        ];
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&context);
        let bvh = ExactBvh::build_decision(&decisions, &polygons).unwrap();
        assert!(
            !bounds_overlap_decision(
                &decisions,
                &bvh.primitives[0].bounds,
                &bvh.primitives[1].bounds,
            )
            .unwrap()
        );

        let mut candidates = Vec::new();
        bvh.intersect_self_candidates_decision(&decisions, |first, second| {
            candidates.push((first, second));
        })
        .unwrap();
        assert_eq!(candidates, vec![(0, 1)]);
        assert_eq!(decisions.certainty(), MeshCertainty::Certified);
    }

    #[test]
    /// Ensure empty and singleton inputs emit no self-pair under strict policy.
    fn canonical_self_candidates_handle_empty_and_singleton_hierarchies() {
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&context);
        for polygons in [Vec::new(), separated_triangles()[..1].to_vec()] {
            let bvh = ExactBvh::build_decision(&decisions, &polygons).unwrap();
            let mut pair_count = 0;
            bvh.intersect_self_candidates_decision(&decisions, |_, _| pair_count += 1)
                .unwrap();
            assert_eq!(pair_count, 0);
        }
        assert_eq!(decisions.certainty(), MeshCertainty::Certified);
    }

    #[test]
    /// Inject invalid nodes, leaf ranges, permutations and filters and check typed errors.
    fn canonical_self_candidates_reject_malformed_hierarchy_storage() {
        let polygons = separated_triangles();
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&context);

        let mut absent_node = ExactBvh::build_decision(&decisions, &polygons).unwrap();
        absent_node.tree.nodes[0].children.as_mut().unwrap()[0] = usize::MAX;
        assert!(matches!(
            absent_node.intersect_self_candidates_decision(&decisions, |_, _| {}),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "exact self-intersection hierarchy reached an absent node"
            })
        ));

        let mut invalid_leaf = ExactBvh::build_decision(&decisions, &polygons[..2]).unwrap();
        invalid_leaf.tree.nodes[0].range.end = usize::MAX;
        assert!(matches!(
            invalid_leaf.intersect_self_candidates_decision(&decisions, |_, _| {}),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "exact self-intersection hierarchy has an invalid leaf range"
            })
        ));

        let mut absent_primitive = ExactBvh::build_decision(&decisions, &polygons[..2]).unwrap();
        absent_primitive.tree.order[0] = usize::MAX;
        assert!(matches!(
            absent_primitive.intersect_self_candidates_decision(&decisions, |_, _| {}),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "exact self-intersection hierarchy references an absent primitive"
            })
        ));

        let mut absent_filter = ExactBvh::build_decision(&decisions, &polygons[..2]).unwrap();
        absent_filter.tree.primitive_filters.pop();
        assert!(matches!(
            absent_filter.intersect_self_candidates_decision(&decisions, |_, _| {}),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "exact hierarchy primitive has no certified filter"
            })
        ));
    }

    #[test]
    /// Exercise absent extrema, invalid source indices, malformed child order and compact length checks.
    fn compact_query_hierarchy_rejects_missing_or_malformed_provenance() {
        let polygons = separated_triangles();
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&context);

        let result = ExactBvh::build_decision(&decisions, &polygons)
            .unwrap()
            .into_query_hierarchy(&polygons);
        assert!(matches!(
            result,
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "exact source hierarchy retained no primitive extrema"
            })
        ));

        let mut missing_node =
            ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons).unwrap();
        missing_node
            .hierarchy
            .tree
            .primitive_extrema
            .as_mut()
            .unwrap()
            .pop();
        assert!(matches!(
            missing_node.compact(),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "exact source hierarchy extrema and node counts differ"
            })
        ));

        let mut absent_primitive =
            ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons).unwrap();
        absent_primitive
            .hierarchy
            .tree
            .primitive_extrema
            .as_mut()
            .unwrap()[0][0] = u32::MAX;
        assert!(matches!(
            absent_primitive.compact(),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "compact source hierarchy references an absent primitive"
            })
        ));

        let mut non_preorder =
            ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons).unwrap();
        non_preorder.hierarchy.tree.nodes[0]
            .children
            .as_mut()
            .unwrap()[0] += 1;
        assert!(matches!(
            non_preorder.compact(),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "exact source hierarchy is not in preorder"
            })
        ));

        let mut missing_filter =
            ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons).unwrap();
        missing_filter.hierarchy.tree.primitive_filters.pop();
        assert!(matches!(
            missing_filter.compact(),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "compact source hierarchy filter and polygon counts differ"
            })
        ));

        assert!(matches!(
            ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons)
                .unwrap()
                .hierarchy
                .into_query_hierarchy(&polygons[..polygons.len() - 1]),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "compact source hierarchy references an absent polygon"
            })
        ));
    }

    #[test]
    /// Reject substituted polygon storage and corrupted compact nodes, filters, sparse boxes or ranges.
    fn compact_query_hierarchy_rejects_stale_polygon_storage() {
        let polygons = separated_triangles();
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&context);
        let mut compact = ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons)
            .unwrap()
            .compact()
            .unwrap();
        let bounds = ApproxBounds::new(point(-1, -1, -1), point(80, 3, 1));

        compact.extrema = Box::new([]);
        assert!(matches!(
            compact.query_bounds_decision(&decisions, &polygons, &bounds),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "compact source hierarchy node has no exact extrema"
            })
        ));

        let mut compact = ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons)
            .unwrap()
            .compact()
            .unwrap();
        compact.primitive_filters = Box::new([]);
        assert!(matches!(
            compact.query_bounds_decision(&decisions, &polygons, &bounds),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "compact source hierarchy references an absent primitive filter"
            })
        ));

        let compact = ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons)
            .unwrap()
            .compact()
            .unwrap();
        assert!(matches!(
            compact.query_bounds_decision(&decisions, &polygons[..1], &bounds),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "compact source hierarchy requires its original polygon slice"
            })
        ));

        let compact = ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons)
            .unwrap()
            .compact()
            .unwrap();
        let mut stale_polygons = polygons.clone();
        stale_polygons[0].approx_bounds = None;
        assert!(matches!(
            compact.query_bounds_decision(&decisions, &stale_polygons, &bounds),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "compact source hierarchy requires its original polygon slice"
            })
        ));

        let mut sparse = polygons.clone();
        sparse[0].approx_bounds = None;
        let mut broken = ExactBvh::build_for_query_hierarchy_decision(&decisions, &sparse)
            .unwrap()
            .compact()
            .unwrap();
        broken.missing_bounds = Box::new([]);
        assert!(matches!(
            broken.query_bounds_decision(&decisions, &sparse, &bounds),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "compact source hierarchy has no exact primitive bounds"
            })
        ));

        let mut compact = ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons)
            .unwrap()
            .compact()
            .unwrap();
        compact.nodes[0].right_child = u32::MAX;
        assert!(matches!(
            compact.query_bounds_decision(&decisions, &polygons, &bounds),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "compact source hierarchy traversal reached an absent node"
            })
        ));

        let mut compact = ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons)
            .unwrap()
            .compact()
            .unwrap();
        compact.nodes[0].right_child = 0;
        compact.nodes[0].range = [0, u32::MAX];
        assert!(matches!(
            compact.query_bounds_decision(&decisions, &polygons, &bounds),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "compact source hierarchy leaf range is invalid"
            })
        ));
    }
}
