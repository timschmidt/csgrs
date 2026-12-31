//! Half-space queries over exact point coordinates and policy-bound extrema.

use std::{cmp::Ordering, sync::Arc};

use super::{BoundsBvh, axis_mut};
use crate::context::DecisionContext;
use crate::geometry::axis_ref;
use crate::predicate::{classify_point_decision, compare_real_decision};
use crate::{
    ApproxBounds, Classification, HypermeshError, HypermeshResult, MeshCertainty, MeshContext,
    MeshOutcome, Plane, Point3,
};

/// A bounding volume hierarchy over an immutable snapshot of exact points.
///
/// Queries report indices in the supplied slice. Passing [`Self::points`]
/// binds the query to the indexed geometry in constant time. Other slices
/// of the same length are checked for structural equality before pruning.
/// Changed coordinates or approximate build extrema require a linear
/// scan under the query policy. For matching inputs the approximate
/// policy retains the build qualification. Strict scans decide every
/// sign afresh. A different length returns
/// [`HypermeshError::PointCountMismatch`] before invoking the callback.
///
/// Whole-node decisions require certified extrema and plane tests.
/// A terminal test still qualifies the query and forces descent.
/// Callbacks visit source indices in tree order, including on a scan.
/// A callback can receive hits before a later predicate returns an error.
/// Only a successful outcome carries a receipt for the complete query.
#[derive(Clone, Debug, PartialEq)]
pub struct ExactPointBvh {
    /// Clones share the coordinates and copy the hierarchy nodes and permutation.
    hierarchy: PointHierarchy<Arc<[Point3]>>,
}

/// Source coordinates and evidence for the extrema used in point pruning.
/// The convex hull borrows its immutable point buffer for the entire traversal.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct PointHierarchy<P> {
    /// Source points in the index order exposed to callbacks.
    points: P,
    /// Partition, permutation and per-node bounds for the stored coordinates.
    tree: BoundsBvh,
    /// Weakest decision accepted when establishing these bounds.
    certainty: MeshCertainty,
}

impl Default for ExactPointBvh {
    /// Returns an empty snapshot with no nodes or predicate dependencies.
    fn default() -> Self {
        Self {
            hierarchy: PointHierarchy {
                points: Arc::default(),
                tree: BoundsBvh::default(),
                certainty: MeshCertainty::Certified,
            },
        }
    }
}

impl ExactPointBvh {
    /// Indexes a snapshot of `points`, preserving their order and build
    /// certainty. Empty inputs succeed. An undecided required extremum
    /// comparison propagates its error before a hierarchy is returned.
    /// Building uses linear storage for the copied points, keys, permutation
    /// and nodes. These allocations can abort on memory exhaustion.
    pub fn build(context: &MeshContext, points: &[Point3]) -> HypermeshResult<MeshOutcome<Self>> {
        let decisions = DecisionContext::new(context);
        let tree = BoundsBvh::build_points(&decisions, points)?;
        Ok(decisions.finish(Self {
            hierarchy: PointHierarchy {
                points: points.into(),
                tree,
                certainty: decisions.certainty(),
            },
        }))
    }

    /// Borrows the original indexed coordinates for repeated queries.
    pub fn points(&self) -> &[Point3] {
        &self.hierarchy.points
    }

    /// Returns the number of indexed points.
    pub const fn len(&self) -> usize {
        self.hierarchy.tree.order.len()
    }

    /// Returns whether no points are indexed.
    pub const fn is_empty(&self) -> bool {
        self.hierarchy.tree.order.is_empty()
    }

    /// Returns the number of hierarchy nodes retained by the broad phase.
    pub fn node_count(&self) -> usize {
        self.hierarchy.tree.nodes.len()
    }

    /// Reports every point strictly on the positive side of `plane`.
    ///
    /// Tests the supplied form directly, including a constant form.
    /// A crossing or inconclusive box requires descent or individual tests.
    pub fn query_positive_halfspace<F>(
        &self,
        context: &MeshContext,
        points: &[Point3],
        plane: &Plane,
        callback: F,
    ) -> HypermeshResult<MeshOutcome<()>>
    where
        F: FnMut(usize),
    {
        let decisions = DecisionContext::new(context);
        self.hierarchy
            .query_positive_halfspace_decision(&decisions, points, plane, callback)?;
        Ok(decisions.finish(()))
    }

    /// Reports every point strictly on the positive side of the oriented plane
    /// through `a`, `b`, and `c` in the `orient3` sign convention.
    ///
    /// This sign is opposite to the cross-product plane expression.
    /// Collinear inputs define a zero form, with no hits when certified.
    /// Undecided box tests descend. Individual points use the plane expression
    /// first and fall back to `orient3` when that classification is undecided.
    pub fn query_positive_oriented_plane<F>(
        &self,
        context: &MeshContext,
        points: &[Point3],
        a: &Point3,
        b: &Point3,
        c: &Point3,
        callback: F,
    ) -> HypermeshResult<MeshOutcome<()>>
    where
        F: FnMut(usize),
    {
        let decisions = DecisionContext::new(context);
        self.hierarchy
            .query_positive_oriented_plane_decision(&decisions, points, a, b, c, callback)?;
        Ok(decisions.finish(()))
    }

    /// Reports every point strictly on the negative `orient3` side of the
    /// plane through `a`, `b`, and `c`.
    ///
    /// This is the positive side of [`Plane::from_points`]. An unresolved
    /// point sign falls back to the negated determinant sign. Collinear
    /// inputs give no hits when the zero form is certified.
    pub fn query_negative_oriented_plane<F>(
        &self,
        context: &MeshContext,
        points: &[Point3],
        a: &Point3,
        b: &Point3,
        c: &Point3,
        callback: F,
    ) -> HypermeshResult<MeshOutcome<()>>
    where
        F: FnMut(usize),
    {
        let decisions = DecisionContext::new(context);
        self.hierarchy
            .query_negative_oriented_plane_decision(&decisions, points, a, b, c, callback)?;
        Ok(decisions.finish(()))
    }
}

impl<'a> PointHierarchy<&'a [Point3]> {
    /// Indexes borrowed hull coordinates. The supplied binary64 values
    /// schedule partitions, while the exact points determine their bounds.
    pub(crate) fn build_with_approximate(
        decisions: &DecisionContext,
        points: &'a [Point3],
        approximate_points: &[[f64; 3]],
    ) -> HypermeshResult<Self> {
        let tree = BoundsBvh::build_points_with_approximate(decisions, points, approximate_points)?;
        Ok(Self {
            points,
            certainty: decisions.certainty(),
            tree,
        })
    }
}

impl<P: AsRef<[Point3]>> PointHierarchy<P> {
    /// Classifies individual points by the supplied plane expression.
    fn query_positive_halfspace_decision<F>(
        &self,
        decisions: &DecisionContext,
        points: &[Point3],
        plane: &Plane,
        callback: F,
    ) -> HypermeshResult<()>
    where
        F: FnMut(usize),
    {
        self.query_positive_with(
            decisions,
            points,
            plane,
            |point| classify_point_decision(decisions, point, plane),
            callback,
        )
    }

    /// Inverts the cross-product plane to match the positive determinant sign.
    fn query_positive_oriented_plane_decision<F>(
        &self,
        decisions: &DecisionContext,
        points: &[Point3],
        a: &Point3,
        b: &Point3,
        c: &Point3,
        callback: F,
    ) -> HypermeshResult<()>
    where
        F: FnMut(usize),
    {
        // hyperlimit::orient3 uses the opposite sign convention from the
        // cross-product expression returned by Plane::from_points.
        let plane = Plane::from_points(a, b, c).inverted();
        self.query_positive_with(
            decisions,
            points,
            &plane,
            |point| match classify_point_decision(decisions, point, &plane) {
                Ok(classification) => Ok(classification),
                Err(HypermeshError::PredicateUndecided { .. }) => {
                    orient3(decisions, a, b, c, point)
                }
                Err(error) => Err(error),
            },
            callback,
        )
    }

    /// Reports negative determinant signs into the caller’s decision context.
    pub(crate) fn query_negative_oriented_plane_decision<F>(
        &self,
        decisions: &DecisionContext,
        points: &[Point3],
        a: &Point3,
        b: &Point3,
        c: &Point3,
        callback: F,
    ) -> HypermeshResult<()>
    where
        F: FnMut(usize),
    {
        let plane = Plane::from_points(a, b, c);
        self.query_positive_with(
            decisions,
            points,
            &plane,
            |point| match classify_point_decision(decisions, point, &plane) {
                Ok(classification) => Ok(classification),
                Err(HypermeshError::PredicateUndecided { .. }) => {
                    Ok(match orient3(decisions, a, b, c, point)? {
                        Classification::Negative => Classification::Positive,
                        Classification::On => Classification::On,
                        Classification::Positive => Classification::Negative,
                    })
                }
                Err(error) => Err(error),
            },
            callback,
        )
    }

    /// Use whole-node decisions only for matching coordinates and certified
    /// build extrema. A terminal tie can omit an extremum or select the
    /// wrong corner. Even a small error can change a separated sign when
    /// multiplied by a large coordinate or plane coefficient.
    fn query_positive_with<F, C>(
        &self,
        decisions: &DecisionContext,
        points: &[Point3],
        plane: &Plane,
        mut classify: C,
        mut callback: F,
    ) -> HypermeshResult<()>
    where
        F: FnMut(usize),
        C: FnMut(&Point3) -> HypermeshResult<Classification>,
    {
        let indexed = self.points.as_ref();
        if points.len() != indexed.len() {
            return Err(HypermeshError::PointCountMismatch {
                expected: indexed.len(),
                actual: points.len(),
            });
        }
        if self.tree.nodes.is_empty() {
            return Ok(());
        }

        let matches = std::ptr::eq(points, indexed) || points == indexed;
        if !matches || self.certainty != MeshCertainty::Certified {
            if matches {
                // Keep the build receipt when admissible, even though
                // only the permutation is reused for the scan.
                decisions.consume_fact(self.certainty);
            }
            for &index in &self.tree.order {
                if classify(&points[index])? == Classification::Positive {
                    callback(index);
                }
            }
            return Ok(());
        }

        let mut stack = [0; usize::BITS as usize];
        let mut stack_len = 1;
        while stack_len != 0 {
            stack_len -= 1;
            let node_index = stack[stack_len];
            let node = &self.tree.nodes[node_index];
            let bounds_classification = match decisions.with_local_receipt(|| {
                classify_bounds_against_plane(decisions, &node.bounds, plane)
            }) {
                Ok(outcome) if outcome.certainty == MeshCertainty::Certified => outcome.value,
                Ok(_) | Err(HypermeshError::PredicateUndecided { .. }) => {
                    BoundsPlaneClassification::Crossing
                }
                Err(error) => return Err(error),
            };
            match bounds_classification {
                BoundsPlaneClassification::NonPositive => continue,
                BoundsPlaneClassification::Positive => {
                    for &point_index in &self.tree.order[node.range.clone()] {
                        callback(point_index);
                    }
                }
                BoundsPlaneClassification::Crossing => {
                    if let Some([left, right]) = node.children {
                        stack[stack_len] = right;
                        stack[stack_len + 1] = left;
                        stack_len += 2;
                    } else {
                        for &point_index in &self.tree.order[node.range.clone()] {
                            if classify(&points[point_index])? == Classification::Positive {
                                callback(point_index);
                            }
                        }
                    }
                }
            }
        }
        Ok(())
    }
}

/// Maps the signed determinant to the mesh classification under the query policy.
fn orient3(
    decisions: &DecisionContext,
    a: &Point3,
    b: &Point3,
    c: &Point3,
    point: &Point3,
) -> HypermeshResult<Classification> {
    decisions
        .decide(
            hyperlimit::orient3(a, b, c, point, decisions.policy()),
            "oriented-plane point classification",
        )
        .map(|sign| match sign {
            hyperlimit::Sign::Negative => Classification::Negative,
            hyperlimit::Sign::Zero => Classification::On,
            hyperlimit::Sign::Positive => Classification::Positive,
        })
}

/// Plane-expression signs attained over an axis-aligned box.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum BoundsPlaneClassification {
    /// Even the maximum is on or below the plane.
    NonPositive,
    /// The box straddles the plane or its signs cannot certify one side.
    Crossing,
    /// Even the minimum is strictly above the plane.
    Positive,
}

/// Selects the maximizing and minimizing box corners by normal signs.
/// The caller must descend on an undecided or terminal comparison,
/// including a terminal tie when choosing a corner.
fn classify_bounds_against_plane(
    decisions: &DecisionContext,
    bounds: &ApproxBounds,
    plane: &Plane,
) -> HypermeshResult<BoundsPlaneClassification> {
    let mut minimum = bounds.min.clone();
    let mut maximum = bounds.max.clone();
    for axis in 0..3 {
        match compare_real_decision(
            decisions,
            axis_ref(&plane.normal, axis),
            &crate::Real::zero(),
        )? {
            Ordering::Less => {
                *axis_mut(&mut minimum, axis) = axis_ref(&bounds.max, axis).clone();
                *axis_mut(&mut maximum, axis) = axis_ref(&bounds.min, axis).clone();
            }
            Ordering::Equal | Ordering::Greater => {}
        }
    }
    if classify_point_decision(decisions, &maximum, plane)? != Classification::Positive {
        Ok(BoundsPlaneClassification::NonPositive)
    } else if classify_point_decision(decisions, &minimum, plane)? == Classification::Positive {
        Ok(BoundsPlaneClassification::Positive)
    } else {
        Ok(BoundsPlaneClassification::Crossing)
    }
}
