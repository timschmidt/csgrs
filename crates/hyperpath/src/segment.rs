//! Exact path segment carriers.
//!
//! The first path primitive is a straight segment over `hyperlimit::Point2`.
//! It caches structural facts and exposes certified ordering along an
//! axis-aligned segment without inventing a local tolerance predicate. Segment
//! intersection and point incidence remain in `hyperlimit`, following Yap's
//! object-package recommendation for exact geometric computation.

use std::cmp::Ordering;

use hyperlimit::{
    Aabb2Facts, Certainty, Escalation, Point2, PredicateOutcome, PredicatePolicy, Segment2Facts,
    Sign, aabb2_facts, classify_real_sign, compare_reals, point2_equal, segment2_facts,
};
use hyperreal::{Problem, Real, RealExactSetFacts, RealSign, SymbolicDependencyMask};

/// Planar coordinate used to describe segment direction or identify a board bound.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Axis {
    /// Horizontal coordinate. On an x-aligned segment, y is constant.
    X,
    /// Vertical coordinate. On a y-aligned segment, x is constant.
    Y,
}

/// Certified ordering of a point parameter along a segment.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SegmentParameterOrder {
    /// The first point occurs before the second along the segment direction.
    Before,
    /// Both points have the same segment parameter.
    Equal,
    /// The first point occurs after the second along the segment direction.
    After,
    /// The ordering could not be certified under the requested predicate policy.
    Unknown,
}

/// Errors while constructing a line segment's ordered cached bounds.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LinePathSegmentError {
    /// The selected predicate policy could not order an endpoint coordinate.
    PredicateUnresolved,
}

impl std::fmt::Display for LinePathSegmentError {
    /// Describes the coordinate-order blocker encountered during construction.
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str("line-segment endpoint ordering is unresolved")
    }
}

impl std::error::Error for LinePathSegmentError {}

/// Structural snapshots and an axis decision for a closed segment.
///
/// A [`LinePathSegment`] keeps its endpoints and facts together.
/// A detached copy has no source binding. Pass the original endpoints
/// with `segment` when querying incidence. Hyperlimit checks any collapse
/// shortcut against those coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct LinePathSegmentFacts {
    /// Structural facts from `hyperlimit` for the closed segment.
    pub segment: Segment2Facts,
    /// Exact-set facts across all four endpoint coordinates.
    pub endpoint_exact: RealExactSetFacts,
    /// Symbolic families present in endpoint coordinates.
    pub symbolic_dependencies: SymbolicDependencyMask,
    /// Certified order of start against end in x and y. An arrangement
    /// can inherit these orders from a segment after proving incidence
    /// and strictly increasing parameters.
    /// Reversing traversal reverses both comparisons. A collapsed
    /// segment has two ties, even if structural degeneracy is unknown.
    pub endpoint_order: [Ordering; 2],
    /// Constant y selects X, including coincident endpoints. Otherwise
    /// constant x selects Y. A diagonal has no axis.
    pub axis_aligned: Option<Axis>,
    /// Zero displacement gives `Some(true)`, a proved nonzero component
    /// gives `Some(false)`. Structural evidence alone can be inconclusive
    /// even after the bounds were certified.
    pub known_degenerate: Option<bool>,
    /// Structural facts for the segment bounds.
    pub bounds: Aabb2Facts,
}

/// Closed straight path from the first endpoint to the last.
///
/// Construction certifies coordinate orders for the box. Derived equality
/// compares the stored representations, traversal and metadata. Use
/// [`Self::same_endpoints`] for a policy-dependent geometric comparison.
#[derive(Clone, Debug, PartialEq)]
pub struct LinePathSegment {
    /// First endpoint in the declared traversal.
    start: Point2,
    /// Last endpoint in the declared traversal.
    end: Point2,
    /// Componentwise minimum of the certified endpoint coordinates.
    bounds_min: Point2,
    /// Componentwise maximum of the certified endpoint coordinates.
    bounds_max: Point2,
    /// Evidence computed once from these endpoints and bounds.
    facts: LinePathSegmentFacts,
}

impl LinePathSegment {
    /// Stores both endpoints, their componentwise bounds and any certified axis
    /// alignment. Either policy requires proof of each coordinate ordering.
    /// Returns [`LinePathSegmentError::PredicateUnresolved`] if either order
    /// is undecided. Coincident endpoints are admitted.
    pub fn new(
        start: Point2,
        end: Point2,
        policy: PredicatePolicy,
    ) -> Result<Self, LinePathSegmentError> {
        let policy = policy.certified_only();
        let order = coordinate_orders(&start, &end, policy)?;
        Ok(Self::from_orders(start, end, order, policy))
    }

    /// Restrict this segment to two certified incident points in strictly
    /// increasing parameter order. Only arrangement builders with both
    /// proofs may call this. Projection order alone cannot prove incidence.
    ///
    /// Try direct comparisons first. If a small displacement obscures a
    /// coordinate, use Q − P = (t₂ − t₁)(end − start). The positive factor
    /// preserves both coordinate orders, including ties. Recompute all
    /// representation facts from the retained points.
    pub(crate) fn forward_restriction(
        &self,
        start: Point2,
        end: Point2,
        policy: PredicatePolicy,
    ) -> Self {
        let policy = policy.certified_only();
        let order = match coordinate_orders(&start, &end, policy) {
            Ok(order) => order,
            Err(LinePathSegmentError::PredicateUnresolved) => self.facts.endpoint_order,
        };
        Self::from_orders(start, end, order, policy)
    }

    /// Assemble a closed segment from coordinate orders proved for these
    /// endpoints, keeping the traversal even when a bound runs backward.
    fn from_orders(
        start: Point2,
        end: Point2,
        endpoint_order: [Ordering; 2],
        policy: PredicatePolicy,
    ) -> Self {
        let (min_x, max_x) = ordered_pair(&start.x, &end.x, endpoint_order[0]);
        let (min_y, max_y) = ordered_pair(&start.y, &end.y, endpoint_order[1]);
        let bounds_min = Point2::new(min_x, min_y);
        let bounds_max = Point2::new(max_x, max_y);
        let facts = line_segment_facts(
            &start,
            &end,
            &bounds_min,
            &bounds_max,
            endpoint_order,
            policy,
        );
        Self {
            start,
            end,
            bounds_min,
            bounds_max,
            facts,
        }
    }

    /// Return the start point.
    pub const fn start(&self) -> &Point2 {
        &self.start
    }

    /// Return the end point.
    pub const fn end(&self) -> &Point2 {
        &self.end
    }

    /// Return cached structural facts.
    pub const fn facts(&self) -> &LinePathSegmentFacts {
        &self.facts
    }

    /// Return the exact minimum corner of the segment bounds.
    pub const fn bounds_min(&self) -> &Point2 {
        &self.bounds_min
    }

    /// Return the exact maximum corner of the segment bounds.
    pub const fn bounds_max(&self) -> &Point2 {
        &self.bounds_max
    }

    /// Return squared segment length as an exact scalar expression.
    pub fn length_squared(&self) -> Real {
        let dx = self.end.x.clone() - self.start.x.clone();
        let dy = self.end.y.clone() - self.start.y.clone();
        Real::signed_product_sum([true, true], [[&dx, &dx], [&dy, &dy]])
    }

    /// Return exact Euclidean segment length as `sqrt(dx² + dy²)`.
    ///
    /// Accept any retained direction. If the squared length exhausts
    /// sign refinement, [`Real::hypot2`] can recover a zero component or
    /// rational displacements. Propagate failure if the norm remains
    /// unavailable. Point order and incidence require separate predicates.
    pub fn euclidean_length(&self) -> Result<Real, Problem> {
        match self.length_squared().sqrt() {
            Err(Problem::Exhausted) => {
                let delta = self.direction_vector();
                Real::hypot2(&delta.x, &delta.y)
            }
            result => result,
        }
    }

    /// Return the exact tangent vector at the segment start.
    ///
    /// Straight-segment tangents are the retained endpoint displacement
    /// `(end - start)`. The vector is not unit-normalized; this keeps G1
    /// continuity predicates in Yap's exact object layer and avoids square-root
    /// normalization before `hyperlimit`/`hyperpath::tangent` classify joins.
    pub fn start_tangent(&self) -> Point2 {
        self.direction_vector()
    }

    /// Return the exact tangent vector at the segment end.
    pub fn end_tangent(&self) -> Point2 {
        self.direction_vector()
    }

    /// Return the exact directed displacement from start to end.
    pub fn direction_vector(&self) -> Point2 {
        Point2::new(
            self.end.x.clone() - self.start.x.clone(),
            self.end.y.clone() - self.start.y.clone(),
        )
    }

    /// Returns the unsigned displacement along the cached axis, including zero
    /// for a point segment. Returns `None` without a certified axis or order.
    pub fn axis_length(&self, policy: PredicatePolicy) -> Option<Real> {
        let policy = policy.certified_only();
        match self.facts.axis_aligned? {
            Axis::X => absolute_difference(&self.start.x, &self.end.x, policy),
            Axis::Y => absolute_difference(&self.start.y, &self.end.y, policy),
        }
    }

    /// Compare two points by their parameter along this segment.
    ///
    /// Compares the two axial coordinates in traversal order. The caller owns
    /// incidence and finite-domain checks. An absent axis, collapsed segment,
    /// or undecided coordinate order yields [`SegmentParameterOrder::Unknown`].
    pub fn compare_points_along(
        &self,
        first: &Point2,
        second: &Point2,
        policy: PredicatePolicy,
    ) -> SegmentParameterOrder {
        let policy = policy.certified_only();
        let coordinate_order = match self.facts.axis_aligned {
            Some(Axis::X) => compare_reals(&first.x, &second.x, policy).value(),
            Some(Axis::Y) => compare_reals(&first.y, &second.y, policy).value(),
            None => return SegmentParameterOrder::Unknown,
        };
        let Some(ordering) = coordinate_order else {
            return SegmentParameterOrder::Unknown;
        };
        let forward = match self.facts.axis_aligned {
            Some(Axis::X) => compare_reals(&self.start.x, &self.end.x, policy).value(),
            Some(Axis::Y) => compare_reals(&self.start.y, &self.end.y, policy).value(),
            None => None,
        };
        match forward {
            Some(Ordering::Equal) | None => SegmentParameterOrder::Unknown,
            Some(Ordering::Less) => order_to_parameter(ordering),
            Some(Ordering::Greater) => order_to_parameter(ordering.reverse()),
        }
    }

    /// Decide whether the two segments have the same unordered endpoints.
    ///
    /// Check the direct and reversed pairings with certified point predicates.
    /// A match needs both points. A single mismatch rules out a pairing, as
    /// do incompatible coordinate orders established during construction.
    /// A reversal must reverse both orders together. Compatible orders alone
    /// never establish equality.
    ///
    /// If neither pairing settles the question, strict evaluation returns
    /// the remaining uncertainty. A permissive policy may retry unresolved
    /// points in a viable pairing. Keep the returned certainty: an approximate
    /// match cannot establish geometric identity or justify merging sites.
    pub fn same_endpoints(&self, other: &Self, policy: PredicatePolicy) -> PredicateOutcome<bool> {
        let strict = policy.certified_only();
        let compare = |first, last| {
            let start = point2_equal(&self.start, first, strict);
            let end = point2_equal(&self.end, last, strict);
            (start, end)
        };
        let direct = compare(&other.start, &other.end);
        let reverse = compare(&other.end, &other.start);
        let proof = direct.0.and(direct.1).or(reverse.0.and(reverse.1));
        if let PredicateOutcome::Decided { .. } = proof {
            return proof;
        }

        // A point comparison can be inconclusive even when each segment
        // has a certified order at a much smaller scale than the terminal.
        let pairing = |(start, end): (PredicateOutcome<bool>, PredicateOutcome<bool>),
                       order,
                       first,
                       last| {
            let result = start.and(end);
            if let PredicateOutcome::Decided { .. } = result {
                return result;
            }
            if self.facts.endpoint_order != order {
                return PredicateOutcome::decided(false, Certainty::Filtered, Escalation::Filter);
            }
            if strict == policy {
                return result;
            }
            let retry = |outcome, a, b| match outcome {
                PredicateOutcome::Unknown { .. } => point2_equal(a, b, policy),
                decided => decided,
            };
            retry(start, &self.start, first).and(retry(end, &self.end, last))
        };
        let order = other.facts.endpoint_order;
        let same = pairing(direct, order, &other.start, &other.end);
        if same.value() == Some(true) {
            return same;
        }
        same.or(pairing(
            reverse,
            order.map(Ordering::reverse),
            &other.end,
            &other.start,
        ))
    }
}

/// Records endpoint scalar dependencies, certified axial equality, structural
/// degeneracy evidence and the facts for the ordered box. An axis tie prefers X.
fn line_segment_facts(
    start: &Point2,
    end: &Point2,
    bounds_min: &Point2,
    bounds_max: &Point2,
    endpoint_order: [Ordering; 2],
    policy: PredicatePolicy,
) -> LinePathSegmentFacts {
    let segment = segment2_facts(start, end);
    let coordinates = [&start.x, &start.y, &end.x, &end.y];
    let endpoint_exact = Real::exact_set_facts(coordinates);
    let symbolic_dependencies = coordinates
        .into_iter()
        .fold(SymbolicDependencyMask::NONE, |mask, value| {
            mask.union(value.detailed_facts().symbolic.dependencies)
        });
    let axis_aligned = if same_real(&start.y, &end.y, policy)
        .unwrap_or(endpoint_order[1] == Ordering::Equal)
    {
        Some(Axis::X)
    } else if same_real(&start.x, &end.x, policy).unwrap_or(endpoint_order[0] == Ordering::Equal) {
        Some(Axis::Y)
    } else {
        None
    };
    LinePathSegmentFacts {
        segment,
        endpoint_exact,
        symbolic_dependencies,
        endpoint_order,
        axis_aligned,
        known_degenerate: segment.known_degenerate(),
        bounds: aabb2_facts(bounds_min, bounds_max),
    }
}

/// Orders x and y independently and propagates the first undecided comparison.
fn coordinate_orders(
    first: &Point2,
    second: &Point2,
    policy: PredicatePolicy,
) -> Result<[Ordering; 2], LinePathSegmentError> {
    let x_order = compare_reals(&first.x, &second.x, policy)
        .value()
        .ok_or(LinePathSegmentError::PredicateUnresolved)?;
    let y_order = compare_reals(&first.y, &second.y, policy)
        .value()
        .ok_or(LinePathSegmentError::PredicateUnresolved)?;
    Ok([x_order, y_order])
}

/// Clones the coordinates in increasing order according to the supplied proof.
fn ordered_pair(first: &Real, second: &Real, ordering: Ordering) -> (Real, Real) {
    match ordering {
        Ordering::Less | Ordering::Equal => (first.clone(), second.clone()),
        Ordering::Greater => (second.clone(), first.clone()),
    }
}

/// Tests whether a decided coordinate comparison proves equality.
fn same_real(left: &Real, right: &Real, policy: PredicatePolicy) -> Option<bool> {
    compare_reals(left, right, policy)
        .value()
        .map(|ordering| ordering == Ordering::Equal)
}

/// Subtracts the smaller coordinate from the larger or returns no value if ordering is unknown.
fn absolute_difference(left: &Real, right: &Real, policy: PredicatePolicy) -> Option<Real> {
    match compare_reals(left, right, policy).value()? {
        Ordering::Less | Ordering::Equal => Some(right.clone() - left.clone()),
        Ordering::Greater => Some(left.clone() - right.clone()),
    }
}

/// Maps an ordering already expressed in traversal direction to the public result.
fn order_to_parameter(ordering: Ordering) -> SegmentParameterOrder {
    match ordering {
        Ordering::Less => SegmentParameterOrder::Before,
        Ordering::Equal => SegmentParameterOrder::Equal,
        Ordering::Greater => SegmentParameterOrder::After,
    }
}

/// Maps a policy-selected sign to the scalar vocabulary used by PCB classifiers.
/// An undecided result has no sign, and this helper does not retain certainty.
pub(crate) fn real_sign_with_policy(value: &Real, policy: PredicatePolicy) -> Option<RealSign> {
    classify_real_sign(value, policy)
        .value()
        .map(|sign| match sign {
            Sign::Negative => RealSign::Negative,
            Sign::Zero => RealSign::Zero,
            Sign::Positive => RealSign::Positive,
        })
}

/// Regression tests for exact segment metrics.
#[cfg(test)]
mod tests {
    use super::*;

    /// The two displacements equal 2⁻¹⁵⁰⁰. Reversing the endpoints must
    /// preserve the positive diagonal length even when direct squaring
    /// leaves the radicand sign unresolved.
    #[test]
    fn diagonal_segment_recovers_hidden_rational_lengths() {
        let angle = Real::new(hyperreal::Rational::fraction(1, 10_000).unwrap()).to_radians();
        let (s, c) = (angle.clone().sin(), angle.cos());
        let step = Real::from(2).powi_i64(-1500).unwrap();
        let far = &s * &s + &c * &c + step.clone();
        let mut ends = [
            Point2::new(Real::one(), Real::one()),
            Point2::new(far.clone(), far),
        ];
        let expected = step * Real::from(2).sqrt().unwrap();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            for _ in 0..2 {
                let segment =
                    LinePathSegment::new(ends[0].clone(), ends[1].clone(), policy).unwrap();
                assert_eq!(segment.euclidean_length().unwrap(), expected);
                assert_eq!(segment.axis_length(policy), None);
                ends.reverse();
            }
        }
    }

    #[test]
    /// Checks the Euclidean hypotenuse of a 3–4–5 segment and refusal of the axis-only metric.
    fn diagonal_segment_retains_exact_euclidean_length_without_axis_promotion() {
        let segment = LinePathSegment::new(
            Point2::new(Real::zero(), Real::zero()),
            Point2::new(Real::from(3), Real::from(4)),
            PredicatePolicy::STRICT,
        )
        .unwrap();

        assert_eq!(segment.facts().axis_aligned, None);
        assert_eq!(segment.axis_length(PredicatePolicy::STRICT), None);
        assert_eq!(segment.euclidean_length().unwrap(), Real::from(5));
    }
}
