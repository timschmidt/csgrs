//! Borrowed-coordinate predicates for closed 2D and 3D axis-aligned boxes.
//!
//! This module supplies decisions rather than a bounding-box storage type.
//! General point/intersection queries normalize each axis through comparisons;
//! APIs named ordered require the caller to supply ordered endpoints and do not
//! validate that precondition. Collapsed boxes remain geometric sets, not an
//! empty-box encoding. Relative interior has a separate 3D predicate.
//!
//! Selected paths first borrow structurally available rational coordinates and
//! return Exact/Exact results. Generic paths consume comparisons under the
//! supplied policy. Decided results retain the weakest certainty and highest-ranked
//! stage consumed. Ordered box pairs and ordered 2D point tests can
//! reject on a later comparison after an earlier Unknown. Normalizing
//! classifiers stop at the first rejection or Unknown.
//! Approximate results retain their qualification without strict-first replay.
//!
//! A box decision can reject geometry only with admissible certainty and valid
//! enclosing bounds; overlap does not establish contact of the bounded objects.
//! Both intersection classifiers retain zero extents from interval normalization
//! so a contained point or segment cannot establish full-dimensional overlap.

use crate::classify::{
    Aabb2Intersection, Aabb2PointLocation, Aabb3Intersection, Aabb3PointLocation,
    ClosedIntervalIntersection, RealIntervalLocation,
};
use crate::geometry::{Point2, Point3};
use crate::predicate::PredicatePolicy;
use crate::predicate::{Certainty, Escalation, PredicateOutcome};
use crate::predicates::decision::{DecisionTrace, UnknownDecision, decided};
use crate::predicates::interval::{
    classify_closed_interval_intersection_with_extent_policy,
    classify_real_closed_interval_with_policy,
};
use crate::predicates::order::compare_reals_with_policy;
use core::cmp::Ordering;
use hyperreal::Real;

/// Test inclusive point membership in an ordered 2D box without building Point2 values.
///
/// Require `min[axis] <= max[axis]`; endpoint order is neither normalized nor
/// validated. If every coordinate exposes a borrowed rational, use rational
/// comparisons with an Exact/Exact receipt. Otherwise compare point to minimum
/// then maximum on x before y. A strict separation settles exclusion even
/// after an unresolved comparison. Otherwise the first Unknown survives.
/// Successful paths retain all consumed comparison qualification.
#[inline]
pub fn point_in_ordered_aabb2_coordinates_with_policy(
    min: [&Real; 2],
    max: [&Real; 2],
    point: [&Real; 2],
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    if let (Some(min), Some(max), Some(point)) = (
        exact_rational_coordinates2(min),
        exact_rational_coordinates2(max),
        exact_rational_coordinates2(point),
    ) {
        crate::trace_dispatch!(
            "hyperlimit",
            "point_in_ordered_aabb2_coordinates",
            "exact-rational"
        );
        let inside = (0..2).all(|axis| min[axis] <= point[axis] && point[axis] <= max[axis]);
        return PredicateOutcome::decided(inside, Certainty::Exact, Escalation::Exact);
    }

    ordered_planar_tests(
        [
            (point[0], min[0], Ordering::Less),
            (point[0], max[0], Ordering::Greater),
            (point[1], min[1], Ordering::Less),
            (point[1], max[1], Ordering::Greater),
        ],
        policy,
    )
}

/// Test inclusive intersection of two ordered 2D boxes from borrowed coordinates.
///
/// Both endpoint pairs must be ordered on each axis; this is not checked.
/// Edge/corner contact counts. A fully borrowed-rational path returns Exact/Exact.
/// Otherwise test first maximum against second minimum, then second maximum
/// against first minimum, on x before y. Stop at the first separation.
/// Otherwise return the first Unknown or join all consumed receipts.
#[inline]
pub fn ordered_aabb2s_intersect_coordinates_with_policy(
    first_min: [&Real; 2],
    first_max: [&Real; 2],
    second_min: [&Real; 2],
    second_max: [&Real; 2],
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    if let (Some(first_min), Some(first_max), Some(second_min), Some(second_max)) = (
        exact_rational_coordinates2(first_min),
        exact_rational_coordinates2(first_max),
        exact_rational_coordinates2(second_min),
        exact_rational_coordinates2(second_max),
    ) {
        crate::trace_dispatch!(
            "hyperlimit",
            "ordered_aabb2s_intersect_coordinates",
            "exact-rational"
        );
        let intersects = (0..2)
            .all(|axis| first_max[axis] >= second_min[axis] && second_max[axis] >= first_min[axis]);
        return PredicateOutcome::decided(intersects, Certainty::Exact, Escalation::Exact);
    }

    ordered_planar_tests(
        [
            (first_max[0], second_min[0], Ordering::Less),
            (second_max[0], first_min[0], Ordering::Less),
            (first_max[1], second_min[1], Ordering::Less),
            (second_max[1], first_min[1], Ordering::Less),
        ],
        policy,
    )
}

/// Test the four necessary inequalities in caller order. The third entry
/// in each tuple is the ordering that disproves membership or intersection.
/// A single disproof suffices. Acceptance requires all four comparisons.
fn ordered_planar_tests(
    comparisons: [(&Real, &Real, Ordering); 4],
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    let mut trace = DecisionTrace::default();
    let mut unresolved = None;
    for (left, right, rejecting) in comparisons {
        match decided(compare_aabb_reals(left, right, policy), &mut trace) {
            Ok(ordering) if ordering == rejecting => {
                return PredicateOutcome::decided(false, trace.certainty, trace.stage);
            }
            Ok(_) => {}
            Err(unknown) => {
                unresolved.get_or_insert(unknown);
            }
        }
    }
    match unresolved {
        Some(unknown) => unknown.into_outcome(),
        None => PredicateOutcome::decided(true, trace.certainty, trace.stage),
    }
}

/// Classify a point in the closed box spanned by either ordering of two corners.
///
/// Normalize and classify the x interval, then y. The first outside or Unknown
/// result stops evaluation. A retained endpoint label on either axis yields
/// Boundary, otherwise Inside; points on collapsed boxes are therefore Boundary.
/// All consumed decisions follow `policy`, and their joined receipt can be
/// approximate. This tests box membership, not the geometry enclosed by a bound.
pub fn classify_point_aabb2_with_policy(
    min: &Point2,
    max: &Point2,
    point: &Point2,
    policy: PredicatePolicy,
) -> PredicateOutcome<Aabb2PointLocation> {
    let mut trace = DecisionTrace::default();

    let x = match decided(
        classify_real_closed_interval_with_policy(&point.x, &min.x, &max.x, policy),
        &mut trace,
    ) {
        Ok(location) => location,
        Err(unknown) => return unknown.into_outcome(),
    };
    if !x.is_inside_or_boundary() {
        return PredicateOutcome::decided(
            Aabb2PointLocation::Outside,
            trace.certainty,
            trace.stage,
        );
    }

    let y = match decided(
        classify_real_closed_interval_with_policy(&point.y, &min.y, &max.y, policy),
        &mut trace,
    ) {
        Ok(location) => location,
        Err(unknown) => return unknown.into_outcome(),
    };
    if !y.is_inside_or_boundary() {
        return PredicateOutcome::decided(
            Aabb2PointLocation::Outside,
            trace.certainty,
            trace.stage,
        );
    }

    let location = if is_interval_boundary(x) || is_interval_boundary(y) {
        Aabb2PointLocation::Boundary
    } else {
        Aabb2PointLocation::Inside
    };
    PredicateOutcome::decided(location, trace.certainty, trace.stage)
}

/// Map 2D box Inside/Boundary to true, retaining the classifier's receipt or Unknown.
///
/// Corners may be reversed; normalization belongs to the delegated classifier.
pub fn point_in_aabb2_with_policy(
    min: &Point2,
    max: &Point2,
    point: &Point2,
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    match classify_point_aabb2_with_policy(min, max, point, policy) {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => PredicateOutcome::decided(value.is_inside_or_boundary(), certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Test the query against the inclusive coordinate bounds of three planar points.
///
/// Borrow minima/maxima on x first and test membership before doing any y bounds.
/// For each axis, visit b then c, comparing against the current minimum then
/// maximum. With approximate extrema, compare the query with the original
/// coordinates instead. Exclusion needs three strict comparisons on the
/// same side. Unknown exits immediately, including during extent selection.
/// All extent-selection and interval receipts are joined, including approximation.
/// Degenerate triples are allowed. True only establishes bounding-box membership,
/// not triangle membership; no orientation or incidence decision is performed.
pub fn point_in_triangle2_aabb_with_policy(
    a: &Point2,
    b: &Point2,
    c: &Point2,
    point: &Point2,
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    let mut trace = DecisionTrace::default();

    for (first, second, third, value) in
        [(&a.x, &b.x, &c.x, &point.x), (&a.y, &b.y, &c.y, &point.y)]
    {
        match decided(
            triangle_projection_contains(first, second, third, value, policy),
            &mut trace,
        ) {
            Ok(false) => return PredicateOutcome::decided(false, trace.certainty, trace.stage),
            Ok(true) => {}
            Err(unknown) => return unknown.into_outcome(),
        }
    }
    PredicateOutcome::decided(true, trace.certainty, trace.stage)
}

/// Test one projection with its own extent receipt. A terminal tie on x
/// cannot affect the choice of algorithm on y. For qualified extrema,
/// equality or coordinates on both sides witness inclusive membership.
fn triangle_projection_contains(
    first: &Real,
    second: &Real,
    third: &Real,
    value: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    let mut trace = DecisionTrace::default();
    let (min, max) = match min_max3(first, second, third, policy, &mut trace) {
        Ok(bounds) => bounds,
        Err(unknown) => return unknown.into_outcome(),
    };
    if trace.certainty == Certainty::Approximate {
        let mut side = None;
        for coordinate in [first, second, third] {
            match decided(
                compare_reals_with_policy(value, coordinate, policy),
                &mut trace,
            ) {
                Ok(order) if order == Ordering::Equal || side.is_some_and(|s| s != order) => {
                    return PredicateOutcome::decided(true, trace.certainty, trace.stage);
                }
                Ok(order) => side = Some(order),
                Err(unknown) => return unknown.into_outcome(),
            }
        }
        return PredicateOutcome::decided(false, trace.certainty, trace.stage);
    }
    match decided(
        classify_real_closed_interval_with_policy(value, min, max, policy),
        &mut trace,
    ) {
        Ok(location) => PredicateOutcome::decided(
            location.is_inside_or_boundary(),
            trace.certainty,
            trace.stage,
        ),
        Err(unknown) => unknown.into_outcome(),
    }
}

/// Classify point membership in a closed 3D box with per-axis corner normalization.
///
/// If all nine coordinates expose borrowed rationals, compare them directly and
/// return Exact/Exact. Otherwise classify intervals in x/y/z order under policy.
/// Stop at the first Outside or Unknown; if all axes contain the point, any endpoint
/// match yields Boundary, otherwise Inside. Collapsed-axis membership is Boundary,
/// not relative interior. The generic result retains its weakest consumed certainty
/// and highest-ranked stage.
pub fn classify_point_aabb3_with_policy(
    min: &Point3,
    max: &Point3,
    point: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<Aabb3PointLocation> {
    if let (Some(min), Some(max), Some(point)) = (
        exact_rational_coordinates3([&min.x, &min.y, &min.z]),
        exact_rational_coordinates3([&max.x, &max.y, &max.z]),
        exact_rational_coordinates3([&point.x, &point.y, &point.z]),
    ) {
        crate::trace_dispatch!("hyperlimit", "classify_point_aabb3", "exact-rational");
        let mut boundary = false;
        for axis in 0..3 {
            let (lower, upper) = if min[axis] <= max[axis] {
                (min[axis], max[axis])
            } else {
                (max[axis], min[axis])
            };
            if point[axis] < lower || point[axis] > upper {
                return PredicateOutcome::decided(
                    Aabb3PointLocation::Outside,
                    Certainty::Exact,
                    Escalation::Exact,
                );
            }
            boundary |= point[axis] == lower || point[axis] == upper;
        }
        return PredicateOutcome::decided(
            if boundary {
                Aabb3PointLocation::Boundary
            } else {
                Aabb3PointLocation::Inside
            },
            Certainty::Exact,
            Escalation::Exact,
        );
    }

    let mut trace = DecisionTrace::default();

    let x = match decided(
        classify_real_closed_interval_with_policy(&point.x, &min.x, &max.x, policy),
        &mut trace,
    ) {
        Ok(location) => location,
        Err(unknown) => return unknown.into_outcome(),
    };
    if !x.is_inside_or_boundary() {
        return PredicateOutcome::decided(
            Aabb3PointLocation::Outside,
            trace.certainty,
            trace.stage,
        );
    }

    let y = match decided(
        classify_real_closed_interval_with_policy(&point.y, &min.y, &max.y, policy),
        &mut trace,
    ) {
        Ok(location) => location,
        Err(unknown) => return unknown.into_outcome(),
    };
    if !y.is_inside_or_boundary() {
        return PredicateOutcome::decided(
            Aabb3PointLocation::Outside,
            trace.certainty,
            trace.stage,
        );
    }

    let z = match decided(
        classify_real_closed_interval_with_policy(&point.z, &min.z, &max.z, policy),
        &mut trace,
    ) {
        Ok(location) => location,
        Err(unknown) => return unknown.into_outcome(),
    };
    if !z.is_inside_or_boundary() {
        return PredicateOutcome::decided(
            Aabb3PointLocation::Outside,
            trace.certainty,
            trace.stage,
        );
    }

    let location = if is_interval_boundary(x) || is_interval_boundary(y) || is_interval_boundary(z)
    {
        Aabb3PointLocation::Boundary
    } else {
        Aabb3PointLocation::Inside
    };
    PredicateOutcome::decided(location, trace.certainty, trace.stage)
}

/// Test relative interior of an ordered box, including lower-dimensional cells.
///
/// Require ordered endpoints; the precondition is not validated or normalized.
/// Positive-width axes require strict interior membership, while zero-width axes
/// require equality. Thus a point box contains its point in relative interior.
/// Borrowed-rational coordinates use direct comparisons and Exact/Exact receipts.
/// The generic path visits x/y/z, compares extent first, then checks the equality
/// or open-interval condition. The first false or Unknown returns; all consumed
/// certainty/stages are joined, so terminal extent equality remains approximate.
#[inline]
pub fn point_in_ordered_aabb3_relative_interior_with_policy(
    min: &Point3,
    max: &Point3,
    point: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    let min = [&min.x, &min.y, &min.z];
    let max = [&max.x, &max.y, &max.z];
    let point = [&point.x, &point.y, &point.z];

    if let (Some(min), Some(max), Some(point)) = (
        exact_rational_coordinates3(min),
        exact_rational_coordinates3(max),
        exact_rational_coordinates3(point),
    ) {
        crate::trace_dispatch!(
            "hyperlimit",
            "point_in_ordered_aabb3_relative_interior",
            "exact-rational"
        );
        let inside = (0..3).all(|axis| {
            if min[axis] == max[axis] {
                point[axis] == min[axis]
            } else {
                min[axis] < point[axis] && point[axis] < max[axis]
            }
        });
        return PredicateOutcome::decided(inside, Certainty::Exact, Escalation::Exact);
    }

    let mut trace = DecisionTrace::default();
    for axis in 0..3 {
        let extent = match decided(
            compare_reals_with_policy(min[axis], max[axis], policy),
            &mut trace,
        ) {
            Ok(ordering) => ordering,
            Err(unknown) => return unknown.into_outcome(),
        };
        if extent == Ordering::Equal {
            let on_axis = match decided(
                compare_reals_with_policy(point[axis], min[axis], policy),
                &mut trace,
            ) {
                Ok(ordering) => ordering == Ordering::Equal,
                Err(unknown) => return unknown.into_outcome(),
            };
            if !on_axis {
                return PredicateOutcome::decided(false, trace.certainty, trace.stage);
            }
            continue;
        }

        let above_minimum = match decided(
            compare_reals_with_policy(point[axis], min[axis], policy),
            &mut trace,
        ) {
            Ok(ordering) => ordering == Ordering::Greater,
            Err(unknown) => return unknown.into_outcome(),
        };
        if !above_minimum {
            return PredicateOutcome::decided(false, trace.certainty, trace.stage);
        }
        let below_maximum = match decided(
            compare_reals_with_policy(point[axis], max[axis], policy),
            &mut trace,
        ) {
            Ok(ordering) => ordering == Ordering::Less,
            Err(unknown) => return unknown.into_outcome(),
        };
        if !below_maximum {
            return PredicateOutcome::decided(false, trace.certainty, trace.stage);
        }
    }
    PredicateOutcome::decided(true, trace.certainty, trace.stage)
}

/// Map 3D box Inside/Boundary to true without discarding its receipt or Unknown.
///
/// The delegated classifier handles reversed corners and collapsed axes.
pub fn point_in_aabb3_with_policy(
    min: &Point3,
    max: &Point3,
    point: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    match classify_point_aabb3_with_policy(min, max, point, policy) {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => PredicateOutcome::decided(value.is_inside_or_boundary(), certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Classify two closed 2D boxes with either ordering of each pair of endpoints.
///
/// Order the current endpoints on x, then y. Stop at the first separation
/// or unresolved comparison. Ordering also detects zero width or height,
/// so no separate displacement or structural area query is needed.
///
/// If both axes meet, endpoint contact or a collapsed axis gives
/// [`Touching`](Aabb2Intersection::Touching), even for a point or segment
/// strictly inside the other box. Otherwise the intersection has positive
/// area. A decision retains the weakest certainty and highest-ranked stage
/// consumed. Only certified overlap proves positive area.
pub fn classify_aabb2_intersection_with_policy(
    first_min: &Point2,
    first_max: &Point2,
    second_min: &Point2,
    second_max: &Point2,
    policy: PredicatePolicy,
) -> PredicateOutcome<Aabb2Intersection> {
    let mut trace = DecisionTrace::default();

    let (x, x_zero_extent) = match decided(
        classify_closed_interval_intersection_with_extent_policy(
            &first_min.x,
            &first_max.x,
            &second_min.x,
            &second_max.x,
            policy,
        ),
        &mut trace,
    ) {
        Ok(intersection) => intersection,
        Err(unknown) => return unknown.into_outcome(),
    };
    if x == ClosedIntervalIntersection::Disjoint {
        return PredicateOutcome::decided(
            Aabb2Intersection::Disjoint,
            trace.certainty,
            trace.stage,
        );
    }

    let (y, y_zero_extent) = match decided(
        classify_closed_interval_intersection_with_extent_policy(
            &first_min.y,
            &first_max.y,
            &second_min.y,
            &second_max.y,
            policy,
        ),
        &mut trace,
    ) {
        Ok(intersection) => intersection,
        Err(unknown) => return unknown.into_outcome(),
    };
    if y == ClosedIntervalIntersection::Disjoint {
        return PredicateOutcome::decided(
            Aabb2Intersection::Disjoint,
            trace.certainty,
            trace.stage,
        );
    }

    let relation = if x == ClosedIntervalIntersection::Touching
        || y == ClosedIntervalIntersection::Touching
        || x_zero_extent
        || y_zero_extent
    {
        Aabb2Intersection::Touching
    } else {
        Aabb2Intersection::Overlapping
    };
    PredicateOutcome::decided(relation, trace.certainty, trace.stage)
}

/// Map both non-Disjoint 2D box relations to true, preserving receipt or Unknown.
///
/// This inclusive test uses general corner normalization and includes collapsed
/// point/segment boxes. It does not require positive intersection area.
pub fn aabb2s_intersect_with_policy(
    first_min: &Point2,
    first_max: &Point2,
    second_min: &Point2,
    second_max: &Point2,
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    match classify_aabb2_intersection_with_policy(
        first_min, first_max, second_min, second_max, policy,
    ) {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => PredicateOutcome::decided(value.intersects(), certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Classify two closed 3D boxes, including contact on collapsed axes.
///
/// Normalize both corner pairs on each axis. A fully borrowed-rational path returns
/// Exact/Exact after direct comparisons. Otherwise visit x/y/z interval queries,
/// retaining their zero-extent flags as well as their relations and receipts.
/// The first separation or Unknown stops evaluation. If all axes meet, endpoint
/// contact or any zero-width input axis yields Touching; otherwise Overlapping.
/// With certified comparisons this distinguishes zero from positive intersection
/// volume. Approximate comparisons qualify the result. For enclosing bounds,
/// non-Disjoint remains only a candidate for the objects' narrow-phase query.
pub fn classify_aabb3_intersection_with_policy(
    first_min: &Point3,
    first_max: &Point3,
    second_min: &Point3,
    second_max: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<Aabb3Intersection> {
    if let (Some(first_min), Some(first_max), Some(second_min), Some(second_max)) = (
        exact_rational_coordinates3([&first_min.x, &first_min.y, &first_min.z]),
        exact_rational_coordinates3([&first_max.x, &first_max.y, &first_max.z]),
        exact_rational_coordinates3([&second_min.x, &second_min.y, &second_min.z]),
        exact_rational_coordinates3([&second_max.x, &second_max.y, &second_max.z]),
    ) {
        crate::trace_dispatch!(
            "hyperlimit",
            "classify_aabb3_intersection",
            "exact-rational"
        );
        let mut touching = false;
        for axis in 0..3 {
            let (first_lower, first_upper) = if first_min[axis] <= first_max[axis] {
                (first_min[axis], first_max[axis])
            } else {
                (first_max[axis], first_min[axis])
            };
            let (second_lower, second_upper) = if second_min[axis] <= second_max[axis] {
                (second_min[axis], second_max[axis])
            } else {
                (second_max[axis], second_min[axis])
            };
            if first_upper < second_lower || second_upper < first_lower {
                return PredicateOutcome::decided(
                    Aabb3Intersection::Disjoint,
                    Certainty::Exact,
                    Escalation::Exact,
                );
            }
            touching |= first_upper == second_lower
                || second_upper == first_lower
                || first_lower == first_upper
                || second_lower == second_upper;
        }
        return PredicateOutcome::decided(
            if touching {
                Aabb3Intersection::Touching
            } else {
                Aabb3Intersection::Overlapping
            },
            Certainty::Exact,
            Escalation::Exact,
        );
    }

    let mut trace = DecisionTrace::default();

    let (x, x_zero_extent) = match decided(
        classify_closed_interval_intersection_with_extent_policy(
            &first_min.x,
            &first_max.x,
            &second_min.x,
            &second_max.x,
            policy,
        ),
        &mut trace,
    ) {
        Ok(intersection) => intersection,
        Err(unknown) => return unknown.into_outcome(),
    };
    if x == ClosedIntervalIntersection::Disjoint {
        return PredicateOutcome::decided(
            Aabb3Intersection::Disjoint,
            trace.certainty,
            trace.stage,
        );
    }

    let (y, y_zero_extent) = match decided(
        classify_closed_interval_intersection_with_extent_policy(
            &first_min.y,
            &first_max.y,
            &second_min.y,
            &second_max.y,
            policy,
        ),
        &mut trace,
    ) {
        Ok(intersection) => intersection,
        Err(unknown) => return unknown.into_outcome(),
    };
    if y == ClosedIntervalIntersection::Disjoint {
        return PredicateOutcome::decided(
            Aabb3Intersection::Disjoint,
            trace.certainty,
            trace.stage,
        );
    }

    let (z, z_zero_extent) = match decided(
        classify_closed_interval_intersection_with_extent_policy(
            &first_min.z,
            &first_max.z,
            &second_min.z,
            &second_max.z,
            policy,
        ),
        &mut trace,
    ) {
        Ok(intersection) => intersection,
        Err(unknown) => return unknown.into_outcome(),
    };
    if z == ClosedIntervalIntersection::Disjoint {
        return PredicateOutcome::decided(
            Aabb3Intersection::Disjoint,
            trace.certainty,
            trace.stage,
        );
    }

    let zero_extent_input = x_zero_extent || y_zero_extent || z_zero_extent;
    let relation = if x == ClosedIntervalIntersection::Touching
        || y == ClosedIntervalIntersection::Touching
        || z == ClosedIntervalIntersection::Touching
        || zero_extent_input
    {
        Aabb3Intersection::Touching
    } else {
        Aabb3Intersection::Overlapping
    };
    PredicateOutcome::decided(relation, trace.certainty, trace.stage)
}

/// Borrow two ordered point-corner pairs and test inclusive 3D box intersection.
///
/// Both boxes must already have ordered endpoints on every axis. Delegate to the
/// coordinate form without cloning corners, preserving its outcome and receipt.
#[inline]
pub fn ordered_aabb3s_intersect_with_policy(
    first_min: &Point3,
    first_max: &Point3,
    second_min: &Point3,
    second_max: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    ordered_aabb3s_intersect_coordinates_with_policy(
        [&first_min.x, &first_min.y, &first_min.z],
        [&first_max.x, &first_max.y, &first_max.z],
        [&second_min.x, &second_min.y, &second_min.z],
        [&second_max.x, &second_max.y, &second_max.z],
        policy,
    )
}

/// Test inclusive intersection of ordered 3D boxes using borrowed coordinate arrays.
///
/// Both endpoint pairs must be ordered; no normalization or order validation occurs.
/// Direct rational comparisons return Exact/Exact. Otherwise visit x/y/z and test
/// first maximum against second minimum before second maximum against first minimum.
/// A strict separation settles disjointness even after an unresolved comparison.
/// Without a separation, return the first unresolved request if any.
/// Touching and collapsed intersections count as true.
#[inline]
pub fn ordered_aabb3s_intersect_coordinates_with_policy(
    first_min: [&Real; 3],
    first_max: [&Real; 3],
    second_min: [&Real; 3],
    second_max: [&Real; 3],
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    ordered_aabb3_pairwise_relation(
        first_min,
        first_max,
        second_min,
        second_max,
        policy,
        OrderedAabb3Relation::Intersects,
    )
}

/// Test inclusive containment of one ordered 3D box by another.
///
/// Require both min/max pairs ordered on every axis; this is not validated.
/// The rational path returns Exact/Exact. Otherwise, in x/y/z order, reject when
/// outer minimum is greater than inner minimum or outer maximum is less than inner
/// maximum. A failed inclusion settles the result even if another comparison
/// was unresolved. Otherwise the first unresolved request survives. Decided
/// outcomes retain joined qualification. Equal faces and contained
/// lower-dimensional boxes are allowed.
#[inline]
pub fn ordered_aabb3_contains_with_policy(
    outer_min: &Point3,
    outer_max: &Point3,
    inner_min: &Point3,
    inner_max: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    ordered_aabb3_pairwise_relation(
        [&outer_min.x, &outer_min.y, &outer_min.z],
        [&outer_max.x, &outer_max.y, &outer_max.z],
        [&inner_min.x, &inner_min.y, &inner_min.z],
        [&inner_max.x, &inner_max.y, &inner_max.z],
        policy,
        OrderedAabb3Relation::Contains,
    )
}

/// Select the comparison schedule for ordered 3D box overlap or containment.
#[derive(Clone, Copy)]
enum OrderedAabb3Relation {
    /// Require opposing face intervals to meet on every axis.
    Intersects,
    /// Require the first box to contain the second on every axis.
    Contains,
}

/// Share rational borrowing and ordered-axis traversal for two relation schedules.
///
/// Endpoints are trusted ordered. Intersects compares opposing faces; Contains
/// compares corresponding minima then maxima. Rational borrowing succeeds only
/// for the complete coordinate tuple. The generic path uses a non-inlined scalar
/// comparison boundary. Each of the six inequalities is necessary. A single
/// rejection settles the conjunction, even if another inequality lacks a
/// proof. Test each at most once and join all consumed decisions.
#[inline]
fn ordered_aabb3_pairwise_relation(
    first_min: [&Real; 3],
    first_max: [&Real; 3],
    second_min: [&Real; 3],
    second_max: [&Real; 3],
    policy: PredicatePolicy,
    relation: OrderedAabb3Relation,
) -> PredicateOutcome<bool> {
    if let (Some(first_min), Some(first_max), Some(second_min), Some(second_max)) = (
        exact_rational_coordinates3(first_min),
        exact_rational_coordinates3(first_max),
        exact_rational_coordinates3(second_min),
        exact_rational_coordinates3(second_max),
    ) {
        crate::trace_dispatch!("hyperlimit", "ordered_aabb3_relation", "exact-rational");
        let value = match relation {
            OrderedAabb3Relation::Intersects => (0..3).all(|axis| {
                first_max[axis] >= second_min[axis] && second_max[axis] >= first_min[axis]
            }),
            OrderedAabb3Relation::Contains => (0..3).all(|axis| {
                first_min[axis] <= second_min[axis] && first_max[axis] >= second_max[axis]
            }),
        };
        return PredicateOutcome::decided(value, Certainty::Exact, Escalation::Exact);
    }

    let mut trace = DecisionTrace::default();
    let mut unresolved = None;
    for axis in 0..3 {
        let comparisons = match relation {
            OrderedAabb3Relation::Intersects => [
                (first_max[axis], second_min[axis], Ordering::Less),
                (second_max[axis], first_min[axis], Ordering::Less),
            ],
            OrderedAabb3Relation::Contains => [
                (first_min[axis], second_min[axis], Ordering::Greater),
                (first_max[axis], second_max[axis], Ordering::Less),
            ],
        };
        for (left, right, rejecting_ordering) in comparisons {
            match decided(compare_aabb_reals(left, right, policy), &mut trace) {
                Ok(ordering) if ordering == rejecting_ordering => {
                    return PredicateOutcome::decided(false, trace.certainty, trace.stage);
                }
                Ok(_) => {}
                Err(unknown) => {
                    unresolved.get_or_insert(unknown);
                }
            }
        }
    }
    match unresolved {
        Some(unknown) => unknown.into_outcome(),
        None => PredicateOutcome::decided(true, trace.certainty, trace.stage),
    }
}

/// Forward policy-controlled comparison through a deliberately non-inlined boundary.
///
/// This keeps the full scalar cascade out of each comparison site in the ordered
/// box loop. The boundary is a code-layout choice; it changes neither the delegated
/// value nor its receipt, and does not itself establish a performance measurement.
#[inline(never)]
fn compare_aabb_reals(
    left: &Real,
    right: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<Ordering> {
    // Keep the complete comparison cascade behind one stable call boundary.
    // Otherwise consumer-side inlining can expand it into the six-comparison
    // AABB loop, increasing broad-phase instructions and linked code.
    compare_reals_with_policy(left, right, policy)
}

/// Map Touching/Overlapping 3D boxes to true, retaining the classifier's receipt.
///
/// General corner normalization and zero-width axes are handled by the classifier;
/// Unknown remains Unknown rather than being coerced to a boolean.
pub fn aabb3s_intersect_with_policy(
    first_min: &Point3,
    first_max: &Point3,
    second_min: &Point3,
    second_max: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<bool> {
    match classify_aabb3_intersection_with_policy(
        first_min, first_max, second_min, second_max, policy,
    ) {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => PredicateOutcome::decided(value.intersects(), certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Recognize either endpoint label, excluding interval interior and exterior labels.
fn is_interval_boundary(location: RealIntervalLocation) -> bool {
    matches!(
        location,
        RealIntervalLocation::AtLowerEndpoint | RealIntervalLocation::AtUpperEndpoint
    )
}

/// Borrow both structurally available rational coordinates, or return None.
///
/// This uses `Real::exact_rational_ref`, not general symbolic rational reduction.
/// It does not clone or round coordinates; rational arithmetic may still have
/// variable cost, including for lazy rational storage.
#[inline]
fn exact_rational_coordinates2(coordinates: [&Real; 2]) -> Option<[&hyperreal::Rational; 2]> {
    let [Some(x), Some(y)] = coordinates.map(Real::exact_rational_ref) else {
        return None;
    };
    Some([x, y])
}

/// Borrow all three structurally available rationals, declining if any is unavailable.
///
/// Symbolic values remain on the Real comparison path even when another reducer
/// could prove them rational. No conversion, rounding, or denominator normalization
/// is forced by this coordinate-borrowing helper.
#[inline]
fn exact_rational_coordinates3(coordinates: [&Real; 3]) -> Option<[&hyperreal::Rational; 3]> {
    let [Some(x), Some(y), Some(z)] = coordinates.map(Real::exact_rational_ref) else {
        return None;
    };
    Some([x, y, z])
}

/// Borrow extrema by comparing second then third against the evolving bounds.
///
/// Each value is compared with the current minimum before the current maximum.
/// Ties retain the earlier reference. Decided comparisons update the caller's trace;
/// Unknown returns immediately, leaving any prior trace updates intact.
fn min_max3<'a>(
    first: &'a hyperreal::Real,
    second: &'a hyperreal::Real,
    third: &'a hyperreal::Real,
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Result<(&'a hyperreal::Real, &'a hyperreal::Real), UnknownDecision> {
    let (mut min, mut max) = (first, first);
    for value in [second, third] {
        if decided(compare_reals_with_policy(value, min, policy), trace)? == Ordering::Less {
            min = value;
        }
        if decided(compare_reals_with_policy(value, max, policy), trace)? == Ordering::Greater {
            max = value;
        }
    }
    Ok((min, max))
}

/// Finite box-relation, rational/symbolic, policy-qualification, and receipt-join controls.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::predicate::RefinementNeed;
    use crate::predicates::decision::{certainty_rank, max_certainty, max_stage, stage_rank};

    /// Approximation-permitted policy used by rational controls and explicit terminal cases.
    const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

    /// Assert the normalized trigonometric identity, then return a harder angle-addition zero.
    fn terminally_unresolved_zero() -> Real {
        let original = crate::test_support::unit_circle_zero();
        // Preserve the original identity as a newly certified proof case.
        assert_eq!(
            original.exact_rational_normal_form(),
            Some(hyperreal::Rational::zero())
        );
        // A separate angle-addition identity retains the terminal-policy control.
        crate::test_support::terminally_unresolved_zero()
    }

    /// Construct an exact integer scalar for box fixtures.
    fn real(value: i32) -> Real {
        Real::from(value)
    }

    /// Construct an exact integer-coordinate planar fixture point.
    fn p2(x: i32, y: i32) -> Point2 {
        Point2::new(hyperreal::Real::from(x), hyperreal::Real::from(y))
    }

    /// Construct an exact integer-coordinate spatial fixture point.
    fn p3(x: i32, y: i32, z: i32) -> Point3 {
        Point3::new(
            hyperreal::Real::from(x),
            hyperreal::Real::from(y),
            hyperreal::Real::from(z),
        )
    }

    /// Translate an integer by pi to keep fixture coordinates on the symbolic path.
    fn symbolic(value: i32) -> Real {
        Real::pi() + Real::from(value)
    }

    /// Translate both integer coordinates by pi for planar comparison fixtures.
    fn symbolic_p2(x: i32, y: i32) -> Point2 {
        Point2::new(symbolic(x), symbolic(y))
    }

    /// Translate all integer coordinates by pi for spatial comparison fixtures.
    fn symbolic_p3(x: i32, y: i32, z: i32) -> Point3 {
        Point3::new(symbolic(x), symbolic(y), symbolic(z))
    }

    /// Check integer 2D location labels, a reversed-corner query, and inclusive boundary mapping.
    #[test]
    fn point_aabb_classifier_distinguishes_inside_boundary_and_outside() {
        let min = p2(0, 0);
        let max = p2(4, 3);

        assert_eq!(
            crate::classify_point_aabb2(&min, &max, &p2(2, 1), APPROX).value(),
            Some(Aabb2PointLocation::Inside)
        );
        assert_eq!(
            crate::classify_point_aabb2(&min, &max, &p2(4, 1), APPROX).value(),
            Some(Aabb2PointLocation::Boundary)
        );
        assert_eq!(
            crate::classify_point_aabb2(&max, &min, &p2(5, 1), APPROX).value(),
            Some(Aabb2PointLocation::Outside)
        );
        assert_eq!(
            crate::point_in_aabb2(&min, &max, &p2(4, 1), APPROX).value(),
            Some(true)
        );
    }

    /// Check one contained and one x-separated query against three integer point bounds.
    #[test]
    fn point_triangle_aabb_filter_uses_exact_coordinate_bounds() {
        let a = p2(4, 1);
        let b = p2(0, 3);
        let c = p2(2, -1);

        assert_eq!(
            crate::point_in_triangle2_aabb(&a, &b, &c, &p2(2, 1), APPROX).value(),
            Some(true)
        );
        assert_eq!(
            crate::point_in_triangle2_aabb(&a, &b, &c, &p2(5, 1), APPROX).value(),
            Some(false)
        );
    }

    /// Check integer 2D separation, edge contact, area overlap, and inclusive corner contact.
    #[test]
    fn aabb_intersection_distinguishes_disjoint_touching_and_overlap() {
        assert_eq!(
            crate::classify_aabb2_intersection(&p2(0, 0), &p2(2, 2), &p2(3, 0), &p2(5, 2), APPROX)
                .value(),
            Some(Aabb2Intersection::Disjoint)
        );
        assert_eq!(
            crate::classify_aabb2_intersection(&p2(0, 0), &p2(2, 2), &p2(2, 1), &p2(4, 3), APPROX)
                .value(),
            Some(Aabb2Intersection::Touching)
        );
        assert_eq!(
            crate::classify_aabb2_intersection(&p2(0, 0), &p2(3, 3), &p2(2, 1), &p2(4, 4), APPROX)
                .value(),
            Some(Aabb2Intersection::Overlapping)
        );
        assert_eq!(
            crate::aabb2s_intersect(&p2(0, 0), &p2(2, 2), &p2(2, 2), &p2(5, 5), APPROX).value(),
            Some(true)
        );
    }

    /// Check integer 3D separation, face contact, volume overlap, and inclusive corner contact.
    #[test]
    fn aabb3_intersection_distinguishes_disjoint_touching_and_overlap() {
        assert_eq!(
            crate::classify_aabb3_intersection(
                &p3(0, 0, 0),
                &p3(2, 2, 2),
                &p3(3, 0, 0),
                &p3(5, 2, 2),
                APPROX
            )
            .value(),
            Some(Aabb3Intersection::Disjoint)
        );
        assert_eq!(
            crate::classify_aabb3_intersection(
                &p3(0, 0, 0),
                &p3(2, 2, 2),
                &p3(2, 1, 1),
                &p3(4, 3, 3),
                APPROX
            )
            .value(),
            Some(Aabb3Intersection::Touching)
        );
        assert_eq!(
            crate::classify_aabb3_intersection(
                &p3(0, 0, 0),
                &p3(3, 3, 3),
                &p3(2, 1, 1),
                &p3(4, 4, 4),
                APPROX
            )
            .value(),
            Some(Aabb3Intersection::Overlapping)
        );
        assert_eq!(
            crate::aabb3s_intersect(
                &p3(0, 0, 0),
                &p3(2, 2, 2),
                &p3(2, 2, 2),
                &p3(5, 5, 5),
                APPROX
            )
            .value(),
            Some(true)
        );
    }

    /// Check integer 3D labels, a reversed-corner query, and inclusive boundary mapping.
    #[test]
    fn point_aabb3_classifier_distinguishes_inside_boundary_and_outside() {
        let min = p3(0, 0, 0);
        let max = p3(4, 3, 2);

        assert_eq!(
            crate::classify_point_aabb3(&min, &max, &p3(2, 1, 1), APPROX).value(),
            Some(Aabb3PointLocation::Inside)
        );
        assert_eq!(
            crate::classify_point_aabb3(&min, &max, &p3(4, 1, 1), APPROX).value(),
            Some(Aabb3PointLocation::Boundary)
        );
        assert_eq!(
            crate::classify_point_aabb3(&max, &min, &p3(5, 1, 1), APPROX).value(),
            Some(Aabb3PointLocation::Outside)
        );
        assert_eq!(
            crate::point_in_aabb3(&min, &max, &p3(4, 1, 1), APPROX).value(),
            Some(true)
        );
    }

    /// An unknown x tie does not prevent y or z from proving that the
    /// boxes are disjoint or that containment fails. Keep the first
    /// unresolved request if there is no independent rejection.
    #[test]
    fn ordered_boxes_keep_searching_for_a_rejection() {
        let zero = terminally_unresolved_zero();
        let a = p3(0, 0, 0);
        let b = p3(0, 1, 1);
        let c = Point3::new(zero.clone(), real(2), real(0));
        let d = Point3::new(zero.clone(), real(3), real(1));
        for (policy, expected) in [
            (PredicatePolicy::STRICT, Certainty::Exact),
            (APPROX, Certainty::Approximate),
        ] {
            for outcome in [
                crate::ordered_aabb3s_intersect(&a, &b, &c, &d, policy),
                crate::ordered_aabb3s_intersect(&c, &d, &a, &b, policy),
                crate::ordered_aabb3_contains(&a, &b, &c, &d, policy),
                crate::ordered_aabb3_contains(&c, &d, &a, &b, policy),
            ] {
                assert!(
                    matches!(
                        outcome,
                        PredicateOutcome::Decided {
                            value: false,
                            certainty,
                            ..
                        } if certainty == expected
                    ),
                    "{outcome:?}"
                );
            }
        }
        let origin = Point3::new(zero, real(0), real(0));
        assert!(matches!(
            crate::ordered_aabb3_contains(&a, &b, &origin, &origin, PredicatePolicy::STRICT),
            PredicateOutcome::Unknown {
                needed: RefinementNeed::RealRefinement,
                stage: Escalation::Undecided
            }
        ));
    }

    /// Check the comparison order after two unresolved x inequalities.
    /// A z separation decides the result at the fifth or sixth comparison
    /// depending on which box supplies the smaller z coordinates.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn ordered_boxes_stop_at_the_first_decisive_separation() {
        use hyperreal::dispatch_trace;
        for policy in [PredicatePolicy::STRICT, APPROX] {
            let a = p3(0, 0, 0);
            let b = p3(0, 1, 1);
            let zero = terminally_unresolved_zero();
            let c = Point3::new(zero.clone(), real(0), real(2));
            let d = Point3::new(zero, real(1), real(3));
            for (lo, hi, other_lo, other_hi, count) in [(&a, &b, &c, &d, 5), (&c, &d, &a, &b, 6)] {
                dispatch_trace::reset();
                let result = dispatch_trace::with_recording(|| {
                    crate::ordered_aabb3s_intersect(lo, hi, other_lo, other_hi, policy)
                });
                let trace = dispatch_trace::take_trace();
                assert_eq!(result.value(), Some(false));
                assert_eq!(trace.operation_count("hyperlimit", "compare_reals"), count);
                assert_eq!(
                    trace.path_count("hyperlimit", "compare_reals", "difference-sign-cascade"),
                    2
                );
            }
        }
    }

    /// Check ordered overlap/containment and relative interior of a planar box.
    ///
    /// Borrowed rational overlap must be Exact under both policies. A symbolic contact
    /// control must be strict Unknown and approximate true with Approximate certainty.
    /// The remaining assertions check values, not dispatch counts or stage labels.
    #[test]
    fn ordered_aabb3_predicates_cover_overlap_containment_and_relative_interior() {
        let outer_min = p3(0, 0, 0);
        let outer_max = p3(4, 4, 4);
        let inner_min = p3(1, 0, 1);
        let inner_max = p3(3, 0, 3);

        for policy in [PredicatePolicy::STRICT, APPROX] {
            let borrowed = crate::ordered_aabb3s_intersect_coordinates(
                [&outer_min.x, &outer_min.y, &outer_min.z],
                [&outer_max.x, &outer_max.y, &outer_max.z],
                [&inner_min.x, &inner_min.y, &inner_min.z],
                [&inner_max.x, &inner_max.y, &inner_max.z],
                policy,
            );
            assert!(matches!(
                borrowed,
                PredicateOutcome::Decided {
                    value: true,
                    certainty: Certainty::Exact,
                    ..
                }
            ));
        }

        let terminal_zero = terminally_unresolved_zero();
        let symbolic_max = Point3::new(terminal_zero, Real::one(), Real::one());
        let touching_min = p3(0, 0, 0);
        let touching_max = p3(2, 2, 2);
        let symbolic = |policy| {
            crate::ordered_aabb3s_intersect_coordinates(
                [&outer_min.x, &outer_min.y, &outer_min.z],
                [&symbolic_max.x, &symbolic_max.y, &symbolic_max.z],
                [&touching_min.x, &touching_min.y, &touching_min.z],
                [&touching_max.x, &touching_max.y, &touching_max.z],
                policy,
            )
        };
        assert!(matches!(
            symbolic(PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            symbolic(APPROX),
            PredicateOutcome::Decided {
                value: true,
                certainty: Certainty::Approximate,
                ..
            }
        ));

        assert_eq!(
            crate::ordered_aabb3s_intersect(&outer_min, &outer_max, &inner_min, &inner_max, APPROX)
                .value(),
            Some(true)
        );
        assert_eq!(
            crate::ordered_aabb3_contains(&outer_min, &outer_max, &inner_min, &inner_max, APPROX)
                .value(),
            Some(true)
        );
        assert_eq!(
            crate::ordered_aabb3s_intersect(
                &outer_min,
                &outer_max,
                &p3(5, 1, 1),
                &p3(6, 2, 2),
                APPROX
            )
            .value(),
            Some(false)
        );
        assert_eq!(
            crate::point_in_ordered_aabb3_relative_interior(
                &inner_min,
                &inner_max,
                &p3(2, 0, 2),
                APPROX
            )
            .value(),
            Some(true)
        );
        assert_eq!(
            crate::point_in_ordered_aabb3_relative_interior(
                &inner_min,
                &inner_max,
                &p3(1, 0, 2),
                APPROX
            )
            .value(),
            Some(false)
        );
        assert_eq!(
            crate::point_in_ordered_aabb3_relative_interior(
                &inner_min,
                &inner_max,
                &p3(2, 1, 2),
                APPROX
            )
            .value(),
            Some(false)
        );
    }

    /// Check borrowed integer boxes for contact/separation and three membership locations.
    #[test]
    fn ordered_aabb2_coordinate_predicates_cover_overlap_and_point_membership() {
        let outer_min = p2(0, 0);
        let outer_max = p2(4, 4);
        let touching_min = p2(4, 1);
        let touching_max = p2(6, 3);
        let disjoint_min = p2(5, 1);
        let disjoint_max = p2(6, 3);
        let inside = p2(2, 3);
        let boundary = p2(4, 3);
        let outside = p2(5, 3);

        /// Borrow the planar fixture's x/y coordinates without constructing another point.
        fn coordinates(point: &Point2) -> [&Real; 2] {
            [&point.x, &point.y]
        }
        assert_eq!(
            crate::ordered_aabb2s_intersect_coordinates(
                coordinates(&outer_min),
                coordinates(&outer_max),
                coordinates(&touching_min),
                coordinates(&touching_max),
                APPROX
            )
            .value(),
            Some(true)
        );
        assert_eq!(
            crate::ordered_aabb2s_intersect_coordinates(
                coordinates(&outer_min),
                coordinates(&outer_max),
                coordinates(&disjoint_min),
                coordinates(&disjoint_max),
                APPROX
            )
            .value(),
            Some(false)
        );
        for (point, expected) in [(&inside, true), (&boundary, true), (&outside, false)] {
            assert_eq!(
                crate::point_in_ordered_aabb2_coordinates(
                    coordinates(&outer_min),
                    coordinates(&outer_max),
                    coordinates(point),
                    APPROX
                )
                .value(),
                Some(expected)
            );
        }
    }

    /// Check segment extent facts and point queries on a collapsed integer box.
    ///
    /// The computed facts are inspected here but not passed into either point predicate;
    /// this fixture does not demonstrate caller-cache consumption by those predicates.
    #[test]
    fn collapsed_box_facts_and_point_queries_agree_on_a_segment() {
        let min = p2(0, 0);
        let max = p2(5, 0);
        let facts = crate::geometry::aabb2_facts(&min, &max);

        assert!(facts.known_segment());
        assert!(facts.has_sparse_extent_support());
        assert_eq!(
            crate::classify_point_aabb2(&min, &max, &p2(3, 0), APPROX).value(),
            Some(Aabb2PointLocation::Boundary)
        );
        assert_eq!(
            crate::point_in_aabb2(&min, &max, &p2(6, 0), APPROX).value(),
            Some(false)
        );
    }

    /// A segment strictly inside a rectangle has zero area even when its
    /// collapsed coordinate needs a stronger proof than structural subtraction.
    #[test]
    fn aabb2_contained_symbolic_segment_retains_decided_extent() {
        for policy in [PredicatePolicy::STRICT, APPROX] {
            for vertical in [true, false] {
                let zero = crate::test_support::unit_circle_zero();
                let (a, b) = if vertical {
                    (p2(0, 1), Point2::new(zero, real(-1)))
                } else {
                    (p2(1, 0), Point2::new(real(-1), zero))
                };
                let (c, d) = (p2(-2, -2), p2(2, 2));
                let segment = crate::aabb2_facts(&a, &b);
                assert_eq!(segment.known_zero_area(), None);
                assert_eq!(crate::aabb2_facts(&c, &d).known_positive_area(), Some(true));
                let result = crate::classify_aabb2_intersection(&a, &b, &c, &d, policy);
                assert!(
                    matches!(
                        result,
                        PredicateOutcome::Decided {
                            value: Aabb2Intersection::Touching,
                            certainty: Certainty::Exact | Certainty::Filtered,
                            ..
                        }
                    ),
                    "{result:?}"
                );
                assert_eq!(
                    crate::classify_aabb2_intersection(&c, &d, &a, &b, policy),
                    result
                );
                assert_eq!(
                    crate::aabb2s_intersect(&b, &a, &d, &c, policy).value(),
                    Some(true)
                );
            }
        }
    }

    /// Snapshots from earlier corners cannot create or erase contact after a resize.
    #[test]
    fn aabb2_stale_extent_facts_cannot_change_dimension() {
        let (a, b) = (p2(0, 0), p2(1, 1));
        let (c, d) = (p2(-2, -2), p2(2, 2));
        let outer = crate::aabb2_facts(&c, &d);
        assert_eq!(outer.known_positive_area(), Some(true));
        for policy in [PredicatePolicy::STRICT, APPROX] {
            let mut end = a.clone();
            let point = crate::aabb2_facts(&a, &end);
            end = b.clone();
            assert!(point.known_point());
            assert_eq!(
                crate::classify_aabb2_intersection(&a, &end, &c, &d, policy),
                PredicateOutcome::decided(
                    Aabb2Intersection::Overlapping,
                    Certainty::Exact,
                    Escalation::Exact
                )
            );
            let area = crate::aabb2_facts(&a, &end);
            end = a.clone();
            assert_eq!(area.known_positive_area(), Some(true));
            assert_eq!(
                crate::classify_aabb2_intersection(&c, &d, &a, &end, policy),
                PredicateOutcome::decided(
                    Aabb2Intersection::Touching,
                    Certainty::Exact,
                    Escalation::Exact
                )
            );
        }
    }

    /// A terminal equality qualifies contact and a subsequent y separation.
    /// Warming that decision must leave strict normalization unresolved.
    #[test]
    fn aabb2_approximate_collapse_preserves_policy_and_checks_other_axis() {
        let a = p2(0, -1);
        let b = Point2::new(crate::test_support::terminally_unresolved_zero(), real(1));
        let classify =
            |policy| crate::classify_aabb2_intersection(&a, &b, &p2(-2, -2), &p2(2, 2), policy);
        let strict = classify(PredicatePolicy::STRICT);
        let PredicateOutcome::Unknown { needed, stage } = strict else {
            panic!("strict normalization unexpectedly decided {strict:?}");
        };
        assert_eq!(
            classify(APPROX),
            PredicateOutcome::decided(
                Aabb2Intersection::Touching,
                Certainty::Approximate,
                Escalation::Refined
            )
        );
        assert_eq!(
            crate::classify_aabb2_intersection(&a, &b, &p2(-2, 2), &p2(2, 3), APPROX),
            PredicateOutcome::decided(
                Aabb2Intersection::Disjoint,
                Certainty::Approximate,
                Escalation::Refined
            )
        );
        for (lower, upper, meets) in [(-2, 2, true), (2, 3, false)] {
            let intersects =
                |policy| crate::aabb2s_intersect(&a, &b, &p2(-2, lower), &p2(2, upper), policy);
            assert_eq!(
                intersects(APPROX),
                PredicateOutcome::decided(meets, Certainty::Approximate, Escalation::Refined)
            );
            assert_eq!(
                intersects(PredicatePolicy::STRICT),
                PredicateOutcome::unknown(needed, stage)
            );
        }
        assert_eq!(classify(PredicatePolicy::STRICT), strict);
    }

    /// Compare every ordered pair of corners on the 3 by 3 grid with the
    /// signed widths of the clipped integer intervals, including reversed axes.
    #[test]
    fn aabb2_integer_grid_matches_clipped_widths() {
        let points = core::array::from_fn::<_, 9, _>(|i| {
            let x = (i % 3) as i32 - 1;
            let y = (i / 3) as i32 - 1;
            (x, y, p2(x, y))
        });
        let width =
            |a: i32, b: i32, c: i32, d: i32| a.max(b).min(c.max(d)) - a.min(b).max(c.min(d));
        for &(ax, ay, ref a) in &points {
            for &(bx, by, ref b) in &points {
                for &(cx, cy, ref c) in &points {
                    for &(dx, dy, ref d) in &points {
                        let x = width(ax, bx, cx, dx);
                        let y = width(ay, by, cy, dy);
                        let expected = match x.min(y).cmp(&0) {
                            Ordering::Less => Aabb2Intersection::Disjoint,
                            Ordering::Equal => Aabb2Intersection::Touching,
                            Ordering::Greater => Aabb2Intersection::Overlapping,
                        };
                        for policy in [PredicatePolicy::STRICT, APPROX] {
                            assert_eq!(
                                crate::classify_aabb2_intersection(a, b, c, d, policy),
                                PredicateOutcome::decided(
                                    expected,
                                    Certainty::Exact,
                                    Escalation::Exact
                                ),
                                "({ax},{ay})..({bx},{by}) vs ({cx},{cy})..({dx},{dy})"
                            );
                        }
                    }
                }
            }
        }
    }

    /// Disjoint x intervals decide the inclusive query before the symbolic
    /// y extent needs either a structural scan or a policy decision.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn aabb2_x_separation_skips_symbolic_y_extent() {
        use hyperreal::dispatch_trace;
        for policy in [PredicatePolicy::STRICT, APPROX] {
            let a = p2(0, 0);
            let b = Point2::new(real(1), crate::test_support::terminally_unresolved_zero());
            let (c, d) = (p2(2, -1), p2(3, 1));
            dispatch_trace::reset();
            let result =
                dispatch_trace::with_recording(|| crate::aabb2s_intersect(&a, &b, &c, &d, policy));
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                result,
                PredicateOutcome::decided(false, Certainty::Exact, Escalation::Exact)
            );
            assert_eq!(trace.operation_count("hyperlimit", "compare_reals"), 3);
            assert_eq!(trace.operation_count("hyperlimit", "geometry_facts"), 0);
            assert_eq!(trace.path_count("hyperlimit", "real_op", "sub-ref"), 0);
        }
    }

    /// Classifying alone performs no extent scans. Asking for both snapshots
    /// as well costs exactly two scans and changes no comparison or receipt.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn aabb2_dimension_reuses_endpoint_comparisons() {
        use hyperreal::dispatch_trace;
        let (a, b) = (p2(0, 0), p2(0, 1));
        for (left, relation, comparisons) in [
            (2, Aabb2Intersection::Disjoint, 3),
            (-2, Aabb2Intersection::Touching, 8),
        ] {
            let (c, d) = (p2(left, -2), p2(3, 2));
            for policy in [PredicatePolicy::STRICT, APPROX] {
                for inspect_extents in [false, true] {
                    dispatch_trace::reset();
                    let result = dispatch_trace::with_recording(|| {
                        if inspect_extents {
                            assert!(crate::aabb2_facts(&a, &b).known_segment());
                            assert_eq!(
                                crate::aabb2_facts(&c, &d).known_positive_area(),
                                Some(true)
                            );
                        }
                        crate::classify_aabb2_intersection(&a, &b, &c, &d, policy)
                    });
                    let trace = dispatch_trace::take_trace();
                    assert_eq!(
                        result,
                        PredicateOutcome::decided(relation, Certainty::Exact, Escalation::Exact)
                    );
                    assert_eq!(
                        trace.operation_count("hyperlimit", "compare_reals"),
                        comparisons
                    );
                    assert_eq!(
                        trace.path_count("hyperlimit", "real_op", "sub-ref"),
                        if inspect_extents { 4 } else { 0 }
                    );
                    for path in ["aabb2", "point2-displacement"] {
                        assert_eq!(
                            trace.path_count("hyperlimit", "geometry_facts", path),
                            if inspect_extents { 2 } else { 0 }
                        );
                    }
                }
            }
        }
    }

    /// Check point/segment/area fact classifications and selected inclusive intersections.
    #[test]
    fn immediate_aabb_intersection_preserves_point_segment_area_cases() {
        let point_min = p2(2, 2);
        let point_max = p2(2, 2);
        let segment_min = p2(0, 2);
        let segment_max = p2(4, 2);
        let area_min = p2(1, 1);
        let area_max = p2(3, 3);

        let point_facts = crate::geometry::aabb2_facts(&point_min, &point_max);
        let segment_facts = crate::geometry::aabb2_facts(&segment_min, &segment_max);
        let area_facts = crate::geometry::aabb2_facts(&area_min, &area_max);

        assert!(point_facts.known_point());
        assert!(segment_facts.known_segment());
        assert_eq!(area_facts.known_positive_area(), Some(true));
        assert_eq!(
            crate::classify_aabb2_intersection(
                &point_min,
                &point_max,
                &segment_min,
                &segment_max,
                APPROX
            )
            .value(),
            Some(Aabb2Intersection::Touching)
        );
        assert_eq!(
            crate::classify_aabb2_intersection(
                &segment_min,
                &segment_max,
                &area_min,
                &area_max,
                APPROX
            )
            .value(),
            Some(Aabb2Intersection::Touching)
        );
        assert_eq!(
            crate::aabb2s_intersect(&area_min, &area_max, &point_min, &point_max, APPROX).value(),
            Some(true)
        );
    }

    /// Check integer 3D point and box relation values through borrowed-corner APIs.
    ///
    /// These assertions do not measure allocations, copies, or memory usage.
    #[test]
    fn immediate_aabb3_predicates_use_borrowed_storage() {
        let min = p3(0, 0, 0);
        let max = p3(4, 4, 4);
        let other_min = p3(4, 1, 1);
        let other_max = p3(6, 3, 3);

        assert_eq!(
            crate::classify_point_aabb3(&min, &max, &p3(2, 2, 2), APPROX).value(),
            Some(Aabb3PointLocation::Inside)
        );
        assert_eq!(
            crate::point_in_aabb3(&min, &max, &p3(5, 2, 2), APPROX).value(),
            Some(false)
        );
        assert_eq!(
            crate::classify_aabb3_intersection(&min, &max, &other_min, &other_max, APPROX).value(),
            Some(Aabb3Intersection::Touching)
        );
        assert_eq!(
            crate::aabb3s_intersect(&min, &max, &other_min, &other_max, APPROX).value(),
            Some(true)
        );
    }

    /// Check pi-translated point/box overlap cases under STRICT.
    ///
    /// The values exercise symbolic input shapes without asserting dispatch counts.
    #[test]
    fn symbolic_ordered_aabb2_predicates_exercise_the_real_fallback() {
        /// Borrow the planar fixture's x/y coordinates without constructing another point.
        fn coordinates(point: &Point2) -> [&Real; 2] {
            [&point.x, &point.y]
        }

        let min = symbolic_p2(0, 0);
        let max = symbolic_p2(4, 4);
        for (point, expected) in [
            (symbolic_p2(2, 2), true),
            (symbolic_p2(-1, 2), false),
            (symbolic_p2(5, 2), false),
            (symbolic_p2(2, -1), false),
            (symbolic_p2(2, 5), false),
        ] {
            assert_eq!(
                crate::point_in_ordered_aabb2_coordinates(
                    coordinates(&min),
                    coordinates(&max),
                    coordinates(&point),
                    PredicatePolicy::STRICT,
                )
                .value(),
                Some(expected)
            );
        }

        for (other_min, other_max, expected) in [
            (symbolic_p2(1, 1), symbolic_p2(3, 3), true),
            (symbolic_p2(4, 1), symbolic_p2(6, 3), true),
            (symbolic_p2(5, 1), symbolic_p2(6, 3), false),
            (symbolic_p2(-2, 1), symbolic_p2(-1, 3), false),
            (symbolic_p2(1, 5), symbolic_p2(3, 6), false),
        ] {
            assert_eq!(
                crate::ordered_aabb2s_intersect_coordinates(
                    coordinates(&min),
                    coordinates(&max),
                    coordinates(&other_min),
                    coordinates(&other_max),
                    PredicatePolicy::STRICT,
                )
                .value(),
                Some(expected)
            );
        }
    }

    /// Check selected pi-translated interior, endpoint, and outside locations in 2D/3D.
    ///
    /// The tables cover each spatial axis, not every endpoint/order combination.
    #[test]
    fn symbolic_point_box_predicates_cover_every_axis_and_boundary_route() {
        let min2 = symbolic_p2(0, 0);
        let max2 = symbolic_p2(4, 4);
        for (point, expected) in [
            (symbolic_p2(2, 2), Aabb2PointLocation::Inside),
            (symbolic_p2(0, 2), Aabb2PointLocation::Boundary),
            (symbolic_p2(2, 0), Aabb2PointLocation::Boundary),
            (symbolic_p2(-1, 2), Aabb2PointLocation::Outside),
            (symbolic_p2(2, 5), Aabb2PointLocation::Outside),
        ] {
            assert_eq!(
                crate::classify_point_aabb2(&min2, &max2, &point, PredicatePolicy::STRICT).value(),
                Some(expected)
            );
        }

        let min3 = symbolic_p3(0, 0, 0);
        let max3 = symbolic_p3(4, 4, 4);
        for (point, expected) in [
            (symbolic_p3(2, 2, 2), Aabb3PointLocation::Inside),
            (symbolic_p3(0, 2, 2), Aabb3PointLocation::Boundary),
            (symbolic_p3(2, 0, 2), Aabb3PointLocation::Boundary),
            (symbolic_p3(2, 2, 4), Aabb3PointLocation::Boundary),
            (symbolic_p3(-1, 2, 2), Aabb3PointLocation::Outside),
            (symbolic_p3(2, 5, 2), Aabb3PointLocation::Outside),
            (symbolic_p3(2, 2, 5), Aabb3PointLocation::Outside),
        ] {
            assert_eq!(
                crate::classify_point_aabb3(&min3, &max3, &point, PredicatePolicy::STRICT).value(),
                Some(expected)
            );
        }
        assert_eq!(
            crate::point_in_aabb3(&min3, &max3, &symbolic_p3(2, 2, 2), PredicatePolicy::STRICT,)
                .value(),
            Some(true)
        );
    }

    /// Check a pi-translated planar box's interior, open-axis ends, and collapsed-axis miss.
    #[test]
    fn symbolic_relative_interior_covers_zero_and_positive_extent_axes() {
        let min = symbolic_p3(0, 0, 0);
        let max = symbolic_p3(4, 0, 4);
        for (point, expected) in [
            (symbolic_p3(2, 0, 2), true),
            (symbolic_p3(0, 0, 2), false),
            (symbolic_p3(4, 0, 2), false),
            (symbolic_p3(2, 1, 2), false),
            (symbolic_p3(2, 0, 4), false),
        ] {
            assert_eq!(
                crate::point_in_ordered_aabb3_relative_interior(
                    &min,
                    &max,
                    &point,
                    PredicatePolicy::STRICT,
                )
                .value(),
                Some(expected)
            );
        }
    }

    /// Check symbolic 3D overlap, contact, separation on each axis, and zero-width contact.
    ///
    /// Also compare nested boxes in both containment directions; no cost or dispatch
    /// assertions accompany these relation values.
    #[test]
    fn symbolic_aabb3_intersections_exercise_interval_and_extent_fallbacks() {
        let first_min = symbolic_p3(0, 0, 0);
        let first_max = symbolic_p3(4, 4, 4);
        for (second_min, second_max, expected) in [
            (
                symbolic_p3(1, 1, 1),
                symbolic_p3(3, 3, 3),
                Aabb3Intersection::Overlapping,
            ),
            (
                symbolic_p3(4, 1, 1),
                symbolic_p3(6, 3, 3),
                Aabb3Intersection::Touching,
            ),
            (
                symbolic_p3(5, 1, 1),
                symbolic_p3(6, 3, 3),
                Aabb3Intersection::Disjoint,
            ),
            (
                symbolic_p3(1, 5, 1),
                symbolic_p3(3, 6, 3),
                Aabb3Intersection::Disjoint,
            ),
            (
                symbolic_p3(1, 1, 5),
                symbolic_p3(3, 3, 6),
                Aabb3Intersection::Disjoint,
            ),
            (
                symbolic_p3(1, 2, 1),
                symbolic_p3(3, 2, 3),
                Aabb3Intersection::Touching,
            ),
        ] {
            assert_eq!(
                crate::classify_aabb3_intersection(
                    &first_min,
                    &first_max,
                    &second_min,
                    &second_max,
                    PredicatePolicy::STRICT,
                )
                .value(),
                Some(expected)
            );
        }

        let outer_min = symbolic_p3(0, 0, 0);
        let outer_max = symbolic_p3(6, 6, 6);
        let inner_min = symbolic_p3(1, 1, 1);
        let inner_max = symbolic_p3(5, 5, 5);
        assert_eq!(
            crate::ordered_aabb3_contains(
                &outer_min,
                &outer_max,
                &inner_min,
                &inner_max,
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(true)
        );
        assert_eq!(
            crate::ordered_aabb3_contains(
                &inner_min,
                &inner_max,
                &outer_min,
                &outer_max,
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(false)
        );
    }

    /// Check selected strict Unknown paths through location, relative-interior, and overlap wrappers.
    #[test]
    fn aabb_wrappers_propagate_strict_unknowns_without_boolean_coercion() {
        /// Test only the outcome variant, without asserting its refinement need or stage.
        fn is_unknown<T>(outcome: PredicateOutcome<T>) -> bool {
            matches!(outcome, PredicateOutcome::Unknown { .. })
        }

        let unresolved = terminally_unresolved_zero();
        let min2 = p2(0, 0);
        let max2 = p2(1, 1);
        let unknown_x2 = Point2::new(unresolved.clone(), Real::from(0));
        let unknown_y2 = Point2::new(Real::from(0), unresolved.clone());
        assert!(is_unknown(crate::classify_point_aabb2(
            &min2,
            &max2,
            &unknown_x2,
            PredicatePolicy::STRICT,
        )));
        assert!(is_unknown(crate::classify_point_aabb2(
            &min2,
            &max2,
            &unknown_y2,
            PredicatePolicy::STRICT,
        )));
        assert!(is_unknown(crate::point_in_aabb2(
            &min2,
            &max2,
            &unknown_x2,
            PredicatePolicy::STRICT,
        )));

        let min3 = p3(0, 0, 0);
        let max3 = p3(1, 1, 1);
        for point in [
            Point3::new(unresolved.clone(), Real::from(0), Real::from(0)),
            Point3::new(Real::from(0), unresolved.clone(), Real::from(0)),
            Point3::new(Real::from(0), Real::from(0), unresolved.clone()),
        ] {
            assert!(is_unknown(crate::classify_point_aabb3(
                &min3,
                &max3,
                &point,
                PredicatePolicy::STRICT,
            )));
        }
        assert!(is_unknown(crate::point_in_aabb3(
            &min3,
            &max3,
            &Point3::new(unresolved.clone(), Real::from(0), Real::from(0)),
            PredicatePolicy::STRICT,
        )));

        let unknown_max3 = Point3::new(unresolved.clone(), Real::from(1), Real::from(1));
        assert!(is_unknown(crate::point_in_ordered_aabb3_relative_interior(
            &min3,
            &unknown_max3,
            &p3(0, 0, 0),
            PredicatePolicy::STRICT,
        )));
        let zero_width = p3(0, 1, 1);
        assert!(is_unknown(crate::point_in_ordered_aabb3_relative_interior(
            &min3,
            &zero_width,
            &Point3::new(unresolved.clone(), Real::from(0), Real::from(0)),
            PredicatePolicy::STRICT,
        )));

        let first_min2 = p2(-1, -1);
        let first_max2 = Point2::new(unresolved.clone(), Real::from(1));
        assert!(is_unknown(crate::classify_aabb2_intersection(
            &first_min2,
            &first_max2,
            &min2,
            &max2,
            PredicatePolicy::STRICT,
        )));
        assert!(is_unknown(crate::aabb2s_intersect(
            &first_min2,
            &first_max2,
            &min2,
            &max2,
            PredicatePolicy::STRICT,
        )));

        let first_min3 = p3(-1, -1, -1);
        let first_max3 = Point3::new(unresolved, Real::from(1), Real::from(1));
        assert!(is_unknown(crate::classify_aabb3_intersection(
            &first_min3,
            &first_max3,
            &min3,
            &max3,
            PredicatePolicy::STRICT,
        )));
        assert!(is_unknown(crate::aabb3s_intersect(
            &first_min3,
            &first_max3,
            &min3,
            &max3,
            PredicatePolicy::STRICT,
        )));
    }

    /// Check symbolic uncertainty in borrowed comparisons and triangle x/y bounds or membership.
    #[test]
    fn borrowed_and_triangle_aabb_predicates_preserve_each_strict_unknown() {
        /// Test only the outcome variant, without asserting its refinement need or stage.
        fn is_unknown<T>(outcome: PredicateOutcome<T>) -> bool {
            matches!(outcome, PredicateOutcome::Unknown { .. })
        }

        let unresolved = terminally_unresolved_zero();
        let minus_one = real(-1);
        let zero = real(0);
        let one = real(1);

        assert!(is_unknown(point_in_ordered_aabb2_coordinates_with_policy(
            [&zero, &zero],
            [&one, &one],
            [&unresolved, &zero],
            PredicatePolicy::STRICT,
        )));
        assert!(is_unknown(point_in_ordered_aabb2_coordinates_with_policy(
            [&minus_one, &zero],
            [&zero, &one],
            [&unresolved, &zero],
            PredicatePolicy::STRICT,
        )));
        assert!(is_unknown(
            ordered_aabb2s_intersect_coordinates_with_policy(
                [&minus_one, &minus_one],
                [&unresolved, &one],
                [&zero, &zero],
                [&one, &one],
                PredicatePolicy::STRICT,
            )
        ));

        let point = p2(0, 0);
        assert!(is_unknown(point_in_triangle2_aabb_with_policy(
            &Point2::new(unresolved.clone(), real(0)),
            &p2(0, 1),
            &p2(1, 2),
            &point,
            PredicatePolicy::STRICT,
        )));
        assert!(is_unknown(point_in_triangle2_aabb_with_policy(
            &p2(0, 0),
            &p2(1, 1),
            &p2(2, 2),
            &Point2::new(unresolved.clone(), real(0)),
            PredicatePolicy::STRICT,
        )));
        assert!(is_unknown(point_in_triangle2_aabb_with_policy(
            &Point2::new(real(0), unresolved.clone()),
            &p2(1, 0),
            &p2(2, 1),
            &point,
            PredicatePolicy::STRICT,
        )));
        assert!(is_unknown(point_in_triangle2_aabb_with_policy(
            &p2(0, 0),
            &p2(1, 1),
            &p2(2, 2),
            &Point2::new(real(0), unresolved),
            PredicatePolicy::STRICT,
        )));
    }

    /// Check selected later-axis separations, Unknowns, and rational corner reversal.
    ///
    /// Includes the interval zero-extent helper, without proving exhaustive fallback
    /// coverage or any specific dispatch count.
    #[test]
    fn aabb_fallbacks_cover_late_axis_separation_and_unknowns() {
        /// Test only the outcome variant, without asserting its refinement need or stage.
        fn is_unknown<T>(outcome: PredicateOutcome<T>) -> bool {
            matches!(outcome, PredicateOutcome::Unknown { .. })
        }

        let unresolved = terminally_unresolved_zero();

        assert!(is_unknown(
            point_in_ordered_aabb3_relative_interior_with_policy(
                &p3(0, 0, 0),
                &p3(1, 1, 1),
                &Point3::new(unresolved.clone(), real(0), real(0)),
                PredicatePolicy::STRICT,
            )
        ));
        assert!(is_unknown(
            point_in_ordered_aabb3_relative_interior_with_policy(
                &p3(-1, 0, 0),
                &p3(0, 1, 1),
                &Point3::new(unresolved.clone(), real(0), real(0)),
                PredicatePolicy::STRICT,
            )
        ));

        assert_eq!(
            classify_aabb2_intersection_with_policy(
                &p2(0, 0),
                &p2(2, 1),
                &p2(1, 2),
                &p2(3, 3),
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(Aabb2Intersection::Disjoint),
        );
        assert!(is_unknown(classify_aabb2_intersection_with_policy(
            &p2(-1, -1),
            &Point2::new(real(1), unresolved.clone()),
            &p2(0, 0),
            &p2(2, 1),
            PredicatePolicy::STRICT,
        )));

        // Reverse both boxes on one axis to exercise exact-rational endpoint
        // normalization without changing the geometric intersection.
        assert_eq!(
            classify_aabb3_intersection_with_policy(
                &p3(4, 0, 0),
                &p3(0, 4, 4),
                &p3(3, 1, 1),
                &p3(1, 3, 3),
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(Aabb3Intersection::Overlapping),
        );

        assert!(is_unknown(classify_aabb3_intersection_with_policy(
            &p3(-1, -1, -1),
            &Point3::new(real(1), unresolved.clone(), real(1)),
            &p3(0, 0, 0),
            &p3(2, 1, 2),
            PredicatePolicy::STRICT,
        )));
        assert!(is_unknown(classify_aabb3_intersection_with_policy(
            &p3(-1, -1, -1),
            &Point3::new(real(1), real(1), unresolved.clone()),
            &p3(0, 0, 0),
            &p3(2, 2, 1),
            PredicatePolicy::STRICT,
        )));

        assert!(is_unknown(
            classify_closed_interval_intersection_with_extent_policy(
                &unresolved,
                &real(0),
                &real(0),
                &real(1),
                PredicatePolicy::STRICT,
            )
        ));
    }

    /// Check all finite certainty/stage rank pairs and selected DecisionTrace updates.
    ///
    /// A decided child updates the trace; an Unknown child returns an error. The test
    /// does not assert the trace state after that error or arbitrary geometric decisions.
    #[test]
    fn aabb_decision_trace_rankings_are_total() {
        let certainties = [
            Certainty::Exact,
            Certainty::Filtered,
            Certainty::Approximate,
        ];
        for left in certainties {
            for right in certainties {
                assert_eq!(
                    certainty_rank(max_certainty(left, right)),
                    certainty_rank(left).max(certainty_rank(right)),
                );
            }
        }

        let stages = [
            Escalation::Structural,
            Escalation::Filter,
            Escalation::Exact,
            Escalation::Refined,
            Escalation::Undecided,
        ];
        for left in stages {
            for right in stages {
                assert_eq!(
                    stage_rank(max_stage(left, right)),
                    stage_rank(left).max(stage_rank(right)),
                );
            }
        }

        let mut trace = DecisionTrace::default();
        assert!(matches!(
            decided(
                PredicateOutcome::decided(7_u8, Certainty::Filtered, Escalation::Filter),
                &mut trace,
            ),
            Ok(7)
        ));
        assert_eq!(trace.certainty, Certainty::Filtered);
        assert_eq!(trace.stage, Escalation::Filter);
        assert!(
            decided::<u8>(
                PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided),
                &mut trace,
            )
            .is_err()
        );
    }

    /// The exact third vertex is a member on either axis, including after
    /// winding reversal. A different axis can still exclude the query.
    #[test]
    fn terminal_extent_keeps_triangle_vertex() {
        for sign in [-1, 1] {
            let (delta, hidden) = crate::test_support::terminal_displacement(sign);
            for swap in [false, true] {
                let point = |x: Real, y| {
                    if swap {
                        Point2::new(real(y), x)
                    } else {
                        Point2::new(x, real(y))
                    }
                };
                let a = point(real(0), 0);
                let b = point(real(0), 1);
                let c = point(hidden.clone(), 1);
                for (u, v, w) in [(&a, &b, &c), (&a, &c, &b), (&c, &b, &a)] {
                    for (y, expected) in [(1, true), (2, false)] {
                        let probe = point(delta.clone(), y);
                        let result = crate::point_in_triangle2_aabb(u, v, w, &probe, APPROX);
                        assert_eq!(result.value(), Some(expected));
                        if expected {
                            assert_eq!(
                                result,
                                PredicateOutcome::decided(
                                    true,
                                    Certainty::Approximate,
                                    Escalation::Refined
                                )
                            );
                        }
                    }
                }
            }
        }
    }

    /// Ordered inputs need no normalization. A strict y separation
    /// disproves inclusion and intersection despite an undecided x tie.
    #[test]
    fn ordered_planar_boxes_keep_independent_rejections() {
        let (zero, one, two, other) = (real(0), real(1), real(2), terminally_unresolved_zero());
        let lo = [&zero, &zero];
        let hi = [&zero, &one];
        let point = [&other, &two];
        for (policy, certainty, stage) in [
            (PredicatePolicy::STRICT, Certainty::Exact, Escalation::Exact),
            (APPROX, Certainty::Approximate, Escalation::Refined),
        ] {
            for result in [
                crate::point_in_ordered_aabb2_coordinates(lo, hi, point, policy),
                crate::ordered_aabb2s_intersect_coordinates(lo, hi, point, point, policy),
                crate::ordered_aabb2s_intersect_coordinates(point, point, lo, hi, policy),
            ] {
                assert_eq!(result, PredicateOutcome::decided(false, certainty, stage));
            }
        }
    }

    /// A qualified x extremum requires the three original coordinates to
    /// exclude a point. No y test is needed after that rejection.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn terminal_extent_triangle_rejection_checks_every_vertex() {
        use hyperreal::dispatch_trace;
        let (_, hidden) = crate::test_support::terminal_displacement(-1);
        let (a, b, c) = (p2(0, 0), p2(0, 1), Point2::new(hidden, real(1)));
        for x in [-1, 1] {
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(|| {
                crate::point_in_triangle2_aabb(&a, &b, &c, &p2(x, 0), APPROX)
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                result,
                PredicateOutcome::decided(false, Certainty::Approximate, Escalation::Refined)
            );
            assert_eq!(trace.operation_count("hyperlimit", "compare_reals"), 7);
        }
    }

    /// Each general box classifier must inherit closed-interval contact
    /// and its qualification. A certified separation on y remains decisive
    /// after approximate x membership.
    #[test]
    fn terminal_extent_reaches_planar_and_spatial_boxes() {
        for sign in [-1, 1] {
            let (delta, hidden) = crate::test_support::terminal_displacement(sign);
            let a = p2(0, 0);
            let b = Point2::new(hidden.clone(), real(1));
            let u = p3(0, 0, 0);
            let v = Point3::new(hidden, real(1), real(1));
            for (y, hit) in [(1, true), (2, false)] {
                let p = Point2::new(delta.clone(), real(y));
                let q = Point3::new(delta.clone(), real(y), real(0));
                for outcome in [
                    crate::point_in_aabb2(&a, &b, &p, APPROX),
                    crate::aabb2s_intersect(&a, &b, &p, &p, APPROX),
                    crate::point_in_aabb3(&u, &v, &q, APPROX),
                    crate::aabb3s_intersect(&u, &v, &q, &q, APPROX),
                ] {
                    assert_eq!(
                        outcome,
                        PredicateOutcome::decided(hit, Certainty::Approximate, Escalation::Refined)
                    );
                }
            }
        }
    }

    /// Reversing the operands moves a strict y gap from the third
    /// comparison to the fourth. An x tie must not stop either search.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn ordered_planar_boxes_stop_on_separation() {
        use hyperreal::dispatch_trace;
        let (zero, one, two, other) = (real(0), real(1), real(2), terminally_unresolved_zero());
        let lo = [&zero, &zero];
        let hi = [&zero, &one];
        let point = [&other, &two];
        for policy in [PredicatePolicy::STRICT, APPROX] {
            for (a, b, c, d, count) in [(lo, hi, point, point, 3), (point, point, lo, hi, 4)] {
                dispatch_trace::reset();
                let result = dispatch_trace::with_recording(|| {
                    crate::ordered_aabb2s_intersect_coordinates(a, b, c, d, policy)
                });
                let trace = dispatch_trace::take_trace();
                assert_eq!(result.value(), Some(false));
                assert_eq!(trace.operation_count("hyperlimit", "compare_reals"), count);
                assert_eq!(
                    trace.path_count("hyperlimit", "compare_reals", "difference-sign-cascade"),
                    2
                );
            }
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(|| {
                crate::point_in_ordered_aabb2_coordinates(lo, hi, point, policy)
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(result.value(), Some(false));
            assert_eq!(trace.operation_count("hyperlimit", "compare_reals"), 4);
        }
    }
}
