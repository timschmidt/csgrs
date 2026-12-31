//! Squared-distance comparisons and circle/ball contact classifications.
//!
//! Rational kernels preserve exact arithmetic; generic expressions use explicit
//! predicate policies and can return Unknown or approximate decisions. Squared
//! formulas avoid normalizing directions. A terminal box tie can
//! require an exact absolute value to preserve endpoint order. Each
//! composite decision retains the weakest certainty and highest stage
//! of the comparisons supporting its claim.
//! An unresolved comparison carries its own reason and stage.
//! These functions supply no separate total-work or coefficient-growth budget.

use core::cmp::Ordering;

use crate::classify::{
    BallIntersection, CircleLineRelation, CircleSegmentRelation, PlaneDistanceComparison,
};
use crate::error::PredicateError;
use crate::geometry::{Point2, Point3};
use crate::predicate::{Certainty, Escalation, PredicateOutcome, PredicatePolicy, RefinementNeed};
use crate::predicates::decision::{
    DecisionTrace, UnknownDecision, decided, max_certainty, max_stage,
};
use crate::predicates::order::compare_reals_with_policy;
use crate::real::{add_ref, mul_ref, positive_difference, sub_ref};
use hyperreal::{Rational, Real};

/// Compare `|anchor-left|^2` with `|anchor-right|^2` without constructing square roots.
///
/// First tries a fused rational difference when every coordinate exposes a borrowed
/// exact rational, returning Exact/Exact. Otherwise builds Real squared distances
/// and returns the policy-controlled comparison, including approximation or Unknown.
/// Less selects the nearer left candidate; equality preserves a distance tie.
pub fn compare_point2_distance_squared_with_policy(
    anchor: &Point2,
    left: &Point2,
    right: &Point2,
    policy: PredicatePolicy,
) -> PredicateOutcome<Ordering> {
    if let Some(outcome) = exact_rational_point2_distance_ordering(anchor, left, right) {
        return outcome;
    }
    let left_distance = squared_distance2(anchor, left);
    let right_distance = squared_distance2(anchor, right);
    compare_reals_with_policy(&left_distance, &right_distance, policy)
}

/// Compare two squared spatial distances from a common anchor without square roots.
///
/// Uses a fused rational difference when all coordinates expose borrowed exact
/// rationals, otherwise compares Real expressions under policy. Returns the
/// selected path's receipt or Unknown; see the planar counterpart for ordering.
pub fn compare_point3_distance_squared_with_policy(
    anchor: &Point3,
    left: &Point3,
    right: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<Ordering> {
    if let Some(outcome) = exact_rational_point3_distance_ordering(anchor, left, right) {
        return outcome;
    }
    let left_distance = squared_distance3(anchor, left);
    let right_distance = squared_distance3(anchor, right);
    compare_reals_with_policy(&left_distance, &right_distance, policy)
}

/// Reject negative squared radii before testing direction or contact.
/// Borrowed rationals have an exact sign and need no predicate dispatch.
/// Otherwise join the sign receipt into the query or return its unresolved
/// child unchanged. A policy-qualified zero permits only qualified contact.
fn check_circle_radius_squared(
    radius_squared: &Real,
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> crate::error::Result<Option<UnknownDecision>> {
    if let Some(radius) = radius_squared.exact_rational_ref() {
        return if radius.is_negative() {
            Err(PredicateError::NegativeRadiusSquared)
        } else {
            Ok(None)
        };
    }
    match decided(
        compare_reals_with_policy(radius_squared, &Real::zero(), policy),
        trace,
    ) {
        Ok(Ordering::Less) => Err(PredicateError::NegativeRadiusSquared),
        Ok(_) => Ok(None),
        Err(unknown) => Ok(Some(unknown)),
    }
}

/// Classify a circle boundary against the infinite line through a and b.
///
/// For a nonzero direction d, compares `((center-a) x d)^2` with
/// `radius_squared * |d|^2`: less/equal/greater gives Secant/Tangent/Disjoint.
/// Coincident endpoints give DegenerateLine without classifying the point.
/// A negative squared radius gives [`PredicateError::NegativeRadiusSquared`]
/// even for coincident endpoints. At zero radius a line through the center
/// gives [`CircleLineRelation::Tangent`] for the single point of contact.
///
/// A borrowed nondyadic rational squared radius enables the all-rational fast path.
/// Otherwise the radius sign, direction and any discriminant comparison
/// contribute to the receipt. An unresolved test returns Unknown.
pub fn classify_circle_line2_with_policy(
    center: &Point2,
    radius_squared: &Real,
    a: &Point2,
    b: &Point2,
    policy: PredicatePolicy,
) -> crate::error::Result<PredicateOutcome<CircleLineRelation>> {
    let mut trace = DecisionTrace::default();
    if let Some(unknown) = check_circle_radius_squared(radius_squared, policy, &mut trace)? {
        return Ok(unknown.into_outcome());
    }
    if exact_non_dyadic_rational(radius_squared)
        && let Some(outcome) = exact_rational_circle_line2(center, radius_squared, a, b)
    {
        return Ok(outcome);
    }
    let direction = vector2_between(a, b);
    let direction_norm = norm_squared2(&direction);
    match decided(
        compare_reals_with_policy(&direction_norm, &0.into(), policy),
        &mut trace,
    ) {
        Ok(Ordering::Equal) => {
            return Ok(PredicateOutcome::decided(
                CircleLineRelation::DegenerateLine,
                trace.certainty,
                trace.stage,
            ));
        }
        Ok(_) => {}
        Err(unknown) => return Ok(unknown.into_outcome()),
    }

    let offset = vector2_between(a, center);
    let cross = sub_ref(
        &mul_ref(&offset.x, &direction.y),
        &mul_ref(&offset.y, &direction.x),
    );
    let numerator = mul_ref(&cross, &cross);
    let scaled_radius = mul_ref(radius_squared, &direction_norm);
    let relation = match decided(
        compare_reals_with_policy(&numerator, &scaled_radius, policy),
        &mut trace,
    ) {
        Ok(Ordering::Less) => CircleLineRelation::Secant,
        Ok(Ordering::Equal) => CircleLineRelation::Tangent,
        Ok(Ordering::Greater) => CircleLineRelation::Disjoint,
        Err(unknown) => return Ok(unknown.into_outcome()),
    };
    Ok(PredicateOutcome::decided(
        relation,
        trace.certainty,
        trace.stage,
    ))
}

/// Classify a collapsed segment by the distance of its sole point.
fn circle_point_relation(distance: Ordering) -> CircleSegmentRelation {
    match distance {
        Ordering::Less => CircleSegmentRelation::ContainedInside,
        Ordering::Equal => CircleSegmentRelation::BoundaryPoint,
        Ordering::Greater => CircleSegmentRelation::Disjoint,
    }
}

/// Classify distinct endpoints by their squared distances relative to
/// the squared radius. Only two outside endpoints require a minimum
/// distance test. Reversing traversal leaves the relation unchanged.
fn circle_endpoint_relation(a: Ordering, b: Ordering) -> Option<CircleSegmentRelation> {
    use Ordering::{Equal, Greater, Less};
    Some(match (a, b) {
        (Less, Less) => CircleSegmentRelation::ContainedInside,
        (Equal, Equal) => CircleSegmentRelation::Chord,
        (Less, Equal) | (Equal, Less) => CircleSegmentRelation::BoundaryToInside,
        (Greater, Equal) | (Equal, Greater) => CircleSegmentRelation::BoundaryToOutside,
        (Greater, Less) | (Less, Greater) => CircleSegmentRelation::InsideToOutside,
        (Greater, Greater) => return None,
    })
}

/// Resolve two outside endpoints by minimum squared distance. Strict
/// convexity along a nonconstant segment makes an interior minimum on
/// the boundary unique. A smaller minimum forces two crossings.
fn circle_outside_relation(minimum: Ordering) -> CircleSegmentRelation {
    match minimum {
        Ordering::Less => CircleSegmentRelation::TwoCrossings,
        Ordering::Equal => CircleSegmentRelation::InteriorTouch,
        Ordering::Greater => CircleSegmentRelation::Disjoint,
    }
}

/// Classify a closed segment by endpoint position and, when both endpoints
/// are outside, by the minimum distance to the center.
///
/// A negative squared radius gives [`PredicateError::NegativeRadiusSquared`]
/// before endpoint tests. A zero radius represents the center alone.
/// An unresolved sign returns Unknown. A qualified sign qualifies the result.
/// A collapsed segment uses its sole point. For distinct endpoints,
/// [boundary to outside](CircleSegmentRelation::BoundaryToOutside) leaves
/// a possible second contact open. No tangency test runs in this case.
///
/// A borrowed nondyadic rational squared radius enables the rational
/// kernel. Otherwise the receipt includes radius sign, direction, endpoint and any
/// minimum-distance decisions. Both endpoint calls run before selecting
/// the first Unknown for a noncollapsed segment.
pub fn classify_circle_segment2_with_policy(
    center: &Point2,
    radius_squared: &Real,
    a: &Point2,
    b: &Point2,
    policy: PredicatePolicy,
) -> crate::error::Result<PredicateOutcome<CircleSegmentRelation>> {
    let mut trace = DecisionTrace::default();
    if let Some(unknown) = check_circle_radius_squared(radius_squared, policy, &mut trace)? {
        return Ok(unknown.into_outcome());
    }
    if exact_non_dyadic_rational(radius_squared)
        && let Some(outcome) = exact_rational_circle_segment2(center, radius_squared, a, b)
    {
        return Ok(outcome);
    }
    let direction_norm = norm_squared2(&vector2_between(a, b));
    let collapsed = match decided(
        compare_reals_with_policy(&direction_norm, &0.into(), policy),
        &mut trace,
    ) {
        Ok(order) => order == Ordering::Equal,
        Err(unknown) => return Ok(unknown.into_outcome()),
    };
    let a_cmp =
        compare_point2_distance_squared_to_threshold_with_policy(a, center, radius_squared, policy);
    if collapsed {
        return Ok(match decided(a_cmp, &mut trace) {
            Ok(order) => PredicateOutcome::decided(
                circle_point_relation(order),
                trace.certainty,
                trace.stage,
            ),
            Err(unknown) => unknown.into_outcome(),
        });
    }
    let b_cmp =
        compare_point2_distance_squared_to_threshold_with_policy(b, center, radius_squared, policy);
    let endpoints = match (decided(a_cmp, &mut trace), decided(b_cmp, &mut trace)) {
        (Ok(a_order), Ok(b_order)) => circle_endpoint_relation(a_order, b_order),
        (Err(unknown), _) | (_, Err(unknown)) => return Ok(unknown.into_outcome()),
    };
    let relation = match endpoints {
        Some(relation) => relation,
        None => match decided(
            compare_point_segment2_distance_squared_with_policy(
                center,
                a,
                b,
                radius_squared,
                policy,
            ),
            &mut trace,
        ) {
            Ok(minimum) => circle_outside_relation(minimum),
            Err(unknown) => return Ok(unknown.into_outcome()),
        },
    };
    Ok(PredicateOutcome::decided(
        relation,
        trace.certainty,
        trace.stage,
    ))
}

/// Compare squared distance to the infinite spatial line ab with a scalar threshold.
///
/// For nonzero d = b-a, compares `|(point-a) x d|^2` with
/// `threshold_squared * |d|^2`, without projection, division, or square root.
/// Coincident endpoints reduce to distance from a. The threshold may be any Real;
/// a negative value is compared algebraically rather than rejected.
///
/// A borrowed nondyadic rational threshold enables the rational kernel. The
/// generic path retains both the direction check and the selected comparison.
/// An unresolved guard or final comparison returns Unknown.
pub fn compare_point_line3_distance_squared_with_policy(
    point: &Point3,
    a: &Point3,
    b: &Point3,
    threshold_squared: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<Ordering> {
    if exact_non_dyadic_rational(threshold_squared)
        && let Some(outcome) =
            exact_rational_point_line3_distance_ordering(point, a, b, threshold_squared)
    {
        return outcome;
    }
    let direction = vector3_between(a, b);
    let direction_norm = norm_squared3(&direction);
    let mut trace = DecisionTrace::default();
    let outcome = match decided(
        compare_reals_with_policy(&direction_norm, &0.into(), policy),
        &mut trace,
    ) {
        Ok(Ordering::Equal) => {
            compare_point3_distance_with_rational_dispatch(point, a, threshold_squared, policy)
        }
        Ok(_) => {
            let offset = vector3_between(a, point);
            let cross = cross3(&offset, &direction);
            let numerator = norm_squared3(&cross);
            let scaled_threshold = mul_ref(threshold_squared, &direction_norm);
            compare_reals_with_policy(&numerator, &scaled_threshold, policy)
        }
        Err(unknown) => return unknown.into_outcome(),
    };
    merge_distance_outcome(outcome, trace.certainty, trace.stage)
}

/// Clamp the projection numerator to a segment with nonzero squared
/// direction norm. Return the nearer endpoint at or beyond either
/// bound, or None for a projection strictly between them. A lower
/// clamp skips the upper test. Each consumed comparison updates trace.
fn projected_endpoint<'a, P>(
    a: &'a P,
    b: &'a P,
    projection: &Real,
    direction_norm: &Real,
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Result<Option<&'a P>, UnknownDecision> {
    if decided(
        compare_reals_with_policy(projection, &0.into(), policy),
        trace,
    )? != Ordering::Greater
    {
        return Ok(Some(a));
    }
    if decided(
        compare_reals_with_policy(projection, direction_norm, policy),
        trace,
    )? != Ordering::Less
    {
        return Ok(Some(b));
    }
    Ok(None)
}

/// Compare squared distance to closed segment ab with a scalar threshold.
///
/// Coincident endpoints use distance to a. Otherwise projection `u = (point-a).d`
/// selects a for u <= 0, b for u >= |d|^2, or the infinite-line distance between
/// them. No division or square root is needed; negative thresholds are not rejected.
///
/// A borrowed nondyadic rational threshold enables the rational kernel. In the
/// generic path, direction, projection and selected distance receipts
/// are combined. The interior line helper checks the norm again. An
/// unresolved guard or distance comparison returns Unknown.
pub fn compare_point_segment3_distance_squared_with_policy(
    point: &Point3,
    a: &Point3,
    b: &Point3,
    threshold_squared: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<Ordering> {
    if exact_non_dyadic_rational(threshold_squared)
        && let Some(outcome) =
            exact_rational_point_segment3_distance_ordering(point, a, b, threshold_squared)
    {
        return outcome;
    }
    let direction = vector3_between(a, b);
    let direction_norm = norm_squared3(&direction);
    let mut trace = DecisionTrace::default();
    let endpoint_distance = |endpoint| {
        compare_point3_distance_with_rational_dispatch(point, endpoint, threshold_squared, policy)
    };
    let outcome = match decided(
        compare_reals_with_policy(&direction_norm, &0.into(), policy),
        &mut trace,
    ) {
        Ok(Ordering::Equal) => endpoint_distance(a),
        Ok(_) => {
            let ap = vector3_between(a, point);
            let projection = dot3(&ap, &direction);
            match projected_endpoint(a, b, &projection, &direction_norm, policy, &mut trace) {
                Ok(Some(endpoint)) => endpoint_distance(endpoint),
                Ok(None) => compare_point_line3_distance_squared_with_policy(
                    point,
                    a,
                    b,
                    threshold_squared,
                    policy,
                ),
                Err(unknown) => return unknown.into_outcome(),
            }
        }
        Err(unknown) => return unknown.into_outcome(),
    };
    merge_distance_outcome(outcome, trace.certainty, trace.stage)
}

/// Compare squared distance to a closed spatial triangle with a scalar threshold.
///
/// First tries the all-rational kernel, including dyadic thresholds. Otherwise a
/// zero squared normal reduces to the minimum distance to AB, BC, CA, covering
/// collinear or repeated vertices. A positive squared normal permits barycentric
/// numerators for the orthogonal projection. All three are compared with zero;
/// any negative numerator selects the edge minimum even if another is unresolved.
/// With no negative numerator, uncertainty propagates; all nonnegative numerators
/// select the squared plane-expression comparison scaled by the squared normal.
/// A decided negative squared normal becomes Unsupported with that decision's stage.
///
/// The generic path aggregates its decided normal/barycentric receipts with the
/// selected distance outcome, including projection decisions on contributing edges.
/// Negative scalar thresholds are accepted for comparison, not validated as radii.
/// No closest point or barycentric coordinates are constructed.
pub fn compare_point_triangle3_distance_squared_with_policy(
    point: &Point3,
    a: &Point3,
    b: &Point3,
    c: &Point3,
    threshold_squared: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<Ordering> {
    if let Some(outcome) =
        exact_rational_point_triangle3_distance_ordering(point, a, b, c, threshold_squared)
    {
        return outcome;
    }

    let ab = vector3_between(a, b);
    let ac = vector3_between(a, c);
    let normal = cross3(&ab, &ac);
    let normal_norm = norm_squared3(&normal);
    let mut certainty = Certainty::Exact;
    let mut stage = Escalation::Structural;
    match compare_reals_with_policy(&normal_norm, &0.into(), policy) {
        PredicateOutcome::Decided {
            value: Ordering::Equal,
            certainty: decision_certainty,
            stage: decision_stage,
        } => {
            return merge_distance_outcome(
                compare_point_triangle_edge_minimum(point, a, b, c, threshold_squared, policy),
                decision_certainty,
                decision_stage,
            );
        }
        PredicateOutcome::Decided {
            value: Ordering::Greater,
            certainty: decision_certainty,
            stage: decision_stage,
        } => {
            certainty = max_certainty(certainty, decision_certainty);
            stage = max_stage(stage, decision_stage);
        }
        PredicateOutcome::Decided {
            value: Ordering::Less,
            stage,
            ..
        } => {
            return PredicateOutcome::unknown(RefinementNeed::Unsupported, stage);
        }
        PredicateOutcome::Unknown { needed, stage } => {
            return PredicateOutcome::unknown(needed, stage);
        }
    }

    let ap = vector3_between(a, point);
    let ab_norm = norm_squared3(&ab);
    let ac_norm = norm_squared3(&ac);
    let ab_ac = dot3(&ab, &ac);
    let ap_ab = dot3(&ap, &ab);
    let ap_ac = dot3(&ap, &ac);
    let determinant = sub_ref(&mul_ref(&ab_norm, &ac_norm), &mul_ref(&ab_ac, &ab_ac));
    let beta_numerator = sub_ref(&mul_ref(&ac_norm, &ap_ab), &mul_ref(&ab_ac, &ap_ac));
    let gamma_numerator = sub_ref(&mul_ref(&ab_norm, &ap_ac), &mul_ref(&ab_ac, &ap_ab));
    let alpha_numerator = sub_ref(&sub_ref(&determinant, &beta_numerator), &gamma_numerator);

    let mut outside = false;
    let mut unknown = None;
    for numerator in [&alpha_numerator, &beta_numerator, &gamma_numerator] {
        match compare_reals_with_policy(numerator, &0.into(), policy) {
            PredicateOutcome::Decided {
                value,
                certainty: decision_certainty,
                stage: decision_stage,
            } => {
                certainty = max_certainty(certainty, decision_certainty);
                stage = max_stage(stage, decision_stage);
                outside |= value == Ordering::Less;
            }
            PredicateOutcome::Unknown { needed, stage } => {
                unknown.get_or_insert((needed, stage));
            }
        }
    }

    if outside {
        return merge_distance_outcome(
            compare_point_triangle_edge_minimum(point, a, b, c, threshold_squared, policy),
            certainty,
            stage,
        );
    }
    if let Some((needed, stage)) = unknown {
        return PredicateOutcome::unknown(needed, stage);
    }

    let signed_distance_numerator = dot3(&ap, &normal);
    let numerator_squared = mul_ref(&signed_distance_numerator, &signed_distance_numerator);
    let scaled_threshold = mul_ref(threshold_squared, &normal_norm);
    merge_distance_outcome(
        compare_reals_with_policy(&numerator_squared, &scaled_threshold, policy),
        certainty,
        stage,
    )
}

/// Compare squared distance to a plane with any scalar threshold.
///
/// For a nonzero normal n, [`PlaneDistanceComparison::Distance`] compares
/// `(n·point + offset)²` with `threshold_squared * |n|²`. Scaling all
/// coefficients by the same nonzero factor preserves this ordering.
///
/// A zero normal defines either all space or the empty set. In that case
/// [`PlaneDistanceComparison::ZeroNormalResidual`] compares the squared
/// offset with the threshold. Scaling the equation can change this answer.
/// If only the terminal policy selects zero, the unscaled comparison
/// uses the full squared expression and can still depend on the point.
///
/// A borrowed nondyadic rational threshold enables the rational kernel.
/// The generic path retains the normal test and selected comparison.
/// An unresolved test returns Unknown. A terminal decision qualifies
/// the entire outcome, including the choice of quantity.
pub fn compare_point_plane_distance_squared_with_policy(
    point: &Point3,
    plane: &crate::plane::Plane3,
    threshold_squared: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<PlaneDistanceComparison> {
    if exact_non_dyadic_rational(threshold_squared)
        && let Some(outcome) =
            exact_rational_point_plane_distance_ordering(point, plane, threshold_squared)
    {
        return outcome;
    }
    let expression = point_plane_expression(point, plane);
    let numerator = mul_ref(&expression, &expression);
    let normal_norm = squared_point3_norm(&plane.normal);
    let mut trace = DecisionTrace::default();
    let zero_normal = match decided(
        compare_reals_with_policy(&normal_norm, &0.into(), policy),
        &mut trace,
    ) {
        Ok(order) => order == Ordering::Equal,
        Err(unknown) => return unknown.into_outcome(),
    };
    let comparison = if zero_normal {
        compare_reals_with_policy(&numerator, threshold_squared, policy)
    } else {
        let scaled_threshold = mul_ref(threshold_squared, &normal_norm);
        compare_reals_with_policy(&numerator, &scaled_threshold, policy)
    };
    match decided(comparison, &mut trace) {
        Ok(order) => PredicateOutcome::decided(
            if zero_normal {
                PlaneDistanceComparison::ZeroNormalResidual(order)
            } else {
                PlaneDistanceComparison::Distance(order)
            },
            trace.certainty,
            trace.stage,
        ),
        Err(unknown) => unknown.into_outcome(),
    }
}

/// Classify the intersection of two closed balls using ordinary radii.
///
/// Check the radii in argument order, stopping at the first negative
/// or unresolved sign. A negative radius gives [`PredicateError::NegativeRadius`].
/// An unresolved test returns `Ok(PredicateOutcome::Unknown { .. })`.
///
/// Compare squared center distance with `(first_radius + second_radius)^2`.
/// The receipt includes both radius checks and this comparison. A qualified
/// sign leaves the result qualified. Containment and internal tangency
/// both give [`BallIntersection::StrictOverlap`]. To determine whether the
/// boundary spheres meet, the difference of radii also matters.
pub fn classify_ball3_intersection(
    first_center: &Point3,
    first_radius: &Real,
    second_center: &Point3,
    second_radius: &Real,
    policy: PredicatePolicy,
) -> crate::error::Result<PredicateOutcome<BallIntersection>> {
    let mut trace = DecisionTrace::default();
    for (operand, radius) in [first_radius, second_radius].into_iter().enumerate() {
        match decided(
            compare_reals_with_policy(radius, &0.into(), policy),
            &mut trace,
        ) {
            Ok(Ordering::Less) => return Err(PredicateError::NegativeRadius { operand }),
            Ok(_) => {}
            Err(unknown) => return Ok(unknown.into_outcome()),
        }
    }
    let radius_sum = add_ref(first_radius, second_radius);
    let radius_sum_squared = mul_ref(&radius_sum, &radius_sum);
    let distance = compare_point3_distance_with_rational_dispatch(
        first_center,
        second_center,
        &radius_sum_squared,
        policy,
    );
    let relation = match decided(distance, &mut trace) {
        Ok(Ordering::Less) => BallIntersection::StrictOverlap,
        Ok(Ordering::Equal) => BallIntersection::ExternalContact,
        Ok(Ordering::Greater) => BallIntersection::Disjoint,
        Err(unknown) => return Ok(unknown.into_outcome()),
    };
    Ok(PredicateOutcome::decided(
        relation,
        trace.certainty,
        trace.stage,
    ))
}

/// Compare minimum squared distance from a point to a closed axis-aligned
/// box with a scalar threshold. Each pair of corner coordinates may be
/// reversed or equal. A negative threshold is a valid comparison operand.
///
/// For a nonnegative squared radius, Less or Equal means the box meets
/// the closed ball. Equal includes a zero-radius center anywhere in the
/// box. Less can hold for a singleton box. Neither case establishes
/// positive intersection volume or classifies the entire box.
///
/// Order and clamp each axis in x, y, z order, then sum the squared
/// displacements. If the two endpoints tie only at the approximate
/// terminal, retain both extrema as exact expressions using an absolute
/// difference. This can introduce a square root into the scalar graph.
/// The receipt still includes the approximate tie. A terminal clamp
/// or final comparison can also be approximate. Unknown stops the query.
pub fn compare_point_aabb3_distance_squared(
    point: &Point3,
    first: &Point3,
    second: &Point3,
    threshold_squared: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<Ordering> {
    let mut trace = DecisionTrace::default();
    let mut delta = |value, a, b| outside_interval_delta(value, a, b, policy, &mut trace);
    let dx = match delta(&point.x, &first.x, &second.x) {
        Ok(v) => v,
        Err(unknown) => return unknown.into_outcome(),
    };
    let dy = match delta(&point.y, &first.y, &second.y) {
        Ok(v) => v,
        Err(unknown) => return unknown.into_outcome(),
    };
    let dz = match delta(&point.z, &first.z, &second.z) {
        Ok(v) => v,
        Err(unknown) => return unknown.into_outcome(),
    };
    let distance_squared =
        Real::signed_product_sum([true; 3], [[&dx, &dx], [&dy, &dy], [&dz, &dz]]);
    merge_distance_outcome(
        compare_reals_with_policy(&distance_squared, threshold_squared, policy),
        trace.certainty,
        trace.stage,
    )
}

/// Compare squared Euclidean distance between two spatial points with
/// any scalar threshold, including negative values. For a nonnegative
/// squared radius, Less, Equal and Greater locate a query inside, on
/// or outside the sphere centered at the other point.
///
/// Build the squared distance as a Real expression and forward the
/// policy comparison with its certainty and stage or unresolved reason.
pub fn compare_point3_distance_squared_to_threshold(
    first: &Point3,
    second: &Point3,
    threshold_squared: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<Ordering> {
    let distance_squared = squared_distance3(first, second);
    compare_reals_with_policy(&distance_squared, threshold_squared, policy)
}

/// Compute distance to the closed interval between two endpoints.
/// Order them first, then test the lower bound. A strict lower violation
/// skips the upper test. A contained value contributes zero. Record each
/// decided comparison and return the first unresolved reason unchanged.
///
/// With an approximate endpoint tie, subtract max(first−second, 0)
/// from first and add it to second. Assuming the supplied order here
/// can change even a well-separated squared-distance comparison.
#[inline(always)]
fn outside_interval_delta(
    value: &Real,
    first: &Real,
    second: &Real,
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Result<Real, UnknownDecision> {
    let order = compare_reals_with_policy(first, second, policy);
    let terminal = matches!(
        order,
        PredicateOutcome::Decided {
            certainty: Certainty::Approximate,
            ..
        }
    );
    let bounds;
    let (min, max) = match decided(order, trace)? {
        Ordering::Greater => (second, first),
        Ordering::Equal if terminal => {
            let excess = positive_difference(first, second);
            bounds = (sub_ref(first, &excess), add_ref(second, &excess));
            (&bounds.0, &bounds.1)
        }
        _ => (first, second),
    };
    if decided(compare_reals_with_policy(value, min, policy), trace)? == Ordering::Less {
        return Ok(sub_ref(min, value));
    }
    Ok(
        if decided(compare_reals_with_policy(value, max, policy), trace)? == Ordering::Greater {
            sub_ref(value, max)
        } else {
            Real::from(0)
        },
    )
}

/// Compare the minimum of three closed-edge squared distances with the threshold.
///
/// Queries AB, BC, CA in order. A Less result is sufficient by itself and returns
/// immediately with that edge's receipt, even after earlier Unknown or weaker
/// decisions. Otherwise remembers the first Unknown and returns it after the scan;
/// only an entirely decided scan can yield Equal or Greater with combined receipts.
fn compare_point_triangle_edge_minimum(
    point: &Point3,
    a: &Point3,
    b: &Point3,
    c: &Point3,
    threshold_squared: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<Ordering> {
    let mut certainty = Certainty::Exact;
    let mut stage = Escalation::Structural;
    let mut equal = false;
    let mut unknown = None;
    for (start, end) in [(a, b), (b, c), (c, a)] {
        match compare_point_segment3_distance_squared_with_policy(
            point,
            start,
            end,
            threshold_squared,
            policy,
        ) {
            PredicateOutcome::Decided {
                value: Ordering::Less,
                certainty,
                stage,
            } => return PredicateOutcome::decided(Ordering::Less, certainty, stage),
            PredicateOutcome::Decided {
                value,
                certainty: decision_certainty,
                stage: decision_stage,
            } => {
                equal |= value == Ordering::Equal;
                certainty = max_certainty(certainty, decision_certainty);
                stage = max_stage(stage, decision_stage);
            }
            PredicateOutcome::Unknown {
                needed,
                stage: unknown_stage,
            } => {
                unknown.get_or_insert((needed, unknown_stage));
            }
        }
    }
    if let Some((needed, stage)) = unknown {
        PredicateOutcome::unknown(needed, stage)
    } else {
        PredicateOutcome::decided(
            if equal {
                Ordering::Equal
            } else {
                Ordering::Greater
            },
            certainty,
            stage,
        )
    }
}

/// Merge incoming certainty/stage into a decided distance outcome; forward Unknown unchanged.
fn merge_distance_outcome(
    outcome: PredicateOutcome<Ordering>,
    certainty: Certainty,
    stage: Escalation,
) -> PredicateOutcome<Ordering> {
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty: decision_certainty,
            stage: decision_stage,
        } => PredicateOutcome::decided(
            value,
            max_certainty(certainty, decision_certainty),
            max_stage(stage, decision_stage),
        ),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Compare spatial point distance with an arbitrary scalar threshold under policy.
///
/// A borrowed nondyadic rational threshold first enables the all-rational kernel;
/// otherwise compares the constructed squared-distance expression. Returns the
/// selected comparison receipt, without validating threshold nonnegativity.
fn compare_point3_distance_with_rational_dispatch(
    point: &Point3,
    target: &Point3,
    threshold_squared: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<Ordering> {
    if exact_non_dyadic_rational(threshold_squared)
        && let Some(outcome) =
            exact_rational_point3_distance_threshold_ordering(point, target, threshold_squared)
    {
        return outcome;
    }
    compare_point3_distance_squared_to_threshold(point, target, threshold_squared, policy)
}

/// Compare planar point distance with an arbitrary scalar threshold under policy.
///
/// Tries the all-rational kernel only for a borrowed nondyadic rational threshold,
/// then falls back to Real expressions. Preserves the selected comparison outcome.
fn compare_point2_distance_squared_to_threshold_with_policy(
    point: &Point2,
    target: &Point2,
    threshold_squared: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<Ordering> {
    if exact_non_dyadic_rational(threshold_squared)
        && let Some(outcome) =
            exact_rational_point2_distance_threshold_ordering(point, target, threshold_squared)
    {
        return outcome;
    }
    let distance_squared = squared_distance2(point, target);
    compare_reals_with_policy(&distance_squared, threshold_squared, policy)
}

/// Compare squared distance to a closed planar segment with a scalar threshold.
///
/// Tests the direction norm, then projection against zero and that norm to select
/// endpoint a, endpoint b, or the interior line. The interior comparison is
/// `cross(point-a,b-a)^2` versus `threshold_squared * |b-a|^2`. Coincident endpoints
/// use distance to a; negative thresholds are compared without rejection.
///
/// No whole-segment rational dispatch runs here. The receipt combines
/// the norm, each projection test reached and the selected distance
/// comparison. An encountered Unknown propagates.
pub fn compare_point_segment2_distance_squared_with_policy(
    point: &Point2,
    a: &Point2,
    b: &Point2,
    threshold_squared: &Real,
    policy: PredicatePolicy,
) -> PredicateOutcome<Ordering> {
    let direction = vector2_between(a, b);
    let direction_norm = norm_squared2(&direction);
    let mut trace = DecisionTrace::default();
    let endpoint_distance = |endpoint| {
        compare_point2_distance_squared_to_threshold_with_policy(
            point,
            endpoint,
            threshold_squared,
            policy,
        )
    };
    let outcome = match decided(
        compare_reals_with_policy(&direction_norm, &0.into(), policy),
        &mut trace,
    ) {
        Ok(Ordering::Equal) => endpoint_distance(a),
        Ok(_) => {
            let ap = vector2_between(a, point);
            let projection = dot2(&ap, &direction);
            match projected_endpoint(a, b, &projection, &direction_norm, policy, &mut trace) {
                Ok(Some(endpoint)) => endpoint_distance(endpoint),
                Ok(None) => {
                    let cross =
                        sub_ref(&mul_ref(&ap.x, &direction.y), &mul_ref(&ap.y, &direction.x));
                    let numerator = mul_ref(&cross, &cross);
                    let scaled_threshold = mul_ref(threshold_squared, &direction_norm);
                    compare_reals_with_policy(&numerator, &scaled_threshold, policy)
                }
                Err(unknown) => return unknown.into_outcome(),
            }
        }
        Err(unknown) => return unknown.into_outcome(),
    };
    merge_distance_outcome(outcome, trace.certainty, trace.stage)
}

/// Construct `(right.x-left.x)^2 + (right.y-left.y)^2` as Real expressions.
fn squared_distance2(left: &Point2, right: &Point2) -> Real {
    let dx = sub_ref(&right.x, &left.x);
    let dy = sub_ref(&right.y, &left.y);
    add_ref(&mul_ref(&dx, &dx), &mul_ref(&dy, &dy))
}

/// Compare planar squared distances using one fused rational signed product sum.
///
/// Requires borrowed exact rationals for all six coordinates; otherwise returns
/// None without symbolic normalization. Success carries Exact/Exact.
#[inline]
fn exact_rational_point2_distance_ordering(
    anchor: &Point2,
    left: &Point2,
    right: &Point2,
) -> Option<PredicateOutcome<Ordering>> {
    let ax = anchor.x.exact_rational_ref()?;
    let ay = anchor.y.exact_rational_ref()?;
    let lx = left.x.exact_rational_ref()?;
    let ly = left.y.exact_rational_ref()?;
    let rx = right.x.exact_rational_ref()?;
    let ry = right.y.exact_rational_ref()?;
    let ldx = lx - ax;
    let ldy = ly - ay;
    let rdx = rx - ax;
    let rdy = ry - ay;
    Some(exact_distance_outcome(
        Rational::signed_product_sum_ordering(
            [true, true, false, false],
            [[&ldx, &ldx], [&ldy, &ldy], [&rdx, &rdx], [&rdy, &rdy]],
        ),
    ))
}

/// Compare spatial squared distances using a fused rational signed product sum.
///
/// Requires borrowed exact rationals for all nine coordinates, otherwise None.
/// No symbolic normalization is attempted; success carries Exact/Exact.
#[inline]
fn exact_rational_point3_distance_ordering(
    anchor: &Point3,
    left: &Point3,
    right: &Point3,
) -> Option<PredicateOutcome<Ordering>> {
    let ax = anchor.x.exact_rational_ref()?;
    let ay = anchor.y.exact_rational_ref()?;
    let az = anchor.z.exact_rational_ref()?;
    let lx = left.x.exact_rational_ref()?;
    let ly = left.y.exact_rational_ref()?;
    let lz = left.z.exact_rational_ref()?;
    let rx = right.x.exact_rational_ref()?;
    let ry = right.y.exact_rational_ref()?;
    let rz = right.z.exact_rational_ref()?;
    let ldx = lx - ax;
    let ldy = ly - ay;
    let ldz = lz - az;
    let rdx = rx - ax;
    let rdy = ry - ay;
    let rdz = rz - az;
    Some(exact_distance_outcome(
        Rational::signed_product_sum_ordering(
            [true, true, true, false, false, false],
            [
                [&ldx, &ldx],
                [&ldy, &ldy],
                [&ldz, &ldz],
                [&rdx, &rdx],
                [&rdy, &rdy],
                [&rdz, &rdz],
            ],
        ),
    ))
}

/// Attach Exact/Exact to the rational planar threshold comparison, or forward its None.
#[inline]
fn exact_rational_point2_distance_threshold_ordering(
    point: &Point2,
    target: &Point2,
    threshold_squared: &Real,
) -> Option<PredicateOutcome<Ordering>> {
    Some(exact_distance_outcome(
        exact_rational_point2_distance_threshold(point, target, threshold_squared)?,
    ))
}

/// Compare planar squared distance minus threshold in one rational product sum.
///
/// Returns None if any coordinate or threshold lacks a borrowed exact rational.
/// The threshold may be negative; no geometric radius validation occurs.
#[inline]
fn exact_rational_point2_distance_threshold(
    point: &Point2,
    target: &Point2,
    threshold_squared: &Real,
) -> Option<Ordering> {
    let px = point.x.exact_rational_ref()?;
    let py = point.y.exact_rational_ref()?;
    let tx = target.x.exact_rational_ref()?;
    let ty = target.y.exact_rational_ref()?;
    let threshold = threshold_squared.exact_rational_ref()?;
    let dx = px - tx;
    let dy = py - ty;
    let one = Rational::one();
    Some(Rational::signed_product_sum_ordering(
        [true, true, false],
        [[&dx, &dx], [&dy, &dy], [threshold, &one]],
    ))
}

/// Attach Exact/Exact to the rational spatial threshold comparison, or forward its None.
#[inline]
fn exact_rational_point3_distance_threshold_ordering(
    point: &Point3,
    target: &Point3,
    threshold_squared: &Real,
) -> Option<PredicateOutcome<Ordering>> {
    Some(exact_distance_outcome(
        exact_rational_point3_distance_threshold(point, target, threshold_squared)?,
    ))
}

/// Compare spatial squared distance minus threshold in one rational product sum.
///
/// Requires borrowed exact rationals for all coordinates and threshold, otherwise
/// None. Does not normalize symbolic expressions or validate a radius domain.
#[inline]
fn exact_rational_point3_distance_threshold(
    point: &Point3,
    target: &Point3,
    threshold_squared: &Real,
) -> Option<Ordering> {
    let px = point.x.exact_rational_ref()?;
    let py = point.y.exact_rational_ref()?;
    let pz = point.z.exact_rational_ref()?;
    let tx = target.x.exact_rational_ref()?;
    let ty = target.y.exact_rational_ref()?;
    let tz = target.z.exact_rational_ref()?;
    let threshold = threshold_squared.exact_rational_ref()?;
    let dx = px - tx;
    let dy = py - ty;
    let dz = pz - tz;
    let one = Rational::one();
    Some(Rational::signed_product_sum_ordering(
        [true, true, true, false],
        [[&dx, &dx], [&dy, &dy], [&dz, &dz], [threshold, &one]],
    ))
}

/// Classify circle/line contact entirely with borrowed rational data, or return None.
///
/// Zero direction yields DegenerateLine; otherwise compares squared cross product
/// with radius_squared times squared direction. Every result is Exact/Exact, but
/// radius nonnegativity is a caller precondition. Supports dyadic values too;
/// the public caller's nondyadic gate is a dispatch choice.
#[inline]
fn exact_rational_circle_line2(
    center: &Point2,
    radius_squared: &Real,
    a: &Point2,
    b: &Point2,
) -> Option<PredicateOutcome<CircleLineRelation>> {
    let cx = center.x.exact_rational_ref()?;
    let cy = center.y.exact_rational_ref()?;
    let ax = a.x.exact_rational_ref()?;
    let ay = a.y.exact_rational_ref()?;
    let bx = b.x.exact_rational_ref()?;
    let by = b.y.exact_rational_ref()?;
    let radius = radius_squared.exact_rational_ref()?;
    let dx = bx - ax;
    let dy = by - ay;
    let direction_norm = Rational::signed_product_sum([true; 2], [[&dx, &dx], [&dy, &dy]]);
    if direction_norm.is_zero() {
        return Some(PredicateOutcome::decided(
            CircleLineRelation::DegenerateLine,
            Certainty::Exact,
            Escalation::Exact,
        ));
    }
    let ox = cx - ax;
    let oy = cy - ay;
    let cross = Rational::signed_product_sum([true, false], [[&ox, &dy], [&oy, &dx]]);
    let ordering = Rational::signed_product_sum_ordering(
        [true, false],
        [[&cross, &cross], [radius, &direction_norm]],
    );
    let relation = match ordering {
        Ordering::Less => CircleLineRelation::Secant,
        Ordering::Equal => CircleLineRelation::Tangent,
        Ordering::Greater => CircleLineRelation::Disjoint,
    };
    Some(PredicateOutcome::decided(
        relation,
        Certainty::Exact,
        Escalation::Exact,
    ))
}

/// Apply the circle/segment endpoint partition using rational arithmetic only.
///
/// Requires borrowed rationals for all coordinates and radius_squared, otherwise
/// None; does not validate the radius domain. Handles collapse, endpoint contacts,
/// inside/outside partitions, and the projected minimum for two outside endpoints.
/// Shares the generic [`CircleSegmentRelation`] partition and returns
/// Exact/Exact. Dyadic values are supported when this helper is called directly.
#[inline]
fn exact_rational_circle_segment2(
    center: &Point2,
    radius_squared: &Real,
    a: &Point2,
    b: &Point2,
) -> Option<PredicateOutcome<CircleSegmentRelation>> {
    let cx = center.x.exact_rational_ref()?;
    let cy = center.y.exact_rational_ref()?;
    let ax = a.x.exact_rational_ref()?;
    let ay = a.y.exact_rational_ref()?;
    let bx = b.x.exact_rational_ref()?;
    let by = b.y.exact_rational_ref()?;
    let radius = radius_squared.exact_rational_ref()?;
    let dx = bx - ax;
    let dy = by - ay;
    let direction_norm = Rational::signed_product_sum([true; 2], [[&dx, &dx], [&dy, &dy]]);
    let a_distance = exact_rational_point2_distance_threshold(a, center, radius_squared)?;
    if direction_norm.is_zero() {
        let relation = circle_point_relation(a_distance);
        return Some(PredicateOutcome::decided(
            relation,
            Certainty::Exact,
            Escalation::Exact,
        ));
    }
    let b_distance = exact_rational_point2_distance_threshold(b, center, radius_squared)?;
    let relation = if let Some(relation) = circle_endpoint_relation(a_distance, b_distance) {
        relation
    } else {
        let apx = cx - ax;
        let apy = cy - ay;
        let projection = Rational::signed_product_sum([true; 2], [[&apx, &dx], [&apy, &dy]]);
        let distance_ordering = if !projection.is_positive() {
            a_distance
        } else if projection >= direction_norm {
            b_distance
        } else {
            let cross = Rational::signed_product_sum([true, false], [[&apx, &dy], [&apy, &dx]]);
            Rational::signed_product_sum_ordering(
                [true, false],
                [[&cross, &cross], [radius, &direction_norm]],
            )
        };
        circle_outside_relation(distance_ordering)
    };
    Some(PredicateOutcome::decided(
        relation,
        Certainty::Exact,
        Escalation::Exact,
    ))
}

/// Compare rational squared line distance against a rational threshold, or return None.
///
/// All coordinates and threshold must expose borrowed exact rationals. Collapsed
/// endpoints reduce to point distance; otherwise a fused cross-norm/threshold sum
/// avoids division. Success is Exact/Exact; negative thresholds are allowed.
#[inline]
fn exact_rational_point_line3_distance_ordering(
    point: &Point3,
    a: &Point3,
    b: &Point3,
    threshold_squared: &Real,
) -> Option<PredicateOutcome<Ordering>> {
    let [
        Some(px),
        Some(py),
        Some(pz),
        Some(ax),
        Some(ay),
        Some(az),
        Some(bx),
        Some(by),
        Some(bz),
        Some(threshold),
    ] = [
        &point.x,
        &point.y,
        &point.z,
        &a.x,
        &a.y,
        &a.z,
        &b.x,
        &b.y,
        &b.z,
        threshold_squared,
    ]
    .map(Real::exact_rational_ref)
    else {
        return None;
    };
    let dx = bx - ax;
    let dy = by - ay;
    let dz = bz - az;
    let direction_norm =
        Rational::signed_product_sum([true; 3], [[&dx, &dx], [&dy, &dy], [&dz, &dz]]);
    if direction_norm.is_zero() {
        return exact_rational_point3_distance_threshold_ordering(point, a, threshold_squared);
    }
    let ox = px - ax;
    let oy = py - ay;
    let oz = pz - az;
    let cross_x = Rational::signed_product_sum([true, false], [[&oy, &dz], [&oz, &dy]]);
    let cross_y = Rational::signed_product_sum([true, false], [[&oz, &dx], [&ox, &dz]]);
    let cross_z = Rational::signed_product_sum([true, false], [[&ox, &dy], [&oy, &dx]]);
    Some(exact_distance_outcome(
        Rational::signed_product_sum_ordering(
            [true, true, true, false],
            [
                [&cross_x, &cross_x],
                [&cross_y, &cross_y],
                [&cross_z, &cross_z],
                [threshold, &direction_norm],
            ],
        ),
    ))
}

/// Select a rational closest endpoint or interior line and compare its squared distance.
///
/// Coordinates must expose borrowed exact rationals; the selected delegate also
/// requires a rational threshold. Collapse uses a; projection <= 0 uses a and
/// projection >= squared direction uses b. Missing rational data gives None;
/// success is Exact/Exact, without threshold-domain validation.
#[inline]
fn exact_rational_point_segment3_distance_ordering(
    point: &Point3,
    a: &Point3,
    b: &Point3,
    threshold_squared: &Real,
) -> Option<PredicateOutcome<Ordering>> {
    let [
        Some(px),
        Some(py),
        Some(pz),
        Some(ax),
        Some(ay),
        Some(az),
        Some(bx),
        Some(by),
        Some(bz),
    ] = [
        &point.x, &point.y, &point.z, &a.x, &a.y, &a.z, &b.x, &b.y, &b.z,
    ]
    .map(Real::exact_rational_ref)
    else {
        return None;
    };
    let dx = bx - ax;
    let dy = by - ay;
    let dz = bz - az;
    let direction_norm =
        Rational::signed_product_sum([true; 3], [[&dx, &dx], [&dy, &dy], [&dz, &dz]]);
    if direction_norm.is_zero() {
        return exact_rational_point3_distance_threshold_ordering(point, a, threshold_squared);
    }
    let apx = px - ax;
    let apy = py - ay;
    let apz = pz - az;
    let projection =
        Rational::signed_product_sum([true; 3], [[&apx, &dx], [&apy, &dy], [&apz, &dz]]);
    if !projection.is_positive() {
        return exact_rational_point3_distance_threshold_ordering(point, a, threshold_squared);
    }
    if projection >= direction_norm {
        return exact_rational_point3_distance_threshold_ordering(point, b, threshold_squared);
    }
    exact_rational_point_line3_distance_ordering(point, a, b, threshold_squared)
}

/// Compare rational closed-triangle distance by projection numerators or edge minimum.
///
/// Requires borrowed exact rationals for every coordinate and threshold, otherwise
/// None. Zero normal or an outside orthogonal projection uses AB/BC/CA distances;
/// an included projection uses squared plane expression scaled by squared normal.
/// No division or closest-point construction is required. Success is Exact/Exact,
/// including dyadic data and degenerate triangles; thresholds are not validated.
#[inline]
fn exact_rational_point_triangle3_distance_ordering(
    point: &Point3,
    a: &Point3,
    b: &Point3,
    c: &Point3,
    threshold_squared: &Real,
) -> Option<PredicateOutcome<Ordering>> {
    let [
        Some(px),
        Some(py),
        Some(pz),
        Some(ax),
        Some(ay),
        Some(az),
        Some(bx),
        Some(by),
        Some(bz),
        Some(cx),
        Some(cy),
        Some(cz),
        Some(threshold),
    ] = [
        &point.x,
        &point.y,
        &point.z,
        &a.x,
        &a.y,
        &a.z,
        &b.x,
        &b.y,
        &b.z,
        &c.x,
        &c.y,
        &c.z,
        threshold_squared,
    ]
    .map(Real::exact_rational_ref)
    else {
        return None;
    };

    let abx = bx - ax;
    let aby = by - ay;
    let abz = bz - az;
    let acx = cx - ax;
    let acy = cy - ay;
    let acz = cz - az;
    let apx = px - ax;
    let apy = py - ay;
    let apz = pz - az;
    let normal_x = Rational::signed_product_sum([true, false], [[&aby, &acz], [&abz, &acy]]);
    let normal_y = Rational::signed_product_sum([true, false], [[&abz, &acx], [&abx, &acz]]);
    let normal_z = Rational::signed_product_sum([true, false], [[&abx, &acy], [&aby, &acx]]);
    let normal_norm = Rational::signed_product_sum(
        [true; 3],
        [
            [&normal_x, &normal_x],
            [&normal_y, &normal_y],
            [&normal_z, &normal_z],
        ],
    );
    if normal_norm.is_zero() {
        return exact_rational_point_triangle_edge_minimum(point, a, b, c, threshold_squared)
            .map(exact_distance_outcome);
    }

    let ab_norm =
        Rational::signed_product_sum([true; 3], [[&abx, &abx], [&aby, &aby], [&abz, &abz]]);
    let ac_norm =
        Rational::signed_product_sum([true; 3], [[&acx, &acx], [&acy, &acy], [&acz, &acz]]);
    let ab_ac = Rational::signed_product_sum([true; 3], [[&abx, &acx], [&aby, &acy], [&abz, &acz]]);
    let ap_ab = Rational::signed_product_sum([true; 3], [[&apx, &abx], [&apy, &aby], [&apz, &abz]]);
    let ap_ac = Rational::signed_product_sum([true; 3], [[&apx, &acx], [&apy, &acy], [&apz, &acz]]);
    let determinant =
        Rational::signed_product_sum([true, false], [[&ab_norm, &ac_norm], [&ab_ac, &ab_ac]]);
    let beta_numerator =
        Rational::signed_product_sum([true, false], [[&ac_norm, &ap_ab], [&ab_ac, &ap_ac]]);
    let gamma_numerator =
        Rational::signed_product_sum([true, false], [[&ab_norm, &ap_ac], [&ab_ac, &ap_ab]]);
    let beta_gamma = &beta_numerator + &gamma_numerator;
    let alpha_numerator = &determinant - &beta_gamma;
    if alpha_numerator.is_negative()
        || beta_numerator.is_negative()
        || gamma_numerator.is_negative()
    {
        return exact_rational_point_triangle_edge_minimum(point, a, b, c, threshold_squared)
            .map(exact_distance_outcome);
    }

    let signed_distance_numerator = Rational::signed_product_sum(
        [true; 3],
        [[&apx, &normal_x], [&apy, &normal_y], [&apz, &normal_z]],
    );
    Some(exact_distance_outcome(
        Rational::signed_product_sum_ordering(
            [true, false],
            [
                [&signed_distance_numerator, &signed_distance_numerator],
                [threshold, &normal_norm],
            ],
        ),
    ))
}

/// Compare rational distances to AB, BC, CA, stopping at the first Less.
///
/// None from any visited delegate returns immediately. If all decide without Less,
/// any Equal yields Equal, otherwise Greater. Extracts values from delegates that
/// produce Exact/Exact; this helper returns only the ordering.
#[inline]
fn exact_rational_point_triangle_edge_minimum(
    point: &Point3,
    a: &Point3,
    b: &Point3,
    c: &Point3,
    threshold_squared: &Real,
) -> Option<Ordering> {
    let mut equal = false;
    for (start, end) in [(a, b), (b, c), (c, a)] {
        match exact_rational_point_segment3_distance_ordering(point, start, end, threshold_squared)?
            .value()?
        {
            Ordering::Less => return Some(Ordering::Less),
            Ordering::Equal => equal = true,
            Ordering::Greater => {}
        }
    }
    Some(if equal {
        Ordering::Equal
    } else {
        Ordering::Greater
    })
}

/// Compare rational plane-expression square with a scaled threshold, or return None.
///
/// Requires borrowed rational point, normal, offset, and threshold data. For zero
/// normal compares offset squared directly with threshold, matching the generic
/// scalar fallback rather than geometric distance to that equation. Success is
/// Exact/Exact; there is no plane validity or threshold-domain check.
#[inline]
fn exact_rational_point_plane_distance_ordering(
    point: &Point3,
    plane: &crate::plane::Plane3,
    threshold_squared: &Real,
) -> Option<PredicateOutcome<PlaneDistanceComparison>> {
    let [
        Some(px),
        Some(py),
        Some(pz),
        Some(nx),
        Some(ny),
        Some(nz),
        Some(offset),
        Some(threshold),
    ] = [
        &point.x,
        &point.y,
        &point.z,
        &plane.normal.x,
        &plane.normal.y,
        &plane.normal.z,
        &plane.offset,
        threshold_squared,
    ]
    .map(Real::exact_rational_ref)
    else {
        return None;
    };
    let one = Rational::one();
    let expression =
        Rational::signed_product_sum([true; 4], [[nx, px], [ny, py], [nz, pz], [offset, &one]]);
    let normal_norm = Rational::signed_product_sum([true; 3], [[nx, nx], [ny, ny], [nz, nz]]);
    let result = if normal_norm.is_zero() {
        PlaneDistanceComparison::ZeroNormalResidual(Rational::signed_product_sum_ordering(
            [true, false],
            [[&expression, &expression], [threshold, &one]],
        ))
    } else {
        PlaneDistanceComparison::Distance(Rational::signed_product_sum_ordering(
            [true, false],
            [[&expression, &expression], [threshold, &normal_norm]],
        ))
    };
    Some(PredicateOutcome::decided(
        result,
        Certainty::Exact,
        Escalation::Exact,
    ))
}

/// Attach Exact certainty and Exact escalation to a rationally established ordering.
#[inline]
fn exact_distance_outcome(ordering: Ordering) -> PredicateOutcome<Ordering> {
    PredicateOutcome::decided(ordering, Certainty::Exact, Escalation::Exact)
}

/// Test whether a scalar exposes a borrowed rational whose denominator is not a power of two.
///
/// This is a dispatch gate, not a proof that other representations are irrational;
/// it does not ask for an exact rational normal form.
#[inline(always)]
fn exact_non_dyadic_rational(value: &Real) -> bool {
    value
        .exact_rational_ref()
        .is_some_and(|rational| !rational.is_dyadic())
}

/// Construct the sum of squared coordinate differences for two spatial points.
fn squared_distance3(left: &Point3, right: &Point3) -> Real {
    let dx = sub_ref(&right.x, &left.x);
    let dy = sub_ref(&right.y, &left.y);
    let dz = sub_ref(&right.z, &left.z);
    let xy = add_ref(&mul_ref(&dx, &dx), &mul_ref(&dy, &dy));
    add_ref(&xy, &mul_ref(&dz, &dz))
}

/// Private unnormalized planar displacement expressions used by distance formulas.
#[derive(Clone, Debug)]
struct Vector2Real {
    /// X component of the unnormalized vector expression.
    x: Real,
    /// Y component of the unnormalized vector expression.
    y: Real,
}

/// Construct the planar displacement end-start without any length or nonzero test.
fn vector2_between(start: &Point2, end: &Point2) -> Vector2Real {
    Vector2Real {
        x: sub_ref(&end.x, &start.x),
        y: sub_ref(&end.y, &start.y),
    }
}

/// Construct a planar dot product using the shared signed-product-sum kernel.
fn dot2(left: &Vector2Real, right: &Vector2Real) -> Real {
    Real::signed_product_sum([true; 2], [[&left.x, &right.x], [&left.y, &right.y]])
}

/// Construct the sum of two squared displacement components without taking a square root.
fn norm_squared2(vector: &Vector2Real) -> Real {
    Real::signed_product_sum([true; 2], [[&vector.x, &vector.x], [&vector.y, &vector.y]])
}

/// Private unnormalized spatial vector expressions for projection, normal, and distance formulas.
#[derive(Clone, Debug)]
struct Vector3Real {
    /// X component of the unnormalized vector expression.
    x: Real,
    /// Y component of the unnormalized vector expression.
    y: Real,
    /// Z component of the unnormalized vector expression.
    z: Real,
}

/// Construct the spatial displacement end-start without a nondegeneracy test.
fn vector3_between(start: &Point3, end: &Point3) -> Vector3Real {
    Vector3Real {
        x: sub_ref(&end.x, &start.x),
        y: sub_ref(&end.y, &start.y),
        z: sub_ref(&end.z, &start.z),
    }
}

/// Construct left cross right from three differences of Real products, without resolving signs.
fn cross3(left: &Vector3Real, right: &Vector3Real) -> Vector3Real {
    Vector3Real {
        x: sub_ref(&mul_ref(&left.y, &right.z), &mul_ref(&left.z, &right.y)),
        y: sub_ref(&mul_ref(&left.z, &right.x), &mul_ref(&left.x, &right.z)),
        z: sub_ref(&mul_ref(&left.x, &right.y), &mul_ref(&left.y, &right.x)),
    }
}

/// Construct a spatial dot product with the shared signed-product-sum kernel.
fn dot3(left: &Vector3Real, right: &Vector3Real) -> Real {
    Real::signed_product_sum(
        [true; 3],
        [
            [&left.x, &right.x],
            [&left.y, &right.y],
            [&left.z, &right.z],
        ],
    )
}

/// Construct the sum of three squared vector components without normalizing the vector.
fn norm_squared3(vector: &Vector3Real) -> Real {
    Real::signed_product_sum(
        [true; 3],
        [
            [&vector.x, &vector.x],
            [&vector.y, &vector.y],
            [&vector.z, &vector.z],
        ],
    )
}

/// Treat point coordinates as a vector and form their squared norm.
fn squared_point3_norm(point: &Point3) -> Real {
    Real::signed_product_sum(
        [true; 3],
        [
            [&point.x, &point.x],
            [&point.y, &point.y],
            [&point.z, &point.z],
        ],
    )
}

/// Construct `plane.normal . point + plane.offset` as a four-term signed product sum.
fn point_plane_expression(point: &Point3, plane: &crate::plane::Plane3) -> Real {
    let one = Real::one();
    Real::signed_product_sum(
        [true; 4],
        [
            [&plane.normal.x, &point.x],
            [&plane.normal.y, &point.y],
            [&plane.normal.z, &point.z],
            [&plane.offset, &one],
        ],
    )
}

/// Finite distance, contact-label, rational-kernel, and policy-receipt controls.
///
/// Most tests compare values; the rational and AABB-specific controls also inspect
/// selected complete receipts or dispatch counts. These are not exhaustive geometric
/// or representation-closure tests.
#[cfg(test)]
mod tests {
    use super::*;

    /// Policy authorizing the terminal approximation used by finite distance controls.
    const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

    /// Construct a planar fixture with exact integer coordinates.
    fn p2(x: i32, y: i32) -> Point2 {
        Point2::new(hyperreal::Real::from(x), hyperreal::Real::from(y))
    }

    /// Construct a spatial fixture with exact integer coordinates.
    fn p3(x: i32, y: i32, z: i32) -> Point3 {
        Point3::new(
            hyperreal::Real::from(x),
            hyperreal::Real::from(y),
            hyperreal::Real::from(z),
        )
    }

    /// Construct an exact integer ratio; panic if the denominator makes division invalid.
    fn r(numerator: i32, denominator: i32) -> Real {
        (Real::from(numerator) / Real::from(denominator)).unwrap()
    }

    /// Construct a planar point from two exact numerator/denominator pairs.
    fn rp2(x: (i32, i32), y: (i32, i32)) -> Point2 {
        Point2::new(r(x.0, x.1), r(y.0, y.1))
    }

    /// Construct a spatial point from three exact numerator/denominator pairs.
    fn rp3(x: (i32, i32), y: (i32, i32), z: (i32, i32)) -> Point3 {
        Point3::new(r(x.0, x.1), r(y.0, y.1), r(z.0, z.1))
    }

    /// Assert the original unit-circle identity normalizes to zero, then return the unresolved control.
    ///
    /// Separates that now-certified identity from the shared angle-addition expression
    /// used to exercise terminal-policy behavior.
    fn terminal_zero() -> Real {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let original = &sine * &sine + &cosine * &cosine - Real::one();
        // Preserve the original identity as a newly certified proof case.
        assert_eq!(
            original.exact_rational_normal_form(),
            Some(hyperreal::Rational::zero())
        );
        // A separate angle-addition identity retains the terminal-policy control.
        crate::test_support::terminally_unresolved_zero()
    }

    /// Translate an integer planar fixture by the symbolic vector (pi, e).
    fn shifted2(x: i32, y: i32) -> Point2 {
        Point2::new(Real::pi() + Real::from(x), Real::e() + Real::from(y))
    }

    /// Translate an integer spatial fixture by the symbolic vector (pi, e, pi).
    fn shifted3(x: i32, y: i32, z: i32) -> Point3 {
        Point3::new(
            Real::pi() + Real::from(x),
            Real::e() + Real::from(y),
            Real::pi() + Real::from(z),
        )
    }

    /// Check rational contact equality at squared distance 1/9.
    ///
    /// Circle tests compare relation values; line, segment, and plane tests assert the
    /// complete Equal/Exact/Exact outcome.
    #[test]
    fn exact_rational_distance_kernels_preserve_tangent_boundaries() {
        let zero2 = rp2((0, 1), (0, 1));
        let line_a2 = rp2((-1, 1), (1, 3));
        let line_b2 = rp2((1, 1), (1, 3));
        let threshold = r(1, 9);
        assert_eq!(
            exact_rational_circle_line2(&zero2, &threshold, &line_a2, &line_b2)
                .unwrap()
                .value(),
            Some(CircleLineRelation::Tangent)
        );
        assert_eq!(
            exact_rational_circle_segment2(&zero2, &threshold, &line_a2, &line_b2)
                .unwrap()
                .value(),
            Some(CircleSegmentRelation::InteriorTouch)
        );

        let point = rp3((0, 1), (1, 3), (0, 1));
        let a = rp3((-1, 1), (0, 1), (0, 1));
        let b = rp3((1, 1), (0, 1), (0, 1));
        let plane = crate::plane::Plane3::new(rp3((0, 1), (1, 1), (0, 1)), Real::from(0));
        assert_eq!(
            exact_rational_point_plane_distance_ordering(&point, &plane, &threshold),
            Some(PredicateOutcome::decided(
                PlaneDistanceComparison::Distance(Ordering::Equal),
                Certainty::Exact,
                Escalation::Exact
            ))
        );
        for outcome in [
            exact_rational_point_line3_distance_ordering(&point, &a, &b, &threshold),
            exact_rational_point_segment3_distance_ordering(&point, &a, &b, &threshold),
        ] {
            let outcome = outcome.expect("all inputs are exact rationals");
            assert!(matches!(
                outcome,
                PredicateOutcome::Decided {
                    value: Ordering::Equal,
                    certainty: Certainty::Exact,
                    stage: Escalation::Exact,
                }
            ));
        }
    }

    /// Check planar distance ordering for the 3-4-5, doubled, and reflected fixtures.
    ///
    /// Asserts ordering values; absence of square-root construction is established by
    /// implementation inspection, not a dispatch assertion in this test.
    #[test]
    fn squared_distance_comparison_avoids_square_roots() {
        let anchor = p2(0, 0);
        let near = p2(3, 4);
        let far = p2(6, 8);
        let also_near = p2(-3, -4);

        assert_eq!(
            crate::compare_point2_distance_squared(&anchor, &near, &far, APPROX).value(),
            Some(Ordering::Less)
        );
        assert_eq!(
            crate::compare_point2_distance_squared(&anchor, &near, &also_near, APPROX).value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            crate::compare_point2_distance_squared(&anchor, &far, &near, APPROX).value(),
            Some(Ordering::Greater)
        );
    }

    /// Check spatial distance ordering for (1,2,2), its double, and its reflection.
    ///
    /// Compares values only; the test does not count square-root dispatches.
    #[test]
    fn squared_distance3_comparison_avoids_square_roots() {
        let anchor = p3(0, 0, 0);
        let near = p3(1, 2, 2);
        let far = p3(2, 4, 4);
        let also_near = p3(-1, -2, -2);

        assert_eq!(
            crate::compare_point3_distance_squared(&anchor, &near, &far, APPROX).value(),
            Some(Ordering::Less)
        );
        assert_eq!(
            crate::compare_point3_distance_squared(&anchor, &near, &also_near, APPROX).value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            crate::compare_point3_distance_squared(&anchor, &far, &near, APPROX).value(),
            Some(Ordering::Greater)
        );
    }

    /// Check Inside, On, and Outside values for a ball of squared radius 25.
    #[test]
    fn spatial_point_distance_compares_with_squared_radius() {
        let center = p3(0, 0, 0);
        let radius_squared = hyperreal::Real::from(25);

        assert_eq!(
            crate::compare_point3_distance_squared_to_threshold(
                &center,
                &p3(1, 2, 2),
                &radius_squared,
                APPROX
            )
            .value(),
            Some(Ordering::Less)
        );
        assert_eq!(
            crate::compare_point3_distance_squared_to_threshold(
                &center,
                &p3(3, 4, 0),
                &radius_squared,
                APPROX
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            crate::compare_point3_distance_squared_to_threshold(
                &center,
                &p3(6, 0, 0),
                &radius_squared,
                APPROX
            )
            .value(),
            Some(Ordering::Greater)
        );
    }

    /// Check line-distance squared 25 against thresholds 24, 25, and 26 without asserting dispatch.
    #[test]
    fn point_line3_distance_comparison_is_scaled_without_division() {
        let point = p3(0, 3, 4);
        let a = p3(0, 0, 0);
        let b = p3(2, 0, 0);

        assert_eq!(
            crate::compare_point_line3_distance_squared(&point, &a, &b, &Real::from(24), APPROX)
                .value(),
            Some(Ordering::Greater)
        );
        assert_eq!(
            crate::compare_point_line3_distance_squared(&point, &a, &b, &Real::from(25), APPROX)
                .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            crate::compare_point_line3_distance_squared(&point, &a, &b, &Real::from(26), APPROX)
                .value(),
            Some(Ordering::Less)
        );
    }

    /// Check secant, tangent, disjoint, and coincident-endpoint line controls.
    #[test]
    fn circle_line2_relation_uses_squared_discriminant() {
        let center = p2(0, 0);
        let radius_squared = Real::from(25);

        assert_eq!(
            crate::classify_circle_line2(&center, &radius_squared, &p2(-10, 0), &p2(10, 0), APPROX)
                .unwrap()
                .value(),
            Some(CircleLineRelation::Secant)
        );
        assert_eq!(
            crate::classify_circle_line2(&center, &radius_squared, &p2(-10, 5), &p2(10, 5), APPROX)
                .unwrap()
                .value(),
            Some(CircleLineRelation::Tangent)
        );
        assert_eq!(
            crate::classify_circle_line2(&center, &radius_squared, &p2(-10, 6), &p2(10, 6), APPROX)
                .unwrap()
                .value(),
            Some(CircleLineRelation::Disjoint)
        );
        assert_eq!(
            crate::classify_circle_line2(&center, &radius_squared, &p2(1, 1), &p2(1, 1), APPROX)
                .unwrap()
                .value(),
            Some(CircleLineRelation::DegenerateLine)
        );
    }

    /// Check finite segment secant, tangent, contained, and disjoint relation values.
    #[test]
    fn circle_segment2_relation_respects_closed_segment_interval() {
        let center = p2(0, 0);
        let radius_squared = Real::from(25);

        assert_eq!(
            crate::classify_circle_segment2(
                &center,
                &radius_squared,
                &p2(-10, 0),
                &p2(10, 0),
                APPROX
            )
            .unwrap()
            .value(),
            Some(CircleSegmentRelation::TwoCrossings)
        );
        assert_eq!(
            crate::classify_circle_segment2(
                &center,
                &radius_squared,
                &p2(-10, 5),
                &p2(10, 5),
                APPROX
            )
            .unwrap()
            .value(),
            Some(CircleSegmentRelation::InteriorTouch)
        );
        assert_eq!(
            crate::classify_circle_segment2(
                &center,
                &radius_squared,
                &p2(-2, 0),
                &p2(2, 0),
                APPROX
            )
            .unwrap()
            .value(),
            Some(CircleSegmentRelation::ContainedInside)
        );
        assert_eq!(
            crate::classify_circle_segment2(
                &center,
                &radius_squared,
                &p2(6, 0),
                &p2(10, 0),
                APPROX
            )
            .unwrap()
            .value(),
            Some(CircleSegmentRelation::Disjoint)
        );
    }

    /// Check spatial segment distances for interior, beyond-b, and before-a projections.
    #[test]
    fn point_segment3_distance_comparison_selects_endpoint_or_interior() {
        let a = p3(0, 0, 0);
        let b = p3(10, 0, 0);

        assert_eq!(
            crate::compare_point_segment3_distance_squared(
                &p3(5, 3, 4),
                &a,
                &b,
                &Real::from(25),
                APPROX
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            crate::compare_point_segment3_distance_squared(
                &p3(13, 4, 0),
                &a,
                &b,
                &Real::from(25),
                APPROX
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            crate::compare_point_segment3_distance_squared(
                &p3(-1, 0, 0),
                &a,
                &b,
                &Real::from(0),
                APPROX
            )
            .value(),
            Some(Ordering::Greater)
        );
    }

    /// Check finite triangle face/edge/vertex distances and collinear/point degeneracy.
    ///
    /// Includes symbolically translated face, edge, and collinear controls; compares
    /// values without asserting complete receipts or dispatch paths.
    #[test]
    fn point_triangle3_distance_comparison_covers_face_edges_vertices_and_degeneracy() {
        let a = p3(0, 0, 0);
        let b = p3(4, 0, 0);
        let c = p3(0, 4, 0);

        for (point, threshold, expected) in [
            (p3(1, 1, 3), 8, Ordering::Greater),
            (p3(1, 1, 3), 9, Ordering::Equal),
            (p3(1, 1, 3), 10, Ordering::Less),
            (p3(2, -3, 4), 25, Ordering::Equal),
            (p3(5, 0, 0), 1, Ordering::Equal),
        ] {
            assert_eq!(
                crate::compare_point_triangle3_distance_squared(
                    &point,
                    &a,
                    &b,
                    &c,
                    &Real::from(threshold),
                    APPROX,
                )
                .value(),
                Some(expected)
            );
        }
        assert_eq!(
            crate::compare_point_triangle3_distance_squared(
                &shifted3(1, 1, 3),
                &shifted3(0, 0, 0),
                &shifted3(4, 0, 0),
                &shifted3(0, 4, 0),
                &Real::from(9),
                APPROX,
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            crate::compare_point_triangle3_distance_squared(
                &shifted3(2, -3, 4),
                &shifted3(0, 0, 0),
                &shifted3(4, 0, 0),
                &shifted3(0, 4, 0),
                &Real::from(25),
                APPROX,
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            crate::compare_point_triangle3_distance_squared(
                &shifted3(0, 0, 0),
                &shifted3(-10, 0, 0),
                &shifted3(10, 0, 0),
                &shifted3(20, 0, 0),
                &Real::from(0),
                APPROX,
            )
            .value(),
            Some(Ordering::Equal)
        );

        assert_eq!(
            crate::compare_point_triangle3_distance_squared(
                &p3(0, 0, 0),
                &p3(-10, 0, 0),
                &p3(10, 0, 0),
                &p3(20, 0, 0),
                &Real::from(0),
                APPROX,
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            crate::compare_point_triangle3_distance_squared(
                &p3(1, 2, 2),
                &p3(0, 0, 0),
                &p3(0, 0, 0),
                &p3(0, 0, 0),
                &Real::from(9),
                APPROX,
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Assert Equal/Exact/Exact for a rational face distance of 1/9, plus edge/degenerate values.
    ///
    /// Also checks the rational helper declines a pi coordinate; no dispatch count is asserted.
    #[test]
    fn non_dyadic_point_triangle3_distance_uses_exact_rational_boundary() {
        let a = rp3((0, 1), (0, 1), (1, 3));
        let b = rp3((2, 1), (0, 1), (1, 3));
        let c = rp3((0, 1), (2, 1), (1, 3));
        let point = rp3((1, 3), (1, 3), (0, 1));
        let threshold = r(1, 9);

        assert!(matches!(
            crate::compare_point_triangle3_distance_squared(&point, &a, &b, &c, &threshold, APPROX,),
            PredicateOutcome::Decided {
                value: Ordering::Equal,
                certainty: Certainty::Exact,
                stage: Escalation::Exact,
            }
        ));

        let edge_point = rp3((1, 3), (-1, 3), (0, 1));
        assert_eq!(
            crate::compare_point_triangle3_distance_squared(
                &edge_point,
                &rp3((0, 1), (0, 1), (0, 1)),
                &rp3((2, 1), (0, 1), (0, 1)),
                &rp3((0, 1), (2, 1), (0, 1)),
                &threshold,
                APPROX,
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            crate::compare_point_triangle3_distance_squared(
                &rp3((0, 1), (1, 3), (0, 1)),
                &rp3((-1, 1), (0, 1), (0, 1)),
                &rp3((1, 1), (0, 1), (0, 1)),
                &rp3((2, 1), (0, 1), (0, 1)),
                &threshold,
                APPROX,
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            exact_rational_point_triangle3_distance_ordering(
                &Point3::new(Real::pi(), Real::zero(), Real::zero()),
                &a,
                &b,
                &c,
                &threshold,
            ),
            None
        );
    }

    /// Check distance squared 4 to plane 2z-6=0 against thresholds 3, 4, and 5.
    #[test]
    fn point_plane_distance_comparison_uses_unnormalized_normal() {
        let plane = crate::plane::Plane3::new(p3(0, 0, 2), Real::from(-6));
        let point = p3(0, 0, 5);

        assert_eq!(
            crate::compare_point_plane_distance_squared(&point, &plane, &Real::from(3), APPROX)
                .value(),
            Some(PlaneDistanceComparison::Distance(Ordering::Greater))
        );
        assert_eq!(
            crate::compare_point_plane_distance_squared(&point, &plane, &Real::from(4), APPROX)
                .value(),
            Some(PlaneDistanceComparison::Distance(Ordering::Equal))
        );
        assert_eq!(
            crate::compare_point_plane_distance_squared(&point, &plane, &Real::from(5), APPROX)
                .value(),
            Some(PlaneDistanceComparison::Distance(Ordering::Less))
        );
    }

    /// Check collapsed line/segment point-distance values and the zero-normal plane scalar convention.
    ///
    /// The plane with offset 5 compares as squared value 25; this is not a geometric
    /// distance to its empty zero set. Assertions inspect values, not receipts.
    #[test]
    fn degenerate_distance_carriers_have_explicit_exact_fallbacks() {
        let point = p3(3, 4, 0);
        let anchor = p3(0, 0, 0);
        let zero_normal_plane = crate::plane::Plane3::new(p3(0, 0, 0), Real::from(5));

        assert_eq!(
            crate::compare_point_line3_distance_squared(
                &point,
                &anchor,
                &anchor,
                &Real::from(25),
                APPROX
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            crate::compare_point_segment3_distance_squared(
                &point,
                &anchor,
                &anchor,
                &Real::from(24),
                APPROX
            )
            .value(),
            Some(Ordering::Greater)
        );
        assert_eq!(
            crate::compare_point_plane_distance_squared(
                &point,
                &zero_normal_plane,
                &Real::from(25),
                APPROX
            )
            .value(),
            Some(PlaneDistanceComparison::ZeroNormalResidual(Ordering::Equal))
        );
    }

    /// Check closed-ball disjoint, external-contact, and overlap values, plus no value for a negative radius.
    #[test]
    fn ball3_intersection_uses_radius_sum_squared() {
        let first = p3(0, 0, 0);
        let second = p3(3, 4, 0);

        assert_eq!(
            crate::classify_ball3_intersection(
                &first,
                &Real::from(2),
                &second,
                &Real::from(2),
                APPROX
            )
            .unwrap()
            .value(),
            Some(BallIntersection::Disjoint)
        );
        assert_eq!(
            crate::classify_ball3_intersection(
                &first,
                &Real::from(2),
                &second,
                &Real::from(3),
                APPROX
            )
            .unwrap()
            .value(),
            Some(BallIntersection::ExternalContact)
        );
        assert_eq!(
            crate::classify_ball3_intersection(
                &first,
                &Real::from(4),
                &second,
                &Real::from(3),
                APPROX
            )
            .unwrap()
            .value(),
            Some(BallIntersection::StrictOverlap)
        );
        assert_eq!(
            crate::classify_ball3_intersection(
                &first,
                &Real::from(-1),
                &second,
                &Real::from(3),
                APPROX
            ),
            Err(PredicateError::NegativeRadius { operand: 0 })
        );
    }

    /// Keep contained, internally tangent and crossing boundary spheres
    /// in the same strict ball relation. Compare with external contact
    /// and with a point ball in the interior, on the boundary and outside.
    #[test]
    fn closed_balls_use_the_sum_even_for_containment_and_singletons() {
        use BallIntersection::{Disjoint, ExternalContact, StrictOverlap};
        let a = p3(0, 0, 0);
        for (x, r1, r2, expected) in [
            (0, 3, 1, StrictOverlap),
            (2, 3, 1, StrictOverlap),
            (3, 3, 1, StrictOverlap),
            (4, 3, 1, ExternalContact),
            (5, 3, 1, Disjoint),
            (0, 3, 0, StrictOverlap),
            (3, 3, 0, ExternalContact),
            (4, 3, 0, Disjoint),
            (0, 0, 0, ExternalContact),
            (1, 0, 0, Disjoint),
        ] {
            let b = p3(x, 0, 0);
            let (r1, r2) = (Real::from(r1), Real::from(r2));
            for (p, r, q, s) in [(&a, &r1, &b, &r2), (&b, &r2, &a, &r1)] {
                for policy in [PredicatePolicy::STRICT, APPROX] {
                    #[cfg(feature = "dispatch-trace")]
                    let _recording = {
                        hyperreal::dispatch_trace::reset();
                        hyperreal::dispatch_trace::recording_scope()
                    };
                    let result = crate::classify_ball3_intersection(p, r, q, s, policy);
                    assert_eq!(
                        result,
                        Ok(PredicateOutcome::decided(
                            expected,
                            Certainty::Exact,
                            Escalation::Exact
                        ))
                    );
                    #[cfg(feature = "dispatch-trace")]
                    {
                        let calls = hyperreal::dispatch_trace::take_trace();
                        assert_eq!(calls.layer_count("hyperlimit"), 13);
                        assert_eq!(
                            calls.path_count("hyperlimit", "compare_reals", "exact-rational"),
                            3
                        );
                    }
                }
            }
        }
    }

    /// Reject the first proved negative radius, including when both are
    /// invalid. A strict unresolved first radius stops before the second.
    #[test]
    fn radius_failure_preserves_argument_order_and_reason() {
        let origin = p3(0, 0, 0);
        for policy in [PredicatePolicy::STRICT, APPROX] {
            for (first, second, operand) in [(-1, 2, 0), (2, -1, 1), (-1, -1, 0)] {
                #[cfg(feature = "dispatch-trace")]
                let _recording = {
                    hyperreal::dispatch_trace::reset();
                    hyperreal::dispatch_trace::recording_scope()
                };
                let actual = crate::classify_ball3_intersection(
                    &origin,
                    &first.into(),
                    &origin,
                    &second.into(),
                    policy,
                );
                assert_eq!(actual, Err(PredicateError::NegativeRadius { operand }));
                #[cfg(feature = "dispatch-trace")]
                assert_eq!(
                    hyperreal::dispatch_trace::take_trace().layer_count("hyperlimit"),
                    1 + operand as u64
                );
            }
        }
        assert_eq!(
            crate::classify_ball3_intersection(
                &origin,
                &terminal_zero(),
                &origin,
                &(-1).into(),
                PredicatePolicy::STRICT
            ),
            Ok(PredicateOutcome::unknown(
                RefinementNeed::RealRefinement,
                Escalation::Undecided
            ))
        );
    }

    /// A singleton box and its point have the same distance. A negative
    /// scalar is below even zero. Each outcome keeps the original path.
    #[test]
    fn point_and_singleton_box_compare_even_negative_thresholds() {
        let origin = p3(0, 0, 0);
        for policy in [PredicatePolicy::STRICT, APPROX] {
            for (limit, expected) in [
                (-1, Ordering::Greater),
                (0, Ordering::Equal),
                (1, Ordering::Less),
            ] {
                let limit = Real::from(limit);
                let outcome =
                    PredicateOutcome::decided(expected, Certainty::Exact, Escalation::Exact);
                #[cfg(feature = "dispatch-trace")]
                let _recording = {
                    hyperreal::dispatch_trace::reset();
                    hyperreal::dispatch_trace::recording_scope()
                };
                assert_eq!(
                    crate::compare_point3_distance_squared_to_threshold(
                        &origin, &origin, &limit, policy
                    ),
                    outcome
                );
                #[cfg(feature = "dispatch-trace")]
                assert_eq!(
                    hyperreal::dispatch_trace::take_trace().layer_count("hyperlimit"),
                    9
                );
                assert_eq!(
                    crate::compare_point_aabb3_distance_squared(
                        &origin, &origin, &origin, &limit, policy
                    ),
                    outcome
                );
                #[cfg(feature = "dispatch-trace")]
                assert_eq!(
                    hyperreal::dispatch_trace::take_trace().layer_count("hyperlimit"),
                    10
                );
            }
        }
    }

    /// Check finite box/ball disjoint, equality-contact, and interior-center overlap values.
    #[test]
    fn point_aabb3_distance_uses_closest_box_point() {
        let min = p3(0, 0, 0);
        let max = p3(2, 2, 2);

        assert_eq!(
            crate::compare_point_aabb3_distance_squared(
                &p3(5, 2, 2),
                &min,
                &max,
                &Real::from(4),
                APPROX
            )
            .value(),
            Some(Ordering::Greater)
        );
        assert_eq!(
            crate::compare_point_aabb3_distance_squared(
                &p3(5, 2, 2),
                &min,
                &max,
                &Real::from(9),
                APPROX
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            crate::compare_point_aabb3_distance_squared(
                &p3(1, 1, 1),
                &min,
                &max,
                &Real::from(1),
                APPROX
            )
            .value(),
            Some(Ordering::Less)
        );
    }

    /// Check translated distance/contact fixtures using shared pi/e coordinate shifts.
    ///
    /// Includes boundary endpoints paired with inside and outside points, and reversed box corners.
    /// Tests expected values, not selected dispatches or complete certainty receipts.
    #[test]
    fn symbolic_translations_exercise_generic_distance_cascades() {
        let anchor2 = shifted2(0, 0);
        assert_eq!(
            crate::compare_point2_distance_squared(
                &anchor2,
                &shifted2(1, 0),
                &shifted2(2, 0),
                APPROX,
            )
            .value(),
            Some(Ordering::Less)
        );

        let anchor3 = shifted3(0, 0, 0);
        assert_eq!(
            crate::compare_point3_distance_squared(
                &anchor3,
                &shifted3(1, 2, 2),
                &shifted3(2, 4, 4),
                APPROX,
            )
            .value(),
            Some(Ordering::Less)
        );

        for (height, expected) in [
            (0, CircleLineRelation::Secant),
            (5, CircleLineRelation::Tangent),
            (6, CircleLineRelation::Disjoint),
        ] {
            assert_eq!(
                crate::classify_circle_line2(
                    &anchor2,
                    &Real::from(25),
                    &shifted2(-10, height),
                    &shifted2(10, height),
                    APPROX,
                )
                .unwrap()
                .value(),
                Some(expected)
            );
        }

        for (a, b, expected) in [
            ((0, 0), (0, 0), CircleSegmentRelation::ContainedInside),
            ((5, 0), (5, 0), CircleSegmentRelation::BoundaryPoint),
            ((6, 0), (6, 0), CircleSegmentRelation::Disjoint),
            ((-5, 0), (5, 0), CircleSegmentRelation::Chord),
            ((5, 0), (0, 0), CircleSegmentRelation::BoundaryToInside),
            ((5, 0), (10, 0), CircleSegmentRelation::BoundaryToOutside),
            ((0, 0), (10, 0), CircleSegmentRelation::InsideToOutside),
            ((-2, 0), (2, 0), CircleSegmentRelation::ContainedInside),
            ((-10, 5), (10, 5), CircleSegmentRelation::InteriorTouch),
            ((6, 0), (10, 0), CircleSegmentRelation::Disjoint),
        ] {
            assert_eq!(
                crate::classify_circle_segment2(
                    &anchor2,
                    &Real::from(25),
                    &shifted2(a.0, a.1),
                    &shifted2(b.0, b.1),
                    APPROX,
                )
                .unwrap()
                .value(),
                Some(expected),
                "segment case {a:?}..{b:?}"
            );
        }

        let line_a = shifted3(0, 0, 0);
        let line_b = shifted3(10, 0, 0);
        assert_eq!(
            crate::compare_point_line3_distance_squared(
                &shifted3(5, 3, 4),
                &line_a,
                &line_b,
                &Real::from(25),
                APPROX,
            )
            .value(),
            Some(Ordering::Equal)
        );
        for (point, threshold, expected) in [
            (shifted3(-1, 0, 0), 0, Ordering::Greater),
            (shifted3(5, 3, 4), 25, Ordering::Equal),
            (shifted3(13, 4, 0), 25, Ordering::Equal),
        ] {
            assert_eq!(
                crate::compare_point_segment3_distance_squared(
                    &point,
                    &line_a,
                    &line_b,
                    &Real::from(threshold),
                    APPROX,
                )
                .value(),
                Some(expected)
            );
        }

        let plane = crate::plane::Plane3::new(p3(0, 0, 2), Real::from(-2) * Real::pi());
        assert_eq!(
            crate::compare_point_plane_distance_squared(
                &shifted3(0, 0, 2),
                &plane,
                &Real::from(4),
                APPROX,
            )
            .value(),
            Some(PlaneDistanceComparison::Distance(Ordering::Equal))
        );

        assert_eq!(
            crate::compare_point3_distance_squared_to_threshold(
                &anchor3,
                &shifted3(3, 4, 0),
                &Real::from(25),
                APPROX
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            crate::classify_ball3_intersection(
                &anchor3,
                &Real::from(2),
                &shifted3(3, 4, 0),
                &Real::from(3),
                APPROX,
            )
            .unwrap()
            .value(),
            Some(BallIntersection::ExternalContact)
        );

        assert_eq!(
            crate::compare_point_aabb3_distance_squared(
                &shifted3(-1, -2, -2),
                &shifted3(2, 2, 2),
                &shifted3(0, 0, 0),
                &Real::from(9),
                APPROX
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Check finite circle and spatial-distance relation tables with squared threshold 1/9.
    ///
    /// Covers named relations and orderings, not every endpoint partition or geometric
    /// configuration; assertions compare values without dispatch counts.
    #[test]
    fn non_dyadic_rational_distance_kernels_cover_every_relation() {
        let center = rp2((0, 1), (0, 1));
        let radius_squared = r(1, 9);
        for (height, expected) in [
            ((0, 1), CircleLineRelation::Secant),
            ((1, 3), CircleLineRelation::Tangent),
            ((2, 3), CircleLineRelation::Disjoint),
        ] {
            assert_eq!(
                crate::classify_circle_line2(
                    &center,
                    &radius_squared,
                    &rp2((-1, 1), height),
                    &rp2((1, 1), height),
                    APPROX,
                )
                .unwrap()
                .value(),
                Some(expected)
            );
        }
        assert_eq!(
            crate::classify_circle_line2(&center, &radius_squared, &center, &center, APPROX,)
                .unwrap()
                .value(),
            Some(CircleLineRelation::DegenerateLine)
        );

        for (a, b, expected) in [
            (
                rp2((0, 1), (0, 1)),
                rp2((0, 1), (0, 1)),
                CircleSegmentRelation::ContainedInside,
            ),
            (
                rp2((1, 3), (0, 1)),
                rp2((1, 3), (0, 1)),
                CircleSegmentRelation::BoundaryPoint,
            ),
            (
                rp2((1, 1), (0, 1)),
                rp2((1, 1), (0, 1)),
                CircleSegmentRelation::Disjoint,
            ),
            (
                rp2((-1, 1), (0, 1)),
                rp2((1, 1), (0, 1)),
                CircleSegmentRelation::TwoCrossings,
            ),
            (
                rp2((-1, 6), (0, 1)),
                rp2((1, 6), (0, 1)),
                CircleSegmentRelation::ContainedInside,
            ),
            (
                rp2((1, 1), (0, 1)),
                rp2((2, 1), (0, 1)),
                CircleSegmentRelation::Disjoint,
            ),
        ] {
            assert_eq!(
                crate::classify_circle_segment2(&center, &radius_squared, &a, &b, APPROX)
                    .unwrap()
                    .value(),
                Some(expected)
            );
        }

        let line_a = rp3((-1, 1), (0, 1), (0, 1));
        let line_b = rp3((1, 1), (0, 1), (0, 1));
        let plane = crate::plane::Plane3::new(p3(0, 1, 0), Real::from(0));
        for (height, expected) in [
            ((0, 1), Ordering::Less),
            ((1, 3), Ordering::Equal),
            ((1, 1), Ordering::Greater),
        ] {
            let point = rp3((0, 1), height, (0, 1));
            assert_eq!(
                crate::compare_point_line3_distance_squared(
                    &point,
                    &line_a,
                    &line_b,
                    &radius_squared,
                    APPROX,
                )
                .value(),
                Some(expected)
            );
            assert_eq!(
                crate::compare_point_segment3_distance_squared(
                    &point,
                    &line_a,
                    &line_b,
                    &radius_squared,
                    APPROX,
                )
                .value(),
                Some(expected)
            );
            assert_eq!(
                crate::compare_point_plane_distance_squared(
                    &point,
                    &plane,
                    &radius_squared,
                    APPROX,
                )
                .value(),
                Some(PlaneDistanceComparison::Distance(expected))
            );
        }
    }

    /// Check rational point thresholds in 2D/3D and None for a pi coordinate.
    #[test]
    fn exact_rational_threshold_helpers_cover_two_and_three_dimensions() {
        let origin2 = rp2((0, 1), (0, 1));
        let origin3 = rp3((0, 1), (0, 1), (0, 1));
        let threshold = r(1, 9);

        for (point2, point3, expected) in [
            (
                rp2((0, 1), (0, 1)),
                rp3((0, 1), (0, 1), (0, 1)),
                Ordering::Less,
            ),
            (
                rp2((1, 3), (0, 1)),
                rp3((1, 3), (0, 1), (0, 1)),
                Ordering::Equal,
            ),
            (
                rp2((1, 1), (0, 1)),
                rp3((1, 1), (0, 1), (0, 1)),
                Ordering::Greater,
            ),
        ] {
            assert_eq!(
                exact_rational_point2_distance_threshold_ordering(&point2, &origin2, &threshold,)
                    .and_then(PredicateOutcome::value),
                Some(expected)
            );
            assert_eq!(
                exact_rational_point3_distance_threshold_ordering(&point3, &origin3, &threshold,)
                    .and_then(PredicateOutcome::value),
                Some(expected)
            );
            assert_eq!(
                exact_rational_point3_distance_threshold(&point3, &origin3, &threshold),
                Some(expected)
            );
        }

        assert_eq!(
            exact_rational_point2_distance_threshold_ordering(
                &Point2::new(Real::pi(), Real::zero()),
                &origin2,
                &threshold,
            ),
            None
        );
        assert_eq!(
            exact_rational_point3_distance_threshold_ordering(
                &Point3::new(Real::pi(), Real::zero(), Real::zero()),
                &origin3,
                &threshold,
            ),
            None
        );
    }

    /// Check selected unresolved source/radius inputs remain Unknown under STRICT.
    ///
    /// Also checks that a negative second radius under APPROX identifies its operand. Omits
    /// specific unresolved reasons or stages.
    #[test]
    fn strict_distance_predicates_preserve_unresolved_input() {
        let zero = terminal_zero();
        let uncertain2 = Point2::new(zero.clone(), Real::from(0));
        let uncertain3 = Point3::new(zero.clone(), Real::from(0), Real::from(0));

        assert!(matches!(
            crate::classify_circle_line2(
                &p2(0, 0),
                &Real::from(1),
                &p2(0, 0),
                &uncertain2,
                PredicatePolicy::STRICT,
            )
            .unwrap(),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            crate::classify_circle_segment2(
                &p2(0, 0),
                &Real::from(1),
                &p2(0, 0),
                &uncertain2,
                PredicatePolicy::STRICT,
            )
            .unwrap(),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            crate::compare_point_segment3_distance_squared(
                &p3(0, 0, 0),
                &p3(0, 0, 0),
                &uncertain3,
                &Real::from(1),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            crate::compare_point_triangle3_distance_squared(
                &p3(0, 1, 0),
                &p3(0, 0, 0),
                &p3(1, 0, 0),
                &Point3::new(Real::from(0), zero.clone(), Real::from(0)),
                &Real::from(1),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            crate::compare_point3_distance_squared_to_threshold(
                &p3(0, 0, 0),
                &p3(0, 0, 0),
                &zero,
                PredicatePolicy::STRICT
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            crate::classify_ball3_intersection(
                &p3(0, 0, 0),
                &zero,
                &p3(1, 0, 0),
                &Real::from(1),
                PredicatePolicy::STRICT,
            ),
            Ok(PredicateOutcome::Unknown { .. })
        ));
        assert!(matches!(
            crate::classify_ball3_intersection(
                &p3(0, 0, 0),
                &Real::from(1),
                &p3(1, 0, 0),
                &Real::from(-1),
                APPROX,
            ),
            Err(PredicateError::NegativeRadius { operand: 1 })
        ));
        assert!(matches!(
            crate::compare_point_aabb3_distance_squared(
                &p3(0, 0, 0),
                &p3(0, 0, 0),
                &uncertain3,
                &Real::from(1),
                PredicatePolicy::STRICT
            ),
            PredicateOutcome::Unknown { .. }
        ));
    }

    /// Check selected strict norm, projection, threshold, and radius comparison failures.
    ///
    /// Finite fixtures assert Unknown without constraining its reason/stage; the test
    /// name does not establish exhaustive coverage of all comparison paths.
    #[test]
    fn strict_distance_subpredicates_propagate_each_unresolved_comparison() {
        let unresolved = terminal_zero();
        let unresolved_line_end = Point2::new(unresolved.clone(), Real::from(0));
        assert!(matches!(
            classify_circle_line2_with_policy(
                &p2(0, 0),
                &Real::from(1),
                &p2(0, 0),
                &unresolved_line_end,
                PredicatePolicy::STRICT,
            )
            .unwrap(),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            classify_circle_line2_with_policy(
                &Point2::new(Real::from(0), unresolved.clone()),
                &Real::from(0),
                &p2(0, 0),
                &p2(1, 0),
                PredicatePolicy::STRICT,
            )
            .unwrap(),
            PredicateOutcome::Unknown { .. }
        ));

        assert!(matches!(
            classify_circle_segment2_with_policy(
                &p2(0, 0),
                &unresolved,
                &p2(0, 0),
                &p2(0, 0),
                PredicatePolicy::STRICT,
            )
            .unwrap(),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            classify_circle_segment2_with_policy(
                &Point2::new(Real::from(0), unresolved.clone()),
                &Real::from(0),
                &p2(-2, 0),
                &p2(2, 0),
                PredicatePolicy::STRICT,
            )
            .unwrap(),
            PredicateOutcome::Unknown { .. }
        ));

        let unresolved_line_end3 = Point3::new(unresolved.clone(), 0.into(), 0.into());
        assert!(matches!(
            compare_point_line3_distance_squared_with_policy(
                &p3(0, 1, 0),
                &p3(0, 0, 0),
                &unresolved_line_end3,
                &Real::from(1),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            compare_point_segment3_distance_squared_with_policy(
                &Point3::new(unresolved.clone(), 1.into(), 0.into()),
                &p3(0, 0, 0),
                &p3(1, 0, 0),
                &Real::from(1),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            compare_point_segment3_distance_squared_with_policy(
                &Point3::new(&Real::from(1) + &unresolved, 1.into(), 0.into()),
                &p3(0, 0, 0),
                &p3(1, 0, 0),
                &Real::from(1),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));

        let uncertain_plane = crate::plane::Plane3::new(
            Point3::new(unresolved.clone(), 0.into(), 0.into()),
            0.into(),
        );
        assert!(matches!(
            compare_point_plane_distance_squared_with_policy(
                &p3(0, 0, 0),
                &uncertain_plane,
                &Real::from(0),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            classify_ball3_intersection(
                &p3(0, 0, 0),
                &Real::from(0),
                &Point3::new(unresolved.clone(), 0.into(), 0.into()),
                &Real::from(0),
                PredicatePolicy::STRICT,
            ),
            Ok(PredicateOutcome::Unknown { .. })
        ));
        assert!(matches!(
            compare_point_aabb3_distance_squared(
                &p3(0, 0, 0),
                &p3(0, 0, 0),
                &p3(1, 1, 1),
                &unresolved,
                PredicatePolicy::STRICT
            ),
            PredicateOutcome::Unknown { .. }
        ));
    }

    /// Check all three axes and three interval branches across STRICT/APPROX/STRICT calls.
    ///
    /// Rebuilds inputs for each policy, so this is not a retained-object cache transition
    /// test. Requires strict Unknown and approximate Less/Approximate/Refined.
    /// With dispatch-trace, checks 10 comparisons for completed approximate queries
    /// and the expected strict prefix count at the first unresolved decision.
    #[test]
    fn point_aabb3_preserves_approximate_axis_decisions() {
        let mut failures = Vec::new();
        for axis in 0..3 {
            for branch in ["lower", "upper", "endpoints"] {
                for policy in [PredicatePolicy::STRICT, APPROX, PredicatePolicy::STRICT] {
                    let zero = terminal_zero();
                    let mut min = [Real::zero(), Real::zero(), Real::zero()];
                    let mut max = [Real::one(), Real::one(), Real::one()];
                    let mut center = [Real::zero(), Real::zero(), Real::zero()];
                    match branch {
                        "lower" => center[axis] = zero,
                        "upper" => center[axis] = Real::one() + zero,
                        "endpoints" => {
                            min[axis] = zero;
                            max[axis] = Real::zero();
                            center[axis] = Real::one();
                        }
                        _ => unreachable!(),
                    }
                    let [x, y, z] = min;
                    let min = Point3::new(x, y, z);
                    let [x, y, z] = max;
                    let max = Point3::new(x, y, z);
                    let [x, y, z] = center;
                    let center = Point3::new(x, y, z);
                    #[cfg(feature = "dispatch-trace")]
                    let _recording = {
                        hyperreal::dispatch_trace::reset();
                        hyperreal::dispatch_trace::recording_scope()
                    };
                    let outcome = crate::compare_point_aabb3_distance_squared(
                        &center,
                        &min,
                        &max,
                        &4.into(),
                        policy,
                    );
                    #[cfg(feature = "dispatch-trace")]
                    {
                        let trace = hyperreal::dispatch_trace::snapshot_trace();
                        let comparisons: u64 = trace
                            .dispatch
                            .iter()
                            .filter(|row| {
                                row.layer == "hyperlimit" && row.operation == "compare_reals"
                            })
                            .map(|row| row.count)
                            .sum();
                        // Three ordered decisions per completed axis; STRICT
                        // stops at the first unresolved comparison.
                        let expected = if policy == APPROX {
                            10
                        } else {
                            3 * axis as u64
                                + match branch {
                                    "lower" => 2,
                                    "upper" => 3,
                                    "endpoints" => 1,
                                    _ => unreachable!(),
                                }
                        };
                        assert_eq!(comparisons, expected);
                    }
                    let correct = if policy == PredicatePolicy::STRICT {
                        matches!(outcome, PredicateOutcome::Unknown { .. })
                    } else {
                        matches!(
                            outcome,
                            PredicateOutcome::Decided {
                                value: Ordering::Less,
                                certainty: Certainty::Approximate,
                                stage: Escalation::Refined,
                            }
                        )
                    };
                    if !correct {
                        failures.push(format!("{axis} {branch} {policy:?}: {outcome:?}"));
                    }
                }
            }
        }
        assert!(failures.is_empty(), "{}", failures.join("\n"));
    }

    /// Check 216 integer box/ball cases against independent interval-distance arithmetic.
    ///
    /// Varies both policies, corner order, axis, center coordinate, and squared radius;
    /// asserts each complete Exact/Exact relation, including zero-radius equality.
    #[test]
    fn point_aabb3_rational_relations_and_receipts_survive_axis_ordering() {
        for policy in [PredicatePolicy::STRICT, APPROX] {
            for reversed in [false, true] {
                let (min, max) = if reversed {
                    (p3(1, 1, 1), p3(0, 0, 0))
                } else {
                    (p3(0, 0, 0), p3(1, 1, 1))
                };
                for axis in 0..3 {
                    for coordinate in -2_i32..=3 {
                        let mut coordinates = [0; 3];
                        coordinates[axis] = coordinate;
                        let center = p3(coordinates[0], coordinates[1], coordinates[2]);
                        // Integer distance to [0,1], independent of Real predicates.
                        let distance = if coordinate < 0 {
                            -coordinate
                        } else if coordinate > 1 {
                            coordinate - 1
                        } else {
                            0
                        };
                        for radius_squared in [0, 1, 4] {
                            let expected = (distance * distance).cmp(&radius_squared);
                            assert_eq!(
                                crate::compare_point_aabb3_distance_squared(
                                    &center,
                                    &min,
                                    &max,
                                    &radius_squared.into(),
                                    policy
                                ),
                                PredicateOutcome::decided(
                                    expected,
                                    Certainty::Exact,
                                    Escalation::Exact
                                )
                            );
                        }
                    }
                }
            }
        }
    }

    /// Check interval lower/upper Unknown and selected planar segment endpoint/projection paths.
    ///
    /// The collapsed point is at squared distance two, beyond the threshold
    /// one. The beyond-b fixture asserts Equal and unresolved projections
    /// must remain Unknown.
    #[test]
    fn interval_distance_helper_propagates_lower_and_upper_order_uncertainty() {
        assert!(matches!(
            outside_interval_delta(
                &terminal_zero(),
                &Real::from(0),
                &Real::from(1),
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default(),
            ),
            Err(UnknownDecision { .. })
        ));
        assert!(matches!(
            outside_interval_delta(
                &(&Real::from(1) + &terminal_zero()),
                &Real::from(0),
                &Real::from(1),
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default(),
            ),
            Err(UnknownDecision { .. })
        ));

        assert!(matches!(
            compare_point_segment2_distance_squared_with_policy(
                &p2(1, 1),
                &p2(0, 0),
                &p2(0, 0),
                &Real::from(1),
                APPROX,
            ),
            PredicateOutcome::Decided {
                value: Ordering::Greater,
                certainty: Certainty::Exact,
                stage: Escalation::Exact
            }
        ));
        assert!(matches!(
            compare_point_segment2_distance_squared_with_policy(
                &Point2::new(terminal_zero(), Real::from(1)),
                &p2(0, 0),
                &p2(1, 0),
                &Real::from(1),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            compare_point_segment2_distance_squared_with_policy(
                &Point2::new(&Real::from(1) + &terminal_zero(), Real::from(1)),
                &p2(0, 0),
                &p2(1, 0),
                &Real::from(1),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert_eq!(
            compare_point_segment2_distance_squared_with_policy(
                &p2(2, 0),
                &p2(0, 0),
                &p2(1, 0),
                &Real::from(1),
                APPROX,
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// On the unit circle, the x axis meets the boundary at ±1 and
    /// y = 1 meets it only at x = 0. Test every partition in both
    /// traversals, then scale by 1/3 to select the rational dispatch.
    /// Three different departures from (1,0) share endpoint evidence.
    #[test]
    fn circle_segment_partitions_are_scale_and_traversal_independent() {
        use CircleSegmentRelation::*;
        let center = p2(0, 0);
        for (start, end, relation, calls) in [
            ((-2, 2), (2, 2), Disjoint, 28),
            ((0, 0), (0, 0), ContainedInside, 9),
            ((1, 0), (1, 0), BoundaryPoint, 9),
            ((1, 0), (0, 0), BoundaryToInside, 15),
            ((1, 0), (2, 0), BoundaryToOutside, 15),
            ((1, 0), (1, 1), BoundaryToOutside, 15),
            ((1, 0), (-2, 0), BoundaryToOutside, 15),
            ((1, 0), (-1, 0), Chord, 15),
            ((0, 0), (2, 0), InsideToOutside, 15),
            ((-2, 0), (2, 0), TwoCrossings, 28),
            ((-2, 1), (2, 1), InteriorTouch, 28),
        ] {
            for denominator in [1, 3] {
                let scaled = |(x, y)| rp2((x, denominator), (y, denominator));
                let a = scaled(start);
                let b = scaled(end);
                let radius_squared = r(1, denominator * denominator);
                for (a, b) in [(&a, &b), (&b, &a)] {
                    for policy in [PredicatePolicy::STRICT, APPROX] {
                        #[cfg(feature = "dispatch-trace")]
                        let _recording = {
                            hyperreal::dispatch_trace::reset();
                            hyperreal::dispatch_trace::recording_scope()
                        };
                        let result =
                            crate::classify_circle_segment2(&center, &radius_squared, a, b, policy)
                                .unwrap();
                        assert_eq!(
                            result,
                            PredicateOutcome::decided(
                                relation,
                                Certainty::Exact,
                                Escalation::Exact
                            )
                        );
                        #[cfg(feature = "dispatch-trace")]
                        assert_eq!(
                            hyperreal::dispatch_trace::take_trace().layer_count("hyperlimit"),
                            if denominator == 1 { calls } else { 0 },
                            "{relation:?}"
                        );
                        #[cfg(not(feature = "dispatch-trace"))]
                        let _ = calls;
                    }
                }
            }
        }
    }

    /// A zero-radius circle has no open disk. A segment can meet its
    /// singleton boundary at a collapsed point, endpoint or interior point.
    #[test]
    fn zero_radius_preserves_contact_position() {
        use CircleSegmentRelation::*;
        for (start, end, relation) in [
            (0, 0, BoundaryPoint),
            (0, 1, BoundaryToOutside),
            (-1, 1, InteriorTouch),
            (1, 2, Disjoint),
        ] {
            for policy in [PredicatePolicy::STRICT, APPROX] {
                let actual = crate::classify_circle_segment2(
                    &p2(0, 0),
                    &Real::zero(),
                    &p2(start, 0),
                    &p2(end, 0),
                    policy,
                )
                .unwrap();
                assert_eq!(
                    actual,
                    PredicateOutcome::decided(relation, Certainty::Exact, Escalation::Exact)
                );
            }
        }
    }

    /// Check seven rational segment cases, including endpoint-label conventions and outside projection intervals.
    #[test]
    fn exact_circle_segment_kernel_covers_endpoint_and_interval_partitions() {
        let center = p2(0, 0);
        let radius = Real::from(1);
        let relation = |a: Point2, b: Point2| {
            exact_rational_circle_segment2(&center, &radius, &a, &b)
                .and_then(PredicateOutcome::value)
                .expect("rational circle/segment query should decide")
        };

        assert_eq!(relation(p2(-1, 0), p2(1, 0)), CircleSegmentRelation::Chord);
        assert_eq!(
            relation(p2(1, 0), p2(0, 0)),
            CircleSegmentRelation::BoundaryToInside
        );
        assert_eq!(
            relation(p2(1, 0), p2(2, 0)),
            CircleSegmentRelation::BoundaryToOutside
        );
        assert_eq!(
            relation(p2(0, 0), p2(1, 0)),
            CircleSegmentRelation::BoundaryToInside
        );
        assert_eq!(
            relation(p2(0, 0), p2(2, 0)),
            CircleSegmentRelation::InsideToOutside
        );
        assert_eq!(
            relation(p2(2, 1), p2(3, 1)),
            CircleSegmentRelation::Disjoint
        );
        assert_eq!(
            relation(p2(-3, 1), p2(-2, 1)),
            CircleSegmentRelation::Disjoint
        );
    }

    /// Check rational-helper refusal of pi and collapsed/endpoint/zero-normal scalar fallback values.
    #[test]
    fn exact_distance_helpers_cover_nonrational_and_degenerate_endpoint_fallbacks() {
        let symbolic2 = Point2::new(Real::pi(), Real::from(0));
        assert!(
            exact_rational_point_line3_distance_ordering(
                &Point3::new(Real::pi(), 0.into(), 0.into()),
                &p3(0, 0, 0),
                &p3(1, 0, 0),
                &Real::from(0),
            )
            .is_none()
        );
        assert!(
            exact_rational_point_segment3_distance_ordering(
                &Point3::new(Real::pi(), 0.into(), 0.into()),
                &p3(0, 0, 0),
                &p3(1, 0, 0),
                &Real::from(0),
            )
            .is_none()
        );
        assert!(
            exact_rational_point_plane_distance_ordering(
                &Point3::new(Real::pi(), 0.into(), 0.into()),
                &crate::plane::Plane3::new(p3(1, 0, 0), 0.into()),
                &Real::from(0),
            )
            .is_none()
        );
        assert!(symbolic2.x.exact_rational_ref().is_none());

        for expected in [Ordering::Less, Ordering::Equal, Ordering::Greater] {
            let threshold = match expected {
                Ordering::Less => Real::from(2),
                Ordering::Equal => Real::from(1),
                Ordering::Greater => Real::from(0),
            };
            assert_eq!(
                exact_rational_point_line3_distance_ordering(
                    &p3(1, 0, 0),
                    &p3(0, 0, 0),
                    &p3(0, 0, 0),
                    &threshold,
                )
                .and_then(PredicateOutcome::value),
                Some(expected)
            );
            assert_eq!(
                exact_rational_point_segment3_distance_ordering(
                    &p3(1, 0, 0),
                    &p3(0, 0, 0),
                    &p3(0, 0, 0),
                    &threshold,
                )
                .and_then(PredicateOutcome::value),
                Some(expected)
            );
        }

        assert_eq!(
            exact_rational_point_segment3_distance_ordering(
                &p3(-1, 0, 0),
                &p3(0, 0, 0),
                &p3(2, 0, 0),
                &Real::from(1),
            )
            .and_then(PredicateOutcome::value),
            Some(Ordering::Equal)
        );
        assert_eq!(
            exact_rational_point_segment3_distance_ordering(
                &p3(3, 0, 0),
                &p3(0, 0, 0),
                &p3(2, 0, 0),
                &Real::from(1),
            )
            .and_then(PredicateOutcome::value),
            Some(Ordering::Equal)
        );
        assert_eq!(
            exact_rational_point_plane_distance_ordering(
                &p3(0, 0, 0),
                &crate::plane::Plane3::new(p3(0, 0, 0), Real::from(1)),
                &Real::from(1),
            )
            .and_then(PredicateOutcome::value),
            Some(PlaneDistanceComparison::ZeroNormalResidual(Ordering::Equal))
        );
    }

    /// Check selected certainty/stage maxima and every stage rank, not every pair of ranks.
    #[test]
    fn distance_trace_ranking_covers_all_certainties_and_stages() {
        use crate::predicates::decision::stage_rank;
        assert_eq!(
            max_certainty(Certainty::Exact, Certainty::Filtered),
            Certainty::Filtered
        );
        assert_eq!(
            max_certainty(Certainty::Filtered, Certainty::Approximate),
            Certainty::Approximate
        );
        assert_eq!(
            max_stage(Escalation::Filter, Escalation::Exact),
            Escalation::Exact
        );
        assert_eq!(stage_rank(Escalation::Structural), 0);
        assert_eq!(stage_rank(Escalation::Filter), 1);
        assert_eq!(stage_rank(Escalation::Exact), 2);
        assert_eq!(stage_rank(Escalation::Refined), 3);
        assert_eq!(stage_rank(Escalation::Undecided), 4);
    }

    /// Check nondyadic point thresholds, a second-endpoint boundary label, and selected strict Unknown paths.
    #[test]
    fn generic_distance_threshold_and_late_unknown_paths_are_covered() {
        let third = r(1, 3);
        assert_eq!(
            compare_point2_distance_squared_to_threshold_with_policy(
                &p2(0, 0),
                &p2(0, 0),
                &third,
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(Ordering::Less)
        );
        assert_eq!(
            compare_point3_distance_with_rational_dispatch(
                &p3(0, 0, 0),
                &p3(0, 0, 0),
                &third,
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(Ordering::Less)
        );

        // Put the boundary endpoint second so the generic endpoint partition
        // exercises both halves of its symmetric selection.
        assert_eq!(
            classify_circle_segment2_with_policy(
                &p2(0, 0),
                &Real::from(1),
                &p2(0, 0),
                &p2(1, 0),
                PredicatePolicy::STRICT,
            )
            .unwrap()
            .value(),
            Some(CircleSegmentRelation::BoundaryToInside)
        );

        let unresolved = terminal_zero();
        assert!(matches!(
            classify_circle_segment2_with_policy(
                &Point2::new(unresolved.clone(), Real::zero()),
                &Real::zero(),
                &p2(0, 0),
                &p2(1, 0),
                PredicatePolicy::STRICT,
            )
            .unwrap(),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            classify_circle_segment2_with_policy(
                &p2(0, 0),
                &Real::zero(),
                &p2(1, 0),
                &Point2::new(unresolved.clone(), Real::zero()),
                PredicatePolicy::STRICT,
            )
            .unwrap(),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            compare_point_segment2_distance_squared_with_policy(
                &p2(0, 1),
                &p2(0, 0),
                &Point2::new(unresolved, Real::zero()),
                &Real::one(),
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
    }
}
