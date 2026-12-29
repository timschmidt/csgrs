//! Signed crossings on a selected arc of at most a half-turn.
//!
//! Callers supply a nonzero direction. Its left normal defines the
//! transverse coordinate. A prepared range carries its own qualification
//! across observations, including when its points simplify to constants.

use super::*;
use crate::policy::{classification_after_work, decided_after_work, optional_predicate};

impl BezierAlgebraicCuspSemicircleAlgebraicRay2 {
    /// Signs the projections of both endpoint displacements from a selected Bézier point onto the supplied side vector.
    pub(crate) fn endpoint_side_signs(
        &self,
        point: &RationalBezierAlgebraicPointPredicate2<'_>,
        side_x: &Real,
        side_y: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<[RealSign; 2]>> {
        self.endpoint_side_signs_for_point(
            &point.point_image().clone().into(),
            side_x,
            side_y,
            policy,
        )
    }
    /// Checks circle incidence and the directed endpoint chord for a selected Bézier query point.
    pub(crate) fn contains_point(
        &self,
        point: &RationalBezierAlgebraicPointPredicate2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        self.contains_point_for_point(&point.point_image().clone().into(), policy)
    }
    /// Counts forward crossings from a selected Bézier point on the arc after omitting the crossing at the origin.
    pub(crate) fn forward_ray_winding_delta_skipping_incident_origin(
        &self,
        point: &RationalBezierAlgebraicPointPredicate2<'_>,
        direction_x: &Real,
        direction_y: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<i32>>> {
        self.forward_ray_winding_delta_skipping_incident_origin_for_point(
            &point.point_image().clone().into(),
            direction_x,
            direction_y,
            policy,
        )
    }
    /// Counts signed forward crossings from a selected Bézier point, using known supporting-circle incidence when supplied.
    pub(crate) fn forward_ray_winding_delta(
        &self,
        point: &RationalBezierAlgebraicPointPredicate2<'_>,
        direction_x: &Real,
        direction_y: &Real,
        point_on_supporting_circle: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<i32>> {
        self.forward_ray_winding_delta_for_point(
            &point.point_image().clone().into(),
            direction_x,
            direction_y,
            point_on_supporting_circle,
            policy,
        )
    }
}

impl BezierAlgebraicCuspSemicircleAlgebraicRay2 {
    /// Signs (endpoint − point) · side in traversal order. Zero flags an endpoint collinear with the ray when side is its left normal.
    pub(crate) fn endpoint_side_signs_for_point(
        &self,
        point: &CurvePoint2,
        side_x: &Real,
        side_y: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<[RealSign; 2]>> {
        decided!(policy.admit_retained_policy(self.policy)?, Ok);
        let mut signs = [RealSign::Zero; 2];
        for (index, endpoint) in [&self.start, &self.end].into_iter().enumerate() {
            signs[index] = decided!(
                point_linear_difference(endpoint, point, side_x, side_y, policy)?,
                Ok
            );
        }
        Ok(decided_after_work(signs))
    }

    /// Requires a zero circle residual and membership in the closed half-plane selected by the oriented chord of the minor arc.
    pub(crate) fn contains_point_for_point(
        &self,
        point: &CurvePoint2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        decided!(policy.admit_retained_policy(self.policy)?, Ok);
        let start = &self.start;
        let end = &self.end;
        let center = &self.center;
        match point_circle_residual(center, point, &self.radius_squared, policy)? {
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                return Ok(decided_after_work(false));
            }
            Classification::Decided(RealSign::Zero) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        Ok(
            classification_after_work(point_oriented_side(start, end, point, policy)?).map(
                |side| {
                    if self.clockwise {
                        side != crate::classify::LineSide::Right
                    } else {
                        side != crate::classify::LineSide::Left
                    }
                },
            ),
        )
    }

    /// Omits this finite arc's transverse contact at an algebraic side-ray
    /// origin while preserving any second forward circle contact.
    /// Return `None` off the finite arc and boundary uncertainty for a tangent.
    pub(crate) fn forward_ray_winding_delta_skipping_incident_origin_for_point(
        &self,
        point: &CurvePoint2,
        direction_x: &Real,
        direction_y: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<i32>>> {
        match self.contains_point_for_point(point, policy)? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        let center = &self.center;
        let radial_sign =
            match point_linear_difference(point, center, direction_x, direction_y, policy)? {
                Classification::Decided(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
                Classification::Decided(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
        // The ordinary minor-arc predicate evaluates a point on the circle
        // from its outside limit.  An inward ray therefore includes the
        // origin crossing; an outward ray does not.  Remove exactly that
        // signed crossing while retaining a second forward contact when it
        // lies on this same finite semicircle.
        let skipped_origin_delta = if radial_sign == RealSign::Negative {
            if self.clockwise { 1 } else { -1 }
        } else {
            0
        };
        self.forward_ray_winding_delta_for_point(point, direction_x, direction_y, true, policy)
            .map(|delta| delta.map(|delta| Some(delta - skipped_origin_delta)))
    }

    /// Projects endpoints into the directed ray frame and uses the half-open minor-arc crossing rule.
    /// Set `point_on_supporting_circle` only with certified incidence.
    /// This skips the residual and takes the exterior limit. An unknown
    /// projection or a resource refusal blocks the crossing count.
    pub(crate) fn forward_ray_winding_delta_for_point(
        &self,
        point: &CurvePoint2,
        direction_x: &Real,
        direction_y: &Real,
        point_on_supporting_circle: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<i32>> {
        decided!(policy.admit_retained_policy(self.policy)?, Ok);
        let start = &self.start;
        let end = &self.end;
        let side_x = -direction_y.clone();
        let side_y = direction_x.clone();
        let order =
            |first: &CurvePoint2, second: &CurvePoint2, x_factor: &Real, y_factor: &Real| {
                point_linear_order(first, second, x_factor, y_factor, policy)
            };
        let start_y = decided!(order(start, point, &side_x, &side_y)?, Ok);
        let end_y = decided!(order(end, point, &side_x, &side_y)?, Ok);
        let line_side = decided!(point_oriented_side(start, end, point, policy)?, Ok);
        let inside_circle = if point_on_supporting_circle {
            false
        } else {
            let center = &self.center;
            match point_circle_residual(center, point, &self.radius_squared, policy)? {
                Classification::Decided(sign) => sign == RealSign::Negative,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        };
        let is_ccw = !self.clockwise;
        let point_is_left = if is_ccw {
            line_side == crate::classify::LineSide::Left
        } else {
            line_side != crate::classify::LineSide::Right
        };
        let decision = crate::contour::minor_arc_winding_decision(
            start_y != std::cmp::Ordering::Greater,
            end_y == std::cmp::Ordering::Greater,
            point_is_left,
            inside_circle,
            is_ccw,
        );
        let (lower, upper, delta) = match decision {
            crate::contour::MinorArcWindingDecision::Delta(delta) => {
                return Ok(decided_after_work(delta));
            }
            crate::contour::MinorArcWindingDecision::PointBetweenStartAndEnd(delta) => {
                (start, end, delta)
            }
            crate::contour::MinorArcWindingDecision::PointBetweenEndAndStart(delta) => {
                (end, start, delta)
            }
        };
        let lower_x = decided!(order(lower, point, direction_x, direction_y)?, Ok);
        if lower_x != std::cmp::Ordering::Less {
            return Ok(decided_after_work(0));
        }
        let upper_x = decided!(order(upper, point, direction_x, direction_y)?, Ok);
        Ok(decided_after_work(
            if upper_x == std::cmp::Ordering::Greater {
                delta
            } else {
                0
            },
        ))
    }
}

/// Orders the two projections onto (a,b). Native Bézier pairs use their parameter fields. Other pairs try a common field first. Only a geometric decline permits the retained chord fallback.
fn point_linear_order(
    first: &CurvePoint2,
    second: &CurvePoint2,
    a: &Real,
    b: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<std::cmp::Ordering>> {
    if let (CurvePointData2::Algebraic(first), CurvePointData2::Algebraic(second)) =
        (&first.0, &second.0)
    {
        let first = decided!(first.predicate_evaluator(policy)?, Ok);
        let second = decided!(second.predicate_evaluator(policy)?, Ok);
        return algebraic_point_linear_order(&first, &second, a, b, policy);
    }
    match decided!(
        optional_predicate(common_point_linear_order(first, second, a, b, policy)?),
        Ok
    ) {
        Some(order) => Ok(Classification::Decided(order)),
        None => algebraic_chord_points_linear_order(first, second, a, b, policy),
    }
}
/// Converts projection order to the sign of the first projection minus the second.
fn point_linear_difference(
    first: &CurvePoint2,
    second: &CurvePoint2,
    a: &Real,
    b: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    Ok(
        point_linear_order(first, second, a, b, policy)?.map(|order| match order {
            std::cmp::Ordering::Less => RealSign::Negative,
            std::cmp::Ordering::Equal => RealSign::Zero,
            std::cmp::Ordering::Greater => RealSign::Positive,
        }),
    )
}
/// Classifies the query against the directed endpoint chord, using native Bézier predicates for three native images and the common point field otherwise.
fn point_oriented_side(
    start: &CurvePoint2,
    end: &CurvePoint2,
    point: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<crate::classify::LineSide>> {
    if let (
        CurvePointData2::Algebraic(start),
        CurvePointData2::Algebraic(end),
        CurvePointData2::Algebraic(point),
    ) = (&start.0, &end.0, &point.0)
    {
        let start = decided!(start.predicate_evaluator(policy)?, Ok);
        let end = decided!(end.predicate_evaluator(policy)?, Ok);
        let point = decided!(point.predicate_evaluator(policy)?, Ok);
        return algebraic_point_oriented_line_side(&start, &end, &point, policy);
    }
    common_point_oriented_side(start, end, point, policy)
}
/// Signs the squared distance from the center minus the squared radius, retaining the coordinate correlations of both points.
fn point_circle_residual(
    center: &CurvePoint2,
    point: &CurvePoint2,
    radius_squared: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    if let (CurvePointData2::Algebraic(center), CurvePointData2::Algebraic(point)) =
        (&center.0, &point.0)
    {
        let center = decided!(center.predicate_evaluator(policy)?, Ok);
        let point = decided!(point.predicate_evaluator(policy)?, Ok);
        return algebraic_point_circle_residual_sign(&center, &point, radius_squared, policy);
    }
    common_point_circle_residual_sign(point, center, radius_squared, policy)
}
