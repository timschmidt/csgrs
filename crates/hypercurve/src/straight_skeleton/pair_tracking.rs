//! Track a junction on the fixed-time intersections of two moving wavefront supports.
//! Raw intersections use the complete line or circle. Branch selection compares
//! signed sides and positive time advance. Neighboring edges and their finite domains
//! are checked by the event scheduler.

use super::{ShapePreservingSupport2, StraightSkeletonBlocker2};
use crate::classify::{compare_reals, is_zero, real_sign};
use crate::storage::{self, require_slots};
use crate::{CurveContext, CurveResult, Point2};
use hyperreal::{Real, RealSign};
use std::cmp::Ordering;

/// Require forward time and compare the signed sides of the curved intersection branches. A
/// proved tangency is a common endpoint. A departing branch at tangency needs a selector.
pub(super) fn tracked_support_pair_branch_matches(
    first: &ShapePreservingSupport2,
    second: &ShapePreservingSupport2,
    start: &Point2,
    start_time: &Real,
    candidate: &Point2,
    candidate_time: &Real,
    orientation: RealSign,
    branch_hint: Option<RealSign>,
    policy: &CurveContext,
) -> CurveResult<Result<bool, StraightSkeletonBlocker2>> {
    match compare_reals(candidate_time, start_time, policy) {
        Some(Ordering::Greater) => {}
        Some(Ordering::Equal | Ordering::Less) => return Ok(Ok(false)),
        None => return Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering)),
    }
    // For independent carriers the known incidence and signed side select the
    // point. Coincidence removes that constraint and requires the recorded seam.
    let may_share_carrier = match (first, second) {
        (
            ShapePreservingSupport2::Line {
                normal_x: ax,
                normal_y: ay,
                ..
            },
            ShapePreservingSupport2::Line {
                normal_x: bx,
                normal_y: by,
                ..
            },
        ) => is_zero(&(ax * by - ay * bx), policy),
        (
            ShapePreservingSupport2::Circle { center: a, .. },
            ShapePreservingSupport2::Circle { center: b, .. },
        ) => crate::segment::points_equal(a, b, policy),
        _ => Some(false),
    };
    match may_share_carrier {
        Some(false) => {}
        Some(true) => {
            let selected = tracked_support_pair_point_at_time(
                first,
                second,
                start,
                start_time,
                candidate_time,
                orientation,
                branch_hint,
                policy,
            )?;
            return Ok(match selected {
                Ok(Some(point)) => crate::segment::points_equal(candidate, &point, policy)
                    .ok_or(StraightSkeletonBlocker2::UncertainWavefrontRelation),
                Ok(None) => Ok(false),
                Err(blocker) => Err(blocker),
            });
        }
        None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
    }
    Ok(forward_branch_matches(
        first,
        second,
        start,
        candidate,
        candidate_time,
        orientation,
        branch_hint,
        policy,
    ))
}

/// Compare branch signs after the caller has established a strictly later time.
fn forward_branch_matches(
    first: &ShapePreservingSupport2,
    second: &ShapePreservingSupport2,
    start: &Point2,
    candidate: &Point2,
    candidate_time: &Real,
    orientation: RealSign,
    branch_hint: Option<RealSign>,
    policy: &CurveContext,
) -> Result<bool, StraightSkeletonBlocker2> {
    let Some(start_measure) = support_pair_branch_measure(first, second, start) else {
        return Ok(true);
    };
    let candidate_measure = support_pair_branch_measure(first, second, candidate)
        .expect("curved pair has a branch measure");
    let branch_sign = |measure: &Real| {
        if is_zero(measure, policy) == Some(true) {
            Some(RealSign::Zero)
        } else {
            real_sign(measure, policy)
        }
    };
    let candidate_sign = match branch_sign(&candidate_measure) {
        Some(sign) => sign,
        None if support_pair_is_tangent_at_time(
            first,
            second,
            candidate_time,
            orientation,
            policy,
        ) =>
        {
            RealSign::Zero
        }
        None => return Err(StraightSkeletonBlocker2::UncertainWavefrontRelation),
    };
    if let Some(branch_hint) = branch_hint {
        return Ok(candidate_sign == RealSign::Zero || candidate_sign == branch_hint);
    }
    let start_sign =
        branch_sign(&start_measure).ok_or(StraightSkeletonBlocker2::UncertainWavefrontRelation)?;
    match (start_sign, candidate_sign) {
        (_, RealSign::Zero) => Ok(true),
        (RealSign::Zero, _) => Err(StraightSkeletonBlocker2::AmbiguousWavefrontBranch),
        (left, right) => Ok(left == right),
    }
}

/// Test whether the moved carrier equations certify tangency at the supplied time, for use
/// when a candidate’s branch sign is unresolved.
fn support_pair_is_tangent_at_time(
    first: &ShapePreservingSupport2,
    second: &ShapePreservingSupport2,
    time: &Real,
    orientation: RealSign,
    policy: &CurveContext,
) -> bool {
    let orientation = match orientation {
        RealSign::Positive => Real::one(),
        RealSign::Negative => -Real::one(),
        RealSign::Zero => unreachable!(),
    };
    let residual = match (first, second) {
        (ShapePreservingSupport2::Line { .. }, ShapePreservingSupport2::Line { .. }) => {
            return false;
        }
        (
            ShapePreservingSupport2::Line {
                normal_x,
                normal_y,
                constant,
            },
            ShapePreservingSupport2::Circle {
                center,
                signed_radius,
            },
        )
        | (
            ShapePreservingSupport2::Circle {
                center,
                signed_radius,
            },
            ShapePreservingSupport2::Line {
                normal_x,
                normal_y,
                constant,
            },
        ) => {
            let moved_radius = signed_radius - &orientation * time;
            let distance = normal_x * center.x() + normal_y * center.y() - constant - time;
            &moved_radius * &moved_radius - &distance * &distance
        }
        (
            ShapePreservingSupport2::Circle {
                center: first_center,
                signed_radius: first_radius,
            },
            ShapePreservingSupport2::Circle {
                center: second_center,
                signed_radius: second_radius,
            },
        ) => {
            let (dx, dy) = second_center.delta_from(first_center);
            let distance_squared = &dx * &dx + &dy * &dy;
            if real_sign(&distance_squared, policy) != Some(RealSign::Positive) {
                // Coincident circles share their circumference. A zero factor
                // in the tangency polynomial then gives no isolated point.
                return false;
            }
            let first_radius = first_radius - &orientation * time;
            let second_radius = second_radius - &orientation * time;
            let sum = &first_radius + &second_radius;
            let difference = first_radius - second_radius;
            (&distance_squared - &sum * &sum) * (&distance_squared - &difference * &difference)
        }
    };
    is_zero(&residual, policy) == Some(true)
}

/// Distinguish the two intersection points by signed displacement along the line or by side
/// of the directed line of centers. A line pair needs no branch coordinate.
pub(super) fn support_pair_branch_measure(
    first: &ShapePreservingSupport2,
    second: &ShapePreservingSupport2,
    point: &Point2,
) -> Option<Real> {
    match (first, second) {
        (ShapePreservingSupport2::Line { .. }, ShapePreservingSupport2::Line { .. }) => None,
        (
            ShapePreservingSupport2::Line {
                normal_x, normal_y, ..
            },
            ShapePreservingSupport2::Circle { center, .. },
        )
        | (
            ShapePreservingSupport2::Circle { center, .. },
            ShapePreservingSupport2::Line {
                normal_x, normal_y, ..
            },
        ) => Some(-normal_y * (point.x() - center.x()) + normal_x * (point.y() - center.y())),
        (
            ShapePreservingSupport2::Circle {
                center: first_center,
                ..
            },
            ShapePreservingSupport2::Circle {
                center: second_center,
                ..
            },
        ) => {
            let (center_x, center_y) = second_center.delta_from(first_center);
            let (point_x, point_y) = point.delta_from(first_center);
            Some(&center_x * point_y - &center_y * point_x)
        }
    }
}

/// Intersect the two full moving carriers at a fixed time. Return the isolated points for
/// subsequent trajectory selection. Coincident positive-radius circles or
/// coincident lines have a nonisolated contact. Concentric point circles
/// instead meet at their common center. The caller checks wavefront lifetimes.
/// A refused point or result row stops the query before either branch is returned.
pub(super) fn support_pair_points_at_time(
    first: &ShapePreservingSupport2,
    second: &ShapePreservingSupport2,
    orientation: RealSign,
    time: &Real,
    policy: &CurveContext,
) -> CurveResult<Result<Vec<Point2>, StraightSkeletonBlocker2>> {
    let orientation_scalar = match orientation {
        RealSign::Positive => Real::one(),
        RealSign::Negative => -Real::one(),
        RealSign::Zero => unreachable!(),
    };
    let mut points = match (first, second) {
        (
            ShapePreservingSupport2::Line {
                normal_x: first_x,
                normal_y: first_y,
                constant: first_constant,
            },
            ShapePreservingSupport2::Line {
                normal_x: second_x,
                normal_y: second_y,
                constant: second_constant,
            },
        ) => {
            let determinant = first_x * second_y - first_y * second_x;
            match real_sign(&determinant, policy) {
                Some(RealSign::Positive | RealSign::Negative) => {}
                Some(RealSign::Zero) => {
                    // The normals are unit vectors. Parallel lines coincide if
                    // their offsets agree after aligning the two equations.
                    let dot = first_x * second_x + first_y * second_y;
                    let residual = (first_constant + time) - dot * (second_constant + time);
                    return Ok(match is_zero(&residual, policy) {
                        Some(true) => Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents),
                        Some(false) => Ok(Vec::new()),
                        None => Err(StraightSkeletonBlocker2::UncertainWavefrontRelation),
                    });
                }
                None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
            }
            let first_offset = first_constant + time;
            let second_offset = second_constant + time;
            require_slots(storage::singleton(Point2::try_new(
                ((&first_offset * second_y - first_y * &second_offset) / &determinant)?,
                ((first_x * second_offset - first_offset * second_x) / determinant)?,
            )?))?
        }
        (
            line @ ShapePreservingSupport2::Line { .. },
            circle @ ShapePreservingSupport2::Circle { .. },
        )
        | (
            circle @ ShapePreservingSupport2::Circle { .. },
            line @ ShapePreservingSupport2::Line { .. },
        ) => {
            let ShapePreservingSupport2::Line {
                normal_x,
                normal_y,
                constant,
            } = line
            else {
                unreachable!();
            };
            let ShapePreservingSupport2::Circle {
                center,
                signed_radius,
            } = circle
            else {
                unreachable!();
            };
            let moved_constant = constant + time;
            let signed_distance = normal_x * center.x() + normal_y * center.y() - moved_constant;
            let moved_radius = signed_radius - &orientation_scalar * time;
            let half_chord_squared =
                &moved_radius * &moved_radius - &signed_distance * &signed_distance;
            let half_chord = match real_sign(&half_chord_squared, policy) {
                Some(RealSign::Negative) => return Ok(Ok(Vec::new())),
                Some(RealSign::Zero) => Real::zero(),
                Some(RealSign::Positive) => half_chord_squared.sqrt()?,
                None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
            };
            let foot_x = center.x() - normal_x * &signed_distance;
            let foot_y = center.y() - normal_y * signed_distance;
            if half_chord == Real::zero() {
                require_slots(storage::singleton(Point2::try_new(foot_x, foot_y)?))?
            } else {
                require_slots(storage::pair(
                    Point2::try_new(
                        &foot_x - normal_y * &half_chord,
                        &foot_y + normal_x * &half_chord,
                    )?,
                    Point2::try_new(
                        foot_x + normal_y * &half_chord,
                        foot_y - normal_x * half_chord,
                    )?,
                ))?
            }
        }
        (
            ShapePreservingSupport2::Circle {
                center: first_center,
                signed_radius: first_signed_radius,
            },
            ShapePreservingSupport2::Circle {
                center: second_center,
                signed_radius: second_signed_radius,
            },
        ) => {
            let (center_x, center_y) = second_center.delta_from(first_center);
            let center_distance_squared = &center_x * &center_x + &center_y * &center_y;
            match real_sign(&center_distance_squared, policy) {
                Some(RealSign::Positive) => {}
                Some(RealSign::Zero) => {
                    let first_radius = first_signed_radius - &orientation_scalar * time;
                    let second_radius = second_signed_radius - &orientation_scalar * time;
                    let equal_magnitudes = compare_reals(
                        &(&first_radius * &first_radius),
                        &(&second_radius * &second_radius),
                        policy,
                    );
                    return Ok(match equal_magnitudes {
                        Some(Ordering::Less | Ordering::Greater) => Ok(Vec::new()),
                        Some(Ordering::Equal) => match is_zero(&first_radius, policy) {
                            Some(true) => {
                                Ok(require_slots(storage::singleton(first_center.clone()))?)
                            }
                            Some(false) => {
                                Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents)
                            }
                            None => Err(StraightSkeletonBlocker2::UncertainWavefrontRelation),
                        },
                        None => Err(StraightSkeletonBlocker2::UncertainWavefrontRelation),
                    });
                }
                Some(RealSign::Negative) => unreachable!("squared center distance is nonnegative"),
                None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
            }
            let first_radius = first_signed_radius - &orientation_scalar * time;
            let second_radius = second_signed_radius - &orientation_scalar * time;
            let radius_difference = first_signed_radius - second_signed_radius;
            let persistent_tangency =
                &center_distance_squared - &radius_difference * &radius_difference;
            if is_zero(&persistent_tangency, policy) == Some(true)
                && real_sign(&radius_difference, policy).is_some_and(|sign| sign != RealSign::Zero)
            {
                let scale = (&first_radius / &radius_difference)?;
                return Ok(Ok(require_slots(storage::singleton(Point2::try_new(
                    first_center.x() + &center_x * &scale,
                    first_center.y() + &center_y * scale,
                )?))?));
            }
            let first_radius_squared = &first_radius * &first_radius;
            let second_radius_squared = &second_radius * &second_radius;
            let two_distance_squared = Real::from(2_i8) * &center_distance_squared;
            let along = ((&first_radius_squared - &second_radius_squared
                + &center_distance_squared)
                / &two_distance_squared)?;
            let base_x = first_center.x() + &center_x * &along;
            let base_y = first_center.y() + &center_y * &along;
            let perpendicular_squared =
                (&first_radius_squared / &center_distance_squared)? - &along * &along;
            let perpendicular = match real_sign(&perpendicular_squared, policy) {
                Some(RealSign::Negative) => return Ok(Ok(Vec::new())),
                Some(RealSign::Zero) => Real::zero(),
                Some(RealSign::Positive) => perpendicular_squared.sqrt()?,
                None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
            };
            if perpendicular == Real::zero() {
                require_slots(storage::singleton(Point2::try_new(base_x, base_y)?))?
            } else {
                require_slots(storage::pair(
                    Point2::try_new(
                        &base_x - &center_y * &perpendicular,
                        &base_y + &center_x * &perpendicular,
                    )?,
                    Point2::try_new(
                        base_x + center_y * &perpendicular,
                        base_y - center_x * perpendicular,
                    )?,
                ))?
            }
        }
    };
    points.dedup();
    Ok(Ok(points))
}

/// Unit radial velocity of a marked point on a moving circle. Its projection also
/// gives the affine time coefficients on the radial trajectory. A zero live radius
/// leaves the direction unselected, and an undecided denominator blocks division.
pub(super) fn radial_seam_velocity(
    dx: &Real,
    dy: &Real,
    signed_radius: &Real,
    orientation: &Real,
    start_time: &Real,
    policy: &CurveContext,
) -> CurveResult<crate::Classification<(Real, Real)>> {
    let radius = signed_radius - orientation * start_time;
    match is_zero(&radius, policy) {
        Some(false) => {}
        Some(true) => {
            return Ok(crate::Classification::Uncertain(
                crate::UncertaintyReason::Boundary,
            ));
        }
        None => {
            return Ok(crate::Classification::Uncertain(
                crate::UncertaintyReason::RealSign,
            ));
        }
    }
    let scale = (-orientation / radius)?;
    Ok(crate::Classification::Decided((&scale * dx, &scale * dy)))
}

/// Continue a marked junction when the full moved carriers coincide. Codirected lines
/// move the mark along their unit normal. Identical signed circles preserve its radial
/// direction from the recorded start time. A transient overlap has no persistent seam.
fn coincident_seam_at_time(
    first: &ShapePreservingSupport2,
    second: &ShapePreservingSupport2,
    start: &Point2,
    start_time: &Real,
    time: &Real,
    orientation: RealSign,
    policy: &CurveContext,
) -> CurveResult<Result<Option<Point2>, StraightSkeletonBlocker2>> {
    let elapsed = time - start_time;
    let velocity = match (first, second) {
        (
            ShapePreservingSupport2::Line {
                normal_x, normal_y, ..
            },
            ShapePreservingSupport2::Line {
                normal_x: bx,
                normal_y: by,
                ..
            },
        ) => match real_sign(&(normal_x * bx + normal_y * by), policy) {
            Some(RealSign::Positive) => (normal_x.clone(), normal_y.clone()),
            Some(_) => return Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents)),
            None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
        },
        (
            ShapePreservingSupport2::Circle {
                center,
                signed_radius,
            },
            ShapePreservingSupport2::Circle {
                signed_radius: other,
                ..
            },
        ) => {
            match compare_reals(signed_radius, other, policy) {
                Some(Ordering::Equal) => {}
                Some(_) => return Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents)),
                None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
            }
            let orientation = match orientation {
                RealSign::Positive => Real::one(),
                RealSign::Negative => -Real::one(),
                RealSign::Zero => unreachable!(),
            };
            let (dx, dy) = start.delta_from(center);
            match radial_seam_velocity(&dx, &dy, signed_radius, &orientation, start_time, policy)? {
                crate::Classification::Decided(velocity) => velocity,
                crate::Classification::Uncertain(crate::UncertaintyReason::Boundary) => {
                    return Ok(Err(StraightSkeletonBlocker2::AmbiguousWavefrontBranch));
                }
                crate::Classification::Uncertain(_) => {
                    return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
                }
            }
        }
        _ => unreachable!("a line and a circle cannot coincide"),
    };
    Ok(Ok(Some(Point2::try_new(
        start.x() + velocity.0 * &elapsed,
        start.y() + velocity.1 * elapsed,
    )?)))
}

/// Select a unique moved carrier intersection using its previous point, time and optional
/// branch sign. Multiple selected points block as a degenerate event.
#[cfg_attr(not(test), allow(dead_code))]
pub(super) fn tracked_support_pair_point_at_time(
    first: &ShapePreservingSupport2,
    second: &ShapePreservingSupport2,
    start: &Point2,
    start_time: &Real,
    time: &Real,
    orientation: RealSign,
    branch_hint: Option<RealSign>,
    policy: &CurveContext,
) -> CurveResult<Result<Option<Point2>, StraightSkeletonBlocker2>> {
    match compare_reals(time, start_time, policy) {
        Some(Ordering::Greater) => {}
        Some(Ordering::Less | Ordering::Equal) => return Ok(Ok(None)),
        None => return Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering)),
    }
    let points = match support_pair_points_at_time(first, second, orientation, time, policy)? {
        Ok(points) => points,
        Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents) => {
            return coincident_seam_at_time(
                first,
                second,
                start,
                start_time,
                time,
                orientation,
                policy,
            );
        }
        Err(blocker) => return Ok(Err(blocker)),
    };
    // At most two isolated intersections exist. Keep the first match
    // while testing the other branch, without a second result row.
    let mut selected = None;
    for point in points {
        match forward_branch_matches(
            first,
            second,
            start,
            &point,
            time,
            orientation,
            branch_hint,
            policy,
        ) {
            Ok(true) if selected.is_some() => {
                return Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents));
            }
            Ok(true) => selected = Some(point),
            Ok(false) => {}
            Err(blocker) => return Ok(Err(blocker)),
        }
    }
    Ok(Ok(selected))
}
