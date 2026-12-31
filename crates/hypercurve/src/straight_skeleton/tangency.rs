//! Unit-speed line and circle contacts. Candidate events use full carriers
//! and their live radii. Terminal circle pairs also require a proof about
//! the two directed arcs before their graph can end at the contact.
//! Failed point and candidate allocations propagate through the outer
//! result so callers cannot mistake an incomplete list for no contact.

use super::{
    ActiveShapePreservingCycle2, ShapePreservingSupport2, ShapePreservingSupportRecord2,
    StraightSkeletonBlocker2, StraightSkeletonNode2, StraightSkeletonSupportProvenance2,
    support_pair_branch_measure,
};
use crate::classify::{compare_reals, is_zero, real_sign};
use crate::storage::{self, require_slots};
use crate::{CurveContext, CurveResult, Point2};
use hyperreal::{Real, RealSign};
use std::cmp::Ordering;

/// Identify the unfinished terminal transition using source indices when both
/// are available. A generated edge instead carries its defining splice and
/// incident support lineage. Failure to store either history prevents construction
/// of the diagnostic and propagates as an outer storage error.
pub(super) fn terminal_pair_blocker(
    first: &ShapePreservingSupportRecord2,
    second: &ShapePreservingSupportRecord2,
) -> CurveResult<StraightSkeletonBlocker2> {
    Ok(match (&first.provenance, &second.provenance) {
        (
            StraightSkeletonSupportProvenance2::SourceEdge { source_edge: a },
            StraightSkeletonSupportProvenance2::SourceEdge { source_edge: b },
        ) => StraightSkeletonBlocker2::CurvedTerminalPairRequired {
            first_source_edge: *a,
            second_source_edge: *b,
        },
        (a, b) => StraightSkeletonBlocker2::GeneratedTerminalPairRequired {
            supports: require_slots(storage::boxed([a.copy_history()?, b.copy_history()?]))?,
        },
    })
}

/// At an isolated circle tangency, both finite arcs vanish only when both
/// incoming junctions turn toward the material. The tangent cross product has
/// the sign of the oriented center-line branch measure times the two signed
/// live radii. Its sign is constant on each open branch up to the contact.
pub(super) fn certify_terminal_circle_arcs(
    cycle: &ActiveShapePreservingCycle2,
    records: &[ShapePreservingSupportRecord2],
    nodes: &[StraightSkeletonNode2],
    [first, second]: [usize; 2],
    time: &Real,
    orientation: RealSign,
    policy: &CurveContext,
) -> CurveResult<Result<(), StraightSkeletonBlocker2>> {
    let (
        ShapePreservingSupport2::Circle {
            signed_radius: a, ..
        },
        ShapePreservingSupport2::Circle {
            signed_radius: b, ..
        },
    ) = (&records[first].geometry, &records[second].geometry)
    else {
        return Ok(Ok(()));
    };
    let signed_time = match orientation {
        RealSign::Positive => time.clone(),
        RealSign::Negative => -time,
        RealSign::Zero => unreachable!(),
    };
    let expected_side = match real_sign(&((a - &signed_time) * (b - &signed_time)), policy) {
        Some(RealSign::Positive) => orientation,
        Some(RealSign::Negative) => {
            if orientation == RealSign::Positive {
                RealSign::Negative
            } else {
                RealSign::Positive
            }
        }
        _ => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
    };
    for pair in [(first, second), (second, first)] {
        let side = if let Some(hint) = cycle.pair_branch.get(&pair) {
            *hint
        } else {
            let Some(index) = cycle.pair_start.get(&pair) else {
                return Ok(Err(StraightSkeletonBlocker2::InvalidSplitTopology));
            };
            let measure = support_pair_branch_measure(
                &records[pair.0].geometry,
                &records[pair.1].geometry,
                &nodes[*index].point,
            )
            .expect("a circle pair has an oriented line of centers");
            let Some(sign) = real_sign(&measure, policy) else {
                return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
            };
            sign
        };
        if side == RealSign::Zero {
            return Ok(Err(StraightSkeletonBlocker2::AmbiguousWavefrontBranch));
        }
        if side != expected_side {
            return Ok(Err(terminal_pair_blocker(
                &records[first],
                &records[second],
            )?));
        }
    }
    Ok(Ok(()))
}

/// Classify the squared center separation before taking the square root needed
/// by circle tangency formulas. Concentric supports have no distinguished line
/// of centers. An undecided separation leaves this geometric question open.
fn distinct_center_distance(
    dx: &Real,
    dy: &Real,
    policy: &CurveContext,
) -> CurveResult<Result<Real, StraightSkeletonBlocker2>> {
    let squared = dx * dx + dy * dy;
    match is_zero(&squared, policy) {
        Some(false) => Ok(Ok(squared.sqrt()?)),
        Some(true) => Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents)),
        None => Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
    }
}

/// Compute the closing tangency of two live, intersecting supports at positive
/// time advance. A growing circle may engulf a shrinking one. A future zero
/// radius preempts a later contact. The active cycle must still certify the
/// selected finite arcs vanish there. Two lines supply no isolated event here.
pub(super) fn shape_preserving_pair_terminal_event(
    first_index: usize,
    second_index: usize,
    first: &ShapePreservingSupport2,
    second: &ShapePreservingSupport2,
    orientation: RealSign,
    current_time: &Real,
    policy: &CurveContext,
) -> CurveResult<Result<Option<(Real, Point2)>, StraightSkeletonBlocker2>> {
    let orientation_scalar = match orientation {
        RealSign::Positive => Real::one(),
        RealSign::Negative => -Real::one(),
        RealSign::Zero => unreachable!(),
    };
    let (time, point) = match (first, second) {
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
            let delta = normal_x * center.x() + normal_y * center.y() - constant;
            let denominator = if orientation == RealSign::Positive {
                Real::from(2_i8)
            } else {
                Real::from(-2_i8)
            };
            let numerator = if orientation == RealSign::Positive {
                &delta + signed_radius
            } else {
                signed_radius - &delta
            };
            let time = (numerator / denominator)?;
            let moved_constant = constant + &time;
            let distance = normal_x * center.x() + normal_y * center.y() - moved_constant;
            (
                time,
                Point2::try_new(
                    center.x() - normal_x * &distance,
                    center.y() - normal_y * distance,
                )?,
            )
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
            let (center_dx, center_dy) = second_center.delta_from(first_center);
            let center_distance = match distinct_center_distance(&center_dx, &center_dy, policy)? {
                Ok(distance) => distance,
                Err(blocker) => return Ok(Err(blocker)),
            };
            let first_radius = &orientation_scalar * first_radius;
            let second_radius = &orientation_scalar * second_radius;
            // With a_i = orientation * R_i(0), the two possible axial
            // tangencies satisfy a_1 + a_2 − 2t = ±distance. A shrinking
            // lens meets on the positive sheet. In a crescent the growing
            // circle engulfs the shrinking one on the negative sheet.
            let signed_distance = match (
                compare_reals(&first_radius, current_time, policy),
                compare_reals(&second_radius, current_time, policy),
            ) {
                (Some(Ordering::Greater), Some(Ordering::Greater)) => center_distance,
                (Some(Ordering::Greater), Some(_)) | (Some(_), Some(Ordering::Greater)) => {
                    -center_distance
                }
                (Some(_), Some(_)) => return Ok(Ok(None)),
                _ => return Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering)),
            };
            let time = ((&first_radius + second_radius - &signed_distance) / Real::from(2_i8))?;
            let terminal_radius = first_radius - &time;
            let scale = (&terminal_radius / &signed_distance)?;
            (
                time,
                Point2::try_new(
                    first_center.x() + &center_dx * &scale,
                    first_center.y() + center_dy * scale,
                )?,
            )
        }
        (ShapePreservingSupport2::Line { .. }, ShapePreservingSupport2::Line { .. }) => {
            return Ok(Ok(None));
        }
    };
    match compare_reals(&time, current_time, policy) {
        Some(Ordering::Greater) => {}
        Some(Ordering::Equal | Ordering::Less) => return Ok(Ok(None)),
        None => return Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering)),
    }
    for (source_edge, support) in [(first_index, first), (second_index, second)] {
        let ShapePreservingSupport2::Circle { signed_radius, .. } = support else {
            continue;
        };
        let collapse = (signed_radius / &orientation_scalar)?;
        match compare_reals(&collapse, current_time, policy) {
            Some(Ordering::Less | Ordering::Equal) => continue,
            Some(Ordering::Greater) => {}
            None => return Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering)),
        }
        match compare_reals(&time, &collapse, policy) {
            Some(Ordering::Less) => {}
            Some(Ordering::Equal | Ordering::Greater) => {
                return Ok(Err(
                    StraightSkeletonBlocker2::CircularRadiusCollapseRequired { source_edge },
                ));
            }
            None => return Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering)),
        }
    }
    Ok(Ok(Some((time, point))))
}

/// Solve the isolated tangency of a moving unit line and a circle. The
/// contact lies at the projection of the center onto the translated line.
pub(super) fn line_circle_future_tangencies(
    line: &ShapePreservingSupport2,
    circle: &ShapePreservingSupport2,
    orientation: RealSign,
    current_time: &Real,
    policy: &CurveContext,
) -> CurveResult<Result<Vec<(Real, Point2)>, StraightSkeletonBlocker2>> {
    let (
        ShapePreservingSupport2::Line {
            normal_x,
            normal_y,
            constant,
        },
        ShapePreservingSupport2::Circle {
            center,
            signed_radius,
        },
    ) = (line, circle)
    else {
        unreachable!("expected a line followed by a circle")
    };
    let orientation_scalar = match orientation {
        RealSign::Positive => Real::one(),
        RealSign::Negative => -Real::one(),
        RealSign::Zero => unreachable!(),
    };
    let delta = normal_x * center.x() + normal_y * center.y() - constant;
    let denominator = if orientation == RealSign::Positive {
        Real::from(2_i8)
    } else {
        Real::from(-2_i8)
    };
    let numerator = if orientation == RealSign::Positive {
        &delta + signed_radius
    } else {
        signed_radius - &delta
    };
    let time = (numerator / denominator)?;
    let live = tangency_time_is_live(
        &time,
        current_time,
        &[(signed_radius, &orientation_scalar)],
        policy,
    )?;
    let live = match live {
        Ok(live) => live,
        Err(blocker) => return Ok(Err(blocker)),
    };
    if live {
        let moved_constant = constant + &time;
        let distance = normal_x * center.x() + normal_y * center.y() - moved_constant;
        return Ok(Ok(require_slots(storage::singleton((
            time,
            Point2::try_new(
                center.x() - normal_x * &distance,
                center.y() - normal_y * distance,
            )?,
        )))?));
    }
    Ok(Ok(Vec::new()))
}

/// Select the sign of the live circle immediately after the current time.
/// A splice starts at its apex with derivative opposite to the orientation.
/// An authored circle reaching its apex requires its own collapse transition.
fn outgoing_radius_sign(
    radius: &Real,
    provenance: &StraightSkeletonSupportProvenance2,
    orientation: RealSign,
    policy: &CurveContext,
) -> Result<RealSign, StraightSkeletonBlocker2> {
    match real_sign(radius, policy) {
        Some(sign @ (RealSign::Positive | RealSign::Negative)) => Ok(sign),
        Some(RealSign::Zero) => match provenance {
            StraightSkeletonSupportProvenance2::SourceEdge { source_edge } => {
                Err(StraightSkeletonBlocker2::CircularRadiusCollapseRequired {
                    source_edge: *source_edge,
                })
            }
            StraightSkeletonSupportProvenance2::SpliceArc { .. }
            | StraightSkeletonSupportProvenance2::SupportSpliceArc { .. } => {
                Ok(match orientation {
                    RealSign::Positive => RealSign::Negative,
                    RealSign::Negative => RealSign::Positive,
                    RealSign::Zero => unreachable!(),
                })
            }
        },
        None => Err(StraightSkeletonBlocker2::UncertainWavefrontRelation),
    }
}

/// Enumerate isolated future tangencies for live supports and order them by
/// time. For two circles the outgoing radius signs distinguish external from
/// internal contact even at the birth time of a generated cap.
pub(super) fn support_pair_future_tangencies(
    first: &ShapePreservingSupportRecord2,
    second: &ShapePreservingSupportRecord2,
    orientation: RealSign,
    current_time: &Real,
    policy: &CurveContext,
) -> CurveResult<Result<Vec<(Real, Point2)>, StraightSkeletonBlocker2>> {
    let mut candidates = Vec::new();
    match (&first.geometry, &second.geometry) {
        (ShapePreservingSupport2::Line { .. }, ShapePreservingSupport2::Line { .. }) => {}
        (
            line @ ShapePreservingSupport2::Line { .. },
            circle @ ShapePreservingSupport2::Circle { .. },
        )
        | (
            circle @ ShapePreservingSupport2::Circle { .. },
            line @ ShapePreservingSupport2::Line { .. },
        ) => {
            return line_circle_future_tangencies(line, circle, orientation, current_time, policy);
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
            let orientation_scalar = match orientation {
                RealSign::Positive => Real::one(),
                RealSign::Negative => -Real::one(),
                RealSign::Zero => unreachable!(),
            };
            let first_current_radius = first_signed_radius - &orientation_scalar * current_time;
            let second_current_radius = second_signed_radius - &orientation_scalar * current_time;
            let first_sign = match outgoing_radius_sign(
                &first_current_radius,
                &first.provenance,
                orientation,
                policy,
            ) {
                Ok(sign) => sign,
                Err(blocker) => return Ok(Err(blocker)),
            };
            let second_sign = match outgoing_radius_sign(
                &second_current_radius,
                &second.provenance,
                orientation,
                policy,
            ) {
                Ok(sign) => sign,
                Err(blocker) => return Ok(Err(blocker)),
            };
            let sign_scalar = |sign| match sign {
                RealSign::Positive => Real::one(),
                RealSign::Negative => -Real::one(),
                RealSign::Zero => unreachable!(),
            };
            let first_sign_scalar = sign_scalar(first_sign);
            let second_sign_scalar = sign_scalar(second_sign);
            let first_origin = &first_sign_scalar * first_signed_radius;
            let second_origin = &second_sign_scalar * second_signed_radius;
            let first_velocity = -(&first_sign_scalar * &orientation_scalar);
            let second_velocity = -(&second_sign_scalar * &orientation_scalar);
            let (center_dx, center_dy) = second_center.delta_from(first_center);
            let distance = match distinct_center_distance(&center_dx, &center_dy, policy)? {
                Ok(distance) => distance,
                Err(blocker) => return Ok(Err(blocker)),
            };
            let equations = [
                (
                    &distance - &first_origin - &second_origin,
                    &first_velocity + &second_velocity,
                    Real::one(),
                ),
                (
                    &distance - &first_origin + &second_origin,
                    &first_velocity - &second_velocity,
                    Real::one(),
                ),
                (
                    -&distance - &first_origin + &second_origin,
                    &first_velocity - &second_velocity,
                    -Real::one(),
                ),
            ];
            for (numerator, denominator, direction) in equations {
                let denominator_sign = real_sign(&denominator, policy);
                let time = match denominator_sign {
                    Some(RealSign::Positive | RealSign::Negative) => {
                        numerator * denominator.inverse_ref_assuming_nonzero()?
                    }
                    Some(RealSign::Zero) => continue,
                    None => {
                        return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
                    }
                };
                let live = tangency_time_is_live(
                    &time,
                    current_time,
                    &[
                        (first_signed_radius, &orientation_scalar),
                        (second_signed_radius, &orientation_scalar),
                    ],
                    policy,
                )?;
                let live = match live {
                    Ok(live) => live,
                    Err(blocker) => return Ok(Err(blocker)),
                };
                if !live {
                    continue;
                }
                let first_radius = &first_origin + &first_velocity * &time;
                let scale = ((direction * first_radius) / &distance)?;
                require_slots(storage::push(
                    &mut candidates,
                    (
                        time,
                        Point2::try_new(
                            first_center.x() + &center_dx * &scale,
                            first_center.y() + &center_dy * scale,
                        )?,
                    ),
                ))?;
            }
        }
    }
    for index in 1..candidates.len() {
        let mut cursor = index;
        while cursor > 0 {
            match compare_reals(&candidates[cursor].0, &candidates[cursor - 1].0, policy) {
                Some(Ordering::Less) => candidates.swap(cursor, cursor - 1),
                Some(Ordering::Equal | Ordering::Greater) => break,
                None => return Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering)),
            }
            cursor -= 1;
        }
    }
    candidates.dedup_by(|left, right| left.0 == right.0 && left.1 == right.1);
    Ok(Ok(candidates))
}

/// Require a strictly future candidate before each circular collapse still ahead
/// of the current time. Any undecided time ordering blocks the event.
fn tangency_time_is_live(
    time: &Real,
    current_time: &Real,
    circular_lifetimes: &[(&Real, &Real)],
    policy: &CurveContext,
) -> CurveResult<Result<bool, StraightSkeletonBlocker2>> {
    match compare_reals(time, current_time, policy) {
        Some(Ordering::Greater) => {}
        Some(Ordering::Equal | Ordering::Less) => return Ok(Ok(false)),
        None => return Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering)),
    }
    for (signed_radius, orientation) in circular_lifetimes {
        let collapse = ((*signed_radius) / (*orientation))?;
        match compare_reals(&collapse, current_time, policy) {
            Some(Ordering::Greater) => {}
            Some(Ordering::Equal | Ordering::Less) => continue,
            None => {
                return Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering));
            }
        }
        match compare_reals(time, &collapse, policy) {
            Some(Ordering::Less) => {}
            Some(Ordering::Equal | Ordering::Greater) => return Ok(Ok(false)),
            None => {
                return Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering));
            }
        }
    }
    Ok(Ok(true))
}
