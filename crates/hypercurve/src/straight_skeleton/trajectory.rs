//! Spatial carriers and affine clocks for the intersection of two unit-speed moving
//! supports. A starting node and the event scheduler select the finite trace.

use super::{
    ShapePreservingSupport2, StraightSkeletonAffineTime2, StraightSkeletonArcGeometry2,
    StraightSkeletonConicBranch2, StraightSkeletonImplicitConic2,
    StraightSkeletonTrajectoryGeometry2, StraightSkeletonTrajectoryKind2,
    StraightSkeletonVertexTrajectory2, coincident_line_coefficients, radial_seam_velocity,
};
use crate::classify::{compare_reals, is_zero, real_sign};
use crate::{Classification, CurveContext, CurveResult, Point2};
use hyperreal::{Real, RealSign};
use std::cmp::Ordering;

/// Implicit line through a known point with nonzero direction (dx, dy).
/// Its normal (dy, −dx) needs no normalization or square root.
fn trajectory_line(point: &Point2, dx: &Real, dy: &Real) -> StraightSkeletonTrajectoryGeometry2 {
    StraightSkeletonTrajectoryGeometry2::Line {
        x: dy.clone(),
        y: -dx,
        constant: dx * point.y() - dy * point.x(),
    }
}

/// Store linear motion as the segment between the graph nodes. A nonlinear arc keeps
/// the conic coefficients, family and optional affine time for that finite branch.
/// A refused conic owner stops graph construction before insertion.
pub(super) fn arc_geometry_from_trajectory(
    trajectory: StraightSkeletonVertexTrajectory2,
) -> CurveResult<StraightSkeletonArcGeometry2> {
    Ok(match trajectory.geometry {
        StraightSkeletonTrajectoryGeometry2::Line { .. } => {
            StraightSkeletonArcGeometry2::LineSegment
        }
        StraightSkeletonTrajectoryGeometry2::Conic(equation) => {
            StraightSkeletonArcGeometry2::ConicBranch(crate::storage::require_slots(
                crate::storage::boxed(StraightSkeletonConicBranch2 {
                    kind: trajectory.kind,
                    equation,
                    affine_time: trajectory.affine_time,
                }),
            )?)
        }
    })
}

/// Eliminate time between incident unit-speed support equations. The selected
/// start point and its time also determine the radial path of a cocircular seam.
/// A zero live radius has no radial direction at its center. Undecided support
/// or radius comparisons propagate through the policy as an uncertain trajectory.
#[allow(clippy::too_many_arguments)]
pub(super) fn shape_preserving_vertex_trajectory(
    source_vertex: usize,
    left_source_edge: usize,
    right_source_edge: usize,
    start: Point2,
    start_time: &Real,
    left: &ShapePreservingSupport2,
    right: &ShapePreservingSupport2,
    orientation: RealSign,
    policy: &CurveContext,
) -> CurveResult<Classification<StraightSkeletonVertexTrajectory2>> {
    let orientation_scalar = match orientation {
        RealSign::Positive => Real::one(),
        RealSign::Negative => -Real::one(),
        RealSign::Zero => unreachable!(),
    };
    let (kind, geometry, affine_time) = match (left, right) {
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
                Some(RealSign::Positive | RealSign::Negative) => {
                    let origin_x =
                        ((first_constant * second_y) - (first_y * second_constant)) / &determinant;
                    let origin_y =
                        ((first_x * second_constant) - (first_constant * second_x)) / &determinant;
                    let velocity_x = (second_y - first_y) / &determinant;
                    let velocity_y = (first_x - second_x) / determinant;
                    let (origin_x, origin_y, velocity_x, velocity_y) =
                        (origin_x?, origin_y?, velocity_x?, velocity_y?);
                    let line_x = velocity_y.clone();
                    let line_y = -velocity_x.clone();
                    let line_constant = -(&line_x * &origin_x + &line_y * &origin_y);
                    (
                        StraightSkeletonTrajectoryKind2::Linear,
                        StraightSkeletonTrajectoryGeometry2::Line {
                            x: line_x,
                            y: line_y,
                            constant: line_constant,
                        },
                        Some(StraightSkeletonAffineTime2 {
                            x: first_x.clone(),
                            y: first_y.clone(),
                            constant: -first_constant.clone(),
                        }),
                    )
                }
                Some(RealSign::Zero) => {
                    let normal_difference_x = first_x - second_x;
                    let normal_difference_y = first_y - second_y;
                    let constant_difference = first_constant - second_constant;
                    let differences = [
                        &normal_difference_x,
                        &normal_difference_y,
                        &constant_difference,
                    ];
                    match coincident_line_coefficients(
                        differences.into_iter().map(|d| real_sign(d, policy)),
                    ) {
                        Some(true) => {}
                        Some(false) => {
                            return Ok(Classification::Uncertain(
                                crate::UncertaintyReason::Unsupported,
                            ));
                        }
                        None => {
                            return Ok(Classification::Uncertain(
                                crate::UncertaintyReason::RealSign,
                            ));
                        }
                    }
                    let tangent_x = -first_y.clone();
                    let tangent_y = first_x.clone();
                    (
                        StraightSkeletonTrajectoryKind2::Linear,
                        StraightSkeletonTrajectoryGeometry2::Line {
                            x: tangent_x.clone(),
                            y: tangent_y.clone(),
                            constant: -(&tangent_x * start.x() + &tangent_y * start.y()),
                        },
                        Some(StraightSkeletonAffineTime2 {
                            x: first_x.clone(),
                            y: first_y.clone(),
                            constant: -first_constant.clone(),
                        }),
                    )
                }
                None => {
                    return Ok(Classification::Uncertain(
                        crate::UncertaintyReason::RealSign,
                    ));
                }
            }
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
            let time = StraightSkeletonAffineTime2 {
                x: normal_x.clone(),
                y: normal_y.clone(),
                constant: -constant.clone(),
            };
            // Squaring the signed radius gives a double line exactly when
            // the center's distance to the moving line equals it for all t.
            let delta = normal_x * center.x() + normal_y * center.y() - constant;
            match compare_reals(&delta, &(&orientation_scalar * signed_radius), policy) {
                Some(Ordering::Equal) => (
                    StraightSkeletonTrajectoryKind2::Linear,
                    trajectory_line(center, normal_x, normal_y),
                    Some(time),
                ),
                Some(_) => (
                    StraightSkeletonTrajectoryKind2::Parabolic,
                    StraightSkeletonTrajectoryGeometry2::Conic(circle_cone_time_section(
                        center,
                        signed_radius,
                        &orientation_scalar,
                        &time,
                    )),
                    Some(time),
                ),
                None => {
                    return Ok(Classification::Uncertain(
                        crate::UncertaintyReason::RealSign,
                    ));
                }
            }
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
            let radius_difference = first_radius - second_radius;
            match real_sign(&radius_difference, policy) {
                Some(RealSign::Positive | RealSign::Negative) => {
                    let two = Real::from(2_i8);
                    let denominator = &two * &orientation_scalar * &radius_difference;
                    let geometric_x = -(&two * first_center.x()) + &two * second_center.x();
                    let geometric_y = -(&two * first_center.y()) + &two * second_center.y();
                    let geometric_constant = first_center.x() * first_center.x()
                        + first_center.y() * first_center.y()
                        - second_center.x() * second_center.x()
                        - second_center.y() * second_center.y();
                    let time = StraightSkeletonAffineTime2 {
                        x: ((-geometric_x) / &denominator)?,
                        y: ((-geometric_y) / &denominator)?,
                        constant: ((first_radius * first_radius
                            - second_radius * second_radius
                            - geometric_constant)
                            / denominator)?,
                    };
                    // The quadratic part of the section is I − grad(t) grad(t)ᵀ.
                    // Its determinant has the sign of (R1 − R2)² − |C1 − C2|²,
                    // independently of the time at which either circle was born.
                    let (dx, dy) = second_center.delta_from(first_center);
                    let separation_squared = &dx * &dx + &dy * &dy;
                    let kind = match compare_reals(
                        &separation_squared,
                        &(&radius_difference * &radius_difference),
                        policy,
                    ) {
                        Some(Ordering::Less) => match is_zero(&separation_squared, policy) {
                            Some(false) => StraightSkeletonTrajectoryKind2::Elliptic,
                            Some(true) => {
                                return Ok(Classification::Uncertain(
                                    crate::UncertaintyReason::Unsupported,
                                ));
                            }
                            None => {
                                return Ok(Classification::Uncertain(
                                    crate::UncertaintyReason::RealSign,
                                ));
                            }
                        },
                        Some(Ordering::Greater) => StraightSkeletonTrajectoryKind2::Hyperbolic,
                        Some(Ordering::Equal) => StraightSkeletonTrajectoryKind2::Linear,
                        None => {
                            return Ok(Classification::Uncertain(
                                crate::UncertaintyReason::RealSign,
                            ));
                        }
                    };
                    let geometry = if kind == StraightSkeletonTrajectoryKind2::Linear {
                        trajectory_line(first_center, &dx, &dy)
                    } else {
                        StraightSkeletonTrajectoryGeometry2::Conic(circle_cone_time_section(
                            first_center,
                            first_radius,
                            &orientation_scalar,
                            &time,
                        ))
                    };
                    (kind, geometry, Some(time))
                }
                Some(RealSign::Zero) => {
                    let Some(coincident) =
                        crate::segment::points_equal(first_center, second_center, policy)
                    else {
                        return Ok(Classification::Uncertain(
                            crate::UncertaintyReason::RealSign,
                        ));
                    };
                    if coincident {
                        // At the selected join the moving radius is R(t) = R(0) − orientation*t.
                        // The direction (start − center)/R(start_time) stays fixed.
                        let (dx, dy) = start.delta_from(first_center);
                        let (time_x, time_y) = decided!(
                            radial_seam_velocity(
                                &dx,
                                &dy,
                                first_radius,
                                &orientation_scalar,
                                start_time,
                                policy,
                            )?,
                            Ok
                        );
                        let time = StraightSkeletonAffineTime2 {
                            constant: start_time - (&time_x * start.x() + &time_y * start.y()),
                            x: time_x,
                            y: time_y,
                        };
                        (
                            StraightSkeletonTrajectoryKind2::Linear,
                            trajectory_line(first_center, &dx, &dy),
                            Some(time),
                        )
                    } else {
                        let two = Real::from(2_i8);
                        let x = -(&two * first_center.x()) + &two * second_center.x();
                        let y = -(&two * first_center.y()) + &two * second_center.y();
                        let constant = first_center.x() * first_center.x()
                            + first_center.y() * first_center.y()
                            - second_center.x() * second_center.x()
                            - second_center.y() * second_center.y();
                        (
                            StraightSkeletonTrajectoryKind2::Linear,
                            StraightSkeletonTrajectoryGeometry2::Line { x, y, constant },
                            None,
                        )
                    }
                }
                None => {
                    return Ok(Classification::Uncertain(
                        crate::UncertaintyReason::RealSign,
                    ));
                }
            }
        }
    };
    Ok(Classification::Decided(StraightSkeletonVertexTrajectory2 {
        source_vertex,
        left_source_edge,
        right_source_edge,
        start,
        kind,
        geometry,
        affine_time,
    }))
}

/// Substitute the affine time into `|p − center|² = (signed_radius − orientation·t)²`.
/// The resulting equation describes the full supporting conic, including any
/// portions excluded by the original moving arcs or their event times.
fn circle_cone_time_section(
    center: &Point2,
    signed_radius: &Real,
    orientation: &Real,
    time: &StraightSkeletonAffineTime2,
) -> StraightSkeletonImplicitConic2 {
    let two = Real::from(2_i8);
    StraightSkeletonImplicitConic2 {
        xx: Real::one() - &time.x * &time.x,
        xy: -(&two * &time.x * &time.y),
        yy: Real::one() - &time.y * &time.y,
        x: -(&two * center.x()) + &two * orientation * signed_radius * &time.x
            - &two * &time.x * &time.constant,
        y: -(&two * center.y()) + &two * orientation * signed_radius * &time.y
            - &two * &time.y * &time.constant,
        constant: center.x() * center.x() + center.y() * center.y() - signed_radius * signed_radius
            + &two * orientation * signed_radius * &time.constant
            - &time.constant * &time.constant,
    }
}
