//! Space-time intersections of three oriented wavefront carriers.

use super::*;

/// Coefficients of a moving support plane or a cone difference, x·X + y·Y + time·t = constant.
#[derive(Clone, Debug)]
struct LinearSpaceTimeEquation2 {
    /// Coefficient of the horizontal coordinate X.
    x: Real,
    /// Coefficient of the vertical coordinate Y.
    y: Real,
    /// Coefficient of absolute wavefront time.
    time: Real,
    /// Right-hand side of the linear equation.
    constant: Real,
}

/// Return future contacts of three unit-speed carriers in increasing time. Lines move
/// along their unit normal. A circle has squared radius `(r - orientation * t)²`.
/// For repeated line supports, isolated tangencies with the remaining circle can be
/// events. Unresolved signs or order and nonisolated contacts can block scheduling.
/// The caller checks radius liveness, tracked branches and finite wavefront edges.
/// A failed reservation for equations, roots, points or contacts discards
/// the entire attempt, even if an earlier root was usable.
pub(super) fn three_support_events(
    supports: &[ShapePreservingSupport2],
    orientation_sign: RealSign,
    current_time: &Real,
    policy: &CurveContext,
) -> CurveResult<Result<Vec<(Real, Point2)>, StraightSkeletonBlocker2>> {
    debug_assert_eq!(supports.len(), 3);
    let orientation = match orientation_sign {
        RealSign::Positive => Real::one(),
        RealSign::Negative => -Real::one(),
        RealSign::Zero => unreachable!(),
    };
    let mut lines = Vec::new();
    let mut circles = Vec::new();
    for support in supports {
        match support {
            ShapePreservingSupport2::Line {
                normal_x,
                normal_y,
                constant,
            } => require_slots(storage::push(
                &mut lines,
                LinearSpaceTimeEquation2 {
                    x: normal_x.clone(),
                    y: normal_y.clone(),
                    time: -Real::one(),
                    constant: constant.clone(),
                },
            ))?,
            ShapePreservingSupport2::Circle {
                center,
                signed_radius,
            } => require_slots(storage::push(&mut circles, (center, signed_radius)))?,
        }
    }
    if lines.len() == 2 && circles.len() == 1 {
        for tangent_index in 0..2 {
            let tangent = &lines[tangent_index];
            let other = &lines[1 - tangent_index];
            let delta =
                &tangent.x * circles[0].0.x() + &tangent.y * circles[0].0.y() - &tangent.constant;
            let persistent_tangency = &delta - &orientation * circles[0].1;
            if is_zero(&persistent_tangency, policy) != Some(true) {
                continue;
            }
            let origin_x = circles[0].0.x() - &tangent.x * &delta;
            let origin_y = circles[0].0.y() - &tangent.y * &delta;
            let coefficient = &other.x * &tangent.x + &other.y * &tangent.y + &other.time;
            let numerator = &other.constant - &other.x * &origin_x - &other.y * &origin_y;
            let time = match real_sign(&coefficient, policy) {
                Some(RealSign::Positive | RealSign::Negative) => (numerator / coefficient)?,
                Some(RealSign::Zero) => match real_sign(&numerator, policy) {
                    Some(RealSign::Positive | RealSign::Negative) => return Ok(Ok(Vec::new())),
                    Some(RealSign::Zero) => {
                        return Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents));
                    }
                    None => {
                        return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
                    }
                },
                None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
            };
            return Ok(match compare_reals(&time, current_time, policy) {
                Some(Ordering::Greater) => Ok(require_slots(storage::singleton((
                    time.clone(),
                    Point2::try_new(
                        &origin_x + &tangent.x * &time,
                        &origin_y + &tangent.y * time,
                    )?,
                )))?),
                Some(Ordering::Equal | Ordering::Less) => Ok(Vec::new()),
                None => Err(StraightSkeletonBlocker2::UncertainEventOrdering),
            });
        }
    }
    if lines.len() == 1 && circles.len() == 2 {
        let (center_dx, center_dy) = circles[1].0.delta_from(circles[0].0);
        let radius_difference = circles[0].1 - circles[1].1;
        let persistent_tangency = &center_dx * &center_dx + &center_dy * &center_dy
            - &radius_difference * &radius_difference;
        if is_zero(&persistent_tangency, policy) == Some(true)
            && real_sign(&radius_difference, policy).is_some_and(|sign| sign != RealSign::Zero)
        {
            let origin_x = circles[0].0.x() + ((&center_dx * circles[0].1) / &radius_difference)?;
            let origin_y = circles[0].0.y() + ((&center_dy * circles[0].1) / &radius_difference)?;
            let velocity_x = ((-&orientation * &center_dx) / &radius_difference)?;
            let velocity_y = ((-&orientation * &center_dy) / &radius_difference)?;
            let line = &lines[0];
            let coefficient = &line.x * &velocity_x + &line.y * &velocity_y + &line.time;
            let numerator = &line.constant - &line.x * &origin_x - &line.y * &origin_y;
            let time = match real_sign(&coefficient, policy) {
                Some(RealSign::Positive | RealSign::Negative) => (numerator / coefficient)?,
                Some(RealSign::Zero) => match real_sign(&numerator, policy) {
                    Some(RealSign::Positive | RealSign::Negative) => return Ok(Ok(Vec::new())),
                    Some(RealSign::Zero) => {
                        return Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents));
                    }
                    None => {
                        return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
                    }
                },
                None => {
                    return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
                }
            };
            return Ok(match compare_reals(&time, current_time, policy) {
                Some(Ordering::Greater) => Ok(require_slots(storage::singleton((
                    time.clone(),
                    Point2::try_new(
                        &origin_x + &velocity_x * &time,
                        &origin_y + &velocity_y * time,
                    )?,
                )))?),
                Some(Ordering::Equal | Ordering::Less) => Ok(Vec::new()),
                None => Err(StraightSkeletonBlocker2::UncertainEventOrdering),
            });
        }
    }
    // Reuse the existing linear rows whenever two lines are present.
    // Otherwise form differences against the reference cone.
    let differences;
    let equations = if lines.len() >= 2 {
        &lines
    } else if lines.len() == 1 && circles.len() == 2 {
        differences = require_slots(storage::pair(
            lines[0].clone(),
            circle_difference_equation(circles[0], circles[1], &orientation),
        ))?;
        &differences
    } else if circles.len() == 3 {
        differences = require_slots(storage::pair(
            circle_difference_equation(circles[0], circles[1], &orientation),
            circle_difference_equation(circles[0], circles[2], &orientation),
        ))?;
        &differences
    } else {
        return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
    };
    let first = &equations[0];
    let second = &equations[1];
    let determinant = &first.x * &second.y - &first.y * &second.x;
    match real_sign(&determinant, policy) {
        Some(RealSign::Positive | RealSign::Negative) => {}
        Some(RealSign::Zero) => {
            if lines.len() == 2 && circles.len() == 1 {
                let (line, circle) = line_circle_pair(supports);
                let tangencies = || {
                    super::tangency::line_circle_future_tangencies(
                        line,
                        circle,
                        orientation_sign,
                        current_time,
                        policy,
                    )
                };
                if first.x == second.x
                    && first.y == second.y
                    && first.time == second.time
                    && first.constant == second.constant
                {
                    return tangencies();
                }
                let scale = match real_sign(&first.x, policy) {
                    Some(RealSign::Positive | RealSign::Negative) => (&second.x / &first.x)?,
                    Some(RealSign::Zero) => match real_sign(&first.y, policy) {
                        Some(RealSign::Positive | RealSign::Negative) => (&second.y / &first.y)?,
                        Some(RealSign::Zero) => {
                            return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
                        }
                        None => {
                            return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
                        }
                    },
                    None => {
                        return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
                    }
                };
                let residual_x = &second.x - &scale * &first.x;
                let residual_y = &second.y - &scale * &first.y;
                if real_sign(&residual_x, policy) != Some(RealSign::Zero)
                    || real_sign(&residual_y, policy) != Some(RealSign::Zero)
                {
                    return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
                }
                let time_coefficient = &second.time - &scale * &first.time;
                let constant = &second.constant - &scale * &first.constant;
                let time = match real_sign(&time_coefficient, policy) {
                    Some(RealSign::Positive | RealSign::Negative) => {
                        (&constant / &time_coefficient)?
                    }
                    Some(RealSign::Zero) => match real_sign(&constant, policy) {
                        Some(RealSign::Positive | RealSign::Negative) => return Ok(Ok(Vec::new())),
                        Some(RealSign::Zero) => return tangencies(),
                        None => {
                            return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
                        }
                    },
                    None => {
                        return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
                    }
                };
                match compare_reals(&time, current_time, policy) {
                    Some(Ordering::Greater) => {}
                    Some(Ordering::Equal | Ordering::Less) => return Ok(Ok(Vec::new())),
                    None => {
                        return Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering));
                    }
                }
                let points = match support_pair_points_at_time(
                    line,
                    circle,
                    orientation_sign,
                    &time,
                    policy,
                )? {
                    Ok(points) => points,
                    Err(blocker) => return Ok(Err(blocker)),
                };
                return Ok(Ok(contacts_at_time(points, &time)?));
            }
            return parallel_support_events(
                first,
                second,
                &lines,
                supports,
                orientation_sign,
                current_time,
                policy,
            );
        }
        None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
    }
    let origin_x = ((&first.constant * &second.y) - (&first.y * &second.constant)) / &determinant;
    let velocity_x = ((-&first.time * &second.y) + (&first.y * &second.time)) / &determinant;
    let origin_y = ((&first.x * &second.constant) - (&first.constant * &second.x)) / &determinant;
    let velocity_y = ((-&first.x * &second.time) + (&first.time * &second.x)) / determinant;
    let (origin_x, velocity_x, origin_y, velocity_y) =
        (origin_x?, velocity_x?, origin_y?, velocity_y?);
    if circles.is_empty() {
        let third = &lines[2];
        let coefficient = &third.x * &velocity_x + &third.y * &velocity_y + &third.time;
        let numerator = &third.constant - &third.x * &origin_x - &third.y * &origin_y;
        let time = match real_sign(&coefficient, policy) {
            Some(RealSign::Positive | RealSign::Negative) => (numerator / coefficient)?,
            Some(RealSign::Zero) => match real_sign(&numerator, policy) {
                Some(RealSign::Positive | RealSign::Negative) => return Ok(Ok(Vec::new())),
                Some(RealSign::Zero) => {
                    return Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents));
                }
                None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
            },
            None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
        };
        return Ok(match compare_reals(&time, current_time, policy) {
            Some(Ordering::Greater) => Ok(require_slots(storage::singleton((
                time.clone(),
                Point2::try_new(
                    &origin_x + &velocity_x * &time,
                    &origin_y + &velocity_y * time,
                )?,
            )))?),
            Some(Ordering::Equal | Ordering::Less) => Ok(Vec::new()),
            None => Err(StraightSkeletonBlocker2::UncertainEventOrdering),
        });
    }
    let (circle_center, circle_radius) = circles[0];
    let offset_x = &origin_x - circle_center.x();
    let offset_y = &origin_y - circle_center.y();
    let quadratic = &velocity_x * &velocity_x + &velocity_y * &velocity_y - Real::one();
    let linear = Real::from(2_i8)
        * (&offset_x * &velocity_x + &offset_y * &velocity_y + circle_radius * &orientation);
    let constant = &offset_x * &offset_x + &offset_y * &offset_y - circle_radius * circle_radius;
    let candidates = match quadratic_real_roots(&quadratic, &linear, &constant, policy)? {
        Ok(candidates) => candidates,
        Err(blocker) => return Ok(Err(blocker)),
    };
    let mut future = Vec::new();
    for time in candidates {
        match compare_reals(&time, current_time, policy) {
            Some(Ordering::Greater) => require_slots(storage::push(&mut future, time))?,
            Some(Ordering::Equal | Ordering::Less) => {}
            None => return Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering)),
        }
    }
    for index in 1..future.len() {
        let mut cursor = index;
        while cursor > 0 {
            match compare_reals(&future[cursor], &future[cursor - 1], policy) {
                Some(Ordering::Less) => future.swap(cursor, cursor - 1),
                Some(Ordering::Equal | Ordering::Greater) => break,
                None => return Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering)),
            }
            cursor -= 1;
        }
    }
    future.dedup();
    let mut events = require_slots(workspace(future.len()))?;
    for time in future {
        let point = Point2::try_new(
            &origin_x + &velocity_x * &time,
            &origin_y + &velocity_y * &time,
        )?;
        events.push((time, point));
    }
    Ok(Ok(events))
}

/// Attach the common time to every isolated point in carrier order.
/// Reserve the complete row before moving either intersection into it.
fn contacts_at_time(points: Vec<Point2>, time: &Real) -> CurveResult<Vec<(Real, Point2)>> {
    let mut events = require_slots(workspace(points.len()))?;
    events.extend(points.into_iter().map(|point| (time.clone(), point)));
    Ok(events)
}

/// Subtract two oriented circle-cone equations. The common quadratic spatial and
/// temporal terms cancel, leaving one linear space-time constraint.
fn circle_difference_equation(
    first: (&Point2, &Real),
    second: (&Point2, &Real),
    orientation: &Real,
) -> LinearSpaceTimeEquation2 {
    let two = Real::from(2_i8);
    let first_constant = first.0.x() * first.0.x() + first.0.y() * first.0.y() - first.1 * first.1;
    let second_constant =
        second.0.x() * second.0.x() + second.0.y() * second.0.y() - second.1 * second.1;
    LinearSpaceTimeEquation2 {
        x: &two * (second.0.x() - first.0.x()),
        y: &two * (second.0.y() - first.0.y()),
        time: &two * orientation * (first.1 - second.1),
        constant: second_constant - first_constant,
    }
}

/// Solve a scalar quadratic, including linear and constant degeneracies. A double root
/// is returned once. An identically zero equation blocks as nonisolated. Undecided
/// coefficient or discriminant signs block the wavefront relation.
fn quadratic_real_roots(
    quadratic: &Real,
    linear: &Real,
    constant: &Real,
    policy: &CurveContext,
) -> CurveResult<Result<Vec<Real>, StraightSkeletonBlocker2>> {
    let exact_sign = |value: &Real| {
        if is_zero(value, policy) == Some(true) {
            Some(RealSign::Zero)
        } else {
            real_sign(value, policy)
        }
    };
    match exact_sign(quadratic) {
        Some(RealSign::Zero) => match exact_sign(linear) {
            Some(RealSign::Positive | RealSign::Negative) => Ok(Ok(require_slots(
                storage::singleton(((-constant) / linear)?),
            )?)),
            Some(RealSign::Zero) => match exact_sign(constant) {
                Some(RealSign::Positive | RealSign::Negative) => Ok(Ok(Vec::new())),
                Some(RealSign::Zero) => {
                    Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents))
                }
                None => Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
            },
            None => Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
        },
        Some(RealSign::Positive | RealSign::Negative) => {
            let four = Real::from(4_i8);
            let discriminant = linear * linear - &four * quadratic * constant;
            let discriminant_sign = exact_sign(&discriminant);
            match discriminant_sign {
                Some(RealSign::Negative) => Ok(Ok(Vec::new())),
                Some(RealSign::Zero) => Ok(Ok(require_slots(storage::singleton(
                    ((-linear) / (Real::from(2_i8) * quadratic))?,
                ))?)),
                Some(RealSign::Positive) => {
                    let root = discriminant.sqrt()?;
                    let denominator = Real::from(2_i8) * quadratic;
                    Ok(Ok(require_slots(storage::pair(
                        ((-linear - &root) / &denominator)?,
                        ((-linear + root) / denominator)?,
                    ))?))
                }
                None => Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
            }
        }
        None => Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
    }
}

/// Borrow the first original carrier of each family from a known mixed triple.
/// Their order matches the unit line and reference circle used during elimination.
fn line_circle_pair(
    supports: &[ShapePreservingSupport2],
) -> (&ShapePreservingSupport2, &ShapePreservingSupport2) {
    let line = supports
        .iter()
        .find(|s| matches!(s, ShapePreservingSupport2::Line { .. }))
        .expect("mixed triple has a line");
    let circle = supports
        .iter()
        .find(|s| matches!(s, ShapePreservingSupport2::Circle { .. }))
        .expect("mixed triple has a circle");
    (line, circle)
}

/// Remove the spatial coordinates from two equations with parallel spatial normals.
/// The pivot has nonzero spatial norm. The resulting pair is the origin and
/// velocity of a scalar residual whose zeros are exactly the compatible times.
fn parallel_time_constraint(
    pivot: &LinearSpaceTimeEquation2,
    other: &LinearSpaceTimeEquation2,
) -> (Real, Real) {
    let norm = &pivot.x * &pivot.x + &pivot.y * &pivot.y;
    let dot = &pivot.x * &other.x + &pivot.y * &other.y;
    (
        &dot * &pivot.constant - &norm * &other.constant,
        norm * &other.time - dot * &pivot.time,
    )
}

/// Intersect two constraints on time when every common future time would
/// carry a whole line or circle. Any pair that cannot meet in the open future
/// excludes a triple event. Form the remaining pair's constraint only if the
/// first two leave the common time undecided.
fn nonisolated_future_contacts(
    first: (Real, Real),
    second: (Real, Real),
    remaining_pair: impl FnOnce() -> (Real, Real),
    current_time: &Real,
    policy: &CurveContext,
) -> CurveResult<Result<Vec<(Real, Point2)>, StraightSkeletonBlocker2>> {
    use CollisionCoordinate::*;
    let a = solve_collision_coordinate(&first.0, &first.1, policy)?;
    let b = solve_collision_coordinate(&second.0, &second.1, policy)?;
    let common_time = match (&a, &b) {
        (Never, _) | (_, Never) => return Ok(Ok(Vec::new())),
        (Time(a), Time(b)) => match compare_reals(a, b, policy) {
            Some(Ordering::Equal) => Ok(a),
            Some(_) => return Ok(Ok(Vec::new())),
            None => Err(StraightSkeletonBlocker2::UncertainEventOrdering),
        },
        (Time(t), Coincident) | (Coincident, Time(t)) => Ok(t),
        (Coincident, Coincident) => {
            return Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents));
        }
        _ => Err(StraightSkeletonBlocker2::UncertainWavefrontRelation),
    };
    let blocker = match common_time {
        Ok(time) => match compare_reals(time, current_time, policy) {
            Some(Ordering::Greater) => {
                return Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents));
            }
            Some(_) => return Ok(Ok(Vec::new())),
            None => StraightSkeletonBlocker2::UncertainEventOrdering,
        },
        Err(blocker) => blocker,
    };
    let excludes_future = |constraint: &CollisionCoordinate| match constraint {
        Time(t) => matches!(
            compare_reals(t, current_time, policy),
            Some(Ordering::Less | Ordering::Equal)
        ),
        Never => true,
        Coincident | Uncertain => false,
    };
    if excludes_future(&a) || excludes_future(&b) {
        return Ok(Ok(Vec::new()));
    }
    let (origin, velocity) = remaining_pair();
    let remaining = solve_collision_coordinate(&origin, &velocity, policy)?;
    if excludes_future(&remaining) {
        return Ok(Ok(Vec::new()));
    }
    Ok(Err(blocker))
}

/// Resolve a vanishing spatial determinant for three lines, a line with two
/// circles, or three circles. A nonzero temporal residual fixes an entire
/// spatial line at one time. Intersect two original carriers on that section.
/// A redundant cone difference can leave a continuous family unresolved.
fn parallel_support_events(
    first: &LinearSpaceTimeEquation2,
    second: &LinearSpaceTimeEquation2,
    lines: &[LinearSpaceTimeEquation2],
    supports: &[ShapePreservingSupport2],
    orientation: RealSign,
    current_time: &Real,
    policy: &CurveContext,
) -> CurveResult<Result<Vec<(Real, Point2)>, StraightSkeletonBlocker2>> {
    let (constraint, pair) = match lines {
        [_, _, third] => {
            let constraint = parallel_time_constraint(first, second);
            let det = &first.x * &third.y - &first.y * &third.x;
            match real_sign(&det, policy) {
                Some(RealSign::Zero) => {
                    return nonisolated_future_contacts(
                        constraint,
                        parallel_time_constraint(first, third),
                        || parallel_time_constraint(second, third),
                        current_time,
                        policy,
                    );
                }
                Some(_) => (constraint, (&supports[0], &supports[2])),
                None => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
            }
        }
        [_] => (
            parallel_time_constraint(first, second),
            line_circle_pair(supports),
        ),
        [] => {
            // Each row compares circle zero with one other circle. Keep the pair
            // with distinct centers so its fixed-time intersection is well defined.
            let spatial_norm = |row: &LinearSpaceTimeEquation2| &row.x * &row.x + &row.y * &row.y;
            match real_sign(&spatial_norm(first), policy) {
                Some(RealSign::Positive) => (
                    parallel_time_constraint(first, second),
                    (&supports[0], &supports[1]),
                ),
                Some(RealSign::Zero) => match real_sign(&spatial_norm(second), policy) {
                    Some(RealSign::Positive) => (
                        parallel_time_constraint(second, first),
                        (&supports[0], &supports[2]),
                    ),
                    Some(RealSign::Zero) => {
                        return nonisolated_future_contacts(
                            (-&first.constant, first.time.clone()),
                            (-&second.constant, second.time.clone()),
                            || {
                                (
                                    &first.constant - &second.constant,
                                    &second.time - &first.time,
                                )
                            },
                            current_time,
                            policy,
                        );
                    }
                    _ => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
                },
                _ => return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation)),
            }
        }
        _ => unreachable!("two lines and one circle have a dedicated parallel solver"),
    };
    let time = match solve_collision_coordinate(&constraint.0, &constraint.1, policy)? {
        CollisionCoordinate::Time(time) => time,
        CollisionCoordinate::Never => return Ok(Ok(Vec::new())),
        CollisionCoordinate::Coincident => {
            return Ok(Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents));
        }
        CollisionCoordinate::Uncertain => {
            return Ok(Err(StraightSkeletonBlocker2::UncertainWavefrontRelation));
        }
    };
    match compare_reals(&time, current_time, policy) {
        Some(Ordering::Greater) => {}
        Some(_) => return Ok(Ok(Vec::new())),
        None => return Ok(Err(StraightSkeletonBlocker2::UncertainEventOrdering)),
    }
    match support_pair_points_at_time(pair.0, pair.1, orientation, &time, policy)? {
        Ok(points) => Ok(Ok(contacts_at_time(points, &time)?)),
        Err(blocker) => Ok(Err(blocker)),
    }
}
