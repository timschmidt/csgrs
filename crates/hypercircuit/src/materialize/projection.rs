//! Shared binary64 projection for curved copper and cubic board profiles.
//!
//! Round each input to nearest with even ties. The −4096 refinement floor
//! limits scalar refinement, without bounding total work or storage.
//! De Casteljau midpoints use binary64. Each leaf uses the closed segment
//! between its computed endpoints for the control-distance test. The test
//! cannot account for earlier rounding, stroke construction or CAM encoding.

use std::cmp::Ordering;
use std::fmt::Display;

use hyperlattice::Point2;
use hyperlimit::{PredicateOutcome, PredicatePolicy};
use hyperreal::Real;

use super::GeometryMaterializationError as Error;

/// Label an allocation error only on failure, retaining its typed cause.
fn storage(field: impl Display, source: csgrs::errors::ValidationError) -> Error {
    Error::ProjectionStorage {
        field: field.to_string(),
        source,
    }
}

/// Reserve the exact number of projected rows before converting the first.
pub(super) fn table<T>(count: usize, field: impl Display) -> Result<Vec<T>, Error> {
    super::profile_table(count).map_err(|error| storage(field, error))
}

/// Make room for a whole segment or a subdivision step before writing
/// any of it. Allow amortized growth of unknown-length paths. On refusal
/// retain the requested total length, including previously accepted rows.
pub(super) fn grow<T>(
    rows: &mut Vec<T>,
    additional: usize,
    field: impl Display,
) -> Result<(), Error> {
    use csgrs::errors::ValidationError;
    let Some(elements) = rows
        .len()
        .checked_add(additional)
        .filter(|&n| std::alloc::Layout::array::<T>(n).is_ok())
    else {
        return Err(storage(field, ValidationError::CapacityOverflow));
    };
    rows.try_reserve(additional)
        .map_err(|_| storage(field, ValidationError::AllocationFailed { elements }))
}

/// Round a source scalar independently of any cached display approximation.
/// Materialize the field path only on error.
pub(super) fn scalar(value: &Real, field: impl Display) -> Result<f64, Error> {
    value
        .to_f64_rounded(-4096)
        .map_err(|source| Error::Projection {
            field: field.to_string(),
            source,
        })
}

/// Check both coordinates in x then y order, preserving the first failure.
pub(super) fn point(value: &Point2, field: impl Display) -> Result<[f64; 2], Error> {
    Ok([
        scalar(&value.x, format_args!("{field}.x"))?,
        scalar(&value.y, format_args!("{field}.y"))?,
    ])
}

/// Four successive controls of one rounded subcurve, including its endpoints.
type Cubic = [[f64; 2]; 4];

/// Subdivide left first until both interior controls lie within the
/// requested positive finite distance of the closed chord. The start is
/// already present in the caller's path. Restore the native endpoint at
/// the final join. Refuse stalled subdivision or unavailable storage
/// without publishing a prefix. No depth or total work cap is imposed.
pub(crate) fn project_cubic_bezier(
    bezier: &hyperpath::CubicBezier,
    chord_error: f64,
    source: &str,
) -> Result<Vec<Point2>, Error> {
    if !chord_error.is_finite() || chord_error <= 0.0 {
        return Err(Error::RouteOutline(format!(
            "{source} cubic Bezier projection requires a finite positive chord error"
        )));
    }
    let controls = [
        point(bezier.start(), format_args!("{source}.start"))?,
        point(bezier.control0(), format_args!("{source}.control0"))?,
        point(bezier.control1(), format_args!("{source}.control1"))?,
        point(bezier.end(), format_args!("{source}.end"))?,
    ];
    let midpoint = |left: [f64; 2], right: [f64; 2]| {
        [
            left[0] * 0.5 + right[0] * 0.5,
            left[1] * 0.5 + right[1] * 0.5,
        ]
    };
    let mut output = Vec::new();
    let mut pending = Vec::new();
    grow(&mut pending, 1, format_args!("{source} cubic subdivision"))?;
    pending.push(controls);

    while let Some(segment @ [start, control0, control1, end]) = pending.pop() {
        if within_chord_error(segment, chord_error, source)? {
            grow(&mut output, 1, format_args!("{source} cubic endpoints"))?;
            output.push(if pending.is_empty() {
                bezier.end().clone()
            } else {
                super::finite_profile_point(end)?
            });
            continue;
        }

        let a = midpoint(start, control0);
        let b = midpoint(control0, control1);
        let c = midpoint(control1, end);
        let d = midpoint(a, b);
        let e = midpoint(b, c);
        let middle = midpoint(d, e);
        let left = [start, a, d, middle];
        let right = [middle, e, c, end];
        if left == segment || right == segment {
            return Err(Error::RouteOutline(format!(
                "{source} cubic Bezier projection stagnated before meeting its chord error"
            )));
        }
        grow(&mut pending, 2, format_args!("{source} cubic subdivision"))?;
        pending.push(right);
        pending.push(left);
    }
    Ok(output)
}

/// Decide the closed-chord test when rounding cannot change either
/// projection sign or the distance comparison. Decline near ties and
/// extreme scales so the strict predicate can use the original dyadics.
///
/// Nonzero inputs in [2⁻¹⁰⁰, 2¹⁰⁰] in magnitude lie on the 2⁻¹⁵² grid.
/// Through degree four, nonzero results are at least 2⁻⁶⁰⁸ and below
/// 2⁴²⁰ in magnitude. Even the error bounds stay normal. Each rounded
/// operation thus contributes at most u = EPSILON / 2 relative error.
/// With s the largest rounded difference or tolerance, exact differences
/// are bounded by 2s. Each term in a dot or cross product has at most
/// four rounding factors (two differences, product and sum). Expanding
/// the squared cross minus the scaled threshold gives six terms of
/// magnitude at most 16s⁴ with at most ten factors each, including the
/// subtraction. Their combined error is below 6 × 16 × 11u s⁴.
/// The quadratic comparisons have at most three terms of size 4s² and
/// five factors each. Both guards include slack for rounding the guard.
fn filtered_distance(
    [ax, ay]: [f64; 2],
    [bx, by]: [f64; 2],
    [px, py]: [f64; 2],
    tolerance: f64,
) -> Option<bool> {
    let limit = (1_u128 << 100) as f64;
    for value in [ax, ay, bx, by, px, py, tolerance] {
        if value != 0.0 && !(1.0 / limit..=limit).contains(&value.abs()) {
            return None;
        }
    }
    let (dx, dy) = (bx - ax, by - ay);
    let (x, y) = (px - ax, py - ay);
    let (ex, ey) = (px - bx, py - by);
    let scale = dx
        .abs()
        .max(dy.abs())
        .max(x.abs())
        .max(y.abs())
        .max(ex.abs())
        .max(ey.abs())
        .max(tolerance);
    let square = scale * scale;
    let guard = 128.0 * f64::EPSILON * square;
    let threshold = tolerance * tolerance;

    // Products cannot underflow here. Two nonpositive terms certify an
    // endpoint even for a perpendicular projection or collapsed chord.
    let at_cap = |a: f64, b: f64| {
        if a <= 0.0 && b <= 0.0 {
            Some(true)
        } else {
            let dot = a + b;
            (dot.abs() > guard).then_some(dot < 0.0)
        }
    };
    let cap_distance = |a: f64, b: f64| {
        let delta = a * a + b * b - threshold;
        (delta.abs() > guard).then_some(delta < 0.0)
    };
    if at_cap(x * dx, y * dy)? {
        return cap_distance(x, y);
    }
    if at_cap(-ex * dx, -ey * dy)? {
        return cap_distance(ex, ey);
    }
    let cross = x * dy - y * dx;
    let delta = cross * cross - threshold * (dx * dx + dy * dy);
    (delta.abs() > 1024.0 * f64::EPSILON * square * square).then_some(delta < 0.0)
}

/// Require both controls to pass. Replay an inconclusive filter from the
/// original rounded controls, including a zero-length chord and equality.
fn within_chord_error(
    segment @ [start, first, second, end]: Cubic,
    tolerance: f64,
    source: &str,
) -> Result<bool, Error> {
    for control in [first, second] {
        match filtered_distance(start, end, control, tolerance) {
            Some(true) => {}
            Some(false) => return Ok(false),
            None => return strict_chord_test(segment, tolerance, source),
        }
    }
    Ok(true)
}

/// Lift the computed binary64 inputs exactly before squaring the tolerance.
/// Preserve any uncertainty from the closed-segment predicate.
fn strict_chord_test(
    [start, first, second, end]: Cubic,
    tolerance: f64,
    source: &str,
) -> Result<bool, Error> {
    let tolerance = Real::try_from(tolerance).map_err(|_| Error::Arithmetic)?;
    let squared = &tolerance * &tolerance;
    let start = super::finite_profile_point(start)?;
    let end = super::finite_profile_point(end)?;
    for control in [first, second] {
        let control = super::finite_profile_point(control)?;
        match hyperlimit::compare_point_segment2_distance_squared(
            &control,
            &start,
            &end,
            &squared,
            PredicatePolicy::STRICT,
        ) {
            PredicateOutcome::Decided {
                value: Ordering::Greater,
                ..
            } => return Ok(false),
            PredicateOutcome::Decided { .. } => {}
            PredicateOutcome::Unknown { needed, stage } => {
                return Err(Error::UndecidedFlatness {
                    field: source.into(),
                    needed,
                    stage,
                });
            }
        }
    }
    Ok(true)
}

/// Compare the filter with exact geometry and exercise rounding boundaries.
#[cfg(test)]
mod tests {
    use super::*;

    /// Check both endpoint disks and the interior strip against known
    /// distances. A tie passes and the next smaller tolerance fails.
    #[test]
    fn closed_chord_includes_equality() {
        for p in [[-1.0, 0.0], [1.0, 1.0], [3.0, 0.0]] {
            let cubic = [[0.0; 2], p, p, [2.0, 0.0]];
            for t in [1.0_f64.next_down(), 1.0, 1.0_f64.next_up()] {
                assert_eq!(filtered_distance(cubic[0], cubic[3], p, t), None);
                assert_eq!(within_chord_error(cubic, t, "edge").unwrap(), t >= 1.0);
            }
        }
    }

    /// Exercise reversed, collapsed, axis-aligned and oblique segments
    /// at the filter limits. Compare every decision to the strict predicate.
    #[test]
    fn filtered_distance_matches_strict_comparisons() {
        let mut accepted = 0;
        let mut rejected = 0;
        for power in [-100, -25, 0, 25, 97] {
            let s = 2.0_f64.powi(power);
            for end in [[0.0, 0.0], [4.0 * s, 0.0], [-3.0 * s, 4.0 * s]] {
                for x in -5..=5 {
                    for y in [-2, 0, 1, 4] {
                        let p = [f64::from(x) * s, f64::from(y) * s];
                        for (a, b) in [([0.0; 2], end), (end, [0.0; 2])] {
                            if let Some(result) = filtered_distance(a, b, p, s) {
                                accepted += usize::from(result);
                                rejected += usize::from(!result);
                                assert_eq!(
                                    result,
                                    strict_chord_test([a, p, p, b], s, "check").unwrap()
                                );
                            }
                        }
                    }
                }
            }
        }
        assert!(accepted > 0 && rejected > 0);
    }

    /// A cached approximation cannot bypass cancellation. Retry the same
    /// value after clearing the flag and recover the correctly rounded bits.
    #[test]
    fn cancelled_control_is_retryable() {
        use std::sync::{
            Arc,
            atomic::{AtomicBool, Ordering},
        };
        let stop = Arc::new(AtomicBool::new(false));
        let mut x = Real::pi();
        x.abort(stop.clone());
        let _ = x.to_f64_lossy();
        stop.store(true, Ordering::Relaxed);
        assert_eq!(
            scalar(&x, "bend.control0.x"),
            Err(Error::Projection {
                field: "bend.control0.x".into(),
                source: hyperreal::Problem::Exhausted,
            })
        );
        stop.store(false, Ordering::Relaxed);
        assert_eq!(scalar(&x, "bend.control0.x").unwrap(), std::f64::consts::PI);
    }
}
