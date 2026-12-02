//! Exact containment of control hulls and interval boxes around a binary64 display chord.

use super::{CurveContext, CurveError, CurveResult, Real};
use crate::Aabb2;
use std::cmp::Ordering;

/// Recovers the exact binary value of a finite display coordinate or tolerance.
pub(super) fn real(value: f64) -> CurveResult<Real> {
    Real::try_from(value).map_err(|_| CurveError::NonFiniteProjectionPoint)
}

/// Requires a decided non-strict upper bound under the supplied policy.
pub(super) fn leq(first: &Real, second: &Real, policy: &CurveContext) -> bool {
    matches!(
        crate::classify::compare_reals(first, second, policy),
        Some(Ordering::Less | Ordering::Equal)
    )
}

/// Cartesian vertices of a certified axis-aligned range in x-major order.
pub(super) fn corners(bounds: &Aabb2) -> [(&Real, &Real); 4] {
    let (lo, hi) = (bounds.min(), bounds.max());
    [
        (lo.x(), lo.y()),
        (lo.x(), hi.y()),
        (hi.x(), lo.y()),
        (hi.x(), hi.y()),
    ]
}

/// Tests every vertex against the closed error capsule around the emitted
/// binary64 segment. Convexity then includes the entire input hull. The end
/// caps handle overshoot and zero-length chords. An unresolved comparison
/// withholds acceptance so callers can subdivide.
pub(super) fn contains_hull<'a>(
    vertices: impl IntoIterator<Item = (&'a Real, &'a Real)>,
    start: [f64; 2],
    end: [f64; 2],
    radius: &Real,
    policy: &CurveContext,
) -> CurveResult<bool> {
    let [ax, ay] = [real(start[0])?, real(start[1])?];
    let [bx, by] = [real(end[0])?, real(end[1])?];
    let dx = &bx - &ax;
    let dy = &by - &ay;
    let length_squared = &dx * &dx + &dy * &dy;
    let squared_error = radius * radius;
    // Return the numerator and positive denominator of the squared distance.
    let distance = |x: &Real, y: &Real| -> Option<(Real, Real)> {
        let vx = x - &ax;
        let vy = y - &ay;
        let dot = &vx * &dx + &vy * &dy;
        if length_squared.definitely_zero() || leq(&dot, &Real::zero(), policy) {
            return Some((&vx * &vx + &vy * &vy, Real::one()));
        }
        if leq(&length_squared, &dot, policy) {
            let ex = x - &bx;
            let ey = y - &by;
            return Some((&ex * &ex + &ey * &ey, Real::one()));
        }
        // An undecided cap comparison cannot establish an interior projection.
        if crate::classify::compare_reals(&dot, &Real::zero(), policy) != Some(Ordering::Greater)
            || crate::classify::compare_reals(&dot, &length_squared, policy) != Some(Ordering::Less)
        {
            return None;
        }
        let cross = &vx * &dy - &vy * &dx;
        Some((&cross * &cross, length_squared.clone()))
    };
    Ok(vertices.into_iter().all(|(x, y)| {
        // Enclose symbolic or wide rational coordinates before constructing squared
        // expressions over them. Distance to a fixed closed set is 1-Lipschitz.
        let costly = |v: &Real| {
            v.exact_rational_ref().is_none_or(|r| {
                let (_, numerator, denominator) = r.ratio_parts();
                numerator.bits().max(denominator.bits()) > 128
            })
        };
        if costly(x) || costly(y) {
            let filtered = (|| {
                let [xl, xh] = crate::bezier_region::certified_f64_enclosure(x)?;
                let [yl, yh] = crate::bezier_region::certified_f64_enclosure(y)?;
                let (xl, yl) = (real(xl).ok()?, real(yl).ok()?);
                let width = (real(xh).ok()? - &xl) + (real(yh).ok()? - &yl);
                let (n, d) = distance(&xl, &yl)?;
                // L1 box diameter bounds the displacement from its lower corner.
                let inner = radius - &width;
                if leq(&width, radius, policy) && leq(&n, &(&inner * &inner * &d), policy) {
                    return Some(true);
                }
                let outer = radius + &width;
                (crate::classify::compare_reals(&n, &(&outer * &outer * d), policy)
                    == Some(Ordering::Greater))
                .then_some(false)
            })();
            if let Some(inside) = filtered {
                return inside;
            }
        }
        distance(x, y).is_some_and(|(n, d)| leq(&n, &(&squared_error * d), policy))
    }))
}

/// Independent distances to a horizontal chord with algebraic control coordinates.
#[cfg(test)]
mod tests {
    use super::*;

    /// Covers interior strip, both round end caps and collapse to a single vertex.
    /// The point at height one exercises equality when its horizontal coordinate is irrational.
    #[test]
    fn algebraic_capsule_boundaries_keep_exact_equality() {
        let root = Real::from(2).sqrt().unwrap();
        let x = (&root / Real::from(2)).unwrap();
        let one = Real::one();
        let zero = Real::zero();
        let inside = |x: &Real, y: &Real, end| {
            contains_hull([(x, y)], [0.0, 0.0], end, &one, &CurveContext::STRICT).unwrap()
        };
        assert!(inside(&x, &one, [1.0, 0.0]));
        assert!(!inside(&x, &root, [1.0, 0.0]));
        // Each endpoint displacement (±1/√2, 1/√2) has squared length one.
        assert!(inside(&(-x.clone()), &x, [1.0, 0.0]));
        assert!(inside(&(&one + &x), &x, [1.0, 0.0]));
        assert!(inside(&x, &x, [0.0, 0.0]));
        assert!(!inside(&root, &zero, [0.0, 0.0]));
    }
}
