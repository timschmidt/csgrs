//! Sufficient width proofs for a single convex native material boundary.
//!
//! A failed certificate leaves the caller's opening and uncertainty paths
//! available. Finite report rings play no part in these decisions.

use crate::Scalar;
use crate::geometry::Polygon;
use crate::scalar::compare;
use hypercurve::{Point2, Segment2};
use std::cmp::Ordering;

/// Prove that the minimum distance between parallel supporting lines meets
/// the positive threshold. Decline for holes, disconnected material, other
/// carriers, failed source queries and undecided or exhausted predicates.
pub(super) fn convex_polygon_width_at_least(polygon: &Polygon<f64>, minimum: &Scalar) -> bool {
    crate::operations::evaluate("convex-width", None, || {
        let region = polygon.try_exact_region()?;
        let Ok(Some(native)) = region.native_contours_fast_path() else {
            return Ok(false);
        };
        let [contour] = native.material_contours() else {
            return Ok(false);
        };
        if !native.hole_contours().is_empty() || !crate::scalar::gt(minimum, &Scalar::zero()) {
            return Ok(false);
        }
        Ok(certify_width(contour.segments(), minimum).unwrap_or(false))
    })
    .unwrap_or(false)
}

/// A closed material loop on one circle has width equal to its diameter.
/// Otherwise prove convexity before using a smooth curvature bound or the
/// inscribed polygon through span endpoints. Its support width is a lower
/// bound in every direction, including when an arc bulges beyond its chord.
fn certify_width(segments: &[Segment2], minimum: &Scalar) -> Option<bool> {
    let squared = minimum * minimum;
    if let Segment2::Arc(first) = segments.first()?
        && segments.iter().all(|edge| {
            matches!(edge, Segment2::Arc(arc)
            if arc.is_clockwise() == first.is_clockwise()
                && arc.center() == first.center()
                && arc.radius_squared_ref() == first.radius_squared_ref())
        })
    {
        return Some(compare(&(first.radius_squared_ref() * Scalar::from(4)), &squared)?.is_ge());
    }
    if segments.len() < 3 {
        return None;
    }
    let Traversal { ccw, smooth } = convex_traversal(segments)?;
    // Between opposite supports of a smooth convex loop the tangent
    // turns through pi with no jumps. An arc contributes r sin(theta)
    // d theta in the width direction, measured from the initial tangent.
    // Lines contribute nonnegative distances. Integrating from 0 to pi
    // gives a lower bound of twice the smallest arc radius.
    if smooth
        && segments.iter().all(|edge| match edge {
            Segment2::Line(_) => true,
            Segment2::Arc(arc) => {
                crate::scalar::ge(&(arc.radius_squared_ref() * Scalar::from(4)), &squared)
            }
        })
    {
        return Some(true);
    }
    calipers(segments, ccw, &squared)
}

/// Directed unnormalized XY tangent. A positive scale preserves angular order.
pub(super) type Tangent = (Scalar, Scalar);

/// Start and end tangents in traversal order. The radial vector rotates a
/// quarter turn toward the direction of motion on a circular span.
pub(super) fn tangents(edge: &Segment2) -> (Tangent, Tangent) {
    match edge {
        Segment2::Line(line) => {
            let direction = line.end().delta_from(line.start());
            (direction.clone(), direction)
        }
        Segment2::Arc(arc) => {
            let tangent = |point: &Point2| {
                let (x, y) = point.delta_from(arc.center());
                if arc.is_clockwise() { (y, -x) } else { (-y, x) }
            };
            (tangent(arc.start()), tangent(arc.end()))
        }
    }
}

/// Cut the direction circle at both horizontal rays. Assign opposite rays
/// to opposite halves so a semicircle changes half exactly once.
fn upper(direction: &Tangent) -> Option<bool> {
    let zero = Scalar::zero();
    match compare(&direction.1, &zero)? {
        Ordering::Greater => Some(true),
        Ordering::Less => Some(false),
        Ordering::Equal => match compare(&direction.0, &zero)? {
            Ordering::Greater => Some(true),
            Ordering::Less => Some(false),
            Ordering::Equal => None,
        },
    }
}

/// Properties established by walking one complete convex boundary.
struct Traversal {
    /// Positive turns place the bounded side on the left.
    ccw: bool,
    /// All adjoining spans have codirected tangents, including at closure.
    smooth: bool,
}

/// Require exactly one monotone revolution of the tangent, including the
/// closing join. Local turn signs alone also accept multiply wound stars.
/// An arc may span at most a half turn. At joins, allow straight continuation
/// but decline reversals. Track tangent continuity separately.
fn convex_traversal(edges: &[Segment2]) -> Option<Traversal> {
    let mut smooth = true;
    let mut direction = None;
    let mut crossings = 0;
    let mut previous = tangents(edges.last()?).1;
    let mut half = upper(&previous)?;
    for edge in edges {
        let (start, end) = tangents(edge);
        let arc = match edge {
            Segment2::Arc(arc) => Some(!arc.is_clockwise()),
            Segment2::Line(_) => None,
        };
        for (next, sweep) in
            std::iter::once((start, None)).chain(arc.map(|sense| (end, Some(sense))))
        {
            let cross = Scalar::diff_of_products(&previous.0, &next.1, &previous.1, &next.0);
            let turn = match compare(&cross, &Scalar::zero())? {
                Ordering::Greater => Some(true),
                Ordering::Less => Some(false),
                Ordering::Equal => {
                    let dot = Scalar::dot2_refs([&previous.0, &previous.1], [&next.0, &next.1]);
                    let required = if sweep.is_some() {
                        Ordering::Less
                    } else {
                        Ordering::Greater
                    };
                    if compare(&dot, &Scalar::zero())? != required {
                        return None;
                    }
                    sweep
                }
            };
            if let Some(ccw) = turn {
                if sweep.is_some_and(|sense| sense != ccw)
                    || direction.is_some_and(|sense| sense != ccw)
                {
                    return None;
                }
                smooth &= sweep.is_some();
                direction = Some(ccw);
            }
            let next_half = upper(&next)?;
            crossings += usize::from(next_half != half);
            if crossings > 2 {
                return None;
            }
            half = next_half;
            previous = next;
        }
    }
    direction
        .filter(|_| crossings == 2)
        .map(|ccw| Traversal { ccw, smooth })
}

/// For each chord of the inscribed convex polygon, advance the opposite
/// support while the oriented cross product increases. The first maximum
/// suffices on a parallel edge. Require a positive span and compare its
/// square against the squared limit times the squared chord length.
/// An early plateau can only underestimate the width and decline this proof.
fn calipers(edges: &[Segment2], ccw: bool, squared: &Scalar) -> Option<bool> {
    let mut opposite = 1;
    let mut advances = 0;
    for edge in edges {
        let a = edge.start();
        let (x, y) = edge.end().delta_from(a);
        let length_squared = Scalar::dot2_refs([&x, &y], [&x, &y]);
        let projection = |point: &Point2| {
            let (dx, dy) = point.delta_from(a);
            let cross = Scalar::diff_of_products(&x, &dy, &y, &dx);
            if ccw { cross } else { -cross }
        };
        let mut span = projection(edges[opposite].start());
        loop {
            let next = (opposite + 1) % edges.len();
            let value = projection(edges[next].start());
            if compare(&value, &span)?.is_le() {
                break;
            }
            advances += 1;
            if advances > 2 * edges.len() {
                return None;
            }
            opposite = next;
            span = value;
        }
        if compare(&span, &Scalar::zero())?.is_le()
            || compare(&(&span * &span), &(squared * length_squared))?.is_lt()
        {
            return Some(false);
        }
    }
    Some(true)
}
