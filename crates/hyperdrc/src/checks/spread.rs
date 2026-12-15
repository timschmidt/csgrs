//! Native point-set diameter for drill and via distribution checks.
//!
//! A farthest pair of distinct points lies on the convex hull. Build
//! the strictly convex counterclockwise hull by monotone chains and
//! visit its antipodal pairs with rotating calipers. Keep all comparisons
//! under STRICT. Only a consumer that emits a finding needs finite markers.

use crate::{PREDICATE_POLICY, PcbGeometryUncertainty, Scalar};
use hyperlimit::{Point2, Sign};
use std::cmp::Ordering;

/// Maximum Euclidean separation and the native pair realizing it.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct PointSpread {
    /// Zero for fewer than two distinct points.
    pub(super) distance: Scalar,
    /// First maximizing pair in hull index order, starting at the least
    /// XY point. Absent for empty, singleton and wholly coincident input.
    pub(super) endpoints: Option<[[Scalar; 2]; 2]>,
    /// Distinct extreme vertices after removing collinear interior points.
    pub(super) hull_points: usize,
    /// Edge visits plus advances of the opposite support. A segment
    /// needs just one distance evaluation and counts as one step.
    pub(super) caliper_steps: usize,
}

/// Compute a diameter from authored coordinates. A missing order, turn,
/// support comparison, distance or work receipt fails the whole query.
/// Sorting takes O(n log n) comparisons and O(n) storage. The two hull
/// walks and caliper sweep are linear in the number of points. These
/// counts do not bound scalar complexity or replace the solver budget.
pub(super) fn maximum_point_spread<'a>(
    points: impl IntoIterator<Item = &'a [Scalar; 2]>,
) -> Result<PointSpread, PcbGeometryUncertainty> {
    crate::operations::evaluate("point-spread", None, || {
        let vertices: Vec<_> = points
            .into_iter()
            .map(|[x, y]| Point2::new(x.clone(), y.clone()))
            .collect();
        let mut ordered: Vec<_> = vertices.iter().collect();
        super::measurements::try_sort_by(&mut ordered, compare_xy)
            .ok_or_else(|| unavailable("coordinate order"))?;
        let mut hull = Vec::with_capacity(ordered.len());
        for (i, &point) in ordered.iter().enumerate() {
            if i > 0
                && compare_xy(ordered[i - 1], point)
                    .ok_or_else(|| unavailable("point identity"))?
                    .is_eq()
            {
                continue;
            }
            hull.push(point);
        }
        if hull.len() > 2 {
            let mut lower = chain(hull.iter().copied())?;
            let mut upper = chain(hull.iter().rev().copied())?;
            lower.pop();
            upper.pop();
            lower.extend(upper);
            hull = lower;
        }
        hull_diameter(&hull)
    })
}

/// Name the missing certificate so callers can identify the failed stage.
fn unavailable(stage: &str) -> PcbGeometryUncertainty {
    crate::operations::failure(
        "point-spread",
        None,
        format!("{stage} unavailable under STRICT"),
    )
}

/// Lexicographic order with a Y predicate only for certified equal X values.
fn compare_xy(a: &Point2, b: &Point2) -> Option<Ordering> {
    match crate::scalar::compare(&a.x, &b.x)? {
        Ordering::Equal => crate::scalar::compare(&a.y, &b.y),
        order => Some(order),
    }
}

/// Build one hull chain from distinct ordered vertices. Pop only
/// certified right turns and intermediate collinear points.
fn chain<'a>(
    points: impl Iterator<Item = &'a Point2>,
) -> Result<Vec<&'a Point2>, PcbGeometryUncertainty> {
    let mut chain = Vec::new();
    for point in points {
        while chain.len() >= 2 {
            let end = chain.len() - 1;
            let turn = hyperlimit::orient2(chain[end - 1], chain[end], point, PREDICATE_POLICY)
                .value()
                .ok_or_else(|| unavailable("hull orientation"))?;
            if turn == Sign::Positive {
                break;
            }
            chain.pop();
        }
        chain.push(point);
    }
    Ok(chain)
}

/// Visit the opposite support of each directed hull edge in cyclic order.
/// The change in signed doubled area equals the cross product of the
/// edge with the next opposite edge. Zero exposes two opposite vertices.
/// Check both against both edge endpoints to preserve tied witnesses.
fn hull_diameter(hull: &[&Point2]) -> Result<PointSpread, PcbGeometryUncertainty> {
    let count = hull.len();
    let mut maximum = Scalar::zero();
    let mut pair = None;
    let mut steps = 0;
    let mut consider = |i: usize, j: usize| -> Result<(), PcbGeometryUncertainty> {
        let indices = [i.min(j), i.max(j)];
        let dx = &hull[i].x - &hull[j].x;
        let dy = &hull[i].y - &hull[j].y;
        let squared = Scalar::dot2_refs([&dx, &dy], [&dx, &dy]);
        let order = crate::scalar::compare(&squared, &maximum)
            .ok_or_else(|| unavailable("squared distance order"))?;
        if order.is_gt() || (order.is_eq() && pair.is_none_or(|best| indices < best)) {
            maximum = squared;
            pair = Some(indices);
        }
        Ok(())
    };
    if count == 2 {
        consider(0, 1)?;
        steps = 1;
    } else if count > 2 {
        let mut opposite = 1;
        for i in 0..count {
            let next = (i + 1) % count;
            let dx = &hull[next].x - &hull[i].x;
            let dy = &hull[next].y - &hull[i].y;
            loop {
                let following = (opposite + 1) % count;
                let x = &hull[following].x - &hull[opposite].x;
                let y = &hull[following].y - &hull[opposite].y;
                let change = Scalar::diff_of_products(&dx, &y, &dy, &x);
                steps += 1;
                match crate::scalar::sign(&change)
                    .ok_or_else(|| unavailable("antipodal support"))?
                {
                    Sign::Positive => {
                        opposite = following;
                        continue;
                    }
                    Sign::Zero => {
                        consider(i, following)?;
                        consider(next, following)?;
                    }
                    Sign::Negative => {}
                }
                consider(i, opposite)?;
                consider(next, opposite)?;
                break;
            }
        }
    }
    let distance = maximum
        .sqrt()
        .map_err(|error| crate::operations::failure("point-spread", None, error))?;
    Ok(PointSpread {
        distance,
        endpoints: pair.map(|indices| indices.map(|i| [hull[i].x.clone(), hull[i].y.clone()])),
        hull_points: count,
        caliper_steps: steps,
    })
}

/// Verify exact witnesses independently of the report projection.
#[cfg(test)]
mod tests {
    use super::maximum_point_spread;
    use crate::{Scalar, scalar::scalar};

    /// Lift each finite fixture coordinate at its exact binary value.
    fn points<const N: usize>(reports: [[f64; 2]; N]) -> [[Scalar; 2]; N] {
        reports.map(|xy| xy.map(crate::geometry::exact_real))
    }

    /// Empty and coincident inputs have diameter zero and no distinct pair.
    #[test]
    fn maximum_point_spread_handles_empty_single_and_duplicate_points() {
        let empty = maximum_point_spread([]).unwrap();
        assert_eq!(empty.distance, scalar("0"));
        assert_eq!(empty.hull_points, 0);
        assert!(empty.endpoints.is_none());
        let single = maximum_point_spread(&points([[1., 2.]])).unwrap();
        assert_eq!(single.distance, scalar("0"));
        assert_eq!(single.hull_points, 1);
        assert!(single.endpoints.is_none());
        let duplicates = maximum_point_spread(&points([[1., 2.], [1., 2.], [1., 2.]])).unwrap();
        assert_eq!(duplicates.hull_points, 1);
        assert_eq!(duplicates, single);
    }

    /// Both diagonals measure five. Preserve the first in hull order
    /// even if a caliper sees the other one first.
    #[test]
    fn maximum_point_spread_ignores_interior_points() {
        let spread =
            maximum_point_spread(&points([[0., 0.], [4., 0.], [4., 3.], [0., 3.], [2., 1.5]]))
                .unwrap();
        assert_eq!(spread.distance, scalar("5"));
        assert_eq!(spread.hull_points, 4);
        let endpoints = spread.endpoints.expect("rectangle needs a farthest pair");
        assert_eq!(endpoints, points([[0., 0.], [4., 3.]]));
        let endpoint_spread = maximum_point_spread(&endpoints).unwrap();
        assert_eq!(endpoint_spread.distance, spread.distance);
    }

    /// Only the extremes of an unordered collinear field survive.
    #[test]
    fn maximum_point_spread_handles_collinear_points() {
        let spread =
            maximum_point_spread(&points([[0., 0.], [1., 0.], [3., 0.], [2., 0.]])).unwrap();
        assert_eq!(spread.distance, scalar("3"));
        assert_eq!(spread.hull_points, 2);
        assert_eq!(spread.endpoints, Some(points([[0., 0.], [3., 0.]])));
    }

    /// Exhaust a small integer grid against independent all-pairs
    /// squared distances. Reversal and duplication preserve the first
    /// witness. The opposite vertex advances fewer than two circuits.
    #[test]
    fn calipers_cover_every_subset_of_a_three_by_three_grid() {
        let grid: Vec<_> = (0_i32..9).map(|i| [i % 3, i / 3]).collect();
        for mask in 0..512 {
            let field: Vec<_> = grid
                .iter()
                .enumerate()
                .filter_map(|(i, &xy)| (mask & (1 << i) != 0).then_some(xy))
                .collect();
            let mut max = 0;
            for [x, y] in &field {
                for [u, v] in &field {
                    max = max.max((x - u).pow(2) + (y - v).pow(2));
                }
            }
            let native: Vec<_> = field.iter().map(|xy| xy.map(Scalar::from)).collect();
            let spread = maximum_point_spread(&native).unwrap();
            assert_eq!(
                spread,
                maximum_point_spread(native.iter().rev().chain(&native)).unwrap()
            );
            assert_eq!(
                spread.distance,
                Scalar::from(max).sqrt().unwrap(),
                "mask {mask}"
            );
            assert!(spread.caliper_steps <= 3 * spread.hull_points);
            if let Some([a, b]) = spread.endpoints {
                assert!(max > 0);
                assert!(native.contains(&a) && native.contains(&b));
                let dx = &a[0] - &b[0];
                let dy = &a[1] - &b[1];
                assert_eq!(&dx * &dx + &dy * &dy, Scalar::from(max));
            } else {
                assert_eq!(max, 0);
            }
        }
    }

    /// A real-algebraic horizontal extent gives a rational diagonal.
    /// The endpoints remain native even after the source is dropped.
    #[test]
    fn radical_rectangle_preserves_its_diagonal() {
        let width = Scalar::from(3).sqrt().unwrap();
        let input = [
            [0.into(), 0.into()],
            [width.clone(), 0.into()],
            [width.clone(), 1.into()],
            [0.into(), 1.into()],
        ];
        let spread = maximum_point_spread(&input).unwrap();
        drop(input);
        assert_eq!(spread.distance, Scalar::from(2));
        assert_eq!(
            spread.endpoints,
            Some([[0.into(), 0.into()], [width, 1.into()]])
        );
    }

    /// A terminal equality on a parallel support or a tied longest
    /// edge is neither an advance nor a certified choice of witness.
    #[test]
    fn unknown_support_and_length_orders_are_distinct_failures() {
        let zero = crate::test_support::terminal_zero(Scalar::zero());
        let mut rectangle = points([[0., 0.], [2., 0.], [2., 2.], [0., 2.]]);
        rectangle[2][1] = Scalar::from(2) + &zero;
        assert!(
            maximum_point_spread(&rectangle)
                .unwrap_err()
                .detail
                .contains("antipodal support")
        );
        let mut triangle = points([[0., 0.], [2., 0.], [1., 3.]]);
        triangle[2][0] = Scalar::one() + zero;
        assert!(
            maximum_point_spread(&triangle)
                .unwrap_err()
                .detail
                .contains("squared distance order")
        );
    }
}
