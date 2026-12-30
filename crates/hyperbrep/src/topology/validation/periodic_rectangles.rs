//! Exact period reduction of rectangle evidence, without changing source charts.
use crate::topology::*;
use std::cmp::Ordering;

/// Fit positive chart rectangles and their sorted longitude cuts in
/// one turn. The caller supplies every endpoint and checks coverage.
/// A common lift of at most one turn passes through unchanged, even
/// with a gap or overlap. Otherwise split at multiples of τ, rejecting
/// invalid extents during rebasing, and rebuild just the longitude cuts.
/// Discard both tables on error. Rebuilding the cuts can fail after the
/// rectangles have changed and can take quadratic comparisons.
pub(super) fn fit_longitudes(
    cuts: &mut Vec<Real>,
    rectangles: &mut Vec<[Real; 4]>,
) -> Result<bool, BuildError> {
    if let (Some(first), Some(last)) = (cuts.first(), cuts.last())
        && decided_model_order(compare_reals(
            &(last - first),
            &Real::tau(),
            crate::STRICT_PREDICATES,
        ))? == Ordering::Greater
    {
        let Some(rebased) = rebase(rectangles, SurfaceIsoAxis::U)? else {
            return Ok(false);
        };
        *rectangles = rebased;
        cuts.clear();
        for [u0, u1, _, _] in rectangles {
            insert_sorted_real(cuts, u0)?;
            insert_sorted_real(cuts, u1)?;
        }
    }
    Ok(true)
}

/// Split each positive rectangle at the canonical seam of the chosen axis.
/// Each periodic span must be at most one turn. At most two output rectangles
/// represent each input. Their interiors are disjoint within that input.
/// Different inputs remain distinct for the caller's multiplicity check.
/// Invalid extents give `None`. Unresolved ordering, floor and storage errors propagate.
pub(super) fn rebase(
    rectangles: &[[Real; 4]],
    axis: SurfaceIsoAxis,
) -> Result<Option<Vec<[Real; 4]>>, BuildError> {
    let order =
        |a: &Real, b: &Real| decided_model_order(compare_reals(a, b, crate::STRICT_PREDICATES));
    let tau = Real::tau();
    let capacity = rectangles
        .len()
        .checked_mul(2)
        .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
    let mut result = crate::reservation::reserved_geometry_buffer(capacity)?;
    for [u0, u1, v0, v1] in rectangles {
        let (start, end, low, high) = match axis {
            SurfaceIsoAxis::U => (u0, u1, v0, v1),
            SurfaceIsoAxis::V => (v0, v1, u0, u1),
        };
        let mut emit = |a, b| {
            result.push(match axis {
                SurfaceIsoAxis::U => [a, b, low.clone(), high.clone()],
                SurfaceIsoAxis::V => [low.clone(), high.clone(), a, b],
            })
        };
        let width = end - start;
        if order(&width, &Real::zero())? != Ordering::Greater
            || order(&width, &tau)? == Ordering::Greater
            || order(low, high)? != Ordering::Less
        {
            return Ok(None);
        }
        let turns = (start / &tau)
            .map_err(GeometryError::Numeric)?
            .floor_certified()
            .map_err(GeometryError::Numeric)?;
        let first = start - Real::new(hyperreal::Rational::from_bigint(turns)) * &tau;
        let last = &first + width;
        if order(&last, &tau)? == Ordering::Greater {
            emit(first, tau.clone());
            emit(Real::zero(), last - &tau);
        } else {
            emit(first, last);
        }
    }
    Ok(Some(result))
}

/// Period, multiplicity and seam-splitting regressions.
#[cfg(test)]
mod tests {
    use super::*;
    /// Require a decided exact match for a rebased coordinate.
    fn equal(a: &Real, b: &Real) {
        assert!(real_values_equal(a, b).unwrap());
    }
    /// A gap survives a common lift. Two identical half turns in
    /// different lifts still cover only half the wall after normalization.
    /// A refused split buffer leaves the independent lifts available.
    #[test]
    fn fitting_longitudes_keeps_duplicate_half_turns() {
        let half = [Real::zero(), Real::pi(), Real::zero(), Real::one()];
        let mut rectangles = vec![half.clone()];
        let mut cuts = vec![Real::zero(), Real::pi()];
        assert!(fit_longitudes(&mut cuts, &mut rectangles).unwrap());
        assert_eq!(cuts, [Real::zero(), Real::pi()]);
        assert_eq!(rectangles, std::slice::from_ref(&half));
        let end = Real::tau() + Real::pi();
        cuts.extend([Real::tau(), end.clone()]);
        rectangles.push([Real::tau(), end, Real::zero(), Real::one()]);
        let originals = (cuts.clone(), rectangles.clone());
        let denied = crate::reservation::with_refused_reservation::<[Real; 4], _>(0, || {
            fit_longitudes(&mut cuts, &mut rectangles)
        });
        assert_eq!(
            denied,
            Err(BuildError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        );
        assert_eq!(cuts, originals.0);
        assert_eq!(rectangles, originals.1);
        assert!(fit_longitudes(&mut cuts, &mut rectangles).unwrap());
        assert_eq!(cuts, [Real::zero(), Real::pi()]);
        assert_eq!(rectangles, [half.clone(), half]);
    }

    /// Check two copies crossing the seam up to a million turns from zero.
    #[test]
    fn rebasing_preserves_width_height_and_multiplicity_across_arbitrary_turns() {
        let quarter = (Real::pi() / Real::from(2)).unwrap();
        for turns in [-1_000_000, -2, 0, 3, 1_000_000] {
            let start = Real::from(turns) * Real::tau() - &quarter;
            let input = [
                start.clone(),
                &start + Real::pi(),
                Real::from(3),
                Real::from(7),
            ];
            let result = rebase(&[input.clone(), input], SurfaceIsoAxis::U)
                .unwrap()
                .unwrap();
            assert_eq!(result.len(), 4, "coincident copies remain distinct");
            for pair in result.chunks(2) {
                equal(&pair[0][0], &(Real::from(3) * &quarter));
                equal(&pair[0][1], &Real::tau());
                equal(&pair[1][0], &Real::zero());
                equal(&pair[1][1], &quarter);
                equal(
                    &((&pair[0][1] - &pair[0][0]) + (&pair[1][1] - &pair[1][0])),
                    &Real::pi(),
                );
                for rectangle in pair {
                    equal(&rectangle[2], &Real::from(3));
                    equal(&rectangle[3], &Real::from(7));
                }
            }
        }
    }
    /// Distinguish a full turn from a tiny gap, excess and repeated covers.
    #[test]
    fn gaps_are_preserved_and_more_than_one_turn_cannot_be_collapsed() {
        let tiny = (Real::one() / Real::from(1_000_000_000_000i64)).unwrap();
        let start = Real::tau() * Real::from(3);
        let rectangle = |width| [start.clone(), &start + width, Real::zero(), Real::one()];
        let short = rebase(&[rectangle(Real::tau() - &tiny)], SurfaceIsoAxis::U)
            .unwrap()
            .unwrap();
        assert_eq!(short.len(), 1);
        equal(&(&short[0][1] - &short[0][0]), &(Real::tau() - &tiny));
        for width in [
            Real::zero(),
            -&tiny,
            Real::tau() + &tiny,
            Real::tau() * Real::from(2),
        ] {
            assert!(
                rebase(&[rectangle(width)], SurfaceIsoAxis::U)
                    .unwrap()
                    .is_none()
            );
        }
        let full = rebase(&[rectangle(Real::tau())], SurfaceIsoAxis::U)
            .unwrap()
            .unwrap();
        assert_eq!(full.len(), 1);
        equal(&full[0][0], &Real::zero());
        equal(&full[0][1], &Real::tau());
    }

    /// A rectangle crossing both seams yields four separate cells.
    /// Duplicating it must double their multiplicities, preserving the gap elsewhere.
    #[test]
    fn both_periods_preserve_seam_crossings() {
        let q = (Real::pi() / Real::from(2)).unwrap();
        let r = [-&q, q.clone(), Real::tau() - &q, Real::tau() + &q];
        let columns = rebase(&[r.clone(), r], SurfaceIsoAxis::U).unwrap().unwrap();
        let pieces = rebase(&columns, SurfaceIsoAxis::V).unwrap().unwrap();
        assert_eq!(pieces.len(), 8);
        let high = Real::tau() - &q;
        let intervals = [(Real::zero(), q), (high, Real::tau())];
        for (u0, u1) in &intervals {
            for (v0, v1) in &intervals {
                let expected = [u0.clone(), u1.clone(), v0.clone(), v1.clone()];
                assert_eq!(pieces.iter().filter(|piece| **piece == expected).count(), 2);
            }
        }
        let repeated = [
            Real::zero(),
            Real::one(),
            Real::zero(),
            Real::tau() * Real::from(2),
        ];
        assert!(rebase(&[repeated], SurfaceIsoAxis::V).unwrap().is_none());
    }
}
