//! Enclosures of a connected selected graph, proved without display samples.

use super::*;
use hypersolve::RealInterval;

/// Order two bounds under the caller's predicate policy. An undecided scalar
/// comparison blocks the projection with a predicate diagnostic.
fn compare(a: &Real, b: &Real, policy: &CurveContext) -> ExactCurveResult<Ordering> {
    crate::classify::compare_reals(a, b, policy)
        .ok_or_else(|| blocked(UncertaintyReason::Predicate))
}

impl PolynomialCurveBranch2 {
    /// Enclose the selected graph over the supplied abscissa interval, clipped
    /// to the topology domain. The anchor must lie strictly inside both the
    /// branch range and the interval, and the ordinate margin must be positive.
    ///
    /// Charge one refinement on entry. Refine the source anchor's ordinate
    /// enclosure through at most 512 requested steps. This search reports
    /// budget exhaustion if it cannot reach the requested width. Interval
    /// signs on the horizontal edges then certify a strip containing the
    /// connected graph. Edges clamped to the topology domain use its bounds.
    /// Return the mapped box and exact image anchor, or the anchor alone
    /// when subdivision must try a smaller interval.
    pub(crate) fn projection_enclosure(
        &self,
        first: [&Real; 2],
        anchor: &Real,
        margin: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<(Option<Aabb2>, CurvePoint2)> {
        hypersolve::work_budget::consume(hypersolve::work_budget::WorkKind::RootRefinement, 1)
            .map_err(|_| blocked(UncertaintyReason::BudgetExhausted))?;
        let parameter: CurveParameter2 = anchor.clone().into();
        if !decided(
            parameter
                .cmp_by_refinement(self.range.start(), policy)
                .map_err(invalid)?,
        )?
        .is_gt()
            || !decided(
                parameter
                    .cmp_by_refinement(self.range.end(), policy)
                    .map_err(invalid)?,
            )?
            .is_lt()
            || !compare(first[0], anchor, policy)?.is_lt()
            || !compare(anchor, first[1], policy)?.is_lt()
            || !compare(margin, &Real::zero(), policy)?.is_gt()
        {
            return Err(invalid(CurveError::InvalidCurveParameter));
        }
        let source_point = self.interior_point(&parameter, policy)?;
        let image_point = self.map_point(source_point.clone(), policy)?;
        let mut point_bounds = None;
        for steps in [0, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
            let query = crate::bezier_offset::algebraic_chord_endpoint_bounds_refined(
                &source_point,
                steps,
                policy,
            );
            let Some(bounds) = decided(crate::policy::optional_predicate(query))? else {
                continue;
            };
            if !compare(&(bounds.max().y() - bounds.min().y()), margin, policy)?.is_gt() {
                point_bounds = Some(bounds);
                break;
            }
        }
        let point = point_bounds.ok_or_else(|| blocked(UncertaintyReason::BudgetExhausted))?;
        let domain = self.topology().domain();
        let lower = if compare(first[0], &domain.first[0], policy)?.is_lt() {
            domain.first[0].clone()
        } else {
            first[0].clone()
        };
        let upper = if compare(first[1], &domain.first[1], policy)?.is_gt() {
            domain.first[1].clone()
        } else {
            first[1].clone()
        };
        let x = RealInterval { lower, upper };
        let anchor_x = RealInterval {
            lower: anchor.clone(),
            upper: anchor.clone(),
        };
        let equation = self.topology().graph_equation();
        // At most twice the ordinate degree can make an edge pass through
        // another root of the anchor fiber. The admitted finite fiber is not
        // identically zero. Try distinct positive margins inside the requested
        // band; no nearby roots are merged or removed.
        let degree = equation
            .coefficients
            .iter()
            .map(Vec::len)
            .max()
            .unwrap_or(0);
        let choices = degree
            .checked_mul(2)
            .and_then(|n| n.checked_add(1))
            .ok_or_else(|| blocked(UncertaintyReason::Unsupported))?;
        for index in (1..=choices).rev() {
            let width = (margin * Real::from(index as u128)
                / Real::from(
                    choices
                        .checked_add(1)
                        .ok_or_else(|| blocked(UncertaintyReason::Unsupported))?
                        as u128,
                ))
            .map_err(|error| invalid(error.into()))?;
            let mut bottom = point.min().y() - &width;
            let mut top = point.max().y() + &width;
            let lower_guard = compare(&bottom, &domain.second[0], policy)?.is_gt();
            let upper_guard = compare(&top, &domain.second[1], policy)?.is_lt();
            if !lower_guard {
                bottom = domain.second[0].clone();
            }
            if !upper_guard {
                top = domain.second[1].clone();
            }
            let edge_sign = |axis: &RealInterval, ordinate: &Real| {
                RealInterval::evaluate_bivariate_power_basis(
                    equation,
                    axis,
                    &RealInterval {
                        lower: ordinate.clone(),
                        upper: ordinate.clone(),
                    },
                )
                .and_then(|value| value.strict_nonzero_sign())
            };
            if (lower_guard && edge_sign(&anchor_x, &bottom).is_none())
                || (upper_guard && edge_sign(&anchor_x, &top).is_none())
            {
                continue;
            }
            if (lower_guard && edge_sign(&x, &bottom).is_none())
                || (upper_guard && edge_sign(&x, &top).is_none())
            {
                return Ok((None, image_point));
            }
            // The selected graph is continuous and contains the anchor. It
            // cannot leave this strip without meeting one of its horizontal
            // edges. Domain-clamped edges use the original topology bound.
            let bounds = Aabb2::new_unchecked(
                Point2::new(x.lower.clone(), bottom),
                Point2::new(x.upper.clone(), top),
            );
            return Ok((
                crate::error::optional_exact_proof(self.image_box(bounds))?,
                image_point,
            ));
        }
        Ok((None, image_point))
    }
}

/// A missing geometric enclosure permits subdivision. Resource failures must
/// cross this boundary with their original operation and curve family.
#[cfg(test)]
#[test]
fn projected_box_fallback_preserves_storage_and_work_refusals() {
    use crate::error::optional_exact_proof;
    for reason in [
        UncertaintyReason::StorageUnavailable,
        UncertaintyReason::BudgetExhausted,
    ] {
        let error = blocked(reason);
        assert_eq!(
            optional_exact_proof::<Aabb2>(Err(error.clone())),
            Err(error)
        );
    }
    assert_eq!(
        optional_exact_proof::<Aabb2>(Err(blocked(UncertaintyReason::Ordering))),
        Ok(None)
    );
}
