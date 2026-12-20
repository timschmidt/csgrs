//! Complete-image injectivity certificates for connected native spans.

use std::cmp::Ordering;

use super::{Curve2, CurveOperation2, ExactCurveError, curve_operation_with_work};
use crate::classify::compare_reals;
use crate::{Axis2, Classification, CurveContext, ExactCurveResult, Point2, Real};

impl Curve2 {
    /// Reports whether retained evidence certifies this complete image as injective.
    ///
    /// One native span reuses its existing injectivity certificate. Multiple
    /// spans must meet at exactly equal endpoints and share one strictly
    /// monotone coordinate with the same direction across every span. A source
    /// restriction can inherit injectivity of its complete authored source.
    /// A procedural parallel reuses its source-axis and range-regularity proof,
    /// including exclusion of interior cusps on the requested range.
    /// This is a sufficient proof, not a complete self-intersection test.
    ///
    /// `false` means no certificate was established, never that the curve
    /// self-intersects. All decisions are strict, even inside a provisional
    /// scope. This query does not cache negative results. Exhausted work
    /// or cancellation blocks classification even on a prepared curve. A
    /// refused coordinate workspace also stops the search immediately.
    pub fn has_certified_injective_image(&self) -> ExactCurveResult<bool> {
        curve_operation_with_work(CurveOperation2::Classification, Some(self.family()), || {
            self.strict_injective_image()
        })
    }

    /// Follow restrictions under the outer work check. A missing evaluator
    /// can decline the proof, but an explicit resource refusal must propagate.
    fn strict_injective_image(&self) -> ExactCurveResult<bool> {
        if let Some((source, _, _)) = self.source_restriction() {
            return source.strict_injective_image();
        }
        let policy = CurveContext::STRICT;
        let axis_proof = |value| {
            ExactCurveError::decided_for(CurveOperation2::Classification, self.family(), value)
        };
        if let Some(view) = self.analytic_parallel() {
            return axis_proof(
                view.parallel()
                    .range_has_certified_injective_axis(view.range(), &policy),
            );
        }
        let Some(spans) = ExactCurveError::decided_for(
            CurveOperation2::Classification,
            self.family(),
            crate::policy::optional_predicate(self.rational_evaluators_with_policy(&policy)?),
        )?
        else {
            return Ok(false);
        };
        let [first, rest @ ..] = spans else {
            return Ok(false);
        };
        if rest.is_empty() {
            return axis_proof(first.has_certified_injective_axis(&policy));
        }
        // Local injectivity alone cannot rule out overlap between different
        // spans. Exact joins and one common coordinate make their ordered
        // closed coordinate ranges disjoint except at each shared endpoint.
        for pair in spans.windows(2) {
            for axis in [Axis2::X, Axis2::Y] {
                if compare_reals(
                    coordinate(pair[0].end(), axis),
                    coordinate(pair[1].start(), axis),
                    &policy,
                ) != Some(Ordering::Equal)
                {
                    return Ok(false);
                }
            }
        }
        'axes: for axis in [Axis2::X, Axis2::Y] {
            let Some(direction @ (Ordering::Less | Ordering::Greater)) = compare_reals(
                coordinate(first.start(), axis),
                coordinate(first.end(), axis),
                &policy,
            ) else {
                continue;
            };
            for span in spans {
                if !axis_proof(span.has_certified_injective_axis_on(axis, &policy))?
                    || compare_reals(
                        coordinate(span.start(), axis),
                        coordinate(span.end(), axis),
                        &policy,
                    ) != Some(direction)
                {
                    continue 'axes;
                }
            }
            return Ok(true);
        }
        Ok(false)
    }

    /// Verify a proposed reduction to the full directed endpoint segment after
    /// a separate line fit has established collinearity. All source spans must
    /// connect in traversal order. On a nonconstant chord coordinate each span
    /// must move monotonically in the direction of the chord. Isolated stationary
    /// parameters are admissible. Retracing or a constant span repeats points.
    /// A gap makes the source invalid as a single continuous path edge.
    pub(crate) fn fitted_line_has_simple_traversal(
        &self,
        line: &crate::LineSeg2,
        policy: &CurveContext,
    ) -> crate::CurveResult<Classification<bool>> {
        let spans = match self.rational_evaluators_with_policy(policy) {
            Ok(Classification::Decided(spans)) => spans,
            Ok(Classification::Uncertain(reason)) => return Ok(Classification::Uncertain(reason)),
            Err(crate::ExactCurveError::Blocked(blocker)) => {
                return Ok(Classification::Uncertain(blocker.reason()));
            }
            Err(crate::ExactCurveError::Invalid { cause, .. }) => return Err(cause),
        };
        if spans.is_empty() {
            return Ok(Classification::Uncertain(
                crate::UncertaintyReason::Unsupported,
            ));
        }
        let Some((axis, direction)) = [Axis2::X, Axis2::Y].into_iter().find_map(|axis| {
            compare_reals(
                coordinate(line.start(), axis),
                coordinate(line.end(), axis),
                policy,
            )
            .filter(|order| !order.is_eq())
            .map(|order| (axis, order))
        }) else {
            return Ok(Classification::Uncertain(
                crate::UncertaintyReason::Ordering,
            ));
        };
        for pair in spans.windows(2) {
            match crate::segment::points_equal(pair[0].end(), pair[1].start(), policy) {
                Some(true) => {}
                Some(false) => return Err(crate::CurveError::DisconnectedCurvePath),
                None => {
                    return Ok(Classification::Uncertain(
                        crate::UncertaintyReason::Predicate,
                    ));
                }
            }
        }
        for span in spans {
            match compare_reals(
                coordinate(span.start(), axis),
                coordinate(span.end(), axis),
                policy,
            ) {
                Some(order) if order != direction => return Ok(Classification::Decided(false)),
                None => {
                    return Ok(Classification::Uncertain(
                        crate::UncertaintyReason::Ordering,
                    ));
                }
                Some(_) => {}
            }
            match span.axis_monotonicity_classified(axis, policy)? {
                Classification::Decided(true) => {}
                other => return Ok(other),
            }
        }
        Ok(Classification::Decided(true))
    }
}

/// Borrow one represented coordinate for direction and join comparisons.
fn coordinate(point: &Point2, axis: Axis2) -> &Real {
    match axis {
        Axis2::X => point.x(),
        Axis2::Y => point.y(),
    }
}
