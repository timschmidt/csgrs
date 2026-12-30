//! Recover oriented infinite supports without changing the chord's finite domain.
//! A missing certificate permits fallback. Failed storage and work requests
//! propagate through every attempted support, including source recursion.

use super::*;
use crate::policy::{curve_result_with_work, optional_projection};

/// Orient a candidate by the chord's increasing or decreasing coordinate.
/// An undecided or vanishing component cannot certify a direction.
fn oriented(line: LineSeg2, axis: BezierAlgebraicChordParameterAxis2) -> Option<LineSeg2> {
    let (dx, dy) = line.delta();
    let component = match axis.axis {
        Axis2::X => &dx,
        Axis2::Y => &dy,
    };
    let increases = match real_sign(component, &CurveContext::STRICT)? {
        RealSign::Positive => true,
        RealSign::Negative => false,
        RealSign::Zero => return None,
    };
    Some(if increases == axis.coordinate_increases {
        line
    } else {
        line.reversed()
    })
}

/// Extend an exact anchor by a certified direction. A collapsed candidate
/// supplies no support. Failure to store its second point stops the proof.
fn anchored(anchor: Point2, (dx, dy): (Real, Real)) -> CurveResult<Option<LineSeg2>> {
    let end = Point2::try_new(anchor.x() + dx, anchor.y() + dy)?;
    Ok(LineSeg2::try_new(anchor, end).ok())
}

impl BezierAlgebraicChord2 {
    /// Prefer a represented finite segment. Otherwise request a support
    /// with the same orientation. Callers retain responsibility for trimming.
    pub(crate) fn support_line(&self, policy: &CurveContext) -> CurveResult<Option<LineSeg2>> {
        if let Some(line) = curve_result_with_work(|| Ok(self.exact_line()))? {
            return Ok(Some(line));
        }
        self.strict_provenance_support_line(policy)
    }

    /// For collinearity try both endpoint equations before the broader
    /// provenance search, preserving the predicate order of that query.
    pub(super) fn collinearity_support(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Option<LineSeg2>> {
        if let Some(line) = curve_result_with_work(|| Ok(self.exact_line()))? {
            return Ok(Some(line));
        }
        if let Some(line) = self.strict_retained_support_line(policy)? {
            return Ok(Some(line));
        }
        self.strict_provenance_support_line(policy)
    }

    /// Prove proportional endpoint equations under STRICT, then solve
    /// the line at the extremes of the monotone coordinate's enclosure.
    /// These bounds need not be the selected endpoints. Missing evidence
    /// permits another proof. Refusal of a row, bound or point does not.
    pub(crate) fn strict_retained_support_line(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Option<LineSeg2>> {
        curve_result_with_work(|| {
            self.validate_policy(policy)?;
            let Some([a, b, c]) =
                strict_common_retained_line_coefficients(self.start(), self.end())?
            else {
                return Ok(None);
            };
            let Some(bounds) = optional_projection(self.conservative_bounds_refined(0, policy)?)?
            else {
                return Ok(None);
            };
            let axis = self.data.parameter_axis;
            let (slope, divisor, lower, upper) = match axis.axis {
                Axis2::X => (&a, &b, bounds.min().x(), bounds.max().x()),
                Axis2::Y => (&b, &a, bounds.min().y(), bounds.max().y()),
            };
            if !matches!(
                real_sign(divisor, &CurveContext::STRICT),
                Some(RealSign::Positive | RealSign::Negative)
            ) {
                return Ok(None);
            }
            let point = |t: &Real| {
                let value = ((-(slope * t) - &c) / divisor)?;
                match axis.axis {
                    Axis2::X => Point2::try_new(t.clone(), value),
                    Axis2::Y => Point2::try_new(value, t.clone()),
                }
            };
            let line = LineSeg2::try_new(point(lower)?, point(upper)?);
            Ok(line.ok().and_then(|line| oriented(line, axis)))
        })
    }

    /// Use a unit step on a certified axis so later predicates need
    /// no algebraic scale factor. The constant coordinate can be absent.
    fn strict_canonical_axis_support_line(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Option<LineSeg2>> {
        let Some(direction) = self.certified_axis_direction() else {
            return Ok(None);
        };
        let axis = match direction.axis() {
            Axis2::X => Axis2::Y,
            Axis2::Y => Axis2::X,
        };
        let Some(constant) = self.constant_axis_coordinate(axis, policy)? else {
            return Ok(None);
        };
        let (tx, ty) = direction.unit_tangent();
        let step = if axis == Axis2::Y { tx } else { ty };
        LineSeg2::coordinate_level(axis, &constant, step).map(Some)
    }

    /// Try a cardinal direction, coefficient proof, procedural endpoints,
    /// a displaced support and inherited sources in that order. Fall back
    /// to a represented anchor or a bounded cardinal segment. All paths
    /// preserve traversal. No support establishes finite membership.
    pub(crate) fn strict_provenance_support_line(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Option<LineSeg2>> {
        curve_result_with_work(|| {
            self.validate_policy(policy)?;
            self.provenance_support(policy)
        })
    }

    /// Search within the admitted work scope. Re-enter through the checked
    /// method when a retained source has its own policy or support chain.
    fn provenance_support(&self, policy: &CurveContext) -> CurveResult<Option<LineSeg2>> {
        if let Some(line) = self.strict_canonical_axis_support_line(policy)? {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-support-line",
                "canonical-axis",
            );
            return Ok(Some(line));
        }
        if let Some(line) = self.strict_retained_support_line(policy)? {
            return Ok(Some(line));
        }

        let exact_endpoint = |point: &CurvePoint2| match &point.0 {
            CurvePointData2::Exact(point) => Ok(Some(point.clone())),
            CurvePointData2::AlgebraicChordParallel(point) => point.strict_exact_point(policy),
            _ => Ok(None),
        };
        if let (Some(start), Some(end)) =
            (exact_endpoint(self.start())?, exact_endpoint(self.end())?)
            && let Ok(line) = LineSeg2::try_new(start, end)
        {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-support-line",
                "procedural-endpoints-canonicalized",
            );
            return Ok(Some(line));
        }
        if let Some(structural) = chord_parallel_support_source(self, policy)?
            && let Some((tx, ty)) = structural.source.certified_unit_tangent()
            && let Some(source) = structural
                .source
                .start()
                .coordinates()
                .or_else(|| structural.source.end().coordinates())
        {
            let (ux, uy) = match structural.direction {
                BezierAlgebraicChordUnitDisplacement2::LeftNormal => (-ty.clone(), tx.clone()),
                BezierAlgebraicChordUnitDisplacement2::Tangent => (tx.clone(), ty.clone()),
            };
            let anchor = Point2::try_new(
                source.x() + (&ux * &structural.distance + &structural.translation_x),
                source.y() + (&uy * &structural.distance + &structural.translation_y),
            )?;
            let tangent = self.certified_unit_tangent().unwrap_or_else(|| {
                let reversed = matches!(
                    &self.start().0, CurvePointData2::AlgebraicChordParallel(point) if point.at_end
                );
                if reversed { (-tx, -ty) } else { (tx, ty) }
            });
            if let Some(line) = anchored(anchor, tangent)? {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "algebraic-chord-support-line",
                    "procedural-parallel-exact-anchor",
                );
                return Ok(Some(line));
            }
        }
        let axis = self.data.parameter_axis;
        if let Some(source) = &self.data.source
            && let Some(line) = source.support_line(policy)?
        {
            let inherited = source.data.parameter_axis;
            if inherited.axis != axis.axis {
                return Ok(oriented(line, axis));
            }
            return Ok(Some(
                if inherited.coordinate_increases == axis.coordinate_increases {
                    line
                } else {
                    line.reversed()
                },
            ));
        }
        if let (CurvePointData2::Similarity(start), CurvePointData2::Similarity(end)) =
            (&self.start().0, &self.end().0)
            && start.data.transform == end.data.transform
            && policy.accepts_retained_policy(start.data.policy)
            && policy.accepts_retained_policy(end.data.policy)
            && let Some(source) = require_projection(crate::policy::optional_coordinate_proof(
                Self::try_new_from_certified_distinct_endpoints(
                    start.data.source.clone(),
                    end.data.source.clone(),
                    policy,
                ),
            ))?
            && let Some(source_line) = source.support_line(policy)?
        {
            let image = |point| {
                let [x, y] = start.data.transform.transform_point_coordinates(point);
                Point2::try_new(x, y)
            };
            if let Ok(line) =
                LineSeg2::try_new(image(source_line.start())?, image(source_line.end())?)
            {
                return Ok(oriented(line, axis));
            }
        }
        if let (Some(tangent), Some(anchor)) = (
            self.certified_unit_tangent(),
            self.start()
                .coordinates()
                .or_else(|| self.end().coordinates()),
        ) {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-support-line",
                "exact-anchor-certified-tangent",
            );
            return anchored(anchor.clone(), tangent);
        }
        if !self.data.certified_axis_aligned {
            return Ok(None);
        }
        let constant_axis = match axis.axis {
            Axis2::X => Axis2::Y,
            Axis2::Y => Axis2::X,
        };
        let Some(constant) = self.constant_axis_coordinate(constant_axis, policy)? else {
            return Ok(None);
        };
        let Some(bounds) = optional_projection(self.conservative_bounds_refined(0, policy)?)?
        else {
            return Ok(None);
        };
        let point = |p: &Point2| match axis.axis {
            Axis2::X => Point2::try_new(p.x().clone(), constant.clone()),
            Axis2::Y => Point2::try_new(constant.clone(), p.y().clone()),
        };
        let line = LineSeg2::try_new(point(bounds.min())?, point(bounds.max())?);
        Ok(line.ok().and_then(|line| oriented(line, axis)))
    }
}
