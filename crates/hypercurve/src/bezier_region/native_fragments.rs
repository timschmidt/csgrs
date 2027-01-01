//! Complete native curve views shared by retained integration and promotion.

use super::*;

/// Exact subcurve substitution, shared by image publication and integration.
/// Clone an already materialized span. For a retained Bezier or rational
/// fiber, substitute both represented endpoints and then apply reversal.
/// A missing source or scalar view yields a decided absence. Propagate
/// uncertain root or denominator decisions and construction errors.
/// The selected roots and their caches remain owned by the original fragment.
pub(crate) fn represented_native_subcurve(
    fragment: &BezierSplitFragment2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierSubcurve2>>> {
    let (source, start, end, reversed) = match fragment {
        BezierSplitFragment2::Materialized { curve, .. } => {
            return Ok(Classification::Decided(Some(curve.clone())));
        }
        BezierSplitFragment2::RetainedBezier {
            source_curve,
            start,
            end,
            reversed,
            ..
        } => (
            std::borrow::Cow::Borrowed(source_curve),
            crate::CurveParameter2::from(start.clone()),
            crate::CurveParameter2::from(end.clone()),
            *reversed,
        ),
        BezierSplitFragment2::SelectedFiber(fragment) => {
            let Some(source) = fragment.rational_curve() else {
                return Ok(Classification::Decided(None));
            };
            (
                std::borrow::Cow::Owned(BezierSubcurve2::Rational(source.clone())),
                fragment.range().start().clone(),
                fragment.range().end().clone(),
                fragment.is_reversed(),
            )
        }
        _ => return Ok(Classification::Decided(None)),
    };
    let endpoint = |parameter: &crate::CurveParameter2| {
        if let Some(value) = parameter.scalar() {
            return Ok(Classification::Decided(Some(value.clone())));
        }
        match parameter.as_bezier_parameter() {
            Some(BezierParameter2::Algebraic(root)) => {
                root.represented_quadratic_point_with_policy(policy)
            }
            _ => Ok(Classification::Decided(None)),
        }
    };
    let start = match endpoint(&start)? {
        Classification::Decided(Some(value)) => value,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let end = match endpoint(&end)? {
        Classification::Decided(Some(value)) => value,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    // The exact affine substitution preserves every interior point and traversal,
    // including a nonmonotone polynomial. Rational sources also prove pole freedom
    // in this chart. Endpoint agreement alone would not establish either claim.
    let curve = decided!(
        source.subcurve_between_affine_exact(&start, &end, policy)?,
        Ok
    );
    Ok(Classification::Decided(Some(if reversed {
        curve.reversed()?
    } else {
        curve
    })))
}

/// A known affine line keeps its direction throughout its chart. Other fitted
/// lines need one strictly monotone coordinate to rule out a reversal.
pub(super) fn line_chart_has_consistent_traversal(
    curve: &BezierSubcurve2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let proof = match curve {
        BezierSubcurve2::Quadratic(curve) if curve.retained_exact_line_image().is_some() => {
            Classification::Decided(true)
        }
        BezierSubcurve2::Rational(curve) if curve.retained_exact_line_image().is_some() => {
            Classification::Decided(true)
        }
        _ => curve.certified_injective_axis(&policy.strict_counterpart())?,
    };
    Ok(crate::policy::classification_after_work(proof))
}

/// Require one traversal after a successful whole-chart endpoint fit.
/// Same-sign weights and ordered controls suffice through degree two.
/// For a polynomial cubic, normalize the endpoint coordinates to 0 and 1.
/// Its derivative is affine in the two interior coordinates in the unit
/// square. At the four corners it is 3 times one of t², (1−t)²,
/// 2t(1−t) or (1−2t)². Thus it cannot reverse and distinct endpoints
/// exclude a constant interval. A weighted cubic can reverse even with
/// all controls in the segment, so use the strict axis proof there and
/// for higher degrees. Never apply the hull argument to an arbitrary trim.
pub(super) fn certify_materialized_line_traversal(
    curve: &BezierSubcurve2,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    if let BezierSubcurve2::Rational(source) = curve
        && source.degree() >= 3
        && !decided!(line_chart_has_consistent_traversal(curve, policy)?, Ok)
    {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    }
    Ok(crate::policy::decided_after_work(()))
}

/// For a fitted line, certify consistent traversal on the consumed parameter
/// range. Reuse a unit-chart proof only inside its domain. Otherwise test
/// a pole-free affine restriction enclosing both selected parameters. Its
/// endpoints bound the proof domain; the caller retains the actual selections.
pub(super) fn certify_retained_line_traversal(
    source: &BezierSubcurve2,
    start: &BezierParameter2,
    end: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    let strict = policy.strict_counterpart();
    let lower = decided!(start.known_interval_with_policy(&strict)?, Ok);
    let upper = decided!(end.known_interval_with_policy(&strict)?, Ok);
    let a = lower.start();
    let b = upper.end();
    if matches!(
        compare_reals(a, &Real::zero(), &strict),
        Some(std::cmp::Ordering::Equal | std::cmp::Ordering::Greater)
    ) && matches!(
        compare_reals(b, &Real::one(), &strict),
        Some(std::cmp::Ordering::Equal | std::cmp::Ordering::Less)
    ) {
        match line_chart_has_consistent_traversal(source, &strict)? {
            Classification::Decided(true) => return Ok(Classification::Decided(())),
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Decided(false) | Classification::Uncertain(_) => {}
        }
    }
    let trimmed = decided!(
        crate::policy::classification_after_work(
            source.subcurve_between_affine_exact(a, b, &strict)?
        ),
        Ok
    );
    Ok(
        match line_chart_has_consistent_traversal(&trimmed, &strict)? {
            Classification::Decided(true) => Classification::Decided(()),
            Classification::Decided(false) => {
                Classification::Uncertain(UncertaintyReason::Unsupported)
            }
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        },
    )
}

/// Recover a native primitive from retained endpoints, supporting geometry and traversal.
/// A fitted materialized line must cover its segment without backtracking.
/// The set-only recognizer remains available for bounds and offset splitting.
pub(crate) fn retained_native_fragment_segment(
    fragment: &BezierSplitFragment2,
    policy: &CurveContext,
) -> CurveResult<Classification<Segment2>> {
    match fragment {
        BezierSplitFragment2::Materialized { curve, .. } => {
            let segment = decided!(materialized_native_subcurve_segment(curve, policy)?, Ok);
            if matches!(segment, Segment2::Line(_)) {
                decided!(certify_materialized_line_traversal(curve, policy)?, Ok);
            }
            Ok(Classification::Decided(segment))
        }
        BezierSplitFragment2::RetainedBezier {
            reversed,
            start,
            end,
            source_curve,
            start_image,
            end_image,
        } => {
            let source = decided!(
                materialized_native_subcurve_segment(source_curve, policy)?,
                Ok
            );
            // The source's circle and traversal certificate covers its unit
            // chart. Exterior continuations need separate traversal evidence.
            if matches!(source, Segment2::Arc(_)) {
                for (lower, upper) in [
                    (&BezierParameter2::Exact(Real::zero()), start),
                    (end, &BezierParameter2::Exact(Real::one())),
                ] {
                    match lower.cmp_by_refinement_with_policy(upper, policy)? {
                        Classification::Decided(
                            std::cmp::Ordering::Less | std::cmp::Ordering::Equal,
                        ) => {}
                        Classification::Decided(std::cmp::Ordering::Greater) => {
                            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
            } else {
                decided!(
                    certify_retained_line_traversal(source_curve, start, end, policy)?,
                    Ok
                );
            }
            // Endpoint evaluation below reuses the selected root and source
            // image; it never samples or replaces the retained source chart.
            let endpoint = |parameter: &BezierParameter2,
                            image: Option<&BezierAlgebraicEndpointImage2>|
             -> CurveResult<Classification<Point2>> {
                if let Some(image) = image {
                    match image.point()? {
                        Classification::Decided(point) => match point.exact_native_point(policy)? {
                            Classification::Decided(Some(point)) => {
                                return Ok(Classification::Decided(point));
                            }
                            Classification::Decided(None) => {}
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        },
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                if matches!(source, Segment2::Arc(_))
                    && let BezierParameter2::Algebraic(parameter) = parameter
                {
                    match parameter.represented_quadratic_point_with_policy(policy)? {
                        Classification::Decided(Some(value)) => {
                            return Ok(source_curve.point_at_affine_with_policy(&value, policy));
                        }
                        Classification::Decided(None) => {}
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                Ok(retained_bezier_endpoint_point(
                    parameter,
                    image,
                    source_curve,
                    policy,
                ))
            };
            let start_point = decided!(endpoint(start, start_image.as_ref())?, Ok);
            let end_point = decided!(endpoint(end, end_image.as_ref())?, Ok);
            let (start_point, end_point) = if *reversed {
                (end_point, start_point)
            } else {
                (start_point, end_point)
            };
            Ok(Classification::Decided(match source {
                Segment2::Line(_) => Segment2::Line(LineSeg2::try_new(start_point, end_point)?),
                Segment2::Arc(arc) => Segment2::Arc(
                    CircularArc2::new_with_certified_radius(
                        start_point,
                        end_point,
                        arc.center().clone(),
                        arc.radius_squared_ref().clone(),
                        arc.is_clockwise() ^ *reversed,
                        None,
                    )?
                    .with_retained_circular_conic(arc.retained_circular_conic().cloned()),
                ),
            }))
        }
        BezierSplitFragment2::AlgebraicChord(chord) => {
            if let Some(line) = chord.exact_line() {
                return Ok(Classification::Decided(Segment2::Line(line)));
            }
            let start = decided!(native_endpoint(chord.start(), policy)?, Ok);
            let end = decided!(native_endpoint(chord.end(), policy)?, Ok);
            Ok(Classification::Decided(Segment2::Line(LineSeg2::try_new(
                start, end,
            )?)))
        }
        _ => retained_line_fragment_segment(fragment, policy).map(|line| line.map(Segment2::Line)),
    }
}

/// Resolve a selected point into exact Cartesian coordinates when its retained
/// witness permits it. Preserve uncertainty while following deferred endpoints.
pub(crate) fn native_endpoint(
    point: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<Point2>> {
    match point {
        CurvePoint2(CurvePointData2::Algebraic(point)) => {
            Ok(match point.exact_native_point(policy)? {
                Classification::Decided(Some(point)) => Classification::Decided(point),
                Classification::Decided(None) => {
                    Classification::Uncertain(UncertaintyReason::Unsupported)
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            })
        }
        CurvePoint2(CurvePointData2::Endpoint(endpoint)) => match endpoint.resolve(policy)? {
            Classification::Decided(Some(point)) => native_endpoint(&point, policy),
            Classification::Decided(None) => {
                Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
            }
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        },
        _ => retained_native_line_point(point, policy),
    }
}

/// Recover a primitive image from a materialized Bézier, consulting retained
/// line or circle evidence and then the supported line and conic recognizers.
/// An exact endpoint-line fit certifies the complete image as a set. A consumer
/// using its tangent throughout the span must also establish consistent traversal.
/// An ordinary line-fit decline permits independent circle recognition. A resource
/// failure in the fit stops that fallback.
pub(crate) fn materialized_native_subcurve_segment(
    curve: &BezierSubcurve2,
    policy: &CurveContext,
) -> CurveResult<Classification<Segment2>> {
    if let BezierSubcurve2::Quadratic(curve) = curve
        && let Some(line) = curve.retained_exact_line_image()
    {
        return Ok(Classification::Decided(Segment2::Line(line.clone())));
    }
    if let BezierSubcurve2::RationalQuadratic(curve) = curve
        && curve.retained_circular_conic().is_some()
    {
        return crate::arc_bezier::rational_quadratic_circular_arc(curve, policy).map(|arc| {
            match crate::policy::classification_after_work(arc) {
                Classification::Decided(Some(arc)) => Classification::Decided(Segment2::Arc(arc)),
                Classification::Decided(None) => {
                    Classification::Uncertain(UncertaintyReason::Unsupported)
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            }
        });
    }
    let fit =
        crate::policy::classification_after_work(subcurve_fit_exact_line_image(curve, policy)?);
    let line_blocker = match fit {
        Classification::Decided(BezierLineImageFitRelation::Fit(fit)) => {
            return Ok(Classification::Decided(Segment2::Line(fit.line().clone())));
        }
        Classification::Decided(BezierLineImageFitRelation::NotLine) => {
            UncertaintyReason::Unsupported
        }
        Classification::Uncertain(reason) if reason.is_resource_failure() => {
            return Ok(Classification::Uncertain(reason));
        }
        // A line recognizer can decline zero or mixed-sign homogeneous
        // weights even when an independent circle certificate succeeds.
        Classification::Uncertain(reason) => reason,
    };
    let arc = match curve {
        BezierSubcurve2::RationalQuadratic(curve) => {
            crate::arc_bezier::rational_quadratic_circular_arc(curve, policy)
        }
        BezierSubcurve2::Rational(curve) => {
            crate::arc_bezier::rational_bezier_circular_arc(curve, policy)
        }
        BezierSubcurve2::Quadratic(_) | BezierSubcurve2::Cubic(_) => {
            return Ok(Classification::Uncertain(line_blocker));
        }
    }?;
    Ok(match crate::policy::classification_after_work(arc) {
        Classification::Decided(Some(arc)) => Classification::Decided(Segment2::Arc(arc)),
        Classification::Decided(None) => Classification::Uncertain(line_blocker),
        Classification::Uncertain(reason) => Classification::Uncertain(reason),
    })
}
