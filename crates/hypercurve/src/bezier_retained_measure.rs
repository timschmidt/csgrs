//! Conservative boxes for the boundary of a regularized region.
//!
//! The native line and arc representation has its own box builder. Other
//! fragments can use polynomial extrema, rational control hulls, selected
//! endpoint images or the support's outer enclosure. An interval for an
//! algebraic endpoint bounds only that endpoint. To enclose a whole span,
//! include its interior extrema on a finite chart or bound a larger source
//! interval. The resulting box may extend beyond the actual boundary.
//!
//! The box can reject a disjoint query. It cannot establish contact, fill,
//! or equality of the enclosed sets. No display samples enter these bounds.

use hyperreal::Real;
use hypersolve::AlgebraicRootRepresentation;
use hypersolve::RealInterval;

use crate::classify::compare_reals;
use crate::{
    Aabb2, Axis2, BezierParameter2, BezierSplitFragment2, BezierSubcurve2, Classification,
    CurveContext, CurveOutcome, CurveRegion2, CurveRegionBoundaryLoop2, CurveResult, Point2,
    RationalBezierAlgebraicPointImage2, UncertaintyReason,
};

impl CurveRegion2 {
    /// Enclose the complete boundary, including holes and disconnected pieces.
    /// An empty region has no box and returns `None`.
    ///
    /// The box may be conservative. Control polygons and algebraic isolating
    /// intervals can extend beyond the actual extrema. A missing enclosure,
    /// unresolved order or denied work can block classification. Refused
    /// storage for an extremum or its source tag blocks the whole query
    /// with [`UncertaintyReason::StorageUnavailable`]. Replay must
    /// also admit the region's topology policy, including for an empty result.
    /// Keep the receipt from [`crate::evaluate_under`] for provisional inputs.
    pub fn bounds(&self) -> crate::ExactCurveResult<Option<Aabb2>> {
        let policy = crate::policy::principal_context();
        crate::ExactCurveError::decided(
            crate::CurveOperation2::Classification,
            crate::policy::decided_after_work(()),
        )?;
        self.validate_regularized_topology_replay(crate::CurveOperation2::Classification, &policy)?;
        if self.boundary_loops().is_empty() {
            return crate::ExactCurveError::decided(
                crate::CurveOperation2::Classification,
                crate::policy::decided_after_work(None),
            );
        }
        crate::ExactCurveError::principal_query(
            crate::CurveOperation2::Classification,
            self.bounds_with_policy(&policy),
        )
        .map(Some)
    }

    /// Measure a nonempty region and observe terminal decisions under `policy`.
    /// The public entry point handles empty geometry separately.
    pub(crate) fn bounds_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<CurveOutcome<Classification<Aabb2>>> {
        crate::policy::resolve_certified_operation(policy, |attempt| self.bounds_raw(attempt))
    }

    /// Try the native accelerator first and retain work or storage failures.
    /// SVG export also calls this path directly under strict predicates.
    pub(crate) fn bounds_raw(&self, policy: &CurveContext) -> CurveResult<Classification<Aabb2>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        let certified = match self.native_line_arc_region(policy)? {
            Classification::Decided(native) => Aabb2::from_region(native)?,
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                Classification::Uncertain(reason)
            }
            Classification::Uncertain(_) => BezierRetainedCurveEnvelope2::from_region(self, policy)
                .map(|envelope| envelope.envelope().clone()),
        };
        let result = match crate::policy::classification_after_work(certified) {
            Classification::Uncertain(UncertaintyReason::Ordering)
                if policy.permits_approximate_512() =>
            {
                self.boundary_curve_bounds_ordered_by(policy)
            }
            certified => certified,
        };
        Ok(crate::policy::classification_after_work(result))
    }

    /// Merge independently certified curve boxes after strict ordering failed.
    /// A terminal comparison may treat distinct values as equal. When it
    /// contributes to a decision, construct the extremum from the sum and
    /// absolute difference instead of selecting a possibly interior corner.
    /// Both final corners must fit before the box is published.
    fn boundary_curve_bounds_ordered_by(&self, policy: &CurveContext) -> Classification<Aabb2> {
        let mut corners: Option<[Real; 4]> = None;
        for boundary_loop in self.boundary_loops() {
            let curves = match boundary_loop.curves() {
                Ok(curves) => curves,
                Err(crate::ExactCurveError::Blocked(blocker)) => {
                    return Classification::Uncertain(blocker.reason());
                }
                Err(crate::ExactCurveError::Invalid { .. }) => {
                    return Classification::Uncertain(UncertaintyReason::Unsupported);
                }
            };
            for curve in curves {
                decided!(crate::policy::decided_after_work(()));
                let bounds = match curve.bounds() {
                    Ok(bounds) => bounds,
                    Err(crate::ExactCurveError::Blocked(blocker)) => {
                        return Classification::Uncertain(blocker.reason());
                    }
                    Err(crate::ExactCurveError::Invalid { .. }) => {
                        return Classification::Uncertain(UncertaintyReason::Unsupported);
                    }
                };
                let next = [
                    bounds.min_x().clone(),
                    bounds.min_y().clone(),
                    bounds.max_x().clone(),
                    bounds.max_y().clone(),
                ];
                let Some(current) = corners.as_mut() else {
                    corners = Some(next);
                    continue;
                };
                for (index, value) in next.into_iter().enumerate() {
                    let comparison = crate::policy::resolve_certified_value(policy, |attempt| {
                        compare_reals(&value, &current[index], attempt)
                    });
                    if comparison.certainty == crate::CurveCertainty::Approximate512Consumed {
                        let sum = &current[index] + &value;
                        let distance = (&current[index] - &value).abs();
                        let twice = if index < 2 {
                            sum - distance
                        } else {
                            sum + distance
                        };
                        let Ok(extremum) = twice / Real::from(2_i8) else {
                            return Classification::Uncertain(UncertaintyReason::Unsupported);
                        };
                        current[index] = extremum;
                        continue;
                    }
                    let Some(order) = comparison.value else {
                        return Classification::Uncertain(UncertaintyReason::Ordering);
                    };
                    let extends = if index < 2 {
                        order.is_lt()
                    } else {
                        order.is_gt()
                    };
                    if extends {
                        current[index] = value;
                    }
                }
            }
        }
        let Some([min_x, min_y, max_x, max_y]) = corners else {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        };
        // Each curve box is ordered, so the merged extremes are too.
        Aabb2::from_ordered_extrema(min_x, min_y, max_x, max_y)
    }
}

/// Outer enclosure of all retained fragments with one source tag per contribution.
/// The tags distinguish storage forms, independent of geometric degree or tightness.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierRetainedCurveEnvelope2 {
    /// Union of complete fragment boxes across all loops.
    envelope: Aabb2,
    /// Total number of fragment occurrences included, counting retraversal.
    exact_fragment_count: usize,
    /// Occurrences with a materialized subcurve.
    native_fragment_count: usize,
    /// Occurrences retaining a source, restriction or selected construction.
    algebraic_fragment_count: usize,
    /// Contribution kinds in loop and then traversal order.
    fragment_source_kinds: Vec<BezierRetainedEnvelopeSourceKind>,
}

/// Storage origin of one box contribution.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum BezierRetainedEnvelopeSourceKind {
    /// A materialized subcurve or a point evaluated at a represented parameter.
    Native,
    /// Any nonmaterialized fragment, or an endpoint supplied by a selected root image.
    Algebraic,
}

impl BezierRetainedCurveEnvelope2 {
    /// Scan every fragment, without validating region topology. Return
    /// `Unsupported` for an empty scan. Never publish a partial union.
    pub fn from_region(region: &CurveRegion2, policy: &CurveContext) -> Classification<Self> {
        decided!(crate::policy::decided_after_work(()));
        let mut accumulator = CurveEnvelopeAccumulator::default();
        for boundary_loop in region.boundary_loops() {
            match accumulator.include_loop(boundary_loop, policy) {
                Classification::Decided(()) => {}
                Classification::Uncertain(reason) => return Classification::Uncertain(reason),
            }
        }
        crate::policy::classification_after_work(accumulator.finish())
    }

    /// Borrow the merged conservative box, including curve interiors.
    pub const fn envelope(&self) -> &Aabb2 {
        &self.envelope
    }
}

/// Enclosure of the endpoints and any admitted stationary points of one
/// source interval. Completeness of the candidate set belongs to the caller.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierRetainedEndpointEnvelope2 {
    /// Box containing every supplied coordinate interval.
    envelope: Aabb2,
    /// Direct evaluations, including stationary points.
    native_endpoint_count: usize,
    /// Endpoint images supplied by selected algebraic parameters.
    algebraic_endpoint_count: usize,
    /// One tag per included candidate, in insertion order.
    endpoint_source_kinds: Vec<BezierRetainedEnvelopeSourceKind>,
}

/// Independent coordinate enclosures for one boundary candidate.
#[derive(Clone, Debug)]
struct EndpointInterval {
    /// Horizontal coordinate range, possibly a singleton.
    x: RealInterval,
    /// Vertical coordinate range, possibly a singleton.
    y: RealInterval,
    /// Whether direct evaluation or an algebraic image supplied this pair.
    kind: BezierRetainedEnvelopeSourceKind,
}

/// Partial union of candidate boxes for one source span.
#[derive(Default)]
struct EndpointEnvelopeAccumulator {
    /// Absent until the first successful inclusion.
    envelope: Option<Aabb2>,
    /// Number of directly evaluated candidates.
    native_endpoint_count: usize,
    /// Number of selected endpoint images.
    algebraic_endpoint_count: usize,
    /// Source tags appended after successful merges.
    endpoint_source_kinds: Vec<BezierRetainedEnvelopeSourceKind>,
}

/// Partial union of complete fragment boxes across the region.
#[derive(Default)]
struct CurveEnvelopeAccumulator {
    /// Union of the fragments with a committed source tag.
    envelope: Option<Aabb2>,
    /// Fragment occurrences successfully included so far.
    exact_fragment_count: usize,
    /// Materialized occurrences among those included.
    native_fragment_count: usize,
    /// Nonmaterialized occurrences among those included.
    algebraic_fragment_count: usize,
    /// Tags in retained boundary order for the successfully merged prefix.
    fragment_source_kinds: Vec<BezierRetainedEnvelopeSourceKind>,
}

impl CurveEnvelopeAccumulator {
    /// Visit a loop in traversal order. Discard the accumulator on uncertainty.
    fn include_loop(
        &mut self,
        boundary_loop: &CurveRegionBoundaryLoop2,
        policy: &CurveContext,
    ) -> Classification<()> {
        for fragment in boundary_loop.fragments() {
            match self.include_fragment(fragment, policy) {
                Classification::Decided(()) => {}
                Classification::Uncertain(reason) => return Classification::Uncertain(reason),
            }
        }
        Classification::Decided(())
    }

    /// Require an enclosure of the entire active fragment before extending
    /// the union. Only an ordinary proof decline licenses a coarser query.
    /// A refused mixed-weight promotion or traversal tag leaves the
    /// previous box, counts and provenance intact.
    fn include_fragment(
        &mut self,
        fragment: &BezierSplitFragment2,
        policy: &CurveContext,
    ) -> Classification<()> {
        decided!(crate::policy::decided_after_work(()));
        let kind = if matches!(fragment, BezierSplitFragment2::Materialized { .. }) {
            BezierRetainedEnvelopeSourceKind::Native
        } else {
            BezierRetainedEnvelopeSourceKind::Algebraic
        };
        let bounds = match fragment {
            BezierSplitFragment2::Materialized { curve, .. } => retained_curve_bounds(curve),
            BezierSplitFragment2::RetainedBezier {
                start,
                end,
                source_curve,
                start_image,
                end_image,
                ..
            } => {
                let unit = crate::CurveParameterRange2::unit();
                let range = fragment.curve_region_parameter_range();
                let bounds = match crate::bezier_split::CurveParameterDomain2::new(&unit, None)
                    .contains_finite_range(&range, policy)
                {
                    Ok(Classification::Decided(true)) => {
                        // The numerator of a quotient derivative identifies stationary
                        // points only on a finite chart. Poles need not be stationary.
                        if let BezierSubcurve2::RationalQuadratic(conic) = source_curve
                            && conic
                                .common_nonzero_weight_sign(&CurveContext::STRICT)
                                .is_none()
                        {
                            let rational = match crate::RationalBezier2::try_from(conic) {
                                Ok(span) => span,
                                Err(cause) => return crate::policy::projection_failure(cause),
                            };
                            if decided!(rational.denominator_sign(&range))
                                == hyperreal::RealSign::Zero
                            {
                                return Classification::Uncertain(UncertaintyReason::Boundary);
                            }
                        }
                        retained_algebraic_source_bounds(
                            source_curve,
                            start,
                            end,
                            start_image.as_ref(),
                            end_image.as_ref(),
                            &CurveContext::STRICT,
                        )
                    }
                    Ok(Classification::Uncertain(reason)) => Classification::Uncertain(reason),
                    Ok(Classification::Decided(false)) => {
                        Classification::Uncertain(UncertaintyReason::Unsupported)
                    }
                    Err(cause) => crate::policy::projection_failure(cause),
                };
                match decided!(crate::policy::optional_predicate(bounds)) {
                    Some(bounds) => Classification::Decided(bounds),
                    None => crate::bezier_region::retained_fragment_query_bounds(fragment, policy),
                }
            }
            BezierSplitFragment2::AlgebraicChord(chord) => chord
                .conservative_bounds(policy)
                .unwrap_or_else(crate::policy::projection_failure),
            BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => fragment
                .conservative_bounds(policy)
                .unwrap_or_else(crate::policy::projection_failure),
            BezierSplitFragment2::AnalyticParallel(_)
            | BezierSplitFragment2::SelectedFiber(_)
            | BezierSplitFragment2::Polynomial(_) => {
                crate::bezier_region::retained_fragment_query_bounds(fragment, policy)
            }
        };
        let curve_box = decided!(crate::policy::classification_after_work(bounds));
        let merged = match &self.envelope {
            Some(envelope) => decided!(envelope.union(&curve_box)),
            None => curve_box,
        };
        decided!(crate::storage::reserve_for_append(
            &mut self.fragment_source_kinds,
            1
        ));
        decided!(crate::policy::decided_after_work(()));
        self.fragment_source_kinds.push(kind);
        self.envelope = Some(merged);
        self.exact_fragment_count += 1;
        match kind {
            BezierRetainedEnvelopeSourceKind::Native => self.native_fragment_count += 1,
            BezierRetainedEnvelopeSourceKind::Algebraic => self.algebraic_fragment_count += 1,
        }
        Classification::Decided(())
    }

    /// Publish counts and tags only alongside a nonempty union.
    fn finish(self) -> Classification<BezierRetainedCurveEnvelope2> {
        let Some(envelope) = self.envelope else {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        };
        Classification::Decided(BezierRetainedCurveEnvelope2 {
            envelope,
            exact_fragment_count: self.exact_fragment_count,
            native_fragment_count: self.native_fragment_count,
            algebraic_fragment_count: self.algebraic_fragment_count,
            fragment_source_kinds: self.fragment_source_kinds,
        })
    }
}

/// Bound a represented restriction containing both selected parameters.
/// An isolator can extend beyond the desired subarc, widening the result.
/// A failed allocation while restricting the source blocks this fallback.
fn retained_algebraic_source_interval_bounds(
    source_curve: &BezierSubcurve2,
    start: &BezierParameter2,
    end: &BezierParameter2,
    policy: &CurveContext,
) -> Classification<Aabb2> {
    let (range_start, range_end) = decided!(parameter_interval_hull(start, end, policy));
    let subcurve = match source_curve.subcurve_between_exact(&range_start, &range_end, policy) {
        Ok(Classification::Decided(subcurve)) => subcurve,
        Ok(Classification::Uncertain(reason)) => return Classification::Uncertain(reason),
        Err(cause) => return crate::policy::projection_failure(cause),
    };
    retained_curve_bounds(&subcurve)
}

/// Prefer endpoint images and all interior extrema. Missing candidate
/// evidence permits the wider source restriction when its chart is valid.
fn retained_algebraic_source_bounds(
    source_curve: &BezierSubcurve2,
    start: &BezierParameter2,
    end: &BezierParameter2,
    start_image: Option<&crate::BezierAlgebraicEndpointImage2>,
    end_image: Option<&crate::BezierAlgebraicEndpointImage2>,
    policy: &CurveContext,
) -> Classification<Aabb2> {
    match retained_algebraic_source_extrema_bounds(
        source_curve,
        start,
        end,
        start_image,
        end_image,
        policy,
    ) {
        Classification::Decided(Some(bounds)) => Classification::Decided(bounds),
        Classification::Decided(None) => {
            retained_algebraic_source_interval_bounds(source_curve, start, end, policy)
        }
        Classification::Uncertain(reason) => Classification::Uncertain(reason),
    }
}

/// Enclose both endpoint images and each coordinate extremum proved
/// inside the ordered range. Missing endpoint or membership evidence
/// gives `None`. The caller must first rule out denominator zeros.
fn retained_algebraic_source_extrema_bounds(
    source_curve: &BezierSubcurve2,
    start: &BezierParameter2,
    end: &BezierParameter2,
    start_image: Option<&crate::BezierAlgebraicEndpointImage2>,
    end_image: Option<&crate::BezierAlgebraicEndpointImage2>,
    policy: &CurveContext,
) -> Classification<Option<Aabb2>> {
    let Some(start_endpoint) = decided!(parameter_endpoint_interval(
        source_curve,
        start,
        start_image,
        policy
    )) else {
        return Classification::Decided(None);
    };
    let Some(end_endpoint) = decided!(parameter_endpoint_interval(
        source_curve,
        end,
        end_image,
        policy
    )) else {
        return Classification::Decided(None);
    };

    let mut accumulator = EndpointEnvelopeAccumulator::default();
    match accumulator.include_endpoint(start_endpoint) {
        Classification::Decided(()) => {}
        Classification::Uncertain(reason) => return Classification::Uncertain(reason),
    }
    match accumulator.include_endpoint(end_endpoint) {
        Classification::Decided(()) => {}
        Classification::Uncertain(reason) => return Classification::Uncertain(reason),
    }

    let monotone_parameters = decided!(retained_curve_monotone_parameters(source_curve, policy));
    for parameter in monotone_parameters {
        match decided!(exact_parameter_inside_retained_range(
            start, end, &parameter, policy
        )) {
            Some(true) => {
                let point = decided!(source_curve_point_at(source_curve, parameter, policy));
                match accumulator.include_endpoint(native_endpoint_interval(&point)) {
                    Classification::Decided(()) => {}
                    Classification::Uncertain(reason) => return Classification::Uncertain(reason),
                }
            }
            Some(false) => {}
            None => return Classification::Decided(None),
        }
    }

    match accumulator.finish() {
        Classification::Decided(envelope) => Classification::Decided(Some(envelope.envelope)),
        Classification::Uncertain(reason) => Classification::Uncertain(reason),
    }
}

/// Returns endpoint interval evidence for an exact or algebraic fragment
/// boundary.
///
/// Exact parameters are evaluated directly on the source curve. Algebraic
/// parameters consume their retained endpoint image; if that image is absent,
/// the caller must fall back to a coarser retained source envelope.
/// A work or storage refusal during image evaluation or reduction
/// blocks the envelope instead of authorizing this fallback.
fn parameter_endpoint_interval(
    source_curve: &BezierSubcurve2,
    parameter: &BezierParameter2,
    image: Option<&crate::BezierAlgebraicEndpointImage2>,
    policy: &CurveContext,
) -> Classification<Option<EndpointInterval>> {
    match parameter {
        BezierParameter2::Exact(value) => crate::policy::optional_predicate(source_curve_point_at(
            source_curve,
            value.clone(),
            policy,
        ))
        .map(|point| point.as_ref().map(native_endpoint_interval)),
        BezierParameter2::Algebraic(_) => {
            let Some(image) = image else {
                return Classification::Decided(None);
            };
            let Some(point) = decided!(crate::policy::optional_coordinate_proof(image.point()))
            else {
                return Classification::Decided(None);
            };
            algebraic_endpoint_interval(point)
        }
    }
}

/// Collect stationary candidates for both axes. Drop only certified
/// duplicates. General rational spans use the separate support bound.
fn retained_curve_monotone_parameters(
    source_curve: &BezierSubcurve2,
    policy: &CurveContext,
) -> Classification<Vec<Real>> {
    let mut parameters = Vec::new();
    for axis in [Axis2::X, Axis2::Y] {
        let axis_parameters = match source_curve {
            BezierSubcurve2::Quadratic(curve) => {
                curve.axis_monotone_parameters_with_policy(axis, policy)
            }
            BezierSubcurve2::Cubic(curve) => {
                curve.axis_monotone_parameters_with_policy(axis, policy)
            }
            BezierSubcurve2::RationalQuadratic(curve) => {
                curve.axis_monotone_parameters_with_policy(axis, policy)
            }
            BezierSubcurve2::Rational(_) => {
                return Classification::Uncertain(UncertaintyReason::Unsupported);
            }
        };
        let axis_parameters = decided!(axis_parameters);
        for parameter in axis_parameters {
            decided!(push_unique_real(&mut parameters, parameter));
        }
    }
    crate::policy::decided_after_work(parameters)
}

/// Compare a candidate with both retained ends, accepting equality.
/// Overlapping isolators can still be ordered by a scalar or identity
/// proof. Preserve resource failures when the comparison cannot finish.
fn exact_parameter_inside_retained_range(
    start: &BezierParameter2,
    end: &BezierParameter2,
    parameter: &Real,
    policy: &CurveContext,
) -> Classification<Option<bool>> {
    let parameter = BezierParameter2::Exact(parameter.clone());
    let order = |a: &BezierParameter2, b: &BezierParameter2| {
        crate::policy::optional_coordinate_proof(a.cmp_by_interval_with_policy(b, policy))
    };
    let Some(start_cmp) = decided!(order(start, &parameter)) else {
        return Classification::Decided(None);
    };
    order(&parameter, end)
        .map(|end_cmp| end_cmp.map(|end_cmp| !start_cmp.is_gt() && !end_cmp.is_gt()))
}

/// Evaluates a retained source curve at an exact Bezier parameter.
fn source_curve_point_at(
    source_curve: &BezierSubcurve2,
    parameter: Real,
    policy: &CurveContext,
) -> Classification<Point2> {
    match source_curve {
        BezierSubcurve2::Quadratic(curve) => Classification::Decided(curve.point_at(parameter)),
        BezierSubcurve2::Cubic(curve) => Classification::Decided(curve.point_at(parameter)),
        BezierSubcurve2::RationalQuadratic(curve) => curve.point_at_with_policy(parameter, policy),
        BezierSubcurve2::Rational(curve) => curve.point_at_classified(&parameter, policy),
    }
}

/// Preserve axis order and drop only strict equalities. An unresolved
/// comparison retains both candidates unless work was denied. A refused
/// append blocks the complete envelope, even on the second axis.
fn push_unique_real(values: &mut Vec<Real>, value: Real) -> Classification<()> {
    for existing in values.iter() {
        let order = compare_reals(existing, &value, &CurveContext::STRICT);
        if decided!(crate::policy::decided_after_work(order)) == Some(std::cmp::Ordering::Equal) {
            return Classification::Decided(());
        }
    }
    crate::storage::push(values, value)
}

/// Take the smaller lower endpoint and larger upper endpoint of
/// the two isolators using strict comparisons, regardless of traversal.
fn parameter_interval_hull(
    start: &BezierParameter2,
    end: &BezierParameter2,
    policy: &CurveContext,
) -> Classification<(Real, Real)> {
    let start_interval = match start.known_interval_with_policy(policy) {
        Ok(Classification::Decided(interval)) => interval,
        Ok(Classification::Uncertain(reason)) => return Classification::Uncertain(reason),
        Err(cause) => return crate::policy::projection_failure(cause),
    };
    let end_interval = match end.known_interval_with_policy(policy) {
        Ok(Classification::Decided(interval)) => interval,
        Ok(Classification::Uncertain(reason)) => return Classification::Uncertain(reason),
        Err(cause) => return crate::policy::projection_failure(cause),
    };

    // The hull is an enclosure, so its endpoints are chosen by certified
    // STRICT order only; the caller's policy governs predicates on it.
    let strict = &CurveContext::STRICT;
    let lower = match compare_reals(start_interval.start(), end_interval.start(), strict) {
        Some(std::cmp::Ordering::Greater) => end_interval.start().clone(),
        Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal) => {
            start_interval.start().clone()
        }
        None => return Classification::Uncertain(UncertaintyReason::Ordering),
    };
    let upper = match compare_reals(start_interval.end(), end_interval.end(), strict) {
        Some(std::cmp::Ordering::Less) => end_interval.end().clone(),
        Some(std::cmp::Ordering::Greater | std::cmp::Ordering::Equal) => {
            start_interval.end().clone()
        }
        None => return Classification::Uncertain(UncertaintyReason::Ordering),
    };
    if compare_reals(&lower, &upper, strict) == Some(std::cmp::Ordering::Greater) {
        return Classification::Uncertain(UncertaintyReason::Ordering);
    }
    Classification::Decided((lower, upper))
}

/// Use derivative extrema for polynomial spans and the rational
/// family's certified hull or finite subdivision enclosure otherwise.
fn retained_curve_bounds(curve: &BezierSubcurve2) -> Classification<Aabb2> {
    match curve {
        BezierSubcurve2::Quadratic(curve) => curve.certified_bounds(),
        BezierSubcurve2::Cubic(curve) => curve.certified_bounds(),
        BezierSubcurve2::RationalQuadratic(curve) => curve.certified_bounds(),
        BezierSubcurve2::Rational(curve) => curve.certified_bounds_classified(),
    }
}

impl EndpointEnvelopeAccumulator {
    /// Merge opposite interval corners and reserve their shared source tag
    /// before committing the candidate to the box and counts. A refused
    /// point or tag leaves every earlier contribution intact.
    fn include_endpoint(&mut self, endpoint: EndpointInterval) -> Classification<()> {
        let min = decided!(Aabb2::bound_point(endpoint.x.lower, endpoint.y.lower));
        let max = decided!(Aabb2::bound_point(endpoint.x.upper, endpoint.y.upper));
        let endpoint_envelope = decided!(Aabb2::from_points([&min, &max]));
        let merged = match &self.envelope {
            Some(envelope) => decided!(envelope.union(&endpoint_envelope)),
            None => endpoint_envelope,
        };
        decided!(crate::storage::reserve_for_append(
            &mut self.endpoint_source_kinds,
            1
        ));
        decided!(crate::policy::decided_after_work(()));
        self.endpoint_source_kinds.push(endpoint.kind);
        self.envelope = Some(merged);
        match endpoint.kind {
            BezierRetainedEnvelopeSourceKind::Native => self.native_endpoint_count += 1,
            BezierRetainedEnvelopeSourceKind::Algebraic => self.algebraic_endpoint_count += 1,
        }
        Classification::Decided(())
    }

    /// Reject an empty candidate list. The caller checks completeness.
    fn finish(self) -> Classification<BezierRetainedEndpointEnvelope2> {
        let Some(envelope) = self.envelope else {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        };
        Classification::Decided(BezierRetainedEndpointEnvelope2 {
            envelope,
            native_endpoint_count: self.native_endpoint_count,
            algebraic_endpoint_count: self.algebraic_endpoint_count,
            endpoint_source_kinds: self.endpoint_source_kinds,
        })
    }
}

/// A directly evaluated point supplies singleton intervals on both axes.
fn native_endpoint_interval(point: &Point2) -> EndpointInterval {
    EndpointInterval {
        x: RealInterval {
            lower: point.x().clone(),
            upper: point.x().clone(),
        },
        y: RealInterval {
            lower: point.y().clone(),
            upper: point.y().clone(),
        },
        kind: BezierRetainedEnvelopeSourceKind::Native,
    }
}

/// Require both coordinates of the selected point. A missing projection
/// permits a source bound. Refusing either projection stops the query.
fn algebraic_endpoint_interval(
    point: &RationalBezierAlgebraicPointImage2,
) -> Classification<Option<EndpointInterval>> {
    let modulus = &point.parameter().polynomial_coefficients;
    let Some(x) = decided!(algebraic_coordinate_interval(point.x(), modulus)) else {
        return Classification::Decided(None);
    };
    let Some(y) = decided!(algebraic_coordinate_interval(point.y(), modulus)) else {
        return Classification::Decided(None);
    };
    Classification::Decided(Some(EndpointInterval {
        x,
        y,
        kind: BezierRetainedEnvelopeSourceKind::Algebraic,
    }))
}

/// If the denominator is one and the numerator reduces to a constant
/// at the defining root, use that scalar exactly. Otherwise retain the
/// selected witness or its isolator. A refused remainder is terminal.
fn algebraic_coordinate_interval(
    coordinate: Option<&crate::BezierAlgebraicRationalCoordinateImage>,
    parameter_polynomial: &[Real],
) -> Classification<Option<RealInterval>> {
    let Some(coordinate) = coordinate else {
        return Classification::Decided(None);
    };
    if coordinate.denominator_coefficients() == [Real::one()]
        && let Some(exact) = decided!(polynomial_image_constant_remainder(
            coordinate.numerator_coefficients(),
            parameter_polynomial,
        ))
    {
        return Classification::Decided(Some(RealInterval {
            lower: exact.clone(),
            upper: exact,
        }));
    }
    Classification::Decided(
        coordinate
            .representation()
            .map(represented_coordinate_interval),
    )
}

/// A constant remainder gives the value at every root of the modulus.
/// An uncertifiable degree or a nonconstant remainder declines this
/// shortcut. Preserve work and storage failures from both polynomials.
fn polynomial_image_constant_remainder(
    coefficients: &[Real],
    modulus: &[Real],
) -> Classification<Option<Real>> {
    use crate::policy::{decided_after_work, optional_coordinate_proof};
    decided!(decided_after_work(()));
    let strict = &CurveContext::STRICT;
    let Some(polynomial) = decided!(optional_coordinate_proof(
        crate::BezierParameterPolynomial::try_new_power_basis_with_policy(
            decided!(crate::storage::copy(modulus)),
            strict,
        )
    )) else {
        return Classification::Decided(None);
    };
    if polynomial.degree() == 0 {
        return Classification::Decided(None);
    }
    optional_coordinate_proof(
        polynomial.reduce_power_basis(decided!(crate::storage::copy(coefficients)), strict),
    )
    .map(|remainder| {
        remainder
            .filter(|r| r.len() == 1)
            .and_then(|r| r.into_iter().next())
    })
}

/// Prefer a represented point witness. Without one, preserve both
/// isolator boundaries and avoid selecting a representative sample.
fn represented_coordinate_interval(root: &AlgebraicRootRepresentation) -> RealInterval {
    if let Some(witness) = root.exact_point_witness() {
        return RealInterval {
            lower: witness.clone(),
            upper: witness.clone(),
        };
    }
    RealInterval {
        lower: root.interval.lower.clone(),
        upper: root.interval.upper.clone(),
    }
}

/// Exact-domain regressions for the region box and its retained witnesses.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        CurveOperation2, ExactCurveError, PredicatePolicy, QuadraticBezier2,
        RationalQuadraticBezier2, WorkBudget, WorkKind,
    };

    /// The horizontal coordinate is monotone. A refused first insertion
    /// on the vertical pass cannot authorize a wider control-hull fallback.
    #[test]
    fn second_axis_storage_stops_retained_bounds() {
        let fragment = BezierSplitFragment2::RetainedBezier {
            reversed: false,
            start: BezierParameter2::Exact(r!(1 / 4)),
            end: BezierParameter2::Exact(r!(3 / 4)),
            source_curve: BezierSubcurve2::Quadratic(QuadraticBezier2::new(
                pt!(0, 0),
                pt!(2, 4),
                pt!(4, 0),
            )),
            start_image: None,
            end_image: None,
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let mut scan = CurveEnvelopeAccumulator::default();
            assert_eq!(
                crate::storage::interrupt_growth::<Real, _>(0, None, || scan
                    .include_fragment(&fragment, &policy)),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert!(scan.envelope.is_none());
            crate::test_support::decided(scan.include_fragment(&fragment, &policy));
            let bounds = crate::test_support::decided(scan.finish());
            assert_eq!(bounds.envelope().min(), &pt!(1, r!(3 / 2)));
            assert_eq!(bounds.envelope().max(), &pt!(3, 2));
            assert_eq!(
                bounds.fragment_source_kinds,
                [BezierRetainedEnvelopeSourceKind::Algebraic]
            );
        }
    }

    /// The strict comparison must retain a gap too small for the terminal
    /// equality rule. A refused second insertion leaves the first value intact.
    #[test]
    fn unresolved_extrema_stay_distinct() {
        let first = r!(1 / 2);
        let next = &first
            + &(r!(2).powi_i64(-640).unwrap() + crate::test_support::terminally_unresolved_zero());
        let mut roots = vec![first.clone()];
        assert_eq!(
            crate::storage::interrupt_growth::<Real, _>(0, None, || push_unique_real(
                &mut roots,
                next.clone()
            )),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(roots.as_slice(), std::slice::from_ref(&first));
        crate::test_support::decided(push_unique_real(&mut roots, next.clone()));
        assert_eq!(roots, [first, next]);
    }

    /// Coordinate maxima at 1/3 and 2/3 both contribute. A repeated root
    /// of the two derivative equations needs only one evaluation.
    #[test]
    fn retained_axes_share_only_equal_parameters() {
        let distinct =
            BezierSubcurve2::Quadratic(QuadraticBezier2::new(pt!(0, 0), pt!(3, 6), pt!(-3, 3)));
        let shared =
            BezierSubcurve2::Quadratic(QuadraticBezier2::new(pt!(0, 0), pt!(3, 6), pt!(-3, -6)));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            assert_eq!(
                crate::test_support::decided(retained_curve_monotone_parameters(
                    &distinct, &policy
                )),
                [r!(1 / 3), r!(2 / 3)]
            );
            assert_eq!(
                crate::test_support::decided(retained_curve_monotone_parameters(&shared, &policy)),
                [r!(1 / 3)]
            );
            let query = || {
                retained_algebraic_source_bounds(
                    &distinct,
                    &BezierParameter2::Exact(r!(1 / 4)),
                    &BezierParameter2::Exact(r!(3 / 4)),
                    None,
                    None,
                    &policy,
                )
            };
            assert_eq!(
                crate::storage::interrupt_growth::<BezierRetainedEnvelopeSourceKind, _>(
                    0, None, query
                ),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            let bounds = crate::test_support::decided(query());
            assert_eq!(bounds.min(), &pt!(r!(-9 / 16), r!(39 / 16)));
            assert_eq!(bounds.max(), &pt!(1, 4));
        }
    }

    /// Materializing a singleton source interval lifts the repeated point
    /// into homogeneous controls. Failure there must survive the error channel.
    #[test]
    fn singleton_interval_storage_preserves_projection_failure() {
        let source = BezierSubcurve2::Rational(
            crate::RationalBezier2::try_new(vec![pt!(0, 0), pt!(4, 2)], vec![r!(1), r!(1)])
                .unwrap(),
        );
        let mid = BezierParameter2::Exact(r!(1 / 2));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = || retained_algebraic_source_interval_bounds(&source, &mid, &mid, &policy);
            let denied =
                crate::storage::refuse_workspace_for::<crate::HomogeneousControl2, _>(2, query);
            assert_eq!(
                denied,
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            let bounds = crate::test_support::decided(query());
            assert_eq!(bounds.min(), &pt!(2, 1));
            assert_eq!(bounds.max(), &pt!(2, 1));
        }
    }

    /// Opposite quadratic arches enclose y between -2 and 2 while their
    /// control ordinates reach twice as far.
    fn two_arch_region() -> CurveRegion2 {
        let path = crate::CurvePath2::try_new(vec![
            QuadraticBezier2::new(pt!(0, 0), pt!(2, 4), pt!(4, 0))
                .try_into()
                .unwrap(),
            QuadraticBezier2::new(pt!(4, 0), pt!(2, -4), pt!(0, 0))
                .try_into()
                .unwrap(),
        ])
        .unwrap();
        CurveRegion2::try_from_boundary_paths(&[path], crate::FillRule::EvenOdd).unwrap()
    }

    /// Refusing the traversal tags after measuring the first materialized
    /// fragment blocks the public query. A fresh scan includes both arches.
    #[test]
    fn fragment_tag_storage_blocks_region_bounds() {
        let region = two_arch_region();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let query = || {
                crate::evaluate_under(policy, || region.bounds())
                    .certified()
                    .unwrap()
            };
            let denied = crate::storage::interrupt_growth::<BezierRetainedEnvelopeSourceKind, _>(
                0, None, query,
            );
            assert!(
                matches!(denied, Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::StorageUnavailable
                    && b.operation() == CurveOperation2::Classification
                    && b.family().is_none()),
                "{denied:?}"
            );
            let bounds = query().unwrap().unwrap();
            assert_eq!(bounds.min(), &pt!(0, -2));
            assert_eq!(bounds.max(), &pt!(4, 2));
        }
    }

    /// Fail at a tag growth boundary with a nonempty prefix. Neither
    /// refusal nor cancellation may commit a new extreme without its tag.
    #[test]
    fn endpoint_tags_commit_with_their_extrema() {
        let mut scan = EndpointEnvelopeAccumulator::default();
        let first = native_endpoint_interval(&pt!(0, 0));
        crate::test_support::decided(scan.include_endpoint(first.clone()));
        while scan.endpoint_source_kinds.len() < scan.endpoint_source_kinds.capacity() {
            crate::test_support::decided(scan.include_endpoint(first.clone()));
        }
        let count = scan.native_endpoint_count;
        let next = native_endpoint_interval(&pt!(2, 4));
        // Two interval points, two ordered corners and two updates
        // of both union corners precede the source tag.
        for skip in 0..8 {
            assert_eq!(
                Point2::refuse_storage(skip, || scan.include_endpoint(next.clone())),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable),
                "point {skip}"
            );
            assert_eq!(scan.envelope.as_ref().unwrap().max(), &pt!(0, 0));
            assert_eq!(scan.native_endpoint_count, count);
            assert_eq!(scan.endpoint_source_kinds.len(), count);
        }
        let mut include = |token| {
            crate::storage::interrupt_growth::<BezierRetainedEnvelopeSourceKind, _>(
                0,
                token,
                || scan.include_endpoint(next.clone()),
            )
        };
        assert_eq!(
            include(None),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        let token = crate::CancellationToken::new();
        let run =
            hypersolve::work_budget::with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                assert_eq!(
                    include(Some(token.clone())),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
        assert_eq!(run.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert_eq!(scan.envelope.as_ref().unwrap().max(), &pt!(0, 0));
        assert_eq!(scan.native_endpoint_count, count);
        assert_eq!(scan.endpoint_source_kinds.len(), count);
        crate::test_support::decided(scan.include_endpoint(next));
        let complete = crate::test_support::decided(scan.finish());
        assert_eq!(complete.envelope.min(), &pt!(0, 0));
        assert_eq!(complete.envelope.max(), &pt!(2, 4));
        assert_eq!(complete.native_endpoint_count, count + 1);
        assert_eq!(complete.algebraic_endpoint_count, 0);
        assert_eq!(
            complete.endpoint_source_kinds,
            vec![BezierRetainedEnvelopeSourceKind::Native; count + 1]
        );
    }

    /// Even without fragments, an exhausted attempt cannot return a completed
    /// empty answer. An independent retry still has no finite box.
    #[test]
    fn empty_bounds_preserve_denied_work() {
        let region = CurveRegion2::empty();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let attempt = crate::evaluate_with_budget(policy, WorkBudget::ZERO, || {
                hypersolve::work_budget::consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
                let result = region.bounds();
                assert!(
                    matches!(result, Err(ExactCurveError::Blocked(b))
                    if b.reason() == UncertaintyReason::BudgetExhausted
                    && b.operation() == CurveOperation2::Classification
                    && b.family().is_none()),
                    "{result:?}"
                );
            });
            assert_eq!(
                attempt.result.unwrap_err().kind(),
                WorkKind::AlgebraicPromotion
            );
            assert_eq!(
                crate::evaluate_under(policy, || region.bounds())
                    .certified()
                    .unwrap()
                    .unwrap(),
                None
            );
        }
    }

    /// The ordering fallback cannot treat a cancelled per-curve lookup as
    /// evidence that the support lacks a bounding algorithm.
    #[test]
    fn cancelled_curve_bounds_retain_their_reason() {
        let region = two_arch_region();
        let query = || region.boundary_curve_bounds_ordered_by(&CurveContext::APPROXIMATE_512);
        let token = crate::CancellationToken::new();
        let run =
            hypersolve::work_budget::with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                token.cancel();
                assert_eq!(
                    query(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
                assert_eq!(
                    region.bounds_raw(&CurveContext::STRICT).unwrap(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
        assert_eq!(run.result.unwrap_err().kind(), WorkKind::Cancellation);
        // Retained curve views enclose the controls. The primary region
        // query can tighten those ordinates to the actual stationary values.
        let controls = crate::test_support::decided(query());
        assert_eq!(controls.min(), &pt!(0, -4));
        assert_eq!(controls.max(), &pt!(4, 4));
        let bounds = region.bounds().unwrap().unwrap();
        assert_eq!(bounds.min(), &pt!(0, -2));
        assert_eq!(bounds.max(), &pt!(4, 2));
    }

    /// W(t) = 1 - 6t + 6t² has two simple zeros. The numerator t²
    /// stays nonzero at each. Neither zero is a stationary parameter.
    #[test]
    fn stationary_points_do_not_rule_out_conic_poles() {
        let curve = RationalQuadraticBezier2::try_new(
            pt!(0, 0),
            pt!(0, 1),
            pt!(1, 0),
            r!(1),
            r!(-2),
            r!(1),
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for reversed in [false, true] {
                let fragment = |end| BezierSplitFragment2::RetainedBezier {
                    reversed,
                    start: BezierParameter2::Exact(r!(0)),
                    end: BezierParameter2::Exact(end),
                    source_curve: BezierSubcurve2::RationalQuadratic(curve.clone()),
                    start_image: None,
                    end_image: None,
                };
                let mut scan = CurveEnvelopeAccumulator::default();
                assert_eq!(
                    crate::storage::refuse_workspace_for::<crate::Point2, _>(3, || scan
                        .include_fragment(&fragment(r!(1 / 6)), &policy)),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
                assert!(scan.envelope.is_none());
                assert_eq!(
                    scan.include_fragment(&fragment(r!(1)), &policy),
                    Classification::Uncertain(UncertaintyReason::Boundary)
                );
                assert!(scan.envelope.is_none());
                let crossing = fragment(r!(1));
                let boundary = CurveRegionBoundaryLoop2::new(
                    vec![crossing.clone(), crossing.reversed().unwrap()],
                    &policy,
                )
                .unwrap();
                let region = CurveRegion2::new(vec![boundary]).unwrap();
                assert_eq!(
                    BezierRetainedCurveEnvelope2::from_region(&region, &policy),
                    Classification::Uncertain(UncertaintyReason::Boundary)
                );
                let mut finite = CurveEnvelopeAccumulator::default();
                crate::test_support::decided(
                    finite.include_fragment(&fragment(r!(1 / 6)), &policy),
                );
                let bounds = crate::test_support::decided(finite.finish());
                // W(1/6) = 1/6, x(1/6) = 1/6, y(1/6) = -10/3.
                assert_eq!(bounds.envelope().min(), &pt!(0, r!(-10 / 3)));
                assert_eq!(bounds.envelope().max(), &pt!(r!(1 / 6), 0));
            }
        }
    }

    /// Keep both extreme coordinates when disjoint arches have hull
    /// bounds that look coincident at the terminal precision.
    #[test]
    fn terminal_equality_cannot_shrink_an_envelope() {
        let gap = r!(2).powi_i64(-640).unwrap();
        let y = -(&gap + crate::test_support::terminally_unresolved_zero());
        let arch = |x: i32, y: Real| {
            let control_y = r!(2) - &y;
            let a = pt!(x, y.clone());
            let b = pt!(x + 2, y.clone());
            let fragment = |curve| BezierSplitFragment2::Materialized {
                start: BezierParameter2::Exact(r!(0)),
                end: BezierParameter2::Exact(r!(1)),
                curve: BezierSubcurve2::Quadratic(curve),
            };
            CurveRegionBoundaryLoop2::new(
                vec![
                    fragment(QuadraticBezier2::new(
                        a.clone(),
                        pt!(x + 1, control_y),
                        b.clone(),
                    )),
                    fragment(QuadraticBezier2::new(b, pt!(x + 1, y), a)),
                ],
                &CurveContext::STRICT,
            )
            .unwrap()
        };
        let region = CurveRegion2::new(vec![arch(0, r!(0)), arch(4, y)]).unwrap();
        let result = crate::provisional(|| {
            region.boundary_curve_bounds_ordered_by(&CurveContext::APPROXIMATE_512)
        });
        assert!(!result.is_certified());
        let bounds = crate::test_support::decided(result.into_unverified());
        // Independent evaluations need not share the same symbolic
        // extrema. Check the two rational abscissas and isolate each
        // ordinate around its expected value on every successful scan.
        let check = |bounds: &Aabb2| {
            assert_eq!(bounds.min_x(), &r!(0));
            assert_eq!(bounds.max_x(), &r!(6));
            let [lower, upper] = bounds
                .max_y()
                .certified_rational_interval(-700)
                .unwrap()
                .map(Real::new);
            assert!(lower > r!(2) + r!(2).powi_i64(-641).unwrap());
            assert!(lower <= r!(2) + &gap && upper >= r!(2) + &gap);
            let [lower, upper] = bounds
                .min_y()
                .certified_rational_interval(-700)
                .unwrap()
                .map(Real::new);
            assert!(
                upper < -r!(2).powi_i64(-641).unwrap(),
                "minimum {:?}",
                bounds.min_y()
            );
            assert!(lower <= -&gap && upper >= -&gap);
        };
        check(&bounds);
        // The first scan warmed every curve box. Only the final pair of
        // corners remains to be stored on each subsequent scan.
        for skip in 0..2 {
            let denied = Point2::refuse_storage(skip, || {
                crate::provisional(|| {
                    region.boundary_curve_bounds_ordered_by(&CurveContext::APPROXIMATE_512)
                })
            });
            assert!(!denied.is_certified());
            assert_eq!(
                denied.into_unverified(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            let retry = crate::provisional(|| {
                region.boundary_curve_bounds_ordered_by(&CurveContext::APPROXIMATE_512)
            });
            assert!(!retry.is_certified());
            check(&crate::test_support::decided(retry.into_unverified()));
        }
    }

    /// At the selected root 2t² = 1, the quadratic (2t²−1, 4t²+1)
    /// has the exact endpoint (0, 3). Refusing either coordinate modulus
    /// must stop the envelope before a coarser interval can replace it.
    #[test]
    fn endpoint_retries_coordinate_reduction_storage() {
        use crate::test_support::{decided, decided_ok, sqrt_half_parameter};
        let curve = QuadraticBezier2::new(pt!(-1, 1), pt!(-1, 1), pt!(1, 5));
        let source = BezierSubcurve2::Quadratic(curve.clone());
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let root = sqrt_half_parameter();
            let image = decided_ok(crate::BezierAlgebraicEndpointImage2::quadratic(
                &curve, &root, &policy,
            ));
            let parameter = BezierParameter2::Algebraic(root);
            let query = || parameter_endpoint_interval(&source, &parameter, Some(&image), &policy);
            for skip in [0, 1] {
                assert!(matches!(
                    crate::storage::with_refused_workspace(3, skip, query),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                ));
            }
            let interval = decided(query()).unwrap();
            assert_eq!((interval.x.lower, interval.x.upper), (r!(0), r!(0)));
            assert_eq!((interval.y.lower, interval.y.upper), (r!(3), r!(3)));
        }
    }

    /// Reduce t⁴ + 2 modulo 2t² − 1, including trailing zero coefficients.
    /// Nonconstant and uncertifiable remainders cannot supply a singleton.
    #[test]
    fn coordinate_reduction_requires_a_proved_constant() {
        let modulus = [r!(-1), r!(0), r!(2), r!(0)];
        let reduce = |terms: &[Real]| {
            crate::test_support::decided(polynomial_image_constant_remainder(terms, &modulus))
        };
        assert_eq!(
            reduce(&[r!(2), r!(0), r!(0), r!(0), r!(1)]),
            Some(r!(9 / 4))
        );
        for (slots, skip) in [(4, 0), (4, 1), (1, 0)] {
            assert_eq!(
                crate::storage::with_refused_workspace(slots, skip, || {
                    polynomial_image_constant_remainder(&modulus, &modulus)
                }),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable),
            );
        }
        assert_eq!(reduce(&modulus), Some(r!(0)));
        assert_eq!(reduce(&[r!(3), r!(1)]), None);
        assert_eq!(
            reduce(&[r!(3), crate::test_support::terminally_unresolved_zero()]),
            None
        );
        assert_eq!(
            polynomial_image_constant_remainder(&[r!(1)], &[r!(0)]),
            Classification::Decided(None)
        );
    }
}
