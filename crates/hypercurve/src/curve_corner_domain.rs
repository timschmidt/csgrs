//! Corner contacts in a complete authored parameter domain.

use super::*;
use crate::CurveParameterRange2;
use std::borrow::Cow;

use super::decided_corner as decided;

/// Compare two cuts in the same parameter chart under the requested policy.
/// Preserve invalid comparisons and blockers with their corner operation.
pub(super) fn parameter_order(
    first: &CurveParameter2,
    second: &CurveParameter2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<std::cmp::Ordering> {
    decided(
        first
            .cmp_by_refinement(second, policy)
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?,
        operation,
        family,
    )
}

/// Closed authored sweeps on one incident circular support. A chord's side
/// selects either the minor or major directed sweep without inverse parameter
/// reconstruction. The original selected endpoints remain its exact authority.
#[derive(Debug)]
pub(super) struct AuthoredCircularDomain2 {
    /// Each chord joins the two selected ends in ascending source order.
    /// On the incident circle, the stored side and the chord endpoints form
    /// the closed sweep. Other supports contribute no entry.
    sweeps: Vec<(crate::BezierAlgebraicChord2, LineSide)>,
}

impl AuthoredCircularDomain2 {
    /// Clip native spans to the authored domain and retain circular spans
    /// with the incident center and squared radius. Evaluate the lower limit
    /// from the right and the upper from the left. Inverse contact parameters
    /// are unnecessary. A failed decomposition, comparison or chord blocks
    /// construction or reports the invalid source to the caller.
    pub(super) fn new(
        authored: &Curve2,
        incident: &CircularArc2,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        let family = authored.family();
        let source = authored
            .source_range()
            .map_or(authored, |range| &range.source);
        let charts = source.native_bezier_fragments_for_operation(policy, operation)?;
        let mut sweeps = Vec::new();
        for chart in charts {
            let (start, end) = chart.parameter_range();
            let range =
                CurveParameterRange2::new_validated(start.clone().into(), end.clone().into());
            let Some([start, end]) = decided(
                crate::bezier_split::intersect_parameter_ranges(
                    authored.parameter_domain(),
                    &range,
                    policy,
                )
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?,
                operation,
                family,
            )?
            else {
                continue;
            };
            let Some(support) = native_span_circular_arc(chart, operation, family, policy)? else {
                continue;
            };
            // A crossing on a different support has a distinct source
            // preimage. Only another chart of this same circle owns a ray cut.
            if !same_circular_support(incident, &support, operation, family, policy)? {
                continue;
            }
            let start = authored
                .point_at_parameter_with_policy(&start, CurveParameterSide2::Right, policy)
                .map_err(|error| error.with_operation(operation))?;
            let end = authored
                .point_at_parameter_with_policy(&end, CurveParameterSide2::Left, policy)
                .map_err(|error| error.with_operation(operation))?;
            let chord = decided(
                crate::BezierAlgebraicChord2::try_new(start, end, policy)
                    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?,
                operation,
                family,
            )?;
            decided(
                crate::storage::push(
                    &mut sweeps,
                    (
                        chord,
                        if support.is_clockwise() {
                            LineSide::Left
                        } else {
                            LineSide::Right
                        },
                    ),
                ),
                operation,
                family,
            )?;
        }
        Ok(Self { sweeps })
    }

    /// The corner solve has already certified incidence on this circle.
    /// Closed finite ownership also excludes extensions at authored endpoints,
    /// even though those endpoints are not themselves admissible trim cuts.
    pub(super) fn contains_incident_point(
        &self,
        point: &CurvePoint2,
        operation: CurveOperation2,
        family: CurveFamily2,
        policy: &CurveContext,
    ) -> ExactCurveResult<bool> {
        for (chord, interior) in &self.sweeps {
            let side = decided(
                chord
                    .oriented_support_side(point, policy)
                    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?,
                operation,
                family,
            )?;
            if side == LineSide::On || side == *interior {
                return Ok(true);
            }
        }
        Ok(false)
    }
}

/// Compare centers and squared radii independently of sweep and direction.
/// A differing coordinate or radius rules out equality even if an earlier
/// comparison was undecided. Attribute any remaining blocker to this edit.
fn same_circular_support(
    first: &CircularArc2,
    second: &CircularArc2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<bool> {
    let pairs = [
        (first.center().x(), second.center().x()),
        (first.center().y(), second.center().y()),
        (first.radius_squared_ref(), second.radius_squared_ref()),
    ];
    decided(
        crate::classify::all_required(pairs, policy, |(a, b), context| {
            crate::classify::compare_reals(a, b, context).map_or(
                Classification::Uncertain(crate::UncertaintyReason::Ordering),
                |order| Classification::Decided(order == std::cmp::Ordering::Equal),
            )
        }),
        operation,
        family,
    )
}

impl Curve2 {
    /// Two cuts on one closed authored curve must leave a nonempty interval
    /// between them. Enumeration over several charts can also produce the
    /// opposite pairing, whose trims have already passed each other.
    /// Extensions and unpartitioned noncircular carriers defer to the
    /// reconstruction rules. For a full native circle compare the seam
    /// against the contact chord. On restricted and spline sources require
    /// strict traversal order, accounting for reversed restrictions.
    pub(super) fn corner_cuts_leave_authored_interval(
        &self,
        previous: &CornerCut2,
        next: &CornerCut2,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<bool> {
        if previous.placement == CornerPlacement2::Extension
            || next.placement == CornerPlacement2::Extension
        {
            return Ok(true);
        }
        if let Some(CurveGeometry2::CircularArc(arc)) = self.geometry() {
            // This predicate is called for one closed authored curve, so a
            // native arc is a full circle. Its surviving next-to-previous
            // sweep must exclude the original seam. The contact chord proves
            // this ordering directly, including independently selected points.
            if previous.placement == CornerPlacement2::Corner
                || next.placement == CornerPlacement2::Corner
            {
                return Ok(true);
            }
            if decided(
                next.point.same_point(&previous.point, policy),
                operation,
                self.family(),
            )? {
                return Ok(false);
            }
            let chord = decided(
                crate::BezierAlgebraicChord2::try_new_from_certified_distinct_endpoints(
                    next.point.clone(),
                    previous.point.clone(),
                    policy,
                )
                .map_err(|cause| ExactCurveError::invalid(operation, self.family(), cause))?,
                operation,
                self.family(),
            )?;
            let side = decided(
                chord
                    .oriented_support_side(&arc.start().clone().into(), policy)
                    .map_err(|cause| ExactCurveError::invalid(operation, self.family(), cause))?,
                operation,
                self.family(),
            )?;
            return Ok(side
                == if arc.is_clockwise() {
                    LineSide::Right
                } else {
                    LineSide::Left
                });
        }
        if self.source_range().is_none()
            && !matches!(
                self.geometry(),
                Some(CurveGeometry2::PolynomialBSpline(_) | CurveGeometry2::Nurbs(_))
            )
        {
            return Ok(true);
        }
        let previous = previous.parameter.as_ref().expect("authored cut parameter");
        let next = next.parameter.as_ref().expect("authored cut parameter");
        let ordering = parameter_order(next, previous, operation, self.family(), policy)?;
        Ok(if self.source_range().is_some_and(|range| range.reversed) {
            ordering.is_gt()
        } else {
            ordering.is_lt()
        })
    }

    /// A rational chart partitions enumeration, never the authored trim domain.
    /// The incident chart still owns an extension ray. Every finite chart is
    /// searched from the same exact corner location before global placement.
    /// For nonzero setbacks, keep strict interior source parameters and
    /// coalesce adjacent seam visits only on both parameter and point equality.
    /// A zero setback keeps the incident corner. Circular extensions must
    /// avoid closed authored sweeps. Invalid or uncertain cuts propagate.
    pub(super) fn chamfer_cuts_in_authored_domain(
        &self,
        incident: ExactCornerCarrier2<'_>,
        incident_chart: Option<(&Real, &Real)>,
        setback: &Real,
        setback_sign: RealSign,
        previous: bool,
        mode: CurveCornerMode2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CornerCuts2> {
        let operation = CurveOperation2::Chamfer;
        let family = self.family();
        let incident_cuts = || {
            let mut cuts = corner_chamfer_cuts(
                incident,
                setback,
                setback_sign,
                previous,
                mode,
                false,
                operation,
                family,
                policy,
            )?;
            for cut in cuts.iter_mut() {
                cut.map_source_parameter(incident_chart, operation, family, policy)?;
            }
            Ok(cuts)
        };
        let source = match self.source_range() {
            Some(range) => &range.source,
            None if matches!(
                self.geometry(),
                Some(CurveGeometry2::PolynomialBSpline(_) | CurveGeometry2::Nurbs(_))
            ) =>
            {
                self
            }
            _ => return incident_cuts(),
        };
        let charts = source.native_bezier_fragments_for_operation(policy, operation)?;
        if charts.len() == 1 || setback_sign == RealSign::Zero {
            return incident_cuts();
        }
        let range = self.parameter_domain();
        let corner_is_upper = previous != self.source_range().is_some_and(|range| range.reversed);
        let corner_parameter = if corner_is_upper {
            range.end()
        } else {
            range.start()
        };
        let mut center_chart = None;
        for (index, chart) in charts.iter().enumerate() {
            let (start, end) = chart.parameter_range();
            let lower = parameter_order(
                corner_parameter,
                &start.clone().into(),
                operation,
                family,
                policy,
            )?;
            let upper = parameter_order(
                corner_parameter,
                &end.clone().into(),
                operation,
                family,
                policy,
            )?;
            if lower.is_lt()
                || upper.is_gt()
                || (lower.is_eq() && corner_is_upper && index > 0)
                || (upper.is_eq() && !corner_is_upper && index + 1 < charts.len())
            {
                continue;
            }
            let inverse = (Real::one() / (end - start))
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause.into()))?;
            let local = decided(
                corner_parameter
                    .affine_image_unbounded(&inverse, &(-start * &inverse), policy)
                    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?,
                operation,
                family,
            )?;
            center_chart = Some((
                exact_corner_bezier_parallel(
                    ExactCornerBezier2::NativeSpan(chart),
                    Real::zero(),
                    operation,
                    family,
                )?,
                local,
                index,
            ));
            break;
        }
        let (center, center_parameter, center_index) = center_chart.ok_or_else(|| {
            ExactCurveError::invalid(operation, family, CurveError::InvalidCurveParameter)
        })?;
        let incident_circle =
            native_span_circular_arc(&charts[center_index], operation, family, policy)?;
        let corner = self.endpoint(!previous);
        let circular_contacts = match (&incident_circle, corner.coordinates()) {
            (Some(circle), Some(corner)) => Some(circular_setback_points(
                circle, corner, setback, operation, family, policy,
            )?),
            _ => None,
        };
        let unit_range = CurveParameterRange2::unit();
        let mut cuts = CornerCuts2::default();
        let mut seam: Option<(CurveParameter2, CurvePoint2)> = None;
        for chart in charts {
            let previous_seam = seam.take();
            let (start, end) = chart.parameter_range();
            if !parameter_order(
                range.end(),
                &start.clone().into(),
                operation,
                family,
                policy,
            )?
            .is_gt()
                || !parameter_order(
                    range.start(),
                    &end.clone().into(),
                    operation,
                    family,
                    policy,
                )?
                .is_lt()
            {
                continue;
            }
            let circular = if circular_contacts.is_some() {
                match native_span_circular_arc(chart, operation, family, policy)? {
                    Some(circle) => same_circular_support(
                        incident_circle.as_ref().expect("circular contacts"),
                        &circle,
                        operation,
                        family,
                        policy,
                    )?,
                    None => false,
                }
            } else {
                false
            };
            let mut contact_points = Vec::new();
            let parallel;
            let parameters = if circular {
                parallel = None;
                let evaluator = RationalBezier2::try_from_subcurve(chart.native_curve())
                    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?;
                let mut parameters = Vec::new();
                for point in circular_contacts
                    .as_ref()
                    .expect("circular contacts")
                    .iter()
                    .flatten()
                {
                    for parameter in decided(
                        evaluator
                            .retained_circle_point_parameters(point, policy)
                            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?,
                        operation,
                        family,
                    )? {
                        decided(
                            crate::storage::push(&mut parameters, CurveParameter2::from(parameter)),
                            operation,
                            family,
                        )?;
                        decided(
                            crate::storage::push(&mut contact_points, point),
                            operation,
                            family,
                        )?;
                    }
                }
                parameters
            } else {
                parallel = Some(exact_corner_bezier_parallel(
                    ExactCornerBezier2::NativeSpan(chart),
                    Real::zero(),
                    operation,
                    family,
                )?);
                decided(
                    parallel
                        .as_ref()
                        .expect("generic contact carrier")
                        .fixed_distance_incidence(
                            &center,
                            &center_parameter,
                            setback,
                            &unit_range,
                            None,
                            policy,
                        )
                        .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?,
                    operation,
                    family,
                )?
            };
            for (index, chart_parameter) in parameters.into_iter().enumerate() {
                let parameter = decided(
                    chart_parameter
                        .affine_image_unbounded(&(end - start), start, policy)
                        .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?,
                    operation,
                    family,
                )?;
                if !parameter_order(&parameter, range.start(), operation, family, policy)?.is_gt()
                    || !parameter_order(&parameter, range.end(), operation, family, policy)?.is_lt()
                {
                    continue;
                }
                let point = if let Some(point) = contact_points.get(index) {
                    (*point).clone().into()
                } else {
                    analytic_parallel_point_evidence(
                        parallel.as_ref().expect("generic contact carrier"),
                        &chart_parameter,
                        operation,
                        family,
                        policy,
                    )?
                };
                // Only adjacent closed cells can duplicate a source location.
                // Retain that seam witness instead of comparing every new
                // root with every previously published cut. Distinct source
                // parameters at a self-contact remain distinct solutions.
                if let Some((previous_parameter, previous_point)) = &previous_seam
                    && parameter_order(&parameter, previous_parameter, operation, family, policy)?
                        .is_eq()
                    && decided(point.same_point(previous_point, policy), operation, family)?
                {
                    continue;
                }
                if parameter_order(&parameter, &end.clone().into(), operation, family, policy)?
                    .is_eq()
                {
                    seam = Some((parameter.clone(), point.clone()));
                }
                cuts.push(
                    operation,
                    family,
                    CornerCut2 {
                        parameter: Some(parameter),
                        point,
                        placement: CornerPlacement2::Trim,
                    },
                )?;
            }
        }
        if mode == CurveCornerMode2::TrimOrExtend {
            let incident = incident_cuts()?;
            if incident
                .iter()
                .any(|cut| cut.placement == CornerPlacement2::Extension)
            {
                let circle_domain = incident_circle
                    .as_ref()
                    .map(|circle| AuthoredCircularDomain2::new(self, circle, operation, policy))
                    .transpose()?;
                for cut in incident.iter() {
                    if cut.placement != CornerPlacement2::Extension {
                        continue;
                    }
                    if let Some(domain) = &circle_domain
                        && domain.contains_incident_point(&cut.point, operation, family, policy)?
                    {
                        continue;
                    }
                    cuts.push(operation, family, cut.clone())?;
                }
            }
        }
        Ok(cuts)
    }
}

/// One finite source chart. The optional map names its location in the authored
/// curve; an unpartitioned carrier keeps its established support machinery.
struct FilletSourceChart2<'a> {
    /// Borrow a single source or own the retained or native span that the
    /// carrier preparation will solve in its local chart.
    curve: Cow<'a, Curve2>,
    /// For a partition, map local u to authored scale × u + offset.
    /// An unpartitioned source uses its own carrier's mapping.
    source_map: Option<(Real, Real)>,
    /// Lazily shared across opposite chart pairings for this one solve.
    /// The inner cache tracks the predicate policy used for sweep evidence.
    circular_domain: once_cell::sync::OnceCell<Box<PolicyEvaluationCache<AuthoredCircularDomain2>>>,
}

impl FilletSourceChart2<'_> {
    /// Share sweep membership work only for a circular chart allowed to
    /// extend beyond the authored curve. Trim-only charts need no exclusion.
    /// The chart owns the cache. An allocation refusal leaves it empty for retry.
    fn circular_domain_cache(
        &self,
        circular: bool,
        mode: CurveCornerMode2,
        family: CurveFamily2,
    ) -> ExactCurveResult<Option<&PolicyEvaluationCache<AuthoredCircularDomain2>>> {
        if !circular || self.source_map.is_none() || mode != CurveCornerMode2::TrimOrExtend {
            return Ok(None);
        }
        let cache = self.circular_domain.get_or_try_init(|| {
            decided(
                crate::storage::boxed(PolicyEvaluationCache::new()),
                CurveOperation2::Fillet,
                family,
            )
        })?;
        Ok(Some(cache.as_ref()))
    }

    /// Prepare the incident end for the preceding side or the start for
    /// the following side. Propagate carrier errors before pairing charts.
    fn prepare(
        &self,
        previous: bool,
        policy: &CurveContext,
    ) -> ExactCurveResult<crate::bezier_region::CornerCarrierPreparation2<'_>> {
        let mut preparation = crate::bezier_region::CornerCarrierPreparation2::from_curve(
            &self.curve,
            previous,
            CurveOperation2::Fillet,
        )?;
        preparation.prepare(CurveOperation2::Fillet, policy)?;
        Ok(preparation)
    }

    /// Mark internal seams as chart boundaries so the solver can retain
    /// one side of a contact while excluding the outer authored endpoints.
    fn domain(&self, mode: CurveCornerMode2) -> FilletContactDomain2 {
        if self.source_map.is_some() {
            FilletContactDomain2::SourceChart(mode)
        } else {
            FilletContactDomain2::AuthoredCurve(mode)
        }
    }
}

impl Curve2 {
    /// Partition a restricted source or multi-span spline in traversal
    /// order. Retain affine source maps for contact selection and replay.
    /// A single span keeps its original curve, including any restriction.
    /// Lowering or spline decomposition can fail under the active policy.
    /// A failed reservation blocks this family before pairing any charts.
    fn finite_fillet_charts(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<FilletSourceChart2<'_>>> {
        let operation = CurveOperation2::Fillet;
        if let Some(spans) = self.restricted_source_spans(policy, operation)? {
            if spans.len() > 1 {
                let mut charts = decided(
                    crate::storage::workspace(spans.len()),
                    operation,
                    self.family(),
                )?;
                for span in spans.iter() {
                    charts.push(FilletSourceChart2 {
                        curve: Cow::Owned(
                            Curve2::from_retained_fragment(span.fragment.clone()).map_err(
                                |cause| ExactCurveError::invalid(operation, self.family(), cause),
                            )?,
                        ),
                        source_map: Some({
                            let (scale, offset) = span.source_affine();
                            (scale, offset.clone())
                        }),
                        circular_domain: once_cell::sync::OnceCell::new(),
                    });
                }
                return Ok(charts);
            }
        } else if matches!(
            self.geometry(),
            Some(CurveGeometry2::PolynomialBSpline(_) | CurveGeometry2::Nurbs(_))
        ) {
            let spans = self.native_bezier_fragments_for_operation(policy, operation)?;
            if spans.len() > 1 {
                let mut charts = decided(
                    crate::storage::workspace(spans.len()),
                    operation,
                    self.family(),
                )?;
                for span in spans {
                    let (start, end) = span.parameter_range();
                    charts.push(FilletSourceChart2 {
                        curve: Cow::Owned(
                            span.clone()
                                .into_curve()
                                .map_err(|error| error.with_operation(operation))?,
                        ),
                        source_map: Some((end - start, start.clone())),
                        circular_domain: once_cell::sync::OnceCell::new(),
                    });
                }
                return Ok(charts);
            }
        }
        decided(
            crate::storage::singleton(FilletSourceChart2 {
                curve: Cow::Borrowed(self),
                source_map: None,
                circular_domain: once_cell::sync::OnceCell::new(),
            }),
            operation,
            self.family(),
        )
    }
}

impl CurvePath2 {
    /// Enumerates all finite chart pairs while keeping the outer trim domain
    /// authoritative. Each preparation is reused across the opposite charts.
    /// Internal endpoint contacts belong to the chart that survives the cut,
    /// so a seam needs neither duplicate publication nor all-pairs deduplication.
    /// Return `None` for the ordinary single-carrier solver. A partitioned
    /// solve skips crossed pairs on one curve, permits extensions only at
    /// the incident ends, and collects counterclockwise candidates first.
    /// An error aborts the batch. An empty completed batch reports that
    /// no contact pair survived the trim domain.
    pub(super) fn fillets_in_authored_domain(
        &self,
        vertex_index: usize,
        previous_index: usize,
        next_index: usize,
        request: &CurveFillet2,
        mode: CurveCornerMode2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<CurveCornerSolutions2<Self>>> {
        let radius = &request.radius;
        let operation = CurveOperation2::Fillet;
        let previous = &self.data.curves[previous_index];
        let next = &self.data.curves[next_index];
        let can_partition = |curve: &Curve2| {
            curve.source_range().is_some()
                || matches!(
                    curve.geometry(),
                    Some(CurveGeometry2::PolynomialBSpline(_) | CurveGeometry2::Nurbs(_))
                )
        };
        if !can_partition(previous) && !can_partition(next) {
            return Ok(None);
        }
        let previous_charts = previous.finite_fillet_charts(policy)?;
        let next_charts = next.finite_fillet_charts(policy)?;
        if previous_charts.len() == 1 && next_charts.len() == 1 {
            return Ok(None);
        }
        let previous_sources = ExactCurveError::decided(
            operation,
            crate::policy::classification_after_work(crate::storage::collect_exact(
                previous_charts
                    .iter()
                    .map(|chart| chart.prepare(true, policy)),
            )?),
        )?;
        let next_sources = ExactCurveError::decided(
            operation,
            crate::policy::classification_after_work(crate::storage::collect_exact(
                next_charts.iter().map(|chart| chart.prepare(false, policy)),
            )?),
        )?;
        let mut candidates = [Vec::new(), Vec::new()];
        for (previous_chart_index, (previous_chart, previous_source)) in
            previous_charts.iter().zip(&previous_sources).enumerate()
        {
            for (next_chart_index, (next_chart, next_source)) in
                next_charts.iter().zip(&next_sources).enumerate()
            {
                if previous_index == next_index && previous_chart_index < next_chart_index {
                    // The surviving interval runs from the next cut to the
                    // previous cut. These disjoint charts have already crossed
                    // before any contact equation needs to be constructed.
                    continue;
                }
                let previous_carrier = previous_source.exact_carrier(true, operation, policy)?;
                let next_carrier = next_source.exact_carrier(false, operation, policy)?;
                let previous_arc = previous_carrier.retained_rational_arc().cloned();
                let next_arc = next_carrier.retained_rational_arc().cloned();
                let domains = [
                    previous_chart.domain(if previous_chart_index + 1 == previous_charts.len() {
                        mode
                    } else {
                        CurveCornerMode2::TrimOnly
                    }),
                    next_chart.domain(if next_chart_index == 0 {
                        mode
                    } else {
                        CurveCornerMode2::TrimOnly
                    }),
                ];
                // These charts need not meet at the authored vertex. The
                // connected-line shortcut therefore does not apply here.
                // A chart owns one circular support. Share its authored-sweep
                // decision across all opposite charts during constrained selection.
                let circular_domains = [
                    previous_chart.circular_domain_cache(
                        previous_arc.is_some(),
                        domains[0].mode(),
                        previous.family(),
                    )?,
                    next_chart.circular_domain_cache(
                        next_arc.is_some(),
                        domains[1].mode(),
                        next.family(),
                    )?,
                ];
                let placement = curve_fillet::PathFilletPlacement2::new(
                    self,
                    vertex_index,
                    [previous_index, next_index],
                    [previous_source.source_chart(), next_source.source_chart()],
                    [
                        previous_chart.source_map.as_ref(),
                        next_chart.source_map.as_ref(),
                    ],
                    [previous_arc, next_arc],
                    [
                        previous_source.promoted_parallel(),
                        next_source.promoted_parallel(),
                    ],
                    circular_domains,
                );
                let binding = placement.constraints(request);
                let solutions = solve_carrier_fillet_corner(
                    previous_carrier,
                    next_carrier,
                    radius,
                    false,
                    domains,
                    previous.family(),
                    next.family(),
                    Some(&binding),
                    policy,
                )?;
                for solution in solutions.into_candidate_iter() {
                    let clockwise = solution.clockwise;
                    if let Some(path) = placement.publish(solution, radius, policy)? {
                        ExactCurveError::decided(
                            operation,
                            crate::policy::classification_after_work(crate::storage::push(
                                &mut candidates[usize::from(clockwise)],
                                path,
                            )),
                        )?;
                    }
                }
            }
        }
        let mut solutions = CornerSolutionAccumulator::Empty;
        for candidate in candidates.into_iter().flatten() {
            solutions.push(operation, candidate)?;
        }
        Ok(Some(
            solutions.finish(CurveCornerNoSolution2::OutsideTrimDomain),
        ))
    }
}

/// Check that a different chart cannot claim a contact on the incident circle.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::{after_denial, terminally_unresolved_zero};

    /// Vertical diameter with exactly the supplied abscissa at both ends.
    fn semicircle(x: Real, y: i32, radius: i32) -> CircularArc2 {
        let point = |height: i32| Point2::new(x.clone(), Real::from(height));
        CircularArc2::try_from_center(point(y - radius), point(y + radius), point(y), false)
            .unwrap()
    }

    /// A known difference of ordinate or radius settles support identity
    /// without requiring an approximate decision about the abscissa.
    #[test]
    fn circle_regression_distinct_supports() {
        let first = semicircle(Real::zero(), 0, 1);
        for (y, radius) in [(3, 1), (0, 2)] {
            let second = semicircle(terminally_unresolved_zero(), y, radius);
            for (a, b) in [(&first, &second), (&second, &first)] {
                for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                    let outcome = crate::evaluate_under(policy.predicate_policy(), || {
                        same_circular_support(
                            a,
                            b,
                            CurveOperation2::Chamfer,
                            CurveFamily2::CircularArc,
                            &policy,
                        )
                    });
                    assert!(matches!(outcome.certified(), Some(Ok(false))));
                }
            }
        }
    }

    /// A denied work scope cannot admit identity or exclusion on rational centers.
    #[test]
    fn circle_regression_support_denial() {
        let first = semicircle(Real::zero(), 0, 1);
        let other = semicircle(Real::one(), 0, 1);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (arc, expected) in [(&first, true), (&other, false)] {
                let check = || {
                    same_circular_support(
                        &first,
                        arc,
                        CurveOperation2::Fillet,
                        CurveFamily2::CircularArc,
                        &policy,
                    )
                };
                after_denial(|| {
                    assert!(
                        matches!(check(), Err(ExactCurveError::Blocked(b)) if b.operation()==CurveOperation2::Fillet && b.reason()==crate::UncertaintyReason::BudgetExhausted)
                    );
                });
                assert_eq!(check().unwrap(), expected);
            }
        }
    }

    /// Equal remaining components cannot settle a missing abscissa
    /// comparison. A provisional equality never upgrades a strict retry.
    #[test]
    fn circle_regression_unresolved_support() {
        let first = semicircle(Real::zero(), 0, 1);
        let other = semicircle(terminally_unresolved_zero(), 0, 1);
        let check = |policy| {
            same_circular_support(
                &first,
                &other,
                CurveOperation2::Fillet,
                CurveFamily2::CircularArc,
                &policy,
            )
        };
        let strict = || {
            assert!(
                matches!(check(CurveContext::STRICT),Err(ExactCurveError::Blocked(b))
            if b.reason()==crate::UncertaintyReason::Ordering && b.operation()==CurveOperation2::Fillet)
            )
        };
        strict();
        let policy = CurveContext::APPROXIMATE_512;
        let result = crate::evaluate_under(policy.predicate_policy(), || check(policy).unwrap());
        assert!(!result.is_certified());
        assert!(result.into_unverified());
        strict();
    }
}
