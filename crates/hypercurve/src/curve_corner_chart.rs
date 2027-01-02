//! Parameter charts carried from corner selection into reconstruction.
//! A circular parent can admit a continuation beyond the finite chart.
//! The selected interval and traversal still govern trimming and incidence.

use super::*;

#[cfg(test)]
#[path = "curve_corner_chart/tests.rs"]
mod tests;

/// Share completed corner evidence. Poll work on both sides of the
/// allocation and preserve the consuming edit and support on refusal.
fn corner_owner<T>(
    value: T,
    operation: CurveOperation2,
    family: CurveFamily2,
) -> ExactCurveResult<Shared<T>> {
    crate::storage::proof_owner(value)
        .map_err(|reason| ExactCurveError::blocked(operation, family, reason))
}

/// Parameterized contact carried from corner selection into boundary reconstruction.
#[derive(Clone, Debug)]
pub(crate) struct CornerTrimCut2 {
    /// Cut value in the chart used to reconstruct the incident piece.
    pub(crate) parameter: CurveParameter2,
    /// Incidence evidence retained even when evaluating the parameter independently
    /// would require projection.
    pub(crate) point: CurvePoint2,
    /// Whether reconstruction trims, preserves the junction or extends the support.
    pub(crate) placement: CornerPlacement2,
    /// A certified extension shared by both ends, or a materialized
    /// rational chart for this contact. Absence keeps the original support.
    pub(crate) replacement: Option<Shared<crate::BezierSplitFragment2>>,
}

impl CornerTrimCut2 {
    /// Retain a pole-free interval for both cuts. Refusal leaves both
    /// contacts and any previously attached charts intact.
    pub(crate) fn share_interval(
        &mut self,
        other: &mut Self,
        interval: crate::BezierSplitFragment2,
        operation: CurveOperation2,
        family: CurveFamily2,
    ) -> ExactCurveResult<()> {
        let owner = corner_owner(interval, operation, family)?;
        self.replacement = Some(owner.clone());
        other.replacement = Some(owner);
        Ok(())
    }

    /// Attach a complete rational evaluator in its unit chart to a fillet
    /// contact. A failed allocation or cancellation leaves this cut intact.
    /// The caller supplies the support family that selected the contact.
    pub(crate) fn replace_fillet_chart(
        &mut self,
        curve: RationalBezier2,
        family: CurveFamily2,
    ) -> ExactCurveResult<()> {
        self.replacement = Some(corner_owner(
            crate::BezierSplitFragment2::Materialized {
                start: BezierParameter2::Exact(Real::zero()),
                end: BezierParameter2::Exact(Real::one()),
                curve: BezierSubcurve2::Rational(curve),
            },
            CurveOperation2::Fillet,
            family,
        )?);
        Ok(())
    }

    /// Expose a replacement as a Bézier piece only when it has already been
    /// materialized.
    pub(crate) fn replacement_curve(&self) -> Option<&BezierSubcurve2> {
        match self.replacement.as_deref()? {
            crate::BezierSplitFragment2::Materialized { curve, .. } => Some(curve),
            _ => None,
        }
    }
}

/// Let the general solver handle an inconclusive recognition predicate.
/// Preserve invalid geometry and attribute a work or storage refusal to
/// the probe's source. A decided absence remains distinct from a blocker.
fn chart_probe<T>(
    probe: crate::CurveResult<Classification<T>>,
    operation: CurveOperation2,
    family: CurveFamily2,
) -> ExactCurveResult<Option<T>> {
    probe
        .and_then(crate::policy::optional_projection)
        .map_err(|cause| ExactCurveError::invalid(operation, family, cause))
}

/// A certified circular parent together with its actual exact interval.
/// The same range owner represents ordinary, spline, and selected charts;
/// restricting a circle never changes its full circular continuation.
#[derive(Clone, Debug)]
pub(crate) struct RetainedRationalCornerArc2 {
    /// Exact finite subset of the rational evaluator, including selected endpoints and
    /// traversal.
    pub(crate) fragment: crate::bezier_split::BezierSelectedFiberFragment2,
    /// Certified parent arc used for circular predicates and continuation.
    support: CircularArc2,
    /// Scale and offset mapping evaluator parameters back to the source curve.
    parameter_map: (Real, Real),
}

impl RetainedRationalCornerArc2 {
    /// Attach needed circular provenance and try to undo degree elevation once for
    /// subsequent inversions. Keep the original degree when no reduction applies and
    /// propagate undecided reduction.
    fn prepare_evaluator(
        evaluator: RationalBezier2,
        support: &CircularArc2,
        operation: CurveOperation2,
        family: CurveFamily2,
        policy: &CurveContext,
    ) -> ExactCurveResult<RationalBezier2> {
        let evaluator = if evaluator.retained_circular_conic().is_some()
            || matches!(
                evaluator.control_weight_sign(),
                Classification::Decided(RealSign::Positive | RealSign::Negative)
            ) {
            evaluator
        } else {
            let (implicit_conic, circular_conic) = circular_conic_provenance(support)
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?;
            evaluator.with_implicit_quadratic_conic(implicit_conic, Some(circular_conic))
        };
        // Collapse degree elevation once, before either contact enumeration
        // or publication asks for the inverse of this parameterized circle.
        match evaluator
            .materialized_quadratic_representative(policy)
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
        {
            Classification::Decided(Some(quadratic)) => RationalBezier2::try_from(&quadratic)
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause)),
            Classification::Decided(None) => Ok(evaluator),
            Classification::Uncertain(reason) => {
                Err(ExactCurveError::blocked(operation, family, reason))
            }
        }
    }

    /// Construct a circular chart from a single direct evaluator or one promoted span,
    /// retaining the affine map back to its public interval. Publish the
    /// owner only after the evaluator and both endpoint witnesses are ready.
    /// A refusal names the original curve family, including a spline.
    pub(super) fn from_source(
        source: ExactCornerBezier2<'_>,
        support: CircularArc2,
        operation: CurveOperation2,
        family: CurveFamily2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Shared<Self>> {
        let evaluator = match source {
            ExactCornerBezier2::Direct(source) => {
                let [evaluator] = source.rational_evaluators_for_operation(policy, operation)?
                else {
                    return Err(ExactCurveError::invalid(
                        operation,
                        family,
                        CurveError::Topology(
                            "a circular chart must have one rational evaluator".into(),
                        ),
                    ));
                };
                evaluator.clone()
            }
            ExactCornerBezier2::NativeSpan(fragment) => {
                RationalBezier2::try_from_subcurve(fragment.native_curve())
                    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
            }
        };
        let evaluator = Self::prepare_evaluator(evaluator, &support, operation, family, policy)?;
        let fragment = crate::bezier_split::BezierSelectedFiberFragment2::new(
            crate::bezier_split::BezierSelectedFiberSource2::Rational(evaluator),
            CurveParameterRange2::new_validated(Real::zero().into(), Real::one().into()),
            support.start().clone().into(),
            support.end().clone().into(),
        );
        let (start, end) = source.parameter_range();
        corner_owner(
            Self {
                fragment,
                support,
                parameter_map: (end - start, start.clone()),
            },
            operation,
            family,
        )
    }

    /// Try the selected rational or strictly recognized circular parallel
    /// representation. Preserve parallel endpoint evidence and traversal, declining
    /// specialization when recognition is inconclusive. Resource refusals
    /// block the edit even when another solver could accept the source.
    pub(crate) fn from_fragment(
        fragment: &crate::BezierSplitFragment2,
        operation: CurveOperation2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<Shared<Self>>> {
        let family = Curve2::retained_family(fragment);
        match fragment {
            crate::BezierSplitFragment2::SelectedFiber(fragment) => {
                Self::from_selected(fragment, operation, family, policy)
            }
            crate::BezierSplitFragment2::AnalyticParallel(fragment) => {
                let Some(Some(curve)) = chart_probe(
                    policy.strict_predicate_pass(|| {
                        fragment
                            .parallel()
                            .exact_circular_parallel_component(policy)
                    }),
                    operation,
                    family,
                )?
                else {
                    return Ok(None);
                };
                let range = CurveParameterRange2::from_bezier_range(fragment.range().clone());
                let point = |parameter: &BezierParameter2| match fragment
                    .parallel()
                    .point_evidence_on_regular_range(&parameter.clone().into(), &range, policy)
                    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
                {
                    Classification::Decided(point) => Ok(point),
                    Classification::Uncertain(reason) => {
                        Err(ExactCurveError::blocked(operation, family, reason))
                    }
                };
                let start = point(fragment.range().start())?;
                let end = point(fragment.range().end())?;
                let selected = crate::bezier_split::BezierSelectedFiberFragment2::new(
                    crate::bezier_split::BezierSelectedFiberSource2::Rational(curve),
                    range,
                    start,
                    end,
                );
                Self::from_selected(
                    &if fragment.is_reversed() {
                        selected.reversed()
                    } else {
                        selected
                    },
                    operation,
                    family,
                    policy,
                )
            }
            _ => Ok(None),
        }
    }

    /// Recognize a selected circular source and enclose exterior parameters in a finite
    /// parent chart when needed. Keep the actual selected limits, orientation and
    /// inverse chart map. A failed geometric probe leaves the general
    /// solver available. Attribute resource failure to the incident
    /// family even when a parallel supplied a rational evaluator.
    pub(super) fn from_selected(
        fragment: &crate::bezier_split::BezierSelectedFiberFragment2,
        operation: CurveOperation2,
        family: CurveFamily2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<Shared<Self>>> {
        let source = match fragment.source() {
            crate::bezier_split::BezierSelectedFiberSource2::Rational(source) => {
                std::borrow::Cow::Borrowed(source)
            }
            crate::bezier_split::BezierSelectedFiberSource2::AnalyticParallel(parallel) => {
                let Some(Some(source)) = chart_probe(
                    policy.strict_predicate_pass(|| {
                        parallel.exact_circular_parallel_component(policy)
                    }),
                    operation,
                    CurveFamily2::AnalyticParallel,
                )?
                else {
                    return Ok(None);
                };
                std::borrow::Cow::Owned(source)
            }
        };
        let Some(Some(mut support)) = chart_probe(
            rational_bezier_circular_arc(&source, policy),
            operation,
            family,
        )?
        else {
            return Ok(None);
        };
        let mut contained = true;
        for (parameter, boundary, outside) in [
            (
                fragment.range().start(),
                Real::zero(),
                std::cmp::Ordering::Less,
            ),
            (
                fragment.range().end(),
                Real::one(),
                std::cmp::Ordering::Greater,
            ),
        ] {
            let Some(order) = chart_probe(
                policy.strict_predicate_pass(|| {
                    parameter.cmp_by_refinement(&boundary.into(), policy)
                }),
                operation,
                family,
            )?
            else {
                return Ok(None);
            };
            if order == outside {
                contained = false;
                break;
            }
        }
        let mut evaluator =
            Self::prepare_evaluator(source.into_owned(), &support, operation, family, policy)?;
        let mut range = fragment.range().clone();
        let mut parameter_map = (Real::one(), Real::zero());
        if !contained {
            // A finite outer interval schedules one pole-free parent chart;
            // its exact selected endpoints still decide every cut. Mapping
            // the result back preserves the authored source parameter even
            // when the surviving range lies beyond either original endpoint.
            let Some((_, [lower, upper])) = chart_probe(
                crate::bezier_split::CurveParameterDomain2::new(&range, None)
                    .finite_envelope(policy),
                operation,
                family,
            )?
            else {
                return Ok(None);
            };
            let (lower, upper) = (lower.clone(), upper.clone());
            let scale = &upper - &lower;
            let Some(restricted) = chart_probe(
                policy.strict_predicate_pass(|| {
                    evaluator.subcurve_between_affine_exact(&lower, &upper, policy)
                }),
                operation,
                family,
            )?
            else {
                return Ok(None);
            };
            let Some(Some(parent)) = chart_probe(
                rational_bezier_circular_arc(&restricted, policy),
                operation,
                family,
            )?
            else {
                return Ok(None);
            };
            support = parent;
            evaluator = Self::prepare_evaluator(restricted, &support, operation, family, policy)?;
            let inverse_scale = (Real::one() / &scale)
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause.into()))?;
            let inverse_offset = -(&lower * &inverse_scale);
            let map = |parameter: &CurveParameter2| match parameter
                .affine_image_unbounded(&inverse_scale, &inverse_offset, policy)
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
            {
                Classification::Decided(parameter) => Ok(parameter),
                Classification::Uncertain(reason) => {
                    Err(ExactCurveError::blocked(operation, family, reason))
                }
            };
            range = CurveParameterRange2::new_validated(map(range.start())?, map(range.end())?);
            parameter_map = (scale, lower);
        }
        let mut retained = crate::bezier_split::BezierSelectedFiberFragment2::new(
            crate::bezier_split::BezierSelectedFiberSource2::Rational(evaluator),
            range,
            if fragment.is_reversed() {
                fragment.end_point()
            } else {
                fragment.start_point()
            }
            .clone(),
            if fragment.is_reversed() {
                fragment.start_point()
            } else {
                fragment.end_point()
            }
            .clone(),
        );
        let support = if fragment.is_reversed() {
            retained = retained.reversed();
            support
                .reversed()
                .map_err(|cause| crate::ExactCurveError::invalid(operation, family, cause))?
        } else {
            support
        };
        corner_owner(
            Self {
                fragment: retained,
                support,
                parameter_map,
            },
            operation,
            family,
        )
        .map(Some)
    }

    /// Borrow the circular parent for predicates that also need to consider
    /// continuation.
    pub(crate) fn support(&self) -> &CircularArc2 {
        &self.support
    }

    /// Choose the incoming end or outgoing start in the retained chart, accounting for
    /// reversed traversal.
    pub(super) fn corner_parameter(&self, previous: bool) -> &CurveParameter2 {
        if previous != self.fragment.is_reversed() {
            self.fragment.range().end()
        } else {
            self.fragment.range().start()
        }
    }

    /// Map a rational chart parameter back to its original interval, preserving selected
    /// parameters through an unbounded affine image.
    pub(super) fn curve_parameter(
        &self,
        parameter: &CurveParameter2,
        operation: CurveOperation2,
        family: CurveFamily2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveParameter2> {
        let (scale, offset) = &self.parameter_map;
        if scale == &Real::one() && offset == &Real::zero() {
            return Ok(parameter.clone());
        }
        if let Some(parameter) = parameter.scalar() {
            return Ok((offset + scale * parameter).into());
        }
        match parameter
            .affine_image_unbounded(scale, offset, policy)
            .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
        {
            Classification::Decided(parameter) => Ok(parameter),
            Classification::Uncertain(reason) => {
                Err(ExactCurveError::blocked(operation, family, reason))
            }
        }
    }

    /// Invert incidence on a rational circle in the available coordinate field. Return
    /// no preimage when absent and block ambiguous represented roots or undecided
    /// inversion.
    pub(crate) fn parameter_at_incident_point(
        source: &RationalBezier2,
        point: &CurvePoint2,
        operation: CurveOperation2,
        family: CurveFamily2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<CurveParameter2>> {
        let result = if let Some(point) = point.coordinates() {
            match source
                .retained_circle_point_parameters(point, policy)
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
            {
                Classification::Decided(parameters) => {
                    let parameter = match parameters.as_slice() {
                        [] => None,
                        [parameter] => Some(parameter.clone().into()),
                        _ => {
                            return Err(ExactCurveError::blocked(
                                operation,
                                family,
                                crate::UncertaintyReason::Boundary,
                            ));
                        }
                    };
                    Classification::Decided(parameter)
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            }
        } else {
            crate::bezier_offset::quadratic_conic_parameter_at_incident_point(point, source, policy)
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
        };
        match result {
            Classification::Decided(parameter) => Ok(parameter),
            Classification::Uncertain(reason) => {
                Err(ExactCurveError::blocked(operation, family, reason))
            }
        }
    }

    /// Filter a known incident point by selected range, corner ownership and extension
    /// permission. A represented outside parameter maps back to the
    /// source. A point on the continuation with no chart preimage keeps
    /// the junction parameter as its anchor. An admitted junction itself
    /// counts as a trim. The far endpoint is excluded.
    pub(super) fn cut_at_incident_point(
        &self,
        point: CurvePoint2,
        previous: bool,
        mode: CurveCornerMode2,
        include_corner: bool,
        operation: CurveOperation2,
        family: CurveFamily2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<CornerCut2>> {
        let source = self
            .fragment
            .rational_curve()
            .expect("a rational circular chart");
        if let Some(parameter) =
            Self::parameter_at_incident_point(source, &point, operation, family, policy)?
        {
            let compare = |boundary: &CurveParameter2| match parameter
                .cmp_by_refinement(boundary, policy)
                .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?
            {
                Classification::Decided(order) => Ok(order),
                Classification::Uncertain(reason) => {
                    Err(ExactCurveError::blocked(operation, family, reason))
                }
            };
            let start_order = compare(self.fragment.range().start())?;
            let end_order = compare(self.fragment.range().end())?;
            if start_order.is_eq() || end_order.is_eq() {
                if !include_corner || !compare(self.corner_parameter(previous))?.is_eq() {
                    return Ok(None);
                }
            } else if !start_order.is_gt() || !end_order.is_lt() {
                if mode != CurveCornerMode2::TrimOrExtend {
                    return Ok(None);
                }
                return Ok(Some(CornerCut2 {
                    point,
                    parameter: Some(self.curve_parameter(&parameter, operation, family, policy)?),
                    placement: CornerPlacement2::Extension,
                }));
            }
            return Ok(Some(CornerCut2 {
                point,
                parameter: Some(self.curve_parameter(&parameter, operation, family, policy)?),
                placement: CornerPlacement2::Trim,
            }));
        }
        if mode != CurveCornerMode2::TrimOrExtend {
            return Ok(None);
        }
        Ok(Some(CornerCut2 {
            point,
            parameter: Some(self.curve_parameter(
                self.corner_parameter(previous),
                operation,
                family,
                policy,
            )?),
            placement: CornerPlacement2::Extension,
        }))
    }
}

/// Probe a direct weighted span for circular support. An inconclusive recognition leaves
/// the general Bézier solver available. Work and storage failures block the edit.
pub(super) fn retained_rational_arc_support(
    curve: &Curve2,
    operation: CurveOperation2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CircularArc2>> {
    let support = match curve.geometry() {
        Some(CurveGeometry2::RationalQuadraticBezier(conic)) => {
            rational_quadratic_circular_arc(conic, policy)
        }
        Some(CurveGeometry2::RationalBezier(rational)) => {
            rational_bezier_circular_arc(rational, policy)
        }
        _ => return Ok(None),
    }
    .map_err(|cause| ExactCurveError::invalid(operation, curve.family(), cause))?;
    ExactCurveError::decided_for(
        operation,
        curve.family(),
        crate::policy::optional_specialization(support),
    )
}

/// Test a promoted weighted span for circular support, propagating an inconclusive
/// decision to the caller.
pub(super) fn native_span_circular_arc(
    fragment: &NativeBezierFragment2,
    operation: CurveOperation2,
    family: CurveFamily2,
    policy: &CurveContext,
) -> ExactCurveResult<Option<CircularArc2>> {
    let support = match fragment.native_curve() {
        BezierSubcurve2::RationalQuadratic(curve) => rational_quadratic_circular_arc(curve, policy),
        BezierSubcurve2::Rational(curve) => rational_bezier_circular_arc(curve, policy),
        BezierSubcurve2::Quadratic(_) | BezierSubcurve2::Cubic(_) => return Ok(None),
    }
    .map_err(|cause| ExactCurveError::invalid(operation, family, cause))?;
    match support {
        Classification::Decided(support) => Ok(support),
        Classification::Uncertain(reason) => {
            Err(ExactCurveError::blocked(operation, family, reason))
        }
    }
}
